"""Inspect samples actually forwarded by fusion.events, independent of estimated poses."""
import json
from collections import Counter
from pathlib import Path

import numpy as np

from fusion import LEVELS, SCENES, WINDOW_OUTAGES, Trial, events, load, stream, window, xyz

BASE = Path(__file__).resolve().parent


def channel(msg, name):
    return np.asarray(next(c.values for c in msg.channels if c.name == name))


def valid(messages):
    masks = np.array([channel(m, 'valid') > .5 for m in messages])
    return {
        'messages': len(masks),
        'valid_observations_per_beam': masks.sum(axis=0).tolist(),
        'total_valid_observations': int(masks.sum()),
        'histogram_of_valid_beams_per_message': dict(sorted(Counter(map(int, masks.sum(axis=1))).items())),
    }


def rms(errors):
    return np.sqrt(np.mean(np.square(errors), axis=0)).tolist()


def audit_scene(directory, filename):
    raw, _, _, _ = load(directory / filename)
    with np.load(directory / 'visual_velocity.npz') as ref:
        images = stream(ref['reference_time'], ref['reference_velocity'])
    combined = sorted(raw + images, key=lambda event: event[:2])
    windowed = [(t, k, m) for t, _, k, m in combined if window(t)]
    original = {(t, k): m for t, k, m in windowed}
    counts = Counter(k for _, k, _ in windowed)
    assert len(original) == sum(counts.values())
    out = {'window_counts': dict(counts), 'outages': {}, 'beam_masks': {}, 'noise': {}}
    for case, removed in WINDOW_OUTAGES.items():
        trial = Trial(case, camera='off' if 'camera' in removed else 'reference',
                      dvl='off' if 'dvl' in removed else 'normal',
                      imu='off' if 'imu' in removed else 'normal')
        forwarded = Counter(k for t, k, _ in events(trial, raw, images) if window(t))
        diff = {k: counts[k] - forwarded[k] for k in counts}
        aliases = {'visual_velocity': 'camera', 'imu': 'imu', 'dvl': 'dvl'}
        assert all(v == (counts[k] if aliases[k] in removed else 0) for k, v in diff.items())
        out['outages'][case] = {'removed': diff}
    original_dvl = [m for _, k, m in windowed if k == 'dvl']
    orig = valid(original_dvl)
    out['beam_masks']['nominal'] = {**orig, 'observations_suppressed': 0}
    for policy in ('fore_aft', 'port_starboard'):
        trial = Trial(policy, dvl=policy)
        beams = [m for t, k, m in events(trial, raw, images) if window(t) and k == 'dvl']
        after = valid(beams)
        allowed = np.array([True, True, False, False]) if policy == 'fore_aft' else np.array([False, False, True, True])
        for src, dest in zip(original_dvl, beams):
            assert np.array_equal(channel(dest, 'valid') > .5, (channel(src, 'valid') > .5) & allowed)
        out['beam_masks'][policy] = {**after, 'observations_suppressed': orig['total_valid_observations'] - after['total_valid_observations']}
    for level in LEVELS:
        trial = Trial('dvl_white_imu_white', level, 5220, dvl='white', imu='white')
        radial, gyro, accel = [], [], []
        for t, kind, disturbed in events(trial, raw, images):
            if not window(t):
                continue
            clean = original[t, kind]
            if kind == 'dvl':
                radial.append(channel(disturbed, 'radial_velocity') - channel(clean, 'radial_velocity'))
            if kind == 'imu':
                gyro.append(np.rad2deg(xyz(disturbed.angular_velocity) - xyz(clean.angular_velocity)))
                accel.append(xyz(disturbed.linear_acceleration) - xyz(clean.linear_acceleration))
        assert len(radial) == counts['dvl'] and len(gyro) == len(accel) == counts['imu']
        out['noise'][level] = {'dvl_radial_rms_m_s': rms(radial), 'imu_accel_rms_m_s2': rms(accel),
                               'imu_gyro_rms_deg_s': rms(gyro)}
    return out


if __name__ == '__main__':
    audit = {
        'window_s': [45, 85], 'seed': 5220,
        'order': {'dvl': [0, 1, 2, 3], 'imu': ['x', 'y', 'z']},
        'camera_counts': 'Timestamped stereo-frontend events include rejected measurements.',
        'noise': 'RMS of sample-by-sample component differences. The four radial input channels are checked before the valid-beam gate.',
        'scenes': {s: audit_scene(d, n) for s, (d, n) in SCENES.items()},
    }
    (BASE / 'input_audit.json').write_text(json.dumps(audit, indent=2, allow_nan=False) + '\n')
