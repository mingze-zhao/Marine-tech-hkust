"""Rerun the course stereo frontend on paired, perturbed pixels from two ROS bags.

Run inside the course Noetic image: python3 vision.py [--workers 6].
Unaffected frame pairs reuse the archived clean frontend velocity estimates.
"""
import argparse
import csv
import hashlib
import json
import multiprocessing as mp
from pathlib import Path
import sys

import cv2 as cv
import numpy as np

HERE = Path(__file__).resolve().parent
ESTIMATOR = HERE.parent
sys.path.insert(0, str(ESTIMATOR))
from course_estimator import LEFT_ORIGIN, Stereo, xyz
from paired_comparison import START, STOP, load, window

SCENES = {'wreck': ('comparison', 'nominal.bag'),
          'cave': ('cave_comparison', 'cave_nominal.bag')}
PARAMS = {
    'read_noise': {'low': (1., 0., 2.), 'mid': (1., 0., 8.), 'high': (1., 0., 20.)},
    'visibility': {'low': (.65, .6, 1.), 'mid': (.30, 1.4, 1.8), 'high': (.09, 2.4, 2.5)}}
SEEDS = (5220, 5221, 5222)
SHARED = {}


def prepare(scene):
    directory, bag_name = SCENES[scene]
    path = ESTIMATOR/directory/bag_name
    _, gt, info, pairs = load(path)
    gt.sort(key=lambda m: m.header.stamp.to_sec())
    gt_t = np.array([m.header.stamp.to_sec() for m in gt])
    lens_vel = np.array([xyz(m.twist.twist.linear) + np.cross(xyz(m.twist.twist.angular), LEFT_ORIGIN)
                         for m in gt])
    times = np.array([rec[0] for rec in pairs])
    archive = np.load(ESTIMATOR/directory/'visual_velocity.npz')
    if not np.array_equal(archive['reference_time'], times):
        raise ValueError('Pair timestamps differ from original ROS evaluation')
    indices = np.flatnonzero([window(t) for t in times])
    start, end = int(indices[0]), int(indices[-1])
    # One clean preceding frame seeds tracks, the first clean following frame
    # consumes the last perturbed frame. From the next frame on, prev is clean.
    pixels = {}
    for j in range(max(0, start-1), min(len(pairs), end+2)):
        pixels[j] = [cv.imdecode(np.frombuffer(m.data, np.uint8), cv.IMREAD_GRAYSCALE)
                     for m in pairs[j][1:]]
    truth = np.column_stack([np.interp(times, gt_t, lens_vel[:,axis]) for axis in range(3)])
    with (ESTIMATOR/directory/'paired_vo.csv').open() as f:
        ref_rows = [row for row in csv.DictReader(f) if row['scene']=='reference' and window(float(row['t_s']))]
    if len(ref_rows)!=len(indices):
        raise ValueError('Original feature diagnostics do not cover the same window')
    return dict(times=times,truth=truth,base=archive['reference_velocity'],heavy=archive['degraded_velocity'],
                indices=indices,calibration=info,pixels=pixels,ref_rows=ref_rows,
                bag_sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def score(scene, case, level, seed, d, values, deltas, squared, npix, depths, inliers):
    indices = d['indices']
    v = values[indices]
    accepted = np.isfinite(v).all(axis=1)
    errors = np.linalg.norm(v[accepted]-d['truth'][indices][accepted], axis=1)
    return dict(scene=scene,case=case,level=level,seed=seed,window_pairs=len(indices),
                accepted=int(accepted.sum()),accept_rate=float(accepted.mean()),
                mean_abs_pixel_delta_8bit=float(deltas/npix),
                psnr_db=float(10*np.log10(255**2*npix/squared)) if squared else '',
                median_accepted_velocity_error_m_s=float(np.median(errors)) if len(errors) else '',
                mean_depth_tracks=float(np.mean(depths)),mean_inliers=float(np.mean(inliers)))


def perturb(gray, transmit, blur, noise):
    base=cv.GaussianBlur(gray,(0,0),blur) if blur else gray
    return np.clip(103+transmit*(base.astype(float)-103)+noise,0,255).astype(np.uint8)


def save_examples(scene, d, out):
    seed=SEEDS[0]
    rng=np.random.RandomState(seed)
    for j in d['indices']:
        left,right=d['pixels'][j]
        # Draw the same independent unit-Gaussian sequence used by each run.
        unit_noise=rng.normal(0,1,left.shape)
        rng.normal(0,1,right.shape)
        if d['times'][j]<60.:
            continue
        for case,levels in PARAMS.items():
            for level,(transmit,blur,sigma) in levels.items():
                image=perturb(left,transmit,blur,unit_noise*sigma)
                cv.imwrite(str(out/scene/f'{case}_{level}_{seed}.jpg'),image,[cv.IMWRITE_JPEG_QUALITY,87])
        cv.imwrite(str(out/scene/'nominal.jpg'),left,[cv.IMWRITE_JPEG_QUALITY,87])
        (out/scene/'sample.json').write_text(json.dumps(dict(left_stamp_s=float(d['times'][j]),
                  seed=seed,width=left.shape[1],height=left.shape[0],
                  note='First paired left frame at or after 60 s, before frontend tracking; JPEG quality 87.'))+'\n')
        return


def run(job):
    scene,case,level,seed,out=job
    d=SHARED[scene]
    rng=np.random.RandomState(seed)
    transmit, blur, sigma=PARAMS[case][level]
    cam=Stereo(.16)
    cam.calibration=d['calibration']
    result=d['base'].copy()
    indices=d['indices']
    first,last=indices[0],indices[-1]
    deltas=squared=npix=0
    inliers,depths=[],[]
    for j,original in d['pixels'].items():
        observed=original
        in_window=first<=j<=last
        if in_window:
            observed=[]
            for a in original:
                image=perturb(a,transmit,blur,rng.normal(0,sigma,a.shape))
                residual=cv.absdiff(image,a)
                deltas+=residual.sum(dtype=np.int64)
                squared+=cv.norm(image,a,cv.NORM_L2SQR)
                npix+=a.size
                observed.append(image)
        cv.setRNGSeed((j+1)%100000)
        v,diag=cam.measure(d['times'][j],*observed)
        if j>=first:
            result[j]=v if v is not None else np.nan
        if in_window:
            inliers.append(diag['inliers'])
            depths.append(diag['depth_tracks'])
    if case=='visibility' and level=='high' and seed==5220:
        np.testing.assert_allclose(result,d['heavy'],rtol=1e-7,atol=1e-9,equal_nan=True,
                                   err_msg='Prior severe-visibility regression disagrees')
    basepath=Path(out)/scene/(f'{case}_{level}_{seed}')
    stats=score(scene,case,level,seed,d,result,deltas,squared,npix,depths,inliers)
    temp=basepath.with_suffix('.tmp')
    with temp.open('wb') as f:
        np.savez_compressed(f,t=d['times'],v=result,bag_sha256=d['bag_sha256'],stats=json.dumps(stats))
    temp.replace(basepath.with_suffix('.npz'))
    print(scene,case,level,seed,f'{stats["accepted"]}/{len(indices)}',flush=True)
    return stats


def main(args):
    cv.setNumThreads(1)
    out=args.out
    out.mkdir(parents=True,exist_ok=True)
    records=[]
    jobs=[]
    for scene in args.scenes:
        print('Loading',scene,flush=True)
        d=SHARED[scene]=prepare(scene)
        (out/scene).mkdir(exist_ok=True)
        save_examples(scene,d,out)
        if args.examples_only:
            continue
        records.append(score(scene,'nominal','none',0,d,d['base'],0,0,1,
                            [int(r['depth_tracks']) for r in d['ref_rows']],
                            [int(r['inliers']) for r in d['ref_rows']]))
        for case,levels in PARAMS.items():
            for level in levels:
                for seed in SEEDS:
                    jobs.append((scene,case,level,seed,out))
    if args.examples_only:
        return
    # Test the previously archived severe run before the full matrix finishes.
    jobs.sort(key=lambda j: (not (j[1:4]==('visibility','high',5220)), j[3],j[2],j[1],j[0]))
    with mp.get_context('fork').Pool(args.workers) as pool:
        records.extend(pool.imap_unordered(run,jobs))
    records.sort(key=lambda r:(r['scene'],r['case'],r['level'],r['seed']))
    with (out/'visual_stats.csv').open('w') as f:
        writer=csv.DictWriter(f, fieldnames=list(records[0]))
        writer.writeheader();writer.writerows(records)
    (out/'protocol.json').write_text(json.dumps(dict(parameters_by_type_then_level=PARAMS,parameter_order=[
        'contrast_transmission','gaussian_blur_sigma_px','read_noise_sigma_8bit'],window_seconds=[START,STOP],
        seeds=SEEDS,gray_veiling_light=103,noise='numpy RandomState, independent draws for left then right; shared per seed across conditions',
        version={'OpenCV':cv.__version__, 'numpy':np.__version__},
        hashes={k:v['bag_sha256'] for k,v in SHARED.items()},
        velocity_quality='Accepted estimates only, compared with truth body velocity at camera lever arm using linear time interpolation',
        nominal_psnr='Perfect identity, PSNR infinite and CSV left empty',
        scope='Exact-record paired pixels and frontend; uncalibrated synthetic optical perturbations'),indent=2)+'\n')


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--examples-only',action='store_true')
    ap.add_argument('--workers',type=int,default=6)
    ap.add_argument('--scenes',nargs='+',choices=list(SCENES),default=list(SCENES))
    ap.add_argument('--out',type=Path,default=HERE/'vision')
    main(ap.parse_args())
