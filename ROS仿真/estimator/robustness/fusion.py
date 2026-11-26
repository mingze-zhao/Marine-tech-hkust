"""Replay paired sensor faults through the course estimator on two measured Gazebo bags."""
import argparse
import copy
import csv
import gzip
import os
import json
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from course_estimator import MODES, xyz
from fault_sweep import ACC_BIAS, GYRO_BIAS, FaultReplay, score
from paired_comparison import START, STOP, apply_mask, load, window
from tf.transformations import quaternion_matrix

SCENES = {
    'wreck': (HERE.parent / 'comparison', 'nominal.bag'),
    'cave': (HERE.parent / 'cave_comparison', 'cave_nominal.bag'),
}
LEVELS = ('low', 'mid', 'high')
SEEDS = (5220, 5221, 5222)
DVL_SIGMA = dict(zip(LEVELS, (.03, .10, .30)))
ACC_SIGMA = dict(zip(LEVELS, (.03, .10, .30)))
GYRO_SIGMA = dict(zip(LEVELS, np.deg2rad([.15, .50, 1.50])))
BIAS_SCALE = dict(zip(LEVELS, (.25, 1., 3.)))
WINDOW_OUTAGES = {
    'nominal': (), 'camera_off': ('camera',), 'dvl_off': ('dvl',), 'imu_off': ('imu',),
    'camera_dvl_off': ('camera', 'dvl'), 'camera_imu_off': ('camera', 'imu'),
    'dvl_imu_off': ('dvl', 'imu'), 'all_off': ('camera', 'imu', 'dvl'),
}

@dataclass(frozen=True)
class Trial:
    case: str
    level: str = 'none'
    seed: int = 0
    camera: str = 'reference'
    dvl: str = 'normal'
    imu: str = 'normal'

    def labels(self, scene):
        return dict(scene=scene, case=self.case, level=self.level, seed=self.seed or '')


def design():
    for case, off in WINDOW_OUTAGES.items():
        yield Trial(case, camera='off' if 'camera' in off else 'reference',
                    dvl='off' if 'dvl' in off else 'normal', imu='off' if 'imu' in off else 'normal')
    for beams in ('fore_aft','port_starboard'):
        yield Trial(beams, dvl=beams)
    for level in LEVELS:
        yield Trial('imu_bias', level, imu='bias')
        yield Trial('dvl_off_imu_bias', level, dvl='off', imu='bias')
        for seed in SEEDS:
            yield Trial('dvl_white', level, seed, dvl='white')
            yield Trial('imu_white', level, seed, imu='white')
            yield Trial('dvl_white_imu_white', level, seed, dvl='white', imu='white')
            yield Trial('read_noise', level, seed, camera='read_noise')
            yield Trial('visibility', level, seed, camera='visibility')
            for beams in ('fore_aft','port_starboard'):
                yield Trial('visibility_'+beams, level, seed, camera='visibility', dvl=beams)
            yield Trial('visibility_imu_white', level, seed, camera='visibility', imu='white')


def noisy_imu(msg, delta_a, delta_w):
    result = copy.copy(msg)
    for field, delta in [('linear_acceleration', delta_a), ('angular_velocity', delta_w)]:
        vec = copy.copy(getattr(msg, field))
        vec.x += delta[0]; vec.y += delta[1]; vec.z += delta[2]
        setattr(result, field, vec)
    return result


def noisy_dvl(msg, sigma, rng):
    out = copy.copy(msg)
    out.channels = list(msg.channels)
    for k, field in enumerate(out.channels):
        if field.name == 'radial_velocity':
            field = copy.copy(field)
            field.values = np.asarray(field.values) + rng.normal(0.,sigma,len(field.values))
            out.channels[k] = field
            break
    return out


def events(trial, raw, visual):
    # Use separate random streams. Identical seeds and levels are paired across conditions.
    dvl_rng = np.random.RandomState(trial.seed + 200000)
    imu_rng = np.random.RandomState(trial.seed + 100000)
    camera_gap = False
    for t, _, kind, msg in sorted(raw+visual, key=lambda e:e[:2]):
        inside = window(t)
        if kind == 'visual_velocity':
            if inside and trial.camera == 'off':
                camera_gap = True
                continue
            if camera_gap:
                # First image after a 40 s gap cannot have a fresh preceding image.
                camera_gap = False
                continue
        elif inside and kind == 'imu':
            if trial.imu == 'off':
                continue
            if trial.imu == 'bias':
                msg = noisy_imu(msg, ACC_BIAS*BIAS_SCALE[trial.level], GYRO_BIAS*BIAS_SCALE[trial.level])
            elif trial.imu == 'white':
                msg = noisy_imu(msg, imu_rng.normal(0., ACC_SIGMA[trial.level],3),
                               imu_rng.normal(0., GYRO_SIGMA[trial.level],3))
        elif inside and kind == 'dvl':
            if trial.dvl == 'off':
                continue
            if trial.dvl == 'white':
                msg = noisy_dvl(msg,DVL_SIGMA[trial.level],dvl_rng)
            elif trial.dvl in ('fore_aft','port_starboard'):
                msg = apply_mask(msg, (0,1) if trial.dvl == 'fore_aft' else (2,3), True)
        yield t, kind, msg


def stream(ts, vs):
    return [(t,1,'visual_velocity',(v if np.isfinite(v).all() else None,{}))
            for t,v in zip(ts,vs)]


def truth_table(gt):
    ts=np.array([m.header.stamp.to_sec() for m in gt])
    p=np.array([xyz(m.pose.pose.position) for m in gt])
    vb=np.array([xyz(m.twist.twist.linear) for m in gt])
    q=np.array([[m.pose.pose.orientation.x,m.pose.pose.orientation.y,
                 m.pose.pose.orientation.z,m.pose.pose.orientation.w] for m in gt])
    for i in range(1,len(q)):
        if np.dot(q[i-1],q[i])<0: q[i]*=-1
    return ts,p,vb,q


def interp(times, stamps, values):
    return np.column_stack([np.interp(times,stamps,col) for col in values.T])


def more_scores(replay, truth):
    ts, p, vb, qs = truth
    t=np.asarray(replay.timestamps)
    use=(t>=START-1e-8)&(t<STOP-1e-8)
    restored=np.flatnonzero(t>=STOP-1e-8)[0]
    target=interp([t[restored]],ts,p)[0]
    restored_err=np.linalg.norm(replay.positions[restored]-target,axis=1)
    dv=np.full((2,3),np.nan)
    if use.any():
        q=interp(t[use],ts,qs)
        rot=np.array([quaternion_matrix(x)[:3,:3] for x in q])
        speed=np.einsum('tji,tkj->tki',rot,np.asarray(replay.velocities)[use])
        dv=np.sqrt(np.mean((speed-interp(t[use],ts,vb)[:,None,:])**2,axis=0))
    return restored_err,t[restored],dv


def rows_at_5hz(ts,positions):
    # Keep the first real IMU output in each 200 ms bin; never create an interpolated pose.
    last_bin = None
    for t,p in zip(ts,positions):
        tick=int(np.floor((float(t)+1.e-8)*5))
        if tick!=last_bin:
            last_bin=tick
            yield [format(t,'.6f')]+[format(v,'.7f') for v in p]


def camera_path(scene, trial):
    if trial.camera in ('reference','off'):return None
    return HERE/'vision'/scene/f'{trial.camera}_{trial.level}_{trial.seed}.npz'


def replay_scene(scene,out,stage,wait):
    folder,filename=SCENES[scene]
    raw,gt,_,_=load(folder/filename)
    gt.sort(key=lambda m:m.header.stamp.to_sec())
    truth=truth_table(gt)
    expected=np.array(sorted(t for t,_,kind,_ in raw if kind=='imu' and window(t)))
    with np.load(folder/'visual_velocity.npz') as f:
        ref_ts=f['reference_time']
        base=stream(ref_ts,f['reference_velocity'])
    pending=[trial for trial in design() if (stage=='visual')==(camera_path(scene,trial) is not None)]
    label=f'{scene}_{stage}'
    score_path=out/(label+'_scores.csv')
    track_path=out/(label+'_tracks.csv.gz')
    vis_cache={}
    with score_path.open('w',newline='') as scorefile, gzip.open(track_path,'wt',newline='',compresslevel=2) as trackfile:
        sw=None;tw=csv.writer(trackfile)
        if stage=='base':
            labels=[scene,'truth','none','','truth']
            tw.writerows(labels+pos for pos in rows_at_5hz(truth[0],truth[1]))
        last_progress=time.monotonic()
        while pending:
            i=next((i for i,tr in enumerate(pending) if camera_path(scene,tr) is None or camera_path(scene,tr).exists()),None)
            if i is None:
                if time.monotonic()-last_progress>wait:
                    raise RuntimeError(f'Camera files still missing: {pending}')
                time.sleep(2)
                continue
            trial=pending.pop(i)
            path=camera_path(scene,trial)
            if path and path not in vis_cache:
                with np.load(path) as data:
                    assert np.array_equal(data['t'],ref_ts), path
                    assert data['v'].shape==(len(ref_ts),3)
                    vis_cache[path]=stream(data['t'],data['v'])
            rep=FaultReplay()
            for t,kind,msg in events(trial,raw,base if path is None else vis_cache[path]):
                rep.handle(t,kind,msg)
            err,t_restore,dv=more_scores(rep,truth)
            origin=trial.labels(scene)
            for j,method in enumerate(MODES):
                metrics=score(rep,expected,gt,method)
                record=dict(**origin,method=method,**metrics,first_restored_pose_time_s=t_restore,
                            first_restored_pose_error_m=float(err[j]))
                for k,axis in enumerate(('forward','left','up')):
                    record[f'{axis}_velocity_rmse_m_s']=float(dv[j,k]) if np.isfinite(dv[j,k]) else ''
                if sw is None:
                    sw=csv.DictWriter(scorefile,fieldnames=list(record));sw.writeheader()
                sw.writerow(record)
                labels=list(origin.values())+[method]
                tw.writerows(labels+pos for pos in rows_at_5hz(rep.timestamps,np.asarray(rep.positions)[:,j,:]))
            scorefile.flush()
            print(scene,trial.case,trial.level,trial.seed,len(pending),'left',flush=True)
            last_progress=time.monotonic()


def merge(out):
    trials=list(design())
    expected={(scene,tr.case,tr.level,str(tr.seed or ''),method) for scene in SCENES for tr in trials for method in MODES}
    ss=[];seen=set()
    jobs=[scene+'_'+stage for scene in SCENES for stage in ('base','visual')]
    for job in jobs:
        with (out/(job+'_scores.csv')).open() as f:
            for row in csv.DictReader(f):
                key=tuple(row[k] for k in ('scene','case','level','seed','method'))
                if key in seen:raise ValueError(f'Duplicate {key}')
                seen.add(key);ss.append(row)
    if seen!=expected:raise ValueError(f'Missing scores: {expected-seen}')
    with (HERE/'scores.csv.tmp').open('w',newline='') as f:
        sw=csv.DictWriter(f,fieldnames=list(ss[0]));sw.writeheader();sw.writerows(ss)
    with gzip.open(HERE/'trajectories.csv.gz.tmp','wt',newline='',compresslevel=7) as f:
        tw=csv.writer(f);tw.writerow(['scene','case','level','seed','method','time_s','x_m','y_m','z_m'])
        for job in jobs:
            with gzip.open(out/(job+'_tracks.csv.gz'),'rt',newline='') as piece:
                tw.writerows(csv.reader(piece))
    os.replace(HERE/'scores.csv.tmp',HERE/'scores.csv')
    os.replace(HERE/'trajectories.csv.gz.tmp',HERE/'trajectories.csv.gz')
    print(f'{len(trials)} input variants per scene, {len(ss)} paired method scores')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene',choices=SCENES)
    parser.add_argument('--stage',choices=['base','visual','merge'],required=True)
    parser.add_argument('--scratch',type=Path,default=HERE/'runs')
    parser.add_argument('--wait',type=int,default=1800)
    args=parser.parse_args()
    args.scratch.mkdir(exist_ok=True,parents=True)
    if args.stage=='merge':merge(args.scratch)
    else:replay_scene(args.scene,args.scratch,args.stage,args.wait)
