#!/usr/bin/env python3
"""Score alternative sensor observations from one underwater cave Gazebo ROS survey."""
import argparse
import csv
import hashlib
import json
import sys
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
import cv2 as cv
import numpy as np
import rosbag

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from course_estimator import xyz
from paired_comparison import START, STOP, load, image_inputs, apply_mask, window, write_rows, summarize
from fault_sweep import FaultReplay, events_for, score


@dataclass(frozen=True)
class Case:
    name: str
    inputs: str = 'nominal'
    optics: str = 'reference'
    pair: tuple = ()


CASES=(
    Case('nominal'),
    Case('camera_degraded',optics='degraded'),Case('camera_off','camera_off'),
    Case('dvl_radial_noise','dvl_radial_noise'),Case('dvl_off','dvl_off'),
    Case('imu_white_noise','imu_white_noise'),Case('imu_off','imu_off'),Case('imu_bias','imu_bias'),
    Case('camera_and_dvl_off','camera_and_dvl_off'),Case('dvl_off_and_imu_bias','dvl_off_and_imu_bias'),
    Case('clear_fore_aft',pair=(0,1)),Case('clear_port_starboard',pair=(2,3)),
    Case('degraded_fore_aft',optics='degraded',pair=(0,1)),Case('degraded_port_starboard',optics='degraded',pair=(2,3)),
)


def imagery(bag,out):
    targets=(5,25,45,55,65,85)
    topics={f'/camera/{s}/image_raw/compressed':s for s in ('left','right')}
    topics['/observer/image_raw/compressed']='observer'
    best={}
    with rosbag.Bag(str(bag)) as source:
        for topic,msg,_ in source.read_messages(topics=list(topics)):
            t=msg.header.stamp.to_sec()
            for target in targets:
                if abs(t-target)>.5:continue
                k=(topics[topic],target)
                if k not in best or abs(t-target)<abs(best[k][0]-target):best[k]=(t,msg.data)
    dest=out/'frames';dest.mkdir(exist_ok=True)
    index=[]
    for (stream,target),(t,data) in sorted(best.items()):
        im=cv.imdecode(np.frombuffer(data,np.uint8),cv.IMREAD_COLOR)
        name=f'{stream}_{target:03}.jpg'
        cv.imwrite(str(dest/name),im,[cv.IMWRITE_JPEG_QUALITY,94])
        index.append(dict(stream=stream,requested_s=target,stamp_s=t,file=name))
    write_rows(dest/'frame_index.csv',index)
    panel=[]
    for stream in ('observer','left'):
        row=[]
        for target in (5,45,85):
            im=cv.imread(str(dest/f'{stream}_{target:03}.jpg'))
            if im is None:continue
            im=cv.resize(im,(384,216),interpolation=cv.INTER_AREA)
            t=best[stream,target][0]
            cv.rectangle(im,(0,181),(384,216),(27,39,39),cv.FILLED)
            cv.putText(im,f'{stream}  |  t = {t:.2f} s',(12,205),cv.FONT_HERSHEY_SIMPLEX,.59,(255,255,255),1,cv.LINE_AA)
            row.append(im)
        if len(row)==3:panel.append(np.hstack(row))
    if panel:cv.imwrite(str(out/'gazebo_cave_camera.jpg'),np.vstack(panel))


def run(bag,out):
    cv.setNumThreads(1);out.mkdir(parents=True,exist_ok=True)
    sensors,gt,info,pairs=load(bag)
    gt=sorted(gt,key=lambda m:m.header.stamp.to_sec())
    if len(pairs)<25 or not gt or gt[-1].header.stamp.to_sec()<STOP+4:
        raise RuntimeError('Capture must contain multiple stereo pairs and extend beyond the fault window.')
    imagery(bag,out)
    vis,vo_rows=image_inputs(pairs,info,out)
    imu_time=np.array(sorted(t for t,_,s,_ in sensors if s=='imu'))
    expected=np.array([t for t in imu_time if window(t)])
    gt_time=np.array([m.header.stamp.to_sec() for m in gt])
    gt_position=np.array([xyz(m.pose.pose.position) for m in gt])
    tracks={'truth_t':gt_time,'truth_p':gt_position}
    result=[];coverage={};directional=[]
    for case in CASES:
        rep=FaultReplay();rank_hist=Counter()
        for t,kind,m in events_for(case.inputs,sensors,vis[case.optics]):
            if case.pair and kind=='dvl' and window(t):
                m=apply_mask(m,case.pair,True)
            if kind=='dvl' and window(t):
                valid=next(c for c in m.channels if c.name=='valid')
                rank_hist[sum(v>.5 for v in valid.values)]+=1
            rep.handle(t,kind,m)
        times=np.array(rep.timestamps);positions=np.array(rep.positions)
        tracks[case.name+'_t']=times
        tracks[case.name+'_p']=positions
        coverage[case.name]={str(k):int(v) for k,v in sorted(rank_hist.items())}
        for method in ('discard','partial'):
            result.append(dict(case=case.name,method=method,**score(rep,expected,gt,method)))
        if case.pair:
            metrics,_=summarize(rep,gt,case.optics,'fore_aft' if case.pair==(0,1) else 'port_starboard')
            directional.extend(metrics)
    write_rows(out/'fault_scores.csv',result)
    write_rows(out/'directional_velocity.csv',directional)
    np.savez_compressed(out/'cave_tracks.npz',**tracks)
    # Human-readable sampled XYZ tracks. Omit unavailable poses rather than filling gaps.
    with (out/'xy_paths.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['case','method','sim_time_s','x_m','y_m','z_m'])
        for t,p in zip(gt_time[::4],gt_position[::4]):w.writerow(['truth','Gazebo',t,*p])
        for case in CASES:
            for t,p in zip(tracks[case.name+'_t'][::10],tracks[case.name+'_p'][::10]):
                for k,method in enumerate(('discard','partial')):
                    w.writerow([case.name,method,t,*p[k]])
    ranges=[];valid_counts=Counter()
    for _,_,kind,msg in sensors:
        if kind!='dvl':continue
        channels={c.name:np.asarray(c.values) for c in msg.channels}
        valid=channels['valid']>.5
        valid_counts[int(valid.sum())]+=1
        ranges.extend(channels['range'][valid].tolist())
    evidence=dict(bag_sha256=hashlib.sha256(bag.read_bytes()).hexdigest(),sim_span_s=[float(gt_time[0]),float(gt_time[-1])],
                  gt_xyz_travel_m=float(np.linalg.norm(np.diff(gt_position,axis=0),axis=1).sum()),
                  gt_xyz_min_m=gt_position.min(0).tolist(),gt_xyz_max_m=gt_position.max(0).tolist(),
                  n_imu=len(imu_time),n_dvl=sum(k=='dvl' for t,i,k,m in sensors),n_gt=len(gt),n_stereo_pairs=len(pairs),
                  visual_window={s:dict(accepted=sum(r['accepted'] for r in vo_rows if r['scene']==s and window(r['t_s'])),
                                        total=sum(1 for r in vo_rows if r['scene']==s and window(r['t_s']))) for s in vis},
                  expected_imu_ticks=len(expected),beam_counts_in_window=coverage,window_s=[START,STOP],cases=len(CASES),
                  valid_beams_whole_mission=dict(valid_counts),valid_beam_range_percentiles_0_50_100_m=np.percentile(ranges,[0,50,100]).tolist() if ranges else [])
    (out/'evidence.json').write_text(json.dumps(evidence,indent=2)+'\n')
    print(json.dumps(evidence,indent=2))
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('bag',type=Path);p.add_argument('--out',type=Path,default=HERE)
    a=p.parse_args();run(a.bag,a.out)
