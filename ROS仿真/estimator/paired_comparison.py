#!/usr/bin/env python3
"""Deterministic sensor ablation on a single nominal Gazebo ROS bag."""
import argparse,csv,copy,json
from collections import Counter,defaultdict
from pathlib import Path
import cv2 as cv
import numpy as np
import rosbag
from tf.transformations import quaternion_matrix
from course_estimator import Estimator, Stereo, xyz

START,STOP=45.,85.
PAIRS={'fore_aft':(0,1),'port_starboard':(2,3)}
def window(t):return START-1e-8<=t<STOP-1e-8

def write_rows(path,rows):
    with path.open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)


class Replay(Estimator):
    def __init__(self):
        self.initialize_state([0.,0.,2.])
        self.timestamps=[];self.positions=[];self.velocities=[]
    def evidence(self,*args,**kwargs):pass
    def publish(self,t):
        self.timestamps.append(t);self.positions.append(self.pos.copy());self.velocities.append(self.vel.copy())


def load(path):
    sensors=[];gt=[];images=[{},{}];info={}
    with rosbag.Bag(str(path)) as bag:
        for topic,m,_ in bag.read_messages():
            t=m.header.stamp.to_sec()
            if topic in ('/imu/data','/dvl/beams'):
                sensors.append((t,0 if topic=='/imu/data' else 2,'imu' if topic=='/imu/data' else 'dvl',m))
            elif topic=='/ground_truth/odom':
                gt.append(m)
            elif 'camera_info' in topic:info[topic.split('/')[2]]=m
            elif topic in ('/camera/left/image_raw/compressed','/camera/right/image_raw/compressed'):images[int('/right/' in topic)][t]=m
    pairs=[];right_stamps=sorted(images[1]);last=-1
    for t,m in sorted(images[0].items()):
        k=np.searchsorted(right_stamps,t)
        choices=[j for j in [k-1,k] if last<j<len(right_stamps)]
        if not choices:continue
        j=min(choices,key=lambda x:abs(right_stamps[x]-t))
        if abs(right_stamps[j]-t)<=.015:
            pairs.append((t,m,images[1][right_stamps[j]])); last=j
    return sensors,gt,info,pairs


def image_inputs(pairs,info,out):
    inputs={'reference':[],'degraded':[]};rows=[];ex_saved=False
    cams={key:Stereo(.16) for key in inputs}
    for cam in cams.values():cam.calibration=info
    rng=np.random.RandomState(5220)
    for k,(t,left,right) in enumerate(pairs):
        raw=[cv.imdecode(np.frombuffer(m.data,np.uint8),cv.IMREAD_GRAYSCALE) for m in (left,right)]
        for key,cam in cams.items():
            imgs=raw
            if key=='degraded' and window(t):
                # Controlled attenuation/backscatter proxy; common nominal pixels, independent per-eye read noise.
                imgs=[np.uint8(np.clip(103+.09*(cv.GaussianBlur(a,(0,0),2.4).astype(float)-103)
                                            +rng.normal(0,2.5,a.shape),0,255)) for a in raw]
                if not ex_saved and t>=60.:
                    cv.imwrite(str(out/'paired_camera_60s.jpg'),np.hstack([raw[0],imgs[0]]))
                    ex_saved=True
            cv.setRNGSeed((k+1)%100000)
            v,d=cam.measure(t,*imgs)
            inputs[key].append((t,1,'visual_velocity',(v,d)))
            rows.append(dict(scene=key,t_s=t,accepted=int(d['accepted']),inliers=d['inliers'],
                             depth_tracks=d['depth_tracks'],reason=d['reason']))
    write_rows(out/'paired_vo.csv',rows)
    # Numeric camera outputs retained for the independent sensor-fault sweeps.
    pack={}
    for key,events in inputs.items():
        pack[key+'_time']=np.array([e[0] for e in events])
        pack[key+'_velocity']=np.array([np.full(3,np.nan) if e[3][0] is None else e[3][0] for e in events])
    np.savez_compressed(out/'visual_velocity.npz',**pack)
    return inputs,rows


def apply_mask(m,ids,inside):
    c=copy.copy(m);c.channels=[]
    for channel in m.channels:
        x=copy.copy(channel)
        if x.name=='valid':
            m0=np.array(x.values)>.5
            if inside:
                keep=np.zeros(len(m0),bool);keep[list(ids)]=True;m0=m0&keep
            elif m0.sum()<3:
                m0[:]=False
            x.values=list(m0.astype(float))
        c.channels.append(x)
    return c


def summarize(replay,gt,scene,pair):
    ts=np.array(replay.timestamps)
    positions=np.array(replay.positions);velocities=np.array(replay.velocities)
    gt=sorted(gt,key=lambda m:m.header.stamp.to_sec())
    times=np.array([m.header.stamp.to_sec() for m in gt])
    use=(times>=ts[0])&(times<=ts[-1])
    gt=[m for m,k in zip(gt,use) if k];times=times[use]
    truth=np.array([xyz(m.pose.pose.position) for m in gt])
    body_v=np.array([xyz(m.twist.twist.linear) for m in gt])
    def qmatrix(m):
        q=m.pose.pose.orientation
        return quaternion_matrix([q.x,q.y,q.z,q.w])[:3,:3]
    to_body=np.array([qmatrix(m).T for m in gt])
    in_window=(times>=START-1e-8)&(times<STOP-1e-8)
    end=int(np.argmin(abs(times-STOP)))
    rows=[];traces=[]
    for j,mode in enumerate(('discard','partial')):
        def interp(values):return np.column_stack([np.interp(times,ts,values[:,j,k]) for k in range(3)])
        pos,vel=interp(positions),interp(velocities)
        dv=np.einsum('nij,nj->ni',to_body,vel)-body_v
        e=np.linalg.norm(pos-truth,axis=1)
        rmse=np.sqrt((dv[in_window]**2).mean(0))
        rows.append(dict(scene=scene,pair=pair,method=mode,n_truth_samples=int(in_window.sum()),forward_rmse_m_s=rmse[0],
                         left_rmse_m_s=rmse[1],up_rmse_m_s=rmse[2],window_position_rmse_m=np.sqrt(np.mean(e[in_window]**2)),
                         window_end_position_error_m=e[end],end_sample_s=times[end],window_terminal_increment_error_m=np.linalg.norm(
                            (pos[end]-truth[end])-(pos[np.flatnonzero(in_window)[0]]-truth[np.flatnonzero(in_window)[0]]))))
        for i in range(0,len(e),2):
            traces.append(dict(t_s=times[i],scene=scene,pair=pair,method=mode,position_error_m=e[i],
                               v_forward_error_m_s=dv[i,0],v_left_error_m_s=dv[i,1],v_up_error_m_s=dv[i,2]))
    return rows,traces


def main(path,out):
    cv.setNumThreads(1);out.mkdir(parents=True,exist_ok=True)
    sensors,gt,info,pairs=load(path)
    if not gt or not pairs or max(t for t,*_ in sensors)<STOP:
        raise ValueError('Incomplete nominal capture')
    visuals,vo_rows=image_inputs(pairs,info,out)
    rows=[];traces=[];coverage={}
    for key,vis in visuals.items():
        events=sorted(sensors+vis,key=lambda a:a[:2])
        for label,ids in PAIRS.items():
            rep=Replay();counts=Counter()
            for t,_,kind,m in events:
                if kind=='dvl':
                    m=apply_mask(m,ids,window(t))
                    if window(t):
                        c=next(c for c in m.channels if c.name=='valid')
                        counts[sum(x>.5 for x in c.values)]+=1
                rep.handle(t,kind,m)
            coverage[label]={str(k):int(v) for k,v in counts.items()}
            r,tr=summarize(rep,gt,key,label);rows+=r;traces+=tr
    write_rows(out/'paired_scores.csv',rows);write_rows(out/'paired_traces.csv',traces)
    by_key={(x['scene'],x['pair'],x['method']):x for x in rows}
    compare=[]
    for scene in visuals:
        for axis in ('forward','left','up'):
            metric=axis+'_rmse_m_s'
            gains=[by_key[scene,p,'discard'][metric]-by_key[scene,p,'partial'][metric] for p in PAIRS]
            compare.append(dict(scene=scene,axis=axis,fore_aft_gain_m_s=gains[0],port_starboard_gain_m_s=gains[1],
                                fore_aft_minus_port_starboard_gain_m_s=gains[0]-gains[1]))
    write_rows(out/'directional_contrast.csv',compare)
    summary=dict(bag=path.name,interval=[START,STOP],paired_beam_counts=coverage,
                 imu=sum(e[2]=='imu' for e in sensors),stereo_pairs=len(pairs),gt=len(gt),
                 input_pixel_method='Gray left/right: Gaussian blur sigma=2.4 px, contrast 0.09 towards gray 103, independent read noise sigma=2.5 intensity; only during [45,85) s.',
                 visual_window={key:dict(accepted=sum(r['accepted'] for r in vo_rows if r['scene']==key and window(r['t_s'])),
                                                total=sum(r['scene']==key and window(r['t_s']) for r in vo_rows)) for key in visuals})
    (out/'comparison.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2),flush=True)
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('bag',type=Path);ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args();main(args.bag,args.out)
