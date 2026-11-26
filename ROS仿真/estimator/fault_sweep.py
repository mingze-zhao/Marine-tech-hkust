#!/usr/bin/env python3
"""Windowed sensor noise and failure modes on the same recorded ROS sensors and measured stereo VO."""
import argparse, copy, json
from pathlib import Path
import numpy as np
from paired_comparison import load, window, START, STOP, Replay, apply_mask, write_rows
from course_estimator import xyz
from tf.transformations import quaternion_matrix

FAULTS=('nominal','camera_off','dvl_off','imu_bias','imu_off','camera_and_dvl_off',
        'dvl_off_and_imu_bias','degraded_camera_and_two_lateral_beams','dvl_radial_noise','imu_white_noise')
ACC_BIAS=np.array([.06,-.04,.025])
GYRO_BIAS=np.deg2rad([.10,-.12,.20])
DVL_SIGMA=.10
ACC_SIGMA=.10
GYRO_SIGMA=np.deg2rad(.50)

class FaultReplay(Replay):
    def __init__(self):
        super().__init__();self.rotations=[];self.gaps=[]
    def publish(self,t):
        super().publish(t)
        self.rotations.append(self.R.copy())
    def evidence(self,t,kind,**fields):
        if kind in ('imu_stale','imu_resumed_with_gap'):
            self.gaps.append(dict(t_s=t,event=kind,**fields))


def events_for(fault,raw,vis):
    prev_camera_missing=False
    rng=np.random.RandomState(5220)
    for t,order,kind,msg in sorted(raw+vis,key=lambda e:e[:2]):
        inside=window(t)
        if kind=='visual_velocity':
            if inside and fault in ('camera_off','camera_and_dvl_off'):
                prev_camera_missing=True
                continue
            if prev_camera_missing:
                # First restored image has no preceding, recently received valid frame.
                prev_camera_missing=False
                continue
        if kind=='imu' and inside:
            if fault=='imu_off':continue
            if fault in ('imu_bias','dvl_off_and_imu_bias','imu_white_noise'):
                msg=copy.deepcopy(msg)
                da,dw=(rng.normal(0,ACC_SIGMA,3),rng.normal(0,GYRO_SIGMA,3)) if fault=='imu_white_noise' else (ACC_BIAS,GYRO_BIAS)
                for field,delta in [(msg.linear_acceleration,da),(msg.angular_velocity,dw)]:
                    field.x+=delta[0];field.y+=delta[1];field.z+=delta[2]
        if kind=='dvl' and inside:
            if fault in ('dvl_off','camera_and_dvl_off','dvl_off_and_imu_bias'):continue
            if fault=='degraded_camera_and_two_lateral_beams':msg=apply_mask(msg,(2,3),True)
            if fault=='dvl_radial_noise':
                msg=copy.deepcopy(msg)
                channel=next(c for c in msg.channels if c.name=='radial_velocity')
                channel.values=(np.asarray(channel.values)+rng.normal(0,DVL_SIGMA,len(channel.values))).tolist()
        yield t,kind,msg


def score(rep,expected,gt,method):
    j=int(method=='partial')
    times=np.array(rep.timestamps);mask=(times>=START-1e-8)&(times<STOP-1e-8)
    times=times[mask]
    pos=np.asarray(rep.positions)[mask,j,:];estimated_R=np.asarray(rep.rotations)[mask]
    # Estimate at actual output stamps only. Interpolate dense truth to these stamps, never estimated poses.
    gt_times=np.array([m.header.stamp.to_sec() for m in gt])
    true_p=np.array([xyz(m.pose.pose.position) for m in gt])
    true_q=np.array([[m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w] for m in gt])
    # Quaternions q and -q encode the same attitude. Keep sign continuous before interpolation.
    for k in range(1,len(true_q)):
        if np.dot(true_q[k-1],true_q[k])<0:true_q[k]*=-1.
    def interp(data):return np.column_stack([np.interp(times,gt_times,data[:,k]) for k in range(data.shape[1])])
    errors=np.linalg.norm(pos-interp(true_p),axis=1)
    attitude=[]
    for est,q in zip(estimated_R,interp(true_q)):
        delta=est.T@quaternion_matrix(q)[:3,:3]
        attitude.append(np.rad2deg(np.arccos(np.clip((np.trace(delta)-1)*.5,-1,1))))
    # Empty scheduled IMU ticks define an output outage; do not count the ordinary sample period as a fault.
    expected_set=np.round(expected*1.e6).astype('int64')
    found=np.isin(expected_set,np.round(times*1.e6).astype('int64'))
    missing=np.flatnonzero(~found)
    longest=0.
    for run in np.split(missing,np.where(np.diff(missing)!=1)[0]+1):
        if not len(run):continue
        width=(STOP if run[-1]==len(expected)-1 else expected[run[-1]+1])-(START if run[0]==0 else expected[run[0]])
        longest=max(longest,width)
    stats=dict(scheduled_pose_ticks=len(expected),published_pose_ticks=len(times),output_coverage=float(found.mean()),
               longest_output_outage_s=round(longest,3),position_rmse_m='',attitude_rmse_deg='',last_available_pose_error_m='')
    if len(times):
        stats.update(position_rmse_m=float(np.sqrt(np.mean(errors**2))),attitude_rmse_deg=float(np.sqrt(np.mean(np.asarray(attitude)**2))),
                     last_available_pose_error_m=float(errors[-1]))
    return stats


def main(bag,out):
    raw,gt,_,_=load(bag); gt=sorted(gt,key=lambda m:m.header.stamp.to_sec())
    data=np.load(out/'visual_velocity.npz')
    expected=np.array(sorted(t for t,_,k,_ in raw if k=='imu' and window(t)))
    results=[];gap_log={}
    for fault in FAULTS:
        scene='degraded' if fault=='degraded_camera_and_two_lateral_beams' else 'reference'
        vis=[(t,1,'visual_velocity',(v if np.isfinite(v).all() else None,{})) for t,v in zip(data[scene+'_time'],data[scene+'_velocity'])]
        rep=FaultReplay()
        for t,k,m in events_for(fault,raw,vis):
            rep.handle(t,k,m)
        for method in ('discard','partial'):
            results.append(dict(fault=fault,method=method,**score(rep,expected,gt,method)))
        if rep.gaps:gap_log[fault]=rep.gaps
    write_rows(out/'fault_scores.csv',results)
    (out/'fault_setup.json').write_text(json.dumps(dict(window_s=[START,STOP],camera_off='withhold both images',
        dvl_noise_sigma_m_s=DVL_SIGMA,imu_accel_noise_sigma_m_s2=ACC_SIGMA,imu_gyro_noise_sigma_deg_s=np.rad2deg(GYRO_SIGMA),noise_seed=5220,
        imu_bias_accel_m_s2=ACC_BIAS.tolist(),imu_bias_gyro_deg_s=np.rad2deg(GYRO_BIAS).tolist(),
        dvl_off='withhold all beam messages',partial_ids=[2,3],imu_gap_events=gap_log),indent=2)+'\n')
    print('Finished',len(results),'mode scores for',len(expected),'scheduled output ticks.')
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('bag',type=Path);ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args();main(args.bag,args.out)
