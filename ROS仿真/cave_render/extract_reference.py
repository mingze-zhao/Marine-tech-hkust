"""Extract the untouched image and interpolated ground truth from this uncompressed ROS1 bag."""
import bisect
import json
import struct
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
RUN = HERE.parent/'estimator/cave_comparison'
POSE_TOPIC = b'/ground_truth/odom'
LEFT_TOPIC = b'/camera/left/image_raw/compressed'
OBS_TOPIC = b'/observer/image_raw/compressed'

def u32(buf, p):
    return struct.unpack_from('<I',buf,p)[0]

def fields(buf):
    p=0; f={}
    while p<len(buf):
        n=u32(buf,p); p+=4
        key,value=bytes(buf[p:p+n]).split(b'=',1);f[key]=value;p+=n
    return f

def records(buf,p=0):
    while p<len(buf):
        n=u32(buf,p);p+=4;h=fields(buf[p:p+n]);p+=n
        n=u32(buf,p);p+=4;yield h,buf[p:p+n];p+=n

def extract():
    bag=(RUN/'cave_nominal.bag').read_bytes()
    top=list(records(memoryview(bag),bag.index(b'\n')+1))
    topics={u32(h[b'conn'],0):h[b'topic'] for h,_ in top if h[b'op']==b'\x07'}
    poses=[]; frames={LEFT_TOPIC:[], OBS_TOPIC:[]}
    for h,chunk in top:
        if h[b'op']!=b'\x05':continue
        if h[b'compression']!=b'none':raise ValueError('Expected uncompressed bag')
        for mh,m in records(chunk):
            if mh[b'op']!=b'\x02':continue
            topic=topics.get(u32(mh[b'conn'],0))
            if topic not in [POSE_TOPIC,*frames]:continue
            t=u32(m,4)+u32(m,8)/1e9; p=16+u32(m,12);p+=4+u32(m,p)
            if topic==POSE_TOPIC: poses.append((t,np.array(struct.unpack_from('<7d',m,p))))
            else: frames[topic].append((t,bytes(m[p+4:p+4+u32(m,p)])))
    poses.sort(key=lambda p:p[0]); timestamps=[p[0] for p in poses];meta={}
    for cam,topic in [('left',LEFT_TOPIC),('observer',OBS_TOPIC)]:
        t,im=min(frames[topic],key=lambda p:abs(p[0]-65.145))
        k=bisect.bisect_left(timestamps,t);t0,a=poses[k-1];t1,b=poses[k]
        if np.dot(a[3:],b[3:])<0:b[3:]*=-1
        frac=(t-t0)/(t1-t0); v=a+(b-a)*frac;v[3:]/=np.linalg.norm(v[3:])
        (HERE/f'gazebo_{cam}.jpg').write_bytes(im)
        meta[cam]={'stamp_s':t,'truth_bracket_s':[t0,t1],'body_position_m':v[:3].tolist(),'body_quaternion_xyzw':v[3:].tolist()}
    (HERE/'camera_poses.json').write_text(json.dumps(meta,indent=2)+'\n')

if __name__=='__main__':extract()
