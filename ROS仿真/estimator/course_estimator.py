#!/usr/bin/env python3
"""Stream ROS stereo pixels, specific force and radial DVL samples into two odometers."""
import heapq
import json
import threading
import time

import cv2 as cv
import numpy as np
import rospy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, CompressedImage, Imu, PointCloud
from std_msgs.msg import String
from tf.transformations import quaternion_from_matrix

GRAVITY = np.array([0., 0., -9.81])
LEFT_ORIGIN = np.array([.33, .08, 0.])
DVL_ORIGIN = np.array([0., 0., -.17])
MODES = ('discard', 'partial')


def xyz(m):
    return np.array([m.x, m.y, m.z])


def increment(w):
    return cv.Rodrigues(w.astype(np.float64))[0]


class Stereo:
    def __init__(self, baseline):
        self.baseline = baseline
        self.calibration = {}
        self.prev = None
        self.matcher = cv.StereoSGBM_create(
            minDisparity=0, numDisparities=64, blockSize=5, P1=200, P2=800,
            uniquenessRatio=12, speckleWindowSize=35, speckleRange=2, disp12MaxDiff=1)

    def process(self, stamp, left_msg, right_msg):
        imgs = [cv.imdecode(np.frombuffer(m.data, np.uint8), cv.IMREAD_GRAYSCALE)
                for m in (left_msg, right_msg)]
        return self.measure(stamp, *imgs)

    def measure(self,stamp,left,right):
        metrics = {'accepted': False, 'depth_tracks': 0, 'inliers': 0}
        def reject(reason):
            metrics['reason'] = reason
            return None, metrics
        if 'left' not in self.calibration or 'right' not in self.calibration:
            return reject('await_camera_info')
        if left is None or right is None or left.shape != right.shape:
            return reject('invalid_stereo_images')
        cal = self.calibration['left']
        K = np.asarray(cal.K).reshape(3,3)
        if cal.width != left.shape[1] or cal.height != left.shape[0] or K[0,0] <= 0:
            return reject('invalid_intrinsics')
        # Independent aligned cameras can publish zero Tx. Then use measured rig baseline.
        right_p = self.calibration['right'].P
        baseline = -right_p[3]/right_p[0] if right_p[0] > 0 and right_p[3] < 0 else self.baseline
        metrics['baseline_m'] = float(baseline)
        disp = self.matcher.compute(left,right).astype(np.float32)/16.
        features = cv.goodFeaturesToTrack(left,350,.015,6,blockSize=5)
        old = self.prev
        self.prev = (stamp,left,disp,features)
        if old is None:
            return reject('first_pair')
        t0, prev, depth0, uv = old
        dt = stamp-t0
        if dt <= 0 or dt > .65: return reject('frame_gap')
        if uv is None: return reject('no_corners')
        uv = uv.reshape(-1,2)
        x,y = np.rint(uv).astype(int).T
        disparity = depth0[y,x]
        good = (disparity > 2.) & (disparity < 63.)
        uv,disparity = uv[good],disparity[good]
        if len(uv)<12: return reject('insufficient_depth')
        pts,st,_ = cv.calcOpticalFlowPyrLK(prev,left,uv,None,winSize=(19,19),maxLevel=3)
        back,rev,_ = cv.calcOpticalFlowPyrLK(left,prev,pts,None,winSize=(19,19),maxLevel=3)
        valid=(st.ravel()>0)&(rev.ravel()>0)&(np.linalg.norm(back-uv,axis=1)<.7)
        a,b,d = uv[valid],pts[valid],disparity[valid]
        metrics['depth_tracks'] = len(a)
        if len(a)<12: return reject('insufficient_temporal_tracks')
        z=K[0,0]*baseline/d
        points=np.column_stack([(a[:,0]-K[0,2])*z/K[0,0],(a[:,1]-K[1,2])*z/K[1,1],z])
        ok,rv,t,ic=cv.solvePnPRansac(points,b,K,None,iterationsCount=100,
                                    reprojectionError=1.5,confidence=.995,flags=cv.SOLVEPNP_EPNP)
        if not ok or ic is None: return reject('pnp_failed')
        ix=ic.ravel()
        metrics['inliers']=len(ix)
        if len(ix)<15 or len(ix)<.45*len(a): return reject('insufficient_inliers')
        ok,_,trans=cv.solvePnP(points[ix],b[ix],K,None,rv,t,True)
        # Camera displacement in current optical frame → body forward, left, up.
        dx,dy,dz=-trans.ravel()/dt
        vel=np.array([dz,-dx,-dy])
        if not ok or not np.isfinite(vel).all() or np.linalg.norm(vel)>2.5:
            return reject('velocity_gate')
        metrics.update(accepted=True,reason='ok',lens_velocity_m_s=vel.tolist())
        return vel,metrics


class Estimator:
    def __init__(self):
        cv.setNumThreads(1)
        self.stereo = Stereo(rospy.get_param('~baseline_m',.16))
        self.events=[]
        self.cv=threading.Condition()
        self.latest=-np.inf
        self.serial=0
        self.last_received=time.monotonic()
        self.buffers={'left':{},'right':{}}
        self.initialize_state(rospy.get_param('~initial_position',[0.,0.,2.]))
        self.outputs=[rospy.Publisher('/aqua/estimate/'+m,Odometry,queue_size=100) for m in MODES]
        self.evidence_pub=rospy.Publisher('/aqua/estimate/evidence',String,queue_size=200)
        self.subs=[
            rospy.Subscriber('/imu/data',Imu,lambda m:self.queue('imu',m),queue_size=2000),
            rospy.Subscriber('/dvl/beams',PointCloud,lambda m:self.queue('dvl',m),queue_size=200)]
        for side in ('left','right'):
            self.subs.extend([
                rospy.Subscriber('/camera/'+side+'/camera_info',CameraInfo,
                                 lambda m,s=side:self.stereo.calibration.update({s:m}),queue_size=3),
                rospy.Subscriber('/camera/'+side+'/image_raw/compressed',CompressedImage,
                                 lambda m,s=side:self.image(s,m),queue_size=60,buff_size=4000000)])
        self.worker=threading.Thread(target=self.work,daemon=True)
        self.worker.start()

    def initialize_state(self,start):
        self.stamp=None
        self.last_imu=None
        self.imu_gap_announced=False
        self.gyro=np.zeros(3)
        self.specific=np.array([0.,0.,9.81])
        self.R=np.eye(3)
        self.pos=np.tile(np.array(start,dtype=float),(2,1))
        self.vel=np.zeros((2,3))
        self.counts=dict(imu=0,stereo=0,accepted_vo=0,full_fixes=0,partial_fixes=0,late=0,unpaired=0)
        self.latest_visual={}
        self.latest_dvl={}
        self.heartbeat=-np.inf

    def queue(self,kind,msg,stamp=None):
        s=msg.header.stamp.to_sec() if stamp is None else stamp
        with self.cv:
            self.serial+=1
            order={'imu':0,'stereo':1,'dvl':2}[kind]
            heapq.heappush(self.events,(s,order,self.serial,kind,msg))
            self.latest=max(self.latest,s)
            self.last_received=time.monotonic()
            self.cv.notify()

    def image(self,side,msg):
        t=msg.header.stamp.to_sec()
        other='right' if side=='left' else 'left'
        with self.cv:
            mine,theirs=self.buffers[side],self.buffers[other]
            nearest=min(theirs,key=lambda k:abs(k-t),default=None)
            if nearest is not None and abs(nearest-t)<=.015:
                peer=theirs.pop(nearest)
                pair=(msg,peer) if side=='left' else (peer,msg)
                self.queue('stereo',pair,pair[0].header.stamp.to_sec())
            else:
                mine[t]=msg
                for buf in self.buffers.values():
                    for k in list(buf):
                        if k < t-.75:
                            del buf[k]
                            self.counts['unpaired']+=1

    def evidence(self,t,kind,**fields):
        if kind=='stereo':
            self.latest_visual=dict(t=t, **fields)
        elif kind=='dvl':
            self.latest_dvl=dict(t=t, **fields)
        sample=dict(t=t,event=kind,counters=self.counts,latest_stereo=self.latest_visual,
                    latest_dvl=self.latest_dvl,**fields)
        self.evidence_pub.publish(String(json.dumps(sample,allow_nan=False)))

    def work(self):
        while not rospy.is_shutdown():
            with self.cv:
                # Order sensor stamps despite asynchronous transport. Flush paused runs on wall time.
                ready=self.events and (self.events[0][0]<=self.latest-.35 or time.monotonic()-self.last_received>.15)
                if not ready:
                    self.cv.wait(.025)
                    continue
                t,_,_,kind,msg=heapq.heappop(self.events)
            try:
                self.handle(t,kind,msg)
            except (cv.error,ValueError,np.linalg.LinAlgError) as e:
                self.evidence(t,'input_error',sensor=kind,error=str(e))
                rospy.logwarn_throttle(2,'Estimator input error: '+str(e))

    def handle(self,t,kind,msg):
        if self.stamp is None:
            if kind!='imu':return
            self.stamp=t
        dt=t-self.stamp
        if dt < -1e-6:
            self.counts['late']+=1
            self.evidence(t,'late_sample',sensor=kind,lag_s=-dt)
            return
        if self.last_imu is not None and t-self.last_imu > .25:
            # State is unobservable across a missing inertial interval. Hold the last
            # estimate instead of integrating stale acceleration for an arbitrary time.
            if not self.imu_gap_announced:
                self.evidence(t,'imu_stale',last_imu_s=self.last_imu)
                self.imu_gap_announced=True
            if kind!='imu':
                return
            self.evidence(t,'imu_resumed_with_gap',unintegrated_s=t-self.stamp)
            self.stamp=t
            dt=0.
        if dt > 0:
            midpoint=self.R@increment(self.gyro*dt*.5)
            accel=midpoint@self.specific+GRAVITY
            self.pos+=self.vel*dt+.5*accel*dt**2
            self.vel+=accel*dt
            self.R=self.R@increment(self.gyro*dt)
            self.stamp=t
        if kind=='imu':
            self.last_imu=t
            self.imu_gap_announced=False
            self.specific=xyz(msg.linear_acceleration)
            self.gyro=xyz(msg.angular_velocity)
            self.counts['imu']+=1
            self.publish(t)
        elif kind in ('stereo','visual_velocity'):
            v,metrics=self.stereo.process(t,*msg) if kind=='stereo' else msg
            self.counts['stereo']+=1
            if v is not None:
                origin_v=v-np.cross(self.gyro,LEFT_ORIGIN)
                self.vel+=.32*((self.R@origin_v)-self.vel)
                self.counts['accepted_vo']+=1
            self.evidence(t,'stereo',**metrics)
        else:
            channels={c.name:np.asarray(c.values) for c in msg.channels}
            n=len(msg.points)
            if not all(k in channels and len(channels[k])==n for k in ('valid','radial_velocity','range')):
                raise ValueError('DVL requires aligned valid, radial_velocity and range channels')
            h=np.asarray([xyz(p) for p in msg.points]).reshape(-1,3)
            z=channels['radial_velocity']
            mask=(channels['valid']>.5)&np.isfinite(z)&np.isfinite(h).all(axis=1)
            h,z=h[mask],z[mask]
            rank=int(np.linalg.matrix_rank(h)) if len(h) else 0
            ang=np.cross(self.gyro,DVL_ORIGIN)
            if rank:
                hplus=np.linalg.pinv(h)
                radial=z-h@ang
                for index in range(2):
                    if index==0 and rank<3:continue
                    innovation=radial-h@(self.R.T@self.vel[index])
                    self.vel[index]+=.60*self.R@(hplus@innovation)
                key='full_fixes' if rank==3 else 'partial_fixes'
                self.counts[key]+=1
            self.evidence(t,'dvl',valid_mask=mask.tolist(),rank=rank,
                          discard_updated=rank==3,partial_updated=rank>0)
        if t-self.heartbeat>=1:
            self.evidence(t,'status',**self.counts)
            self.heartbeat=t

    def publish(self,t):
        M=np.eye(4);M[:3,:3]=self.R
        quat=Quaternion(*quaternion_from_matrix(M))
        for index,pub in enumerate(self.outputs):
            m=Odometry();m.header.stamp=rospy.Time.from_sec(t);m.header.frame_id='map'
            m.child_frame_id='base_link'
            pose=m.pose.pose;pose.orientation=quat
            pose.position.x,pose.position.y,pose.position.z=self.pos[index]
            twist=m.twist.twist
            twist.linear.x,twist.linear.y,twist.linear.z=self.R.T@self.vel[index]
            twist.angular.x,twist.angular.y,twist.angular.z=self.gyro
            pub.publish(m)


if __name__=='__main__':
    rospy.init_node('aqua_course_estimator')
    node=Estimator()
    rospy.loginfo('Listening for rectified stereo, IMU and DVL; publishing /aqua/estimate/{discard,partial,evidence}.')
    rospy.spin()
