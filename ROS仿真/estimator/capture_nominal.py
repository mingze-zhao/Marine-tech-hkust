#!/usr/bin/env python3
"""Capture a fresh paused nominal Gazebo survey to 95 sim seconds via ROS messages."""
import argparse
import threading
import time
from collections import Counter

import rosbag
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, CompressedImage, Imu, PointCloud
from std_srvs.srv import Empty

TOPICS={'/imu/data':Imu,'/dvl/beams':PointCloud,'/ground_truth/odom':Odometry}
for side in ('left','right'):
    TOPICS['/camera/'+side+'/camera_info']=CameraInfo
    TOPICS['/camera/'+side+'/image_raw/compressed']=CompressedImage

def capture(path,duration,observer):
    topics=dict(TOPICS)
    if observer:topics["/observer/image_raw/compressed"]=CompressedImage
    rospy.init_node('paired_survey_capture')
    rospy.wait_for_service('/gazebo/unpause_physics',timeout=180)
    counts=Counter();lock=threading.Lock();finished=threading.Event()
    with rosbag.Bag(path,'w') as bag:
        def save(msg,topic):
            with lock:
                if finished.is_set():return
                stamp=msg.header.stamp
                bag.write(topic,msg,t=stamp)
                counts[topic]+=1
                if topic=='/imu/data' and stamp.to_sec()>duration:
                    finished.set()
        subs=[rospy.Subscriber(topic,typ,save,callback_args=topic,queue_size=300,buff_size=8*1024*1024) for topic,typ in topics.items()]
        until=time.monotonic()+60
        while any(s.get_num_connections()==0 for s in subs):
            if time.monotonic()>until:raise RuntimeError('Unconnected: '+str([s.name for s in subs if not s.get_num_connections()]))
            time.sleep(.15)
        rospy.ServiceProxy('/gazebo/unpause_physics',Empty)()
        while not finished.wait(10):
            print('recording',round(rospy.Time.now().to_sec(),1),dict(counts),flush=True)
        rospy.ServiceProxy('/gazebo/pause_physics',Empty)()
        for s in subs:s.unregister()
        print('complete',dict(counts),flush=True)
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('bag');parser.add_argument('--duration',type=float,default=96)
    parser.add_argument('--observer',action='store_true')
    args=parser.parse_args();capture(args.bag,args.duration,args.observer)
