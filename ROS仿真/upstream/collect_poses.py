#!/usr/bin/env python3
"""Collect timestamped odometry from a single identified publisher."""
import csv
import sys
import rospy
from nav_msgs.msg import Odometry

topic, path = sys.argv[1:3]
rospy.init_node('aqua_pose_collector',anonymous=True)
f = open(path,'w', buffering=1)
out = csv.writer(f)
out.writerow(['time_s','x','y','z','qx','qy','qz','qw'])
def save(m):
    p=m.pose.pose.position
    q=m.pose.pose.orientation
    out.writerow([format(m.header.stamp.to_sec(),'.9f'),p.x,p.y,p.z,q.x,q.y,q.z,q.w])
rospy.Subscriber(topic,Odometry,save,queue_size=500)
rospy.spin()
