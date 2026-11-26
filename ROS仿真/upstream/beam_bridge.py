#!/usr/bin/env python3
"""Convert Gazebo beam rays to the upstream ROS1 DVL message at sensor time."""
import numpy as np
import rospy
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import PointCloud
from waterlinked_a50_ros_driver.msg import DVL,DVLBeam

def convert(cloud):
    data={ch.name:np.asarray(ch.values) for ch in cloud.channels}
    if len(cloud.points)!=4 or not all(k in data and len(data[k])==4 for k in ('radial_velocity','range','valid')):
        rospy.logwarn_throttle(5,'DVL requires four beam rays and radial_velocity/range/valid fields')
        return
    axes=np.array([(p.x,p.y,p.z) for p in cloud.points])
    radial=data['radial_velocity']
    good=(data['valid']>.5)&np.isfinite(radial)&np.isfinite(data['range'])
    valid=np.linalg.matrix_rank(axes[good])==3 if good.sum()>=3 else False
    velocity=np.linalg.lstsq(axes[good],radial[good],rcond=None)[0] if valid else np.zeros(3)
    msg=DVL();msg.header=cloud.header;msg.time=cloud.header.stamp.to_sec()
    msg.velocity=Vector3(*velocity);msg.velocity_valid=valid
    for j in range(4):
        beam=DVLBeam();beam.id=j;beam.valid=bool(good[j])
        # Native software consumes four radial values without reading per-beam flags.
        # At rank 3, completing the missing row preserves the measured LS point estimate.
        beam.velocity=float(radial[j] if good[j] else axes[j]@velocity)
        beam.distance=float(data['range'][j]) if good[j] else 0.
        msg.beams.append(beam)
    publisher.publish(msg)

if __name__=='__main__':
    rospy.init_node('aqua_waterlinked_adapter')
    publisher=rospy.Publisher('/dvl/data',DVL,queue_size=32)
    rospy.Subscriber('/dvl/beams',PointCloud,convert,queue_size=32)
    rospy.spin()
