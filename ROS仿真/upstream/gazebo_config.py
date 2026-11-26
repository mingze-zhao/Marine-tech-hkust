"""Derive the Gazebo calibration from the released Structure_Easy configuration."""
from pathlib import Path
import re
import math

root = Path(__file__).resolve().parent
template = root.parent/'vendor/AQUA-SLAM/data/underwater_orbslam3_blue_gx5_short.yaml'
s = template.read_text()

def scalar(name,value):
    global s
    s,n = re.subn(r'^'+re.escape(name)+r':[^\n]*',name+': '+str(value),s,count=1,flags=re.M)
    if n!=1: raise ValueError(name)

def matrix(name, rows):
    global s
    pattern = r'(^'+re.escape(name)+r': !!opencv-matrix.*?\bdata:\s*)\[[^\]]+\]'
    data = '['+', '.join(str(float(item)) for row in rows for item in row)+']'
    s,n=re.subn(pattern,lambda m:m[1]+data,s,count=1,flags=re.M|re.S)
    if n!=1: raise ValueError(name)

for name,value in {'Camera.fx':320.,'Camera.fy':320.,'Camera.cx':319.5,'Camera.cy':179.5,
                   'Camera.width':640,'Camera.height':360,'Camera.fps':8,'Camera.bf':51.2,
                   'LeftImgTopic':'"/camera/left/image_raw"','RightImgTopic':'"/camera/right/image_raw"',
                   'ImuTopic':'"/imu/data"','DvlTopic':'"/dvl/data"','IMU.Frequency':50}.items():
    scalar(name,value)
# p_sensor = R_sensor_camera*p_left_camera + t_sensor_camera
cam_to_body=[[0,0,1,.33],[-1,0,0,.08],[0,-1,0,0],[0,0,0,1]]
matrix('Tbc',cam_to_body);matrix('T_gyro_c',cam_to_body)
cam_to_dvl=[r.copy() for r in cam_to_body]
cam_to_dvl[2][3]=.17
matrix('T_dvl_c',cam_to_dvl)
# Upstream E rows correspond to fwd/aft/port/starboard with these angles.
matrix('alpha',[[-math.pi/3]]*4)
matrix('beta',[[math.pi],[0],[-math.pi/2],[-math.pi/2]])
(root/'gazebo.yaml').write_text(s)
