"""Reconstruct a local Gazebo corridor around a surveyed Veliko Okence dive line."""
from pathlib import Path
import os
import struct
import sys
import json
import re
import numpy as np
import cv2
from sdf_parts import camera, mesh

root = Path(__file__).resolve().parents[1]
out = Path(sys.argv[1]).resolve()
out.mkdir(parents=True, exist_ok=True)
source = root/'data/cave_survey/main-line.th'
source_url = 'https://github.com/anzeabram/SiCS/blob/c10f383c22c0c78f0d03c950ec2ca0f51b074ddb/playground/data/veliko-okence/2022/main-line/main-line.th'
shots = []
for line in source.read_text().splitlines():
    if re.fullmatch(r'\s*\d+\s+\d+(?:\s+[\d.]+){4}\s*', line):
        row = list(map(float,line.split()))
        if int(row[0]) < 8:
            shots.append(row)
if len(shots) != 8: raise ValueError('Expected Veliko Okence shots 0–8')

# Y points left of the first compass course, Z points up; origin at station 0.
station_xyz = [[0., 0., 2.]]
dist = [0.]
for a,b,length,bearing,depth0,depth1 in shots:
    dz = depth0-depth1
    h = np.sqrt(length**2-dz**2)
    theta = np.deg2rad(shots[0][3]-bearing)
    station_xyz.append(station_xyz[-1]+np.array([h*np.cos(theta),h*np.sin(theta),dz]))
    dist.append(dist[-1]+length)
station_xyz = np.array(station_xyz)
dist = np.array(dist)
# Natural cubic interpolation uses only NumPy, already in the stock ROS image.
interval=np.diff(dist)
slope=np.diff(station_xyz,axis=0)/interval[:,None]
system=np.eye(len(dist)); rhs=np.zeros_like(station_xyz)
for i in range(1,len(dist)-1):
    system[i,i-1:i+2]=[interval[i-1],2*(interval[i-1]+interval[i]),interval[i]]
    rhs[i]=6*(slope[i]-slope[i-1])
curv=np.linalg.solve(system,rhs)
def center(q,derivative=0):
    k=np.clip(np.searchsorted(dist,q,side='right')-1,0,len(dist)-2)
    h=interval[k,None];a=((dist[k+1]-q)/interval[k])[...,None];b=1-a
    if derivative:
        return slope[k]+h*((1-3*a*a)*curv[k]+(3*b*b-1)*curv[k+1])/6
    return a*station_xyz[k]+b*station_xyz[k+1]+h*h*((a*a*a-a)*curv[k]+(b*b*b-b)*curv[k+1])/6
def center_at(s):
    inside = np.clip(s,dist[0],dist[-1])
    return center(inside)+(s-inside)[...,None]*center(inside,1)
def frame(s):
    d = center(np.clip(s,dist[0],dist[-1]),1)
    horizontal = np.hypot(d[...,0],d[...,1])
    left = np.stack([-d[...,1]/horizontal,d[...,0]/horizontal,0*horizontal],axis=-1)
    return d,left
def smooth(q):
    q=np.clip(q,0,1)
    return q*q*(3.-2.*q)
# 5 s stationary, 40 s ingress, 8 s turnaround, 40 s egress, station-keeping.
t=np.arange(0.,97.001,.025)
def travel(u):
    # Two-second sinusoidal ease-in/ease-out; constant mid-leg speed.
    t_leg = np.clip(u,0,40)
    k = np.pi/2
    ramp=lambda t: .5*t-.5*np.sin(k*t)/k
    return np.where(t_leg<2,ramp(t_leg),np.where(t_leg<=38,t_leg-1,38-ramp(40-t_leg)))/38
s = dist[5]*(travel(t-5)-travel(t-53))
position = center_at(s)
d,left=frame(s)
angle = np.unwrap(np.arctan2(d[:,1],d[:,0]))
turn=smooth((t-45)/8)
ease=smooth((t-5)/3)
yaw=angle*ease+np.pi*turn
pitch=-.36*np.arctan2(d[:,2],np.hypot(d[:,0],d[:,1]))*ease*(1-2*turn)
poses=np.column_stack([t,position,np.zeros_like(t),pitch,yaw])
np.savetxt(out/'cave_poses.txt',poses,fmt='%.9f')
metadata={'source':source_url,'survey_date':'2022-02-26','station_0_world_m':[0,0,2],
    'transform':'x follows first compass course 140.2 degrees; y left; z up; horizontal length = sqrt(shot_length^2 - depth_change^2); no scale change.',
    'geometry':'Survey station coordinates from lengths, depth differences and bearings; tunnel walls, textures and cross sections are procedural.',
    'route':'0 through 5 and back on natural cubic interpolation; 0–5 s stationary, 5–45 outbound, 45–53 turning, 53–93 inbound, 93+ holding.',
    'stations':[{'id':i,'along_shots_m':float(dist[i]),'xyz_m':station_xyz[i].tolist()} for i in range(9)],
    'route_columns':['t_s','x_m','y_m','z_m','roll_rad','pitch_rad','yaw_rad'],
    'route_1hz':poses[::40].round(6).tolist()}


# Irregular closed cross sections share one triangle mesh for ray collision and optical rendering.
rng=np.random.default_rng(5220)
stations=np.arange(-6,dist[-1]+5,.21)
theta=np.linspace(0,2*np.pi,73)
S,A=np.meshgrid(stations,theta,indexing='ij')
sr=np.sin
radial=1+.095*sr(3*A+.45*S)+.055*sr(5*A-.86*S)+.043*sr(9*A+.9*S)+.026*sr(13*A-2.7*S)
radial+=.016*sr(17*A+3.5*S)*np.cos(7*A-1.7*S)
width=2.30+.34*sr(.38*S+.8)+.19*sr(.87*S)
height=1.57+.19*sr(.41*S)+.11*sr(.82*S+.8)
# A squarer, bedded section with broader sill and roof.
cx=np.cos(A); sz=np.sin(A)
lateral=width*np.sign(cx)*abs(cx)**.82*radial
vertical=height*np.sign(sz)*abs(sz)**.78*radial+.12*sr(2*A+.4*S)
origin=center_at(stations)
_,side=frame(stations)
v=origin[:,None,:]+side[:,None,:]*lateral[:,:,None]
v[:,:,2]+=vertical
left_idx=np.argmax(lateral,axis=1);right_idx=np.argmin(lateral,axis=1);rows=np.arange(len(stations))
foot=np.column_stack([stations,origin,v[rows,left_idx,:2],v[rows,right_idx,:2]])
np.savetxt(out/'cave_footprint.csv',foot,delimiter=',',fmt='%.5f',comments='',
           header='along_m,center_x,center_y,center_z,left_x,left_y,right_x,right_y')
# Surface normals point into the tunnel, including the seam.
along=np.gradient(v,axis=0)
az=np.gradient(v,axis=1)
az[:,0,:]=az[:,-1,:]=(v[:,1]-v[:,-2])/2
norm=np.cross(along,az);norm/=np.linalg.norm(norm,axis=2,keepdims=True)
uv=np.stack([S/3.7,A/(2*np.pi)*4],axis=-1)
nring=len(theta)
a=(np.arange(len(stations)-1)[:,None]*nring+np.arange(nring-1)[None,:]).ravel()
tri=np.concatenate([np.column_stack([a,a+nring,a+1]),np.column_stack([a+1,a+nring,a+nring+1])])
route_rings=v[::10,:-1:6,:].round(4)
(out/'cave_wall_rings.json').write_text(json.dumps({
    'frame':'Gazebo world, meters, Z-up', 'description':'Cross sections sampled from the actual procedural wall collision and render mesh, aligned to the surveyed guide line.',
    'along_m':stations[::10].round(3).tolist(), 'rings':route_rings.tolist()},separators=(',',':'))+'\n')
# Every triangle lies inside the ball through its furthest vertex about its centroid.
# The minimum source-to-centroid distance minus the largest such radius bounds actual separation.
face_vertices=v.reshape(-1,3)[tri]
centroid=face_vertices.mean(axis=1)
max_radius=np.linalg.norm(face_vertices-centroid[:,None,:],axis=2).max()
# Sort by X and search only the slab closer than the best distance to date.
order=np.argsort(centroid[:,0]); cc=centroid[order];cx=cc[:,0]
min_centroid_distance=np.linalg.norm(position[0]-cc,axis=1).min()
for p in position:
    near=cc[np.searchsorted(cx,p[0]-min_centroid_distance):np.searchsorted(cx,p[0]+min_centroid_distance,side='right')]
    if len(near):
        delta=near-p
        min_centroid_distance=min(min_centroid_distance,float(np.sqrt(np.einsum('ij,ij->i',delta,delta).min())))
step=np.linalg.norm(np.diff(position,axis=0),axis=1).max()
hull_radius=np.linalg.norm([.48,.34,.24])/2
metadata['clearance']={'method':'Conservative lower bound from controller samples to all wall triangles, subtracting largest centroid radius, full intersample step, and hull half-diagonal.',
    'min_triangle_centroid_distance_m':float(min_centroid_distance),'largest_triangle_radius_m':float(max_radius),
    'largest_waypoint_step_m':float(step),'hull_bounding_radius_m':float(hull_radius),
    'minimum_planned_hull_clearance_lower_bound_m':float(min_centroid_distance-max_radius-step-hull_radius)}
(out/'cave_survey_stations.json').write_text(json.dumps(metadata,indent=2)+'\n')
def numbers(a,fmt):
    return ' '.join(fmt%float(x) for x in np.asarray(a).ravel())
def src(name,arr,labels):
    arr=arr.reshape(-1,len(labels))
    params=''.join(f'<param name="{k}" type="float"/>' for k in labels)
    return f'<source id="{name}"><float_array id="{name}_array" count="{arr.size}">{numbers(arr,"%.5f")}</float_array><technique_common><accessor source="#{name}_array" count="{len(arr)}" stride="{len(labels)}">{params}</accessor></technique_common></source>'

# Periodic multiscale material with mineral bands, calcite seams and coarse pits.
size=768
def noise(n):
    field=rng.normal(0,1,(n,n)).astype('float32')
    padded=np.pad(field,1,mode='wrap')
    return cv2.resize(padded,((n+2)*size//n,(n+2)*size//n),interpolation=cv2.INTER_CUBIC)[size//n:size//n+size,size//n:size//n+size]
yy,xx=np.mgrid[:size,:size]/size
warp=noise(8)
grain=9*noise(48)+9*noise(96)+6*noise(192)+5*noise(384)
bands=2*np.pi*(4*yy+xx)+.45*warp+.20*noise(24)
limestone=106+19*noise(8)+13*noise(24)+grain-26*np.exp(-abs(np.sin(bands))*7)
seams=np.maximum(0,1-abs(1.4*noise(12)+.18*noise(48))/.065)*24
warm=limestone+seams
texture=np.uint8(np.clip(np.stack([warm*.79+8,warm*.94+7,warm*1.04+6],axis=2),0,255))
cv2.imwrite(str(out/'cave_limestone.png'),texture)
dae=out/'veliko_passage.dae'
dae.write_text(f'''<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1"><asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_images><image id="rock"><init_from>cave_limestone.png</init_from></image></library_images>
<library_effects><effect id="ef"><profile_COMMON><newparam sid="s"><surface type="2D"><init_from>rock</init_from></surface></newparam><newparam sid="sample"><sampler2D><source>s</source><wrap_s>WRAP</wrap_s><wrap_t>WRAP</wrap_t></sampler2D></newparam><technique sid="main"><lambert><ambient><color>.76 .76 .76 1</color></ambient><diffuse><texture texture="sample" texcoord="UV"/></diffuse></lambert></technique></profile_COMMON></effect></library_effects>
<library_materials><material id="rock_mat"><instance_effect url="#ef"/></material></library_materials><library_geometries><geometry id="tunnel"><mesh>
{src('pos',v,'XYZ')}{src('normal',norm,'XYZ')}{src('uv',uv,'ST')}
<vertices id="verts"><input semantic="POSITION" source="#pos"/></vertices><triangles material="rock" count="{len(tri)}"><input semantic="VERTEX" source="#verts" offset="0"/><input semantic="NORMAL" source="#normal" offset="1"/><input semantic="TEXCOORD" source="#uv" offset="2" set="0"/><p>{numbers(np.repeat(tri,3,axis=1),'%d')}</p></triangles></mesh></geometry></library_geometries>
<library_visual_scenes><visual_scene id="scene"><node><instance_geometry url="#tunnel"><bind_material><technique_common><instance_material symbol="rock" target="#rock_mat"><bind_vertex_input semantic="UV" input_semantic="TEXCOORD" input_set="0"/></instance_material></technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#scene"/></scene></COLLADA>''')

# STL has no texture/normal index streams; ODE sees exactly one triangle per source face.
collision=out/'veliko_collision.stl'
stl_dtype=np.dtype([('normal','<f4',(3,)),('points','<f4',(3,3)),('attr','<u2')])
stl=np.zeros(len(tri),dtype=stl_dtype)
stl['points']=face_vertices
facet_normals=np.cross(face_vertices[:,1]-face_vertices[:,0],face_vertices[:,2]-face_vertices[:,0])
stl['normal']=facet_normals/np.maximum(1.e-10,np.linalg.norm(facet_normals,axis=1)[:,None])
with collision.open('wb') as stream:
    stream.write(b'Veliko Okence procedural tunnel around field survey'.ljust(80,b' '))
    stream.write(struct.pack('<I',len(stl)));stream.write(stl.tobytes())

scenario=os.getenv('DVL_SCENARIO','nominal')
water=os.getenv('GAZEBO_WATER','clear')
if scenario not in ('nominal','gap40','fore_aft','port_starboard') or water not in ('clear','murky'):raise ValueError((scenario,water))
fog=(2.,12.) if water=='clear' else (.25,3.4)
blue=root/'vendor/AQUA-SLAM/urdf/bluerov2_noprop.dae'
cams=camera('left','camera/left','.33 .08 0 0 0 0',8,640,360,np.pi/2)
cams+=camera('right','camera/right','.33 -.08 0 0 0 0',8,640,360,np.pi/2,.16)
cams+=camera('observer','observer','-1.45 -.50 .38 0 .12 .28',4,640,360,1.50)
# Direction follows the body. Two spots light the wall independently of distant ambient fill.
lamps=''
for label,y in [('left',.20),('right',-.20)]:
    lamps+=f'<light name="headlight_{label}" type="spot"><pose>.33 {y} 0 0 0 0</pose><diffuse>.95 .94 .87 1</diffuse><direction>1 0 -.04</direction><spot><inner_angle>.47</inner_angle><outer_angle>1.02</outer_angle><falloff>.70</falloff></spot><attenuation><range>11</range><constant>.55</constant><linear>.09</linear><quadratic>.013</quadratic></attenuation><cast_shadows>false</cast_shadows></light>'
overview=camera('site_overview','site_overview','0 0 0 0 0 0',2,960,540,1.4)
world=f'''<sdf version="1.6"><world name="veliko_okence"><gravity>0 0 -9.81</gravity><physics type="ode" name="ode"><max_step_size>.005</max_step_size><real_time_update_rate>200</real_time_update_rate></physics>
<scene><ambient>.48 .53 .54 1</ambient><background>.045 .105 .112 1</background><shadows>false</shadows><fog><type>linear</type><color>.045 .105 .112 1</color><start>{fog[0]}</start><end>{fog[1]}</end><density>.02</density></fog></scene>
<model name="Veliko_Okence"><static>true</static><link name="surveyed_line_procedural_walls"><visual name="limestone">{mesh(dae)}</visual><collision name="passage">{mesh(collision)}</collision></link></model>
<model name="overview"><static>true</static><pose>-1.7 -.93 2.16 0 -.14 .25</pose><link name="camera">{overview}</link></model>
<model name="BlueROV2_survey"><pose>0 0 2 0 0 0</pose><link name="base_link"><gravity>false</gravity><inertial><mass>12</mass><inertia><ixx>.22</ixx><iyy>.32</iyy><izz>.4</izz></inertia></inertial><collision name="envelope"><geometry><box><size>.48 .34 .24</size></box></geometry></collision><visual name="blue">{mesh(blue)}</visual>{lamps}{cams}</link><plugin name="survey" filename="libsurvey_sensors.so"><scenario>{scenario}</scenario><waypoints>{out/'cave_poses.txt'}</waypoints></plugin></model></world></sdf>'''
(out/'survey.world').write_text(world)
print(f'Veliko Okence simulation: {len(tri)} triangles, route one-way station length {dist[5]:.2f} m.')
