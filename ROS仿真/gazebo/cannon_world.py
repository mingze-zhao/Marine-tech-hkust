"""Gazebo-11 visual and collision conversion of the textured DTU Aqua Cannon GLB."""
import json
import base64
import struct
import sys
from pathlib import Path
import numpy as np
from sdf_parts import camera, mesh
ROOT=Path(__file__).resolve().parents[1]
OUT=Path(sys.argv[1]).resolve();OUT.mkdir(parents=True,exist_ok=True)
source=ROOT/'data/cannon/Cannon.glb'
raw=source.read_bytes()
jlen=struct.unpack_from('<I',raw,12)[0];g=json.loads(raw[20:20+jlen])
b=memoryview(raw)[20+jlen+8:]
buffers=[memoryview(base64.b64decode(item['uri'].split(',',1)[1])) if 'uri' in item else b for item in g['buffers']]
def view(i):
    v=g['bufferViews'][i];start=v.get('byteOffset',0)
    return buffers[v['buffer']][start:start+v['byteLength']]
def acc(i):
    a=g['accessors'][i];dims={'SCALAR':1,'VEC2':2,'VEC3':3}[a['type']]
    dtype={5126:'<f4',5125:'<u4'}[a['componentType']]
    return np.frombuffer(view(a['bufferView']),offset=a.get('byteOffset',0),dtype=dtype,count=a['count']*dims).reshape(-1,dims)
prim=g['meshes'][0]['primitives'][0]
v=acc(prim['attributes']['POSITION']).astype('float64');uv=acc(prim['attributes']['TEXCOORD_0']).copy()
tri=acc(prim['indices']).reshape(-1,3)
(OUT/'cannon_photo.jpg').write_bytes(view(g['images'][0]['bufferView']))
# Convert glTF Y-up to Z-up. Keep one source coordinate unit = one local meter.
v=np.column_stack([v[:,0],-v[:,2],v[:,1]])
center=(v.min(0)+v.max(0))/2
v-=center
ang=1.20
xx=v[:,0]*np.cos(ang)-v[:,1]*np.sin(ang);yy=v[:,0]*np.sin(ang)+v[:,1]*np.cos(ang)
v[:,0]=xx+.50;v[:,1]=yy;v[:,2]+=.65
# Collision is the original measured actual triangle surface, using compact binary STL.
norm=np.cross(v[tri[:,1]]-v[tri[:,0]],v[tri[:,2]]-v[tri[:,0]])
norm/=np.maximum(1e-12,np.linalg.norm(norm,axis=1,keepdims=True))
fmt=np.dtype([('normal','<f4',(3,)),('triangle','<f4',(3,3)),('attribute','<u2')])
stl=np.zeros(len(tri),dtype=fmt);stl['normal']=norm;stl['triangle']=v[tri]
collision=OUT/'cannon_collision.stl'
with collision.open('wb') as f:
    f.write(b'Photogrammetric Cannon, unchanged triangle connectivity'.ljust(80,b' '));f.write(struct.pack('<I',len(stl)));f.write(stl.tobytes())
# Cluster only the display mesh into 8 mm cells, keeping source photo UVs per surviving face corner.
voxel=.008;keys=np.rint(v/voxel).astype('int32')
_,inv=np.unique(keys,axis=0,return_inverse=True);counts=np.bincount(inv)
vsmall=np.column_stack([np.bincount(inv,weights=v[:,k])/counts for k in range(3)])
faces=inv[tri];keep=(faces[:,0]!=faces[:,1])&(faces[:,0]!=faces[:,2])&(faces[:,1]!=faces[:,2])
faces=faces[keep];tri=tri[keep];uv[:,1]=1-uv[:,1]
un,ui=np.unique(tri,return_inverse=True);ui=ui.reshape(-1,3)
dae=OUT/'cannon_visual.dae'
def write_numbers(file,arr,fmt):
    for x in np.array_split(arr.reshape(-1),max(1,arr.size//50000)):
        file.write(' '.join(fmt % val for val in x));file.write(' ')
with dae.open('w') as f:
    f.write('''<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1"><asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_images><image id="photo"><init_from>cannon_photo.jpg</init_from></image></library_images>
<library_effects><effect id="albedo"><profile_COMMON><newparam sid="s"><surface type="2D"><init_from>photo</init_from></surface></newparam><newparam sid="sample"><sampler2D><source>s</source></sampler2D></newparam><technique sid="main"><lambert><ambient><color>0.4 0.4 0.4 1</color></ambient><diffuse><texture texture="sample" texcoord="UV"/></diffuse></lambert></technique></profile_COMMON></effect></library_effects>
<library_materials><material id="surface"><instance_effect url="#albedo"/></material></library_materials><library_geometries><geometry id="cannon"><mesh>''')
    for name,data,stride,fields in [('pos',vsmall,3,'XYZ'),('uv',uv[un],2,'ST')]:
        f.write(f'<source id="{name}"><float_array id="{name}_f" count="{data.size}">')
        write_numbers(f,data,'%.6f')
        f.write(f'</float_array><technique_common><accessor source="#{name}_f" count="{len(data)}" stride="{stride}">')
        for k in fields:f.write(f'<param name="{k}" type="float"/>')
        f.write('</accessor></technique_common></source>')
    f.write(f'<vertices id="verts"><input semantic="POSITION" source="#pos"/></vertices><triangles material="photo_mat" count="{len(faces)}"><input semantic="VERTEX" source="#verts" offset="0"/><input semantic="TEXCOORD" source="#uv" offset="1" set="0"/><p>')
    write_numbers(f,np.stack([faces,ui],axis=-1),'%d')
    f.write('''</p></triangles></mesh></geometry></library_geometries><library_visual_scenes><visual_scene id="scene"><node><instance_geometry url="#cannon"><bind_material><technique_common><instance_material symbol="photo_mat" target="#surface"><bind_vertex_input semantic="UV" input_semantic="TEXCOORD" input_set="0"/></instance_material></technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#scene"/></scene></COLLADA>''')
blue=ROOT/'vendor/AQUA-SLAM/urdf/bluerov2_noprop.dae'
stereo=''.join(camera(k,'camera/'+k,f'.33 {y} 0 0 0 0',8,640,360,np.pi/2,.16 if k=='right' else 0) for k,y in [('left',.08),('right',-.08)])
obs=camera('observer','observer','-1.25 -.58 .32 0 0.05 .45',4,640,360,1.4)
site=camera('site_overview','site_overview','0 0 0 0 0 0',2,960,540,1.15)
world=f'''<sdf version="1.6"><world name="cannon_survey"><gravity>0 0 -9.81</gravity>
<physics type="ode" name="ode"><max_step_size>0.005</max_step_size><real_time_update_rate>200</real_time_update_rate></physics>
<scene><ambient>0.65 0.69 0.70 1</ambient><background>0.07 0.18 0.20 1</background><shadows>false</shadows></scene>
<light type="directional" name="available_light"><diffuse>0.72 0.76 0.75 1</diffuse><direction>-0.25 0.4 -1</direction><cast_shadows>false</cast_shadows></light>
<model name="DTU_Cannon"><static>true</static><link name="scan"><collision name="measured_triangles">{mesh(collision)}</collision><visual name="photo_texture">{mesh(dae)}</visual></link></model>
<model name="overview"><static>true</static><pose>2.65 -2.6 2.5 0 0.47 2.27</pose><link name="camera">{site}</link></model>
<model name="BlueROV2_survey"><pose>0 0 2 0 0.60 0</pose><link name="base_link"><gravity>false</gravity><inertial><mass>12</mass><inertia><ixx>.22</ixx><iyy>.32</iyy><izz>.4</izz></inertia></inertial>
<collision name="envelope"><geometry><box><size>.48 .34 .24</size></box></geometry></collision><visual name="blue">{mesh(blue)}</visual>{stereo}{obs}</link>
<plugin name="survey_sensors" filename="libsurvey_sensors.so"><mission>cannon_station</mission><scenario>nominal</scenario></plugin></model></world></sdf>'''
(OUT/'survey.world').write_text(world)
print('Original collision triangles:',len(stl),'visual triangles:',len(faces),'visual vertices:',len(vsmall),'vertical extent m:',float(np.ptp(v[:,2])),flush=True)
