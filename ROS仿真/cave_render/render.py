"""Render the surveyed-route Gazebo surfaces and original vehicle using Blender Cycles."""
import argparse
import json
import math
import random
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import bpy
import numpy as np
from mathutils import Euler, Matrix, Quaternion, Vector

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}
parser=argparse.ArgumentParser()
parser.add_argument('--world',type=Path,required=True)
parser.add_argument('--preview',action='store_true')
parser.add_argument('--view',choices=('both','left','observer'),default='both')
args=parser.parse_args(sys.argv[sys.argv.index('--')+1:])
bpy.ops.wm.read_factory_settings(use_empty=True)
scene=bpy.context.scene
scene.render.engine='CYCLES'
scene.cycles.samples=9 if args.preview else 42
scene.cycles.use_denoising=True
scene.cycles.max_bounces=6;scene.cycles.volume_bounces=1
# Transparent transmission is handled by the water volume, not by grading the final RGB.
scene.world=bpy.data.worlds.new('Unlit submerged passage')
scene.world.color=(.004,.007,.008)
scene.render.resolution_x=672 if args.preview else 1440
scene.render.resolution_y=378 if args.preview else 810
scene.render.resolution_percentage=100
scene.render.image_settings.file_format='JPEG'
scene.render.image_settings.quality=94
scene.view_settings.view_transform='AgX'

def mesh_obj(name,vertices,faces):
    data=bpy.data.meshes.new(name);data.from_pydata(vertices,[],faces);data.update()
    obj=bpy.data.objects.new(name,data);scene.collection.objects.link(obj)
    return obj

def material(name,color,rough=.72,metal=0):
    mat=bpy.data.materials.new(name);mat.diffuse_color=(*color,1);mat.use_nodes=True
    bs=mat.node_tree.nodes['Principled BSDF'];bs.inputs['Base Color'].default_value=(*color,1)
    bs.inputs['Roughness'].default_value=rough;bs.inputs['Metallic'].default_value=metal
    return mat,bs

def nsdata(mesh,sid,n):
    return np.fromstring(mesh.find(f"c:source[@id='{sid}']/c:float_array",NS).text,sep=' ').reshape(-1,n)

def rock_material():
    mat,bs=material('Scanned rock face with sediment bloom',(.22,.21,.18))
    tree=mat.node_tree;nodes=tree.nodes;connect=tree.links.new
    tc=nodes.new('ShaderNodeTexCoord')
    mapped=nodes.new('ShaderNodeVectorMath'); mapped.operation='SCALE';mapped.inputs['Scale'].default_value=1.42
    connect(tc.outputs['UV'],mapped.inputs[0])
    tex={}
    for name,identifier in [('albedo','diff'),('normal','nor_gl'),('rough','rough'),('height','disp')]:
        im=nodes.new('ShaderNodeTexImage');im.image=bpy.data.images.load(str(HERE/'assets'/f'rock_face_{identifier}_2k.jpg'))
        if name!='albedo':im.image.colorspace_settings.name='Non-Color'
        connect(mapped.outputs[0],im.inputs[0]);tex[name]=im.outputs['Color']
    hue=nodes.new('ShaderNodeHueSaturation');hue.inputs['Saturation'].default_value=.71;hue.inputs['Value'].default_value=1.6;connect(tex['albedo'],hue.inputs['Color'])
    # Irregular, interrupted bedding follows a shallow geological dip in world space.
    geo=nodes.new('ShaderNodeNewGeometry')
    strata=nodes.new('ShaderNodeVectorMath');strata.operation='DOT_PRODUCT';strata.inputs[1].default_value=(.28,-.14,1)
    connect(geo.outputs['Position'],strata.inputs[0])
    noise=nodes.new('ShaderNodeTexNoise');noise.inputs['Scale'].default_value=1.9;noise.inputs['Detail'].default_value=3.8
    connect(geo.outputs['Position'],noise.inputs['Vector'])
    def mathnode(op,a,b=None):
        q=nodes.new('ShaderNodeMath');q.operation=op
        for socket,value in zip(q.inputs,[a,b]):
            if value is None:continue
            if isinstance(value,(float,int)):socket.default_value=value
            else:connect(value,socket)
        return q.outputs[0]
    wave=mathnode('ADD',strata.outputs['Value'],mathnode('MULTIPLY',noise.outputs['Fac'],.41))
    crack=mathnode('ABSOLUTE',mathnode('SINE',mathnode('MULTIPLY',wave,16.)))
    shade=nodes.new('ShaderNodeValToRGB');shade.color_ramp.elements[0].color=(.27,.25,.21,1);shade.color_ramp.elements[1].position=.15
    connect(crack,shade.inputs[0])
    mix=nodes.new('ShaderNodeMixRGB');mix.blend_type='MULTIPLY';mix.inputs[0].default_value=.5
    connect(hue.outputs[0],mix.inputs[1]);connect(shade.outputs[0],mix.inputs[2])
    connect(mix.outputs[0],bs.inputs['Base Color']);connect(tex['rough'],bs.inputs['Roughness'])
    norm=nodes.new('ShaderNodeNormalMap');norm.inputs['Strength'].default_value=1.0;connect(tex['normal'],norm.inputs['Color'])
    bump=nodes.new('ShaderNodeBump');bump.inputs['Strength'].default_value=.68;bump.inputs['Distance'].default_value=.065
    connect(tex['height'],bump.inputs['Height']);connect(norm.outputs['Normal'],bump.inputs['Normal']);connect(bump.outputs['Normal'],bs.inputs['Normal'])
    return mat

cave=ET.parse(args.world/'veliko_passage.dae').find('.//c:geometry/c:mesh',NS)
positions=nsdata(cave,'pos',3)
uv=nsdata(cave,'uv',2)
tri=np.fromstring(cave.find('c:triangles/c:p',NS).text,sep=' ',dtype=int).reshape(-1,3,3)
tunnel=mesh_obj('Gazebo cave surface',positions,tri[:,:,0])
ul=tunnel.data.uv_layers.new(name='Gazebo UV');ul.data.foreach_set('uv',np.asarray(uv[tri[:,:,2]].ravel(),dtype='float32'))
tunnel.data.polygons.foreach_set('use_smooth',np.ones(len(tri),dtype=bool))
stone=rock_material(); tunnel.data.materials.append(stone)
# Optical-only fine relief. The reference Gazebo collision surfaces remain in world coordinates.
sub=tunnel.modifiers.new('Fine texture tessellation','SUBSURF');sub.subdivision_type='SIMPLE';sub.levels=1;sub.render_levels=1
height_img=bpy.data.images.get('rock_face_disp_2k.jpg')
height_map=bpy.data.textures.new('Scanned microrelief','IMAGE');height_map.image=height_img
relief=tunnel.modifiers.new('Centimetre-scale render relief','DISPLACE');relief.texture=height_map;relief.texture_coords='UV';relief.strength=.042;relief.mid_level=.5

def add_rubble():
    # Render-only representative sediment fragments rest on the bottom of each local ring.
    rng=random.Random(5220)
    rings=positions.reshape(-1,73,3)
    mats=[material('Limestone fragment '+str(i),c)[0] for i,c in enumerate([(.19,.17,.12),(.12,.13,.12),(.23,.20,.16)])]
    for i in range(470):
        ring=rng.randrange(2,len(rings)-2);j=rng.randrange(47,64)
        anchor=rings[ring,j]*.68+rings[ring+1,j]*.32
        rad=rng.uniform(.018,.092)*(1.8 if i%13==0 else 1)
        bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=1,radius=1,location=tuple(anchor))
        obj=bpy.context.object;obj.name='Sediment fragment';obj.scale=(rad,rad*rng.uniform(.48,.95),rad*rng.uniform(.22,.6))
        obj.rotation_euler[2]=rng.uniform(0,math.tau)
        for v in obj.data.vertices:v.co*=rng.uniform(.78,1.22)
        obj.data.materials.append(mats[i%len(mats)])
add_rubble()

def vehicle():
    doc=ET.parse(ROOT/'vendor/AQUA-SLAM/urdf/bluerov2_noprop.dae'); shell=bpy.data.objects.new('Original BlueROV2 assembly',None);scene.collection.objects.link(shell)
    mats={}
    for effect in doc.findall('.//c:library_effects/c:effect',NS):
        relative=np.fromstring(effect.find('.//c:diffuse/c:color',NS).text,sep=' ')[:3]
        id=effect.get('id').split('-')[0]+'-material'
        # Keep author's part colors. Slightly lower display albedo for polymer.
        mats[id]=material(id,tuple(relative*.76),.37 if relative.max()>.45 else .57,.18 if abs(relative[0]-relative[2])<.04 else .04)[0]
    geos={}
    for geo in doc.findall('.//c:library_geometries/c:geometry',NS):
        mesh=geo.find('c:mesh',NS);vid=mesh.find('c:vertices/c:input',NS).get('source')[1:]
        verts=nsdata(mesh,vid,3);tris=[];slots=[]
        for t in mesh.findall('c:triangles',NS):
            inputs=t.findall('c:input',NS);stride=max(int(v.get('offset',0)) for v in inputs)+1;vi=next(int(v.get('offset',0)) for v in inputs if v.get('semantic')=='VERTEX')
            fs=np.fromstring(t.find('c:p',NS).text,sep=' ',dtype=int).reshape(-1,3,stride)[:,:,vi]
            tris.extend(fs);slots.extend([t.get('material')]*len(fs))
        if not tris:continue
        obj=mesh_obj(geo.get('id'),verts,tris);meshdata=obj.data
        names=list(dict.fromkeys(slots))
        for name in names:meshdata.materials.append(mats[name])
        meshdata.polygons.foreach_set('material_index',np.array([names.index(v) for v in slots],dtype='int32'))
        meshdata.polygons.foreach_set('use_smooth',np.ones(len(tris),dtype=bool))
        geos[geo.get('id')]=meshdata
        bpy.data.objects.remove(obj,do_unlink=True)
    def add(node,parent_mtx):
        loc=node.find('c:matrix',NS);mtx=parent_mtx if loc is None else parent_mtx@Matrix(np.fromstring(loc.text,sep=' ').reshape(4,4))
        for inst in node.findall('c:instance_geometry',NS):
            key=inst.get('url')[1:]
            if key in geos:
                ob=bpy.data.objects.new(node.get('name',key),geos[key]);scene.collection.objects.link(ob);ob.parent=shell;ob.matrix_parent_inverse=Matrix.Identity(4);ob.matrix_basis=mtx
        for child in node.findall('c:node',NS):add(child,mtx)
    for n in doc.findall('.//c:visual_scene/c:node',NS):add(n,Matrix.Identity(4))
    return shell

asset=vehicle()
truth=json.loads((HERE/'camera_poses.json').read_text())['left']
x,y,z,w=truth['body_quaternion_xyzw'];orientation=Quaternion((w,x,y,z))
origin=Vector(truth['body_position_m'])
asset.location=origin;asset.rotation_mode='QUATERNION';asset.rotation_quaternion=orientation
def point(v):return origin+orientation@Vector(v)
def direction(v):return orientation@Vector(v)
def lamp(name,loc,aim,energy,col,angle=88,size=.12,blend=.72):
    light=bpy.data.lights.new(name,'SPOT');light.energy=energy;light.color=col;light.spot_size=math.radians(angle)
    light.spot_blend=blend;light.shadow_soft_size=size
    ob=bpy.data.objects.new(name,light);scene.collection.objects.link(ob);ob.location=point(loc);ob.rotation_euler=direction(aim).to_track_quat('-Z','Y').to_euler()
    return ob
lamp('Port vehicle flood',(.315,.21,.06),(1,.46,-.20),490,(1,.90,.74),70,.055)
lamp('Starboard vehicle flood',(.315,-.21,.06),(1,-.11,-.015),255,(.83,.94,1),57,.055)
# Visible housings join the lamps to the frame at their modelled extrinsics.
housing=material('ROV floodlight housings',(.019,.025,.029),.42,.52)[0]
mount=material('Lamp mount alloy',(.19,.21,.20),.38,.72)[0]
lens,bd=material('Floodlight lenses',(.85,.90,.88),.13)
bd.inputs['Emission Color'].default_value=(1,.94,.79,1);bd.inputs['Emission Strength'].default_value=6
def rod(name,a,b,r,mat):
    a=point(a);b=point(b);d=b-a
    bpy.ops.mesh.primitive_cylinder_add(vertices=20,radius=r,depth=d.length,location=(a+b)/2)
    o=bpy.context.object;o.name=name;o.rotation_euler=d.to_track_quat('Z','Y').to_euler();o.data.materials.append(mat)
for sign in (-1,1):
    rod('Mount strut',(.16,.14*sign,.045),(.255,.21*sign,.06),.008,mount)
    rod('Waterproof floodlight body',(.24,.21*sign,.06),(.302,.21*sign,.06),.025,housing)
    rod('Glass lens',(.302,.21*sign,.06),(.304,.21*sign,.06),.021,lens)
third=lamp('Observer camera off-axis fill',(-1.25,-.62,.45),(1,.40,-.12),110,(.68,.88,1),100,.27)
# Keep pale, fine suspended particles rare near the optical axis.
rng=random.Random(6823)
particles=[]
for i in range(2600):
    dx=rng.uniform(-2.,8.5);dy=rng.uniform(-2.9,2.9);dz=rng.uniform(-1.65,1.65);p=point((dx,dy,dz))
    # Sub-millimeter particles near either lens formerly resolved as bright hard facets.
    if min((p-point((.33,.08,0))).length,(p-point((-1.45,-.50,.38))).length)<.95:
        continue
    rad=rng.uniform(.00028,.0014)
    particles.extend([tuple(p+Vector(v)*rad) for v in [(-1,0,-.35),(1,0,-.35),(0,-.4,1),(0,.55,0)]])
part=mesh_obj('Fine suspended sediment',particles,[(i+a,i+b,i+c) for i in range(0,len(particles),4) for a,b,c in [(0,1,2),(0,2,3),(1,3,2),(0,3,1)]])
part.data.materials.append(material('Mineral fines',(.23,.28,.24))[0])

bpy.ops.mesh.primitive_cube_add(size=2,location=(9,-6,5))
water=bpy.context.object;water.name='Participating water';water.scale=(25,26,15)
wm=bpy.data.materials.new('Water with wavelength-dependent attenuation');wm.use_nodes=True
nd=wm.node_tree.nodes;link=wm.node_tree.links.new;out=nd.get('Material Output');nd.remove(nd.get('Principled BSDF'))
sc=nd.new('ShaderNodeVolumeScatter');sc.inputs['Density'].default_value=.018;sc.inputs['Color'].default_value=(.60,.87,.92,1);sc.inputs['Anisotropy'].default_value=.46
ab=nd.new('ShaderNodeVolumeAbsorption');ab.inputs['Density'].default_value=.135;ab.inputs['Color'].default_value=(.14,.67,.76,1)
add=nd.new('ShaderNodeAddShader');link(sc.outputs[0],add.inputs[0]);link(ab.outputs[0],add.inputs[1]);link(add.outputs[0],out.inputs['Volume']);water.data.materials.append(wm)

cam=bpy.data.cameras.new('Survey camera');camera=bpy.data.objects.new('Camera',cam);scene.collection.objects.link(camera);scene.camera=camera
cam.sensor_fit='HORIZONTAL';cam.sensor_width=36;cam.clip_start=.035;cam.clip_end=70
optical=Matrix(((0,0,-1),(-1,0,0),(0,1,0))).to_quaternion()
for name,loc,pitch,yaw,hfov in [('left',(.33,.08,0),0.,0.,math.pi/2),('observer',(-1.45,-.50,.38),.12,.28,1.5)]:
    if args.view!='both' and name!=args.view:continue
    camera.location=point(loc);camera.rotation_mode='QUATERNION';camera.rotation_quaternion=orientation@Euler((0,pitch,yaw),'XYZ').to_quaternion()@optical
    cam.dof.use_dof=True;cam.dof.aperture_fstop=7.1
    cam.dof.focus_distance=2.6 if name=='left' else 1.6
    cam.lens=18/math.tan(hfov/2);third.hide_render=name!='observer'
    scene.render.filepath=str(HERE/(('preview_' if args.preview else 'blender_')+name+'.jpg'))
    bpy.ops.render.render(write_still=True)
    print('Rendered',name,scene.render.filepath,flush=True)
