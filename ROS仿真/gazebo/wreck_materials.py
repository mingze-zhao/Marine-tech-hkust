"""Preserve the original COLLADA geometry, add tiled weathering for Gazebo's renderer.

Gazebo Classic ignores the asset's vertex COLOR channel. World-projected UVs keep the
rust grain density stable across its individual meshes. These textures are synthetic.
"""
import xml.etree.ElementTree as ET
from pathlib import Path
import cv2
import numpy as np

NS='http://www.collada.org/2005/11/COLLADASchema'
ET.register_namespace('',NS)
def tag(name):return '{'+NS+'}'+name
def sub(parent,element,**attrs):return ET.SubElement(parent,tag(element),attrs)


def prepare(source,folder):
    dst=folder/'herkules_visual.dae'
    root=ET.parse(source)
    lib_images=root.find(tag('library_images'))
    if lib_images is None:
        lib_images=ET.Element(tag('library_images'))
        root.getroot().insert(1,lib_images)
    palettes=[([41,57,35],[117,118,74]),([50,51,48],[164,103,60]),
              ([57,47,38],[155,95,57]),([60,68,53],[147,125,86])]
    n=512
    for j,effect in enumerate(root.iter(tag('effect'))):
        rng=np.random.default_rng(5200+j)
        field=np.zeros((n,n),np.float32)
        for size,weight in [(7,.31),(28,.18),(72,.12),(230,.10),(512,.08)]:
            t=rng.normal(size=(size,size)).astype('float32')
            field+=cv2.resize(t,(n,n),interpolation=cv2.INTER_CUBIC)*weight
        f=np.clip(.5+field,0,1)[:,:,None]
        lo,hi=np.array(palettes[j%4]); rgb=(lo*(1-f)+hi*f).astype('uint8')
        fn='weathered_'+str(j)+'.png';cv2.imwrite(str(folder/fn),rgb[:,:,::-1])
        img='surface_image_'+str(j);sub(sub(lib_images,'image',id=img),'init_from').text=fn
        prof=effect.find(tag('profile_COMMON'))
        surf=ET.Element(tag('newparam'),{'sid':img+'_surface'});prof.insert(0,surf)
        sub(sub(surf,'surface',type='2D'),'init_from').text=img
        sam=ET.Element(tag('newparam'),{'sid':img+'_sampler'});prof.insert(1,sam)
        sub(sub(sam,'sampler2D'),'source').text=img+'_surface'
        dif=prof.find('.//'+tag('diffuse'))
        if dif is None:continue
        for ch in list(dif):dif.remove(ch)
        sub(dif,'texture',texture=img+'_sampler',texcoord='SURVEY_UV')
        for prop,value in [('ambient','0.40 0.40 0.40 1'),('specular','0.06 0.06 0.06 1')]:
            elem=prof.find('.//'+tag(prop)+'/'+tag('color'))
            if elem is not None:elem.text=value
    mats={}
    for node in root.iter(tag('node')):
        im=node.find(tag('instance_geometry'));mat=node.find(tag('matrix'))
        if im is not None and mat is not None:
            mats[im.get('url')[1:]]=np.fromstring(mat.text,sep=' ').reshape(4,4)
    for idx,g in enumerate(root.iter(tag('geometry'))):
        mesh=g.find(tag('mesh'));v=mesh.find(tag('vertices'))
        pos=v.find(tag('input')).get('source')[1:]
        src=next(sm for sm in mesh.findall(tag('source')) if sm.get('id')==pos)
        xyz=np.fromstring(src.find(tag('float_array')).text,sep=' ').reshape(-1,3)
        m=mats.get(g.get('id'),np.eye(4)); xyz=xyz@m[:3,:3].T+m[:3,3]
        # Three metric planar projections, selected by triangle normal to minimize stretch.
        uv=np.concatenate([xyz[:,[1,2]],xyz[:,[0,2]],xyz[:,:2]])/2.5
        uid='survey_uv_'+str(idx); aid=uid+'_array'
        src=ET.Element(tag('source'),{'id':uid});mesh.insert(0,src)
        sub(src,'float_array',id=aid,count=str(uv.size)).text=' '.join('%.5f'%n for n in uv.ravel())
        ac=sub(sub(src,'technique_common'),'accessor',source='#'+aid,count=str(len(uv)),stride='2')
        sub(ac,'param',name='S',type='float');sub(ac,'param',name='T',type='float')
        for tr in mesh.findall(tag('triangles')):
            inputs=tr.findall(tag('input'))
            stride=max(int(s.get('offset','0')) for s in inputs)+1
            vi=next(int(s.get('offset','0')) for s in inputs if s.get('semantic')=='VERTEX')
            keep=[]
            for s in inputs:
                if s.get('semantic') in ('VERTEX','NORMAL'):
                    keep.append(int(s.get('offset','0')))
                    s.set('offset',str(len(keep)-1))
                else:
                    tr.remove(s)
            ii=ET.Element(tag('input'),{'semantic':'TEXCOORD','source':'#'+uid,'offset':str(len(keep)),'set':'0'})
            tr.insert(len(tr.findall(tag('input'))),ii)
            for pp in tr.findall(tag('p')):
                indices=np.fromstring(pp.text,sep=' ',dtype=int).reshape(-1,3,stride)
                coords=xyz[indices[:,:,vi]]
                norm=np.cross(coords[:,1]-coords[:,0],coords[:,2]-coords[:,0])
                ui=indices[:,:,vi]+np.abs(norm).argmax(axis=1)[:,None]*len(xyz)
                vals=np.concatenate([indices[:,:,keep],ui[:,:,None]],axis=2)
                pp.text=' '.join(map(str,vals.ravel()))
    for inst in root.iter(tag('instance_material')):
        for old in list(inst):
            if old.tag==tag('bind_vertex_input'):inst.remove(old)
        sub(inst,'bind_vertex_input',semantic='SURVEY_UV',input_semantic='TEXCOORD',input_set='0')
    root.write(dst,encoding='utf-8',xml_declaration=True)
    return dst
