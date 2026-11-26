"""Pack the Gazebo cave surface around survey stations S0–S5 for offline map drawing."""
import argparse
import base64
import csv
import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from PIL import Image


def pack(values, dtype):
    return base64.b64encode(np.ascontiguousarray(values, dtype=dtype).tobytes()).decode('ascii')


def build(world, material):
    dae = world/'veliko_passage.dae'
    root = ET.parse(dae)
    def values(name, columns):
        return np.fromstring(root.find(f'.//{{*}}float_array[@id="{name}_array"]').text,
                             sep=' ').reshape(-1, columns)
    uv = values('uv', 2)
    footprint = list(csv.DictReader((world/'cave_footprint.csv').open()))
    ring_count = len(footprint)
    columns = len(uv)//ring_count
    positions = values('pos', 3).reshape(ring_count, columns, 3)
    normals = values('normal', 3).reshape(ring_count, columns, 3)
    # The DAE duplicates the circumference endpoint for the texture seam.
    assert np.allclose(positions[:, 0], positions[:, -1], atol=2e-5)
    shape = root.find('.//{*}triangles')
    assert int(shape.get('count')) == 2*(ring_count-1)*(columns-1)
    along = np.array([float(f['along_m']) for f in footprint])
    keep = (along>=-1.6)&(along<=24.6)
    points = positions[keep, :-1]
    centers = np.array([[float(r['center_'+k]) for k in 'xyz'] for r in footprint])[keep]
    n = normals[keep, :-1]
    first_uv = uv.reshape(ring_count, columns, 2)[keep, 0, 0]
    # Warm bedding and fine surface relief are visual styling for the map. Coordinates
    # and normals remain those of the source wall at millimetre/int8 precision.
    tex = np.asarray(Image.open(material/'rock_face_diff_2k.jpg').convert('L')
                     .resize((192,192),Image.Resampling.LANCZOS),dtype=float)
    relief = np.asarray(Image.open(material/'rock_face_disp_2k.jpg').convert('L')
                        .resize((192,192),Image.Resampling.LANCZOS),dtype=float)
    factor = .6*tex+.35*relief+1.7*(np.roll(relief,2,axis=0)-relief)
    low, high = np.percentile(factor,[1,99])
    texture = np.clip((factor-low)*255/(high-low),0,255).astype(np.uint8)
    # World-space support vertices provide rotation-stable framing, including end faces.
    golden = np.pi*(3-np.sqrt(5))
    step = np.arange(288)
    z = 1 - (step+.5)*2/len(step)
    radius = np.sqrt(1-z*z)
    directions = np.c_[radius*np.cos(step*golden), radius*np.sin(step*golden), z]
    flat = points.reshape(-1,3)
    extreme_ids = np.unique((flat @ directions.T).argmax(axis=0))
    extremes = [[0,*p.round(3).tolist()] for p in flat[extreme_ids]]
    return dict(rows=points.shape[0],columns=points.shape[1],
                positions=pack(np.rint(points*1000),'<i2'),
                centers=pack(np.rint(centers*1000),'<i2'),
                normals=pack(np.rint(n*127),'i1'),
                u=first_uv.round(5).tolist(),
                texture=pack(texture,'u1'),texSize=len(texture),bounds=extremes,
                source_sha256=hashlib.sha256(dae.read_bytes()).hexdigest(),
                material='Poly Haven Rock Face, CC0; map shading only')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('gazebo_world_directory',type=Path)
    here=Path(__file__).resolve().parent
    parser.add_argument('--material',type=Path,default=here.parent/'cave_render/assets')
    parser.add_argument('--out',type=Path,default=here/'cutaway-mesh.json')
    args=parser.parse_args()
    out=build(args.gazebo_world_directory,args.material)
    args.out.write_text(json.dumps(out,separators=(',',':'))+'\n')
    print(f'{out["rows"]} rings, {out["columns"]} vertices per ring, {args.out.stat().st_size:,} bytes')
