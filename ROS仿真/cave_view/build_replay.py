"""Build an offline, standalone interactive replay from the scored ROS messages."""
import base64
import csv
import json
import math
from collections import defaultdict
from pathlib import Path

here = Path(__file__).resolve().parent
root = here.parent
source = root/'estimator/cave_comparison'
tracks = defaultdict(lambda: defaultdict(list))
with (source/'xy_paths.csv').open() as f:
    for row in csv.DictReader(f):
        tracks[row['case']][row['method']].append([round(float(row[key]),4) for key in ('sim_time_s','x_m','y_m','z_m')])
stats = {}
with (source/'fault_scores.csv').open() as f:
    for row in csv.DictReader(f):
        if row['method'] == 'partial':
            def number(k):
                try:
                    v = float(row[k])
                    return v if math.isfinite(v) else None
                except (TypeError,ValueError):
                    return None
            stats[row['case']]={k:number(k) for k in ('output_coverage','position_rmse_m','longest_output_outage_s')}
station_file=root/'results/cave_survey_stations.json'
stations=[[0,*row['xyz_m']] for row in json.loads(station_file.read_text())['stations'] if row['id']<=5]
frames=defaultdict(list)
for camera in ('left','observer'):
    for path in sorted((source/'frames').glob(camera+'_*.jpg')):
        frames[camera].append([float(path.stem.split('_')[-1]),base64.b64encode(path.read_bytes()).decode()])
previews=root/'results/cave_previews.json'
if previews.exists():
    frames=json.loads(previews.read_text())
rings=json.loads((root/'results/cave_wall_rings.json').read_text())['rings']
assert len(stats)==len(tracks)-1 and len(stations)>1 and frames['left'] and frames['observer']
optical=json.loads((root/'results/cave_optical_previews.json').read_text())
frames['left_degraded']=optical['left']
render=root/'cave_render'
def image_uri(path):
    return 'data:image/jpeg;base64,'+base64.b64encode(path.read_bytes()).decode('ascii')

scenes={
    'hero': dict(src=image_uri(render/'blender_observer.jpg'),
                 caption='跟随相机 · 65.145 s · 取自 Gazebo 真值位姿的 Blender 重渲染。'),
    'left': dict(src=image_uri(render/'blender_left.jpg'),
                 caption='机载左目 · 65.145 s · 同一洞道网格、相机位置与视场。'),
    'original': dict(src=image_uri(render/'gazebo_left.jpg')),
}
cutaway=json.loads((here/'cutaway-mesh.json').read_text())
data=dict(scenes=scenes,cutaway=cutaway,rings=rings,paths=tracks,stats=stats,stations=stations,frames=frames)
field=root/'data/cave_field'
for key,path in [('fieldPlot',field/'field_survey.png'),('fieldImage',field/'camera_samples/frame_006927.png')]:
    data[key]=base64.b64encode(path.read_bytes()).decode()
out=here/'published'
out.mkdir(exist_ok=True)
template=(here/'replay.html').read_text().replace('__CUTAWAY_JS__',(here/'cutaway.js').read_text())
output=out/'index.html'
temp=output.with_suffix('.tmp')
temp.write_text(template.replace('__REPLAY_DATA__',json.dumps(data,separators=(',',':'),allow_nan=False)))
temp.replace(output)
print('Saved offline replay',len(stats),'conditions;',len(stations),'survey stations;',sum(map(len,frames.values())),'camera previews')
