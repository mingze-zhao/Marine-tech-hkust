#!/usr/bin/python3
"""Read-only ROS observer. Truth is subscribed here only for display and scoring."""
import json
import time
from collections import defaultdict, deque
from functools import partial
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from pathlib import Path
from threading import RLock

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage, Imu, PointCloud
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock

ROOT=Path(__file__).resolve().parent
lock=RLock()
now=0.
images={}
counts=defaultdict(int)
last={}
paths=defaultdict(lambda:deque(maxlen=1600))
record_paths=defaultdict(list)
beams=[]
evidence={}
records=[]
first=None
clock_start=time.monotonic()

def point(msg):
    p=msg.pose.pose.position
    return [round(v,4) for v in (msg.header.stamp.to_sec(),p.x,p.y,p.z)]

def handle(name,msg):
    global now,beams,evidence,first
    with lock:
        counts[name]+=1
        if name=='clock':
            now=msg.clock.to_sec()
            return
        if hasattr(msg,'header'):
            last[name]=round(msg.header.stamp.to_sec(),4)
        if name in ('left','right','observer','site'):
            images[name]=bytes(msg.data)
        elif isinstance(msg,Odometry):
            q=point(msg)
            if not paths[name] or q[0]-paths[name][-1][0]>=.23:
                paths[name].append(q)
                if first is None or q[0]-first<=140:
                    record_paths[name].append(q)
        elif name=='beams':
            channels={c.name:list(c.values) for c in msg.channels}
            beams=[{'valid':bool(ok),'range':round(r,2) if 0<=r<1000 else None,
                    'speed':round(v,3) if abs(v)<100 else None}
                   for ok,r,v in zip(channels.get('valid',[]),channels.get('range',[]),channels.get('radial_velocity',[]))]
        elif name=='evidence':
            try:evidence=json.loads(msg.data)
            except ValueError:pass
        if name=='truth' and first is None:first=last['truth']
        if name=='left' and first is not None and now-first<140 and (not records or now-records[-1]['time']>=.5):
            records.append({'time':round(now,2),'left':images.get('left'), 'observer':images.get('observer'), 'site':images.get('site'), 'right':images.get('right'),
                            'beams':beams,'counts':dict(counts),'evidence':evidence})
def info():
    return {'time':round(now,2),'counts':dict(counts),'last':dict(last),'beams':beams,
            'paths':{k:list(v) for k,v in paths.items()},'evidence':evidence,'first':first,
            'record_paths':dict(record_paths),'record_times':[r['time'] for r in records],'uptime_s':round(time.monotonic()-clock_start,1)}
class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        path=self.path.split('?')[0]
        assets = {
            '/model': (ROOT/'model.html', 'text/html; charset=utf-8'),
            '/vendor/model-viewer.min.js': (ROOT/'vendor/model-viewer.min.js', 'text/javascript'),
            '/cannon.glb': (ROOT.parent/'data/cannon/Cannon.glb', 'model/gltf-binary'),
        }
        if path in assets:
            source, mime = assets[path]
            if source.is_file():
                self.reply(source.read_bytes(), mime)
            else:
                self.send_error(404)
            return
        with lock:
            if path=='/':
                self.reply((ROOT/'index.html').read_bytes(),'text/html; charset=utf-8');return
            if path=='/state':
                body=json.dumps(info(),allow_nan=False).encode();typ='application/json'
            elif path in ('/left.jpg','/right.jpg','/observer.jpg','/site.jpg'):
                body=images.get(path[1:-4]);typ='image/jpeg'
            elif path.startswith('/capture/'):
                try:
                    _,_,idx,key=path.split('/'); rec=records[int(idx)]
                    if key in ('left','right','observer','site'):body=rec[key];typ='image/jpeg'
                    elif key=='meta':
                        body=json.dumps({k:rec[k] for k in ('time','beams','counts','evidence')}).encode();typ='application/json'
                    else:body=None
                except (IndexError,ValueError):body=None
            else:body=None
        if body:self.reply(body,typ)
        else:self.send_error(404)
    def reply(self,body,typ):
        self.send_response(200);self.send_header('Content-Type',typ);self.send_header('Cache-Control','no-store')
        self.send_header('Content-Length',str(len(body)));self.end_headers()
        try:self.wfile.write(body)
        except (BrokenPipeError,ConnectionResetError):pass
    def log_message(self,*args):pass
if __name__=='__main__':
    rospy.init_node('survey_view')
    streams={'clock':('/clock',Clock),'left':('/camera/left/image_raw/compressed',CompressedImage),
        'right':('/camera/right/image_raw/compressed',CompressedImage),'observer':('/observer/image_raw/compressed',CompressedImage),
        'site':('/site_overview/image_raw/compressed',CompressedImage),'imu':('/imu/data',Imu),'beams':('/dvl/beams',PointCloud),'truth':('/ground_truth/odom',Odometry),
        'discard':('/aqua/estimate/discard',Odometry),'partial':('/aqua/estimate/partial',Odometry),
        'upstream':('/AQUA_SLAM/camera_pose',Odometry),'evidence':('/aqua/estimate/evidence',String)}
    subs=[rospy.Subscriber(topic,kind,partial(handle,name),queue_size=5,buff_size=2**21) for name,(topic,kind) in streams.items()]
    ThreadingHTTPServer(('0.0.0.0',8522),Handler).serve_forever()
