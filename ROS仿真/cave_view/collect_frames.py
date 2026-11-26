"""Collect 1 Hz display thumbnails from the untouched reference sensor stream."""
import base64
import json
import sys
from pathlib import Path
import cv2
import numpy as np
import rosbag
topics={'/camera/left/image_raw/compressed':'left','/observer/image_raw/compressed':'observer'}
frames={'left':[],'observer':[]}
with rosbag.Bag(sys.argv[1]) as bag:
    for topic,msg,_ in bag.read_messages(topics=list(topics)):
        key=topics[topic]
        t=msg.header.stamp.to_sec()
        if frames[key] and int(t)<=int(frames[key][-1][0]):
            continue
        raw=cv2.imdecode(np.frombuffer(msg.data,np.uint8),cv2.IMREAD_COLOR)
        preview=cv2.resize(raw,(480,270),interpolation=cv2.INTER_AREA)
        ok,jpeg=cv2.imencode('.jpg',preview,[cv2.IMWRITE_JPEG_QUALITY,78])
        if ok:
            frames[key].append([round(t,4),base64.b64encode(jpeg).decode()])
Path(sys.argv[2]).write_text(json.dumps(frames,separators=(',',':')))
print({k:len(v) for k,v in frames.items()})
