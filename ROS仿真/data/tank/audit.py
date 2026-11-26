"""Inspect one real recording. Preserve message-defined DVL velocity and validity."""
import collections
import hashlib
import json
import math
import sys
from pathlib import Path
import rosbag

bag_path, out = Path(sys.argv[1]), Path(sys.argv[2])
counts = collections.Counter()
beam_masks = collections.Counter()
values = collections.defaultdict(list)
gt = []
preview_saved = False
with rosbag.Bag(str(bag_path)) as bag:
    start, stop = bag.get_start_time(), bag.get_end_time()
    for topic, msg, stamp in bag.read_messages():
        counts[topic] += 1
        if topic == '/dvl/data':
            valid_ids = sorted(b.id for b in msg.beams if b.valid)
            beam_masks[','.join(map(str, valid_ids))] += 1
            for beam in msg.beams:
                if beam.valid and math.isfinite(beam.velocity):
                    values[beam.id].append(beam.velocity)
        elif topic == '/apriltag_slam/GT':
            p = msg.pose.pose.position
            gt.append((p.x, p.y, p.z))
        elif topic == '/camera/left/image_dehazed/compressed' and stamp.to_sec()-start>=7 and not preview_saved:
            (out/'tank_left.jpg').write_bytes(bytes(msg.data))
            preview_saved = True
length = sum(math.dist(a,b) for a,b in zip(gt,gt[1:]))
report = dict(sha256=hashlib.sha256(bag_path.read_bytes()).hexdigest(),duration_s=stop-start,
              message_counts=counts,valid_beam_ids_histogram=beam_masks,
              radial_velocity_m_s={i:dict(n=len(v),min=min(v),max=max(v)) for i,v in values.items()},
              tag_gt_raw_polyline_m=length,
              tag_gt_start_end_distance_m=math.dist(gt[0],gt[-1]))
(out/'tank_sample.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
