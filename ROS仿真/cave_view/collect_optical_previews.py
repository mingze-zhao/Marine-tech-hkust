"""Collect the actual degraded left pixels immediately before stereo odometry."""
import argparse
import base64
import csv
import hashlib
import json
import sys
import tempfile
from pathlib import Path
from unittest.mock import patch

import cv2 as cv
import numpy as np
import rosbag

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "estimator"))
import paired_comparison as paired


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def collect(path, out):
    cv.setNumThreads(1)
    run = path.parent
    evidence = json.loads((run / "evidence.json").read_text())
    bag_digest = sha256(path)
    if bag_digest != evidence["bag_sha256"]:
        raise ValueError("Input bag differs from scored experiment")
    _, _, info, pairs = paired.load(path)
    with (run / "paired_vo.csv").open() as f:
        vo_rows = [row for row in csv.DictReader(f) if row["scene"] == "degraded"]
    if [float(r["t_s"]) for r in vo_rows] != [t for t, _, _ in pairs]:
        raise ValueError("Stereo pair timestamps differ from stored odometry input")
    capture, details, sample_seconds = [], [], set()
    full_left, full_right = hashlib.sha256(), hashlib.sha256()
    state = dict(calls=0, window_pairs=0)

    def inspect_pixels(_camera, stamp, left, right):
        # image_inputs owns both decoding and noise generation. Its order is
        # reference then degraded at a given stamp. Intercept the downstream
        # consumer only; the original stereo arrays have already been produced.
        k, scene = divmod(state["calls"], 2)
        state["calls"] += 1
        t, msg_l, msg_r = pairs[k]
        if t != stamp or left.shape != (360, 640) or right.shape != (360, 640):
            raise ValueError("Unexpected input timestamp or camera resolution")
        if scene == 1 and paired.window(stamp):
            state["window_pairs"] += 1
            full_left.update(left.tobytes())
            full_right.update(right.tobytes())
            second = int(stamp)
            if second not in sample_seconds:
                thumb = cv.resize(left, (480, 270), interpolation=cv.INTER_AREA)
                ok, jpeg = cv.imencode(".jpg", thumb, [cv.IMWRITE_JPEG_QUALITY, 78])
                if not ok:
                    raise ValueError("Thumbnail encoding failed")
                capture.append([stamp, base64.b64encode(jpeg).decode("ascii")])
                details.append(dict(left_stamp_ns=msg_l.header.stamp.to_nsec(),
                                    right_stamp_ns=msg_r.header.stamp.to_nsec(),
                                    input_left_sha256=hashlib.sha256(left.tobytes()).hexdigest(),
                                    accepted=int(vo_rows[k]["accepted"]), inliers=int(vo_rows[k]["inliers"])))
                sample_seconds.add(second)
        # The original helper records odometry diagnostics to its own output
        # directory. Its temporary outputs are unused here.
        return None, dict(accepted=False, inliers=0, depth_tracks=0, reason="pixel_capture")

    with tempfile.TemporaryDirectory() as tmp:
        with patch.object(paired.Stereo, "measure", inspect_pixels):
            paired.image_inputs(pairs, info, Path(tmp))
        reference_file = run / "paired_camera_60s.jpg"
        checkpoint = sha256(Path(tmp) / reference_file.name)
        if checkpoint != sha256(reference_file):
            raise ValueError("Full-resolution diagnostic differs from archived experiment")
    if state["calls"] != 2*len(pairs) or state["window_pairs"] != evidence["visual_window"]["degraded"]["total"]:
        raise ValueError("Source window or callback order changed")
    with rosbag.Bag(str(path)) as bag:
        camera_counts = {eye: bag.get_message_count(["/camera/"+eye+"/image_raw/compressed"])
                         for eye in ("left", "right")}
    all_seconds = set(range(int(paired.START), int(paired.STOP)))
    metadata = dict(
        source_bag=path.name, bag_sha256=bag_digest,
        source_code="estimator/paired_comparison.py: load(), image_inputs()",
        source_code_sha256=sha256(ROOT / "estimator" / "paired_comparison.py"),
        method="Apply the scored preprocessing to every paired frame in original order. "
               "Both gray eyes at 640x360, Gaussian sigma=2.4 px, intensity=103+0.09*(blur-103), "
               "independent N(0,2.5^2) noises drawn left then right with numpy RandomState(5220), "
               "clip [0,255] then uint8. No extra enhancement.",
        preview_method="First paired degraded left input within each populated integer second of [45,85). "
                       "Resize after degradation with INTER_AREA to 480x270; grayscale JPEG quality 78.",
        colour_space="estimator grayscale", window_half_open_s=[paired.START, paired.STOP],
        original_wh=[640,360], preview_wh=[480,270],
        raw_compressed_message_counts=camera_counts, matched_stereo_pairs=len(pairs),
        times_match_archived_vo=True, pairs_in_window=state["window_pairs"],
        preview_count=len(capture), missing_integer_seconds=sorted(all_seconds-sample_seconds),
        opencv_version=cv.__version__, numpy_version=np.__version__,
        left_input_window_sha256=full_left.hexdigest(), right_input_window_sha256=full_right.hexdigest(),
        checkpoint_file="paired_camera_60s.jpg", checkpoint_sha256=checkpoint, checkpoint_jpeg_byte_identical=True,
        checkpoint_stamp_s=next(t for t, _, _ in pairs if t>=60 and paired.window(t)),
        per_preview=details)
    out.write_text(json.dumps(dict(metadata=metadata, left=capture), separators=(",", ":"))+"\n")
    print(json.dumps({k:metadata[k] for k in ("raw_compressed_message_counts", "matched_stereo_pairs",
                    "pairs_in_window","preview_count","missing_integer_seconds","checkpoint_stamp_s",
                    "checkpoint_jpeg_byte_identical","checkpoint_sha256")}, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    collect(args.bag, args.output)
