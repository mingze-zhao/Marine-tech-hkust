"""Package scored ROS replay tracks, scene cameras and fault samples for offline playback."""
import base64
import csv
import gzip
import json
import math
import shutil
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
MATRIX = HERE.parent
ROS = MATRIX.parent.parent
PUBLIC = ROS / "cave_view" / "published"
KEY = ("scene", "case", "level", "seed", "method")
LABELS = {
    "nominal": "全部传感器正常",
    "camera_off": "双目中断",
    "dvl_off": "DVL 中断",
    "imu_off": "IMU 中断",
    "camera_dvl_off": "双目和 DVL 同时中断",
    "camera_imu_off": "双目和 IMU 同时中断",
    "dvl_imu_off": "DVL 和 IMU 同时中断",
    "all_off": "三个传感器同时中断",
    "read_noise": "双目读出噪声",
    "visibility": "水下能见度下降",
    "dvl_white": "DVL 声束径向白噪声",
    "imu_white": "IMU 白噪声",
    "imu_bias": "IMU 固定零偏",
    "fore_aft": "仅保留前后两束",
    "port_starboard": "仅保留左右两束",
    "visibility_fore_aft": "能见度下降 + 仅保留前后两束",
    "visibility_port_starboard": "能见度下降 + 仅保留左右两束",
    "visibility_imu_white": "能见度下降 + IMU 白噪声",
    "dvl_white_imu_white": "DVL 白噪声 + IMU 白噪声",
    "dvl_off_imu_bias": "DVL 中断 + IMU 零偏",
}


def metric(row, key):
    value = row[key]
    return float(value) if value and math.isfinite(float(value)) else None


def load_tracks():
    groups = defaultdict(list)
    with gzip.open(MATRIX / "trajectories.csv.gz", "rt") as handle:
        for row in csv.DictReader(handle):
            groups[tuple(row[k] for k in KEY)].append(
                [round(float(row[k]), 4) for k in ("time_s", "x_m", "y_m", "z_m")]
            )
    tracks, indices, unique = [], {}, {}
    for key, path in groups.items():
        if any(later[0] <= earlier[0] for earlier, later in zip(path, path[1:])):
            raise ValueError(f"Unordered trajectory: {key}")
        content = json.dumps(path, separators=(",", ":"), allow_nan=False)
        if content not in unique:
            unique[content] = len(tracks)
            tracks.append(path)
        indices[key] = unique[content]
    return tracks, indices


def scene_data(scene, title, camera, indices):
    frames = json.loads((ROS / "results" / f"{scene}_previews.json").read_text())[camera]
    folder = MATRIX / "vision" / scene
    stamp = json.loads((folder / "sample.json").read_text())["left_stamp_s"]
    samples = {
        photo.stem.removesuffix("_5220"): {
            "t": stamp, "img": base64.b64encode(photo.read_bytes()).decode("ascii")
        }
        for photo in sorted(folder.glob("*.jpg"))
    }
    if not frames or "nominal" not in samples:
        raise ValueError(f"Missing camera records for {scene}")
    return {
        "label": title, "truth": indices[(scene, "truth", "none", "", "truth")],
        "frames": frames, "cameraLabel": "外部跟随相机" if camera == "observer" else "机载左目原始记录",
        "samples": samples,
    }


def main():
    tracks, indices = load_tracks()
    runs = []
    with (MATRIX / "scores.csv").open() as handle:
        for row in csv.DictReader(handle):
            key = tuple(row[k] for k in KEY)
            runs.append({
                **dict(zip(KEY, key)), "track": indices[key],
                "rmse": metric(row, "position_rmse_m"), "coverage": metric(row, "output_coverage"),
                "outage": metric(row, "longest_output_outage_s"),
            })
    if set(LABELS) != {r["case"] for r in runs} or len(indices) != len(runs) + 2:
        raise ValueError("Scored runs and trajectory inventory disagree")
    data = {
        "scenes": {
            "cave": scene_data("cave", "Veliko Okence 洞穴", "observer", indices),
            "wreck": scene_data("wreck", "Herkules 沉船", "left", indices),
        },
        "labels": LABELS, "tracks": tracks, "runs": runs, "clip": "cave-double-loss.mp4",
    }
    payload = json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode()
    packed = base64.b64encode(gzip.compress(payload, compresslevel=6, mtime=0)).decode()
    template = (HERE / "replay.html").read_text()
    if template.count("__PAYLOAD__") != 1:
        raise ValueError("Expected a single data placeholder in template")
    PUBLIC.mkdir(parents=True, exist_ok=True)
    target = PUBLIC / "faults.html"
    temp = target.with_suffix(".html.tmp")
    temp.write_text(template.replace("__PAYLOAD__", packed))
    temp.replace(target)
    shutil.copyfile(HERE / "洞穴双传感器中断.mp4", PUBLIC / data["clip"])
    print(f"{target.name}: {len(runs)} scored runs, {len(tracks)} distinct tracks, {target.stat().st_size} bytes")


if __name__ == "__main__":
    main()
