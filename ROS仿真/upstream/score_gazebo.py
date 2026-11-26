"""Compare native camera poses with the simulated left optical center at image time."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def load_series(path):
    data = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    data = data[np.isfinite(data).all(axis=1)]
    _, index = np.unique(data[:, 0], return_index=True)
    return data[index]


def score(run, start, end):
    estimate = load_series(run / "poses.csv")
    truth = load_series(run / "ground_truth.csv")
    first = max(start, truth[0, 0])
    last = min(end, truth[-1, 0])
    estimate = estimate[(estimate[:, 0] >= first) & (estimate[:, 0] <= last)]
    if len(estimate) < 2:
        raise ValueError("At least two overlapping camera pose timestamps are required.")
    t = estimate[:, 0]
    world_from_body = Slerp(truth[:, 0], Rotation.from_quat(truth[:, 4:]))(t)
    body_pos = np.column_stack([np.interp(t, truth[:, 0], v) for v in truth[:, 1:4].T])
    camera_pos = body_pos + world_from_body.apply([0.33, 0.08, 0.0])
    body_from_camera = Rotation.from_matrix([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    camera_rot = world_from_body * body_from_camera
    estimated_rot = Rotation.from_quat(estimate[:, 4:])
    align = camera_rot[0] * estimated_rot[0].inv()
    xyz = align.apply(estimate[:, 1:4] - estimate[0, 1:4]) + camera_pos[0]
    position_error = np.linalg.norm(xyz - camera_pos, axis=1)
    orientation_error = np.rad2deg(((align * estimated_rot).inv() * camera_rot).magnitude())
    return {
        "input": "Gazebo /AQUA_SLAM/camera_pose and /ground_truth/odom",
        "association": "linear position interpolation and Slerp of body truth at estimated image time",
        "alignment": "single rigid transform at first estimated left camera pose, fixed metric scale",
        "estimated_timestamps": len(t),
        "first_time_s": float(t[0]),
        "last_time_s": float(t[-1]),
        "maximum_estimate_gap_s": float(np.diff(t).max()),
        "position_rmse_m": float(np.sqrt(np.mean(position_error**2))),
        "orientation_rmse_deg": float(np.sqrt(np.mean(orientation_error**2))),
        "end_position_error_m": float(position_error[-1]),
        "estimated_end_to_end_m": float(np.linalg.norm(xyz[-1] - xyz[0])),
        "truth_end_to_end_m": float(np.linalg.norm(camera_pos[-1] - camera_pos[0])),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--start", type=float, default=float("-inf"))
    parser.add_argument("--end", type=float, default=float("inf"))
    args = parser.parse_args()
    print(json.dumps(score(args.run, args.start, args.end), indent=2))
