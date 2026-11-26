"""Check published scores and 5 Hz trajectories against thresholds and archived runs."""
import csv
import gzip
import hashlib
import json
from collections import Counter, defaultdict
from math import isclose, isfinite
from pathlib import Path

BASE = Path(__file__).resolve().parent
SCENES = {
    "cave": (BASE.parent / "cave_comparison", "cave_nominal.bag"),
    "wreck": (BASE.parent / "comparison", "nominal.bag"),
}
STAGES = (
    ("nominal", "none", "", "nominal"),
    ("camera_off", "none", "", "camera_off"),
    ("dvl_off", "none", "", "dvl_off"),
    ("imu_off", "none", "", "imu_off"),
    ("camera_dvl_off", "none", "", "camera_and_dvl_off"),
    ("imu_bias", "mid", "", "imu_bias"),
    ("dvl_off_imu_bias", "mid", "", "dvl_off_and_imu_bias"),
    ("visibility_port_starboard", "high", "5220", "degraded_camera_and_two_lateral_beams"),
)
IDX = ("scene", "case", "level", "seed", "method")
NO_IMU = {"imu_off", "dvl_imu_off", "camera_imu_off", "all_off"}
DIR_SCORES = ["forward_velocity_rmse_m_s", "left_velocity_rmse_m_s", "up_velocity_rmse_m_s"]


def key(row):
    return tuple(row[k] for k in IDX)


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main():
    with (BASE / "scores.csv").open() as stream:
        records = list(csv.DictReader(stream))
    table = {key(row): row for row in records}
    assert len(records) == len(table) == 352
    method_counts = Counter((row["scene"], row["method"]) for row in records)
    assert set(method_counts) == {(s, m) for s in SCENES for m in ("discard", "partial")}
    assert set(method_counts.values()) == {88}
    for row in records:
        zero = row["case"] in NO_IMU
        assert float(row["output_coverage"]) == (0 if zero else 1)
        assert float(row["longest_output_outage_s"]) == (40 if zero else 0)
        assert int(row["published_pose_ticks"]) == (0 if zero else int(row["scheduled_pose_ticks"]))
        assert 85 <= float(row["first_restored_pose_time_s"]) < 85.025
        assert isfinite(float(row["first_restored_pose_error_m"]))
        for name in ["position_rmse_m", "attitude_rmse_deg", "last_available_pose_error_m"] + DIR_SCORES:
            assert row[name] == "" if zero else isfinite(float(row[name]))

    n_anchors = 0
    max_delta = 0
    hashes = {}
    for scene, (directory, bag) in SCENES.items():
        hashes[scene] = sha256(directory / bag)
        with (directory / "fault_scores.csv").open() as stream:
            archived = {(r.get("fault", r.get("case")), r["method"]): r for r in csv.DictReader(stream)}
        stages = list(STAGES)
        if scene == "cave":
            stages[-1] = ("visibility_port_starboard", "high", "5220", "degraded_port_starboard")
            stages.extend([
                ("visibility", "high", "5220", "camera_degraded"),
                ("visibility_fore_aft", "high", "5220", "degraded_fore_aft"),
                ("fore_aft", "none", "", "clear_fore_aft"),
                ("port_starboard", "none", "", "clear_port_starboard"),
            ])
        for case, level, seed, old_case in stages:
            for method in ("discard", "partial"):
                row = table[scene, case, level, seed, method]
                prior = archived[old_case, method]
                for metric, value in prior.items():
                    if metric in ("fault", "case", "method"):
                        continue
                    if value == "":
                        assert row[metric] == ""
                    else:
                        delta = abs(float(value) - float(row[metric]))
                        assert isclose(float(value), float(row[metric]), rel_tol=0, abs_tol=1e-7), (scene, case, level, seed, method, metric, delta)
                        max_delta = max(max_delta, delta)
                n_anchors += 1

    track_counts = Counter()
    inside = Counter()
    last = defaultdict(lambda: float("-inf"))
    with gzip.open(BASE / "trajectories.csv.gz", "rt", newline="") as stream:
        for row in csv.DictReader(stream):
            channel = key(row)
            t = float(row["time_s"])
            assert last[channel] < t
            last[channel] = t
            assert all(isfinite(float(row[name])) for name in ("x_m", "y_m", "z_m"))
            if 45 <= t < 85:
                inside[channel] += 1
            track_counts[channel] += 1
    truth_keys = {(scene, "truth", "none", "", "truth") for scene in SCENES}
    assert set(track_counts) == set(table) | truth_keys
    for channel, count in track_counts.items():
        assert count > 200 and last[channel] > 85
        assert inside[channel] == (0 if channel[1] in NO_IMU else 200)
    summary = {
        "scenes_bag_sha256": hashes,
        "paired_input_trials_per_scene": 88,
        "sensor_cases": len({row["case"] for row in records}),
        "method_score_rows": len(records),
        "validated_archive_rows": n_anchors,
        "max_absolute_difference_vs_archived_metrics": max_delta,
        "regression_tolerance": 1e-7,
        "trajectory_series_including_two_truth_routes": len(track_counts),
        "trajectory_samples": sum(track_counts.values()),
        "imu_dropout_score_rows_empty_rmse_40s_gap": sum(row["case"] in NO_IMU for row in records),
        "estimator_input": "Gazebo IMU, per-beam DVL and stereo-derived body velocity. Truth poses used only for scoring; startup pose fixed.",
    }
    (BASE / "fusion_validation.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
