# Official AQUA-SLAM ROS1 node

The Linux container builds stereo_dvl2 from the authors' pinned commit. The project retains their ORB vocabulary, g2o/DBoW2 and OctoMap trees, original optimization, stereo tracking and online calibration code. This headless Noetic build uses distro OpenCV 4.2 and clang-10. The compile-compatibility edits in compat.py select available packages, include OpenCV4 legacy constants and omit Pangolin (the authors already disabled the GUI source in CMake). No elevated container capabilities or X server are required. Linux git archive preserves two upstream C++ filenames that differ only by case.

## Build and real sensor replay

Run the following on the host in ROS仿真/upstream. Docker must be running. The compiled workspace and executable remain in the existing aqua-build container; bootstrap builds on a fresh host using the bundled third-party archives and vocabulary. SHA256SUMS and sources.txt describe inputs.

```bash
bash bootstrap.sh
docker exec aqua-build bash /project/upstream/run-tank.sh
```

The replay starts a separate roscore on localhost:11321. It feeds the authors' short_test.bag to the official unmodified estimator entry point. Its camera intrinsics and both extrinsic matrices match the authors' complete Structure Easy settings. The small YAML that accompanies the bag contains only calibration and is insufficient as a node config. The pose collector subscribes to /AQUA_SLAM/camera_pose for results. Only a separate collector reads /apriltag_slam/GT for comparison. Source launch and build logs and topic registrations are under the corresponding run directory.

## Gazebo connection

Start the main ROS1 simulation first, wait for a publisher on /camera/left/image_raw/compressed, and connect the build container to its Compose network once. If already connected, skip this docker network connect.

```bash
docker network connect isdn5220-ros aqua-build
docker exec aqua-build bash /project/upstream/run-gazebo.sh
```

In Gazebo, left/right compressed stereo is 640 × 360 at nominal 8 Hz, focal 320 px and baseline 0.16 m. The optical center is (0.33, 0.08, 0) m in FLU body axes. The native node uses two rectified images, /imu/data and /dvl/data. It ignores the bag's pressure-depth stream, simulator truth and rendered depth. The launch wires /dvl/beams through beam_bridge.py. Forward/aft/port/starboard radial speeds enter the Water Linked message in that order. At rank three the bridge solves the full 3D velocity. When exactly one radial is absent it completes that single projection from the three measured ones for the upstream fixed four-row least-squares routine (the raw validity flag still identifies the missing beam). At rank below three velocity_valid is false. This adapter does not add a partial-rank factor to native AQUA-SLAM. Camera intrinsics/extrinsics, IMU frequency and actual beam vectors are in gazebo.yaml and gazebo_config.py.

Source code in the pinned checkout: src/ros_stereo_DVL_tighly.cc processes both images plus gyro/accel, skips invalid DVL or speeds over 1 m/s, and reads four measured radial velocities. src/Tracking.cc checks all three DVL velocity components are nonzero before integrating the beam vector. src/DVLGroPreIntegration.cpp uses the four-direction pseudoinverse. These restrictions matter for simulated perfectly straight motion and lost beams. The node advertises /AQUA_SLAM/camera_pose and /AQUA_SLAM/orb_odom as nav_msgs/Odometry. Only pose and orientation are populated. Camera pose is expressed relative to the initialization reference. Align the correct physical sensor frame before comparing to body truth. The upstream compressed-transport service emits a duplicate dynamic-reconfigure registration message for two subscribers; bag results show both image streams connected.

Runtime shell scripts create a local working directory under /tmp and log to the project. Use AQUA_RESULT_DIR=/project/upstream/new_run when retaining an earlier output; use AQUA_BAG_RATE to change playback speed.

## Recorded runs

- The released 15 s Tank Dataset sample produced 226 native camera estimates with matching reference timestamps. Over 11.250 s their position RMSE was 0.02360 m and rotation RMSE 0.7305° after aligning the first pose, at metric scale. See tank_full/metrics.json and its node.log. The log includes a rejected motion threshold for inertial initialization during this short clip.
- The first live wreck survey produced 883 native poses during the commanded 5–125 s orbit. The first and last estimates were at 6.000 and 124.935 s. After translating the simulator body reference to the left optical center, interpolating poses at native image timestamps and aligning once at the first estimate, the position RMSE was 22.59 m. At the final observation the position error was 41.07 m. See gazebo_live/mission_metrics.json and gazebo_live/node.log. The log records local-map tracking loss, map restarts and unsuccessful inertial initialization attempts. This result describes the recorded scene, speed profile, sensor timing and adapter configuration. No controlled ablation isolated a cause.
- The live beam check compared ten synchronized message pairs after the vehicle stopped. The measured radial velocities passed through exactly, the configured directions differed from the published rays by at most 4.38e-8 per component, and the native pseudoinverse recovered the bridge velocity to within 3e-9 m/s. The corresponding evidence is gazebo_live/beam_geometry.json. In source order the four rows are (+0.5,0,-√0.75), (-0.5,0,-√0.75), (0,+0.5,-√0.75), (0,-0.5,-√0.75). Source sign conventions come from survey.cc's head.Dot(dirs[i]), native ros_stereo_DVL_tighly.cc's indexed beam reads, and DVLGroPreIntegration.cpp's SetBeamOrientation.

Recompute the two trajectory metrics using Python with NumPy and SciPy.

```bash
python3 score_tank.py tank_full
python3 score_gazebo.py gazebo_live --start 5 --end 125
```

To repeat the beam check, run in aqua-build with the main simulation and adapter active.

```bash
source /aqua_ws/devel/setup.bash
export ROS_MASTER_URI=http://sim:11311 ROS_HOSTNAME=aqua-build
python3 /project/upstream/verify_beams.py /project/upstream/gazebo.yaml
```
