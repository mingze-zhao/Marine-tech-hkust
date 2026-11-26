# Online acoustic–visual–inertial course estimator

Inside the ROS Noetic environment, source `/opt/ros/noetic/setup.bash` and run `python3 /project/estimator/course_estimator.py`. Start the process before the vehicle moves. The default start is known, at rest in Gazebo world coordinates (x, y, z) = (0, 0, 2) m, with an identity vehicle attitude. The ROS private parameter `~initial_position` overrides this translation. The node estimates attitude from angular rates; it does not consume the simulator pose, IMU orientation quaternion or ground-truth odometry.

## Sensor input

* `/camera/{left,right}/image_raw/compressed` sends rectified, synchronized `sensor_msgs/CompressedImage`. The associated `/camera/{left,right}/camera_info` topics supply `sensor_msgs/CameraInfo`. The node checks left image size and uses left intrinsics; it reads baseline from the rectified right projection matrix if available. Otherwise it uses the Gazebo rig's 0.16 m, overridable with `~baseline_m`.
* `/imu/data` sends `sensor_msgs/Imu` with body-FLU angular velocity and specific force including +g when upright and stationary. DVL and camera observations share the IMU simulation clock. The known DVL head lever arm is (0, 0, −0.17) m; the left optical centre is at (0.33, 0.08, 0) m. Rotational head velocity is removed in both updates.
* `/dvl/beams` sends `sensor_msgs/PointCloud`. The four `Point32` elements contain unit beam directions in FLU coordinates. Channels `valid`, `range` and `radial_velocity` are beam-index aligned, in m and m/s. Positive radial speed is the projection of vehicle velocity onto that beam. The sensor publisher applies range and signal gates before setting the valid flag.

## Estimation and outputs

Both estimators integrate the body gyroscope, rotate specific force to the world and subtract gravity. At a stereo update, SGBM supplies pixel disparity; forward/backward Lucas–Kanade tracks are associated between frames, PnP RANSAC estimates relative translation, and accepted 3D velocity corrects the inertial prediction with gain 0.32. The gate needs at least 15 inliers, a 0.45 inlier fraction and a speed no greater than 2.5 m/s. A rejected frame pair generates a reason in the evidence stream.

Each valid DVL beam measures a scalar body velocity projection. Given the valid-direction matrix H, the correction is 0.60 times the pseudoinverse of H applied to the radial innovation. With three independent directions both estimators apply this update. With two or one the partial estimator updates only the observed velocity subspace. With zero both propagate from other sensors.

* `/aqua/estimate/discard`, `/aqua/estimate/partial`: `nav_msgs/Odometry`, world position and orientation in `map`, velocity in `base_link`, IMU rate. The outputs are separate alternatives for the same vehicle and do not publish TF. The implementation computes point estimates; covariance is not estimated.
* `/aqua/estimate/evidence`: `std_msgs/String` containing JSON. Stereo events include timestamps, depth-supported temporal tracks, RANSAC inliers, gates and accepted speed. DVL events include the valid mask, rank and applied modes. Status events aggregate counts including unmatched stereo frames and late arrivals. IMU-aligned poses at a timestamp precede same-timestamp VO/DVL corrections, which are visible at the next IMU tick.
* Each invocation handles one monotonically increasing simulation run. Restart it for a world reset or a new rosbag loop. Allow the 0.35 s sensor reordering buffer to drain before stopping the node.

This is the course velocity-fusion prototype. It does not run the original AQUA-SLAM keyframe backend, loop closure or online extrinsic calibration.

The paired ROS bag comparison, plots, noise/failure parameters and empirical tracking evidence are in [ROS实验报告](./comparison/ROS实验报告.md). When the last IMU sample is older than 0.25 s, the node holds its state and emits a gap event on the next arriving sensor message. Poses resume at the next IMU message; the odometer does not retrospectively fill missing time. A cold start without any IMU emits no pose.
