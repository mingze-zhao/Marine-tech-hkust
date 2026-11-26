# Gazebo 11 水下航行与传感器

在 ROS Noetic 容器内运行。Xvfb 负责软件渲染，脚本向已在运行的本地 ROS master 注册节点。生成资源和编译产物只写入 `SURVEY_BUILD_DIR`。

```bash
# 已有 roscore、Xvfb、/sim 只读挂载和 /work 可写挂载
DISPLAY=:99 SURVEY_SITE=cave SURVEY_BUILD_DIR=/work/cave \
DVL_SCENARIO=nominal GAZEBO_WATER=clear bash /sim/gazebo/start.sh
```

末尾可加 `--pause`，等录包程序订阅完成后再执行 `rosservice call /gazebo/unpause_physics`。正式配对实验的启动器是 [capture.sh](../estimator/cave_comparison/capture.sh)。

## 洞道

`SURVEY_SITE=cave` 从 Veliko Okence 2022-02-26 的潜水实测文件读取斜距、方位与两端深度。局部 X 轴沿 140.2° 方位，Y 向左，Z 向上。第 0 站在 (0, 0, 2) m。沿测线 0 至 5 站的原始斜距和为 22.93 m。插值使用 0 至 8 站，为航段末端提供后续方向。去返的三维平滑路线长 46.53 m。姿态经过设计，初始单位四元数，最大线速 0.668 m/s。运动控制器给 Gazebo ODE 动力学刚体设置受限速度，未建模每台推进器的推力及水阻。[原始测线](https://github.com/anzeabram/SiCS/blob/c10f383c22c0c78f0d03c950ec2ca0f51b074ddb/playground/data/veliko-okence/2022/main-line/main-line.th)

| 仿真时间 | 航行动作 |
|---|---|
| 0–5 秒 | 0 站静止 |
| 5–45 秒 | 向 5 站前进 |
| 45–53 秒 | 5 站原地转向 |
| 53–93 秒 | 沿原测线返航 |
| 93 秒起 | 返回 0 站后保持位置 |

洞壁断面、纹理和照明由场景生成。可见壁面与 ODE 碰撞面使用相同 32,832 个三角形。相机使用带 UV 的 COLLADA，物理引擎使用不带材质的 STL。确定性随机种子为 5220。沿实际网格验证的计划艇体最小净空保守下界为 0.48 m。[站点与轨迹](../results/cave_survey_stations.json) · [离散外壳](../results/cave_wall_rings.json) · [光学与 DVL 运行取样](../results/cave_frames.json)

## 观测接口

| ROS1 话题 | 类型 | 仿真频率 |
|---|---|---|
| `/camera/{left,right}/image_raw/compressed` | sensor_msgs/CompressedImage | 各 8 Hz，640 × 360，独立相机 |
| `/camera/{left,right}/camera_info` | sensor_msgs/CameraInfo | 各 8 Hz，标定焦距约 320 px，基线 0.16 m |
| `/observer/image_raw/compressed` | sensor_msgs/CompressedImage | 4 Hz，艇后跟拍 |
| `/site_overview/image_raw/compressed` | sensor_msgs/CompressedImage | 2 Hz，固定观察机位 |
| `/imu/data` | sensor_msgs/Imu | 50 Hz，角速度和含重力比力 |
| `/dvl/beams` | sensor_msgs/PointCloud | 10 Hz，四束方向、投影速度 m/s、距离 m 与有效位 |
| `/dvl/hit_entities` | std_msgs/String | 10 Hz，逐束报告 Gazebo 返回的碰撞体名 |
| `/dvl/velocity` | geometry_msgs/TwistWithCovarianceStamped | 有三束以上独立观测时输出合速度 |
| `/ground_truth/odom` | nav_msgs/Odometry | 20 Hz，评估与展示参考 |

车体 X 向前、Y 向左、Z 向上，IMU 位于车体原点。左右镜头分别在 (0.33, ±0.08, 0) m，DVL 头在 (0, 0, −0.17) m。DVL 四束按前、后、左、右排序，均相对垂直向下方向张开 30°。径向速度取传感器速度在声束上的正投影。接收范围 0.025–5.8 m。DVL 声束与静态面几何求交，省略声多径和散射。

`DVL_SCENARIO=nominal|fore_aft|port_starboard|gap40` 控制第 45 至第 85 秒的观测掩码。`/dvl/beam_mask` 接收 UInt8 位图，低四位映射前、后、左、右，大于 15 则恢复场景设置。`GAZEBO_WATER=clear|murky` 切换距离雾。保存的离线故障实验另有自己的输入干预设置。

## 其他环境

`SURVEY_SITE=herkules` 使用 UUV Simulator 的 M/S Herkules 网格；`GAZEBO_WEATHERING=0` 显示发布模型的原始材质。`SURVEY_SITE=cannon` 加载 DTU Aqua 实地摄影测量 Cannon.glb 的原始照片纹理，ODE 保留 656,941 个原始三角形。局部模型按一个文件单位等于一米放置，物理比例未经现场标尺验证。场景中的 BlueROV2 使用 AQUA-SLAM 发布的 `urdf/bluerov2_noprop.dae`，模型省略桨叶。[Cannon 实测仿真帧与射线](../results/cannon_hits.json)
