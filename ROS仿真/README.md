# ISDN5220 水下多传感器定位实验

**水下探洞演示**可直接打开[洞内跟拍](http://127.0.0.1:8523/)或[同机位画质对照](http://127.0.0.1:8523/#compare)。[轨迹与故障实验](http://127.0.0.1:8523/#experiment)回放原始 ROS 数据。也可以用浏览器打开[离线互动回放](cave_view/published/index.html)。选择传感器工况，拖动时间轴，并对比实地测站导线、Gazebo 真值、正常输入估计与故障估计。 [洞穴故障实验报告](estimator/cave_comparison/洞穴轨迹与故障实验.md) · [现场洞潜记录](data/cave_field/README.md) · [重建互动页面](cave_view/README.md)

## Herkules 沉船演示

从此目录运行 `docker compose up -d --build`，访问 <http://127.0.0.1:8522/>。主场景为 Herkules 沉船。页面可切换左右目、跟随和全景相机，回看任务，检查声束有效性及视觉内点，比较课程算法的两条估计和 Gazebo 真值。<http://127.0.0.1:8522/?t=53> 定位到任务第 53 秒。首轮航行约 125 个仿真秒，完成后机器人停驻。重新航行用 `docker compose restart sim`，结束用 `docker compose stop sim`。

## 运行条件

车辆沿固定轨迹运动，ODE 更新车体，Gazebo 双目通过三维场景成像。四束 DVL 通过射线与碰撞网格求交，按运动在各声束方向上的投影生成速度观测。估计节点只读图像、惯性和声学测量。真值用于单独显示和评分。仿真简化了推力、流体、光学散射与声传播。

`GAZEBO_WATER=clear|murky` 选择 Gazebo 距离雾，`DVL_SCENARIO=nominal|fore_aft|port_starboard|gap40` 选择声束条件。更改例子：

```sh
GAZEBO_WATER=murky DVL_SCENARIO=port_starboard docker compose up -d
```

课程四组配对统计使用同一段已录 Gazebo 输入，在 45–85 秒窗口受控处理像素、切换声束。这个处理和在线 Gazebo 距离雾是两个不同的实验条件。当前在线世界加入了船体表面材质并调整了镜头，已保存的统计仅对应记录在 estimator/comparison/nominal.bag 的航行。

- [课程估计器与使用方法](estimator/README.md)
- [四组方向结果](estimator/comparison/paired_scores.csv) · [十种传感器故障条件结果](estimator/comparison/fault_scores.csv) · [注入参数](estimator/comparison/fault_setup.json)
- [作者原版构建与运行](upstream/README.md) · [真实 15 秒水池短包的位姿匹配结果](upstream/tank_full/metrics.json)

## 三维资产及数据来源

Herkules 船体来自 [UUV Simulator 的场景说明](https://uuvsimulator.github.io/packages/uuv_simulator/docs/features/gazebo_worlds/)，BlueROV2 外形来自 [AQUA-SLAM 作者仓库](https://github.com/SenseRoboticsLab/AQUA-SLAM)。本地修改包含程序生成的锈蚀与海底材质、局部参考系和近似海床。来源文档未标注船网格的扫描精度。

<http://127.0.0.1:8522/model> 可拖动和缩放哥本哈根 Cannon 遗址的实地三维重建。这是 DTU Aqua 等发布的另一处现场，文件带纹理和 656,941 个三角形；作者记载水深约 11 米。GLB 的 MD5 为 `83258bde7da60610bf534fff13162fca`。[Benthic 3D Models and Tiles 原始数据](https://zenodo.org/records/19592377)

[水池实测数据下载](https://senseroboticslab.github.io/underwater-tank-dataset/download/) · [各传感器与独立参考位姿的说明](https://senseroboticslab.github.io/underwater-tank-dataset/format/) · [本地样本核查](results/tank_sample.json)

在沉船环线中，作者节点从 ROS 双目、IMU 与 DVL 适配器接收实时数据并发布相机位姿。[该次环线评分](upstream/gazebo_live/mission_metrics.json)仅适用于这一轮 120 秒运动窗口，不能与另一段真实水池记录直接比优劣。原版节点与课程原型独立运行，重启整个环境后，原版接入方法见 upstream/README.md。

课程原型的四组方向对照、十种故障的单位和失能定义见[完整实验报告](estimator/comparison/ROS实验报告.md)。可直接使用[方向结果图](estimator/comparison/directional_results.png)和[故障结果图](estimator/comparison/fault_matrix.png)。
