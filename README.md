# Marine Technology · HKUST ISDN5220

水下定位课程项目，包含 ROS/Gazebo 洞穴与沉船仿真、传感器故障对照、实验结果和交互回放。

## 查看成果

- [离线交互回放](ROS仿真/cave_view/published/faults.html)，下载后用新版浏览器打开
- [洞穴双传感器中断视频](ROS仿真/cave_view/published/cave-double-loss.mp4)
- [实验报告](ROS仿真/estimator/robustness/跨场景传感器故障实验.md)
- [五页图册](ROS仿真/estimator/robustness/sensor_faults.pdf)
- [全部运行评分](ROS仿真/estimator/robustness/scores.csv)
- [实验计划](ROS仿真/estimator/robustness/实验计划.md)

两条仿真航线，各 88 组输入、两种声束处理策略，共 352 行评分。数值对应课程融合估计器。每个场景仅有一条航线，三个随机种子改变人工注入的扰动。

## 运行

环境与运行步骤见 [ROS 项目说明](ROS仿真/README.md)。依赖与第三方来源保留于 vendor、upstream 及其原始说明和许可证。

原始 ORB 字典为适配 GitHub 单文件限制压缩保存，启动上游程序前在项目根目录执行：

```sh
gunzip -k ROS仿真/upstream/vocabulary/ORBvoc.txt.gz
```

回放 HTML 已内嵌全部展示数据。相机画面、Gazebo 真值与估计路线均来自存档仿真记录。
