# Veliko Okence 探洞回放

网页直接读取同一次 ROS 仿真的输出。仿真真值与每个工况的估计轨迹在相同的局部坐标系中显示。六个测站为公开洞潜实测，洞壁为构造的网格。所有轨迹都可离线查看。

完成 estimator/cave_comparison/run_cave.py 的运行后，在 ROS Noetic 中执行以下命令输出相机预览：

```sh
python3 /sim/cave_view/collect_frames.py /sim/estimator/cave_comparison/cave_nominal.bag /results/cave_previews.json
```

在 ROS仿真 目录运行：

```sh
python3 cave_view/build_replay.py
docker compose up -d --no-deps cave-replay
```

打开 <http://127.0.0.1:8523/>，也可以直接用浏览器打开 cave_view/published/index.html。播放速度为二倍速，时间轴使用仿真时间。图像是原始 ROS 相机的采样预览。折线和误差曲线是 5 Hz 显示采样，积分误差和覆盖率读自全频评分文件。

首页提供同一仿真时刻的 Blender 跟随镜头与左目镜头。选择“同机位对照”可移动分界线，检查重渲染与原始 Gazebo 帧之间的区别。可通过 <http://127.0.0.1:8523/#experiment> 直接进入定位实验。

在实验页，机载左目会根据所选工况呈现相机中断、对应整数秒的已配对退化图像，或原始相机预览。故障窗口内没有双目配对样本的秒段显示为空。外部跟随相机显示独立观察视角。退化预览基于正式 ROS 包和相同噪声序列，生成方式见 collect_optical_previews.py。
