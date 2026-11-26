# 同机位水下洞穴渲染

左目和外部跟拍均对应正式 ROS 包的 65.145 秒。原始 JPEG 直接从录制消息中提取。艇体位置和朝向用 65.105 秒与 65.155 秒的 Gazebo 位姿插值，镜头使用 Gazebo 定义的安装变换与水平视场角。渲染使用同一份按 Veliko Okence 洞潜测线构建的洞道网格和 AQUA-SLAM 发布的 BlueROV2 外形。

Blender Cycles 展示帧以通用扫描石材、厘米级表面起伏、程序生成的碎石和悬浮物表现水下观感。两盏艇灯加入散射和波段吸收，跟拍镜头另有外部补光。这些参数没有现场水体或照度标定。算法统计对应原始 ROS 图像。

- 同机位原图：`gazebo_left.jpg`、`gazebo_observer.jpg`
- Blender 展示帧：`blender_left.jpg`、`blender_observer.jpg`
- 相机时间与位姿：`camera_poses.json`
- 扫描材质：[Rock Face · Poly Haven](https://polyhaven.com/a/rock_face)，[CC0](https://polyhaven.com/license)

从 ROS仿真 目录运行。Python 需 NumPy 与 OpenCV，Blender 运行版本为 5.2.2。

```sh
../定位仿真/.venv/bin/python gazebo/cave_world.py /tmp/veliko_render_geometry
../定位仿真/.venv/bin/python cave_render/extract_reference.py
/Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup -t 8 --python cave_render/render.py -- --world /tmp/veliko_render_geometry
```

同机位并排图为 `same_camera_comparison.jpg`，运行 `../定位仿真/.venv/bin/python cave_render/compare.py` 可从两张原尺寸图片重新排版。
