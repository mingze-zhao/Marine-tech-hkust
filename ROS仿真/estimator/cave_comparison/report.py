"""Write the Chinese readout directly from the scored cave replay."""
import csv
import json
import math
from pathlib import Path

D = Path(__file__).resolve().parent
e = json.loads((D/'evidence.json').read_text())
with (D/'fault_scores.csv').open() as f:
    scores = {(r['case'], r['method']): r for r in csv.DictReader(f)}
with (D/'directional_velocity.csv').open() as f:
    directions = list(csv.DictReader(f))
with (D/'cave_survey_stations.json').open() as f:
    survey = json.load(f)
cases = [
    ('nominal','全部正常'), ('camera_degraded','双目衰减、模糊及灰度噪声'), ('camera_off','双目停止'),
    ('dvl_radial_noise','DVL 各束径向白噪声'), ('dvl_off','DVL 停止'), ('imu_white_noise','IMU 白噪声'),
    ('imu_bias','IMU 固定偏置'), ('imu_off','IMU 停止'), ('camera_and_dvl_off','双目及 DVL 同时停止'),
    ('dvl_off_and_imu_bias','DVL 停止及 IMU 固定偏置'), ('clear_fore_aft','清晰双目、DVL 前后束'),
    ('clear_port_starboard','清晰双目、DVL 左右束'), ('degraded_fore_aft','退化双目、DVL 前后束'),
    ('degraded_port_starboard','退化双目、DVL 左右束'),
]
def metric(v):
    return f'{float(v):.3f}' if v else '无输出'
rows=[]
for key,label in cases:
    base, part=scores[(key,'discard')],scores[(key,'partial')]
    rows.append(f"| {label} | {metric(base['position_rmse_m'])} | {metric(part['position_rmse_m'])} | {float(part['output_coverage']):.0%} | {float(part['longest_output_outage_s']):.2f} |")
vr=e['visual_window']
by_direction = '\n'.join(f"| {'清晰' if r['scene']=='reference' else '退化'} | {'前后' if r['pair']=='fore_aft' else '左右'} | {'完整速度' if r['method']=='discard' else '保留各束'} | {float(r['forward_rmse_m_s']):.3f} | {float(r['left_rmse_m_s']):.3f} | {float(r['up_rmse_m_s']):.3f} |" for r in directions)
body=f"""# 水下洞穴逐传感器故障实验

同一次 Gazebo 洞穴航行的 {e['n_stereo_pairs']} 对双目图像、{e['n_imu']} 条 IMU、{e['n_dvl']} 条 DVL 构成所有条件的共同输入。评测使用独立记录的 {e['n_gt']} 条真值，空间路程 {e['gt_xyz_travel_m']:.2f} m。两套估计器都从已知位置 (0, 0, 2 m)、单位姿态、静止状态起步。

路线根据斯洛文尼亚 Veliko Okence 的实测方位、距离和深度差重建。机器人沿 0–5 号测站往返。5–45 s 向洞内航行，45–53 s 原地转身，53–93 s 返回。洞壁截面、纹理和照明由程序生成。实验结论限于这条仿真航线、一个噪声种子和本项目速度融合器。[实测数据]({survey['source']})

## 投影轨迹

依次看 [单传感器俯视图](01_single_sensor_xy.png)、[双束方向俯视图](02_two_beam_xy.png)、[组合故障俯视及剖面](03_compound_xy_xz.png) 和 [IMU 停更的坐标时间图](04_imu_gap_xyz_time.png)。全部图也可下载为 [四页 PDF](cave_trajectory_atlas.pdf)。深蓝线是 Gazebo 真值，橙线是保留有效束的估计。浅色区域表示程序生成洞带的平面投影，三角形和方形分别标注注入开始和结束。航线去程与回程重叠，时间图单独保留了 40 秒的数据空窗。[同期相机样帧](gazebo_cave_camera.jpg)

## 故障窗口的结果

各条件仅改动 [45, 85) s 的指定输入。表内数值为发布时刻的三维位置 RMSE，单位米；仅把高频真值插值到实际输出时刻，覆盖率以原始 {e['expected_imu_ticks']} 个 IMU 时刻为分母。完整速度策略仅在 DVL 观测矩阵达到秩 3 时校正，保留各束策略在秩 1、2 时也用可观方向的径向残差校正。前后束观测车体前向和竖直分量，左右束观测侧向和竖直分量。

| 条件 | 仅完整速度 RMSE (m) | 保留各束 RMSE (m) | 位置输出覆盖 | 最长停更 (s) |
|---|---:|---:|---:|---:|
{chr(10).join(rows)}

双目视觉更新在清晰输入下通过 {vr['reference']['accepted']}/{vr['reference']['total']} 对，加入像素退化后通过 {vr['degraded']['accepted']}/{vr['degraded']['total']} 对。有效 DVL 束数的实际分布和距离见 [传感器证据](evidence.json)。水下光学参数为合成扰动，其大小没有通过现场水样标定。

| 水中图像 | 保留束对 | 算法 | 前向速度 RMSE (m/s) | 侧向速度 RMSE (m/s) | 竖直速度 RMSE (m/s) |
|---|---|---|---:|---:|---:|
{by_direction}

## 可复核的输入改动

- 双目停止时去掉两路相机的视觉更新，恢复后的首对丢弃跨空窗的跟踪。像素退化采用高斯模糊 σ=2.4 px，以灰度 103 为中心缩小对比度至 9%，左眼和右眼各加独立 σ=2.5 灰度的读出噪声。所有退化图像重新运行视差、光流匹配和 PnP。
- DVL 停止时不向融合器送入束消息。加噪时往每条径向读数独立加 σ=0.10 m/s 高斯噪声，并保留各束原始有效标志。两束实验分别保留前后束或左右束，仍须经过仿真底锁命中。
- IMU 白噪声的各轴标准差为加速度 0.10 m/s²、角速度 0.50°/s。固定偏置为加速度 (+0.06, −0.04, +0.025) m/s²、角速度 (+0.10, −0.12, +0.20) °/s。所有随机扰动固定 seed=5220。
- IMU 驱动位姿发布。中断后，超过 0.25 s 的惯性缺口将冻结传播。重新收到 IMU 后从已有状态继续。图中跨越停更时段的线段被切断，表中无样本处保留为空。
- 真值由 Gazebo 单独发布，只在评分和绘图中读取。后端使用捷联积分、基于双目图像的速度及 DVL 径向残差，不含完整 AQUA-SLAM 的回环、全局优化或地图后端。

## 数据和复现

`cave_nominal.bag` 保存原始传感器消息，`cave_tracks.npz` 保存完整真值与两种估计器轨迹，`xy_paths.csv` 为约 5 Hz 的轻量版，`fault_scores.csv` 和 `directional_velocity.csv` 保存机器可读指标。原包 SHA-256 为 `{e['bag_sha256']}`。仿真部分在项目自带的 ROS Noetic 镜像运行，要求挂载项目为 `/sim`，当前输出目录为 `/out`。

```bash
# 重录原始航线；需要启动容器内的 ROS master 和 Gazebo
bash /sim/estimator/cave_comparison/capture.sh

# 同一录制重算实验，不需要运行中的 ROS master
source /opt/ros/noetic/setup.bash
python3 /sim/estimator/cave_comparison/run_cave.py /out/cave_nominal.bag --out /out

# 宿主机进入本目录，使用含 NumPy、Matplotlib 的 Python
python3 plot_cave.py
python3 report.py
```
"""
(D/'洞穴轨迹与故障实验.md').write_text(body)
