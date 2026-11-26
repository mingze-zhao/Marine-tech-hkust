# Coves de Cala Viuda 实测洞穴调查

2013 年 7 月，赫罗纳大学团队在西班牙 Costa Brava 的天然水下洞穴使用由潜水员引导的 Sparus AUV 记录数据。论文描述两座洞穴和连接隧道的约 500 m 环线、约 1–17 m 的通道直径，以及若干重复访问。原始记录公开可下载。[Girona CIRS](https://cirs.udg.edu/caves-dataset/) · [Mallios、Vidal、Campos 和 Carreras 的数据论文](https://doi.org/10.1177/0278364917732838) · [Zenodo 数据档案](https://doi.org/10.5281/zenodo.7828405)

## 课程可直接使用的图

- `field_survey.png` 呈现公开 EKF 航线、压力测深以及 DVL 单束和整机有效标志随时间的变化。左图轴沿用原档局部坐标，图中没有要求地理定北。
- `field_event.png` 呈现一次真实的双束事件及最接近时刻的实拍图。DVL 在 1385.835509 s 报告第 0、2 束有效，两束径向速度分别为 +0.0020 和 +0.1125 m/s，三维仪器速度标志为 0。下视相机的原片 `camera_samples/frame_006927.png` 相隔 16.83 ms，可辨认洞底橙色锥体。数据未给这个画面中的锥体编号。这一同步观测只说明这两件事在同一时段出现。
- `field_odometry.csv` 保存 21,843 条官方 EKF 位姿。列为原始整数纳秒时间戳、相对首条轨迹记录秒数、局部坐标 x/y/z（米，z 向下）与 xyzw 四元数。三维轨迹积分长度为 531.44 m，起终点估计位移 7.79 m，由缺少连续外部位置真值，后者不能直接用作闭环定位误差。
- `field_metrics.json` 与 `field_event.json` 保存可复算的图表数值。1,954.78 s 内，共 5,564 个 DVL 数据包。按四个 `dataGood` 标志统计，四束良好 4,795 包，三束良好 763 包，两束良好 6 包。这三组分别有 388、88、6 包的 `velocityInstFlag` 为零。正常运行中，仪器还有独立于有效束数量的速度质量筛选。

## 可以验证的现场指标

官方连续轨迹来自航位推算 EKF。资料中的独立水平约束为六个被重复观测的锥体。数据论文 §3.1 给出从图像计算锥体相对位移的方法。论文表 3 的四组实测间距为 1–2 号 19 m、2–3 号 32 m、3–4 号 16 m、1–6 号 30 m，由于卷尺会绕过岩石，这些距离为上界。压力传感器记录了独立垂向深度，本次 CSV 读数范围为 1.18–18.25 m。连续 3D ATE 可以在同一航线驱动的仿真上依据仿真真值计算。原始洞穴相机只有下视单目，公开原版 AQUA-SLAM 的双目输入需要另行模拟。论文给出名义采集 4 Hz，`frames_timestamps.txt` 中 9,774 张实际导出帧约每 0.20 秒一张，配图均使用文件自身时间戳。[数据论文 §2 与 §3](https://doi.org/10.1177/0278364917732838)

## 数据与复现

`full_dataset.zip` 原样保存 Zenodo 发布的 38,144,710 字节传感器 CSV 压缩包，MD5 为 `a942c73247af688193efc3c988a7fd1c`。内含两部真实声呐、DVL、两部 IMU、压力和里程计等表。完整原始相机 ZIP 为 1.79 GB。本目录另存八张原始 PNG 与完整帧时间索引，每张按 ZIP 成员索引分段读取并核对 CRC，索引列于 `camera_samples/manifest.json`。图表使用原始记录自行绘制。数据及原始图片遵从 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/)，署名 Mallios, Vidal, Campos and Carreras, Universitat de Girona。[Zenodo 记录](https://zenodo.org/records/7828405)

在本目录运行以下命令可重算指标和图像，绘图环境需要 NumPy 和 Matplotlib。

```bash
python3 field_survey.py
```

重新下载实拍样本时，以下参数为相对首条里程计记录的秒数。

```bash
python3 sample_frames.py 36.209 182.171 440 733 1000 1238.391 1385.836 1745
```
