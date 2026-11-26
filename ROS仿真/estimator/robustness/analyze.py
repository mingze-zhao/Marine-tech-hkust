"""Summarize paired sensor interventions on the two recorded Gazebo routes."""
import csv
import gzip
import json
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import colors, ticker
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.lines import Line2D
from matplotlib.backends.backend_pdf import PdfPages
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent
SCENES = ("cave", "wreck")
METHODS = ("partial", "discard")
LEVELS = ("low", "mid", "high")
SEEDS = {"5220", "5221", "5222"}
COLOR = {"cave":"#0a7169", "wreck":"#c36927", "truth":"#34485c", "partial":"#118578", "discard":"#bf642a"}
SNAME = {"cave":"Veliko Okence cave", "wreck":"Herkules wreck"}
ZNAME = {"cave":"洞穴", "wreck":"沉船"}
CASES = {
    "nominal":"正常输入", "camera_off":"双目中断", "dvl_off":"DVL 中断", "imu_off":"IMU 中断",
    "camera_dvl_off":"双目与 DVL 同时中断", "camera_imu_off":"双目与 IMU 同时中断",
    "dvl_imu_off":"DVL 与 IMU 同时中断", "all_off":"三者同时中断",
    "read_noise":"双目读出噪声", "visibility":"图像能见度退化", "dvl_white":"DVL 径向白噪声",
    "imu_white":"IMU 双通道白噪声", "imu_bias":"IMU 固定偏置",
    "fore_aft":"仅 DVL 前后两束", "port_starboard":"仅 DVL 左右两束",
    "dvl_off_imu_bias":"DVL 中断兼 IMU 偏置", "visibility_fore_aft":"图像退化兼前后两束",
    "visibility_port_starboard":"图像退化兼左右两束", "visibility_imu_white":"图像退化兼 IMU 白噪声",
    "dvl_white_imu_white":"DVL 与 IMU 同级白噪声",
}
BINARY=("nominal","camera_off","dvl_off","imu_off","camera_dvl_off","camera_imu_off","dvl_imu_off","all_off")
SINGLE=("read_noise","visibility","dvl_white","imu_white","imu_bias")
COMBINED=("dvl_off_imu_bias","visibility_fore_aft","visibility_port_starboard","visibility_imu_white","dvl_white_imu_white")
DETERMINISTIC=set(BINARY)|{"fore_aft","port_starboard","imu_bias","dvl_off_imu_bias"}
METRICS=("position_rmse_m","attitude_rmse_deg","output_coverage","longest_output_outage_s","last_available_pose_error_m","first_restored_pose_error_m")
LEVEL_CN={"none":"—","low":"轻","mid":"中","high":"重"}
plt.rcParams.update({"font.family":"DejaVu Sans","font.size":10.5,"axes.labelcolor":"#24384a","text.color":"#1c3040","axes.spines.top":False,"axes.spines.right":False,
                     "axes.edgecolor":"#acbabf","xtick.color":"#50616c","ytick.color":"#50616c","pdf.fonttype":42,"axes.titleweight":"bold"})

def read_csv(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))

def tag(r):
    return (r["scene"],r["case"],r["level"] or "none",r["method"])

def summarize(rows):
    groups=defaultdict(list)
    for r in rows:
        groups[tag(r)].append(r)
    summary={}
    for key,rs in groups.items():
        vals={m:np.array([float(r[m]) for r in rs if r[m] not in ("","nan","None")]) for m in METRICS}
        items={m+"_"+stat:float(fn(v)) if len(v) else None for m,v in vals.items()
               for stat,fn in (("median",np.median),("min",np.min),("max",np.max))}
        summary[key]=dict(n=len(rs),**items)
    return summary

def verify(rows,summary):
    scene_cases={(r["scene"],r["case"],r["level"] or "none",r["seed"],r["method"]) for r in rows}
    if len(scene_cases)!=len(rows):
        raise ValueError("Duplicate per-run score")
    for scene in SCENES:
        for case in CASES:
            for level in (LEVELS if case in SINGLE+COMBINED else ("none",)):
                for method in METHODS:
                    g=summary.get((scene,case,level,method))
                    if g is None:raise ValueError(f"Incomplete inputs for {scene} {case} {level} {method}")
                    matches={r["seed"] for r in rows if tag(r)==(scene,case,level,method)}
                    if case in DETERMINISTIC:
                        if len(matches)!=1:raise ValueError(f"Replicated deterministic condition {case}")
                    elif matches!=SEEDS:raise ValueError(f"Missing paired seeds for {case}: {matches}")
    for row in rows:
        coverage=float(row["output_coverage"])
        if not 0<=coverage<=1 or (coverage==0)!=(row["position_rmse_m"]==""):
            raise ValueError(f"Invalid coverage or missing metric: {row}")

def write_table(path, rows):
    with path.open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)

def get(summary,scene,case,level="none",method="partial"):
    return summary[(scene,case,level,method)]

def fnum(x,n=2):
    return "无输出" if x is None else f"{x:.{n}f}"

def cell(s, metric="position_rmse_m", n=2):
    med=s[metric+"_median"]
    if s["n"]==1 or med is None:return fnum(med,n)
    return f"{med:.{n}f} [{s[metric+'_min']:.{n}f}, {s[metric+'_max']:.{n}f}]"

def heading(fig,title,caption):
    fig.text(.065,.95,title,ha="left",va="top",fontsize=21,weight="bold")
    fig.text(.065,.895,caption,ha="left",va="top",fontsize=10.5,color="#516471")

def save(fig,pdf,name):
    fig.savefig(ROOT/(name+".png"),dpi=180,facecolor="white",bbox_inches="tight",pad_inches=.24)
    pdf.savefig(fig,bbox_inches="tight",pad_inches=.24)
    plt.close(fig)

def outages(summary,pdf):
    fig,ax=plt.subplots(figsize=(10.4,7.5))
    heading(fig,"Does the estimator still publish, and how large is the error?","Complete stream outages for 40 s. Each cell shows 3D position RMSE and the fraction of scheduled poses published.")
    labels=["Healthy reference","Stereo off","DVL off","IMU off","Stereo + DVL off","Stereo + IMU off","DVL + IMU off","All three off"]
    values=np.array([[get(summary,s,k)["position_rmse_m_median"] for s in SCENES] for k in BINARY],dtype=float)
    cmap=LinearSegmentedColormap.from_list("sea",["#edf5f4","#b5d9ce","#5eaba2","#247d81","#184c65"]);cmap.set_bad("#e7e8e8")
    norm=colors.LogNorm(vmin=max(.01,np.nanmin(values)*.8),vmax=np.nanmax(values)*1.15)
    ax.imshow(np.ma.masked_invalid(values),cmap=cmap,norm=norm,aspect="auto")
    for i,k in enumerate(BINARY):
        for j,s in enumerate(SCENES):
            v=values[i,j];cov=get(summary,s,k)["output_coverage_median"]
            text=(f"{v:.2f} m   ·   {cov:.0%}" if np.isfinite(v) else f"No output   ·   {cov:.0%}")
            ax.text(j,i,text,ha="center",va="center",fontsize=12.2,color="white" if np.isfinite(v) and norm(v)>.55 else "#203440",weight="bold")
    ax.set_yticks(range(len(labels)),labels);ax.set_xticks([0,1],[SNAME[s] for s in SCENES])
    ax.tick_params(top=True,labeltop=True,labelbottom=False,bottom=False,length=0,pad=9)
    ax.set_xticks([.5],minor=True);ax.set_yticks(np.arange(.5,len(labels)-.5),minor=True);ax.grid(which="minor",color="white",linewidth=2)
    ax.tick_params(which="minor",length=0)
    for spine in ax.spines.values():spine.set_visible(False)
    fig.subplots_adjust(top=.78,bottom=.075,left=.27,right=.95)
    fig.text(.065,.025,"One trajectory per environment. The IMU drives the publication clock in this course estimator.",fontsize=9.5,color="#516471")
    save(fig,pdf,"01_outages")

def severity(summary,pdf):
    cases=[("read_noise","Stereo read noise"),("visibility","Optical degradation"),("dvl_white","DVL radial noise"),("imu_white","IMU white noise"),("imu_bias","IMU fixed bias"),("dvl_white_imu_white","DVL + IMU white noise")]
    fig,axs=plt.subplots(2,3,figsize=(13,8))
    heading(fig,"How sensitive is each sensor to the disturbance level?","Windowed 3D position RMSE divided by the healthy value on the same route. One means equal error.")
    for ax,(case,label) in zip(axs.flat,cases):
        ax.axhline(1,color="#99a5ae",lw=1.3,ls=(0,(2,3)))
        for shift,s in zip((-.035,.035),SCENES):
            base=get(summary,s,"nominal")["position_rmse_m_median"]
            g=[get(summary,s,case,l) for l in LEVELS]
            result=np.array([[v["position_rmse_m_"+k]/base for v in g] for k in ("min","median","max")])
            lo,med,hi=result
            ax.errorbar(np.arange(3)+shift,med,yerr=[med-lo,hi-med],marker="o",markersize=5,lw=1.8,elinewidth=1.1,color=COLOR[s],capsize=3,label=SNAME[s])
        ax.set_title(label,loc="left",fontsize=13);ax.set_xticks([0,1,2],["Low","Medium","High"])
        ax.set_xlim(-.2,2.2);ax.set_ylim(bottom=0);ax.grid(axis="y",alpha=.17);ax.yaxis.set_major_locator(ticker.MaxNLocator(nbins=4,min_n_ticks=3))
        ax.yaxis.set_major_formatter(ticker.FuncFormatter(lambda x,pos:f"{x:g}×"))
    handles,labels=axs.flat[0].get_legend_handles_labels()
    fig.legend(handles,labels,ncol=2,loc="lower left",bbox_to_anchor=(.058,.045),frameon=False)
    fig.text(.065,.026,"Points show medians. Bars span three paired random seeds; the bias offset is deterministic. Each panel has its own vertical scale.",fontsize=9.5,color="#516471")
    fig.subplots_adjust(left=.08,right=.98,top=.80,bottom=.18,wspace=.3,hspace=.46)
    save(fig,pdf,"02_severity")

def beams(summary,pdf):
    fig,axs=plt.subplots(1,2,figsize=(12,6.2))
    heading(fig,"What changes when visibility and bottom lock degrade together?","Stereo images are perturbed while only two opposing DVL beams remain. Both estimator modes receive the same observations.")
    methods=[("visibility_fore_aft","discard","Discard both pairs","#596777","s"),("visibility_fore_aft","partial","Retain fore–aft","#167f79","o"),("visibility_port_starboard","partial","Retain port–starboard","#c46727","D")]
    for ax,s in zip(axs,SCENES):
        for case,method,label,color,marker in methods:
            g=[get(summary,s,case,l,method) for l in LEVELS]
            lo,med,hi=([v["position_rmse_m_"+k] for v in g] for k in ("min","median","max"))
            ax.fill_between(range(3),lo,hi,color=color,alpha=.15,linewidth=0)
            ax.plot(range(3),med,marker=marker,c=color,label=label,lw=2)
        ax.set_title(SNAME[s],loc="left");ax.set_ylabel("Position RMSE (m)");ax.set_xticks(range(3),["Low","Medium","High"])
        ax.set_xlabel("Optical degradation");ax.grid(axis="y",alpha=.2);ax.set_ylim(bottom=0)
    handles,labels=axs.flat[0].get_legend_handles_labels()
    fig.legend(handles,labels,ncol=3,loc="lower center",bbox_to_anchor=(.5,.055),frameon=False)
    fig.text(.065,.027,"Bands span three paired image-noise realizations per level. The two discard curves coincide because neither beam pair is used.",fontsize=9.5,color="#516471")
    fig.subplots_adjust(top=.77,left=.08,right=.97,bottom=.24,wspace=.27)
    save(fig,pdf,"03_partial_beams")

def trajectories(pdf):
    keys=("nominal","dvl_off","camera_dvl_off","imu_off")
    paths=defaultdict(list)
    with gzip.open(ROOT/"trajectories.csv.gz","rt",newline="") as f:
        for r in csv.DictReader(f):
            if r["case"]=="truth" or (r["method"]=="partial" and r["case"] in keys):
                paths[(r["scene"],r["case"])].append(tuple(float(r[k]) for k in ("time_s","x_m","y_m","z_m")))
    fig,axs=plt.subplots(2,4,figsize=(14.5,8))
    heading(fig,"Where does each trajectory depart from the simulated route?","Top-down XY coordinates in metres. Each row follows one sensor recording. A break marks the loss of estimated poses.")
    for axes,s in zip(axs,SCENES):
        truth=np.asarray(paths[(s,"truth")]);true_window=(truth[:,0]>=45)&(truth[:,0]<85)
        for ax,k,label in zip(axes,keys,("All streams","DVL off","Stereo + DVL off","IMU off")):
            ax.plot(truth[:,1],truth[:,2],color=COLOR["truth"],lw=1.8)
            ax.plot(truth[true_window,1],truth[true_window,2],color=COLOR["truth"],lw=3.0,alpha=.85)
            p=np.asarray(paths[(s,k)])
            for part in np.split(p,np.where(np.diff(p[:,0])>.45)[0]+1):
                if len(part):ax.plot(part[:,1],part[:,2],lw=1.5,ls=(0,(3,1)),color=COLOR["partial"])
            onset=truth[np.argmin(abs(truth[:,0]-45))];end=truth[np.argmin(abs(truth[:,0]-85))]
            ax.scatter([onset[1]],[onset[2]],s=28,marker="o",c="#f5ab49",edgecolors="#293b44",zorder=5)
            ax.scatter([end[1]],[end[2]],s=28,marker="s",c="#f5ab49",edgecolors="#293b44",zorder=5)
            ax.set_aspect("equal",adjustable="box");ax.grid(alpha=.17)
            ax.set_title(label,fontsize=12);ax.tick_params(labelsize=9)
            if ax is axes[0]:ax.set_ylabel(SNAME[s]+"\nY (m)")
            ax.set_xlabel("X (m)")
    handles=[Line2D([],[],color=COLOR["truth"],label="Gazebo truth"),Line2D([],[],ls="--",color=COLOR["partial"],label="Estimated position"),Line2D([],[],marker="o",markerfacecolor="#f5ab49",markeredgecolor="#293b44",linestyle="none",label="Fault starts"),Line2D([],[],marker="s",markerfacecolor="#f5ab49",markeredgecolor="#293b44",linestyle="none",label="Fault ends")]
    fig.legend(handles=handles,ncol=4,loc="lower center",bbox_to_anchor=(.5,.028),frameon=False)
    fig.text(.065,.023,"XY axes use equal scale inside each panel. Axis limits vary to keep large excursions visible.",fontsize=9.5,color="#516471")
    fig.subplots_adjust(left=.085,right=.985,top=.80,bottom=.16,wspace=.46,hspace=.47)
    save(fig,pdf,"04_paths")

AXES = ("forward", "left", "up")
VMETRICS = tuple(a+"_velocity_rmse_m_s" for a in AXES)
METRICS = METRICS + VMETRICS

def axis_rows(rows):
    pairs=defaultdict(dict)
    for r in rows:
        if r["case"] in ("fore_aft","port_starboard","visibility_fore_aft","visibility_port_starboard"):
            key=tuple(r[k] for k in ("scene","case","level","seed"))
            pairs[key][r["method"]]=r
    for (scene,case,level,seed),pair in pairs.items():
        if case.endswith("fore_aft"):
            other_case=case.replace("fore_aft","port_starboard")
            other=pairs[scene,other_case,level,seed]
            if not np.isclose(float(pair["discard"]["position_rmse_m"]),float(other["discard"]["position_rmse_m"]),rtol=0,atol=1e-9):
                raise ValueError(f"Discard reference differs across beam directions: {scene}, {level}, {seed}")
    by_condition=defaultdict(list)
    for (scene,case,level,seed),pair in pairs.items():
        diff=[float(pair["discard"][k])-float(pair["partial"][k]) for k in VMETRICS]
        by_condition[(scene,case,level)].append(diff)
    return {key:np.asarray(vals) for key,vals in by_condition.items()}

def axis_figure(diffs,pdf):
    fig,axs=plt.subplots(1,2,figsize=(11,6.4))
    heading(fig,"Does a surviving beam pair help along its own direction?","Body-frame velocity RMSE reduction after retaining two beams, in mm/s. Positive values indicate lower error.")
    settings=[("fore_aft","none"),("port_starboard","none"),("visibility_fore_aft","high"),("visibility_port_starboard","high")]
    values=[np.array([np.median(diffs[s,case,lvl],axis=0)*1000 for case,lvl in settings]) for s in SCENES]
    lim=max(abs(v).max() for v in values)*1.04
    norm=colors.TwoSlopeNorm(vmin=-lim,vcenter=0.,vmax=lim)
    cmap=LinearSegmentedColormap.from_list("direction",["#ae591f","#f4f4ee","#16726b"])
    for i,(ax,arr) in enumerate(zip(axs,values)):
        ax.imshow(arr,aspect="auto",norm=norm,cmap=cmap)
        ax.set_yticks(range(4),["Fore–aft","Port–starboard","Fore–aft","Port–starboard"] if i==0 else [])
        ax.set_xticks(range(3),["Forward","Left","Up"]);ax.xaxis.tick_top()
        ax.set_title(SNAME[SCENES[i]],loc="left",pad=34)
        ax.tick_params(axis="both",length=0,pad=8)
        for y in range(4):
            for x in range(3):
                v=arr[y,x]
                ax.text(x,y,f"{v:+.1f}",ha="center",va="center",color="white" if abs(v)/lim>.62 else "#203440",fontsize=13,weight="bold")
        ax.axhline(1.5,color="white",lw=5)
        for spine in ax.spines.values():spine.set_visible(False)
    fig.subplots_adjust(left=.23,right=.97,top=.68,bottom=.16,wspace=.20)
    fig.text(.045,.55,"Original\nimages",fontsize=11,va="center",weight="bold")
    fig.text(.045,.285,"Severely\ndegraded\nimages",fontsize=11,va="center",weight="bold")
    fig.text(.065,.052,"Each cell subtracts the retained-beam error from its paired discard baseline. The degraded rows show medians over three seeds.",fontsize=9.5,color="#516471")
    save(fig,pdf,"05_beam_axes")

def by_visual(visual):
    grouped=defaultdict(list)
    for r in visual:
        grouped[(r["scene"],r["case"],r["level"])].append(r)
    for s in SCENES:
        for c in ("read_noise","visibility"):
            for l in LEVELS:
                g=grouped[s,c,l]
                if {r["seed"] for r in g}!=SEEDS or any(float(r["mean_abs_pixel_delta_8bit"])<=0 for r in g):
                    raise ValueError(f"Missing or unchanged optical inputs: {s}, {c}, {l}")
    return grouped

def visual_median(g,key):
    series=[float(r[key]) for r in g if r[key]!=""]
    return float(np.median(series)) if series else None

def report(summary,rows,visual,diffs):
    vis=by_visual(visual)
    lines=["# 水下定位遇到传感器退化，还能相信哪一部分？","","[打开互动轨迹回放](../../cave_view/published/faults.html) · [观看洞穴双传感器中断示例](showcase/洞穴双传感器中断.mp4) · [下载五页演示图](sensor_faults.pdf)","",
        "我们在 Veliko Okence 洞穴和 Herkules 沉船的两份 Gazebo 航行记录上，逐次改变双目相机、四束 DVL 和 IMU 的输入。在每个场景内，两种算法共享同一段航迹、同一份传感器输入和相同初始条件。实验回答三个问题。估计器是否继续发布位姿？发布的位置离仿真真值有多远？仅剩两束多普勒测速时，哪些方向仍然可用？","",
        "## 两条航线的直观结果",""]
    for s in SCENES:
        rm=lambda c: get(summary,s,c)["position_rmse_m_median"]
        joint=get(summary,s,"camera_dvl_off")
        imu=get(summary,s,"imu_off")
        lines.append(f"- **{ZNAME[s]}。** 正常输入的位置 RMSE 为 {rm('nominal'):.2f} m，单独关闭双目为 {rm('camera_off'):.2f} m，单独关闭 DVL 为 {rm('dvl_off'):.2f} m。两者同时关闭时仍发布 {joint['output_coverage_median']:.0%} 的位姿，但误差达到 {rm('camera_dvl_off'):.2f} m。单独关闭 IMU 后，连续 {imu['longest_output_outage_s_median']:.1f} s 没有输出，恢复后的首条位姿与真值相差 {imu['first_restored_pose_error_m_median']:.2f} m。")
    lines+=["","课程实现依赖 IMU 时钟推进位姿。失去相机和 DVL 时仍有惯性积分，误差会积累。IMU 停止时发布也停止，断档内的位置误差无法直接观测。可以把扬沙遮挡视觉与船体姿态导致 DVL 部分失锁，或多路供电同时中断，作为并发故障的假设来源。本实验测量同一时间窗口内的组合影响，缺少实海共同故障率和根因数据。","",
        "## 如何复核","",
        f"- 共两条航行记录，每条 {len(rows)//(2*len(SCENES))} 组输入，两种声束策略共 {len(rows)} 行运行评分。窗内保持正常、三种单路中断、三种双路中断、全部中断、固定偏置、白噪声、视觉退化与方向性失锁都有独立记录。[全部试次](scores.csv) · [分组中位数及范围](summary.csv)",
        "- 先正常航行，到 45 s 开始注入，85 s 恢复。只在这 40 s 的真实发布时刻比较三维位置，以相同坐标系内的三维欧氏误差计算均方根。姿态误差取相对旋转角。高频真值插值到实际估计时刻。覆盖率按原始 IMU 计划时刻计数。最后一个窗内位姿和恢复后的第一条位姿分别评分。[实验设计与具体参数](实验计划.md)",
        "- 洞穴航线沿 Veliko Okence 实测测站 0–5 往返。45–53 s 为转身，之后进入返程。洞壁、纹理和光照由程序生成。沉船采用 UUV Simulator 的 M/S Herkules 网格，BlueROV2 船体使用 AQUA-SLAM 发布的外形。两条路线的参考位姿都由 Gazebo 独立记录。[场景网格、路线与动力学设置](../../gazebo/README.md)","","- 随机扰动固定三个种子（5220、5221、5222），表中方括号给出最小值和最大值。中断和固定偏置是确定性的，各跑一次。每个场景仅取一条不同航线，这些范围只反映该条航线上人工注入扰动的差异。",
        "- 后端使用 IMU 捷联积分、双目视觉速度和 DVL 束约束。声束不足以求三维速度时，基线丢弃该次 DVL 更新，另一版本保留有效束的径向残差。本文数据来自课程估计器。AQUA-SLAM 原作者后端、回环、建图和实地海试均需另行评价。","",
        "## 完整中断","",
        "各单元格依次是三维位置 RMSE（m）、输出覆盖率、最长断档（s），采用保留声束版本。","",
        "| 中断条件 | 洞穴 | 沉船 |","|---|---:|---:|"]
    for c in BINARY:
        def triplet(s):
            g=get(summary,s,c)
            return f"{cell(g)} / {g['output_coverage_median']:.0%} / {g['longest_output_outage_s_median']:.1f}"
        lines.append(f"| {CASES[c]} | {triplet('cave')} | {triplet('wreck')} |")
    lines+=["","[中断热图](01_outages.png) · [真值和估计轨迹俯视叠图](04_paths.png) · [5 Hz 真值与估计轨迹](trajectories.csv.gz)","",
        "## 噪声强度和共同失效","",
        "以下数值是保留声束版本在故障窗内的位置 RMSE（m）。每一行在同一份原始记录上从轻到重改变参数。绝对误差的变化综合了航行段、扰动方向和现有估计偏差。","",
        "| 场景 | 故障 | 轻 | 中 | 重 |","|---|---|---:|---:|---:|"]
    for c in SINGLE+COMBINED:
        for s in SCENES:
            lines.append("| "+" | ".join([ZNAME[s],CASES[c]]+[cell(get(summary,s,c,lvl)) for lvl in LEVELS])+" |")
    lines+=["","[正常误差归一化后的噪声曲线](02_severity.png)",""]
    for s in SCENES:
        nmono=[]
        for c in SINGLE+COMBINED:
            seq=[get(summary,s,c,l)["position_rmse_m_median"] for l in LEVELS]
            if any(a>b+1e-7 for a,b in zip(seq,seq[1:])):
                nmono.append(CASES[c])
        def fmt(c,l="high"):
            return f"{get(summary,s,c,l)['position_rmse_m_median']:.2f}"
        txt="、".join(nmono) if nmono else "无"
        attitude=" → ".join(f"{get(summary,s,'imu_bias',l)['attitude_rmse_deg_median']:.2f}°" for l in LEVELS)
        lines.append(f"- **{ZNAME[s]}。** 重档 IMU 偏置单独注入时为 {fmt('imu_bias')} m，DVL 单独中断为 {fmt('dvl_off','none')} m，二者同时发生为 {fmt('dvl_off_imu_bias')} m。固定偏置从轻到重时，姿态角 RMSE 依次为 {attitude}。重档光学退化为 {fmt('visibility')} m，重档 IMU 白噪声为 {fmt('imu_white')} m，同时施加为 {fmt('visibility_imu_white')} m。由轻到重有相邻档中位数下降的条件有{txt}。")
    audit=json.loads((ROOT/"input_audit.json").read_text())
    lines+=["","## 实际注入了多少传感器噪声？","",
        "从各自原始 ROS 记录复取故障窗口内的消息，与送给估计器的同一消息逐分量相减。表内分别是四条 DVL 径向通道、三轴加速度、三轴角速度扰动 RMS 的最小值至最大值，选定随机种子 5220。名义强度见实验计划。","",
        "| 航线 | 强度 | 四束 DVL 范围（m/s） | 三轴加速度范围（m/s²） | 三轴角速度范围（°/s） |",
        "|---|---|---:|---:|---:|"]
    for sc in SCENES:
        scene_audit=audit["scenes"][sc]
        for lvl in LEVELS:
            g=scene_audit["noise"][lvl]
            intervals=[]
            for metric in ("dvl_radial_rms_m_s","imu_accel_rms_m_s2","imu_gyro_rms_deg_s"):
                parts=np.asarray(g[metric],dtype=float)
                intervals.append(f"{np.min(parts):.3f}–{np.max(parts):.3f}")
            lines.append("| "+" | ".join((ZNAME[sc],LEVEL_CN[lvl],*intervals))+" |")
    lines+=[""]
    for sc in SCENES:
        entry=audit["scenes"][sc]
        off=entry["outages"]["all_off"]["removed"]
        masks=entry["beam_masks"]
        lines.append(f"- {ZNAME[sc]}窗口原有 {off['imu']} 条 IMU 消息、{off['dvl']} 条 DVL 消息和 {off['visual_velocity']} 个双目前端时刻（含未通过质量门槛的帧对）。同时中断三路时，上述条目全部被移除。DVL 共 {masks['nominal']['total_valid_observations']} 条有效径向观测，前后束或左右束两种遮罩分别屏蔽了 {masks['fore_aft']['observations_suppressed']} 条和 {masks['port_starboard']['observations_suppressed']} 条。")
    same_noise=all(np.allclose(audit["scenes"]["cave"]["noise"][lv][metric],audit["scenes"]["wreck"]["noise"][lv][metric],rtol=0,atol=1e-12)
                   for lv in LEVELS for metric in ("dvl_radial_rms_m_s","imu_accel_rms_m_s2","imu_gyro_rms_deg_s"))
    if same_noise:
        lines+=["","两条航线在每一档的实际 DVL 与 IMU 扰动 RMS 一致。航线、运动状态和视觉输入仍会随场景变化，足以影响最终轨迹误差。"]
    lines+=["","[查看每种中断的实际删减计数和每一束的有效样本](input_audit.json)"]
    lines+=["","## 双目输入到底改变了多少？","",
        "双目左右像素分别注入读出噪声。能见度实验叠加对比度衰减、模糊和读噪，然后重新运行前端。下表依次列出左、右目汇总的平均像素绝对变化（8 位灰度级）、通过前端质量门槛的次数 / 窗内帧对数，以及通过门槛时的速度误差中位数。随机组对三个种子取中位数。","",
        "| 场景 | 条件 | 灰度级变化 | 通过 / 帧对 | 通过时速度误差（m/s） |",
        "|---|---|---:|---:|---:|"]
    for s in SCENES:
        for c,l in [("nominal","none")]+[(c,l) for c in ("read_noise","visibility") for l in LEVELS]:
            g=vis[s,c,l]
            if not g: raise ValueError(f"Missing frontend diagnostics for {s}, {c}, {l}")
            err=visual_median(g,"median_accepted_velocity_error_m_s")
            err_label=f"{err:.3f}" if err is not None else "无通过项"
            lines.append(f"| {ZNAME[s]} | {CASES[c]}{LEVEL_CN[l] if l!='none' else ''} | {visual_median(g,'mean_abs_pixel_delta_8bit'):.2f} | {visual_median(g,'accepted'):.0f} / {visual_median(g,'window_pairs'):.0f} | {err_label} |")
    cam_clean=vis["wreck","nominal","none"]
    cam_read=vis["wreck","read_noise","high"]
    n_accept=[int(r["accepted"]) for r in cam_read]
    if len(set(n_accept))==1 and n_accept[0]==int(cam_clean[0]["accepted"]):
        lines+=["",f"沉船图像加入强读噪后，三个种子均仍有 {n_accept[0]} 次视觉更新通过门槛，但这些更新的速度误差中位数由 {visual_median(cam_clean,'median_accepted_velocity_error_m_s'):.3f} 增至 {visual_median(cam_read,'median_accepted_velocity_error_m_s'):.3f} m/s。只看通过次数会漏掉这类退化。"]
    lines+=["","图像改变量、特征筛选通过率和最终位置 RMSE 衡量不同环节。前端拒绝观测后，后端仍可用 DVL 和 IMU 估计位置。物理浊度、真实扰动频谱和两设备的现场相关性均未标定。[图像诊断明细](vision/visual_stats.csv) · [洞穴原图](vision/cave/nominal.jpg) · [洞穴重度退化](vision/cave/visibility_high_5220.jpg) · [沉船原图](vision/wreck/nominal.jpg) · [沉船重度退化](vision/wreck/visibility_high_5220.jpg)","",
        "## 剩下哪两束，就改善哪个方向吗？","",
        "前后束约束车体前向和竖直速度，左右束约束侧向和竖直速度。两版本共用图像与 IMU，同一束角和同一时刻。表中速度列为配对的“丢弃版本 RMSE 减保留版本 RMSE”，单位 mm/s，正号为改善。位置列给出两个版本的三维 RMSE（m）。原始图像为确定性单次，重度退化图像为三个配对种子的中位数。","",
        "| 场景 | 图像 | 保留束 | 前向改善 | 侧向改善 | 竖直改善 | 位置 RMSE 丢弃 → 保留 |","|---|---|---|---:|---:|---:|---:|"]
    for s in SCENES:
        for c,l in [("fore_aft","none"),("port_starboard","none"),("visibility_fore_aft","high"),("visibility_port_starboard","high")]:
            delta=np.median(diffs[s,c,l],axis=0)*1000
            discard=get(summary,s,c,l,"discard")["position_rmse_m_median"]
            partial=get(summary,s,c,l,"partial")["position_rmse_m_median"]
            label="前后" if c.endswith("fore_aft") else "左右"
            lines.append(f"| {ZNAME[s]} | {'原始' if l=='none' else '重度退化'} | {label} | "+' | '.join(f"{v:+.1f}" for v in delta)+f" | {discard:.2f} → {partial:.2f} |")
    for s in SCENES:
        forward,lateral=(np.median(diffs[s,c,"high"],axis=0)*1000 for c in ("visibility_fore_aft","visibility_port_starboard"))
        counts=[]
        for c in ("visibility_fore_aft","visibility_port_starboard"):
            pair=defaultdict(dict)
            for r in rows:
                if r["scene"]==s and r["case"]==c and r["level"]=="high":
                    pair[r["seed"]][r["method"]]=float(r["position_rmse_m"])
            counts.append(f"{sum(v['partial']<v['discard'] for v in pair.values())}/{len(pair)}")
        lines+=["",f"**{ZNAME[s]}重度退化。** 保留前后束时，前向和侧向速度 RMSE 的配对改善分别为 {forward[0]:+.1f} 和 {forward[1]:+.1f} mm/s。换成左右束，两轴的改善分别为 {lateral[0]:+.1f} 和 {lateral[1]:+.1f} mm/s。按相同种子对比，前后束使 {counts[0]} 组的三维位置误差下降，左右束使 {counts[1]} 组下降。"]
    cave_fore=np.median(diffs["cave","visibility_fore_aft","high"],axis=0)
    if cave_fore[1]>cave_fore[0]:
        lines+=["","洞穴强退化时，前后束更新在侧向产生的总改善甚至超过前向。在这条曲折航线上，尚无法单独确定姿态耦合、转弯与视觉质量各自的贡献。下一步可固定航向或注入时段做控制实验。"]
    lines+=["","方向性应以车体分轴速度和三维位置两组结果一起解读。[分轴速度图](05_beam_axes.png) · [不同视觉退化强度的声束对照](03_partial_beams.png)","",
        "## 在课堂上怎么讲","",
        "1. 先放两条路线的真值和估计叠图，让听众看到相机与 DVL 同断后仍有轨迹，但轨迹会偏。切到 IMU 中断，指出缺口，并展示恢复位置误差。",
        "2. 用热图把一个直观案例扩到所有单路和两路中断，再用三档噪声曲线解释哪项趋势会随场景或航线变化。",
        "3. 以分轴速度图检验算法的主张——保留二维声束约束后，哪一个车体速度方向确实更准？对讲述中选用的场景，同时展示真实输入样帧和各算法得到的位置误差。",
        "4. 下一轮在同一场景设计纵向、横向、上升三条受控航线，复现每条路线，再用独立实测数据校准光学退化和 IMU 偏差。这样可以分辨声束几何的贡献、航线的作用以及真实故障的强度。","",
        "[五张演示图 PDF](sensor_faults.pdf) · [计算与画图脚本](analyze.py) · [ROS bag 回放与干预实现](fusion.py) · [图像干预实现](vision.py)",""]
    (ROOT/"跨场景传感器故障实验.md").write_text("\n".join(lines))

def main():
    rows=read_csv(ROOT/"scores.csv")
    summary=summarize(rows)
    verify(rows,summary)
    visual=read_csv(ROOT/"vision"/"visual_stats.csv")
    by_visual(visual)
    data=[]
    for (scene,case,level,method),group in summary.items():
        reference=get(summary,scene,"nominal",method=method)["position_rmse_m_median"]
        err=group["position_rmse_m_median"]
        data.append(dict(scene=scene,case=case,level=level,method=method,**group,
                         delta_vs_nominal_m=err-reference if err is not None else None,
                         ratio_vs_nominal=err/reference if err is not None else None))
    write_table(ROOT/"summary.csv",data)
    diffs=axis_rows(rows)
    with PdfPages(ROOT/"sensor_faults.pdf") as pdf:
        outages(summary,pdf)
        severity(summary,pdf)
        beams(summary,pdf)
        trajectories(pdf)
        axis_figure(diffs,pdf)
    report(summary,rows,visual,diffs)
    print(f"{len(rows)} scores summarized in {len(summary)} groups; five charts generated.")

if __name__=="__main__":
    main()
