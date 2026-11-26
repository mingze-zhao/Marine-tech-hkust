"""Summarize the Girona field archive and plot measured depth and DVL status."""
import csv
import hashlib
import io
import json
import os
import tempfile
import zipfile
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "isdn-cave-mpl"))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.colors import LinearSegmentedColormap, Normalize
import numpy as np

DIR = Path(__file__).resolve().parent
BG, PANEL, FG, MUTED = "#081c27", "#102c39", "#eff7f5", "#a9c1c5"
AMBER, CORAL, TEAL = "#ffbc72", "#fd846d", "#5edbc7"


def records(z, name):
    with z.open("full_dataset/" + name + ".txt") as raw:
        yield from csv.DictReader(io.TextIOWrapper(raw))


def render(xyz, t, depth_t, depth, dvl_t, ranks, flag):
    fig = plt.figure(figsize=(14.4, 8.1), facecolor=BG)
    fig.text(.055, .92, "Coves de Cala Viuda", color=FG, fontsize=28, fontweight="bold")
    fig.text(.056, .871, "Field survey   /   Sparus AUV, Costa Brava, Spain   /   July 2013",
             color=MUTED, fontsize=13)
    ax = fig.add_axes([.072, .205, .454, .548], facecolor=PANEL)
    dep = fig.add_axes([.604, .523, .337, .236], facecolor=PANEL)
    dvl = fig.add_axes([.604, .191, .337, .177], facecolor=PANEL)
    for a in (ax, dep, dvl):
        a.tick_params(colors=MUTED, labelsize=9)
        a.grid(color="#45626d", alpha=.35, lw=.6)
        a.set_axisbelow(True)
        for s in a.spines.values():
            s.set_color("#405c66")
    cmap = LinearSegmentedColormap.from_list("elapsed", ["#68e0cf", "#7eb1eb", "#c0a9ea", "#f7c27d"])
    xy = xyz[:, :2]
    track = LineCollection(np.stack((xy[:-1],xy[1:]),axis=1), cmap=cmap,
                           norm=Normalize(0, t[-1]/60), linewidths=2.2, capstyle="round")
    track.set_array(t[:-1]/60)
    ax.add_collection(track)
    ax.autoscale(); ax.set_aspect("equal")
    ax.set_xlabel("Local odometry x (m)", color=MUTED)
    ax.set_ylabel("Local odometry y (m)", color=MUTED)
    ax.set_title("Survey route from onboard odometry", color=FG, fontsize=13,
                 loc="left", pad=12, fontweight="bold")
    ax.scatter(*xy[0], marker="o", s=52, color="#68e0cf", edgecolor=BG, zorder=4)
    ax.scatter(*xy[-1], marker="s", s=45, color="#f7c27d", edgecolor=BG, zorder=4)
    for label, point, offset in [("Start", xy[0], (-10, -13)), ("Finish", xy[-1], (-6, 7))]:
        ax.annotate(label, point, offset, textcoords="offset points", ha="right", color=FG, fontsize=9)
    bar = fig.colorbar(track, cax=fig.add_axes([.137,.119,.325,.012]), orientation="horizontal")
    bar.set_label("Elapsed time (min)",color=MUTED,fontsize=9,labelpad=2)
    bar.ax.tick_params(colors=MUTED,labelsize=8,length=2)
    bar.outline.set_visible(False)
    dep.set_title("Pressure depth",color=FG,fontsize=13,loc="left",pad=12,fontweight="bold")
    dep.plot(depth_t/60, depth, color=TEAL,lw=1.3)
    dep.set_xlim(0, t[-1]/60);dep.set_ylim(20,0)
    dep.set_ylabel("Depth (m)",color=MUTED)
    dep.set_xticks(np.arange(0, 31, 5))
    dvl.set_title("Measured DVL status",color=FG,fontsize=13,loc="left",pad=12,fontweight="bold")
    for j, (group, color) in enumerate([(ranks == 3, "#90aced"), (ranks == 2, AMBER),
                                         (flag == 0, CORAL)]):
        dvl.vlines(dvl_t[group]/60, j-.30, j+.30, color=color, lw=1.)
    dvl.set_yticks([0,1,2],["3 good beams","2 good beams","Speed invalid"])
    dvl.set_ylim(2.7,-.6);dvl.set_xlim(0,t[-1]/60)
    dvl.set_xlabel("Elapsed time (min)", color=MUTED)
    fig.text(.055,.024, "Source: Mallios et al., IJRR (2017) · doi.org/10.1177/0278364917732838"
             "    |    Route is the authors’ dead-reckoning EKF estimate.", fontsize=9, color=MUTED)
    fig.savefig(DIR / "field_survey.png", dpi=160, facecolor=BG)
    plt.close(fig)


def render_event(rows, times, origin):
    manifest = json.loads((DIR/"camera_samples/manifest.json").read_text())
    frame = next(f for f in manifest if f["file"] == "frame_006927.png")
    camera_t = float(frame["stamp_s"]) - origin / 1e9
    event = int(np.argmin(abs(times-camera_t)))
    d = rows[event]
    beam_ok = [int(d["field.dataGood"+str(k)]) for k in range(4)]
    observed = [float(d["field.bottomVelocityBeam"+str(k)]) if beam_ok[k] else None for k in range(4)]
    event_t = float(times[event])
    report = dict(image=frame["file"], camera_elapsed_s=camera_t, dvl_elapsed_s=event_t,
                  image_minus_dvl_ms=1000*(camera_t-event_t), beam_data_good=beam_ok,
                  valid_bottom_radial_m_s=observed, velocityInstFlag=int(d["field.velocityInstFlag"]))
    (DIR/"field_event.json").write_text(json.dumps(report,indent=2)+"\n")
    fig = plt.figure(figsize=(14.4, 8.1), facecolor=BG)
    fig.text(.053,.905,"When only two DVL beams are valid",fontsize=28,color=FG,fontweight="bold")
    fig.text(.055,.854,"Field observation   /   Coves de Cala Viuda, Spain   /   23 min 06 s",
             fontsize=13,color=MUTED)
    im = fig.add_axes([.055,.210,.445,.588])
    im.imshow(plt.imread(DIR/"camera_samples"/frame["file"]),interpolation="none",aspect="equal")
    im.set_axis_off()
    fig.text(.055,.14,f"Downward camera · {camera_t:.3f} s · frame 006927",fontsize=13,color=FG)
    fig.text(.055,.10,"An orange survey cone is visible on the cave floor.",fontsize=11,color=MUTED)
    fig.text(.55,.755,"DVL bottom-track radial measurements",fontsize=16,color=FG,fontweight="bold")
    fig.text(.55,.706,f"LinkQuest NavQuest 600 · {event_t:.3f} s",fontsize=11,color=MUTED)
    for k, v in enumerate(observed):
        y = .618 - .072*k
        fig.text(.55,y,f"Beam {k}",fontsize=14,color=FG)
        fig.text(.685,y,"Good" if v is not None else "Flagged",fontsize=13,color=TEAL if v is not None else CORAL)
        fig.text(.78,y,"—" if v is None else f"{v:+.4f} m/s",fontsize=14,color=FG)
    fig.text(.55,.304,"Instrument velocity flag   0",fontsize=17,color=CORAL,fontweight="bold")
    fig.text(.55,.246,"Two measured projections constrain two components.",fontsize=12,color=FG)
    fig.text(.55,.208,"Recovering full 3D velocity requires another constraint.",fontsize=12,color=FG)
    fig.text(.055,.034,"Field data and original image: Mallios et al. (2017), Universitat de Girona · CC BY-NC-SA 4.0"
             f"    |    Camera–DVL timestamp difference {report['image_minus_dvl_ms']:.1f} ms.",fontsize=9,color=MUTED)
    fig.savefig(DIR/"field_event.png",dpi=160,facecolor=BG)
    plt.close(fig)


def main():
    archive = DIR / "full_dataset.zip"
    if hashlib.md5(archive.read_bytes()).hexdigest() != "a942c73247af688193efc3c988a7fd1c":
        raise ValueError("Archive checksum differs from the Zenodo record")
    with zipfile.ZipFile(archive) as z:
        rows = list(records(z, "odometry"))
        pos = ["field.pose.pose.position."+a for a in "xyz"]
        rot = ["field.pose.pose.orientation."+a for a in "xyzw"]
        stamp = np.array([int(r["field.header.stamp"]) for r in rows], np.int64)
        t = (stamp - stamp[0]) / 1e9
        xyz = np.array([[float(r[k]) for k in pos] for r in rows])
        with (DIR / "field_odometry.csv").open("w") as fp:
            w = csv.writer(fp)
            w.writerow(["stamp_ns","elapsed_s","x_m","y_m","z_down_m","qx","qy","qz","qw"])
            for k, r in enumerate(rows):
                w.writerow([stamp[k],f"{t[k]:.9f}",*[r[n] for n in pos + rot]])
        depth_rows = list(records(z, "depth_sensor"))
        depth_t = (np.array([int(r["field.header.stamp"]) for r in depth_rows])-stamp[0])/1e9
        depth = np.array([float(r["field.depth"]) for r in depth_rows])
        dvl = list(records(z, "dvl_linkquest"))
        dvl_t = (np.array([int(r["field.header.stamp"]) for r in dvl])-stamp[0])/1e9
        ranks = np.array([sum(int(r["field.dataGood"+str(j)]) for j in range(4)) for r in dvl])
        flag = np.array([int(r["field.velocityInstFlag"]) for r in dvl])
        counts={}
        for sensor in ("imu_adis", "imu_xsens_mti", "sonar_micron", "sonar_seaking"):
            with z.open("full_dataset/"+sensor+".txt") as raw:
                counts[sensor] = sum(1 for _ in raw)-1
    delta = np.diff(xyz,axis=0)
    stats=dict(odometry_samples=len(stamp),odometry_duration_s=float(t[-1]),
               odometry_xyz_path_length_m=float(np.linalg.norm(delta,axis=1).sum()),
               odometry_horizontal_path_length_m=float(np.linalg.norm(delta[:,:2],axis=1).sum()),
               odometry_end_to_start_displacement_m=float(np.linalg.norm(xyz[-1]-xyz[0])),
               odometry_xyz_min_m=xyz.min(axis=0).tolist(), odometry_xyz_max_m=xyz.max(axis=0).tolist(),
               pressure_depth_range_m=[float(min(depth)),float(max(depth))],pressure_samples=len(depth),
               dvl_packets=len(ranks),good_beam_counts={str(n): int((ranks==n).sum()) for n in range(5)},
               instrument_speed_validity_by_good_beam_count={
                   str(n): dict(valid=int(((ranks==n)&(flag==1)).sum()), invalid=int(((ranks==n)&(flag==0)).sum()))
                   for n in sorted(set(ranks))},two_good_beam_events_s=dvl_t[ranks==2].tolist(),
               other_sensor_samples=counts)
    (DIR / "field_metrics.json").write_text(json.dumps(stats,indent=2)+"\n")
    render(xyz,t,depth_t,depth,dvl_t,ranks,flag)
    if (DIR/"camera_samples"/"manifest.json").is_file():
        render_event(dvl, dvl_t, int(stamp[0]))


if __name__ == "__main__":
    main()
