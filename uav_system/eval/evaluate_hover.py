#!/usr/bin/env python3
"""Offline evaluation of independent takeoff_hover_land recordings.

python3 uav_system/eval/evaluate_hover.py flight_data/<session>/flight [more paths ...]
Requires NumPy, SciPy, PyYAML, Matplotlib and a Chinese font. No ROS or hardware access.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.ticker import MaxNLocator
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

NAMES = {"nokov": "NOKOV", "openvins": "OpenVINS"}
GREEN, BLUE, PURPLE, ORANGE = "#007e69", "#235bb2", "#8544b2", "#bf550e"
INK, GRAY = "#14334d", "#47637b"
MAX_GAP = 0.15  # Analysis only: refuse to interpolate across long dropouts.


def rows(path):
    return [x.split() for x in path.read_text().splitlines() if x.strip() and not x.startswith("#")]


def load_pose(folder, name, start):
    a = np.loadtxt(folder / (name + ".txt"), ndmin=2)
    if a.shape[1] != 8 or not np.isfinite(a).all() or np.any(np.diff(a[:, 0]) <= 0):
        raise ValueError(f"{name}: expected finite TUM poses with increasing timestamps")
    a[:, 0] -= start
    return a


def body_pose(a, config):
    # Same sensor-to-body lever arm and rotations as OdometryAdapter.adapt.
    sensor = Rotation.from_quat(a[:, 4:])
    b, w = config["extrinsic"], config["world_alignment"]
    world = Rotation.from_quat(w["rotation_xyzw"])
    xyz = world.apply(a[:, 1:4] + sensor.apply(b["translation_xyz"])) + w["translation_xyz"]
    return xyz, world * sensor * Rotation.from_quat(b["rotation_xyzw"])


def initial(a, xyz, attitude):
    before = (a[:, 0] >= -1) & (a[:, 0] < 0)
    if before.sum() < 3 or np.ptp(a[before, 0]) < 0.8:
        raise ValueError("Insufficient data in the second before TAKEOFF")
    angle = attitude[before].as_euler("ZYX")[:, 0]
    return xyz[before].mean(0), np.angle(np.exp(1j * angle).mean())


def interp(a, p, t):
    if t[0] < a[0, 0] or t[-1] > a[-1, 0]:
        raise ValueError("Position interpolation would require extrapolation")
    return np.column_stack([np.interp(t, a[:, 0], x) for x in p.T])


def length(p):
    return np.linalg.norm(p, axis=1)


def rms(x):
    return np.sqrt(np.mean(x ** 2, axis=0))


def metrics(e):
    r = length(e)
    return np.r_[e.mean(0), rms(e), rms(length(e[:, :2])), rms(r), np.percentile(r, 95), r.max()]


def check_stream(a, name, stop):
    t = a[:, 0]
    ts = t[(t >= -1) & (t <= stop)]
    gaps = np.diff(np.r_[-1, ts, stop])
    if len(ts) < 2 or gaps.max() > MAX_GAP:
        raise ValueError(f"{name}: data missing or gap {gaps.max():.3f} s, check the recording")


class Flight:
    def __init__(self, folder):
        self.folder = folder.resolve()
        self.session = self.folder.parent.name
        suffix = self.folder.name[6:] if self.folder.name.startswith("flight_") else ""
        self.out = self.folder.parent / ("eval" + suffix)
        cfg = yaml.safe_load((folder / "config.yaml").read_text())
        src = cfg["state_source"]
        self.label = NAMES[src]
        self.height = cfg["mission_config"]["height"] * 100
        self.speed = cfg["mission_config"]["climb_rate"]
        times = {r[1]: float(r[0]) for r in rows(folder / "mission.txt")}
        start = times["TAKEOFF"]
        self.h, self.l, self.end = (times[k] - start for k in ("HOVER", "WAIT_LAND", "DONE"))
        self.dur = self.l - self.h
        state = rows(folder / "state.txt")
        self.land = next(float(s[0])-start for s in state
                         if s[1:3] == ["LAND", "1"] and float(s[0]) > times["WAIT_LAND"])
        self.lock = next(float(s[0])-start for s in state
                         if s[1:4] == ["FCU", "1", "0"] and float(s[0])-start >= self.land)
        if not 0 < self.h < self.l <= self.land <= self.lock <= self.end + 0.2:
            raise ValueError("Inconsistent mission or landing timestamps")
        self.bat = np.array([[float(r[0])-start, float(r[2]), 100*float(r[4])] for r in state
                             if r[1] == "BAT" and -2 <= float(r[0])-start <= self.end])
        n, v, p, ev, sp = [load_pose(folder, k, start) for k in
                            ("nokov", "openvins", "px4_odom", "ev", "setpoint")]
        self.hz = []
        for name, a in zip(("NOKOV", "OpenVINS", "PX4", "EV", "Setpoint"), (n, v, p, ev, sp)):
            check_stream(a, name, self.l if name == "Setpoint" else self.lock)
            ts = a[(a[:, 0] >= self.h) & (a[:, 0] < self.l), 0]
            self.hz.append(1 / np.mean(np.diff(ts)))

        def source_config(k):
            return cfg["source_config" if k == src else k + "_config"]

        np0, nq = body_pose(n, source_config("nokov"))
        vp0, vq = body_pose(v, source_config("openvins"))
        origin, yaw = initial(n, np0, nq)
        vi, vy = initial(v, vp0, vq)
        pi, py = initial(p, p[:, 1:4], Rotation.from_quat(p[:, 4:]))
        # Register only translation and yaw at rest, never refit scale or time.
        rv = Rotation.from_euler("z", yaw - vy)
        rp = Rotation.from_euler("z", yaw - py)
        self.angles = np.rad2deg(np.angle(np.exp(1j * np.array([yaw-vy, yaw-py]))))
        keep = (n[:, 0] >= 0) & (n[:, 0] <= min(self.end, p[-1, 0], v[-1, 0]))
        self.t = t = n[keep, 0]
        self.n = (np0[keep] - origin) * 100
        self.v = rv.apply(interp(v, vp0, t) - vi) * 100
        self.p = rp.apply(interp(p, p[:, 1:4], t) - pi) * 100
        # Check EV against the selected source at matching message timestamps.
        samples = ev[(ev[:, 0] >= 0) & (ev[:, 0] < self.land)]
        raw, fixed = (n, np0) if src == "nokov" else (v, vp0)
        _, i, j = np.intersect1d(samples[:, 0], raw[:, 0], return_indices=True)
        self.matches = len(i), len(samples)
        self.ev_diff = length(samples[i, 1:4] - fixed[j]).max()*100 if len(i) else np.nan
        # Exclude the handover hold pose, which can precede the WAIT_LAND event by milliseconds.
        pos = (sp[:, 0] >= self.h) & (sp[:, 0] < self.l)
        self.goal = rp.apply(np.median(sp[pos, 1:4], axis=0) - pi) * 100
        pre = (sp[:, 0] >= 0) & (sp[:, 0] < self.h)
        self.ref = np.vstack(([0, 0], np.c_[sp[pre, 0], (sp[pre, 3] - pi[2])*100],
                              [self.h, self.goal[2]], [self.l, self.goal[2]]))
        self.hover = w = (t >= self.h) & (t < self.l)
        self.late = late = w & (t >= self.l-5)
        self.err = {"PX4": self.p-self.n, "OpenVINS": self.v-self.n}
        self.track = self.n - self.goal
        self.xy = length(self.n[:, :2])
        self.summary = [
            self.dur, self.n[w, 2].mean(), self.p[w, 2].mean(), self.v[w, 2].mean(),
            self.track[w, 2].mean(), rms(self.track[w, 2]), self.xy[w].mean(), self.xy[w].max(),
            self.n[late, 2].mean(), self.n[late, 2].std(), self.xy[-1],
            *[x for e in self.err.values() for x in (e[w, 2].mean(), rms(length(e[w, :2])), rms(length(e[w])))]
        ]

    def save_tables(self):
        self.out.mkdir(exist_ok=True)
        np.savetxt(self.out/"aligned.csv", np.c_[self.t, self.hover, self.n, self.p, self.v],
                   fmt=["%.7f", "%d"]+["%.5f"]*9, delimiter=",", comments="",
                   header="time_s,hover," + ",".join(f"{s}_{k}_cm" for s in ("nokov","px4","openvins") for k in "xyz"))
        with (self.out/"metrics.csv").open("w", newline="") as f:
            out = csv.writer(f)
            out.writerow("window,estimate_minus_reference,frames,bias_x_cm,bias_y_cm,bias_z_cm,rmse_x_cm,rmse_y_cm,rmse_z_cm,rmse_xy_cm,rmse_3d_cm,p95_3d_cm,max_3d_cm".split(","))
            for name, mask in (("hover", self.hover), ("last_5s", self.late), ("takeoff_to_ground", self.t < self.land)):
                if name != "takeoff_to_ground":
                    out.writerow([name, "NOKOV-target", mask.sum(), *metrics(self.track[mask]).round(5)])
                for key, e in self.err.items():
                    out.writerow([name, key+"-NOKOV", mask.sum(), *metrics(e[mask]).round(5)])
        with (self.out/"summary.txt").open("w", encoding="utf-8") as f:
            print(self.session, self.label, "闭环", file=f)
            print(f"目标 {self.height:.1f} cm，爬升 {self.speed:.2f} m/s", file=f)
            print(f"相对 TAKEOFF，悬停 [{self.h:.3f}, {self.l:.3f}) s，落地 {self.land:.3f} s，上锁 {self.lock:.3f} s", file=f)
            print(f"动捕悬停帧数 {self.hover.sum()}，频率（Hz）NOKOV / OpenVINS / PX4 / EV / 设定点", np.round(self.hz, 2), file=f)
            print("起飞至落地 EV 同时间戳匹配 %d/%d，最大位置差 %.6f cm" % (*self.matches, self.ev_diff), file=f)
            print("初始偏航对齐角（度）OpenVINS / PX4", self.angles.round(3), file=f)
            print("悬停目标点在动捕相对坐标系中的位置（cm）", self.goal.round(3), file=f)
            for label, x in zip(LABELS, self.summary):
                print(f"{label}    {x:.3f}", file=f)
            if len(self.bat):
                print(f"记录区间电池最低采样电压 {self.bat[:,1].min():.3f} V，最低电量读数 {self.bat[:,2].min():.0f} %", file=f)
            print(METHOD, file=f)


LABELS = ["悬停时长 / s", "动捕平均高度 / cm", "PX4 平均高度 / cm", "OpenVINS 平均高度 / cm",
          "实际高度 − 目标 / cm", "高度跟踪 RMSE / cm", "平均水平距离 / cm", "最大水平距离 / cm",
          "末 5 秒平均高度 / cm", "末 5 秒高度标准差 / cm", "落地后水平距离 / cm"]
for source in ("PX4", "OpenVINS"):
    LABELS.extend([source + s for s in (" 高度偏差 / cm", " 水平 RMSE / cm", " 三维 RMSE / cm")])

METHOD = """以 NOKOV 机体位姿为参考，使用本轮 config.yaml 的外参将相机 IMU 转到机体参考点。
各轨迹减去 TAKEOFF 前 1 秒各自的位置均值，以平均偏航对齐到动捕坐标系。保留尺度和时间戳。
按 NOKOV 采样时刻线性插值，不外推。水平距离从起飞点算起。目标为 HOVER 段设定点中位数。
定位偏差为估计减动捕。RMSE 为均方根误差，三维 RMSE 对三个方向的误差平方和取均值后开方。
PX4 融合了主定位源。误差也可能包含外参、同步和传输延时的影响。"""


def panels(title, subtitle, xmax):
    fig, axes = plt.subplots(2, 1, figsize=(12, 7.1), sharex=True)
    fig.subplots_adjust(left=.073, right=.978, bottom=.113, top=.788, hspace=.19)
    fig.text(.047, .927, title, fontsize=21, weight="bold", color=INK)
    fig.text(.048, .876, subtitle, fontsize=11, color=GRAY)
    for ax in axes:
        ax.set_xlim(0, xmax)
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#dae3e9", linewidth=.8)
        ax.spines[["top", "right"]].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color("#b4c7d1")
        ax.tick_params(colors=GRAY, length=3, labelsize=10.5, pad=4)
        ax.yaxis.set_label_position("left")
        ax.yaxis.tick_left()
        ax.yaxis.set_major_locator(MaxNLocator(nbins=6, min_n_ticks=4))
        ax.yaxis.labelpad = 3
    fig.align_ylabels(axes)
    axes[1].xaxis.set_major_locator(MaxNLocator(nbins=10, integer=True))
    return fig, axes


def legend(fig, ax):
    fig.legend(*ax.get_legend_handles_labels(), loc="upper right", bbox_to_anchor=(.977, .982),
               ncol=4, frameon=False, fontsize=10.7, handlelength=2.6, columnspacing=1.4, labelcolor=INK)


def stages(axs, f):
    for ax in axs:
        ax.axvspan(f.h, f.l, color="#e4f5f0", zorder=-2)
        for x in (f.h, f.l, f.land, f.lock):
            ax.axvline(x, color="#88a5b7", linestyle=(0, (2, 3)), lw=1)
    for x, label in ((f.h/2, "起飞"), ((f.h+f.l)/2, f"悬停 {f.dur:.2f} s"),
                     ((f.l+f.land)/2, "自动降落"), ((f.land+f.lock)/2, "落地 / 上锁")):
        axs[0].text(x, 1.035, label, transform=axs[0].get_xaxis_transform(),
                    ha="center", va="bottom", fontsize=10.5, color=GRAY)
    axs[1].set_xlabel("进入 TAKEOFF 后的时间 / s", labelpad=9)


def draw_flight(f, errors=False):
    top = f.end
    fig, axs = panels(f.label + (" 闭环 · 定位误差" if errors else " 闭环 · 飞行轨迹"),
                      f"{f.session}     /     目标高度 {f.height:.0f} cm     /     爬升速度 {f.speed:g} m/s", math.ceil(top))
    stages(axs, f)
    a, b = axs
    if errors:
        a.set_ylabel("高度误差 / cm")
        b.set_ylabel("水平位置误差 / cm")
        for key, color in (("PX4", BLUE), ("OpenVINS", PURPLE)):
            e = f.err[key]
            a.plot(f.t, e[:, 2], color=color, label=key + " − NOKOV")
            b.plot(f.t, length(e[:, :2]), color=color)
        a.axhline(0, color=GRAY, lw=.9)
        all_e = f.err.values()
        a.set_ylim(min(0, min(e[:, 2].min() for e in all_e))-2, max(0, max(e[:, 2].max() for e in all_e))+2)
        b.set_ylim(0, 1.12*max(length(e[:, :2]).max() for e in all_e)+.2)
    else:
        a.set_ylabel("相对高度 / cm")
        b.set_ylabel("距起飞点的水平距离 / cm")
        for name, p, color in (("NOKOV", f.n, GREEN), ("PX4", f.p, BLUE), ("OpenVINS", f.v, PURPLE)):
            a.plot(f.t, p[:, 2], color=color, label=name)
            b.plot(f.t, length(p[:, :2]), color=color)
        a.plot(*f.ref.T, color=ORANGE, ls=(0, (5, 3)), label="高度目标")
        pos = (f.n, f.p, f.v)
        a.set_ylim(min(0, min(p[:, 2].min() for p in pos))-3,
                   1.07*max(max(p[:, 2].max() for p in pos), f.height))
        b.set_ylim(0, 1.1*max(length(p[:, :2]).max() for p in pos)+.2)
    legend(fig, a)
    return fig


def table(f):
    fig = plt.figure(figsize=(12, 7.1))
    fig.text(.055, .92, f"{f.label} 闭环 · 悬停跟踪与定位精度", fontsize=21, weight="bold", color=INK)
    fig.text(.055, .867, f"{f.session}    /    悬停 {f.dur:.2f} s    /    悬停设定点相对高度 {f.goal[2]:.2f} cm",
             fontsize=11, color=GRAY)
    for i, (title, indices) in enumerate([("悬停跟踪", range(11)), ("相对动捕的定位误差", range(11,17))]):
        x = .055+.457*i
        w = .431
        fig.text(x, .805, title, fontsize=14, weight="bold", color=INK)
        a = fig.add_axes([x, .765-.048*len(indices), w, .048*len(indices)+.012])
        a.set_axis_off()
        data = [[LABELS[k], f"{f.summary[k]:.2f}"] for k in indices]
        tab = a.table(cellText=data, colLabels=["指标", "本轮结果"],
                      colWidths=[.66, .34], cellLoc="right", bbox=[0,0,1,1])
        tab.auto_set_font_size(False)
        for (r,c),cell in tab.get_celld().items():
            cell.set_facecolor(INK if not r else ("#eef4f7" if r%2 else "#fafcfd"))
            cell.set_edgecolor("white")
            cell.PAD = .05
            cell.set_text_props(ha="right" if c else "left", fontsize=10.4, color="white" if not r else INK)
    fig.text(.512, .40, "统计口径", fontsize=13, color=INK, weight="bold")
    fig.text(.512, .359, "高度偏差为估计值减动捕值，正值表示高估。\n水平误差为同一时刻两条轨迹之间的平面距离。\nRMSE 为均方根误差，所有距离单位均为厘米。",
             va="top", linespacing=1.65, fontsize=10.6, color=GRAY)
    fig.text(.055,.172,"坐标与时间对齐",fontsize=13,weight="bold",color=INK)
    fig.text(.055,.13,"按每轮配置换算机体位姿，使用起飞前 1 秒的位置与偏航对齐。保留原始尺度和时间戳，以动捕采样时刻为准线性插值。\n"
             "按 HOVER 进入至 WAIT_LAND 前统计。跟踪偏差使用记录的悬停目标点。本轮数据仅反映短时悬停表现。", va="top",linespacing=1.7,fontsize=10.7,color=GRAY)
    return fig


def save(fig, folder, stem, pdf):
    pdf.savefig(fig)
    for ext in ("png", "svg"):
        fig.savefig(folder / f"{stem}.{ext}", dpi=190)
    plt.close(fig)


def web_report(f):
    data = np.c_[f.t, f.n, f.p, f.v].round(6).tolist()
    report = dict(name=f.label, session=f.session, h=f.h, l=f.l, lock=f.lock, land=f.land,
                  end=f.end, speed=f.speed, goal=f.goal.tolist(), height=f.height,
                  stats=np.round(f.summary, 5).tolist(), frames=int(f.hover.sum()), data=data,
                  sp=f.ref.round(5).tolist(), bat=f.bat.round(4).tolist(),
                  metrics=[metrics(e[f.hover]).round(4).tolist() for e in (f.track, *f.err.values())])
    template = Path(__file__).with_name("hover_report.html").read_text(encoding="utf-8")
    payload = json.dumps(report, separators=(",", ":"), allow_nan=False)
    page = template.replace("/*FLIGHT*/", payload.replace("<", r"\u003c"))
    (f.out/"report.html").write_text(page, encoding="utf-8")


def evaluate(folder):
    f = Flight(folder/"flight" if (folder/"flight").is_dir() else folder)
    f.save_tables()
    web_report(f)
    with PdfPages(f.out/"flight.pdf") as pdf:
        save(draw_flight(f), f.out, "trajectory", pdf)
        save(draw_flight(f, errors=True), f.out, "errors", pdf)
        save(table(f), f.out, "statistics", pdf)
    print(f.label, f.out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", type=Path, nargs="+", help="flight/ or its parent directory")
    args = parser.parse_args()
    plt.rcParams.update({"font.family":"sans-serif", "font.sans-serif":["Noto Sans CJK SC","Noto Sans CJK JP","SimHei","DejaVu Sans"],
                         "axes.labelcolor":INK, "axes.labelsize":12, "lines.linewidth":2.1,
                         "axes.unicode_minus":False, "pdf.fonttype":3, "svg.fonttype":"path"})
    failures = []
    for folder in args.folders:
        try:
            evaluate(folder)
        except (OSError, KeyError, ValueError, StopIteration, yaml.YAMLError) as exc:
            failures.append(f"{folder}: {exc or 'incomplete flight'}")
    if failures:
        parser.error("\n".join(failures))


if __name__ == "__main__":
    main()
