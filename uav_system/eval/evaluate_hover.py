#!/usr/bin/env python3
"""Offline evaluation of independent hover and figure-eight recordings.

python3 uav_system/eval/evaluate_hover.py flight_data/<session>/flight [more paths ...]
Needs NumPy, SciPy, PyYAML, Node.js, PyGObject (Rsvg 2.0), Pycairo and a Chinese font.
No ROS, desktop or browser required. Keep the JS and HTML templates beside this file.
"""
import argparse
import base64
import csv
import json
import subprocess
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

NAMES = {"nokov": "NOKOV", "openvins": "OpenVINS"}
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
        if "DONE" not in times or "TAKEOFF" not in times:
            raise ValueError("This round did not complete a flight")
        start = times["TAKEOFF"]
        self.eight = "FIGURE_EIGHT" in times
        self.segment = "八字" if self.eight else "悬停"
        self.window = "figure_eight" if self.eight else "hover"
        begin, finish = ("FIGURE_EIGHT", "HOLD_END") if self.eight else ("HOVER", "WAIT_LAND")
        self.h, self.l = times[begin] - start, times[finish] - start
        self.wait, self.end = times["WAIT_LAND"] - start, times["DONE"] - start
        self.dur = self.l - self.h
        state = rows(folder / "state.txt")
        self.land = next(float(s[0])-start for s in state
                         if s[1:3] == ["LAND", "1"] and float(s[0]) > times["WAIT_LAND"])
        self.lock = next(float(s[0])-start for s in state
                         if s[1:4] == ["FCU", "1", "0"] and float(s[0])-start >= self.land)
        if not 0 < self.h < self.l <= self.wait <= self.land <= self.lock <= self.end + 0.2:
            raise ValueError("Inconsistent mission or landing timestamps")
        self.bat = np.array([[float(r[0])-start, float(r[2]), 100*float(r[4])] for r in state
                             if r[1] == "BAT" and -2 <= float(r[0])-start <= self.end])
        n, v, p, ev, sp = [load_pose(folder, k, start) for k in
                            ("nokov", "openvins", "px4_odom", "ev", "setpoint")]
        self.hz = []
        for name, a in zip(("NOKOV", "OpenVINS", "PX4", "EV", "Setpoint"), (n, v, p, ev, sp)):
            check_stream(a, name, self.wait if name == "Setpoint" else self.lock)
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
        # Setpoints use PX4's local frame. Never fit or recenter the target separately.
        sp = sp[sp[:, 0] < self.wait]
        target = rp.apply(sp[:, 1:4] - pi) * 100
        self.ref = np.column_stack((sp[:, 0], target))[sp[:, 0] >= 0]
        self.active = w = (t >= self.h) & (t < self.l)
        self.late = late = w & (t >= self.l-5)
        self.err = {"PX4": self.p-self.n, "OpenVINS": self.v-self.n}
        if self.eight:
            self.track = np.full_like(self.n, np.nan)
            self.track[w] = self.n[w] - interp(sp, target, t[w])
        else:
            pos = (sp[:, 0] >= self.h) & (sp[:, 0] < self.l)
            self.goal = rp.apply(np.median(sp[pos, 1:4], axis=0) - pi) * 100
            self.track = self.n - self.goal
        self.xy = length(self.n[:, :2])
        self.summary = [
            self.dur, self.n[w, 2].mean(), self.p[w, 2].mean(), self.v[w, 2].mean(),
            self.track[w, 2].mean(), rms(self.track[w, 2]), self.xy[w].mean(), self.xy[w].max(),
            self.n[late, 2].mean(), self.n[late, 2].std(), self.xy[-1],
            *[x for e in self.err.values() for x in (e[w, 2].mean(), rms(length(e[w, :2])), rms(length(e[w])))]
        ]

        self.labels = [self.segment + "时长 / s", *LABELS]
        self.method = ("按 FIGURE_EIGHT 至 HOLD_END 前统计。目标为同一时刻插值的记录设定点。"
                       if self.eight else "按 HOVER 至 WAIT_LAND 前统计。目标为悬停段设定点中位数。")

    def save_tables(self):
        self.out.mkdir(exist_ok=True)
        np.savetxt(self.out/"aligned.csv", np.c_[self.t, self.active, self.n, self.p, self.v],
                   fmt=["%.7f", "%d"]+["%.5f"]*9, delimiter=",", comments="",
                   header=f"time_s,{self.window}," + ",".join(f"{s}_{k}_cm" for s in ("nokov","px4","openvins") for k in "xyz"))
        with (self.out/"metrics.csv").open("w", newline="") as f:
            out = csv.writer(f)
            out.writerow("window,estimate_minus_reference,frames,bias_x_cm,bias_y_cm,bias_z_cm,rmse_x_cm,rmse_y_cm,rmse_z_cm,rmse_xy_cm,rmse_3d_cm,p95_3d_cm,max_3d_cm".split(","))
            for name, mask in ((self.window, self.active), ("last_5s", self.late), ("takeoff_to_ground", self.t < self.land)):
                if name != "takeoff_to_ground":
                    out.writerow([name, "NOKOV-target", mask.sum(), *metrics(self.track[mask]).round(5)])
                for key, e in self.err.items():
                    out.writerow([name, key+"-NOKOV", mask.sum(), *metrics(e[mask]).round(5)])
        with (self.out/"summary.txt").open("w", encoding="utf-8") as f:
            print(self.session, self.label, "闭环", file=f)
            print(f"目标 {self.height:.1f} cm，爬升 {self.speed:.2f} m/s", file=f)
            print(f"相对 TAKEOFF，{self.segment} [{self.h:.3f}, {self.l:.3f}) s，落地 {self.land:.3f} s，上锁 {self.lock:.3f} s", file=f)
            print(f"动捕{self.segment}帧数 {self.active.sum()}，频率（Hz）NOKOV / OpenVINS / PX4 / EV / 设定点", np.round(self.hz, 2), file=f)
            print("起飞至落地 EV 同时间戳匹配 %d/%d，最大位置差 %.6f cm" % (*self.matches, self.ev_diff), file=f)
            print("初始偏航对齐角（度）OpenVINS / PX4", self.angles.round(3), file=f)
            if not self.eight:
                print("悬停目标点在动捕相对坐标系中的位置（cm）", self.goal.round(3), file=f)
            for label, x in zip(self.labels, self.summary):
                print(f"{label}    {x:.3f}", file=f)
            if len(self.bat):
                print(f"记录区间电池最低采样电压 {self.bat[:,1].min():.3f} V，最低电量读数 {self.bat[:,2].min():.0f} %", file=f)
            print(METHOD, self.method, file=f)


LABELS = ["动捕平均高度 / cm", "PX4 平均高度 / cm", "OpenVINS 平均高度 / cm",
          "实际高度 − 目标 / cm", "高度跟踪 RMSE / cm", "平均水平距离 / cm", "最大水平距离 / cm",
          "末 5 秒平均高度 / cm", "末 5 秒高度标准差 / cm", "落地后水平距离 / cm"]
for source in ("PX4", "OpenVINS"):
    LABELS.extend([source + s for s in (" 高度偏差 / cm", " 水平 RMSE / cm", " 三维 RMSE / cm")])

METHOD = """以 NOKOV 机体位姿为参考，使用本轮 config.yaml 的外参将相机 IMU 转到机体参考点。
各轨迹减去 TAKEOFF 前 1 秒各自的位置均值，以平均偏航对齐到动捕坐标系。保留尺度和时间戳。
按 NOKOV 采样时刻线性插值，不外推。水平距离从起飞点算起。
定位偏差为估计减动捕。RMSE 为均方根误差，三维 RMSE 对三个方向的误差平方和取均值后开方。
PX4 融合了主定位源。误差也可能包含外参、同步和传输延时的影响。"""


def export_pages(folder, pages):
    """Convert web SVGs directly to PNG and a vector PDF without a display."""
    import cairo
    import gi
    gi.require_version("Rsvg", "2.0")
    from gi.repository import Rsvg

    with cairo.PDFSurface(str(folder/"flight.pdf"), 864, 511.2) as pdf:
        for stem, svg in pages.items():
            (folder/f"{stem}.svg").write_text(svg, encoding="utf-8")
            handle = Rsvg.Handle.new_from_data(svg.encode())
            for surface, width, height in ((pdf, 864, 511.2),
                                           (cairo.ImageSurface(cairo.FORMAT_RGB24, 2280, 1349), 2280, 1349)):
                viewport = Rsvg.Rectangle()
                viewport.width, viewport.height = width, height
                handle.render_document(cairo.Context(surface), viewport)
                if surface is pdf:
                    pdf.show_page()
                else:
                    surface.write_to_png(str(folder/f"{stem}.png"))


def web_report(f):
    data = np.c_[f.t, f.n, f.p, f.v].round(6).tolist()
    report = dict(labels=f.labels, segment=f.segment, method=f.method, folder=f.folder.name,
                  eight=f.eight, name=f.label, session=f.session, h=f.h, l=f.l, lock=f.lock, land=f.land,
                  end=f.end, speed=f.speed, height=f.height, goal=None if f.eight else f.goal.tolist(),
                  stats=np.round(f.summary, 5).tolist(), frames=int(f.active.sum()), data=data,
                  sp=f.ref.round(5).tolist(), bat=f.bat.round(4).tolist(),
                  metrics=[metrics(e[f.active]).round(4).tolist() for e in (f.track, *f.err.values())])
    chart_js = Path(__file__).with_name("hover_charts.js")
    template = Path(__file__).with_name("hover_report.html").read_text(encoding="utf-8")
    payload = json.dumps(report, separators=(",", ":"), allow_nan=False)
    result = subprocess.run(["node", str(chart_js)], input=payload, text=True,
                            encoding="utf-8", stdout=subprocess.PIPE, check=True)
    export_pages(f.out, json.loads(result.stdout))

    # Keep downloads working when report.html is copied away from the eval folder.
    pdf = base64.b64encode((f.out/"flight.pdf").read_bytes()).decode("ascii")
    page = template.replace("/*CHARTS*/", chart_js.read_text(encoding="utf-8"))
    page = page.replace("__PDF__", pdf).replace("/*FLIGHT*/", payload.replace("<", r"\u003c"))
    (f.out/"report.html").write_text(page, encoding="utf-8")


def evaluate(folder):
    if (folder/"flight").is_dir():
        rounds = [p.parent for p in sorted(folder.glob("flight*/mission.txt"))
                  if {"TAKEOFF", "DONE"} <= {r[1] for r in rows(p)}]
        if not rounds:
            raise ValueError("No completed flight in session")
        for path in rounds:
            evaluate(path)
        return
    f = Flight(folder)
    f.save_tables()
    web_report(f)
    print(f.label, f.out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", type=Path, nargs="+", help="flight/ or its parent directory")
    args = parser.parse_args()
    failures = []
    for folder in args.folders:
        try:
            evaluate(folder)
        except (OSError, KeyError, ValueError, StopIteration, yaml.YAMLError, subprocess.CalledProcessError) as exc:
            failures.append(f"{folder}: {exc or 'incomplete flight'}")
    if failures:
        parser.error("\n".join(failures))


if __name__ == "__main__":
    main()
