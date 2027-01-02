#!/usr/bin/env python3
"""Lossless ROS 2 rosbag2 time-range trimmer with automatic static-segment detection.

Usage (requires `source /opt/ros/humble/setup.bash`):
  Interactive (recommended):
    python3 trim_rosbag.py /path/to/dataset
    python3 trim_rosbag.py
  Non-interactive CLI:
    python3 trim_rosbag.py /path/to/dataset -s 80 -e 370 [-o /path/to/output]
"""

import argparse
import shutil
import sqlite3
import sys
from pathlib import Path

import numpy as np


def _require_rosbag2():
    try:
        import rosbag2_py
        return rosbag2_py
    except ImportError as exc:
        raise SystemExit(
            "找不到 rosbag2_py，请先加载 ROS 2 环境：\n"
            "  source /opt/ros/humble/setup.bash"
        ) from exc


def _detect_storage_id(bag_dir: Path) -> str:
    meta_file = bag_dir / "metadata.yaml"
    if meta_file.is_file():
        for line in meta_file.read_text(encoding="utf-8", errors="ignore").splitlines():
            stripped = line.strip()
            if stripped.startswith("storage_identifier:"):
                val = stripped.split(":", 1)[1].strip().strip("\"'")
                if val:
                    return val
    return "mcap" if any(bag_dir.glob("*.mcap")) else "sqlite3"


def _fmt_sec(sec: float) -> str:
    rounded = round(float(sec), 1)
    return str(int(rounded)) if rounded.is_integer() else f"{rounded:g}"


def _open_reader(rosbag2_py, bag_dir: Path, storage_id: str):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=storage_id),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    return reader


def _pick_image_topic(meta) -> str | None:
    image_topics = [
        info.topic_metadata.name
        for info in meta.topics_with_message_count
        if info.topic_metadata.type == "sensor_msgs/msg/Image" and info.message_count >= 5
    ]
    if not image_topics:
        return None
    for preferred in (
        "/camera/color/image_raw",
        "/camera/infra1/image_rect_raw",
        "/camera/infra2/image_rect_raw",
    ):
        if preferred in image_topics:
            return preferred
    return image_topics[0]


def _extract_image_sample(blob: bytes, msg_cls=None, deserialize=None) -> np.ndarray:
    if deserialize is not None and msg_cls is not None:
        img = deserialize(blob, msg_cls)
        raw = np.frombuffer(img.data, dtype=np.uint8)
        step = max(1, raw.size // 4096)
        return raw[::step].astype(np.int16)
    # Fast fallback: skip CDR header (~128 bytes) and subsample payload.
    raw = np.frombuffer(blob[128:], dtype=np.uint8)
    step = max(1, raw.size // 4096)
    return raw[::step].astype(np.int16)


def _sample_image_diffs(rosbag2_py, bag_dir: Path, storage_id: str, topic: str, t_bag_start: int):
    """Sample ~1 Hz frames and return list of (rel_sec, mean_abs_diff)."""
    try:
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import Image
    except ImportError:
        deserialize_message = None
        Image = None

    sample_interval_ns = int(1.0 * 1e9)
    samples = []
    last_sampled_ts = None

    if storage_id == "sqlite3":
        # Direct SQLite scan skips deserializing other topics and is much faster on multi-GB bags.
        for db_path in sorted(bag_dir.glob("*.db3")):
            con = sqlite3.connect(str(db_path))
            try:
                cur = con.cursor()
                cur.execute("SELECT id FROM topics WHERE name=?", (topic,))
                row = cur.fetchone()
                if not row:
                    continue
                tid = row[0]
                # Fetch timestamps first so we only load BLOBs for ~1 Hz keyframes.
                cur.execute("SELECT id, timestamp FROM messages WHERE topic_id=? ORDER BY timestamp", (tid,))
                selected_ids = []
                for msg_id, ts in cur.fetchall():
                    if last_sampled_ts is None or ts - last_sampled_ts >= sample_interval_ns:
                        selected_ids.append(msg_id)
                        last_sampled_ts = ts
                if not selected_ids:
                    continue
                for msg_id in selected_ids:
                    cur.execute("SELECT timestamp, data FROM messages WHERE id=?", (msg_id,))
                    rec = cur.fetchone()
                    if rec:
                        ts, blob = rec
                        arr = _extract_image_sample(blob, Image, deserialize_message)
                        samples.append(((ts - t_bag_start) * 1e-9, arr))
            finally:
                con.close()
    else:
        reader = _open_reader(rosbag2_py, bag_dir, storage_id)
        reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
        while reader.has_next():
            _, blob, ts = reader.read_next()
            if last_sampled_ts is None or ts - last_sampled_ts >= sample_interval_ns:
                arr = _extract_image_sample(blob, Image, deserialize_message)
                samples.append(((ts - t_bag_start) * 1e-9, arr))
                last_sampled_ts = ts
        del reader

    diffs = []
    for i in range(1, len(samples)):
        t_cur, a_cur = samples[i]
        _, a_prev = samples[i - 1]
        n = min(a_cur.size, a_prev.size)
        if n == 0:
            continue
        diffs.append((t_cur, float(np.mean(np.abs(a_cur[:n] - a_prev[:n])))))
    return diffs


def analyze_static_segments(
    rosbag2_py,
    bag_dir: Path,
    storage_id: str,
    meta,
    margin_sec: float = 4.0,
) -> dict | None:
    """Detect initial and trailing static segments from the bag's primary image stream."""
    topic = _pick_image_topic(meta)
    if topic is None:
        return None
    duration_sec = meta.duration.nanoseconds * 1e-9
    diffs = _sample_image_diffs(rosbag2_py, bag_dir, storage_id, topic, meta.starting_time.nanoseconds)
    if len(diffs) < 4:
        return None

    vals = np.array([d for _, d in diffs], dtype=float)
    # Ignore initial auto-exposure ramp; cap static noise floor so mostly-moving bags never inflate the threshold.
    settled = vals[2:] if vals.size > 4 else vals
    raw_floor = float(np.percentile(settled, 2))
    noise_floor = min(raw_floor, 4.0)
    motion_thresh = max(6.0, noise_floor * 3.0)

    moving = [d >= motion_thresh for _, d in diffs]

    # Find first sustained motion (>= 2 consecutive samples). Ignore isolated t<2.5s exposure settling.
    first_idx = None
    for i in range(len(diffs) - 1):
        if diffs[i][0] < 2.5 and not (i + 2 < len(diffs) and moving[i] and moving[i + 1] and moving[i + 2]):
            continue
        if moving[i] and moving[i + 1]:
            first_idx = i
            break

    if first_idx is None:
        return {
            "topic": topic,
            "duration_sec": duration_sec,
            "noise_floor": raw_floor,
            "motion_thresh": motion_thresh,
            "all_static": True,
            "motion_start": 0.0,
            "motion_end": duration_sec,
            "rec_start": 0.0,
            "rec_end": round(duration_sec, 1),
        }

    # Find last sustained motion (last moving sample adjacent to another moving sample).
    last_idx = first_idx
    for i in range(len(diffs) - 1, first_idx, -1):
        if moving[i] and moving[i - 1]:
            last_idx = i
            break

    # Step back one interval before the first moving diff so motion_start is when motion actually begins.
    motion_start = 0.0 if first_idx == 0 else diffs[first_idx - 1][0]
    motion_end = diffs[last_idx][0]
    rec_start = max(0.0, round(motion_start - margin_sec, 1))
    rec_end = min(round(duration_sec, 1), round(motion_end + margin_sec, 1))
    if rec_end <= rec_start:
        rec_start, rec_end = 0.0, round(duration_sec, 1)

    return {
        "topic": topic,
        "duration_sec": duration_sec,
        "noise_floor": raw_floor,
        "motion_thresh": motion_thresh,
        "all_static": False,
        "motion_start": motion_start,
        "motion_end": motion_end,
        "rec_start": rec_start,
        "rec_end": rec_end,
    }


def _prompt_float(label: str, default: float) -> float:
    while True:
        raw = input(f"{label} [默认 {_fmt_sec(default)}]: ").strip()
        if not raw:
            return float(default)
        try:
            return float(raw)
        except ValueError:
            print("请输入数字（单位：秒）。")


def trim_bag(
    src: Path,
    dst: Path,
    start_sec: float,
    end_sec: float,
    *,
    max_size_gib: float = 2.0,
    overwrite: bool = False,
) -> dict:
    rosbag2_py = _require_rosbag2()
    src = src.expanduser().resolve()
    if not src.is_dir() or not (src / "metadata.yaml").is_file():
        raise ValueError(f"无效的 rosbag2 目录（缺少 metadata.yaml）：{src}")

    storage_id = _detect_storage_id(src)
    reader = _open_reader(rosbag2_py, src, storage_id)
    meta = reader.get_metadata()
    duration_sec = meta.duration.nanoseconds * 1e-9

    if start_sec < 0:
        raise ValueError(f"开始时间不能为负数：{start_sec}")
    if end_sec <= start_sec:
        raise ValueError(f"结束时间（{end_sec}s）必须大于开始时间（{start_sec}s）")
    if start_sec >= duration_sec:
        raise ValueError(f"开始时间（{start_sec}s）超过了 bag 总时长（{duration_sec:.2f}s）")

    effective_end = min(end_sec, duration_sec)
    dst = dst.expanduser().resolve()
    if dst == src:
        raise ValueError("输出目录不能与输入目录相同，请换一个路径。")
    if dst.exists():
        if not overwrite:
            raise FileExistsError(f"输出目录已存在：{dst}（如确认覆盖请加 --overwrite）")
        shutil.rmtree(dst)
    dst.parent.mkdir(parents=True, exist_ok=True)

    t_bag_start = meta.starting_time.nanoseconds
    t_min = t_bag_start + int(round(start_sec * 1e9))
    t_max = t_bag_start + int(round(effective_end * 1e9))

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(
            uri=str(dst),
            storage_id=storage_id,
            max_bagfile_size=int(round(max_size_gib * (1024 ** 3))),
        ),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    for topic_meta in reader.get_all_topics_and_types():
        writer.create_topic(topic_meta)

    counts = {}
    tf_static_cached = []
    first_ts = None
    last_ts = None

    while reader.has_next():
        topic, data, ts = reader.read_next()
        if topic == "/tf_static" and ts < t_min:
            tf_static_cached.append((topic, data))
            continue
        if ts < t_min:
            continue
        if ts > t_max:
            break
        if tf_static_cached:
            for st_topic, st_data in tf_static_cached:
                writer.write(st_topic, st_data, ts)
                counts[st_topic] = counts.get(st_topic, 0) + 1
            tf_static_cached.clear()
        writer.write(topic, data, ts)
        counts[topic] = counts.get(topic, 0) + 1
        if first_ts is None:
            first_ts = ts
        last_ts = ts

    del writer
    del reader

    kept_duration = 0.0 if first_ts is None or last_ts is None else (last_ts - first_ts) * 1e-9
    return {
        "src": src,
        "dst": dst,
        "storage_id": storage_id,
        "total_messages": sum(counts.values()),
        "counts": counts,
        "duration_sec": kept_duration,
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="自动检测静止片段并交互式无损裁剪 ROS 2 rosbag2。")
    parser.add_argument("input", nargs="?", help="输入 rosbag2 目录路径（包含 metadata.yaml）")
    parser.add_argument("-s", "--start", type=float, default=None, help="直接指定开始时间（秒，跳过交互）")
    parser.add_argument("-e", "--end", type=float, default=None, help="直接指定结束时间（秒，跳过交互）")
    parser.add_argument("-o", "--output", default=None, help="输出 rosbag2 目录路径（默认在输入目录同级生成）")
    parser.add_argument("--margin", type=float, default=4.0, help="自动建议裁剪时前后保留的静止缓冲秒数（默认 4.0，不足则全保留）")
    parser.add_argument("--max-size-gib", type=float, default=2.0, help="单个分片上限 GiB（默认 2.0）")
    parser.add_argument("--overwrite", action="store_true", help="若输出目录已存在则直接覆盖")
    args = parser.parse_args(argv)

    rosbag2_py = _require_rosbag2()

    raw_input = args.input or input("请输入 rosbag2 目录路径: ").strip().strip("\"'")
    if not raw_input:
        print("未输入路径，已取消。", file=sys.stderr)
        return 1
    src = Path(raw_input).expanduser().resolve()
    if not src.is_dir() or not (src / "metadata.yaml").is_file():
        print(f"错误：无效的 rosbag2 目录（缺少 metadata.yaml）：{src}", file=sys.stderr)
        return 1

    storage_id = _detect_storage_id(src)
    reader = _open_reader(rosbag2_py, src, storage_id)
    meta = reader.get_metadata()
    duration_sec = meta.duration.nanoseconds * 1e-9
    print(f"输入包：{src}")
    print(f"总时长：{duration_sec:.2f} s | 总消息：{meta.message_count} | 存储格式：{storage_id}")
    for info in meta.topics_with_message_count:
        print(f"  - {info.topic_metadata.name}: {info.message_count}")
    del reader

    default_start = 0.0
    default_end = round(duration_sec, 1)

    interactive = args.start is None or args.end is None
    if interactive:
        print("\n正在自动分析开头与结尾静止片段...")
        analysis = analyze_static_segments(rosbag2_py, src, storage_id, meta, margin_sec=args.margin)
        if analysis is None:
            print("未找到可用于运动检测的图像话题，将使用完整时长作为默认区间。")
        elif analysis["all_static"]:
            print(f"分析话题：{analysis['topic']}（全程未检测到明显运动，静止基线={analysis['noise_floor']:.2f}）")
        else:
            ms, me = analysis["motion_start"], analysis["motion_end"]
            default_start, default_end = analysis["rec_start"], analysis["rec_end"]
            print(f"分析话题：{analysis['topic']}（静止基线={analysis['noise_floor']:.2f}，运动阈值={analysis['motion_thresh']:.2f}）")
            print(f"  - 开头静止：0.0 s → {ms:.1f} s（约 {ms:.1f} s）")
            print(f"  - 有效运动：{ms:.1f} s → {me:.1f} s（约 {me - ms:.1f} s）")
            print(f"  - 结尾静止：{me:.1f} s → {duration_sec:.1f} s（约 {max(0.0, duration_sec - me):.1f} s）")
            print(f"  - 建议裁剪（前后各留 {_fmt_sec(args.margin)} s 静止，不足全保留）：{_fmt_sec(default_start)} s → {_fmt_sec(default_end)} s")
        print()

    start_sec = args.start if args.start is not None else _prompt_float("请输入裁剪开始时间（秒）", default_start)
    end_sec = args.end if args.end is not None else _prompt_float("请输入裁剪结束时间（秒）", default_end)

    default_dst = src.parent / f"{src.name}_trim"
    dst = Path(args.output) if args.output else default_dst
    print(f"输出目录：{dst.expanduser().resolve()}")

    overwrite = args.overwrite
    if dst.expanduser().resolve().exists() and not overwrite and sys.stdin.isatty():
        ans = input(f"输出目录已存在：{dst.expanduser().resolve()}，是否覆盖？[y/N]: ").strip().lower()
        overwrite = ans in ("y", "yes")

    try:
        result = trim_bag(
            src, dst, start_sec, end_sec,
            max_size_gib=args.max_size_gib,
            overwrite=overwrite,
        )
    except Exception as exc:
        print(f"裁剪失败：{exc}", file=sys.stderr)
        return 1

    print(f"\n裁剪完成：{result['dst']}")
    print(f"裁剪后时长：{result['duration_sec']:.2f} s | 保留消息：{result['total_messages']}")
    for topic, count in sorted(result["counts"].items()):
        print(f"  - {topic}: {count}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
