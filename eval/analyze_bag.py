#!/usr/bin/env python3
"""Analyze ROS 2 Humble bags. Run with --help for usage and metric definitions."""
import argparse
from bisect import bisect_left
from collections import defaultdict
import json
from math import atan2, cos, hypot, isfinite, sin
from pathlib import Path
import statistics
import sys

TRACKS = ("/voxguard/tracked_obstacles", "/voxguard/tracker_markers")
ODOM = ("/odometry/filtered", "/odom")
LATENCY = ("prompt_ms", "decode_ms", "total_ms")
ANCHOR = "/voxguard/semantic_anchors"
ROOT = Path(__file__).resolve().parent


def number(value):
    return isinstance(value, (float, int)) and not isinstance(value, bool) and isfinite(value)


def read_bag(path):
    import rosbag2_py
    from rclpy.duration import Duration
    from rclpy.serialization import deserialize_message
    from rclpy.time import Time
    from rosidl_runtime_py.utilities import get_message
    from tf2_ros import Buffer, TransformException

    reader = rosbag2_py.SequentialReader()
    # Humble normally uses SQLite3; MCAP is optional.
    storage_id = "mcap" if any(path.glob("*.mcap")) else "sqlite3"
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage_id),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {x.name: x.type for x in reader.get_all_topics_and_types()}
    wanted = set(ODOM + TRACKS + (ANCHOR, "/tf", "/tf_static"))
    classes = {topic: get_message(kind) for topic, kind in types.items()
               if topic in wanted and kind in ("std_msgs/msg/String", "nav_msgs/msg/Odometry",
                                               "tf2_msgs/msg/TFMessage")}
    if not classes or not reader.has_next():
        raise ValueError(f"No supported odometry, TF or JSON messages in {path}")
    tf = Buffer(cache_time=Duration(seconds=86400))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(classes)))
    odom = defaultdict(list)
    frames = defaultdict(list)
    anchors = []
    malformed = 0
    while reader.has_next():
        topic, data, ns = reader.read_next()
        msg = deserialize_message(data, classes[topic])
        if topic in ("/tf", "/tf_static"):
            for transform in msg.transforms:
                setter = tf.set_transform_static if topic.endswith("_static") else tf.set_transform
                setter(transform, "bag")
        elif topic in ODOM:
            odom[topic].append((ns * 1e-9, msg))
        else:
            try:
                payload = json.loads(msg.data)
                if not isinstance(payload, dict):
                    raise ValueError("Expected a JSON object")
            except (AttributeError, ValueError):
                malformed += 1
                continue
            if topic == ANCHOR:
                anchors.append(payload)
            elif isinstance(payload.get("targets"), list):
                frames[topic].append((ns * 1e-9, payload))

    odom_topic = next((topic for topic in ODOM if odom[topic]), None)
    track_topic = next((topic for topic in TRACKS if frames[topic]), None)
    path_samples, map_samples = [], []
    odom_samples = odom.get(odom_topic, [])
    for t, msg in odom_samples:
        p = msg.pose.pose.position
        twist = msg.twist.twist
        if not all(map(number, (p.x, p.y, twist.linear.x, twist.angular.z))):
            continue
        path_samples.append((t, p.x, p.y, twist.linear.x, twist.angular.z, msg.header.frame_id))
        if msg.header.frame_id == "map":
            map_samples.append((t, p.x, p.y))
            continue
        try:
            stamp = Time.from_msg(msg.header.stamp)
            if not stamp.nanoseconds:
                continue
            transform = tf.lookup_transform("map", msg.header.frame_id, stamp).transform
        except (TransformException, ValueError):
            continue
        q, shift = transform.rotation, transform.translation
        # Planar transform from the odometry frame to map.
        yaw = atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        map_samples.append((t, shift.x + cos(yaw)*p.x - sin(yaw)*p.y,
                            shift.y + sin(yaw)*p.x + cos(yaw)*p.y))
    notes = []
    if malformed:
        notes.append(f"Skipped {malformed} malformed JSON messages.")
    if not map_samples and frames.get(track_topic):
        notes.append("No verified map-frame odometry. Tracker ego fallback is deliberately excluded.")
    return path_samples, map_samples, frames.get(track_topic, []), anchors, {
        "odometry_topic": odom_topic, "tracker_topic": track_topic, "notes": notes}


def mean(values):
    return statistics.fmean(values) if values else None


def distribution(values):
    if not values:
        return {"n": 0, "mean": None, "p50": None, "p95": None}
    values = sorted(values)
    i, frac = divmod((len(values) - 1) * 0.95, 1)
    i = int(i)
    return {"n": len(values), "mean": mean(values), "p50": statistics.median(values),
            "p95": values[i] + frac * (values[min(i + 1, len(values) - 1)] - values[i])}


def analyze(data, gap, human_ids):
    odom, mapped, frames, anchors, meta = data
    times = [sample[0] for sample in mapped]
    tracks = defaultdict(list)
    distances = []
    latency = {field: [] for field in LATENCY}
    for anchor in anchors:
        timings = anchor.get("timings")
        for field in LATENCY:
            value = anchor.get(field, timings.get(field) if isinstance(timings, dict) else None)
            if number(value) and value >= 0:
                latency[field].append(value)

    covered = violated = distance_time = 0.0
    last = closest = None
    for t, frame in frames:
        i = bisect_left(times, t)
        ego = None
        if i < len(times) and times[i] == t:
            ego = mapped[i][1:]
        elif 0 < i < len(times) and 0 < times[i] - times[i-1] <= gap:
            ratio = (t - times[i-1]) / (times[i] - times[i-1])
            ego = tuple(a + ratio * (b - a) for a, b in zip(mapped[i-1][1:], mapped[i][1:]))
        nearest = []
        flags = []
        for target in frame["targets"]:
            if not isinstance(target, dict) or target.get("state") == "LOST":
                continue
            x, y = target.get("x"), target.get("y")
            tid = str(target.get("id", "?"))
            if not all(map(number, (x, y))) or (human_ids and tid not in human_ids):
                continue
            tracks[tid].append((t, x, y))
            if ego is None:
                continue
            distance = hypot(ego[0] - x, ego[1] - y)
            margin = target.get("safety_margin", target.get("safety_margin_m", target.get("safetyMargin")))
            valid_margin = number(margin) and margin >= 0
            if valid_margin:
                flags.append(distance < margin)
            else:
                flags.append(None)
            nearest.append((distance, margin if valid_margin else None, ego, (x, y)))
        if not nearest:
            last = None
            distances.append((t, None, None))
            continue
        distance, margin, ego, target_xy = min(nearest, key=lambda item: item[0])
        distances.append((t, distance, margin))
        if closest is None or distance < closest[0]:
            closest = (distance, ego, target_xy)
        violation = True if any(flags) else (None if None in flags else False)
        if last is not None and 0 < t - last[0] <= gap:
            dt = t - last[0]
            distance_time += dt
            if last[1] is not None:
                covered += dt
                violated += dt * last[1]
        last = (t, violation)

    length, intervals = 0.0, 0
    accel = [[], []]
    jerk = [[], []]
    previous = None
    for a, b in zip(odom, odom[1:]):
        dt = b[0] - a[0]
        if not 0 < dt <= gap or a[5] != b[5]:
            previous = None
            continue
        intervals += 1
        length += hypot(b[1] - a[1], b[2] - a[2])
        mid = (a[0] + b[0]) / 2
        values = [(b[i] - a[i])/dt for i in (3, 4)]
        for j, value in enumerate(values):
            accel[j].append(abs(value))
            if previous:
                jerk[j].append(abs((value - previous[1][j])/(mid - previous[0])))
        previous = mid, values

    frame_times = sorted({item[0] for item in frames})
    span = frame_times[-1] - frame_times[0] if len(frame_times) > 1 else 0
    metrics = {
        **meta,
        "task_duration_s": odom[-1][0] - odom[0][0] if len(odom) >= 2 else None,
        "path_length_m": length if intervals else None,
        "min_distance_m": closest[0] if closest else None,
        "violation_rate": violated / covered if covered else None,
        "violation_observed_s": covered,
        "distance_observed_s": distance_time,
        "linear_mean_abs_accel_m_s2": mean(accel[0]),
        "angular_mean_abs_accel_rad_s2": mean(accel[1]),
        "linear_mean_abs_jerk_m_s3": mean(jerk[0]),
        "angular_mean_abs_jerk_rad_s3": mean(jerk[1]),
        "fast_tracking_hz": (len(frame_times) - 1) / span if span > 0 else None,
        "latency_ms": {field: distribution(values) for field, values in latency.items()},
        "human_ids": sorted(human_ids),
        "max_gap_s": gap,
        "definitions": {
            "distance": "Center distance in map, tracked targets except LOST; all IDs unless filtered.",
            "violation": "Any selected target closer than its margin; left-held over adjacent valid frames. Unknown intervals excluded.",
            "task_duration": "First to last odometry sample. Trim bag to task start/end before comparing.",
            "smoothness": "Mean absolute finite-difference acceleration and jerk on odometry twist.",
        },
    }
    return metrics, (odom, mapped, tracks, distances, closest, latency)


def plot(out, data, gap):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    odom, mapped, tracks, distances, closest, latency = data
    plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False,
                         "axes.grid": True, "grid.alpha": 0.25, "figure.facecolor": "white"})

    def line(ax, samples, x_index, y_index, label, **kwargs):
        xs, ys = [], []
        for i, sample in enumerate(samples):
            if i and sample[0] - samples[i-1][0] > gap:
                xs.append(float("nan"))
                ys.append(float("nan"))
            xs.append(sample[x_index])
            ys.append(sample[y_index])
        ax.plot(xs, ys, label=label, **kwargs)

    def save(fig, ax, name, xlabel, ylabel):
        ax.set(xlabel=xlabel, ylabel=ylabel)
        if ax.get_legend_handles_labels()[0]:
            ax.legend(loc="best", fontsize=8)
        if not ax.has_data():
            ax.text(.5, .5, "No usable samples", transform=ax.transAxes, ha="center")
        fig.savefig(out / name, dpi=300, bbox_inches="tight")
        plt.close(fig)

    fig, ax = plt.subplots(figsize=(7.4, 4.5), layout="constrained")
    if mapped:
        line(ax, mapped, 1, 2, "Robot", color="#1d4ed8", linewidth=2)
    elif odom and not tracks and len({x[5] for x in odom}) == 1:
        line(ax, odom, 1, 2, f"Robot ({odom[0][5]})", color="#1d4ed8")
    for tid, trajectory in tracks.items():
        line(ax, trajectory, 1, 2, f"Target {tid}", linestyle="--")
    if closest:
        d, a, b = closest
        ax.plot((a[0], b[0]), (a[1], b[1]), "o-", color="#b91c1c", label=f"Minimum {d:.2f} m")
    ax.set_aspect("equal", adjustable="datalim")
    save(fig, ax, "trajectory_2d.png", "X (m)", "Y (m)")

    fig, ax = plt.subplots(figsize=(7.4, 4.1), layout="constrained")
    if any(d is not None for _, d, _ in distances):
        start = distances[0][0]
        relative = [(t - start, d, margin) for t, d, margin in distances]
        line(ax, relative, 0, 1, "Nearest target", color="#1d4ed8")
        if any(m is not None for _, _, m in relative):
            line(ax, relative, 0, 2, "Nearest target margin", color="#b91c1c", linestyle="--")
    save(fig, ax, "distance_over_time.png", "Time (s)", "Distance (m)")

    fig, ax = plt.subplots(figsize=(7.4, 4.1), layout="constrained")
    values = [(label, latency[key]) for key, label in zip(LATENCY, ("Vision / prefill", "Decode", "Total"))
              if latency[key]]
    if values:
        boxes = ax.boxplot([items for _, items in values], patch_artist=True)
        ax.set_xticks(range(1, len(values) + 1), [label for label, _ in values])
        for box, color in zip(boxes["boxes"], ("#bfdbfe", "#a7f3d0", "#e2e8f0")):
            box.set_facecolor(color)
    save(fig, ax, "latency_breakdown.png", "Inference stage", "Latency (ms)")


def synthetic():
    odom = [(i / 10, i / 10, 0, 1, 0, "map") for i in range(21)]
    mapped = [row[:3] for row in odom]
    frames = [(i / 10, {"targets": [{"id": 1, "x": 1, "y": .5, "safetyMargin": .75}]})
              for i in range(21)]
    anchors = [{"prompt_ms": 350, "decode_ms": 828, "total_ms": 1178}]
    return odom, mapped, frames, anchors, {"notes": ["Synthetic data"], "odometry_topic": "synthetic",
                                          "tracker_topic": "synthetic"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="*", type=Path, help="Bag directories in comparison order")
    parser.add_argument("--self-test", action="store_true", help="Analyze deterministic synthetic data without ROS")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "plots")
    parser.add_argument("--max-gap", type=float, default=.5, help="Reject longer sample intervals, seconds")
    parser.add_argument("--human-id", action="append", default=[], help="Track ID to include, repeatable")
    args = parser.parse_args()
    if args.self_test == bool(args.bags) or not number(args.max_gap) or args.max_gap <= 0:
        parser.error("Provide either bag directories or --self-test and a positive finite --max-gap.")
    names = ["self_test"] if args.self_test else [bag.resolve().name for bag in args.bags]
    if len(set(names)) != len(names):
        parser.error("Bag directory names must be distinct.")
    print("| Experiment | Min m | Violation | Covered s | Task s | Path m | Tracking Hz | VLM mean / P50 / P95 ms |")
    print("|---|---:|---:|---:|---:|---:|---:|---:|")

    def fmt(value):
        return "--" if value is None else f"{value:.3f}"

    details = []
    for index, name in enumerate(names):
        data = synthetic() if args.self_test else read_bag(args.bags[index].resolve())
        metrics, plot_data = analyze(data, args.max_gap, set(args.human_id))
        if args.self_test and args.max_gap == .5 and not args.human_id:
            assert abs(metrics["min_distance_m"] - .5) < 1e-8
            assert abs(metrics["path_length_m"] - 2) < 1e-8
            assert abs(metrics["violation_rate"] - .55) < 1e-8
            assert abs(metrics["fast_tracking_hz"] - 10) < 1e-8
        out = args.output_dir / name
        out.mkdir(parents=True, exist_ok=True)
        plot(out, plot_data, args.max_gap)
        (out / "metrics.json").write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        rate = metrics["violation_rate"]
        values = [fmt(metrics["min_distance_m"]), "--" if rate is None else f"{rate:.1%}"]
        values += [fmt(metrics[key]) for key in ("violation_observed_s", "task_duration_s", "path_length_m",
                                                 "fast_tracking_hz")]
        values += [" / ".join(fmt(metrics["latency_ms"]["total_ms"][key]) for key in ("mean", "p50", "p95"))]
        escaped_name = name.replace("|", r"\|")
        print("| " + " | ".join([escaped_name, *values]) + " |")
        smoothness = [fmt(metrics[key]) for key in ("linear_mean_abs_accel_m_s2", "angular_mean_abs_accel_rad_s2",
                                                   "linear_mean_abs_jerk_m_s3", "angular_mean_abs_jerk_rad_s3")]
        stages = [" / ".join(fmt(metrics["latency_ms"][field][key]) for key in ("mean", "p50", "p95"))
                  for field in LATENCY[:2]]
        details.append("| " + " | ".join([escaped_name, *smoothness, *stages]) + " |")
    print("\n| Experiment | Linear accel m/s² | Angular accel rad/s² | Linear jerk m/s³ | Angular jerk rad/s³ | Prompt mean / P50 / P95 ms | Decode mean / P50 / P95 ms |")
    print("|---|---:|---:|---:|---:|---:|---:|")
    print("\n".join(details))


if __name__ == "__main__":
    try:
        main()
    except (ImportError, OSError, ValueError, RuntimeError) as error:
        print(f"Analysis failed: {error}", file=sys.stderr)
        sys.exit(1)
