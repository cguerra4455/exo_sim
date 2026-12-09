#!/usr/bin/env python3
"""Plot a recorded exo_sim run from a ros2 bag.

1. While "ros2 launch exo_sim exo_sim.launch.py" is running, record in a second terminal:
     ros2 bag record -o ~/bags/assist20 /knee/state /knee/target /knee/torque /knee/human_torque
   Let it run about 10 seconds, then press Ctrl+C.
2. Plot the last few strides:
     python3 plot_bag.py ~/bags/assist20 assist20.png --label "exo share 20%"
"""
import argparse
import csv
import math

import matplotlib
matplotlib.use("Agg")  # draw to a file, no window needed
import matplotlib.pyplot as plt
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TORQUE_TOPICS = {"/knee/target": "target", "/knee/torque": "exo", "/knee/human_torque": "human"}


def read_bag(path):
    """Return one row per /knee/state message: time, angle, and the replies to it."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    rows = []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in types:
            continue
        msg = deserialize_message(data, get_message(types[topic]))
        if topic == "/knee/state":
            if not msg.position:
                continue
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            rows.append({"t": t, "angle": msg.position[0],
                         "target": math.nan, "exo": math.nan, "human": math.nan})
        elif topic in TORQUE_TOPICS and rows:
            # The target and both torques are published in reply to the latest
            # knee state, so they belong to the last row.
            rows[-1][TORQUE_TOPICS[topic]] = msg.data
    # Keep only rows where all three replies arrived (drops the start-up).
    return [r for r in rows if not any(math.isnan(r[k]) for k in ("target", "exo", "human"))]


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag", help="folder made by ros2 bag record")
    parser.add_argument("out", help="output image, for example assist20.png")
    parser.add_argument("--label", default="", help="text added to the title")
    parser.add_argument("--strides", type=float, default=3.0, help="how many strides to show")
    parser.add_argument("--stride-time", type=float, default=0.742)
    parser.add_argument("--limit", type=float, default=24.0, help="motor torque limit, N*m")
    args = parser.parse_args()

    rows = read_bag(args.bag)
    if len(rows) < 10:
        raise SystemExit("Not enough data in the bag. Was the launch file running while recording?")

    # Save everything as CSV next to the image, for anyone who wants the numbers.
    csv_path = args.out.rsplit(".", 1)[0] + ".csv"
    with open(csv_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["t", "angle", "target", "exo", "human"])
        writer.writeheader()
        writer.writerows(rows)

    t_end = rows[-1]["t"]
    show = [r for r in rows if r["t"] >= t_end - args.strides * args.stride_time]
    t0 = show[0]["t"]
    t = [r["t"] - t0 for r in show]
    deg = 180.0 / math.pi
    err = [(r["target"] - r["angle"]) * deg for r in rows if r["t"] >= 2.0]
    rms = math.sqrt(sum(e * e for e in err) / len(err)) if err else float("nan")

    fig, (top, bottom) = plt.subplots(2, 1, figsize=(8, 6), sharex=True,
                                      gridspec_kw={"height_ratios": [1.2, 1]})
    title = "Knee exo simulation, runner 022 at 2.5 m/s"
    if args.label:
        title += ", " + args.label
    top.set_title(title)
    top.plot(t, [r["target"] * deg for r in show], "--", color="gray", label="recorded knee angle (target)")
    top.plot(t, [r["angle"] * deg for r in show], color="tab:blue", linewidth=2,
             label="simulated knee (RMS error %.2f deg)" % rms)
    top.set_ylabel("Knee flexion (deg)")
    top.legend(loc="upper left", fontsize=9)
    top.grid(alpha=0.3)

    human = [r["human"] for r in show]
    exo = [r["exo"] for r in show]
    bottom.plot(t, [h + e for h, e in zip(human, exo)], color="black", linewidth=1, label="total")
    bottom.plot(t, human, color="tab:green", linewidth=2, label="runner's muscles")
    bottom.plot(t, exo, color="tab:orange", linewidth=2, label="exo motor")
    bottom.axhline(args.limit, linestyle=":", color="tab:red", label="motor limit")
    bottom.axhline(-args.limit, linestyle=":", color="tab:red")
    bottom.set_ylabel("Knee torque (N*m)")
    bottom.set_xlabel("Time (s)")
    bottom.legend(loc="upper left", fontsize=9, ncol=2)
    bottom.grid(alpha=0.3)

    fig.tight_layout()
    fig.savefig(args.out, dpi=150)
    print("saved %s and %s (%d samples, RMS error %.2f deg)" % (args.out, csv_path, len(rows), rms))


if __name__ == "__main__":
    main()
