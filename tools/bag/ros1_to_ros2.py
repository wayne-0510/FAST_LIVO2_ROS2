#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Convert a ROS 1 bag (Noetic) into an uncompressed ROS 2 Jazzy MCAP bag (metadata v9).

  python3 tools/bag/ros1_to_ros2.py IN.bag OUT_DIR
      [--seq retail|eee01] [--topics /t1 /t2 ...] [--start S] [--duration S]

* livox_ros_driver/msg/CustomMsg is renamed to livox_ros_driver2/msg/CustomMsg
  (field-identical) using the exact livox_ros_driver2 definitions.
* Custom message types absent from the built-in typestores (e.g. uwb_driver/*) are
  registered from the embedded ROS 1 bag msgdef.
* Payloads are converted ROS 1 -> CDR by rosbags without deserialization (drops
  ROS 1 Header.seq).
* Preserves ROS 1 bag recording timestamps (t_log).
* Output uses uncompressed MCAP storage with ROS 2 Jazzy metadata version 9.
"""
import argparse
import sys
from collections import Counter
from pathlib import Path

from rosbags.rosbag1 import Reader
from rosbags.rosbag2 import StoragePlugin, Writer
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

# Exact livox_ros_driver2 definitions (github.com/Livox-SDK/livox_ros_driver2, msg/)
DRIVER2_MSGS = {
    "livox_ros_driver2/msg/CustomPoint": """
uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line
""",
    "livox_ros_driver2/msg/CustomMsg": """
std_msgs/Header header
uint64 timebase
uint32 point_num
uint8  lidar_id
uint8[3]  rsvd
livox_ros_driver2/CustomPoint[] points
""",
}

RENAME = {"livox_ros_driver/msg/CustomMsg": "livox_ros_driver2/msg/CustomMsg"}

SEQ_PRESETS = {
    "retail": [
        "/livox/lidar",
        "/livox/imu",
        "/left_camera/image",
    ],
    "eee01": [
        "/os1_cloud_node1/points",
        "/imu/imu",
        "/left/image_raw",
        "/uwb_endorange_info",
        "/uwb_exorange_info",
        "/leica/pose/relative",
    ],
}

SEQ_OUTPUT_HINTS = {
    "retail": "~/Datasets/ros2/retail",
    "eee01": "~/Datasets/ros2/eee01",
}


def ros2_typestore():
    ts = get_typestore(Stores.ROS2_JAZZY)
    types = {}
    for name, text in DRIVER2_MSGS.items():
        types.update(get_types_from_msg(text, name))
    ts.register(types)
    return ts


def register_missing(ts, msgdef_text, msgtype):
    types = get_types_from_msg(msgdef_text, msgtype)
    missing = {k: v for k, v in types.items() if k not in ts.fielddefs}
    if missing:
        ts.register(missing)


def main():
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument("inbag", type=Path, help="input ROS 1 .bag file")
    ap.add_argument(
        "out_dir",
        type=Path,
        help="output ROS 2 bag directory (e.g. ~/Datasets/ros2/retail or ~/Datasets/ros2/eee01)",
    )
    sel = ap.add_mutually_exclusive_group()
    sel.add_argument(
        "--seq",
        choices=tuple(SEQ_PRESETS.keys()),
        help=(
            "preset topic selection "
            f"(retail -> {SEQ_OUTPUT_HINTS['retail']}, "
            f"eee01 -> {SEQ_OUTPUT_HINTS['eee01']})"
        ),
    )
    sel.add_argument(
        "--topics",
        nargs="+",
        help="topics to keep (default: all topics in IN.bag)",
    )
    ap.add_argument("--start", type=float, default=0.0, help="skip the first S seconds (log time)")
    ap.add_argument("--duration", type=float, default=0.0, help="keep only S seconds after --start")
    a = ap.parse_args()

    if a.out_dir.exists():
        sys.exit(f"{a.out_dir} exists; refusing to overwrite")

    requested = SEQ_PRESETS[a.seq] if a.seq else a.topics
    w_ts = ros2_typestore()
    counts = Counter()

    with Reader(a.inbag) as reader, Writer(a.out_dir, version=9, storage_plugin=StoragePlugin.MCAP) as writer:
        conns = [c for c in reader.connections if not requested or c.topic in requested]
        if requested:
            missing = set(requested) - {c.topic for c in conns}
            if missing:
                available = sorted(c.topic for c in reader.connections)
                sys.exit(f"topics not in bag: {sorted(missing)}; bag has {available}")

        out = {}
        for c in conns:
            wtype = RENAME.get(c.msgtype, c.msgtype)
            if wtype not in w_ts.fielddefs:
                # Only register types absent from w_ts so ROS 2 std_msgs/msg/Header (no seq) is preserved.
                register_missing(w_ts, c.msgdef.data, wtype)
            out[c.id] = (writer.add_connection(c.topic, wtype, typestore=w_ts), wtype)

        t0 = reader.start_time + int(a.start * 1e9) if reader.start_time is not None else None
        t1 = (t0 + int(a.duration * 1e9)) if (t0 is not None and a.duration > 0) else None
        for c, t_log, raw in reader.messages(connections=conns, start=t0, stop=t1):
            wconn, wtype = out[c.id]
            # rosbags 0.11.11 generate_ros1_to_cdr unconditionally skips 4 bytes for std_msgs/msg/Header.seq,
            # so ros1_to_cdr must be invoked on the ROS 2 typestore (w_ts), not Stores.ROS1_NOETIC.
            writer.write(wconn, t_log, bytes(w_ts.ros1_to_cdr(raw, wtype)))
            counts[(c.topic, wtype)] += 1

    for (topic, typ), n in sorted(counts.items()):
        print(f"{topic:28s} {typ:36s} {n:7d}")
    print(f"wrote {a.out_dir}")


if __name__ == "__main__":
    main()
