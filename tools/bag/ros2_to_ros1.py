#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Convert a ROS 2 bag recorded on the rig (Jazzy, mcap or sqlite3) into a ROS 1 bag for
FAST-LIVO2 / FAST-Calib (Noetic).

  python3 tools/bag/ros2_to_ros1.py IN_BAG_DIR OUT.bag
      [--topics /livox/lidar ...] [--time header|log] [--start S] [--duration S]

* livox_ros_driver2/msg/CustomMsg is renamed to livox_ros_driver/CustomMsg (field-identical);
  the ROS 1 definition text matches livox_ros_driver verbatim so the md5
  matches what FAST-LIVO2 / FAST-Calib instantiate (self-contained; no external files needed).
* Payloads are converted CDR -> ROS 1 serialization by rosbags (adds Header.seq = 0); no
  deserialization, so 20k-point clouds are cheap.
* --time header (default): ROS 1 record time = header.stamp when the message has a header,
  so playback order follows sensor time; --time log keeps the ROS 2 receive time.
"""
import argparse
import struct
import sys
from collections import Counter
from pathlib import Path

from rosbags.rosbag1 import Writer
from rosbags.rosbag2 import Reader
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

# Exact ROS 1 livox_ros_driver definitions verbatim from
# livox_ros_driver msg/{CustomPoint,CustomMsg}.msg
ROS1_LIVOX_MSGS = {
    "livox_ros_driver/msg/CustomPoint": """# Livox costom pointcloud format.

uint32 offset_time      # offset time relative to the base time
float32 x               # X axis, unit:m
float32 y               # Y axis, unit:m
float32 z               # Z axis, unit:m
uint8 reflectivity      # reflectivity, 0~255
uint8 tag               # livox tag
uint8 line              # laser number in lidar
""",
    "livox_ros_driver/msg/CustomMsg": """# Livox publish pointcloud msg format.

Header header             # ROS standard message header
uint64 timebase          # The time of first point
uint32 point_num      # Total number of pointclouds
uint8  lidar_id         # Lidar device id number
uint8[3]  rsvd          # Reserved use
CustomPoint[] points    # Pointcloud data
""",
}

RENAME = {"livox_ros_driver2/msg/CustomMsg": "livox_ros_driver/msg/CustomMsg"}


def ros2_typestore():
    ts = get_typestore(Stores.ROS2_JAZZY)
    types = {}
    for name, text in DRIVER2_MSGS.items():
        types.update(get_types_from_msg(text, name))
    ts.register(types)
    return ts


def ros1_typestore():
    ts = get_typestore(Stores.ROS1_NOETIC)
    types = {}
    for name, text in ROS1_LIVOX_MSGS.items():
        types.update(get_types_from_msg(text, name))
    ts.register(types)
    return ts


def has_header(ts, typename):
    fields = ts.fielddefs[typename][1]
    return bool(fields) and fields[0][0] == "header"


def header_stamp_ns(cdr):
    # CDR: 4-byte encapsulation, then Header.stamp {int32 sec, uint32 nanosec} (alignment 4)
    sec, nsec = struct.unpack_from("<iI", cdr, 4)
    return sec * 1_000_000_000 + nsec


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inbag", type=Path, help="ROS 2 bag directory")
    ap.add_argument("outbag", type=Path, help="output ROS 1 .bag")
    ap.add_argument("--topics", nargs="*", help="topics to keep (default: all)")
    ap.add_argument("--time", choices=("header", "log"), default="header")
    ap.add_argument("--start", type=float, default=0.0, help="skip the first S seconds (log time)")
    ap.add_argument("--duration", type=float, default=0.0, help="keep only S seconds after --start")
    a = ap.parse_args()
    if a.outbag.exists():
        sys.exit(f"{a.outbag} exists; refusing to overwrite")

    r_ts, w_ts = ros2_typestore(), ros1_typestore()
    counts = Counter()
    with Reader(a.inbag) as reader, Writer(a.outbag) as writer:
        conns = [c for c in reader.connections if not a.topics or c.topic in a.topics]
        missing = set(a.topics or []) - {c.topic for c in conns}
        if missing:
            sys.exit(f"topics not in bag: {sorted(missing)}; bag has {sorted(c.topic for c in reader.connections)}")
        out = {}
        for c in conns:
            if c.msgtype not in r_ts.fielddefs:
                sys.exit(f"unknown message type {c.msgtype} on {c.topic}")
            wtype = RENAME.get(c.msgtype, c.msgtype)
            out[c.id] = (writer.add_connection(c.topic, wtype, typestore=w_ts), has_header(r_ts, c.msgtype))
        t0 = reader.start_time + int(a.start * 1e9)
        t1 = t0 + int(a.duration * 1e9) if a.duration > 0 else None
        for c, t_log, raw in reader.messages(connections=conns, start=t0, stop=t1):
            wconn, hdr = out[c.id]
            t = header_stamp_ns(raw) if (a.time == "header" and hdr) else t_log
            writer.write(wconn, t, bytes(r_ts.cdr_to_ros1(raw, c.msgtype)))
            counts[(c.topic, RENAME.get(c.msgtype, c.msgtype))] += 1
    for (topic, typ), n in sorted(counts.items()):
        print(f"{topic:28s} {typ:36s} {n:7d}")
    print(f"wrote {a.outbag}")


if __name__ == "__main__":
    main()
