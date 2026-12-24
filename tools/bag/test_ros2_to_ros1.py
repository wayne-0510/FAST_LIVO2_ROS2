#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Synthetic unit/smoke test for tools/bag/ros2_to_ros1.py.

Symmetric to tools/bag/test_ros1_to_ros2.py; runs in a TemporaryDirectory().
"""
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from rosbags.rosbag1 import Reader as Ros1Reader
from rosbags.rosbag2 import StoragePlugin, Writer as Ros2Writer
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

HERE = Path(__file__).resolve().parent
CONVERTER = HERE / "ros2_to_ros1.py"

DRIVER2_POINT = """
uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line
"""

DRIVER2_MSG = """
std_msgs/Header header
uint64 timebase
uint32 point_num
uint8  lidar_id
uint8[3]  rsvd
livox_ros_driver2/CustomPoint[] points
"""

LIVOX_ROS1_POINT = """# Livox costom pointcloud format.

uint32 offset_time      # offset time relative to the base time
float32 x               # X axis, unit:m
float32 y               # Y axis, unit:m
float32 z               # Z axis, unit:m
uint8 reflectivity      # reflectivity, 0~255
uint8 tag               # livox tag
uint8 line              # laser number in lidar
"""

LIVOX_ROS1_MSG = """# Livox publish pointcloud msg format.

Header header             # ROS standard message header
uint64 timebase          # The time of first point
uint32 point_num      # Total number of pointclouds
uint8  lidar_id         # Lidar device id number
uint8[3]  rsvd          # Reserved use
CustomPoint[] points    # Pointcloud data
"""


def build_synthetic_ros2_bag(bag_dir: Path):
    ts = get_typestore(Stores.ROS2_JAZZY)
    types = {}
    types.update(get_types_from_msg(DRIVER2_POINT, "livox_ros_driver2/msg/CustomPoint"))
    types.update(get_types_from_msg(DRIVER2_MSG, "livox_ros_driver2/msg/CustomMsg"))
    ts.register(types)

    Header = ts.types["std_msgs/msg/Header"]
    Time = ts.types["builtin_interfaces/msg/Time"]
    Vector3 = ts.types["geometry_msgs/msg/Vector3"]
    Quaternion = ts.types["geometry_msgs/msg/Quaternion"]
    Imu = ts.types["sensor_msgs/msg/Imu"]
    Image = ts.types["sensor_msgs/msg/Image"]
    CustomPoint = ts.types["livox_ros_driver2/msg/CustomPoint"]
    CustomMsg = ts.types["livox_ros_driver2/msg/CustomMsg"]

    t_base_ns = 1_700_000_000_000_000_000
    expected = {
        "imu_hdr_t": [t_base_ns + 1_000_000, t_base_ns + 6_000_000],
        "imu_log_t": [t_base_ns + 11_000_000, t_base_ns + 16_000_000],
        "img_hdr_t": [t_base_ns + 2_000_000],
        "img_log_t": [t_base_ns + 12_000_000],
        "lidar_hdr_t": [t_base_ns + 3_000_000],
        "lidar_log_t": [t_base_ns + 13_000_000],
        "timebase": t_base_ns + 3_000_000,
        "lidar_id": 5,
        "rsvd": [4, 5, 6],
        "points": [
            (0, 1.5, -2.25, 3.0, 100, 16, 0),
            (1000, -3.5, 4.0, 0.5, 220, 16, 2),
        ],
        "img_data": np.array([11, 22, 33, 44, 55, 66], dtype=np.uint8),
        "imu_az": 9.81,
    }

    with Ros2Writer(bag_dir, version=9, storage_plugin=StoragePlugin.MCAP) as writer:
        c_imu = writer.add_connection("/livox/imu", "sensor_msgs/msg/Imu", typestore=ts)
        c_img = writer.add_connection("/left_camera/image", "sensor_msgs/msg/Image", typestore=ts)
        c_lidar = writer.add_connection("/livox/lidar", "livox_ros_driver2/msg/CustomMsg", typestore=ts)

        for i, (ht, lt) in enumerate(zip(expected["imu_hdr_t"], expected["imu_log_t"])):
            msg = Imu(
                header=Header(stamp=Time(sec=ht // 10**9, nanosec=ht % 10**9), frame_id="imu"),
                orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
                orientation_covariance=np.zeros(9, dtype=np.float64),
                angular_velocity=Vector3(x=0.01 * i, y=-0.02, z=0.03),
                angular_velocity_covariance=np.zeros(9, dtype=np.float64),
                linear_acceleration=Vector3(x=0.1, y=-0.2, z=expected["imu_az"]),
                linear_acceleration_covariance=np.zeros(9, dtype=np.float64),
            )
            writer.write(c_imu, lt, ts.serialize_cdr(msg, "sensor_msgs/msg/Imu"))

        ht, lt = expected["img_hdr_t"][0], expected["img_log_t"][0]
        img = Image(
            header=Header(stamp=Time(sec=ht // 10**9, nanosec=ht % 10**9), frame_id="cam0"),
            height=2,
            width=3,
            encoding="mono8",
            is_bigendian=0,
            step=3,
            data=expected["img_data"],
        )
        writer.write(c_img, lt, ts.serialize_cdr(img, "sensor_msgs/msg/Image"))

        ht, lt = expected["lidar_hdr_t"][0], expected["lidar_log_t"][0]
        pts = [
            CustomPoint(offset_time=ot, x=x, y=y, z=z, reflectivity=ref, tag=tag, line=line)
            for ot, x, y, z, ref, tag, line in expected["points"]
        ]
        lidar = CustomMsg(
            header=Header(stamp=Time(sec=ht // 10**9, nanosec=ht % 10**9), frame_id="livox"),
            timebase=expected["timebase"],
            point_num=len(pts),
            lidar_id=expected["lidar_id"],
            rsvd=np.array(expected["rsvd"], dtype=np.uint8),
            points=pts,
        )
        writer.write(c_lidar, lt, ts.serialize_cdr(lidar, "livox_ros_driver2/msg/CustomMsg"))

    return expected


def run_converter(*args, expect_ok=True):
    cmd = [sys.executable, str(CONVERTER), *map(str, args)]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if expect_ok and res.returncode != 0:
        raise AssertionError(
            f"Command failed ({res.returncode}): {cmd}\nstdout:\n{res.stdout}\nstderr:\n{res.stderr}"
        )
    if not expect_ok and res.returncode == 0:
        raise AssertionError(f"Command unexpectedly succeeded: {cmd}\nstdout:\n{res.stdout}")
    return res


def read_ros1_bag(bag_path: Path):
    ts = get_typestore(Stores.ROS1_NOETIC)
    types = {}
    types.update(get_types_from_msg(LIVOX_ROS1_POINT, "livox_ros_driver/msg/CustomPoint"))
    types.update(get_types_from_msg(LIVOX_ROS1_MSG, "livox_ros_driver/msg/CustomMsg"))
    ts.register(types)

    msgs_by_topic = {}
    with Ros1Reader(bag_path) as reader:
        for c, t, raw in reader.messages():
            msg = ts.deserialize_ros1(raw, c.msgtype)
            msgs_by_topic.setdefault(c.topic, []).append((c.msgtype, t, msg))
    return msgs_by_topic


def main():
    with tempfile.TemporaryDirectory(prefix="fast_livo2_r2r1_") as tmp:
        work = Path(tmp)
        in_bag = work / "synth_ros2"
        out_hdr = work / "out_hdr.bag"
        out_log = work / "out_log.bag"
        out_sub = work / "out_sub.bag"

        expected = build_synthetic_ros2_bag(in_bag)

        # 1. Default (--time header)
        run_converter(in_bag, out_hdr)
        msgs = read_ros1_bag(out_hdr)
        assert set(msgs.keys()) == {"/livox/imu", "/left_camera/image", "/livox/lidar"}

        # Check CustomMsg rename & fields & header timestamp
        lidar_msgs = msgs["/livox/lidar"]
        assert len(lidar_msgs) == 1
        mtype, t, m = lidar_msgs[0]
        assert mtype == "livox_ros_driver/msg/CustomMsg"
        assert t == expected["lidar_hdr_t"][0]
        assert int(m.timebase) == expected["timebase"]
        assert int(m.point_num) == len(expected["points"])
        assert int(m.lidar_id) == expected["lidar_id"]
        assert list(m.rsvd) == expected["rsvd"]
        assert len(m.points) == len(expected["points"])
        for p, (ot, x, y, z, ref, tag, line) in zip(m.points, expected["points"]):
            assert int(p.offset_time) == ot
            assert math.isclose(float(p.x), x, abs_tol=1e-6)
            assert math.isclose(float(p.y), y, abs_tol=1e-6)
            assert math.isclose(float(p.z), z, abs_tol=1e-6)
            assert int(p.reflectivity) == ref
            assert int(p.tag) == tag
            assert int(p.line) == line

        # Check Imu
        imu_msgs = msgs["/livox/imu"]
        assert len(imu_msgs) == 2
        for (_, t, m), exp_t in zip(imu_msgs, expected["imu_hdr_t"]):
            assert t == exp_t
            assert math.isclose(float(m.linear_acceleration.z), expected["imu_az"], abs_tol=1e-9)

        # Check Image
        img_msgs = msgs["/left_camera/image"]
        assert len(img_msgs) == 1
        _, t, m = img_msgs[0]
        assert t == expected["img_hdr_t"][0]
        assert m.encoding == "mono8"
        assert m.width == 3 and m.height == 2
        assert np.array_equal(m.data, expected["img_data"])

        # 2. --time log preserves ROS 2 receive timestamps
        run_converter(in_bag, out_log, "--time", "log")
        msgs_log = read_ros1_bag(out_log)
        assert [t for _, t, _ in msgs_log["/livox/imu"]] == expected["imu_log_t"]
        assert msgs_log["/livox/lidar"][0][1] == expected["lidar_log_t"][0]

        # 3. --topics filter
        run_converter(in_bag, out_sub, "--topics", "/livox/imu")
        msgs_sub = read_ros1_bag(out_sub)
        assert set(msgs_sub.keys()) == {"/livox/imu"}

        # 4. Guard checks
        res_ow = run_converter(in_bag, out_hdr, expect_ok=False)
        assert "refusing to overwrite" in res_ow.stderr
        res_miss = run_converter(in_bag, work / "out_miss.bag", "--topics", "/nope", expect_ok=False)
        assert "/nope" in res_miss.stderr

        print("ALL ros2_to_ros1 TESTS PASSED")


if __name__ == "__main__":
    main()
