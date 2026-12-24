#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Synthetic unit/smoke test for tools/bag/ros1_to_ros2.py.

Runs inside a temporary directory created with tempfile.TemporaryDirectory().
"""
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from rosbags.rosbag1 import Writer as Ros1Writer
from rosbags.rosbag2 import Reader as Ros2Reader
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

HERE = Path(__file__).resolve().parent
CONVERTER = HERE / "ros1_to_ros2.py"

LIVOX_ROS1_POINT = """
uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line
"""

LIVOX_ROS1_MSG = """
std_msgs/Header header
uint64 timebase
uint32 point_num
uint8 lidar_id
uint8[3] rsvd
livox_ros_driver/CustomPoint[] points
"""

UWB_RANGE_MSG = """
std_msgs/Header header
uint8 requester_id
uint8 responder_id
float32 distance_m
"""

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


def build_synthetic_bag(bag_path: Path):
    ts = get_typestore(Stores.ROS1_NOETIC)
    types = {}
    types.update(get_types_from_msg(LIVOX_ROS1_POINT, "livox_ros_driver/msg/CustomPoint"))
    types.update(get_types_from_msg(LIVOX_ROS1_MSG, "livox_ros_driver/msg/CustomMsg"))
    types.update(get_types_from_msg(UWB_RANGE_MSG, "uwb_driver/msg/Range"))
    ts.register(types)

    Header = ts.types["std_msgs/msg/Header"]
    Time = ts.types["builtin_interfaces/msg/Time"]
    Vector3 = ts.types["geometry_msgs/msg/Vector3"]
    Quaternion = ts.types["geometry_msgs/msg/Quaternion"]
    Imu = ts.types["sensor_msgs/msg/Imu"]
    Image = ts.types["sensor_msgs/msg/Image"]
    CustomPoint = ts.types["livox_ros_driver/msg/CustomPoint"]
    CustomMsg = ts.types["livox_ros_driver/msg/CustomMsg"]
    UwbRange = ts.types["uwb_driver/msg/Range"]

    t_base_ns = 1_700_000_000_000_000_000
    expected = {
        "imu_t": [t_base_ns + 1_000_000, t_base_ns + 6_000_000],
        "img_t": [t_base_ns + 2_000_000],
        "lidar_t": [t_base_ns + 3_000_000],
        "uwb_t": [t_base_ns + 4_000_000, t_base_ns + 8_000_000],
        "timebase": t_base_ns + 3_000_000,
        "lidar_id": 7,
        "rsvd": [1, 2, 3],
        "points": [
            (0, 1.25, -2.5, 3.75, 120, 16, 0),
            (500, -4.0, 5.5, 0.25, 200, 0, 1),
            (1000, 10.0, 0.0, -1.5, 50, 32, 2),
        ],
        "uwb": [
            (10, 20, 3.25),
            (10, 21, 7.5),
        ],
        "img_data": np.array([10, 20, 30, 40, 50, 60], dtype=np.uint8),
        "imu_az": 9.81,
    }

    with Ros1Writer(bag_path) as writer:
        c_imu = writer.add_connection("/livox/imu", "sensor_msgs/msg/Imu", typestore=ts)
        c_img = writer.add_connection("/left_camera/image", "sensor_msgs/msg/Image", typestore=ts)
        c_lidar = writer.add_connection("/livox/lidar", "livox_ros_driver/msg/CustomMsg", typestore=ts)
        c_uwb = writer.add_connection("/uwb_endorange_info", "uwb_driver/msg/Range", typestore=ts)

        for i, t in enumerate(expected["imu_t"]):
            msg = Imu(
                header=Header(seq=i, stamp=Time(sec=t // 10**9, nanosec=t % 10**9), frame_id="imu"),
                orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
                orientation_covariance=np.zeros(9, dtype=np.float64),
                angular_velocity=Vector3(x=0.01 * i, y=-0.02, z=0.03),
                angular_velocity_covariance=np.zeros(9, dtype=np.float64),
                linear_acceleration=Vector3(x=0.1, y=-0.2, z=expected["imu_az"]),
                linear_acceleration_covariance=np.zeros(9, dtype=np.float64),
            )
            writer.write(c_imu, t, ts.serialize_ros1(msg, "sensor_msgs/msg/Imu"))

        t = expected["img_t"][0]
        img = Image(
            header=Header(seq=0, stamp=Time(sec=t // 10**9, nanosec=t % 10**9), frame_id="cam0"),
            height=2,
            width=3,
            encoding="mono8",
            is_bigendian=0,
            step=3,
            data=expected["img_data"],
        )
        writer.write(c_img, t, ts.serialize_ros1(img, "sensor_msgs/msg/Image"))

        t = expected["lidar_t"][0]
        pts = [
            CustomPoint(offset_time=ot, x=x, y=y, z=z, reflectivity=ref, tag=tag, line=line)
            for ot, x, y, z, ref, tag, line in expected["points"]
        ]
        lidar = CustomMsg(
            header=Header(seq=0, stamp=Time(sec=t // 10**9, nanosec=t % 10**9), frame_id="livox"),
            timebase=expected["timebase"],
            point_num=len(pts),
            lidar_id=expected["lidar_id"],
            rsvd=np.array(expected["rsvd"], dtype=np.uint8),
            points=pts,
        )
        writer.write(c_lidar, t, ts.serialize_ros1(lidar, "livox_ros_driver/msg/CustomMsg"))

        for i, (t, (req, resp, dist)) in enumerate(zip(expected["uwb_t"], expected["uwb"])):
            uwb = UwbRange(
                header=Header(seq=i, stamp=Time(sec=t // 10**9, nanosec=t % 10**9), frame_id="uwb"),
                requester_id=req,
                responder_id=resp,
                distance_m=dist,
            )
            writer.write(c_uwb, t, ts.serialize_ros1(uwb, "uwb_driver/msg/Range"))

    return expected


def run_converter(*args, expect_ok=True):
    cmd = [sys.executable, str(CONVERTER), *map(str, args)]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if expect_ok and res.returncode != 0:
        raise AssertionError(f"Command failed ({res.returncode}): {cmd}\nstdout:\n{res.stdout}\nstderr:\n{res.stderr}")
    if not expect_ok and res.returncode == 0:
        raise AssertionError(f"Command unexpectedly succeeded: {cmd}\nstdout:\n{res.stdout}")
    return res


def check_ros2_bag_info(out_dir: Path, expected_topics: dict[str, tuple[str, int]]):
    cmd = f"source /opt/ros/jazzy/setup.bash && ros2 bag info {out_dir}"
    res = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True)
    if res.returncode != 0:
        raise AssertionError(f"ros2 bag info failed:\nstdout:\n{res.stdout}\nstderr:\n{res.stderr}")
    info = res.stdout
    assert "Storage id:        mcap" in info or "Storage id: mcap" in info.replace("  ", " "), (
        f"Expected mcap storage in:\n{info}"
    )
    assert "Compression:       none" in info or "Compression:" not in info or "compression: none" in info.lower(), (
        f"Expected uncompressed bag in:\n{info}"
    )
    metadata = (out_dir / "metadata.yaml").read_text()
    assert "version: 9" in metadata, f"Expected metadata version 9 in:\n{metadata}"
    assert "compression_mode: ''" in metadata or 'compression_mode: ""' in metadata or "compression_mode:" not in metadata, (
        f"Expected uncompressed metadata in:\n{metadata}"
    )

    for topic, (msgtype, count) in expected_topics.items():
        matching = [line for line in info.splitlines() if f"Topic: {topic} " in line]
        assert len(matching) == 1, f"Topic {topic} missing from ros2 bag info:\n{info}"
        line = matching[0]
        assert f"Type: {msgtype}" in line, f"Wrong type for {topic}: {line}"
        assert f"Count: {count}" in line, f"Wrong count for {topic}: {line}"


def check_ros2_readback(out_dir: Path, expected: dict):
    ts = get_typestore(Stores.ROS2_JAZZY)
    types = {}
    types.update(get_types_from_msg(DRIVER2_POINT, "livox_ros_driver2/msg/CustomPoint"))
    types.update(get_types_from_msg(DRIVER2_MSG, "livox_ros_driver2/msg/CustomMsg"))
    ts.register(types)

    msgs_by_topic = {}
    with Ros2Reader(out_dir) as reader:
        for c in reader.connections:
            if c.msgtype not in ts.fielddefs:
                types = get_types_from_msg(c.msgdef.data, c.msgtype)
                missing = {k: v for k, v in types.items() if k not in ts.fielddefs}
                if missing:
                    ts.register(missing)
        for c, t, raw in reader.messages():
            msg = ts.deserialize_cdr(raw, c.msgtype)
            msgs_by_topic.setdefault(c.topic, []).append((c.msgtype, t, msg))

    assert set(msgs_by_topic.keys()) == {
        "/livox/imu",
        "/left_camera/image",
        "/livox/lidar",
        "/uwb_endorange_info",
    }

    # Check CustomMsg
    lidar_msgs = msgs_by_topic["/livox/lidar"]
    assert len(lidar_msgs) == 1
    mtype, t, m = lidar_msgs[0]
    assert mtype == "livox_ros_driver2/msg/CustomMsg"
    assert t == expected["lidar_t"][0]
    assert int(m.timebase) == expected["timebase"]
    assert int(m.point_num) == len(expected["points"])
    assert int(m.lidar_id) == expected["lidar_id"]
    assert list(m.rsvd) == expected["rsvd"]
    assert len(m.points) == len(expected["points"])
    for p, exp in zip(m.points, expected["points"]):
        ot, x, y, z, ref, tag, line = exp
        assert int(p.offset_time) == ot
        assert math.isclose(float(p.x), x, abs_tol=1e-6)
        assert math.isclose(float(p.y), y, abs_tol=1e-6)
        assert math.isclose(float(p.z), z, abs_tol=1e-6)
        assert int(p.reflectivity) == ref
        assert int(p.tag) == tag
        assert int(p.line) == line

    # Check custom UWB message
    uwb_msgs = msgs_by_topic["/uwb_endorange_info"]
    assert len(uwb_msgs) == len(expected["uwb"])
    for (mtype, t, m), exp_t, (req, resp, dist) in zip(uwb_msgs, expected["uwb_t"], expected["uwb"]):
        assert mtype == "uwb_driver/msg/Range"
        assert t == exp_t
        assert int(m.requester_id) == req
        assert int(m.responder_id) == resp
        assert math.isclose(float(m.distance_m), dist, abs_tol=1e-6)

    # Check Imu
    imu_msgs = msgs_by_topic["/livox/imu"]
    assert len(imu_msgs) == len(expected["imu_t"])
    for (_, t, m), exp_t in zip(imu_msgs, expected["imu_t"]):
        assert t == exp_t
        assert math.isclose(float(m.linear_acceleration.z), expected["imu_az"], abs_tol=1e-9)

    # Check Image
    img_msgs = msgs_by_topic["/left_camera/image"]
    assert len(img_msgs) == 1
    _, t, m = img_msgs[0]
    assert t == expected["img_t"][0]
    assert m.encoding == "mono8"
    assert m.width == 3 and m.height == 2
    assert np.array_equal(m.data, expected["img_data"])


def main():
    with tempfile.TemporaryDirectory(prefix="fast_livo2_t1_") as tmp:
        work_dir = Path(tmp)
        in_bag = work_dir / "synth.bag"
        out_all = work_dir / "out_all"
        out_retail = work_dir / "out_retail"

        expected = build_synthetic_bag(in_bag)

        # 1. All-topics mode
        res_all = run_converter(in_bag, out_all)
        print("=== all-topics output ===")
        print(res_all.stdout.strip())

        check_ros2_bag_info(
            out_all,
            {
                "/livox/imu": ("sensor_msgs/msg/Imu", 2),
                "/left_camera/image": ("sensor_msgs/msg/Image", 1),
                "/livox/lidar": ("livox_ros_driver2/msg/CustomMsg", 1),
                "/uwb_endorange_info": ("uwb_driver/msg/Range", 2),
            },
        )
        check_ros2_readback(out_all, expected)

        # 2. --seq retail mode
        res_retail = run_converter(in_bag, out_retail, "--seq", "retail")
        print("=== --seq retail output ===")
        print(res_retail.stdout.strip())

        check_ros2_bag_info(
            out_retail,
            {
                "/livox/imu": ("sensor_msgs/msg/Imu", 2),
                "/left_camera/image": ("sensor_msgs/msg/Image", 1),
                "/livox/lidar": ("livox_ros_driver2/msg/CustomMsg", 1),
            },
        )

        # 3. Guard checks: refuse overwrite, mutual exclusion, missing topic
        res_ow = run_converter(in_bag, out_all, expect_ok=False)
        assert "refusing to overwrite" in res_ow.stderr

        res_mx = run_converter(in_bag, work_dir / "out_mx", "--seq", "retail", "--topics", "/livox/imu", expect_ok=False)
        assert "not allowed with argument" in res_mx.stderr

        res_miss = run_converter(in_bag, work_dir / "out_miss", "--topics", "/does_not_exist", expect_ok=False)
        assert "/does_not_exist" in res_miss.stderr and "/livox/imu" in res_miss.stderr

        print("ALL TESTS PASSED")


if __name__ == "__main__":
    main()
