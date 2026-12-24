# FAST_LIVO2_ROS2

[![CI](https://github.com/wayne-0510/FAST_LIVO2_ROS2/actions/workflows/ci.yml/badge.svg)](https://github.com/wayne-0510/FAST_LIVO2_ROS2/actions/workflows/ci.yml)
[![License: GPL-2.0](https://img.shields.io/badge/license-GPL--2.0-blue.svg)](LICENSE)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314e.svg)](https://docs.ros.org/en/jazzy/)

ROS 2 Jazzy port of [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2), a direct
LiDAR-inertial-visual odometry and mapping system. The estimator lives in a ROS-agnostic C++
library, with thin ROS adapters on top.

> This is an unofficial port and is not affiliated with the original authors. If you use it in
> academic work, please cite the [FAST-LIVO2 paper](#citation).

## Highlights

- **Verified against upstream.** Offline replays are deterministic and checked bit for bit against
  locked reference trajectories; on NTU-VIRAL `eee_01` the ATE is 2.77 cm. See [verification](docs/verification.md).
- **ROS-free core.** `fast_livo_core` builds with plain CMake and can be embedded or unit-tested without ROS.
- **ROS 2 conventions.** Composable node, REP-105 frames with an optional prefix, explicit QoS,
  declared parameters and layered YAML profiles.
- **Offline runner.** Processes a rosbag2 file directly, without playback timing effects.
- **Runs on Jetson Orin Nano.** Offline processing stays within the 100 ms budget of a 10 Hz LiDAR
  on nearly every frame (see [Performance](#performance)).

## Packages

| Package | Build | Contents |
|---|---|---|
| [`fast_livo_core`](fast_livo_core) | CMake | Estimator, preprocessing, map export. No ROS dependency |
| [`fast_livo_ros2`](fast_livo_ros2) | ament_cmake | Component node, offline runner, launch files, configs |
| [`third_party/livox_ros_driver2`](third_party/livox_ros_driver2) | ament_cmake | Livox message definitions only |

## Requirements

- Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html), x86_64 or aarch64
- PCL 1.14, OpenCV 4.6, Eigen 3.4 and yaml-cpp, all from the Ubuntu archive (installed by `rosdep` below)

## Build

```bash
git clone https://github.com/wayne-0510/FAST_LIVO2_ROS2.git
cd FAST_LIVO2_ROS2
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths fast_livo_core fast_livo_ros2 --ignore-src -y --skip-keys livox_ros_driver2
colcon build --base-paths third_party/livox_ros_driver2 . --symlink-install
source install/setup.bash
```

`third_party/livox_ros_driver2` contains only the Livox message definitions. If your workspace already
has the full [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2), leave that path out of
`--base-paths`.

<details>
<summary>Building on Jetson (JetPack)</summary>

JetPack replaces Ubuntu's OpenCV 4.6 development files with 4.8, while `cv_bridge` is linked against 4.6.
Mixing the two in one process is unsafe. Unpack the Ubuntu 4.6 `-dev` packages into a private directory
and point CMake at it:

```bash
colcon build --base-paths third_party/livox_ros_driver2 . --symlink-install \
  --cmake-args -DOpenCV_DIR=/path/to/opencv-4.6/usr/lib/aarch64-linux-gnu/cmake/opencv4
```

Limit parallelism on 8 GB boards, for example with `MAKEFLAGS=-j3` and `--executor sequential`.
Check the result with `ldd`: only `libopencv_*.so.406` should appear.

</details>

## Usage

### Live node

```bash
ros2 launch fast_livo_ros2 avia.launch.py        # Livox Avia + camera
ros2 launch fast_livo_ros2 ntu_viral.launch.py   # Ouster OS1-16, NTU-VIRAL
ros2 launch fast_livo_ros2 fast_livo.launch.py \
  params_file:=/path/to/my_sensor.yaml rviz:=true
```

Run `ros2 launch fast_livo_ros2 fast_livo.launch.py --show-args` for every option, including
`profile:=companion_orin`, `frame_prefix`, input topics and QoS.
`rviz:=true` needs `ros-jazzy-rviz2`.

### Offline runner

```bash
ros2 run fast_livo_ros2 fast_livo_offline <bag_dir> \
  --params fast_livo_ros2/config/avia.yaml --out output/my_run
```

It writes the trajectory (TUM format) and per-step timings to the output directory.

### Topics

| Direction | Topic | Type |
|---|---|---|
| in | `~/input/lidar` | `livox_ros_driver2/CustomMsg` (Livox) or `sensor_msgs/PointCloud2` |
| in | `~/input/imu` | `sensor_msgs/Imu` |
| in | `~/input/image` | `sensor_msgs/Image` through `image_transport` |
| out | `~/odometry`, `~/odometry/imu_rate` | `nav_msgs/Odometry` |
| out | `~/path` | `nav_msgs/Path` |
| out | `~/cloud_registered`, `~/cloud_effected`, `~/visual_submap` | `sensor_msgs/PointCloud2` |
| out | `~/image_rgb` | `sensor_msgs/Image` |
| out | `~/planes` | `visualization_msgs/MarkerArray` |
| service | `~/save_map` | `std_srvs/Trigger` |

### Your own sensors

Copy the closest file in [`fast_livo_ros2/config`](fast_livo_ros2/config) and set the camera intrinsics,
LiDAR-IMU extrinsics (`extrin_calib.extrinsic_T/R`), LiDAR-camera extrinsics (`Rcl`/`Pcl`), time offsets
and topics. The bundled values belong to public datasets and will not work on other hardware.
Sensors must share a synchronized clock. `tools/convert_config.py` converts upstream ROS 1 configs.

### Datasets

Results use `Retail_Street` from the
[FAST-LIVO2 dataset](https://github.com/hku-mars/FAST-LIVO2#14-our-associate-dataset-fast-livo2-dataset) and
`eee_01` from [NTU-VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/). Datasets are not included and
have their own licenses. Convert ROS 1 bags with `tools/bag/ros1_to_ros2.py`
(needs `pip install rosbags numpy`).

## Performance

Offline, full sequences, 4 threads, 10 Hz LiDAR. Jetson Orin Nano 8 GB in 25 W mode with the
`companion_orin` profile.

| Sequence | Mean per frame | p95 | Frames over 100 ms | Peak memory |
|---|---|---|---|---|
| `Retail_Street` (135 s) | 56.5 ms | 67.3 ms | 0.1% | 735 MB |
| `eee_01` (399 s) | 54.2 ms | 74.1 ms | 0.4% | 2697 MB |

## Known limitations

- The visual map is never pruned, so memory grows with the explored area.
- Trajectories are bit-identical across runs and thread counts on one architecture, but not between
  x86_64 and aarch64.
- The live node has not yet been validated with physical sensors on Jetson.

## Documentation

- [Architecture](docs/architecture.md): core API, threading, frames and configuration
- [Verification](docs/verification.md): how the port was checked, known differences and gaps
- [Development guide](docs/development.md): tests, compiler flags and performance tools
- [Contributing](CONTRIBUTING.md) and [changelog](CHANGELOG.md)

## Citation

```bibtex
@article{zheng2024fastlivo2,
  title   = {FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry},
  author  = {Zheng, Chunran and Xu, Wei and Zou, Zuhao and Hua, Tong and Yuan, Chongjian and He, Dongjiao and Zhou, Bingyang and Liu, Zheng and Lin, Jiarong and Zhu, Fangcheng and others},
  journal = {arXiv preprint arXiv:2408.14035},
  year    = {2024}
}
```

## License

Released under GPL-2.0, inherited from FAST-LIVO2; see [LICENSE](LICENSE). The upstream authors ask that
commercial users contact Chunran Zheng <zhengcr@connect.hku.hk> and Prof. Fu Zhang <fuzhang@hku.hk> about an
alternative license. Files taken from FAST-LIVO2 keep the original notice and say what was changed. Bundled third-party code keeps its own
license; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## Acknowledgements

Thanks to the [HKU MaRS Lab](https://github.com/hku-mars) for FAST-LIVO2, and to the authors of
[rpg_vikit](https://github.com/uzh-rpg/rpg_vikit) (used by upstream), [Sophus](https://github.com/strasdat/Sophus) and
[livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2).
