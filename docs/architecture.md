# Architecture

The estimator is a plain C++ library. ROS code only converts messages, manages threads and publishes.

```mermaid
flowchart LR
  driver[Sensor drivers] --> node[LivoNode]
  bag[rosbag2 file] --> offline[fast_livo_offline]
  node --> conv[Message conversion]
  offline --> conv
  conv --> core[fast_livo_core Estimator]
  core --> out[Topics, TF, trajectory, maps]
```

The live node and the offline runner share the same message conversion and config loader, so both feed the
core identical data.

## Core: `fast_livo_core`

Public headers are in `include/fast_livo/core/`. They expose only Eigen, PCL and OpenCV types.

```cpp
fast_livo::Preprocess pre(config.preprocess);
fast_livo::Estimator est(config, logger);
est.addImu(imu);                    // in arrival order, with raw sensor timestamps
est.addLidar(scan);
est.addImage(image);
while (auto r = est.step(request))  // at most one LIO or VIO update per call
  publish(*r);
```

| File in `src/` | Role | Upstream origin |
|---|---|---|
| `estimator.cpp` | Buffers, sensor synchronisation, LIO/VIO sequencing | `LIVMapper.cpp` |
| `imu_processing.cpp` | Initialisation, propagation, scan undistortion | `IMU_Processing.cpp` |
| `voxel_map.cpp` | Voxel map and LiDAR update | `voxel_map.cpp` |
| `vio.cpp`, `frame.cpp`, `visual_point.cpp` | Sparse direct visual update and visual map | same names |
| `preprocess.cpp` | Per-LiDAR point conversion and filtering | `preprocess.cpp` |
| `map_exporter.cpp` | PCD, image and COLMAP output | `LIVMapper.cpp` |
| `camera_model.cpp`, `image_sampling.h` | Pinhole and fisheye models, interpolation, corner score | new |

Rules the core relies on:

- **One owner thread.** `Estimator` and `Preprocess` are not thread-safe.
- **No global state.** Several estimators can run in one process. The exception is Eigen's thread count and
  cache sizes, which the `Estimator` constructor fixes for the whole process to keep results reproducible.
  Run the node in its own container if other components need different Eigen settings.
- **Time offsets are applied in the core**, never in an adapter. Convert stamps with
  `fast_livo::stampToSec()`; `rclcpp::Time::seconds()` rounds differently.
- **Output on request.** `OutputRequest` tells `step()` which clouds and images someone needs.
- **Upstream behaviour is the default.** Anything that changes results must be opt-in.

## ROS 2 adapter: `fast_livo_ros2`

- Callbacks push raw messages into a single FIFO that keeps the arrival order across topics. A worker thread
  owns the estimator and takes one message at a time.
- The FIFO is unbounded. When processing falls behind, latency grows and a warning is logged, but the node
  itself drops nothing.
- `~/save_map` goes through the same FIFO and answers when the map is written.
- `input_qos` defaults to `reliable`. Drivers that publish best effort need `sensor_data`.
- Parameters are read-only at run time.

### Frames

`odom → base_link` is dynamic; `base_link` is the IMU frame. `base_link → lidar_link` and
`base_link → camera_optical_frame` are static and come from the configured extrinsics.

For several vehicles, separate topics by namespace and frames by `frame_prefix`, for example `uav1/`.
Do not remap `/tf`.

### Configuration

Two YAML layers, merged in order:

1. `config/<sensor>.yaml`: intrinsics, extrinsics, preprocessing and estimator tuning.
2. `config/profiles/<profile>.yaml`: runtime choices such as threads, QoS and published topics.

Use profiles instead of platform `#ifdef`s.
