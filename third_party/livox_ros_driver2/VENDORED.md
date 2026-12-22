# Vendored Interface Stub: `livox_ros_driver2`

- **Source**: Message definitions aligned with `Livox-SDK/livox_ros_driver2` (MIT license) (`xfer_format=1`).
- **Scope**: Message-only `ament_cmake` package (`msg/CustomPoint.msg`, `msg/CustomMsg.msg`) providing the exact `livox_ros_driver2/msg/CustomMsg` DDS type name and `RIHS01` hash required to deserialize ROS 2 Livox MCAP bags (e.g. `~/Datasets/ros2/retail`: `RIHS01_2eb17e5e35bf5a2d6cd079f3c57f33abf95e5bf7d71b42cddc05daace73d815a`) without requiring `Livox-SDK2`.
- **Why guarded by `third_party/COLCON_IGNORE`**: Keeps this stub invisible to default `colcon build --base-paths .` and Noetic `catkin build` so it never collides with a full upstream `Livox-SDK/livox_ros_driver2` present in a robot workspace. Do **not** place a `COLCON_IGNORE` file inside `third_party/livox_ros_driver2/`.
- **Build command (self-contained)**: `colcon build --base-paths third_party/livox_ros_driver2 . --symlink-install`
