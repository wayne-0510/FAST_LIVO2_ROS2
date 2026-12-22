# FAST_LIVO2_ROS2

ROS 2 Jazzy port of FAST-LIVO2 (hku-mars/FAST-LIVO2 @ 0d2c034, GPL-2.0) with a ROS-agnostic estimator core.

## Read first
- `docs/architecture.md` before changing interfaces, threading or time handling.
- `docs/development.md` before changing the estimator, compiler flags or vendored code.
- `docs/verification.md` for what is and is not verified.

## Rules
- Keep `fast_livo_core` free of ROS headers.
- Changes meant to preserve behaviour must pass `regression/run.sh` bit for bit. Changes that alter results are
  opt-in and need an ATE comparison.
- Never build with `-march=native` or AVX on x86_64: it breaks Eigen's alignment against the distribution's PCL.
- `source install/setup.bash` before the ROS 2 tests, or `ament_cmake_test` is not found.

## Build and test
- `source /opt/ros/jazzy/setup.bash && colcon build --base-paths third_party/livox_ros_driver2 . --symlink-install`
  (leave out `third_party/livox_ros_driver2` if the workspace already has the full driver)
- `ctest --test-dir build/fast_livo_core --output-on-failure`
- `ctest --test-dir build/fast_livo_ros2 --output-on-failure`
- `python3 tools/test_convert_config.py`
