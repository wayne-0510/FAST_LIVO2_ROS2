# tools

| Script | Purpose |
|---|---|
| `bag/ros1_to_ros2.py`, `bag/ros2_to_ros1.py` | Convert bags between ROS 1 and ROS 2 MCAP; need `rosbags` and `numpy` |
| `convert_config.py` | Convert upstream ROS 1 YAML configs to ROS 2 parameters |
| `compare_trajectories.py` | Compare trajectories by timestamp, without alignment |
| `compute_ate.py` | ATE after rigid alignment, against NTU-VIRAL ground truth or any `t x y z` file |
| `companion/record_mcap.sh` | Record sensor topics to split MCAP bags on a companion computer |
| `perf/slice_bag.py` | Cut the beginning of a ROS 2 MCAP bag |
| `perf/run_callgrind.py` | Count instructions of `Estimator::step` |
| `perf/run_perf_study.py` | Compare the run time of two builds in randomised pairs |

`testdata/upstream_configs/` holds the original FAST-LIVO2 configs used by `test_convert_config.py`.
The trajectory regression check is in [`regression/`](../regression).
