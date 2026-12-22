# Regression check

`run.sh` replays two public sequences with the offline runner, using 1 and 4 threads, and compares the
trajectories bit for bit with `reference/`. Run it for every change that touches `fast_livo_core`. CI cannot
run it because the datasets are not included.

```bash
source install/setup.bash
DATA_DIR=~/Datasets/ros2 regression/run.sh          # both sequences, about two minutes
regression/run.sh retail                            # one sequence
```

| File | Sequence | Poses | Config |
|---|---|---|---|
| `reference/retail.txt` | `Retail_Street`, FAST-LIVO2 dataset | 1351 | `avia.yaml` |
| `reference/eee01.txt` | `eee_01`, NTU-VIRAL | 3983 | `ntu_viral.yaml` |

Convert the ROS 1 bags with `tools/bag/ros1_to_ros2.py`. Each line is `t x y z qx qy qz qw` with 17
significant digits.

The references hold for x86_64 with Ubuntu 24.04 packages. Other architectures round differently: produce
references there from a known-good commit and pass them with `REF_DIR`.

**If the result changes on purpose**, measure the accuracy with `tools/compute_ate.py` first, then replace the
reference file in the same pull request and explain the change. See
[docs/verification.md](../docs/verification.md).

The `eee01` trajectory is derived from NTU-VIRAL, which is licensed CC BY-NC-SA 4.0.
