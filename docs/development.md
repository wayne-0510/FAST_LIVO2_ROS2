# Development guide

## Tests

| Check | Command | In CI |
|---|---|---|
| Core unit tests | `ctest --test-dir build/fast_livo_core --output-on-failure` | yes |
| ROS 2 tests | `ctest --test-dir build/fast_livo_ros2 --output-on-failure` | yes |
| Config converter | `python3 tools/test_convert_config.py` | yes |
| Bag converters | `python3 tools/bag/test_ros1_to_ros2.py`, `python3 tools/bag/test_ros2_to_ros1.py` (need `rosbags`, `numpy`) | yes |
| Trajectory regression | `regression/run.sh` | no, needs datasets |

Source `install/setup.bash` before the ROS 2 tests and the regression check.

## Changing the estimator

- **Same results intended** (refactoring, speed, memory): the regression check must pass unchanged.
- **Different results intended**: put the change behind an option that is off by default, and report the ATE
  from `tools/compute_ate.py` with the option on and off.

Bit-exact comparison catches mistakes that an accuracy threshold hides, so keep the order of floating-point
operations when refactoring. Never sum floats in an OpenMP `reduction`.

## Compiler flags

The default is `-O2`. `-DFAST_LIVO_UPSTREAM_FLAGS=ON` selects upstream's `-O3` flags.

**Do not use `-march=native` or `-mavx` on x86_64**, in the core or in code that links to it. AVX raises Eigen's
alignment to 32 bytes while the distribution's PCL uses 16, and the program crashes when a point cloud is freed.
A `static_assert` in `types.h` catches this.

## Memory checks

```bash
colcon build --base-paths third_party/livox_ros_driver2 . \
  --build-base build_asan --install-base install_asan \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  "-DCMAKE_CXX_FLAGS=-fsanitize=address -fno-omit-frame-pointer -DEIGEN_MALLOC_ALREADY_ALIGNED=1"
```

`EIGEN_MALLOC_ALREADY_ALIGNED=1` is required. Without it Eigen and PCL use different allocators under
AddressSanitizer and report false errors.

## Performance

- `tools/perf/run_callgrind.py` counts instructions and is repeatable. Investigate increases above 1%.
  It does not see cache misses.
- `tools/perf/run_perf_study.py` compares wall-clock time in randomised pairs. Two runs of the same binary
  differ by about 3%, so use it only for large changes.
- `tools/perf/slice_bag.py` cuts a short bag for either tool.

Confirm important changes on the target hardware.

## Third-party code

Sophus lives in `fast_livo_core/third_party`, the Livox message definitions in `third_party`. Update them
together with their `VENDORED.md` and [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md). Do not add code whose
license is incompatible with GPL-2.0-only, which includes Apache-2.0 and GPL-3.0.
