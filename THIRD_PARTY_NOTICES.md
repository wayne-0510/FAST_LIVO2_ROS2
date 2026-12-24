# Third-party notices

| Component | Location | Source | Declared license |
|---|---|---|---|
| FAST-LIVO2 | `fast_livo_core/`, configs in `fast_livo_ros2/config/` and `tools/testdata/` (derived) | [hku-mars/FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2) @ `0d2c034` | GPL-2.0 (`LICENSE`; README says "GPLv2") |
| Sophus | `fast_livo_core/third_party/sophus/` | [strasdat/Sophus](https://github.com/strasdat/Sophus) @ `1.22.10` | MIT (`LICENSE.txt`) |
| livox_ros_driver2 messages | `third_party/livox_ros_driver2/` | [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) | MIT (`LICENSE.txt`) |

Local changes to Sophus and the Livox messages are listed in their `VENDORED.md`.

**FAST-LIVO2 files.** Every file based on upstream code keeps the upstream notice, followed by its origin and a
summary of the changes made in December 2026. `fast_livo_core/src/internal/utils/{color,so3_math,types}.h` are
unmodified copies; they have no notice upstream either. `fast_livo_core/include/fast_livo/core/config.h` and the YAML
configs reuse upstream's parameter names and values. Files that start with only an SPDX line were written for this port.

Upstream FAST-LIVO2 also links `vikit_common`, whose `package.xml` declares GPLv3. This repository does not
contain it: the camera models and image sampling in `fast_livo_core/src/camera_model.{h,cpp}` and
`image_sampling.h` were reimplemented from a written behaviour description and reference outputs, and the
implementer was not given its source.

**Binaries.** ROS 2 and OpenCV include Apache-2.0 code, which the FSF considers incompatible with GPL-2.0-only,
and upstream does not say whether later GPL versions are allowed. This project therefore publishes source only.
Check this before redistributing binaries or container images.

## Datasets

No sensor data is included. The trajectories in `regression/reference/` and the golden values in
`fast_livo_core/test/data/` are results computed by this software or by upstream. The `eee01` trajectories come from
[NTU-VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/), which is licensed CC BY-NC-SA 4.0 for
non-commercial academic use.
