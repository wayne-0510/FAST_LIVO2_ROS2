# Verification

What has been checked, how, and what has not. The upstream reference is
[hku-mars/FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2) at `0d2c034`.

| Name | Sequence | Length |
|---|---|---|
| `retail` | `Retail_Street`, FAST-LIVO2 dataset (Livox Avia) | 135 s |
| `eee01` | `eee_01`, NTU-VIRAL (Ouster OS1-16) | 399 s |

## From upstream to this port

The port was done in small steps. Each step had to reproduce the previous trajectory.

| Step | Result |
|---|---|
| Upstream repeated on ROS 1 Noetic, 5 runs | Runs differ from each other by up to 5.3 cm (`retail`) and 14.5 cm (`eee01`) |
| Undefined behaviour fixed on Noetic (next section) | Bit-identical on every repeat |
| Estimator extracted into `fast_livo_core`, still on Noetic | Bit-identical to the fixed upstream |
| Moved to ROS 2 Jazzy | Up to 4.0 cm (`retail`) and 9.4 cm (`eee01`) from Noetic, caused by newer compiler and library versions |
| Live node at half speed, 5 runs each | 10 of 10 identical to the offline result, no lost messages |

Accuracy on `eee01` stayed the same: ATE 2.76 ± 0.05 cm for upstream and 2.77 cm for this port.

The ROS 1 harness used for the first steps is not part of this repository.

## Upstream problems fixed

- `VIOManager::updateState` reads outside the image buffer. The image is now padded with zeros.
- `VIOManager::updateReferencePatch` uses uninitialised patch means. They are now read from the cached value.
- Eigen picks its block sizes from the CPU it runs on, so results differed between performance and efficiency
  cores. The sizes are now fixed.
- The parallel sum of the photometric error depended on thread timing. It now has a fixed order.
- Memory leaks, crashes on empty scans, and a null pointer when COLMAP output is used with a fisheye camera.

Two upstream quirks are kept on purpose: `lidar_time_offset` is ignored for Livox Avia input, and the IMU bias
covariances are fixed at 0.0001 whatever the config says.

## Current guarantees

Checked with [`regression/run.sh`](../regression/run.sh):

- On x86_64, both sequences match `regression/reference/` bit for bit, with 1 and 4 threads.
- `-O2` and `-O3 -march=nehalem` give the same result.
- On aarch64, results are also independent of the thread count, but differ from x86_64 by up to 5.1 cm
  (`retail`) and 9.2 cm (`eee01`). The `eee01` ATE is 2.79 cm, against 2.77 cm on x86_64.
- The `companion_orin` profile prunes the LiDAR map, so its trajectory differs slightly from the base config.
  On Jetson its `eee01` ATE is 2.77 cm.

Unit tests compare the SE(3) type with upstream's Sophus and the camera models with upstream's camera library.
AddressSanitizer reports no errors in the unit tests or on the first 30% of both sequences.

## Option `vio.reject_points_behind_camera`

Off by default because it changes the trajectory. Upstream projects LiDAR points behind the camera into the image
and stores them as visual points. With the option on:

| Sequence | Off | On |
|---|---|---|
| `eee01`, ATE | 2.77 cm | 2.79 cm |
| `retail` (LiDAR faces forward) | reference | bit-identical |

Both are the same with 1 and 4 threads. An experimental build with the same check was run offline on a Jetson Orin
Nano, on two indoor recordings with a Livox Mid-360S (337 s and 267 s, one run each). The mean visual update went from
15.3 to 10.8 ms and from 16.4 to 13.4 ms; the distance between start and end from 1.6 to 1.3 cm and from 0.7 to 0.8 cm.
The option has not been tested live. It hardly reduces memory use.

## Not verified

- The live node with physical sensors.
- A fisheye camera on real data. Only the camera model itself is tested.
- Jetson in 15 W mode and over long runs.
- Live playback at double speed was identical in 18 of 20 runs. The other two (`eee01`) lost no messages but
  differed by up to 7.3 cm, starting at the first pose. The likely cause is a different arrival order at startup,
  but this was not confirmed, and the test has not been repeated since the threading fixes.
