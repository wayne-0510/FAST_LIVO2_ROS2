# Changelog

Format based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased]

### Added
- ROS-agnostic estimator library `fast_livo_core`.
- ROS 2 Jazzy component node, launch files, RViz config and layered parameter profiles.
- Deterministic offline runner for rosbag2 files.
- Bit-exact trajectory regression check in `regression/`.
- LiDAR-inertial config for the Livox Mid-360S (`mid360s.yaml`).
- Tools for bag and config conversion, trajectory comparison, ATE and performance studies.
- Option `vio.reject_points_behind_camera` (off by default): keeps LiDAR points behind the camera out of the
  visual map, where they are never used but slow down the visual update more and more.

### Changed

Compared with upstream FAST-LIVO2:

- Visual features keep the unpadded image and the LiDAR map stores only the fields it reads, which
  roughly halves memory use.
- LiDAR residual construction no longer takes a lock per point; 4 threads now speed it up.
- The visual update of a frame runs right after its LiDAR update instead of waiting for the next scan, so it no
  longer delays the next pose. Trajectories are unchanged.
- Camera models and image sampling are part of `fast_livo_core`; `rpg_vikit` is no longer needed.
- Lens distortion is applied when any coefficient is non-zero, not only the first one.

### Fixed
- Upstream notices restored in the files split from `LIVMapper` and `preprocess`; modified files now say what changed.
- `VisionGolden` test tolerance on aarch64, where rounding differs from the x86_64 reference data.
- Fisheye projection of points on the optical axis.
- Multi-threaded runs are reproducible: the photometric error is summed in a fixed order.
- Out-of-bounds image reads and uninitialized patch means inherited from upstream.
