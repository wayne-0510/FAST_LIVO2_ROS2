# third_party

`livox_ros_driver2/` contains only the Livox message definitions. `COLCON_IGNORE` hides it from a normal
`colcon build`, so it does not clash with a full driver in the same workspace. Build it explicitly:

```bash
colcon build --base-paths third_party/livox_ros_driver2 . --symlink-install
```

Sophus is in [`fast_livo_core/third_party`](../fast_livo_core/third_party). Licenses are listed in
[THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md).
