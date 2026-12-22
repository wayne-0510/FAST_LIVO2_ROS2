# Test data

Reference values used by the unit tests. All were computed, none are sensor data.

| File | Produced by |
|---|---|
| `se3_golden_random.txt` | Upstream's Sophus (`a621ff`) on random poses: constructor, product, inverse, point transform |
| `se3_golden_yaml_rcl.txt` | The same, with the rounded extrinsic rotations of the four upstream configs |
| `camera_golden_*.txt` | Upstream's camera library on ROS 1 Noetic, 1000 random points for each upstream camera config |
| `vision_golden.txt` | The image functions used before `image_sampling.h`, on two synthetic images |
