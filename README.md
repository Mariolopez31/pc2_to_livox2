# pc2_to_livox2

ROS 2 node that converts `sensor_msgs/PointCloud2` to `livox_ros_driver2/msg/CustomMsg` (for Fast-LIO2 pipelines).

## Build
In a colcon workspace:
```bash
colcon build --symlink-install --packages-select pc2_to_livox2
source install/setup.bash
