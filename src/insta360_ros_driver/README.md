# insta360_ros_driver

基础版 Insta360 ROS 2 驱动，保留核心取流链路：

- Camera SDK 直播模式取 4K H.264 压缩流
- 发布 `/dual_fisheye/image/compressed`
- 可选解码发布 `/dual_fisheye/image`
- 可选等距柱状投影发布 `/equirectangular/image`
- 采集脚本可同时启动 MAVROS 并录制飞控基础话题

不包含 YOLO、深度估计或 rectilinear。

## 话题

| Topic | Type | 说明 |
| --- | --- | --- |
| `/dual_fisheye/image/compressed` | `sensor_msgs/msg/CompressedImage` | 相机 H.264 压缩码流 |
| `/dual_fisheye/image` | `sensor_msgs/msg/Image` | 解码后的双鱼眼图像，默认缩放到 1920x960 |
| `/equirectangular/image` | `sensor_msgs/msg/Image` | 可选等距柱状投影 |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | SDK gyro/accel 原始 IMU |
| `/mavros/imu/data` | `sensor_msgs/msg/Imu` | 可选 MAVROS IMU |
| `/mavros/local_position/pose` | `geometry_msgs/msg/PoseStamped` | 可选 MAVROS 本地位姿 |
| `/mavros/state` | `mavros_msgs/msg/State` | 可选 MAVROS 状态 |
| `/mavros/global_position/rel_alt` | `std_msgs/msg/Float64` | 可选 MAVROS 相对高度 |

## 快速启动

```bash
cd ~/Desktop/Insta360Playground
./scripts/deploy_orin_nx.sh --install-deps
~/Desktop/launch.sh
```

只启动 ROS launch：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch insta360_ros_driver bringup.launch.xml
```

完整部署和调参说明见：

```text
src/insta360_ros_driver/docs/run_with_parameters.md
```
