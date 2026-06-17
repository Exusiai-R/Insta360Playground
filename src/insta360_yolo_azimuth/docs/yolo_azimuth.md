# YOLO 方位角识别

本包订阅 `/virtual_camera/<name>/image`，使用 TensorRT YOLO 模型做目标检测，
并只输出目标方位角，不做额外空间解算。

输出：

```text
/insta360/yolo/azimuths     std_msgs/String，JSON 数组
/insta360/yolo/dial_image   sensor_msgs/Image，表盘可视化
/insta360/yolo/debug_image  sensor_msgs/Image，四路虚拟相机检测框拼图
```

方位角计算：

```text
azimuth = camera_yaw + (bbox_center_x / image_width - 0.5) * camera_fov
```

默认使用四路水平虚拟相机：

```text
front=0 deg, right=90 deg, back=180 deg, left=270 deg
```

单独启动：

```bash
source install/setup.bash
ros2 launch insta360_yolo_azimuth yolo_azimuth.launch.xml
```

默认直接加载 `TRT/yolov5.cache`，不会在实时启动流程中构建 engine。若要从 ONNX 重新构建，
把配置里的 `engine_path` 改成目标 `.engine` 文件，并设置 `build_engine_if_missing: true`。

查看带框识别画面：

```bash
ros2 run rqt_image_view rqt_image_view /insta360/yolo/debug_image
```
