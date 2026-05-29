# insta360_4k_tools

离线处理 Insta360 4K 压缩流 rosbag 的工具包。

本包用于把采集脚本录下来的 `/dual_fisheye/image/compressed` H.264 数据转换成：

- 双鱼眼原始 MP4：`*_dual_fisheye.mp4`
- 等距柱状投影 MP4：`*_equirect.mp4`

## 输入数据要求

rosbag 中需要包含：

```text
/dual_fisheye/image/compressed  sensor_msgs/msg/CompressedImage
```

该话题应为 Camera SDK 直播模式下的 4K H.264 压缩流，例如：

```text
RES_3840_1920P30
```

## 构建

```bash
cd /home/nvidia/Desktop/Insta360Playground
colcon build --packages-select insta360_4k_tools
source install/setup.bash
```

如果同时修改了相机驱动，也可以构建两个包：

```bash
colcon build --packages-select insta360_ros_driver insta360_4k_tools
source install/setup.bash
```

## 基本用法

```bash
ros2 run insta360_4k_tools bag_to_mp4 /home/nvidia/Desktop/insta360_mav_YYYYmmdd_HHMMSS
```

默认输出目录：

```text
<bag>/mp4/
```

默认输出：

```text
<bag>/mp4/<bag>_dual_fisheye.mp4
<bag>/mp4/<bag>_equirect.mp4
```

## 常用参数

指定输出目录：

```bash
ros2 run insta360_4k_tools bag_to_mp4 BAG_PATH -o /home/nvidia/Desktop/exported_mp4
```

只生成双鱼眼 MP4：

```bash
ros2 run insta360_4k_tools bag_to_mp4 BAG_PATH --dual-only
```

只生成等距柱状 MP4：

```bash
ros2 run insta360_4k_tools bag_to_mp4 BAG_PATH --equirect-only
```

覆盖已有文件：

```bash
ros2 run insta360_4k_tools bag_to_mp4 BAG_PATH --overwrite
```

保留中间 H.264 文件：

```bash
ros2 run insta360_4k_tools bag_to_mp4 BAG_PATH --keep-h264
```

调整帧率：

```bash
ros2 run insta360_4k_tools bag_to_mp4 BAG_PATH --fps 30
```

调整等距柱状输出尺寸：

```bash
ros2 run insta360_4k_tools bag_to_mp4 BAG_PATH \
  --equirect-width 3840 \
  --equirect-height 1920
```

## v360 投影校正

等距柱状转换使用 FFmpeg `v360`：

```text
v360=input=dfisheye:output=equirect:w=3840:h=1920
```

如果方向不对，可以添加额外参数：

```bash
ros2 run insta360_4k_tools bag_to_mp4 BAG_PATH \
  --v360-extra "yaw=180:pitch=0:roll=0"
```

常见可调参数：

- `yaw=180`
- `pitch=0`
- `roll=0`
- `ih_fov=180`
- `iv_fov=180`

不同相机固件和双鱼眼排列可能需要微调。

## 硬件编码

默认等距柱状 MP4 使用 `libx264`：

```bash
ros2 run insta360_4k_tools bag_to_mp4 BAG_PATH --encoder libx264 --crf 18 --preset veryfast
```

如果系统 FFmpeg 支持 V4L2 编码，可尝试：

```bash
ros2 run insta360_4k_tools bag_to_mp4 BAG_PATH --encoder h264_v4l2m2m
```

注意：`v360` 重投影本身仍可能是 CPU 滤镜。这个包优先保证离线转换正确；实时 YOLO 应走独立的 GPU/TensorRT 管线。

## 数据采集

配套采集脚本应至少录制：

```text
/dual_fisheye/image/compressed
/mavros/imu/data
/mavros/local_position/pose
/mavros/state
/mavros/global_position/rel_alt
```

建议相机启动参数：

```bash
ros2 launch insta360_ros_driver bringup.launch.xml \
  stream_mode:=camera_sdk_live \
  video_resolution:=RES_3840_1920P30 \
  using_lrv:=false \
  decoder_output_width:=1920 \
  decoder_output_height:=960
```

其中 `/dual_fisheye/image/compressed` 保持 4K H.264 原始压缩流，`/dual_fisheye/image` 只是实时查看用的降采样解码图。

## 故障排查

查看 bag 内话题：

```bash
ros2 bag info BAG_PATH
```

如果提示找不到 topic，确认采集时录了：

```text
/dual_fisheye/image/compressed
```

如果等距柱状方向不对，先只生成双鱼眼 MP4 确认原始视频正常：

```bash
ros2 run insta360_4k_tools bag_to_mp4 BAG_PATH --dual-only
```

再通过 `--v360-extra` 调整 yaw/pitch/roll。
