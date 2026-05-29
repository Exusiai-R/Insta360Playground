# Insta360 ROS2 带参数运行指南

本文档针对当前工程的 `bringup.launch.xml`，说明如何用参数启动 Insta360 相机取流、解码、IMU 和可选全景展开节点。

## 前置条件

相机侧设置：

- 相机切到双镜头模式。
- USB Mode 设置为 `Android`。
- X4/X5 使用 4K Camera SDK 直播模式时，保持相机有足够电量并插入可用存储卡。

工作区准备：

```bash
cd /home/nvidia/Desktop/Insta360Playground
source install/setup.bash
```

如果刚改过代码，先构建：

```bash
colcon build --packages-select insta360_ros_driver
source install/setup.bash
```

## 默认启动

默认使用 `camera_sdk_live`，也就是 SDK 示例中的 `VIDEO_LIVEVIEW + FUNCTION_MODE_LIVE_STREAM` 流程，目标分辨率为 `RES_3840_1920P30`。

```bash
ros2 launch insta360_ros_driver bringup.launch.xml
```

默认会启动：

- `insta360_ros_driver`：从相机取 H264 包，发布 `/dual_fisheye/image/compressed`
- `decoder`：解码 H264，发布 `/dual_fisheye/image`
- `imu_filter_madgwick_node`：默认开启，发布 `/imu/data`

主要话题：

- `/dual_fisheye/image/compressed`
- `/dual_fisheye/image`
- `/imu/data_raw`
- `/imu/data`
- `/equirectangular/image`，仅当 `equirectangular:=true` 时发布

## 推荐启动命令

### X4/X5 4K Camera SDK 直播模式

```bash
ros2 launch insta360_ros_driver bringup.launch.xml \
  stream_mode:=camera_sdk_live \
  video_resolution:=RES_3840_1920P30 \
  video_bitrate_mbps:=20.0 \
  sdk_live_capture_bitrate_mbps:=0.0 \
  using_lrv:=false
```

说明：

- `stream_mode:=camera_sdk_live` 会先切换 `VIDEO_LIVEVIEW`，再设置 `FUNCTION_MODE_LIVE_STREAM`。
- `sdk_live_capture_bitrate_mbps:=0.0` 表示按 SDK 示例使用 0，让相机/SDK 自动处理直播模式内部码率。
- `video_bitrate_mbps` 仍会传给 `StartLiveStreaming()` 的 `LiveStreamParam`。

### 预览流模式回退

如果 X3 或旧机型不支持 `VIDEO_LIVEVIEW`，使用预览流模式：

```bash
ros2 launch insta360_ros_driver bringup.launch.xml \
  stream_mode:=preview \
  video_resolution:=RES_2560_1280P30 \
  video_bitrate_mbps:=20.0 \
  using_lrv:=false
```

注意：预览流模式不是 4K Camera SDK 直播模式，实际分辨率以 SDK 日志和解码结果为准。

### 低码率代理流

```bash
ros2 launch insta360_ros_driver bringup.launch.xml \
  stream_mode:=preview \
  using_lrv:=true \
  lrv_video_resolution:=RES_1440_720P30 \
  lrv_video_bitrate_mbps:=1.0
```

`using_lrv:=true` 会使用低码率代理流，画质会明显降低，但 CPU 和传输压力更小。

### 开启全景展开

```bash
ros2 launch insta360_ros_driver bringup.launch.xml \
  equirectangular:=true \
  stream_mode:=camera_sdk_live \
  video_resolution:=RES_3840_1920P30
```

全景展开参数来自：

```text
src/config/equirectangular.yaml
```

可用自定义配置：

```bash
ros2 launch insta360_ros_driver bringup.launch.xml \
  equirectangular:=true \
  equirectangular_config:=/absolute/path/to/equirectangular.yaml
```

### 降低解码压力

默认情况下，压缩流仍保持相机输出的 4K H264，但 `/dual_fisheye/image` 会缩放到 `1920x960` 发布，便于实时查看。这样不会影响录制 `/dual_fisheye/image/compressed` 的原始 4K 数据。

推荐实时查看参数：

```bash
ros2 launch insta360_ros_driver bringup.launch.xml \
  decoder_threads:=1 \
  decoder_output_width:=1920 \
  decoder_output_height:=960 \
  decoder_compressed_queue_size:=300
```

如果要发布完整 4K 解码图像：

```bash
ros2 launch insta360_ros_driver bringup.launch.xml \
  decoder_output_width:=0 \
  decoder_output_height:=0 \
  decoder_compressed_queue_size:=500
```

完整 4K BGR 图像对 CPU、内存带宽和 GUI 压力很大，建议只在确实需要算法处理原始尺寸时使用。

尝试 FFmpeg V4L2 硬件解码器：

```bash
ros2 launch insta360_ros_driver bringup.launch.xml \
  decoder_name:=h264_v4l2m2m \
  decoder_threads:=1 \
  decoder_output_width:=1920 \
  decoder_output_height:=960
```

只解 I 帧，CPU 压力最低，但画面帧率会很低：

```bash
ros2 launch insta360_ros_driver bringup.launch.xml \
  decoder_threads:=4 \
  decoder_max_queue_size:=5
```

如果要跳帧，需要直接运行 decoder 节点并设置 `skip_frame`，或在 launch 文件中增加对应参数。

## 参数说明

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `stream_mode` | `camera_sdk_live` | `camera_sdk_live` 使用 X4/X5 直播模式流程；`preview` 使用 SDK 预览流。 |
| `video_resolution` | `RES_3840_1920P30` | 主流分辨率。Camera SDK 直播模式默认请求 4K30。 |
| `video_bitrate_mbps` | `20.0` | 传给 `LiveStreamParam.video_bitrate` 的主流码率，单位 Mbps。 |
| `sdk_live_capture_bitrate_mbps` | `0.0` | 仅 `camera_sdk_live` 使用，传给 `SetVideoCaptureParams(... FUNCTION_MODE_LIVE_STREAM)`。0 表示 SDK 默认。 |
| `lrv_video_resolution` | `RES_1440_720P30` | 低码率代理流分辨率。 |
| `lrv_video_bitrate_mbps` | `1.0` | 低码率代理流码率，单位 Mbps。 |
| `using_lrv` | `false` | 是否使用低码率代理流。4K 测试应保持 `false`。 |
| `enable_audio` | `false` | 是否让 SDK 输出音频数据。当前 ROS 节点不发布音频。 |
| `enable_gyro` | `true` | 是否启用陀螺仪数据回调，发布 `/imu/data_raw`。 |
| `video_stream_index` | `0` | 选择发布哪个视频流索引。一般使用 0。 |
| `decoder_name` | `h264` | FFmpeg 解码器名称。可尝试 `h264_v4l2m2m`。 |
| `decoder_threads` | `1` | decoder 节点 FFmpeg 线程数。4K H264 实时流建议先用 1，减少参考帧乱序花屏。 |
| `decoder_output_width` | `1920` | 解码后发布图像宽度。设为 0 且高度也为 0 时发布原始尺寸。 |
| `decoder_output_height` | `960` | 解码后发布图像高度。 |
| `decoder_compressed_queue_size` | `300` | decoder 节点内部 H264 压缩包队列长度。 |
| `decoder_max_queue_size` | `10` | decoder 节点内部已解码图像发布队列长度。 |
| `equirectangular` | `false` | 是否启动全景展开节点。 |
| `imu_filter` | `true` | 是否启动 Madgwick IMU 姿态滤波节点。 |
| `equirectangular_config` | 包内默认 YAML | 全景展开配置文件路径。 |
| `imu_config` | 包内默认 YAML | IMU filter 配置文件路径。 |

## 分辨率建议

常用值：

- `RES_3840_1920P30`：4K30，Camera SDK 直播模式首选。
- `RES_2560_1280P30`：2.5K30，预览流回退常用。
- `RES_1920_960P30`：较低负载。
- `RES_1440_720P30`：低码率代理流常用。

代码里还支持更多 SDK 枚举，但实际能否取流由相机型号、固件和 SDK 决定。

## 验证实际画质

启动后查看日志，重点看两类输出：

```text
Setting Camera SDK live capture params: resolution=RES_3840_1920P30 ...
SDK preview param: camera=... src=... dst=...
[Decoder] Decoded stream resolution: width x height
```

判断标准：

- `Setting Camera SDK live capture params` 出现，说明已走 Camera SDK 直播模式配置流程。
- `SDK preview param` 的 `dst` 可用于判断 SDK 实际输出尺寸。
- `[Decoder] Decoded stream resolution` 是最终 ROS 解码图像的真实分辨率。

也可以用 ROS2 命令查看：

```bash
ros2 topic list
ros2 topic hz /dual_fisheye/image/compressed
ros2 topic hz /dual_fisheye/image
ros2 topic echo /imu/data_raw --once
```

## 常见问题

### camera_sdk_live 启动失败

如果日志显示相机类型低于 X4，说明当前机型不支持 SDK 示例中的 `VIDEO_LIVEVIEW` 直播模式。改用：

```bash
ros2 launch insta360_ros_driver bringup.launch.xml stream_mode:=preview
```

### 请求 4K 但实际不是 4K

以 decoder 输出为准。若 `[Decoder] Decoded stream resolution` 低于 4K：

- 确认 `stream_mode:=camera_sdk_live`
- 确认 `using_lrv:=false`
- 确认相机是 X4/X5
- 确认相机固件支持直播模式 4K 输出
- 检查 USB 模式是否为 Android

### 解码掉帧

可以先只录压缩流，后处理解码：

```bash
ros2 bag record /dual_fisheye/image/compressed /imu/data_raw
```

实时解码时可降低分辨率或增大线程数：

```bash
ros2 launch insta360_ros_driver bringup.launch.xml \
  decoder_output_width:=1920 \
  decoder_output_height:=960 \
  decoder_compressed_queue_size:=500
```

如果出现 `Compressed packet queue full`，说明解码或图像发布跟不上相机 H264 输入。优先降低 `decoder_output_width/height`，其次只录 `/dual_fisheye/image/compressed` 后处理。
