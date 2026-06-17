# Insta360 2K 压缩取流与解码部署调参文档

本文档对应当前基础代码结构：保留 Insta360 连接、Camera SDK 2K H.264 压缩取流、ROS 2 发布、解码预览、可选等距柱状投影、pinhole 虚拟相机和 MAVROS 数据采集。


## 1. 系统要求

- Jetson Orin NX / Jetson NX，`aarch64`
- Ubuntu 22.04 / ROS 2 Humble
- Insta360 相机 USB 模式设置为 Android
- 相机处于双镜头模式
- 仓库内已包含：
  - `src/insta360_ros_driver/include/camera/*`
  - `src/insta360_ros_driver/include/stream/*`
  - `src/insta360_ros_driver/lib/libCameraSDK.so`

## 2. 一键部署

```bash
cd ~/Desktop
git clone git@github.com:Exusiai-R/Insta360Playground.git
cd Insta360Playground
./scripts/deploy_orin_nx.sh --install-deps
```

部署脚本会：

- 安装最小编译和运行依赖
- 检查 ROS 2 Humble
- 检查 Camera SDK headers 和 `libCameraSDK.so`
- 编译 `insta360_ros_driver`
- 安装桌面启动脚本到 `~/Desktop/launch.sh`

只编译不安装桌面脚本：

```bash
./scripts/deploy_orin_nx.sh --build-only
```

## 3. 启动

默认读取稳定 2K 采集配置并启动 Camera SDK live 取流：

```bash
~/Desktop/launch.sh
```

默认配置文件：

```text
~/Desktop/Insta360Playground/config/run_4k_record.yaml
```

AprilTag 实时识别使用单独配置：

```bash
RUN_CONFIG=~/Desktop/Insta360Playground/config/run_apriltag_balanced.yaml ~/Desktop/launch.sh
```

现场临时覆盖单个参数时，仍可在命令前加环境变量；命令行值优先级高于 YAML：

```bash
RUN_CONFIG=~/Desktop/Insta360Playground/config/run_apriltag_balanced.yaml \
APRILTAG_TAG_SIZE=0.162 VIRTUAL_MAX_OUTPUT_FPS=5.0 \
~/Desktop/launch.sh
```

等价 ROS launch：

```bash
cd ~/Desktop/Insta360Playground
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch insta360_ros_driver bringup.launch.xml
```

## 4. 默认输出

```text
/dual_fisheye/image/compressed   H.264 压缩流，默认 2560x1280@30
/dual_fisheye/image              解码预览图，默认 1280x640
/equirectangular/image           可选等距柱状投影
/virtual_camera/front/image      可选 pinhole 虚拟相机
/virtual_camera/front/camera_info
/virtual_camera/right/image      可选 pinhole 虚拟相机
/virtual_camera/right/camera_info
/virtual_camera/back/image       可选 pinhole 虚拟相机
/virtual_camera/back/camera_info
/virtual_camera/left/image       可选 pinhole 虚拟相机
/virtual_camera/left/camera_info
/virtual_camera/up/image         可选 pinhole 虚拟相机
/virtual_camera/up/camera_info
/virtual_camera/down/image       可选 pinhole 虚拟相机
/virtual_camera/down/camera_info
/insta360/tags/detections        可选 AprilTag 融合检测结果
/imu/data_raw                    相机原始 IMU
/mavros/imu/data                 MAVROS IMU
/mavros/local_position/pose      MAVROS 本地位姿
/mavros/state                    MAVROS 状态
/mavros/global_position/rel_alt  MAVROS 相对高度
```

查看话题：

```bash
ros2 topic list
ros2 topic hz /dual_fisheye/image/compressed
ros2 topic hz /dual_fisheye/image
ros2 topic echo /imu/data_raw --once
```

## 5. YAML 配置

推荐把稳定参数写进 YAML，而不是在命令行堆很多环境变量。

内置配置：

```text
config/run_4k_record.yaml          稳定 2K 压缩流 + MAVROS 录包
config/run_apriltag_balanced.yaml  稳定 2K 压缩流 + AprilTag 实时识别，已降低后处理负载
```

常用修改位置：

```yaml
camera:
  video_resolution: RES_2560_1280P30
  video_bitrate_mbps: 12.0
  ready_timeout_sec: 20
  start_retries: 2
  retry_delay_sec: 3

decoder:
  output_width: 1280
  output_height: 640
  expected_stream_width: 2560
  expected_stream_height: 1280

virtual_cameras:
  enable: true
  ready_timeout_sec: 20
  output_width: 480
  output_height: 480
  max_output_fps: 8.0

apriltag:
  enable: true
  tag_size: 0.162
  preview:
    enable: true
    show_window: false
    rate: 5.0
```

启动脚本会先启动相机和解码器，等待首帧 `/dual_fisheye/image` 到达后，再启动虚拟相机；确认 `/virtual_camera/front/image` 首帧出现后，才启动 AprilTag、录包和 MAVROS。这样可以避免后级节点在 Camera SDK 或虚拟相机映射表还没初始化完成时空等，也能减少启动瞬间的 CPU/USB 竞争。

下面的表保留为 YAML 字段和临时环境变量的索引。一般只改 YAML；需要现场覆盖时才使用环境变量。

## 6. 参数索引

### 相机取流参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `stream_mode` | `camera_sdk_live` | 使用 Camera SDK live 模式取压缩流 |
| `video_resolution` | `RES_2560_1280P30` | 稳定 2K 双鱼眼直播流 |
| `video_bitrate_mbps` | `12.0` | `StartLiveStreaming` 码率 |
| `sdk_live_capture_bitrate_mbps` | `0.0` | `SetVideoCaptureParams` 码率，0 表示让 SDK/固件决定 |
| `using_lrv` | `false` | 不使用低清 LRV |
| `enable_audio` | `false` | 不取音频 |
| `enable_gyro` | `true` | 发布 `/imu/data_raw` |
| `video_stream_index` | `0` | 视频流索引 |
| `service_port` | `18080` | CameraSDK 本地服务端口；如果报 `bind: Address already in use`，可临时改成 `18081` 等未占用端口 |
| `clean_stale_processes` | `true` | 启动前自动关闭残留的 `insta360_ros_driver` 进程，释放 CameraSDK 端口和 USB |
| `wait_for_video_subscribers` | `true` | 开流前等待 `/dual_fisheye/image/compressed` 订阅者，避免 decoder 错过首个 H.264 关键帧 |
| `wait_for_video_subscribers_timeout_sec` | `8.0` | 等待订阅者的最长时间；超时后仍会开流 |
| `ready_timeout_sec` | `20` | 启动后等待首帧图像的最长时间 |
| `start_retries` | `2` | 首帧超时后重启相机 launch 的次数 |
| `retry_delay_sec` | `3` | 两次相机启动尝试之间的等待时间 |

如果启动时报：

```text
terminate called after throwing an instance of 'std::system_error'
what():  bind: Address already in use
```

含义是 CameraSDK 的本地服务端口仍被旧进程占用，或上一次退出后 SDK 还没完全释放。脚本默认会在启动前清理残留驱动进程；如果仍复现，可以临时换端口：

```bash
CAMERA_SERVICE_PORT=18081 ~/Desktop/launch.sh
```

也可以直接改 YAML：

```yaml
camera:
  service_port: 18081
```

### 解码参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `decode_preview` | `false` | 是否启动解码节点；纯采集默认关闭，虚拟相机/AprilTag 会自动开启 |
| `decoder_name` | `h264_v4l2m2m` | FFmpeg 解码器名，优先走 Jetson V4L2 硬解；打开失败会回退软件 `h264` |
| `use_gstreamer_decoder` | `true` | 优先使用 GStreamer `nvv4l2decoder + nvvidconv`，这是 Jetson NX 推荐硬解路径 |
| `gstreamer_pipeline` | 空 | 自定义 GStreamer 管线；留空使用内置 `appsrc ! h264parse ! nvv4l2decoder ! nvvidconv ! ... ! appsink` |
| `decoder_threads` | `2` | 解码线程数 |
| `decoder_output_width` | `640` | 解码预览输出宽度；不影响录制的 H.264 压缩流 |
| `decoder_output_height` | `320` | 解码预览输出高度；不影响录制的 H.264 压缩流 |
| `decoder_expected_stream_width` | `2560` | decoder 允许的 H.264 输入宽度；解出其他宽度会丢帧并报警 |
| `decoder_expected_stream_height` | `1280` | decoder 允许的 H.264 输入高度；解出其他高度会丢帧并报警 |
| `decoder_compressed_queue_size` | `30` | H.264 压缩包队列；过小会频繁等 keyframe，过大会增加延迟 |
| `decoder_max_queue_size` | `1` | 解码图像发布队列，实时预览只保留最新帧 |

### 等距柱状投影参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `equirectangular` | `false` | 是否启动等距柱状投影节点 |
| `equirectangular_config` | 包内 `config/equirectangular.yaml` | 投影外参和输出尺寸配置 |

### MAVROS 与录包参数

| 环境变量 | 默认值 | 说明 |
| --- | --- | --- |
| `RECORD_BAG` | `true` | 是否录制 bag |
| `MAVROS_ENABLE` | `true` | 是否启动 MAVROS |
| `FCU_PORT` | `/dev/ttyTHS1` | 飞控串口 |
| `BAUD` | `921600` | 飞控串口波特率 |
| `MAVROS_SYSTEM_ID` | `1` | MAVROS system id |
| `MAVROS_TARGET_SYSTEM_ID` | `2` | 飞控 target system id |
| `MAVROS_COMPONENT_ID` | `191` | MAVROS component id |
| `MAVROS_IMU_RATE` | `200.0` | 请求 IMU 消息频率 |
| `TEST_CALIBRATION` | `false` | 官方参数快速测试模式：自动关闭录包/MAVROS，开启虚拟相机和调参 UI |
| `VIRTUAL_CONFIG` | 空 | 手动指定虚拟相机参数文件；留空使用包内 CameraSDK offset[1] 官方参数 |
| `VIRTUAL_CAMERAS` | `false` | 是否启动 pinhole 虚拟相机功能包 |
| `VIRTUAL_READY_TIMEOUT_SEC` | `20` | 等待 `/virtual_camera/front/image` 首帧的最长时间；首帧出现后才启动 AprilTag |
| `VIRTUAL_OUTPUT_WIDTH` | `960` | 虚拟相机输出宽度，也用于 AprilTag 去重中心评分 |
| `VIRTUAL_OUTPUT_HEIGHT` | `960` | 虚拟相机输出高度，也用于 AprilTag 去重中心评分 |
| `VIRTUAL_MAX_OUTPUT_FPS` | `0.0` | 虚拟相机输出限频，0 表示不限制；AprilTag balanced 档默认 8Hz |
| `VIRTUAL_INTERPOLATION` | `linear` | 虚拟相机 remap 插值；实时识别可用 `nearest` 降低负载 |
| `VIRTUAL_TUNER` | `false` | 是否启动虚拟相机 Web 调参界面 |
| `VIRTUAL_TUNER_PORT` | `8765` | Web 调参界面端口 |
| `APRILTAG_POSE` | `false` | 是否启动六虚拟镜头 AprilTag 位姿功能包；会自动开启 `VIRTUAL_CAMERAS=true` |
| `APRILTAG_PERFORMANCE_PROFILE` | `balanced` | `APRILTAG_POSE=true` 时的后处理自动降载档：`balanced`、`low`、`high`；不会自动改变原始 CameraSDK 压缩流分辨率 |
| `APRILTAG_TAGS_CONFIG` | 包内 `config/tags.yaml` | AprilTag family、尺寸、ID 白名单配置 |
| `APRILTAG_FRAMES_CONFIG` | 包内 `config/virtual_camera_frames.yaml` | 六个虚拟相机 frame 到 rig frame 的静态外参 |
| `APRILTAG_TAG_FAMILY` | YAML 默认值 | 覆盖 tag family，例如 `36h11`；脚本也兼容 `tag36h11` |
| `APRILTAG_TAG_SIZE` | YAML 默认值 | 覆盖 tag 边长，单位 m，必须按实测值填写 |
| `APRILTAG_RIG_FRAME` | `insta360_virtual_rig` | 融合输出统一坐标系 |
| `APRILTAG_DEDUP_WINDOW_MS` | `50.0` | 同一 tag 跨镜头去重时间窗口 |
| `APRILTAG_PUBLISH_TF` | `true` | 是否发布 `insta360_virtual_rig -> tag_<id>` TF |
| `APRILTAG_PREVIEW` | `true` | 是否启动六路识别/解算结果预览图 |
| `APRILTAG_PREVIEW_TOPIC` | `/insta360/tags/preview` | 预览图输出话题 |
| `APRILTAG_PREVIEW_RATE` | `10.0` | 预览图发布频率 |
| `APRILTAG_PREVIEW_TILE_WIDTH` | `480` | 预览图单路宽度 |
| `APRILTAG_PREVIEW_TILE_HEIGHT` | `360` | 预览图单路高度 |
| `APRILTAG_PREVIEW_SHOW_WINDOW` | `false` | 是否打开 OpenCV 本地窗口；无桌面环境不要开启 |

## 7. 常用启动方式

### 只录压缩流，不解码预览

适合采集数据或给后端程序直接消费 H.264：

```bash
DECODE_PREVIEW=false ~/Desktop/launch.sh
```

或者：

```bash
ros2 launch insta360_ros_driver bringup.launch.xml decode_preview:=false
```

### 只看相机，不启动 MAVROS 和录包

```bash
RECORD_BAG=false MAVROS_ENABLE=false ~/Desktop/launch.sh
```

### 降低预览解码负载

压缩流默认是 2K；这里仅降低 `/dual_fisheye/image` 解码预览负载：

```bash
DECODER_OUTPUT_WIDTH=1280 DECODER_OUTPUT_HEIGHT=640 ~/Desktop/launch.sh
```

### 启用等距柱状投影

等距柱状节点订阅 `/dual_fisheye/image`，所以需要保持 `DECODE_PREVIEW=true`：

```bash
EQUIRECTANGULAR=true ~/Desktop/launch.sh
```

或者：

```bash
ros2 launch insta360_ros_driver bringup.launch.xml equirectangular:=true
```

### 启用 pinhole 虚拟相机

虚拟相机默认直接订阅 `/dual_fisheye/image`，不需要开启等距柱状投影：

```bash
VIRTUAL_CAMERAS=true ~/Desktop/launch.sh
```

同时打开 Web 调参界面：

```bash
VIRTUAL_CAMERAS=true VIRTUAL_TUNER=true ~/Desktop/launch.sh
```

### 快速测试官方参数

关闭录包和 MAVROS，直接启动相机、解码、虚拟相机和 Web 调参 UI：

```bash
TEST_CALIBRATION=true ~/Desktop/launch.sh
```

该模式会自动：

- 关闭录包：`RECORD_BAG=false`
- 关闭 MAVROS：`MAVROS_ENABLE=false`
- 开启虚拟相机：`VIRTUAL_CAMERAS=true`
- 开启 Web 调参界面：`VIRTUAL_TUNER=true`
- 不加载 Desktop 里的自标定输出
- 使用包内 `insta360_virtual_cameras/config/virtual_cameras.yaml` 的 CameraSDK offset[1] 官方参数
- 默认使用完整官方半径：`VIRTUAL_FISHEYE_RADIUS_SCALE=1.0`

只有做 A/B 诊断时才手动指定其他参数文件：

```bash
TEST_CALIBRATION=true VIRTUAL_CONFIG=/path/to/virtual_cameras.yaml ~/Desktop/launch.sh
```

浏览器打开：

```text
http://127.0.0.1:8765
```

链路为：

```text
/dual_fisheye/image/compressed -> decoder -> /dual_fisheye/image -> /virtual_camera/*/image
```

默认虚拟相机投影模型使用 X5 CameraSDK `offset[1]` polynomial fisheye 参数；如需回退旧模型，把 `src/insta360_virtual_cameras/config/virtual_cameras.yaml` 里的 `projection_model` 改成 `equidistant`。

默认输出：

```text
/virtual_camera/front/image
/virtual_camera/front/camera_info
/virtual_camera/right/image
/virtual_camera/right/camera_info
/virtual_camera/back/image
/virtual_camera/back/camera_info
/virtual_camera/left/image
/virtual_camera/left/camera_info
/virtual_camera/up/image
/virtual_camera/up/camera_info
/virtual_camera/down/image
/virtual_camera/down/camera_info
```

单独启动虚拟相机功能包：

```bash
ros2 launch insta360_virtual_cameras virtual_cameras.launch.xml
```

配置文件：

```text
src/insta360_virtual_cameras/config/virtual_cameras.yaml
```

如果要走旧的柱状投影中间结果，把配置里的 `input_projection` 改成 `equirectangular`，`input_topic` 改成 `/equirectangular/image`，再用 `EQUIRECTANGULAR=true VIRTUAL_CAMERAS=true ~/Desktop/launch.sh`。

### 六虚拟镜头 AprilTag 位姿

该功能包复用 `apriltag_ros`，输入六路 pinhole 虚拟相机图像和对应 `CameraInfo`，每路先独立检测，再把同一时间窗口内的同 ID tag 转到 `insta360_virtual_rig` 下做去重融合。

首次部署先安装后端：

```bash
sudo apt install ros-humble-apriltag-ros ros-humble-apriltag-msgs
```

一键启动相机、解码、六路虚拟相机和 AprilTag 位姿：

```bash
VIRTUAL_CAMERAS=true APRILTAG_POSE=true APRILTAG_TAG_SIZE=0.162 ~/Desktop/launch.sh
```

默认 `APRILTAG_PERFORMANCE_PROFILE=balanced` 只会自动降低后处理负载，不会改原始 CameraSDK 压缩流分辨率：

```text
VIDEO_RESOLUTION=保持 YAML/环境变量设置，默认 RES_2560_1280P30
VIDEO_BITRATE_MBPS=保持 YAML/环境变量设置，默认 12.0
DECODER_OUTPUT_WIDTH=1280
DECODER_OUTPUT_HEIGHT=640
VIRTUAL_OUTPUT_WIDTH=480
VIRTUAL_OUTPUT_HEIGHT=480
VIRTUAL_MAX_OUTPUT_FPS=8.0
VIRTUAL_INTERPOLATION=nearest
APRILTAG_PREVIEW_RATE=5.0
```

如果仍掉帧，使用更低负载档：

```bash
APRILTAG_POSE=true APRILTAG_PERFORMANCE_PROFILE=low APRILTAG_TAG_SIZE=0.162 ~/Desktop/launch.sh
```

如果仍掉帧，可以保留 2K 原始压缩流、进一步降低识别负载：

```bash
APRILTAG_POSE=true APRILTAG_PERFORMANCE_PROFILE=high \
DECODER_OUTPUT_WIDTH=960 DECODER_OUTPUT_HEIGHT=480 \
VIRTUAL_OUTPUT_WIDTH=640 VIRTUAL_OUTPUT_HEIGHT=640 VIRTUAL_MAX_OUTPUT_FPS=5.0 \
APRILTAG_TAG_SIZE=0.162 ~/Desktop/launch.sh
```

单独启动 AprilTag 功能包：

```bash
ros2 launch insta360_apriltag_pose six_camera_apriltag.launch.xml tag_size:=0.162
```

主要输出：

```text
/virtual_camera/front/tag_detections
/virtual_camera/right/tag_detections
/virtual_camera/back/tag_detections
/virtual_camera/left/tag_detections
/virtual_camera/up/tag_detections
/virtual_camera/down/tag_detections
/insta360/tags/detections
/insta360/tags/preview
/tf: insta360_virtual_rig -> tag_<id>
```

检查：

```bash
ros2 topic list | grep -E 'virtual_camera|insta360/tags'
ros2 topic echo /insta360/tags/detections --once
ros2 topic hz /insta360/tags/preview
ros2 run tf2_ros tf2_echo insta360_virtual_rig tag_0
```

查看预览画面：

```bash
ros2 run rqt_image_view rqt_image_view /insta360/tags/preview
```

配置文件：

```text
src/insta360_apriltag_pose/config/tags.yaml
src/insta360_apriltag_pose/config/virtual_camera_frames.yaml
```

`tag_size` 必须填写打印后实测的 AprilTag 黑色外边长，单位 m。六个虚拟相机到 `insta360_virtual_rig` 的外参现在是按虚拟镜头方向给出的初始值，如后续要做高精度测量，应结合标定结果继续修正 `virtual_camera_frames.yaml`。

### Charuco 标定

标定工具在 `insta360_calibration` 包内，用于采集 Charuco 标定板图像并导出 `virtual_cameras.yaml` 初始参数：

```bash
ros2 run insta360_calibration make_charuco_board --output ~/Desktop/charuco_7x10.png --square-length 0.04 --marker-length 0.03
ros2 run insta360_calibration capture_charuco_frames --output-dir ~/Desktop/insta360_charuco_calib --square-length 0.04 --marker-length 0.03
ros2 run insta360_calibration calibrate_charuco --data-dir ~/Desktop/insta360_charuco_calib --square-length 0.04 --marker-length 0.03
```

详细流程见：

```text
src/insta360_calibration/docs/charuco_calibration.md
```

### 提高码率

```bash
VIDEO_BITRATE_MBPS=30.0 ~/Desktop/launch.sh
```

### 手动改为 2K 原始压缩流

```bash
VIDEO_RESOLUTION=RES_2560_1280P30 VIDEO_BITRATE_MBPS=12.0 ~/Desktop/launch.sh
```

## 8. 录制 bag

默认录制 bag。直接运行：

```bash
~/Desktop/launch.sh
```

默认保存到：

```text
~/Desktop/insta360_2k_stream_YYYYmmdd_HHMMSS
```

默认录制之前采集脚本使用的基础话题：

```text
/dual_fisheye/image/compressed
/imu/data_raw
/mavros/imu/data
/mavros/local_position/pose
/mavros/state
/mavros/global_position/rel_alt
```

脚本会先启动 `ros2 bag record`，再启动相机，避免错过 H.264 SPS/PPS/IDR 头部。

如果飞控串口不是 `/dev/ttyTHS1`：

```bash
FCU_PORT=/dev/ttyUSB0 BAUD=921600 ~/Desktop/launch.sh
```

## 9. 调参建议

### 实时查看卡顿

优先降低解码输出尺寸：

```bash
DECODER_OUTPUT_WIDTH=1280 DECODER_OUTPUT_HEIGHT=640 ~/Desktop/launch.sh
```

如果只需要压缩流：

```bash
DECODE_PREVIEW=false ~/Desktop/launch.sh
```

### 程序已启动但没有画面

先确认相机节点是否在发布 2K 压缩流：

```bash
ros2 topic hz /dual_fisheye/image/compressed
```

如果 `/dual_fisheye/image/compressed` 有频率，但 `/dual_fisheye/image` 没有频率：

```bash
ros2 topic hz /dual_fisheye/image
```

先确认压缩流只有一个 publisher：

```bash
ros2 topic info /dual_fisheye/image/compressed -v
```

如果 publisher 数量不是 1，说明旧 launch、`rosbag play` 或其他相机源仍在往同一个话题发 H.264，decoder 会混吃不同分辨率包，画面会表现为 2K/4K 频闪。默认脚本会在启动后检查这个条件并直接退出。

看 decoder 日志是否出现：

```text
H.264 decoder resync
waiting for next keyframe
Dropping unexpected H.264 stream resolution
```

正常使用 NX 硬解时，decoder 启动日志应包含：

```text
Using Jetson GStreamer H.264 decoder pipeline:
appsrc ... ! h264parse ! nvv4l2decoder ! nvvidconv ... ! appsink
Decoder backend: GStreamer nvv4l2decoder
```

如果看到：

```text
GStreamer decoder init failed; falling back to FFmpeg decoder.
```

说明没有吃到 Jetson 的 `nvv4l2decoder` 路径，需要检查 GStreamer 插件或禁用硬解回退：

```bash
USE_GSTREAMER_DECODER=false DECODER_NAME=h264_v4l2m2m ~/Desktop/launch.sh
```

这表示压缩流中间断过，decoder 正在等下一个 IDR 关键帧。默认启动流程会先等待订阅者再开流：

```bash
WAIT_FOR_VIDEO_SUBSCRIBERS=true WAIT_FOR_VIDEO_SUBSCRIBERS_TIMEOUT_SEC=8.0 ~/Desktop/launch.sh
```

如果你只想裸跑相机，不启动 decoder/rosbag，可以关闭等待：

```bash
WAIT_FOR_VIDEO_SUBSCRIBERS=false DECODE_PREVIEW=false RECORD_BAG=false ~/Desktop/launch.sh
```

### 实时延迟过大

实时预览和虚拟相机应该优先保留最新的解码后图像，所以 `DECODER_MAX_QUEUE_SIZE` 保持 `1`。
`DECODER_COMPRESSED_QUEUE_SIZE` 是 H.264 压缩包队列。实时预览建议保持小队列，宁可丢掉积压包并等下一个 IDR，也不要积累几秒延迟。新版 decoder 丢包后不会清空已解析到的 SPS/PPS，因此不会因为重同步反复刷 `non-existing PPS`。

推荐默认值：

```bash
DECODER_COMPRESSED_QUEUE_SIZE=8 DECODER_MAX_QUEUE_SIZE=1 ~/Desktop/launch.sh
```

如果仍然卡顿，说明处理速度跟不上输入帧率，优先降低解码输出尺寸：

```bash
DECODER_OUTPUT_WIDTH=1280 DECODER_OUTPUT_HEIGHT=640 ~/Desktop/launch.sh
```

如果只采集 2K 压缩流，不需要实时画面，最稳的是关闭解码预览：

```bash
DECODE_PREVIEW=false ~/Desktop/launch.sh
```

### 画面码率不足

提高：

```bash
VIDEO_BITRATE_MBPS=30.0 ~/Desktop/launch.sh
```

码率越高，USB 传输、录包和后端处理压力越大。

## 10. 故障排查

### 找不到相机

检查：

```bash
lsusb
dmesg -w
```

确认相机 USB 模式是 Android，不是 Webcam。

### 没有压缩话题

```bash
ros2 topic list | grep dual_fisheye
cat /tmp/insta_boot.log
```

如果日志里出现 `timeout to wait for synchronize`，通常是 Camera SDK 和相机 USB 会话没有同步成功。当前脚本会按 YAML 的 `camera.start_retries` 自动重启相机 launch；如果连续失败，先重新插拔相机或重启相机，再重新运行脚本。

### 解码没有图像

检查压缩流是否有频率：

```bash
ros2 topic hz /dual_fisheye/image/compressed
```

再检查解码输出：

```bash
ros2 topic hz /dual_fisheye/image
```

脚本等待首帧时会把 `ros2 topic echo --once` 的结果写到：

```bash
cat /tmp/insta360_video_ready.log
```

如果 `/dual_fisheye/image/compressed` 有频率但 `/dual_fisheye/image` 一直没有，优先降低 `decoder.output_width/output_height`，并确认 `wait_for_video_subscribers: true`，避免解码器错过首个 H.264 关键帧。

### 虚拟相机或 AprilTag 一直没有画面

先确认基础解码图像已经出现：

```bash
ros2 topic hz /dual_fisheye/image
```

虚拟相机和 AprilTag 现在会在首帧出现后才启动。如果基础图像没有频率，问题在相机取流或解码阶段；如果基础图像有频率，再看：

```bash
ros2 topic hz /virtual_camera/front/image
ros2 topic hz /insta360/apriltag/preview
```

虚拟镜头首帧等待日志：

```bash
cat /tmp/insta360_virtual_ready.log
cat /tmp/virtual_cameras_boot.log
cat /tmp/apriltag_pose_boot.log
```

需要本机图形界面时再打开 `apriltag.preview.show_window: true`。远程 SSH 或无桌面环境建议保持 `false`，只看 ROS 图像话题。

### ROS setup 报未绑定变量

不要在 `source /opt/ros/humble/setup.bash` 前启用 `set -u`。当前脚本已经规避这个问题。

## 11. 最小仓库结构

```text
scripts/deploy_orin_nx.sh       一键部署
scripts/run_4k_stream.sh        启动相机、MAVROS、可选录包
src/insta360_ros_driver/src/main.cpp                Camera SDK 取流并发布 H.264
src/insta360_ros_driver/src/decoder.cpp             H.264 解码预览
src/insta360_ros_driver/src/equirectangular.cpp     等距柱状投影
src/insta360_ros_driver/launch/bringup.launch.xml   最小 launch
src/insta360_ros_driver/include/equirectangular.hpp 等距柱状投影头文件
src/insta360_ros_driver/include/camera              SDK headers
src/insta360_ros_driver/include/stream              SDK headers
src/insta360_ros_driver/lib/libCameraSDK.so         Jetson/aarch64 SDK 动态库
src/insta360_virtual_cameras/src/virtual_cameras.cpp pinhole 虚拟相机节点
```
