# Insta360 Playground

[English](README.en.md)

Insta360 Playground 在 NVIDIA Jetson Orin NX 上运行，通过官方 CameraSDK
采集双鱼眼 H.264 视频和 IMU 数据。项目使用 ROS 2 Humble，提供两个运行入口：

- 视频录制：启动相机、硬件解码和 MAVROS，将数据保存为 MCAP rosbag。
- 实时解算：启动相机和硬件解码，生成四路虚拟相机图像，输出 TensorRT YOLO
  方位角和 AprilTag 位姿。

默认配置用于 Insta360 X5 样本和 Jetson Orin NX。相机出厂几何参数来自
CameraSDK offset；虚拟相机使用经过逆向验证的 SDK V2 polynomial 模型，
无需独立标定库。

## 实机演示

![轮式测试平台。全景相机安装在照片中车体的右侧。](docs/camera-platform.webp)

轮式测试平台。全景相机安装在照片中车体的右侧。

![方位角演示。笔记本屏幕上的绿色指针显示手持数字标记的估计方向。](docs/bearing-demo.webp)

方位角演示。笔记本屏幕上的绿色指针显示手持数字标记的估计方向。

## 功能

- CameraSDK `VIDEO_LIVEVIEW` H.264 采流；
- 发布相机陀螺仪和加速度计数据；
- 通过 Jetson `nvv4l2decoder` 进行 GStreamer 硬件解码，失败时尝试 FFmpeg；
- 使用 CameraSDK polynomial 模型，将双鱼眼图像投影到四路 pinhole 视图；
- 使用 TensorRT YOLO 进行多视角目标检测，输出全局方位角；
- 检测四路 AprilTag，筛选跨镜头重复观测，通过 PnP 求解位姿并发布 TF；
- 通过 MAVROS 接入飞控数据；
- 将 H.264、相机 IMU 和飞控数据保存为 MCAP rosbag；
- 从官方 CameraSDK 提取当前机身 offset，并部署新相机几何参数。

## 系统架构

![相机采集、录制与感知流程](docs/architecture.svg)

## 环境要求

| 项目 | 要求 |
| --- | --- |
| 计算平台 | NVIDIA Jetson Orin NX，Arm64 |
| 操作系统 | Ubuntu 22.04 |
| ROS | ROS 2 Humble |
| GPU 软件 | JetPack、CUDA Runtime、TensorRT Python |
| 相机 | CameraSDK 枚举为 X4/X5 及更新值的设备；当前样本为 X5 |
| 视频解码 | GStreamer `h264parse`、`nvv4l2decoder`、`nvvidconv` |
| 飞控连接 | 默认 `/dev/ttyTHS1:921600`，MAVLink IDs `1,191` |

CameraSDK 动态库为 AArch64 ELF，无法在 x86_64 主机上运行。开发机可做静态检查和
部分包构建；采流、TensorRT 推理和硬件解码需在 Orin NX 上验证。

## 仓库结构

```text
Insta360Playground/
├── config/
│   ├── recording.yaml                 # 录制程序主配置
│   └── realtime.yaml                  # 实时程序主配置
├── doc/                               # 完整中文文档
├── scripts/
│   ├── deploy_orin_nx.sh              # 新 NX 部署与构建
│   ├── record_stream.sh               # 录制入口
│   ├── realtime_stream.sh             # 实时解算入口
│   └── run_4k_stream.sh               # 两个入口共用的内部执行器
├── src/
│   ├── insta360_ros_driver/           # CameraSDK、IMU、H.264 解码、MAVROS launch
│   ├── insta360_virtual_cameras/      # SDK polynomial 四路虚拟相机
│   ├── insta360_yolo_azimuth/         # TensorRT YOLO 方位角
│   └── insta360_apriltag_pose/        # AprilTag 检测、融合、预览和 TF
└── TRT/
    ├── yolov5.onnx                    # 部署资产，不纳入 Git
    └── yolov5.cache                   # TensorRT engine，不纳入 Git
```

## 快速开始

### 1. 准备专有 SDK 和模型

确认以下 CameraSDK 文件和目录存在：

```text
src/insta360_ros_driver/include/camera/
src/insta360_ros_driver/include/stream/
src/insta360_ros_driver/lib/libCameraSDK.so
```

准备 YOLO 模型文件：

```text
TRT/yolov5.onnx
TRT/yolov5.cache
```

`.onnx`、`.cache` 和 `.engine` 已被 `.gitignore` 排除，克隆后需单独复制。
TensorRT engine 依赖 JetPack、TensorRT、CUDA 和 GPU 环境，建议在目标 NX 上重新生成。

### 2. 部署到新 NX

将工作空间放在：

```text
~/Desktop/Insta360Playground
```

执行：

```bash
cd ~/Desktop/Insta360Playground
chmod +x scripts/*.sh
./scripts/deploy_orin_nx.sh --install-deps
```

部署脚本安装项目依赖和 GeographicLib 数据集，构建四个 ROS 包，并生成两个桌面入口：

```text
~/Desktop/record_stream.sh
~/Desktop/realtime_stream.sh
```

从其他机器复制工作空间时，不要复用 `build/`、`install/`、`log/`。这些目录可能包含
原机器的用户路径、RPATH，或使用不同的 OpenCV ABI。

详细步骤见[新 NX 平台环境配置](./doc/01_新NX平台环境配置.md)。

### 3. 视频采流录制

先检查录制配置：

```text
config/recording.yaml
```

启动：

```bash
~/Desktop/record_stream.sh
```

录制入口启动相机、解码器、MAVROS 和 MCAP rosbag，默认保存到：

```text
~/Desktop/insta360_record_YYYYmmdd_HHMMSS
```

结束录制时，在前台按 `Ctrl-C`。等终端打印保存路径后，再断电或移除存储设备。

详细操作见[视频采流录制操作文档](./doc/02_视频采流录制操作文档.md)。

### 4. 实时视频解算

先检查默认 TensorRT engine：

```bash
test -f ~/Desktop/Insta360Playground/TRT/yolov5.cache
```

启动：

```bash
~/Desktop/realtime_stream.sh
```

实时入口启动相机解码、虚拟相机、YOLO 和 AprilTag，不连接 MAVROS，也不录制 rosbag。

详细操作见[实时视频流解算使用说明](./doc/03_实时视频流解算使用说明文档.md)。

## 配置入口

运行参数统一写在 YAML 中，无需逐项填写 `--ros-args -p` 或 launch 参数。
修改后重启对应程序。

| 配置文件 | 参数 |
| --- | --- |
| `config/recording.yaml` | 保存目录、话题、视频规格、相机 IMU、硬解、MAVROS |
| `config/realtime.yaml` | 视频规格、相机 IMU、硬解 |
| `src/insta360_virtual_cameras/config/virtual_cameras.yaml` | 输出宽高、最高帧率、FOV |
| `src/insta360_yolo_azimuth/config/yolo_azimuth.yaml` | engine、阈值、类别、镜头方位、调试输出 |
| `src/insta360_apriltag_pose/config/apriltag_pose.yaml` | Tag family、实际尺寸、检测、融合、TF、预览 |

相机启动超时、重试、残留进程清理和首帧等待参数写在内部执行器中，不能通过日常 YAML
配置修改。

## ROS 输出

### CameraSDK 与解码

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/dual_fisheye/image/compressed` | `sensor_msgs/msg/CompressedImage` | H.264 数据包 |
| `/dual_fisheye/image` | `sensor_msgs/msg/Image` | 默认 640×320 BGR8 双鱼眼图 |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | 相机陀螺仪与加速度计 |

### 虚拟相机

```text
/virtual_camera/front/image
/virtual_camera/right/image
/virtual_camera/back/image
/virtual_camera/left/image
/virtual_camera/<name>/camera_info
```

### YOLO

| 话题 | 说明 |
| --- | --- |
| `/insta360/yolo/azimuths` | `std_msgs/String` JSON 检测与方位角 |
| `/insta360/yolo/dial_image` | 最高置信目标方位表盘 |
| `/insta360/yolo/debug_image` | 四路带框检测拼图 |

方位约定：前方 `0°`、右方 `90°`、后方 `180°`、左方 `270°`。

### AprilTag

| 话题/TF | 说明 |
| --- | --- |
| `/virtual_camera/<name>/tag_detections` | 各镜头像素检测 |
| `/insta360/tags/detections` | 跨镜头筛选后的检测数组 |
| `/insta360/tags/preview` | 检测与位姿预览拼图 |
| `insta360_virtual_rig -> tag_<id>` | PnP 与镜头外参转换后的目标位姿 TF |

## 手动构建

```bash
cd ~/Desktop/Insta360Playground
source /opt/ros/humble/setup.bash
colcon build --packages-select \
  insta360_ros_driver \
  insta360_virtual_cameras \
  insta360_apriltag_pose \
  insta360_yolo_azimuth
source install/setup.bash
```

重新构建且保留现有桌面入口：

```bash
./scripts/deploy_orin_nx.sh --build-only
```

## 新相机内参

连接新机身后，用以下配置打印 CameraSDK offset：

```bash
cd ~/Desktop/Insta360Playground
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch insta360_ros_driver bringup.launch.py \
  config:=$PWD/src/insta360_ros_driver/config/dump_camera_offset.yaml
```

日志会输出：

```text
CAMERA_OFFSET[0]=...
CAMERA_OFFSET[1]=...
CAMERA_OFFSET[2]=...
```

offset 字段布局由逆向推断得出，官方未公开该 ABI。更换机身、镜头、固件或 SDK 后，
需重新获取 offset、核对版本并验证映射。具体步骤见
[新 Insta360 内参获取与部署](./doc/04_新Insta360内参获取与部署文档.md)。

## 检查运行状态

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/Insta360Playground/install/setup.bash

ros2 pkg prefix insta360_ros_driver
ros2 topic hz /dual_fisheye/image/compressed
ros2 topic hz /dual_fisheye/image
ros2 topic hz /virtual_camera/front/image
ros2 topic echo /insta360/yolo/azimuths --once
ros2 run tf2_ros tf2_echo insta360_virtual_rig tag_0
```

组件日志位置：

```text
/tmp/insta360_mavros.log
/tmp/insta360_virtual.log
/tmp/insta360_yolo.log
/tmp/insta360_apriltag.log
~/.ros/log/
```

## 限制

- CameraSDK 动态库仅支持 AArch64，完整系统必须在 Jetson 上运行；
- `camera_sdk_live` 路径要求 X4/X5 及更新 CameraSDK 枚举；
- 每次只支持一台相机，由驱动默认选择；
- TensorRT engine 通常不能跨 JetPack/TensorRT 版本直接复用；
- OpenCV CUDA remap 是可选优化，缺失时自动回退 CPU；
- YOLO 方位角使用像素位置对 FOV 的线性插值，属于近似测角；
- AprilTag 位姿通过 TF 发布，检测数组主要保留像素检测结果；
- 启动脚本持续监控相机主进程，YOLO/AprilTag 的运行状态需通过话题和日志检查；
- 录制程序启动 rosbag 前会等待 MAVROS 15 秒，终端出现“开始录制”前的数据不会入包。

## 文档

- [新 NX 平台环境配置](./doc/01_新NX平台环境配置.md)
- [视频采流录制操作](./doc/02_视频采流录制操作文档.md)
- [实时视频流解算使用说明](./doc/03_实时视频流解算使用说明文档.md)
- [新 Insta360 内参获取与部署](./doc/04_新Insta360内参获取与部署文档.md)

## 许可证与第三方组件

各 ROS 包的许可证见对应 `package.xml`。Insta360 CameraSDK 及其 headers、TensorRT、
CUDA、模型文件和其他第三方组件还受各自许可证或供应商条款约束。再分发这些组件前，
需分别核对相关条款。
