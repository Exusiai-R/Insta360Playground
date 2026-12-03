# Insta360 Playground

[中文操作指南](./README.zh-CN.md) · [Deployment guide](./doc/01_新NX平台环境配置.md) · [Camera geometry](./doc/04_新Insta360内参获取与部署文档.md) · [Credits and licensing](#credits-and-licensing)

Insta360 Playground captures dual-fisheye H.264 video and IMU data from an
Insta360 camera in ROS 2. It projects the video into four pinhole views for
object bearing and AprilTag pose estimation. A separate recording workflow
saves camera and flight-controller topics to MCAP.

The default configuration uses an Insta360 X5, NVIDIA Jetson Orin NX, Ubuntu
22.04 and ROS 2 Humble. Other cameras require hardware validation.

## Hardware demonstration

![Wheeled test platform. The panoramic camera is mounted on the right side of the robot as pictured.](docs/camera-platform.webp)

Wheeled test platform. The panoramic camera is mounted on the right side of the robot as pictured.

![Bearing display during a bench test. The green line on the laptop shows the estimated direction of the numbered marker.](docs/bearing-demo.webp)

Bearing display during a bench test. The green line on the laptop shows the estimated direction of the numbered marker.

## Components

| Component | Function |
| --- | --- |
| Camera and decoding | CameraSDK live view, camera IMU, GStreamer hardware decoding and an FFmpeg fallback |
| Virtual cameras | Four rectilinear views using an SDK-derived polynomial projection, with optional OpenCV CUDA remapping |
| Object bearings | TensorRT YOLO inference, filtering, azimuth estimates and visual diagnostics |
| AprilTag poses | Per-view detection, duplicate selection across views, PnP and transforms into a common rig frame |
| Operation | YAML configuration, camera startup retries, first-frame checks, coordinated shutdown and MCAP recording |

## Architecture

![System architecture](docs/architecture.svg)

<details>
<summary>Mermaid source</summary>

```text
flowchart TD
    Camera["Insta360 camera"] --> Driver["CameraSDK driver"]
    Driver --> Video["H.264 decoder"]
    Video --> Views["Four pinhole views"]
    Views --> YOLO["TensorRT object bearings"]
    Views --> Tags["AprilTag poses and TF"]
    Driver --> Bag["MCAP recording"]
    FCU["Flight controller via MAVROS"] --> Bag
```

</details>

| Workflow | Starts | Entry point |
| --- | --- | --- |
| Recording | Camera, decoder preview by default, MAVROS and rosbag2 | `scripts/record_stream.sh` |
| Perception | Camera, decoder, virtual cameras, YOLO and AprilTag | `scripts/realtime_stream.sh` |

Perception mode does not start MAVROS or record a bag. Recording mode writes
the configured compressed-video, camera-IMU and flight-controller topics.

## Requirements

| Requirement | Current target |
| --- | --- |
| Hardware | NVIDIA Jetson Orin NX, AArch64; one connected Insta360 camera |
| OS and middleware | Ubuntu 22.04 Jammy, ROS 2 Humble |
| GPU runtime | JetPack-provided CUDA runtime and TensorRT Python bindings |
| Video | GStreamer `h264parse`, `nvv4l2decoder`, `nvvidconv`; FFmpeg libraries |
| Vision | OpenCV, ROS `cv_bridge`, `apriltag_ros` and `apriltag_msgs` |
| Recording | MAVROS, GeographicLib datasets and rosbag2 MCAP storage |
| Camera SDK | Matching AArch64 CameraSDK headers and `libCameraSDK.so` |

Install ROS 2 Humble and the JetPack runtime before running the deployment
script. JetPack, CUDA, TensorRT and CameraSDK versions are not pinned; record
the device's versions when comparing results.

The complete pipeline requires AArch64 target hardware. OpenCV CUDA remapping
is optional and falls back to CPU remapping.

## Quick start

### 1. Clone and prepare assets

The desktop launchers and default model paths use this workspace location:

```bash
mkdir -p ~/Desktop
git clone https://github.com/Exusiai-R/Insta360Playground.git ~/Desktop/Insta360Playground
cd ~/Desktop/Insta360Playground

test -f src/insta360_ros_driver/lib/libCameraSDK.so
test -d src/insta360_ros_driver/include/camera
test -d src/insta360_ros_driver/include/stream
file src/insta360_ros_driver/lib/libCameraSDK.so
```

For YOLO inference, supply `TRT/yolov5.onnx` and a compatible
`TRT/yolov5.cache` TensorRT engine. Model artifacts are excluded from Git.
The configured engine path is
`~/Desktop/Insta360Playground/TRT/yolov5.cache`, and automatic engine building
is disabled by default. See the [deployment guide](./doc/01_新NX平台环境配置.md)
for the ONNX-to-engine procedure.

### 2. Build on the Jetson

```bash
chmod +x scripts/*.sh
./scripts/deploy_orin_nx.sh --install-deps
```

The script installs APT dependencies and GeographicLib data, builds the four
ROS packages, and copies launchers to `~/Desktop`. Build on the target device;
another machine's `build/`, `install/` or `log/` directories may contain
incompatible paths and libraries.

For subsequent builds, use `./scripts/deploy_orin_nx.sh --build-only`.

### 3. Select a workflow

For recording, edit `config/recording.yaml` for the flight controller,
serial port and output topics. The default connection is
`serial:///dev/ttyTHS1:921600?ids=1,191` with target system/component IDs `2/1`.

```bash
./scripts/record_stream.sh
```

Bags are written to `~/Desktop/insta360_record_YYYYmmdd_HHMMSS`.
Stop with Ctrl+C and wait for the saved-path message.

For perception, check the model path and physical AprilTag size in the
configuration files, then run:

```bash
test -f ~/Desktop/Insta360Playground/TRT/yolov5.cache
./scripts/realtime_stream.sh
```

### 4. Inspect outputs

In another terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/Insta360Playground/install/setup.bash
ros2 topic hz /dual_fisheye/image/compressed
ros2 topic hz /virtual_camera/front/image
ros2 topic echo /insta360/yolo/azimuths --once
ros2 run tf2_ros tf2_echo insta360_virtual_rig tag_0
```

Run the rate checks one at a time and stop each with Ctrl+C. The virtual-camera,
YOLO and tag checks require perception mode; `tag_0` requires a visible tag
with ID 0. Diagnostic logs are in `/tmp/insta360_*.log` and `~/.ros/log/`.

## Configuration and interfaces

| Configuration | Controls |
| --- | --- |
| [recording.yaml](./config/recording.yaml) | Camera, decoder preview, bag topics, output location and MAVROS |
| [realtime.yaml](./config/realtime.yaml) | Camera and decoder for perception |
| [virtual_cameras.yaml](./src/insta360_virtual_cameras/config/virtual_cameras.yaml) | View resolution, frame-rate cap and field of view |
| [yolo_azimuth.yaml](./src/insta360_yolo_azimuth/config/yolo_azimuth.yaml) | Engine, inference thresholds, camera headings and diagnostics |
| [apriltag_pose.yaml](./src/insta360_apriltag_pose/config/apriltag_pose.yaml) | Tag family/size, view selection, duplicate filtering and TF |

Restart the corresponding workflow after changing a configuration.

| Output | Meaning |
| --- | --- |
| `/dual_fisheye/image/compressed` | H.264 packets in `sensor_msgs/msg/CompressedImage` |
| `/dual_fisheye/image`, `/imu/data_raw` | Decoded BGR image and camera IMU |
| `/virtual_camera/{front,right,back,left}/image` | Four views, each with a corresponding `camera_info` topic |
| `/insta360/yolo/azimuths` | JSON detections in `std_msgs/msg/String`; front/right/back/left are 0/90/180/270 degrees |
| `/insta360/tags/detections` | Selected per-tag detections; metric poses are published through TF |
| `insta360_virtual_rig → tag_<id>` | Tag pose expressed relative to the virtual rig |

## Configuration defaults and limitations

The default camera configuration requests 2560 × 1280 at 30 FPS. The decoder
defaults to 640 × 320 images, and the four virtual views each use 320 × 320,
a 5 FPS output cap and a 110-degree horizontal FOV. These values specify the
default configuration. Measure end-to-end throughput on the target device.

- The default geometry is specific to the current camera sample. Its SDK-offset
  layout is inferred; changing the camera, firmware or SDK requires geometry
  validation. See the [geometry procedure](./doc/04_新Insta360内参获取与部署文档.md).
- YOLO bearings use a linear pixel-to-FOV approximation. Angular-accuracy
  measurements are not included.
- TensorRT engines depend on the deployment environment and model output format.
  Check the engine and class/output settings when replacing a model.
- AprilTag processing selects among duplicate observations. It does not perform
  multi-camera bundle adjustment or SLAM.
- The launcher monitors the camera process. Check YOLO and AprilTag through
  their topics and logs.
- Recording starts after a 15-second MAVROS settling period; preceding data is
  not included in the bag.

## Source and documentation

| Path | Contents |
| --- | --- |
| [src/insta360_ros_driver](./src/insta360_ros_driver) | CameraSDK integration, decoder and launch files |
| [src/insta360_virtual_cameras](./src/insta360_virtual_cameras) | Projection and virtual-camera publishing |
| [src/insta360_yolo_azimuth](./src/insta360_yolo_azimuth) | TensorRT inference and bearing outputs |
| [src/insta360_apriltag_pose](./src/insta360_apriltag_pose) | Tag selection, PnP, TF and preview |
| [scripts](./scripts) | Deployment and operating workflows |
| [doc](./doc) | Detailed Chinese deployment and operation guides |

See [README.zh-CN.md](./README.zh-CN.md) for operating instructions, or the
[recording](./doc/02_视频采流录制操作文档.md) and
[perception](./doc/03_实时视频流解算使用说明文档.md) guides for each workflow.

## Credits and licensing

The camera driver's
[package.xml](./src/insta360_ros_driver/package.xml) names John Abanes as its
maintainer. The driver includes an
[Apache 2.0 license](./src/insta360_ros_driver/LICENSE.txt).
The other three ROS packages declare MIT in their respective package manifests.
The workspace uses CameraSDK, ROS 2, OpenCV, GStreamer, FFmpeg, MAVROS,
AprilTag, TensorRT and CUDA, each under its respective license.

CameraSDK headers and binaries, pretrained models, CUDA and TensorRT have
separate distribution terms. Check those terms before redistributing them.
