# Insta360 Playground

**A ROS 2 workspace for panoramic camera acquisition and multi-view perception on NVIDIA Jetson Orin NX.**

[中文操作指南](./README.zh-CN.md) · [Deployment guide](./doc/01_新NX平台环境配置.md) · [Camera geometry](./doc/04_新Insta360内参获取与部署文档.md)

The workspace connects an Insta360 camera to a robotics perception pipeline:
capture dual-fisheye H.264 video and IMU data, project the video into four
pinhole views, and publish object bearings and AprilTag poses. A separate
recording workflow saves camera and flight-controller topics to MCAP.

The current configuration targets an **Insta360 X5 and Jetson Orin NX**, Ubuntu
22.04 and ROS 2 Humble. Other cameras require hardware validation.

## Engineering scope

Maintained by **Ran Zhang, Hunan University**. The project work focuses on
panoramic camera acquisition and deployment on Jetson, integrating the following
packages and operating workflows:

| Component | Implementation in this workspace |
| --- | --- |
| Camera and decoding | CameraSDK live view, camera IMU, GStreamer hardware decoding and an FFmpeg fallback |
| Virtual cameras | Four rectilinear views using an SDK-derived polynomial projection, with optional OpenCV CUDA remapping |
| Object bearings | TensorRT YOLO inference, filtering, azimuth estimates and visual diagnostics |
| AprilTag poses | Per-view detection, duplicate selection across views, PnP and transforms into a common rig frame |
| Operation | YAML configuration, camera startup retries, first-frame checks, coordinated shutdown and MCAP recording |

The SDK, YOLO and AprilTag are existing technologies. See
[Credits and licensing](#credits-and-licensing) for retained upstream attribution.

## Architecture

```mermaid
flowchart TD
    Camera["Insta360 camera"] --> Driver["CameraSDK driver"]
    Driver --> Video["H.264 decoder"]
    Video --> Views["Four pinhole views"]
    Views --> YOLO["TensorRT object bearings"]
    Views --> Tags["AprilTag poses and TF"]
    Driver --> Bag["MCAP recording"]
    FCU["Flight controller via MAVROS"] --> Bag
```

The two launch workflows are separate:

| Workflow | Starts | Entry point |
| --- | --- | --- |
| Recording | Camera, decoder preview by default, MAVROS and rosbag2 | `scripts/record_stream.sh` |
| Perception | Camera, decoder, virtual cameras, YOLO and AprilTag | `scripts/realtime_stream.sh` |

Perception mode does not start MAVROS or record a bag. Recording mode writes
the configured compressed-video, camera-IMU and flight-controller topics.

## Platform and dependencies

| Requirement | Current target |
| --- | --- |
| Hardware | NVIDIA Jetson **Orin NX**, AArch64; one connected Insta360 camera |
| OS and middleware | Ubuntu **22.04 Jammy**, ROS 2 **Humble** |
| GPU runtime | JetPack-provided CUDA runtime and TensorRT Python bindings |
| Video | GStreamer `h264parse`, `nvv4l2decoder`, `nvvidconv`; FFmpeg libraries |
| Vision | OpenCV, ROS `cv_bridge`, `apriltag_ros` and `apriltag_msgs` |
| Recording | MAVROS, GeographicLib datasets and rosbag2 MCAP storage |
| Camera SDK | Matching AArch64 CameraSDK headers and `libCameraSDK.so` |

Exact JetPack, CUDA, TensorRT and CameraSDK releases are not pinned. Record the
target device's versions before comparing results. Install ROS 2 Humble and
the JetPack runtime before running the project's deployment script.

The complete pipeline requires AArch64 target hardware. OpenCV CUDA remapping
is optional and falls back to CPU remapping.

## Quick start

### 1. Clone and prepare assets

Use the standard path for the desktop launchers and default model paths:

```bash
mkdir -p ~/Desktop
git clone https://github.com/Exusiai-R/Insta360Playground.git ~/Desktop/Insta360Playground
cd ~/Desktop/Insta360Playground

test -f src/insta360_ros_driver/lib/libCameraSDK.so
test -d src/insta360_ros_driver/include/camera
test -d src/insta360_ros_driver/include/stream
file src/insta360_ros_driver/lib/libCameraSDK.so
```

For YOLO inference, separately supply `TRT/yolov5.onnx` and a compatible
`TRT/yolov5.cache` TensorRT engine. Model artifacts are excluded from Git.
The configured engine path is
`~/Desktop/Insta360Playground/TRT/yolov5.cache`, and automatic engine building
is disabled by default. See the [deployment guide](./doc/01_新NX平台环境配置.md)
for the existing ONNX-to-engine procedure.

### 2. Build on the Jetson

```bash
chmod +x scripts/*.sh
./scripts/deploy_orin_nx.sh --install-deps
```

This installs APT dependencies and GeographicLib data, builds the four ROS
packages, and copies launchers to `~/Desktop`. Build from source on the new
device; do not reuse another machine's `build/`, `install/` or `log/`.

For subsequent builds, use `./scripts/deploy_orin_nx.sh --build-only`.

### 3. Select a workflow

For **recording**, first edit `config/recording.yaml` for the flight controller,
serial port and output topics. The default connection is
`serial:///dev/ttyTHS1:921600?ids=1,191` with target system/component IDs `2/1`.

```bash
./scripts/record_stream.sh
```

Bags are written to `~/Desktop/insta360_record_YYYYmmdd_HHMMSS`.
Stop with **Ctrl+C** and wait for the saved-path message.

For **perception**, check the model path and the physical AprilTag size in
the configuration files below, then run:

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

The checked-in camera configuration requests **2560 × 1280 at 30 FPS**.
The decoder defaults to **640 × 320**, and each of the four virtual views is
**320 × 320**, with a **5 FPS output cap** and **110-degree horizontal FOV**.
These are configuration settings, not measured end-to-end performance results.

- The default geometry is specific to the current camera sample. Its SDK-offset
  layout is inferred; changing the camera, firmware or SDK requires geometry
  validation. See the [geometry procedure](./doc/04_新Insta360内参获取与部署文档.md).
- YOLO bearings use a linear pixel-to-FOV approximation. They are not a calibrated
  angular-accuracy result.
- TensorRT engines depend on the deployment environment and model output format.
  Check the engine and class/output settings when replacing a model.
- The AprilTag selector chooses among duplicate observations; it is not a
  multi-camera bundle-adjustment or SLAM system.
- The orchestrator monitors the camera process. YOLO and AprilTag health still
  needs to be checked through their topics and logs.
- Recording starts after a 15-second MAVROS settling period; preceding data is
  not included in the bag.

## Source map and detailed guides

| Path | Contents |
| --- | --- |
| [src/insta360_ros_driver](./src/insta360_ros_driver) | CameraSDK integration, decoder and launch files |
| [src/insta360_virtual_cameras](./src/insta360_virtual_cameras) | Projection and virtual-camera publishing |
| [src/insta360_yolo_azimuth](./src/insta360_yolo_azimuth) | TensorRT inference and bearing outputs |
| [src/insta360_apriltag_pose](./src/insta360_apriltag_pose) | Tag selection, PnP, TF and preview |
| [scripts](./scripts) | Deployment and operating workflows |
| [doc](./doc) | Detailed Chinese deployment and operation guides |

Full operating instructions remain in [README.zh-CN.md](./README.zh-CN.md),
with dedicated [recording](./doc/02_视频采流录制操作文档.md) and
[perception](./doc/03_实时视频流解算使用说明文档.md) guides.

## Credits and licensing

The camera driver retains **John Abanes** as its maintainer in
[package.xml](./src/insta360_ros_driver/package.xml) and includes an
[Apache 2.0 license](./src/insta360_ros_driver/LICENSE.txt).
The other three ROS packages declare MIT in their respective package manifests.
CameraSDK, ROS 2, OpenCV, GStreamer, FFmpeg, MAVROS, AprilTag, TensorRT and CUDA
provide the underlying libraries and algorithms; their authors retain their
respective credits and terms.

CameraSDK headers and binaries, pretrained models, CUDA and TensorRT have their
own distribution terms. The ROS package license declarations do not replace
those terms.

