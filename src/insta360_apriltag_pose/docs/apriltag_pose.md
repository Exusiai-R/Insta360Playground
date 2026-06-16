# Insta360 六虚拟镜头 AprilTag 位姿

`insta360_apriltag_pose` 基于六路 pinhole 虚拟相机检测 AprilTag，并把同一个 tag 在多个视角中的检测融合到统一 rig 坐标系。

Humble 版 `apriltag_ros` 发布的 `apriltag_msgs/AprilTagDetection` 只包含 tag id、角点和 homography，不直接携带 pose。本包仍复用官方 detector，但由 `tag_pose_fuser` 订阅每路 `CameraInfo`，用四个角点和 `tag_size` 做 PnP 求解，再发布 rig 坐标系下的 tag TF。

## 依赖

```bash
sudo apt install ros-humble-apriltag-ros ros-humble-apriltag-msgs
```

## 启动

先启动 4K 取流、解码和六路虚拟相机：

```bash
VIRTUAL_CAMERAS=true ~/Desktop/launch.sh
```

再启动 AprilTag 位姿：

```bash
cd ~/Desktop/Insta360Playground
source install/setup.bash
ros2 launch insta360_apriltag_pose six_camera_apriltag.launch.xml
```

一键启动：

```bash
VIRTUAL_CAMERAS=true APRILTAG_POSE=true ~/Desktop/launch.sh
```

实时识别默认使用 `APRILTAG_PERFORMANCE_PROFILE=balanced`，会降低相机流、解码图、虚拟相机尺寸和预览频率来减少掉帧。仍然卡顿时：

```bash
APRILTAG_POSE=true APRILTAG_PERFORMANCE_PROFILE=low APRILTAG_TAG_SIZE=0.162 ~/Desktop/launch.sh
```

必须保留 4K 时：

```bash
APRILTAG_POSE=true APRILTAG_PERFORMANCE_PROFILE=high \
VIDEO_RESOLUTION=RES_3840_1920P30 DECODER_OUTPUT_WIDTH=1920 DECODER_OUTPUT_HEIGHT=960 \
VIRTUAL_OUTPUT_WIDTH=640 VIRTUAL_OUTPUT_HEIGHT=640 VIRTUAL_MAX_OUTPUT_FPS=5.0 \
APRILTAG_TAG_SIZE=0.162 ~/Desktop/launch.sh
```

默认会同步启动预览节点，发布 3x2 六路拼接画面：

```text
/insta360/tags/preview
```

预览框会叠加 tag id、相机坐标、rig 坐标、距离和球坐标角度。角度以 `insta360_virtual_rig` 为基准：`az` 为方位角，前方 0 deg、右侧为正；`el` 为俯仰角，水平 0 deg、向上为正；`theta` 为从 rig 前方轴量起的球坐标极角。

查看预览：

```bash
ros2 run rqt_image_view rqt_image_view /insta360/tags/preview
```

如果目标机没有安装 `rqt_image_view`，先确认预览图在发布：

```bash
ros2 topic hz /insta360/tags/preview
```

## 配置

Tag 参数：

```text
src/insta360_apriltag_pose/config/tags.yaml
```

关键字段：

| 参数 | 说明 |
| --- | --- |
| `tag_family` | 默认 `36h11`；脚本也兼容 `tag36h11` 并会自动转换 |
| `tag_size` | tag 实际边长，单位米 |
| `tag_ids` | 空列表表示不过滤 id |
| `max_hamming` | 最大 hamming error |
| `detector.decimate` | detector 内部降采样，默认 `2.0`，增大可提速但小 tag 更难识别 |

预览参数：

| 参数 | 说明 |
| --- | --- |
| `preview` | 是否启动预览节点，默认 `true` |
| `preview_topic` | 预览图输出话题，默认 `/insta360/tags/preview` |
| `preview_rate` | 预览图发布频率，默认 `10.0` Hz |
| `preview_tile_width/preview_tile_height` | 单路画面缩放尺寸，默认 `480x360` |
| `preview_show_window` | 是否打开 OpenCV 本地窗口，默认 `false`；无桌面环境不要开启 |

六路虚拟相机相对 rig 的变换：

```text
src/insta360_apriltag_pose/config/virtual_camera_frames.yaml
```

默认 rig frame：

```text
insta360_virtual_rig
```

## 输入输出

输入：

```text
/virtual_camera/front/image
/virtual_camera/front/camera_info
...
/virtual_camera/down/image
/virtual_camera/down/camera_info
```

每路原始检测：

```text
/virtual_camera/front/tag_detections
...
/virtual_camera/down/tag_detections
```

融合输出：

```text
/insta360/tags/detections
/insta360/tags/preview
/tf: insta360_virtual_rig -> tag_<id>
```

## 检查

```bash
ros2 topic list | grep virtual_camera
ros2 topic echo /insta360/tags/detections
ros2 run tf2_ros tf2_echo insta360_virtual_rig tag_0
```

如果没有输出：

- 确认 `tag_size` 是实际边长，单位米。
- 确认 `/virtual_camera/<name>/camera_info` 存在。
- 确认已安装 `ros-humble-apriltag-ros` 和 `ros-humble-apriltag-msgs`。
