# Pinhole 虚拟相机

`insta360_virtual_cameras` 默认从双鱼眼解码图 `/dual_fisheye/image` 直接生成多个普通 pinhole 相机视角，不再需要先发布 `/equirectangular/image`。

默认投影模型已切到 X5 CameraSDK `offset[1]` polynomial fisheye 参数。需要回退旧的简化等距模型时，把配置里的 `projection_model` 改成 `equidistant`。

## 输入

```text
/dual_fisheye/image
```

这个话题由 `insta360_ros_driver` 的 decoder 生成。默认投影链路是：

```text
/dual_fisheye/image/compressed -> decoder -> /dual_fisheye/image -> insta360_virtual_cameras
```

如果需要兼容旧流程，也可以把 `input_projection` 改成 `equirectangular`，并把 `input_topic` 改成 `/equirectangular/image`。

## 默认输出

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

## 启动

一键启动相机、解码和虚拟相机：

```bash
VIRTUAL_CAMERAS=true ~/Desktop/launch.sh
```

启动时同时打开调参 UI：

```bash
VIRTUAL_CAMERAS=true VIRTUAL_TUNER=true ~/Desktop/launch.sh
```

快速测试官方参数链路：

```bash
TEST_CALIBRATION=true ~/Desktop/launch.sh
```

该模式会关闭录包和 MAVROS，只启动相机、解码、虚拟相机和 Web 调参 UI。默认不加载 Desktop 里的标定输出，而是直接使用包内 `config/virtual_cameras.yaml` 的 CameraSDK offset[1] 官方参数。

只有做 A/B 诊断时才手动指定其他参数文件：

```bash
TEST_CALIBRATION=true VIRTUAL_CONFIG=/path/to/virtual_cameras.yaml ~/Desktop/launch.sh
```

浏览器打开：

```text
http://127.0.0.1:8765
```

如果从局域网其他电脑访问，把 `127.0.0.1` 换成 Jetson 的 IP。

如果外圈光晕仍然明显：

```bash
VIRTUAL_CAMERAS=true VIRTUAL_FISHEYE_RADIUS_SCALE=0.90 ~/Desktop/launch.sh
```

如果前后物理接缝落在错误位置，先小幅移动 z 分界：

```bash
VIRTUAL_CAMERAS=true VIRTUAL_SEAM_Z_OFFSET=0.03 ~/Desktop/launch.sh
```

如果前后镜头拼接处几何错位，更像是两个鱼眼相对位置不准，再调后镜头 z 平移：

```bash
VIRTUAL_CAMERAS=true VIRTUAL_BACK_TRANSLATION_Z_OFFSET=0.02 ~/Desktop/launch.sh
```

单独启动虚拟相机：

```bash
cd ~/Desktop/Insta360Playground
source install/setup.bash
ros2 launch insta360_virtual_cameras virtual_cameras.launch.xml
```

单独启动 UI：

```bash
ros2 run insta360_virtual_cameras virtual_camera_tuner.py --host 0.0.0.0 --port 8765
```

如果浏览器无法连接，先看 UI 是否真的启动：

```bash
tail -n 80 /tmp/virtual_cameras_boot.log
```

再确认端口没有被旧进程占用：

```bash
ps -ef | grep virtual_camera_tuner.py
```

从 Jetson 本机访问用 `http://127.0.0.1:8765`；从其他电脑访问用 `http://<Jetson-IP>:8765`。

## 参数

配置文件：

```text
src/insta360_virtual_cameras/config/virtual_cameras.yaml
```

关键参数：

| 参数 | 说明 |
| --- | --- |
| `input_projection` | 输入投影类型，默认 `dual_fisheye`，可选 `equirectangular` |
| `input_topic` | 输入图像话题，默认 `/dual_fisheye/image` |
| `output_namespace` | 输出命名空间 |
| `output_width/output_height` | 每个虚拟相机输出尺寸 |
| `projection_model` | 鱼眼投影模型，默认 `sdk_polynomial`，可选 `equidistant` |
| `crop_size` | 双鱼眼半幅旋转后的中心裁剪尺寸，`0` 表示自动取最大正方形 |
| `fisheye_radius_scale` | 鱼眼有效半径比例，默认 `1.0`，完整使用官方有效半径；调小只作为避开外圈光晕/黑边的诊断手段 |
| `seam_blend_deg` | 前后鱼眼接缝融合半宽角度，默认 `0.0`。直接双鱼眼模式下建议保持关闭，避免跨半球镜像重影 |
| `seam_z_offset` | 前后鱼眼分界的 z 轴偏移。正值让后镜头区域变大，负值让前镜头区域变大 |
| `cx_offset/cy_offset` | 前后镜头共同中心偏移，用于全局微调 |
| `front_cx_offset/front_cy_offset` | 只作用于前镜头的中心偏移 |
| `back_cx_offset/back_cy_offset` | 只作用于后镜头的中心偏移 |
| `translation` | 后鱼眼到前鱼眼的平移校正 |
| `back_translation_z_offset` | 在 `translation[2]` 上叠加的 z 轴微调量 |
| `rotation_deg_back_to_front` | 后鱼眼到前鱼眼的欧拉角校正 |
| `exposure_balance` | 是否把后鱼眼曝光/白平衡按前鱼眼做通道增益匹配 |
| `exposure_balance_alpha` | 曝光匹配平滑系数，越小越稳，越大越快 |
| `exposure_balance_max_gain` | 单通道最大增益倍率，限制过度补偿 |

## X5 SDK Polynomial

默认参数来自 X5 CameraSDK offset[1]：

```text
sdk_source_width: 10752
sdk_source_height: 5376
back_lens_center: [2695.070, 2685.860]
back_lens_radius: 2659.246
back_lens_coeff4: [1.0, -0.18826792, 0.27027416, -0.08805816]
front_lens_center: [8064.150, 2695.390]
front_lens_radius: 2653.695
front_lens_coeff4: [1.0, -0.18789330, 0.26976317, -0.08840336]
```

节点会按实时输入尺寸自动缩放 SDK 原始坐标，再转换到 split/rotate/crop 后的单鱼眼图坐标。

## UI 调参

UI 会实时写入 `/virtual_cameras` 的 ROS 2 参数，通常下一帧或下一次 remap 表重建后生效。
为了避免拖动滑条时连续重建 remap 表，当前界面采用低卡顿策略：拖动滑条只更新界面数值，松开滑条或点击 `应用当前界面值` 才会发布参数。

推荐顺序：

1. `鱼眼有效半径`：先调小，去掉外圈光晕/黑边。
2. `接缝 Z 分界`：移动前后鱼眼分界，解决物理接缝位置不准。
3. `后镜头 Z 平移`：接缝两侧几何错位时小幅调整。
4. `鱼眼中心 X/Y`：画面整体偏心时再调。
5. `曝光匹配`、`曝光平滑`、`最大曝光增益`：解决前后镜头亮度和色温不一致。
| `camera_names` | 相机名称列表 |
| `yaw_deg` | 每个相机水平朝向 |
| `pitch_deg` | 每个相机俯仰角 |
| `roll_deg` | 每个相机滚转角 |
| `fov_deg_per_camera` | 每个相机视场角 |

默认六面体视角：

```yaml
camera_names: [front, right, back, left, up, down]
yaw_deg: [0.0, 90.0, 180.0, -90.0, 0.0, 0.0]
pitch_deg: [0.0, 0.0, 0.0, 0.0, 90.0, -90.0]
roll_deg: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
```

## 调参建议

先固定 `output_width/output_height` 和 `fov_deg_per_camera`，保持 `fisheye_radius_scale=1.0` 使用官方有效半径。如果画面确实带入鱼眼外圈光晕，再临时降到 `0.98`、`0.96` 做诊断。接缝位置不对时先调 `seam_z_offset`，建议从 `±0.02` 起步；如果某一侧画面上下错位，优先调对应的 `front_cy_offset` 或 `back_cy_offset`。如果接缝两侧几何对不上，再微调 `back_translation_z_offset` 和 `rotation_deg_back_to_front`。如果前后镜头亮度或色温不一致，保持 `exposure_balance=true`，需要更稳就把 `exposure_balance_alpha` 降到 `0.02`。
