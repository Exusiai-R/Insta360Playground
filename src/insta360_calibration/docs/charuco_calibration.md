# Insta360 Charuco 标定

`insta360_calibration` 用 Charuco 标定板辅助确定双鱼眼虚拟相机参数。检测使用 Charuco，默认标定模型使用 CameraSDK offset[1] 的 `sdk_polynomial` 双鱼眼投影，和实时虚拟相机节点的 remap 路径保持一致。

## 1. 生成标定板

```bash
cd ~/Desktop/Insta360Playground
source install/setup.bash
ros2 run insta360_calibration make_charuco_board \
  --output ~/Desktop/charuco_7x10.png \
  --squares-x 7 \
  --squares-y 10 \
  --square-length 0.04 \
  --marker-length 0.03 \
  --dictionary DICT_5X5_100
```

打印后要重新测量实际尺寸。如果实际方格边长不是 `0.04m`，后续命令必须填真实值。

建议：

- A3 或 A2 打印。
- 贴在硬板上，不能弯。
- 记录真实 `square_length` 和 `marker_length`，单位米。

## 2. 启动相机和解码图

标定采集需要 `/dual_fisheye/image`：

```bash
RECORD_BAG=false MAVROS_ENABLE=false VIRTUAL_CAMERAS=false ~/Desktop/launch.sh
```

## 3. 采集标定帧

另开终端：

```bash
cd ~/Desktop/Insta360Playground
source install/setup.bash
ros2 run insta360_calibration capture_charuco_frames \
  --topic /dual_fisheye/image \
  --qos best_effort \
  --output-dir ~/Desktop/insta360_charuco_calib \
  --max-frames 80 \
  --interval 0.5 \
  --square-length 0.03 \
  --marker-length 0.0225 \
  --squares-x 12 \
  --squares-y 9 \
  --dictionary DICT_5X5_100 \
  --preview
```

预览窗口显示 `back | front` 两侧鱼眼的检测结果：

- 启动后会先显示等待页，收到第一帧后切换到检测画面。
- 绿色角点表示 Charuco 已识别。
- 左上角显示角点数量、覆盖率、边缘覆盖率和已保存数量。
- 按 `s` 手动保存当前帧。
- 按 `q` 或 `Esc` 退出采集。

如果通过 SSH/headless 环境没有图形界面，去掉 `--preview`。

如果能看到等待页但一直不切换到图像，说明没有收到 `/dual_fisheye/image`，优先查 QoS 和话题频率。

`/dual_fisheye/image` 由当前 decoder 以 `best_effort` QoS 发布，所以采集节点默认也使用 `--qos best_effort`。如果你改成了 reliable 发布，再用 `--qos reliable`。

如果出现 QoS 不兼容：

```text
offering incompatible QoS. Last incompatible policy: RELIABILITY
```

检查话题 QoS：

```bash
ros2 topic info -v /dual_fisheye/image
```

采集动作：

- 板子覆盖前镜头、后镜头、左右接缝附近。
- 多距离、多角度、多高度。
- 左右物理接缝区域要多拍，因为这是虚拟相机最难对齐的位置。
- 每个方向至少 15 到 20 张有效图。

采集目录结构：

```text
raw/       原始双鱼眼图
front/     切分并旋转后的前鱼眼图
back/      切分并旋转后的后鱼眼图
overlay/   检测结果预览图
metadata.json
```

## 4. 离线标定

```bash
ros2 run insta360_calibration calibrate_charuco \
  --data-dir ~/Desktop/insta360_charuco_calib \
  --square-length 0.03 \
  --marker-length 0.0225 \
  --squares-x 12 \
  --squares-y 9 \
  --dictionary DICT_5X5_100 \
  --model sdk_polynomial \
  --max-homography-error 20
```

`calibrate_charuco` 默认会检查 `squares-x/squares-y` 是否填反。如果你仍用旧命令写成 `9x12`，报告里会出现：

```text
Auto-corrected Charuco board orientation: requested 9x12, using 12x9
```

说明实际打印板是 `12x9`。后续可以直接把命令改成：

```bash
ros2 run insta360_calibration calibrate_charuco \
  --data-dir ~/Desktop/insta360_charuco_calib \
  --square-length 0.03 \
  --marker-length 0.0225 \
  --squares-x 12 \
  --squares-y 9 \
  --dictionary DICT_5X5_100 \
  --model sdk_polynomial \
  --max-homography-error 20
```

常用调参：

```bash
# 日常快速评估
--max-images-per-lens 80 --sdk-max-nfev 80

# 最终精修，耗时更长
--max-images-per-lens 0 --sdk-max-nfev 120

# 如果误识别点仍然较多，继续收紧几何预筛
--max-homography-error 20
```

输出：

```text
~/Desktop/insta360_charuco_calib/calibration_result/calibration_report.json
~/Desktop/insta360_charuco_calib/calibration_result/virtual_cameras.yaml
```

`virtual_cameras.yaml` 现在只作为诊断/A-B 对比结果，不再作为主运行配置。主运行链路固定使用 `insta360_virtual_cameras/config/virtual_cameras.yaml` 中的 CameraSDK offset[1] 官方参数。

当前 Charuco 标定更适合作为诊断和 A/B 对比。低 RMS 不等于最终拼接更好，尤其当标定板覆盖不足时，优化出的 lens center/radius 可能过拟合。不要把自标定输出复制覆盖到虚拟相机包的默认配置。

标定脚本会：

- 默认使用 CameraSDK offset[1] 的 `sdk_polynomial` 鱼眼模型。
- 自动检查 `squares-x/squares-y` 是否填反，并在报告中记录实际使用的棋盘方向。
- 用 2D homography 做 Charuco ID/几何预筛，过滤明显错误识别帧。
- 分别对 front/back 优化镜头中心、半径尺度和每帧标定板位姿。
- 固定 SDK `polynomial_coeff4`，避免把坏数据硬拟合成离谱畸变。
- 根据每帧 sdk-polynomial reprojection error 自动剔除坏帧，并做第二遍标定。
- 用最终镜头模型重新估计所有有效帧的板位姿。
- 对同一帧中 front/back 同时看到的板位估计 `back_to_front` 外参。
- 对每帧 front/back 相对位姿做 robust 聚合，剔除明显离群的外参样本。
- 导出的 `virtual_cameras.yaml` 会使用 `projection_model: sdk_polynomial`，仅用于离线检查或手动指定 `VIRTUAL_CONFIG` 做对比。

## 5. 对比标定结果

主链路使用官方参数：

```bash
TEST_CALIBRATION=true ~/Desktop/launch.sh
```

需要对比自标定输出时，临时加载：

```bash
ros2 launch insta360_virtual_cameras virtual_cameras.launch.xml \
  config:=~/Desktop/insta360_charuco_calib/calibration_result/virtual_cameras.yaml
```

也可以通过脚本指定：

```bash
TEST_CALIBRATION=true \
VIRTUAL_CONFIG=~/Desktop/insta360_charuco_calib/calibration_result/virtual_cameras.yaml \
~/Desktop/launch.sh
```

## 6. 结果判断

看 `calibration_report.json`：

- `front.rms` 和 `back.rms` 越小越好，通常小于 1 像素较好，小于 0.5 很好。
- 如果使用 4K 直播流下采样图做标定，`1~2 px` 通常已经可作为调参初值。
- `front.mean_coverage` / `back.mean_coverage` 越大越好，说明标定板覆盖了更多视场。
- `front.mean_edge_coverage` / `back.mean_edge_coverage` 越接近 1 越好，说明边缘也被覆盖。
- `front.outlier_images` / `back.outlier_images` 表示二次标定时剔除的高误差帧数量。
- `stereo.common_pose_count` 表示同一帧前后都识别到标定板的数量。
- `stereo.used_pose_count` 表示 robust 聚合后实际用于外参平均的数量。
- `common_pose_count` 建议至少 10；太小则外参不可靠，需要多拍左右物理接缝附近。
- `board.used_squares_x/y` 是程序实际采用的棋盘方向；如果和命令不同，说明命令横纵填反但已自动修正。

如果内参差：

- 增加不同距离和倾角。
- 让标定板覆盖中心、四周边缘、四个角。
- 检查打印尺寸，必须用真实 `square_length` 和 `marker_length`。
- 如果报 `Ill-conditioned matrix`，通常是板子姿态太单一、几乎都在同一平面位置，或边缘覆盖太少；需要重新采集更多倾斜角度和边缘画面。

如果外参差：

- 多拍前后镜头都能看到的接缝区域。
- 板子尽量跨过左右物理接缝附近移动。
- 如果 `common_pose_count` 很低，外参基本不能信。

## 7. 注意

当前推荐主链路完全使用 CameraSDK offset[1] 官方 lens/extrinsics 参数。Charuco 标定程序保留为诊断工具，用来判断采集质量、识别误差和不同参数文件的 A/B 效果；它不是默认运行参数来源。

最终仍建议用 Web 调参界面微调：

```bash
VIRTUAL_CAMERAS=true VIRTUAL_TUNER=true ~/Desktop/launch.sh
```
