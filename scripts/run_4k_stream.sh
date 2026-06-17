#!/usr/bin/env bash

set -e

DEFAULT_WORKSPACE_DIR="$HOME/Desktop/Insta360Playground"
RUN_CONFIG="${RUN_CONFIG:-$DEFAULT_WORKSPACE_DIR/config/run_4k_record.yaml}"

USER_DECODER_OUTPUT_WIDTH_WAS_SET="${DECODER_OUTPUT_WIDTH+x}"
USER_DECODER_OUTPUT_HEIGHT_WAS_SET="${DECODER_OUTPUT_HEIGHT+x}"
USER_DECODER_EXPECTED_STREAM_WIDTH_WAS_SET="${DECODER_EXPECTED_STREAM_WIDTH+x}"
USER_DECODER_EXPECTED_STREAM_HEIGHT_WAS_SET="${DECODER_EXPECTED_STREAM_HEIGHT+x}"
USER_VIRTUAL_OUTPUT_WIDTH_WAS_SET="${VIRTUAL_OUTPUT_WIDTH+x}"
USER_VIRTUAL_OUTPUT_HEIGHT_WAS_SET="${VIRTUAL_OUTPUT_HEIGHT+x}"
USER_VIRTUAL_MAX_OUTPUT_FPS_WAS_SET="${VIRTUAL_MAX_OUTPUT_FPS+x}"
USER_VIRTUAL_INTERPOLATION_WAS_SET="${VIRTUAL_INTERPOLATION+x}"
USER_VIRTUAL_FISHEYE_RADIUS_SCALE_WAS_SET="${VIRTUAL_FISHEYE_RADIUS_SCALE+x}"
USER_APRILTAG_PREVIEW_RATE_WAS_SET="${APRILTAG_PREVIEW_RATE+x}"
USER_APRILTAG_PREVIEW_TILE_WIDTH_WAS_SET="${APRILTAG_PREVIEW_TILE_WIDTH+x}"
USER_APRILTAG_PREVIEW_TILE_HEIGHT_WAS_SET="${APRILTAG_PREVIEW_TILE_HEIGHT+x}"

if [ -n "${RUN_CONFIG}" ] && [ -f "${RUN_CONFIG}" ]; then
    eval "$(python3 - "${RUN_CONFIG}" <<'PY'
import os
import shlex
import sys

import yaml

config_path = sys.argv[1]
with open(config_path, "r", encoding="utf-8") as f:
    data = yaml.safe_load(f) or {}

mapping = {
    "WORKSPACE_DIR": ("workspace", "dir"),
    "BAG_BASE_DIR": ("session", "bag_base_dir"),
    "SESSION_NAME_PREFIX": ("session", "name_prefix"),
    "RECORD_BAG": ("session", "record_bag"),
    "MAVROS_ENABLE": ("mavros", "enable"),
    "FCU_PORT": ("mavros", "fcu_port"),
    "BAUD": ("mavros", "baud"),
    "MAVROS_SYSTEM_ID": ("mavros", "system_id"),
    "MAVROS_TARGET_SYSTEM_ID": ("mavros", "target_system_id"),
    "MAVROS_COMPONENT_ID": ("mavros", "component_id"),
    "MAVROS_IMU_RATE": ("mavros", "imu_rate"),
    "STREAM_MODE": ("camera", "stream_mode"),
    "VIDEO_RESOLUTION": ("camera", "video_resolution"),
    "VIDEO_BITRATE_MBPS": ("camera", "video_bitrate_mbps"),
    "VIDEO_READY_TIMEOUT_SEC": ("camera", "ready_timeout_sec"),
    "VIDEO_START_RETRIES": ("camera", "start_retries"),
    "VIDEO_RETRY_DELAY_SEC": ("camera", "retry_delay_sec"),
    "SDK_LIVE_CAPTURE_BITRATE_MBPS": ("camera", "sdk_live_capture_bitrate_mbps"),
    "USING_LRV": ("camera", "using_lrv"),
    "ENABLE_AUDIO": ("camera", "enable_audio"),
    "ENABLE_GYRO": ("camera", "enable_gyro"),
    "CAMERA_SERVICE_PORT": ("camera", "service_port"),
    "CAMERA_WHITE_BALANCE": ("camera", "white_balance"),
    "CAMERA_EXPOSURE_MODE": ("camera", "exposure_mode"),
    "CAMERA_ISO": ("camera", "iso"),
    "CAMERA_SHUTTER_SPEED": ("camera", "shutter_speed"),
    "CAMERA_EV_BIAS": ("camera", "ev_bias"),
    "CAMERA_VIDEO_ISO_TOP_LIMIT": ("camera", "video_iso_top_limit"),
    "CLEAN_STALE_INSTA360_PROCESSES": ("camera", "clean_stale_processes"),
    "WAIT_FOR_VIDEO_SUBSCRIBERS": ("camera", "wait_for_video_subscribers"),
    "WAIT_FOR_VIDEO_SUBSCRIBERS_TIMEOUT_SEC": ("camera", "wait_for_video_subscribers_timeout_sec"),
    "DECODE_PREVIEW": ("decoder", "enable"),
    "DECODER_NAME": ("decoder", "name"),
    "USE_GSTREAMER_DECODER": ("decoder", "use_gstreamer_decoder"),
    "GSTREAMER_PIPELINE": ("decoder", "gstreamer_pipeline"),
    "DECODER_SWAP_RED_BLUE": ("decoder", "swap_red_blue"),
    "DECODER_THREADS": ("decoder", "threads"),
    "DECODER_OUTPUT_WIDTH": ("decoder", "output_width"),
    "DECODER_OUTPUT_HEIGHT": ("decoder", "output_height"),
    "DECODER_EXPECTED_STREAM_WIDTH": ("decoder", "expected_stream_width"),
    "DECODER_EXPECTED_STREAM_HEIGHT": ("decoder", "expected_stream_height"),
    "DECODER_COMPRESSED_QUEUE_SIZE": ("decoder", "compressed_queue_size"),
    "DECODER_MAX_QUEUE_SIZE": ("decoder", "max_queue_size"),
    "STRICT_SINGLE_COMPRESSED_PUBLISHER": ("decoder", "strict_single_compressed_publisher"),
    "EQUIRECTANGULAR": ("equirectangular", "enable"),
    "VIRTUAL_CAMERAS": ("virtual_cameras", "enable"),
    "VIRTUAL_CONFIG": ("virtual_cameras", "config"),
    "VIRTUAL_READY_TIMEOUT_SEC": ("virtual_cameras", "ready_timeout_sec"),
    "VIRTUAL_OUTPUT_WIDTH": ("virtual_cameras", "output_width"),
    "VIRTUAL_OUTPUT_HEIGHT": ("virtual_cameras", "output_height"),
    "VIRTUAL_MAX_OUTPUT_FPS": ("virtual_cameras", "max_output_fps"),
    "VIRTUAL_INTERPOLATION": ("virtual_cameras", "interpolation"),
    "VIRTUAL_USE_CUDA_REMAP": ("virtual_cameras", "use_cuda_remap"),
    "VIRTUAL_CROP_SIZE": ("virtual_cameras", "crop_size"),
    "VIRTUAL_FISHEYE_RADIUS_SCALE": ("virtual_cameras", "fisheye_radius_scale"),
    "VIRTUAL_SEAM_BLEND_DEG": ("virtual_cameras", "seam_blend_deg"),
    "VIRTUAL_SEAM_Z_OFFSET": ("virtual_cameras", "seam_z_offset"),
    "VIRTUAL_BACK_TRANSLATION_Z_OFFSET": ("virtual_cameras", "back_translation_z_offset"),
    "VIRTUAL_EXPOSURE_BALANCE": ("virtual_cameras", "exposure_balance"),
    "VIRTUAL_EXPOSURE_BALANCE_ALPHA": ("virtual_cameras", "exposure_balance_alpha"),
    "VIRTUAL_EXPOSURE_BALANCE_MAX_GAIN": ("virtual_cameras", "exposure_balance_max_gain"),
    "VIRTUAL_EXPOSURE_BALANCE_LOCK_AFTER_FRAMES": ("virtual_cameras", "exposure_balance_lock_after_frames"),
    "VIRTUAL_TUNER": ("virtual_cameras", "tuner", "enable"),
    "VIRTUAL_TUNER_HOST": ("virtual_cameras", "tuner", "host"),
    "VIRTUAL_TUNER_PORT": ("virtual_cameras", "tuner", "port"),
    "YOLO_AZIMUTH": ("yolo", "enable"),
    "YOLO_CONFIG": ("yolo", "config"),
    "APRILTAG_POSE": ("apriltag", "enable"),
    "APRILTAG_PERFORMANCE_PROFILE": ("apriltag", "performance_profile"),
    "APRILTAG_TAGS_CONFIG": ("apriltag", "tags_config"),
    "APRILTAG_FRAMES_CONFIG": ("apriltag", "frames_config"),
    "APRILTAG_CAMERA_NAMES": ("apriltag", "camera_names"),
    "APRILTAG_TAG_FAMILY": ("apriltag", "tag_family"),
    "APRILTAG_TAG_SIZE": ("apriltag", "tag_size"),
    "APRILTAG_RIG_FRAME": ("apriltag", "rig_frame"),
    "APRILTAG_DEDUP_WINDOW_MS": ("apriltag", "dedup_window_ms"),
    "APRILTAG_PUBLISH_TF": ("apriltag", "publish_tf"),
    "APRILTAG_PREVIEW": ("apriltag", "preview", "enable"),
    "APRILTAG_PREVIEW_TOPIC": ("apriltag", "preview", "topic"),
    "APRILTAG_PREVIEW_RATE": ("apriltag", "preview", "rate"),
    "APRILTAG_PREVIEW_TILE_WIDTH": ("apriltag", "preview", "tile_width"),
    "APRILTAG_PREVIEW_TILE_HEIGHT": ("apriltag", "preview", "tile_height"),
    "APRILTAG_PREVIEW_SHOW_WINDOW": ("apriltag", "preview", "show_window"),
}

def lookup(root, path):
    value = root
    for key in path:
        if not isinstance(value, dict) or key not in value:
            return None
        value = value[key]
    return value

def normalize(value):
    if isinstance(value, bool):
        return "true" if value else "false"
    if value is None:
        return ""
    if isinstance(value, str):
        return os.path.expandvars(os.path.expanduser(value))
    return str(value)

for env_name, path in mapping.items():
    if env_name in os.environ:
        continue
    value = lookup(data, path)
    if value is None:
        continue
    print(f"export {env_name}={shlex.quote(normalize(value))}")
PY
)"
    echo "加载运行配置: ${RUN_CONFIG}"
elif [ -n "${RUN_CONFIG}" ]; then
    echo "运行配置不存在，使用脚本内置默认值: ${RUN_CONFIG}"
fi

WORKSPACE_DIR="${WORKSPACE_DIR:-$DEFAULT_WORKSPACE_DIR}"
TEST_CALIBRATION="${TEST_CALIBRATION:-false}"
BAG_BASE_DIR="${BAG_BASE_DIR:-$HOME/Desktop}"
SESSION_NAME_PREFIX="${SESSION_NAME_PREFIX:-insta360_2k_stream}"
SESSION_NAME="${SESSION_NAME:-${SESSION_NAME_PREFIX}_$(date +%Y%m%d_%H%M%S)}"
BAG_PATH="${BAG_PATH:-$BAG_BASE_DIR/$SESSION_NAME}"
RECORD_BAG="${RECORD_BAG:-true}"

MAVROS_ENABLE="${MAVROS_ENABLE:-true}"
FCU_PORT="${FCU_PORT:-/dev/ttyTHS1}"
BAUD="${BAUD:-921600}"
MAVROS_SYSTEM_ID="${MAVROS_SYSTEM_ID:-1}"
MAVROS_TARGET_SYSTEM_ID="${MAVROS_TARGET_SYSTEM_ID:-2}"
MAVROS_COMPONENT_ID="${MAVROS_COMPONENT_ID:-191}"
MAVROS_IMU_RATE="${MAVROS_IMU_RATE:-200.0}"

STREAM_MODE="${STREAM_MODE:-camera_sdk_live}"
VIDEO_RESOLUTION="${VIDEO_RESOLUTION:-RES_2560_1280P30}"
VIDEO_BITRATE_MBPS="${VIDEO_BITRATE_MBPS:-12.0}"
VIDEO_READY_TIMEOUT_SEC="${VIDEO_READY_TIMEOUT_SEC:-20}"
VIDEO_START_RETRIES="${VIDEO_START_RETRIES:-2}"
VIDEO_RETRY_DELAY_SEC="${VIDEO_RETRY_DELAY_SEC:-3}"
SDK_LIVE_CAPTURE_BITRATE_MBPS="${SDK_LIVE_CAPTURE_BITRATE_MBPS:-0.0}"
USING_LRV="${USING_LRV:-false}"
ENABLE_AUDIO="${ENABLE_AUDIO:-false}"
ENABLE_GYRO="${ENABLE_GYRO:-true}"
CAMERA_SERVICE_PORT="${CAMERA_SERVICE_PORT:-18080}"
CAMERA_WHITE_BALANCE="${CAMERA_WHITE_BALANCE:-}"
CAMERA_EXPOSURE_MODE="${CAMERA_EXPOSURE_MODE:-}"
CAMERA_ISO="${CAMERA_ISO:-0}"
CAMERA_SHUTTER_SPEED="${CAMERA_SHUTTER_SPEED:-0.0}"
CAMERA_EV_BIAS="${CAMERA_EV_BIAS:-0}"
CAMERA_VIDEO_ISO_TOP_LIMIT="${CAMERA_VIDEO_ISO_TOP_LIMIT:-0}"
CLEAN_STALE_INSTA360_PROCESSES="${CLEAN_STALE_INSTA360_PROCESSES:-true}"
WAIT_FOR_VIDEO_SUBSCRIBERS="${WAIT_FOR_VIDEO_SUBSCRIBERS:-true}"
WAIT_FOR_VIDEO_SUBSCRIBERS_TIMEOUT_SEC="${WAIT_FOR_VIDEO_SUBSCRIBERS_TIMEOUT_SEC:-8.0}"
DECODE_PREVIEW="${DECODE_PREVIEW:-false}"
EQUIRECTANGULAR="${EQUIRECTANGULAR:-false}"
VIRTUAL_CAMERAS="${VIRTUAL_CAMERAS:-false}"
VIRTUAL_CONFIG="${VIRTUAL_CONFIG:-}"
VIRTUAL_READY_TIMEOUT_SEC="${VIRTUAL_READY_TIMEOUT_SEC:-20}"
DECODER_NAME="${DECODER_NAME:-h264_v4l2m2m}"
USE_GSTREAMER_DECODER="${USE_GSTREAMER_DECODER:-true}"
GSTREAMER_PIPELINE="${GSTREAMER_PIPELINE:-}"
DECODER_SWAP_RED_BLUE="${DECODER_SWAP_RED_BLUE:-false}"
DECODER_THREADS="${DECODER_THREADS:-2}"
DECODER_OUTPUT_WIDTH_WAS_SET="${USER_DECODER_OUTPUT_WIDTH_WAS_SET}"
DECODER_OUTPUT_WIDTH="${DECODER_OUTPUT_WIDTH:-640}"
DECODER_OUTPUT_HEIGHT_WAS_SET="${USER_DECODER_OUTPUT_HEIGHT_WAS_SET}"
DECODER_OUTPUT_HEIGHT="${DECODER_OUTPUT_HEIGHT:-320}"
DECODER_EXPECTED_STREAM_WIDTH_WAS_SET="${USER_DECODER_EXPECTED_STREAM_WIDTH_WAS_SET}"
DECODER_EXPECTED_STREAM_WIDTH="${DECODER_EXPECTED_STREAM_WIDTH:-2560}"
DECODER_EXPECTED_STREAM_HEIGHT_WAS_SET="${USER_DECODER_EXPECTED_STREAM_HEIGHT_WAS_SET}"
DECODER_EXPECTED_STREAM_HEIGHT="${DECODER_EXPECTED_STREAM_HEIGHT:-1280}"
DECODER_COMPRESSED_QUEUE_SIZE="${DECODER_COMPRESSED_QUEUE_SIZE:-30}"
DECODER_MAX_QUEUE_SIZE="${DECODER_MAX_QUEUE_SIZE:-1}"
STRICT_SINGLE_COMPRESSED_PUBLISHER="${STRICT_SINGLE_COMPRESSED_PUBLISHER:-true}"
VIRTUAL_OUTPUT_WIDTH_WAS_SET="${USER_VIRTUAL_OUTPUT_WIDTH_WAS_SET}"
VIRTUAL_OUTPUT_WIDTH="${VIRTUAL_OUTPUT_WIDTH:-960}"
VIRTUAL_OUTPUT_HEIGHT_WAS_SET="${USER_VIRTUAL_OUTPUT_HEIGHT_WAS_SET}"
VIRTUAL_OUTPUT_HEIGHT="${VIRTUAL_OUTPUT_HEIGHT:-960}"
VIRTUAL_MAX_OUTPUT_FPS_WAS_SET="${USER_VIRTUAL_MAX_OUTPUT_FPS_WAS_SET}"
VIRTUAL_MAX_OUTPUT_FPS="${VIRTUAL_MAX_OUTPUT_FPS:-0.0}"
VIRTUAL_INTERPOLATION_WAS_SET="${USER_VIRTUAL_INTERPOLATION_WAS_SET}"
VIRTUAL_INTERPOLATION="${VIRTUAL_INTERPOLATION:-linear}"
VIRTUAL_USE_CUDA_REMAP="${VIRTUAL_USE_CUDA_REMAP:-true}"
VIRTUAL_CROP_SIZE="${VIRTUAL_CROP_SIZE:-0}"
VIRTUAL_FISHEYE_RADIUS_SCALE_WAS_SET="${USER_VIRTUAL_FISHEYE_RADIUS_SCALE_WAS_SET}"
VIRTUAL_FISHEYE_RADIUS_SCALE="${VIRTUAL_FISHEYE_RADIUS_SCALE:-1.0}"
VIRTUAL_SEAM_BLEND_DEG="${VIRTUAL_SEAM_BLEND_DEG:-0.0}"
VIRTUAL_SEAM_Z_OFFSET="${VIRTUAL_SEAM_Z_OFFSET:-0.0}"
VIRTUAL_BACK_TRANSLATION_Z_OFFSET="${VIRTUAL_BACK_TRANSLATION_Z_OFFSET:-0.0}"
VIRTUAL_EXPOSURE_BALANCE="${VIRTUAL_EXPOSURE_BALANCE:-true}"
VIRTUAL_EXPOSURE_BALANCE_ALPHA="${VIRTUAL_EXPOSURE_BALANCE_ALPHA:-0.05}"
VIRTUAL_EXPOSURE_BALANCE_MAX_GAIN="${VIRTUAL_EXPOSURE_BALANCE_MAX_GAIN:-1.35}"
VIRTUAL_EXPOSURE_BALANCE_LOCK_AFTER_FRAMES="${VIRTUAL_EXPOSURE_BALANCE_LOCK_AFTER_FRAMES:-45}"
VIRTUAL_TUNER="${VIRTUAL_TUNER:-false}"
VIRTUAL_TUNER_HOST="${VIRTUAL_TUNER_HOST:-0.0.0.0}"
VIRTUAL_TUNER_PORT="${VIRTUAL_TUNER_PORT:-8765}"
YOLO_AZIMUTH="${YOLO_AZIMUTH:-false}"
YOLO_CONFIG="${YOLO_CONFIG:-}"
APRILTAG_POSE="${APRILTAG_POSE:-false}"
APRILTAG_PERFORMANCE_PROFILE="${APRILTAG_PERFORMANCE_PROFILE:-balanced}"
APRILTAG_TAGS_CONFIG="${APRILTAG_TAGS_CONFIG:-}"
APRILTAG_FRAMES_CONFIG="${APRILTAG_FRAMES_CONFIG:-}"
APRILTAG_CAMERA_NAMES="${APRILTAG_CAMERA_NAMES:-}"
APRILTAG_TAG_FAMILY="${APRILTAG_TAG_FAMILY:-}"
APRILTAG_TAG_SIZE="${APRILTAG_TAG_SIZE:-}"
APRILTAG_RIG_FRAME="${APRILTAG_RIG_FRAME:-insta360_virtual_rig}"
APRILTAG_DEDUP_WINDOW_MS="${APRILTAG_DEDUP_WINDOW_MS:-50.0}"
APRILTAG_PUBLISH_TF="${APRILTAG_PUBLISH_TF:-true}"
APRILTAG_PREVIEW="${APRILTAG_PREVIEW:-true}"
APRILTAG_PREVIEW_TOPIC="${APRILTAG_PREVIEW_TOPIC:-/insta360/tags/preview}"
APRILTAG_PREVIEW_RATE_WAS_SET="${USER_APRILTAG_PREVIEW_RATE_WAS_SET}"
APRILTAG_PREVIEW_RATE="${APRILTAG_PREVIEW_RATE:-10.0}"
APRILTAG_PREVIEW_TILE_WIDTH_WAS_SET="${USER_APRILTAG_PREVIEW_TILE_WIDTH_WAS_SET}"
APRILTAG_PREVIEW_TILE_WIDTH="${APRILTAG_PREVIEW_TILE_WIDTH:-480}"
APRILTAG_PREVIEW_TILE_HEIGHT_WAS_SET="${USER_APRILTAG_PREVIEW_TILE_HEIGHT_WAS_SET}"
APRILTAG_PREVIEW_TILE_HEIGHT="${APRILTAG_PREVIEW_TILE_HEIGHT:-360}"
APRILTAG_PREVIEW_SHOW_WINDOW="${APRILTAG_PREVIEW_SHOW_WINDOW:-false}"

if [ "${TEST_CALIBRATION}" = "true" ]; then
    RECORD_BAG="false"
    MAVROS_ENABLE="false"
    VIRTUAL_CAMERAS="true"
    VIRTUAL_TUNER="true"
    if [ -z "${VIRTUAL_FISHEYE_RADIUS_SCALE_WAS_SET}" ]; then
        VIRTUAL_FISHEYE_RADIUS_SCALE="1.0"
    fi
    SESSION_NAME="insta360_calibration_test_$(date +%Y%m%d_%H%M%S)"
    echo "进入官方参数快速测试模式。"
    echo "  录包: 关闭"
    echo "  MAVROS: 关闭"
    echo "  虚拟相机: 开启"
    echo "  调参 UI: http://${VIRTUAL_TUNER_HOST}:${VIRTUAL_TUNER_PORT}"
    if [ -n "${VIRTUAL_CONFIG}" ]; then
        echo "  参数文件: ${VIRTUAL_CONFIG}"
    else
        echo "  参数文件: 包内官方 CameraSDK offset 默认配置"
    fi
fi

CAMERA_PID=""
BAG_PID=""
MAVROS_PID=""
VIRTUAL_CAMERAS_PID=""
YOLO_AZIMUTH_PID=""
APRILTAG_POSE_PID=""

cleanup() {
    local exit_code="${1:-0}"
    echo -e "\n正在安全关闭..."
    if [ -n "${BAG_PID}" ]; then
        kill -INT "${BAG_PID}" 2>/dev/null || true
        wait "${BAG_PID}" 2>/dev/null || true
    fi
    if [ -n "${CAMERA_PID}" ]; then
        kill -INT "${CAMERA_PID}" 2>/dev/null || true
        wait "${CAMERA_PID}" 2>/dev/null || true
    fi
    if [ -n "${MAVROS_PID}" ]; then
        kill -INT "${MAVROS_PID}" 2>/dev/null || true
        wait "${MAVROS_PID}" 2>/dev/null || true
    fi
    if [ -n "${APRILTAG_POSE_PID}" ]; then
        kill -INT "${APRILTAG_POSE_PID}" 2>/dev/null || true
        wait "${APRILTAG_POSE_PID}" 2>/dev/null || true
    fi
    if [ -n "${YOLO_AZIMUTH_PID}" ]; then
        kill -INT "${YOLO_AZIMUTH_PID}" 2>/dev/null || true
        wait "${YOLO_AZIMUTH_PID}" 2>/dev/null || true
    fi
    if [ -n "${VIRTUAL_CAMERAS_PID}" ]; then
        kill -INT "${VIRTUAL_CAMERAS_PID}" 2>/dev/null || true
        wait "${VIRTUAL_CAMERAS_PID}" 2>/dev/null || true
    fi
    if [ "${RECORD_BAG}" = "true" ]; then
        echo "bag 保存至: ${BAG_PATH}"
    fi
    exit "${exit_code}"
}
trap cleanup SIGINT SIGTERM

source /opt/ros/humble/setup.bash
if [ -f "${WORKSPACE_DIR}/install/setup.bash" ]; then
    source "${WORKSPACE_DIR}/install/setup.bash"
else
    echo "找不到工作空间 setup.bash: ${WORKSPACE_DIR}/install/setup.bash"
    echo "请先运行: ${WORKSPACE_DIR}/scripts/deploy_orin_nx.sh --build-only"
    exit 1
fi

export ROS2CLI_DISABLE_DAEMON="${ROS2CLI_DISABLE_DAEMON:-1}"

set -u

cleanup_stale_insta360_processes() {
    if [ "${CLEAN_STALE_INSTA360_PROCESSES}" != "true" ]; then
        return 0
    fi

    local pids
    pids="$(pgrep -f "/insta360_ros_driver/insta360_ros_driver" 2>/dev/null || true)"
    if [ -z "${pids}" ]; then
        return 0
    fi

    echo "发现残留 insta360_ros_driver 进程，先关闭以释放 CameraSDK 端口/USB: ${pids}"
    kill -INT ${pids} 2>/dev/null || true
    sleep 2

    local alive=""
    local pid
    for pid in ${pids}; do
        if kill -0 "${pid}" 2>/dev/null; then
            alive="${alive} ${pid}"
        fi
    done
    if [ -n "${alive}" ]; then
        echo "残留进程未响应 SIGINT，发送 SIGTERM:${alive}"
        kill -TERM ${alive} 2>/dev/null || true
        sleep 1
    fi
}

start_camera_launch() {
    echo "启动 Insta360 压缩取流与解码预览..."
    CAMERA_LAUNCH_ARGS=(
        stream_mode:="${STREAM_MODE}"
        video_resolution:="${VIDEO_RESOLUTION}"
        video_bitrate_mbps:="${VIDEO_BITRATE_MBPS}"
        sdk_live_capture_bitrate_mbps:="${SDK_LIVE_CAPTURE_BITRATE_MBPS}"
        using_lrv:="${USING_LRV}"
        enable_audio:="${ENABLE_AUDIO}"
        enable_gyro:="${ENABLE_GYRO}"
        camera_service_port:="${CAMERA_SERVICE_PORT}"
        camera_iso:="${CAMERA_ISO}"
        camera_shutter_speed:="${CAMERA_SHUTTER_SPEED}"
        camera_ev_bias:="${CAMERA_EV_BIAS}"
        camera_video_iso_top_limit:="${CAMERA_VIDEO_ISO_TOP_LIMIT}"
        wait_for_video_subscribers:="${WAIT_FOR_VIDEO_SUBSCRIBERS}"
        wait_for_video_subscribers_timeout_sec:="${WAIT_FOR_VIDEO_SUBSCRIBERS_TIMEOUT_SEC}"
        decode_preview:="${DECODE_PREVIEW}"
        equirectangular:="${EQUIRECTANGULAR}"
        decoder_name:="${DECODER_NAME}"
        use_gstreamer_decoder:="${USE_GSTREAMER_DECODER}"
        decoder_swap_red_blue:="${DECODER_SWAP_RED_BLUE}"
        decoder_threads:="${DECODER_THREADS}"
        decoder_output_width:="${DECODER_OUTPUT_WIDTH}"
        decoder_output_height:="${DECODER_OUTPUT_HEIGHT}"
        decoder_expected_stream_width:="${DECODER_EXPECTED_STREAM_WIDTH}"
        decoder_expected_stream_height:="${DECODER_EXPECTED_STREAM_HEIGHT}"
        decoder_compressed_queue_size:="${DECODER_COMPRESSED_QUEUE_SIZE}"
        decoder_max_queue_size:="${DECODER_MAX_QUEUE_SIZE}"
    )
    if [ -n "${CAMERA_WHITE_BALANCE}" ]; then
        CAMERA_LAUNCH_ARGS+=(camera_white_balance:="${CAMERA_WHITE_BALANCE}")
    fi
    if [ -n "${CAMERA_EXPOSURE_MODE}" ]; then
        CAMERA_LAUNCH_ARGS+=(camera_exposure_mode:="${CAMERA_EXPOSURE_MODE}")
    fi
    if [ -n "${GSTREAMER_PIPELINE}" ]; then
        CAMERA_LAUNCH_ARGS+=(gstreamer_pipeline:="${GSTREAMER_PIPELINE}")
    fi
    ros2 launch insta360_ros_driver bringup.launch.xml "${CAMERA_LAUNCH_ARGS[@]}" &
    CAMERA_PID=$!
}

stop_camera_launch() {
    if [ -n "${CAMERA_PID}" ]; then
        kill -INT "${CAMERA_PID}" 2>/dev/null || true
        wait "${CAMERA_PID}" 2>/dev/null || true
        CAMERA_PID=""
    fi
}

wait_for_video_ready() {
    local topic="/dual_fisheye/image/compressed"
    echo "等待 CameraSDK 压缩首包: ${topic} (timeout ${VIDEO_READY_TIMEOUT_SEC}s)..."
    wait_for_topic_once "${topic}" "${VIDEO_READY_TIMEOUT_SEC}" /tmp/insta360_video_ready.log "sensor_msgs.msg:CompressedImage"
}

wait_for_virtual_camera_ready() {
    local topic="/virtual_camera/front/image"
    echo "等待虚拟镜头首帧: ${topic} (timeout ${VIRTUAL_READY_TIMEOUT_SEC}s)..."
    wait_for_topic_once "${topic}" "${VIRTUAL_READY_TIMEOUT_SEC}" /tmp/insta360_virtual_ready.log "sensor_msgs.msg:Image"
}

wait_for_topic_once() {
    local topic="$1"
    local timeout_sec="$2"
    local log_file="$3"
    local msg_type="$4"
    timeout_sec="${timeout_sec%.*}"
    : > "${log_file}"
    python3 - "${topic}" "${timeout_sec}" "${msg_type}" >>"${log_file}" 2>&1 <<'PY'
import importlib
import sys
import time
import uuid

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

topic = sys.argv[1]
timeout_sec = float(sys.argv[2])
msg_type = sys.argv[3]
module_name, class_name = msg_type.split(":", 1)
msg_cls = getattr(importlib.import_module(module_name), class_name)

rclpy.init(args=None)
node = rclpy.create_node(f"insta360_wait_for_topic_{uuid.uuid4().hex[:8]}")
got_message = {"value": False}

def callback(_msg):
    got_message["value"] = True

qos = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
)
subscription = node.create_subscription(msg_cls, topic, callback, qos)
deadline = time.monotonic() + timeout_sec
try:
    while rclpy.ok() and time.monotonic() < deadline and not got_message["value"]:
        rclpy.spin_once(node, timeout_sec=0.2)
finally:
    node.destroy_subscription(subscription)
    node.destroy_node()
    rclpy.shutdown()

if got_message["value"]:
    print(f"received one message from {topic}")
    sys.exit(0)

print(f"timeout waiting for {topic}")
sys.exit(1)
PY
}

check_single_compressed_publisher() {
    if [ "${STRICT_SINGLE_COMPRESSED_PUBLISHER}" != "true" ]; then
        return 0
    fi

    local topic="/dual_fisheye/image/compressed"
    local info
    info="$(ros2 topic info "${topic}" 2>/tmp/insta360_topic_info_error.log || true)"
    local count
    count="$(printf "%s\n" "${info}" | awk -F': ' '/Publisher count/ {print $2; exit}')"
    if [ -z "${count}" ]; then
        echo "无法确认 ${topic} publisher 数量，继续启动；详细错误见 /tmp/insta360_topic_info_error.log"
        return 0
    fi
    if [ "${count}" != "1" ]; then
        echo "检测到 ${topic} publisher 数量异常: ${count}"
        echo "这会导致 decoder 混吃不同分辨率 H.264，表现为 2K/4K 频闪。"
        ros2 topic info "${topic}" -v 2>/dev/null || true
        echo "请先停止旧 launch、rosbag play 或其他相机发布源后再启动。"
        return 1
    fi
    echo "${topic} publisher 数量正常: 1"
    return 0
}

start_camera_with_retry() {
    local attempt=1
    local max_attempts=$((VIDEO_START_RETRIES + 1))
    while [ "${attempt}" -le "${max_attempts}" ]; do
        start_camera_launch
        if wait_for_video_ready; then
            echo "视频首帧已收到。"
            return 0
        fi
        echo "未等到视频首帧，重启相机链路 (${attempt}/${max_attempts})。"
        tail -n 40 /tmp/insta360_video_ready.log 2>/dev/null || true
        stop_camera_launch
        sleep "${VIDEO_RETRY_DELAY_SEC}"
        attempt=$((attempt + 1))
    done
    echo "多次重试后仍未等到视频首帧。请检查相机连接/电源/USB 占用。"
    return 1
}

if [ "${VIRTUAL_CAMERAS}" = "true" ] && [ "${DECODE_PREVIEW}" != "true" ]; then
    echo "VIRTUAL_CAMERAS=true 需要 /dual_fisheye/image，已自动启用 DECODE_PREVIEW=true。"
    DECODE_PREVIEW="true"
fi

if [ "${VIRTUAL_CAMERAS}" = "true" ] && [ -n "${VIRTUAL_CONFIG}" ] && [ ! -f "${VIRTUAL_CONFIG}" ]; then
    echo "找不到虚拟相机参数文件: ${VIRTUAL_CONFIG}"
    echo "请检查 VIRTUAL_CONFIG 路径；留空则使用包内官方 CameraSDK offset 默认配置。"
    exit 1
fi

if [ "${YOLO_AZIMUTH}" = "true" ]; then
    VIRTUAL_CAMERAS="true"
    if [ -n "${YOLO_CONFIG}" ] && [ ! -f "${YOLO_CONFIG}" ]; then
        echo "找不到 YOLO 参数文件: ${YOLO_CONFIG}"
        exit 1
    fi
    if ! ros2 pkg prefix insta360_yolo_azimuth >/dev/null 2>&1; then
        echo "找不到 insta360_yolo_azimuth 包，请先运行 colcon build。"
        exit 1
    fi
fi

if [ "${APRILTAG_POSE}" = "true" ]; then
    VIRTUAL_CAMERAS="true"
    if [ "${APRILTAG_PERFORMANCE_PROFILE}" = "balanced" ]; then
        [ -z "${DECODER_OUTPUT_WIDTH_WAS_SET}" ] && DECODER_OUTPUT_WIDTH="640"
        [ -z "${DECODER_OUTPUT_HEIGHT_WAS_SET}" ] && DECODER_OUTPUT_HEIGHT="320"
        [ -z "${VIRTUAL_OUTPUT_WIDTH_WAS_SET}" ] && VIRTUAL_OUTPUT_WIDTH="480"
        [ -z "${VIRTUAL_OUTPUT_HEIGHT_WAS_SET}" ] && VIRTUAL_OUTPUT_HEIGHT="480"
        [ -z "${VIRTUAL_MAX_OUTPUT_FPS_WAS_SET}" ] && VIRTUAL_MAX_OUTPUT_FPS="8.0"
        [ -z "${VIRTUAL_INTERPOLATION_WAS_SET}" ] && VIRTUAL_INTERPOLATION="nearest"
        [ -z "${APRILTAG_PREVIEW_RATE_WAS_SET}" ] && APRILTAG_PREVIEW_RATE="5.0"
        [ -z "${APRILTAG_PREVIEW_TILE_WIDTH_WAS_SET}" ] && APRILTAG_PREVIEW_TILE_WIDTH="320"
        [ -z "${APRILTAG_PREVIEW_TILE_HEIGHT_WAS_SET}" ] && APRILTAG_PREVIEW_TILE_HEIGHT="240"
        echo "APRILTAG_POSE balanced profile: raw_stream=${VIDEO_RESOLUTION}, decoder=${DECODER_OUTPUT_WIDTH}x${DECODER_OUTPUT_HEIGHT}, virtual=${VIRTUAL_OUTPUT_WIDTH}x${VIRTUAL_OUTPUT_HEIGHT}@${VIRTUAL_MAX_OUTPUT_FPS}Hz"
    elif [ "${APRILTAG_PERFORMANCE_PROFILE}" = "low" ]; then
        [ -z "${DECODER_OUTPUT_WIDTH_WAS_SET}" ] && DECODER_OUTPUT_WIDTH="480"
        [ -z "${DECODER_OUTPUT_HEIGHT_WAS_SET}" ] && DECODER_OUTPUT_HEIGHT="240"
        [ -z "${VIRTUAL_OUTPUT_WIDTH_WAS_SET}" ] && VIRTUAL_OUTPUT_WIDTH="384"
        [ -z "${VIRTUAL_OUTPUT_HEIGHT_WAS_SET}" ] && VIRTUAL_OUTPUT_HEIGHT="384"
        [ -z "${VIRTUAL_MAX_OUTPUT_FPS_WAS_SET}" ] && VIRTUAL_MAX_OUTPUT_FPS="5.0"
        [ -z "${VIRTUAL_INTERPOLATION_WAS_SET}" ] && VIRTUAL_INTERPOLATION="nearest"
        [ -z "${APRILTAG_PREVIEW_RATE_WAS_SET}" ] && APRILTAG_PREVIEW_RATE="3.0"
        [ -z "${APRILTAG_PREVIEW_TILE_WIDTH_WAS_SET}" ] && APRILTAG_PREVIEW_TILE_WIDTH="256"
        [ -z "${APRILTAG_PREVIEW_TILE_HEIGHT_WAS_SET}" ] && APRILTAG_PREVIEW_TILE_HEIGHT="192"
        echo "APRILTAG_POSE low profile: raw_stream=${VIDEO_RESOLUTION}, decoder=${DECODER_OUTPUT_WIDTH}x${DECODER_OUTPUT_HEIGHT}, virtual=${VIRTUAL_OUTPUT_WIDTH}x${VIRTUAL_OUTPUT_HEIGHT}@${VIRTUAL_MAX_OUTPUT_FPS}Hz"
    fi
    if ! ros2 pkg prefix insta360_apriltag_pose >/dev/null 2>&1; then
        echo "找不到 insta360_apriltag_pose 包，请先运行 deploy/build。"
        exit 1
    fi
fi

cleanup_stale_insta360_processes
start_camera_with_retry
if ! check_single_compressed_publisher; then
    cleanup 1
fi

if [ "${VIRTUAL_CAMERAS}" = "true" ]; then
    echo "启动 pinhole 虚拟相机: /dual_fisheye/image -> /virtual_camera/*/image"
    VIRTUAL_LAUNCH_ARGS=()
    if [ -n "${VIRTUAL_CONFIG}" ]; then
        echo "加载虚拟相机参数文件: ${VIRTUAL_CONFIG}"
        VIRTUAL_LAUNCH_ARGS+=(config:="${VIRTUAL_CONFIG}")
    fi
    VIRTUAL_LAUNCH_ARGS+=(
        crop_size:="${VIRTUAL_CROP_SIZE}"
        output_width:="${VIRTUAL_OUTPUT_WIDTH}"
        output_height:="${VIRTUAL_OUTPUT_HEIGHT}"
        max_output_fps:="${VIRTUAL_MAX_OUTPUT_FPS}"
        interpolation:="${VIRTUAL_INTERPOLATION}"
        use_cuda_remap:="${VIRTUAL_USE_CUDA_REMAP}"
        fisheye_radius_scale:="${VIRTUAL_FISHEYE_RADIUS_SCALE}"
        seam_blend_deg:="${VIRTUAL_SEAM_BLEND_DEG}"
        seam_z_offset:="${VIRTUAL_SEAM_Z_OFFSET}"
        back_translation_z_offset:="${VIRTUAL_BACK_TRANSLATION_Z_OFFSET}"
        exposure_balance:="${VIRTUAL_EXPOSURE_BALANCE}"
        exposure_balance_alpha:="${VIRTUAL_EXPOSURE_BALANCE_ALPHA}"
        exposure_balance_max_gain:="${VIRTUAL_EXPOSURE_BALANCE_MAX_GAIN}"
        exposure_balance_lock_after_frames:="${VIRTUAL_EXPOSURE_BALANCE_LOCK_AFTER_FRAMES}"
        tuner:="${VIRTUAL_TUNER}"
        tuner_host:="${VIRTUAL_TUNER_HOST}"
        tuner_port:="${VIRTUAL_TUNER_PORT}"
    )
    ros2 launch insta360_virtual_cameras virtual_cameras.launch.xml "${VIRTUAL_LAUNCH_ARGS[@]}" > /tmp/virtual_cameras_boot.log 2>&1 &
    VIRTUAL_CAMERAS_PID=$!
    if [ "${VIRTUAL_TUNER}" = "true" ]; then
        echo "虚拟相机调参 UI: http://${VIRTUAL_TUNER_HOST}:${VIRTUAL_TUNER_PORT}"
    fi
    if ! wait_for_virtual_camera_ready; then
        echo "未等到虚拟镜头首帧，先不启动 AprilTag。"
        tail -n 80 /tmp/virtual_cameras_boot.log 2>/dev/null || true
        tail -n 40 /tmp/insta360_virtual_ready.log 2>/dev/null || true
        exit 1
    fi
    echo "虚拟镜头首帧已收到。"
fi

if [ "${YOLO_AZIMUTH}" = "true" ]; then
    echo "启动 TensorRT YOLO 方位角识别..."
    YOLO_LAUNCH_ARGS=()
    if [ -n "${YOLO_CONFIG}" ]; then
        echo "加载 YOLO 参数文件: ${YOLO_CONFIG}"
        YOLO_LAUNCH_ARGS+=(config:="${YOLO_CONFIG}")
    fi
    ros2 launch insta360_yolo_azimuth yolo_azimuth.launch.xml "${YOLO_LAUNCH_ARGS[@]}" > /tmp/yolo_azimuth_boot.log 2>&1 &
    YOLO_AZIMUTH_PID=$!
fi

if [ "${APRILTAG_POSE}" = "true" ]; then
    if [ -n "${APRILTAG_CAMERA_NAMES}" ]; then
        echo "启动虚拟镜头 AprilTag 位姿融合: ${APRILTAG_CAMERA_NAMES}"
    else
        echo "启动六虚拟镜头 AprilTag 位姿融合..."
    fi
    APRILTAG_LAUNCH_ARGS=(
        output_namespace:="/virtual_camera"
        rig_frame:="${APRILTAG_RIG_FRAME}"
        dedup_window_ms:="${APRILTAG_DEDUP_WINDOW_MS}"
        publish_tf:="${APRILTAG_PUBLISH_TF}"
        image_width:="${VIRTUAL_OUTPUT_WIDTH}"
        image_height:="${VIRTUAL_OUTPUT_HEIGHT}"
        preview:="${APRILTAG_PREVIEW}"
        preview_topic:="${APRILTAG_PREVIEW_TOPIC}"
        preview_rate:="${APRILTAG_PREVIEW_RATE}"
        preview_tile_width:="${APRILTAG_PREVIEW_TILE_WIDTH}"
        preview_tile_height:="${APRILTAG_PREVIEW_TILE_HEIGHT}"
        preview_show_window:="${APRILTAG_PREVIEW_SHOW_WINDOW}"
    )
    if [ -n "${APRILTAG_TAGS_CONFIG}" ]; then
        APRILTAG_LAUNCH_ARGS+=(tags_config:="${APRILTAG_TAGS_CONFIG}")
    fi
    if [ -n "${APRILTAG_FRAMES_CONFIG}" ]; then
        APRILTAG_LAUNCH_ARGS+=(frames_config:="${APRILTAG_FRAMES_CONFIG}")
    fi
    if [ -n "${APRILTAG_CAMERA_NAMES}" ]; then
        APRILTAG_LAUNCH_ARGS+=(camera_names:="${APRILTAG_CAMERA_NAMES}")
    fi
    if [ -n "${APRILTAG_TAG_FAMILY}" ]; then
        APRILTAG_LAUNCH_ARGS+=(tag_family:="${APRILTAG_TAG_FAMILY}")
    fi
    if [ -n "${APRILTAG_TAG_SIZE}" ]; then
        APRILTAG_LAUNCH_ARGS+=(tag_size:="${APRILTAG_TAG_SIZE}")
    fi
    ros2 launch insta360_apriltag_pose six_camera_apriltag.launch.xml "${APRILTAG_LAUNCH_ARGS[@]}" > /tmp/apriltag_pose_boot.log 2>&1 &
    APRILTAG_POSE_PID=$!
fi

if [ "${RECORD_BAG}" = "true" ]; then
    mkdir -p "${BAG_BASE_DIR}"
    echo "开始录制采集话题: ${BAG_PATH}"
    ros2 bag record -s mcap \
        /dual_fisheye/image/compressed \
        /imu/data_raw \
        /mavros/imu/data \
        /mavros/local_position/pose \
        /mavros/state \
        /mavros/global_position/rel_alt \
        -o "${BAG_PATH}" &
    BAG_PID=$!
    sleep 2
fi

if [ "${MAVROS_ENABLE}" = "true" ]; then
    echo "启动 MAVROS: serial://${FCU_PORT}:${BAUD}"
    ros2 run mavros mavros_node --ros-args \
        -p fcu_url:=serial://"${FCU_PORT}":"${BAUD}" \
        -p system_id:="${MAVROS_SYSTEM_ID}" \
        -p target_system_id:="${MAVROS_TARGET_SYSTEM_ID}" \
        -p component_id:="${MAVROS_COMPONENT_ID}" > /tmp/mavros_boot.log 2>&1 &
    MAVROS_PID=$!
fi

if [ "${MAVROS_ENABLE}" = "true" ]; then
    echo "等待连接稳定 (15s)..."
    sleep 15
    echo "申请 MAVROS IMU ${MAVROS_IMU_RATE}Hz 数据流..."
    ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 105, message_rate: ${MAVROS_IMU_RATE}}" > /dev/null 2>&1 || true
    ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval "{message_id: 31, message_rate: ${MAVROS_IMU_RATE}}" > /dev/null 2>&1 || true
fi

wait "${CAMERA_PID}"
cleanup
