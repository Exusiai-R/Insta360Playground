#!/usr/bin/env bash

# 两个公开入口共用的内部执行器。请使用 record_stream.sh 或 realtime_stream.sh。
set -euo pipefail

MODE="${1:?缺少模式：record 或 realtime}"
RUN_CONFIG="${2:?缺少 YAML 配置路径}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

case "${MODE}" in
    record|realtime) ;;
    *) echo "未知运行模式: ${MODE}"; exit 2 ;;
esac

if [ ! -f "${RUN_CONFIG}" ]; then
    echo "运行配置不存在: ${RUN_CONFIG}"
    exit 1
fi

# G 组固定默认值，不再放进用户 YAML。
VIDEO_READY_TIMEOUT_SEC=20
VIDEO_START_RETRIES=2
VIDEO_RETRY_DELAY_SEC=3
VIRTUAL_READY_TIMEOUT_SEC=20
MAVROS_SETTLE_SEC=15

VIRTUAL_CONFIG="${WORKSPACE_DIR}/src/insta360_virtual_cameras/config/virtual_cameras.yaml"
YOLO_CONFIG="${WORKSPACE_DIR}/src/insta360_yolo_azimuth/config/yolo_azimuth.yaml"
APRILTAG_CONFIG="${WORKSPACE_DIR}/src/insta360_apriltag_pose/config/apriltag_pose.yaml"

for path in "${RUN_CONFIG}"; do
    python3 - "${path}" <<'PY'
import sys
import yaml
with open(sys.argv[1], "r", encoding="utf-8") as stream:
    data = yaml.safe_load(stream)
if not isinstance(data, dict):
    raise SystemExit(f"YAML 顶层必须是映射: {sys.argv[1]}")
PY
done

if [ "${MODE}" = "record" ]; then
    eval "$(python3 - "${RUN_CONFIG}" <<'PY'
import os
import shlex
import sys
import yaml

with open(sys.argv[1], "r", encoding="utf-8") as stream:
    data = yaml.safe_load(stream) or {}
recording = data.get("recording", {})
mavros = data.get("mavros", {}).get("ros__parameters", {})
required = {
    "BAG_BASE_DIR": recording.get("bag_base_dir"),
    "SESSION_NAME_PREFIX": recording.get("name_prefix"),
    "MAVROS_IMU_RATE": recording.get("mavros_imu_rate"),
    "FCU_URL": mavros.get("fcu_url"),
}
for name, value in required.items():
    if value is None:
        raise SystemExit(f"录制 YAML 缺少必填字段: {name}")
    if isinstance(value, str):
        value = os.path.expanduser(os.path.expandvars(value))
    print(f"export {name}={shlex.quote(str(value))}")
PY
)"
    mapfile -t RECORD_TOPICS < <(python3 - "${RUN_CONFIG}" <<'PY'
import sys
import yaml
with open(sys.argv[1], "r", encoding="utf-8") as stream:
    data = yaml.safe_load(stream) or {}
for topic in data.get("recording", {}).get("topics", []):
    print(str(topic))
PY
)
    if [ "${#RECORD_TOPICS[@]}" -eq 0 ]; then
        echo "录制 YAML 的 recording.topics 不能为空。"
        exit 1
    fi
else
    for path in "${VIRTUAL_CONFIG}" "${YOLO_CONFIG}" "${APRILTAG_CONFIG}"; do
        if [ ! -f "${path}" ]; then
            echo "实时视觉组件配置不存在: ${path}"
            exit 1
        fi
    done
fi

set +u
source /opt/ros/humble/setup.bash
if [ ! -f "${WORKSPACE_DIR}/install/setup.bash" ]; then
    echo "找不到 ${WORKSPACE_DIR}/install/setup.bash，请先运行部署脚本。"
    exit 1
fi
source "${WORKSPACE_DIR}/install/setup.bash"
set -u
export ROS2CLI_DISABLE_DAEMON=1

CAMERA_PID=""
BAG_PID=""
MAVROS_PID=""
VIRTUAL_PID=""
YOLO_PID=""
APRILTAG_PID=""
BAG_PATH=""

cleanup() {
    local code="${1:-0}"
    trap - SIGINT SIGTERM
    echo -e "\n正在安全关闭..."
    for pid in "${BAG_PID}" "${APRILTAG_PID}" "${YOLO_PID}" "${VIRTUAL_PID}" "${MAVROS_PID}" "${CAMERA_PID}"; do
        if [ -n "${pid}" ]; then
            kill -INT "${pid}" 2>/dev/null || true
            wait "${pid}" 2>/dev/null || true
        fi
    done
    if [ -n "${BAG_PATH}" ]; then
        echo "bag 保存至: ${BAG_PATH}"
    fi
    exit "${code}"
}
trap 'cleanup 130' SIGINT SIGTERM

cleanup_stale_driver() {
    local pids
    pids="$(pgrep -f "/insta360_ros_driver/insta360_ros_driver" 2>/dev/null || true)"
    if [ -n "${pids}" ]; then
        echo "关闭残留 CameraSDK 驱动进程: ${pids}"
        kill -INT ${pids} 2>/dev/null || true
        sleep 2
        kill -TERM ${pids} 2>/dev/null || true
    fi
}

wait_for_topic_once() {
    local topic="$1"
    local timeout_sec="$2"
    local msg_type="$3"
    python3 - "${topic}" "${timeout_sec}" "${msg_type}" <<'PY'
import importlib
import sys
import time
import uuid
import rclpy
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

topic, timeout_text, type_text = sys.argv[1:4]
module_name, class_name = type_text.split(":", 1)
msg_type = getattr(importlib.import_module(module_name), class_name)
rclpy.init(args=None)
node = rclpy.create_node(f"insta360_wait_{uuid.uuid4().hex[:8]}")
received = False
qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                 reliability=ReliabilityPolicy.BEST_EFFORT)
def callback(_message):
    global received
    received = True
subscription = node.create_subscription(msg_type, topic, callback, qos)
deadline = time.monotonic() + float(timeout_text)
while rclpy.ok() and time.monotonic() < deadline and not received:
    rclpy.spin_once(node, timeout_sec=0.2)
node.destroy_subscription(subscription)
node.destroy_node()
rclpy.shutdown()
raise SystemExit(0 if received else 1)
PY
}

start_camera() {
    ros2 launch insta360_ros_driver bringup.launch.py config:="${RUN_CONFIG}" &
    CAMERA_PID=$!
}

start_camera_with_retry() {
    local attempt=1
    local max_attempts=$((VIDEO_START_RETRIES + 1))
    while [ "${attempt}" -le "${max_attempts}" ]; do
        echo "启动相机 (${attempt}/${max_attempts})，配置: ${RUN_CONFIG}"
        start_camera
        if wait_for_topic_once /dual_fisheye/image/compressed "${VIDEO_READY_TIMEOUT_SEC}" sensor_msgs.msg:CompressedImage; then
            echo "CameraSDK 视频首包已收到。"
            return 0
        fi
        kill -INT "${CAMERA_PID}" 2>/dev/null || true
        wait "${CAMERA_PID}" 2>/dev/null || true
        CAMERA_PID=""
        sleep "${VIDEO_RETRY_DELAY_SEC}"
        attempt=$((attempt + 1))
    done
    return 1
}

cleanup_stale_driver
if ! start_camera_with_retry; then
    echo "多次重试后仍未收到相机视频。"
    cleanup 1
fi

publisher_count="$(ros2 topic info /dual_fisheye/image/compressed 2>/dev/null | awk -F': ' '/Publisher count/ {print $2; exit}')"
if [ -n "${publisher_count}" ] && [ "${publisher_count}" != "1" ]; then
    echo "压缩流 publisher 数量异常: ${publisher_count}"
    cleanup 1
fi

if [ "${MODE}" = "record" ]; then
    echo "启动 MAVROS: ${FCU_URL}"
    ros2 launch insta360_ros_driver mavros.launch.py config:="${RUN_CONFIG}" > /tmp/insta360_mavros.log 2>&1 &
    MAVROS_PID=$!
    sleep "${MAVROS_SETTLE_SEC}"
    ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval \
        "{message_id: 105, message_rate: ${MAVROS_IMU_RATE}}" >/dev/null 2>&1 || true
    ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval \
        "{message_id: 31, message_rate: ${MAVROS_IMU_RATE}}" >/dev/null 2>&1 || true

    BAG_PATH="${BAG_BASE_DIR}/${SESSION_NAME_PREFIX}_$(date +%Y%m%d_%H%M%S)"
    mkdir -p "${BAG_BASE_DIR}"
    echo "开始录制: ${BAG_PATH}"
    ros2 bag record -s mcap "${RECORD_TOPICS[@]}" -o "${BAG_PATH}" &
    BAG_PID=$!
else
    echo "启动虚拟相机、YOLO 和 AprilTag。"
    ros2 launch insta360_virtual_cameras virtual_cameras.launch.py config:="${VIRTUAL_CONFIG}" > /tmp/insta360_virtual.log 2>&1 &
    VIRTUAL_PID=$!
    if ! wait_for_topic_once /virtual_camera/front/image "${VIRTUAL_READY_TIMEOUT_SEC}" sensor_msgs.msg:Image; then
        echo "未等到虚拟相机首帧。"
        tail -n 80 /tmp/insta360_virtual.log 2>/dev/null || true
        cleanup 1
    fi
    ros2 launch insta360_yolo_azimuth yolo_azimuth.launch.xml config:="${YOLO_CONFIG}" > /tmp/insta360_yolo.log 2>&1 &
    YOLO_PID=$!
    ros2 launch insta360_apriltag_pose six_camera_apriltag.launch.py config:="${APRILTAG_CONFIG}" > /tmp/insta360_apriltag.log 2>&1 &
    APRILTAG_PID=$!
fi

camera_exit_code=0
wait "${CAMERA_PID}" || camera_exit_code=$?
cleanup "${camera_exit_code}"
