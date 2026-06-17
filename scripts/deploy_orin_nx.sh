#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
INSTALL_DEPS=false
BUILD_ONLY=false
INSTALL_LAUNCH_SCRIPT=true
LAUNCH_TARGET="${HOME}/Desktop/launch.sh"

usage() {
    cat <<EOF
Usage:
  scripts/deploy_orin_nx.sh [options]

Options:
  --install-deps           Install apt dependencies with sudo apt.
  --build-only             Only build the ROS 2 workspace.
  --no-desktop-script      Do not install ~/Desktop/launch.sh.
  --launch-target PATH     Install run script to PATH. Default: ~/Desktop/launch.sh
  -h, --help               Show this help.

Fresh Orin NX:
  cd ~/Desktop/Insta360Playground
  ./scripts/deploy_orin_nx.sh --install-deps
  ~/Desktop/launch.sh
EOF
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --install-deps)
            INSTALL_DEPS=true
            ;;
        --build-only)
            BUILD_ONLY=true
            INSTALL_LAUNCH_SCRIPT=false
            ;;
        --no-desktop-script)
            INSTALL_LAUNCH_SCRIPT=false
            ;;
        --launch-target)
            shift
            LAUNCH_TARGET="${1:?missing launch target path}"
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "Unknown option: $1"
            usage
            exit 2
            ;;
    esac
    shift
done

log() {
    echo "[deploy] $*"
}

need_cmd() {
    if ! command -v "$1" >/dev/null 2>&1; then
        echo "Missing command: $1"
        return 1
    fi
}

if [ -f /etc/os-release ]; then
    # shellcheck disable=SC1091
    source /etc/os-release
    log "OS: ${PRETTY_NAME:-unknown}"
    if [ "${VERSION_CODENAME:-}" != "jammy" ]; then
        log "警告: 当前系统不是 Ubuntu 22.04/jammy；ROS Humble 官方目标是 jammy。"
    fi
fi

if [ "$(uname -m)" != "aarch64" ]; then
    log "警告: 当前架构是 $(uname -m)，Jetson Orin NX 应为 aarch64。"
fi

if [ ! -f /opt/ros/humble/setup.bash ]; then
    echo "找不到 /opt/ros/humble/setup.bash，请先安装 ROS 2 Humble。"
    exit 1
fi

if [ "${INSTALL_DEPS}" = true ]; then
    log "Installing minimal dependencies..."
    sudo apt update
    sudo apt install -y \
        build-essential \
        cmake \
        git \
        python3-colcon-common-extensions \
        python3-rosdep \
        ffmpeg \
        libavcodec-dev \
        libavutil-dev \
        libswscale-dev \
        libopencv-dev \
        ros-humble-cv-bridge \
        ros-humble-mavros \
        ros-humble-mavros-extras \
        ros-humble-rosbag2-storage-mcap \
        ros-humble-apriltag-ros \
        ros-humble-apriltag-msgs

    if command -v rosdep >/dev/null 2>&1; then
        if [ ! -d /etc/ros/rosdep/sources.list.d ]; then
            sudo rosdep init || true
        fi
        rosdep update || true
    fi
fi

need_cmd colcon
need_cmd ffmpeg

if [ ! -f "${WORKSPACE_DIR}/src/insta360_ros_driver/lib/libCameraSDK.so" ]; then
    echo "缺少 Insta360 Camera SDK 动态库:"
    echo "  ${WORKSPACE_DIR}/src/insta360_ros_driver/lib/libCameraSDK.so"
    exit 1
fi

if [ ! -d "${WORKSPACE_DIR}/src/insta360_ros_driver/include/camera" ] || [ ! -d "${WORKSPACE_DIR}/src/insta360_ros_driver/include/stream" ]; then
    echo "缺少 Camera SDK headers: src/insta360_ros_driver/include/camera 或 src/insta360_ros_driver/include/stream"
    exit 1
fi

log "Building workspace: ${WORKSPACE_DIR}"
cd "${WORKSPACE_DIR}"
set +u
source /opt/ros/humble/setup.bash
set -u
colcon build --packages-select insta360_ros_driver insta360_virtual_cameras insta360_calibration insta360_apriltag_pose insta360_yolo_azimuth

if [ "${BUILD_ONLY}" = true ]; then
    log "Build-only mode completed."
    exit 0
fi

if [ "${INSTALL_LAUNCH_SCRIPT}" = true ]; then
    log "Installing run script to ${LAUNCH_TARGET}"
    mkdir -p "$(dirname "${LAUNCH_TARGET}")"
    cp "${WORKSPACE_DIR}/scripts/run_4k_stream.sh" "${LAUNCH_TARGET}"
    chmod +x "${LAUNCH_TARGET}"
fi

log "Checking ROS package..."
set +u
source "${WORKSPACE_DIR}/install/setup.bash"
set -u
ros2 pkg prefix insta360_ros_driver >/dev/null
ros2 pkg prefix insta360_virtual_cameras >/dev/null
ros2 pkg prefix insta360_calibration >/dev/null
ros2 pkg prefix insta360_apriltag_pose >/dev/null
ros2 pkg prefix insta360_yolo_azimuth >/dev/null

log "Deployment completed."
echo
echo "Run:"
echo "  ${LAUNCH_TARGET}"
