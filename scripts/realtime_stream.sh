#!/usr/bin/env bash

set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -d "${SCRIPT_DIR}/../src" ]; then
    WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
else
    WORKSPACE_DIR="${HOME}/Desktop/Insta360Playground"
fi
CONFIG="${1:-${WORKSPACE_DIR}/config/realtime.yaml}"
exec "${WORKSPACE_DIR}/scripts/run_4k_stream.sh" realtime "${CONFIG}"
