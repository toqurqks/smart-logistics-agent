#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ -f /opt/ros/humble/setup.bash ]]; then
  set +u
  source /opt/ros/humble/setup.bash
  set -u
fi

if [[ -f "${REPO_ROOT}/install/setup.bash" ]]; then
  set +u
  source "${REPO_ROOT}/install/setup.bash"
  set -u
elif [[ -f "${REPO_ROOT}/../../install/setup.bash" ]]; then
  # ~/ros2_ws/src/smart-logistics-agent 구조에서 빌드된 경우 워크스페이스 루트 install 자동 소싱
  set +u
  source "${REPO_ROOT}/../../install/setup.bash"
  set -u
fi

export ADAPTER_MODE="${ADAPTER_MODE:-ros2}"
export SERVER_HOST="${SERVER_HOST:-0.0.0.0}"
export SERVER_PORT="${SERVER_PORT:-8000}"

cd "${REPO_ROOT}/logistics_orchestrator"
echo "[ROS2 Orchestrator] ADAPTER_MODE=${ADAPTER_MODE} | http://${SERVER_HOST}:${SERVER_PORT}/"
exec python3 -m uvicorn main:app --host "${SERVER_HOST}" --port "${SERVER_PORT}"
