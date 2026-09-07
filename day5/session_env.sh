#!/usr/bin/env bash
# Source this file in every Day5 terminal.

DAY5_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DAY5_RUNTIME_ROOT="$DAY5_ROOT/runtime"

if [[ "${CONDA_SHLVL:-0}" != "0" || -n "${CONDA_PREFIX:-}" ]]; then
  echo "检测到Anaconda环境。请先执行：conda deactivate" >&2
  return 2 2>/dev/null || exit 2
fi

DAY5_CLEAN_PATH=""
IFS=: read -ra DAY5_PATH_PARTS <<<"$PATH"
for DAY5_PATH_PART in "${DAY5_PATH_PARTS[@]}"; do
  [[ "$DAY5_PATH_PART" == *anaconda* || "$DAY5_PATH_PART" == *conda* ]] && continue
  DAY5_CLEAN_PATH="${DAY5_CLEAN_PATH:+$DAY5_CLEAN_PATH:}$DAY5_PATH_PART"
done
export PATH="$DAY5_CLEAN_PATH"
unset DAY5_PATH_PART DAY5_PATH_PARTS DAY5_CLEAN_PATH
unset PYTHONHOME

mkdir -p \
  "$DAY5_ROOT/results" \
  "$DAY5_ROOT/models" \
  "$DAY5_RUNTIME_ROOT/ros-home" \
  "$DAY5_RUNTIME_ROOT/logs/ros" \
  "$DAY5_RUNTIME_ROOT/ignition/log" \
  "$DAY5_RUNTIME_ROOT/ignition/fuel" \
  "$DAY5_RUNTIME_ROOT/pip-cache" \
  "$DAY5_RUNTIME_ROOT/xdg/cache" \
  "$DAY5_RUNTIME_ROOT/xdg/config" \
  "$DAY5_RUNTIME_ROOT/xdg/data" \
  "$DAY5_RUNTIME_ROOT/qml-cache" \
  "$DAY5_RUNTIME_ROOT/tmp"

if [[ ! -f "$DAY5_ROOT/venv_day5/bin/activate" ]]; then
  echo "Day5虚拟环境不存在：$DAY5_ROOT/venv_day5" >&2
  return 2 2>/dev/null || exit 2
fi

source /opt/ros/humble/setup.bash
source "$DAY5_ROOT/../install/setup.bash"
source "$DAY5_ROOT/venv_day5/bin/activate"

export DAY5_ROOT
export CAMERA_TYPE=GEMINI
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$DAY5_ROOT:${PYTHONPATH:-}"

export ROS_DOMAIN_ID="${DAY5_ROS_DOMAIN_ID:-87}"
export IGN_PARTITION="${DAY5_IGN_PARTITION:-day5_${USER}}"

export ROS_HOME="$DAY5_RUNTIME_ROOT/ros-home"
export ROS_LOG_DIR="$DAY5_RUNTIME_ROOT/logs/ros"
export IGN_LOG_PATH="$DAY5_RUNTIME_ROOT/ignition/log"
export IGN_FUEL_CACHE_PATH="$DAY5_RUNTIME_ROOT/ignition/fuel"
export PIP_CACHE_DIR="$DAY5_RUNTIME_ROOT/pip-cache"

export XDG_CACHE_HOME="$DAY5_RUNTIME_ROOT/xdg/cache"
export XDG_CONFIG_HOME="$DAY5_RUNTIME_ROOT/xdg/config"
export XDG_DATA_HOME="$DAY5_RUNTIME_ROOT/xdg/data"
export QML_DISK_CACHE_PATH="$DAY5_RUNTIME_ROOT/qml-cache"
export TMPDIR="$DAY5_RUNTIME_ROOT/tmp"

cd "$DAY5_ROOT"

echo "DAY5_ENV=READY"
echo "ROOT=$DAY5_ROOT"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "IGN_PARTITION=$IGN_PARTITION"
echo "PYTHON=$(command -v python)"
