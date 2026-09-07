#!/usr/bin/env bash
# 在每一个Day4终端中source本文件。

D4_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
D4_RUNTIME_ROOT="$D4_ROOT/runtime"

if [[ "${CONDA_SHLVL:-0}" != "0" || -n "${CONDA_PREFIX:-}" ]]; then
  echo "检测到Anaconda环境。请先执行：conda deactivate" >&2
  return 2
fi

D4_CLEAN_PATH=""
IFS=: read -ra D4_PATH_PARTS <<<"$PATH"

for D4_PATH_PART in "${D4_PATH_PARTS[@]}"; do
  [[ "$D4_PATH_PART" == *anaconda* || "$D4_PATH_PART" == *conda* ]] && continue
  D4_CLEAN_PATH="${D4_CLEAN_PATH:+$D4_CLEAN_PATH:}$D4_PATH_PART"
done

export PATH="$D4_CLEAN_PATH"

unset D4_PATH_PART
unset D4_PATH_PARTS
unset D4_CLEAN_PATH
unset PYTHONHOME

source /opt/ros/humble/setup.bash
source "$D4_ROOT/../install/setup.bash"
source "$D4_ROOT/venv/bin/activate"

export DAY4_ROOT="$D4_ROOT"
export CAMERA_TYPE=GEMINI
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$D4_ROOT:${PYTHONPATH:-}"

export ROS_DOMAIN_ID="${DAY4_ROS_DOMAIN_ID:-86}"
export IGN_PARTITION="${DAY4_IGN_PARTITION:-day4_${USER}}"

export ROS_HOME="$D4_RUNTIME_ROOT/ros-home"
export ROS_LOG_DIR="$D4_RUNTIME_ROOT/logs/ros"
export IGN_LOG_PATH="$D4_RUNTIME_ROOT/ignition/log"
export IGN_FUEL_CACHE_PATH="$D4_RUNTIME_ROOT/ignition/fuel"

export XDG_CACHE_HOME="$D4_RUNTIME_ROOT/xdg/cache"
export XDG_CONFIG_HOME="$D4_RUNTIME_ROOT/xdg/config"
export XDG_DATA_HOME="$D4_RUNTIME_ROOT/xdg/data"

export QML_DISK_CACHE_PATH="$D4_RUNTIME_ROOT/qml-cache"
export TMPDIR="$D4_RUNTIME_ROOT/tmp"

mkdir -p \
  "$ROS_HOME" \
  "$ROS_LOG_DIR" \
  "$IGN_LOG_PATH" \
  "$IGN_FUEL_CACHE_PATH" \
  "$XDG_CACHE_HOME" \
  "$XDG_CONFIG_HOME" \
  "$XDG_DATA_HOME" \
  "$QML_DISK_CACHE_PATH" \
  "$TMPDIR" \
  "$D4_ROOT/results"

cd "$D4_ROOT"

echo "DAY4_ENV=READY"
echo "ROOT=$D4_ROOT"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "IGN_PARTITION=$IGN_PARTITION"
echo "PYTHON=$(command -v python)"
