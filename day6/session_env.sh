#!/usr/bin/env bash
# Source this file before every Day6 command.

DAY6_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DAY6_RUNTIME_ROOT="$DAY6_ROOT/runtime"
DAY6_PREVIOUS_NAME="day""5"
DAY6_PREVIOUS_ROOT="$(dirname "$DAY6_ROOT")/$DAY6_PREVIOUS_NAME"

if [[ "${CONDA_SHLVL:-0}" != "0" || -n "${CONDA_PREFIX:-}" ]]; then
  echo "检测到Anaconda环境。请先执行：conda deactivate" >&2
  return 2 2>/dev/null || exit 2
fi

if [[ -n "${VIRTUAL_ENV:-}" ]]; then
  if declare -F deactivate >/dev/null 2>&1; then
    deactivate
  else
    unset VIRTUAL_ENV
  fi
fi

DAY6_CLEAN_PATH=""
IFS=: read -ra DAY6_PATH_PARTS <<<"$PATH"
for DAY6_PATH_PART in "${DAY6_PATH_PARTS[@]}"; do
  [[ "$DAY6_PATH_PART" == *anaconda* || "$DAY6_PATH_PART" == *conda* ]] && continue
  [[ "$DAY6_PATH_PART" == "$DAY6_PREVIOUS_ROOT"/* ]] && continue
  DAY6_CLEAN_PATH="${DAY6_CLEAN_PATH:+$DAY6_CLEAN_PATH:}$DAY6_PATH_PART"
done
export PATH="$DAY6_CLEAN_PATH"
unset DAY6_PATH_PART DAY6_PATH_PARTS DAY6_CLEAN_PATH
unset PYTHONHOME PYTHONNOUSERSITE

source /opt/ros/humble/setup.bash
source "$DAY6_ROOT/../install/setup.bash"

DAY6_CLEAN_PYTHONPATH=""
IFS=: read -ra DAY6_PYTHONPATH_PARTS <<<"${PYTHONPATH:-}"
for DAY6_PYTHONPATH_PART in "${DAY6_PYTHONPATH_PARTS[@]}"; do
  [[ "$DAY6_PYTHONPATH_PART" == "$DAY6_PREVIOUS_ROOT"* ]] && continue
  DAY6_CLEAN_PYTHONPATH="${DAY6_CLEAN_PYTHONPATH:+$DAY6_CLEAN_PYTHONPATH:}$DAY6_PYTHONPATH_PART"
done
export PYTHONPATH="$DAY6_ROOT/vendor:$DAY6_ROOT${DAY6_CLEAN_PYTHONPATH:+:$DAY6_CLEAN_PYTHONPATH}"
unset DAY6_PYTHONPATH_PART DAY6_PYTHONPATH_PARTS DAY6_CLEAN_PYTHONPATH
unset DAY6_PREVIOUS_NAME DAY6_PREVIOUS_ROOT

mkdir -p \
  "$DAY6_ROOT/results" \
  "$DAY6_RUNTIME_ROOT/ros-home" \
  "$DAY6_RUNTIME_ROOT/logs/ros" \
  "$DAY6_RUNTIME_ROOT/logs/check" \
  "$DAY6_RUNTIME_ROOT/ignition/log" \
  "$DAY6_RUNTIME_ROOT/ignition/fuel" \
  "$DAY6_RUNTIME_ROOT/pycache" \
  "$DAY6_RUNTIME_ROOT/xdg/cache" \
  "$DAY6_RUNTIME_ROOT/xdg/config" \
  "$DAY6_RUNTIME_ROOT/xdg/data" \
  "$DAY6_RUNTIME_ROOT/matplotlib" \
  "$DAY6_RUNTIME_ROOT/qml-cache" \
  "$DAY6_RUNTIME_ROOT/torch" \
  "$DAY6_RUNTIME_ROOT/cuda-cache" \
  "$DAY6_RUNTIME_ROOT/tmp"

export DAY6_ROOT DAY6_RUNTIME_ROOT
export DAY6_PYTHON=/usr/bin/python3
export CAMERA_TYPE=GEMINI
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export QT_X11_NO_MITSHM="${QT_X11_NO_MITSHM:-1}"
export ROS_DOMAIN_ID="${DAY6_ROS_DOMAIN_ID:-88}"
export IGN_PARTITION="${DAY6_IGN_PARTITION:-day6_${USER}}"
export ROS_HOME="$DAY6_RUNTIME_ROOT/ros-home"
export ROS_LOG_DIR="$DAY6_RUNTIME_ROOT/logs/ros"
export IGN_LOG_PATH="$DAY6_RUNTIME_ROOT/ignition/log"
export IGN_FUEL_CACHE_PATH="$DAY6_RUNTIME_ROOT/ignition/fuel"
export PYTHONPYCACHEPREFIX="$DAY6_RUNTIME_ROOT/pycache"
export XDG_CACHE_HOME="$DAY6_RUNTIME_ROOT/xdg/cache"
export XDG_CONFIG_HOME="$DAY6_RUNTIME_ROOT/xdg/config"
export XDG_DATA_HOME="$DAY6_RUNTIME_ROOT/xdg/data"
export MPLCONFIGDIR="$DAY6_RUNTIME_ROOT/matplotlib"
export QML_DISK_CACHE_PATH="$DAY6_RUNTIME_ROOT/qml-cache"
export TORCH_HOME="$DAY6_RUNTIME_ROOT/torch"
export CUDA_CACHE_PATH="$DAY6_RUNTIME_ROOT/cuda-cache"
export TMPDIR="$DAY6_RUNTIME_ROOT/tmp"

cd "$DAY6_ROOT"

echo "DAY6_ENV=READY"
echo "ROOT=$DAY6_ROOT"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "IGN_PARTITION=$IGN_PARTITION"
echo "PYTHON=$DAY6_PYTHON"
