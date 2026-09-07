#!/usr/bin/env bash
# Shared isolated runtime environment; source this in each terminal.
V5_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
V5_RUNTIME_ROOT="${DAY3_V5_RUNTIME_ROOT:-/tmp/day3-v5-runtime-${USER}}"
source /opt/ros/humble/setup.bash
source "$V5_ROOT/../install/setup.bash"
if [[ "${CONDA_SHLVL:-0}" != "0" || -n "${CONDA_PREFIX:-}" ]]; then
  echo "Anaconda environment is active; refusing to contaminate it" >&2
  return 2
fi
V5_CLEAN_PATH=""
IFS=: read -ra V5_PATH_PARTS <<<"$PATH"
for V5_PATH_PART in "${V5_PATH_PARTS[@]}"; do
  [[ "$V5_PATH_PART" == *anaconda* || "$V5_PATH_PART" == *conda* ]] && continue
  V5_CLEAN_PATH="${V5_CLEAN_PATH:+$V5_CLEAN_PATH:}$V5_PATH_PART"
done
export PATH="$V5_CLEAN_PATH"
unset V5_PATH_PART V5_PATH_PARTS V5_CLEAN_PATH
export CAMERA_TYPE=GEMINI
export PYTHONDONTWRITEBYTECODE=1
export ROS_DOMAIN_ID="${DAY3_V5_ROS_DOMAIN_ID:-85}"
export IGN_PARTITION="${DAY3_V5_IGN_PARTITION:-day3_v5_${USER}}"
export ROS_LOG_DIR="$V5_RUNTIME_ROOT/logs/ros"
export IGN_LOG_PATH="$V5_RUNTIME_ROOT/ignition/log"
export IGN_FUEL_CACHE_PATH="$V5_RUNTIME_ROOT/ignition/fuel"
export XDG_CACHE_HOME="$V5_RUNTIME_ROOT/xdg/cache"
export XDG_CONFIG_HOME="$V5_RUNTIME_ROOT/xdg/config"
export XDG_DATA_HOME="$V5_RUNTIME_ROOT/xdg/data"
export QML_DISK_CACHE_PATH="$V5_RUNTIME_ROOT/qml-cache"
export TMPDIR="$V5_RUNTIME_ROOT/tmp"
mkdir -p "$ROS_LOG_DIR" "$IGN_LOG_PATH" "$IGN_FUEL_CACHE_PATH" "$XDG_CACHE_HOME" \
  "$XDG_CONFIG_HOME" "$XDG_DATA_HOME" "$QML_DISK_CACHE_PATH" "$TMPDIR" \
  "$V5_ROOT/results" "$V5_ROOT/results/representative"
