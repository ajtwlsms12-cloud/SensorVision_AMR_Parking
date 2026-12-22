#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
mode=${1:-drive}
case "$mode" in
  drive) file=parking-drive.sdf ;;
  lite) file=parking-lite.sdf ;;
  full) file=parking.sdf ;;
  *) echo "Usage: bash start.sh [drive|lite|full]" >&2; exit 2 ;;
esac
source /opt/ros/jazzy/setup.bash
export GZ_SIM_RESOURCE_PATH="$PWD/worlds:$PWD/models/low_amr${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/tmp/gazebo-$UID}"
if [[ ! -d "$XDG_RUNTIME_DIR" ]]; then mkdir -m 700 "$XDG_RUNTIME_DIR"; fi
exec 9>/tmp/gazebo-lab.lock
flock -n 9 || { echo "Close the running parking world first."; exit 1; }
mkdir -p results
runtime=$(mktemp -d "$XDG_RUNTIME_DIR/amr.XXXXXXXX")
python3 scripts/prepare.py "$file" "$runtime"
/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' '/world/parking/control@ros_gz_interfaces/srv/ControlWorld' 9>&- &
bridge=$!
python3 scripts/keyboard.py 9>&- &
controller=$!
cleanup() {
  kill -TERM "$controller" "$bridge" 2>/dev/null || true
  wait "$controller" "$bridge" 2>/dev/null || true
  rm -f "$runtime/drive.config" "$runtime/drive.sdf"
  rmdir "$runtime" || true
}
trap cleanup EXIT
gz sim -r "$runtime/drive.sdf" --gui-config "$runtime/drive.config"
