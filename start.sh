#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
mode=${1:-drive}
sensors=${2:-}
export AMR_PICKUP=${3:-pads}
if [[ "$mode" == fleet ]]; then
  export AMR_PICKUP=fleet
  mode=drive
  sensors=
fi
if [[ "$mode" == twin ]]; then
  export AMR_CAR=${2:-sedan}
  case "$AMR_CAR" in
    compact|sedan|suv|*,*,*,*,*) ;;
    *) echo "Usage: bash start.sh twin [compact|sedan|suv]" >&2; exit 2 ;;
  esac
  export AMR_PICKUP=twin
  mode=drive
  sensors=
fi
case "$AMR_PICKUP" in
  fleet) sensors= ;;
  twin) [[ -n "$sensors" ]] && { echo "Use bash start.sh twin [compact|sedan|suv]"; exit 2; } ;;
  wheels) sensors=${sensors:-sensors} ;;
  pads) ;;
  *) echo "Pickup must be wheels or pads" >&2; exit 2 ;;
esac
usage='Usage: bash start.sh fleet | twin [compact|sedan|suv] | [drive|lite|full] [sensors|locate|mapping] [wheels|pads]'
case "$mode" in
  drive) file=parking-drive.sdf ;;
  lite) file=parking-lite.sdf ;;
  full) file=parking.sdf ;;
  *) echo "$usage" >&2; exit 2 ;;
esac
extra=
case "$sensors" in
  ''|sensors) ;;
  mapping) sensors=sensors; extra=mapping:=true ;;   # sensors plus map drawing
  locate) sensors=sensors; extra=locate:=true ;;     # sensors plus position on the map
  *) echo "$usage" >&2; exit 2 ;;
esac
source /opt/ros/jazzy/setup.bash
export GZ_SIM_RESOURCE_PATH="$PWD/worlds:$PWD/models/low_amr${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/tmp/gazebo-$UID}"
if [[ ! -d "$XDG_RUNTIME_DIR" ]]; then mkdir -m 700 "$XDG_RUNTIME_DIR"; fi
exec 9>/tmp/gazebo-lab.lock
flock -n 9 || { echo "Close the running parking world first."; exit 1; }
mkdir -p results
runtime=$(mktemp -d "$XDG_RUNTIME_DIR/amr.XXXXXXXX")
python3 scripts/prepare.py "$file" "$runtime" $sensors
/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' '/world/parking/control@ros_gz_interfaces/srv/ControlWorld' 9>&- &
bridge=$!
driver=scripts/keyboard.py
if [[ "$AMR_PICKUP" == fleet ]]; then driver=scripts/fleet_drive.py; fi
python3 "$driver" 9>&- &
controller=$!
vision=
if [[ -n "$sensors" ]]; then
  # Own process group: stopping only ros2 launch would leave RViz and the bridge running
  setsid ros2 launch "$PWD/vision/sensors.launch.py" $extra 9>&- &
  vision=$!
fi
cleanup() {
  kill -TERM "$controller" "$bridge" 2>/dev/null || true
  if [[ -n "$vision" ]]; then kill -TERM -- "-$vision" 2>/dev/null || true; fi
  wait "$controller" "$bridge" $vision 2>/dev/null || true
  rm -f "$runtime/drive.config" "$runtime/drive.sdf"
  rmdir "$runtime" || true
}
trap cleanup EXIT
gz sim -r "$runtime/drive.sdf" --gui-config "$runtime/drive.config"
