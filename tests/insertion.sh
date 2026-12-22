#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
root=$PWD
cd worlds
export GZ_PARTITION="insertion_$$" GZ_SIM_RESOURCE_PATH="$PWD"
export AMR_LOCK="/tmp/low-amr-$GZ_PARTITION.lock"
gz sim -r -s parking-lite.sdf > /tmp/amr-insertion-$$.log 2>&1 &
pid=$!
trap 'kill -INT "$pid" || true; wait "$pid" || true; rm -f "$AMR_LOCK"' EXIT
for i in {1..30}; do
  if gz service -l | grep -qx /world/parking/create; then break; fi
  sleep 1
done
gz service -s /world/parking/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 --req 'sdf_filename:"'"$root"'/models/low_amr/model.sdf",pose:{position:{x:-29.7,y:-36.65,z:.002},orientation:{z:-0.70710678118,w:0.70710678118}}'
sleep 2
for action in status in out; do
    python3 "$root/scripts/control.py" "$action"
done
