#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/g5_bus.sh"

stop_controllers=false
if [[ ${1:-} == --stop-controllers || ${1:-} == --stop-profile ]]; then
  stop_controllers=true
  shift
fi
master=${1:-0}
if (( $# > 1 )) || [[ ! $master =~ ^[0-9]+$ ]]; then
  echo "Usage: bash shutdown_g5_drives.sh [--stop-controllers] [master_index]" >&2
  exit 2
fi
bus=("${ETHERCAT_CLI:-/opt/etherlab/bin/ethercat}" -m "$master")
drives=$(g5_drives)
if [[ -z $drives ]]; then
  echo "No supported G5 drives found on master $master." >&2
  exit 1
fi

ros_control() { timeout 10s ros2 control "$@"; }
if $stop_controllers; then
  controllers=$(ros_control list_controllers --claimed-interfaces)
  controllers=$(sed -E $'s/\x1b\\[[0-9;]*m//g' <<<"$controllers")
  mapfile -t owners < <(awk '
    /^[^[:space:]]/ { name = $1; active = ($NF == "active") }
    /^[[:space:]]+([^[:space:]\/]+_motor|foot_plate_pitch|backboard_pitch|ml_angle|ed4072_[0-9]+|el2124_[0-9]+)\// && active {
      if (!seen[name]++) print name
    }
  ' <<<"$controllers")
  if (( ${#owners[@]} )); then
    ros_control switch_controllers --strict --deactivate "${owners[@]}"
  fi
fi
interfaces=$(ros_control list_hardware_interfaces)
if ! grep -Eq '_motor/velocity.*\[unclaimed\]' <<<"$interfaces" ||
   awk '/\[claimed\]/ && !/ankle_wrench_capture\// { claimed = 1 } END { exit !claimed }' <<<"$interfaces"; then
  echo "Release all drive and terminal output command interfaces before requesting PREOP." >&2
  exit 1
fi

# Inhibit drive commands in the cyclic loop and wait for fresh
# operation-disabled feedback before asking any drive to leave OP.
prepared=false
for ((attempt=0; attempt<8; ++attempt)); do
  if response=$(timeout 5s ros2 service call /riser/prepare_shutdown std_srvs/srv/Trigger '{}') &&
     grep -q 'success=True' <<<"$response"; then
    prepared=true
    break
  fi
done
if ! $prepared; then
  echo "Drive disable could not be confirmed. The inhibited PDO loop was left running." >&2
  exit 1
fi

expected=$(awk '{print $1, "PREOP", $3}' <<<"$drives")
while read -r position _; do
  "${bus[@]}" -p "$position" states PREOP
done <<<"$drives"
consecutive=0
for ((attempt=0; attempt<100; ++attempt)); do
  if [[ $(g5_drives) == "$expected" ]]; then
    consecutive=$((consecutive + 1))
    if (( consecutive >= 4 )); then break; fi
  else
    consecutive=0
  fi
  sleep 0.02
done
if (( consecutive < 4 )); then
  echo "The G5 drives did not settle in PREOP. The inhibited PDO loop was left running." >&2
  "${bus[@]}" slaves >&2
  exit 1
fi

ros_control set_hardware_component_state RiserSystem inactive
ros_control set_hardware_component_state RiserSystem unconfigured
master_state=$("${bus[@]}" master)
grep -q 'Active: no' <<<"$master_state"
if [[ $(g5_drives) != "$expected" ]]; then
  echo "The G5 topology or PREOP state changed during master release." >&2
  exit 1
fi
"${bus[@]}" slaves
failed=0
while read -r position _ serial; do
  slave=("${bus[@]}" -p "$position")
  if error=$(read_object uint16 0x603f 0) &&
     detail=$(read_object uint16 0x4001 0) &&
     status=$(read_object uint16 0x6041 0); then
    printf 'G5 %s (%s): error %s detail %s status %s\n' "$position" "$serial" "$error" "$detail" "$status"
    if (( error || detail || (status & 0x000c) )); then failed=1; fi
  else
    echo "Could not read final status for G5 $position." >&2
    failed=1
  fi
done <<<"$drives"
exit "$failed"
