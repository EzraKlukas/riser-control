#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/g5_bus.sh"

all=false
master=0
position=0
serial=0
if (( $# == 0 )) || [[ $1 == --all ]]; then
  all=true
  master=${2:-0}
  max_args=2
else
  master=$1
  position=${2:-0}
  serial=${3:-0}
  max_args=3
fi
if (( $# > max_args )) ||
   [[ ! $master =~ ^[0-9]+$ || ! $position =~ ^[0-9]+$ || ! $serial =~ ^[0-9]+$ ]]; then
  echo "Usage: bash reset_g5_fault.sh [--all [master_index] | master_index [ring_position] [serial]]" >&2
  exit 2
fi
bus=("${ETHERCAT_CLI:-/opt/etherlab/bin/ethercat}" -m "$master")
master_state=$("${bus[@]}" master)
if ! grep -q 'Phase: Idle' <<<"$master_state" ||
   ! grep -q 'Active: no' <<<"$master_state"; then
  echo "Fault reset requires an idle, inactive master." >&2
  exit 1
fi

drives=$(g5_drives)
if ! $all; then
  drives=$(awk -v position="$position" '$1 == position' <<<"$drives")
fi
if [[ -z $drives ]]; then
  echo "No matching supported G5 drives on master $master." >&2
  exit 1
fi

declare -A serials=()
faulted=()
while read -r ring state discovered_serial; do
  slave=("${bus[@]}" -p "$ring")
  if [[ $state != PREOP ]] ||
     ! product=$(read_object uint32 0x1018 2) ||
     [[ $(read_object uint32 0x1018 1) != 0x00000083 ||
        ( $product != 0x00000004 && $product != 0x0000000a ) ||
        $(read_object uint32 0x1018 3) != 0x00020001 ]]; then
    echo "G5 $ring must match the supported identity and be in PREOP." >&2
    exit 1
  fi
  actual_serial=$(read_object uint32 0x1018 4)
  if (( actual_serial != discovered_serial ||
        (10#$serial && actual_serial != 10#$serial) )) ||
     [[ -v serials[$actual_serial] ]]; then
    echo "Mismatched or duplicate serial at G5 $ring." >&2
    exit 1
  fi
  if (( ! actual_serial )) || { ! $all && (( ! 10#$serial )); }; then
    listing=$("${bus[@]}" slaves)
    if [[ $ring != 0 || $(wc -l <<<"$listing") != 1 ]]; then
      echo "A verified serial is required for G5 $ring on this ring. Supply it for selected-drive reset." >&2
      exit 1
    fi
  fi
  serials[$actual_serial]=1
  status=$(read_object uint16 0x6041 0)
  if (( status & 0x0004 || ((status & 0x0008) && (status & 0x004f) != 0x0008) )); then
    echo "G5 $ring is operation enabled or still in its fault reaction." >&2
    exit 1
  fi
  if (( status & 0x0008 )); then
    faulted+=("$ring")
  else
    echo "G5 $ring: no CiA 402 fault latched."
  fi
done <<<"$drives"

write_controlword() { "${slave[@]}" download -t uint16 0x6040 0 "$1"; }
failed=0
for ring in "${faulted[@]}"; do
  slave=("${bus[@]}" -p "$ring")
  before=$(read_object uint16 0x603f 0)
  detail=$(read_object uint16 0x4001 0)
  status=$(read_object uint16 0x6041 0)
  if (( (status & 0x004f) != 0x0008 )); then
    echo "G5 $ring status changed after preflight. Stopping reset." >&2
    exit 1
  fi
  printf 'G5 %s before: error %s detail %s status %s\n' "$ring" "$before" "$detail" "$status"
  write_controlword 0
  trap 'write_controlword 0' EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
  # Pulse fault-reset bit 7 with voltage and operation-enable bits clear.
  write_controlword 0x0080
  sleep 0.05
  write_controlword 0
  trap - EXIT INT TERM
  after=$(read_object uint16 0x603f 0)
  status=$(read_object uint16 0x6041 0)
  printf 'G5 %s after: error %s status %s\n' "$ring" "$after" "$status"
  if (( after || (status & 0x000c) )); then
    echo "G5 $ring did not return to a disabled, fault-free state." >&2
    failed=1
  fi
done
exit "$failed"
