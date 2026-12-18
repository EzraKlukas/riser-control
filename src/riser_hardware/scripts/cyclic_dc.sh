#!/usr/bin/env bash
set -euo pipefail

repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd -P)
source_dir="$repo/build/igh-1.6.13-dc"
library_dir="$source_dir/lib/.libs"
patch="$repo/src/riser_hardware/patches/igh-1.6.13-cyclic-dc-profile.patch"
port="$repo/src/riser_hardware/scripts/riserms/riserms-ethercat-port"
service=riserms-ethercat.service
revision=61cc654f5b721ddd54df0f58bdd34106d91c5359

usage() {
  cat <<'USAGE'
Usage: bash src/riser_hardware/scripts/cyclic_dc.sh [enable|restore|launch|help]
  enable   Build, sign and load the patched IgH modules on idle riserms (default).
  restore  Release the patched fieldbus and restart the stock service.
  launch   Start RISER with the matching patched library and capture enabled.
           Additional arguments are forwarded to ros2 launch.
USAGE
}

fail() {
  printf 'cyclic DC: %s\n' "$*" >&2
  exit 1
}

check_host() {
  [[ $(hostname -s) == riserms ]] || fail "run this command on riserms"
  "$port" check-kernel
}

build_patch() (
  kernel=$(uname -r)
  headers="/lib/modules/$kernel/build"
  [[ $(cat "$headers/include/config/kernel.release") == "$kernel" ]] ||
    fail "install build headers for $kernel"
  mkdir -p "$repo/build"
  if [[ ! -d $source_dir/.git ]]; then
    git clone --branch 1.6.13 --depth 1 https://gitlab.com/etherlab.org/ethercat.git "$source_dir"
  fi
  cd "$source_dir"
  [[ $(git rev-parse HEAD) == "$revision" ]] || fail "unexpected IgH revision in $source_dir"
  if ! git apply --reverse --check "$patch" >/dev/null 2>&1; then
    git apply --check "$patch"
    git apply "$patch"
  fi
  ./bootstrap
  ./configure --prefix=/opt/etherlab --with-systemdsystemunitdir=no \
    --with-linux-dir="$headers" --disable-generic --enable-igc --with-igc-kernel=6.8
  make -j4 2>&1 | tee userspace-build.log
  make -j4 modules 2>&1 | tee modules-build.log
  [[ -r $library_dir/libethercat.so.1 ]] || fail "staged libethercat.so.1 is missing"
  nm -D "$library_dir/libethercat.so.1" | grep -w ecrt_master_riser_dc_profile

  for module in master/ec_master.ko devices/igc/ec_igc.ko; do
    # Repeated builds may leave an already signed module in place.
    if [[ -z $(modinfo -F signer "$module") ]]; then
      sudo "$headers/scripts/sign-file" sha256 \
        /var/lib/shim-signed/mok/MOK.priv /var/lib/shim-signed/mok/MOK.der "$module"
    fi
  done
)

case ${1:-enable} in
  enable)
    [[ $# -le 1 ]] || fail "enable takes no arguments"
    check_host
    systemctl is-active --quiet "$service" || fail "start the stock service first, or restore after a patched session"
    build_patch
    sudo systemctl stop "$service"
    if ! sudo "$port" start-dc "$source_dir"; then
      sudo systemctl start "$service" || printf 'cyclic DC: stock service restart failed\n' >&2
      fail "patched fieldbus setup failed"
    fi
    printf 'Patched IgH loaded. Start a capture with:\n  bash %q launch\n' "${BASH_SOURCE[0]}"
    ;;
  restore)
    [[ $# == 1 ]] || fail "restore takes no arguments"
    check_host
    if ! systemctl is-active --quiet "$service"; then
      sudo "$port" stop
      sudo systemctl start "$service"
    fi
    ;;
  launch)
    shift
    [[ -r $library_dir/libethercat.so.1 ]] || fail "run enable first"
    for module in master/ec_master.ko devices/igc/ec_igc.ko; do
      loaded="/sys/module/${module##*/}"
      loaded="${loaded%.ko}/srcversion"
      [[ -r $loaded && $(cat "$loaded") == "$(modinfo -F srcversion "$source_dir/$module")" ]] ||
        fail "loaded module does not match the staged build: $module"
    done
    exec ros2 launch riser_bringup control.launch.py backend:=ethercat \
      commissioning_disabled:=1 enabled_axes:=bottom,hip,torso force_plates:=true \
      igh_library_dir:="$library_dir" profile_dir:="$repo/data" capture_on_start:=true "$@"
    ;;
  help|-h|--help)
    usage
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac
