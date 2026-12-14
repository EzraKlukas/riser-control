#!/usr/bin/env bash
# Shared helpers for the Omron G5 models supported by RiserSystem.
g5_drives() {
  local listing
  listing=$("${bus[@]}" slaves -v) || return
  awk '
    function emit() {
      if (vendor == "0x00000083" &&
          (product == "0x00000004" || product == "0x0000000a")) {
        if (revision == "0x00020001" && serial ~ /^0x[0-9a-f]+$/ && state != "")
          print position, state, serial
        else {
          print "Unsupported or incomplete G5 identity at position " position > "/dev/stderr"
          invalid = 1
        }
      }
    }
    /^=== Master [0-9]+, Slave [0-9]+ ===$/ {
      emit()
      position = $5
      state = vendor = product = revision = serial = ""
    }
    /^State:/ { state = $2 }
    /Vendor Id:/ { vendor = tolower($NF) }
    /Product code:/ { product = tolower($NF) }
    /Revision number:/ { revision = tolower($NF) }
    /Serial number:/ { serial = tolower($NF) }
    END { emit(); if (invalid) exit 1 }
  ' <<<"$listing"
}

read_object() {
  local result
  result=$("${slave[@]}" upload -t "$1" "$2" "$3") || return
  local value=${result%%[[:space:]]*}
  [[ $value =~ ^0x[0-9a-fA-F]+$ ]] || {
    echo "Invalid response reading $2:$3" >&2
    return 1
  }
  printf '%s\n' "$value"
}
