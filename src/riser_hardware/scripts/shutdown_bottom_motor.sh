#!/usr/bin/env bash
# Compatibility entry point for existing commissioning commands.
exec bash "$(dirname -- "$0")/shutdown_g5_drives.sh" "$@"
