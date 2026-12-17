#!/usr/bin/env bash
# Compatibility entry point for older launchers.
exec "$(dirname -- "${BASH_SOURCE[0]}")/launch_openpilot.sh" "$@"
