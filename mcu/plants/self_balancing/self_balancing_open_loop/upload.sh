#!/usr/bin/env bash

set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
firmware_dir="$script_dir/../../dc_motor/dc_motor_open_loop"
mode="${1:-ota}"

case "$mode" in
  ota)
    echo "Uploading self-balancing open loop over OTA..."
    pio run -d "$firmware_dir" -e self_balancing_ota -t upload
    ;;
  usb | serial)
    echo "Uploading self-balancing open loop over USB..."
    pio run -d "$firmware_dir" -e self_balancing -t upload -t monitor
    ;;
  *)
    echo "Usage: $0 [ota|usb]" >&2
    exit 2
    ;;
esac

echo "Upload complete!"
