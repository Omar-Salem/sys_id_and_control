#!/usr/bin/env bash

set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
mode="${1:-ota}"

case "$mode" in
  ota)
    echo "Uploading DC motor position closed loop over OTA..."
    pio run -d "$script_dir" -e esp32dev_ota -t upload
    ;;
  usb | serial)
    echo "Uploading DC motor position closed loop over USB..."
    pio run -d "$script_dir" -e esp32dev -t upload -t monitor
    ;;
  *)
    echo "Usage: $0 [ota|usb]" >&2
    exit 2
    ;;
esac

echo "Upload complete!"
