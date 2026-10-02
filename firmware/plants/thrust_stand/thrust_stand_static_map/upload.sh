#!/usr/bin/env bash

set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
transport="${1:-ota}"

case "$transport" in
  ota)
    echo "Uploading thrust-stand static mapper over OTA..."
    pio run -d "$script_dir" -e esp32dev_ota -t upload
    ;;
  usb | serial)
    echo "Uploading thrust-stand static mapper over USB..."
    pio run -d "$script_dir" -e esp32dev -t upload -t monitor
    ;;
  *)
    echo "Usage: $0 [ota|usb]" >&2
    exit 2
    ;;
esac

echo "Upload complete!"
