#!/usr/bin/env bash

set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
transport="${1:-ota}"

case "$transport" in
  ota)
    echo "Uploading DC motor velocity diagnostics firmware over OTA..."
    DC_MOTOR_UPLOAD_TRANSPORT=ota \
      pio run -d "$script_dir" -e diagnostics -t upload
    ;;
  usb | serial)
    echo "Uploading DC motor velocity diagnostics firmware over USB..."
    DC_MOTOR_UPLOAD_TRANSPORT=usb \
      pio run -d "$script_dir" -e diagnostics -t upload -t monitor
    ;;
  *)
    echo "Usage: $0 [ota|usb]" >&2
    exit 2
    ;;
esac

echo "Upload complete!"
