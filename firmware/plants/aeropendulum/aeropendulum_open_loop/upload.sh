#!/usr/bin/env bash

set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
transport="${1:-ota}"

case "$transport" in
  ota)
    echo "Uploading aeropendulum open-loop firmware over OTA..."
    AEROPENDULUM_UPLOAD_TRANSPORT=ota \
      pio run -d "$script_dir" -e esp32dev -t upload
    ;;
  usb | serial)
    echo "Uploading aeropendulum open-loop firmware over USB..."
    AEROPENDULUM_UPLOAD_TRANSPORT=usb \
      pio run -d "$script_dir" -e esp32dev -t upload -t monitor
    ;;
  *)
    echo "Usage: $0 [ota|usb]" >&2
    exit 2
    ;;
esac

echo "Upload complete!"
