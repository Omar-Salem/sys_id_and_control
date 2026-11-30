#!/usr/bin/env bash

set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
transport="${1:-ota}"
estimator="${2:-t_method}"

case "$estimator" in
  hybrid | m_method | t_method)
    ;;
  *)
    echo "Usage: $0 [ota|usb] [hybrid|m_method|t_method]" >&2
    exit 2
    ;;
esac

case "$transport" in
  ota)
    echo "Uploading DC motor velocity open loop with $estimator velocity estimation over OTA..."
    DC_MOTOR_UPLOAD_TRANSPORT=ota \
      pio run -d "$script_dir" -e "$estimator" -t upload
    ;;
  usb | serial)
    echo "Uploading DC motor velocity open loop with $estimator velocity estimation over USB..."
    DC_MOTOR_UPLOAD_TRANSPORT=usb \
      pio run -d "$script_dir" -e "$estimator" -t upload -t monitor
    ;;
  *)
    echo "Usage: $0 [ota|usb] [hybrid|m_method|t_method]" >&2
    exit 2
    ;;
esac

echo "Upload complete!"
