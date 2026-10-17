#!/usr/bin/env bash

set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "Uploading quadrature encoder firmware over USB..."
pio run -d "$script_dir" -e esp32dev -t upload -t monitor
