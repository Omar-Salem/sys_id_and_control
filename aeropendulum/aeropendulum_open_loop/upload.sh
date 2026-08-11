#!/usr/bin/env bash
set -euo pipefail

platformio run -d "$(dirname "$0")" -t upload
