#!/bin/bash

set -e


echo "Uploading DC motor closed loop..."
pio run --target upload

echo "Upload complete!"
