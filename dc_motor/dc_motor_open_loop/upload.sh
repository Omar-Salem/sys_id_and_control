#!/bin/bash

set -e


echo "Uploading DC motor open loop..."
pio run --target upload

echo "Upload complete!"
