#!/bin/bash

set -e


echo "Uploading DC motor closed loop..."
pio run -t upload -t monitor

echo "Upload complete!"
