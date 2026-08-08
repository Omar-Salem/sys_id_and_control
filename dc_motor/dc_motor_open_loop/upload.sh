#!/bin/bash

set -e


echo "Uploading DC motor open loop..."
pio run -t upload -t monitor

echo "Upload complete!"
