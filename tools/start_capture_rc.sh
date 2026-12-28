#!/bin/sh
# Run this script from the extracted Linux capture-RC folder.
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
data=${OPEN3DSCAN_DATA_DIR:-"$HOME/Open3DScan-Captures"}
mkdir -p -- "$data"
cd -- "$data"
exec "$here/scan-app" --live "$@"
