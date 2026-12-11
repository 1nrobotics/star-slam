#!/bin/bash
set -e
source /catkin_ws/devel/setup.bash
# Redirect FAST_LIO's hard-coded output dirs (ROOT_DIR/Log, ROOT_DIR/PCD) into $STAR_OUT.
if [ -n "${STAR_OUT:-}" ]; then
    mkdir -p "$STAR_OUT/fast_lio/Log" "$STAR_OUT/fast_lio/PCD"
    for d in Log PCD; do
        rm -rf "/catkin_ws/src/FAST_LIO/$d"
        ln -s "$STAR_OUT/fast_lio/$d" "/catkin_ws/src/FAST_LIO/$d"
    done
fi
exec "$@"
