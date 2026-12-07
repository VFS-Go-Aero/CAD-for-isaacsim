#!/bin/bash
set -e
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source /opt/ros_ws/install/setup.bash
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export LC_ALL=C
export LD_LIBRARY_PATH="/usr/local/zed/lib:/usr/local/cuda/lib64:${LD_LIBRARY_PATH:-}"
exec "$@"
