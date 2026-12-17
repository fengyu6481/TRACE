#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=48 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export TRACE_ROOT="${TRACE_ROOT:-$(cd "$(dirname "$0")/../.." && pwd)}"
export PYTHONPATH="${TRACE_ROOT}/ros2_autonomy/trace_autonomy:/home/ubuntu/ros2_ws/src/trace/trace_autonomy:${PYTHONPATH:-}"
exec python3 -B "$(dirname "$0")/server.py" "$@"
