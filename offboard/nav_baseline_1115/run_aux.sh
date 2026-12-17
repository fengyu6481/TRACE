#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=48 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH=/home/ubuntu/ros2_ws/src/trace/trace_autonomy:${PYTHONPATH}
tool="$1"
shift
exec python3 -u "/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115/${tool}.py" "$@"
