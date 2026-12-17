#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec python3 -u '/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115/plot_scan_change.py' "$@"
