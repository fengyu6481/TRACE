#!/usr/bin/env bash
set -e

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=48

# TRACE publishes the computer-side sensor/TF timeline on /clock.
exec rviz2 -d "$script_dir/trace_navigation.rviz" --ros-args -r __node:=trace_rviz -p use_sim_time:=true
