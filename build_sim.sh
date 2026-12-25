#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION
export PATH=/usr/bin:/bin:/usr/local/bin PYTHONNOUSERSITE=1
source /opt/ros/jazzy/setup.bash
export MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1
colcon build --base-paths stack_master controller state_machine perception prediction/gp_traj_predictor \
 planner/{gb_optimizer,spliner,recovery_spliner,lane_change_planner} race_utils/{pitwall,f110_msgs} \
 race_utils/unicorn_gym/{f1tenth_gym_ros,virtual_perception} \
 race_utils/f110_utils/libs/{frenet_conversion,frenet_conversion_msgs,grid_filter,vel_planner} \
 race_utils/f110_utils/nodes/{sector_tuner,overtaking_sector_tuner,frenet_conversion_server,frenet_odom_republisher,lap_analyser} \
 --parallel-workers 3 --symlink-install --continue-on-error \
 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/usr/bin/python3
