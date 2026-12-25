#!/bin/bash
# Source this file in a dedicated shell. Never source a vehicle stack here.
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER ROS_STATIC_PEERS CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE RAYCASTER_PATH VIRTUAL_ENV
export PATH=/usr/bin:/bin:/usr/local/bin PYTHONNOUSERSITE=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=84
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1 PYGLET_SHADOW_WINDOW=0 MPLBACKEND=Agg
export RAYCASTER_DIR="$root/race_utils/raycaster"
export ROS_LOG_DIR="$root/.local-sim/ros"
mkdir -p "$ROS_LOG_DIR"
source /opt/ros/jazzy/setup.bash
source "$root/install/local_setup.bash"
export PYTHONPATH="$root/.venv-sim/lib/python3.12/site-packages:$root/race_utils/unicorn_gym/f1tenth_gym/gym:$PYTHONPATH"
