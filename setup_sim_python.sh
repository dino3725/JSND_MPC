#!/bin/bash
set -e
cd "$(dirname "$0")"
unset PYTHONPATH
export PYTHONNOUSERSITE=1
/usr/bin/python3 -m venv --system-site-packages .venv-sim
py="$PWD/.venv-sim/bin/python"
"$py" -m pip install 'numpy==1.26.4' 'scipy>=1.11,<1.14' 'coverage==7.10.6' 'numba==0.65.0' 'pybind11>=2.10' \
    'gymnasium==0.29.1' 'pyglet==1.5.20' 'PyOpenGL' 'osqp>=1,<2' 'filterpy==1.4.5' \
    'quadprog>=0.1.13' 'scikit-learn<1.7' 'scikit-image<0.25' 'shapely' pynput tqdm 'opencv-python-headless<4.12' wheel setuptools
"$py" -m pip install --no-deps trajectory-planning-helpers==0.79
"$py" -m pip install --no-deps --no-build-isolation ./race_utils/raycaster/range_libc/pywrapper
"$py" -m pip install --no-deps 'git+https://github.com/ForzaETH/CCMA.git@6b8a80e20e0dfda40b9fe60c7b839e086291b3d5'
