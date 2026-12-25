#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source ./sim_env.sh
export JSND_TEST0_RUN=true JSND_SIM_NO_PP=0
exec 9>.local-sim/test0.lock
flock -n 9 || { echo 'test0 already running in this workspace.' >&2; exit 1; }
exec python3 simulation/run.py "$@"
