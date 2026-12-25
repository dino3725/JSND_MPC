#!/bin/bash
# Extract the team's recorded experiments locally. No ROS playback or network.
set -euo pipefail
cd "$(dirname "$0")/.."
prefix=final_experiments_20261130/bags
mkdir -p .local-sim/runs
git archive 9a8267980c3aac2c8f6cb284afb72f28e80a976e "$prefix" | tar -xf - --strip-components=2 -C .local-sim/runs
cd .local-sim/runs
sha256sum -c SHA256SUMS.txt
for f in step45_*.tar.zst; do
    tar --zstd -xf "$f" --no-same-owner
done
