#!/usr/bin/env bash
# Run inside the user's existing x2-xlq-dev container.
set -eo pipefail
source /workspace/container/env.sh
set -u
cd /workspace/projects/x2_arm_runtime_115
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
exec /home/dev/miniconda3/bin/conda run --no-capture-output -n xlq-arm-115 \
  python -m x2_kinematics.aimdk_bridge.node "$@" --mode observe
