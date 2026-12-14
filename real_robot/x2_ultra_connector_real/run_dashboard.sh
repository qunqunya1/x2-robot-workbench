#!/usr/bin/env bash
set -eo pipefail
source /workspace/container/env.sh
set -u
cd /workspace/projects/x2_arm_runtime_115
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
exec /home/dev/miniconda3/bin/conda run --no-capture-output -n xlq-arm-115 \
  python -u -m x2_kinematics.aimdk_bridge.dashboard "$@"
