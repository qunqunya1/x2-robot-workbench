#!/usr/bin/env bash
set -euo pipefail
name=x2-xlq-dev
owner=$(podman inspect --format '{{index .Config.Labels "dev.owner"}}' "$name")
[[ "$owner" == xlq ]] || { echo 'Container owner mismatch' >&2; exit 1; }
/home/agi/xlq-dev/container/run.sh
exec podman exec -it "$name" taskset -c 0,1 bash \
  /workspace/projects/x2_arm_runtime_115/run_dashboard.sh "$@"
