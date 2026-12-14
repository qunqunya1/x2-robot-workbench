#!/usr/bin/env bash
set -euo pipefail
/home/agi/xlq-dev/container/run.sh
exec podman exec -it -w /workspace x2-xlq-dev taskset -c 0,1 bash
