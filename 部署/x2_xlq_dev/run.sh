#!/usr/bin/env bash
# This launcher owns only the fixed x2-xlq-dev container.
set -euo pipefail
ROOT=/home/agi/xlq-dev
IMAGE=localhost/x2-xlq-dev:20261029
NAME=x2-xlq-dev
if podman container exists "$NAME"; then
    owner=$(podman inspect --format '{{index .Config.Labels "dev.owner"}}' "$NAME")
    [[ "$owner" == xlq ]] || { echo 'Owner label mismatch; refusing to use container.' >&2; exit 1; }
    if [[ $(podman inspect --format '{{.State.Running}}' "$NAME") != true ]]; then
        podman start "$NAME"
    else
        echo "$NAME is already running"
    fi
    exit 0
else
    status=$?
    [[ "$status" == 1 ]] || exit "$status"
fi
test -d "$ROOT/sdk/src"
test -d "$ROOT/home"
MOUNTS=()
mount_if_present() {
    local source=$1 target=$2 mode=${3:-ro}
    [[ ! -e "$source" ]] || MOUNTS+=(-v "$source:$target:$mode")
}
# Firmware-managed runtime files are shared read-only, as in the vendor recipe.
mount_if_present /opt/ros /opt/ros
mount_if_present /usr/local/cuda /usr/local/cuda
mount_if_present /usr/lib/aarch64-linux-gnu /host-libs/aarch64-linux-gnu
mount_if_present /etc/machine-id /etc/machine-id
for file in /usr/lib/aarch64-linux-gnu/libcudnn*.so* \
            /usr/lib/aarch64-linux-gnu/libnvinfer*.so* \
            /usr/lib/aarch64-linux-gnu/libnvonnxparser*.so* \
            /usr/lib/aarch64-linux-gnu/libnvparsers*.so* \
            /usr/lib/aarch64-linux-gnu/libcublas*.so* \
            /usr/lib/aarch64-linux-gnu/libcufft*.so* \
            /usr/lib/aarch64-linux-gnu/libcurand*.so* \
            /usr/lib/aarch64-linux-gnu/libcusolver*.so* \
            /usr/lib/aarch64-linux-gnu/libcusparse*.so* \
            /usr/lib/aarch64-linux-gnu/libcupti*.so* \
            /usr/lib/aarch64-linux-gnu/libnpp*.so* \
            /usr/lib/aarch64-linux-gnu/libnvjpeg*.so* \
            /usr/lib/aarch64-linux-gnu/libnvToolsExt*.so* \
            /usr/lib/aarch64-linux-gnu/libnvrtc*.so*; do
    mount_if_present "$file" "$file"
done
# Host ROS CMake files may reference the firmware's NumPy headers by absolute path.
while IFS= read -r include_dir; do
    mount_if_present "$include_dir" "$include_dir"
done < <(grep -rhoE '/[A-Za-z0-9_./+-]*(dist|site)-packages/[A-Za-z0-9_./+-]*include' \
             --include='*.cmake' /opt/ros/humble/share 2>/dev/null | sort -u)
GROUP_ARGS=()
map_raw=$(podman info --format '{{.Host.IDMappings.GIDMap}}')
for host_gid in 20 29 44 106 109 995 1000; do
    container_gid=$(printf '%s' "$map_raw" | grep -oE '\{[0-9]+ '"$host_gid"' [0-9]+\}' | head -1 | grep -oE '^\{[0-9]+' | tr -d '{' || true)
    [[ -z "$container_gid" ]] || GROUP_ARGS+=(--group-add "$container_gid")
done
taskset -c 0,1 podman run -d --name "$NAME" --label dev.owner=xlq \
    --network=host --ipc=private --memory=6g \
    --device nvidia.com/gpu=all "${GROUP_ARGS[@]}" \
    -e HOME=/home/dev \
    -e MAKEFLAGS=-j2 -e CMAKE_BUILD_PARALLEL_LEVEL=2 \
    -e OMP_NUM_THREADS=2 -e OPENBLAS_NUM_THREADS=2 \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/container/dds-xlq.xml \
    -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    -e LD_LIBRARY_PATH=/usr/local/lib:/usr/local/cuda/lib64:/opt/ros/humble/lib:/host-libs/aarch64-linux-gnu \
    -v "$ROOT:/workspace:rw" -v "$ROOT/home:/home/dev:rw" \
    -v /dev:/dev:rslave "${MOUNTS[@]}" \
    -w /workspace "$IMAGE"
