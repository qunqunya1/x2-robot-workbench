#!/usr/bin/env bash
set -euo pipefail

action=${1:?}
port=${2:?}
instance=${3:?}
[[ "$port" == 8765 ]]
if [[ "$action" == list-containers ]]; then
    running=$(podman ps --filter status=running --no-trunc --format '{{.ID}}')
    if [[ -z "$running" ]]; then
        echo 'X2_CONTAINERS []'
        exit 0
    fi
    mapfile -t ids <<< "$running"
    podman inspect "${ids[@]}" | python3 -c '
import json, sys

rows = []
for container in json.load(sys.stdin):
    if not container["State"]["Running"]:
        continue
    config = container["Config"]
    rows.append(dict(
        id=container["Id"],
        name=container["Name"].lstrip("/"),
        image=container.get("ImageName") or config.get("Image") or "",
        owner=(config.get("Labels") or {}).get("dev.owner") or "",
    ))
print("X2_CONTAINERS " + json.dumps(sorted(rows, key=lambda row: row["name"])))
'
    exit 0
fi
if [[ "$action" == stop-container ]]; then
    [[ "$instance" =~ ^[A-Za-z0-9._-]{1,80}$ ]]
else
    [[ "$action" == container || "$action" == panel ]]
    [[ "$instance" =~ ^desktop-[0-9a-f]{32}$ ]]
fi

name=x2-xlq-dev
root=/home/agi/xlq-dev
listener_is_owned() {
    local listener=$1 id=$2
    [[ "$listener" =~ pid=([0-9]+), ]] &&
        grep -Fq "libpod-$id.scope/" "/proc/${BASH_REMATCH[1]}/cgroup"
}

check_main_stop() {
    local id=$1
    [[ "$(realpath -e "$root/logs")" == "$root/logs" ]]
    [[ ! -L "$root/logs/dashboard-desktop.lock" && ! -L "$root/logs/workbench-teleop.lock" ]]
    exec 8<>"$root/logs/dashboard-desktop.lock"
    flock -xn 8 || block_stop '机载面板正在启动，请稍后再试。'
    exec 9<>"$root/logs/workbench-teleop.lock"
    flock -xn 9 || block_stop '请先结束遥操、XR 回零或机载采集任务。'
    listeners=$(ss -H -ltnp 'sport = :8765')
    [[ -n "$listeners" ]] || block_stop '无法确认当前机载面板状态，请重新连接实机面板。'
    while IFS= read -r listener; do
        if ! listener_is_owned "$listener" "$id"; then
            block_stop '机载 8765 的监听进程不属于 xlq 容器。'
        fi
    done <<< "$listeners"
    snapshot=$(curl --noproxy '*' -fsS --max-time 3 "http://127.0.0.1:$port/api/state") ||
        block_stop '无法读取机载控制状态。'
    detail=$(python3 -c '
import json, sys
try:
    s=json.load(sys.stdin)
    p=s["publisher_control"]
    expected=sys.argv[1]
    actual=s["instance_id"]
    if (not isinstance(actual,str) or not actual or (expected!="-" and actual!=expected)
            or s["backend"]!="robot" or p.get("teleop_interlock") is not True):
        reason="机载面板实例或发布互锁校验失败。"
    elif s.get("control_owner") is not None or s["body_zero"].get("active") is not False:
        reason="双臂或腰腿仍在控制或保持。请在现场确认支撑并释放发布。"
    elif p.get("enabled") is not False or p.get("groups")!=[] or p.get("release_error"):
        reason="请先在机载面板点击「关闭发布」，等显示「发布已关闭」。"
    else:
        reason=""
except (ValueError, KeyError, TypeError, AttributeError):
    reason="机载面板返回的状态无法校验。"
print(reason)
' "$instance" <<< "$snapshot")
    [[ -z "$detail" ]] || block_stop "$detail"
}

if [[ "$action" == stop-container ]]; then
    block_stop() { printf 'X2_CONTAINER_STOP_BLOCKED %s\n' "$1" >&2; exit 1; }
    case $# in
        3)
            target=$name
            id=$(podman inspect --format '{{.Id}}' "$target") ||
                block_stop '无法找到机载面板容器。'
            ;;
        5)
            id=$4
            target=$5
            ;;
        *) block_stop '容器标识无效，请刷新在线列表。';;
    esac
    [[ "$id" =~ ^[0-9a-f]{64}$ && "$target" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]] ||
        block_stop '容器标识无效，请刷新在线列表。'
    if [[ $# == 5 ]]; then
        actual_name=$(podman inspect --format '{{.Name}}' "$id") ||
            block_stop '所选容器已变化，请刷新在线列表。'
        [[ "${actual_name#/}" == "$target" ]] ||
            block_stop '所选容器已变化，请刷新在线列表。'
    fi
    if [[ "$target" == "$name" ]]; then
        [[ "$(podman inspect --format '{{.Id}}' "$name")" == "$id" ]] ||
            block_stop '机载面板容器已变化，请刷新在线列表。'
        [[ "$(podman inspect --format '{{range .Mounts}}{{if eq .Destination "/workspace"}}{{.Source}}{{end}}{{end}}' "$id")" == "$root" ]] ||
            block_stop '专属容器工作区校验失败。'
        [[ "$(podman inspect --format '{{index .Config.Labels "dev.owner"}}' "$id")" == xlq ]] ||
            block_stop '机载面板容器归属校验失败。'
    fi
    running=$(podman inspect --format '{{.State.Running}}' "$id") ||
        block_stop '无法读取所选容器的运行状态，请刷新在线列表。'
    if [[ "$running" == false ]]; then
        printf '%s 已停止。\n' "$target"
        exit 0
    fi
    [[ "$running" == true ]] || block_stop '无法确认所选容器的运行状态。'
    if [[ "$target" == "$name" ]]; then check_main_stop "$id"; fi
    podman stop --time 10 "$id" >/dev/null
    [[ "$(podman inspect --format '{{.State.Running}}' "$id")" == false ]] ||
        block_stop '未收到容器停止确认。'
    printf '%s 已停止。\n' "$target"
    exit 0
fi

id=$(podman inspect --format '{{.Id}}' "$name")
[[ "$id" =~ ^[0-9a-f]{64}$ ]]
owner=$(podman inspect --format '{{index .Config.Labels "dev.owner"}}' "$id")
[[ "$owner" == xlq ]] || { echo 'Container owner mismatch' >&2; exit 1; }

if [[ "$action" == container ]]; then
    bash "$root/container/run.sh"
    exit 0
fi

block_panel() { printf 'X2_PANEL_CONNECT_BLOCKED %s\n' "$1" >&2; exit 1; }

check_panel_listeners() {
    local listeners=$1 listener cgroup occupant
    [[ -n "$listeners" ]] || return 0
    while IFS= read -r listener; do
        if listener_is_owned "$listener" "$id"; then continue; fi
        if [[ "$listener" =~ pid=([0-9]+), ]]; then
            cgroup=$(cat "/proc/${BASH_REMATCH[1]}/cgroup" 2>/dev/null || true)
            if [[ "$cgroup" =~ libpod-([0-9a-f]{64})\.scope ]]; then
                occupant=$(podman inspect --format '{{.Name}}' "${BASH_REMATCH[1]}" 2>/dev/null || true)
                occupant=${occupant#/}
                if [[ "$occupant" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]]; then
                    block_panel "机载 $port 被 $occupant 占用，无法连接 $name 面板。"
                fi
            fi
        fi
        block_panel "机载 $port 已被占用，无法确认监听进程属于 $name。"
    done <<<"$listeners"
}

health() { curl --noproxy '*' --fail --silent --max-time 1 "http://127.0.0.1:$port/api/health" >/dev/null; }
start_panel() {
    flock -w 30 9
    local listeners logfile entry
    listeners=$(ss -H -ltnp "sport = :$port")
    check_panel_listeners "$listeners"
    if [[ -n "$listeners" ]]; then
        if health; then
            echo 'Existing dashboard is online.'
            return
        fi
        block_panel "机载 $port 的 $name 面板未通过健康检查。"
    fi

    bash "$root/container/run.sh"
    logfile="/workspace/logs/dashboard-$instance.log"
    entry=/workspace/projects/x2_arm_runtime_115/run_dashboard.sh
    if [[ -f "$root/projects/x2_arm_runtime_115/run_dashboard_gravity_pose.sh" ]] &&
        (cd "$root/projects/x2_arm_runtime_115" && sha256sum -c --status run_dashboard_gravity_pose.source.sha256 2>/dev/null); then
        entry=/workspace/projects/x2_arm_runtime_115/run_dashboard_gravity_pose.sh
    elif [[ -f "$root/projects/x2_arm_runtime_115/run_dashboard_gravity.sh" ]] &&
        (cd "$root/projects/x2_arm_runtime_115" && sha256sum -c --status run_dashboard_gravity.source.sha256 2>/dev/null); then
        entry=/workspace/projects/x2_arm_runtime_115/run_dashboard_gravity.sh
    fi
    echo "Starting dashboard. Log: $logfile"
    podman exec --detach "$name" taskset -c 0,1 bash -c '
        exec bash "$4" \
            --backend robot --mode web --port "$1" --instance-id "$2" >>"$3" 2>&1
    ' dashboard "$port" "$instance" "$logfile" "$entry" 9>&-
    for ((attempt=0; attempt<60; attempt++)); do
        if health; then
            listeners=$(ss -H -ltnp "sport = :$port")
            if [[ -n "$listeners" ]]; then
                check_panel_listeners "$listeners"
                return
            fi
        fi
        sleep 0.5
    done
    echo "Dashboard did not become ready. See $logfile." >&2
    return 1
}

start_panel 9>"$root/logs/dashboard-desktop.lock"
printf 'X2_DESKTOP_PANEL_READY %s\n' "$instance"
# Keep the SSH forward open as long as the desktop application's pipe is open.
cat >/dev/null
