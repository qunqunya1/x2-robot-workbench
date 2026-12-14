param(
    [string]$RobotHost = 'agi@10.0.1.41',
    [ValidateRange(1,60)][int]$DurationSeconds = 8,
    [string]$Output = ''
)
$ErrorActionPreference = 'Stop'
if (-not $Output) {
    $Output = Join-Path $PSScriptRoot ('reports/camera_calibration_' + (Get-Date -Format 'yyyyMMdd_HHmmss_fff') + '.json')
}
if (Test-Path -LiteralPath $Output) { throw 'Refusing to overwrite a previous calibration probe.' }
$probe = Join-Path $PSScriptRoot 'x2_kinematics/aimdk_bridge/camera_calibration_probe.py'
# Read-only host label check, then run a subscriber in the existing xlq env.
# No files, packages, control modes or other containers are changed remotely.
$remote = @'
owner=$(podman inspect --format '{{index .Config.Labels "dev.owner"}}' x2-xlq-dev) || exit 21
[ "$owner" = xlq ] || { echo 'Container owner mismatch' >&2; exit 22; }
podman exec -i x2-xlq-dev bash -c 'source /workspace/container/env.sh >/dev/null && exec /home/dev/miniconda3/envs/xlq-arm-115/bin/python - --output - --duration-s DURATION'
'@
$remote = $remote.Replace('DURATION', [string]$DurationSeconds)
$remote = $remote.Replace("`r`n", "`n")
$text = Get-Content -LiteralPath $probe -Raw -Encoding UTF8
$text | & ssh -T -o ConnectTimeout=8 $RobotHost $remote | Tee-Object -Variable response | Out-Null
if ($LASTEXITCODE -ne 0) { throw 'SSH/probe failed. Use your normal SSH authentication; nothing is saved as a successful probe.' }
$json = $response -join "`n"
$data = $json | ConvertFrom-Json
if ($data.robot_commands_sent -ne 0 -or $null -eq $data.camera_info) { throw 'Unexpected probe response.' }
$target = [System.IO.Path]::GetFullPath($Output)
[System.IO.Directory]::CreateDirectory([System.IO.Path]::GetDirectoryName($target)) | Out-Null
[System.IO.File]::WriteAllText($target, $json, [System.Text.UTF8Encoding]::new($false))
Write-Host "Saved: $target"
$data.camera_info | ConvertTo-Json -Depth 12
