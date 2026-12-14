param(
    [string]$Model = "",
    [string]$Python = "",
    [string]$CameraUrl = 'http://127.0.0.1:8765',
    [ValidateRange(1024,65535)][int]$Port = 8774
)
$ErrorActionPreference='Stop'
if (-not $Python) {
    $candidates = @(
        (Join-Path $PSScriptRoot '../../connector_registration/.venv/Scripts/python.exe'),
        (Join-Path $PSScriptRoot '../../../开题报告/程序/dual_arm_peg_in_hole/.venv/Scripts/python.exe')
    )
    foreach ($cand in $candidates) {
        if (Test-Path -LiteralPath $cand) {
            $available = & {
                $ErrorActionPreference = 'Continue'
                & $cand -c "import ultralytics" 2>$null | Out-Null
                $LASTEXITCODE -eq 0
            }
            if ($available) { $Python = $cand; break }
        }
    }
}
if (-not $Model) { $Model=Join-Path $PSScriptRoot '../yolo/runs/x2_yolov8n_seg_20261128_v2/weights/best.pt' }
if (-not $Python -or -not (Test-Path -LiteralPath $Python)) { throw 'Specify -Python using a Python environment with ultralytics installed.' }
if (-not (Test-Path -LiteralPath $Model)) { throw 'Specify -Model using the trained best.pt file.' }
$env:PYTHONUTF8='1'
Push-Location -LiteralPath $PSScriptRoot
try { & $Python -B -u -m x2_kinematics.aimdk_bridge.yolo_preview --model $Model --camera-url $CameraUrl --port $Port }
finally { Pop-Location }
