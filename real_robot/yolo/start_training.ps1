[CmdletBinding()]
param(
    [int]$Epochs = 100,
    [int]$Batch = 2,
    [int]$ImageSize = 640,
    [string]$Name = "",
    [string]$Python = "",
    [switch]$PrepareOnly
)
$ErrorActionPreference = 'Stop'
$pythonExecutable = $Python
if (-not $pythonExecutable) {
    $candidates = @(
        (Join-Path $PSScriptRoot '..\..\connector_registration\.venv\Scripts\python.exe'),
        (Join-Path $PSScriptRoot '..\..\..\开题报告\程序\dual_arm_peg_in_hole\.venv\Scripts\python.exe')
    )
    foreach ($cand in $candidates) {
        if (Test-Path -LiteralPath $cand) {
            if ($PrepareOnly) { $pythonExecutable = $cand; break }
            & $cand -c "import ultralytics" 2>$null
            if ($LASTEXITCODE -eq 0) { $pythonExecutable = $cand; break }
        }
    }
}
if (-not $pythonExecutable -or -not (Test-Path -LiteralPath $pythonExecutable)) {
    throw "Project Python with ultralytics not found. Pass -Python explicitly or install ultralytics into connector_registration/.venv."
}
$env:PYTHONUTF8 = '1'
$trainingArguments = @('-u', (Join-Path $PSScriptRoot 'train_segment.py'), '--epochs', $Epochs, '--batch', $Batch, '--imgsz', $ImageSize)
if ($Name) { $trainingArguments += @('--name', $Name) }
if ($PrepareOnly) { $trainingArguments += '--prepare-only' }
& $pythonExecutable @trainingArguments
exit $LASTEXITCODE
