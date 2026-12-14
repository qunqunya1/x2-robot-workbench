param([Parameter(Mandatory)][string]$Folder, [Parameter(Mandatory)][int]$Port)
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
$prefix = Join-Path $env:USERPROFILE '.codex/runtimes/x2_pinocchio/env'
$python = Join-Path $prefix 'python.exe'
if (-not (Test-Path -LiteralPath $python -PathType Leaf)) {
    throw "X2 Pinocchio Python not found at $python"
}
$env:PATH = (Join-Path $prefix 'Library/bin') + [IO.Path]::PathSeparator + $env:PATH
$env:OPENBLAS_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '1'
& $python -B -X utf8 -u (Join-Path $PSScriptRoot 'wrench_calibration_run.py') $Folder $Port
exit $LASTEXITCODE
