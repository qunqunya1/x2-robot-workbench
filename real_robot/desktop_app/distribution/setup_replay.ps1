$ErrorActionPreference = 'Stop'
$desktop = Join-Path $PSScriptRoot 'real_robot/desktop_app'
$venv = Join-Path $PSScriptRoot 'connector_registration/.venv'
$python = Join-Path $venv 'Scripts/python.exe'
$check = 'import struct, sys; sys.exit(0 if (3, 10) <= sys.version_info[:2] <= (3, 13) and struct.calcsize("P") == 8 else 1)'

if (-not (Test-Path -LiteralPath $python -PathType Leaf)) {
    $launcher = Get-Command py.exe -ErrorAction SilentlyContinue
    if (-not $launcher) { throw 'Install 64-bit Python 3.10 to 3.13 with the Windows Python launcher first.' }
    $version = $null
    $installed = & $launcher.Source -0p
    foreach ($candidate in '-3.13', '-3.12', '-3.11', '-3.10') {
        $tag = [regex]::Escape($candidate.Substring(1))
        if (-not ($installed -match "^\s*-(?:V:)?$tag(?:-64)?\s")) { continue }
        & $launcher.Source $candidate -c $check
        if ($LASTEXITCODE -eq 0) { $version = $candidate; break }
    }
    if (-not $version) { throw 'A supported 64-bit Python installation was not found.' }
    & $launcher.Source $version -m venv $venv
    if ($LASTEXITCODE -ne 0) { throw 'Could not create the local replay environment.' }
}

& $python -c $check
if ($LASTEXITCODE -ne 0) { throw 'The local replay environment requires 64-bit Python 3.10 to 3.13.' }
$wheels = @('numpy==2.2.6', 'mujoco==3.3.7', 'imageio-ffmpeg==0.6.0')
& $python -m pip --disable-pip-version-check install --only-binary ':all:' @wheels
if ($LASTEXITCODE -ne 0) { throw 'Could not install local replay dependencies.' }
& (Join-Path $desktop 'install_replay_deps.ps1')
if ($LASTEXITCODE -ne 0) { throw 'Could not install PyArrow.' }

$verify = 'import sys; sys.path.insert(0, sys.argv[1]); import imageio_ffmpeg, mujoco, numpy, pyarrow.dataset; print("Replay dependencies ready.")'
& $python -B -c $verify (Join-Path $desktop 'runtime/replay')
if ($LASTEXITCODE -ne 0) { throw 'Replay dependency import check failed.' }
