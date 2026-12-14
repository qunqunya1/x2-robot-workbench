$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
$python = Join-Path $root 'connector_registration/.venv/Scripts/python.exe'
$dependencies = Join-Path $PSScriptRoot 'runtime/replay'
& $python -m pip --disable-pip-version-check install --target $dependencies --only-binary :all: --no-deps 'pyarrow==23.0.1'
exit $LASTEXITCODE
