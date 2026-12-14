param(
    [switch]$Demo,
    [switch]$EnableControl,
    [switch]$ReadOnly,
    [switch]$AttachOnly,
    [ValidatePattern('^[a-zA-Z0-9.-]+$')][string]$RobotIp = '10.0.1.41',
    [ValidateRange(1024,65535)][int]$Port = 8765,
    [switch]$NoBrowser,
    [ValidatePattern('^[a-zA-Z0-9-]+$')][string]$InstanceId = ''
)
$ErrorActionPreference = 'Stop'
if ($AttachOnly -and ($Demo -or $EnableControl -or $ReadOnly)) { throw '-AttachOnly cannot change an existing backend mode.' }
if ($ReadOnly -and $EnableControl) { throw '-ReadOnly and -EnableControl cannot be combined.' }
if (-not $instanceId) { $instanceId = [Guid]::NewGuid().ToString('N') }
if ($AttachOnly) { $instanceId = 'attach' }
$listener = [Net.Sockets.TcpListener]::new([Net.IPAddress]::Loopback, $Port)
try { $listener.Start() } catch { throw "Local port $Port is in use. Choose another -Port." } finally { $listener.Stop() }
$opener = $null
if (-not $NoBrowser) {
    $helperPath = Join-Path $PSScriptRoot 'tools/open_panel_when_ready.ps1'
    $shellPath = (Get-Process -Id $PID).Path
    $opener = Start-Process -FilePath $shellPath -WindowStyle Hidden -PassThru -ArgumentList "-NoProfile -File `"$helperPath`" -Port $Port -InstanceId $instanceId -ParentId $PID"
}
try {
    if ($Demo) {
        $manager = Join-Path $env:USERPROFILE '.codex/runtimes/x2_pinocchio/micromamba.exe'
        $prefix = Join-Path $env:USERPROFILE '.codex/runtimes/x2_pinocchio/env'
        if (-not (Test-Path -LiteralPath $manager)) { throw 'Dedicated Pinocchio environment is missing.' }
        $env:OPENBLAS_NUM_THREADS = '1'
        $env:OMP_NUM_THREADS = '1'
        Push-Location -LiteralPath $PSScriptRoot
        try {
            $demoMode = if ($ReadOnly) { 'observe' } else { 'web' }
            & $manager run --prefix $prefix python -X utf8 -u -m x2_kinematics.aimdk_bridge.dashboard --backend demo --mode $demoMode --port $Port --instance-id $instanceId
        } finally { Pop-Location }
    } else {
        $mode = if ($ReadOnly) { 'observe' } else { 'web' }
        $forward = "127.0.0.1:${Port}:127.0.0.1:${Port}"
        $remoteCommand = "bash /home/agi/xlq-dev/container/robot_dashboard_entry.sh --backend robot --mode $mode --port $Port --instance-id $instanceId"
        Write-Host "Robot panel: http://127.0.0.1:$Port (mode=$mode). Enter SSH password when prompted."
        if ($AttachOnly) {
            & ssh -N -o ExitOnForwardFailure=yes -o ConnectTimeout=8 -o ServerAliveInterval=10 -o ServerAliveCountMax=3 -L $forward "agi@$RobotIp"
        } else {
            & ssh -t -o ExitOnForwardFailure=yes -o ConnectTimeout=8 -o ServerAliveInterval=10 -o ServerAliveCountMax=3 -L $forward "agi@$RobotIp" $remoteCommand
        }
    }
    $result = $LASTEXITCODE
    if ($result -ne 0) { throw "Backend exited with code $result; read the terminal output above." }
} finally {
    if ($opener -and -not $opener.HasExited) { Stop-Process -InputObject $opener -ErrorAction SilentlyContinue }
}
