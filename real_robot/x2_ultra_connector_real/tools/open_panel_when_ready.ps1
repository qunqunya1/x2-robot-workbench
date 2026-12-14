param(
    [ValidateRange(1024,65535)][int]$Port,
    [ValidatePattern('^[a-zA-Z0-9-]+$')][string]$InstanceId,
    [int]$ParentId
)
$ErrorActionPreference = 'Stop'
$url = "http://127.0.0.1:$Port"
$deadline = (Get-Date).AddSeconds(120)
while ((Get-Date) -lt $deadline) {
    if (-not (Get-Process -Id $ParentId -ErrorAction SilentlyContinue)) { exit 1 }
    try {
        $health = Invoke-RestMethod -Uri "$url/api/health" -TimeoutSec 1
        if ($health.instance_id -eq $InstanceId -or ($InstanceId -eq 'attach' -and $health.ready)) {
            Start-Process $url
            exit 0
        }
    } catch { }
    Start-Sleep -Milliseconds 200
}
exit 1
