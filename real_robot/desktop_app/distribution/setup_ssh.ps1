$ErrorActionPreference = 'Stop'
$login = Read-Host 'Enter the robot SSH password. Input is hidden' -AsSecureString
if ($login.Length -eq 0) { throw 'No password was entered.' }

$helper = Join-Path $PSScriptRoot 'real_robot/desktop_app/bin/X2AskPass.exe'
$options = New-Object System.Diagnostics.ProcessStartInfo
$options.FileName = $helper
$options.Arguments = '--store'
$options.UseShellExecute = $false
$options.CreateNoWindow = $true
$options.RedirectStandardInput = $true
$options.RedirectStandardError = $true

$pointer = [Runtime.InteropServices.Marshal]::SecureStringToGlobalAllocUnicode($login)
$bytes = $null
$process = $null
try {
    $bytes = [Text.Encoding]::UTF8.GetBytes([Runtime.InteropServices.Marshal]::PtrToStringUni($pointer))
    $process = [Diagnostics.Process]::Start($options)
    $stream = $process.StandardInput.BaseStream
    $stream.Write($bytes, 0, $bytes.Length)
    $stream.Close()
    $failure = $process.StandardError.ReadToEnd()
    $process.WaitForExit()
    if ($process.ExitCode -ne 0) { throw "Unable to save the password. $failure" }
    Write-Host 'Password saved for this Windows user.'
} finally {
    if ($null -ne $bytes) { [Array]::Clear($bytes, 0, $bytes.Length) }
    [Runtime.InteropServices.Marshal]::ZeroFreeGlobalAllocUnicode($pointer)
    $login.Dispose()
    if ($null -ne $process) { $process.Dispose() }
}
