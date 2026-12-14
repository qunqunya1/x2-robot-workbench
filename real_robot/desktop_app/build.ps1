param([switch]$DesktopShortcut, [string]$OutputDirectory)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
$cache = Join-Path $root 'tmp/x2_desktop_build'
$output = if ($OutputDirectory) { $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputDirectory) } else { Join-Path $PSScriptRoot 'bin' }
$version = '1.0.4370.26'
$package = Join-Path $cache "webview-$version"
$zip = Join-Path $cache "webview-$version.zip"
$library = Join-Path $package 'lib/net462'
$compiler = Join-Path $env:WINDIR 'Microsoft.NET/Framework64/v4.0.30319/csc.exe'
New-Item -ItemType Directory -Force -Path $cache, $output | Out-Null
if (-not (Test-Path -LiteralPath (Join-Path $library 'Microsoft.Web.WebView2.WinForms.dll'))) {
    $url = "https://api.nuget.org/v3-flatcontainer/microsoft.web.webview2/$version/microsoft.web.webview2.$version.nupkg"
    & curl.exe --fail --silent --show-error --location --output $zip $url
    if ($LASTEXITCODE -ne 0) { throw 'WebView2 SDK download failed.' }
    Expand-Archive -LiteralPath $zip -DestinationPath $package -Force
}
foreach ($name in 'Microsoft.Web.WebView2.Core.dll','Microsoft.Web.WebView2.WinForms.dll') {
    Copy-Item -LiteralPath (Join-Path $library $name) -Destination $output -Force
}
Copy-Item -LiteralPath (Join-Path $package 'build/native/x64/WebView2Loader.dll') -Destination $output -Force
Copy-Item -LiteralPath (Join-Path $package 'LICENSE.txt') -Destination (Join-Path $output 'WebView2-LICENSE.txt') -Force
$exe = Join-Path $output 'X2Control.exe'
$icon = Join-Path $PSScriptRoot 'assets/X2Robot.ico'
$manifest = Join-Path $PSScriptRoot 'app.manifest'
$windowAppearance = Join-Path $PSScriptRoot 'WindowAppearance.cs'
& $compiler /nologo /target:winexe /platform:x64 /optimize+ /utf8output /codepage:65001 "/out:$exe" `
    "/win32icon:$icon" "/win32manifest:$manifest" `
    /r:System.Windows.Forms.dll /r:System.Drawing.dll /r:System.Net.Http.dll /r:System.Web.Extensions.dll `
    "/r:$(Join-Path $output 'Microsoft.Web.WebView2.Core.dll')" "/r:$(Join-Path $output 'Microsoft.Web.WebView2.WinForms.dll')" `
    (Join-Path $PSScriptRoot 'X2Control.cs') (Join-Path $PSScriptRoot 'Programs.cs') `
    (Join-Path $PSScriptRoot 'DesktopShell.cs') (Join-Path $PSScriptRoot 'CaptureSummary.cs') `
    (Join-Path $PSScriptRoot 'GravityCapture.cs') (Join-Path $PSScriptRoot 'JointPoseCapture.cs') `
    (Join-Path $PSScriptRoot 'WrenchCalibration.cs') (Join-Path $PSScriptRoot 'Teleop.cs') (Join-Path $PSScriptRoot 'TeleopData.cs') (Join-Path $PSScriptRoot 'TeleopReplay.cs') $windowAppearance
if ($LASTEXITCODE -ne 0) { throw 'Desktop build failed.' }
$askPass = Join-Path $output 'X2AskPass.exe'
& $compiler /nologo /target:winexe /platform:x64 /optimize+ /utf8output /codepage:65001 "/out:$askPass" `
    "/win32icon:$icon" "/win32manifest:$manifest" `
    /r:System.Security.dll (Join-Path $PSScriptRoot 'AskPass.cs')
if ($LASTEXITCODE -ne 0) { throw 'SSH authentication helper build failed.' }
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'app.config') -Destination "$exe.config" -Force
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'app.config') -Destination "$askPass.config" -Force

if ($DesktopShortcut) {
    $desktop = [Environment]::GetFolderPath('DesktopDirectory')
    $shell = New-Object -ComObject WScript.Shell
    $shortcut = $shell.CreateShortcut((Join-Path $desktop "$([char]0x0058)2 $(-join [char[]]@(0x5b9e,0x673a,0x5de5,0x4f5c,0x53f0)).lnk"))
    $shortcut.TargetPath = $exe
    $shortcut.WorkingDirectory = $root
    $shortcut.IconLocation = "$icon,0"
    $shortcut.Save()
}
Write-Output $exe
