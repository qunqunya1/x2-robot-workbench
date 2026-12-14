param(
    [ValidateSet('demo', 'inspect', 'validate', 'simulate', 'wrench', 'pinocchio', 'pin-check', 'dual-wrench', 'flange-wrench', 'omnipicker', 'cartesian-impedance', 'connector-grasp', 'connector-grasp-prototype')]
    [string]$Mode = 'demo',
    [string]$OutputDirectory = ''
)

$ErrorActionPreference = 'Stop'
$projectPath = $PSScriptRoot
$pythonPath = Join-Path $projectPath '..\..\connector_registration\.venv\Scripts\python.exe'
if ($Mode -notin @('pinocchio', 'pin-check', 'dual-wrench', 'flange-wrench', 'omnipicker', 'cartesian-impedance', 'connector-grasp', 'connector-grasp-prototype') -and -not (Test-Path -LiteralPath $pythonPath)) {
    throw 'Existing project Python was not found. Select your existing interpreter; this script does not install dependencies.'
}
Push-Location -LiteralPath $projectPath
try {
    if ($Mode -in @('pinocchio', 'pin-check', 'dual-wrench', 'flange-wrench', 'omnipicker', 'cartesian-impedance', 'connector-grasp', 'connector-grasp-prototype')) {
        $runtimePath = Join-Path $env:USERPROFILE '.codex\runtimes\x2_pinocchio'
        $managerPath = Join-Path $runtimePath 'micromamba.exe'
        $environmentPath = Join-Path $runtimePath 'env'
        if (-not (Test-Path -LiteralPath $managerPath) -or -not (Test-Path -LiteralPath (Join-Path $environmentPath 'python.exe'))) {
            throw 'Dedicated Pinocchio runtime was not found. See PINOCCHIO_GRAVITY.md.'
        }
        if ($Mode -eq 'pin-check') {
            & $managerPath run --prefix $environmentPath python -X utf8 'tools\validate_pinocchio.py'
        } elseif ($Mode -eq 'omnipicker') {
            if ([string]::IsNullOrWhiteSpace($OutputDirectory)) {
                $OutputDirectory = Join-Path 'reports' ('omnipicker_selected_' + (Get-Date -Format 'yyyyMMdd_HHmmss'))
            }
            & $managerPath run --prefix $environmentPath python -X utf8 -u 'tools\validate_omnipicker.py' --output $OutputDirectory
        } else {
            $pinModule = 'x2_kinematics.simulate_pinocchio'
            $pinOutputPrefix = 'pinocchio_gravity_wrench_'
            if ($Mode -eq 'connector-grasp') {
                $pinModule = 'x2_kinematics.panda_grasp_transfer_v6'
                $pinOutputPrefix = 'panda_method_transfer_'
            }
            if ($Mode -eq 'connector-grasp-prototype') {
                $pinModule = 'x2_kinematics.connector_grasp_v2'
                $pinOutputPrefix = 'connector_grasp_'
            }
            if ($Mode -eq 'cartesian-impedance') {
                $pinModule = 'x2_kinematics.simulate_cartesian_impedance'
                $pinOutputPrefix = 'cartesian_impedance_'
            }
            if ($Mode -eq 'dual-wrench') {
                $pinModule = 'x2_kinematics.benchmark_dual_wrench'
                $pinOutputPrefix = 'dual_wrench_streaming_'
            }
            if ($Mode -eq 'flange-wrench') {
                $pinModule = 'x2_kinematics.benchmark_flange_sensor'
                $pinOutputPrefix = 'flange_sensor_local_'
            }
            if ([string]::IsNullOrWhiteSpace($OutputDirectory)) {
                $OutputDirectory = Join-Path 'reports' ($pinOutputPrefix + (Get-Date -Format 'yyyyMMdd_HHmmss'))
            }
            & $managerPath run --prefix $environmentPath python -X utf8 -u -m $pinModule --output $OutputDirectory
        }
    } elseif ($Mode -eq 'simulate' -or $Mode -eq 'wrench') {
        $simulationModule = 'x2_kinematics.simulate'
        $simulationPrefix = 'cartesian_simulation_'
        if ($Mode -eq 'wrench') {
            $simulationModule = 'x2_kinematics.simulate_wrench'
            $simulationPrefix = 'wrench_impedance_'
        }
        if ([string]::IsNullOrWhiteSpace($OutputDirectory)) {
            $OutputDirectory = Join-Path 'reports' ($simulationPrefix + (Get-Date -Format 'yyyyMMdd_HHmmss'))
        }
        & $pythonPath -X utf8 -u -m $simulationModule --output $OutputDirectory
    } elseif ($Mode -eq 'validate') {
        & $pythonPath -X utf8 'tools\validate_kinematics.py'
    } else {
        & $pythonPath -X utf8 -m x2_kinematics $Mode
    }
    if ($LASTEXITCODE -ne 0) {
        throw "Local kinematics returned exit code $LASTEXITCODE"
    }
} finally {
    Pop-Location
}
