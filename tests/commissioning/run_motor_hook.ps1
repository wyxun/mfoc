param(
    [string]$LibraryRoot = (Split-Path -Parent (Split-Path -Parent $PSScriptRoot)),
    [ValidateSet('motor_hook', 'motor_hook_unbound')]
    [string[]]$Tests = @('motor_hook', 'motor_hook_unbound')
)

$ErrorActionPreference = 'Stop'
$testsRoot = Split-Path -Parent $PSScriptRoot
$library = (Resolve-Path -LiteralPath $LibraryRoot).Path
$core = Join-Path $library 'tests/scripts/run_core_tests.ps1'
$options = @{ Backend = 1; Hfi = 0; Position = 1; FixtureGroup = 'commissioning';
    FixtureRoot = $testsRoot }
$common = @('-std=c11', '-DMFOC_COMMISSIONING_ENABLE=1',
    '-DMFOC_PORT_IRQ_DURING_START=1', "-I$library/commissioning/include",
    "$library/commissioning/src/mfoc_comm_pulse.c")

if ('motor_hook' -in $Tests) {
    $port = @('-DMFOC_TEST_REAL_PORT=1', "-I$PSScriptRoot/static_port",
        "$PSScriptRoot/comm_stage_fake.c", "$PSScriptRoot/comm_stage_io.c")
    foreach ($delay in @(0, 1)) {
        foreach ($m1 in @(0, 1)) {
            $arguments = $common + $port + "-DMFOC_MOTOR_SW_OVERCURRENT_ENABLE=$m1"
            Write-Output "Real Motor hook / preload=$delay / M1=$m1"
            & $core @options -Tests motor_hook -PwmPreloadDelay:($delay -eq 1) `
                -ExtraArguments $arguments
        }
    }
}
if ('motor_hook_unbound' -in $Tests) {
    Write-Output 'Real Motor with the default commissioning binding'
    & $core @options -Tests motor_hook_unbound -ExtraArguments $common
}
