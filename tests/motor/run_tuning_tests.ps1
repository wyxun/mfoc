# Focused build profiles for M-1 through M-7. Each driver runs FLOAT and FIXED.
param([switch]$ObserverIntegrated)
$ErrorActionPreference = 'Stop'
$drivers = Join-Path $PSScriptRoot '../scripts'
$core = Join-Path $drivers 'run_core_tests.ps1'
$plant = @{ Tests = 'motor_identification_plant'; Hfi = 0; Position = 0 }
$overcurrent = '-DMFOC_MOTOR_SW_OVERCURRENT_ENABLE=1'

& $core -Tests motor_overcurrent
& $core -Tests motor_overcurrent -ExtraArguments $overcurrent
& $core -Tests motor_overcurrent -Identify 1 -ExtraArguments $overcurrent
& $core -Tests motor_overcurrent -Identify 1 -PwmPreloadDelay -ExtraArguments @(
    $overcurrent, '-DMFOC_PORT_IRQ_DURING_START=1')
& $core -Tests openloop
$modelArguments = if ($ObserverIntegrated) { @('-DMFOC_TEST_INTEGRATED_OBSERVER=1') } else { @() }
& $core -Tests motor_model_update -ExtraArguments $modelArguments
& $core -Tests motor_handover -Hfi 0 -Backend 2 -PwmPreloadDelay -SmoStaggerSpeedPi
& $core @plant -Backend 2 -PwmPreloadDelay -ExtraArguments '-DMFOC_TEST_SENSORLESS_PLANT=1'

& $core @plant -Backend 0 -PwmPreloadDelay -ControlHz 20000 `
    -MotorConfig "$PSScriptRoot/motor_48v_test.h" -ExtraArguments @(
        $overcurrent, '-DMFOC_TEST_IDENT_48V=1', '-DMFOC_PORT_IRQ_DURING_START=1',
        '-DMFOC_MOTOR_MODEL_UPDATE_ENABLE=1', '-DMFOC_CORE_M_MAX=0.48f')

$lowResistance = @('-DMFOC_TEST_IDENT_LOW_RS=1', '-DMFOC_MOTOR_MODEL_UPDATE_ENABLE=1',
    '-DMFOC_IDENTIFICATION_RS_MODULATION_LOW=0.0008f',
    '-DMFOC_IDENTIFICATION_RS_MODULATION_HIGH=0.0019f',
    '-DMFOC_IDENTIFICATION_L_PULSE=0.012f')
foreach ($delay in @($false, $true)) {
    & $core @plant -Backend 0 -PwmPreloadDelay:$delay -ExtraArguments $lowResistance
    & $core -Tests motor_identification -PwmPreloadDelay:$delay
}
& $core @plant -Backend 0 -ExtraArguments '-DMFOC_TEST_IDENT_COULOMB=0'
& $core @plant -Backend 0 -ExtraArguments @('-DMFOC_TEST_IDENT_COULOMB=1',
    '-DMFOC_IDENTIFICATION_INERTIA_CURRENT_MAX=0.009f')
& $core -Tests @('identification_rs', 'identification_inductance') -Hfi 0 -ExtraArguments @(
    '-DMFOC_TEST_IDENT_ZERO_DELTA=1', '-DMFOC_IDENTIFICATION_RS_DELTA_MIN=0.0f',
    '-DMFOC_IDENTIFICATION_L_DELTA_MIN=0.0f')
foreach ($setting in @('ROTATION_TARGET_RATIO=-0.5f', 'INERTIA_CURRENT_MAX=-0.006f',
        'INERTIA_LOW_DIV=1')) {
    & $core -Tests identification_inertia -Hfi 0 -ExtraArguments @(
        '-DMFOC_TEST_IDENT_BAD_PROFILE=2', "-DMFOC_IDENTIFICATION_$setting")
}
& $core -Tests identification_inertia -Hfi 0 -ExtraArguments @(
    '-DMFOC_TEST_IDENT_BAD_PROFILE=1', '-DMFOC_IDENTIFICATION_RS_CURRENT_MAX=2.0f')
& (Join-Path $drivers 'run_pi_tests.ps1')
