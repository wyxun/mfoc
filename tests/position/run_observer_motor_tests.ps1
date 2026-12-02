$ErrorActionPreference = 'Stop'
$runner = Join-Path $PSScriptRoot '../scripts/run_core_tests.ps1'
$library = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
foreach ($backend in @(0, 1, 2, 4, 5)) {
    $sources = @('-DMFOC_MOTOR_MODEL_UPDATE_ENABLE=1',
        '-DMFOC_TEST_REAL_FEEDBACK=1', "$library/motor/src/mfoc_feedback.c")
    $observer = @{2 = 'smo'; 4 = 'flux'; 5 = 'ekf'}[$backend]
    if ($observer) { $sources += "$library/position/src/mfoc_$observer.c" }
    $position = [int]($backend -eq 1)
    & $runner -Tests observer_model -FixtureGroup position -Backend $backend -Position $position -Hfi 0 -ExtraArguments $sources
}
& $runner -Tests smo_phase -FixtureGroup position -Backend 2 -Hfi 0 -SmoStaggerSpeedPi
