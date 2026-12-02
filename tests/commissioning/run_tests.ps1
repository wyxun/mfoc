param(
    [string]$LibraryRoot = (Split-Path -Parent (Split-Path -Parent $PSScriptRoot)),
    [string]$VirtualRoot = $LibraryRoot,
    [ValidateSet('current', 'encoder', 'hall', 'pulse', 'sweep', 'sweep_motor',
                 'encoder_plant', 'hall_plant', 'pulse_plant', 'hook_replay', 'hook_replay_m1',
                 'motor_hook', 'motor_hook_unbound', 'port_abi')]
    [string[]]$Tests
)

$ErrorActionPreference = 'Stop'
$library = (Resolve-Path -LiteralPath $LibraryRoot).Path
$virtual = (Resolve-Path -LiteralPath $VirtualRoot).Path
$plantSources = Join-Path $virtual 'examples/host_sim'
$hasPlant = (Test-Path -LiteralPath (Join-Path $plantSources 'sim_pmsm.h')) -and
    (Test-Path -LiteralPath (Join-Path $plantSources 'sim_pmsm.c'))
if (!$Tests) {
    $Tests = @('current', 'encoder', 'hall', 'pulse', 'sweep', 'sweep_motor',
               'hook_replay', 'hook_replay_m1', 'motor_hook', 'motor_hook_unbound', 'port_abi')
    if ($hasPlant) { $Tests += @('encoder_plant', 'hall_plant', 'pulse_plant') }
}
if (($Tests -like '*_plant') -and !$hasPlant) {
    throw "Plant tests require sim_pmsm.h and sim_pmsm.c in $plantSources"
}

$output = Join-Path ([IO.Path]::GetTempPath()) ('mfoc-commissioning-' + [guid]::NewGuid())
New-Item -ItemType Directory -Path $output | Out-Null

$includes = @('.', 'include', 'math/include', 'control/include', 'core/include',
    'motor/include', 'position/include', 'port/include', 'identification/include',
    'commissioning/include') | ForEach-Object { "-I$(Join-Path $library $_)" }
$numericSources = @('math/src/mfoc_numeric.c', 'math/src/mfoc_angle.c',
                    'math/src/mfoc_trig.c')
$dependencies = @{
    hall = @('position/src/mfoc_hall.c') + $numericSources
    pulse = @('math/src/mfoc_numeric.c')
    encoder_plant = @('position/src/mfoc_encoder.c') + $numericSources
    hall_plant = @('position/src/mfoc_hall.c', 'core/src/mfoc_core.c',
                   'control/src/mfoc_pi.c', 'control/src/mfoc_modulation.c',
                   'math/src/mfoc_transform.c', 'math/src/mfoc_math.c') + $numericSources
    pulse_plant = @('commissioning/src/mfoc_comm_current.c', 'math/src/mfoc_numeric.c')
}

foreach ($test in $Tests) {
    if ($test -in @('motor_hook', 'motor_hook_unbound')) {
        & (Join-Path $PSScriptRoot 'run_motor_hook.ps1') -LibraryRoot $library -Tests $test
        continue
    }
    if ($test -eq 'port_abi') {
        & (Join-Path $PSScriptRoot 'check_port_abi.ps1') -LibraryRoot $library
        continue
    }
    if ($test -eq 'sweep_motor') {
        $coreScript = Join-Path $library 'tests/scripts/run_core_tests.ps1'
        $coreArguments = @{
            Tests = 'sweep_motor'
            FixtureGroup = 'commissioning'
            FixtureRoot = (Split-Path -Parent $PSScriptRoot)
            Backend = 1
            Hfi = 0
            Position = 1
            ExtraArguments = @('-std=c11', '-DMFOC_COMMISSIONING_ENABLE=1',
                "-I$library/commissioning/include",
                "$library/commissioning/src/mfoc_comm_sweep.c")
        }
        foreach ($delay in @(0, 1)) {
            Write-Output "sweep_motor / preload=$delay"
            & $coreScript @coreArguments -PwmPreloadDelay:($delay -eq 1)
        }
        continue
    }
    $fixture = $test -replace '^hook_replay_m1$', 'hook_replay'
    $case = if ($fixture -eq 'hook_replay') { 'pulse' } else { $test }
    $module = $case -replace '_plant$', ''
    $sources = @((Join-Path $PSScriptRoot "${fixture}_test.c"),
                 (Join-Path $library "commissioning/src/mfoc_comm_$module.c"))
    $sources += $dependencies[$case] | ForEach-Object {
        if ($_) { Join-Path $library $_ }
    }
    $caseIncludes = $includes
    if ($fixture -eq 'hook_replay') {
        $caseIncludes += "-DMFOC_MOTOR_SW_OVERCURRENT_ENABLE=$([int]($test -eq 'hook_replay_m1'))"
    }
    if ($test -like '*_plant') {
        $sources += Join-Path $plantSources 'sim_pmsm.c'
        $caseIncludes += "-I$plantSources"
    }
    $delays = if ($module -eq 'pulse' -or $test -eq 'hall_plant') {
        @(0, 1)
    } else { @(0) }
    foreach ($numeric in @('FLOAT', 'FIXED')) {
        foreach ($delay in $delays) {
            $name = "$test-$numeric-preload-$delay"
            $exe = Join-Path $output "$name.exe"
            & gcc -std=c11 -O2 -Wall -Wextra -Werror -ffp-contract=off @caseIncludes `
                -DMFOC_COMMISSIONING_ENABLE=1 "-DMFOC_NUMERIC_$numeric=1" `
                "-DMFOC_PWM_PRELOAD_DELAY=$delay" @sources -lm -o $exe
            if ($LASTEXITCODE -ne 0) { throw "Build failed: $name" }
            & $exe
            if ($LASTEXITCODE -ne 0) { throw "Test failed: $name" }
            Write-Output "$name passed"
        }
    }
}
Write-Output "Commissioning test artifacts: $output"
