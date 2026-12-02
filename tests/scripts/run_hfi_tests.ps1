$ErrorActionPreference = 'Stop'
$testsRoot = Split-Path -Parent $PSScriptRoot
$library = Split-Path -Parent $testsRoot
$output = Join-Path ([IO.Path]::GetTempPath()) ('mfoc-hfi-' + [guid]::NewGuid())
New-Item -ItemType Directory -Path $output | Out-Null
$sources = @(Get-ChildItem "$library/math/src/*.c", "$library/control/src/*.c",
    "$library/core/src/*.c" |
    ForEach-Object { $_.FullName }) + @(
    "$library/position/src/mfoc_hfi.c", "$library/motor/src/mfoc_feedback.c")
$alternateConfig = (Join-Path $testsRoot 'motor/motor_config_test.h').Replace('\', '/')
foreach ($numeric in @('FLOAT', 'FIXED')) {
    foreach ($case in @(@(0, 0, 0, 'algorithm'), @(1, 0, 0, 'algorithm'),
        @(0, 1, 0, 'algorithm'), @(0, 0, 1, 'preload'),
        @(1, 0, 1, 'preload'), @(1, 0, 0, 'preload'))) {
        $polarity, $alternate, $preload, $kind = $case
        $exe = Join-Path $output "$kind-$numeric-$polarity-$alternate-$preload.exe"
        $profileFlags = @()
        if ($alternate) {
            $profileFlags = @("-DMFOC_MOTOR_CONFIG=<$alternateConfig>",
                '-DMFOC_TEST_ALTERNATE_MOTOR=1')
        }
        & gcc -std=gnu11 -O2 -Wall -Wextra -Werror -ffp-contract=off `
            "-DMFOC_NUMERIC_$numeric=1" -DMFOC_TRIG_BACKEND=1 `
            "-DMFOC_PWM_PRELOAD_DELAY=$preload" `
            "-DMFOC_HFI_ENABLE_POLARITY=$polarity" @profileFlags `
            "-I$library" "-I$library/include" "-I$library/math/include" `
            "-I$library/control/include" `
            "-I$library/position/include" `
            "$testsRoot/position/hfi_${kind}_test.c" `
            "$library/position/src/mfoc_hfi.c" `
            @(Get-ChildItem "$library/math/src/*.c", "$library/control/src/*.c" | `
                ForEach-Object { $_.FullName }) -lm -o $exe
        if ($LASTEXITCODE -ne 0) { throw "HFI $kind build failed" }
        & $exe
        if ($LASTEXITCODE -ne 0) { throw "HFI $kind test failed" }
        Write-Output "$numeric HFI $kind polarity=$polarity alternate=$alternate preload=$preload passed"
    }
    $exe = Join-Path $output "$numeric.exe"
    & gcc -std=gnu11 -O2 -Wall -Wextra -Werror -ffp-contract=off `
        "-DMFOC_NUMERIC_$numeric=1" -DMFOC_TRIG_BACKEND=1 `
        -DMFOC_FEEDBACK_ENABLE_POSITION=1 -DMFOC_FEEDBACK_ENABLE_SMO=0 `
        -DMFOC_FEEDBACK_ENABLE_FLUX=0 `
        -DMFOC_FEEDBACK_ENABLE_HFI=1 -DMFOC_FEEDBACK_BACKEND=3 `
        "-I$library" "-I$library/include" "-I$library/math/include" `
        "-I$library/control/include" `
        "-I$library/core/include" `
        "-I$library/motor/include" "-I$library/position/include" `
        "-I$library/port/include" "$testsRoot/position/hfi_channel_test.c" `
        @sources -lm -o $exe
    if ($LASTEXITCODE -ne 0) { throw "HFI channel build failed: $numeric" }
    & $exe
    if ($LASTEXITCODE -ne 0) { throw "HFI channel test failed: $numeric" }
    Write-Output "$numeric HFI channel passed"
    foreach ($backend in @(1, 2)) {
        $exe = Join-Path $output "shadow-$numeric-$backend.exe"
        & gcc -std=gnu11 -O2 -Wall -Wextra -Werror -ffp-contract=off `
            "-DMFOC_NUMERIC_$numeric=1" -DMFOC_TRIG_BACKEND=1 `
            -DMFOC_FEEDBACK_ENABLE_POSITION=1 -DMFOC_FEEDBACK_ENABLE_SMO=1 `
            -DMFOC_FEEDBACK_ENABLE_FLUX=0 `
            -DMFOC_FEEDBACK_ENABLE_HFI=1 "-DMFOC_FEEDBACK_BACKEND=$backend" `
            "-I$library" "-I$library/include" "-I$library/math/include" `
            "-I$library/control/include" `
            "-I$library/core/include" "-I$library/motor/include" `
            "-I$library/position/include" "-I$library/port/include" `
            "$testsRoot/position/smo_feedback_test.c" @sources `
            "$library/position/src/mfoc_smo.c" -lm -o $exe
        if ($LASTEXITCODE -ne 0) { throw 'HFI shadow build failed' }
        & $exe
        if ($LASTEXITCODE -ne 0) { throw 'HFI shadow test failed' }
    }
}

foreach ($backend in @(1, 3)) {
    & (Join-Path $PSScriptRoot 'run_core_tests.ps1') -Tests hfi_permission `
        -Backend $backend -Hfi 1 -Identify 1
}
