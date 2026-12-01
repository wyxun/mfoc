$ErrorActionPreference = 'Stop'
$testsRoot = Split-Path -Parent $PSScriptRoot
$library = Split-Path -Parent $testsRoot
$referenceConfig = (Join-Path $library 'tests/motor/motor_2804_test.h').Replace('\', '/')
$output = Join-Path ([IO.Path]::GetTempPath()) ('mfoc-flux-' + [guid]::NewGuid())
New-Item -ItemType Directory -Path $output | Out-Null
$base = @(Get-ChildItem "$library/math/src/*.c", "$library/control/src/*.c" |
    ForEach-Object { $_.FullName })
$sources = $base + @(
    "$library/position/src/mfoc_flux.c", "$library/position/src/mfoc_smo.c",
    "$library/position/src/mfoc_hfi.c",
    "$library/motor/src/mfoc_feedback.c")
foreach ($numeric in @('FLOAT', 'FIXED')) {
    $algorithm = Join-Path $output "algorithm-$numeric.exe"
    & gcc -std=gnu11 -O2 -Wall -Wextra -Werror -ffp-contract=off `
        "-DMFOC_NUMERIC_$numeric=1" -DMFOC_TRIG_BACKEND=1 `
        "-I$library" "-I$library/math/include" `
        "-I$library/control/include" `
        "-I$library/motor/include" "-I$library/position/include" `
        "$testsRoot/position/flux_algorithm_test.c" `
        "$library/position/src/mfoc_flux.c" `
        @base -lm -o $algorithm
    if ($LASTEXITCODE -ne 0) { throw "Flux algorithm build failed: $numeric" }
    & $algorithm
    if ($LASTEXITCODE -ne 0) { throw "Flux algorithm test failed: $numeric" }
    $leaf = Join-Path $output "identification-$numeric.exe"
    & gcc -std=gnu11 -O2 -Wall -Wextra -Werror -ffp-contract=off `
        "-DMFOC_NUMERIC_$numeric=1" -DMFOC_TRIG_BACKEND=1 `
        "-I$library" "-I$library/include" "-I$library/math/include" `
        "-I$library/control/include" `
        "-I$library/motor/include" "-I$library/identification/include" `
        "$testsRoot/identification/identification_flux_test.c" `
        "$library/identification/src/mfoc_identification_flux.c" `
        @base -lm -o $leaf
    if ($LASTEXITCODE -ne 0) { throw "Flux identification build failed: $numeric" }
    & $leaf
    if ($LASTEXITCODE -ne 0) { throw "Flux identification failed: $numeric" }
    foreach ($profile in @(@(0, 0, 0, 4), @(1, 1, 0, 1), @(0, 1, 1, 4))) {
        $encoder, $smo, $hfi, $backend = $profile
        $exe = Join-Path $output "$numeric-$encoder-$smo-$hfi-$backend.exe"
        & gcc -std=gnu11 -O2 -Wall -Wextra -Werror -ffp-contract=off `
            "-DMFOC_NUMERIC_$numeric=1" -DMFOC_TRIG_BACKEND=1 `
            "-DMFOC_MOTOR_CONFIG=<$referenceConfig>" `
            -DMFOC_FEEDBACK_ENABLE_FLUX=1 `
            "-DMFOC_FEEDBACK_ENABLE_POSITION=$encoder" `
            "-DMFOC_FEEDBACK_ENABLE_SMO=$smo" `
            "-DMFOC_FEEDBACK_ENABLE_HFI=$hfi" `
            "-DMFOC_FEEDBACK_BACKEND=$backend" `
            "-I$library" "-I$library/include" "-I$library/math/include" `
            "-I$library/control/include" `
            "-I$library/core/include" "-I$library/motor/include" `
            "-I$library/position/include" "-I$library/port/include" `
            "$testsRoot/position/flux_test.c" @sources -lm -o $exe
        if ($LASTEXITCODE -ne 0) { throw "Flux build failed: $numeric" }
        & $exe
        if ($LASTEXITCODE -ne 0) { throw "Flux test failed: $numeric" }
        Write-Output "$numeric Flux profile $profile passed"
    }
}
