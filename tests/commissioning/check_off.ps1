param(
    [string]$BeforeRoot,
    [string]$AfterRoot
)

$ErrorActionPreference = 'Stop'
if (!$BeforeRoot -or !$AfterRoot) {
    throw 'Specify -BeforeRoot (O+M before the hook) and -AfterRoot (same baseline with the hook).'
}
$before = (Resolve-Path -LiteralPath $BeforeRoot).Path
$after = (Resolve-Path -LiteralPath $AfterRoot).Path
if ($before -eq $after) { throw 'Use distinct before and after checkouts.' }

function Show-Checkout {
    param([string]$Label, [string]$Root)
    $sha = git -C $Root rev-parse --verify HEAD
    if ($LASTEXITCODE -ne 0) { throw "Cannot resolve Git HEAD at $Root" }
    $changes = git -C $Root status --short
    if ($LASTEXITCODE -ne 0) { throw "Cannot read Git status at $Root" }
    $state = if ($changes) { 'working tree changes included' } else { 'clean' }
    Write-Output "$Label HEAD $sha ($state) at $Root"
}
Show-Checkout 'Before' $before
Show-Checkout 'After' $after
& clang --version | Select-Object -First 1
if ($LASTEXITCODE -ne 0) { throw 'Cannot identify Clang.' }

$output = Join-Path ([IO.Path]::GetTempPath()) ('mfoc-commissioning-off-' + [guid]::NewGuid())
New-Item -ItemType Directory -Path $output | Out-Null
$layoutSource = Join-Path $output 'motor_layout.c'
@'
#include "mfoc_motor.h"
const unsigned char motor_size[sizeof(mfoc_motor_t)] = {0};
'@ | Set-Content -LiteralPath $layoutSource -Encoding ascii

function Measure-OffBuild {
    param([string]$Root, [string]$Label, [string]$Numeric, [int]$Delay)
    $includes = @('.', 'include', 'math/include', 'control/include', 'core/include',
        'motor/include', 'position/include', 'port/include', 'identification/include',
        'commissioning/include') | ForEach-Object { "-I$(Join-Path $Root $_)" }
    $flags = @('--target=armv7em-none-eabi', '-mcpu=cortex-m4', '-mthumb',
        '-mfloat-abi=hard', '-mfpu=fpv4-sp-d16', '-std=c11', '-Os', '-Wall', '-Wextra',
        '-Werror', '-ffp-contract=off', '-ffunction-sections', '-fdata-sections',
        '-fstack-usage',
        '-DMFOC_COMMISSIONING_ENABLE=0', "-DMFOC_NUMERIC_$Numeric=1",
        "-DMFOC_PWM_PRELOAD_DELAY=$Delay")
    $stem = Join-Path $output "$Label-$Numeric-preload-$Delay"
    $motor = "$stem-motor.o"
    $layout = "$stem-layout.o"
    $bytes = "$stem-Step.bin"
    $section = '.text.mfoc_motor_Step'

    & clang @flags @includes -c (Join-Path $Root 'motor/src/mfoc_motor.c') -o $motor
    if ($LASTEXITCODE -ne 0) { throw "Motor compile failed: $stem" }
    & clang @flags @includes -c $layoutSource -o $layout
    if ($LASTEXITCODE -ne 0) { throw "Motor layout compile failed: $stem" }
    & llvm-objcopy "--dump-section=$section=$bytes" $motor
    if ($LASTEXITCODE -ne 0) { throw "Step extraction failed: $stem" }
    $disassembly = & llvm-objdump -dr --disassemble-symbols=mfoc_motor_Step $motor
    if ($LASTEXITCODE -ne 0 -or !($disassembly -match '<mfoc_motor_Step>:')) {
        throw "Step relocation read failed: $stem"
    }
    $records = $disassembly | Where-Object { $_ -match '^\s*[0-9a-f]+:\s+R_ARM_' }
    $records | Set-Content -LiteralPath "$stem-relocations.txt"

    $symbols = & llvm-nm --format=posix --radix=d $layout
    if ($LASTEXITCODE -ne 0) { throw "Motor layout symbol read failed: $stem" }
    $sizeSymbol = $symbols | Where-Object { $_ -match '^motor_size\s' }
    if (!$sizeSymbol) { throw "Motor layout symbol missing: $stem" }
    # Exclude source locations, which differ between checkouts.
    $stacks = @(Get-Content -LiteralPath "$stem-motor.su" | ForEach-Object {
        if ($_ -notmatch '^.*:([^:\t]+\t[0-9]+\t[^\t]+)$') {
            throw "Unrecognized Clang stack record: $_"
        }
        $Matches[1]
    } | Sort-Object)
    $stepStack = @($stacks | Where-Object { $_ -match '^mfoc_motor_Step\t' })
    if ($stepStack.Count -ne 1) { throw "Expected one Step stack record: $stem" }
    $stepFields = $stepStack[0] -split '\t'
    $stacks | Set-Content -LiteralPath "$stem-stack.txt"
    [pscustomobject]@{
        MotorSize = [int](($sizeSymbol -split '\s+')[3])
        StepSize = (Get-Item -LiteralPath $bytes).Length
        Hash = (Get-FileHash -LiteralPath $bytes).Hash
        Relocations = $records -join "`n"
        StackUsage = $stacks -join "`n"
        StackRecords = $stacks.Count
        StepStack = $stepFields[1]
        StepStackKind = $stepFields[2]
    }
}

Write-Output "Cortex-M4 comparison artifacts: $output"
Write-Output 'Stack scope is every Clang .su function record in the Motor translation unit.'
foreach ($numeric in @('FLOAT', 'FIXED')) {
    foreach ($delay in @(0, 1)) {
        $a = Measure-OffBuild $before 'before' $numeric $delay
        $b = Measure-OffBuild $after 'after' $numeric $delay
        $differences = @()
        if ($a.MotorSize -ne $b.MotorSize) {
            $differences += "Motor size $($a.MotorSize) -> $($b.MotorSize)"
        }
        if ($a.Hash -cne $b.Hash) { $differences += 'Step machine code' }
        if ($a.Relocations -cne $b.Relocations) { $differences += 'Step relocations' }
        if ($a.StackUsage -cne $b.StackUsage) { $differences += 'Motor TU stack usage' }
        if ($differences) {
            throw "OFF difference for $numeric / preload=$delay ($($differences -join ', '))."
        }
        Write-Output ("$numeric / preload=$delay matches. Motor $($a.MotorSize) B, " +
            "Step $($a.StepSize) B, SHA-256 $($a.Hash)")
        Write-Output ("Step frame $($a.StepStack) B ($($a.StepStackKind)), " +
            "$($a.StackRecords) Motor stack records match.")
    }
}
