param([string]$LibraryRoot = (Split-Path -Parent (Split-Path -Parent $PSScriptRoot)))

$ErrorActionPreference = 'Stop'
$library = (Resolve-Path -LiteralPath $LibraryRoot).Path.Replace('\', '/')
$client = (Join-Path $PSScriptRoot 'make_consumer.c').Replace('\', '/')
$make = Get-Command mingw32-make, make -CommandType Application `
    -ErrorAction SilentlyContinue | Select-Object -First 1
if (!$make) { throw 'GNU Make is required.' }
$base = (Join-Path ([IO.Path]::GetTempPath()) ('mfoc-make-' + [guid]::NewGuid())).
    Replace('\', '/')
New-Item -ItemType Directory -Path $base | Out-Null
$fixture = "$base/consumer.mk"
@'
include $(MFOC_ROOT)/mfoc.mk

objects := $(addprefix $(OUT)/,$(notdir $(MFOC_SOURCES:.c=.o)))
vpath %.c $(sort $(dir $(MFOC_SOURCES)))

flags = -std=c11 -O2 -Wall -Wextra $(if $(filter 1,$(NEGATIVE_PROBE)),,-Werror) \
    -ffp-contract=off \
    -DMFOC_NUMERIC_$(NUMERIC)=1 -DMFOC_FEEDBACK_BACKEND=MFOC_FEEDBACK_NONE \
    -DMFOC_FEEDBACK_ENABLE_POSITION=0 -DMFOC_FEEDBACK_ENABLE_FLUX=0 \
    $(CPPFLAGS) $(MFOC_INCLUDES) \
    $(if $(PROJECT_HEADER),"-DMFOC_PROJECT_CONFIG=<$(PROJECT_HEADER)>")

$(OUT)/consumer.exe: $(OUT)/client.o $(OUT)/port.o $(objects)
	$(CC) $^ -lm -o "$@"

$(OUT)/client.o: $(CLIENT)
	$(CC) $(flags) -DEXPECT_COMMISSIONING=$(EXPECT_COMMISSIONING) -c "$<" -o "$@"

$(OUT)/port.o: $(MFOC_ROOT)/tests/motor/motor_port_fake.c
	$(CC) $(flags) -DMFOC_TEST_REAL_FEEDBACK=1 -c "$<" -o "$@"

$(OUT)/%.o: %.c
	$(CC) $(flags) -c "$<" -o "$@"
'@ | Set-Content -LiteralPath $fixture -Encoding ascii

$expectedObjects = @('current', 'encoder', 'hall', 'pulse', 'sweep') |
    ForEach-Object { "mfoc_comm_$_.o" }
$makeArgs = @('-s', '-j4', '-f', $fixture, "MFOC_ROOT=$library",
              "CLIENT=$client", 'CC=gcc')

function Test-MakeConfig {
    param([string]$Name, [string]$Selection, [string[]]$Options,
          [string]$ExpectedError, [string]$Numeric = 'FLOAT')
    $out = "$base/$Name"
    New-Item -ItemType Directory -Path $out | Out-Null
    $artifact = if ($ExpectedError) { "$out/client.o" } else { "$out/consumer.exe" }
    $enabled = $Selection -eq '1'
    if ($Selection -ne 'default') { $Options += "MFOC_COMMISSIONING_ENABLE=$Selection" }
    $PSNativeCommandUseErrorActionPreference = $false
    $ErrorActionPreference = 'Continue'
    $log = & $make.Source @makeArgs "OUT=$out" "NUMERIC=$Numeric" `
        "NEGATIVE_PROBE=$([int][bool]$ExpectedError)" `
        "EXPECT_COMMISSIONING=$([int]$enabled)" `
        @Options $artifact 2>&1
    $status = $LASTEXITCODE
    $artifactExists = Test-Path -LiteralPath $artifact
    if ($ExpectedError) {
        if ($status -eq 0 -or $artifactExists -or ($log -join "`n") -notmatch $ExpectedError) {
            $log | Write-Output
            throw "$Name did not report the expected configuration error."
        }
        $log | Select-String -Pattern $ExpectedError | Select-Object -First 1 |
            ForEach-Object { Write-Output "$Name rejected: $($_.Line)" }
        return
    }
    if ($status -ne 0 -or !$artifactExists) {
        $log | Write-Output
        throw "$Name did not build the consumer."
    }
    & $artifact
    if ($LASTEXITCODE -ne 0) { throw "Consumer failed: $Name" }

    $objects = @(Get-ChildItem -LiteralPath $out -Filter 'mfoc_comm_*.o')
    $binarySymbols = @(nm --defined-only $artifact)
    if ($LASTEXITCODE -ne 0) { throw "Cannot read symbols: $artifact" }
    $diagnostics = @($binarySymbols | Where-Object { $_ -match '\s_?mfoc_comm_' })
    if ($enabled) {
        if (($objects.Name | Sort-Object) -join ',' -ne ($expectedObjects -join ',')) {
            throw "Wrong commissioning objects: $($objects.Name -join ', ')"
        }
        foreach ($function in @('CurrentCheck', 'EncoderBegin', 'HallBegin',
                                 'PulseBegin', 'SweepReference')) {
            if (!($diagnostics -match "\s_?mfoc_comm_${function}(?:_|$)")) {
                throw "Missing linked diagnostic: $function"
            }
        }
    } elseif ($objects.Count -ne 0 -or $diagnostics.Count -ne 0) {
        throw "$Name compiled $($objects.Count) commissioning objects"
    }
    Write-Output "$Name linked and ran with $($objects.Count) commissioning objects"
}

$priorFeature = $env:MFOC_COMMISSIONING_ENABLE
try {
    Remove-Item Env:MFOC_COMMISSIONING_ENABLE -ErrorAction SilentlyContinue
    foreach ($numeric in @('FLOAT', 'FIXED')) {
        foreach ($selection in @('default', '0', '1')) {
            Test-MakeConfig "$numeric-$selection" $selection -Numeric $numeric
        }
    }

    $conflict = 'mfoc_config\.h:\d+:\d+: error:.*MFOC_COMMISSIONING_ENABLE conflicts'
    foreach ($value in @(0, 1)) {
        "#define MFOC_COMMISSIONING_ENABLE $value" |
            Set-Content -LiteralPath "$base/project-$value.h" -Encoding ascii
    }
    foreach ($value in @(0, 1)) {
        $opposite = 1 - $value
        Test-MakeConfig "header-match-$value" $value @("PROJECT_HEADER=$base/project-$value.h")
        Test-MakeConfig "define-match-$value" $value @("CPPFLAGS=-DMFOC_COMMISSIONING_ENABLE=$value")
        Test-MakeConfig "header-conflict-$value" $value `
            @("PROJECT_HEADER=$base/project-$opposite.h") $conflict
        Test-MakeConfig "define-conflict-$value" $value `
            @("CPPFLAGS=-DMFOC_COMMISSIONING_ENABLE=$opposite") $conflict
    }
    $invalid = '\.mk:\d+:\s+\*\*\* .*MFOC_COMMISSIONING_ENABLE must be 0 or 1'
    Test-MakeConfig invalid-value '2' -ExpectedError $invalid
    Test-MakeConfig invalid-list '0 1' -ExpectedError $invalid
    Test-MakeConfig invalid-empty '' -ExpectedError $invalid
} finally {
    $env:MFOC_COMMISSIONING_ENABLE = $priorFeature
}
Write-Output "Make regression artifacts: $base"
