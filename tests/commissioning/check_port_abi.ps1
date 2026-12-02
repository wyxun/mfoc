param(
    [string]$LibraryRoot = (Split-Path -Parent (Split-Path -Parent $PSScriptRoot)),
    [switch]$Arm
)

$ErrorActionPreference = 'Stop'
$library = (Resolve-Path -LiteralPath $LibraryRoot).Path
$binding = Join-Path $PSScriptRoot 'static_port'
$output = Join-Path ([IO.Path]::GetTempPath()) ('mfoc-port-abi-' + [guid]::NewGuid())
New-Item -ItemType Directory -Path $output | Out-Null

$tool = if ($Arm) { 'clang' } else { 'gcc' }
$compiler = (Get-Command $tool -CommandType Application | Select-Object -First 1).Source
$tool = if ($Arm) { 'llvm-nm' } else { 'nm' }
$nm = (Get-Command $tool -CommandType Application | Select-Object -First 1).Source
$isElf = $Arm -or $IsLinux
$target = @()
$link = @('-Wl,--gc-sections')
$extension = if ($isElf) { 'elf' } else { 'exe' }
if ($Arm) {
    $target = @('--target=armv7em-none-eabi', '-mcpu=cortex-m4', '-mthumb',
                '-mfloat-abi=hard', '-mfpu=fpv4-sp-d16')
    $link = @('-fuse-ld=lld', '-nostdlib', '-Wl,-e,main,--gc-sections', '-lc')
}
$flags = $target + @('-std=c11', '-Os', '-Wall', '-Wextra', '-Werror',
    '-ffunction-sections', '-fdata-sections',
    '-DMFOC_FEEDBACK_BACKEND=MFOC_FEEDBACK_NONE',
    '-DMFOC_FEEDBACK_ENABLE_POSITION=0', '-DMFOC_FEEDBACK_ENABLE_FLUX=0')
$include = @('.', 'include', 'math/include', 'control/include', 'core/include',
    'motor/include', 'position/include', 'port/include', 'identification/include',
    'commissioning/include') | ForEach-Object { "-I$(Join-Path $library $_)" }

function Invoke-Compiler {
    param([string[]]$Arguments, [string]$Undefined = '')
    $ErrorActionPreference = 'Continue'
    $PSNativeCommandUseErrorActionPreference = $false
    $log = & $compiler @Arguments 2>&1
    $status = $LASTEXITCODE
    if ($Undefined) {
        if ($status -ne 0 -and ($log -join [Environment]::NewLine) -match "undefined[^\r\n]*$Undefined") {
            return
        }
    } elseif ($status -eq 0) {
        return
    }
    $log | Write-Output
    throw "Unexpected compiler or linker result: $($Arguments -join ' ')"
}

$provider = Join-Path $output 'provider.c'
@'
#include <mfoc_port_comm.h>
#include <mfoc_port.h>

mfoc_result_t mfoc_port_current(mfoc_uvw_t *current)
{
    *current = (mfoc_uvw_t){.qU = 17};
    return MFOC_RESULT_OK;
}

#if MFOC_COMMISSIONING_ENABLE
static mfoc_comm_pulse_t *active;
mfoc_comm_gate_t mfoc_port_commissioning_guard(const mfoc_motor_t *m)
{ return m ? MFOC_COMM_GATE_RESERVED : MFOC_COMM_GATE_FREE; }
mfoc_result_t mfoc_port_commissioning_claim(mfoc_motor_t *m, mfoc_comm_pulse_t *p)
{
    if (!m || !p) { return MFOC_RESULT_NULL; }
    active = p;
    return MFOC_RESULT_OK;
}
mfoc_comm_pulse_t *mfoc_port_commissioning_active(const mfoc_motor_t *m)
{ return m ? active : NULL; }
mfoc_comm_abort_t mfoc_port_commissioning_fault(const mfoc_motor_t *m)
{ return m ? MFOC_COMM_SAMPLE : MFOC_COMM_NO_ABORT; }
mfoc_result_t mfoc_port_commissioning_closed(mfoc_motor_t *m, mfoc_comm_abort_t reason,
                                             mfoc_result_t stop)
{
    (void)m;
    (void)reason;
    active = NULL;
    return stop;
}
#endif
'@ | Set-Content -LiteralPath $provider -Encoding ascii

$caller = Join-Path $output 'caller.c'
@'
#include <mfoc_port_comm.h>
#include <mfoc_port.h>

int main(void)
{
#if MFOC_COMMISSIONING_ENABLE
    static mfoc_motor_t motor;
    static mfoc_comm_pulse_t session;
    return !(mfoc_port_commissioning_guard(&motor) == MFOC_COMM_GATE_RESERVED &&
             mfoc_port_commissioning_claim(&motor, &session) == MFOC_RESULT_OK &&
             mfoc_port_commissioning_active(&motor) == &session &&
             mfoc_port_commissioning_fault(&motor) == MFOC_COMM_SAMPLE &&
             mfoc_port_commissioning_closed(&motor, MFOC_COMM_SAMPLE,
                                            MFOC_RESULT_IO) == MFOC_RESULT_IO &&
             mfoc_port_commissioning_active(&motor) == NULL);
#else
    mfoc_uvw_t current;
    return mfoc_port_current(&current) != MFOC_RESULT_OK || current.qU != 17;
#endif
}
'@ | Set-Content -LiteralPath $caller -Encoding ascii

$headers = [ordered]@{
    default_port = 'mfoc_port_comm.h'
    port_types = 'mfoc_port_comm_types.h'
    test_binding = 'mfoc_port_comm.h'
}
foreach ($kind in $headers.Keys) {
    @("#include <$($headers[$kind])>", 'int unused_port_header(void) { return 0; }') |
        Set-Content -LiteralPath (Join-Path $output "$kind.c") -Encoding ascii
}

$numericSource = Join-Path $library 'math/src/mfoc_numeric.c'
$profiles = @{}
foreach ($numeric in @('FLOAT', 'FIXED')) {
    foreach ($selection in @('default', '0', '1')) {
        $name = "$numeric-$selection"
        $options = $flags + "-DMFOC_NUMERIC_$numeric=1"
        if ($selection -ne 'default') {
            $options += "-DMFOC_COMMISSIONING_ENABLE=$selection"
        }
        $external = $options + @("-I$binding") + $include
        $members = @{ Provider = "$output/$name-provider.o"; Caller = "$output/$name-caller.o"
                      Numeric = "$output/$name-numeric.o"; PortHeaders = @{} }
        $profiles[$name] = $members
        Invoke-Compiler ($external + @('-c', $provider, '-o', $members.Provider))
        Invoke-Compiler ($external + @('-c', $caller, '-o', $members.Caller))
        Invoke-Compiler ($options + $include + @('-c', $numericSource, '-o', $members.Numeric))
        foreach ($kind in $headers.Keys) {
            $optionsForHeader = if ($kind -eq 'test_binding') { $external } else {
                $options + $include
            }
            $member = "$output/$name-$kind.o"
            Invoke-Compiler ($optionsForHeader + @('-c', "$output/$kind.c", '-o', $member))
            $members.PortHeaders[$kind] = $member
        }
        if ($selection -eq '1') {
            $symbols = (& $nm --defined-only $members.Provider) -join [Environment]::NewLine
            if ($LASTEXITCODE -ne 0) { throw "Cannot inspect $($members.Provider)" }
            $tag = if ($isElf) { '' } else {
                $number = if ($numeric -eq 'FLOAT') { 'f' } else { 'q' }
                "_mfoc_abi_v\d+_$($number)_\S+_c1_oc0"
            }
            foreach ($entry in 'guard', 'claim', 'active', 'fault', 'closed') {
                if ($symbols -notmatch "(?m)\s_?mfoc_port_commissioning_$entry$tag\r?$") {
                    throw "Missing external ABI spelling for $name mfoc_port_commissioning_$entry"
                }
            }
        }
        Write-Output "$($name): three independent public Port headers compiled"
    }
}

function Link-Port {
    param([string]$Caller, [string]$Provider, [string]$Expected = '',
          [string]$UnusedHeader = '')
    $name = "$Caller--$Provider"
    if ($UnusedHeader) { $name += '--' + [IO.Path]::GetFileNameWithoutExtension($UnusedHeader) }
    $exe = Join-Path $output "$name.$extension"
    $objectFiles = @($profiles[$Caller].Caller, $profiles[$Provider].Provider,
                     $profiles[$Provider].Numeric)
    if ($UnusedHeader) { $objectFiles += $UnusedHeader }
    Invoke-Compiler ($target + $objectFiles + $link + @('-o', $exe)) $Expected
    if ($Expected) {
        Write-Output "Rejected Port ABI mismatch $name"
        return
    }
    if (!$Arm) {
        & $exe
        if ($LASTEXITCODE -ne 0) { throw "Port ABI executable failed: $name" }
    }
    if ($isElf -and $UnusedHeader) {
        $symbols = (& $nm --defined-only $exe) -join [Environment]::NewLine
        if ($LASTEXITCODE -ne 0 -or $symbols -match '\bunused_port_header\b') {
            throw "Expected section GC to remove the unused function in $name"
        }
    }
}

foreach ($name in $profiles.Keys) { Link-Port $name $name }
foreach ($numeric in 'FLOAT', 'FIXED') {
    Link-Port "$numeric-default" "$numeric-0"
    Link-Port "$numeric-0" "$numeric-default"
    $on = if ($isElf) { 'mfoc_abi_v\d+_\S+_c1_' } else {
        'mfoc_port_commissioning_\w+_mfoc_abi_v\d+_\S+_c1_'
    }
    $off = if ($isElf) { 'mfoc_abi_v\d+_\S+_c0_' } else {
        'mfoc_port_current_mfoc_abi_v\d+_\S+_c0_'
    }
    Link-Port "$numeric-1" "$numeric-0" $on
    # Disabled callers can cross only the ordinary Port boundary.
    Link-Port "$numeric-0" "$numeric-1" $off
}

foreach ($selection in '0', '1') {
    $tag = if ($isElf) { 'mfoc_abi_v\d+_' } elseif ($selection -eq '1') {
        'mfoc_port_commissioning_\w+_mfoc_abi_v\d+_'
    } else {
        'mfoc_port_current_mfoc_abi_v\d+_'
    }
    Link-Port "FLOAT-$selection" "FIXED-$selection" "$($tag)f_"
    Link-Port "FIXED-$selection" "FLOAT-$selection" "$($tag)q_"
}

if ($isElf) {
    foreach ($kind in $headers.Keys) {
        foreach ($selection in 'default', '0', '1') {
            $island = $profiles["FLOAT-$selection"].PortHeaders[$kind]
            $compatible = if ($selection -eq 'default') { 'FLOAT-0' } else {
                "FLOAT-$selection"
            }
            Link-Port $compatible $compatible -UnusedHeader $island

            $opposite = if ($selection -eq '1') { 'FLOAT-0' } else { 'FLOAT-1' }
            $bit = [int]($selection -eq '1')
            Link-Port $opposite $opposite "mfoc_abi_v\d+_\S+_c$($bit)_" $island
        }
        $island = $profiles['FIXED-1'].PortHeaders[$kind]
        Link-Port 'FLOAT-1' 'FLOAT-1' 'mfoc_abi_v\d+_q_' $island
    }
}
Write-Output "Port ABI outputs: $output"`n