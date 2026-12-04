[CmdletBinding()]
param(
    [string]$ArmBin = 'D:/STM32CubeCLT/GNU-tools-for-STM32/bin',
    [string]$HostBin = 'D:/STM32CubeCLT/mingw64/bin',
    [string]$CodeFolder = ''
)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
$flight = (Resolve-Path -LiteralPath (Join-Path $root '../Flight')).Path
if (-not $CodeFolder) { $CodeFolder = Join-Path $root 'work/mbd_codegen/arm_stm32' }
$code = (Resolve-Path -LiteralPath $CodeFolder).Path
$arm = Join-Path $ArmBin 'arm-none-eabi-gcc.exe'
$hostGcc = Join-Path $HostBin 'gcc.exe'
foreach ($exe in @($arm, $hostGcc)) {
    if (-not (Test-Path -LiteralPath $exe -PathType Leaf)) { throw "Compiler missing: $exe" }
}
$manifest = Get-Content -LiteralPath (Join-Path $root 'script/codegen/firmware/ports.json') -Raw | ConvertFrom-Json
$models = @($manifest.ports | ForEach-Object { $_.models }) + @($manifest.supportModels) + @($manifest.entryModels)
$generated = foreach ($model in $models) {
    $directory = Join-Path $code ($model + '_ert_rtw')
    if (-not (Test-Path -LiteralPath (Join-Path $directory ($model + '.c')))) {
        throw "Generated ERT source missing: $model"
    }
    $directory
}
$referenceRoot = Join-Path $code 'slprj/ert'
$referenceDirectories = @()
if (Test-Path -LiteralPath $referenceRoot) {
    $referenceDirectories = @(Get-ChildItem -LiteralPath $referenceRoot -Recurse -Directory |
        Select-Object -ExpandProperty FullName)
    $generated += $referenceDirectories
}
$verification = Join-Path $code 'verification'
New-Item -ItemType Directory -Force -Path $verification | Out-Null
$armFlags = @('-std=c11','-O2','-mcpu=cortex-m7','-mthumb','-mfpu=fpv5-d16','-mfloat-abi=hard')
$armUnitCount = 0
foreach ($directory in $generated) {
    $headers = @($directory) + $referenceDirectories
    $include = $headers | ForEach-Object { '-I' + $_ }
    foreach ($file in Get-ChildItem -LiteralPath $directory -File -Filter '*.c') {
        if ($file.Name -eq 'ert_main.c') { continue }
        $relative = [IO.Path]::GetRelativePath($code, $file.FullName)
        $object = Join-Path $verification (($relative -replace '[^A-Za-z0-9_]', '_') + '.o')
        & $arm @armFlags @include -c $file.FullName -o $object
        if ($LASTEXITCODE) { throw "Cortex-M7 compile failed: $relative" }
        ++$armUnitCount
    }
}

$adrcDir = Join-Path $flight 'middleware/model/control/inner_loop/quad_x4/attitude_rate_control'
$adrcInner = Split-Path -Parent $adrcDir
$fixture = Join-Path $root 'tests/mbd/rate_adrc_parity.c'
$bundle = Join-Path $code 'flight_ports/rate_adrc'
$adapter = Join-Path $bundle 'rate_adrc.c'
$reference = Join-Path $adrcDir 'rate_adrc.c'
$armAdapter = Join-Path $verification 'rate_adrc_generated_arm.o'
if (-not (Test-Path -LiteralPath $adapter)) { throw 'Generate the Rate ADRC port bundle first' }
& $arm @armFlags "-I$bundle" "-I$adrcInner" -c $adapter -o $armAdapter
if ($LASTEXITCODE) { throw 'Cortex-M7 compile of Flight RateAdrc port adapter failed' }

$refObject = Join-Path $verification 'rate_adrc_reference.o'
$probe = Join-Path $verification 'rate_adrc_parity.exe'
$hostFlags = @('-std=c11','-O2','-ffp-contract=off')
& $hostGcc @hostFlags -Drate_adrc_torque=flight_reference_rate_adrc_torque -c $reference -o $refObject
if ($LASTEXITCODE) { throw 'Host compile of Flight reference ADRC failed' }
$adrcC = @(Get-ChildItem -LiteralPath $bundle -File -Filter '*.c' |
    Select-Object -ExpandProperty FullName)
& $hostGcc @hostFlags "-I$bundle" "-I$adrcInner" "-I$adrcDir" @adrcC $fixture $refObject -lm -o $probe
if ($LASTEXITCODE) { throw 'Host link of the ADRC parity probe failed' }
$parity = & $probe
if ($LASTEXITCODE) { throw 'Generated ADRC differs from Flight rate_adrc.c on the parity tape' }
$parity

# Compile the transport adapters against the same Flight headers as the owner tasks.
$contract = Join-Path $flight 'middleware/contracts'
$fms = Join-Path $flight 'middleware/model/fms'
$fmsQuad = Join-Path $fms 'quad_x4'
$control = Join-Path $flight 'middleware/model/control'
$inner = Join-Path $control 'inner_loop/quad_x4'
$fmsHeaders = @("-I$contract","-I$fms","-I$fmsQuad")
$controlHeaders = @("-I$contract","-I$control","-I$inner",("-I" + (Join-Path $inner 'attitude_rate_control')))
$landBundle = Join-Path $code 'flight_ports/land_detector'
$allocationBundle = Join-Path $code 'flight_ports/x4_allocation'

function Test-PortAdapter {
    param($Name,$Directory,$Adapter,$ReferenceFile,$ReferenceOptions,$Fixture,$Headers,$BuildOptions=@())
    $referenceObject = Join-Path $verification ($Name + '_reference.o')
    $adapterObject = Join-Path $verification ($Name + '_adapter_arm.o')
    $executable = Join-Path $verification ($Name + '_parity.exe')
    $adapterFile = Join-Path $Directory $Adapter
    & $hostGcc @hostFlags @Headers @BuildOptions @ReferenceOptions -c $ReferenceFile -o $referenceObject
    if ($LASTEXITCODE) { throw "Host compile failed for Flight reference $Name" }
    & $arm @armFlags @Headers @BuildOptions "-I$Directory" -c $adapterFile -o $adapterObject
    if ($LASTEXITCODE) { throw "Cortex-M7 compile failed for port adapter $Name" }
    $generatedFiles = @(Get-ChildItem -LiteralPath $Directory -Filter '*.c' -File |
        Select-Object -ExpandProperty FullName)
    & $hostGcc @hostFlags @Headers @BuildOptions "-I$Directory" @generatedFiles $Fixture $referenceObject -lm -o $executable
    if ($LASTEXITCODE) { throw "Host parity harness link failed for $Name" }
    $result = & $executable
    if ($LASTEXITCODE) { throw "Generated port parity failed for $Name" }
    $result
}

# Isolate the relevant owner routines from fms_safety.c. The other routines
# in that file depend on geofence, navigation and command publication.
$landReferenceC = Join-Path $verification 'flight_land_reference.c'
$landSource = Get-Content -LiteralPath (Join-Path $fmsQuad 'flight_safety/fms_safety.c') -Raw
$engineSource = Get-Content -LiteralPath (Join-Path $fmsQuad 'flight_state_machine/fms.c') -Raw
$motionTime = [regex]::Match($landSource, '(?m)^#define FMS_MOTION_TIME_CONSTANT_US[^\r\n]*')
if (-not $motionTime.Success) { throw 'Flight reference motion time constant not found' }
$parts = @('#include <math.h>','#include "flight_state_machine/fms_internal.h"',$motionTime.Value)
foreach ($entry in @(@('fms_finite',$engineSource), @('fms_motion_acceleration',$landSource),
      @('fms_land_dwell_us',$landSource), @('fms_land_tick',$landSource))) {
    $re = '(?ms)^[^\r\n]*(?<![A-Za-z0-9_])' + $entry[0] + '\s*\([^;]*?\)\s*\{.*?^\}'
    $match = [regex]::Match($entry[1], $re)
    if (-not $match.Success) { throw "Flight reference function not found: $($entry[0])" }
    $parts += $match.Value
}
$parts | Set-Content -LiteralPath $landReferenceC -Encoding utf8
$landReport = Test-PortAdapter -Name land_detector -Directory $landBundle -Adapter fms_land_tick.c `
    -ReferenceFile $landReferenceC -ReferenceOptions @('-Dfms_land_tick=flight_reference_land_tick') `
    -Fixture (Join-Path $root 'tests/mbd/land_detector_parity.c') -Headers $fmsHeaders
$landReport
$allocateDefines = @('-Dcontrol_inverse4=flight_reference_inverse4',
    '-Dcontrol_allocate=flight_reference_allocate','-Dcontrol_allocate_limited=flight_reference_allocate_limited',
    '-Dcontrol_allocate_from_previous=flight_reference_allocate_previous')
$allocationReport = Test-PortAdapter -Name x4_allocation -Directory $allocationBundle -Adapter control_allocation.c `
    -ReferenceFile (Join-Path $inner 'control_allocation/control_allocation.c') -ReferenceOptions $allocateDefines `
    -Fixture (Join-Path $root 'tests/mbd/x4_allocation_parity.c') -Headers $controlHeaders
$allocationReport

$authoritySource = Get-Content -LiteralPath (Join-Path $fmsQuad 'operator_authority/operator_authority.c') -Raw
$authorityFunction = [regex]::Match($authoritySource,'(?ms)^void fms_authority_update\([^;]*?\)\s*\{.*?^\}')
if (-not $authorityFunction.Success) { throw 'Flight authority reference function not found' }
$authorityReference = Join-Path $verification 'flight_authority_reference.c'
@('#include "flight_state_machine/fms_internal.h"', $authorityFunction.Value) |
    Set-Content -LiteralPath $authorityReference -Encoding utf8
$authorityOptions = @{
    Directory = Join-Path $code 'flight_ports/operator_authority'
    Adapter = 'fms_authority_update.c'
    ReferenceFile = $authorityReference
    ReferenceOptions = @('-Dfms_authority_update=flight_reference_authority_update')
    Fixture = Join-Path $root 'tests/mbd/operator_authority_parity.c'
    Headers = $fmsHeaders
}
$authorityReport = Test-PortAdapter -Name operator_authority @authorityOptions
$authorityBenchReport = Test-PortAdapter -Name operator_authority_bench @authorityOptions -BuildOptions @('-DFLIGHT_BENCH_CLOSED_LOOP')
$authorityReport
$authorityBenchReport

$failsafeReference = Join-Path $verification 'flight_failsafe_reference.c'
$failsafeParts = @('#include "flight_state_machine/fms_internal.h"')
foreach ($functionName in @('fms_nav_attitude_invalid','fms_first_reference_pending','fms_failsafe_update')) {
    $failsafePattern = '(?ms)^(?:static uint8_t|void) ' + $functionName + '\([^;]*?\)\s*\{.*?^\}'
    $definition = [regex]::Match($authoritySource,$failsafePattern)
    if (-not $definition.Success) { throw "Flight reference function not found: $functionName" }
    $failsafeParts += $definition.Value
}
$failsafeParts | Set-Content -LiteralPath $failsafeReference -Encoding utf8
$failsafeOptions = @{
    Directory = Join-Path $code 'flight_ports/failsafe'
    Adapter = 'fms_failsafe_update.c'
    ReferenceFile = $failsafeReference
    ReferenceOptions = @('-Dfms_failsafe_update=flight_reference_failsafe_update')
    Fixture = Join-Path $root 'tests/mbd/failsafe_parity.c'
    Headers = $fmsHeaders
}
$failsafeReport = Test-PortAdapter -Name failsafe @failsafeOptions
$failsafeReport

$referenceOptions = @{
    Directory = Join-Path $code 'flight_ports/control_reference'
    Adapter = 'control_reference.c'
    ReferenceFile = Join-Path $control 'outer_loop/quad_x4/position_tracking/control_reference.c'
    ReferenceOptions = @('-Dcontrol_reference_grid=flight_reference_grid',
        '-Dcontrol_reference_locate_segment=flight_reference_locate',
        '-Dcontrol_sample_reference=flight_reference_sample',
        '-Dcontrol_sample_reference_on_grid=flight_reference_sample_grid',
        '-Dcontrol_reference_hermite_coefficients=flight_reference_coefficients',
        '-Dcontrol_reference_convert_local_time=flight_reference_convert',
        '-Dcontrol_reference_convert_local_time_ex=flight_reference_convert_ex',
        '-Dcontrol_reference_time_within_gamma2=flight_reference_gamma2')
    Fixture = Join-Path $root 'tests/mbd/control_reference_parity.c'
    Headers = $controlHeaders
}
$referenceReport = Test-PortAdapter -Name control_reference @referenceOptions
$referenceReport

"ARM_SOURCE_UNITS_PASS $armUnitCount"
@{
    models = $models
    arm_source_units = $armUnitCount
    rate_adrc_abi_adapter = 'PASS'
    land_detector_abi_adapter = 'PASS'
    x4_allocation_abi_adapter = 'PASS'
    land_detector_parity = "$landReport"
    x4_allocation_parity = "$allocationReport"
    operator_authority_parity = "$authorityReport"
    operator_authority_bench_parity = "$authorityBenchReport"
    failsafe_parity = "$failsafeReport"
    control_reference_parity = "$referenceReport"
    parity = "$parity"
} | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $verification 'report.json') -Encoding utf8
