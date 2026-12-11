[CmdletBinding()]
param(
    [string]$FlightRoot = '',
    [string]$CodeFolder = '',
    [string]$ArmBin = 'D:/STM32CubeCLT/GNU-tools-for-STM32/bin',
    [string]$HostBin = 'D:/STM32CubeCLT/mingw64/bin',
    [switch]$Build
)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
if (-not $FlightRoot) { $FlightRoot = Join-Path $root '../Flight' }
$flight = (Resolve-Path -LiteralPath $FlightRoot).Path
if (-not $CodeFolder) { $CodeFolder = Join-Path $root 'work/mbd_codegen/arm_stm32' }
$code = [IO.Path]::GetFullPath($CodeFolder)
if (-not (Test-Path -LiteralPath (Join-Path $flight 'middleware/model/SConscript'))) {
    throw "Flight firmware model build script missing in $flight"
}
$path = @( $root, $code ) | ForEach-Object { $_.Replace('\','/').Replace("'","''") }
$command = "p=openProject('$($path[0])/Flight_Matlab.prj'); verify_flight_simulation; " +
    "generate_flight_mbd_code('$($path[1])',SynchronizedOnly=true); close(p);"
& matlab -batch $command -wait
if ($LASTEXITCODE) { throw 'MATLAB simulation or Embedded Coder generation failed' }

& (Join-Path $root 'tests/mbd/verify_flight_mbd_code.ps1') -FlightRoot $flight `
    -CodeFolder $code -ArmBin $ArmBin -HostBin $HostBin
$bundle = & python (Join-Path $PSScriptRoot 'stage_flight_mbd_ports.py') $flight --code $code `
    --output (Join-Path $code 'bundles')
if ($LASTEXITCODE) { throw 'Could not package the verified Flight MBD bundle' }
"FLIGHT_MBD_BUNDLE=$bundle"

if ($Build) {
    $scons = Join-Path $flight '.venv/Scripts/scons.exe'
    if (-not (Test-Path -LiteralPath $scons)) { $scons = (Get-Command scons).Source }
    $previousBundle = $env:FLIGHT_MBD_BUNDLE
    $previousArm = $env:RTT_EXEC_PATH
    Push-Location -LiteralPath $flight
    try {
        $env:FLIGHT_MBD_BUNDLE = $bundle
        $env:RTT_EXEC_PATH = $ArmBin
        & $scons -Q
        if ($LASTEXITCODE) { throw 'Flight firmware build with the MBD bundle failed' }
    } finally {
        $env:FLIGHT_MBD_BUNDLE = $previousBundle
        $env:RTT_EXEC_PATH = $previousArm
        Pop-Location
    }
}
