[CmdletBinding()]
param(
    [string]$GccDir = 'D:/STM32CubeCLT/mingw64/bin',
    [string]$FlightRoot,
    [string]$OutputDir
)

$ErrorActionPreference = 'Stop'
$project = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../../..')).Path
$nativeSource = Join-Path $project 'lib/sil'
if (-not $FlightRoot) { $FlightRoot = Join-Path $project '../Flight' }
$repoRoot = (Resolve-Path -LiteralPath $FlightRoot).Path
$mexDir = if ($OutputDir) { $OutputDir } else { Join-Path $project 'work/mex' }
$buildDir = Join-Path $project ('work/host_objects/' + [Guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Force -Path $mexDir,$buildDir | Out-Null

$includes = @(
    'applications/tasks', 'applications/runtime',
    'middleware/contracts', 'middleware/communication', 'middleware/protocol', 'middleware/param',
    'middleware/sensor', 'middleware/model/ins', 'middleware/model/fms', 'middleware/model/fms/quad_x4', 'middleware/guidance',
    'middleware/model/control', 'middleware/model/control/inner_loop/quad_x4',
    'middleware/actuator', 'sensor_device', 'sensor_device/time_base',
    'sensor_device/actuator', 'libraries/HAL_Drivers/drivers',
    'sensor_device/imu', 'sensor_device/mag', 'sensor_device/barometer',
    'sensor_device/pmu', 'sensor_device/gnss',
    'middleware/model/ins/kf_gins', 'middleware/model/ins/kf_gins/trimmed_core/include',
    'middleware/model/control/outer_loop/quad_x4/mpc_solver/osqp/generated', 'middleware/model/control/outer_loop/quad_x4/mpc_solver/osqp/generated/inc/public',
    'middleware/model/control/outer_loop/quad_x4/mpc_solver/osqp/generated/inc/private', 'board'
) | ForEach-Object { Join-Path $repoRoot $_ }
$sources = @()
foreach ($pattern in @('middleware/sensor/*/*.c', 'middleware/model/fms/*.c', 'middleware/model/fms/quad_x4/*/*.c',
        'middleware/guidance/*/*.c', 'middleware/model/control/*.c', 'middleware/model/ins/*.c',
        'middleware/model/control/inner_loop/quad_x4/*/*.c', 'middleware/model/control/outer_loop/quad_x4/*/*.c',
        'middleware/model/ins/kf_gins/navigation_estimator/*.cpp', 'middleware/model/ins/kf_gins/observation_replay/*.cpp',
        'middleware/model/ins/kf_gins/trimmed_core/src/*.cpp',
        'middleware/model/control/outer_loop/quad_x4/mpc_solver/osqp/generated/src/*.c')) {
    $sources += Get-ChildItem -Path (Join-Path $repoRoot $pattern) -File | Select-Object -ExpandProperty FullName
}
$sources += @(
    'middleware/model/fms/geofence_geometry/geofence_geometry.c',
    'middleware/model/ins/kf_gins/backend_adapter/kf_gins_adapter.cpp',
    'middleware/model/plant/plant_interface.c',
    'middleware/model/control/outer_loop/quad_x4/mpc_solver/osqp/generated/quad_workspace.c',
    'middleware/protocol/mavlink/mavlink_frame.c',
    'middleware/protocol/mavlink/mavlink_action.c',
    'middleware/protocol/mavlink/mavlink_hil.c',
    'middleware/param/parameter_store.c',
    'middleware/protocol/unicore_ascii/unicore_ascii.c',
    'middleware/actuator/device_adapter/actuator_device.c',
    'middleware/actuator/output_guard/actuator_guard.c',
    'libraries/HAL_Drivers/drivers/drv_wdt.c',
    'sensor_device/gnss/um982.c',
    'sensor_device/imu/adis16505.c',
    'sensor_device/barometer/bmp585.c',
    'sensor_device/telemetry/elrs/elrs.c',
    'sensor_device/telemetry/data_radio/data_radio.c',
    'applications/runtime/runtime_calibration.c',
    'applications/runtime/runtime_calibration_storage.c',
    'applications/runtime/runtime_parameters.c',
    'applications/tasks/sensor/task_sensor_devices.c',
    'applications/tasks/sensor/task_sensor_metrics.c',
    'applications/tasks/communication/task_gcs_telemetry.c',
    'middleware/storage/calibration_journal/calibration_journal.c',
    'sensor_device/time_base/systime.c'
) | ForEach-Object { Join-Path $repoRoot $_ }

$includes = @(Join-Path $nativeSource 'host_stubs') + $includes
$includes += $repoRoot
$includes += Join-Path $repoRoot 'sensor_device/led'
$includes += Join-Path $repoRoot 'middleware/storage'
$sources = @(Join-Path $nativeSource 'fmt_flight_runtime.c') + $sources
$sources += Join-Path $nativeSource 'fmt_sensor_simulation.c'

$objects = foreach ($source in $sources) {
    $relative = [IO.Path]::GetRelativePath($repoRoot, $source)
    $object = Join-Path $buildDir (($relative -replace '[\\/:.]', '_') + '.o')
    $isCpp = $source.EndsWith('.cpp')
    $compiler = Join-Path $GccDir $(if ($isCpp) { 'g++.exe' } else { 'gcc.exe' })
    $flags = @(
        $(if ($isCpp) { '-std=c++14' } else { '-std=c99' }), '-O2', '-Wall',
        '-Wextra', '-Wno-unused-function', '-fno-short-enums',
        '-DFLIGHT_HOST_TEST', '-DFLIGHT_HOST_SIL', '-DFLIGHT_HOST_REAL_TIME_SERVICE'
    )
    if ($relative -notmatch 'osqp') { $flags += '-Werror' }
    if ((Split-Path $source -Leaf) -in @('adis16505.c', 'bmp585.c')) {
        $flags += '-DFLIGHT_DRIVER_CODEC_TEST'
    }
    if ($isCpp) { $flags += @('-fno-exceptions', '-fno-rtti', '-fno-threadsafe-statics') }
    $flags += $includes | ForEach-Object { "-I$_" }
    & $compiler @flags -c $source -o $object
    if ($LASTEXITCODE -ne 0) { throw "Compile failed: $relative" }
    $object
}

$wrappers = @('estimator_init', 'estimator_push_imu', 'estimator_update', 'estimator_get_snapshot',
    'estimator_get_capability', 'ins_get_pending_origin', 'ins_push_queued_measurement', 'fms_authorize_origin_reset', 'estimator_reset') | ForEach-Object { '-Wl,--wrap=' + $_ }
$dll = Join-Path $buildDir 'fmt_flight_runtime.dll'
& (Join-Path $GccDir 'g++.exe') -shared -static -static-libgcc -static-libstdc++ @objects @wrappers -lm -lws2_32 -o $dll
if ($LASTEXITCODE) { throw 'Flight Simulink runtime linking failed' }

& python -B (Join-Path $PSScriptRoot 'record_flight_baseline.py') $repoRoot $dll
if ($LASTEXITCODE) { throw 'Could not record the Flight DLL contract' }
[IO.File]::Copy($dll, (Join-Path $mexDir 'fmt_flight_runtime.dll'), $true)
[IO.File]::Copy((Join-Path $buildDir 'flight_build.json'), (Join-Path $mexDir 'flight_build.json'), $true)
Write-Output "Built Flight SIL in $mexDir"
