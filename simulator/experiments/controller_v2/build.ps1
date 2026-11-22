$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path (Join-Path $PSScriptRoot '../../..')).Path
$sdk = Get-ChildItem (Join-Path $repo 'simulator/.toolchain') -Directory -Filter 'wasi-sdk-*' | Select-Object -First 1
if (-not $sdk) { throw 'Falta wasi-sdk; ver simulator/wasm/build.ps1' }
$clang = Join-Path $sdk.FullName 'bin/clang.exe'
$lidar = Join-Path $repo 'LIDAR System/main'
$orch = Join-Path $repo 'LIDAR System/orchestrator'
$vision = Join-Path $repo 'Vision System/main'
$shared = Join-Path $repo 'shared'
$mic = Join-Path $repo 'Motor Control/MIC'
$sources = @(
 (Join-Path $repo 'simulator/wasm/core_api.c'), (Join-Path $orch 'p4_runtime.c'),
 (Join-Path $lidar 'park_ackermann.c'), (Join-Path $mic 'mic.c'),
 (Join-Path $lidar 'trace_map.c'), (Join-Path $lidar 'trace_parking.c'), (Join-Path $PSScriptRoot 'local_obstacle_map_v2.c'),
 (Join-Path $lidar 'camera_table_receiver.c'), (Join-Path $lidar 'imu_yaw.c'), (Join-Path $PSScriptRoot 'wro_controller_v2.c'),
 (Join-Path $lidar 'park_planner.c'), (Join-Path $lidar 'park_localize.c'), (Join-Path $lidar 'odometry.c'),
 (Join-Path $lidar 'race_line.c'), (Join-Path $lidar 'it_plan.c'), (Join-Path $lidar 'arena_localizer.c'),
 (Join-Path $vision 'vision.c'), (Join-Path $vision 'vision_table.c'),
 (Join-Path $shared 'sensor_table_protocol.c'), (Join-Path $shared 'config_fields.c')
)
$output = Join-Path $PSScriptRoot 'controller_v2.wasm'
$flags = @('--target=wasm32-wasi','-O2','-std=c11','-Wall','-Wextra','-Werror','-nostartfiles',
 '-Wl,--no-entry','-Wl,-z,stack-size=262144','-Wl,--strip-all','-I',$lidar,'-I',$orch,'-I',$vision,'-I',$shared,'-I',$mic)
& $clang @flags @sources -o $output -lm
if ($LASTEXITCODE -ne 0) { throw 'Fallo al compilar el controlador experimental' }
Write-Host "Controlador experimental: $output"
