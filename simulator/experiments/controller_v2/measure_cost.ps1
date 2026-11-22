param(
    [string]$Map = 'local_obstacle_map_v2.c',
    [string]$Controller = 'wro_controller_v2.c',
    [int]$Runs = 7
)
<#
 Coste de computo del controlador experimental medido en el PC (no en el P4):
 reutiliza el perfilador de produccion (simulator/tools/profile_controller.c y
 profile_stages.c) compilando el mapa y el controlador de la variante. Sirve como
 cota inferior relativa: el P4 es ~40 veces mas lento (MEDIDAS_HARDWARE_P4.md), asi
 que un aumento grande aqui es un aviso, y uno pequeno no demuestra nada alli.

   .\measure_cost.ps1
   .\measure_cost.ps1 -Map 'LIDAR System/main/local_obstacle_map.c' -Controller 'LIDAR System/orchestrator/wro_controller.c'
#>
$ErrorActionPreference = 'Stop'
$here = $PSScriptRoot
$root = (Resolve-Path (Join-Path $here '../../..')).Path
$main = Join-Path $root 'LIDAR System/main'
$orch = Join-Path $root 'LIDAR System/orchestrator'
$shared = Join-Path $root 'shared'
function Resolve-Source([string]$p) {
    if ([System.IO.Path]::IsPathRooted($p)) { return $p }
    foreach ($base in @($here, $root)) {
        $candidate = Join-Path $base $p
        if (Test-Path $candidate) { return $candidate }
    }
    throw "No existe la fuente: $p"
}
$mapFull = Resolve-Source $Map
$ctrlFull = Resolve-Source $Controller
$variants = Join-Path $here 'variants'
New-Item -ItemType Directory -Force -Path $variants | Out-Null
$src = @('park_ackermann.c','trace_map.c','trace_parking.c','camera_table_receiver.c','imu_yaw.c',
    'park_planner.c','park_localize.c','odometry.c','arena_localizer.c','race_line.c','it_plan.c') | ForEach-Object { Join-Path $main $_ }
$src += @($mapFull, $ctrlFull, (Join-Path $shared 'sensor_table_protocol.c'), (Join-Path $shared 'config_fields.c'),
    (Join-Path $root 'simulator/tools/profile_stages.c'), (Join-Path $root 'simulator/tools/profile_controller.c'))
$wrap = @('local_obstacle_map_update_cfg','local_obstacle_map_recommend_cfg','park_localize_track','park_ackermann_plan','arena_acquire','arena_update') | ForEach-Object { "-Wl,--wrap=$_" }
$exe = Join-Path $variants ("perfil_" + [System.IO.Path]::GetFileNameWithoutExtension($mapFull) + '_' + [System.IO.Path]::GetFileNameWithoutExtension($ctrlFull) + '.exe')
& gcc -O2 -std=c11 -I $main -I $orch -I $shared @src @wrap -o $exe -lm
if ($LASTEXITCODE -ne 0) { throw 'Fallo la compilacion del perfilador' }

$scanP50 = @(); $scanP95 = @()
for ($i = 0; $i -lt $Runs; $i++) {
    $line = & $exe | Where-Object { $_ -match '^scan:' }
    if (-not $line) { throw 'El perfilador no imprimio la linea scan:' }
    if ($line -match 'p50=([\d.]+) ms p95=([\d.]+) ms') { $scanP50 += [double]$Matches[1]; $scanP95 += [double]$Matches[2] }
}
$p50 = ($scanP50 | Sort-Object)[[int](($Runs - 1) / 2)]
$p95 = ($scanP95 | Sort-Object)[[int](($Runs - 1) / 2)]
"{0,-28} scan p50 {1:N3} ms  p95 {2:N3} ms  ({3} ejecuciones, mediana)" -f ([System.IO.Path]::GetFileNameWithoutExtension($mapFull) + ' + ' + [System.IO.Path]::GetFileNameWithoutExtension($ctrlFull)), $p50, $p95, $Runs
