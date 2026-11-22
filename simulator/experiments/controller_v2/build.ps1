param(
    [string]$Map = 'local_obstacle_map_v2.c',
    [string]$Controller = 'wro_controller_v2.c',
    [string]$Out = 'controller_v2.wasm',
    [string[]]$Define = @()
)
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
# Las rutas relativas se buscan primero junto a este script (las copias del
# experimento) y despues en la raiz del repositorio (el C de produccion), de modo
# que el mismo script compila una variante sin tocar los archivos de por medio.
function Resolve-Source([string]$p) {
    if ([System.IO.Path]::IsPathRooted($p)) { return $p }
    foreach ($base in @($PSScriptRoot, $repo)) {
        $candidate = Join-Path $base $p
        if (Test-Path $candidate) { return $candidate }
    }
    throw "No existe la fuente: $p"
}
$mapFull = Resolve-Source $Map
$ctrlFull = Resolve-Source $Controller
$outFull = if ([System.IO.Path]::IsPathRooted($Out)) { $Out } else { Join-Path $PSScriptRoot $Out }
# La lista de unidades vive en manifest.js: una sola definicion para compilar y para
# la huella de fuentes (antes solo existia aqui y el binario no tenia manifiesto).
$sources = @(& node (Join-Path $PSScriptRoot 'manifest.js') --sources $mapFull $ctrlFull | Where-Object { $_ })
if ($LASTEXITCODE -ne 0 -or $sources.Count -lt 2) { throw 'Fallo al enumerar las fuentes del controlador experimental' }
$flags = @('--target=wasm32-wasi','-O2','-std=c11','-Wall','-Wextra','-Werror','-nostartfiles',
    '-Wl,--no-entry','-Wl,-z,stack-size=262144','-Wl,--strip-all','-I',$lidar,'-I',$orch,'-I',$vision,'-I',$shared,'-I',$mic)
# -Define permite medir una constante de produccion (por ejemplo el umbral de la
# adquisicion del cajon) sin tocar el C: el manifiesto anota las definiciones.
$flags += @($Define | Where-Object { $_ } | ForEach-Object { "-D$_" })
& $clang @flags @sources -o $outFull -lm
if ($LASTEXITCODE -ne 0) { throw 'Fallo al compilar el controlador experimental' }
& node (Join-Path $PSScriptRoot 'manifest.js') --write $outFull $mapFull $ctrlFull @($Define | Where-Object { $_ })
if ($LASTEXITCODE -ne 0) { throw 'Fallo al escribir el manifiesto de fuentes' }
Write-Host "Controlador experimental: $outFull"
