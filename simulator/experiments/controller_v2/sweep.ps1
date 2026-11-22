param(
    [ValidateSet('factorial', 'umbrales', 'puerta', 'verificar')] [string]$Set = 'factorial',
    [int]$First = 6,
    [int]$Last = 16,
    [ValidateSet('slalom', 'ronda')] [string]$Kind = 'slalom'
)
<#
 Genera, compila y mide variantes del controlador experimental con la MISMA
 sustitucion documentada en README.md, de modo que cualquier medicion de este
 banco se puede repetir. Las fuentes generadas y los binarios van a variants/
 (ignorado por git); los resultados a variants/results/.

   .\sweep.ps1 -Set factorial -First 6 -Last 16 -Kind slalom
   .\sweep.ps1 -Set factorial -First 21 -Last 22 -Kind ronda
   .\sweep.ps1 -Set umbrales -Kind slalom
   .\sweep.ps1 -Set puerta -Kind slalom
#>
$ErrorActionPreference = 'Stop'
$here = $PSScriptRoot
$variants = Join-Path $here 'variants'
$results = Join-Path $variants 'results'
New-Item -ItemType Directory -Force -Path $variants, $results | Out-Null
$productionMap = 'LIDAR System/main/local_obstacle_map.c'
$productionCtrl = 'LIDAR System/orchestrator/wro_controller.c'
$CAP = 'if (out->speed_cm_s > 22.0f) out->speed_cm_s = 22.0f;'
$PASS_GATE = 'c->debug.pass_cm >= 35.0f'
$LO = 'const float lo = r * 0.80f - 5.0f;'
$HI = 'const float hi = r * 1.25f + 8.0f;'

function New-VariantSource {
    param([string]$Base, [string]$Name, [hashtable]$Replace)
    $text = [System.IO.File]::ReadAllText((Join-Path $here $Base))
    foreach ($key in $Replace.Keys) {
        if (-not $text.Contains($key)) { throw "No se encontro el texto a sustituir en $Base : $key" }
        $text = $text.Replace($key, $Replace[$key])
    }
    $path = Join-Path $variants $Name
    [System.IO.File]::WriteAllText($path, $text)
    return $path
}

# Controlador sin el tope de 22 cm/s: aisla el precio de la maniobra de observacion
# (mirar el pilar sin frenar) frente al del limite de velocidad.
$ctrlNoCap = New-VariantSource -Base 'wro_controller_v2.c' -Name 'wro_controller_v2_sintope.c' `
    -Replace @{ $CAP = '/* variante de medida: sin tope de velocidad */' }

$configs = @()
switch ($Set) {
    'factorial' {
        # A = asociacion (A0 la de produccion, A1 la de la variante) x M = maniobra
        # de observacion (M0 ninguna, M1 la del controlador experimental).
        $configs = @(
            @{ name = 'A0M0'; map = $productionMap; ctrl = $productionCtrl },
            @{ name = 'A1M0'; map = 'local_obstacle_map_v2.c'; ctrl = $productionCtrl },
            @{ name = 'A0M1'; map = $productionMap; ctrl = 'wro_controller_v2.c' },
            @{ name = 'A1M1'; map = 'local_obstacle_map_v2.c'; ctrl = 'wro_controller_v2.c' },
            @{ name = 'A0M1n'; map = $productionMap; ctrl = $ctrlNoCap },
            @{ name = 'A1M1n'; map = 'local_obstacle_map_v2.c'; ctrl = $ctrlNoCap }
        )
    }
    'umbrales' {
        # Filtro de distancia asimetrico de la asociacion: [r*lo - absLo, r*hi + absHi].
        $table = @(
            @{ tag = 'rel20'; lo = '0.80f'; hi = '1.20f'; absLo = '5.0f'; absHi = '5.0f' },  # relativo del filtro original
            @{ tag = 'estrecho'; lo = '0.85f'; hi = '1.18f'; absLo = '3.0f'; absHi = '6.0f' },
            @{ tag = 'ancho'; lo = '0.75f'; hi = '1.35f'; absLo = '5.0f'; absHi = '10.0f' },
            @{ tag = 'muyestrecho'; lo = '0.90f'; hi = '1.12f'; absLo = '2.0f'; absHi = '4.0f' }
        )
        foreach ($t in $table) {
            $src = New-VariantSource -Base 'local_obstacle_map_v2.c' -Name ("map_$($t.tag).c") -Replace @{
                $LO = "const float lo = r * $($t.lo) - $($t.absLo);"
                $HI = "const float hi = r * $($t.hi) + $($t.absHi);"
            }
            $configs += @{ name = "U$($t.tag)"; map = $src; ctrl = 'wro_controller_v2.c' }
        }
    }
    'puerta' {
        # Puerta de avance (pass_cm) que decide cuando mirar el pilar desconocido.
        foreach ($v in @(@{ tag = 'p20'; val = '20.0f' }, @{ tag = 'p50'; val = '50.0f' }, @{ tag = 'p0'; val = '0.0f' })) {
            $src = New-VariantSource -Base 'wro_controller_v2.c' -Name ("ctrl_$($v.tag).c") -Replace @{
                $PASS_GATE = "c->debug.pass_cm >= $($v.val)"
            }
            $configs += @{ name = $v.tag; map = 'local_obstacle_map_v2.c'; ctrl = $src }
        }
    }
    'verificar' {
        # Recompila los dos binarios versionados y comprueba que salen identicos byte a
        # byte: si no, el experimento medido y el C no son el mismo codigo.
        $pairs = @(
            @{ wasm = 'controller_v2.wasm'; map = 'local_obstacle_map_v2.c'; ctrl = 'wro_controller_v2.c' },
            @{ wasm = 'controller_v1.wasm'; map = 'local_obstacle_map_v1.c'; ctrl = 'wro_controller_v1.c' }
        )
        $fail = 0
        foreach ($p in $pairs) {
            $out = Join-Path $variants "recompilado_$($p.wasm)"
            & (Join-Path $here 'build.ps1') -Map $p.map -Controller $p.ctrl -Out $out | Out-Null
            if ($LASTEXITCODE -ne 0) { throw "Fallo al recompilar $($p.wasm)" }
            $a = (Get-FileHash -Algorithm SHA256 $out).Hash
            $b = (Get-FileHash -Algorithm SHA256 (Join-Path $here $p.wasm)).Hash
            if ($a -eq $b) { Write-Host "ok    : $($p.wasm) coincide con la recompilacion" }
            else { Write-Host "FALLO : $($p.wasm) NO coincide con la recompilacion" -ForegroundColor Red; $fail++ }
        }
        if ($fail) { exit 1 }
        exit 0
    }
}
$out = Join-Path $results ("{0}_{1}_{2}_{3}.jsonl" -f $Set, $Kind, $First, $Last)
if (Test-Path $out) { Remove-Item $out }
foreach ($c in $configs) {
    $wasm = Join-Path $variants ("$($c.name).wasm")
    Write-Host "== $($c.name): $($c.map) + $($c.ctrl)"
    & (Join-Path $here 'build.ps1') -Map $c.map -Controller $c.ctrl -Out $wasm
    if ($LASTEXITCODE -ne 0) { throw "Fallo al compilar $($c.name)" }
    & node (Join-Path $here 'benchmark.js') $wasm $First $Last $Kind | ForEach-Object {
        $_ -replace '"mode":"[^"]*"', ('"mode":"' + $c.name + '"') | Add-Content -Path $out -Encoding utf8
    }
    if ($LASTEXITCODE -ne 0) { throw "Fallo al medir $($c.name)" }
}
Write-Host "Resultados: $out"
Get-Content $out | ForEach-Object { $_ | ConvertFrom-Json } | Group-Object mode | ForEach-Object {
    $ok = @($_.Group | Where-Object { $_.ok }).Count
    $sections = @($_.Group | Where-Object { $_.ok } | ForEach-Object { $_.sections })
    $mean = if ($sections.Count) { ($sections | Measure-Object -Average).Average } else { 0 }
    "{0,-8} {1}/{2} correctas, secciones medias {3:N2}" -f $_.Name, $ok, $_.Count, $mean
}
