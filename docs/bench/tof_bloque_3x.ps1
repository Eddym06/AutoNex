<#
.SYNOPSIS
    Corre la prueba del ToF por fases: N repeticiones separadas por una pausa, y resume.

.DESCRIPTION
    Para cada repeticion captura la telemetria con captura_t.ps1 y la analiza con
    docs\datos\tof_bloque.py. Al final junta las repeticiones en una sola tabla y dice si son
    repetibles (medias a menos de 10 mm entre si). La separacion de 30 s entre repeticiones es
    para descartar que una lectura buena o mala sea azar.

    El bloque hay que moverlo a mano entre fases: este script no mueve nada.

.EXAMPLE
    # fase A: bloque rojo de 10x5 cm a 16 in del sensor, 3 repeticiones
    pwsh -File docs\bench\tof_bloque_3x.ps1 -Etiqueta "A bloque 16 in" -NominalMm 406.4

.EXAMPLE
    # fase C de control: bloque a 10 cm
    pwsh -File docs\bench\tof_bloque_3x.ps1 -Etiqueta "C bloque 10 cm" -NominalMm 100 -Prefijo tof_C10
#>
param(
    [string]$Port = 'COM13',
    [double]$NominalMm = 406.4,
    [string]$Etiqueta = 'bloque 16 in',
    [string]$Prefijo = 'tof_A',
    [int]$Repeticiones = 3,
    [int]$Segundos = 20,
    [int]$Pausa = 30,
    [string]$Carpeta = (Join-Path $PSScriptRoot '')
)

$ErrorActionPreference = 'Stop'
if (-not (Test-Path $Carpeta)) { New-Item -ItemType Directory -Path $Carpeta | Out-Null }
$analisis = Join-Path (Split-Path $PSScriptRoot -Parent) 'datos\tof_bloque.py'
if (-not (Test-Path $analisis)) { throw "no encuentro el analisis: $analisis" }
if (-not (Get-Command python -ErrorAction SilentlyContinue)) { throw "python no esta en el PATH" }

$filas = @()
for ($i = 1; $i -le $Repeticiones; $i++) {
    $nom = '{0}{1}' -f $Prefijo, $i
    $jsonl = Join-Path $Carpeta ($nom + '.jsonl')
    Write-Host ("== repeticion {0}/{1}: {2} ({3} s)" -f $i, $Repeticiones, $Etiqueta, $Segundos) -ForegroundColor Cyan
    & (Join-Path $PSScriptRoot 'captura_t.ps1') -Segundos $Segundos -Salida $jsonl -Port $Port
    python -I $analisis $jsonl -n $NominalMm -e ("{0} #{1}" -f $Etiqueta, $i)

    $cifras = $jsonl -replace '\.jsonl$', '_tof.json'
    if (Test-Path $cifras) {
        $d = Get-Content $cifras -Raw | ConvertFrom-Json
        $filas += [pscustomobject]@{
            Fase      = "$nom"
            Nominal   = $NominalMm
            Validas   = $d.validas
            PctVal    = $d.pct_validas
            Media     = $d.media_mm
            Sd        = $d.sd_mm
            Error     = $d.error_mm
            Veredicto = $d.veredicto
        }
    }
    if ($i -lt $Repeticiones) {
        Write-Host ("   pausa de {0} s..." -f $Pausa) -ForegroundColor DarkGray
        Start-Sleep -Seconds $Pausa
    }
}

Write-Host ""
Write-Host ("== resumen {0} ({1} repeticiones, {2} s entre ellas)" -f $Etiqueta, $Repeticiones, $Pausa) -ForegroundColor Cyan
$filas | Format-Table -AutoSize

if ($filas.Count -ge 2) {
    $medias = $filas | ForEach-Object { [double]$_.Media }
    $disp = ($medias | Measure-Object -Maximum).Maximum - ($medias | Measure-Object -Minimum).Minimum
    $todasValidas = ($filas | Where-Object { $_.Validas -eq 0 }).Count -eq 0
    $rep = if ($disp -le 10) { "REPETIBLE (medias a {0:N1} mm)" -f $disp }
           elseif ($disp -le 20) { "POCO repetible (medias a {0:N1} mm)" -f $disp }
           else { "NO repetible (medias a {0:N1} mm): revisar montaje y luz" -f $disp }
    if (-not $todasValidas) { $rep += "; alguna repeticion sin lecturas validas" }
    Write-Host "Repetibilidad: $rep"
}

$md = Join-Path $Carpeta ("resumen_{0}.md" -f $Prefijo)
$lineas = @("| Fase | Nominal (mm) | Validas | % validas | Media (mm) | sd (mm) | Error (mm) | Veredicto |",
            "|---|---|---|---|---|---|---|---|")
foreach ($f in $filas) {
    $lineas += ("| {0} | {1} | {2} | {3} | {4} | {5} | {6} | {7} |" -f $f.Fase, $f.Nominal, $f.Validas, $f.PctVal, $f.Media, $f.Sd, $f.Error, $f.Veredicto)
}
Set-Content -Path $md -Value $lineas -Encoding utf8
Write-Host "tabla para el informe: $md"
