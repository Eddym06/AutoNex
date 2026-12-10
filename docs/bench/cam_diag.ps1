<#
.SYNOPSIS
    Diagnostico del enlace con la camara: cerebro (UART por GPIO17) y placa de camara (HTTP).

.DESCRIPTION
    Hace tres cosas, en este orden, sin tocar el cableado:
      1) Captura pasiva de la telemetria del cerebro y saca cam_ok / cam_bytes / cam_lost.
         En este firmware cam_ok = "ha llegado algun byte desde el arranque"
         (hw_camera.c:281: connected = bytes > 0), asi que cam_ok=0 significa que NUNCA
         llego nada: es cableado/alimentacion/configuracion, no un timeout.
      2) Muestra por pantalla los logs (lineas "I (...", "W (...", "E (...") que salgan en la
         captura, en especial "S3 por UART: RX GPIO17, TX GPIO-1, 921600 8N1".
      3) Si se le pasa -Ip, prueba los endpoints de la placa de camara por WiFi
         (/api/state, /frame.bmp, /cam.jpg) y guarda la imagen para verla.

    El cerebro y la placa de camara son DOS placas distintas: que el cerebro no reciba la
    tabla no dice nada del sensor de la camara, y al reves.

.EXAMPLE
    pwsh -File docs\bench\cam_diag.ps1 -Segundos 15

.EXAMPLE
    pwsh -File docs\bench\cam_diag.ps1 -Segundos 10 -Ip 192.168.1.50
#>
param(
    [string]$Port = 'COM13',
    [int]$Segundos = 15,
    [string]$Ip,
    [string]$Carpeta = (Join-Path $PSScriptRoot ''),
    [string]$Salida = 'cam_diag'
)

$ErrorActionPreference = 'Stop'
if (-not (Test-Path $Carpeta)) { New-Item -ItemType Directory -Path $Carpeta | Out-Null }

$jsonl = Join-Path $Carpeta ("{0}_{1:yyyyMMdd_HHmmss}.jsonl" -f $Salida, (Get-Date))

Write-Host "== 1) enlace UART cerebro <- camara (captura $Segundos s en $Port)" -ForegroundColor Cyan
& (Join-Path $PSScriptRoot 'captura_t.ps1') -Segundos $Segundos -Salida $jsonl -Port $Port
if (-not (Test-Path $jsonl)) { throw "no se genero la captura: $jsonl" }

$t = @()
$logs = @()
foreach ($linea in Get-Content $jsonl) {
    try { $o = $linea | ConvertFrom-Json } catch { continue }
    $s = [string]$o.l
    if ($s.StartsWith('$T ')) {
        try { $t += ($s.Substring(3) | ConvertFrom-Json) } catch { }
    }
    elseif ($s -match '^[IWE] \(') { $logs += $s }
}

if ($t.Count -eq 0) {
    Write-Host "   NO hay lineas `$T en la captura: el cerebro no esta emitiendo." -ForegroundColor Red
    Write-Host "   Revisar que $Port sea el USB nativo del cerebro y que la placa este encendida."
    exit 2
}

$primera = $t[0]
$ultima = $t[-1]
$nOk = ($t | Where-Object { $_.cam_ok -eq 1 }).Count
$dBytes = [int64]$ultima.cam_bytes - [int64]$primera.cam_bytes
$dLost = [int64]$ultima.cam_lost - [int64]$primera.cam_lost
$dur = ([double]$ultima.t - [double]$primera.t) / 1000.0
if ($dur -le 0) { $dur = $Segundos }

$pctOk = 100.0 * $nOk / $t.Count
Write-Host ("   muestras {0} en {1:N1} s; cam_ok=1 en {2:N0} %; cam_bytes {3} -> {4} (+{5}, {6:N0} B/s); cam_lost +{7}" -f `
        $t.Count, $dur, $pctOk, $primera.cam_bytes, $ultima.cam_bytes, $dBytes, ($dBytes / $dur), $dLost)

Write-Host "== 2) logs del cerebro en la captura"
if ($logs.Count -eq 0) {
    Write-Host "   (ninguno: los logs solo salen al arrancar; para verlos hay que pulsar RESET)" -ForegroundColor DarkGray
}
else {
    $logs | Select-Object -First 25 | ForEach-Object { "   $_" }
    if ($logs.Count -gt 25) { "   ... y $($logs.Count - 25) lineas mas" }
}

$hayEnlace = ($dBytes -gt 0)
$veredicto =
    if ($hayEnlace) { "ENLACE VIVO: llegan $([math]::Round($dBytes / $dur)) B/s de la camara" }
    elseif ($ultima.cam_bytes -gt 0) { "ENLACE MUERTO EN CALIENTE: hubo bytes antes, ahora 0 (cable o placa que se cayo)" }
    else { "SIN BYTES DESDE EL ARRANQUE: revisar alimentacion de la placa de camara, TX GPIO43 -> RX GPIO17 y GND comun" }

Write-Host "== veredicto del enlace: $veredicto" -ForegroundColor $(if ($hayEnlace) { 'Green' } else { 'Yellow' })

if ($Ip) {
    Write-Host "== 3) placa de camara por WiFi ($Ip)"
    $base = "http://$Ip"
    $pruebas = @(
        @{ ruta = '/'; nombre = 'pagina' },
        @{ ruta = '/api/state'; nombre = 'estado' },
        @{ ruta = '/frame.bmp'; nombre = 'frame.bmp' },
        @{ ruta = '/cam.jpg'; nombre = 'cam.jpg' }
    )
    foreach ($p in $pruebas) {
        $destino = Join-Path $Carpeta ("cam_http_" + ($p.ruta -replace '[^a-zA-Z0-9]', '_') + $(if ($p.ruta -match '\.(bmp|jpg)$') { '' } else { '.txt' }))
        try {
            Invoke-WebRequest -Uri ($base + $p.ruta) -TimeoutSec 4 -OutFile $destino -UseBasicParsing | Out-Null
            $n = (Get-Item $destino).Length
            Write-Host ("   {0,-12} {1,-12} OK   {2} bytes -> {3}" -f $p.ruta, $p.nombre, $n, $destino) -ForegroundColor Green
            if ($p.ruta -eq '/api/state' -and $n -lt 20000) { "      " + (Get-Content $destino -Raw) }
        }
        catch {
            Write-Host ("   {0,-12} {1,-12} FALLA  {2}" -f $p.ruta, $p.nombre, $_.Exception.Message) -ForegroundColor Red
        }
    }
    Write-Host "   Ojo: el balance de blancos y el color se juzgan con /frame.bmp (RGB565 crudo), no con /cam.jpg."
}

Write-Host ""
Write-Host "captura guardada en $jsonl"
