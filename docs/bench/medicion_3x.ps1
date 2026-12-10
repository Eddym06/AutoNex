# Compatible con Windows PowerShell 5.1 y PowerShell 7 (en esta PC no hay 'pwsh' en PATH).
<#
    medicion_3x.ps1 - Captura pasiva de telemetria del ESP32-S3-CAM (cerebro del coche)
    -----------------------------------------------------------------------------------
    3 rondas de captura de 20 s separadas por pausas de 30 s. El coche debe estar
    quieto en el banco. NO se resetea la placa (DTR/RTS en false), NO se flashea,
    NO se envian comandos de movimiento.

    Unico dato que se puede enviar: 'P' (consulta de posicion del servo), como maximo
    UNA vez por ronda. Se puede desactivar con -NoServoQuery.

    Salida: medicion3x_ronda1.log, ronda2.log, ronda3.log (texto crudo, UTF-8 sin BOM)
            y medicion3x_meta.json con conteos/tiempos de cada ronda.

    Uso:
        pwsh -NoProfile -File .\medicion_3x.ps1
        pwsh -NoProfile -File .\medicion_3x.ps1 -Port COM13 -NoServoQuery
#>
[CmdletBinding()]
param(
    [string]$Port          = 'COM13',
    [int]$BaudRate         = 115200,
    [int]$Rounds           = 3,
    [int]$SecondsPerRound  = 20,
    [int]$PauseSeconds     = 30,
    [string]$OutDir        = 'C:\Users\asus\AutoNex\docs\bench',
    [switch]$NoServoQuery
)

$ErrorActionPreference = 'Stop'

function Write-Info([string]$msg) { Write-Host "[medicion] $msg" }

# --- 0. Comprobaciones previas: el puerto existe? -----------------------------
$available = [System.IO.Ports.SerialPort]::GetPortNames()
Write-Info ("Puertos disponibles: " + ($(if ($available) { $available -join ', ' } else { '(ninguno)' })))
if ($available -notcontains $Port) {
    Write-Host "[medicion] ERROR: $Port no aparece en el sistema. No se abre nada. Abortando." -ForegroundColor Red
    exit 2
}
if (-not (Test-Path -LiteralPath $OutDir)) {
    New-Item -ItemType Directory -Path $OutDir -Force | Out-Null
}

$logs     = @()
$meta     = @()
$inicioLocal = (Get-Date)
$overall  = [System.Diagnostics.Stopwatch]::StartNew()
$sp       = $null
$writer   = $null

function Close-RoundWriter {
    param($w)
    if ($null -ne $w) { try { $w.Flush(); $w.Dispose() } catch { } }
}

# --- 1. Abrir el puerto UNA sola vez, sin tocar DTR/RTS ----------------------
# USB-Serial-JTAG: DTR/RTS en false => no se reinicia la placa.
$sp = [System.IO.Ports.SerialPort]::new(
    $Port, $BaudRate,
    [System.IO.Ports.Parity]::None,
    8,
    [System.IO.Ports.StopBits]::One)
$sp.Handshake    = [System.IO.Ports.Handshake]::None
$sp.ReadTimeout  = 200
$sp.WriteTimeout = 1000
$sp.DtrEnable    = $false
$sp.RtsEnable    = $false
$sp.Encoding     = [System.Text.Encoding]::ASCII

try {
    Write-Info "Abriendo $Port a $BaudRate 8N1 (DTR=false, RTS=false)..."
    $sp.Open()
    # Reafirmar tras Open (algunos drivers las suben al abrir).
    $sp.DtrEnable = $false
    $sp.RtsEnable = $false
    Write-Info "Puerto abierto. Descartando 300 ms de posibles restos del buffer..."
    Start-Sleep -Milliseconds 300
    [void]$sp.ReadExisting()

    for ($r = 1; $r -le $Rounds; $r++) {

        $logPath = Join-Path $OutDir ("medicion3x_ronda{0}.log" -f $r)
        if (Test-Path -LiteralPath $logPath) { Remove-Item -LiteralPath $logPath -Force }

        $fs = [System.IO.File]::Open($logPath, [System.IO.FileMode]::Create,
                                     [System.IO.FileAccess]::Write, [System.IO.FileShare]::Read)
        $writer = [System.IO.StreamWriter]::new($fs, [System.Text.UTF8Encoding]::new($false))
        $writer.AutoFlush = $false

        $buf        = [System.Text.StringBuilder]::new()
        $tLines     = 0
        $lLines     = 0
        $otherLines = 0
        $servoAns   = @()
        $pLines     = @()
        $pSent      = $false
        $pSentAt    = $null
        $tailNote   = ''
        $sw         = [System.Diagnostics.Stopwatch]::StartNew()

        Write-Info ("--- RONDA {0}/{1}: capturando {2} s -> {3}" -f $r, $Rounds, $SecondsPerRound, $logPath)

        while ($sw.Elapsed.TotalSeconds -lt $SecondsPerRound) {

            # Consulta inocua de posicion del servo, una sola vez por ronda.
            if (-not $NoServoQuery -and -not $pSent -and $sw.Elapsed.TotalSeconds -ge 1.0) {
                try {
                    $sp.Write("P`r`n")
                    $pSent   = $true
                    $pSentAt = [math]::Round($sw.Elapsed.TotalSeconds, 2)
                    Write-Info "  (ronda $r) enviado 'P' a t+${pSentAt}s"
                } catch {
                    Write-Info "  (ronda $r) aviso: no se pudo enviar 'P': $($_.Exception.Message)"
                    $pSent = $true
                }
            }

            $chunk = ''
            try { $chunk = $sp.ReadExisting() } catch { $chunk = '' }

            if ([string]::IsNullOrEmpty($chunk)) {
                Start-Sleep -Milliseconds 40
                continue
            }

            [void]$buf.Append($chunk)

            # Volcar lineas completas
            while ($true) {
                $text = $buf.ToString()
                $idx  = $text.IndexOf("`n")
                if ($idx -lt 0) { break }
                $line = $text.Substring(0, $idx + 1)
                [void]$buf.Remove(0, $idx + 1)
                $writer.Write($line)
                $trim = $line.Trim()
                if ($trim.Length -eq 0) { }
                elseif ($trim.StartsWith('$T')) { $tLines++ }
                elseif ($trim.StartsWith('$L')) { $lLines++ }
                else {
                    $otherLines++
                    if ($trim.StartsWith('$P')) { $pLines += $trim }
                }
            }
        }

        # Resto sin salto de linea final (linea truncada al cerrar la ronda)
        $tail = $buf.ToString()
        if ($tail.Length -gt 0) {
            $writer.Write($tail)
            $trim = $tail.Trim()
            if ($trim.StartsWith('$T'))     { $tLines++; $tailNote = 'linea $T truncada al final (sin \n)' }
            elseif ($trim.StartsWith('$L')) { $lLines++; $tailNote = 'linea $L truncada al final (sin \n)' }
            elseif ($trim.Length -gt 0)     { $otherLines++; if ($trim.StartsWith('$P')) { $pLines += $trim } }
        } else { $tailNote = '' }

        Close-RoundWriter $writer
        $writer = $null
        $sw.Stop()

        $size = (Get-Item -LiteralPath $logPath).Length
        $logs += $logPath

        $respuestaP = ''
        if ($pSent -and $pLines.Count -gt 0) {
            $respuestaP = ($pLines | Select-Object -First 2) -join ' | '
        }

        $meta += [pscustomobject]@{
            ronda            = $r
            log              = $logPath
            segundos         = [math]::Round($sw.Elapsed.TotalSeconds, 2)
            lineas_T         = $tLines
            lineas_L         = $lLines
            otras_lineas     = $otherLines
            bytes            = $size
            P_enviada        = [bool]$pSent
            P_en_t           = $pSentAt
            respuesta_P      = $respuestaP
            nota_final       = $tailNote
        }

        Write-Info ("    ronda {0}: {1} lineas `$T, {2} lineas `$L, {3} otras, {4} bytes en {5} s" -f `
                    $r, $tLines, $lLines, $otherLines, $size, [math]::Round($sw.Elapsed.TotalSeconds, 1))
        if ($otras_lineas -gt 0) { Write-Info ("    otras lineas: " + $respuestaP) }

        # --- Pausa de 30 s entre rondas -------------------------------------
        if ($r -lt $Rounds) {
            Write-Info ("--- Pausa de {0} s (puerto sigue abierto, se sigue leyendo a bajo ritmo para no perder el flujo)..." -f $PauseSeconds)
            $pausa = [System.Diagnostics.Stopwatch]::StartNew()
            while ($pausa.Elapsed.TotalSeconds -lt $PauseSeconds) {
                Start-Sleep -Milliseconds 200
                try { [void]$sp.ReadExisting() } catch { }
                $rest = [int]($PauseSeconds - $pausa.Elapsed.TotalSeconds)
                if (($rest % 10) -eq 0) { Write-Host -NoNewline ("`r    faltan {0,2} s " -f $rest) }
            }
            Write-Host ""
            Write-Info "Fin de la pausa."
        }
    }
}
catch {
    Write-Host "[medicion] ERROR durante la captura: $($_.Exception.Message)" -ForegroundColor Red
    Close-RoundWriter $writer
    if ($null -ne $sp -and $sp.IsOpen) { try { $sp.Close() } catch { } }
    Write-Host "[medicion] Lo capturado hasta el fallo queda en los .log ya escritos: $($logs -join ', ')" -ForegroundColor Yellow
    exit 3
}
finally {
    Close-RoundWriter $writer
    if ($null -ne $sp) {
        try { if ($sp.IsOpen) { $sp.Close() } } catch { }
        try { $sp.Dispose() } catch { }
    }
    $overall.Stop()
}

# --- 2. Verificar que el puerto quedo libre --------------------------------
$stillOpen = $false
try {
    $probe = [System.IO.Ports.SerialPort]::new($Port, $BaudRate, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
    $probe.DtrEnable = $false; $probe.RtsEnable = $false
    $probe.Open(); $stillOpen = $false; $probe.Close(); $probe.Dispose()
} catch {
    $stillOpen = $true
    Write-Host "[medicion] AVISO: $Port parece seguir ocupado: $($_.Exception.Message)" -ForegroundColor Yellow
}

$metaPath = Join-Path $OutDir 'medicion3x_meta.json'
    $resumen = [pscustomobject]@{
        puerto            = $Port
        baudrate          = $BaudRate
        inicio_local      = $inicioLocal.ToString('s')
        fin_local         = (Get-Date).ToString('s')
    duracion_total_s  = [math]::Round($overall.Elapsed.TotalSeconds, 1)
    segundos_x_ronda  = $SecondsPerRound
    pausa_s           = $PauseSeconds
    servo_query       = (-not $NoServoQuery)
    puerto_cerrado    = (-not $stillOpen)
    rondas            = $meta
}
$resumen | ConvertTo-Json -Depth 5 | ForEach-Object {
    [System.IO.File]::WriteAllText($metaPath, $_, (New-Object System.Text.UTF8Encoding($false)))
}

Write-Host ""
Write-Host "================ RESUMEN ================" -ForegroundColor Cyan
$meta | Format-Table ronda, segundos, lineas_T, lineas_L, otras_lineas, bytes, P_enviada -AutoSize | Out-String | Write-Host
Write-Host ("Duracion total: {0} s" -f [math]::Round($overall.Elapsed.TotalSeconds, 1))
Write-Host ("Meta: {0}" -f $metaPath)
Write-Host ("Puerto {0} cerrado y libre: {1}" -f $Port, (-not $stillOpen))
Write-Host "=========================================" -ForegroundColor Cyan
if ($stillOpen) { exit 4 }
exit 0
