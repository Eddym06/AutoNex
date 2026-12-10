<#
.SYNOPSIS
    Captura pasiva de la telemetria del cerebro (USB-Serial-JTAG) a JSONL.

.DESCRIPTION
    Misma idea que docs/datos/banco_general.py pero sin pyserial (no esta instalado):
    usa .NET System.IO.Ports. No envia nada al ESP y deja DTR/RTS en false para no
    reiniciar la placa. Cada linea del puerto se guarda como
        {"pc": <epoch del PC en segundos con ms>, "l": "<linea>"}
    para poder cruzar los datos del ESP con la hora de la PC.

.EXAMPLE
    pwsh -File docs\bench\captura_t.ps1 -Segundos 20 -Salida docs\bench\tof_A_bloque16in.jsonl
#>
param(
    [int]$Segundos = 20,
    [Parameter(Mandatory = $true)][string]$Salida,
    [string]$Port = 'COM13',
    [int]$Baud = 115200,
    [int]$LeerCadaMs = 20
)

$ErrorActionPreference = 'Stop'

if (Test-Path $Salida) { Remove-Item $Salida -Force }
New-Item -ItemType File -Path $Salida -Force | Out-Null
$ruta = (Resolve-Path $Salida).ProviderPath

$sp = [System.IO.Ports.SerialPort]::new($Port, $Baud, 'None', 8, 'One')
$sp.ReadTimeout = 100
$sp.WriteTimeout = 100
$sp.DtrEnable = $false      # no reiniciar la placa
$sp.RtsEnable = $false

$sw = [System.IO.StreamWriter]::new($ruta, $false)
$sw.AutoFlush = $true

$buf = ''
$lineas = 0
$descartado = 0
try {
    $sp.Open()
    $fin = [DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds() + $Segundos * 1000
    while ([DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds() -lt $fin) {
        $chunk = $sp.ReadExisting()
        if ($chunk.Length -gt 0) {
            $buf += $chunk
            while ($true) {
                $i = $buf.IndexOf("`n")
                if ($i -lt 0) { break }
                $ln = $buf.Substring(0, $i).TrimEnd("`r")
                $buf = $buf.Substring($i + 1)
                if ($ln.Length -gt 0) {
                    $o = [ordered]@{ pc = [DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds() / 1000.0; l = $ln }
                    $sw.WriteLine(($o | ConvertTo-Json -Compress))
                    $lineas++
                }
            }
            if ($buf.Length -gt 65536) {
                # linea sin fin (o basura): se conserva solo la cola
                $descartado += $buf.Length - 4096
                $buf = $buf.Substring($buf.Length - 4096)
            }
        }
        else {
            Start-Sleep -Milliseconds $LeerCadaMs
        }
    }
}
finally {
    $sw.Dispose()
    if ($sp.IsOpen) { $sp.Close() }
    $sp.Dispose()
}

"captura: {0} lineas en {1} s -> {2}" -f $lineas, $Segundos, $ruta
if ($descartado -gt 0) { "aviso: {0} caracteres sin salto de linea descartados" -f $descartado }
