# Compila el firmware del cerebro (ESP32-S3) desde cualquier carpeta:
#   .\build.ps1              -> build
#   .\build.ps1 fullclean build
#   .\build.ps1 -p COM5 flash
#
# Por que no basta idf55.ps1: ese script exporta el PATH de las herramientas que encuentra para
# IDF_TOOLS_PATH y a veces no incluye el toolchain xtensa que pide IDF 5.5.4 (esp-14.2.0), con lo
# que cmake falla con "xtensa-esp32s3-elf-gcc is not a full path and was not found in the PATH".
# Aqui se anade a mano el mas nuevo que haya instalado.
param([Parameter(ValueFromRemainingArguments = $true)][string[]]$IdfArgs)

$ErrorActionPreference = 'Stop'

# Busca el toolchain en IDF_TOOLS_PATH (si esta definido) y en las dos carpetas de siempre.
# Se comprueba que exista el gcc de verdad: mirar si el texto 'xtensa-esp32s3-elf' esta en el PATH
# daba un falso aviso cuando el toolchain ya estaba en el PATH por su carpeta bin.
$bases = @()
if ($env:IDF_TOOLS_PATH) { $bases += (Join-Path $env:IDF_TOOLS_PATH 'tools\xtensa-esp-elf') }
$bases += "$env:USERPROFILE\.espressif\tools\xtensa-esp-elf", 'C:\Espressif\tools\xtensa-esp-elf'

$found = $false
foreach ($base in $bases) {
    $dir = Get-ChildItem $base -Directory -Filter 'esp-*' -ErrorAction SilentlyContinue |
           Sort-Object Name -Descending | Select-Object -First 1
    if (-not $dir) { continue }
    $bin = Join-Path $dir.FullName 'xtensa-esp-elf\bin'
    if (Test-Path (Join-Path $bin 'xtensa-esp32s3-elf-gcc.exe')) {
        $env:PATH = "$bin;$env:PATH"
        $found = $true
        break
    }
}
if (-not $found -and -not (Get-Command 'xtensa-esp32s3-elf-gcc.exe' -ErrorAction SilentlyContinue)) {
    Write-Warning 'No se encontro el toolchain xtensa (esp-*) instalado; el build fallara en cmake.'
}

if (-not $IdfArgs) { $IdfArgs = @('build') }
$repo = Split-Path (Split-Path (Split-Path $PSScriptRoot -Parent) -Parent) -Parent
$project = Join-Path 'code' 'LIDAR System\s3_firmware'
& (Join-Path $repo 'idf55.ps1') $project @IdfArgs
