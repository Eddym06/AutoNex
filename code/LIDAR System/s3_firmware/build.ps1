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

foreach ($base in @("$env:USERPROFILE\.espressif\tools\xtensa-esp-elf", 'C:\Espressif\tools\xtensa-esp-elf')) {
    $dir = Get-ChildItem $base -Directory -Filter 'esp-*' -ErrorAction SilentlyContinue |
           Sort-Object Name -Descending | Select-Object -First 1
    if (-not $dir) { continue }
    $bin = Join-Path $dir.FullName 'xtensa-esp-elf\bin'
    if (Test-Path (Join-Path $bin 'xtensa-esp32s3-elf-gcc.exe')) {
        $env:PATH = "$bin;$env:PATH"
        break
    }
}
if (-not $env:PATH.Contains('xtensa-esp32s3-elf')) {
    Write-Warning 'No se encontro el toolchain xtensa (esp-*) instalado; el build fallara en cmake.'
}

if (-not $IdfArgs) { $IdfArgs = @('build') }
$repo = Split-Path (Split-Path (Split-Path $PSScriptRoot -Parent) -Parent) -Parent
$project = Join-Path 'code' 'LIDAR System\s3_firmware'
& (Join-Path $repo 'idf55.ps1') $project @IdfArgs
