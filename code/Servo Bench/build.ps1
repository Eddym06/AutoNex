# Compila el banco de direccion (ESP32-S3) desde cualquier carpeta, con ccache.
#   .\build.ps1                  -> build
#   .\build.ps1 fullclean build
#   .\build.ps1 -p COM13 flash   (flashear solo cuando se pida)
#
# Por que un script propio: esta PC tiene ESP-IDF 5.5 en %USERPROFILE%\esp\esp-idf (no en
# C:\Espressif), y queremos forzar ccache (hay una cache caliente de ~33k compilaciones).
param([Parameter(ValueFromRemainingArguments = $true)][string[]]$IdfArgs)

$ErrorActionPreference = 'Stop'
if (-not $IdfArgs) { $IdfArgs = @('build') }

# --- ESP-IDF 5.5 -------------------------------------------------------------------------
if (-not $env:IDF_PATH -or -not (Test-Path (Join-Path $env:IDF_PATH 'tools\idf.py'))) {
    $candidates = @()
    $candidates += Get-ChildItem 'C:\Espressif\frameworks\esp-idf-v5.5*' -Directory -ErrorAction SilentlyContinue |
                   Sort-Object Name -Descending | Select-Object -ExpandProperty FullName
    $candidates += Join-Path $env:USERPROFILE 'esp\esp-idf'
    $candidates += 'C:\Espressif\esp-idf'
    $env:IDF_PATH = $candidates | Where-Object { $_ -and (Test-Path (Join-Path $_ 'tools\idf.py')) } |
                    Select-Object -First 1
}
if (-not $env:IDF_PATH) { throw 'No se encontro ESP-IDF 5.5 (define IDF_PATH).' }
$env:Path = (Join-Path $env:IDF_PATH 'tools') + ';' + $env:Path

# --- Herramientas (python_env) -----------------------------------------------------------
if (-not $env:IDF_TOOLS_PATH -or -not (Test-Path (Join-Path $env:IDF_TOOLS_PATH 'python_env'))) {
    $env:IDF_TOOLS_PATH = @('C:\Espressif\tools', (Join-Path $env:USERPROFILE 'esp\espressif')) |
                          Where-Object { Test-Path (Join-Path $_ 'python_env') } | Select-Object -First 1
}
if (-not $env:IDF_TOOLS_PATH) { throw 'No se encontro el entorno Python de ESP-IDF (define IDF_TOOLS_PATH).' }

# --- ccache ------------------------------------------------------------------------------
$ccache = Get-ChildItem (Join-Path $env:IDF_TOOLS_PATH 'tools\ccache') -Recurse -Filter ccache.exe -ErrorAction SilentlyContinue |
          Select-Object -First 1
if ($ccache) {
    $env:Path = $ccache.DirectoryName + ';' + $env:Path
    $env:IDF_CCACHE_ENABLE = '1'
    Write-Host ("ccache: {0}" -f $ccache.FullName)
} else {
    Write-Warning 'ccache no encontrado: la compilacion sera mas lenta (no es un error).'
    Remove-Item Env:IDF_CCACHE_ENABLE -ErrorAction SilentlyContinue
}

# --- Toolchain xtensa (esp-14.2) ---------------------------------------------------------
$xtensaBase = Join-Path $env:IDF_TOOLS_PATH 'tools\xtensa-esp-elf'
$xtensaDir = Get-ChildItem $xtensaBase -Directory -Filter 'esp-*' -ErrorAction SilentlyContinue |
             Sort-Object Name -Descending | Select-Object -First 1
if ($xtensaDir) {
    $bin = Join-Path $xtensaDir.FullName 'xtensa-esp-elf\bin'
    if (Test-Path (Join-Path $bin 'xtensa-esp32s3-elf-gcc.exe')) { $env:Path = $bin + ';' + $env:Path }
}

$repo = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
$project = Join-Path 'code' 'Servo Bench'
& (Join-Path $repo 'idf55.ps1') $project @IdfArgs
exit $LASTEXITCODE
