# Arranca el panel y abre el navegador: .\iniciar.ps1   (o .\iniciar.ps1 -NoBrowser)
#
# NO necesita internet: el panel es un servidor local (http://127.0.0.1:8765), el navegador es
# local, compilar/flashear usa el ESP-IDF instalado en este PC y el simulador se ensambla aqui.
# La unica red que se usa es la de la camara ESP32-S3 (su propio Wi-Fi "AutoNex-Cam"), y eso se
# elige desde la pestana Camara: mientras estas en esa red el PC se queda sin internet, es normal.
#
# Lo que hace, en orden:
#   1. Deja IDF_PATH, IDF_TOOLS_PATH y el toolchain xtensa en el PATH. Sin eso, la pestana
#      "Compilar y flashear" falla aunque el panel arranque (netsh/idf.py no los encuentra).
#   2. Comprueba las dependencias de Python y solo instala si falta alguna (asi, con todo ya
#      instalado, no toca la red).
#   3. Arranca panel.py, que abre el navegador en http://127.0.0.1:8765.
param([switch]$NoBrowser)

$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot

# -- 1. ESP-IDF de este PC (solo si la consola no lo trae ya)
if (-not $env:IDF_PATH) {
    foreach ($p in @("$env:USERPROFILE\esp\esp-idf", 'C:\esp\esp-idf', 'C:\Espressif\frameworks\esp-idf-v5.5')) {
        if (Test-Path (Join-Path $p 'tools\idf.py')) { $env:IDF_PATH = $p; break }
    }
}
if (-not $env:IDF_TOOLS_PATH) {
    foreach ($p in @("$env:USERPROFILE\esp\espressif", "$env:USERPROFILE\.espressif", 'C:\Espressif')) {
        if (Test-Path (Join-Path $p 'tools')) { $env:IDF_TOOLS_PATH = $p; break }
    }
}
if ($env:IDF_TOOLS_PATH) {
    $tc = Get-ChildItem (Join-Path $env:IDF_TOOLS_PATH 'tools\xtensa-esp-elf') -Directory -Filter 'esp-*' -ErrorAction SilentlyContinue |
          Sort-Object Name -Descending | Select-Object -First 1
    if ($tc) {
        $bin = Join-Path $tc.FullName 'xtensa-esp-elf\bin'
        if ((Test-Path (Join-Path $bin 'xtensa-esp32s3-elf-gcc.exe')) -and ($env:PATH -notlike "*$bin*")) {
            $env:PATH = "$bin;$env:PATH"
        }
    }
}
if ($env:IDF_PATH) { Write-Host "ESP-IDF: $env:IDF_PATH" }
else { Write-Warning 'No se encontro ESP-IDF: el panel arranca, pero "Compilar y flashear" no funcionara.' }

# -- 2. Dependencias de Python (instalar solo si falta algo)
python -c "import fastapi, uvicorn, serial, websockets" 2>$null
if ($LASTEXITCODE -ne 0) {
    Write-Host 'Faltan dependencias de Python; las instalo (esto si necesita internet)...'
    python -m pip install -r requirements.txt
    if ($LASTEXITCODE -ne 0) { throw 'No se pudieron instalar las dependencias de code\Panel\requirements.txt' }
}

# -- 3. Arranca el panel
$panelArgs = @()
if ($NoBrowser) { $panelArgs += '--no-browser' }
python panel.py @panelArgs
