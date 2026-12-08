# Recompila solo lo que cambio y escribe solo la aplicacion (ota_0). Uso:  .\flash_rapido.ps1 [COM15]
# Para la primera carga de una placa, o si cambian particiones o bootloader, usa idf55.ps1 ... flash.
param([string]$Port = 'COM15', [switch]$SoloCompilar)
if (-not $env:IDF_PATH) { $env:IDF_PATH = "$env:USERPROFILE\esp\esp-idf" }
if (-not $env:IDF_TOOLS_PATH) { $env:IDF_TOOLS_PATH = "$env:USERPROFILE\esp\espressif" }
$py = (Get-ChildItem "$env:IDF_TOOLS_PATH\python_env\idf5.5_py*_env\Scripts\python.exe" | Select-Object -First 1).FullName
foreach ($l in (& $py "$env:IDF_PATH\tools\idf_tools.py" export --format key-value)) {
    if ($l -match '^([A-Za-z_][A-Za-z_0-9]*)=(.*)$') {
        [Environment]::SetEnvironmentVariable($Matches[1], $Matches[2].Replace('%PATH%', $env:PATH), 'Process')
    }
}
Set-Location $PSScriptRoot
$t = Get-Date
ninja -C build
if ($LASTEXITCODE -ne 0) { exit 1 }
if ($SoloCompilar) { 'compilado, sin flashear'; exit 0 }
& $py -m esptool --chip esp32p4 -p $Port -b 921600 write_flash 0xf000 build\ota_data_initial.bin 0x20000 build\wro_p4.bin
if ($LASTEXITCODE -ne 0) { exit 1 }
"flash rapido: {0:N0} s" -f ((Get-Date) - $t).TotalSeconds
