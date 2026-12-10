# Arranca el panel y abre el navegador: .\iniciar.ps1
Set-Location $PSScriptRoot
python -m pip install -q -r requirements.txt
python panel.py
