param(
    [string]$Version = '1.0.0'
)
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$root   = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$hostDir = Join-Path $root 'host'
$py     = Join-Path $hostDir '.venv\Scripts\python.exe'
$entry  = Join-Path $hostDir 'studio_entry.py'
$dist   = Join-Path $root 'dist'
$work   = Join-Path $root 'build\pyinstaller'
$name   = "CMFOC_Studio_v$Version"

if (-not (Test-Path -LiteralPath $py)) {
    throw "Python venv not found: $py"
}

Write-Host "Packaging $name.exe via PyInstaller..."
& $py -m PyInstaller `
    --noconfirm `
    --clean `
    --onefile `
    --windowed `
    --name $name `
    --paths $hostDir `
    --distpath $dist `
    --workpath $work `
    --specpath $work `
    --hidden-import PySide6.QtSvg `
    --hidden-import PySide6.QtOpenGL `
    --hidden-import PySide6.QtOpenGLWidgets `
    --hidden-import pyqtgraph `
    --hidden-import serial.tools.list_ports `
    --exclude-module tkinter `
    --exclude-module matplotlib `
    --exclude-module scipy `
    $entry

if ($LASTEXITCODE -ne 0) {
    throw "PyInstaller failed with exit code $LASTEXITCODE"
}

$exe = Join-Path $dist "$name.exe"
$fi  = Get-Item -LiteralPath $exe
$sha = (Get-FileHash -Algorithm SHA256 -LiteralPath $exe).Hash
Write-Host ("PACKAGE OK: {0} ({1:N2} MB)" -f $exe, ($fi.Length / 1MB))
Write-Host "SHA256: $sha"
