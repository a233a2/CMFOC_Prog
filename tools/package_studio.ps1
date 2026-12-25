param(
    [string]$Version = ''
)
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$root    = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$hostDir = Join-Path $root 'host'
$py      = Join-Path $hostDir '.venv\Scripts\python.exe'
$entry   = Join-Path $hostDir 'studio_entry.py'
$dist    = Join-Path $root 'dist'
$work    = Join-Path $root 'build\pyinstaller'

if (-not (Test-Path -LiteralPath $py)) {
    throw "Python venv not found: $py"
}

if ([string]::IsNullOrWhiteSpace($Version)) {
    $Version = (& $py -c "import sys; sys.path.insert(0, r'$hostDir'); import cmfoc_studio; print(cmfoc_studio.__version__)").Trim()
}
$name = "CMFOC_Studio_v$Version"

# Query Python's own base prefix & DLLs directory and isolate PATH so PyInstaller
# never pulls incompatible libssl/libcrypto/CRT DLLs from MySQL, TeXLive, etc.
# (Required for reliable HTTPS requests to GitHub Releases inside the standalone .exe.)
$pyBase      = (& $py -c "import sys; print(sys.base_prefix)").Trim()
$pyDlls      = Join-Path $pyBase 'DLLs'
$venvScripts = Join-Path $hostDir '.venv\Scripts'
$origPath    = $env:PATH
$env:PATH    = "$venvScripts;$pyDlls;$pyBase;$env:SystemRoot\System32;$env:SystemRoot"

$extraBinArgs = @()
foreach ($dllName in @('libssl-3-x64.dll', 'libcrypto-3-x64.dll')) {
    $dllPath = Join-Path $pyDlls $dllName
    if (Test-Path -LiteralPath $dllPath) {
        $extraBinArgs += @('--add-binary', "$dllPath;.")
    }
}

Write-Host "Packaging $name.exe (clean Python SSL DLL PATH) via PyInstaller..."
try {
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
        @extraBinArgs `
        --hidden-import PySide6.QtSvg `
        --hidden-import PySide6.QtMultimedia `
        --hidden-import PySide6.QtOpenGL `
        --hidden-import PySide6.QtOpenGLWidgets `
        --hidden-import pyqtgraph `
        --hidden-import serial.tools.list_ports `
        --exclude-module tkinter `
        --exclude-module matplotlib `
        --exclude-module scipy `
        $entry
} finally {
    $env:PATH = $origPath
}

if ($LASTEXITCODE -ne 0) {
    throw "PyInstaller failed with exit code $LASTEXITCODE"
}

$exe    = Join-Path $dist "$name.exe"
$fi     = Get-Item -LiteralPath $exe
$sha    = (Get-FileHash -Algorithm SHA256 -LiteralPath $exe).Hash.ToLowerInvariant()
$shaTxt = Join-Path $dist "${name}_SHA256SUMS.txt"
"$sha  $name.exe" | Set-Content -LiteralPath $shaTxt -Encoding ASCII

Write-Host ("PACKAGE OK: {0} ({1:N2} MB)" -f $exe, ($fi.Length / 1MB))
Write-Host "SHA256: $sha"
Write-Host "SHA256SUMS: $shaTxt"
