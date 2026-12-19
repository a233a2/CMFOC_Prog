param(
    [string]$Version = ''
)
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$root       = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$flasherDir = Join-Path $root 'flasher'
$py         = Join-Path $root 'host\.venv\Scripts\python.exe'
$entry      = Join-Path $flasherDir 'flasher_entry.py'
$dist       = Join-Path $root 'dist'
$work       = Join-Path $root 'build\pyinstaller_flasher'
$stageOcd   = Join-Path $work 'bundled_openocd'

if (-not (Test-Path -LiteralPath $py)) {
    throw "Python venv not found: $py"
}
if ([string]::IsNullOrWhiteSpace($Version)) {
    $Version = (& $py -c "import sys; sys.path.insert(0, r'$flasherDir'); from cmfoc_flasher.core.config import APP_VERSION; print(APP_VERSION)").Trim()
}
$name       = "CMFOC_Flasher_v$Version"

$openocdRoot = Join-Path $root '.tools\openocd'
$openocdBin  = Join-Path $openocdRoot 'bin'
$openocdScr  = Join-Path $openocdRoot 'openocd\scripts'
$targetCfg   = Join-Path $flasherDir 'config\gd32f527rm.cfg'
$iconSvg     = Join-Path $flasherDir 'cmfoc_flasher\ui\cmfoc_icon.svg'

if (-not (Test-Path -LiteralPath $py)) {
    throw "Python venv not found: $py"
}
if (-not (Test-Path -LiteralPath (Join-Path $openocdBin 'openocd.exe'))) {
    throw "OpenOCD not found at $openocdBin"
}

# Stage minimal OpenOCD bundle (openocd.exe + DLLs + minimal CMSIS-DAP/SWD scripts + license)
if (Test-Path -LiteralPath $stageOcd) {
    Remove-Item -LiteralPath $stageOcd -Recurse -Force
}
New-Item -ItemType Directory -Force -Path `
    (Join-Path $stageOcd 'bin'), `
    (Join-Path $stageOcd 'scripts\interface'), `
    (Join-Path $stageOcd 'scripts\target') | Out-Null

Copy-Item -Path (Join-Path $openocdBin '*') -Destination (Join-Path $stageOcd 'bin') -Force
Copy-Item -LiteralPath (Join-Path $openocdScr 'interface\cmsis-dap.cfg') -Destination (Join-Path $stageOcd 'scripts\interface\cmsis-dap.cfg') -Force
Copy-Item -LiteralPath (Join-Path $openocdScr 'target\swj-dp.tcl') -Destination (Join-Path $stageOcd 'scripts\target\swj-dp.tcl') -Force
Copy-Item -LiteralPath (Join-Path $openocdScr 'mem_helper.tcl') -Destination (Join-Path $stageOcd 'scripts\mem_helper.tcl') -Force
if (Test-Path -LiteralPath (Join-Path $openocdRoot 'README.md')) {
    Copy-Item -LiteralPath (Join-Path $openocdRoot 'README.md') -Destination (Join-Path $stageOcd 'OPENOCD_README.md') -Force
}

# Query Python's own base prefix & DLLs directory and isolate PATH so PyInstaller
# never pulls incompatible libssl/libcrypto/CRT DLLs from MySQL, TeXLive, etc.
$pyBase = (& $py -c "import sys; print(sys.base_prefix)").Trim()
$pyDlls = Join-Path $pyBase 'DLLs'
$venvScripts = Join-Path $root 'host\.venv\Scripts'
$origPath = $env:PATH
$env:PATH = "$venvScripts;$pyDlls;$pyBase;$env:SystemRoot\System32;$env:SystemRoot"

$extraBinArgs = @()
foreach ($dllName in @('libssl-3-x64.dll', 'libcrypto-3-x64.dll')) {
    $dllPath = Join-Path $pyDlls $dllName
    if (Test-Path -LiteralPath $dllPath) {
        $extraBinArgs += @('--add-binary', "$dllPath;.")
    }
}

Write-Host "Packaging $name.exe (with bundled OpenOCD + GD32F527RM cfg, clean Python DLL PATH) via PyInstaller..."
try {
    & $py -m PyInstaller `
        --noconfirm `
        --clean `
        --onefile `
        --windowed `
        --name $name `
        --paths $flasherDir `
        --distpath $dist `
        --workpath $work `
        --specpath $work `
        @extraBinArgs `
        --add-data "$stageOcd;bundled_openocd" `
        --add-data "$targetCfg;config" `
        --add-data "$iconSvg;ui" `
        --hidden-import PySide6.QtSvg `
        --exclude-module tkinter `
        --exclude-module matplotlib `
        --exclude-module scipy `
        --exclude-module numpy `
        --exclude-module pyqtgraph `
        --exclude-module serial `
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
