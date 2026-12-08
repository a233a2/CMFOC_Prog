<#
.SYNOPSIS
  Build CMFOC3 ESP32 Wireless Debug Firmware (ESP-IDF target: esp32).
  Supports PlatformIO (default on this workstation) and native ESP-IDF (idf.py).
#>
param(
    [switch]$UseNativeIdf
)

$ErrorActionPreference = "Stop"
$projRoot = Split-Path -Parent $PSScriptRoot

Write-Host "[1/2] Validating offline mobile WebUI assets..." -ForegroundColor Cyan
python "$PSScriptRoot\check_web_ui.py"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Push-Location $projRoot
try {
    if ($UseNativeIdf -or (Get-Command idf.py -ErrorAction SilentlyContinue)) {
        if ($UseNativeIdf) {
            Write-Host "[2/2] Building with native idf.py (target: esp32)..." -ForegroundColor Cyan
            idf.py set-target esp32
            if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
            idf.py build
            exit $LASTEXITCODE
        }
    }

    $pio = "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"
    if (-not (Test-Path $pio)) {
        $pioCmd = Get-Command pio -ErrorAction SilentlyContinue
        if ($pioCmd) { $pio = $pioCmd.Source }
    }
    if (-not (Test-Path $pio)) {
        Write-Error "Neither PlatformIO (pio.exe) nor native idf.py was found. Install PlatformIO or ESP-IDF."
        exit 1
    }

    Write-Host "[2/2] Building ESP-IDF firmware via PlatformIO..." -ForegroundColor Cyan
    & $pio run
    exit $LASTEXITCODE
}
finally {
    Pop-Location
}
