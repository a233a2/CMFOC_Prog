<#
.SYNOPSIS
  Build CMFOC3 Wireless Debug Firmware.
  Default env: esp32c3_r02 (CMFOC 3.1 | Wi-Fi UART R02, ESP32-C3-MINI-1-H4X).
  Also supports: esp32dev (ESP32-WROOM-32 dev board).
#>
param(
    [ValidateSet("esp32c3_r02", "esp32dev")]
    [string]$Env = "esp32c3_r02",
    [switch]$UseNativeIdf
)

$ErrorActionPreference = "Stop"
$projRoot = Split-Path -Parent $PSScriptRoot
$idfTarget = if ($Env -eq "esp32c3_r02") { "esp32c3" } else { "esp32" }

Write-Host "[1/2] Validating offline mobile WebUI assets..." -ForegroundColor Cyan
python "$PSScriptRoot\check_web_ui.py"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Push-Location $projRoot
try {
    if ($UseNativeIdf) {
        if (-not (Get-Command idf.py -ErrorAction SilentlyContinue)) {
            Write-Error "idf.py was not found on PATH."
            exit 1
        }
        Write-Host "[2/2] Building with native idf.py (target: $idfTarget)..." -ForegroundColor Cyan
        idf.py set-target $idfTarget
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        idf.py build
        exit $LASTEXITCODE
    }

    $pio = "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"
    if (-not (Test-Path $pio)) {
        $pioCmd = Get-Command pio -ErrorAction SilentlyContinue
        if ($pioCmd) { $pio = $pioCmd.Source }
    }
    if (-not (Test-Path $pio)) {
        Write-Error "Neither PlatformIO (pio.exe) nor native idf.py was found."
        exit 1
    }

    Write-Host "[2/2] Building ESP-IDF firmware via PlatformIO (env: $Env, target: $idfTarget)..." -ForegroundColor Cyan
    & $pio run -e $Env
    exit $LASTEXITCODE
}
finally {
    Pop-Location
}
