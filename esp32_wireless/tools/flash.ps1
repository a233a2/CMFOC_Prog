<#
.SYNOPSIS
  Flash CMFOC3 ESP32 Wireless Debug Firmware via UART0 (CP2102) and optionally open serial monitor.
#>
param(
    [string]$Port = "COM8",
    [switch]$Monitor
)

$ErrorActionPreference = "Stop"
$projRoot = Split-Path -Parent $PSScriptRoot
$pio = "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"
if (-not (Test-Path $pio)) {
    $pioCmd = Get-Command pio -ErrorAction SilentlyContinue
    if ($pioCmd) { $pio = $pioCmd.Source }
}

Push-Location $projRoot
try {
    if (Test-Path $pio) {
        Write-Host "Flashing ESP32 on $Port via PlatformIO (esptool @ 460800 bps)..." -ForegroundColor Cyan
        & $pio run -t upload --upload-port $Port
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        if ($Monitor) {
            & $pio device monitor --port $Port --baud 115200
        }
        exit 0
    }
    if (Get-Command idf.py -ErrorAction SilentlyContinue) {
        if ($Monitor) {
            idf.py -p $Port flash monitor
        } else {
            idf.py -p $Port flash
        }
        exit $LASTEXITCODE
    }
    Write-Error "Neither PlatformIO nor idf.py found."
    exit 1
}
finally {
    Pop-Location
}
