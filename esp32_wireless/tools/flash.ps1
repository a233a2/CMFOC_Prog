<#
.SYNOPSIS
  Flash CMFOC3 Wireless Debug Firmware via UART0 and optionally open serial monitor.
  For CMFOC 3.1 Wi-Fi UART R02 (esp32c3_r02, J3 3-pin header without DTR/RTS),
  hold SW2 (BOOT) -> tap SW1 (RESET) -> release SW2 (BOOT) before running!
#>
param(
    [ValidateSet("esp32c3_r02", "esp32dev")]
    [string]$Env = "esp32c3_r02",
    [string]$Port = "",
    [switch]$Monitor
)

$ErrorActionPreference = "Stop"
$projRoot = Split-Path -Parent $PSScriptRoot
if ([string]::IsNullOrWhiteSpace($Port)) {
    $Port = if ($Env -eq "esp32c3_r02") { "COM10" } else { "COM8" }
}

$pio = "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"
if (-not (Test-Path $pio)) {
    $pioCmd = Get-Command pio -ErrorAction SilentlyContinue
    if ($pioCmd) { $pio = $pioCmd.Source }
}

Push-Location $projRoot
try {
    if (Test-Path $pio) {
        Write-Host "Flashing $Env on $Port via PlatformIO (esptool @ 460800 bps)..." -ForegroundColor Cyan
        & $pio run -e $Env -t upload --upload-port $Port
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
