param(
    [ValidateSet('CMFOC30_Release', 'CMFOC30_Debug', 'CMFOC31_Release', 'CMFOC31_Debug')]
    [string]$Target = 'CMFOC30_Release',
    [switch]$ProbeOnly
)
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$root = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))

# Locate GD32F527-capable OpenOCD (local .tools first, then sibling workspace fallback)
$candidates = @(
    (Join-Path $root '.tools\openocd'),
    (Join-Path (Split-Path -Parent (Split-Path -Parent $root)) 'CMFOC3_LED_Blink_EIDE\.tools\openocd')
)
$openocdRoot = $null
foreach ($c in $candidates) {
    if (Test-Path -LiteralPath (Join-Path $c 'bin\openocd.exe')) {
        $openocdRoot = $c
        break
    }
}
if (-not $openocdRoot) {
    throw "GD32F527 OpenOCD not found in: $($candidates -join ', ')"
}

$openocd   = Join-Path $openocdRoot 'bin\openocd.exe'
$scripts   = Join-Path $openocdRoot 'openocd\scripts'
$targetCfg = Join-Path $root '.eide\gd32f527rm.cfg'
$image     = Join-Path $root ("build\" + $Target + '\CMFOC_Prog.hex')

$opts = @(
    '-s', $scripts,
    '-f', 'interface/cmsis-dap.cfg',
    '-f', $targetCfg,
    '-c', 'gdb port disabled',
    '-c', 'telnet port disabled',
    '-c', 'tcl port disabled'
)

if ($ProbeOnly) {
    $opts += @('-c', 'reset_config srst_only srst_nogate connect_deassert_srst', '-c', 'init', '-c', 'targets', '-c', 'shutdown')
} else {
    if (-not (Test-Path -LiteralPath $image)) {
        throw "Firmware not built: $image. Run .\tools\build.ps1 -Target $Target first."
    }
    $stageHex = Join-Path $env:TEMP 'cmfoc_prog_stage.hex'
    Copy-Item -LiteralPath $image -Destination $stageHex -Force
    $imagePath = (Resolve-Path -LiteralPath $stageHex).Path.Replace('\', '/')
    $opts += @(
        '-c', ('program {' + $imagePath + '} verify'),
        '-c', 'reset halt',
        '-c', 'cortex_m vector_catch none',
        '-c', 'resume',
        '-c', 'sleep 250',
        '-c', 'poll',
        '-c', 'if {![string equal [gd32f527rm.cpu curstate] running]} { error {GD32 did not resume after programming} }',
        '-c', 'shutdown'
    )
}

& $openocd @opts
if ($LASTEXITCODE -ne 0) { throw "OpenOCD failed with exit code $LASTEXITCODE" }
Write-Host "FLASH/PROBE OK [$Target]"
