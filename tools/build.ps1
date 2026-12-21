param(
    [ValidateSet('CMFOC30_Release', 'CMFOC30_Debug', 'CMFOC31_Release', 'CMFOC31_Debug')]
    [string]$Target = 'CMFOC30_Release',
    [string]$GccRoot = '',
    [switch]$Clean
)
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$root = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$fw   = Join-Path $root 'firmware'

if (-not $GccRoot) {
    $GccRoot = Join-Path $env:USERPROFILE '.eide\tools\gcc_arm'
}
$bin = Join-Path $GccRoot 'bin'
$gcc = Join-Path $bin 'arm-none-eabi-gcc.exe'
if (-not (Test-Path -LiteralPath $gcc)) {
    $gcc = (Get-Command arm-none-eabi-gcc -ErrorAction Stop).Source
    $bin = Split-Path -Parent $gcc
}

$outDir = Join-Path $root ("build\" + $Target)
$objDir = Join-Path $outDir 'obj'
if ($Clean -and (Test-Path -LiteralPath $outDir)) {
    Remove-Item -LiteralPath $outDir -Recurse -Force
}
New-Item -ItemType Directory -Force -Path $objDir | Out-Null

$srcDirs = @(
    'app',
    'bsp',
    'devices',
    'foc',
    'user_algos',
    'protocol',
    'Startup',
    'Drivers\GD32F527\Source'
)

$sources = @()
foreach ($rel in $srcDirs) {
    $dir = Join-Path $fw $rel
    if (Test-Path -LiteralPath $dir) {
        $files = Get-ChildItem -LiteralPath $dir -File | Where-Object {
            $_.Extension -in @('.c', '.S')
        } | Sort-Object Name
        foreach ($f in $files) { $sources += $f.FullName }
    }
}
if ($sources.Count -eq 0) { throw "No source files found under $fw" }

$incDirs = @(
    'app', 'bsp', 'devices', 'foc', 'user_algos', 'protocol',
    'Drivers\CMSIS\Include',
    'Drivers\CMSIS\GD32F527\Include',
    'Drivers\GD32F527\Include'
)

$optFlag = if ($Target -like '*Debug*') { '-Og' } else { '-O2' }
$hwMacro = if ($Target -like 'CMFOC31_*') { '-DCMFOC_HW_REV_31' } else { '-DCMFOC_HW_REV_30' }
$arch    = @('-mcpu=cortex-m33', '-mthumb', '-mfpu=fpv5-sp-d16', '-mfloat-abi=hard')
$common  = $arch + @(
    $optFlag, '-g3', '-ffunction-sections', '-fdata-sections', '-fno-math-errno',
    '-DGD32F527', '-DHXTAL_VALUE=8000000U', '-DCMFOC3_CLOCK_200M', $hwMacro
)
if ($Target -like '*Debug*') { $common += '-DDEBUG' }
foreach ($inc in $incDirs) {
    $common += ('-I' + (Join-Path $fw $inc))
}

$image   = Join-Path $outDir 'CMFOC_Prog'
$objects = @()

Write-Host "Building CMFOC_Prog [$Target] ($($sources.Count) translation units)..."
foreach ($src in $sources) {
    $relName = $src.Substring($fw.Length + 1).Replace('\', '__')
    $obj     = Join-Path $objDir ($relName + '.o')
    $isVendor = $src -like '*\Drivers\*' -or $src -like '*\Startup\*'
    $warnFlags = if ($isVendor) { @('-Wall') } else { @('-Wall', '-Wextra', '-Werror') }
    $flags = $common + $warnFlags + @('-c', $src, '-o', $obj)
    if ($src.EndsWith('.c')) { $flags += '-std=c11' }
    & $gcc @flags
    if ($LASTEXITCODE -ne 0) { throw "Compile failed: $src" }
    $objects += $obj
}

$ldScript = Join-Path $fw 'Linker\gd32f527xM_flash.ld'
& $gcc @arch -nostartfiles '--specs=nano.specs' '--specs=nosys.specs' '-u' '_printf_float' `
    "-T$ldScript" '-Wl,--gc-sections' "-Wl,-Map=$image.map" `
    '-Wl,--print-memory-usage' -o "$image.elf" @objects -lm
if ($LASTEXITCODE -ne 0) { throw 'Link failed.' }

& (Join-Path $bin 'arm-none-eabi-objcopy.exe') -O ihex "$image.elf" "$image.hex"
if ($LASTEXITCODE -ne 0) { throw 'HEX export failed.' }
& (Join-Path $bin 'arm-none-eabi-objcopy.exe') -O binary "$image.elf" "$image.bin"
if ($LASTEXITCODE -ne 0) { throw 'BIN export failed.' }
& (Join-Path $bin 'arm-none-eabi-size.exe') "$image.elf"
if ($LASTEXITCODE -ne 0) { throw 'Size check failed.' }

$hexHash = (Get-FileHash -Algorithm SHA256 "$image.hex").Hash
$elfHash = (Get-FileHash -Algorithm SHA256 "$image.elf").Hash
Write-Host "BUILD OK [$Target]"
Write-Host "HEX: $image.hex"
Write-Host "HEX SHA256: $hexHash"
Write-Host "ELF SHA256: $elfHash"
