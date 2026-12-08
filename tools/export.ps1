param(
    [Parameter(Mandatory = $true)]
    [string]$ElfFile,
    [string]$GccRoot = ''
)
$ErrorActionPreference = 'Stop'

if (-not $GccRoot) { $GccRoot = Join-Path $env:USERPROFILE '.eide\tools\gcc_arm' }
$objcopy = Join-Path $GccRoot 'bin\arm-none-eabi-objcopy.exe'
$sizeExe = Join-Path $GccRoot 'bin\arm-none-eabi-size.exe'
if (-not (Test-Path -LiteralPath $objcopy)) {
    $objcopy = (Get-Command arm-none-eabi-objcopy -ErrorAction Stop).Source
    $sizeExe = (Get-Command arm-none-eabi-size -ErrorAction Stop).Source
}

$base = [IO.Path]::ChangeExtension($ElfFile, $null).TrimEnd('.')
& $objcopy -O ihex   $ElfFile ($base + '.hex')
& $objcopy -O binary $ElfFile ($base + '.bin')
& $sizeExe $ElfFile
