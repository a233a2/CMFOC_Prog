$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$repoRoot = Split-Path -Parent $root

$candidates = @(
    (Join-Path $root '.venv\Scripts\python.exe'),
    (Join-Path $repoRoot 'host\.venv\Scripts\python.exe')
)

$pyExe = $null
foreach ($c in $candidates) {
    if (Test-Path -LiteralPath $c) {
        $pyExe = $c
        break
    }
}

if (-not $pyExe) {
    if (Get-Command uv -ErrorAction SilentlyContinue) {
        Push-Location $root
        try {
            & uv run --with PySide6 python -m cmfoc_flasher.main
            exit $LASTEXITCODE
        } finally {
            Pop-Location
        }
    }
    throw "未找到包含 PySide6 的 Python 环境，请先安装 PySide6 或运行 host/.venv。"
}

Push-Location $root
try {
    & $pyExe -m cmfoc_flasher.main
} finally {
    Pop-Location
}
