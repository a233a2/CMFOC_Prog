$ErrorActionPreference = 'Stop'
$hostDir = $PSScriptRoot
$py = Join-Path $hostDir '.venv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $py)) {
    throw "Python venv not found at $py. Run 'uv venv --python 3.12 .venv; uv pip install --python .venv\Scripts\python.exe PySide6 pyqtgraph pyserial numpy' inside host/."
}
$env:PYTHONPATH = $hostDir
& $py -m cmfoc_studio.main @args
