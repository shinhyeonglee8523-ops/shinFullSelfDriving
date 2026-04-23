$ErrorActionPreference = "Stop"

$python = Get-Command python -ErrorAction SilentlyContinue
if (-not $python) {
    $python = Get-Command py -ErrorAction SilentlyContinue
}

if (-not $python) {
    Write-Error "Python executable not found in PATH. Install Python or add it to PATH before running smoke tests."
}

if ($python.Name -eq "py") {
    & py -3 -m pytest -m smoke
    exit $LASTEXITCODE
}

& python -m pytest -m smoke
exit $LASTEXITCODE
