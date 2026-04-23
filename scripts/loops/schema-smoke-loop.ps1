param(
    [string]$PythonExe,
    [int]$Iterations = 1,
    [string]$WorkspaceRoot = "E:\shinhyeong"
)

$ErrorActionPreference = "Stop"

if ([string]::IsNullOrWhiteSpace($PythonExe)) {
    throw "Provide -PythonExe for the schema smoke loop."
}

$timestamp = Get-Date -Format "yyyyMMdd_HHmmss"
$loopRoot = Join-Path $WorkspaceRoot "artifacts\loops\schema-smoke\$timestamp"
New-Item -ItemType Directory -Force -Path $loopRoot | Out-Null

for ($i = 1; $i -le $Iterations; $i++) {
    $iterDir = Join-Path $loopRoot ("iter-{0:D2}" -f $i)
    New-Item -ItemType Directory -Force -Path $iterDir | Out-Null

    $logPath = Join-Path $iterDir "pytest-smoke.log"
    Push-Location $WorkspaceRoot
    try {
        & $PythonExe -m pytest -m smoke -p no:cacheprovider *>&1 | Tee-Object -FilePath $logPath
        if ($LASTEXITCODE -ne 0) {
            throw "Schema smoke loop failed at iteration $i"
        }
    } finally {
        Pop-Location
    }
}

Write-Host "Schema smoke loop finished. Logs: $loopRoot"
