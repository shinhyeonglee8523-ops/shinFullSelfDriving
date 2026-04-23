param(
    [string]$PythonExe,
    [string]$CheckpointPath,
    [int]$Iterations = 1,
    [switch]$LaunchCarlaFirst,
    [string]$WorkspaceRoot = "E:\shinhyeong",
    [string]$CarlaRoot = "C:\CARLA_0.9.16"
)

$ErrorActionPreference = "Stop"

if ([string]::IsNullOrWhiteSpace($PythonExe)) {
    throw "Provide -PythonExe for the Bench2Drive loop."
}

if ([string]::IsNullOrWhiteSpace($CheckpointPath)) {
    throw "Provide -CheckpointPath for the VAD checkpoint."
}

$timestamp = Get-Date -Format "yyyyMMdd_HHmmss"
$loopRoot = Join-Path $WorkspaceRoot "artifacts\loops\dev10-eval\$timestamp"
New-Item -ItemType Directory -Force -Path $loopRoot | Out-Null

$checkScript = Join-Path $WorkspaceRoot "scripts\carla\check-install.ps1"
$launchScript = Join-Path $WorkspaceRoot "scripts\carla\launch-local.ps1"
$runEvalScript = Join-Path $WorkspaceRoot "scripts\bench2drive\run-vad-dev10.ps1"
$aggregateScript = Join-Path $WorkspaceRoot "scripts\bench2drive\aggregate-results.ps1"

for ($i = 1; $i -le $Iterations; $i++) {
    $iterDir = Join-Path $loopRoot ("iter-{0:D2}" -f $i)
    $evalDir = Join-Path $iterDir "eval"
    $metricDir = Join-Path $iterDir "metrics"
    $checkpointEndpoint = Join-Path $evalDir "eval.json"
    New-Item -ItemType Directory -Force -Path $evalDir | Out-Null
    New-Item -ItemType Directory -Force -Path $metricDir | Out-Null

    & powershell -ExecutionPolicy Bypass -File $checkScript -CarlaRoot $CarlaRoot *>&1 | Tee-Object -FilePath (Join-Path $iterDir "carla-check.json")
    if ($LASTEXITCODE -ne 0) {
        throw "CARLA install check failed at iteration $i"
    }

    if ($LaunchCarlaFirst) {
        & powershell -ExecutionPolicy Bypass -File $launchScript -CarlaRoot $CarlaRoot -Port 30000
        Start-Sleep -Seconds 15
    }

    & powershell -ExecutionPolicy Bypass -File $runEvalScript `
        -PythonExe $PythonExe `
        -CheckpointPath $CheckpointPath `
        -CheckpointEndpoint $checkpointEndpoint `
        -SavePath $evalDir *>&1 | Tee-Object -FilePath (Join-Path $iterDir "dev10-eval.log")
    if ($LASTEXITCODE -ne 0) {
        throw "Dev10 evaluation failed at iteration $i"
    }

    & powershell -ExecutionPolicy Bypass -File $aggregateScript `
        -PythonExe $PythonExe `
        -EvalFolder $evalDir `
        -MetricFolder $metricDir *>&1 | Tee-Object -FilePath (Join-Path $iterDir "aggregate.log")
    if ($LASTEXITCODE -ne 0) {
        throw "Result aggregation failed at iteration $i"
    }
}

Write-Host "Dev10 eval loop finished. Artifacts: $loopRoot"
