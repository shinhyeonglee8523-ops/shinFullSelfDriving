param(
    [string]$PythonExe,
    [string]$Bench2DriveRoot = "E:\shinhyeong\third_party\Bench2Drive",
    [string]$EvalFolder = "E:\shinhyeong\artifacts\b2d\vad\dev10",
    [string]$MetricFolder = "E:\shinhyeong\artifacts\b2d\vad\dev10\metrics"
)

$ErrorActionPreference = "Stop"

if ([string]::IsNullOrWhiteSpace($PythonExe)) {
    throw "Provide -PythonExe for the target Bench2Drive environment."
}

New-Item -ItemType Directory -Force -Path $MetricFolder | Out-Null

$mergeScript = Join-Path $Bench2DriveRoot "tools\merge_route_json.py"
$abilityScript = Join-Path $Bench2DriveRoot "tools\ability_benchmark.py"
$smoothnessScript = Join-Path $Bench2DriveRoot "tools\efficiency_smoothness_benchmark.py"
$mergeJson = Join-Path $EvalFolder "merge.json"

& $PythonExe $mergeScript -f $EvalFolder
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

& $PythonExe $abilityScript -r $mergeJson
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

& $PythonExe $smoothnessScript -f $mergeJson -m $MetricFolder
exit $LASTEXITCODE
