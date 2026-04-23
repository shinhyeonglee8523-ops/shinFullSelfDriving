param(
    [string]$PythonExe = "E:\shinhyeong\tools\envs\b2d_0916_py312\Scripts\python.exe",
    [string]$CarlaRoot = "C:\CARLA_0.9.16",
    [string]$Bench2DriveRoot = "E:\shinhyeong\third_party\Bench2Drive",
    [string]$Town = "Town10HD",
    [string]$RuntimeName = "heuristic",
    [string]$RuntimeProfile = "",
    [string]$PlanningOverlayProfile = "",
    [string]$RoutesXml = "E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\routes.xml",
    [string]$RoutesSummary = "E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\routes.summary.json",
    [string]$CheckpointEndpoint = "E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\eval.json",
    [string]$SavePath = "E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\episodes",
    [string]$ReportOutput = "E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\route_replay_report.json",
    [string]$LogPath = "E:\shinhyeong\artifacts\logs\interop-local-0916.log",
    [string]$PreflightOutput = "E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\preflight.json",
    [int]$RouteCount = 2,
    [double]$MinDistanceM = 80.0,
    [int]$Port = 30000,
    [int]$TrafficManagerPort = 50000,
    [int]$GpuRank = 0
)

$ErrorActionPreference = "Stop"

$activeBaselineProfile = "E:\shinhyeong\configs\runtime_profiles\vad-local-0916-active-baseline.json"
if ([string]::IsNullOrWhiteSpace($RuntimeProfile)) {
    if (Test-Path -LiteralPath $activeBaselineProfile) {
        $RuntimeProfile = $activeBaselineProfile
    } else {
        $RuntimeProfile = "E:\shinhyeong\configs\runtime_profiles\vad-local-0916-smoother-v1.json"
    }
}

New-Item -ItemType Directory -Force -Path ([System.IO.Path]::GetDirectoryName($RoutesXml)) | Out-Null
New-Item -ItemType Directory -Force -Path ([System.IO.Path]::GetDirectoryName($RoutesSummary)) | Out-Null

& $PythonExe "E:\shinhyeong\scripts\bench2drive\build-local-0916-routes.py" `
    --host 127.0.0.1 `
    --port $Port `
    --town $Town `
    --output $RoutesXml `
    --summary-output $RoutesSummary `
    --route-count $RouteCount `
    --min-distance-m $MinDistanceM

if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

$runtimeKey = $RuntimeName.Trim().ToLowerInvariant()
if ($runtimeKey -eq "checkpoint") {
    $runnerArgs = @(
        "-ExecutionPolicy", "Bypass",
        "-File", "E:\shinhyeong\scripts\bench2drive\run-interop-checkpoint-dev10.ps1",
        "-PythonExe", $PythonExe,
        "-RuntimeProfile", $RuntimeProfile,
        "-SaveName", ("local-0916-" + [IO.Path]::GetFileNameWithoutExtension($RuntimeProfile)),
        "-CarlaRoot", $CarlaRoot,
        "-Bench2DriveRoot", $Bench2DriveRoot,
        "-RoutesXml", $RoutesXml,
        "-CheckpointEndpoint", $CheckpointEndpoint,
        "-SavePath", $SavePath,
        "-LogPath", $LogPath,
        "-PreflightOutput", $PreflightOutput,
        "-Port", [string]$Port,
        "-TrafficManagerPort", [string]$TrafficManagerPort,
        "-GpuRank", [string]$GpuRank
    )
    if (-not [string]::IsNullOrWhiteSpace($PlanningOverlayProfile)) {
        $runnerArgs += @("-PlanningOverlayProfile", $PlanningOverlayProfile)
    }
    powershell @runnerArgs
} else {
    $runnerArgs = @(
        "-ExecutionPolicy", "Bypass",
        "-File", "E:\shinhyeong\scripts\bench2drive\run-interop-heuristic-dev10.ps1",
        "-PythonExe", $PythonExe,
        "-CarlaRoot", $CarlaRoot,
        "-Bench2DriveRoot", $Bench2DriveRoot,
        "-RoutesXml", $RoutesXml,
        "-CheckpointEndpoint", $CheckpointEndpoint,
        "-SavePath", $SavePath,
        "-LogPath", $LogPath,
        "-PreflightOutput", $PreflightOutput,
        "-Port", [string]$Port,
        "-TrafficManagerPort", [string]$TrafficManagerPort,
        "-GpuRank", [string]$GpuRank
    )
    if (-not [string]::IsNullOrWhiteSpace($PlanningOverlayProfile)) {
        $runnerArgs += @("-PlanningOverlayProfile", $PlanningOverlayProfile)
    }
    powershell @runnerArgs
}

$runExitCode = $LASTEXITCODE

if ((Test-Path -LiteralPath $SavePath) -and (Test-Path -LiteralPath "E:\shinhyeong\scripts\loops\route_replay_report.py")) {
    & $PythonExe "E:\shinhyeong\scripts\loops\route_replay_report.py" `
        $SavePath `
        $ReportOutput `
        $CheckpointEndpoint
}

exit $runExitCode
