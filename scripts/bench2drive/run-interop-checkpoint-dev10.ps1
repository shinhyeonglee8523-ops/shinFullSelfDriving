param(
    [string]$PythonExe,
    [string]$RuntimeProfile = "",
    [string]$SaveName = "checkpoint-compat",
    [string]$PlanningOverlayProfile = "",
    [string]$CheckpointEndpoint = "E:\shinhyeong\artifacts\b2d\interop_checkpoint\dev10\eval.json",
    [string]$SavePath = "E:\shinhyeong\artifacts\b2d\interop_checkpoint\dev10\episodes",
    [string]$LogPath = "E:\shinhyeong\artifacts\logs\interop-checkpoint-dev10.log",
    [string]$PreflightOutput = "E:\shinhyeong\artifacts\b2d\interop_checkpoint\dev10\preflight.json",
    [double]$DesiredSpeedMps = 8.0,
    [string]$CarlaRoot = "C:\CARLA_0.9.16",
    [string]$Bench2DriveRoot = "E:\shinhyeong\third_party\Bench2Drive",
    [string]$RoutesXml = "E:\shinhyeong\third_party\Bench2Drive\leaderboard\data\drivetransformer_bench2drive_dev10.xml",
    [string]$AgentPath = "E:\shinhyeong\agents\interop_vad_agent.py",
    [int]$Port = 30000,
    [int]$TrafficManagerPort = 50000,
    [int]$GpuRank = 0,
    [switch]$AutoLaunchCarla
)

$ErrorActionPreference = "Stop"

if (-not [string]::IsNullOrWhiteSpace($RuntimeProfile)) {
    Write-Host "Ignoring -RuntimeProfile because the checkpoint runtime was removed; using the classical driver wrapper." -ForegroundColor Yellow
}

$runnerArgs = @(
    "-ExecutionPolicy", "Bypass",
    "-File", "E:\shinhyeong\scripts\bench2drive\run-interop-heuristic-dev10.ps1",
    "-PythonExe", $PythonExe,
    "-CarlaRoot", $CarlaRoot,
    "-Bench2DriveRoot", $Bench2DriveRoot,
    "-RoutesXml", $RoutesXml,
    "-AgentPath", $AgentPath,
    "-RuntimeName", "driver",
    "-DesiredSpeedMps", [string]$DesiredSpeedMps,
    "-PlanningOverlayProfile", $PlanningOverlayProfile,
    "-CheckpointEndpoint", $CheckpointEndpoint,
    "-SavePath", $SavePath,
    "-LogPath", $LogPath,
    "-PreflightOutput", $PreflightOutput,
    "-Port", [string]$Port,
    "-TrafficManagerPort", [string]$TrafficManagerPort,
    "-GpuRank", [string]$GpuRank
)

if ($AutoLaunchCarla.IsPresent) {
    $runnerArgs += "-AutoLaunchCarla"
}

powershell @runnerArgs

exit $LASTEXITCODE
