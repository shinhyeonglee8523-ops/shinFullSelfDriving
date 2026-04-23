param(
    [string]$PythonExe,
    [string]$CarlaRoot = "C:\CARLA_0.9.16",
    [string]$Bench2DriveRoot = "E:\shinhyeong\third_party\Bench2Drive",
    [string]$Bench2DriveZooRoot = "E:\shinhyeong\third_party\Bench2DriveZoo",
    [string]$RoutesXml = "E:\shinhyeong\third_party\Bench2Drive\leaderboard\data\drivetransformer_bench2drive_dev10.xml",
    [string]$AgentPath = "E:\shinhyeong\third_party\Bench2DriveZoo\team_code\vad_b2d_agent.py",
    [string]$ConfigPath = "E:\shinhyeong\third_party\Bench2DriveZoo\adzoo\vad\configs\VAD\VAD_base_e2e_b2d.py",
    [string]$CheckpointPath,
    [string]$CheckpointEndpoint = "E:\shinhyeong\artifacts\b2d\vad\dev10\eval.json",
    [string]$SavePath = "E:\shinhyeong\artifacts\b2d\vad\dev10",
    [int]$Port = 30000,
    [int]$TrafficManagerPort = 50000,
    [int]$GpuRank = 0,
    [switch]$AutoLaunchCarla
)

$ErrorActionPreference = "Stop"

if ([string]::IsNullOrWhiteSpace($PythonExe)) {
    throw "Provide -PythonExe for the target Bench2Drive environment."
}

if ([string]::IsNullOrWhiteSpace($CheckpointPath)) {
    throw "Provide -CheckpointPath for the VAD model checkpoint."
}

$evaluatorPath = Join-Path $Bench2DriveRoot "leaderboard\leaderboard\leaderboard_evaluator.py"
$scenarioRunnerPath = Join-Path $Bench2DriveRoot "scenario_runner"
$leaderboardPath = Join-Path $Bench2DriveRoot "leaderboard"
$carlaPythonApiPath = Join-Path $CarlaRoot "PythonAPI"
$carlaAgentsPath = Join-Path $carlaPythonApiPath "carla"
$thirdPartyRoot = Split-Path $Bench2DriveZooRoot -Parent
$teamConfig = "$ConfigPath+$CheckpointPath"

New-Item -ItemType Directory -Force -Path $SavePath | Out-Null
New-Item -ItemType Directory -Force -Path ([System.IO.Path]::GetDirectoryName($CheckpointEndpoint)) | Out-Null

$env:CARLA_ROOT = $CarlaRoot
$env:SCENARIO_RUNNER_ROOT = $scenarioRunnerPath
$env:LEADERBOARD_ROOT = $leaderboardPath
$env:CHALLENGE_TRACK_CODENAME = "SENSORS"
$env:RESUME = "True"
$env:IS_BENCH2DRIVE = "True"
$env:PLANNER_TYPE = "only_traj"
$env:PYTHONPATH = @(
    $carlaAgentsPath,
    $carlaPythonApiPath,
    $leaderboardPath,
    (Join-Path $leaderboardPath "team_code"),
    $scenarioRunnerPath,
    $thirdPartyRoot,
    $Bench2DriveZooRoot,
    $Bench2DriveRoot
) -join [IO.Path]::PathSeparator

if ($AutoLaunchCarla) {
    Remove-Item Env:B2D_SKIP_CARLA_LAUNCH -ErrorAction SilentlyContinue
} else {
    $env:B2D_SKIP_CARLA_LAUNCH = "1"
}

& $PythonExe $evaluatorPath `
    --routes=$RoutesXml `
    --repetitions=1 `
    --track=$env:CHALLENGE_TRACK_CODENAME `
    --checkpoint=$CheckpointEndpoint `
    --agent=$AgentPath `
    --agent-config=$teamConfig `
    --debug=0 `
    --resume=$env:RESUME `
    --port=$Port `
    --traffic-manager-port=$TrafficManagerPort `
    --gpu-rank=$GpuRank

exit $LASTEXITCODE
