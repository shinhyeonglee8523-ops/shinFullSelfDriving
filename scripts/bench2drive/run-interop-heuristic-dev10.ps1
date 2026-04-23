param(
    [string]$PythonExe,
    [string]$CarlaRoot = "C:\CARLA_0.9.16",
    [string]$Bench2DriveRoot = "E:\shinhyeong\third_party\Bench2Drive",
    [string]$RoutesXml = "E:\shinhyeong\third_party\Bench2Drive\leaderboard\data\drivetransformer_bench2drive_dev10.xml",
    [string]$AgentPath = "E:\shinhyeong\agents\interop_vad_agent.py",
    [string]$RuntimeName = "heuristic",
    [double]$DesiredSpeedMps = 8.0,
    [string]$PlanningOverlayProfile = "",
    [string]$CheckpointEndpoint = "E:\shinhyeong\artifacts\b2d\interop_heuristic\dev10\eval.json",
    [string]$SavePath = "E:\shinhyeong\artifacts\b2d\interop_heuristic\dev10\episodes",
    [string]$LogPath = "E:\shinhyeong\artifacts\logs\interop-heuristic-dev10.log",
    [string]$PreflightOutput = "E:\shinhyeong\artifacts\b2d\interop_heuristic\dev10\preflight.json",
    [int]$Port = 30000,
    [int]$TrafficManagerPort = 50000,
    [int]$GpuRank = 0,
    [switch]$AutoLaunchCarla
)

$ErrorActionPreference = "Stop"

if ([string]::IsNullOrWhiteSpace($PythonExe)) {
    throw "Provide -PythonExe for the target Bench2Drive environment."
}

$evaluatorPath = Join-Path $Bench2DriveRoot "leaderboard\leaderboard\leaderboard_evaluator.py"
$scenarioRunnerPath = Join-Path $Bench2DriveRoot "scenario_runner"
$leaderboardPath = Join-Path $Bench2DriveRoot "leaderboard"
$carlaPythonApiPath = Join-Path $CarlaRoot "PythonAPI"
$carlaAgentsPath = Join-Path $carlaPythonApiPath "carla"
$teamConfig = $RuntimeName
$preflightScript = "E:\shinhyeong\scripts\bench2drive\dev10-preflight.py"

New-Item -ItemType Directory -Force -Path ([System.IO.Path]::GetDirectoryName($CheckpointEndpoint)) | Out-Null
New-Item -ItemType Directory -Force -Path $SavePath | Out-Null
New-Item -ItemType Directory -Force -Path ([System.IO.Path]::GetDirectoryName($LogPath)) | Out-Null
New-Item -ItemType Directory -Force -Path ([System.IO.Path]::GetDirectoryName($PreflightOutput)) | Out-Null

$env:CARLA_ROOT = $CarlaRoot
$env:SCENARIO_RUNNER_ROOT = $scenarioRunnerPath
$env:LEADERBOARD_ROOT = $leaderboardPath
$env:CHALLENGE_TRACK_CODENAME = "SENSORS"
$env:RESUME = "True"
$env:SAVE_PATH = $SavePath
$env:FSD_SHELL_SAVE_PATH = $SavePath
$env:FSD_HEURISTIC_TARGET_SPEED_MPS = [string]$DesiredSpeedMps
$env:PYTHONUNBUFFERED = "1"
$env:PYTHONIOENCODING = "utf-8"
$env:PYTHONUTF8 = "1"
if ([string]::IsNullOrWhiteSpace($PlanningOverlayProfile)) {
    Remove-Item Env:FSD_PLANNING_OVERLAY_PROFILE -ErrorAction SilentlyContinue
} else {
    $env:FSD_PLANNING_OVERLAY_PROFILE = $PlanningOverlayProfile
}
$env:PYTHONPATH = @(
    $carlaAgentsPath,
    $carlaPythonApiPath,
    $leaderboardPath,
    (Join-Path $leaderboardPath "team_code"),
    $scenarioRunnerPath,
    $Bench2DriveRoot
) -join [IO.Path]::PathSeparator

if ($AutoLaunchCarla) {
    Remove-Item Env:B2D_SKIP_CARLA_LAUNCH -ErrorAction SilentlyContinue
} else {
    $env:B2D_SKIP_CARLA_LAUNCH = "1"
}

Set-Content -Path $LogPath -Value ("[{0}] Starting interop heuristic Dev10 run" -f (Get-Date -Format s))

& $PythonExe $preflightScript --routes $RoutesXml --carla-root $CarlaRoot --output $PreflightOutput
$preflightExitCode = $LASTEXITCODE
if ($preflightExitCode -ne 0) {
    "[{0}] Dev10 preflight failed with exit code {1}. See {2}" -f (Get-Date -Format s), $preflightExitCode, $PreflightOutput | Tee-Object -FilePath $LogPath -Append
    exit $preflightExitCode
}

$stdoutLogPath = [System.IO.Path]::ChangeExtension($LogPath, ".stdout.log")
$stderrLogPath = [System.IO.Path]::ChangeExtension($LogPath, ".stderr.log")
Remove-Item -LiteralPath $stdoutLogPath, $stderrLogPath -ErrorAction SilentlyContinue

$commandParts = @(
    '"' + $PythonExe + '"',
    '-W ignore::DeprecationWarning',
    '"' + $evaluatorPath + '"',
    '--routes="' + $RoutesXml + '"',
    '--repetitions=1',
    '--track=' + $env:CHALLENGE_TRACK_CODENAME,
    '--checkpoint="' + $CheckpointEndpoint + '"',
    '--agent="' + $AgentPath + '"',
    '--agent-config="' + $teamConfig + '"',
    '--debug=0',
    '--resume=' + $env:RESUME,
    '--port=' + $Port,
    '--traffic-manager-port=' + $TrafficManagerPort,
    '--gpu-rank=' + $GpuRank,
    '1>"' + $stdoutLogPath + '"',
    '2>"' + $stderrLogPath + '"'
)
$commandLine = $commandParts -join ' '
Push-Location $Bench2DriveRoot
try {
    & cmd.exe /d /c $commandLine
    $exitCode = $LASTEXITCODE
} finally {
    Pop-Location
}

if (Test-Path -LiteralPath $stdoutLogPath) {
    Get-Content -LiteralPath $stdoutLogPath | Tee-Object -FilePath $LogPath -Append | Out-Host
}
if (Test-Path -LiteralPath $stderrLogPath) {
    Get-Content -LiteralPath $stderrLogPath | Tee-Object -FilePath $LogPath -Append | Out-Host
}
"[{0}] Run exit code: {1}" -f (Get-Date -Format s), $exitCode | Tee-Object -FilePath $LogPath -Append

exit $exitCode
