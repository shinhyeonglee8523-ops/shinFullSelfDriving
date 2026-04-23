param(
    [string]$CarlaRoot = "C:\CARLA_0.9.16",
    [int]$Port = 30000,
    [string]$QualityLevel = "Low",
    [int]$GraphicsAdapter = 0,
    [switch]$NoGraphicsAdapter
)

$ErrorActionPreference = "Stop"

$exePath = Join-Path $CarlaRoot "CarlaUE4.exe"
if (-not (Test-Path -LiteralPath $exePath)) {
    throw "CARLA executable not found: $exePath"
}

$arguments = @(
    "-RenderOffScreen",
    "-nosound",
    "-quality-level=$QualityLevel",
    "-carla-rpc-port=$Port"
)

if (-not $NoGraphicsAdapter) {
    $arguments += "-graphicsadapter=$GraphicsAdapter"
}

Write-Host "Launching CARLA from $exePath"
Write-Host "Arguments: $($arguments -join ' ')"

Start-Process -FilePath $exePath -ArgumentList $arguments -WorkingDirectory $CarlaRoot

