param(
    [string]$CarlaRoot = "C:\CARLA_0.9.16"
)

$ErrorActionPreference = "Stop"

function Test-AnyPath {
    param([string[]]$Candidates)
    foreach ($candidate in $Candidates) {
        if (Test-Path -LiteralPath $candidate) {
            return $true
        }
    }
    return $false
}

$exePath = Join-Path $CarlaRoot "CarlaUE4.exe"
$pythonApiPath = Join-Path $CarlaRoot "PythonAPI"
$wheelCandidates = Get-ChildItem (Join-Path $pythonApiPath "carla\dist") -Filter "*.whl" -ErrorAction SilentlyContinue

$additionalMapTown06 = Test-AnyPath @(
    (Join-Path $CarlaRoot "CarlaUE4\Content\Carla\Maps\Town06.umap"),
    (Join-Path $CarlaRoot "CarlaUE4\Content\Carla\Maps\Town06_Opt.umap")
)
$additionalMapTown07 = Test-AnyPath @(
    (Join-Path $CarlaRoot "CarlaUE4\Content\Carla\Maps\Town07.umap"),
    (Join-Path $CarlaRoot "CarlaUE4\Content\Carla\Maps\Town07_Opt.umap")
)

$result = [ordered]@{
    carla_root = $CarlaRoot
    carla_root_exists = Test-Path -LiteralPath $CarlaRoot
    exe_exists = Test-Path -LiteralPath $exePath
    python_api_exists = Test-Path -LiteralPath $pythonApiPath
    wheel_count = @($wheelCandidates).Count
    wheel_names = @($wheelCandidates | Select-Object -ExpandProperty Name)
    additional_maps_town06_present = $additionalMapTown06
    additional_maps_town07_present = $additionalMapTown07
    additional_maps_gate_pass = ($additionalMapTown06 -and $additionalMapTown07)
}

$result | ConvertTo-Json -Depth 5

