param(
    [string]$CondaBat = "E:\shinhyeong\tools\miniforge3\condabin\conda.bat",
    [string]$EnvPath = "E:\shinhyeong\tools\envs\b2d_zoo"
)

$ErrorActionPreference = "Stop"

if (-not (Test-Path -LiteralPath $CondaBat)) {
    throw "Conda executable not found: $CondaBat"
}

$env:CONDA_PKGS_DIRS = "E:\shinhyeong\tools\miniforge3\pkgs"
$env:CONDA_ENVS_PATH = "E:\shinhyeong\tools\envs"
$env:CONDA_NOTICES_COLLECTION_ENABLED = "false"

& $CondaBat install -y -p $EnvPath -c "nvidia/label/cuda-11.8.0" cuda-toolkit
exit $LASTEXITCODE
