param(
    [string]$PythonExe = "E:\shinhyeong\tools\envs\b2d_zoo\python.exe",
    [string]$Bench2DriveZooRoot = "E:\shinhyeong\third_party\Bench2DriveZoo",
    [switch]$InstallTorch,
    [switch]$InstallCore,
    [switch]$InstallRepo,
    [switch]$InstallCarlaClient,
    [switch]$AllowUnsupportedCompiler,
    [string]$CarlaClientSpec = "carla==0.9.15",
    [string]$CudaHome = "",
    [string]$MsvcVcvarsPath = "",
    [string]$TempRoot = "E:\shinhyeong\artifacts\tmp\bench2drive-build"
)

$ErrorActionPreference = "Stop"

if (-not (Test-Path -LiteralPath $PythonExe)) {
    throw "Python executable not found: $PythonExe"
}

$pythonDir = Split-Path -Parent $PythonExe
$scriptsDir = Join-Path $pythonDir "Scripts"
if (Test-Path -LiteralPath $scriptsDir) {
    $env:PATH = $scriptsDir + ";" + $pythonDir + ";" + $env:PATH
} else {
    $env:PATH = $pythonDir + ";" + $env:PATH
}

if (-not ($InstallTorch -or $InstallCore -or $InstallRepo -or $InstallCarlaClient)) {
    Write-Host "No install flags provided. Example:"
    Write-Host "  -InstallTorch -InstallCore"
    exit 0
}

if (-not [string]::IsNullOrWhiteSpace($TempRoot)) {
    New-Item -ItemType Directory -Force -Path $TempRoot | Out-Null
    $pipBuildTracker = Join-Path $TempRoot "pip-build-tracker"
    New-Item -ItemType Directory -Force -Path $pipBuildTracker | Out-Null
    [System.Environment]::SetEnvironmentVariable("TMP", $TempRoot, "Process")
    [System.Environment]::SetEnvironmentVariable("TEMP", $TempRoot, "Process")
    [System.Environment]::SetEnvironmentVariable("TMPDIR", $TempRoot, "Process")
    [System.Environment]::SetEnvironmentVariable("PIP_BUILD_TRACKER", $pipBuildTracker, "Process")
}

if (-not [string]::IsNullOrWhiteSpace($CudaHome)) {
    $env:CUDA_HOME = $CudaHome
    $env:CUDA_PATH = $CudaHome
    $env:PATH = (Join-Path $CudaHome "bin") + ";" + $env:PATH
}

if (-not [string]::IsNullOrWhiteSpace($MsvcVcvarsPath)) {
    if (-not (Test-Path -LiteralPath $MsvcVcvarsPath)) {
        throw "MSVC vcvars script not found: $MsvcVcvarsPath"
    }
    $captured = cmd.exe /c "`"$MsvcVcvarsPath`" amd64 >nul && set"
    foreach ($line in $captured) {
        $pair = $line -split '=', 2
        if ($pair.Length -eq 2) {
            Set-Item -Path ("env:" + $pair[0]) -Value $pair[1]
            [System.Environment]::SetEnvironmentVariable($pair[0], $pair[1], "Process")
        }
    }
    [System.Environment]::SetEnvironmentVariable("DISTUTILS_USE_SDK", "1", "Process")
    [System.Environment]::SetEnvironmentVariable("MSSdk", "1", "Process")
}

if ($AllowUnsupportedCompiler) {
    # This repo reads one nvcc flag from MMCV_CUDA_ARGS during extension build.
    [System.Environment]::SetEnvironmentVariable("MMCV_CUDA_ARGS", "-allow-unsupported-compiler", "Process")
}

if ($InstallTorch) {
    & $PythonExe -m pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu118
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

if ($InstallCore) {
    & $PythonExe -m pip install ninja packaging
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

if ($InstallCarlaClient) {
    & $PythonExe -m pip install $CarlaClientSpec
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

if ($InstallRepo) {
    Push-Location $Bench2DriveZooRoot
    try {
        if (-not [string]::IsNullOrWhiteSpace($MsvcVcvarsPath)) {
            $cmdParts = @()
            $pathPrefixes = @()
            if (Test-Path -LiteralPath $scriptsDir) {
                $pathPrefixes += $scriptsDir
            }
            $pathPrefixes += $pythonDir
            if (-not [string]::IsNullOrWhiteSpace($TempRoot)) {
                $pipBuildTracker = Join-Path $TempRoot "pip-build-tracker"
                $cmdParts += "set `"TMP=$TempRoot`""
                $cmdParts += "set `"TEMP=$TempRoot`""
                $cmdParts += "set `"TMPDIR=$TempRoot`""
                $cmdParts += "set `"PIP_BUILD_TRACKER=$pipBuildTracker`""
            }
            if (-not [string]::IsNullOrWhiteSpace($CudaHome)) {
                $cudaBin = Join-Path $CudaHome "bin"
                $cmdParts += "set `"CUDA_HOME=$CudaHome`""
                $cmdParts += "set `"CUDA_PATH=$CudaHome`""
                $pathPrefixes += $cudaBin
            }
            if ($AllowUnsupportedCompiler) {
                $cmdParts += "set `"MMCV_CUDA_ARGS=-allow-unsupported-compiler`""
            }
            $cmdParts += "call `"$MsvcVcvarsPath`" amd64 >nul"
            if ($pathPrefixes.Count -gt 0) {
                $cmdParts += "set `"PATH=$(([string]::Join(';', $pathPrefixes)));%PATH%`""
            }
            $cmdParts += "set `"DISTUTILS_USE_SDK=1`""
            $cmdParts += "set `"MSSdk=1`""
            $vcRoot = Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $MsvcVcvarsPath))
            $msvcToolsRoot = Join-Path $vcRoot "Tools\MSVC"
            if (Test-Path -LiteralPath $msvcToolsRoot) {
                $msvcClExe = Get-ChildItem -Path $msvcToolsRoot -Filter cl.exe -Recurse |
                    Where-Object { $_.FullName -like "*\bin\Hostx64\x64\cl.exe" } |
                    Sort-Object FullName -Descending |
                    Select-Object -First 1 -ExpandProperty FullName
                if (-not [string]::IsNullOrWhiteSpace($msvcClExe)) {
                    $cmdParts += "set `"CC=$msvcClExe`""
                    $cmdParts += "set `"CXX=$msvcClExe`""
                    $cmdParts += "set `"CUDAHOSTCXX=$msvcClExe`""
                }
            }
            $cmdParts += "`"$PythonExe`" setup.py develop --no-deps"
            $cmdChain = [string]::Join(" && ", $cmdParts)
            cmd.exe /d /v:off /c $cmdChain
        } else {
            & $PythonExe setup.py develop --no-deps
        }
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    } finally {
        Pop-Location
    }
}
