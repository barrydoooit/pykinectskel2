param(
    [string]$RuntimeRoot = "$env:LOCALAPPDATA\kinectv2-runtime",
    [string]$AssetsZip = "",
    [string]$FromInstaller = "",
    [switch]$DownloadInstaller,
    [switch]$NoDownloadInstaller,
    [switch]$NoOpenCL,
    [switch]$SkipPython,
    [switch]$SkipVerify,
    [switch]$AllowUnverified,
    [switch]$RequireAssets
)

$ErrorActionPreference = "Stop"
$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$BuildPy  = Join-Path $PSScriptRoot "build_windows_sdk.py"

$BuildArgs = @("--runtime-root", $RuntimeRoot)
if ($AssetsZip -ne "") {
    $BuildArgs += @("--assets-zip", $AssetsZip)
}
if ($FromInstaller -ne "") {
    $BuildArgs += @("--from-installer", $FromInstaller)
}
if ($DownloadInstaller) {
    $BuildArgs += "--download-installer"
}
if ($NoDownloadInstaller) {
    $BuildArgs += "--no-download-installer"
}
if ($NoOpenCL) {
    $BuildArgs += "--no-opencl"
}
if ($AllowUnverified) {
    $BuildArgs += "--allow-unverified"
}
if ($RequireAssets) {
    $BuildArgs += "--require-assets"
}

$HasUv = [bool](Get-Command uv -ErrorAction SilentlyContinue)
$HasPython = [bool](Get-Command python -ErrorAction SilentlyContinue)

if ($HasUv) {
    & uv run --no-project --with ziglang python $BuildPy @BuildArgs
    if ($LASTEXITCODE -ne 0) {
        throw "build_windows_sdk.py failed with exit code $LASTEXITCODE"
    }
} elseif ($HasPython) {
    & python $BuildPy @BuildArgs
    if ($LASTEXITCODE -ne 0) {
        throw "build_windows_sdk.py failed with exit code $LASTEXITCODE"
    }
} else {
    throw "Neither uv nor python was found on PATH."
}

if (-not $SkipPython) {
    $VenvDir = Join-Path $RepoRoot ".venv"
    $VenvPython = Join-Path $VenvDir "Scripts\python.exe"
    Write-Host "[Windows Setup] Installing editable Python package (pykinectskel2) into $VenvDir..."
    if ($HasUv) {
        if (-not (Test-Path $VenvPython)) {
            & uv venv $VenvDir
            if ($LASTEXITCODE -ne 0) { throw "uv venv failed with exit code $LASTEXITCODE" }
        }
        & uv pip install --python $VenvPython -e $RepoRoot
        if ($LASTEXITCODE -ne 0) { throw "uv pip install failed with exit code $LASTEXITCODE" }
    } else {
        if (-not (Test-Path $VenvPython)) {
            & python -m venv $VenvDir
            if ($LASTEXITCODE -ne 0) { throw "python -m venv failed with exit code $LASTEXITCODE" }
        }
        & $VenvPython -m pip install -e $RepoRoot
        if ($LASTEXITCODE -ne 0) { throw "pip install failed with exit code $LASTEXITCODE" }
    }

    if (-not $SkipVerify) {
        Write-Host "[Windows Setup] Running Python API and runtime asset verification tests..."
        & $VenvPython (Join-Path $RepoRoot "tests\test_python_api.py")
        if ($LASTEXITCODE -ne 0) { throw "test_python_api.py failed with exit code $LASTEXITCODE" }
        $RepoZipPath = Join-Path $RepoRoot "dist\kinectv2_ms_runtime_v2.0_1409.zip"
        if ($RequireAssets -or (Test-Path $RepoZipPath)) {
            $env:KINECTV2_REQUIRE_REAL_ZIP = "1"
        }
        & $VenvPython (Join-Path $RepoRoot "tests\test_runtime_assets.py")
        if ($LASTEXITCODE -ne 0) { throw "test_runtime_assets.py failed with exit code $LASTEXITCODE" }
    }
}

Write-Host ""
Write-Host "Windows x64 self-contained setup complete."
Write-Host "  Activate venv : .\.venv\Scripts\Activate.ps1"
Write-Host "  Verify sensor : .\.venv\Scripts\python.exe .\tests\verify_windows_live.py"
