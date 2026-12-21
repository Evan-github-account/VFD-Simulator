$ErrorActionPreference = "Stop"
$root = $PSScriptRoot
Set-Location $root
$packageRoot = Join-Path $env:TEMP "VFD-Simulator-package"
$buildPath = Join-Path $packageRoot "build"
$distPath = Join-Path $packageRoot "dist"

& "$root\.venv\Scripts\python.exe" -m PyInstaller --noconfirm --workpath $buildPath --distpath $distPath "VFD-Simulator.spec"
if ($LASTEXITCODE -ne 0) { throw "PyInstaller build failed." }

$isccCandidates = @(
    "${env:ProgramFiles(x86)}\Inno Setup 6\ISCC.exe",
    "${env:ProgramFiles}\Inno Setup 6\ISCC.exe",
    "${env:LOCALAPPDATA}\Programs\Inno Setup 6\ISCC.exe"
)
$iscc = $isccCandidates | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $iscc) { throw "Inno Setup Compiler (ISCC.exe) was not found." }

& $iscc "VFD-Simulator.iss"
if ($LASTEXITCODE -ne 0) { throw "Inno Setup build failed." }

Write-Host "Built $root\dist\VFD-Simulator-Setup.exe"
