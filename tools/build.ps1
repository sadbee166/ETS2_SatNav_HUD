param([switch] $SkipZip)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
Push-Location $root
try {
    $env:DOTNET_CLI_TELEMETRY_OPTOUT = '1'
    cmake -S . -B build/native -A x64
    if ($LASTEXITCODE) { throw 'Native configuration failed.' }
    cmake --build build/native --config Release
    if ($LASTEXITCODE) { throw 'Native build failed.' }
    ctest --test-dir build/native -C Release --output-on-failure
    if ($LASTEXITCODE) { throw 'Route tests failed.' }
    dotnet restore tools/MapPrep/MapPrep.csproj --packages .nuget/packages
    if ($LASTEXITCODE) { throw 'MapPrep restore failed.' }
    dotnet build tools/MapPrep/MapPrep.csproj -c Release --no-restore
    if ($LASTEXITCODE) { throw 'MapPrep build failed.' }
    python tools/make_assets.py
    if ($LASTEXITCODE) { throw 'Model package build failed.' }
    & (Join-Path $PSScriptRoot 'package.ps1') -SkipZip:$SkipZip
} finally {
    Pop-Location
}
