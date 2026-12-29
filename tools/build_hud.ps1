$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
Push-Location $root
try {
    cmake -S . -B build/hud -A x64 -DSATNAV_BUILD_PLUGIN=OFF -DSATNAV_BUILD_HUD=ON
    if ($LASTEXITCODE) { throw 'HUD CMake configuration failed.' }
    cmake --build build/hud --config Release
    if ($LASTEXITCODE) { throw 'HUD build failed.' }
    ctest --test-dir build/hud -C Release -R hud_core_tests --output-on-failure
    if ($LASTEXITCODE) { throw 'HUD unit tests failed.' }
} finally {
    Pop-Location
}
