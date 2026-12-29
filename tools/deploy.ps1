param(
    [switch] $Full,
    [string] $GameRoot = 'E:\Games\Steam\steamapps\common\Euro Truck Simulator 2',
    [string] $DocumentsRoot = (Join-Path ([Environment]::GetFolderPath('MyDocuments')) 'Euro Truck Simulator 2')
)

$ErrorActionPreference = 'Stop'
if (Get-Process eurotrucks2 -ErrorAction SilentlyContinue) { throw 'Exit ETS2 before installing.' }
Write-Host "Building and testing SatNav for $GameRoot"
& (Join-Path $PSScriptRoot 'build.ps1') -SkipZip
$package = Join-Path (Split-Path -Parent $PSScriptRoot) 'build/package'
& (Join-Path $PSScriptRoot 'install.ps1') -BundleRoot $package -GameRoot $GameRoot -DocumentsRoot $DocumentsRoot -ReuseCache:(-not $Full)
