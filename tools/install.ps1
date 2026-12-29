param(
    [string] $GameRoot,
    [string] $DocumentsRoot = (Join-Path ([Environment]::GetFolderPath('MyDocuments')) 'Euro Truck Simulator 2'),
    [string] $BundleRoot = $PSScriptRoot,
    [switch] $ReuseCache
)

$ErrorActionPreference = 'Stop'
if (!$GameRoot) {
    $GameRoot = (Read-Host 'Enter the ETS2 installation folder').Trim().Trim('"')
}
$BundleRoot = (Resolve-Path -LiteralPath $BundleRoot).Path
$GameRoot = (Resolve-Path -LiteralPath $GameRoot).Path
$executable = Join-Path $GameRoot 'bin/win_x64/eurotrucks2.exe'
if (Get-Process eurotrucks2 -ErrorAction SilentlyContinue) { throw 'Exit ETS2 before installing.' }
$version = (Get-Item -LiteralPath $executable).VersionInfo.ProductVersion
$sdkVersion = ($version.Split('.') | Select-Object -First 2) -join '.'
$sdk = Join-Path $BundleRoot "sdk/$sdkVersion"
$producer = Join-Path $sdk 'ets2la_plugin.dll'
if (!(Test-Path -LiteralPath $producer)) { throw "ETS2LA SDK $sdkVersion is unavailable." }

$native = Join-Path $BundleRoot 'ets2_satnav.dll'
$assets = Join-Path $BundleRoot 'ets2_satnav.scs'
$mapPrep = Join-Path $BundleRoot 'MapPrep/MapPrep.dll'
foreach ($artifact in @($native, $assets, $mapPrep)) {
    if (!(Test-Path -LiteralPath $artifact)) { throw "Missing package file: $artifact" }
}

$plugins = Join-Path $GameRoot 'bin/win_x64/plugins'
$cacheDir = Join-Path $plugins 'satnav'
$modDir = Join-Path $DocumentsRoot 'mod'
New-Item -ItemType Directory -Path $plugins, $cacheDir, $modDir -Force | Out-Null

$installedSdk = Join-Path $plugins 'ets2la_plugin.dll'
if (Test-Path -LiteralPath $installedSdk) {
    if ((Get-FileHash -LiteralPath $installedSdk).Hash -ne (Get-FileHash -LiteralPath $producer).Hash) {
        throw "An existing ETS2LA SDK does not match the supplied version $sdkVersion. Update it before installing."
    }
} else {
    Copy-Item -LiteralPath $producer -Destination $installedSdk
}

$cache = Join-Path $cacheDir 'navigation.bin'
if ($ReuseCache -and (Test-Path -LiteralPath $cache -PathType Leaf)) {
    Write-Host "Reusing $cache"
} else {
    Write-Host "Building $cache"
    dotnet $mapPrep $GameRoot $cache
    if ($LASTEXITCODE) { throw 'Map preparation failed.' }
}

$reader = [IO.BinaryReader]::new([IO.File]::OpenRead($cache))
try {
    if ([Text.Encoding]::ASCII.GetString($reader.ReadBytes(8)) -ne 'ETS2NAV2' -or $reader.ReadUInt32() -eq 0) {
        throw 'Invalid navigation cache. Run Deploy-Full.cmd to rebuild it.'
    }
} finally {
    $reader.Dispose()
}

function Install-SatNavFile([string] $Source, [string] $Destination) {
    Copy-Item -LiteralPath $Source -Destination $Destination -Force
    if ((Get-FileHash -LiteralPath $Source).Hash -ne (Get-FileHash -LiteralPath $Destination).Hash) {
        throw "File verification failed for $Destination"
    }
    Write-Host "Verified $Destination"
}

Install-SatNavFile $native (Join-Path $plugins 'ets2_satnav.dll')
Install-SatNavFile $assets (Join-Path $modDir 'ets2_satnav.scs')
Write-Host 'Installed. Launch ETS2 and activate ETS2 SatNav Driving Trace in Mod Manager.'
