param([switch] $SkipZip)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$package = Join-Path $root 'build/package'
$licenses = Join-Path $package 'LICENSES'
$sdk = Join-Path $package 'sdk/1.62'
New-Item -ItemType Directory -Path $package, $licenses, $sdk -Force | Out-Null

Copy-Item -LiteralPath (Join-Path $root 'build/native/Release/ets2_satnav.dll') -Destination $package -Force
Copy-Item -LiteralPath (Join-Path $root 'build/ets2_satnav.scs') -Destination $package -Force
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'install.ps1') -Destination (Join-Path $package 'Install.ps1') -Force
Copy-Item -LiteralPath (Join-Path $root 'ETS2LA/Assets/SDKs/1.62/Windows/ets2la_plugin.dll') -Destination $sdk -Force
Copy-Item -LiteralPath (Join-Path $root 'ETS2LA/Assets/SDKs/1.62/Windows/sources.txt') -Destination $sdk -Force

$env:DOTNET_CLI_TELEMETRY_OPTOUT = '1'
dotnet publish (Join-Path $PSScriptRoot 'MapPrep/MapPrep.csproj') -c Release --no-restore -o (Join-Path $package 'MapPrep')
if ($LASTEXITCODE) { throw 'MapPrep publish failed.' }

Copy-Item -LiteralPath (Join-Path $root 'third_party/BackingLanePrediction/LICENSE') -Destination (Join-Path $licenses 'BackingLanePrediction.txt') -Force
Copy-Item -Path (Join-Path $root 'third_party/BackingLanePrediction/third_party/licenses/*') -Destination $licenses -Force
Copy-Item -LiteralPath (Join-Path $root 'third_party/TruckLib/LICENSE') -Destination (Join-Path $licenses 'TruckLib.txt') -Force
Copy-Item -LiteralPath (Join-Path $root 'ETS2LA/LICENSE.txt') -Destination (Join-Path $licenses 'ETS2LA.txt') -Force
Copy-Item -LiteralPath (Join-Path $root 'third_party/imgui/LICENSE.txt') -Destination (Join-Path $licenses 'DearImGui.txt') -Force
Copy-Item -LiteralPath (Join-Path $root 'LICENSE') -Destination (Join-Path $licenses 'ETS2SatNav.txt') -Force
foreach ($dependency in Get-ChildItem -LiteralPath (Join-Path $root '.nuget/packages') -Directory) {
    $notice = Get-ChildItem -LiteralPath $dependency.FullName -Recurse -File |
        Where-Object { $_.Name -match '^license(\.|$)' } | Select-Object -First 1
    if ($notice) {
        Copy-Item -LiteralPath $notice.FullName -Destination (Join-Path $licenses ($dependency.Name + '.txt')) -Force
    }
}

@'
ETS2 SatNav Driving Trace 0.4 — Windows x64, ETS2 1.62.4.2

1. Exit ETS2 and extract this ZIP into a folder.
2. Run Install.ps1 from PowerShell and enter the game installation folder when prompted. The one-time map
   preparation step requires the .NET 10 runtime (https://dotnet.microsoft.com/download).

   .\Install.ps1

3. Launch ETS2, activate ETS2 SatNav Driving Trace in Mod Manager, and select a destination.

Only ETS2 needs to run during normal gameplay. The plugin will reconstruct and render the
SatNav route ahead of the truck. Reinstall after official map/DLC changes to rebuild the cache.
Config: bin/win_x64/ets2_satnav.ini (copied automatically if missing)
Log: Documents/Euro Truck Simulator 2/ets2_satnav.log

Removal: exit ETS2, remove bin/win_x64/plugins/ets2_satnav.dll,
bin/win_x64/plugins/satnav/navigation.bin, and bin/win_x64/ets2_satnav.ini, and
deactivate/remove ets2_satnav.scs from the mod folder.
The shared ETS2LA game-side SDK may be used by other mods.

This is the driver-seat prototype. Source and third-party notices are maintained in the
project workspace. Upstream sources:
https://github.com/robertBojor/Reverse-Overlay---Guide-Lines---ATS
https://github.com/yyysheng/ATSmods
https://github.com/ETS2LA/TruckLib
https://gitlab.com/ETS2LA/ets2la_plugin
'@ | Set-Content -LiteralPath (Join-Path $package 'README.txt') -Encoding utf8

Copy-Item -LiteralPath (Join-Path $root '安装.md'), (Join-Path $root 'CHANGELOG.md'), (Join-Path $root 'ets2_satnav.ini') -Destination $package -Force

if ($SkipZip) { return }
$zip = Join-Path $root 'build/ETS2-SatNav-0.4.zip'
Add-Type -AssemblyName System.IO.Compression.FileSystem
if (Test-Path -LiteralPath $zip) { Remove-Item -LiteralPath $zip -Force }
[IO.Compression.ZipFile]::CreateFromDirectory($package, $zip, [IO.Compression.CompressionLevel]::Optimal, $false, [Text.Encoding]::UTF8)
Get-Item -LiteralPath $zip | Select-Object FullName,Length
