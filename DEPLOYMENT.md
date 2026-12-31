# ETS2 SatNav deployment manual

This guide builds the current repository and installs a fresh copy of the SatNav plugin, driving ribbon mod, ETS2LA SDK and navigation cache. It also works for redeploying after source changes.

## 1. Prerequisites

- Windows x64 and ETS2 1.62.4.2 (the currently tested game version).
- Visual Studio with Desktop development with C++ and a Windows SDK.
- CMake 3.24 or newer, .NET 10 SDK, Git and Python 3.
- Python packages NumPy and Pillow.
- Write access to the ETS2 installation and its Documents folder.

Open PowerShell in the repository root. For a fresh checkout, initialize the pinned dependencies and install the Python packages.

```powershell
git submodule update --init --recursive
python -m pip install numpy Pillow
```

Exit ETS2 completely before installing or redeploying.

## One-click deployment

After setup, double-click a launcher in the repository root.

| Launcher | When to use it |
| --- | --- |
| `Deploy.cmd` | Routine updates. Reuses the installed navigation cache and builds it if missing. |
| `Deploy-Full.cmd` | After game, map, DLC or MapPrep changes. Always rebuilds the navigation cache. |

Both target `E:\Games\Steam\steamapps\common\Euro Truck Simulator 2` and the standard ETS2 Documents folder. Both run the build and tests, assemble the package without creating a ZIP, run the installer, check the cache header and lane count, and compare the installed plugin and mod hashes with the package. The window stays open to show the result. On success, continue with step 5.

For a different installation, pass `-GameRoot` and optionally `-DocumentsRoot` to either launcher or edit the defaults in `tools/deploy.ps1`. The manual steps below also produce the portable release ZIP.

## 2. Build from source

Run the repository build script.

```powershell
.\tools\build.ps1
```

This compiles the native plugin and HUD, runs the CTest suite, builds MapPrep, generates the ribbon assets and assembles the release package.

Successful builds produce:

| Artifact | Purpose |
| --- | --- |
| `build/native/Release/ets2_satnav.dll` | Native game plugin |
| `build/ets2_satnav.scs` | Driving ribbon asset mod |
| `build/package/` | Ready-to-install release |
| `build/ETS2-SatNav-0.3.zip` | Portable release bundle |

Stop if the build reports a failure. If deploying an already built release, proceed directly to installation.

## 3. Install into ETS2

From the repository root, run:

```powershell
.\build\package\Install.ps1
```

Enter the ETS2 installation folder when prompted. If ETS2 uses a custom profile directory, additionally pass `-DocumentsRoot` with that directory's path.

The installer checks the game version, installs or verifies the matching ETS2LA SDK, rebuilds the navigation cache directly from the installed map and copies the plugin, mod and default configuration (preserving any existing `ets2_satnav.ini`). Cache generation can take several minutes depending on the installed map and DLCs. Wait until the script prints `安装完成。请启动 ETS2，并在 MOD 管理器中启用 ETS2 SatNav Driving Trace。`

The installed locations are:

| File | Location |
| --- | --- |
| `ets2_satnav.dll` | `<GameRoot>/bin/win_x64/plugins/` |
| `ets2la_plugin.dll` | `<GameRoot>/bin/win_x64/plugins/` |
| `navigation.bin` | `<GameRoot>/bin/win_x64/plugins/satnav/` |
| `ets2_satnav.ini` | `<GameRoot>/bin/win_x64/` |
| `ets2_satnav.scs` | `<DocumentsRoot>/mod/` |

The default `DocumentsRoot` is the Windows Documents folder followed by `Euro Truck Simulator 2`.

## 4. Verify the installation

Use the following PowerShell commands to compare the deployed files with the current package and read the cache header.

```powershell
$gameRoot = Read-Host 'Enter the ETS2 installation folder'
$pluginDir = Join-Path $gameRoot 'bin/win_x64/plugins'
$documentsRoot = Join-Path ([Environment]::GetFolderPath('MyDocuments')) 'Euro Truck Simulator 2'

(Get-FileHash (Join-Path $pluginDir 'ets2_satnav.dll')).Hash -eq `
    (Get-FileHash '.\build\package\ets2_satnav.dll').Hash

(Get-FileHash (Join-Path $documentsRoot 'mod/ets2_satnav.scs')).Hash -eq `
    (Get-FileHash '.\build\package\ets2_satnav.scs').Hash

$stream = [IO.File]::OpenRead((Join-Path $pluginDir 'satnav/navigation.bin'))
try {
    $reader = [IO.BinaryReader]::new($stream)
    [Text.Encoding]::ASCII.GetString($reader.ReadBytes(8))
    $reader.ReadUInt32()
} finally {
    $stream.Dispose()
}
```

Expected results are `True`, `True`, `ETS2NAV2`, and a positive lane count. The deployment on the current Europe map exported 487,624 directed paths.

## 5. Activate and test in-game

1. Launch ETS2.
2. Open Mod Manager and activate **ETS2 SatNav Driving Trace** for the profile.
3. Load into the driver's seat and select a destination in the GPS.
4. Drive toward a motorway exit or junction. Check that the ribbon previews the required lane change and leads into the correct exit.

The plugin log is located at `Documents/Euro Truck Simulator 2/ets2_satnav.log`. Successful initialization includes `Native SatNav renderer is ready` and `Connected to native SatNav route`.

## Redeployment and troubleshooting

After source changes, repeat steps 2–5. After game or map DLC changes, rerun the installer to regenerate the local navigation cache.

| Installer or runtime message | Action |
| --- | --- |
| `Exit ETS2 before installing.` | Close the game and rerun the installer. |
| `Missing package file` | Run the full build script and check that it succeeded. |
| `ETS2LA SDK ... is unavailable` | Check the game version against the SDKs included in the package. |
| `An existing ETS2LA SDK does not match` | Update the shared SDK to the matching release after checking any other mods that use it. |
| `Navigation cache missing or incompatible` | Rerun the installer to rebuild the cache. |
| Ribbon does not appear | Confirm that the asset mod is active, a destination is selected and the plugin log reports successful initialization. |

