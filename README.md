# ETS2 SatNav HUD

The first prototype renders a road-aligned SatNav driving ribbon inside the ETS2 game process. The runtime combines the game's normal telemetry plugin lifecycle, ETS2LA's game-side navigation producer, map geometry prepared from the installed game, and the native Prism3D world renderer from Backing & Lane Prediction.

The current testing target is ETS2 1.62.4.2, Windows x64, DirectX 11 and the driver's seat view. See [PLAN.md](PLAN.md) for milestones and acceptance criteria.

## Build and setup

Requirements for development and installation are Visual Studio C++ and CMake, .NET 10, Python 3, and ETS2. Dependencies are pinned to the source revisions used for this prototype:

- `third_party/BackingLanePrediction` — [source](https://github.com/robertBojor/Reverse-Overlay---Guide-Lines---ATS), commit `3b4697d46ae15b378466642eb24fef22bf4e1ee5`.
- `third_party/TruckLib` — [source](https://github.com/ETS2LA/TruckLib), commit `f51328b336acc134a7d29c7d8edb76c597c34416`, matching the supplied ETS2LA submodule.
- Version-matched `ets2la_plugin.dll` from `ETS2LA/Assets/SDKs/`.

From the repository root, run:

```powershell
.\tools\build.ps1
.\tools\install.ps1 -BundleRoot .\build\package -GameRoot 'E:\Games\Steam\steamapps\common\Euro Truck Simulator 2'
```

The build also writes `build/ETS2-SatNav-0.1.zip`, which contains the game plugin, SDK, assets, MapPrep and its installer. The generated map cache is specific to the local game files and is prepared on installation.

The installer prepares a geometry cache using the locally installed map. It then installs `ets2_satnav.dll` and its asset mod. Activate **ETS2 SatNav Driving Trace** in the in-game Mod Manager and select a SatNav destination. During gameplay, the plugin reads the cache and the live route directly from the game process; the map preparation tool has already exited.

Re-run installation after changes to official map archives. The log is `Euro Truck Simulator 2/ets2_satnav.log` in the user's Documents folder.

To remove the SatNav prototype, exit the game, remove `ets2_satnav.dll` and its `satnav/navigation.bin` cache from `bin/win_x64/plugins`, and deactivate/remove `ets2_satnav.scs` from the game's mod folder. The existing ETS2LA SDK can continue to serve other mods.

## Source acknowledgements

- Native rendering and original line model basis: [Backing & Lane Prediction](https://github.com/robertBojor/Reverse-Overlay---Guide-Lines---ATS) and [Reverse Posture Assistant](https://github.com/yyysheng/ATSmods), MIT licensed. The renderer, MinHook and SCS SDK notices are available in `third_party/BackingLanePrediction/LICENSE` and its `third_party/licenses` directory.
- Map preparation: [TruckLib](https://github.com/ETS2LA/TruckLib), GPL-2.0, with its license and dependency licenses in their original source and package directories.
- SatNav data: the supplied [ETS2LA game-side SDK](https://gitlab.com/ETS2LA/ets2la_plugin), with source provenance documented in `ETS2LA/Assets/SDKs/`.

The cache and recorded routes are local test data under `build/` and are regenerated from the installed game.
