# ETS2 SatNav HUD

The first prototype renders a road-aligned SatNav driving ribbon inside the ETS2 game process. The runtime combines the game's normal telemetry plugin lifecycle, ETS2LA's game-side navigation producer, map geometry prepared from the installed game, and the native Prism3D world renderer from Backing & Lane Prediction.

The current testing target is ETS2 1.62.4.2, Windows x64, DirectX 11 and the driver's seat view.

## HUD display

Edit `Documents\Euro Truck Simulator 2\ets2_satnav.ini` to toggle each element independently. Changes reload while driving. Use `1` to show an element or `0` to hide it.

```ini
[hud]
show_roll = 1
show_pitch = 1
show_map = 1
show_heading = 1
show_flight_path_marker = 1
show_boresight = 1
show_combiner_brackets = 1
```

`show_map` shows nearby roads and junctions with the truck facing up. The rings mark 50 and 100 metres in game coordinates. The active driving line uses the accent color. Roads remain visible without a route. Set `show_map = 0` to restore the original SATNAV layout.

`show_roll` controls the bank scale and pointer. `show_pitch` controls the artificial horizon and pitch ladder. `show_heading` controls the compass tape and digital heading.

## Driving line

In the HUD build, edit `Documents\Euro Truck Simulator 2\ets2_satnav.ini`. The plugin fills in missing settings on load and checks for edits while driving.

```ini
[driving_line]
lead_distance_m = 200
lane_change_distance_m = 100
arrow_length_m = 0.90
arrow_interval_m = 1.00
```

Use positive distances in meters. The diagonal starts at least ten seconds of travel before the exit, or at the configured lead distance if that is farther. The lead is always at least the length of the diagonal. At 90 km/h the defaults start the shift 250 m before the exit and finish it 150 m before the exit.

Arrow length presets (meters) are `0.45`, `0.90`, `1.35`, and `1.80`. The arrow placement interval is adjustable in meters (minimum `0.50`). Choose an interval at least as large as the arrow length to avoid overlapping arrows. Both settings reload while driving.

The line follows the road through a single diagonal, even across multiple lanes. Short approaches compress the maneuver. After lane selection, the planner also looks for abrupt sideways shifts in the route itself, including junctions with only one connector. It uses the same lead and diagonal distances for these corrections.

The geometry check looks for a 1.5–14 m sideways displacement over at most 35 m, with a heading change of at least 10 degrees and a return to within 5 degrees of the approach heading. Turns that continue in a new direction keep their mapped shape. A tight chicane can resemble a lane change because the check uses route geometry alone.

## One-click deployment

Close ETS2 and double-click [Deploy.cmd](Deploy.cmd) for routine updates. Use [Deploy-Full.cmd](Deploy-Full.cmd) after map, DLC or game changes to rebuild the navigation cache. Both build, test, install and verify the mod. See [deployment setup and target paths](DEPLOYMENT.md#one-click-deployment).

## Build and setup

Requirements for development and installation are Visual Studio C++ and CMake, .NET 10, Python 3, and ETS2. Dependencies are pinned to the source revisions used for this prototype:

- `third_party/BackingLanePrediction` — [source](https://github.com/robertBojor/Reverse-Overlay---Guide-Lines---ATS), commit `3b4697d46ae15b378466642eb24fef22bf4e1ee5`.
- `third_party/TruckLib` — [source](https://github.com/ETS2LA/TruckLib), commit `f51328b336acc134a7d29c7d8edb76c597c34416`, matching the supplied ETS2LA submodule.
- `third_party/imgui` — [Dear ImGui](https://github.com/ocornut/imgui), version `v1.93.1`.
- Version-matched `ets2la_plugin.dll` from `ETS2LA/Assets/SDKs/`.

From the repository root, initialize the pinned submodules and run:

```powershell
git submodule update --init --recursive
.\tools\build.ps1
.\build\package\Install.ps1
```

The build also writes `build/ETS2-SatNav-0.3.zip`, which contains the game plugin, SDK, assets, MapPrep and its installer. The generated map cache is specific to the local game files and is prepared on installation.

Enter your ETS2 installation folder when prompted. The installer prepares a geometry cache using the locally installed map. It then installs `ets2_satnav.dll` and its asset mod. Activate **ETS2 SatNav Driving Trace** in the in-game Mod Manager and select a SatNav destination. During gameplay, the plugin reads the cache and the live route directly from the game process; the map preparation tool has already exited.

Re-run installation after changes to official map archives. The log is `Euro Truck Simulator 2/ets2_satnav.log` in the user's Documents folder.

To remove the SatNav prototype, exit the game, remove `ets2_satnav.dll` and its `satnav/navigation.bin` cache from `bin/win_x64/plugins`, and deactivate/remove `ets2_satnav.scs` from the game's mod folder. The existing ETS2LA SDK can continue to serve other mods.

## Source acknowledgements

- Native rendering and original line model basis: [Backing & Lane Prediction](https://github.com/robertBojor/Reverse-Overlay---Guide-Lines---ATS) and [Reverse Posture Assistant](https://github.com/yyysheng/ATSmods), MIT licensed. The renderer, MinHook and SCS SDK notices are available in `third_party/BackingLanePrediction/LICENSE` and its `third_party/licenses` directory.
- Map preparation: [TruckLib](https://github.com/ETS2LA/TruckLib), GPL-2.0, with its license and dependency licenses in their original source and package directories.
- SatNav data: the supplied [ETS2LA game-side SDK](https://gitlab.com/ETS2LA/ets2la_plugin), with source provenance documented in `ETS2LA/Assets/SDKs/`.
- HUD rendering: [Dear ImGui](https://github.com/ocornut/imgui), MIT licensed.

The cache and recorded routes are local test data under `build/` and are regenerated from the installed game.

## License

The project's own source is available under the [GNU General Public License v2.0](LICENSE). Third-party dependencies retain their respective licenses.
