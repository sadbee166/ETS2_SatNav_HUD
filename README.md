# ETS2 SatNav HUD

English | [简体中文](README.zh-CN.md)

ETS2 SatNav HUD renders a road-aligned navigation trace and an aircraft-inspired windscreen HUD inside Euro Truck Simulator 2. It combines live game telemetry and SatNav data from the ETS2LA SDK, locally prepared map geometry and native Prism3D rendering.

The current testing target is ETS2 1.62.4.2, Windows x64, DirectX 11 and the driver's seat view.

## Features

- Road-aligned 3D navigation arrows with curvature-based colors, junction geometry and predictive lane changes.
- Windscreen HUD with speed, heading, attitude, navigation and a heading-up minimap, with adjustable position, size, opacity and colors.
- Bass-reactive traveling glow and lift along the navigation trace, driven by external Windows audio.
- Directional lane-drift glow and configurable cruise transformations for sustained driving.

## Installation

1. Exit ETS2 and extract the release ZIP into a folder. Install the .NET 10 runtime if needed for map preparation.
2. Run `Install.ps1` in PowerShell and enter the ETS2 installation folder when prompted. It copies the bundled `ets2_satnav.ini` into `bin\win_x64\` (the `eurotrucks2.exe` directory) if one does not already exist, preserving existing settings when upgrading.
3. Launch ETS2, activate **ETS2 SatNav Driving Trace** in Mod Manager, load into the driver's seat and select a SatNav destination.

The installer prepares the navigation cache using the installed game and DLCs. Only ETS2 needs to run during gameplay. Reinstall after game, map or DLC changes to regenerate the cache.

## HUD display

Edit `bin\win_x64\ets2_satnav.ini` in your ETS2 installation folder (alongside `eurotrucks2.exe`) to toggle each element independently. Changes reload while driving. Use `1` to show an element or `0` to hide it.

```ini
[hud]
show_roll = 1
show_pitch = 0
show_map = 1
show_heading = 1
show_flight_path_marker = 0
show_boresight = 0
show_combiner_brackets = 1
```

`show_map` shows nearby roads and junctions with the truck facing up. The rings mark 50 and 100 metres in game coordinates. The active driving line uses the accent color. Roads remain visible without a route. Set `show_map = 0` to restore the original SATNAV layout.

`show_roll` controls the bank scale and pointer. `show_pitch` controls the artificial horizon and pitch ladder. `show_heading` controls the compass tape and digital heading.

Use `enabled = 0` in `[hud]` to hide the windscreen HUD. Adjust its placement while driving with the following shortcuts.

| Shortcut | Adjustment |
| --- | --- |
| Ctrl + Alt + Arrow keys | Horizontal and vertical position |
| Ctrl + Alt + Page Up / Page Down | Forward distance |
| Ctrl + Alt + Plus / Minus | Scale |
| Ctrl + Alt + 0 | Reset HUD placement |

The `[hud.colors]` section accepts hexadecimal RGB colors. See the bundled [configuration](ets2_satnav.ini) for all available settings.

## Driving line

In the HUD build, edit `bin\win_x64\ets2_satnav.ini` in your ETS2 installation folder. The plugin fills in missing settings on load and checks for edits while driving.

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

### Audio-reactive trace

With `audio_reactive = 1` in `[driving_line]`, bass beats from external shared-mode Windows audio trigger traveling light and lift pulses. ETS2's own audio is excluded. Adjust sensitivity, bass cutoff, master intensity (`audio_intensity`), wave speed, pulse length and distance falloff in the same section. Set `audio_glow_intensity`, `audio_lift_intensity` and `audio_thread_intensity` to independently control arrow glow, vertical lift and center-thread shimmer. Each accepts a non-negative multiplier (0 disables the reaction, 1 is the default, and higher values amplify it).

### Anti-fatigue and cruise transformations

The `anti_fatigue` and `lane_drift_alert` settings control the directional glow during unsignaled lane drift. When cruising steadily, `[cruise_transform]` can transform the arrows in three ways.

| Mode | Effect |
| --- | --- |
| `split_wing` | Splits each arrow toward both sides of the lane with an upward tilt |
| `unzip` | Alternates arrows between the left and right sides |
| `condense` | Gathers arrows into spaced pace gates |

List multiple modes in `mode`, for example `mode = split_wing, unzip, condense`, to cycle through them in shuffled order. Set `hold_min_s` and `hold_max_s` for the random time each mode stays active, and `switch_min_s` and `switch_max_s` for the random duration of each smooth, non-linear transition. A single mode remains active throughout cruise.

Set `sequence_override = 1` and `sequence = condense, split_wing, unzip` to loop through a specific order with the same randomized timing. The sequence can include repeated modes. Set `sequence_override = 0` to restore the mode selection in `mode`.

The transformation smoothly returns to the normal trace when an upcoming maneuver, a curve, substantial steering, a speed drop or a drift alert interrupts cruise. Set `enabled = 0` in `[cruise_transform]` to disable it.

## One-click deployment

Close ETS2 and double-click [Deploy.cmd](Deploy.cmd) for routine updates. Use [Deploy-Full.cmd](Deploy-Full.cmd) after map, DLC or game changes to rebuild the navigation cache. Both build, test, install and verify the mod. See [deployment setup and target paths](DEPLOYMENT.md#one-click-deployment).

## Build and setup

Requirements for development are Windows x64, Visual Studio with Desktop development with C++ and a Windows SDK, CMake 3.24+, .NET 10 SDK, Git, Python 3, NumPy and Pillow. ETS2 is required for installation and play. Dependencies are pinned as Git submodules.

- `third_party/BackingLanePrediction` — [source](https://github.com/robertBojor/Reverse-Overlay---Guide-Lines---ATS), commit `3b4697d46ae15b378466642eb24fef22bf4e1ee5`.
- `third_party/TruckLib` — [source](https://github.com/ETS2LA/TruckLib), commit `f51328b336acc134a7d29c7d8edb76c597c34416`, matching the supplied ETS2LA submodule.
- `third_party/imgui` — [Dear ImGui](https://github.com/ocornut/imgui), version `v1.93.1`.
- `ETS2LA` — [source](https://github.com/ETS2LA/ETS2LA), including the version-matched `ets2la_plugin.dll` from `ETS2LA/Assets/SDKs/`.

From the repository root, initialize the pinned submodules and run:

```powershell
git submodule update --init --recursive
python -m pip install numpy Pillow
.\tools\build.ps1
.\build\package\Install.ps1
```

The build also writes `build/ETS2-SatNav-0.3.zip`, which contains the game plugin, SDK, assets, MapPrep and its installer. The generated map cache is specific to the local game files and is prepared on installation.

## Troubleshooting and removal

The log is `Euro Truck Simulator 2/ets2_satnav.log` in the user's Documents folder. If the trace does not appear, check that the mod is active, a navigation destination is selected, and the installed SDK matches the game version. See [DEPLOYMENT.md](DEPLOYMENT.md) for troubleshooting and installation verification.

To remove the SatNav prototype, exit the game, remove `ets2_satnav.dll` and its `satnav/navigation.bin` cache from `bin/win_x64/plugins`, remove `bin/win_x64/ets2_satnav.ini`, and deactivate/remove `ets2_satnav.scs` from the game's mod folder. The existing ETS2LA SDK can continue to serve other mods.

## Source acknowledgements

- Native rendering and original line model basis: [Backing & Lane Prediction](https://github.com/robertBojor/Reverse-Overlay---Guide-Lines---ATS) and [Reverse Posture Assistant](https://github.com/yyysheng/ATSmods), MIT licensed. The renderer, MinHook and SCS SDK notices are available in `third_party/BackingLanePrediction/LICENSE` and its `third_party/licenses` directory.
- Map preparation: [TruckLib](https://github.com/ETS2LA/TruckLib), GPL-2.0, with its license and dependency licenses in their original source and package directories.
- SatNav data: the supplied [ETS2LA game-side SDK](https://gitlab.com/ETS2LA/ets2la_plugin), with source provenance documented in `ETS2LA/Assets/SDKs/`.
- HUD rendering: [Dear ImGui](https://github.com/ocornut/imgui), MIT licensed.

The cache and recorded routes are local test data under `build/` and are regenerated from the installed game.

## License

The project's own source is available under the [GNU General Public License v2.0](LICENSE). Third-party dependencies retain their respective licenses.
