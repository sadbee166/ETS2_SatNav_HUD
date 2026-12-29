# ETS2LA reference for the standalone SatNav HUD

The supplied `ETS2LA/` directory is a .NET 10 application. The relevant code for a standalone HUD is concentrated in the following components.

| Path inside `ETS2LA/` | Purpose |
| --- | --- |
| `Assets/SDKs/` | Version-specific game plugin binaries for Windows and Linux. Each SDK version contains a `sources.txt` identifying the upstream projects. |
| `ETS2LA.Game/SDK/Camera.cs` | Shared-memory camera position, sector coordinates, orientation, projection and synchronized truck pose. Reader runs at approximately 60 Hz. |
| `ETS2LA.Game/SDK/Navigation.cs` | Native GPS route entries with map node UIDs, remaining distance and remaining time. Reader runs at approximately 1 Hz. |
| `ETS2LA.Game/Telemetry/` | Vehicle telemetry and game state. |
| `ETS2LA.Game/Installation.cs` | Game discovery, map loading and SDK installation. |
| `ETS2LA.Game/Data/Classes.cs` | Map representation, lane sampling, road chains and prefab navigation curves. |
| `ETS2LA.Game/Data/Utils.cs` | Road lane-center calculation and prefab curve interpolation. |
| `ETS2LA.Game/Data/FileHandlers/` | SII road definitions, PPD prefab descriptors and PMD models. |
| `ETS2LA.Overlay/Overlay.cs` | Transparent overlay window and rendering loop. |
| `ETS2LA.Overlay/AR/AR.cs` | World-to-screen projection and projected lines, polygons, quads, text and windows. |
| `ETS2LA.Overlay/Shaders/LineWithGradient.cs` | Gradient line rendering. |
| `TruckLib/` | Map and archive parser submodule. The directory is empty in this checkout. |

## External components

- [ETS2LA game-side SDK](https://gitlab.com/ETS2LA/ets2la_plugin) supplies the camera and native GPS route shared-memory mappings.
- [ETS2LA telemetry](https://github.com/ETS2LA/telemetry) provides vehicle telemetry through shared memory.
- [TruckLib fork](https://github.com/ETS2LA/TruckLib) provides the game map parser used by the supplied application.
- [ETS2LA depth](https://github.com/ETS2LA/depth) publishes the game's linear depth buffer, a potential source for occlusion-aware rendering.

The initial assessment identified a viable architecture using these interfaces. ETS2LA itself is GPL-3.0 and its contribution policy rejects agent-generated PRs.

## Standalone mod implementation

The project now uses a game-loaded native DLL. The supplied `ETS2LA/` reference is unchanged. The TruckLib fork is present in `third_party/TruckLib/` at the commit recorded by the reference's submodule. `third_party/BackingLanePrediction/` supplies the MIT-licensed native world renderer, SDK headers, MinHook and base line geometry. `tools/MapPrep/` prepares the local geometry cache. `src/route/` reconstructs and samples the route, and `src/plugin/` connects the modules to the live game. See `README.md` and `PLAN.md` for installation and validation status.
