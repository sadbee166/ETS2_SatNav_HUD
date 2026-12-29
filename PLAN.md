# ETS2 SatNav HUD development plan

## Objective 1 — In-world SatNav driving trace

Build a standalone ETS2 mod that displays a continuous, road-aligned navigation ribbon derived from the route currently selected in the game's SatNav. The trace should look like a driving aid painted on the road and remain consistent through camera movement, curves, grades, junctions and route recalculations.

The game must load the mod automatically. During normal gameplay, ETS2 is the only application the player needs to launch. A one-time installation and map-data preparation step is acceptable for the proposed implementation.

The initial target is Windows x64, DirectX 11, the installed ETS2 build (the supplied SDKs cover 1.59–1.62), and the official Europe map with installed official map DLC. Confirm the exact game build before compiling or installing the plugin. The aircraft-inspired instrument display is a subsequent objective.

### Implementation status

- Game integration verified on the installed ETS2 1.62.4.2 build, including all five native renderer function signatures and automatic SDK/plugin startup.
- Map preparation completed all 1,148 sectors and exported 487,624 directed paths. A recorded 1,445-node SatNav route resolves to 1,444 connected directed pairs.
- Driver-seat rendering and the carriageway placement correction were confirmed in game. The revised cache reproduces a complete 150 m trace at five recorded positions, including the affected highway. Lane selection now retains the established lane through small lateral movements.
- The driver reported missing sections ahead. Comparing 39 live telemetry samples against the map identified banked-road height errors. Interpolating the node bank decreased mean absolute height error from 0.137 m to 0.027 m and the largest downward error from 0.458 m to 0.064 m. A 0.12 m rendering clearance accounts for residual surface variation. The user confirmed the revised ribbon looked good during the subsequent driver-seat drive.
- Route tests cover destination cancellation, rerouting, lookahead, intended exits, elevation matching, the approach to the first route node, 3D ribbon sampling and lane-selection stability. External-camera behavior is deferred.
- The driver-seat prototype is accepted for progression to the next objective. `build/ETS2-SatNav-0.1.zip` contains the verified DLL, model archive, matching game-side SDK, MapPrep, installation script and license notices. Its integrity and installer syntax were checked. The installed DLL matches the packaged DLL.
- Broader live validation through varied junctions, rerouting and occlusion, clean-machine installation, and measured frame-time impact remain for release validation.

## Architecture

The proposed runtime is a native C++20 SCS plugin loaded from `bin/win_x64/plugins/`. Use C# and TruckLib for a one-time map-data preparation tool, which exits when the cache is built. The plugin reads the local cache and consumes the live SatNav route inside the game process.

```mermaid
flowchart TD
    A[Installed ETS2 map archives] --> B[Map preparation tool using TruckLib]
    B --> C[Local navigation geometry cache]
    D[ETS2 game process] --> E[ETS2LA game-side SDK]
    E --> F[Route and synchronized truck pose]
    C --> G[Route reconstruction]
    F --> G
    G --> H[Road-aligned trace segments]
    H --> I[Native game-world renderer]
    I --> D
```

### Dependencies and implementation choices

| Source | Intended use |
| --- | --- |
| [SCS Telemetry SDK](https://modding.scssoft.com/wiki/Documentation/Engine/SDK/Telemetry) | Game-loaded plugin lifecycle and driving state. |
| [ETS2LA game-side SDK](https://gitlab.com/ETS2LA/ets2la_plugin) | Existing game-version-specific DLL providing the native SatNav route and synchronized truck pose. |
| [ETS2LA TruckLib fork](https://github.com/ETS2LA/TruckLib) | Parse local map archives, road definitions and prefab descriptors. The supplied submodule needs to be obtained. |
| `ETS2LA/ETS2LA.Game/Data/` | Reference and reuse the road-lane interpolation, prefab traversal and map loading logic where appropriate. |
| [Backing & Lane Prediction](https://github.com/robertBojor/Reverse-Overlay---Guide-Lines---ATS) | MIT-licensed precedent for creating and positioning actual world-space line models through a game-loaded plugin. Its documentation reports ETS2 1.62 compatibility and visibility in mirrors. Evaluate and reuse its rendering implementation during the first prototype. |

Native game objects are the preferred initial rendering technique because the engine performs perspective projection, occlusion and camera-specific rendering. Use original ribbon segment assets. Verify that the existing renderer exposes suitable 3D placement, orientation, segment length and width before committing to it. Continuous placement on grades and banked road surfaces is an explicit prototype test.

The ETS2LA SDK exposes `Local\ETS2LARoute` as 6,000 records containing a 64-bit node UID, floating-point distance to destination and floating-point time to destination (96,000 bytes). `Local\ETS2LACameraProps` includes synchronized truck position and orientation. Reuse these documented interfaces initially and verify them against the game build. The GPS route provides a sequence of map nodes, so lane-level geometry and junction trajectories must be reconstructed from map data.

## Repository structure

```text
ETS2_GPS_HUD/
  PLAN.md
  ETS2LA_REFERENCE.md
  ETS2LA/                 supplied reference project
  src/
    plugin/               SDK lifecycle, runtime orchestration and logging
    route/                route reconstruction, matching and lookahead
    rendering/            native world rendering and ribbon geometry
  tools/
    MapPrep/              TruckLib-based map cache preparation
  assets/                 original ribbon models and materials
  tests/                  route, ribbon and cache tests
```

Create these directories and files when their implementation begins. The principal modules should expose small interfaces that hide their implementation details.

- **Map preparation** takes the local game installation and writes a versioned geometry cache. It resolves map node UIDs, directed road lanes, sampled 3D curves and prefab transitions. It owns archive loading, geometry extraction and cache serialization.
- **Route reconstruction** takes a GPS node sequence, truck pose and the cached geometry, and returns a continuous forward path with positions and tangents. It owns route matching, direction, lane selection, junction traversal, lookahead and progress.
- **Rendering** takes the forward path and draws the trace in the game world. It owns segment generation, positioning, depth behavior and lifetime of game rendering resources.
- **Plugin** connects the above through the game's lifecycle and live SDK data. Cache loading and route reconstruction happen outside the rendering callback. Rendering uses the latest complete path and updates visible segments as the truck progresses.

## Implementation milestones

### 0. Verify the game integration

- Identify the installed game version, SDK DLL compatibility, renderer and available Windows C++/.NET build tools.
- Obtain the required TruckLib source and inspect the native line-rendering project, its build, licensing and supported game versions.
- Build a minimal DLL using the game's normal SDK plugin loader. Confirm it initializes and shuts down with the game and reports useful diagnostics to a local log.
- Verify that the route changes when selecting, changing and cancelling a destination in SatNav. Check route node order, empty entries, truck pose and sector coordinate conversions.

**Exit criterion** — the game loads the plugin and live GPS data is observed with ETS2LA's desktop application closed.

### 1. Prove the native renderer

- Adapt the existing world renderer to place a small set of original, translucent ribbon segments at known world-space locations in front of the truck on a known road.
- Check that the segments remain fixed as the truck and camera move, conform to known road gradients, and have normal game occlusion behind traffic, bridge decks and road crests.
- Verify segment size, full 3D transforms, material transparency, resource reuse and cleanup. Measure frame time before and after enabling the prototype.
- If the renderer cannot meet these criteria, record the failed capability and evaluate the rendering alternative below before proceeding with route integration.

**Exit criterion** — a properly positioned road ribbon appears in game with stable perspective, acceptable visual alignment and depth behavior, without another running application.

### 2. Build map geometry and reconstruct the SatNav path

- Resolve the native SatNav node UIDs against TruckLib map nodes, roads and prefabs extracted from the installed game archives.
- Generate the cache from official map content using road type definitions and prefab navigation curves. Preserve world elevation, route direction, lane connectivity and lane geometry.
- Match the truck to the current route using proximity, heading and route order. Reconstruct a directed lane path through upcoming roads, junctions and roundabouts.
- Choose a lane that connects the current position to the intended exit, accounting for traffic direction and lane changes required by the route. Apply a stable selection as the truck moves.
- Handle discontinuous navigable sections such as ferry connections by ending the ribbon at the traversable portion and resuming it after the transition.
- Refresh the route when the game changes the SatNav sequence and suppress the trace when the destination is cancelled or the truck is outside a resolvable route section.

**Exit criterion** — on recorded and live routes, the generated path follows the correct road and turn through representative motorway, urban, interchange and roundabout sections.

### 3. Render the complete driving trace

- Feed the route-derived 3D path into the validated native renderer.
- Sample the forward path, align ribbon segments to its tangent and road orientation, and choose segment lengths small enough to follow curves and grades without noticeable gaps. Calibrate the vertical offset to keep the ribbon on the road surface.
- Start with a single translucent navigation color, approximately 0.8 m width and 150 m forward lookahead. Tune these provisional values during real driving tests.
- Render with distance fading for legibility if supported by the renderer's material capabilities.
- Reuse visible segment resources as the path progresses, update their transforms when necessary, and remove them on route cancellation, profile unload or plugin shutdown.

**Exit criterion** — drive an assigned route with a continuous, correctly directed and properly occluded navigation ribbon, including after a wrong turn and subsequent SatNav reroute.

### 4. Package and verify Objective 1

- Package the DLL, compatible game-side SDK DLL, ribbon model assets and map preparation tool. Include straightforward installation and removal instructions. If the renderer requires an asset mod, include its `.scs` package and activation instructions.
- Prepare map data from the player's installed content during setup, retaining a compact cache on disk. Cache generation must complete and exit before gameplay. Rebuild the cache when the installed official map archives change.
- Perform a clean installation and cold game launch. Complete a normal delivery with the game alone running and confirm that the trace is automatically available after setting a SatNav destination.

**Exit criterion** — a repeatable installation package and an end-to-end working in-game trace.

## Testing and acceptance criteria

Use TDD for deterministic route and geometry behavior. Record minimal route fixtures from the live SDK and map parser, and test through the route and rendering geometry module interfaces. Verify the visual results inside the game.

| Case | Expected result |
| --- | --- |
| No GPS route or destination cancelled | Trace disappears. |
| Straight road | Continuous ribbon centered in the intended lane. |
| Curved road, hill and banked bend | Ribbon follows the curve and surface, with no visible floating or clipping. |
| Junction, roundabout and motorway exit | Ribbon follows the selected SatNav exit and correct direction. |
| Parallel lanes or stacked roads | Matching selects the appropriate connected route at the correct elevation. |
| Wrong turn and reroute | Trace updates to the amended GPS route without stale branches. |
| Traffic and road crest | World geometry occludes the hidden portion of the trace. |
| Cab head movement and external camera | The trace remains in the same world location. |
| Pause, profile reload and game exit | Rendering resources follow the game lifecycle cleanly. |
| Performance | Compare identical driving scenes with the trace enabled and disabled. Target a maximum 2 ms additional frame time on the test PC, subject to measured hardware capability. |
| Installation | After setup, launching ETS2 alone is sufficient to use the trace. |

## Technical risks and verification

- **Game build compatibility.** The SDK and native world renderer depend on ETS2 internals. Validate the specific installed build before implementing the full route logic.
- **Road height.** Map navigation curves describe drivable paths, but their heights and lane offsets can differ from the visible mesh. Compare the trace against real slopes, camber, bridges and prefab surfaces. Improve sampling against available road geometry where tests reveal errors.
- **Junction continuity.** A GPS node sequence can admit several lane trajectories. Use the map's directed prefab connectivity and current truck lane to choose a consistent path, and test routes through ambiguous interchanges.
- **Licensing.** Preserve third-party notices and the supplied GPL-3.0 terms where reusing covered code. The project uses its own repository and distribution package. ETS2LA upstream rejects agent-generated contributions. See `ETS2LA_REFERENCE.md` for source navigation.

## Optional proposals for later approval

- If native world objects cannot provide suitable ribbon transforms or visual quality, evaluate an in-process DirectX 11 mesh renderer using [MinHook](https://github.com/TsudaKageyu/minhook) and the [ETS2LA depth plugin](https://github.com/ETS2LA/depth). This would still run entirely inside the game but would require explicit frame alignment and depth testing.
- Build the aircraft-inspired speed, heading and navigation instrument HUD after the driving trace is accepted.
- Add truck-specific braking guidance and curvature-based speed coloring after the navigation path itself is reliable.
- Expand validation to map mods, ATS and additional game renderer configurations.
