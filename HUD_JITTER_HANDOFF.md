# Windscreen HUD jitter handoff

## Current state

- ETS2 1.62.4.2, DX11, HDR10, local ETS2_DLSS with FrameGeneration=2x and Manual ReShade (`ReShade64.dll`).
- The user confirmed that the HUD is now visible, but jitters constantly, including when stationary. The user authorized modifications to both `ETS2_GPS_HUD` and the sibling `F:/workspace_git/ETS2_DLSS` repository.
- Installed `E:/Games/Steam/steamapps/common/Euro Truck Simulator 2/bin/win_x64/plugins/ets2_satnav.dll` SHA-256 begins `3524db54e3d4`. This is the visible build, before the current unbuilt jitter changes. The packaged DLL and ZIP were updated to that build. Both core CTest suites passed, and the swapchain-path preview generated 6,228 illuminated HUD pixels.
- The log at `C:/mnt/HDD_1/Users/Administrator/Documents/Euro Truck Simulator 2/ets2_satnav.log` confirmed the post-ReShade hook is invoked and the projected quad is in the windscreen (`vis=1`, `draws=3776`, `reshade=3775` at 16:26:12).

## Diagnosed issues

1. SCS cabin/head positions use a different origin from the ETS2LA synchronized truck pose. At rest, measured SCS origin relative to ETS2LA truck in truck-local space was approximately (0.05, -2.02, -0.29) metres. The first correction used SCS world position directly. That made the HUD visible in projection but mixed telemetry and camera timestamps, resulting in depth/size drift while driving (clip W about 0.84 at rest to 1.27 at speed). The reference `ETS2LA/ETS2LA.Game/SDK/Camera.cs` explicitly documents this timing issue.
2. DLSS Manual ReShade runs `FrameGenerationCompositionCapture::apply_post_ui_pass`, which replaces the backbuffer with a HUD-less scene, runs effects, then recomposes known UI. The old HUD draw before this pass was discarded. Hooking `ReShadeUpdateAndPresentEffectRuntime` and drawing after the call made the HUD visible, but put it into the HUD-less scene which DLSS frame generation interpolates using scene motion/depth. This is a likely source of constant jitter, pending UI-layer verification.

## Work in progress (unbuilt and unverified)

- `src/hud/windscreen_math.*` now contains a stateful `WindscreenProjector` that retains the SCS-origin offset in synchronized ETS2LA truck-local coordinates. It prefers a stationary calibration and resets upon truck configuration revision changes.
- `TelemetrySnapshot` and `ScsTelemetryCollector` track the truck configuration revision, and the renderer and preview now use the projector. `tests/hud_tests.cpp` adds a moving-camera regression checking that a later SCS translation does not affect the HUD projection. No build or test was run after these changes. Check this before proceeding.
- No changes have been made to ETS2_DLSS in this session. Its working tree already has user changes in `src/core/core.cpp`, `src/hooks/d3d11_hooks.cpp`, several frame-generation / ReShade files and tests. Preserve them. The sibling repository is outside the current writable roots. Its edits/build/deployment require filesystem escalation even though the user authorized the scope.

## Next implementation

1. Build/test HUD projection changes (`cmake --build build/native --config Release`, `ctest --test-dir build/native -C Release --output-on-failure`). Update the regression fixture with the current logged actual cabin `(0,1.25,-2.32)` and head `(-0.72,1.45,0.43)` anchors if appropriate.
2. Add a narrow DLSS exported registration function for a HUD draw callback, using the actual swapchain and optional UI coverage RTV. In `ETS2_DLSS/src/hooks/d3d11_hooks.cpp`, invoke it after manual ReShade recomposition and before `finish_composition`, alongside the existing tuning overlay. Keep callback registration/unregistration synchronized with plugin lifetime. `FrameGenerationUiAlpha` already holds a `coverage_` RGBA16F texture and extracts its alpha into an R8 mask; expose the coverage RTV for this draw.
3. In the HUD renderer, draw the quad into both the backbuffer (SV_Target0) and optional DLSS coverage RTV (SV_Target1) in one draw. Use independent blend states with premultiplied alpha on target 0 and alpha-only write on target 1, matching `ETS2_DLSS/src/renderer/frame_generation_ui_alpha.cpp:42`. Keep the standalone native rendering path when DLSS is absent. Replace the manual ReShade draw path for the matched DLSS build with the registered callback, so the HUD is excluded from scene interpolation and included in the frame-generation UI mask.
4. Verify the renderer writes coverage alpha without additional full-canvas rendering. Check both projects' tests and installed binary hashes. ETS2 must be closed for installation. Ask the user to test parked, driving and head-look with FG enabled. Computer-use permission previously denied launching ETS2, so use live logs and the user's visual confirmation.

Existing structure notes are `REPO_STRUCTURE.md` in HUD and `REPOSITORY_MAP.md` in DLSS. The DLSS repository instructions require recording investigations in its `out/` directory; no DLSS write has occurred yet.
