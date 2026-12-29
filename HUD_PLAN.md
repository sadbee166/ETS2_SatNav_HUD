# Standby Aircraft-Inspired Racing Windscreen HUD Plan

## Goal

Build an aircraft-inspired racing dashboard HUD module that renders onto the truck's windscreen inside ETS2 (Windows x64, DirectX 11). The module remains completely isolated on **standby** and does not interfere with the WIP SatNav driving trace (`ets2_satnav.dll`, `src/plugin/plugin.cpp`, `src/route/*`, `tools/build.ps1`, `tools/install.ps1`) until the main mod explicitly opts it in.

## Isolation & Opt-In Architecture

- `src/hud/` — core telemetry types, instrument geometry/state, 3D windscreen projection math, Dear ImGui HUD painter, DX11 offscreen-texture + 3D windscreen quad renderer, MinHook DX11 `Present`/`ResizeBuffers` hook, and an opt-in SCS telemetry collector helper.
- `tests/hud_tests.cpp` — deterministic unit tests covering instrument kinematics, tape/ladder calculations, shift lights, and 3D windscreen projection.
- `tools/hud_preview/` — standalone Win32 + DX11 preview application with simulated driving telemetry and interactive camera head-look to visually verify and tune the HUD without launching ETS2.
- `tools/build_hud.ps1` — dedicated build and test script for the standby HUD module.
- `CMakeLists.txt` — gated behind `option(SATNAV_BUILD_HUD "Build standby windscreen HUD module" OFF)` so default builds and `tools/build.ps1` remain untouched.
- Integration surface (`src/hud/windscreen_hud.hpp`):
  - `hud::TelemetrySnapshot` — plain struct populated from SCS Telemetry channels (`truck.speed`, `truck.engine.rpm`, `truck.displayed.gear`, `truck.world.placement`, `truck.cabin.offset`, `truck.head.offset`, `truck.local.velocity.linear`, `truck.local.acceleration.linear`, `truck.effective.*`, `truck.cruise_control`, `truck.brake.*`, `truck.navigation.*`, `truck.dashboard.backlight`, lights/warnings) and `SCS_TELEMETRY_CONFIG_truck` (`rpm_limit`, `cabin_position`, `head_position`, `retarder_step_count`).
  - `hud::CameraSnapshot` — plain struct matching `Local\ETS2LACameraProps`.
  - `hud::WindscreenHud` — lifecycle API (`install()`, `update(telemetry, camera)`, `set_enabled(bool)`, `shutdown()`).

## Dependencies

- **MinHook** — reused from `third_party/BackingLanePrediction/third_party/minhook` to hook `IDXGISwapChain::Present` (vtable 8) and `ResizeBuffers` (vtable 13).
- **Dear ImGui** (MIT, pinned under `third_party/imgui/`) — `ImDrawList` + `imgui_impl_dx11` rendering vector avionics primitives and pre-baked typography into an offscreen DX11 RGBA texture (`ID3D11Texture2D`).
- **DirectX 11 (Windows SDK)** — minimal HLSL vertex/pixel shader compositing the offscreen HUD texture onto a 3D windscreen combiner quad with premultiplied alpha.

## Aircraft × Racing HUD Design & Windscreen Placement

- **3D Windscreen Anchoring (`src/hud/windscreen_math.*`):**
  - Anchors a virtual combiner quad in cab-local space relative to `cabin_position + head_position` + live `truck.cabin.offset` (automatically adapts to LHD and RHD trucks and moves with cab suspension and head-look/TrackIR).
  - Default mount sits ahead of the driver eye (~0.95 m forward, slight windscreen rake pitch, ~0.42 m × 0.24 m), transformed into world space via `CameraSnapshot::truckPosition`/`truckRotation` and projected through the live camera `View * Projection` matrix.
- **Instrument Layout (`src/hud/hud_layout.*`, `src/hud/hud_painter.*`):**
  - **Visual language:** High-contrast fighter-HUD green/cyan primary symbology with amber caution and red critical/shift states; minimal framing and crisp vector ticks.
  - **Top Heading Tape:** Scrolling compass scale (`N/E/S/W` + degree ticks), center lubber triangle, and boxed digital heading.
  - **Center Combiner:** Artificial horizon line + pitch ladder (truck pitch/roll) and boresight / flight-path velocity marker (local linear velocity slip).
  - **Left Airspeed-Style Speed Tape:** Scrolling km/h tape, boxed digital speed readout, speed-limit bug & overspeed tint (`navigation.speed.limit`), and cruise-control setpoint caret (`cruise_control`).
  - **Right Racing Powertrain Cluster:** Vertical/curved RPM bar with progressive GT/F1 shift-light LEDs (green → amber → flashing red near `rpm_limit`), oversized gear numeral (`R`/`N`/`1`–`16`), and slim vertical throttle / brake / retarder bars.
  - **Bottom Telemetry & Nav Strip:** Compact 2D G-force vector indicator (`local.acceleration.linear`), crisp annunciator pills (blinkers, high beam, engine brake, retarder step, parking brake, low air/fuel/temp warnings), and minimal SatNav distance / ETA readout.

## Verification

1. Deterministic TDD unit tests (`tests/hud_tests.cpp`) for speed tape, RPM/shift lights, gear formatting, heading wrap-around, pitch/roll ladder, G-force kinematics, and 3D windscreen quad projection & culling.
2. Visual verification using standalone `hud_preview.exe` across scripted driving states and interactive head-look.
3. Non-interference check running existing `tools/build.ps1` unchanged.

## Deferred Proposals (Out of Scope Until Explicitly Requested)

- Optical collimation ("infinity focus") projection mode.
- Fixed 2D screen-space fallback mode without `ets2la_plugin.dll`.
- In-game calibration hotkeys, per-truck `.ini` persistence, and automatic backlight dimming curve tuning.
- Braking / cornering deceleration advisor integrated with the SatNav route module.
