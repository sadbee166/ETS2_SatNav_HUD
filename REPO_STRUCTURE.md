# Repository Structure

Quick navigation reference for `ETS2_GPS_HUD`.

```text
ETS2_GPS_HUD/
├── Deploy.cmd                  # Routine deployment with navigation cache reuse
├── Deploy-Full.cmd             # Deployment with a fresh map export
├── CHANGELOG.md               # Release history
├── 安装.txt                     # Chinese installation instructions bundled with releases
├── ets2_satnav.ini             # User-editable configuration bundled with releases
├── CMakeLists.txt              # Root build: satnav_core, ets2_satnav, hud_core/hud_dx11/hud_preview (SATNAV_BUILD_HUD=ON)
├── PLAN.md                     # Main Objective 1 plan (in-world SatNav driving trace)
├── ROUTE_GEOMETRY_PLAN.md      # Roundabout trace correction and lane-change regression plan
├── HUD_PLAN.md                 # Objective 2 plan (aircraft-inspired racing windscreen HUD, opted in)
├── AUDIO_REACTIVE_TRACE_PLAN.md # Windows audio-reactive bass glow / kick wave plan (process-exclude loopback)
├── ANTI_FATIGUE_TRACE_PLAN.md  # Anti-fatigue trace plan (near-hood cutout, monotony pulse, lane-drift alert)
├── ETS2LA_REFERENCE.md         # Notes on ETS2LA SDK shared memory and reference sources
├── REPO_STRUCTURE.md           # This file
├── src/
│   ├── route/                  # Route matching, predictive lane changes, lateral shift correction, 3D ribbon sampling
│   │   ├── audio_wave.*        # Bass detection and time-delayed glow wave along the trace
│   │   └── anti_fatigue.*      # World-anchored cruise cadence, monotony pulse and directional drift glow
│   ├── plugin/                 # Active: ets2_satnav.dll SCS plugin lifecycle, Prism3D trace hook & HUD opt-in
│   │   ├── audio_capture.*     # WASAPI external-process loopback, worker and atomic kick handoff
│   │   ├── world_lines.cpp     # Native renderer with arrow length, luminance and directional glow models
│   │   └── satnav_world_lines.hpp # Preset selection interface
│   └── hud/                    # Active (opted in): aircraft-racing windscreen HUD module
│       ├── hud_types.hpp       # TelemetrySnapshot, CameraSnapshot, WindscreenMount, HudPalette, math types
│       ├── hud_config.*        # ets2_satnav.ini parser/formatter/loader for [driving_line], HUD placement, scale, toggle and [hud.colors]
│       ├── windscreen_math.*   # 3D cab-anchored quad projection & Local\ETS2LACameraProps decoder
│       ├── hud_model.*         # Deterministic speed/heading tapes, pitch ladder, shift lights, G-force, nav formatting
│       ├── minimap.*           # Spatial lane index and heading-up projection of nearby roads and route
│       ├── hud_painter.*       # Dear ImGui ImDrawList avionics + racing dashboard renderer (1280x720)
│       ├── dx11_windscreen_renderer.* # Offscreen DX11 texture + HLSL 3D windscreen quad shader + state guard
│       ├── windscreen_hud.*    # Standby opt-in runtime facade (MinHook DX11 Present/ResizeBuffers + camera mmap)
│       └── scs_telemetry_collector.*  # Ready-to-wire SCS Telemetry channel & truck config binder
├── tests/
│   ├── map_prep_alignment.py   # Check one-way and 2+1 road alignment in an exported Europe cache
│   ├── route_tests.cpp         # Active SatNav route tests (ctest: route_trace)
│   ├── audio_wave_tests.cpp    # Bass detector and trace-wave propagation (ctest: audio_wave_tests)
│   ├── anti_fatigue_tests.cpp  # Cruise spacing, monotony timing and drift alerts (ctest: anti_fatigue_tests)
│   ├── hud_tests.cpp           # HUD core/math unit tests (ctest: hud_core_tests, requires SATNAV_BUILD_HUD=ON)
│   └── hud_dx11_tests.cpp      # WARP DX11 dual-RTV / HDR10 renderer tests (ctest: hud_dx11_tests)
├── tools/
│   ├── deploy.ps1              # Launcher defaults and build/install sequence
│   ├── build.ps1               # Active SatNav build & test pipeline (untouched by HUD module)
│   ├── build_hud.ps1           # Dedicated build & test script for standby HUD module
│   ├── package.ps1             # Assemble portable release ZIP and documentation
│   ├── install.ps1             # ETS2 plugin + map cache + .scs installer
│   ├── make_assets.py          # SatNav arrows and feathered emissive drift-glow .scs generator
│   ├── MapPrep/                # C# (.NET 10) TruckLib map geometry exporter (road/prefab lane metadata)
│   └── hud_preview/            # Standalone Win32 + DX11 desktop HUD previewer (hud_preview.exe)
├── third_party/
│   ├── BackingLanePrediction/  # MIT Prism3D world renderer, MinHook, SCS Telemetry SDK
│   ├── TruckLib/               # GPL-2.0 SCS map/archive parser
│   └── imgui/                  # MIT Dear ImGui v1.93.1 (used only when SATNAV_BUILD_HUD=ON)
└── ETS2LA/                     # Reference project and version-matched game-side SDK binaries
```
