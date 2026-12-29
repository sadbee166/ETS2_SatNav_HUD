# Repository Structure

Quick navigation reference for `ETS2_GPS_HUD`.

```text
ETS2_GPS_HUD/
├── CMakeLists.txt              # Root build: satnav_core, ets2_satnav, hud_core/hud_dx11/hud_preview (SATNAV_BUILD_HUD=ON)
├── PLAN.md                     # Main Objective 1 plan (in-world SatNav driving trace)
├── HUD_PLAN.md                 # Objective 2 plan (aircraft-inspired racing windscreen HUD, opted in)
├── ETS2LA_REFERENCE.md         # Notes on ETS2LA SDK shared memory and reference sources
├── REPO_STRUCTURE.md           # This file
├── src/
│   ├── route/                  # Active: route matching, lane selection, 3D ribbon sampling
│   ├── plugin/                 # Active: ets2_satnav.dll SCS plugin lifecycle, Prism3D trace hook & HUD opt-in
│   └── hud/                    # Active (opted in): aircraft-racing windscreen HUD module
│       ├── hud_types.hpp       # TelemetrySnapshot, CameraSnapshot, WindscreenMount, math types
│       ├── windscreen_math.*   # 3D cab-anchored quad projection & Local\ETS2LACameraProps decoder
│       ├── hud_model.*         # Deterministic speed/heading tapes, pitch ladder, shift lights, G-force, nav formatting
│       ├── hud_painter.*       # Dear ImGui ImDrawList avionics + racing dashboard renderer (1280x720)
│       ├── dx11_windscreen_renderer.* # Offscreen DX11 texture + HLSL 3D windscreen quad shader + state guard
│       ├── windscreen_hud.*    # Standby opt-in runtime facade (MinHook DX11 Present/ResizeBuffers + camera mmap)
│       └── scs_telemetry_collector.*  # Ready-to-wire SCS Telemetry channel & truck config binder
├── tests/
│   ├── route_tests.cpp         # Active SatNav route tests (ctest: route_trace)
│   └── hud_tests.cpp           # Standby HUD unit tests (ctest: hud_core_tests, requires SATNAV_BUILD_HUD=ON)
├── tools/
│   ├── build.ps1               # Active SatNav build & test pipeline (untouched by HUD module)
│   ├── build_hud.ps1           # Dedicated build & test script for standby HUD module
│   ├── install.ps1             # ETS2 plugin + map cache + .scs installer
│   ├── make_assets.py          # SatNav ribbon .scs generator
│   ├── MapPrep/                # C# (.NET 10) TruckLib map geometry exporter
│   └── hud_preview/            # Standalone Win32 + DX11 desktop HUD previewer (hud_preview.exe)
├── third_party/
│   ├── BackingLanePrediction/  # MIT Prism3D world renderer, MinHook, SCS Telemetry SDK
│   ├── TruckLib/               # GPL-2.0 SCS map/archive parser
│   └── imgui/                  # MIT Dear ImGui v1.93.1 (used only when SATNAV_BUILD_HUD=ON)
└── ETS2LA/                     # Reference project and version-matched game-side SDK binaries
```
