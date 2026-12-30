# Audio-Reactive Driving Trace Plan

**Status** — Implementation complete. Native builds (HUD enabled and disabled), all four test suites, and live WASAPI process exclusion passed. The updated plugin and model package are installed. In-game HDR bloom and driving verification are pending because launching ETS2 through Computer Use was declined.

Make the in-world driving trace react to external Windows audio (foobar2000, Spotify, browsers, or any other player) by launching a bass glow / kick shockwave from the truck that propagates forward along the ribbon, while excluding ETS2's own engine and road audio.

## Architecture & Constraints

- **Target OS:** Windows 10 Build 20348+ / Windows 11 (verified on this machine: Windows 11 Build `26100`).
- **Audio capture:** Native Windows Core Audio (`ActivateAudioInterfaceAsync` with `VIRTUAL_AUDIO_DEVICE_PROCESS_LOOPBACK` and `PROCESS_LOOPBACK_MODE_EXCLUDE_TARGET_PROCESS_TREE` targeting `GetCurrentProcessId()`). Captures all system shared-mode audio except `eurotrucks2.exe` with zero third-party audio dependencies.
- **Navigation safety:** Preserve the existing `blue` / `green` / `yellow` / `red` band meanings so a bass drop never looks like a braking warning on a straight road.

## Implementation Sequence

1. **Glow-tier arrow assets ([make_assets.py](tools/make_assets.py))**
   - Extend `render_forza_arrow` and `build_package` to emit 3 glow tiers per band (`0` base, `1` mid bass glow, `2` peak kick bloom):
     - Keep tier `0` identical to the current Forza chevron (`1.10 m` wide, `eut2.dif.lum.over` luminance `1.8`).
     - For tiers `1` and `2`, share the original band texture, raise material luminance (`3.2` and `5.0`) for Prism3D's HDR post-process bloom, and widen the chevron mesh (`1.22 m` and `1.34 m`) so kicks physically swell as they pass. The bloom appearance depends on the in-game HDR rendering pipeline.
   - Package `4 lengths × 4 bands × 3 tiers = 48` `.pmd` variants into `build/ets2_satnav.scs`.

2. **Bass detector & 1D wave engine (`src/route/audio_wave.hpp`, `src/route/audio_wave.cpp`)**
   - `BassDetector`:
     - Downmix stereo float32 to mono.
     - Apply a 2nd-order Butterworth low-pass filter (configurable cutoff, default 120 Hz) at the capture sample rate to isolate kick drums and sub-bass.
     - Compute short-window RMS energy (~10 ms hops) against an exponential moving baseline (auto-gain across quiet and loud tracks) with a silence noise-floor gate.
     - Apply trigger sensitivity to the bass energy above baseline and output a normalized kick impulse `∈ [0, 1]`.
   - `TraceWave`:
     - Maintain a fixed-size time ring buffer (~2.5–3 s history).
     - `advance(dt_seconds, kick_impulse, pulse_duration_s)` records smoothed wave energy with a configurable decay time.
     - Sample arc distance ahead of the moving truck, with the wave emitting at 6 m ahead of the truck's matched route position. The default 32 m/s propagation is relative to the truck, and the intensity multiplier controls glow tiers and vertical lift independently of detection sensitivity.
     - Fade the wave with distance and during its final half-second of history, returning continuous `intensity ∈ [0, 1]` and quantized `glow_tier ∈ {0, 1, 2}`.
   - Add unit tests in `tests/audio_wave_tests.cpp` registered with `ctest`:
     - Silence stays at `0.0` (no noise-floor phantom triggers).
     - Synthetic 60 Hz kick bursts produce impulse `> 0.7`.
     - High-frequency signals (e.g. 4 kHz sine) are attenuated below threshold.
     - `TraceWave::sample(d)` propagates a pulse outward at `wave_speed_mps` and decays monotonically with distance.

3. **Native WASAPI process-exclude capture (`src/plugin/audio_capture.hpp`, `src/plugin/audio_capture.cpp`)**
   - Dedicated background worker thread initialized with `COINIT_MULTITHREADED`.
   - Activate `VIRTUAL_AUDIO_DEVICE_PROCESS_LOOPBACK` via `ActivateAudioInterfaceAsync` with `PROCESS_LOOPBACK_MODE_EXCLUDE_TARGET_PROCESS_TREE` and `TargetProcessId = GetCurrentProcessId()`.
   - Initialize `IAudioClient` in shared loopback event-driven mode (`AUDCLNT_SHAREMODE_SHARED | AUDCLNT_STREAMFLAGS_LOOPBACK | AUDCLNT_STREAMFLAGS_EVENTCALLBACK`) at 48 kHz stereo float32 (`WAVEFORMATEXTENSIBLE`).
   - Run `BassDetector` on the capture thread and publish the peak impulse since last read via `std::atomic<float>` (lock-free handoff to the game thread).
   - Start cleanly on plugin init (or driving start) and join/release COM resources cleanly in `scs_telemetry_shutdown`.
   - Link `mmdevapi` to `ets2_satnav` in [CMakeLists.txt](CMakeLists.txt) (`ole32` is already linked).

4. **Renderer, plugin & config wiring**
   - [satnav_world_lines.hpp](src/plugin/satnav_world_lines.hpp) & [world_lines.cpp](src/plugin/world_lines.cpp): extend `rto::world::publish(...)` to carry per-piece glow tier (`0..2`) indexing into the 48-slot lazy model pool (only the active `arrow_length_m` models are instantiated at runtime).
   - [plugin.cpp](src/plugin/plugin.cpp):
     - Manage `AudioCapture` lifecycle.
     - In `update_trace()`, consume the atomic kick impulse, advance `TraceWave`, accumulate arc distance `d` along `segments`, and assign each piece's `glow_tier` plus a subtle continuous vertical lift (`+0.00..0.07 m` scaled by wave intensity).
   - [hud_config.hpp](src/hud/hud_config.hpp), `src/hud/hud_config.cpp`, [ets2_satnav.ini](ets2_satnav.ini): add hot-reloadable `[driving_line]` options:
     - `audio_reactive = 1`
     - `audio_sensitivity = 1.0`
     - `audio_bass_cutoff_hz = 120.0`
     - `audio_intensity = 1.0`
     - `audio_pulse_duration_s = 0.35`
     - `audio_wave_speed_mps = 32.0` (relative to the truck; existing configurations with the previous default of 140 m/s and no new audio keys migrate on load)

5. **Build & verification**
   - Run `tools/make_assets.py --preview` and visually inspect the base / glow1 / glow2 chevron geometry and shared texture. HDR bloom must be inspected in-game.
   - Build all targets and run `ctest` (`route_trace`, `audio_wave_tests`, `hud_core_tests`, `hud_dx11_tests`).
   - Verify in ETS2 with foobar2000 playing that kicks launch waves outward along the trace, pausing music returns to the static ribbon, and truck engine/horn audio produces no false triggers.

   Verification completed outside ETS2: the package contains 48 PMD variants and four shared DDS textures, with all original base assets byte-identical. A live synthetic 60 Hz burst produced peak impulse `0.000` during silence, `0.000` from the capturing process, and `1.000` from a separate process.

   Follow-up verification: cutoff and sensitivity affect detection, intensity and pulse duration affect the rendered wave independently, and a moving truck retains the correct cab-relative wave position. All four native test suites pass, and the updated DLL and tuning options are installed.

---

## Notes & Optional Proposals (Pending Acceptance)

- **foobar2000 output mode:** WASAPI process loopback captures **WASAPI Shared** audio (foobar2000 v2's default). If foobar2000 is set to **WASAPI [exclusive]** or **ASIO**, it bypasses the Windows mixer and loopback receives silence; switch foobar2000 to shared output for capture to work.
- **Standalone live audio probe (`audio_probe.exe`):** Optional small CLI executable printing a live terminal bass meter while foobar2000 plays, to verify WASAPI capture and tune kick punch without launching ETS2.
- **Daytime contrast shift:** On `blue` cruise segments, shifting `glow2` slightly toward icy white or electric violet increases midday visibility on bright sunlit asphalt where HDR bloom is subtler.
- **Corner safety damping:** Optionally attenuate or suppress bass swell on `yellow`/`red` braking segments so corner warnings stay visually unmistakable during heavy drops.
