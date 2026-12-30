# Anti-Fatigue Driving Trace Plan

**Status** — Three core features implemented with independent hot-reloadable controls. Automated build and unit tests pass. Live ETS2 driving verification is pending.

Reduce both visual eye strain and highway hypnosis on long motorway hauls by combining three independent, telemetry-driven behaviors on the in-world driving trace:

1. **Near-hood flicker cutout + rhythmic cruise spacing** on monotonous straights.
2. **Monotony-triggered runway "rabbit" pulse / gentle color wave** after sustained straight cruise.
3. **Directional lane-drift glow** when drifting off lane center at highway speed without a turn signal.

This plan uses existing route geometry and SCS telemetry. The directional alert adds feathered amber glow models to the `.scs` package and renders them alongside the four-band arrows.

## Available Signals & Constraints

- **Already wired in `hud_collector.snapshot()` ([hud_types.hpp](src/hud/hud_types.hpp)):** `speed_mps`, `steering`, `blinker_left`, `blinker_right`, `cruise_control_mps`, `dashboard_backlight`. Because the SCS SDK allows only one callback per channel/type, read these from `hud_collector.snapshot()` when `SATNAV_ENABLE_HUD` is enabled (and only register standalone callbacks if built without HUD).
- **Already computed in [plugin.cpp](src/plugin/plugin.cpp):** truck world pose (`truck`), smoothed centerline (`smoothed`), planned `LaneChange` spans, and per-segment `SegmentBand` (`blue`, `green`, `yellow`, `red`).
- **Navigation priority:** Curves (`yellow`/`red`), roundabouts, and active `LaneChange` spans must always stay dense, solid, and unambiguous — anti-fatigue spacing and monotony animations only apply on calm `blue` cruise stretches.

## Implementation Sequence

1. **Anti-fatigue state machine & segment processor (`src/route/anti_fatigue.hpp`, `src/route/anti_fatigue.cpp`)**
   - Define `AntiFatigueConfig` and `AntiFatigueInput` (`dt_seconds`, `speed_mps`, `steering`, `blinker_left`, `blinker_right`, `lateral_offset_m`, `has_active_lane_change`, `all_straight_cruise`).
   - **Feature 1 — Near-hood flicker cutout + rhythmic cruise cadence:**
     - Drop segments whose arc distance ahead of the truck is below `near_cutout_m` (default `12.0 m`) once above highway speed (e.g. `> 14 m/s` / `50 km/h`), eliminating high-frequency peripheral flicker directly under the windshield while keeping low-speed city/junction guidance complete up to the bumper.
     - On straight `blue` cruise segments outside any `LaneChange` span, apply a world-anchored rhythmic cadence using piece index (e.g. **3 arrows drawn, 2 skipped**) to break the ~22 Hz uniform-grid trance at 80–90 km/h. Any `green`/`yellow`/`red` segment or lane-change zone keeps 100% density.
   - **Feature 2 — Monotony detector + runway "rabbit" pulse:**
     - Track `monotony_seconds`: increments while speed `>= 16.7 m/s` (`60 km/h`), `|steering| < 0.05`, route ahead is predominantly `blue` cruise, and no lane change is active; decays quickly when turning, braking, or maneuvering.
     - Once `monotony_seconds >= monotony_trigger_s` (default `120 s`), periodically launch a bright chasing pulse (e.g., a 3-arrow packet advancing forward from `near_cutout_m` to horizon at ~`110 m/s` every `2.0 s`, switching those arrows to `green` or alternating `green`/`yellow` accent, with optional subtle `+0.06 m` lift) so the eye has a calm, non-hypnotic forward cue.
   - **Feature 3 — Directional lane-drift glow:**
     - Compute signed lateral displacement of `truck->position` from the nearest point on `smoothed` (positive right, negative left).
     - Trigger drift alert when speed `>= 16.7 m/s` (`60 km/h`), `|lateral_offset_m| >= drift_threshold_m` (default `0.75 m`), no matching turn signal is active (`!blinker_left && !blinker_right`), and not inside a `LaneChange` span, sustained for `>= 0.4 s` (debounce brief bumps).
     - While active, restore the nearest `35 m` of arrows at full density. A soft amber overlay sweeps from the drifted side toward the center of the driving trace every `1.0 s`, independently of the navigation colors. Fade over the farthest third of the alert range and release over `0.25 s` when `|lateral_offset_m|` returns below `0.45 m` (hysteresis).
   - Add unit tests in `tests/anti_fatigue_tests.cpp` registered with `ctest`:
     - Near-hood cutout hides `< 12 m` at 80 km/h and preserves all segments at 30 km/h.
     - Rhythmic cruise cadence keeps curves (`yellow`/`red`) and lane-change spans intact while grouping `blue` cruise pieces.
     - Monotony timer triggers only after sustained straight cruise and resets on steering/curve input; rabbit pulse advances monotonically with time.
     - Lane-drift alert fires when drifting > 0.75 m without blinkers, sweeps inward from the correct side, preserves navigation colors, is suppressed when blinkers are on or during a `LaneChange`, and fades with hysteresis when re-centered.

2. **Plugin & config integration**
   - [plugin.cpp](src/plugin/plugin.cpp):
     - Instantiate `satnav::AntiFatigueController`, reset it on `SCS_TELEMETRY_EVENT_paused` / navigation loss.
     - In `update_trace()`, compute lateral offset from `smoothed`, populate `AntiFatigueInput` from `truck_speed` + `hud_collector.snapshot()` (blinkers & steering), and run the processor on `segments` before converting to `rto::world::Piece`.
   - [hud_config.hpp](src/hud/hud_config.hpp), `src/hud/hud_config.cpp`, [ets2_satnav.ini](ets2_satnav.ini): add hot-reloadable `[driving_line]` settings:
     - `anti_fatigue = 1`
     - `near_cutout_m = 12.0`
     - `monotony_trigger_s = 120.0`
     - `drift_threshold_m = 0.75`
     - Independent switches `near_cutout`, `cruise_cadence`, `monotony_pulse` and `lane_drift_alert` plus cadence counts, speed thresholds, pulse speed/period, and drift clear/debounce/`drift_glow_distance_m`/`drift_glow_period_s` controls.

3. **Build & verification**
   - Build all targets and run `ctest` (`route_trace`, `anti_fatigue_tests`, `hud_core_tests`, `hud_dx11_tests`).
   - Verify in ETS2:
     - City driving (< 50 km/h): trace starts right ahead of truck with full density.
     - Motorway cruise (80–90 km/h): first 12 m cleared, grouped cruise cadence, curves stay solid.
     - After 2 minutes of straight motorway cruise: smooth runway rabbit pulse activates and cleanly stops when approaching an exit or sharp bend.
     - Intentional slow drift toward either shoulder without blinker: amber glow flows from that side toward the nearest 35 m of trace; repeating with blinker on triggers no false alarm.

---

## Notes & Optional Proposals (Pending Acceptance)

- **Day / night adaptive dimming:** Use the already-collected `dashboard_backlight` (or headlight state) to swap to a softer, warmer low-glare night texture set in [make_assets.py](tools/make_assets.py) for long night-driving sessions.
- **In-game rest timer tie-in:** Subscribe to ETS2's rest-stop / fatigue telemetry channel so the monotony trigger shortens automatically as the in-game driver gets close to needing rest.
- **End-of-straight wake-up ripple:** When a `yellow`/`red` curve first enters the horizon after an active monotony period, send a single reverse-chasing amber ripple from the curve back toward the truck to break autopilot early.
- **Composability with audio-reactive trace:** If [AUDIO_REACTIVE_TRACE_PLAN.md](AUDIO_REACTIVE_TRACE_PLAN.md) is also implemented, the rabbit pulse can reuse glow tier `2` (bright white-cyan halo) instead of switching bands to `green`, keeping color coding even cleaner.
