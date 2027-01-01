# Changelog

## 0.4

- Add ten configurable cruise driving-line transformations, including audio-reactive effects, and smooth spatial transitions between modes.
- Add a standalone driving-line preview tool for inspecting cruise transformations and their transitions.
- Add an optional fixed cruise transformation sequence with randomized hold and transition durations.
- Cycle through multiple enabled cruise transformations in shuffled order with random hold times and quintic-eased transitions of random duration.
- Add a configurable Windows media playback panel with album art and an audio spectrum visualizer.
- Keep lane-drift alerts visible alongside cruise driving-line transformations.
- Install the supplied configuration alongside the game executable while preserving existing settings.

- Port cab capture, minimap, and 3D driving line rendering to DirectX 11 GPU pipelines.
- Add a heading-up windscreen minimap drawn from cached roads, junctions, and the active SatNav trace, with 50 m and 100 m range rings (`show_map`).
- Add external-audio-reactive driving trace effects driven by shared-mode Windows bass beats (excluding ETS2), with configurable sensitivity, bass cutoff, cab-relative wave speed, pulse length, distance falloff, and independent glow, lift, and center-thread intensity multipliers.
- Add anti-fatigue lane-drift alerts rendered as inward directional glow sweeps during unsignaled lane drift.
- Add configurable `[cruise_transform]` driving-line modes (`split_wing`, `unzip`, `condense`) with an optional luminous center thread and smooth reassembly when cruise is interrupted.
- Prepare the repository for public distribution with GPL-2.0 licensing, pinned Git submodules, and updated English and Simplified Chinese READMEs.

## 0.3

- Preserve junction geometry when anticipating lane changes, including roundabouts and exits.
- Align single-lane one-way road traces with adjoining prefab lanes.
- Correct lane alignment along the mapped divider on 2+1 roads in both directions.
- Localize HUD configuration descriptions and installer prompts in Chinese.
- Include installation instructions, HUD configuration and release notes in the portable ZIP.

## 0.2

- Replace the driving ribbon with road-aligned arrow stacks, curvature-based colors and placement smoothing.
- Add a configurable windscreen HUD and independently adjustable attitude elements.
- Add configurable lane-change lead distance, maneuver distance, arrow length and spacing.
- Anticipate abrupt lateral shifts in mapped route geometry.
- Add one-click deployment and interactive game-directory selection in the installer.

## 0.1

- Initial driver-seat prototype with in-world SatNav route rendering and local map preparation.
