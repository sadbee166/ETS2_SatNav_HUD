# Keep the driving trace in lane through roundabouts

**Status** — Candidate implemented and offline checks passed. Release awaits resolution of the single-path ambiguity and in-game verification.

Keep the selected lane's bends through roundabout entries, circulating lanes and exits. Continue to anticipate genuine lane changes on straight roads, curved roads and motorway merges.

## What the investigation found

[build_trace](src/route/route.cpp) combines road and junction samples into one path. Its `advance_jogs` pass can interpret a short bend that returns to the incoming heading as a lateral shift. It then moves the approach sideways and straightens the bend.

In an offline probe of 1,658 paths with at least 30 samples and roughly 180° or more of heading variation, 1,414 produced trace points over 2 m from the input path. Bypassing `advance_jogs` reduced that count to zero. This measures deviation from mapped geometry. It does not establish curb clearance or identify every path as a roundabout.

The installed cache uses `ETS2NAV2`. The workspace copy uses `ETS2NAV1` with identical geometry but lacks road/prefab flags. Use the installed cache for classification tests.

- **Roads.** [MapPrep](tools/MapPrep/Program.cs) samples adjacent lanes at matching positions along a shared spline. All 61,578 multi-path road node pairs in the installed cache had matching sample counts. Use the existing `parallel_lanes` checks to establish correspondence. Equal counts alone do not prove parallelism.
- **Junctions.** Of 1,654 sharply turning prefab paths, 856 had only one path for the directed node pair. A path measured against itself always has zero lateral displacement. A single curve cannot by itself establish whether a bend is a merge.

## Implementation sequence

1. **Reproduce the defect first.** Add a failing regression in [route_tests.cpp](tests/route_tests.cpp) with a straight approach, a deflection around an island and several exits. Include a short entry bend that resumes the approach heading. For local replay, start with directed nodes `3152801781903654916 → 3152801526701228032`, where the probe measured 13.7 m of deviation. Record the raw trace and smoothed ribbon separately.
2. **Keep lane identity through detection.** Use the selected steps in `build_trace` before concatenation. Preserve the existing lane selection and `plan_lane_changes` behavior. Identify which remaining corrections actually depend on `advance_jogs` before replacing either call site.
3. **Measure lateral motion on roads.** Measure distance along a reference lane and signed displacement across its local cross-section. Use `corresponding_point` to match adjacent lanes at the same sample interval and interpolation fraction. Inner and outer lanes have different arc lengths. Keep the reference continuous across road boundaries so a change of lane index or road width cannot create a false maneuver. Interpolate the planned shift between the original 3D points to retain grade and banking.
4. **Handle junctions separately.** Use incoming and outgoing lane connections and any independent through path to establish a merge. Keep the selected prefab curve intact through ambiguous bends. Prevent corrections on either side from rewriting the protected span. For a single-path merge, compare the approach and departure geometry against the existing merge tests. If these cases remain indistinguishable from island deflections, document the conflicting fixtures and defer release until resolved.
5. **Compare before and after.** Replay the same poses, lookahead and driving-line settings on both versions. Group changed paths by maneuver and inspect unexpected differences. Leave smoothing, rendering, cache format and deployment unchanged.

## Acceptance checks

- Roundabout fixtures follow the selected path through entry, circulation and every tested exit. No shift starts on the approach solely because the route bends around an island.
- A curved road with no lane change produces no lateral maneuver. A genuine shift on the same bend reaches the intended lane with the configured lead and shift distances.
- Existing tests for single-path jogs, connected merges, successive shifts, grade, moving-truck continuity and arrow anchoring still pass. Rebuild the test target and run `ctest --test-dir build/tests -C Release -R route_trace --output-on-failure`.
- Replay local `motorway_merge.bin`, `prefab_merge_route.bin` and `three-to-two_merge.bin` from `build/data`. Compare lane choice and shift timing. Repeat the sharp-turn probe and review remaining deviations over 2 m individually.
- Verify in game that the ribbon stays off sidewalks and green belts on representative single- and multi-lane roundabouts. Check approaches from a distance and while already circulating.

## Optional follow-up

If the current cache cannot distinguish the conflicting maneuvers, investigate retaining prefab navigation curve identities and connectivity in MapPrep. Evaluate that separately before changing the cache or requiring a map rebuild.

## Implementation and verification results

The candidate confines `advance_jogs` to otherwise straight single-path corridors. It classifies complete selected lanes before editing their trace samples, including when the truck is already partway through a junction. Independent parallel road lanes continue to use the existing reference-lane stationing and 3D cross-section interpolation in `plan_lane_changes` and `corresponding_point`. A prefab with competing paths for the same node pair, or another exit from the same entrance, keeps its selected geometry. Raw corrections stop at protected spans and do not treat gaps between lane endpoints as mapped jogs.

The initial roundabout entry regression failed against the baseline (`35d0cdc`). A separate shallow-exit regression failed against the first candidate, then passed after using junction entrance connectivity. The rebuilt `route_trace` suite passes, including both circulating lanes, four exit shapes, a moving pose, a departure maneuver, and unequal-radius road lanes with a banked shift spanning two road segments. All pre-existing route and ribbon assertions pass.

Installed `ETS2NAV2` cache probe, same isolated selected paths, poses and 400 m lookahead for both builds:

| Measurement | Baseline | Candidate |
| --- | ---: | ---: |
| Sharp-turn paths (1,654 prefab, 4 road) | 1,658 | 1,658 |
| Raw trace deviations over 2 m | 1,414 | 0 |
| Smoothed trace deviations over 2 m | 1,414 | 0 |
| Maximum raw deviation | 13.995 m | 0.0025 m |
| Maximum smoothed deviation | 14.006 m | 0.0933 m |
| Raw deviation on `3152801781903654916 → 3152801526701228032` | 13.675 m | 0 m |
| Smoothed deviation on the same path | 13.679 m | 0.0440 m |

The recorded motorway, prefab and three-to-two merge routes produced identical raw points and lane-change cues in all 32 comparisons. These used each starting road lane, speeds of 10 and 25 m/s, lookaheads of 150 and 300 m, and the default driving-line settings. Local comparison source and results are in `build/roundprobe/compare.cpp`, `before.csv` and `after.csv`.

### Remaining single-path ambiguity

The existing `jog` fixture requires advancing a single connected lateral deflection on an otherwise straight prefab. A traffic-island deflection can have the same incoming road, connector points, outgoing heading and directed nodes, with no competing exit in the cache. Those two fixtures are indistinguishable with the current inputs. The candidate retains the legacy behavior for that isolated case to preserve the existing merge tests. It protects the shallow exit once an independent exit from the same entrance is available and protects a turning prefab even when an individual entry bend resembles a merge. Additional lane connectivity or other map evidence is needed to resolve an isolated deflection conclusively.

The offline results measure adherence to the mapped path. Physical clearance from sidewalks and green belts remains unverified. Keep the candidate out of deployment until the isolated case is resolved and representative roundabouts have been checked in game.
