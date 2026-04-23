# Local 0.9.16 Evaluation Path

This path is intentionally separate from the canonical Bench2Drive `0.9.15 + AdditionalMaps` lane.

Its job is to let the owned shell, replay, failure, and occupancy-upgrade loops run against the local
`CARLA 0.9.16` install that already exists on this machine.

## What It Adds

- a dedicated `Python 3.12` env path for the `carla==0.9.16` wheel
- a local route-pack builder that creates XML routes directly from CARLA spawn points
- a local runner that uses those generated routes instead of the unavailable Dev10 towns
- an automatic route replay report step that merges shell artifacts with leaderboard checkpoint results
- a checkpoint-profile lane for quick local tuning against the same generated route pack
- an overlay-comparison lane for tuning `planning_overlay` behavior against a fixed local route
- a geometry-family synthesis lane that turns saved route-tracking conflicts into derived runtime profiles
- a progress-escape synthesis lane that turns low-conflict stagnation pairs into bounded runtime escape rules

## Artifacts

- route XML: `artifacts/b2d/local_0916/<Town>/routes.xml`
- route summary: `artifacts/b2d/local_0916/<Town>/routes.summary.json`
- evaluator checkpoint json: `artifacts/b2d/local_0916/<Town>/eval.json`
- shell episodes: `artifacts/b2d/local_0916/<Town>/episodes`
- merged replay report: `artifacts/b2d/local_0916/<Town>/route_replay_report.json`
- tuned checkpoint comparison artifacts: `artifacts/b2d/local_0916/<Town>/eval-smoother.json`, `episodes-smoother`, `route_replay_report-smoother.json`
- overlay sweep summary: `artifacts/b2d/local_0916/<Town>/overlay_comparison.json`
- geometry synthesis summary: `artifacts/b2d/local_0916/<Town>/geometry_rule_synthesis-*.json`
- geometry-family replay/conflict summaries: `artifacts/b2d/local_0916/<Town>/route_replay_report-smoother-geometry-family-synth-v2-balanced.json`, `route_conflict_report-smoother-geometry-family-synth-v2-balanced.json`
- segment synthesis summary: `artifacts/b2d/local_0916/<Town>/segment_rule_synthesis-*.json`
- segment-synth replay/conflict summaries: `artifacts/b2d/local_0916/<Town>/route_replay_report-smoother-segment-synth-balanced.json`, `route_conflict_report-smoother-segment-synth-balanced.json`
- progress synthesis summary: `artifacts/b2d/local_0916/<Town>/progress_rule_synthesis-*.json`
- progress-synth replay/conflict/recursive summaries: `artifacts/b2d/local_0916/<Town>/route_replay_report-smoother-progress-synth-balanced.json`, `route_conflict_report-smoother-progress-synth-balanced.json`, `recursive_improvement-smoother-progress-synth-balanced.json`
- cross-route coordination synthesis summary: `artifacts/b2d/local_0916/<Town>/cross_route_coordination_synthesis-*.json`
- cross-route coordination replay/conflict/recursive summaries: `artifacts/b2d/local_0916/<Town>/route_replay_report-smoother-cross-route-coord-balanced.json`, `route_conflict_report-smoother-cross-route-coord-balanced.json`, `recursive_improvement-smoother-cross-route-coord-balanced.json`
- protected segment synthesis summary: `artifacts/b2d/local_0916/<Town>/protected_segment_synthesis-*.json`
- protected-segment replay/conflict/recursive summaries: `artifacts/b2d/local_0916/<Town>/route_replay_report-smoother-protected-segment-balanced.json`, `route_conflict_report-smoother-protected-segment-balanced.json`, `recursive_improvement-smoother-protected-segment-balanced.json`

## Why This Matters

- We stop blocking all progress on missing `Town11/Town12/Town13/Town15`.
- We can collect real local closed-loop artifacts from the owned shell path.
- The imported occupancy boundary can now be exercised on a live CARLA 0.9.16 loop.

## Entry Points

Build routes only:

```powershell
E:\shinhyeong\tools\envs\b2d_0916_py312\Scripts\python.exe E:\shinhyeong\scripts\bench2drive\build-local-0916-routes.py `
  --host 127.0.0.1 `
  --port 30000 `
  --town Town10HD `
  --output E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\routes.xml `
  --summary-output E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\routes.summary.json
```

Run the owned shell on the generated local route pack:

```powershell
powershell -ExecutionPolicy Bypass -File E:\shinhyeong\scripts\bench2drive\run-interop-local-0916.ps1
```

Run the local checkpoint-tuning lane:

```powershell
powershell -ExecutionPolicy Bypass -File E:\shinhyeong\scripts\bench2drive\run-interop-local-0916.ps1 `
  -RuntimeName checkpoint `
  -RuntimeProfile E:\shinhyeong\configs\runtime_profiles\vad-local-0916-smoother-v1.json `
  -CheckpointEndpoint E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\eval-smoother.json `
  -SavePath E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\episodes-smoother `
  -ReportOutput E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\route_replay_report-smoother.json
```

## Current Reality

The `carla==0.9.16` client path is now available and the evaluator can run end to end on this machine.

What is already confirmed:

- local route generation passes preflight on `Town10HD`
- the owned heuristic shell completed a real closed-loop run and wrote `eval.json` plus per-step shell artifacts
- the merged replay report currently ranks `blocked + min-speed + red-light + layout-collision` as the first local blocker bundle
- a first smoother checkpoint profile also runs end to end for side-by-side tuning
- the current best local run is `smoother-balanced`, which removes `blocked` and shifts the first failure mode to `route_dev`
- the route-follow precision lane can now run with explicit sign-conflict gating and conflict-relief policies inside the checkpoint runtime
- replay reports can now show `base_steer`, `tracked_steer`, sign-conflict state, blend, and conflict-relief values for the latest route-follow attempt
- geometry-family synthesis can now generate a derived checkpoint profile and rerun the same local route pack with family-aware arbitration
- the latest `smoother-geometry-family-synth-v2-balanced` artifact set completed end to end and wrote eval, replay, conflict, and recursive-improvement reports on `2026-04-17`
- the v2 result moved one route down to `route_tracking_sign_conflict_ratio = 0.0003`, while the remaining dominant hotspot shifted to the `route-0007/0008` right-opening-turn surface
- segment synthesis can now mine that right-opening-turn surface and emit `tracking_segment_rules` automatically
- the latest `smoother-segment-synth-balanced` artifact set completed end to end and pushed the old `route-0007/0008` conflict route down to `route_tracking_sign_conflict_ratio = 0.0293`
- the current local blocker stack is no longer the old `route-0004/0005` pair only; after protected segment synthesis the `route-0000/0001` sustained-turn blocker is mostly collapsed and the honest next blocker is `route-0008/0009` stagnation

What is still true:

- this lane is for rapid local iteration, not canonical Bench2Drive comparison
- current planner quality is still low and the main value is fast feedback for shell, planner, overlay, and occupancy-boundary improvements
- the next local tuning target is preserving `route-0004/0005` coordination while collapsing the new `route-0000/0001` right sustained-turn blocker family

## Latest Route-Follow Precision Finding

The first route-follow precision experiments were valuable, but they did not dethrone `smoother-balanced`.

- `smoother-precision-gated-balanced` proved that sign-conflict detection can be surfaced directly in the replay report
- `smoother-precision-gated-relief-balanced` reduced steering magnitude a little further without changing the failure mode
- both precision variants still ended in `blocked`, while `smoother-balanced` remains the only local lane that has demonstrated the `route_dev` transition

This means route-follow precision work is now a supporting diagnostic lane, not the top optimization target.

## Latest Geometry-Family Result

The local lane has now gone one level up from waypoint hotspot debugging.

- saved route conflicts are grouped into route geometry families such as `preview_future_cross:lane_shift:left`
- those families now synthesize runtime-profile patches automatically
- the checkpoint runtime can apply those patches, including `geometry_consensus` base steering

Latest observed result on `Town10HD`:

- global mean `score_route` reached `48.325`
- one route reached `score_route = 58.03` and `score_composed = 24.411828`
- the old left-family hotspot around `route-0004/0005` can now be reduced to `route_tracking_sign_conflict_ratio = 0.0003` on one route
- the remaining dominant conflict moved to a new right-family surface around `route-0007/0008`
- the next local blocker is now `high_stop_ratio` plus blocked/runtime stability cleanup, not only left-family steer disagreement

## Latest Segment-Synthesis Result

The local lane has now gone one more level up, from geometry families to segment-aware synthesis.

- the dominant right-family conflict segment `route-0007 -> route-0008` was mined from the saved conflict report
- that segment now gets its own runtime override via `tracking_segment_rules`
- the derived profile is `configs/runtime_profiles/vad-local-0916-smoother-segment-synth-v1.json`

Observed result on `Town10HD`:

- global mean `score_route` improved to `48.67`
- global mean `score_composed` improved to `17.87545`
- the old right-family conflict route dropped to `route_tracking_sign_conflict_ratio = 0.0293`
- the top blocker moved back to `route-0004 -> route-0005` stagnation and high-stop behavior
- the recursive loop now recommends `upgrade_progress_assist`, not more route-conflict synthesis

## Latest Progress-Synthesis Result

The local lane has now gone one step higher again, from segment-aware steering cleanup to pair-aware
progress escape synthesis.

- the dominant low-conflict stagnation pair `route-0004 -> route-0005` is now mined directly from the replay report
- the runtime can attach `tracking_progress_rules` to the pair or the pair+geometry-family form
- the derived profile is `configs/runtime_profiles/vad-local-0916-smoother-progress-synth-v1.json`

Observed result on `Town10HD`:

- global mean `score_composed` improved from `17.87545` to `20.668127`
- global mean `score_route` moved from `48.67` to `48.10`
- the top stagnation route fell from `stop_ratio = 0.8407` to `0.7777`
- the same route improved from `mean_speed_mps = 0.8571` to `1.1614`
- the same route now records `progress_rule_applied_ratio = 0.7458`
- the live route-tracking snapshot now shows `arbitration_strategy = progress_escape_commit`
- the progress-escape winner is still centered on `route-0004 -> route-0005|preview_future_cross:opening_turn:left`

The improvement is real but asymmetric:

- route `0` is now clearly using the synthesized progress escape rule
- route `1` still ends in `blocked` and keeps a shorter residual conflict segment near `route-0004 -> route-0005`
- the recursive loop now has a mixed surface: one route still says `synthesize_progress_escape_rule`, the latest route says `upgrade_progress_assist`

## Latest Cross-Route Coordination Result

The local lane has now gone one level higher again, from standalone progress escape to coordinated same-pair
segment-plus-progress handoff.

- the synthesis report is `artifacts/b2d/local_0916/Town10HD/cross_route_coordination_synthesis-smoother-progress-synth-balanced.json`
- the derived profile is `configs/runtime_profiles/vad-local-0916-smoother-cross-route-coord-v1.json`
- the coordinated pair is `route-0004 -> route-0005`
- the synthesized handoff gate is `coordination_gate_steps = 19`
- the coordinated segment rule now allows progress assist logically, but only releases after that conflict-free dwell is observed

Observed result on `Town10HD`:

- global mean `score_route = 61.655`
- global mean `score_composed = 14.895659`
- route `0` now records `coordination_gate_ratio = 0.0233`, `progress_rule_applied_ratio = 0.1073`, and `segment_rule_applied_ratio = 0.283`
- route `0` no longer centers stagnation on `route-0004 -> route-0005`; the top stagnation pair moved to `route-0008 -> route-0009`
- route `1` became the new dominant blocker with `route_tracking_sign_conflict_ratio = 0.6939`
- the new dominant family is `preview_future_cross:sustained_turn:right`
- the dominant conflict segment is now `route-0000 -> route-0001` for `61.9s` with `severity_score = 3724.0227`

This is still useful recursion:

- the old mixed blocker on `route-0004/0005` is no longer hidden
- the runtime now measures coordinated handoff coverage directly
- the next local loop at this point was clearly `route-0000/0001` segment arbitration, not more generic progress tuning

## Latest Protected-Segment Result

The local lane has now gone one level higher again, from cross-route coordination to blocker-migration-safe
protected segment synthesis.

- the synthesis report is `artifacts/b2d/local_0916/Town10HD/protected_segment_synthesis-smoother-cross-route-coord-balanced.json`
- the derived profile is `configs/runtime_profiles/vad-local-0916-smoother-protected-segment-synth-v1.json`
- the protected pair is still `route-0004 -> route-0005`
- the newly patched blocker pair is `route-0000 -> route-0001`
- the new runtime capability is `base_steer_min_abs_override`, which prevents conflict relief from collapsing blended steer on long sustained-turn conflicts

Observed result on `Town10HD`:

- global mean `score_route = 61.655`
- global mean `score_composed = 22.482084`
- route `1` now records `route_tracking_sign_conflict_ratio = 0.0557`, `stop_ratio = 0.02`, and `mean_speed_mps = 4.5622`
- the old `route-0000 -> route-0001` conflict segment dropped from `61.9s / 1239 steps / severity 3724.0227` to `0.5s / 11 steps / severity 27.8713`
- replay-side failure flags on route `1` are now empty
- route `0` remains the honest dominant blocker, with `high_stop_ratio`, `route_pair_stagnation`, and the top stagnation pair `route-0008 -> route-0009`

This is the right recursion shape:

- keep `route-0004/0005` solved
- keep `route-0000/0001` protected
- move the next loop to `route-0008/0009` progress escape instead of relearning old segment arbitration

## Current Top Local Tasks

1. Preserve the solved `route-0004 -> route-0005` coordination gains and the new protected `route-0000 -> route-0001` fix while attacking `route-0008 -> route-0009` stagnation.
2. Reduce `high_stop_ratio` and low-speed dwell on route `0` without giving back coordination-gate coverage or the new minimum-base-steer commitment on route `1`.
3. Keep the local lane as the fast tuning loop, but do not promote claims beyond local status until a canonical `0.9.15 + AdditionalMaps` run is reproduced.
