# Summary - 2026-04-23 Cycle 16 Planner-Only Safety Tightening and Revert

## Goal

- Implement a planner-only safety tightening against the Cycle 15 failure
  anatomy, validate it closed-loop, and revert the Cycle 15 planner policy
  entirely if it still failed to beat the Cycle 12 baseline.

## Code Changes Attempted

### Tightened branch (not retained)

- Tightened the nudge envelope-violation tolerance so the observed
  `-1.3141 m` breach could not be selected.
- Raised `body_safety_buffer_m` to widen the physical keepout margin.
- Blocked normal commitment to `planner_selected_candidate_collides`
  candidates and allowed only a measurable-gain creep fallback.
- Updated tests to cover severe envelope breaches, blocked commitments, and
  creep-fallback admission rules.

### Final retained code state

- Restored `src/fsd_interop/driver/frenet_planner.py` to the Cycle 12
  envelope-first hierarchy:
  1. narrow envelope-safe
  2. wide envelope-safe
  3. least-bad colliding fallback for downstream braking only
- Restored `src/fsd_interop/driver/driver.py` to refuse motion commitment on
  colliding candidates and hard-brake instead of attempting the Cycle 15
  two-pass nudge replan.
- Removed the dead Cycle 15 driver speed-clamp knob and stale comments so the
  retained code now matches the restored baseline behavior.
- Kept passive diagnostic fields such as `body_collides`,
  `min_body_clearance_m`, `nudgeable`, and `nudge_active` available in
  artifacts without letting them affect planner commitment.

## Commands Run

- `tools/envs/b2d_zoo/python.exe -m pytest -q -p no:cacheprovider`
- `powershell -ExecutionPolicy Bypass -File scripts/bench2drive/run-interop-local-0916.ps1 -PythonExe E:\shinhyeong\tools\envs\b2d_0916_py312\Scripts\python.exe -CheckpointEndpoint E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\eval-driver-rss-nudge-tightened-20260423.json -SavePath E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\episodes-driver-rss-nudge-tightened-20260423 -LogPath E:\shinhyeong\artifacts\logs\interop-rss-nudge-tightened-20260423.log -PreflightOutput E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\preflight-driver-rss-nudge-tightened-20260423.json -ReportOutput E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\route_replay_report-driver-rss-nudge-tightened-20260423.json`
- `Get-Process | Where-Object { $_.ProcessName -match 'Carla|Unreal' } | Stop-Process -Force`
- `powershell -ExecutionPolicy Bypass -File E:\shinhyeong\scripts\carla\launch-local.ps1 -CarlaRoot 'C:\CARLA_0.9.16' -Port 30000`
- `powershell -ExecutionPolicy Bypass -File scripts/bench2drive/run-interop-local-0916.ps1 -PythonExe E:\shinhyeong\tools\envs\b2d_0916_py312\Scripts\python.exe -CheckpointEndpoint E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\eval-driver-cycle12-revert-20260423.json -SavePath E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\episodes-driver-cycle12-revert-20260423 -LogPath E:\shinhyeong\artifacts\logs\interop-cycle12-revert-20260423.log -PreflightOutput E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\preflight-driver-cycle12-revert-20260423.json -ReportOutput E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\route_replay_report-driver-cycle12-revert-20260423.json`
- `tools/envs/b2d_zoo/python.exe scripts/loops/compute_fsd_score.py artifacts/b2d/local_0916/Town10HD/eval-driver-cycle12-revert-20260423.json artifacts/b2d/local_0916/Town10HD/episodes-driver-cycle12-revert-20260423`

## Verification

- Pytest: `76 passed`
- `py_compile` on the touched Python files: clean
- Tightened run:
  - produced fresh artifacts under `rss-nudge-tightened-20260423`
  - Route 0 reached `41.76%` with `0` layout collisions
  - evaluator later failed with `SensorReceivedNoData`
  - did not satisfy the promotion gate
- Revert run:
  - Route 0: `score_route=41.76`, `score_penalty=0.700000`,
    `score_composed=29.232000`, `CollisionTest=0`
  - Route 1: `score_route=100.0`, `score_penalty=0.557148`,
    `score_composed=55.714846`, `CollisionTest=0`
  - reconstructed means:
    - `score_composed_mean=42.473423`
    - `score_route_mean=70.88%`
    - `score_penalty_mean=0.628574`
  - recomputed FSD composite: `68.136492 / 100`
    - Perception `73.321392`
    - Prediction `33.623666`
    - Planning `70.88`
    - Control `62.857400`
    - Observability `100.0`

## Decision

- The Cycle 16 tightened planner attempt was **not** promoted.
- The workspace was returned to the Cycle 12 behavioral baseline because the
  tightened branch failed to produce a clean, better-than-baseline closed-loop
  result.
- The current codebase should be treated as a validated revert, not as a new
  improved driving baseline.

## Current Reference Artifacts

- Historical promotion baseline:
  - `artifacts/b2d/local_0916/Town10HD/eval-driver-redlatch-20260422.json`
  - `artifacts/b2d/local_0916/Town10HD/episodes-driver-redlatch-20260422`
- Fresh validation of the reverted workspace:
  - `artifacts/b2d/local_0916/Town10HD/eval-driver-cycle12-revert-20260423.json`
  - `artifacts/b2d/local_0916/Town10HD/episodes-driver-cycle12-revert-20260423`

## Recommended Next Step

- Keep perception surface unchanged.
- Start the next cycle from the restored Cycle 12 behavior and focus on
  Route 0 deadlock escape using only envelope-safe authority:
  - earlier lateral commitment while still envelope-safe
  - better low-speed progress without accepting colliding candidates
  - targeted replay analysis around the old `(82, 25)` blockage region
