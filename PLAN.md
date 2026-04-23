# Plan - 2026-04-23 Cycle 16 Planner-Only Safety Tightening

## Survey

- Cycle 15 failed because the planner selected a `nudge_active` candidate with
  `planner_selected_candidate_collides` and a severe static-envelope breach
  (`min_envelope_clearance_m=-1.3141`) near `(86.002, 22.983)`.
- The relevant policy surface lives in:
  - `src/fsd_interop/driver/frenet_planner.py`
  - `src/fsd_interop/driver/driver.py`
  - `tests/test_driver.py`
- The user-specified decision gate for this cycle is:
  - keep only if the tightened planner beats the Cycle 12 baseline without
    catastrophic layout collisions
  - otherwise revert all Cycle 15 behavior and validate the revert

## Execution Summary

1. Implemented a planner-only tightening attempt:
   - increased `body_safety_buffer_m`
   - tightened the allowed envelope-violation band
   - blocked normal commitment to colliding candidates
   - allowed only a measurable-gain creep fallback
2. Updated the driver tests to cover:
   - severe envelope violations staying blocked
   - colliding candidates forcing hard brake unless a safer fallback exists
   - planner/driver notes for blocked commitments
3. Verified the tightening patch:
   - `tools/envs/b2d_zoo/python.exe -m pytest -q -p no:cacheprovider`
   - result: `76 passed`
4. Ran closed loop under `rss-nudge-tightened-20260423`.
   - outcome: the run did not clear the promotion gate
   - Route 0 reached `41.76%` with `0` collisions, but the evaluator later
     failed with `SensorReceivedNoData` before a clean two-route completion
5. Applied the decision gate:
   - reverted the Cycle 15 planner/driver behavior to the Cycle 12
     envelope-first baseline
   - removed the dead Cycle 15 driver speed clamp and stale nudge comments
   - kept hard brake on colliding fallback candidates
6. Revalidated the revert under `cycle12-revert-20260423`.
   - Route 0: `41.76%`, `0` collisions, `1` red light
   - Route 1: `100%`, `0` collisions, `1` red light
   - reconstructed Bench2Drive means:
     - `score_composed_mean=42.473423`
     - `score_route_mean=70.88%`
     - `score_penalty_mean=0.628574`
   - recomputed FSD composite: `68.136492`

## Files Touched

- Modified `src/fsd_interop/driver/frenet_planner.py`
- Modified `src/fsd_interop/driver/driver.py`
- Modified `tests/test_driver.py`
- Modified `PLAN.md`
- Modified `ASSUMPTIONS.md`
- Modified `SUMMARY.md`
- Modified `HANDOFF.md`

## Acceptance Checks

- Tightened planner attempt was implemented and unit-tested.
- Closed-loop validation was run under a fresh tightened tag.
- The tightened branch did not beat the Cycle 12 promotion gate.
- The workspace was returned to the Cycle 12 behavioral baseline.
- The reverted workspace was revalidated with fresh local closed-loop
  artifacts before handoff.
