# Handoff - Cycle 16 Planner-Only Tightening Failed Promotion, Workspace Reverted

Read [`SUMMARY.md`](SUMMARY.md) first. It contains the full decision record.
Read [`VISION.md`](VISION.md) second for the long-range thesis.

---

## Current Code State

The workspace is back on the Cycle 12 behavioral baseline.

- `src/fsd_interop/driver/frenet_planner.py`
  - restored to envelope-first candidate selection
  - no retained Cycle 15 nudge selection path
- `src/fsd_interop/driver/driver.py`
  - refuses motion commitment on colliding candidates
  - hard-brakes on fallback collisions
  - no retained two-pass nudge replan
- `tests/test_driver.py`
  - now asserts restored blocked-candidate behavior rather than accepting a
    Cycle 15-style colliding nudge

This means the current workspace is a validated revert, not a promoted new
planner.

---

## Baseline References

Historical Cycle 12 promotion reference:

- eval:
  `artifacts/b2d/local_0916/Town10HD/eval-driver-redlatch-20260422.json`
- episodes:
  `artifacts/b2d/local_0916/Town10HD/episodes-driver-redlatch-20260422`
- benchmark:
  - `score_composed_mean=42.473423`
  - `score_route_mean=70.88%`
  - `score_penalty_mean=0.628574`
- FSD:
  - `67.420927 / 100`

Fresh validation artifact for the reverted workspace:

- eval:
  `artifacts/b2d/local_0916/Town10HD/eval-driver-cycle12-revert-20260423.json`
- episodes:
  `artifacts/b2d/local_0916/Town10HD/episodes-driver-cycle12-revert-20260423`
- reconstructed benchmark means:
  - `score_composed_mean=42.473423`
  - `score_route_mean=70.88%`
  - `score_penalty_mean=0.628574`
- recomputed FSD:
  - `68.136492 / 100`

Use the 2026-04-23 revert artifacts to validate the current code state, but
keep the 2026-04-22 red-latch artifacts as the historical promotion baseline.

---

## What Was Tried This Cycle

Cycle 16 first implemented a planner-only safety tightening against the Cycle
15 failure anatomy:

1. tighter envelope-violation allowance
2. larger body safety buffer
3. blocked commitment to colliding candidates except for a measurable-gain
   creep fallback

That tightened branch was unit-tested successfully, but the closed-loop rerun
under `rss-nudge-tightened-20260423` did not clear the promotion gate:

- Route 0 reached `41.76%` with no layout collisions
- the evaluator later died with `SensorReceivedNoData`
- the run therefore did not produce a clean better-than-baseline result

Per the user directive, the correct action was to revert the Cycle 15 planner
policy in the same cycle rather than continue tuning on top of a failed
promotion attempt.

---

## Commands Used

```powershell
cd E:\shinhyeong
tools/envs/b2d_zoo/python.exe -m pytest -q -p no:cacheprovider
```

```powershell
powershell -ExecutionPolicy Bypass -File scripts/bench2drive/run-interop-local-0916.ps1 `
    -PythonExe E:\shinhyeong\tools\envs\b2d_0916_py312\Scripts\python.exe `
    -CheckpointEndpoint E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\eval-driver-rss-nudge-tightened-20260423.json `
    -SavePath E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\episodes-driver-rss-nudge-tightened-20260423 `
    -LogPath E:\shinhyeong\artifacts\logs\interop-rss-nudge-tightened-20260423.log `
    -PreflightOutput E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\preflight-driver-rss-nudge-tightened-20260423.json `
    -ReportOutput E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\route_replay_report-driver-rss-nudge-tightened-20260423.json
```

```powershell
Get-Process | Where-Object { $_.ProcessName -match 'Carla|Unreal' } | Stop-Process -Force
powershell -ExecutionPolicy Bypass -File E:\shinhyeong\scripts\carla\launch-local.ps1 -CarlaRoot 'C:\CARLA_0.9.16' -Port 30000
```

```powershell
powershell -ExecutionPolicy Bypass -File scripts/bench2drive/run-interop-local-0916.ps1 `
    -PythonExe E:\shinhyeong\tools\envs\b2d_0916_py312\Scripts\python.exe `
    -CheckpointEndpoint E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\eval-driver-cycle12-revert-20260423.json `
    -SavePath E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\episodes-driver-cycle12-revert-20260423 `
    -LogPath E:\shinhyeong\artifacts\logs\interop-cycle12-revert-20260423.log `
    -PreflightOutput E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\preflight-driver-cycle12-revert-20260423.json `
    -ReportOutput E:\shinhyeong\artifacts\b2d\local_0916\Town10HD\route_replay_report-driver-cycle12-revert-20260423.json
```

```powershell
tools/envs/b2d_zoo/python.exe scripts/loops/compute_fsd_score.py `
    artifacts/b2d/local_0916/Town10HD/eval-driver-cycle12-revert-20260423.json `
    artifacts/b2d/local_0916/Town10HD/episodes-driver-cycle12-revert-20260423
```

---

## Do Not Do Next

- Do not reintroduce the Cycle 15 two-pass nudge commit path without a fresh
  safety argument and a clean closed-loop win.
- Do not widen perception scope with broad traffic-light pole inclusion in the
  next cycle. This cycle already showed the gating issue is planner-policy-side.
- Do not promote `rss-nudge-tightened-20260423`; it is only a failed
  experiment artifact.

---

## Best Next Cycle

Stay on the restored Cycle 12 behavior and attack the old Route 0 blockage
without accepting any colliding candidate:

1. analyze the old `(82, 25)` blockage replay window in finer detail
2. increase envelope-safe lateral commitment earlier in the corridor
3. preserve zero-collision behavior as the hard constraint
4. rerun under a fresh tag and compare against the same Cycle 12 reference
