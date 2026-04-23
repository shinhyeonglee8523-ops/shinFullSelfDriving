# Dev10 Preflight

The first real Dev10 artifact is currently blocked by environment compatibility rather than planner code.

## What The Preflight Checks

- route towns required by the selected Dev10 XML
- maps present under the local CARLA install
- local simulator version hint inferred from the CARLA root path
- active Python client's installed `carla` package version

## Current Blockers On This Machine

- route file `drivetransformer_bench2drive_dev10.xml` requires `Town11`, `Town12`, `Town13`, and `Town15`
- local `C:\CARLA_0.9.16` install currently exposes `Town01` to `Town05` and `Town10HD`, but not those Dev10 towns
- benchmark env uses `carla==0.9.15`, which mismatches the running `0.9.16` simulator

## Why This Matters

Without this check, the evaluator appears to "start" but never produces a valid route artifact.
The loop loses time in bootstrap instead of feeding the replay and blocker-ranking path.

## Intended Use

Run the Python module from the benchmark env before any Dev10 attempt:

```powershell
E:\shinhyeong\tools\envs\b2d_zoo\python.exe E:\shinhyeong\scripts\bench2drive\dev10-preflight.py `
  --routes E:\shinhyeong\third_party\Bench2Drive\leaderboard\data\drivetransformer_bench2drive_dev10.xml `
  --carla-root C:\CARLA_0.9.16
```
