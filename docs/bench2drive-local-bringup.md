# Bench2Drive Local Bring-Up

This document captures the recommended path for the current machine.

## Recommended Choices

- Baseline: `VAD`
- Benchmark repo: `Thinklab-SJTU/Bench2Drive`
- Baseline repo branch: `Thinklab-SJTU/Bench2DriveZoo@uniad/vad`
- Fast debug routes: `drivetransformer_bench2drive_dev10.xml`
- Canonical closed-loop target: `CARLA 0.9.15 + AdditionalMaps`

## What Exists On This Machine

- Local CARLA root detected at `C:\CARLA_0.9.16`
- Local CARLA wheel detected at `PythonAPI/carla/dist/carla-0.9.16-cp312-cp312-win_amd64.whl`
- Bench2Drive cloned into `third_party/Bench2Drive`
- Bench2DriveZoo cloned into `third_party/Bench2DriveZoo`

## Important Compatibility Note

The local CARLA install is useful for simulator bring-up, but it is not the canonical Bench2Drive target:

- Bench2Drive README still targets `CARLA 0.9.15 + AdditionalMaps`
- Bench2DriveZoo installation guide says `python 3.8` should be followed strictly
- The local CARLA wheel is `cp312`, so it cannot be imported inside a `python 3.8` environment

Because of that, the safest short-term split is:

1. Use local `CARLA 0.9.16` to validate Windows launch and route bring-up
2. Keep the benchmark client environment isolated for `Bench2DriveZoo`
3. Treat `0.9.15 + AdditionalMaps` as the canonical evaluation target until we intentionally validate a `0.9.16` deviation

## Current Gate Status

- `T101` partially advanced:
  - local CARLA runtime detected
  - Windows launch script prepared
  - AdditionalMaps still needs canonical verification
- `T102` advanced:
  - official repos cloned
  - VAD agent path fixed
  - Windows-friendly evaluation wrapper prepared
- `T103` advanced:
  - baseline choice locked to `VAD`
  - config path fixed
  - debug route defaults fixed

## Next Execution Steps

1. Install Python for the target envs
2. Run `scripts/carla/check-install.ps1`
3. Run `scripts/carla/launch-local.ps1`
4. Prepare a dedicated `b2d_zoo` environment
5. Run `scripts/bench2drive/run-vad-dev10.ps1`

