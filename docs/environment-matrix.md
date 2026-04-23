# T001 Environment Matrix

This document locks the eight target environments as separate compatibility domains.

## Decisions

- Each repo line gets its own training environment if it depends on an incompatible Torch or MMCV stack.
- Runtime environments stay thinner than training environments and only keep inference, adapters, and schema IO.
- `carla-b2d`, `bev-legacy`, `occ-selfocc`, `occ-sparseocc`, `wm-driveocc`, `wm-occworld`, `rl-safe`, `ops-ml` remain isolated until all smoke gates pass.
- Cells marked `TBD` must be confirmed against the actual upstream repo or lockfile before they are promoted to a frozen image tag.

## Matrix

| Environment | Primary Role | Status | Training Environment | Runtime Environment | Python | Torch | CUDA | MMCV | MMDet3D | Smoke Gate |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `carla-b2d` | CARLA + Bench2Drive orchestration | In progress | Windows local CARLA server + isolated benchmark client env | Evaluation-only + adapters | `3.8` client, `3.12` local CARLA wheel | latest cu118 for Zoo client | `11.8` client | vendored in Zoo repo | vendored in Zoo repo | `Dev10` debug route dry-run |
| `bev-legacy` | BEVFormer baseline | Confirmed from backlog | Full training stack | Feature dump / inference stack | `3.8` | `1.9.1` | `11.1` | `1.4.0` | `0.17.1` | camera input to BEV feature dump |
| `occ-selfocc` | SelfOcc pretrain line | Confirmed from backlog | Self-supervised training stack | Occupancy inference stack | `3.8.16` | `1.12.1` | `11.6` | `2.0.1` | `1.1.1` | checkpoint creation dry-run |
| `occ-sparseocc` | SparseOcc / GaussianFormer candidate line | Confirmed from backlog | Candidate training stack | Comparative evaluation stack | `3.8` | `2.0.0` | `11.7` | `1.6.0` | `1.0.0rc6` | same validation batch output dump |
| `wm-driveocc` | Drive-OccWorld experiments | Confirmed from backlog | Train / eval stack | Online rollout inference stack | `3.8` | `1.10.1` | `11.3` | `1.4.0` | `0.17.1` | demo or eval dry-run |
| `wm-occworld` | OccWorld comparison line | Seeded | Latent world training stack | Latent rollout inference stack | `TBD` | `TBD` | `TBD` | `TBD` | `TBD` | import smoke + one config load |
| `rl-safe` | Safe RL and CARLA wrapper work | Seeded | OmniSafe + RL experimentation | Planner runtime / safety wrapper | `TBD` | `TBD` | `TBD` | `n/a` | `n/a` | env reset / one step API |
| `ops-ml` | MLOps, reporting, reward loop tooling | Seeded | Config, reporting, promotion utilities | Same as training | `3.10+` | optional | optional | `n/a` | `n/a` | report generation dry-run |

## Freeze Checklist

- Confirm upstream repo commit or release tag for every environment.
- Capture both `training` and `runtime` image names.
- Record install order for CUDA-dependent wheels.
- Add one smoke command per environment:
  - `pytest -m smoke`
  - `python -m <repo>.demo`
  - `make smoke-<env>`
