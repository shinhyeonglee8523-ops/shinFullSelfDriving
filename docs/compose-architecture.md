# T002 Compose Architecture

## Fixed Service Names

- `carla`
- `perception`
- `worldmodel`
- `planner`
- `ops`

These names are the stable DNS targets inside the compose network and should not change across repos.

## Shared Volumes

- `/artifacts`: run outputs, reports, summaries, manifests
- `/datasets`: canonical datasets and simulator exports
- `/logs`: service logs, replay traces, route failures
- `/checkpoints`: model checkpoints and exported weights

## GPU Allocation Rules

- `carla` always reserves a GPU when available.
- `perception` and `worldmodel` get dedicated GPU visibility via `NVIDIA_VISIBLE_DEVICES`.
- `planner` defaults to CPU and can opt into a GPU later if the motion policy becomes neural at runtime.
- `ops` stays CPU-first.

## Healthcheck Rules

- `carla`: TCP probe on the RPC port
- Python services: lightweight Python command until repo-specific HTTP or gRPC probes exist

## Upgrade Path

1. Replace `sleep infinity` with module entrypoints for each repo adapter.
2. Add repo-specific Dockerfiles under `docker/<service>`.
3. Promote healthchecks from process liveness to endpoint readiness.
4. Attach route replay and artifact publication commands to `ops`.
