# Plan - 2026-04-23 Autoresearch Planner-Only Loop

## Run Setup

- `RUN_TAG=20260423-planner-route0-clearance`
- `RUN_SCOPE=planner_only`
- branch: `autoresearch/20260423-planner-route0-clearance`
- starting commit: `66b8583`
- promotion baseline:
  - `score_composed_mean=42.473423`
  - `score_route_mean=70.88`
  - Cycle 12 revert behavior validated on `2026-04-23`

## In-Scope Files

- `src/fsd_interop/driver/frenet_planner.py`
- `src/fsd_interop/driver/driver.py`
- `tests/test_driver.py`

## Read-Only / Out of Scope

- perception complexity
- obstacle-surface expansion
- traffic-light pole inclusion
- benchmark harness edits
- scoring script edits
- dependency changes

## Baseline Step

1. Run unchanged unit tests.
2. Run unchanged closed-loop evaluation under the fresh run tag.
3. Compute FSD composite.
4. Record the unchanged baseline in `results.tsv`.

## Current Experiment Hypothesis

- Experiment 1 (`discard`): low-speed earlier lateral commitment for close
  static chains improved `score_route_mean` slightly but introduced a new
  layout collision.
- Experiment 2 hypothesis: Route 0 can regain progress beyond the old
  `(82, 25)` blockage without new collisions if the planner adds a
  side-biased ultra-wide safe tier only for close static chains, while keeping
  the default transition shape and never allowing
  `planner_selected_candidate_collides` to become a moving policy.

## Acceptance Rule

Keep only if all are true:

- tests pass
- closed-loop artifacts are valid
- `score_composed_mean` improves beyond `42.473423`
- catastrophic collisions do not increase
- no obvious new safety regression appears
- the change remains within `planner_only`

Discard if any are true:

- tests fail
- run crashes or times out
- `SensorReceivedNoData` or invalid closed-loop artifacts
- new layout or vehicle collisions appear
- route completion improves while safety quality regresses
