# Bench2Drive Artifact Recorder

The thin shell now records episode artifacts for the owned closed-loop path.

Current recording flow:

- thin agent shell executes a tick
- normalized observation and planner output are assembled
- a lightweight recorder writes run metadata and per-step artifacts

## What Gets Saved

Current files per run:

- `manifest.json`
- `summary.json`
- `latest_tick.json`
- `steps.jsonl`

## Why This Matters

Without episode artifacts, every improvement loop depends on rerunning the whole benchmark just to inspect behavior.

With the recorder:

- shell behavior becomes inspectable
- failure mining has a starting point
- route replay and regression loops have stable artifacts to read

## Current Scope

This is intentionally lightweight.

It records:

- observation summary
- `sensor_packet_v1`
- planner shim output
- control output
- hero state snapshot

It does not yet record:

- raw images
- clip videos
- occupancy or world-model tensors

## Next Upgrade

Use this recorder as the base for:

- failure clip extraction
- route replay bundles
- reward and cost debugging traces
- planner regression comparisons
