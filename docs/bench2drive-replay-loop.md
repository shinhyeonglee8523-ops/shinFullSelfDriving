# Bench2Drive Replay Loop

The owned shell path now has a basic replay and inspection layer.

Current flow:

- shell run creates per-step artifacts
- replay utilities load the saved run
- summary utilities compute lightweight planner and control statistics

## What This Enables

The loop is no longer only:

- run
- fail
- rerun blindly

It becomes:

- run
- inspect last episode
- identify planner/control trend
- choose the next patch or experiment

## Current Summary Signals

The replay summary currently extracts:

- steps recorded
- mean throttle
- mean brake
- mean absolute steer
- mean target speed
- planner modes
- selected plan ids
- latest runtime metadata

## Why This Matters

This is the minimum useful base for:

- failure mining
- route replay selection
- reward debugging
- planner regression comparisons

## Next Upgrade

Use the replay layer to add:

- safety-event extraction
- deadlock and slow-progress detection
- route-level HTML or markdown reports
- comparison between two runs
