# Occupancy Runtime Boundary

The shell no longer has to assume that occupancy always comes from the in-process shadow builder.

## Runtimes

- `shadow`
  - current deterministic fallback
  - produces schema-valid `occupancy_packet_v1` from the sensor packet alone
- `imported`
  - loads a profile JSON and maps `{sequence_id}` into learned or precomputed artifact references
  - keeps the rest of the world pipeline unchanged

## Why This Matters

- We can preserve the current `sensor_packet_v1 -> world_state_v1` ownership path.
- We can swap the occupancy backend without rewriting the shell, route replay, or planning overlay code.
- Learned occupancy can now enter through a narrow contract instead of leaking repo-native tensors into the runtime path.

## Environment Knobs

- `FSD_OCCUPANCY_RUNTIME`
  - `shadow` or `imported`
- `FSD_OCCUPANCY_PROFILE`
  - required when `FSD_OCCUPANCY_RUNTIME=imported`
- `FSD_OCCUPANCY_ARTIFACT_NAMESPACE`
  - optional override for the shadow runtime

## Next Upgrade

1. Replace the sample imported profile with a real producer export.
2. Attach the same profile metadata to route replay reports.
3. Promote imported occupancy to the default once the first closed-loop artifact is stable.
