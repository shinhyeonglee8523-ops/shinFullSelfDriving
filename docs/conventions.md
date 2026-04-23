# Coordinate, Time, and Unit Conventions

This draft is the seed for `T005`.

## Frames

- `world`: canonical global frame, right-handed, `x=east`, `y=north`, `z=up`
- `ego`: vehicle frame, right-handed, `x=forward`, `y=left`, `z=up`
- `camera`: OpenCV camera frame, `x=right`, `y=down`, `z=forward`
- `carla_native`: Unreal / CARLA native frame is adapter-only and must not cross the interop boundary directly

## Time

- `timestamp_ns`: required on every packet, monotonic integer nanoseconds
- `sim_time_s`: optional simulator-relative timestamp in seconds
- `wall_time_utc`: optional ISO-8601 metadata for audit trails only

## Units

- distance: meters
- speed: meters per second
- acceleration: meters per second squared
- angle: radians
- angular velocity: radians per second

## Adapter Rules

- Every adapter must explicitly state whether it converts from `carla_native` into canonical frames.
- Mixed units are not allowed inside versioned packets.
- Raw source units may be preserved only in `metadata.raw_*` fields.
