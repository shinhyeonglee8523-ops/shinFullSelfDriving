"""Unit tests for the driver module (reference path, Frenet planner,
controllers, and the top-level `Driver` that wires them together)."""

import math
from typing import List, Tuple

import pytest

from fsd_interop.driver import (
    Driver,
    DriverConfig,
    FrenetCandidate,
    FrenetPlanner,
    FrenetPlannerConfig,
    LongitudinalPID,
    Obstacle,
    PurePursuitController,
    ReferencePath,
)
from fsd_interop.schemas import (
    CANBusSample,
    EgoState,
    IMUSample,
    Pose3D,
    RouteWaypoint,
    Rotation3,
    SensorPacketV1,
    Vector3,
)


# ---------------------------------------------------------------- helpers


def _straight_xy(length_m: float = 50.0, step: float = 1.0) -> List[Tuple[float, float]]:
    n = max(2, int(length_m / step) + 1)
    return [(i * step, 0.0) for i in range(n)]


def _arc_xy(radius_m: float = 30.0, sweep_rad: float = math.pi / 3, steps: int = 60):
    return [
        (radius_m * math.sin(sweep_rad * k / steps),
         radius_m * (1.0 - math.cos(sweep_rad * k / steps)))
        for k in range(steps + 1)
    ]


def _route_from_xy(xy) -> List[RouteWaypoint]:
    out: List[RouteWaypoint] = []
    for i, (x, y) in enumerate(xy):
        out.append(
            RouteWaypoint(
                waypoint_id=f"wp-{i:04d}",
                pose=Pose3D(
                    position_m=Vector3(x=float(x), y=float(y), z=0.0),
                    rotation=Rotation3(roll_rad=0.0, pitch_rad=0.0, yaw_rad=0.0),
                ),
                lane_id="lane-0",
                speed_limit_mps=None,
            )
        )
    return out


def _sensor_packet(
    route_xy,
    *,
    ego_x: float = 0.0,
    ego_y: float = 0.0,
    ego_yaw: float = 0.0,
    ego_speed: float = 5.0,
    timestamp_ns: int = 1_000_000_000,
    sequence_id: str = "frame-0001",
    metadata=None,
) -> SensorPacketV1:
    return SensorPacketV1(
        timestamp_ns=timestamp_ns,
        sequence_id=sequence_id,
        frame="ego",
        ego_state=EgoState(
            pose=Pose3D(
                position_m=Vector3(x=ego_x, y=ego_y, z=0.0),
                rotation=Rotation3(roll_rad=0.0, pitch_rad=0.0, yaw_rad=ego_yaw),
            ),
            speed_mps=ego_speed,
            linear_velocity_mps=Vector3(x=ego_speed, y=0.0, z=0.0),
            linear_acceleration_mps2=Vector3(x=0.0, y=0.0, z=0.0),
            angular_velocity_radps=Vector3(x=0.0, y=0.0, z=0.0),
        ),
        imu=IMUSample(
            linear_acceleration_mps2=Vector3(x=0.0, y=0.0, z=9.81),
            angular_velocity_radps=Vector3(x=0.0, y=0.0, z=0.0),
        ),
        can_bus=CANBusSample(
            steering_angle_rad=0.0,
            throttle_pct=0.0,
            brake_pct=0.0,
            gear="D",
            wheel_speed_mps=[ego_speed] * 4,
        ),
        image_refs=[],
        route=_route_from_xy(route_xy),
        metadata=metadata or {},
    )


# ---------------------------------------------------------- ReferencePath


def test_reference_path_straight_projection_is_zero_lateral():
    path = ReferencePath.from_xy_points(_straight_xy(20.0, 1.0), resolution_m=1.0)
    s, lat, _ = path.project(5.0, 0.0)
    assert s == pytest.approx(5.0, abs=0.1)
    assert lat == pytest.approx(0.0, abs=1e-6)


def test_reference_path_lateral_sign_is_left_positive():
    path = ReferencePath.from_xy_points(_straight_xy(20.0, 1.0), resolution_m=1.0)
    _, lat_left, _ = path.project(5.0, 2.0)
    _, lat_right, _ = path.project(5.0, -2.0)
    assert lat_left > 0.0
    assert lat_right < 0.0


def test_reference_path_curvature_nonzero_on_arc():
    path = ReferencePath.from_xy_points(_arc_xy(radius_m=30.0), resolution_m=1.0)
    mid = path.points[len(path.points) // 2]
    # 1/R ≈ 0.033 for R = 30 m
    assert abs(mid.kappa_1pm) > 0.01


def test_reference_path_slice_ahead_respects_horizon():
    path = ReferencePath.from_xy_points(_straight_xy(40.0, 1.0), resolution_m=1.0)
    pts = path.slice_ahead(start_s=0.0, horizon_m=10.0, step_m=1.0)
    assert len(pts) >= 2
    assert pts[-1].s_m <= 10.0 + 1e-6


# ---------------------------------------------------------- PurePursuit


def test_pure_pursuit_straight_trajectory_yields_near_zero_steer():
    ctl = PurePursuitController()
    traj = _straight_xy(20.0, 1.0)
    steer, _ = ctl.steer(
        ego_x_m=0.0,
        ego_y_m=0.0,
        ego_heading_rad=0.0,
        ego_speed_mps=5.0,
        trajectory_xy=traj,
    )
    assert abs(steer) < 1e-3


def test_pure_pursuit_left_target_gives_positive_steer():
    ctl = PurePursuitController()
    # trajectory bends to the left (positive y)
    traj = [(i, 0.3 * i) for i in range(20)]
    steer, _ = ctl.steer(
        ego_x_m=0.0,
        ego_y_m=0.0,
        ego_heading_rad=0.0,
        ego_speed_mps=5.0,
        trajectory_xy=traj,
    )
    assert steer > 0.05


def test_pure_pursuit_right_target_gives_negative_steer():
    ctl = PurePursuitController()
    traj = [(i, -0.3 * i) for i in range(20)]
    steer, _ = ctl.steer(
        ego_x_m=0.0,
        ego_y_m=0.0,
        ego_heading_rad=0.0,
        ego_speed_mps=5.0,
        trajectory_xy=traj,
    )
    assert steer < -0.05


def test_pure_pursuit_empty_trajectory_is_zero_steer():
    ctl = PurePursuitController()
    steer, diag = ctl.steer(
        ego_x_m=0.0,
        ego_y_m=0.0,
        ego_heading_rad=0.0,
        ego_speed_mps=5.0,
        trajectory_xy=[],
    )
    assert steer == 0.0
    assert diag.get("reason") == "empty_trajectory"


def test_pure_pursuit_lookahead_scales_with_speed():
    ctl = PurePursuitController(min_lookahead_m=3.0, lookahead_gain=0.8)
    traj = _straight_xy(40.0, 1.0)
    _, low = ctl.steer(
        ego_x_m=0.0, ego_y_m=0.0, ego_heading_rad=0.0, ego_speed_mps=0.0,
        trajectory_xy=traj,
    )
    _, high = ctl.steer(
        ego_x_m=0.0, ego_y_m=0.0, ego_heading_rad=0.0, ego_speed_mps=20.0,
        trajectory_xy=traj,
    )
    assert high["lookahead_m"] > low["lookahead_m"]


# ---------------------------------------------------------- LongitudinalPID


def test_pid_below_target_produces_throttle_only():
    pid = LongitudinalPID()
    throttle, brake, _ = pid.step(current_speed_mps=0.0, target_speed_mps=8.0, dt_s=0.05)
    assert throttle > 0.0
    assert brake == 0.0


def test_pid_above_target_produces_brake_only():
    pid = LongitudinalPID()
    throttle, brake, _ = pid.step(current_speed_mps=12.0, target_speed_mps=5.0, dt_s=0.05)
    assert throttle == 0.0
    assert brake > 0.0


def test_pid_converges_toward_target_over_many_steps():
    pid = LongitudinalPID(kp=0.5, ki=0.1, kd=0.0)
    v = 0.0
    target = 6.0
    dt = 0.05
    for _ in range(400):
        throttle, brake, _ = pid.step(current_speed_mps=v, target_speed_mps=target, dt_s=dt)
        # crude plant: accel ~ 3 m/s^2 full throttle, decel ~ 5 m/s^2 full brake
        a = 3.0 * throttle - 5.0 * brake
        v = max(0.0, v + a * dt)
    assert abs(v - target) < 0.5


# ---------------------------------------------------------- FrenetPlanner


def test_frenet_planner_straight_no_obstacles_prefers_center():
    path = ReferencePath.from_xy_points(_straight_xy(40.0, 1.0), resolution_m=1.0)
    planner = FrenetPlanner(FrenetPlannerConfig())
    cand = planner.plan(
        reference=path,
        ego_x_m=0.0,
        ego_y_m=0.0,
        ego_speed_mps=5.0,
        target_speed_mps=8.0,
        obstacles=(),
    )
    assert abs(cand.lateral_offset_m) < 1e-6
    assert cand.collides is False
    assert cand.trajectory_xy  # non-empty
    assert cand.target_speed_mps > 0.0


def test_frenet_planner_obstacle_on_center_line_picks_lateral_detour():
    path = ReferencePath.from_xy_points(_straight_xy(40.0, 1.0), resolution_m=1.0)
    # Small obstacle at the path mid-point. The smoothstep lateral transition
    # only reaches y ≈ 1.03 m at the obstacle x, so the radius must be tight
    # enough that a ±1.5 m candidate clears (r=0.1 + inflation 0.8 = 0.9 m).
    obstacles = (Obstacle(x_m=15.0, y_m=0.0, radius_m=0.1),)
    planner = FrenetPlanner(FrenetPlannerConfig())
    cand = planner.plan(
        reference=path,
        ego_x_m=0.0,
        ego_y_m=0.0,
        ego_speed_mps=5.0,
        target_speed_mps=8.0,
        obstacles=obstacles,
    )
    assert cand.collides is False
    assert abs(cand.lateral_offset_m) >= 1.5 - 1e-6


def test_frenet_planner_flags_collision_with_moving_obstacle_on_future_path():
    # Obstacle starts well off the centerline (y=-3 m) where no frozen-position
    # check could ever flag it. It drifts toward +y at 1.5 m/s, so by the time
    # the ego reaches x=10 m (about 1.5 s at 5 → 8 m/s) the obstacle is near
    # y=-0.75 m, inside the centerline + ego-inflation footprint. The planner
    # must propagate obstacle velocity across the horizon; a time-invariant
    # check would miss this entirely.
    path = ReferencePath.from_xy_points(_straight_xy(40.0, 1.0), resolution_m=1.0)
    obstacles = (Obstacle(x_m=10.0, y_m=-3.0, radius_m=0.5, vx_mps=0.0, vy_mps=1.5),)
    cfg = FrenetPlannerConfig(lateral_offsets_m=(0.0,), speed_scales=(1.0,))
    planner = FrenetPlanner(cfg)
    cand = planner.plan(
        reference=path,
        ego_x_m=0.0,
        ego_y_m=0.0,
        ego_speed_mps=5.0,
        target_speed_mps=8.0,
        obstacles=obstacles,
    )
    assert cand.collides is True


def test_frenet_planner_avoids_moving_obstacle_crossing_path():
    # Same crossing-actor geometry as the centerline-only test, but now with
    # the default lateral/speed sampling: the planner must either steer to a
    # +y lateral offset (away from where the obstacle will be) or slow enough
    # that the obstacle has moved past before the ego arrives.
    path = ReferencePath.from_xy_points(_straight_xy(40.0, 1.0), resolution_m=1.0)
    obstacles = (Obstacle(x_m=10.0, y_m=-3.0, radius_m=0.5, vx_mps=0.0, vy_mps=1.5),)
    planner = FrenetPlanner(FrenetPlannerConfig())
    cand = planner.plan(
        reference=path,
        ego_x_m=0.0,
        ego_y_m=0.0,
        ego_speed_mps=5.0,
        target_speed_mps=8.0,
        obstacles=obstacles,
    )
    assert cand.collides is False
    # Under the broken (time-invariant) check the centerline was the argmin
    # candidate (lateral_offset_m=0.0). A collision-aware planner must select
    # a non-trivial lateral detour, so the selected offset's magnitude must
    # be clearly positive.
    assert abs(cand.lateral_offset_m) >= 0.75 - 1e-6


def test_frenet_planner_wide_barrier_chain_requires_large_lateral_detour():
    # Route-0-style barrier chain: the old ±1.5 m envelope is fully blocked,
    # so the planner needs genuine lateral authority beyond 2 m to find a
    # non-colliding candidate. All obstacles sit near x=20 m where the
    # smoothstep transition has already expressed most of the sampled offset.
    path = ReferencePath.from_xy_points(_straight_xy(50.0, 1.0), resolution_m=1.0)
    obstacles = tuple(
        Obstacle(x_m=20.0, y_m=y_m, radius_m=0.35)
        for y_m in (-2.5, -1.5, -0.5, 0.5, 1.5)
    )
    planner = FrenetPlanner(FrenetPlannerConfig())
    cand = planner.plan(
        reference=path,
        ego_x_m=0.0,
        ego_y_m=0.0,
        ego_speed_mps=5.0,
        target_speed_mps=8.0,
        obstacles=obstacles,
    )
    assert cand.collides is False
    assert abs(cand.lateral_offset_m) >= 2.0


def test_frenet_planner_prefers_narrow_family_when_it_contains_safe_candidate():
    # A single centerline obstacle blocks the 0-offset candidate, but a
    # narrow-family detour of ±1.0 m is already sufficient. The widened
    # ±2/±3 candidates must stay in reserve for truly blocked situations.
    path = ReferencePath.from_xy_points(_straight_xy(50.0, 1.0), resolution_m=1.0)
    obstacles = (Obstacle(x_m=20.0, y_m=0.0, radius_m=0.1),)
    planner = FrenetPlanner(FrenetPlannerConfig())
    cand = planner.plan(
        reference=path,
        ego_x_m=0.0,
        ego_y_m=0.0,
        ego_speed_mps=5.0,
        target_speed_mps=8.0,
        obstacles=obstacles,
    )
    assert cand.collides is False
    assert abs(cand.lateral_offset_m) <= 1.0 + 1e-6


# ---------------------------------------------------------- Driver


def test_driver_stops_when_route_is_too_short():
    single_wp = _route_from_xy([(0.0, 0.0)])
    packet = SensorPacketV1(
        timestamp_ns=1_000_000_000,
        sequence_id="frame-0001",
        frame="ego",
        ego_state=EgoState(
            pose=Pose3D(
                position_m=Vector3(x=0.0, y=0.0, z=0.0),
                rotation=Rotation3(roll_rad=0.0, pitch_rad=0.0, yaw_rad=0.0),
            ),
            speed_mps=4.0,
            linear_velocity_mps=Vector3(x=4.0, y=0.0, z=0.0),
            linear_acceleration_mps2=Vector3(x=0.0, y=0.0, z=0.0),
            angular_velocity_radps=Vector3(x=0.0, y=0.0, z=0.0),
        ),
        imu=IMUSample(
            linear_acceleration_mps2=Vector3(x=0.0, y=0.0, z=9.81),
            angular_velocity_radps=Vector3(x=0.0, y=0.0, z=0.0),
        ),
        can_bus=CANBusSample(
            steering_angle_rad=0.0, throttle_pct=0.0, brake_pct=0.0,
            gear="D", wheel_speed_mps=[4.0] * 4,
        ),
        image_refs=[],
        route=single_wp,
        metadata={},
    )
    action = Driver().plan(packet)
    assert action.mode == "stop"
    assert action.throttle == 0.0
    assert action.brake == 1.0
    assert action.target_speed_mps == 0.0


def test_driver_lane_follow_on_straight_route_stays_near_zero_steer():
    packet = _sensor_packet(_straight_xy(50.0, 1.0), ego_speed=6.0)
    action = Driver().plan(packet)
    assert action.mode == "lane_follow"
    assert abs(action.steer) < 0.05
    assert 0.0 <= action.throttle <= 1.0
    assert 0.0 <= action.brake <= 1.0
    assert action.target_speed_mps > 0.0


def test_driver_honors_route_speed_limit():
    xy = _straight_xy(50.0, 1.0)
    route = _route_from_xy(xy)
    # clamp the first few waypoints below default target (8.0)
    route = [
        RouteWaypoint(
            waypoint_id=wp.waypoint_id,
            pose=wp.pose,
            lane_id=wp.lane_id,
            speed_limit_mps=3.0 if i < 5 else None,
        )
        for i, wp in enumerate(route)
    ]
    packet = SensorPacketV1(
        timestamp_ns=1_000_000_000,
        sequence_id="frame-0001",
        frame="ego",
        ego_state=EgoState(
            pose=Pose3D(
                position_m=Vector3(x=0.0, y=0.0, z=0.0),
                rotation=Rotation3(roll_rad=0.0, pitch_rad=0.0, yaw_rad=0.0),
            ),
            speed_mps=6.0,
            linear_velocity_mps=Vector3(x=6.0, y=0.0, z=0.0),
            linear_acceleration_mps2=Vector3(x=0.0, y=0.0, z=0.0),
            angular_velocity_radps=Vector3(x=0.0, y=0.0, z=0.0),
        ),
        imu=IMUSample(
            linear_acceleration_mps2=Vector3(x=0.0, y=0.0, z=9.81),
            angular_velocity_radps=Vector3(x=0.0, y=0.0, z=0.0),
        ),
        can_bus=CANBusSample(
            steering_angle_rad=0.0, throttle_pct=0.0, brake_pct=0.0,
            gear="D", wheel_speed_mps=[6.0] * 4,
        ),
        image_refs=[],
        route=route,
        metadata={},
    )
    action = Driver().plan(packet)
    # candidate target = min(route limit 3.0, default 8.0) * speed_scale <= 3.0
    assert action.target_speed_mps <= 3.0 + 1e-6


def test_driver_brakes_when_above_target_speed():
    # Low speed limit but ego is fast -> expect brake
    xy = _straight_xy(50.0, 1.0)
    route = _route_from_xy(xy)
    route = [
        RouteWaypoint(
            waypoint_id=wp.waypoint_id, pose=wp.pose, lane_id=wp.lane_id,
            speed_limit_mps=2.0,
        )
        for wp in route
    ]
    packet = SensorPacketV1(
        timestamp_ns=1_000_000_000,
        sequence_id="frame-0001",
        frame="ego",
        ego_state=EgoState(
            pose=Pose3D(
                position_m=Vector3(x=0.0, y=0.0, z=0.0),
                rotation=Rotation3(roll_rad=0.0, pitch_rad=0.0, yaw_rad=0.0),
            ),
            speed_mps=10.0,
            linear_velocity_mps=Vector3(x=10.0, y=0.0, z=0.0),
            linear_acceleration_mps2=Vector3(x=0.0, y=0.0, z=0.0),
            angular_velocity_radps=Vector3(x=0.0, y=0.0, z=0.0),
        ),
        imu=IMUSample(
            linear_acceleration_mps2=Vector3(x=0.0, y=0.0, z=9.81),
            angular_velocity_radps=Vector3(x=0.0, y=0.0, z=0.0),
        ),
        can_bus=CANBusSample(
            steering_angle_rad=0.0, throttle_pct=0.0, brake_pct=0.0,
            gear="D", wheel_speed_mps=[10.0] * 4,
        ),
        image_refs=[],
        route=route,
        metadata={},
    )
    action = Driver().plan(packet)
    assert action.throttle == 0.0
    assert action.brake > 0.0


def test_driver_enters_red_light_approach_phase_when_line_is_ahead():
    packet = _sensor_packet(
        _straight_xy(60.0, 1.0),
        ego_speed=8.0,
        metadata={
            "traffic_lights": [
                {
                    "actor_id": 31,
                    "state": "Red",
                    "stop_point_world_m": [12.0, 0.0, 0.0],
                }
            ]
        },
    )

    action = Driver().plan(packet)

    assert 0.0 < action.target_speed_mps <= 2.5 + 1e-6
    assert action.throttle == 0.0
    assert action.brake > 0.0
    driver_meta = action.metadata.get("driver") or {}
    notes = driver_meta.get("notes") or []
    assert "target_speed_clamped_by_red_light" in notes
    assert "red_light_phase_approach" in notes
    control = driver_meta.get("red_light_control") or {}
    assert control.get("phase") == "approach"
    assert control.get("actor_id") == 31


def test_driver_enters_red_light_hold_phase_near_stop_line():
    packet = _sensor_packet(
        _straight_xy(60.0, 1.0),
        ego_x=10.5,
        ego_speed=3.0,
        metadata={
            "traffic_lights": [
                {
                    "actor_id": 32,
                    "state": "Red",
                    "stop_point_world_m": [12.0, 0.0, 0.0],
                }
            ]
        },
    )

    action = Driver().plan(packet)

    assert action.target_speed_mps == 0.0
    driver_meta = action.metadata.get("driver") or {}
    control = driver_meta.get("red_light_control") or {}
    assert control.get("phase") == "hold"
    assert control.get("front_axle_progress_m") <= 0.75


def test_driver_releases_latched_red_light_after_front_axle_crosses_line():
    driver = Driver()
    packet0 = _sensor_packet(
        _straight_xy(60.0, 1.0),
        ego_x=0.0,
        ego_speed=6.0,
        timestamp_ns=1_000_000_000,
        sequence_id="frame-0001",
        metadata={
            "traffic_lights": [
                {
                    "actor_id": 33,
                    "state": "Red",
                    "stop_point_world_m": [12.0, 0.0, 0.0],
                }
            ]
        },
    )
    packet1 = _sensor_packet(
        _straight_xy(60.0, 1.0),
        ego_x=12.5,
        ego_speed=1.0,
        timestamp_ns=1_050_000_000,
        sequence_id="frame-0002",
        metadata={
            "traffic_lights": [
                {
                    "actor_id": 33,
                    "state": "Red",
                    "stop_point_world_m": [12.0, 0.0, 0.0],
                }
            ]
        },
    )
    packet2 = _sensor_packet(
        _straight_xy(60.0, 1.0),
        ego_x=13.5,
        ego_speed=1.0,
        timestamp_ns=1_100_000_000,
        sequence_id="frame-0003",
        metadata={
            "traffic_lights": [
                {
                    "actor_id": 33,
                    "state": "Red",
                    "stop_point_world_m": [12.0, 0.0, 0.0],
                }
            ]
        },
    )

    action0 = driver.plan(packet0)
    action1 = driver.plan(packet1)
    action2 = driver.plan(packet2)

    control0 = (action0.metadata.get("driver") or {}).get("red_light_control") or {}
    control1 = (action1.metadata.get("driver") or {}).get("red_light_control") or {}
    control2 = (action2.metadata.get("driver") or {}).get("red_light_control") or {}

    assert control0.get("phase") == "approach"
    assert control1.get("phase") == "released"
    assert action1.target_speed_mps > 0.0
    assert control2.get("phase") == "none"
    notes2 = (action2.metadata.get("driver") or {}).get("notes") or []
    assert "target_speed_clamped_by_red_light" not in notes2


def test_driver_does_not_clamp_for_green_light_ahead():
    packet = _sensor_packet(
        _straight_xy(60.0, 1.0),
        ego_speed=8.0,
        metadata={
            "traffic_lights": [
                {
                    "state": "Green",
                    "stop_point_world_m": [12.0, 0.0, 0.0],
                }
            ]
        },
    )

    action = Driver().plan(packet)

    assert action.target_speed_mps > 0.0
    notes = (action.metadata.get("driver") or {}).get("notes") or []
    assert "target_speed_clamped_by_red_light" not in notes


def test_driver_does_not_clamp_for_red_light_behind_ego():
    packet = _sensor_packet(
        _straight_xy(60.0, 1.0),
        ego_speed=8.0,
        metadata={
            "traffic_lights": [
                {
                    "state": "Red",
                    "stop_point_world_m": [-5.0, 0.0, 0.0],
                }
            ]
        },
    )

    action = Driver().plan(packet)

    assert action.target_speed_mps > 0.0
    notes = (action.metadata.get("driver") or {}).get("notes") or []
    assert "target_speed_clamped_by_red_light" not in notes


def test_driver_prefers_lane_waypoints_over_legacy_stop_point():
    packet = _sensor_packet(
        _straight_xy(60.0, 1.0),
        ego_speed=8.0,
        metadata={
            "traffic_lights": [
                {
                    "state": "Red",
                    "stop_point_world_m": [-5.0, 0.0, 0.0],
                    "lane_waypoints_world_m": [
                        {
                            "position_m": [12.0, 0.0, 0.0],
                            "yaw_rad": 0.0,
                        }
                    ],
                }
            ]
        },
    )

    action = Driver().plan(packet)

    assert 0.0 < action.target_speed_mps <= 2.5 + 1e-6
    driver_meta = action.metadata.get("driver") or {}
    notes = driver_meta.get("notes") or []
    assert "target_speed_clamped_by_red_light" in notes
    assert "red_light_phase_approach" in notes
    control = driver_meta.get("red_light_control") or {}
    assert control.get("phase") == "approach"


def test_driver_ignores_red_light_far_from_route_corridor():
    packet = _sensor_packet(
        _straight_xy(60.0, 1.0),
        ego_speed=8.0,
        metadata={
            "traffic_lights": [
                {
                    "actor_id": 10,
                    "state": "Red",
                    "lane_waypoints_world_m": [
                        {
                            "position_m": [8.0, 4.5, 0.0],
                            "yaw_rad": 0.0,
                        }
                    ],
                }
            ]
        },
    )

    action = Driver().plan(packet)

    assert action.target_speed_mps > 0.0
    notes = (action.metadata.get("driver") or {}).get("notes") or []
    assert "target_speed_clamped_by_red_light" not in notes


def test_driver_inflates_environment_object_radius_for_ego_body():
    # A single static barrier at lateral y=-2.4 m. Without ego-half-width
    # inflation the planner would pick a zero-offset trajectory that passes
    # "cleanly" but causes the ego body to clip the barrier. With the
    # inflation applied inside _extract_obstacles, the centerline candidate
    # must either detour or flag as colliding.
    packet = _sensor_packet(
        _straight_xy(40.0, 1.0),
        ego_speed=6.0,
        metadata={
            "obstacles": [
                {
                    "x_m": 8.0,
                    "y_m": -2.4,
                    "radius_m": 0.85,
                    "vx_mps": 0.0,
                    "vy_mps": 0.0,
                    "type_id": "environment_object.static",
                }
            ]
        },
    )
    action = Driver().plan(packet)
    driver_meta = action.metadata.get("driver") or {}
    breakdown = driver_meta.get("planner_cost_breakdown") or {}
    offset = driver_meta.get("selected_lateral_offset_m")
    # Either the selected candidate moved away from the barrier, or the
    # centerline was marked as colliding (triggering brake downstream).
    assert (offset is not None and offset > 0.0) or breakdown.get("collision", 0.0) > 0.0


def test_driver_projects_ego_frame_obstacles_into_world_frame():
    # Ego sits 100 m down the x axis, rotated 90 deg (facing +y in world).
    # An ego-frame obstacle 5 m directly ahead corresponds to world (100, 5).
    # The ego-frame obstacle lateral offset -2 m (right of ego) corresponds
    # to world (102, 0). Collision must be computed against those world
    # coordinates, not the raw ego-frame tuple.
    route = [(100.0 + 0.0, y) for y in [0.0, 5.0, 10.0, 15.0, 20.0]]
    packet = _sensor_packet(
        route,
        ego_x=100.0,
        ego_y=0.0,
        ego_yaw=math.pi / 2,
        ego_speed=6.0,
        metadata={
            "obstacles": [
                {
                    "x_m": 5.0,
                    "y_m": 0.0,
                    "radius_m": 0.5,
                    "vx_mps": 0.0,
                    "vy_mps": 0.0,
                    "type_id": "environment_object.static",
                }
            ]
        },
    )
    action = Driver().plan(packet)
    driver_meta = action.metadata.get("driver") or {}
    breakdown = driver_meta.get("planner_cost_breakdown") or {}
    # The obstacle sits squarely on the reference path 5 m ahead, and with
    # env-object inflation the radius covers the full lane width — so the
    # centerline candidate must be flagged as colliding, and either a brake
    # is applied or the planner selects a non-zero lateral offset.
    offset = driver_meta.get("selected_lateral_offset_m")
    assert breakdown.get("collision", 0.0) > 0.0 or (offset is not None and abs(offset) > 0.0)


def test_driver_does_not_inflate_vehicle_radius():
    # Same geometry but tagged as a vehicle. The bounding box already encodes
    # body width, so the env-object inflation must not apply.
    packet = _sensor_packet(
        _straight_xy(40.0, 1.0),
        ego_speed=6.0,
        metadata={
            "obstacles": [
                {
                    "x_m": 8.0,
                    "y_m": -2.4,
                    "radius_m": 0.85,
                    "vx_mps": 0.0,
                    "vy_mps": 0.0,
                    "type_id": "vehicle.dodge.charger_2020",
                }
            ]
        },
    )
    action = Driver().plan(packet)
    driver_meta = action.metadata.get("driver") or {}
    breakdown = driver_meta.get("planner_cost_breakdown") or {}
    assert breakdown.get("collision", 0.0) == 0.0


def test_driver_emits_diagnostic_metadata():
    packet = _sensor_packet(_straight_xy(50.0, 1.0), ego_speed=6.0)
    action = Driver().plan(packet)
    assert action.metadata.get("source") == "driver"
    diag = action.metadata.get("driver") or {}
    assert diag.get("planner") == "frenet_v1"
    assert diag.get("controller") == "pure_pursuit+pid_v1"
    assert "selected_lateral_offset_m" in diag
    assert "planner_cost" in diag
    assert isinstance(diag.get("trajectory_xy"), list)
    assert isinstance(diag.get("scene_context"), dict)
    assert isinstance(diag.get("red_light_control"), dict)


def test_frenet_planner_colliding_envelope_case_stays_blocked():
    # An env-object style obstacle (raw radius 0.85, body keepout 1.25 m,
    # envelope keepout 2.65 m) sits close to the path at x=4 m, y=-1.6 m.
    # The smoothstep is still nearly flat at x=4 m of a 24 m horizon, so even
    # the +3 m wide offset projects to less than 0.25 m lateral at that x —
    # not enough to clear the 2.65 m envelope. But the body keepout (1.25 m)
    # is well under 1.6 m, but the restored Cycle 12 baseline must still
    # treat the envelope violation as blocked. The planner may bias laterally
    # away from the obstacle, but it must not mark the candidate as a nudge.
    path = ReferencePath.from_xy_points(_straight_xy(40.0, 1.0), resolution_m=1.0)
    obstacles = (
        Obstacle(
            x_m=4.0,
            y_m=-1.6,
            radius_m=1.85,         # envelope (raw 0.85 + 1.0 ego inflation)
            body_radius_m=0.85,    # physical
            type_id="environment_object.static",
        ),
    )
    planner = FrenetPlanner(FrenetPlannerConfig())
    cand = planner.plan(
        reference=path,
        ego_x_m=0.0,
        ego_y_m=0.0,
        ego_speed_mps=0.5,
        target_speed_mps=8.0,
        obstacles=obstacles,
    )
    assert cand.collides is True
    assert cand.body_collides is False
    assert cand.nudge_active is False
    assert cand.nudgeable is False
    assert cand.lateral_offset_m > 0.0


def test_frenet_planner_least_bad_candidate_biases_away_from_static_chain():
    # Static-furniture chain hugs the right edge close to the ego — placed at
    # x in [3, 9] m so the smoothstep transition is partial across the whole
    # set. All offsets violate envelope, so the restored baseline must choose
    # the least-bad candidate rather than promote any special nudge tier. The
    # +3 m candidate has the most right-side clearance because its lateral
    # component is biggest.
    path = ReferencePath.from_xy_points(_straight_xy(40.0, 1.0), resolution_m=1.0)
    obstacles = tuple(
        Obstacle(
            x_m=x,
            y_m=-1.55,
            radius_m=1.85,
            body_radius_m=0.85,
            type_id="environment_object.static",
        )
        for x in (3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0)
    )
    planner = FrenetPlanner(FrenetPlannerConfig())
    cand = planner.plan(
        reference=path,
        ego_x_m=0.0,
        ego_y_m=0.0,
        ego_speed_mps=0.5,
        target_speed_mps=8.0,
        obstacles=obstacles,
    )
    assert cand.collides is True
    assert cand.nudge_active is False
    assert cand.lateral_offset_m > 0.0


def test_frenet_planner_rejects_severe_envelope_breach_for_nudge():
    # Tightened Cycle 16 policy: a wide static chain can still produce a
    # body-safe but strongly envelope-violating candidate at full speed, but
    # that candidate must no longer be promoted into the nudge tier.
    path = ReferencePath.from_xy_points(_straight_xy(40.0, 1.0), resolution_m=1.0)
    obstacles = tuple(
        Obstacle(
            x_m=x_m,
            y_m=-1.5,
            radius_m=1.85,
            body_radius_m=0.85,
            type_id="environment_object.static",
        )
        for x_m in (3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0)
    )
    planner = FrenetPlanner(FrenetPlannerConfig())
    cand = planner.plan(
        reference=path,
        ego_x_m=0.0,
        ego_y_m=0.0,
        ego_speed_mps=0.5,
        target_speed_mps=8.0,
        obstacles=obstacles,
    )
    assert cand.collides is True
    assert cand.nudgeable is False
    assert cand.nudge_active is False
    assert cand.min_envelope_clearance_m <= -1.0


def test_driver_hard_brakes_on_colliding_static_chain():
    # A static-furniture chain straddles the immediate post-stopline corridor
    # like the Route 0 redlatch artifact. The driver should:
    #   - recognize the colliding primary candidate,
    #   - refuse to invent a colliding recovery policy,
    #   - brake to a stop instead of creeping forward.
    packet = _sensor_packet(
        _straight_xy(40.0, 1.0),
        ego_x=0.0,
        ego_y=0.0,
        ego_yaw=0.0,
        ego_speed=0.5,
        metadata={
            "obstacles": [
                {
                    "x_m": x_m,
                    "y_m": -1.6,
                    "radius_m": 0.85,
                    "vx_mps": 0.0,
                    "vy_mps": 0.0,
                    "type_id": "environment_object.static",
                }
                for x_m in (3.0, 4.0, 5.0, 6.0, 7.0)
            ]
        },
    )
    action = Driver().plan(packet)
    driver_meta = action.metadata.get("driver") or {}
    notes = driver_meta.get("notes") or []
    assert "nudge_replan_active" not in notes
    assert "planner_selected_candidate_collides" in notes
    assert "planner_commit_blocked" in notes
    assert action.target_speed_mps == 0.0
    assert action.throttle == 0.0
    assert action.brake >= 0.6


def test_driver_hard_brakes_when_body_collision_is_unavoidable():
    # A wall of vehicles spans the full lateral envelope (one every 2 m of
    # lateral, totaling 14 m wide). Even the +/-3 m wide offset cannot clear
    # any of them, so the planner surfaces only a colliding fallback and the
    # driver must fall back to a hard brake.
    obstacles = [
        {
            "x_m": 4.0,
            "y_m": float(y_m),
            "radius_m": 1.5,
            "vx_mps": 0.0,
            "vy_mps": 0.0,
            "type_id": "vehicle.dodge.charger_2020",
        }
        for y_m in (-6.0, -4.0, -2.0, 0.0, 2.0, 4.0, 6.0)
    ]
    packet = _sensor_packet(
        _straight_xy(40.0, 1.0),
        ego_x=0.0,
        ego_speed=4.0,
        metadata={"obstacles": obstacles},
    )
    action = Driver().plan(packet)
    driver_meta = action.metadata.get("driver") or {}
    notes = driver_meta.get("notes") or []
    assert "nudge_active" not in notes
    assert "nudge_replan_active" not in notes
    assert "planner_selected_candidate_collides" in notes
    assert action.throttle == 0.0
    assert action.brake >= 0.6


def test_driver_hard_brakes_when_small_static_obstacle_blocks_centerline():
    # A small static-furniture obstacle straddles the centerline 5 m ahead.
    # The full-speed plan (target ~ default 8 m/s) sweeps a 24 m horizon and
    # the smoothstep transition is too gradual to clear the body envelope at
    # any offset. The restored baseline must refuse to invent a colliding
    # recovery policy here and hard-brake instead.
    packet = _sensor_packet(
        _straight_xy(40.0, 1.0),
        ego_x=0.0,
        ego_speed=0.5,
        metadata={
            "obstacles": [
                {
                    "x_m": 5.0,
                    "y_m": 0.0,
                    "radius_m": 0.85,
                    "vx_mps": 0.0,
                    "vy_mps": 0.0,
                    "type_id": "environment_object.static",
                }
            ]
        },
    )
    action = Driver().plan(packet)
    driver_meta = action.metadata.get("driver") or {}
    notes = driver_meta.get("notes") or []
    assert "nudge_replan_active" not in notes
    assert "planner_selected_candidate_collides" in notes
    assert "planner_commit_blocked" in notes
    assert action.target_speed_mps == 0.0
    assert action.throttle == 0.0
    assert action.brake >= 0.6


def test_driver_does_not_attempt_creep_replan_for_colliding_candidate(monkeypatch):
    driver = Driver()
    packet = _sensor_packet(_straight_xy(40.0, 1.0), ego_speed=0.5)
    primary = FrenetCandidate(
        lateral_offset_m=1.0,
        target_speed_mps=4.8,
        trajectory_xy=[(0.0, 0.0), (2.0, 0.0)],
        speed_profile_mps=[0.5, 1.0],
        cost=10.0,
        cost_breakdown={"collision": 1.0},
        collides=True,
        body_collides=False,
        nudgeable=True,
        nudge_active=True,
        min_envelope_clearance_m=-0.4,
        min_body_clearance_m=0.4,
    )
    calls = {"count": 0}

    def fake_plan(**kwargs):
        del kwargs
        calls["count"] += 1
        return primary

    monkeypatch.setattr(driver._planner, "plan", fake_plan)

    action = driver.plan(packet)

    driver_meta = action.metadata.get("driver") or {}
    notes = driver_meta.get("notes") or []
    assert calls["count"] == 1
    assert "planner_selected_candidate_collides" in notes
    assert "planner_commit_blocked" in notes
    assert action.target_speed_mps == 0.0
    assert action.throttle == 0.0
    assert action.brake >= 0.6


def test_driver_dt_updates_between_consecutive_ticks():
    driver = Driver(DriverConfig(default_dt_s=0.1))
    xy = _straight_xy(50.0, 1.0)
    p0 = _sensor_packet(xy, ego_speed=4.0, timestamp_ns=1_000_000_000, sequence_id="t0")
    p1 = _sensor_packet(xy, ego_speed=4.0, timestamp_ns=1_050_000_000, sequence_id="t1")
    a0 = driver.plan(p0)
    a1 = driver.plan(p1)
    # Both ticks should succeed in lane_follow mode; the second tick uses the
    # computed dt (0.05 s), which the PID consumes without error.
    assert a0.mode == "lane_follow"
    assert a1.mode == "lane_follow"
