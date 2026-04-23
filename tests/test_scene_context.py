"""Unit tests for route-aligned driver scene representation."""

import math
from typing import List, Tuple

import pytest

from fsd_interop.driver import Obstacle, ReferencePath
from fsd_interop.driver.scene_context import build_route_scene_context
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


def _straight_xy(length_m: float = 50.0, step: float = 1.0) -> List[Tuple[float, float]]:
    n = max(2, int(length_m / step) + 1)
    return [(i * step, 0.0) for i in range(n)]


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
    metadata=None,
) -> SensorPacketV1:
    return SensorPacketV1(
        timestamp_ns=1_000_000_000,
        sequence_id="frame-0001",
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


def test_scene_context_projects_traffic_light_onto_reference():
    packet = _sensor_packet(
        _straight_xy(40.0, 1.0),
        metadata={
            "traffic_lights": [
                {
                    "actor_id": 7,
                    "state": "Red",
                    "lane_waypoints_world_m": [
                        {"position_m": [12.0, 1.0, 0.0], "yaw_rad": 0.0}
                    ],
                }
            ]
        },
    )
    reference = ReferencePath.from_route(packet.route, resolution_m=1.0)

    context = build_route_scene_context(sensor_packet=packet, reference=reference, obstacles=())

    assert len(context.traffic_lights) == 1
    light = context.traffic_lights[0]
    assert light.actor_id == 7
    assert light.progress_m == pytest.approx(12.0, abs=0.2)
    assert light.lateral_m == pytest.approx(1.0, abs=0.2)


def test_scene_context_prefers_route_relevant_red_light_over_close_off_route_light():
    packet = _sensor_packet(
        _straight_xy(40.0, 1.0),
        metadata={
            "traffic_lights": [
                {
                    "actor_id": 10,
                    "state": "Red",
                    "lane_waypoints_world_m": [
                        {"position_m": [8.0, 4.5, 0.0], "yaw_rad": 0.0}
                    ],
                },
                {
                    "actor_id": 11,
                    "state": "Red",
                    "lane_waypoints_world_m": [
                        {"position_m": [12.0, 0.3, 0.0], "yaw_rad": 0.0}
                    ],
                },
            ]
        },
    )
    reference = ReferencePath.from_route(packet.route, resolution_m=1.0)
    context = build_route_scene_context(sensor_packet=packet, reference=reference, obstacles=())

    nearest = context.nearest_route_relevant_red_light(reference=reference, max_progress_m=25.0)

    assert nearest is not None
    assert nearest.actor_id == 11


def test_scene_context_prefers_more_route_centered_stop_line_within_same_actor():
    packet = _sensor_packet(
        _straight_xy(50.0, 1.0),
        metadata={
            "traffic_lights": [
                {
                    "actor_id": 21,
                    "state": "Red",
                    "lane_waypoints_world_m": [
                        {"position_m": [12.2, 1.8, 0.0], "yaw_rad": 0.0},
                        {"position_m": [13.0, 0.2, 0.0], "yaw_rad": 0.0},
                    ],
                }
            ]
        },
    )
    reference = ReferencePath.from_route(packet.route, resolution_m=1.0)
    context = build_route_scene_context(sensor_packet=packet, reference=reference, obstacles=())

    nearest = context.nearest_route_relevant_red_light(reference=reference, max_progress_m=25.0)

    assert nearest is not None
    assert nearest.actor_id == 21
    assert nearest.lateral_m == pytest.approx(0.2, abs=0.3)


def test_scene_context_projects_world_obstacles_into_route_coordinates():
    packet = _sensor_packet(_straight_xy(40.0, 1.0))
    reference = ReferencePath.from_route(packet.route, resolution_m=1.0)
    obstacles = (
        Obstacle(x_m=15.0, y_m=-1.0, radius_m=1.0, type_id="vehicle.a"),
        Obstacle(x_m=10.0, y_m=2.0, radius_m=1.2, vx_mps=1.0, vy_mps=0.0, type_id="environment_object.static"),
    )

    context = build_route_scene_context(sensor_packet=packet, reference=reference, obstacles=obstacles)

    assert [round(obs.progress_m, 1) for obs in context.obstacles] == [10.0, 15.0]
    assert context.obstacles[0].lateral_m == pytest.approx(2.0, abs=0.2)
    assert context.obstacles[1].lateral_m == pytest.approx(-1.0, abs=0.2)
