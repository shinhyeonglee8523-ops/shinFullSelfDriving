from dataclasses import replace
import math

from fsd_interop.bench2drive_bridge import (
    Bench2DriveImageSample,
    Bench2DriveObservation,
    Bench2DriveRouteSample,
    build_b2d_control_dict,
    build_sensor_packet_from_b2d,
)
from fsd_interop.schemas import ActionCmdV1


def _observation() -> Bench2DriveObservation:
    return Bench2DriveObservation(
        timestamp_s=12.5,
        sequence_id="b2d-frame-0001",
        ego_position_m=(10.0, -4.0, 0.5),
        yaw_rad=0.3,
        speed_mps=5.5,
        linear_acceleration_mps2=(0.1, 0.0, 9.81),
        angular_velocity_radps=(0.0, 0.0, 0.02),
        steering_angle_rad=0.05,
        throttle_pct=0.4,
        brake_pct=0.0,
        images=[
            Bench2DriveImageSample(
                sensor_id="CAM_FRONT",
                camera_frame="camera_front",
                uri="memory://bench2drive/CAM_FRONT/0001",
                width_px=1600,
                height_px=900,
            )
        ],
        route=[
            Bench2DriveRouteSample(
                waypoint_id="route-1",
                position_m=(11.0, -2.0, 0.0),
                yaw_rad=0.35,
                lane_id="lane-a",
                speed_limit_mps=8.0,
            )
        ],
        metadata={"town": "Town10HD"},
    )


def test_build_sensor_packet_from_b2d_observation():
    packet = build_sensor_packet_from_b2d(_observation())

    assert packet.timestamp_ns == 12_500_000_000
    assert packet.sequence_id == "b2d-frame-0001"
    assert packet.ego_state.pose.position_m.x == 10.0
    assert packet.ego_state.speed_mps == 5.5
    assert packet.can_bus.steering_angle_rad == 0.05
    assert packet.can_bus.wheel_speed_mps == [5.5, 5.5, 5.5, 5.5]
    assert packet.metadata["source"] == "bench2drive"
    assert packet.metadata["adapter"] == "bench2drive_sensor_packet_v1"


def test_build_sensor_packet_from_b2d_preserves_images_and_route():
    packet = build_sensor_packet_from_b2d(_observation())

    assert packet.image_refs[0].sensor_id == "CAM_FRONT"
    assert packet.image_refs[0].uri == "memory://bench2drive/CAM_FRONT/0001"
    assert packet.route[0].waypoint_id == "route-1"
    assert packet.route[0].lane_id == "lane-a"
    assert packet.route[0].speed_limit_mps == 8.0


def test_build_b2d_control_dict_clamps_action_values():
    action = ActionCmdV1(
        timestamp_ns=1,
        sequence_id="frame-1",
        mode="lane_follow",
        target_speed_mps=6.0,
        throttle=1.5,
        brake=-0.2,
        steer=1.3,
        hand_brake=False,
        reverse=True,
        metadata={"source": "vad"},
    )

    control = build_b2d_control_dict(action)

    assert control == {
        "throttle": 1.0,
        "brake": 0.0,
        "steer": 1.0,
        "hand_brake": False,
        "reverse": True,
    }


def test_build_sensor_packet_from_b2d_emits_ego_frame_obstacles():
    observation = replace(
        _observation(),
        yaw_rad=math.pi / 2.0,
        ego_position_m=(10.0, -4.0, 0.5),
    )
    actor_snapshots = [
        {
            "actor_id": 101,
            "type_id": "static.static",
            "position_m": [10.0, -1.0, 0.5],
            "velocity_mps": [0.0, 2.0, 0.0],
            "extent_m": [1.0, 2.0, 1.0],
        },
        {
            "actor_id": 202,
            "type_id": "vehicle.audi.tt",
            "position_m": [12.0, -4.0, 0.5],
            "velocity_mps": [3.0, 0.0, 0.0],
            "extent_m": [0.5, 0.5, 1.0],
        },
        {
            "velocity_mps": [1.0, 0.0, 0.0],
            "extent_m": [1.0, 1.0, 1.0],
        },
    ]

    packet = build_sensor_packet_from_b2d(
        observation,
        bridge_context={"actors": actor_snapshots},
    )

    obstacles = packet.metadata["obstacles"]

    assert len(obstacles) == 2
    assert obstacles[0]["x_m"] == 3.0
    assert abs(obstacles[0]["y_m"]) < 1e-6
    assert round(obstacles[0]["radius_m"], 3) == round(math.hypot(1.0, 2.0), 3)
    assert obstacles[0]["vx_mps"] == 2.0
    assert abs(obstacles[0]["vy_mps"]) < 1e-6
    assert obstacles[0]["actor_id"] == 101
    assert obstacles[0]["type_id"] == "static.static"
    assert abs(obstacles[1]["x_m"]) < 1e-6
    assert obstacles[1]["y_m"] == -2.0
    assert abs(obstacles[1]["vx_mps"]) < 1e-6
    assert obstacles[1]["vy_mps"] == -3.0
    assert obstacles[1]["actor_id"] == 202
    assert obstacles[1]["type_id"] == "vehicle.audi.tt"


def test_build_sensor_packet_from_b2d_preserves_actor_snapshot_debug():
    debug = {
        "counts": {
            "total": 17,
            "skipped_hero_id": 1,
            "skipped_filter": 4,
            "skipped_role_hero": 0,
            "skipped_no_bbox": 2,
            "skipped_distance": 6,
            "kept": 4,
        },
        "by_prefix": {
            "vehicle": {"seen": 8, "kept": 3, "skipped_no_bbox": 0, "skipped_distance": 4},
            "static": {"seen": 5, "kept": 0, "skipped_no_bbox": 2, "skipped_distance": 3},
            "traffic": {"seen": 3, "kept": 0, "skipped_no_bbox": 0, "skipped_distance": 0},
            "sensor": {"seen": 1, "kept": 0, "skipped_no_bbox": 0, "skipped_distance": 0},
        },
    }

    packet = build_sensor_packet_from_b2d(
        _observation(),
        bridge_context={"actor_snapshot_debug": debug},
    )

    forwarded = packet.metadata["actor_snapshot_debug"]
    assert forwarded["counts"]["total"] == 17
    assert forwarded["counts"]["skipped_no_bbox"] == 2
    assert forwarded["by_prefix"]["static"]["skipped_no_bbox"] == 2
    assert forwarded["by_prefix"]["static"]["kept"] == 0


def test_build_sensor_packet_from_b2d_emits_traffic_lights():
    observation = replace(
        _observation(),
        yaw_rad=0.0,
        ego_position_m=(10.0, -4.0, 0.5),
    )
    traffic_light_snapshots = [
        {
            "actor_id": 301,
            "type_id": "traffic.traffic_light",
            "state": "Red",
            "stop_point_m": [16.0, -3.0, 0.0],
            "lane_waypoints_m": [
                {
                    "position_m": [16.0, -3.0, 0.0],
                    "yaw_rad": 0.0,
                },
                {
                    "position_m": [16.5, -3.0, 0.0],
                    "yaw_rad": 0.0,
                },
            ],
        }
    ]

    packet = build_sensor_packet_from_b2d(
        observation,
        bridge_context={"traffic_lights": traffic_light_snapshots},
    )

    traffic_lights = packet.metadata["traffic_lights"]

    assert len(traffic_lights) == 1
    assert traffic_lights[0]["actor_id"] == 301
    assert traffic_lights[0]["type_id"] == "traffic.traffic_light"
    assert traffic_lights[0]["state"] == "Red"
    assert traffic_lights[0]["x_m"] == 6.0
    assert traffic_lights[0]["y_m"] == 1.0
    assert round(traffic_lights[0]["distance_m"], 3) == round(math.hypot(6.0, 1.0), 3)
    assert traffic_lights[0]["stop_point_world_m"] == [16.0, -3.0, 0.0]
    assert traffic_lights[0]["lane_waypoints_world_m"] == [
        {
            "position_m": [16.0, -3.0, 0.0],
            "yaw_rad": 0.0,
        },
        {
            "position_m": [16.5, -3.0, 0.0],
            "yaw_rad": 0.0,
        },
    ]
