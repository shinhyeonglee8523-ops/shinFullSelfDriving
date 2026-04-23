from fsd_interop.schemas import (
    CANBusSample,
    EgoState,
    IMUSample,
    ImageSensorRef,
    Pose3D,
    Rotation3,
    RouteWaypoint,
    SensorPacketV1,
    Vector3,
)
from fsd_interop.vad_adapter import (
    build_vad_boundary_bundle,
    build_vad_runtime_input,
    map_vad_output_to_action,
    summarize_vad_output,
)


def _pose(x: float = 1.0, y: float = 2.0, yaw_rad: float = 0.5) -> Pose3D:
    return Pose3D(
        position_m=Vector3(x=x, y=y, z=0.0),
        rotation=Rotation3(roll_rad=0.0, pitch_rad=0.0, yaw_rad=yaw_rad),
    )


def _sensor_packet() -> SensorPacketV1:
    return SensorPacketV1(
        timestamp_ns=123456789,
        sequence_id="frame-0001",
        frame="ego",
        ego_state=EgoState(
            pose=_pose(),
            speed_mps=8.5,
            linear_velocity_mps=Vector3(x=8.5, y=0.0, z=0.0),
            linear_acceleration_mps2=Vector3(x=0.1, y=0.0, z=0.0),
            angular_velocity_radps=Vector3(x=0.0, y=0.0, z=0.02),
        ),
        imu=IMUSample(
            linear_acceleration_mps2=Vector3(x=0.1, y=0.0, z=9.81),
            angular_velocity_radps=Vector3(x=0.0, y=0.0, z=0.02),
        ),
        can_bus=CANBusSample(
            steering_angle_rad=0.01,
            throttle_pct=0.2,
            brake_pct=0.0,
            gear="D",
            wheel_speed_mps=[8.4, 8.5, 8.5, 8.4],
        ),
        image_refs=[
            ImageSensorRef(
                sensor_id="front",
                camera_frame="camera_front",
                uri="/datasets/sample/front_0001.jpg",
                width_px=1920,
                height_px=1080,
                intrinsics={"fx": 1200.0, "fy": 1200.0},
                extrinsics={"translation_m": [1.2, 0.0, 1.6]},
            )
        ],
        route=[
            RouteWaypoint(
                waypoint_id="wp-001",
                pose=_pose(),
                lane_id="lane-1",
                speed_limit_mps=13.9,
            ),
            RouteWaypoint(
                waypoint_id="wp-002",
                pose=_pose(x=6.0, y=2.0, yaw_rad=0.5),
                lane_id="lane-1",
                speed_limit_mps=13.9,
            ),
        ],
        metadata={"source": "carla"},
    )


def test_build_vad_runtime_input_maps_sensor_packet():
    runtime_input = build_vad_runtime_input(_sensor_packet())
    payload = runtime_input.to_dict()

    assert payload["sequence_id"] == "frame-0001"
    assert payload["ego"]["speed_mps"] == 8.5
    assert payload["cameras"][0]["sensor_id"] == "front"
    assert payload["route_ego"][0]["x_m"] == 0.0
    assert payload["route_ego"][0]["y_m"] == 0.0
    assert payload["route_ego"][1]["x_m"] > 0.0
    assert payload["metadata"]["adapter"] == "vad_runtime_input_v1"


def test_build_vad_runtime_input_wraps_route_heading_difference():
    sensor_packet = _sensor_packet()
    wrapped_route = [
        RouteWaypoint(
            waypoint_id="wrap-001",
            pose=_pose(x=6.0, y=2.0, yaw_rad=-3.10),
            lane_id="lane-1",
            speed_limit_mps=13.9,
        )
    ]
    sensor_packet = SensorPacketV1(
        timestamp_ns=sensor_packet.timestamp_ns,
        sequence_id=sensor_packet.sequence_id,
        frame=sensor_packet.frame,
        ego_state=EgoState(
            pose=_pose(yaw_rad=3.10),
            speed_mps=sensor_packet.ego_state.speed_mps,
            linear_velocity_mps=sensor_packet.ego_state.linear_velocity_mps,
            linear_acceleration_mps2=sensor_packet.ego_state.linear_acceleration_mps2,
            angular_velocity_radps=sensor_packet.ego_state.angular_velocity_radps,
        ),
        imu=sensor_packet.imu,
        can_bus=sensor_packet.can_bus,
        image_refs=sensor_packet.image_refs,
        route=wrapped_route,
        metadata=sensor_packet.metadata,
    )

    runtime_input = build_vad_runtime_input(sensor_packet)

    assert abs(runtime_input.route_ego[0].heading_rad) < 0.2


def test_map_vad_output_to_action_clamps_and_preserves_summary():
    action = map_vad_output_to_action(
        {
            "command": "lc_left",
            "target_speed_mps": 9.5,
            "confidence": 0.81,
            "route_progress": 0.33,
            "control": {
                "throttle": 1.4,
                "brake": -0.2,
                "steer": -2.5,
            },
            "hazards": {"vehicle": 0.7},
        },
        timestamp_ns=123456789,
        sequence_id="frame-0001",
    )

    assert action.mode == "lane_change_left"
    assert action.throttle == 1.0
    assert action.brake == 0.0
    assert action.steer == -1.0
    assert action.target_speed_mps == 9.5
    assert action.metadata["planner_summary"]["hazards"]["vehicle"] == 0.7
    assert action.metadata["route_progress"] == 0.33


def test_summarize_vad_output_limits_trajectory():
    summary = summarize_vad_output(
        {
            "mode": "keep_lane",
            "selected_plan_id": "plan-3",
            "predictions": {
                "ego_trajectory": [
                    {"x_m": float(index), "y_m": 0.1 * index, "t_s": 0.5 * index}
                    for index in range(12)
                ]
            },
        },
        max_trajectory_points=4,
    )

    assert summary["mode"] == "lane_follow"
    assert summary["selected_plan_id"] == "plan-3"
    assert len(summary["trajectory"]) == 4


def test_build_vad_boundary_bundle_returns_runtime_summary_and_action():
    bundle = build_vad_boundary_bundle(
        _sensor_packet(),
        {
            "decision": "follow_lane",
            "target_speed": 8.0,
            "throttle": 0.25,
            "brake": 0.0,
            "steering": 0.05,
        },
    )

    assert bundle["runtime_input"]["sequence_id"] == "frame-0001"
    assert bundle["planner_summary"]["mode"] == "lane_follow"
    assert bundle["action_cmd"]["mode"] == "lane_follow"
    assert bundle["action_cmd"]["target_speed_mps"] == 8.0
