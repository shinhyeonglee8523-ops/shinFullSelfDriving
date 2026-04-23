import pytest

from fsd_interop.schemas import (
    ActionCmdV1,
    ArtifactRef,
    CANBusSample,
    EgoState,
    IMUSample,
    ImageSensorRef,
    IntentHypothesis,
    IntentPacketV1,
    IntentWaypoint,
    OccupancyPacketV1,
    Pose3D,
    RouteWaypoint,
    Rotation3,
    SensorPacketV1,
    Vector3,
    WorldStateV1,
    deserialize_message,
    serialize_message,
)


def _pose() -> Pose3D:
    return Pose3D(
        position_m=Vector3(x=1.0, y=2.0, z=0.0),
        rotation=Rotation3(roll_rad=0.0, pitch_rad=0.0, yaw_rad=0.5),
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
                camera_frame="camera",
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
            )
        ],
        metadata={"source": "carla"},
    )


def _occupancy_packet() -> OccupancyPacketV1:
    return OccupancyPacketV1(
        timestamp_ns=123456789,
        sequence_id="occ-0001",
        frame="ego",
        origin_m=Vector3(x=-10.0, y=-20.0, z=-2.0),
        resolution_m=0.5,
        grid_size_xyz=[80, 80, 8],
        horizon_s=3.0,
        semantic_logits=ArtifactRef(
            uri="/artifacts/run-001/perception/v1/semantic_logits.npz",
            format="npz",
            checksum="sha256:abc123",
        ),
        occupancy_mask=ArtifactRef(
            uri="/artifacts/run-001/perception/v1/occupancy_mask.npz",
            format="npz",
        ),
        confidence_map=ArtifactRef(
            uri="/artifacts/run-001/perception/v1/confidence_map.npz",
            format="npz",
        ),
        metadata={"classes": ["vehicle", "pedestrian", "free"]},
    )


def _intent_packet() -> IntentPacketV1:
    return IntentPacketV1(
        timestamp_ns=123456789,
        sequence_id="intent-0001",
        horizon_s=3.0,
        hypotheses=[
            IntentHypothesis(
                intent_id="keep-lane",
                probability=0.7,
                trajectory=[
                    IntentWaypoint(x_m=0.0, y_m=0.0, t_s=0.0, heading_rad=0.0),
                    IntentWaypoint(x_m=5.0, y_m=0.1, t_s=1.0, heading_rad=0.01),
                ],
                metadata={"actor_id": "veh-42"},
            )
        ],
        metadata={"source": "worldmodel"},
    )


@pytest.mark.smoke
def test_sensor_packet_round_trip():
    packet = _sensor_packet()
    encoded = serialize_message(packet)
    decoded = deserialize_message(encoded)
    assert decoded == packet


@pytest.mark.smoke
def test_world_state_round_trip():
    world_state = WorldStateV1(
        timestamp_ns=123456789,
        sequence_id="world-0001",
        occupancy=_occupancy_packet(),
        intent=_intent_packet(),
        latent_summary={"latent_dim": 128, "rollout_horizon_s": 3.0},
        uncertainty={"epistemic": 0.2, "aleatoric": 0.1},
        metadata={"source": "fusion"},
    )
    encoded = serialize_message(world_state)
    decoded = deserialize_message(encoded)
    assert decoded == world_state


def test_action_cmd_round_trip():
    action = ActionCmdV1(
        timestamp_ns=123456799,
        sequence_id="action-0001",
        mode="lane_follow",
        target_speed_mps=8.0,
        throttle=0.3,
        brake=0.0,
        steer=-0.02,
        metadata={"controller": "fallback_pid"},
    )
    encoded = serialize_message(action)
    decoded = deserialize_message(encoded)
    assert decoded == action


def test_unknown_schema_is_rejected():
    with pytest.raises(KeyError):
        deserialize_message({"schema_name": "unknown", "schema_version": "v1"})
