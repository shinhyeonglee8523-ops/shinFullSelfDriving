import json
from pathlib import Path

from fsd_interop.occupancy_runtime import (
    ImportedOccupancyProducer,
    ShadowOccupancyProducer,
    build_occupancy_producer,
    load_imported_occupancy_profile,
)
from fsd_interop.schemas import (
    CANBusSample,
    EgoState,
    IMUSample,
    ImageSensorRef,
    Pose3D,
    Rotation3,
    SensorPacketV1,
    Vector3,
)
def _pose() -> Pose3D:
    return Pose3D(
        position_m=Vector3(x=1.0, y=2.0, z=0.0),
        rotation=Rotation3(roll_rad=0.0, pitch_rad=0.0, yaw_rad=0.1),
    )


def _sensor_packet() -> SensorPacketV1:
    return SensorPacketV1(
        timestamp_ns=1234,
        sequence_id="frame-0001",
        frame="ego",
        ego_state=EgoState(
            pose=_pose(),
            speed_mps=4.0,
            linear_velocity_mps=Vector3(x=4.0, y=0.0, z=0.0),
            linear_acceleration_mps2=Vector3(x=0.1, y=0.0, z=0.0),
            angular_velocity_radps=Vector3(x=0.0, y=0.0, z=0.01),
        ),
        imu=IMUSample(
            linear_acceleration_mps2=Vector3(x=0.1, y=0.0, z=9.81),
            angular_velocity_radps=Vector3(x=0.0, y=0.0, z=0.01),
        ),
        can_bus=CANBusSample(
            steering_angle_rad=0.01,
            throttle_pct=0.2,
            brake_pct=0.0,
            gear="D",
            wheel_speed_mps=[4.0, 4.0, 4.0, 4.0],
        ),
        image_refs=[
            ImageSensorRef(
                sensor_id="CAM_FRONT",
                camera_frame="camera_front",
                uri="memory://front",
                width_px=1600,
                height_px=900,
            )
        ],
        route=[],
        metadata={"source": "test"},
    )
def _workspace_tmpfile(name: str) -> Path:
    root = Path("E:/shinhyeong/.tmp_testdata")
    root.mkdir(parents=True, exist_ok=True)
    return root / name


def test_shadow_occupancy_producer_matches_shadow_packet_defaults():
    producer = ShadowOccupancyProducer()
    packet = producer.produce(_sensor_packet())

    assert packet.metadata["producer"] == "shadow_occupancy_v1"
    assert producer.describe()["runtime_name"] == "shadow"


def test_imported_occupancy_profile_loads_and_formats_refs():
    profile_path = _workspace_tmpfile("occ_profile_runtime_v0.json")
    profile_path.write_text(
        json.dumps(
            {
                "profile_name": "imported-v0",
                "producer_name": "learned_occ_v0",
                "semantic_logits_uri_template": "file:///occ/{sequence_id}/semantic_logits.npz",
                "occupancy_mask_uri_template": "file:///occ/{sequence_id}/occupancy_mask.npz",
                "confidence_map_uri_template": "file:///occ/{sequence_id}/confidence_map.npz",
            }
        ),
        encoding="utf-8",
    )

    profile = load_imported_occupancy_profile(str(profile_path))
    producer = ImportedOccupancyProducer(profile)
    packet = producer.produce(_sensor_packet())

    assert packet.semantic_logits.uri == "file:///occ/frame-0001/semantic_logits.npz"
    assert packet.metadata["producer"] == "learned_occ_v0"
    assert producer.describe()["profile_name"] == "imported-v0"


def test_build_occupancy_producer_supports_imported_runtime():
    profile_path = _workspace_tmpfile("occ_profile_runtime_v1.json")
    profile_path.write_text(
        json.dumps(
            {
                "profile_name": "imported-v1",
                "producer_name": "learned_occ_v1",
                "semantic_logits_uri_template": "memory://occ/{sequence_id}/semantic_logits.npz",
                "occupancy_mask_uri_template": "memory://occ/{sequence_id}/occupancy_mask.npz",
                "confidence_map_uri_template": "memory://occ/{sequence_id}/confidence_map.npz",
            }
        ),
        encoding="utf-8",
    )

    producer = build_occupancy_producer(runtime_name="imported", profile_path=str(profile_path))
    packet = producer.produce(_sensor_packet())

    assert packet.metadata["producer"] == "learned_occ_v1"
    assert producer.describe()["runtime_name"] == "imported"
