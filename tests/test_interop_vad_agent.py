import importlib.util
from pathlib import Path
import shutil
import sys
import types


ROOT = Path(__file__).resolve().parents[1]
AGENT_PATH = ROOT / "agents" / "interop_vad_agent.py"


class _FakeVehicleControl:
    def __init__(self):
        self.steer = 0.0
        self.throttle = 0.0
        self.brake = 0.0
        self.hand_brake = False
        self.reverse = False
        self.manual_gear_shift = False
        self.gear = 1


class _FakeTrack:
    SENSORS = "SENSORS"


class _FakeAutonomousAgent:
    def __init__(self, *_args, **_kwargs):
        self.track = None
        self._global_plan_world_coord = []
        self.hero_actor = None

    def get_hero(self):
        return self.hero_actor


class _FakeRecorder:
    def __init__(self, *, base_dir, run_name, agent_name, record_every_n_steps=1):
        self.base_dir = base_dir
        self.run_name = run_name
        self.agent_name = agent_name
        self.record_every_n_steps = record_every_n_steps
        self.recorded_steps = []
        self.closed = False

    def record_step(self, *, step_index, tick_payload):
        self.recorded_steps.append((step_index, tick_payload))

    def close(self):
        self.closed = True


class _FakeVector:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = x
        self.y = y
        self.z = z


class _FakeLocation(_FakeVector):
    pass


class _FakeRotation:
    def __init__(self, yaw=0.0):
        self.yaw = yaw


class _FakeTransform:
    def __init__(self, location=None, rotation=None):
        self.location = location or _FakeLocation()
        self.rotation = rotation or _FakeRotation()

    def transform(self, location):
        return _FakeLocation(
            self.location.x + location.x,
            self.location.y + location.y,
            self.location.z + location.z,
        )


class _FakeBoundingBox:
    def __init__(self, location=None, extent=None):
        self.location = location or _FakeLocation()
        self.extent = extent or _FakeVector(1.0, 1.0, 1.0)


class _FakeActor:
    def __init__(self, actor_id, type_id, transform, velocity=None, extent=None, attributes=None):
        self.id = actor_id
        self.type_id = type_id
        self._transform = transform
        self._velocity = velocity or _FakeVector()
        self._acceleration = _FakeVector()
        self._angular_velocity = _FakeVector()
        self._control = _FakeVehicleControl()
        self.bounding_box = _FakeBoundingBox(extent=extent or _FakeVector(1.0, 1.0, 1.0))
        self.attributes = attributes or {}

    def get_transform(self):
        return self._transform

    def get_velocity(self):
        return self._velocity

    def get_acceleration(self):
        return self._acceleration

    def get_angular_velocity(self):
        return self._angular_velocity

    def get_control(self):
        return self._control


class _FakeTrafficLightState:
    def __init__(self, name):
        self.name = name


class _FakeWaypoint:
    def __init__(self, location):
        self.transform = _FakeTransform(location=location, rotation=_FakeRotation())


class _FakeTrafficLight(_FakeActor):
    def __init__(
        self,
        actor_id,
        transform,
        state="Red",
        trigger_location=None,
        trigger_extent=None,
        stop_waypoints=None,
    ):
        super().__init__(
            actor_id=actor_id,
            type_id="traffic.traffic_light",
            transform=transform,
        )
        self._state = _FakeTrafficLightState(state)
        self.trigger_volume = _FakeBoundingBox(
            location=trigger_location or _FakeLocation(),
            extent=trigger_extent or _FakeVector(),
        )
        self._stop_waypoints = stop_waypoints or []

    def get_state(self):
        return self._state

    def get_stop_waypoints(self):
        return list(self._stop_waypoints)


class _FakeWorld:
    def __init__(self, actors, environment_objects=None):
        self._actors = actors
        self._environment_objects = environment_objects or {}

    def get_actors(self):
        return list(self._actors)

    def get_environment_objects(self, label):
        return list(self._environment_objects.get(label, []))


class _FakeEnvironmentObject:
    def __init__(self, object_id, name, location, extent):
        self.id = object_id
        self.name = name
        self.bounding_box = _FakeBoundingBox(location=location, extent=extent)


class _FakeCityObjectLabel:
    Static = "Static"
    Poles = "Poles"
    Other = "Other"


class _FakeCarlaDataProvider:
    world = None
    map = None

    @classmethod
    def get_world(cls):
        return cls.world

    @classmethod
    def get_map(cls):
        return cls.map


class _FakeMapWaypoint:
    def __init__(self, location, *, yaw=0.0, road_id=1, lane_id=1, is_intersection=False, next_wp=None):
        self.transform = _FakeTransform(location=location, rotation=_FakeRotation(yaw))
        self.road_id = road_id
        self.lane_id = lane_id
        self.is_intersection = is_intersection
        self._next_wp = next_wp

    def next(self, _distance):
        return [self._next_wp] if self._next_wp is not None else []


class _FakeMap:
    def get_waypoint(self, location):
        intersection = _FakeMapWaypoint(
            _FakeLocation(location.x + 0.5, location.y, location.z),
            road_id=1,
            lane_id=1,
            is_intersection=True,
        )
        return _FakeMapWaypoint(
            _FakeLocation(location.x, location.y, location.z),
            road_id=1,
            lane_id=1,
            is_intersection=False,
            next_wp=intersection,
        )


def _workspace_tmp(name):
    path = ROOT / ".tmp_testdata" / name
    if path.exists():
        shutil.rmtree(path)
    path.mkdir(parents=True, exist_ok=True)
    return path


def _load_agent_module(module_name):
    spec = importlib.util.spec_from_file_location(module_name, AGENT_PATH)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _install_agent_stubs(monkeypatch):
    carla_module = types.ModuleType("carla")
    carla_module.VehicleControl = _FakeVehicleControl
    carla_module.Location = _FakeLocation
    carla_module.CityObjectLabel = _FakeCityObjectLabel
    monkeypatch.setitem(sys.modules, "carla", carla_module)

    leaderboard_module = types.ModuleType("leaderboard")
    autoagents_module = types.ModuleType("leaderboard.autoagents")
    autonomous_agent_module = types.ModuleType("leaderboard.autoagents.autonomous_agent")
    autonomous_agent_module.Track = _FakeTrack
    autonomous_agent_module.AutonomousAgent = _FakeAutonomousAgent
    autoagents_module.autonomous_agent = autonomous_agent_module
    leaderboard_module.autoagents = autoagents_module
    monkeypatch.setitem(sys.modules, "leaderboard", leaderboard_module)
    monkeypatch.setitem(sys.modules, "leaderboard.autoagents", autoagents_module)
    monkeypatch.setitem(sys.modules, "leaderboard.autoagents.autonomous_agent", autonomous_agent_module)

    srunner_module = types.ModuleType("srunner")
    scenariomanager_module = types.ModuleType("srunner.scenariomanager")
    cdp_module = types.ModuleType("srunner.scenariomanager.carla_data_provider")
    cdp_module.CarlaDataProvider = _FakeCarlaDataProvider
    scenariomanager_module.carla_data_provider = cdp_module
    srunner_module.scenariomanager = scenariomanager_module
    monkeypatch.setitem(sys.modules, "srunner", srunner_module)
    monkeypatch.setitem(sys.modules, "srunner.scenariomanager", scenariomanager_module)
    monkeypatch.setitem(sys.modules, "srunner.scenariomanager.carla_data_provider", cdp_module)


def test_setup_enables_driver_and_recorder(monkeypatch):
    _install_agent_stubs(monkeypatch)
    module = _load_agent_module("interop_vad_agent_test_setup")
    tmp_path = _workspace_tmp("interop_vad_agent_setup")
    monkeypatch.setenv("FSD_SHELL_SAVE_PATH", str(tmp_path))
    monkeypatch.setattr(module, "Bench2DriveArtifactRecorder", _FakeRecorder)

    agent = module.InteropVadAgent("localhost", 30000, False)
    agent.setup("heuristic+dev10-baseline")

    assert agent.track == _FakeTrack.SENSORS
    assert agent._config.runtime_name == "heuristic"
    assert agent._config.save_name == "dev10-baseline"
    assert isinstance(agent._planner, module.Driver)
    assert agent._recorder.base_dir == str(tmp_path)
    assert agent._recorder.run_name == "dev10-baseline"


def test_is_obstacle_actor_uses_exclusion_filter(monkeypatch):
    _install_agent_stubs(monkeypatch)
    module = _load_agent_module("interop_vad_agent_test_actor_filter")

    assert module._is_obstacle_actor(types.SimpleNamespace(type_id="vehicle.audi.tt")) is True
    assert module._is_obstacle_actor(types.SimpleNamespace(type_id="walker.pedestrian.0001")) is True
    assert module._is_obstacle_actor(types.SimpleNamespace(type_id="static.static")) is True
    assert module._is_obstacle_actor(types.SimpleNamespace(type_id="static.prop.mesh")) is True
    assert module._is_obstacle_actor(types.SimpleNamespace(type_id="sensor.camera.rgb")) is False
    assert module._is_obstacle_actor(types.SimpleNamespace(type_id="traffic.traffic_light")) is False
    assert module._is_obstacle_actor(types.SimpleNamespace(type_id="controller.ai.walker")) is False
    assert module._is_obstacle_actor(types.SimpleNamespace(type_id="spectator")) is False


def test_run_step_forwards_actor_snapshots(monkeypatch):
    _install_agent_stubs(monkeypatch)
    module = _load_agent_module("interop_vad_agent_test_run_step")
    tmp_path = _workspace_tmp("interop_vad_agent_run_step")
    monkeypatch.setenv("FSD_SHELL_SAVE_PATH", str(tmp_path))
    monkeypatch.setattr(module, "Bench2DriveArtifactRecorder", _FakeRecorder)

    captured = {}

    def _fake_run_b2d_shell_tick(**kwargs):
        captured.update(kwargs)
        return types.SimpleNamespace(
            control={"steer": 0.25, "throttle": 0.4, "brake": 0.0, "hand_brake": False, "reverse": False},
            to_dict=lambda: {"control": {"steer": 0.25, "throttle": 0.4, "brake": 0.0}},
        )

    monkeypatch.setattr(module, "run_b2d_shell_tick", _fake_run_b2d_shell_tick)

    hero = _FakeActor(
        actor_id=1,
        type_id="vehicle.lincoln.mkz_2020",
        transform=_FakeTransform(location=_FakeLocation(0.0, 0.0, 0.0), rotation=_FakeRotation(0.0)),
        velocity=_FakeVector(5.0, 0.0, 0.0),
        attributes={"role_name": "hero"},
    )
    other = _FakeActor(
        actor_id=2,
        type_id="vehicle.audi.tt",
        transform=_FakeTransform(location=_FakeLocation(8.0, 1.0, 0.0), rotation=_FakeRotation(0.0)),
        velocity=_FakeVector(1.0, 0.0, 0.0),
        extent=_FakeVector(1.2, 0.8, 0.7),
    )
    static_actor = _FakeActor(
        actor_id=3,
        type_id="static.static",
        transform=_FakeTransform(location=_FakeLocation(6.0, -2.0, 0.0), rotation=_FakeRotation(0.0)),
        extent=_FakeVector(0.8, 0.8, 2.0),
    )
    traffic_light = _FakeTrafficLight(
        actor_id=5,
        transform=_FakeTransform(location=_FakeLocation(10.0, 0.0, 5.0), rotation=_FakeRotation(0.0)),
        state="Red",
        trigger_location=_FakeLocation(2.0, 0.5, -5.0),
        trigger_extent=_FakeVector(0.0, 0.0, 0.0),
        stop_waypoints=[_FakeWaypoint(_FakeLocation(12.0, 0.5, 0.0))],
    )
    ignored_sensor = _FakeActor(
        actor_id=4,
        type_id="sensor.camera.rgb",
        transform=_FakeTransform(location=_FakeLocation(2.0, 0.0, 1.0), rotation=_FakeRotation(0.0)),
    )
    env_barrier = _FakeEnvironmentObject(
        object_id=99001,
        name="SM_ChainBarrierEnd_SM_0",
        location=_FakeLocation(7.0, -1.5, 0.0),
        extent=_FakeVector(0.3, 0.3, 1.0),
    )
    env_far = _FakeEnvironmentObject(
        object_id=99002,
        name="SM_DistantProp",
        location=_FakeLocation(200.0, 200.0, 0.0),
        extent=_FakeVector(0.5, 0.5, 1.0),
    )
    env_behind = _FakeEnvironmentObject(
        object_id=99003,
        name="SM_RearBarrier",
        location=_FakeLocation(-5.0, 0.0, 0.0),
        extent=_FakeVector(0.3, 0.3, 1.0),
    )
    env_foliage = _FakeEnvironmentObject(
        object_id=99004,
        name="InstancedFoliageActor_0_Inst_42",
        location=_FakeLocation(4.0, 0.5, 0.0),
        extent=_FakeVector(0.5, 0.5, 0.4),
    )
    _FakeCarlaDataProvider.world = _FakeWorld(
        [hero, other, static_actor, ignored_sensor, traffic_light],
        environment_objects={
            _FakeCityObjectLabel.Static: [env_barrier, env_far, env_behind, env_foliage],
        },
    )
    _FakeCarlaDataProvider.map = _FakeMap()

    agent = module.InteropVadAgent("localhost", 30000, False)
    agent.hero_actor = hero
    agent.setup("driver+smoke-run")
    agent._global_plan_world_coord = [("ignored", "ignored")]

    control = agent.run_step(input_data={"SPEED": (0, {"speed": 5.0})}, timestamp=1.5)

    assert isinstance(control, _FakeVehicleControl)
    assert control.steer == 0.25
    assert control.throttle == 0.4
    assert control.brake == 0.0
    snapshots = captured["bridge_context"]["actors"]
    actor_ids = {snapshot["actor_id"] for snapshot in snapshots}
    actor_types = {snapshot["type_id"] for snapshot in snapshots}
    env_names = {
        snapshot.get("env_object_name")
        for snapshot in snapshots
        if snapshot["type_id"] == "environment_object.static"
    }
    traffic_lights = captured["bridge_context"]["traffic_lights"]
    assert actor_ids == {2, 3, 99001}
    assert "vehicle.audi.tt" in actor_types
    assert "static.static" in actor_types
    assert "environment_object.static" in actor_types
    assert env_names == {"SM_ChainBarrierEnd_SM_0"}
    assert len(traffic_lights) == 1
    assert traffic_lights[0]["actor_id"] == 5
    assert traffic_lights[0]["state"] == "Red"
    assert traffic_lights[0]["stop_point_m"] == [12.0, 0.5, 0.0]
    assert traffic_lights[0]["lane_waypoints_m"] == [
        {
            "position_m": [12.0, 0.5, 0.0],
            "yaw_rad": 0.0,
        }
    ]
    debug = captured["bridge_context"]["actor_snapshot_debug"]
    assert debug["counts"]["total"] == 9
    assert debug["counts"]["kept"] == 3
    assert debug["counts"]["skipped_hero_id"] == 1
    assert debug["counts"]["skipped_filter"] == 3
    assert debug["counts"]["skipped_distance"] == 1
    assert debug["counts"]["skipped_off_corridor"] == 1
    assert debug["by_prefix"]["vehicle"]["seen"] == 2
    assert debug["by_prefix"]["vehicle"]["kept"] == 1
    assert debug["by_prefix"]["static"]["seen"] == 1
    assert debug["by_prefix"]["static"]["kept"] == 1
    assert debug["by_prefix"]["sensor"]["seen"] == 1
    assert debug["by_prefix"]["traffic"]["seen"] == 1
    env_bucket = debug["by_prefix"]["environment_object"]
    assert env_bucket["seen"] == 4
    assert env_bucket["kept"] == 1
    assert env_bucket["skipped_distance"] == 1
    assert env_bucket["skipped_off_corridor"] == 1
    assert env_bucket["skipped_filter"] == 1
    assert agent._recorder.recorded_steps[0][0] == 0
    assert agent._recorder.recorded_steps[0][1]["agent_runtime"]["actors_seen"] == 3
    assert agent._recorder.recorded_steps[0][1]["agent_runtime"]["traffic_lights_seen"] == 1
    assert agent._recorder.recorded_steps[0][1]["agent_runtime"]["actor_snapshot_debug"]["counts"]["kept"] == 3


def test_destroy_closes_recorder(monkeypatch):
    _install_agent_stubs(monkeypatch)
    module = _load_agent_module("interop_vad_agent_test_destroy")
    tmp_path = _workspace_tmp("interop_vad_agent_destroy")
    monkeypatch.setenv("FSD_SHELL_SAVE_PATH", str(tmp_path))
    monkeypatch.setattr(module, "Bench2DriveArtifactRecorder", _FakeRecorder)

    agent = module.InteropVadAgent("localhost", 30000, False)
    agent.setup("driver+teardown")
    agent.destroy()

    assert agent._recorder.closed is True
