import math
import threading
import time

import pytest

from wut_control import Drone, _core


def make_lidars(
    front: float = math.inf,
    back: float = math.inf,
    left: float = math.inf,
    right: float = math.inf,
    up: float = math.inf,
    down: float = 0.5,
    updated_ms: int = 1000,
) -> _core.LidarReadings:
    lidars = _core.LidarReadings()
    lidars.front = front
    lidars.back = back
    lidars.left = left
    lidars.right = right
    lidars.up = up
    lidars.down = down
    lidars.updated_ms = updated_ms
    return lidars


def make_cmd(
    vx: float = 0.0,
    vy: float = 0.0,
    vz: float = 0.0,
    yaw_rate: float = 0.0,
) -> _core.VelocityCommand:
    cmd = _core.VelocityCommand()
    cmd.vx = vx
    cmd.vy = vy
    cmd.vz = vz
    cmd.yaw_rate = yaw_rate
    return cmd


def test_open_space_and_missing_sensors_pass_through():
    safety = _core.SafetyLayer()

    out = safety.filter_command(
        make_cmd(vx=0.4, vy=-0.2, vz=0.1, yaw_rate=20.0),
        make_lidars(),
        _core.FlightMode.MOVING,
        0.05,
        1050,
    )
    assert (out.vx, out.vy, out.vz, out.yaw_rate) == pytest.approx((0.4, -0.2, 0.1, 20.0))
    assert safety.status().active is False

    out_nan = safety.filter_command(
        make_cmd(vx=0.3, vy=0.2),
        _core.LidarReadings(),
        _core.FlightMode.MOVING,
        0.05,
        1100,
    )
    assert (out_nan.vx, out_nan.vy) == pytest.approx((0.3, 0.2))
    assert safety.status().active is False


def test_warning_zone_smoothly_scales_velocity_toward_obstacle():
    cfg = _core.SafetyConfig()
    cfg.warn_distance_m = 0.60
    cfg.stop_distance_m = 0.30
    cfg.repulsion_distance_m = 0.20
    cfg.max_accel_mps2 = 0.0
    safety = _core.SafetyLayer(cfg)

    out = safety.filter_command(
        make_cmd(vx=0.4, vy=0.3),
        make_lidars(front=0.45),
        _core.FlightMode.MOVING,
        0.05,
        1050,
    )
    assert out.vx == pytest.approx(0.2)
    assert out.vy == pytest.approx(0.3)
    assert safety.status().active is True
    assert safety.status().front_blocked is False


def test_stop_zone_blocks_wall_axis_while_allowing_lateral_sliding():
    cfg = _core.SafetyConfig()
    cfg.max_accel_mps2 = 0.0
    safety = _core.SafetyLayer(cfg)

    out = safety.filter_command(
        make_cmd(vx=0.5, vy=0.35),
        make_lidars(front=0.30),
        _core.FlightMode.MOVING,
        0.05,
        1050,
    )
    assert out.vx == pytest.approx(0.0)
    assert out.vy == pytest.approx(0.35)
    assert safety.status().front_blocked is True
    assert safety.status().left_blocked is False


def test_repulsion_in_hover_ramps_smoothly_away_from_approaching_obstacle():
    cfg = _core.SafetyConfig()
    cfg.repulsion_distance_m = 0.25
    cfg.max_repulsion_velocity_mps = 0.25
    cfg.max_accel_mps2 = 1.5
    safety = _core.SafetyLayer(cfg)

    safety.filter_command(make_cmd(), make_lidars(front=1.0), _core.FlightMode.HOVER, 0.05, 1000)

    outputs = []
    for tick in range(4):
        cmd = safety.filter_command(
            make_cmd(),
            make_lidars(front=0.125, updated_ms=1050 + tick * 50),
            _core.FlightMode.HOVER,
            0.05,
            1050 + tick * 50,
        )
        outputs.append(cmd.vx)

    assert outputs[-1] == pytest.approx(-0.125)
    for prev, curr in zip(outputs, outputs[1:]):
        assert abs(curr - prev) <= 0.075 + 1e-5


def test_narrow_corridor_centers_drone_without_oscillating():
    cfg = _core.SafetyConfig()
    cfg.repulsion_distance_m = 0.25
    cfg.max_repulsion_velocity_mps = 0.25
    cfg.max_accel_mps2 = 0.0
    safety = _core.SafetyLayer(cfg)

    out_center = safety.filter_command(
        make_cmd(vx=0.2, vy=0.0),
        make_lidars(left=0.15, right=0.15),
        _core.FlightMode.MOVING,
        0.05,
        1050,
    )
    assert out_center.vx == pytest.approx(0.2)
    assert out_center.vy == pytest.approx(0.0)
    assert safety.status().left_blocked is True
    assert safety.status().right_blocked is True

    safety.reset()
    out_asym = safety.filter_command(
        make_cmd(vx=0.2, vy=0.0),
        make_lidars(left=0.10, right=0.20),
        _core.FlightMode.MOVING,
        0.05,
        1050,
    )
    assert out_asym.vy == pytest.approx(-0.10)


def test_median_filter_rejects_single_sample_spike():
    cfg = _core.SafetyConfig()
    cfg.max_accel_mps2 = 0.0
    safety = _core.SafetyLayer(cfg)

    safety.filter_command(
        make_cmd(vx=0.4), make_lidars(front=1.5), _core.FlightMode.MOVING, 0.05, 1000
    )
    safety.filter_command(
        make_cmd(vx=0.4), make_lidars(front=1.5), _core.FlightMode.MOVING, 0.05, 1050
    )

    out = safety.filter_command(
        make_cmd(vx=0.4),
        make_lidars(front=0.10, updated_ms=1100),
        _core.FlightMode.MOVING,
        0.05,
        1100,
    )
    assert out.vx == pytest.approx(0.4)
    assert safety.status().front_blocked is False
    assert safety.status().filtered_lidars.front == pytest.approx(1.5)


def test_stale_lidar_data_forces_hover():
    cfg = _core.SafetyConfig()
    cfg.max_lidar_age_ms = 500
    safety = _core.SafetyLayer(cfg)

    out = safety.filter_command(
        make_cmd(vx=0.4, vy=0.2, vz=0.1, yaw_rate=10.0),
        make_lidars(front=2.0, updated_ms=1000),
        _core.FlightMode.MOVING,
        0.05,
        1600,
    )
    assert (out.vx, out.vy, out.vz, out.yaw_rate) == pytest.approx((0.0, 0.0, 0.0, 0.0))
    assert safety.status().stale_lidar_data is True
    assert safety.status().active is True


def test_vertical_ceiling_and_landing_floor_handling():
    cfg = _core.SafetyConfig()
    cfg.min_ceiling_clearance_m = 0.30
    cfg.min_floor_clearance_m = 0.25
    cfg.max_accel_mps2 = 0.0
    safety = _core.SafetyLayer(cfg)

    out_up = safety.filter_command(
        make_cmd(vz=0.3),
        make_lidars(up=0.28, down=0.8),
        _core.FlightMode.MOVING,
        0.05,
        1050,
    )
    assert out_up.vz == pytest.approx(0.0)
    assert safety.status().up_blocked is True

    safety.reset()
    out_down_moving = safety.filter_command(
        make_cmd(vz=-0.3),
        make_lidars(up=2.0, down=0.20),
        _core.FlightMode.MOVING,
        0.05,
        1050,
    )
    assert out_down_moving.vz == pytest.approx(0.0)
    assert safety.status().down_blocked is True

    safety.reset()
    out_down_landing = safety.filter_command(
        make_cmd(vz=-0.2),
        make_lidars(up=2.0, down=0.10),
        _core.FlightMode.LANDING,
        0.05,
        1050,
    )
    assert out_down_landing.vz == pytest.approx(-0.2)
    assert safety.status().down_blocked is False


def test_takeoff_blocked_when_ceiling_too_low():
    safety = _core.SafetyLayer()

    with pytest.raises(RuntimeError, match="obstacle detected above"):
        safety.check_takeoff(0.5, make_lidars(up=0.7))

    safety.check_takeoff(0.5, make_lidars(up=1.2))
    safety.check_takeoff(0.5, _core.LidarReadings())


def test_config_validation_and_disable():
    bad = _core.SafetyConfig()
    bad.warn_distance_m = 0.30
    bad.stop_distance_m = 0.50
    with pytest.raises(ValueError, match="stop_distance_m"):
        _core.SafetyLayer(bad)

    disabled = _core.SafetyConfig()
    disabled.enabled = False
    safety = _core.SafetyLayer(disabled)
    out = safety.filter_command(
        make_cmd(vx=0.5),
        make_lidars(front=0.05),
        _core.FlightMode.MOVING,
        0.05,
        1050,
    )
    assert out.vx == pytest.approx(0.5)
    assert safety.status().active is False


class SafetyTestBackend(_core.IDroneBackend):
    def __init__(self) -> None:
        super().__init__()
        self._connected = True
        self._telemetry = _core.TelemetryState()
        self._telemetry.battery_voltage = 4.0
        self._telemetry.sensors.imu_ok = True
        self._telemetry.sensors.flow_or_lighthouse_ok = True
        self._telemetry.sensors.multiranger_ok = False
        self._lock = threading.Lock()
        self._lidars = make_lidars(updated_ms=0)
        self.setpoints: list[tuple[float, float, float, float]] = []

    def scan(self, start_channel: int = 0, end_channel: int = 125, address: int = 0xE7E7E7E7E7):
        return []

    def connect(self, uri: str = "", timeout_ms: int = 10000) -> None:
        self._connected = True

    def disconnect(self) -> None:
        self._connected = False

    def is_connected(self) -> bool:
        return self._connected

    def emergency_stop(self) -> None:
        pass

    def stop_and_hover(self) -> None:
        pass

    def takeoff(self, target_height: float, velocity: float = 0.2) -> None:
        pass

    def land(self, velocity: float = 0.2) -> None:
        pass

    def get_telemetry(self) -> _core.TelemetryState:
        return self._telemetry

    def get_lidar_readings(self) -> _core.LidarReadings:
        with self._lock:
            return self._lidars

    def set_lidars(self, lidars: _core.LidarReadings) -> None:
        with self._lock:
            self._lidars = lidars

    def send_hover_setpoint(self, vx: float, vy: float, yaw_rate: float, z: float) -> None:
        with self._lock:
            self.setpoints.append((vx, vy, yaw_rate, z))

    def start_motors(self) -> None:
        pass

    def stop_motors(self) -> None:
        pass

    def snapshot_setpoints(self) -> list[tuple[float, float, float, float]]:
        with self._lock:
            return list(self.setpoints)


def test_drone_controller_integrates_safety_layer_and_python_api():
    backend = SafetyTestBackend()
    drone = Drone(backend=backend)

    with pytest.raises(ValueError, match="Unknown safety config"):
        drone.set_safety_config(nonexistent_flag=True)

    drone.set_safety_config(require_multiranger=True)
    assert drone.is_ready_to_fly() is False
    backend._telemetry.sensors.multiranger_ok = True
    assert drone.is_ready_to_fly() is True

    backend.set_lidars(make_lidars(up=0.4, updated_ms=0))
    with pytest.raises(RuntimeError, match="obstacle detected above"):
        drone.takeoff(target_height=0.5)

    backend.set_lidars(make_lidars(front=2.0, up=2.0, updated_ms=0))
    drone.set_safety_config(max_accel_mps2=0.0)
    drone.takeoff(target_height=0.5)
    try:
        drone.set_velocity(0.4, 0.25)
        time.sleep(0.12)
        backend.set_lidars(make_lidars(front=0.30, up=2.0, updated_ms=0))
        time.sleep(0.22)
        status = drone.get_safety_status()
    finally:
        drone.land()

    assert status["active"] is True
    assert status["blocked"]["front"] is True
    assert status["last_safe_command"]["vx"] == pytest.approx(0.0)
    assert status["last_safe_command"]["vy"] == pytest.approx(0.25)

    setpoints = backend.snapshot_setpoints()
    assert setpoints[-1][0] == pytest.approx(0.0)
    assert setpoints[-1][1] == pytest.approx(0.25)
