import threading
import time

import pytest

from wut_control import Drone, _core


class RecordingBackend(_core.IDroneBackend):
    def __init__(self) -> None:
        super().__init__()
        self._connected = True
        self._telemetry = _core.TelemetryState()
        self._telemetry.battery_voltage = 4.0
        self._telemetry.sensors.imu_ok = True
        self._telemetry.sensors.flow_or_lighthouse_ok = True
        self._lidars = _core.LidarReadings()
        self._lock = threading.Lock()
        self.setpoints: list[tuple[float, float, float, float]] = []
        self.lidar_reads = 0
        self.telemetry_reads = 0
        self.takeoff_calls: list[tuple[float, float]] = []
        self.land_calls: list[float] = []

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
        self.takeoff_calls.append((target_height, velocity))

    def land(self, velocity: float = 0.2) -> None:
        self.land_calls.append(velocity)

    def get_telemetry(self) -> _core.TelemetryState:
        with self._lock:
            self.telemetry_reads += 1
        return self._telemetry

    def get_lidar_readings(self) -> _core.LidarReadings:
        with self._lock:
            self.lidar_reads += 1
        return self._lidars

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


def test_control_loop_starts_on_takeoff_and_stops_on_land():
    backend = RecordingBackend()
    drone = Drone(backend=backend)

    drone.takeoff(target_height=0.6, velocity=0.3)
    time.sleep(0.14)
    drone.land(velocity=0.2)

    count_after_land = len(backend.snapshot_setpoints())
    time.sleep(0.12)

    assert backend.takeoff_calls == [(pytest.approx(0.6), pytest.approx(0.3))]
    assert backend.land_calls == [pytest.approx(0.2)]
    assert count_after_land >= 2
    assert len(backend.snapshot_setpoints()) == count_after_land
    assert backend.lidar_reads >= count_after_land
    assert backend.telemetry_reads == 1

    vx, vy, yaw_rate, z = backend.snapshot_setpoints()[0]
    assert (vx, vy, yaw_rate, z) == pytest.approx((0.0, 0.0, 0.0, 0.6))


def test_set_velocity_and_stop_update_setpoints():
    backend = RecordingBackend()
    drone = Drone(backend=backend)

    with pytest.raises(RuntimeError, match="not airborne"):
        drone.set_velocity(0.2, 0.0)

    drone.takeoff(target_height=0.5)
    try:
        drone.set_velocity(0.3, -0.1, 0.0, 15.0)
        time.sleep(0.14)
        drone.stop()
        time.sleep(0.14)
    finally:
        drone.land()

    setpoints = backend.snapshot_setpoints()
    assert any(
        sp[0] == pytest.approx(0.3)
        and sp[1] == pytest.approx(-0.1)
        and sp[2] == pytest.approx(15.0)
        for sp in setpoints
    )
    assert setpoints[-1][:3] == pytest.approx((0.0, 0.0, 0.0))


def test_move_by_vector_moves_and_returns_to_hover():
    backend = RecordingBackend()
    drone = Drone(backend=backend)

    drone.takeoff(target_height=0.5)
    try:
        drone.move_by_vector(dx=0.06, dy=0.0, dz=0.0, velocity=0.4)
        time.sleep(0.1)
    finally:
        drone.land()

    setpoints = backend.snapshot_setpoints()
    assert any(sp[0] == pytest.approx(0.4) for sp in setpoints)
    assert setpoints[-1][:3] == pytest.approx((0.0, 0.0, 0.0))


def test_move_by_vector_can_be_interrupted_by_stop():
    backend = RecordingBackend()
    drone = Drone(backend=backend)

    drone.takeoff(target_height=0.5)
    try:
        started = time.monotonic()
        worker = threading.Thread(
            target=lambda: drone.move_by_vector(dx=2.0, dy=0.0, dz=0.0, velocity=0.2)
        )
        worker.start()
        time.sleep(0.1)
        drone.stop()
        worker.join(timeout=1.0)
        elapsed = time.monotonic() - started
    finally:
        drone.land()

    assert not worker.is_alive()
    assert elapsed < 1.0


def test_airborne_controller_destruction_does_not_deadlock():
    backend = RecordingBackend()
    drone = Drone(backend=backend)
    drone.takeoff(target_height=0.5)
    time.sleep(0.08)
    del drone
