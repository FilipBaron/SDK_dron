from __future__ import annotations

from unittest.mock import MagicMock

import pytest

from wut_control import _core


class FakeBackend(_core.IDroneBackend):
    def __init__(self) -> None:
        super().__init__()
        self._connected = False
        self._telemetry = _core.TelemetryState()

    def scan(
        self,
        start_channel: int = 0,
        end_channel: int = 125,
        address: int = 0xE7E7E7E7E7,
    ):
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

    def start_motors(self) -> None:
        pass

    def stop_motors(self) -> None:
        pass

    def go_to_position(
        self,
        x: float,
        y: float,
        z: float,
        yaw: float,
        velocity: float = 0.2,
    ) -> None:
        pass

    def move_by_vector(
        self,
        dx: float,
        dy: float,
        dz: float,
        yaw_rate: float,
        velocity: float = 0.2,
    ) -> None:
        pass

    def rotate(self, degrees: float, angular_velocity: float = 50.0) -> None:
        pass


@pytest.fixture
def make_telemetry():
    def _make_telemetry(
        *,
        battery_voltage: float = 4.0,
        imu_ok: bool = True,
        flow_or_lighthouse_ok: bool = True,
        multiranger_ok: bool = True,
    ) -> _core.TelemetryState:
        telemetry = _core.TelemetryState()
        telemetry.battery_voltage = battery_voltage
        telemetry.sensors.imu_ok = imu_ok
        telemetry.sensors.flow_or_lighthouse_ok = flow_or_lighthouse_ok
        telemetry.sensors.multiranger_ok = multiranger_ok
        return telemetry

    return _make_telemetry


@pytest.fixture
def mock_backend() -> FakeBackend:
    backend = FakeBackend()
    backend.scan = MagicMock(wraps=backend.scan)
    backend.connect = MagicMock(wraps=backend.connect)
    backend.disconnect = MagicMock(wraps=backend.disconnect)
    backend.is_connected = MagicMock(wraps=backend.is_connected)
    backend.get_telemetry = MagicMock(wraps=backend.get_telemetry)
    backend.takeoff = MagicMock(wraps=backend.takeoff)
    backend.land = MagicMock(wraps=backend.land)
    backend.start_motors = MagicMock(wraps=backend.start_motors)
    backend.stop_motors = MagicMock(wraps=backend.stop_motors)
    backend.emergency_stop = MagicMock(wraps=backend.emergency_stop)
    backend.stop_and_hover = MagicMock(wraps=backend.stop_and_hover)
    return backend
