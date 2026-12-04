from unittest.mock import MagicMock

import pytest

from wut_control import Drone, _core


class FakeBackend(_core.IDroneBackend):
    def __init__(self) -> None:
        super().__init__()
        self._connected = False
        self._telemetry = _core.TelemetryState()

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

    def start_motors(self) -> None:
        pass

    def stop_motors(self) -> None:
        pass


def make_mock_backend() -> FakeBackend:
    backend = FakeBackend()
    backend.scan = MagicMock(wraps=backend.scan)
    backend.connect = MagicMock(wraps=backend.connect)
    backend.disconnect = MagicMock(wraps=backend.disconnect)
    backend.is_connected = MagicMock(wraps=backend.is_connected)
    backend.get_telemetry = MagicMock(wraps=backend.get_telemetry)
    return backend


def test_scan_for_devices(monkeypatch):
    fake_device = _core.DroneInfo()
    fake_device.uri = "radio://0/80/2M/E7E7E7E7E7"
    fake_device.channel = 80
    fake_device.address = 0xE7E7E7E7E7

    mock_scan = MagicMock(return_value=[fake_device])
    monkeypatch.setattr(_core.DroneController, "scan_for_devices", mock_scan)

    devices = Drone.scan_for_devices(start_channel=0, end_channel=125, address=0xE7E7E7E7E7)

    assert devices == ["radio://0/80/2M/E7E7E7E7E7"]
    mock_scan.assert_called_once_with(0, 125, 0xE7E7E7E7E7)


def test_connect_and_disconnect():
    mock_backend = make_mock_backend()
    mock_backend.is_connected.side_effect = [False, True, False]

    drone = Drone(uri="radio://0/80/2M/E7E7E7E7E7", backend=mock_backend)
    assert drone.is_connected() is False

    drone.connect(timeout=1.0)
    assert drone.is_connected() is True
    mock_backend.connect.assert_called_once_with("radio://0/80/2M/E7E7E7E7E7", 1000)

    drone.disconnect()
    assert drone.is_connected() is False
    mock_backend.disconnect.assert_called_once()


def test_connect_auto_scan_when_no_uri():
    mock_backend = make_mock_backend()

    drone = Drone(backend=mock_backend)
    drone.connect(timeout=1.0)

    mock_backend.scan.assert_not_called()
    mock_backend.connect.assert_called_once_with("", 1000)


def test_connect_timeout():
    mock_backend = make_mock_backend()
    mock_backend.connect.side_effect = RuntimeError("Radio link timeout")

    drone = Drone(uri="radio://0/80/2M/E7E7E7E7E7", backend=mock_backend)

    with pytest.raises(TimeoutError):
        drone.connect(timeout=0.25)