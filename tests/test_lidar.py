import math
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


class FastLidarBackend(FakeBackend):
    def __init__(self) -> None:
        super().__init__()
        self._lidars = _core.LidarReadings()

    def get_lidar_readings(self) -> _core.LidarReadings:
        return self._lidars


def make_mock_backend() -> FakeBackend:
    backend = FakeBackend()
    backend.is_connected = MagicMock(wraps=backend.is_connected)
    backend.get_telemetry = MagicMock(wraps=backend.get_telemetry)
    return backend


def test_get_lidar_distances_returns_all_directions():
    telemetry = _core.TelemetryState()
    telemetry.lidars.front = 1.25
    telemetry.lidars.back = 2.5
    telemetry.lidars.left = 0.75
    telemetry.lidars.right = 1.0
    telemetry.lidars.up = 3.0
    telemetry.lidars.down = 0.4
    telemetry.lidars.updated_ms = 12345

    mock_backend = make_mock_backend()
    mock_backend.is_connected.return_value = True
    mock_backend.get_telemetry.return_value = telemetry

    drone = Drone(uri="radio://0/80/2M/E7E7E7E7E7", backend=mock_backend)
    distances = drone.get_lidar_distances()

    assert distances == pytest.approx(
        {
            "front": 1.25,
            "back": 2.5,
            "left": 0.75,
            "right": 1.0,
            "up": 3.0,
            "down": 0.4,
        }
    )
    mock_backend.get_telemetry.assert_called_once()


def test_get_lidar_distances_uses_fast_path_without_full_telemetry():
    backend = FastLidarBackend()
    backend._connected = True
    backend._lidars.front = 0.8
    backend._lidars.updated_ms = 999
    backend.get_telemetry = MagicMock(wraps=backend.get_telemetry)
    backend.get_lidar_readings = MagicMock(wraps=backend.get_lidar_readings)

    drone = Drone(uri="radio://0/80/2M/E7E7E7E7E7", backend=backend)
    distances = drone.get_lidar_distances()

    assert distances["front"] == pytest.approx(0.8)
    assert math.isnan(distances["back"])
    backend.get_lidar_readings.assert_called_once()
    backend.get_telemetry.assert_not_called()


def test_get_lidar_distances_raises_when_disconnected():
    mock_backend = make_mock_backend()
    mock_backend.is_connected.return_value = False

    drone = Drone(uri="radio://0/80/2M/E7E7E7E7E7", backend=mock_backend)

    with pytest.raises(RuntimeError, match="not connected"):
        drone.get_lidar_distances()

    mock_backend.get_telemetry.assert_not_called()


def test_get_lidar_distances_default_values_are_nan():
    mock_backend = make_mock_backend()
    mock_backend.is_connected.return_value = True
    mock_backend.get_telemetry.return_value = _core.TelemetryState()

    drone = Drone(uri="radio://0/80/2M/E7E7E7E7E7", backend=mock_backend)
    distances = drone.get_lidar_distances()

    assert set(distances.keys()) == {"front", "back", "left", "right", "up", "down"}
    for direction, value in distances.items():
        assert math.isnan(value), f"Expected NaN for {direction}, got {value}"
        assert _core.LidarReadings.has_reading(value) is False

    assert _core.LidarReadings().updated_ms == 0
    assert _core.LidarReadings.has_reading(0.5) is True
    assert _core.LidarReadings.has_reading(math.inf) is True