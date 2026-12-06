import pytest
from conftest import make_telemetry

from wut_control import Drone, _core

TEST_URI = "radio://0/80/2M/E7E7E7E7E7"


def test_get_battery_level_returns_voltage(mock_backend):
    mock_backend.is_connected.return_value = True
    mock_backend.get_telemetry.return_value = make_telemetry(battery_voltage=3.85)

    drone = Drone(uri=TEST_URI, backend=mock_backend)

    assert drone.get_battery_level() == pytest.approx(3.85)
    mock_backend.get_telemetry.assert_called_once()


def test_get_battery_level_raises_when_disconnected(mock_backend):
    mock_backend.is_connected.return_value = False

    drone = Drone(uri=TEST_URI, backend=mock_backend)

    with pytest.raises(RuntimeError, match="not connected"):
        drone.get_battery_level()

    mock_backend.get_telemetry.assert_not_called()


def test_get_sensor_status_returns_all_flags(mock_backend):
    mock_backend.is_connected.return_value = True
    mock_backend.get_telemetry.return_value = make_telemetry(
        imu_ok=True,
        flow_or_lighthouse_ok=False,
        multiranger_ok=True,
    )

    drone = Drone(uri=TEST_URI, backend=mock_backend)

    assert drone.get_sensor_status() == {
        "imu_ok": True,
        "flow_or_lighthouse_ok": False,
        "multiranger_ok": True,
    }
    mock_backend.get_telemetry.assert_called_once()


def test_get_sensor_status_default_values(mock_backend):
    mock_backend.is_connected.return_value = True
    mock_backend.get_telemetry.return_value = _core.TelemetryState()

    drone = Drone(uri=TEST_URI, backend=mock_backend)

    assert drone.get_sensor_status() == {
        "imu_ok": False,
        "flow_or_lighthouse_ok": False,
        "multiranger_ok": False,
    }


def test_get_sensor_status_raises_when_disconnected(mock_backend):
    mock_backend.is_connected.return_value = False

    drone = Drone(uri=TEST_URI, backend=mock_backend)

    with pytest.raises(RuntimeError, match="not connected"):
        drone.get_sensor_status()

    mock_backend.get_telemetry.assert_not_called()


def test_is_ready_to_fly_false_when_disconnected(mock_backend):
    mock_backend.is_connected.return_value = False

    drone = Drone(uri=TEST_URI, backend=mock_backend)

    assert drone.is_ready_to_fly() is False
    mock_backend.get_telemetry.assert_not_called()


@pytest.mark.parametrize(
    ("battery_voltage", "imu_ok", "flow_ok", "multiranger_ok", "expected"),
    [
        (4.1, True, True, True, True),
        (3.5, True, True, True, True),  # dokładnie na progu kMinFlightBatteryV
        (3.8, True, True, False, True),  # multiranger nie jest wymagany do startu
        (3.49, True, True, True, False),  # poniżej progu baterii
        (0.0, True, True, True, False),
        (4.0, False, True, True, False),  # brak IMU
        (4.0, True, False, True, False),  # brak Flow/Lighthouse
        (3.2, False, False, False, False),
    ],
)
def test_is_ready_to_fly_evaluates_telemetry(
    mock_backend,
    battery_voltage,
    imu_ok,
    flow_ok,
    multiranger_ok,
    expected,
):
    mock_backend.is_connected.return_value = True
    mock_backend.get_telemetry.return_value = make_telemetry(
        battery_voltage=battery_voltage,
        imu_ok=imu_ok,
        flow_or_lighthouse_ok=flow_ok,
        multiranger_ok=multiranger_ok,
    )

    drone = Drone(uri=TEST_URI, backend=mock_backend)

    assert drone.is_ready_to_fly() is expected
    mock_backend.get_telemetry.assert_called_once()


def test_health_check_when_disconnected(mock_backend):
    mock_backend.is_connected.return_value = False

    drone = Drone(uri=TEST_URI, backend=mock_backend)

    assert drone.health_check() == {
        "connected": False,
        "battery": 0.0,
        "sensors": {
            "imu_ok": False,
            "flow_or_lighthouse_ok": False,
            "multiranger_ok": False,
        },
        "ready_to_fly": False,
    }
    mock_backend.get_telemetry.assert_not_called()


def test_health_check_when_connected_and_ready(mock_backend):
    mock_backend.is_connected.return_value = True
    mock_backend.get_telemetry.return_value = make_telemetry(
        battery_voltage=3.95,
        imu_ok=True,
        flow_or_lighthouse_ok=True,
        multiranger_ok=True,
    )

    drone = Drone(uri=TEST_URI, backend=mock_backend)
    health = drone.health_check()

    assert health["connected"] is True
    assert health["battery"] == pytest.approx(3.95)
    assert health["sensors"] == {
        "imu_ok": True,
        "flow_or_lighthouse_ok": True,
        "multiranger_ok": True,
    }
    assert health["ready_to_fly"] is True


def test_health_check_when_connected_but_not_ready(mock_backend):
    mock_backend.is_connected.return_value = True
    mock_backend.get_telemetry.return_value = make_telemetry(
        battery_voltage=3.2,
        imu_ok=True,
        flow_or_lighthouse_ok=False,
        multiranger_ok=False,
    )

    drone = Drone(uri=TEST_URI, backend=mock_backend)
    health = drone.health_check()

    assert health["connected"] is True
    assert health["battery"] == pytest.approx(3.2)
    assert health["sensors"] == {
        "imu_ok": True,
        "flow_or_lighthouse_ok": False,
        "multiranger_ok": False,
    }
    assert health["ready_to_fly"] is False
