import pytest

from wut_control import Drone

TEST_URI = "radio://0/80/2M/E7E7E7E7E7"


def test_takeoff_with_default_parameters(mock_backend, make_telemetry):
    mock_backend.is_connected.return_value = True
    mock_backend.get_telemetry.return_value = make_telemetry()

    drone = Drone(uri=TEST_URI, backend=mock_backend)
    drone.takeoff()

    mock_backend.takeoff.assert_called_once_with(pytest.approx(0.5), pytest.approx(0.2))


def test_takeoff_with_custom_parameters(mock_backend, make_telemetry):
    mock_backend.is_connected.return_value = True
    mock_backend.get_telemetry.return_value = make_telemetry()

    drone = Drone(uri=TEST_URI, backend=mock_backend)
    drone.takeoff(target_height=0.8, velocity=0.35)

    mock_backend.takeoff.assert_called_once_with(pytest.approx(0.8), pytest.approx(0.35))


def test_takeoff_raises_when_disconnected(mock_backend):
    mock_backend.is_connected.return_value = False

    drone = Drone(uri=TEST_URI, backend=mock_backend)

    with pytest.raises(RuntimeError, match="not ready to fly"):
        drone.takeoff(target_height=0.5, velocity=0.2)

    mock_backend.takeoff.assert_not_called()


@pytest.mark.parametrize(
    ("battery_voltage", "imu_ok", "flow_ok"),
    [
        (3.4, True, True),
        (4.0, False, True),
        (4.0, True, False),
    ],
)
def test_takeoff_raises_when_not_ready_to_fly(
    mock_backend,
    make_telemetry,
    battery_voltage,
    imu_ok,
    flow_ok,
):
    mock_backend.is_connected.return_value = True
    mock_backend.get_telemetry.return_value = make_telemetry(
        battery_voltage=battery_voltage,
        imu_ok=imu_ok,
        flow_or_lighthouse_ok=flow_ok,
    )

    drone = Drone(uri=TEST_URI, backend=mock_backend)

    with pytest.raises(RuntimeError, match="not ready to fly"):
        drone.takeoff()

    mock_backend.takeoff.assert_not_called()


def test_takeoff_propagates_backend_error(mock_backend, make_telemetry):
    mock_backend.is_connected.return_value = True
    mock_backend.get_telemetry.return_value = make_telemetry()
    mock_backend.takeoff.side_effect = ValueError("target_height must be greater than 0")

    drone = Drone(uri=TEST_URI, backend=mock_backend)

    with pytest.raises(ValueError, match="target_height"):
        drone.takeoff(target_height=-0.5)


def test_land_with_default_velocity(mock_backend):
    mock_backend.is_connected.return_value = True

    drone = Drone(uri=TEST_URI, backend=mock_backend)
    drone.land()

    mock_backend.land.assert_called_once_with(pytest.approx(0.2))


def test_land_with_custom_velocity(mock_backend):
    mock_backend.is_connected.return_value = True

    drone = Drone(uri=TEST_URI, backend=mock_backend)
    drone.land(velocity=0.15)

    mock_backend.land.assert_called_once_with(pytest.approx(0.15))


def test_land_allowed_even_when_battery_low(mock_backend, make_telemetry):
    mock_backend.is_connected.return_value = True
    mock_backend.get_telemetry.return_value = make_telemetry(battery_voltage=3.1)

    drone = Drone(uri=TEST_URI, backend=mock_backend)
    drone.land(velocity=0.25)

    mock_backend.land.assert_called_once_with(pytest.approx(0.25))


def test_land_propagates_backend_error(mock_backend):
    mock_backend.is_connected.return_value = True
    mock_backend.land.side_effect = RuntimeError("Drone connection lost")

    drone = Drone(uri=TEST_URI, backend=mock_backend)

    with pytest.raises(RuntimeError, match="connection lost"):
        drone.land()


def test_takeoff_then_land_sequence(mock_backend, make_telemetry):
    events: list[tuple] = []
    mock_backend.is_connected.return_value = True
    mock_backend.get_telemetry.return_value = make_telemetry()
    mock_backend.takeoff.side_effect = lambda h, v: events.append(
        ("takeoff", round(h, 2), round(v, 2))
    )
    mock_backend.land.side_effect = lambda v: events.append(("land", round(v, 2)))

    drone = Drone(uri=TEST_URI, backend=mock_backend)
    drone.takeoff(target_height=0.4, velocity=0.2)
    drone.land(velocity=0.2)

    assert events == [
        ("takeoff", 0.4, 0.2),
        ("land", 0.2),
    ]
