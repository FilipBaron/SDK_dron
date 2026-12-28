from __future__ import annotations

from . import _core


class Drone:
    """
    Main interface of the wut-control SDK for autonomous drone control.
    Provides flight control, sensor readings, and camera feed access from a single class.
    """

    def __init__(
        self,
        uri: str | None = None,
        backend: _core.IDroneBackend | None = None,
    ) -> None:
        self._uri = uri
        self._controller = (
            _core.DroneController(backend)
            if backend is not None
            else _core.DroneController.create_default()
        )

    def __enter__(self) -> Drone:
        self.connect()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        if self.is_connected():
            try:
                self.disconnect()
            except Exception:
                pass

    @staticmethod
    def _sensors_to_dict(sensors: _core.SensorStatus) -> dict[str, bool]:
        return {
            "imu_ok": sensors.imu_ok,
            "flow_or_lighthouse_ok": sensors.flow_or_lighthouse_ok,
            "multiranger_ok": sensors.multiranger_ok,
        }

    @staticmethod
    def scan_for_devices(
        start_channel: int = 0,
        end_channel: int = 125,
        address: int = 0xE7E7E7E7E7,
    ) -> list[str]:
        """
        Scans the environment for available drones.
        Returns a list of found interfaces/URIs (e.g., 'radio://0/80/2M/E7E7E7E7E7').
        """
        found = _core.DroneController.scan_for_devices(start_channel, end_channel, address)
        return [device.uri for device in found]

    def connect(self, uri: str | None = None, timeout: float = 10.0) -> None:
        """Establishes a connection with the drone within the given timeout."""
        if timeout <= 0:
            raise ValueError("timeout must be greater than 0")

        target_uri = uri if uri is not None else (self._uri or "")
        timeout_ms = int(timeout * 1000)

        try:
            self._controller.connect(target_uri, timeout_ms)
        except RuntimeError as exc:
            raise TimeoutError(str(exc)) from exc

        if target_uri:
            self._uri = target_uri

    def disconnect(self) -> None:
        """Safely terminates the connection with the drone."""
        self._controller.disconnect()

    def is_connected(self) -> bool:
        """Returns the current connection status."""
        return self._controller.is_connected()

    def connection(self) -> _core.IDroneBackend:
        """Direct access to the underlying backend (e.g. for swarm logic)."""
        return self._controller.backend

    def get_battery_level(self) -> float:
        """Returns the current battery voltage in volts."""
        return self._controller.get_telemetry().battery_voltage

    def get_sensor_status(self) -> dict[str, bool]:
        """Returns the operational status of individual sensors (e.g., IMU, lidar)."""
        return self._sensors_to_dict(self._controller.get_telemetry().sensors)

    def is_ready_to_fly(self) -> bool:
        """
        Evaluates if the drone is ready for takeoff.
        Checks connection status, battery levels, and sensor health.
        """
        return self._controller.is_ready_to_fly()

    def health_check(self) -> dict:
        """Aggregates full telemetry and system health parameters."""
        status = self._controller.health_check()
        return {
            "connected": status.connected,
            "battery": status.battery_voltage,
            "sensors": self._sensors_to_dict(status.sensors),
            "ready_to_fly": status.ready_to_fly,
        }

    def start_motors(self) -> None:
        """Spins up the motors to idle speed without taking off."""
        self._controller.start_motors()

    def stop_motors(self) -> None:
        """Stops the motors gracefully."""
        self._controller.stop_motors()

    def emergency_stop(self) -> None:
        """
        EMERGENCY KILL SWITCH.
        Immediately cuts all power to the motors. The drone will fall.
        """
        self._controller.emergency_stop()

    def stop(self) -> None:
        """
        Halts all current movement commands and forces the drone to hover in place.
        """
        self._controller.stop_and_hover()

    def takeoff(self, target_height: float = 0.5, velocity: float = 0.2) -> None:
        """Sends the takeoff command and ascends to the specified target height."""
        self._controller.takeoff(target_height, velocity)

    def land(self, velocity: float = 0.2) -> None:
        """Sends the safe landing command."""
        self._controller.land(velocity)

    def get_lidar_distances(self) -> dict[str, float]:
        """Returns the current distances measured by the lidars in meters."""
        lidars = self._controller.get_lidar_readings()
        return {
            "front": lidars.front,
            "back": lidars.back,
            "left": lidars.left,
            "right": lidars.right,
            "up": lidars.up,
            "down": lidars.down,
        }

    def set_altitude(self, target_height: float, velocity: float = 0.2):
        """Ascends or descends to the specified altitude."""
        pass

    def go_to_position(self, x: float, y: float, z: float, velocity: float = 0.2):
        """
        Moves the drone to a specific (X, Y, Z) coordinate in the current coordinate system,
        without needing to calculate relative distances.
        """
        pass

    def go_forward(self, distance: float, velocity: float = 0.2):
        """Flies forward by the specified distance in meters."""
        pass

    def go_backward(self, distance: float, velocity: float = 0.2):
        """Flies backward by the specified distance in meters."""
        pass

    def go_left(self, distance: float, velocity: float = 0.2):
        """Flies left by the specified distance in meters."""
        pass

    def go_right(self, distance: float, velocity: float = 0.2):
        """Flies right by the specified distance in meters."""
        pass

    def get_camera_frame(self):
        """Provides the current video frame from the camera stream."""
        pass

    def get_estimated_position(self) -> tuple[float, float, float]:
        """Returns the estimated position of the drone (X, Y, Z)."""
        pass
