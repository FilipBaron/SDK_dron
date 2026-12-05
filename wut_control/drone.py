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

    def set_velocity(
        self,
        vx: float,
        vy: float,
        vz: float = 0.0,
        yaw_rate: float = 0.0,
    ) -> None:
        """Sets continuous body-frame velocity in m/s and yaw rate in deg/s."""
        self._controller.set_velocity(vx, vy, vz, yaw_rate)

    def move_by_vector(
        self,
        dx: float,
        dy: float,
        dz: float = 0.0,
        dyaw: float = 0.0,
        velocity: float = 0.2,
    ) -> None:
        """Moves relative to the drone body frame by (dx, dy, dz) meters and dyaw degrees."""
        self._controller.move_by_vector(dx, dy, dz, dyaw, velocity)

    def rotate(self, degrees: float, angular_velocity: float = 50.0) -> None:
        """Rotates the drone in place by the given angle in degrees."""
        self._controller.rotate(degrees, angular_velocity)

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

    def get_safety_config(self) -> dict[str, object]:
        """Returns the active obstacle-avoidance safety layer configuration."""
        cfg = self._controller.safety_config()
        return {
            "enabled": cfg.enabled,
            "warn_distance_m": cfg.warn_distance_m,
            "stop_distance_m": cfg.stop_distance_m,
            "repulsion_distance_m": cfg.repulsion_distance_m,
            "max_repulsion_velocity_mps": cfg.max_repulsion_velocity_mps,
            "max_accel_mps2": cfg.max_accel_mps2,
            "min_ceiling_clearance_m": cfg.min_ceiling_clearance_m,
            "min_floor_clearance_m": cfg.min_floor_clearance_m,
            "max_lidar_age_ms": cfg.max_lidar_age_ms,
            "require_multiranger": cfg.require_multiranger,
        }

    def set_safety_config(self, **kwargs: object) -> None:
        """Updates one or more parameters of the safety layer configuration."""
        cfg = self._controller.safety_config()
        for key, value in kwargs.items():
            if not hasattr(cfg, key):
                raise ValueError(f"Unknown safety config parameter: '{key}'")
            setattr(cfg, key, value)
        self._controller.set_safety_config(cfg)

    def get_safety_status(self) -> dict[str, object]:
        """Returns the latest safety layer state and obstacle intervention flags."""
        status = self._controller.safety_status()
        lidars = status.filtered_lidars
        cmd = status.last_safe_command
        return {
            "active": status.active,
            "stale_lidar_data": status.stale_lidar_data,
            "blocked": {
                "front": status.front_blocked,
                "back": status.back_blocked,
                "left": status.left_blocked,
                "right": status.right_blocked,
                "up": status.up_blocked,
                "down": status.down_blocked,
            },
            "filtered_lidars": {
                "front": lidars.front,
                "back": lidars.back,
                "left": lidars.left,
                "right": lidars.right,
                "up": lidars.up,
                "down": lidars.down,
            },
            "last_safe_command": {
                "vx": cmd.vx,
                "vy": cmd.vy,
                "vz": cmd.vz,
                "yaw_rate": cmd.yaw_rate,
            },
        }