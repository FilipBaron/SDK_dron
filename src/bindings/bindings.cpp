#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "core/drone_controller.hpp"
#include "core/safety_layer.hpp"
#include "hal/crazyflie/backend.hpp"
#include "hal/i_drone_backend.hpp"
#include "hal/types.hpp"

namespace py = pybind11;
using namespace wut_control::hal;
using wut_control::core::DroneController;
using wut_control::core::FlightMode;
using wut_control::core::HealthStatus;
using wut_control::core::SafetyConfig;
using wut_control::core::SafetyLayer;
using wut_control::core::SafetyStatus;

namespace {

struct GilReleasingDeleter {
    void operator()(DroneController* ptr) const noexcept {
        if (Py_IsInitialized() != 0 && PyGILState_Check() != 0) {
            py::gil_scoped_release release;
            delete ptr;
        } else {
            delete ptr;
        }
    }
};

using DroneControllerPtr = std::unique_ptr<DroneController, GilReleasingDeleter>;

class PyIDroneBackend : public IDroneBackend {
public:
    using IDroneBackend::IDroneBackend;

    std::vector<DroneInfo> scan(uint8_t start_channel, uint8_t end_channel,
                                uint64_t address) override {
        PYBIND11_OVERRIDE_PURE(std::vector<DroneInfo>, IDroneBackend, scan, start_channel,
                               end_channel, address);
    }

    void connect(const std::string& uri, uint32_t timeout_ms) override {
        PYBIND11_OVERRIDE_PURE(void, IDroneBackend, connect, uri, timeout_ms);
    }

    void disconnect() override {
        PYBIND11_OVERRIDE_PURE(void, IDroneBackend, disconnect);
    }

    bool isConnected() const override {
        PYBIND11_OVERRIDE_PURE_NAME(bool, IDroneBackend, "is_connected", isConnected);
    }

    void emergencyStop() override {
        PYBIND11_OVERRIDE_PURE_NAME(void, IDroneBackend, "emergency_stop", emergencyStop);
    }

    void stopAndHover() override {
        PYBIND11_OVERRIDE_PURE_NAME(void, IDroneBackend, "stop_and_hover", stopAndHover);
    }

    void takeoff(float target_height, float velocity) override {
        PYBIND11_OVERRIDE_PURE(void, IDroneBackend, takeoff, target_height, velocity);
    }

    void land(float velocity) override {
        PYBIND11_OVERRIDE_PURE(void, IDroneBackend, land, velocity);
    }

    TelemetryState getTelemetry() const override {
        PYBIND11_OVERRIDE_PURE_NAME(TelemetryState, IDroneBackend, "get_telemetry", getTelemetry);
    }

    LidarReadings getLidarReadings() const override {
        PYBIND11_OVERRIDE_NAME(LidarReadings, IDroneBackend, "get_lidar_readings",
                               getLidarReadings);
    }

    void startMotors() override {
        PYBIND11_OVERRIDE_PURE_NAME(void, IDroneBackend, "start_motors", startMotors);
    }

    void stopMotors() override {
        PYBIND11_OVERRIDE_PURE_NAME(void, IDroneBackend, "stop_motors", stopMotors);
    }

    void goToPosition(float x, float y, float z, float yaw, float velocity) override {
        PYBIND11_OVERRIDE_PURE_NAME(void, IDroneBackend, "go_to_position", goToPosition, x, y, z,
                                    yaw, velocity);
    }

    void moveByVector(float dx, float dy, float dz, float yaw_rate, float velocity) override {
        PYBIND11_OVERRIDE_PURE_NAME(void, IDroneBackend, "move_by_vector", moveByVector, dx, dy, dz,
                                    yaw_rate, velocity);
    }

    void rotate(float degrees, float angular_velocity) override {
        PYBIND11_OVERRIDE_PURE(void, IDroneBackend, rotate, degrees, angular_velocity);
    }

    void sendHoverSetpoint(float vx, float vy, float yaw_rate, float z) override {
        PYBIND11_OVERRIDE_NAME(void, IDroneBackend, "send_hover_setpoint", sendHoverSetpoint, vx,
                               vy, yaw_rate, z);
    }
};

}  // namespace

PYBIND11_MODULE(_core, m) {
    m.doc() = "Core C++ HAL and flight controller bindings for wut_control";

    py::class_<DroneInfo>(m, "DroneInfo")
        .def(py::init<>())
        .def_readwrite("uri", &DroneInfo::uri)
        .def_readwrite("channel", &DroneInfo::channel)
        .def_readwrite("address", &DroneInfo::address)
        .def("__repr__", [](const DroneInfo& info) {
            return "<DroneInfo uri='" + info.uri + "' channel=" + std::to_string(info.channel) +
                   ">";
        });

    py::class_<Pose3D>(m, "Pose3D")
        .def(py::init<>())
        .def_readwrite("x", &Pose3D::x)
        .def_readwrite("y", &Pose3D::y)
        .def_readwrite("z", &Pose3D::z)
        .def_readwrite("yaw", &Pose3D::yaw);

    py::class_<LidarReadings>(m, "LidarReadings")
        .def(py::init<>())
        .def_readwrite("front", &LidarReadings::front)
        .def_readwrite("back", &LidarReadings::back)
        .def_readwrite("left", &LidarReadings::left)
        .def_readwrite("right", &LidarReadings::right)
        .def_readwrite("up", &LidarReadings::up)
        .def_readwrite("down", &LidarReadings::down)
        .def_readwrite("updated_ms", &LidarReadings::updated_ms)
        .def_static("has_reading", &LidarReadings::hasReading, py::arg("distance"));

    py::class_<VelocityCommand>(m, "VelocityCommand")
        .def(py::init<>())
        .def_readwrite("vx", &VelocityCommand::vx)
        .def_readwrite("vy", &VelocityCommand::vy)
        .def_readwrite("vz", &VelocityCommand::vz)
        .def_readwrite("yaw_rate", &VelocityCommand::yaw_rate);

    py::enum_<FlightMode>(m, "FlightMode")
        .value("GROUNDED", FlightMode::Grounded)
        .value("HOVER", FlightMode::Hover)
        .value("MOVING", FlightMode::Moving)
        .value("LANDING", FlightMode::Landing);

    py::class_<SensorStatus>(m, "SensorStatus")
        .def(py::init<>())
        .def_readwrite("imu_ok", &SensorStatus::imu_ok)
        .def_readwrite("flow_or_lighthouse_ok", &SensorStatus::flow_or_lighthouse_ok)
        .def_readwrite("multiranger_ok", &SensorStatus::multiranger_ok);

    py::class_<TelemetryState>(m, "TelemetryState")
        .def(py::init<>())
        .def_readwrite("pose", &TelemetryState::pose)
        .def_readwrite("lidars", &TelemetryState::lidars)
        .def_readwrite("sensors", &TelemetryState::sensors)
        .def_readwrite("battery_voltage", &TelemetryState::battery_voltage)
        .def_readwrite("battery_percentage", &TelemetryState::battery_percentage)
        .def_readwrite("last_ack_ms", &TelemetryState::last_ack_ms);

    py::class_<HealthStatus>(m, "HealthStatus")
        .def(py::init<>())
        .def_readwrite("connected", &HealthStatus::connected)
        .def_readwrite("battery_voltage", &HealthStatus::battery_voltage)
        .def_readwrite("sensors", &HealthStatus::sensors)
        .def_readwrite("ready_to_fly", &HealthStatus::ready_to_fly);

    py::class_<SafetyConfig>(m, "SafetyConfig")
        .def(py::init<>())
        .def_readwrite("enabled", &SafetyConfig::enabled)
        .def_readwrite("warn_distance_m", &SafetyConfig::warn_distance_m)
        .def_readwrite("stop_distance_m", &SafetyConfig::stop_distance_m)
        .def_readwrite("repulsion_distance_m", &SafetyConfig::repulsion_distance_m)
        .def_readwrite("max_repulsion_velocity_mps", &SafetyConfig::max_repulsion_velocity_mps)
        .def_readwrite("max_accel_mps2", &SafetyConfig::max_accel_mps2)
        .def_readwrite("min_ceiling_clearance_m", &SafetyConfig::min_ceiling_clearance_m)
        .def_readwrite("min_floor_clearance_m", &SafetyConfig::min_floor_clearance_m)
        .def_readwrite("max_lidar_age_ms", &SafetyConfig::max_lidar_age_ms)
        .def_readwrite("require_multiranger", &SafetyConfig::require_multiranger);

    py::class_<SafetyStatus>(m, "SafetyStatus")
        .def(py::init<>())
        .def_readwrite("active", &SafetyStatus::active)
        .def_readwrite("front_blocked", &SafetyStatus::front_blocked)
        .def_readwrite("back_blocked", &SafetyStatus::back_blocked)
        .def_readwrite("left_blocked", &SafetyStatus::left_blocked)
        .def_readwrite("right_blocked", &SafetyStatus::right_blocked)
        .def_readwrite("up_blocked", &SafetyStatus::up_blocked)
        .def_readwrite("down_blocked", &SafetyStatus::down_blocked)
        .def_readwrite("stale_lidar_data", &SafetyStatus::stale_lidar_data)
        .def_readwrite("filtered_lidars", &SafetyStatus::filtered_lidars)
        .def_readwrite("last_safe_command", &SafetyStatus::last_safe_command);

    py::class_<SafetyLayer>(m, "SafetyLayer")
        .def(py::init<SafetyConfig>(), py::arg("config") = SafetyConfig{})
        .def("set_config", &SafetyLayer::setConfig, py::arg("config"))
        .def("config", &SafetyLayer::config)
        .def("status", &SafetyLayer::status)
        .def("reset", &SafetyLayer::reset)
        .def("check_takeoff", &SafetyLayer::checkTakeoff, py::arg("target_height"),
             py::arg("lidars"))
        .def("filter_command",
             py::overload_cast<const VelocityCommand&, const LidarReadings&, FlightMode, float>(
                 &SafetyLayer::filterCommand),
             py::arg("desired"), py::arg("lidars"), py::arg("mode"), py::arg("dt_s"))
        .def("filter_command",
             py::overload_cast<const VelocityCommand&, const LidarReadings&, FlightMode, float,
                               uint64_t>(&SafetyLayer::filterCommand),
             py::arg("desired"), py::arg("lidars"), py::arg("mode"), py::arg("dt_s"),
             py::arg("now_ms"));

    py::class_<IDroneBackend, PyIDroneBackend, std::shared_ptr<IDroneBackend>>(m, "IDroneBackend")
        .def(py::init<>())
        .def("scan", &IDroneBackend::scan, py::arg("start_channel") = 0,
             py::arg("end_channel") = 125, py::arg("address") = 0xE7E7E7E7E7ULL,
             py::call_guard<py::gil_scoped_release>())
        .def("connect", &IDroneBackend::connect, py::arg("uri") = "", py::arg("timeout_ms") = 10000,
             py::call_guard<py::gil_scoped_release>())
        .def("disconnect", &IDroneBackend::disconnect, py::call_guard<py::gil_scoped_release>())
        .def("is_connected", &IDroneBackend::isConnected)
        .def("emergency_stop", &IDroneBackend::emergencyStop,
             py::call_guard<py::gil_scoped_release>())
        .def("stop_and_hover", &IDroneBackend::stopAndHover,
             py::call_guard<py::gil_scoped_release>())
        .def("takeoff", &IDroneBackend::takeoff, py::arg("target_height"),
             py::arg("velocity") = 0.2f, py::call_guard<py::gil_scoped_release>())
        .def("land", &IDroneBackend::land, py::arg("velocity") = 0.2f,
             py::call_guard<py::gil_scoped_release>())
        .def("get_telemetry", &IDroneBackend::getTelemetry,
             py::call_guard<py::gil_scoped_release>())
        .def("get_lidar_readings", &IDroneBackend::getLidarReadings,
             py::call_guard<py::gil_scoped_release>())
        .def("send_hover_setpoint", &IDroneBackend::sendHoverSetpoint, py::arg("vx"), py::arg("vy"),
             py::arg("yaw_rate"), py::arg("z"), py::call_guard<py::gil_scoped_release>())
        .def("start_motors", &IDroneBackend::startMotors, py::call_guard<py::gil_scoped_release>())
        .def("stop_motors", &IDroneBackend::stopMotors, py::call_guard<py::gil_scoped_release>());

    py::class_<CrazyflieBackend, IDroneBackend, std::shared_ptr<CrazyflieBackend>>(
        m, "CrazyflieBackend")
        .def(py::init<>());

    py::class_<DroneController, DroneControllerPtr>(m, "DroneController")
        .def(py::init([](std::shared_ptr<IDroneBackend> backend) {
                 return DroneControllerPtr(new DroneController(std::move(backend)));
             }),
             py::arg("backend"))
        .def_static(
            "create_default",
            []() {
                return DroneControllerPtr(
                    new DroneController(std::make_shared<CrazyflieBackend>()));
            },
            "Create DroneController with default CrazyflieBackend")
        .def_static(
            "scan_for_devices",
            [](uint8_t start_channel, uint8_t end_channel, uint64_t address) {
                CrazyflieBackend scanner;
                return scanner.scan(start_channel, end_channel, address);
            },
            py::arg("start_channel") = 0, py::arg("end_channel") = 125,
            py::arg("address") = 0xE7E7E7E7E7ULL, py::call_guard<py::gil_scoped_release>())
        .def_property_readonly("backend", &DroneController::backend)
        .def_property_readonly("flight_mode", &DroneController::flightMode)
        .def_property_readonly("target_altitude", &DroneController::targetAltitude)
        .def("connect", &DroneController::connect, py::arg("uri") = "",
             py::arg("timeout_ms") = 10000, py::call_guard<py::gil_scoped_release>())
        .def("disconnect", &DroneController::disconnect, py::call_guard<py::gil_scoped_release>())
        .def("is_connected", &DroneController::isConnected)
        .def("get_telemetry", &DroneController::getTelemetry,
             py::call_guard<py::gil_scoped_release>())
        .def("get_lidar_readings", &DroneController::getLidarReadings,
             py::call_guard<py::gil_scoped_release>())
        .def("is_ready_to_fly", &DroneController::isReadyToFly,
             py::call_guard<py::gil_scoped_release>())
        .def("health_check", &DroneController::healthCheck,
             py::call_guard<py::gil_scoped_release>())
        .def("set_safety_config", &DroneController::setSafetyConfig, py::arg("config"))
        .def("safety_config", &DroneController::safetyConfig)
        .def("safety_status", &DroneController::safetyStatus)
        .def("start_motors", &DroneController::startMotors,
             py::call_guard<py::gil_scoped_release>())
        .def("stop_motors", &DroneController::stopMotors, py::call_guard<py::gil_scoped_release>())
        .def("emergency_stop", &DroneController::emergencyStop,
             py::call_guard<py::gil_scoped_release>())
        .def("stop_and_hover", &DroneController::stopAndHover,
             py::call_guard<py::gil_scoped_release>())
        .def("takeoff", &DroneController::takeoff, py::arg("target_height") = 0.5f,
             py::arg("velocity") = 0.2f, py::call_guard<py::gil_scoped_release>())
        .def("land", &DroneController::land, py::arg("velocity") = 0.2f,
             py::call_guard<py::gil_scoped_release>())
        .def("set_velocity", &DroneController::setVelocity, py::arg("vx"), py::arg("vy"),
             py::arg("vz") = 0.0f, py::arg("yaw_rate") = 0.0f,
             py::call_guard<py::gil_scoped_release>())
        .def("move_by_vector", &DroneController::moveByVector, py::arg("dx"), py::arg("dy"),
             py::arg("dz") = 0.0f, py::arg("dyaw") = 0.0f, py::arg("velocity") = 0.2f,
             py::call_guard<py::gil_scoped_release>())
        .def("rotate", &DroneController::rotate, py::arg("degrees"),
             py::arg("angular_velocity") = DroneController::kDefaultAngularVelocityDegS,
             py::call_guard<py::gil_scoped_release>());
}