#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "core/drone_controller.hpp"
#include "hal/crazyflie/backend.hpp"
#include "hal/i_drone_backend.hpp"
#include "hal/types.hpp"

namespace py = pybind11;
using namespace wut_control::hal;
using wut_control::core::DroneController;
using wut_control::core::HealthStatus;

namespace {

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
        PYBIND11_OVERRIDE_PURE_NAME(void, IDroneBackend, "move_by_vector", moveByVector, dx, dy,
                                    dz, yaw_rate, velocity);
    }

    void rotate(float degrees, float angular_velocity) override {
        PYBIND11_OVERRIDE_PURE(void, IDroneBackend, rotate, degrees, angular_velocity);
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
        .def_readwrite("down", &LidarReadings::down);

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

    py::class_<IDroneBackend, PyIDroneBackend, std::shared_ptr<IDroneBackend>>(m, "IDroneBackend")
        .def(py::init<>())
        .def("scan", &IDroneBackend::scan, py::arg("start_channel") = 0,
             py::arg("end_channel") = 125, py::arg("address") = 0xE7E7E7E7E7ULL,
             py::call_guard<py::gil_scoped_release>())
        .def("connect", &IDroneBackend::connect, py::arg("uri") = "",
             py::arg("timeout_ms") = 10000, py::call_guard<py::gil_scoped_release>())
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
        .def("start_motors", &IDroneBackend::startMotors,
             py::call_guard<py::gil_scoped_release>())
        .def("stop_motors", &IDroneBackend::stopMotors,
             py::call_guard<py::gil_scoped_release>());

    py::class_<CrazyflieBackend, IDroneBackend, std::shared_ptr<CrazyflieBackend>>(
        m, "CrazyflieBackend")
        .def(py::init<>());

    py::class_<DroneController>(m, "DroneController")
        .def(py::init<std::shared_ptr<IDroneBackend>>(), py::arg("backend"))
        .def_static(
            "create_default",
            []() { return DroneController(std::make_shared<CrazyflieBackend>()); },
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
        .def("connect", &DroneController::connect, py::arg("uri") = "",
             py::arg("timeout_ms") = 10000, py::call_guard<py::gil_scoped_release>())
        .def("disconnect", &DroneController::disconnect,
             py::call_guard<py::gil_scoped_release>())
        .def("is_connected", &DroneController::isConnected)
        .def("get_telemetry", &DroneController::getTelemetry,
             py::call_guard<py::gil_scoped_release>())
        .def("get_lidar_readings", &DroneController::getLidarReadings,
             py::call_guard<py::gil_scoped_release>())
        .def("is_ready_to_fly", &DroneController::isReadyToFly,
             py::call_guard<py::gil_scoped_release>())
        .def("health_check", &DroneController::healthCheck,
             py::call_guard<py::gil_scoped_release>())
        .def("start_motors", &DroneController::startMotors,
             py::call_guard<py::gil_scoped_release>())
        .def("stop_motors", &DroneController::stopMotors,
             py::call_guard<py::gil_scoped_release>())
        .def("emergency_stop", &DroneController::emergencyStop,
             py::call_guard<py::gil_scoped_release>())
        .def("stop_and_hover", &DroneController::stopAndHover,
             py::call_guard<py::gil_scoped_release>())
        .def("takeoff", &DroneController::takeoff, py::arg("target_height") = 0.5f,
             py::arg("velocity") = 0.2f, py::call_guard<py::gil_scoped_release>())
        .def("land", &DroneController::land, py::arg("velocity") = 0.2f,
             py::call_guard<py::gil_scoped_release>());
}