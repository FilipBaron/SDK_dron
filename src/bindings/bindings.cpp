#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <iostream>

#include "hal/crazyflie/backend.hpp"
#include "hal/i_drone_backend.hpp"
#include "hal/types.hpp"

namespace py = pybind11;
using namespace wut_control::hal;

namespace {

void hello_drone() {
    std::cout << "Hello World!" << std::endl;
}

}  // namespace

PYBIND11_MODULE(_core, m) {
    m.doc() = "Core C++ HAL bindings for wut_control";

    m.def("hello_drone", &hello_drone, "Print hello message from cpp");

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

    py::class_<IDroneBackend>(m, "IDroneBackend")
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

    py::class_<CrazyflieBackend, IDroneBackend>(m, "CrazyflieBackend").def(py::init<>());
}