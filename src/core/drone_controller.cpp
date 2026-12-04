#include "core/drone_controller.hpp"

#include <stdexcept>
#include <utility>

namespace wut_control::core {

DroneController::DroneController(std::shared_ptr<hal::IDroneBackend> backend)
    : backend_(std::move(backend)) {
    if (!backend_) {
        throw std::invalid_argument("backend must not be null");
    }
}

std::shared_ptr<hal::IDroneBackend> DroneController::backend() const noexcept {
    return backend_;
}

void DroneController::connect(const std::string& uri, uint32_t timeout_ms) {
    backend_->connect(uri, timeout_ms);
}

void DroneController::disconnect() {
    backend_->disconnect();
}

bool DroneController::isConnected() const {
    return backend_->isConnected();
}

bool DroneController::evaluateTelemetryReadiness(const hal::TelemetryState& telemetry) noexcept {
    return telemetry.battery_voltage >= kMinFlightBatteryV && telemetry.sensors.imu_ok &&
           telemetry.sensors.flow_or_lighthouse_ok;
}

hal::TelemetryState DroneController::getTelemetry() const {
    if (!backend_->isConnected()) {
        throw std::runtime_error("Drone is not connected.");
    }
    return backend_->getTelemetry();
}

hal::LidarReadings DroneController::getLidarReadings() const {
    return getTelemetry().lidars;
}

bool DroneController::isReadyToFly() const {
    if (!backend_->isConnected()) {
        return false;
    }
    return evaluateTelemetryReadiness(backend_->getTelemetry());
}

HealthStatus DroneController::healthCheck() const {
    if (!backend_->isConnected()) {
        return HealthStatus{};
    }

    const auto telemetry = backend_->getTelemetry();
    return HealthStatus{
        .connected = true,
        .battery_voltage = telemetry.battery_voltage,
        .sensors = telemetry.sensors,
        .ready_to_fly = evaluateTelemetryReadiness(telemetry),
    };
}

void DroneController::startMotors() {
    backend_->startMotors();
}

void DroneController::stopMotors() {
    backend_->stopMotors();
}

void DroneController::emergencyStop() {
    backend_->emergencyStop();
}

void DroneController::stopAndHover() {
    backend_->stopAndHover();
}

void DroneController::takeoff(float target_height, float velocity) {
    if (!isReadyToFly()) {
        throw std::runtime_error("Drone is not ready to fly. Run health_check() for details.");
    }
    backend_->takeoff(target_height, velocity);
}

void DroneController::land(float velocity) {
    backend_->land(velocity);
}

}  // namespace wut_control::core