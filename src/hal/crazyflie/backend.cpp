#include "hal/crazyflie/backend.hpp"

#include <stdexcept>

namespace wut_control::hal {
std::vector<DroneInfo> CrazyflieBackend::scan(uint8_t start_channel, uint8_t end_channel,
                                              uint64_t address) {
    return connection_.scan(start_channel, end_channel, address);
}

void CrazyflieBackend::connect(const std::string &uri, uint32_t timeout_ms) {
    connection_.connect(uri, timeout_ms);
    telemetry_.start();
}

bool CrazyflieBackend::isConnected() const {
    return connection_.isConnected();
}

void CrazyflieBackend::disconnect() {
    flight_.stopMotors();
    telemetry_.stop();
    connection_.disconnect();
}

void CrazyflieBackend::startMotors() {
    flight_.startMotors();
}

void CrazyflieBackend::stopMotors() {
    flight_.stopMotors();
}

void CrazyflieBackend::emergencyStop() {
    flight_.emergencyStop();
}

void CrazyflieBackend::stopAndHover() {
    flight_.stopAndHover();
}

void CrazyflieBackend::takeoff(float target_height, float velocity) {
    flight_.takeoff(target_height, velocity);
}

void CrazyflieBackend::land(float velocity) {
    flight_.land(velocity);
}

void CrazyflieBackend::goToPosition(float /*x*/, float /*y*/, float /*z*/, float /*yaw*/,
                                    float /*velocity*/) {
    throw std::logic_error("Not implemented yet");
}

void CrazyflieBackend::moveByVector(float /*dx*/, float /*dy*/, float /*dz*/, float /*dyaw*/,
                                    float /*velocity*/) {
    throw std::logic_error("Not implemented yet");
}

void CrazyflieBackend::rotate(float /*degrees*/, float /*angular_velocity*/) {
    throw std::logic_error("Not implemented yet");
}

void CrazyflieBackend::sendHoverSetpoint(float vx, float vy, float yaw_rate, float z) {
    flight_.sendHoverSetpoint(vx, vy, yaw_rate, z);
}

TelemetryState CrazyflieBackend::getTelemetry() const {
    return telemetry_.getTelemetry();
}

LidarReadings CrazyflieBackend::getLidarReadings() const {
    return telemetry_.getLidarReadings();
}
}  // namespace wut_control::hal
