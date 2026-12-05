#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

namespace wut_control::hal {

struct Pose3D {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float yaw = 0.0f;
};

struct LidarReadings {
    static constexpr float kNoReading = std::numeric_limits<float>::quiet_NaN();

    float front = kNoReading;
    float back = kNoReading;
    float left = kNoReading;
    float right = kNoReading;
    float up = kNoReading;
    float down = kNoReading;
    uint64_t updated_ms = 0;

    [[nodiscard]] static bool hasReading(float distance) noexcept {
        return !std::isnan(distance);
    }
};

struct VelocityCommand {
    float vx = 0.0f;
    float vy = 0.0f;
    float vz = 0.0f;
    float yaw_rate = 0.0f;
};

struct SensorStatus {
    bool imu_ok = false;
    bool flow_or_lighthouse_ok = false;
    bool multiranger_ok = false;
};

struct TelemetryState {
    Pose3D pose{};
    LidarReadings lidars{};
    SensorStatus sensors{};
    float battery_voltage = 0.0f;
    float battery_percentage = 0.0f;
    uint64_t last_ack_ms = 0;
};

struct DroneInfo {
    std::string uri;
    uint8_t channel = 0;
    uint64_t address = 0;
};

}  // namespace wut_control::hal