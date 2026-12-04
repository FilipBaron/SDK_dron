#pragma once

#include <memory>

#include "hal/i_drone_backend.hpp"
#include "hal/types.hpp"

namespace wut_control::core {

    struct HealthStatus {
        bool connected = false;
        float battery_voltage = 0.0f;
        hal::SensorStatus sensors{};
        bool ready_to_fly = false;
    };

    class DroneController {
    public:
        static constexpr float kMinFlightBatteryV = 3.5f;

        explicit DroneController(std::shared_ptr<hal::IDroneBackend> backend);

        [[nodiscard]] std::shared_ptr<hal::IDroneBackend> backend() const noexcept;

        void connect(const std::string& uri = "", uint32_t timeout_ms = 10000);
        void disconnect();
        [[nodiscard]] bool isConnected() const;

        [[nodiscard]] hal::TelemetryState getTelemetry() const;
        [[nodiscard]] hal::LidarReadings getLidarReadings() const;
        [[nodiscard]] bool isReadyToFly() const;
        [[nodiscard]] HealthStatus healthCheck() const;

        void startMotors();
        void stopMotors();
        void emergencyStop();
        void stopAndHover();
        void takeoff(float target_height = 0.5f, float velocity = 0.2f);
        void land(float velocity = 0.2f);

    private:
        static bool evaluateTelemetryReadiness(const hal::TelemetryState& telemetry) noexcept;

        std::shared_ptr<hal::IDroneBackend> backend_;
    };

}  // namespace wut_control::core