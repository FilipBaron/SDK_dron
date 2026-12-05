#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "core/safety_layer.hpp"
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
    using SetpointFilter = std::function<hal::VelocityCommand(
        const hal::VelocityCommand&, const hal::LidarReadings&, FlightMode, float)>;

    static constexpr float kMinFlightBatteryV = 3.5f;
    static constexpr float kMinAltitudeM = 0.15f;
    static constexpr float kMaxAltitudeM = 2.5f;
    static constexpr float kControlLoopDtS = 0.05f;
    static constexpr float kDefaultAngularVelocityDegS = 50.0f;

    explicit DroneController(std::shared_ptr<hal::IDroneBackend> backend);
    ~DroneController();

    DroneController(const DroneController&) = delete;
    DroneController& operator=(const DroneController&) = delete;
    DroneController(DroneController&&) = delete;
    DroneController& operator=(DroneController&&) = delete;

    [[nodiscard]] std::shared_ptr<hal::IDroneBackend> backend() const noexcept;

    void connect(const std::string& uri = "", uint32_t timeout_ms = 10000);
    void disconnect();
    [[nodiscard]] bool isConnected() const;

    [[nodiscard]] hal::TelemetryState getTelemetry() const;
    [[nodiscard]] hal::LidarReadings getLidarReadings() const;
    [[nodiscard]] bool isReadyToFly() const;
    [[nodiscard]] HealthStatus healthCheck() const;
    [[nodiscard]] FlightMode flightMode() const;
    [[nodiscard]] float targetAltitude() const;

    void setSafetyConfig(const SafetyConfig& config);
    [[nodiscard]] SafetyConfig safetyConfig() const;
    [[nodiscard]] SafetyStatus safetyStatus() const;

    void setSetpointFilter(SetpointFilter filter);

    void startMotors();
    void stopMotors();
    void emergencyStop();
    void stopAndHover();
    void takeoff(float target_height = 0.5f, float velocity = 0.2f);
    void land(float velocity = 0.2f);
    void setVelocity(float vx, float vy, float vz = 0.0f, float yaw_rate = 0.0f);
    void moveByVector(float dx, float dy, float dz = 0.0f, float dyaw = 0.0f,
                      float velocity = 0.2f);
    void rotate(float degrees, float angular_velocity = kDefaultAngularVelocityDegS);

private:
    static bool evaluateTelemetryReadiness(const hal::TelemetryState& telemetry,
                                           const SafetyConfig& safety_config) noexcept;

    void startControlLoop(float initial_z);
    void stopControlLoop();
    void controlLoop();
    void requireConnectedAndAirborne() const;

    std::shared_ptr<hal::IDroneBackend> backend_;
    SafetyLayer safety_layer_;

    mutable std::mutex control_mutex_;
    std::condition_variable control_cv_;
    std::condition_variable motion_cv_;
    hal::VelocityCommand desired_velocity_{};
    FlightMode flight_mode_ = FlightMode::Grounded;
    float target_z_ = 0.0f;
    uint64_t motion_generation_ = 0;
    SetpointFilter setpoint_filter_;

    std::atomic<bool> control_running_{false};
    std::thread control_worker_;
};

}  // namespace wut_control::core