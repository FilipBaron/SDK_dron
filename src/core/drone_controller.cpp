#include "core/drone_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace wut_control::core {

namespace {

constexpr auto kControlLoopInterval = std::chrono::milliseconds(50);

bool isZeroVelocity(const hal::VelocityCommand& cmd) noexcept {
    return cmd.vx == 0.0f && cmd.vy == 0.0f && cmd.vz == 0.0f && cmd.yaw_rate == 0.0f;
}

}  // namespace

DroneController::DroneController(std::shared_ptr<hal::IDroneBackend> backend)
    : backend_(std::move(backend)) {
    if (!backend_) {
        throw std::invalid_argument("backend must not be null");
    }
}

DroneController::~DroneController() {
    stopControlLoop();
}

std::shared_ptr<hal::IDroneBackend> DroneController::backend() const noexcept {
    return backend_;
}

void DroneController::connect(const std::string& uri, uint32_t timeout_ms) {
    backend_->connect(uri, timeout_ms);
}

void DroneController::disconnect() {
    stopControlLoop();
    safety_layer_.reset();
    {
        std::lock_guard lock(control_mutex_);
        flight_mode_ = FlightMode::Grounded;
        target_z_ = 0.0f;
        desired_velocity_ = hal::VelocityCommand{};
    }
    backend_->disconnect();
}

bool DroneController::isConnected() const {
    return backend_->isConnected();
}

bool DroneController::evaluateTelemetryReadiness(const hal::TelemetryState& telemetry,
                                                 const SafetyConfig& safety_config) noexcept {
    const bool multiranger_ready = !(safety_config.enabled && safety_config.require_multiranger) ||
                                   telemetry.sensors.multiranger_ok;
    return telemetry.battery_voltage >= kMinFlightBatteryV && telemetry.sensors.imu_ok &&
           telemetry.sensors.flow_or_lighthouse_ok && multiranger_ready;
}

hal::TelemetryState DroneController::getTelemetry() const {
    if (!backend_->isConnected()) {
        throw std::runtime_error("Drone is not connected.");
    }
    return backend_->getTelemetry();
}

hal::LidarReadings DroneController::getLidarReadings() const {
    if (!backend_->isConnected()) {
        throw std::runtime_error("Drone is not connected.");
    }
    return backend_->getLidarReadings();
}

bool DroneController::isReadyToFly() const {
    if (!backend_->isConnected()) {
        return false;
    }
    return evaluateTelemetryReadiness(backend_->getTelemetry(), safety_layer_.config());
}

HealthStatus DroneController::healthCheck() const {
    if (!backend_->isConnected()) {
        return HealthStatus{};
    }

    const auto telemetry = backend_->getTelemetry();
    HealthStatus status{};
    status.connected = true;
    status.battery_voltage = telemetry.battery_voltage;
    status.sensors = telemetry.sensors;
    status.ready_to_fly = evaluateTelemetryReadiness(telemetry, safety_layer_.config());
    return status;
}

FlightMode DroneController::flightMode() const {
    std::lock_guard lock(control_mutex_);
    return flight_mode_;
}

float DroneController::targetAltitude() const {
    std::lock_guard lock(control_mutex_);
    return target_z_;
}

void DroneController::setSafetyConfig(const SafetyConfig& config) {
    safety_layer_.setConfig(config);
}

SafetyConfig DroneController::safetyConfig() const {
    return safety_layer_.config();
}

SafetyStatus DroneController::safetyStatus() const {
    return safety_layer_.status();
}

void DroneController::setSetpointFilter(SetpointFilter filter) {
    std::lock_guard lock(control_mutex_);
    setpoint_filter_ = std::move(filter);
}

void DroneController::startMotors() {
    stopControlLoop();
    {
        std::lock_guard lock(control_mutex_);
        flight_mode_ = FlightMode::Grounded;
        target_z_ = 0.0f;
        desired_velocity_ = hal::VelocityCommand{};
    }
    backend_->startMotors();
}

void DroneController::stopMotors() {
    stopControlLoop();
    safety_layer_.reset();
    {
        std::lock_guard lock(control_mutex_);
        flight_mode_ = FlightMode::Grounded;
        target_z_ = 0.0f;
        desired_velocity_ = hal::VelocityCommand{};
    }
    backend_->stopMotors();
}

void DroneController::emergencyStop() {
    stopControlLoop();
    safety_layer_.reset();
    {
        std::lock_guard lock(control_mutex_);
        flight_mode_ = FlightMode::Grounded;
        target_z_ = 0.0f;
        desired_velocity_ = hal::VelocityCommand{};
    }
    backend_->emergencyStop();
}

void DroneController::stopAndHover() {
    bool running = false;
    {
        std::lock_guard lock(control_mutex_);
        ++motion_generation_;
        desired_velocity_ = hal::VelocityCommand{};
        running = control_running_.load();
        if (running) {
            flight_mode_ = FlightMode::Hover;
        }
    }
    motion_cv_.notify_all();

    if (!running) {
        backend_->stopAndHover();
    }
}

void DroneController::takeoff(float target_height, float velocity) {
    if (!isReadyToFly()) {
        throw std::runtime_error("Drone is not ready to fly. Run health_check() for details.");
    }
    if (target_height <= 0.0f) {
        throw std::invalid_argument("target_height must be greater than 0");
    }

    safety_layer_.checkTakeoff(target_height, backend_->getLidarReadings());

    stopControlLoop();
    safety_layer_.reset();
    backend_->takeoff(target_height, velocity);
    startControlLoop(target_height);
}

void DroneController::land(float velocity) {
    {
        std::lock_guard lock(control_mutex_);
        flight_mode_ = FlightMode::Landing;
    }
    stopControlLoop();

    try {
        backend_->land(velocity);
    } catch (...) {
        safety_layer_.reset();
        std::lock_guard lock(control_mutex_);
        flight_mode_ = FlightMode::Grounded;
        target_z_ = 0.0f;
        desired_velocity_ = hal::VelocityCommand{};
        throw;
    }

    safety_layer_.reset();
    std::lock_guard lock(control_mutex_);
    flight_mode_ = FlightMode::Grounded;
    target_z_ = 0.0f;
    desired_velocity_ = hal::VelocityCommand{};
}

void DroneController::setVelocity(float vx, float vy, float vz, float yaw_rate) {
    requireConnectedAndAirborne();

    {
        std::lock_guard lock(control_mutex_);
        ++motion_generation_;
        desired_velocity_ = hal::VelocityCommand{vx, vy, vz, yaw_rate};
        flight_mode_ = isZeroVelocity(desired_velocity_) ? FlightMode::Hover : FlightMode::Moving;
    }
    motion_cv_.notify_all();
}

void DroneController::moveByVector(float dx, float dy, float dz, float dyaw, float velocity) {
    if (velocity <= 0.0f) {
        throw std::invalid_argument("velocity must be greater than 0");
    }
    requireConnectedAndAirborne();

    const float distance = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (distance == 0.0f && dyaw == 0.0f) {
        return;
    }

    float duration_s = 0.0f;
    hal::VelocityCommand command{};
    if (distance > 0.0f) {
        duration_s = distance / velocity;
        command.vx = dx / duration_s;
        command.vy = dy / duration_s;
        command.vz = dz / duration_s;
        command.yaw_rate = dyaw / duration_s;
    } else {
        duration_s = std::abs(dyaw) / kDefaultAngularVelocityDegS;
        command.yaw_rate =
            dyaw >= 0.0f ? kDefaultAngularVelocityDegS : -kDefaultAngularVelocityDegS;
    }

    uint64_t generation = 0;
    {
        std::lock_guard lock(control_mutex_);
        generation = ++motion_generation_;
        desired_velocity_ = command;
        flight_mode_ = FlightMode::Moving;
    }
    motion_cv_.notify_all();

    const auto duration = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<float>(duration_s));
    const auto deadline = std::chrono::steady_clock::now() + duration;

    std::unique_lock lock(control_mutex_);
    motion_cv_.wait_until(lock, deadline, [this, generation]() {
        return !control_running_.load() || motion_generation_ != generation;
    });

    if (control_running_.load() && motion_generation_ == generation) {
        desired_velocity_ = hal::VelocityCommand{};
        flight_mode_ = FlightMode::Hover;
    }
}

void DroneController::rotate(float degrees, float angular_velocity) {
    if (angular_velocity <= 0.0f) {
        throw std::invalid_argument("angular_velocity must be greater than 0");
    }
    requireConnectedAndAirborne();

    if (degrees == 0.0f) {
        return;
    }

    const float duration_s = std::abs(degrees) / angular_velocity;
    const float yaw_rate = degrees >= 0.0f ? angular_velocity : -angular_velocity;

    uint64_t generation = 0;
    {
        std::lock_guard lock(control_mutex_);
        generation = ++motion_generation_;
        desired_velocity_ = hal::VelocityCommand{0.0f, 0.0f, 0.0f, yaw_rate};
        flight_mode_ = FlightMode::Moving;
    }
    motion_cv_.notify_all();

    const auto duration = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<float>(duration_s));
    const auto deadline = std::chrono::steady_clock::now() + duration;

    std::unique_lock lock(control_mutex_);
    motion_cv_.wait_until(lock, deadline, [this, generation]() {
        return !control_running_.load() || motion_generation_ != generation;
    });

    if (control_running_.load() && motion_generation_ == generation) {
        desired_velocity_ = hal::VelocityCommand{};
        flight_mode_ = FlightMode::Hover;
    }
}

void DroneController::startControlLoop(float initial_z) {
    stopControlLoop();

    {
        std::lock_guard lock(control_mutex_);
        target_z_ = std::clamp(initial_z, kMinAltitudeM, kMaxAltitudeM);
        desired_velocity_ = hal::VelocityCommand{};
        flight_mode_ = FlightMode::Hover;
        ++motion_generation_;
        control_running_.store(true);
    }

    control_worker_ = std::thread([this]() { controlLoop(); });
}

void DroneController::stopControlLoop() {
    {
        std::lock_guard lock(control_mutex_);
        control_running_.store(false);
        ++motion_generation_;
    }
    control_cv_.notify_all();
    motion_cv_.notify_all();

    if (control_worker_.joinable()) {
        control_worker_.join();
    }
}

void DroneController::controlLoop() {
    while (control_running_.load()) {
        if (!backend_->isConnected()) {
            break;
        }

        hal::VelocityCommand desired{};
        FlightMode mode = FlightMode::Hover;
        float current_z = 0.0f;
        SetpointFilter filter;

        {
            std::lock_guard lock(control_mutex_);
            if (!control_running_.load()) {
                break;
            }
            desired = desired_velocity_;
            mode = flight_mode_;
            current_z = target_z_;
            filter = setpoint_filter_;
        }

        try {
            const hal::LidarReadings lidars = backend_->getLidarReadings();
            const hal::VelocityCommand safe_cmd =
                safety_layer_.filterCommand(desired, lidars, mode, kControlLoopDtS);
            const hal::VelocityCommand command =
                filter ? filter(safe_cmd, lidars, mode, kControlLoopDtS) : safe_cmd;

            const float next_z =
                std::clamp(current_z + command.vz * kControlLoopDtS, kMinAltitudeM, kMaxAltitudeM);

            {
                std::lock_guard lock(control_mutex_);
                if (!control_running_.load()) {
                    break;
                }
                target_z_ = next_z;
            }

            backend_->sendHoverSetpoint(command.vx, command.vy, command.yaw_rate, next_z);
        } catch (...) {
            break;
        }

        std::unique_lock lock(control_mutex_);
        control_cv_.wait_for(lock, kControlLoopInterval,
                             [this]() { return !control_running_.load(); });
    }

    {
        std::lock_guard lock(control_mutex_);
        control_running_.store(false);
        ++motion_generation_;
    }
    motion_cv_.notify_all();
}

void DroneController::requireConnectedAndAirborne() const {
    if (!backend_->isConnected()) {
        throw std::runtime_error("Drone is not connected.");
    }
    if (!control_running_.load()) {
        throw std::runtime_error("Drone is not airborne. Call takeoff() first.");
    }
}

}  // namespace wut_control::core