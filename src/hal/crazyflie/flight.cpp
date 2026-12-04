#include "hal/crazyflie/flight.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <thread>
#include <iostream>

namespace wut_control::hal::crazyflie {

namespace {

constexpr float kMinVelocity = 0.05f;
constexpr float kMinDuration = 0.5f;
constexpr uint16_t kMaxIdleThrust = 20000;
constexpr auto kSetpointInterval = std::chrono::milliseconds(50);

}  // namespace

CrazyflieFlight::CrazyflieFlight(CrazyflieConnection& connection) : connection_(connection) {
}

CrazyflieFlight::~CrazyflieFlight() {
    stopHoverLoop();
    stopMotors();
}

float CrazyflieFlight::computeDuration(float distance, float velocity) {
    const float safe_velocity = std::max(std::abs(velocity), kMinVelocity);
    return std::max(std::abs(distance) / safe_velocity, kMinDuration);
}

void CrazyflieFlight::startMotors(uint16_t idle_thrust) {
    if (!connection_.isConnected()) {
        throw std::runtime_error("Drone is not connected");
    }
    if (idle_thrust > kMaxIdleThrust) {
        throw std::invalid_argument("idle_thrust must not exceed 20000");
    }

    stopHoverLoop();

    connection_.withCrazyflie([idle_thrust](Crazyflie& cf) {
        const auto* enable_entry = cf.getParamTocEntry("motorPowerSet", "enable");
        if (enable_entry == nullptr) {
            throw std::runtime_error("Parameter motorPowerSet.enable not found in TOC");
        }

        for (const char* motor : {"m1", "m2", "m3", "m4"}) {
            if (const auto* m_entry = cf.getParamTocEntry("motorPowerSet", motor)) {
                cf.setParam<uint16_t>(m_entry->id, idle_thrust);
            }
        }
        cf.setParam<uint8_t>(enable_entry->id, 1);
    });
}

void CrazyflieFlight::stopMotors() {
    stopHoverLoop();

    if (!connection_.isConnected()) {
        return;
    }

    connection_.withCrazyflie(
        [](Crazyflie& cf) {
            for (const char* motor : {"m1", "m2", "m3", "m4"}) {
                if (const auto* m_entry = cf.getParamTocEntry("motorPowerSet", motor)) {
                    cf.setParam<uint16_t>(m_entry->id, 0);
                }
            }
            if (const auto* enable_entry = cf.getParamTocEntry("motorPowerSet", "enable")) {
                cf.setParam<uint8_t>(enable_entry->id, 0);
            }
            cf.sendSetpoint(0.0f, 0.0f, 0.0f, 0);
            cf.sendStop();
            cf.sendArmingRequest(false);
        },
        /*require_connected=*/false);

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
}

void CrazyflieFlight::emergencyStop() {
    stopHoverLoop();
    current_target_z_ = 0.0f;

    if (connection_.isConnected()) {
        connection_.withCrazyflie(
            [](Crazyflie& cf) {
                cf.emergencyStop();
                cf.sendStop();
                cf.sendArmingRequest(false);
            },
            /*require_connected=*/false);
    }
}

void CrazyflieFlight::startHoverLoop(float target_z) {
    current_target_z_ = target_z;
    if (hovering_.exchange(true)) {
        return;
    }
    if (hover_worker_.joinable()) {
        hover_worker_.join();
    }

    hover_worker_ = std::thread([this]() {
        while (hovering_.load() && connection_.isConnected()) {
            const float z = current_target_z_;
            try {
                connection_.withCrazyflie(
                    [z](Crazyflie& cf) { cf.sendHoverSetpoint(0.0f, 0.0f, 0.0f, z); },
                    /*require_connected=*/false);
            } catch (...) {
                hovering_.store(false);
                break;
            }
            std::this_thread::sleep_for(kSetpointInterval);
        }
        hovering_.store(false);
    });
}

void CrazyflieFlight::stopHoverLoop() {
    hovering_.store(false);
    if (hover_worker_.joinable()) {
        hover_worker_.join();
    }
}

void CrazyflieFlight::takeoff(float target_height, float velocity) {
    if (target_height <= 0.0f) {
        throw std::invalid_argument("target_height must be greater than 0");
    }

    stopHoverLoop();

    connection_.withCrazyflie([](Crazyflie& cf) {
        for (const char* motor : {"m1", "m2", "m3", "m4"}) {
            if (const auto* m_entry = cf.getParamTocEntry("motorPowerSet", motor)) {
                cf.setParam<uint16_t>(m_entry->id, 0);
            }
        }
        if (const auto* enable_entry = cf.getParamTocEntry("motorPowerSet", "enable")) {
            cf.setParam<uint8_t>(enable_entry->id, 0);
        }

        cf.sendArmingRequest(true);
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    const float duration = computeDuration(target_height, velocity);
    const int steps = std::max(static_cast<int>(duration / 0.05f), 10);

    for (int i = 1; i <= steps; ++i) {
        const float progress = static_cast<float>(i) / static_cast<float>(steps);
        const float z = std::max(0.15f, target_height * progress);

        connection_.withCrazyflie(
            [z](Crazyflie& cf) { cf.sendHoverSetpoint(0.0f, 0.0f, 0.0f, z); });
        std::this_thread::sleep_for(kSetpointInterval);
    }

    startHoverLoop(target_height);
}

    const float duration = computeDuration(target_height, velocity);
    const int steps = std::max(static_cast<int>(duration / 0.05f), 10);
    std::cout << "[DEBUG takeoff] Rampa wznoszenia: duration=" << duration
              << "s, steps=" << steps << std::endl;

    for (int i = 1; i <= steps; ++i) {
        const float progress = static_cast<float>(i) / static_cast<float>(steps);
        const float z = std::max(0.15f, target_height * progress);

        if (i == 1 || i == steps || i % 10 == 0) {
            std::cout << "[DEBUG takeoff] Krok " << i << "/" << steps
                      << " -> sendHoverSetpoint(z=" << z << "m)" << std::endl;
        }

        connection_.withCrazyflie(
            [z](Crazyflie& cf) { cf.sendHoverSetpoint(0.0f, 0.0f, 0.0f, z); });
        std::this_thread::sleep_for(kSetpointInterval);
    }

    std::cout << "[DEBUG takeoff] Rampa zakończona, start hover_worker_ na z="
              << target_height << "m" << std::endl;
    startHoverLoop(target_height);
}

void CrazyflieFlight::land(float velocity) {
    stopHoverLoop();

    const float start_z = std::max(current_target_z_, 0.3f);
    const float duration = computeDuration(start_z, velocity);
    const int steps = std::max(static_cast<int>(duration / 0.05f), 10);

    for (int i = steps - 1; i >= 0; --i) {
        const float z = start_z * (static_cast<float>(i) / static_cast<float>(steps));
        connection_.withCrazyflie(
            [z](Crazyflie& cf) { cf.sendHoverSetpoint(0.0f, 0.0f, 0.0f, z); });
        std::this_thread::sleep_for(kSetpointInterval);
    }

    connection_.withCrazyflie([](Crazyflie& cf) {
        cf.sendSetpoint(0.0f, 0.0f, 0.0f, 0);
        cf.sendStop();
        cf.sendArmingRequest(false);
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    current_target_z_ = 0.0f;
}

void CrazyflieFlight::stopAndHover() {
    if (current_target_z_ > 0.0f) {
        startHoverLoop(current_target_z_);
    }
}

}  // namespace wut_control::hal::crazyflie