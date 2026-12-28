#pragma once

#include <atomic>
#include <cstdint>
#include <thread>

#include "hal/crazyflie/connection.hpp"

namespace wut_control::hal::crazyflie {

class CrazyflieFlight final {
public:
    explicit CrazyflieFlight(CrazyflieConnection& connection);
    ~CrazyflieFlight();

    CrazyflieFlight(const CrazyflieFlight&) = delete;
    CrazyflieFlight& operator=(const CrazyflieFlight&) = delete;

    void startMotors(uint16_t idle_thrust = 12000);
    void stopMotors();
    void emergencyStop();

    void takeoff(float target_height, float velocity);
    void land(float velocity);
    void stopAndHover();

private:
    static float computeDuration(float distance, float velocity);
    void startHoverLoop(float target_z);
    void stopHoverLoop();

    CrazyflieConnection& connection_;
    float current_target_z_ = 0.0f;
    std::atomic<bool> hovering_{false};
    std::thread hover_worker_;
};

}  // namespace wut_control::hal::crazyflie