#pragma once

#include "hal/crazyflie/connection.hpp"

namespace wut_control::hal::crazyflie {

class CrazyflieFlight final {
public:
    explicit CrazyflieFlight(CrazyflieConnection& connection);

    void takeoff(float target_height, float velocity);
    void land(float velocity);
    void stopAndHover();

private:
    static float computeDuration(float distance, float velocity);

    CrazyflieConnection& connection_;
    float last_target_height_ = 0.5f;
};

}  // namespace wut_control::hal::crazyflie