#include "hal/crazyflie/flight.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <thread>

namespace wut_control::hal::crazyflie {

namespace {

constexpr float kMinVelocity = 0.05f;
constexpr float kMinDuration = 0.5f;
constexpr float kTakeoffMarginSec = 0.3f;
constexpr float kLandMarginSec = 0.5f;

}  // namespace

CrazyflieFlight::CrazyflieFlight(CrazyflieConnection& connection) : connection_(connection) {
}

float CrazyflieFlight::computeDuration(float distance, float velocity) {
    const float safe_velocity = std::max(std::abs(velocity), kMinVelocity);
    return std::max(std::abs(distance) / safe_velocity, kMinDuration);
}

void CrazyflieFlight::takeoff(float target_height, float velocity) {
    if (target_height <= 0.0f) {
        throw std::invalid_argument("target_height must be greater than 0");
    }

    const float duration = computeDuration(target_height, velocity);

    connection_.withCrazyflie([target_height, duration](Crazyflie& cf) {
        if (const auto* entry = cf.getParamTocEntry("commander", "enHighLevel")) {
            cf.setParam<uint8_t>(entry->id, 1);
        }
        cf.takeoff(target_height, duration);
    });

    last_target_height_ = target_height;

    const auto wait_ms = static_cast<int>((duration + kTakeoffMarginSec) * 1000.0f);
    std::this_thread::sleep_for(std::chrono::milliseconds(wait_ms));
}

void CrazyflieFlight::land(float velocity) {
    const float descent_height = std::max(last_target_height_, 0.3f);
    const float duration = computeDuration(descent_height, velocity);

    connection_.withCrazyflie([duration](Crazyflie& cf) { cf.land(0.0f, duration); });

    const auto wait_ms = static_cast<int>((duration + kLandMarginSec) * 1000.0f);
    std::this_thread::sleep_for(std::chrono::milliseconds(wait_ms));

    connection_.withCrazyflie([](Crazyflie& cf) {
        cf.stop();
        cf.sendStop();
    });

    last_target_height_ = 0.0f;
}

void CrazyflieFlight::stopAndHover() {
    connection_.withCrazyflie(
        [](Crazyflie& cf) { cf.goTo(0.0f, 0.0f, 0.0f, 0.0f, 0.1f, /*relative=*/true); });
}

}  // namespace wut_control::hal::crazyflie