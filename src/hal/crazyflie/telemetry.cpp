#include "hal/crazyflie/telemetry.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>

namespace wut_control::hal::crazyflie {

namespace {

constexpr float kBatteryEmptyV = 3.0f;
constexpr float kBatteryFullV = 4.2f;

uint8_t readUint8ParamOrZero(Crazyflie& cf, const std::string& group, const std::string& name) {
    const auto* entry = cf.getParamTocEntry(group, name);
    if (entry == nullptr) {
        return 0;
    }
    return cf.getParam<uint8_t>(entry->id);
}

uint64_t nowMs() {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now).count());
}

}  // namespace

CrazyflieTelemetry::CrazyflieTelemetry(CrazyflieConnection& connection) : connection_(connection) {
}

TelemetryState CrazyflieTelemetry::getTelemetry() const {
    TelemetryState state{};
    if (!connection_.isConnected()) {
        return state;
    }

    connection_.withCrazyflie([&state](Crazyflie& cf) {
        const float vbat = cf.vbat();
        state.battery_voltage = std::isnan(vbat) ? 0.0f : vbat;
        state.battery_percentage = std::clamp(
            (state.battery_voltage - kBatteryEmptyV) / (kBatteryFullV - kBatteryEmptyV) * 100.0f,
            0.0f, 100.0f);

        state.sensors.imu_ok = true;
        state.sensors.flow_or_lighthouse_ok =
            readUint8ParamOrZero(cf, "deck", "bcFlow2") == 1 ||
            readUint8ParamOrZero(cf, "deck", "bcFlow") == 1 ||
            readUint8ParamOrZero(cf, "deck", "bcLighthouse4") == 1 ||
            readUint8ParamOrZero(cf, "deck", "bcZRanger2") == 1 ||
            readUint8ParamOrZero(cf, "deck", "bcZRanger") == 1 ||
            readUint8ParamOrZero(cf, "deck", "bcAI") == 1;
        state.sensors.multiranger_ok = readUint8ParamOrZero(cf, "deck", "bcMultiranger") == 1;

        state.last_ack_ms = nowMs();
    });

    return state;
}

}  // namespace wut_control::hal::crazyflie