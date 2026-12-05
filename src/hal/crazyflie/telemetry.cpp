#include "hal/crazyflie/telemetry.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace wut_control::hal::crazyflie {

namespace {

constexpr float kBatteryEmptyV = 3.0f;
constexpr float kBatteryFullV = 4.2f;

constexpr double kOutOfRangeThresholdMm = 8000.0;
constexpr double kMillimetersPerMeter = 1000.0;

constexpr uint8_t kRangeLogPeriod10Ms = 5;
constexpr auto kPollInterval = std::chrono::milliseconds(50);

struct RangeVariableMapping {
    const char* name;
    float LidarReadings::*field;
};

constexpr std::array<RangeVariableMapping, 6> kRangeVariables{{
    {.name = "front", .field = &LidarReadings::front},
    {.name = "back", .field = &LidarReadings::back},
    {.name = "left", .field = &LidarReadings::left},
    {.name = "right", .field = &LidarReadings::right},
    {.name = "up", .field = &LidarReadings::up},
    {.name = "zrange", .field = &LidarReadings::down},
}};

float rawRangeMmToMeters(double raw_mm) {
    if (std::isnan(raw_mm) || raw_mm < 0.0) {
        return LidarReadings::kNoReading;
    }
    if (raw_mm >= kOutOfRangeThresholdMm) {
        return std::numeric_limits<float>::infinity();
    }
    return static_cast<float>(raw_mm / kMillimetersPerMeter);
}

bool hasLogVariable(const Crazyflie& cf, const std::string& group, const std::string& name) {
    for (auto it = cf.logVariablesBegin(); it != cf.logVariablesEnd(); ++it) {
        if (it->group == group && it->name == name) {
            return true;
        }
    }
    return false;
}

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

CrazyflieTelemetry::~CrazyflieTelemetry() {
    stop();
}

void CrazyflieTelemetry::start() {
    stop();

    if (!connection_.isConnected()) {
        return;
    }

    bool started = false;
    connection_.withCrazyflie(
        [this, &started](Crazyflie& cf) -> void {
            SensorStatus detected_sensors{};
            detected_sensors.imu_ok = true;
            detected_sensors.flow_or_lighthouse_ok =
                readUint8ParamOrZero(cf, "deck", "bcFlow2") == 1 ||
                readUint8ParamOrZero(cf, "deck", "bcFlow") == 1 ||
                readUint8ParamOrZero(cf, "deck", "bcLighthouse4") == 1 ||
                readUint8ParamOrZero(cf, "deck", "bcZRanger2") == 1 ||
                readUint8ParamOrZero(cf, "deck", "bcZRanger") == 1 ||
                readUint8ParamOrZero(cf, "deck", "bcAI") == 1;
            detected_sensors.multiranger_ok =
                readUint8ParamOrZero(cf, "deck", "bcMultiranger") == 1;

            {
                std::scoped_lock lock(data_mutex_);
                cached_sensors_ = detected_sensors;
                cached_lidars_ = LidarReadings{};
            }

            cf.logReset();

            std::vector<std::string> variables;
            std::vector<float LidarReadings::*> fields;
            variables.reserve(kRangeVariables.size());
            fields.reserve(kRangeVariables.size());

            for (const auto& mapping : kRangeVariables) {
                if (hasLogVariable(cf, "range", mapping.name)) {
                    variables.push_back(std::string("range.") + mapping.name);
                    fields.push_back(mapping.field);
                }
            }

            if (variables.empty()) {
                return;
            }

            {
                std::scoped_lock lock(data_mutex_);
                active_lidar_fields_ = std::move(fields);
            }

            std::function callback = [this](uint32_t /*time_in_ms*/, std::vector<double>* values,
                                            void* /*user_data*/) -> void {
                if (values == nullptr) {
                    return;
                }
                std::scoped_lock lock(data_mutex_);
                const size_t count = std::min(values->size(), active_lidar_fields_.size());
                for (size_t i = 0; i < count; ++i) {
                    cached_lidars_.*(active_lidar_fields_[i]) = rawRangeMmToMeters((*values)[i]);
                }
                cached_lidars_.updated_ms = nowMs();
            };

            range_log_block_ = std::make_unique<LogBlockGeneric>(&cf, variables, nullptr, callback);
            range_log_block_->start(kRangeLogPeriod10Ms);
            started = true;
        },
        /*require_connected=*/false);

    if (started) {
        startPollLoop();
    }
}

void CrazyflieTelemetry::stop() {
    stopPollLoop();

    if (range_log_block_) {
        connection_.withCrazyflie([this](Crazyflie& /*cf*/) -> void { range_log_block_.reset(); },
                                  /*require_connected=*/false);
    }

    std::scoped_lock lock(data_mutex_);
    active_lidar_fields_.clear();
    cached_sensors_ = SensorStatus{};
    cached_lidars_ = LidarReadings{};
}

void CrazyflieTelemetry::startPollLoop() {
    if (polling_.exchange(true)) {
        return;
    }
    if (poll_worker_.joinable()) {
        poll_worker_.join();
    }

    poll_worker_ = std::thread([this]() -> void {
        while (polling_.load() && connection_.isConnected()) {
            try {
                connection_.withCrazyflie([](Crazyflie& cf) -> void { cf.sendPing(); },
                                          /*require_connected=*/false);
            } catch (...) {
                polling_.store(false);
                break;
            }
            std::this_thread::sleep_for(kPollInterval);
        }
        polling_.store(false);
    });
}

void CrazyflieTelemetry::stopPollLoop() {
    polling_.store(false);
    if (poll_worker_.joinable()) {
        poll_worker_.join();
    }
}

TelemetryState CrazyflieTelemetry::getTelemetry() const {
    TelemetryState state{};
    if (!connection_.isConnected()) {
        return state;
    }

    connection_.withCrazyflie([&state](Crazyflie& cf) -> void {
        const float vbat = cf.vbat();
        state.battery_voltage = std::isnan(vbat) ? 0.0f : vbat;
        state.battery_percentage = std::clamp(
            (state.battery_voltage - kBatteryEmptyV) / (kBatteryFullV - kBatteryEmptyV) * 100.0f,
            0.0f, 100.0f);
        state.last_ack_ms = nowMs();
    });

    {
        std::scoped_lock lock(data_mutex_);
        state.sensors = cached_sensors_;
        state.lidars = cached_lidars_;
    }

    return state;
}

LidarReadings CrazyflieTelemetry::getLidarReadings() const {
    if (!connection_.isConnected()) {
        return LidarReadings{};
    }

    std::scoped_lock lock(data_mutex_);
    return cached_lidars_;
}

}  // namespace wut_control::hal::crazyflie