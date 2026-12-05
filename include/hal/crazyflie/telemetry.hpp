#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "hal/crazyflie/connection.hpp"
#include "hal/types.hpp"

namespace wut_control::hal::crazyflie {

class CrazyflieTelemetry final {
public:
    explicit CrazyflieTelemetry(CrazyflieConnection& connection);
    ~CrazyflieTelemetry();

    CrazyflieTelemetry(const CrazyflieTelemetry&) = delete;
    CrazyflieTelemetry& operator=(const CrazyflieTelemetry&) = delete;
    CrazyflieTelemetry(CrazyflieTelemetry&&) = delete;
    CrazyflieTelemetry& operator=(CrazyflieTelemetry&&) = delete;

    void start();
    void stop();

    [[nodiscard]] TelemetryState getTelemetry() const;
    [[nodiscard]] LidarReadings getLidarReadings() const;

private:
    void startPollLoop();
    void stopPollLoop();

    CrazyflieConnection& connection_;
    mutable std::mutex data_mutex_;
    SensorStatus cached_sensors_{};
    LidarReadings cached_lidars_{};
    std::vector<float LidarReadings::*> active_lidar_fields_;
    std::unique_ptr<LogBlockGeneric> range_log_block_;
    std::atomic<bool> polling_{false};
    std::thread poll_worker_;
};

}  // namespace wut_control::hal::crazyflie