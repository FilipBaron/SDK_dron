#pragma once

#include "hal/crazyflie/connection.hpp"
#include "hal/types.hpp"

namespace wut_control::hal::crazyflie {

class CrazyflieTelemetry final {
public:
    explicit CrazyflieTelemetry(CrazyflieConnection& connection);

    [[nodiscard]] TelemetryState getTelemetry() const;

private:
    CrazyflieConnection& connection_;
};

}  // namespace wut_control::hal::crazyflie