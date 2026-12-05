#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>

#include "hal/types.hpp"

namespace wut_control::core {

enum class FlightMode {
    Grounded,
    Hover,
    Moving,
    Landing,
};

struct SafetyConfig {
    bool enabled = true;
    float warn_distance_m = 0.60f;
    float stop_distance_m = 0.35f;
    float repulsion_distance_m = 0.25f;
    float max_repulsion_velocity_mps = 0.25f;
    float max_accel_mps2 = 1.5f;
    float min_ceiling_clearance_m = 0.30f;
    float min_floor_clearance_m = 0.20f;
    uint64_t max_lidar_age_ms = 500;
    bool require_multiranger = false;
};

struct SafetyStatus {
    bool active = false;
    bool front_blocked = false;
    bool back_blocked = false;
    bool left_blocked = false;
    bool right_blocked = false;
    bool up_blocked = false;
    bool down_blocked = false;
    bool stale_lidar_data = false;
    hal::LidarReadings filtered_lidars{};
    hal::VelocityCommand last_safe_command{};
};

class SafetyLayer {
public:
    explicit SafetyLayer(SafetyConfig config = {});

    void setConfig(const SafetyConfig& config);
    [[nodiscard]] SafetyConfig config() const;
    [[nodiscard]] SafetyStatus status() const;

    void reset();

    void checkTakeoff(float target_height, const hal::LidarReadings& lidars) const;

    [[nodiscard]] hal::VelocityCommand filterCommand(const hal::VelocityCommand& desired,
                                                     const hal::LidarReadings& raw_lidars,
                                                     FlightMode mode, float dt_s);
    [[nodiscard]] hal::VelocityCommand filterCommand(const hal::VelocityCommand& desired,
                                                     const hal::LidarReadings& raw_lidars,
                                                     FlightMode mode, float dt_s, uint64_t now_ms);

private:
    class MedianWindow3 {
    public:
        float update(float raw) noexcept;
        void reset() noexcept;

    private:
        std::array<float, 3> samples_{};
        size_t count_ = 0;
        size_t next_index_ = 0;
    };

    static void validateConfig(const SafetyConfig& config);
    static uint64_t steadyNowMs() noexcept;
    static float filterHorizontalAxis(float desired_v, float pos_dist, float neg_dist,
                                      const SafetyConfig& cfg, bool allow_repulsion,
                                      bool& pos_blocked, bool& neg_blocked,
                                      bool& intervened) noexcept;
    static float filterVerticalAxis(float desired_vz, float up_dist, float down_dist,
                                    const SafetyConfig& cfg, FlightMode mode, bool& up_blocked,
                                    bool& down_blocked, bool& intervened) noexcept;
    static float applySlewLimit(float prev, float target, float max_delta,
                                bool allow_instant_brake) noexcept;

    hal::LidarReadings filterLidarsLocked(const hal::LidarReadings& raw) noexcept;

    mutable std::mutex mutex_;
    SafetyConfig config_{};
    SafetyStatus status_{};
    hal::VelocityCommand prev_command_{};
    bool has_prev_command_ = false;
    bool smoothing_active_ = false;

    MedianWindow3 front_filter_;
    MedianWindow3 back_filter_;
    MedianWindow3 left_filter_;
    MedianWindow3 right_filter_;
    MedianWindow3 up_filter_;
    MedianWindow3 down_filter_;
};

}  // namespace wut_control::core
