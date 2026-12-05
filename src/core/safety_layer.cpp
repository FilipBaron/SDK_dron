#include "core/safety_layer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace wut_control::core {

namespace {

float scaleTowardObstacle(float v, float dist, float stop_dist, float warn_dist, bool& blocked,
                          bool& intervened) noexcept {
    if (!hal::LidarReadings::hasReading(dist) || dist >= warn_dist) {
        return v;
    }

    intervened = true;
    if (dist <= stop_dist) {
        blocked = true;
        return 0.0f;
    }

    const float band = warn_dist - stop_dist;
    if (band <= 0.0f) {
        blocked = true;
        return 0.0f;
    }

    const float factor = std::clamp((dist - stop_dist) / band, 0.0f, 1.0f);
    return v * factor;
}

float computeRepulsionMagnitude(float dist, float repulsion_dist, float max_vel) noexcept {
    if (repulsion_dist <= 0.0f || max_vel <= 0.0f || !hal::LidarReadings::hasReading(dist) ||
        dist >= repulsion_dist) {
        return 0.0f;
    }
    const float strength = std::clamp((repulsion_dist - dist) / repulsion_dist, 0.0f, 1.0f);
    return strength * max_vel;
}

}  // namespace

float SafetyLayer::MedianWindow3::update(float raw) noexcept {
    if (!hal::LidarReadings::hasReading(raw)) {
        reset();
        return hal::LidarReadings::kNoReading;
    }

    samples_[next_index_] = raw;
    next_index_ = (next_index_ + 1) % samples_.size();
    if (count_ < samples_.size()) {
        ++count_;
    }

    if (count_ == 1) {
        return samples_[0];
    }
    if (count_ == 2) {
        return std::min(samples_[0], samples_[1]);
    }

    std::array<float, 3> sorted = samples_;
    if (sorted[0] > sorted[1]) {
        std::swap(sorted[0], sorted[1]);
    }
    if (sorted[1] > sorted[2]) {
        std::swap(sorted[1], sorted[2]);
    }
    if (sorted[0] > sorted[1]) {
        std::swap(sorted[0], sorted[1]);
    }
    return sorted[1];
}

void SafetyLayer::MedianWindow3::reset() noexcept {
    count_ = 0;
    next_index_ = 0;
}

SafetyLayer::SafetyLayer(SafetyConfig config) : config_(config) {
    validateConfig(config_);
}

void SafetyLayer::validateConfig(const SafetyConfig& config) {
    if (config.warn_distance_m < 0.0f || config.stop_distance_m < 0.0f ||
        config.repulsion_distance_m < 0.0f) {
        throw std::invalid_argument("Safety distances must be non-negative");
    }
    if (config.stop_distance_m > config.warn_distance_m) {
        throw std::invalid_argument("stop_distance_m must not exceed warn_distance_m");
    }
    if (config.repulsion_distance_m > config.stop_distance_m) {
        throw std::invalid_argument("repulsion_distance_m must not exceed stop_distance_m");
    }
    if (config.max_repulsion_velocity_mps < 0.0f) {
        throw std::invalid_argument("max_repulsion_velocity_mps must be non-negative");
    }
    if (config.max_accel_mps2 < 0.0f) {
        throw std::invalid_argument("max_accel_mps2 must be non-negative");
    }
    if (config.min_ceiling_clearance_m < 0.0f || config.min_floor_clearance_m < 0.0f) {
        throw std::invalid_argument("Vertical clearances must be non-negative");
    }
}

uint64_t SafetyLayer::steadyNowMs() noexcept {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now).count());
}

void SafetyLayer::setConfig(const SafetyConfig& config) {
    validateConfig(config);
    std::lock_guard lock(mutex_);
    config_ = config;
}

SafetyConfig SafetyLayer::config() const {
    std::lock_guard lock(mutex_);
    return config_;
}

SafetyStatus SafetyLayer::status() const {
    std::lock_guard lock(mutex_);
    return status_;
}

void SafetyLayer::reset() {
    std::lock_guard lock(mutex_);
    front_filter_.reset();
    back_filter_.reset();
    left_filter_.reset();
    right_filter_.reset();
    up_filter_.reset();
    down_filter_.reset();
    prev_command_ = hal::VelocityCommand{};
    has_prev_command_ = false;
    smoothing_active_ = false;
    status_ = SafetyStatus{};
}

void SafetyLayer::checkTakeoff(float target_height, const hal::LidarReadings& lidars) const {
    const SafetyConfig cfg = config();
    if (!cfg.enabled) {
        return;
    }

    if (hal::LidarReadings::hasReading(lidars.up) &&
        lidars.up < target_height + cfg.min_ceiling_clearance_m) {
        throw std::runtime_error("Takeoff blocked by safety layer: obstacle detected above drone.");
    }
}

hal::LidarReadings SafetyLayer::filterLidarsLocked(const hal::LidarReadings& raw) noexcept {
    hal::LidarReadings filtered{};
    filtered.front = front_filter_.update(raw.front);
    filtered.back = back_filter_.update(raw.back);
    filtered.left = left_filter_.update(raw.left);
    filtered.right = right_filter_.update(raw.right);
    filtered.up = up_filter_.update(raw.up);
    filtered.down = down_filter_.update(raw.down);
    filtered.updated_ms = raw.updated_ms;
    return filtered;
}

float SafetyLayer::filterHorizontalAxis(float desired_v, float pos_dist, float neg_dist,
                                        const SafetyConfig& cfg, bool allow_repulsion,
                                        bool& pos_blocked, bool& neg_blocked,
                                        bool& intervened) noexcept {
    float safe_v = desired_v;

    if (hal::LidarReadings::hasReading(pos_dist) && pos_dist <= cfg.stop_distance_m) {
        pos_blocked = true;
    }
    if (hal::LidarReadings::hasReading(neg_dist) && neg_dist <= cfg.stop_distance_m) {
        neg_blocked = true;
    }

    if (safe_v > 0.0f) {
        safe_v = scaleTowardObstacle(safe_v, pos_dist, cfg.stop_distance_m, cfg.warn_distance_m,
                                     pos_blocked, intervened);
    } else if (safe_v < 0.0f) {
        safe_v = -scaleTowardObstacle(-safe_v, neg_dist, cfg.stop_distance_m, cfg.warn_distance_m,
                                      neg_blocked, intervened);
    }

    if (!allow_repulsion) {
        return safe_v;
    }

    const float push_from_pos = computeRepulsionMagnitude(pos_dist, cfg.repulsion_distance_m,
                                                          cfg.max_repulsion_velocity_mps);
    const float push_from_neg = computeRepulsionMagnitude(neg_dist, cfg.repulsion_distance_m,
                                                          cfg.max_repulsion_velocity_mps);

    if (push_from_pos == 0.0f && push_from_neg == 0.0f) {
        return safe_v;
    }

    intervened = true;
    float repulsion = push_from_neg - push_from_pos;

    if (repulsion < 0.0f && push_from_neg == 0.0f && hal::LidarReadings::hasReading(neg_dist) &&
        neg_dist < cfg.stop_distance_m) {
        const float band = cfg.stop_distance_m - cfg.repulsion_distance_m;
        const float factor =
            band > 0.0f ? std::clamp((neg_dist - cfg.repulsion_distance_m) / band, 0.0f, 1.0f)
                        : 0.0f;
        repulsion *= factor;
    } else if (repulsion > 0.0f && push_from_pos == 0.0f &&
               hal::LidarReadings::hasReading(pos_dist) && pos_dist < cfg.stop_distance_m) {
        const float band = cfg.stop_distance_m - cfg.repulsion_distance_m;
        const float factor =
            band > 0.0f ? std::clamp((pos_dist - cfg.repulsion_distance_m) / band, 0.0f, 1.0f)
                        : 0.0f;
        repulsion *= factor;
    }

    const float combined = safe_v + repulsion;
    const float max_v = std::max(std::abs(desired_v), cfg.max_repulsion_velocity_mps);
    return std::clamp(combined, -max_v, max_v);
}

float SafetyLayer::filterVerticalAxis(float desired_vz, float up_dist, float down_dist,
                                      const SafetyConfig& cfg, FlightMode mode, bool& up_blocked,
                                      bool& down_blocked, bool& intervened) noexcept {
    float safe_vz = desired_vz;

    const float ceiling_stop = cfg.min_ceiling_clearance_m;
    const float ceiling_warn = std::max(cfg.warn_distance_m, ceiling_stop);
    if (hal::LidarReadings::hasReading(up_dist) && up_dist <= ceiling_stop) {
        up_blocked = true;
    }

    if (safe_vz > 0.0f) {
        safe_vz = scaleTowardObstacle(safe_vz, up_dist, ceiling_stop, ceiling_warn, up_blocked,
                                      intervened);
    }

    const bool check_floor = (mode != FlightMode::Landing && mode != FlightMode::Grounded);
    if (check_floor) {
        const float floor_stop = cfg.min_floor_clearance_m;
        const float floor_warn = std::max(cfg.warn_distance_m, floor_stop);
        if (hal::LidarReadings::hasReading(down_dist) && down_dist <= floor_stop) {
            down_blocked = true;
        }
        if (safe_vz < 0.0f) {
            safe_vz = -scaleTowardObstacle(-safe_vz, down_dist, floor_stop, floor_warn,
                                           down_blocked, intervened);
        }
    }

    if (mode == FlightMode::Hover || mode == FlightMode::Moving) {
        const float ceiling_repulsion_dist =
            std::min(cfg.repulsion_distance_m, cfg.min_ceiling_clearance_m);
        const float push_down = computeRepulsionMagnitude(up_dist, ceiling_repulsion_dist,
                                                          cfg.max_repulsion_velocity_mps);
        if (push_down > 0.0f && !down_blocked) {
            intervened = true;
            safe_vz = std::min(safe_vz, -push_down);
        }
    }

    return safe_vz;
}

float SafetyLayer::applySlewLimit(float prev, float target, float max_delta,
                                  bool allow_instant_brake) noexcept {
    if (max_delta <= 0.0f) {
        return target;
    }
    if (allow_instant_brake && ((prev > 0.0f && target >= 0.0f && target < prev) ||
                                (prev < 0.0f && target <= 0.0f && target > prev))) {
        return target;
    }
    return std::clamp(target, prev - max_delta, prev + max_delta);
}

hal::VelocityCommand SafetyLayer::filterCommand(const hal::VelocityCommand& desired,
                                                const hal::LidarReadings& raw_lidars,
                                                FlightMode mode, float dt_s) {
    return filterCommand(desired, raw_lidars, mode, dt_s, steadyNowMs());
}

hal::VelocityCommand SafetyLayer::filterCommand(const hal::VelocityCommand& desired,
                                                const hal::LidarReadings& raw_lidars,
                                                FlightMode mode, float dt_s, uint64_t now_ms) {
    std::lock_guard lock(mutex_);

    const hal::LidarReadings lidars = filterLidarsLocked(raw_lidars);

    SafetyStatus next_status{};
    next_status.filtered_lidars = lidars;

    if (!config_.enabled) {
        next_status.last_safe_command = desired;
        status_ = next_status;
        prev_command_ = desired;
        has_prev_command_ = true;
        smoothing_active_ = false;
        return desired;
    }

    if (config_.max_lidar_age_ms > 0 && lidars.updated_ms > 0 && now_ms > lidars.updated_ms &&
        (now_ms - lidars.updated_ms) > config_.max_lidar_age_ms) {
        next_status.stale_lidar_data = true;
        next_status.active = true;
        next_status.last_safe_command = hal::VelocityCommand{};
        status_ = next_status;
        prev_command_ = hal::VelocityCommand{};
        has_prev_command_ = true;
        smoothing_active_ = true;
        return hal::VelocityCommand{};
    }

    const bool allow_repulsion = (mode == FlightMode::Hover || mode == FlightMode::Moving);
    bool intervened = false;

    hal::VelocityCommand target{};
    target.vx =
        filterHorizontalAxis(desired.vx, lidars.front, lidars.back, config_, allow_repulsion,
                             next_status.front_blocked, next_status.back_blocked, intervened);
    target.vy =
        filterHorizontalAxis(desired.vy, lidars.left, lidars.right, config_, allow_repulsion,
                             next_status.left_blocked, next_status.right_blocked, intervened);
    target.vz = filterVerticalAxis(desired.vz, lidars.up, lidars.down, config_, mode,
                                   next_status.up_blocked, next_status.down_blocked, intervened);
    target.yaw_rate = desired.yaw_rate;

    hal::VelocityCommand smoothed = target;
    if (intervened) {
        smoothing_active_ = true;
    }
    if (smoothing_active_ && has_prev_command_ && dt_s > 0.0f && config_.max_accel_mps2 > 0.0f) {
        const float max_delta = config_.max_accel_mps2 * dt_s;
        smoothed.vx = applySlewLimit(prev_command_.vx, target.vx, max_delta, true);
        smoothed.vy = applySlewLimit(prev_command_.vy, target.vy, max_delta, true);
        smoothed.vz = applySlewLimit(prev_command_.vz, target.vz, max_delta, true);

        const bool converged =
            (smoothed.vx == target.vx && smoothed.vy == target.vy && smoothed.vz == target.vz);
        if (!intervened && converged) {
            smoothing_active_ = false;
        }
    }

    next_status.active = intervened;
    next_status.last_safe_command = smoothed;
    status_ = next_status;
    prev_command_ = smoothed;
    has_prev_command_ = true;
    return smoothed;
}

}  // namespace wut_control::core
