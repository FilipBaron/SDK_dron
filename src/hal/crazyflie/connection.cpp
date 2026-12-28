#include "hal/crazyflie/connection.hpp"

#include <array>
#include <chrono>
#include <cstdio>
#include <stdexcept>
#include <thread>
#include <vector>

#include "Crazyradio.h"

namespace wut_control::hal::crazyflie {

namespace {

constexpr uint32_t kDefaultRadioDevId = 0;
constexpr uint8_t kMaxChannel = 125;
constexpr uint8_t kCrtpNullPacket = 0xFF;
constexpr uint8_t kScanAutoRetryCount = 1;

constexpr std::array<uint64_t, 17> kSwarmAddresses{{
    0xE7E7E7E7E7ULL,
    0xE7E7E7E700ULL,
    0xE7E7E7E701ULL,
    0xE7E7E7E702ULL,
    0xE7E7E7E703ULL,
    0xE7E7E7E704ULL,
    0xE7E7E7E705ULL,
    0xE7E7E7E706ULL,
    0xE7E7E7E707ULL,
    0xE7E7E7E708ULL,
    0xE7E7E7E709ULL,
    0xE7E7E7E70AULL,
    0xE7E7E7E70BULL,
    0xE7E7E7E70CULL,
    0xE7E7E7E70DULL,
    0xE7E7E7E70EULL,
    0xE7E7E7E70FULL,
}};

std::string formatRadioUri(uint32_t dev_id, uint8_t channel, const char* datarate_label,
                           uint64_t address) {
    std::array<char, 64> buffer{};
    std::snprintf(buffer.data(), buffer.size(), "radio://%u/%u/%s/%010llX", dev_id,
                  static_cast<unsigned>(channel), datarate_label,
                  static_cast<unsigned long long>(address));
    return std::string(buffer.data());
}

}  // namespace

CrazyflieConnection::~CrazyflieConnection() {
    disconnect();
}

std::vector<DroneInfo> CrazyflieConnection::scan(uint8_t start_channel, uint8_t end_channel,
                                                 uint64_t address) {
    if (start_channel > end_channel || end_channel > kMaxChannel) {
        throw std::invalid_argument("Invalid channel range (expected 0 <= start <= end <= 125)");
    }

    const std::vector<uint64_t> addresses =
        (address == 0xE7E7E7E7E7ULL)
            ? std::vector<uint64_t>(kSwarmAddresses.begin(), kSwarmAddresses.end())
            : std::vector<uint64_t>{address};

    try {
        std::vector<DroneInfo> found;

        Crazyflie::withSharedRadio(static_cast<int>(kDefaultRadioDevId), [&](Crazyradio& radio) {
            radio.setAckEnable(true);
            radio.setArc(kScanAutoRetryCount);
            radio.setDatarate(Crazyradio::Datarate_2MPS);
            radio.setArdTime(1);

            for (uint64_t addr : addresses) {
                radio.setAddress(addr);

                for (uint16_t ch = start_channel; ch <= end_channel; ++ch) {
                    const auto channel = static_cast<uint8_t>(ch);
                    radio.setChannel(channel);

                    ITransport::Ack ack{};
                    radio.sendPacket(&kCrtpNullPacket, 1, ack);
                    if (ack.ack) {
                        found.push_back(DroneInfo{
                            .uri = formatRadioUri(kDefaultRadioDevId, channel, "2M", addr),
                            .channel = channel,
                            .address = addr,
                        });
                    }
                }
            }
        });

        if (!found.empty()) {
            std::lock_guard<std::mutex> lock(mutex_);
            last_uri_ = found.front().uri;
        }

        return found;
    } catch (const std::exception&) {
        return {};
    }
}

void CrazyflieConnection::connect(const std::string& uri, uint32_t timeout_ms) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (connected_.load()) {
            if (!uri.empty() && current_uri_ == uri) {
                return;
            }
            throw std::runtime_error("Already connected to another drone: " + current_uri_);
        }
    }

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    std::string last_error = "Unknown connection error";

    while (true) {
        try {
            std::string target_uri = uri;
            if (target_uri.empty()) {
                const auto devices = scan();
                if (devices.empty()) {
                    throw std::runtime_error("No Crazyflie drones found during scan.");
                }
                target_uri = devices.front().uri;
            }

            auto cf = std::make_unique<Crazyflie>(target_uri);
            cf->sendPing();
            cf->requestLogToc();
            cf->requestParamToc();

            std::lock_guard<std::mutex> lock(mutex_);
            if (connected_.load()) {
                throw std::runtime_error("Already connected to another drone: " + current_uri_);
            }
            cf_ = std::move(cf);
            current_uri_ = target_uri;
            last_uri_ = target_uri;
            connected_.store(true);
            return;
        } catch (const std::exception& exc) {
            last_error = exc.what();
        } catch (...) {
            last_error = "Non-standard exception during connect";
        }

        if (std::chrono::steady_clock::now() >= deadline) {
            throw std::runtime_error("Failed to connect within " + std::to_string(timeout_ms) +
                                     " ms: " + last_error);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
}

void CrazyflieConnection::disconnect() {
    std::lock_guard<std::mutex> lock(mutex_);
    cf_.reset();
    current_uri_.clear();
    connected_.store(false);
}

bool CrazyflieConnection::isConnected() const {
    return connected_.load();
}

std::optional<std::string> CrazyflieConnection::lastKnownUri() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_uri_;
}

void CrazyflieConnection::withCrazyflie(const std::function<void(Crazyflie&)>& fn,
                                        bool require_connected) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!cf_) {
        if (require_connected) {
            throw std::runtime_error("Drone is not connected");
        }
        return;
    }

    if (require_connected && !connected_.load()) {
        throw std::runtime_error("Drone connection lost");
    }

    try {
        fn(*cf_);
    } catch (...) {
        connected_.store(false);
        if (require_connected) {
            throw;
        }
    }
}

}  // namespace wut_control::hal::crazyflie