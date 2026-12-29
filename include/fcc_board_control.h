#pragma once

#include "fcc_board_processor.h"
#include "hal/platform/platform_hal.h"
#include "redundancy_manager.h"

#include <atomic>
#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace ap {

struct FCCBoardSensorSample {
    SensorData data;
    std::string source_id;
    uint64_t sequence = 0;
};

class FCCBoardSensorSource {
public:
    virtual ~FCCBoardSensorSource() = default;
    virtual std::string sourceIdentity() const = 0;
    virtual StatusCode read(FCCBoardSensorSample& sample,
                            TimePoint requested_sample_time,
                            TimePoint deadline) = 0;
};

class FCCBoardControl {
public:
    FCCBoardControl(
        int assigned_channel_id,
        std::shared_ptr<autopilot::hal::platform::PlatformHAL> platform_hal,
        std::shared_ptr<FCCBoardSensorSource> sensor_source,
        std::string assigned_sensor_source_id);

    FCCBoardControl(const FCCBoardControl&) = delete;
    FCCBoardControl& operator=(const FCCBoardControl&) = delete;

    FCCBoardReply handle(const FCCBoardRequest& request) noexcept;
    std::pair<const void*, size_t> controlLawStorageRange() const noexcept;

private:
    bool liveTargetReady(uint32_t& live_device_id) const noexcept;
    bool targetMemoryProtectionCoversControlLaw() const noexcept;
    StatusCode initialize(const FCCBoardRequest& request);
    StatusCode selfTest();
    StatusCode start();
    StatusCode compute(const FCCBoardRequest& request, FCCBoardReply& reply,
                       TimePoint started_at);
    StatusCode shutdown(TimePoint deadline) noexcept;

    const int assigned_channel_id_;
    const std::shared_ptr<autopilot::hal::platform::PlatformHAL> platform_hal_;
    const std::shared_ptr<FCCBoardSensorSource> sensor_source_;
    const std::string assigned_sensor_source_id_;
    std::shared_ptr<const AircraftConfiguration> aircraft_profile_;
    std::unique_ptr<FCCChannel> channel_;
    std::optional<FCCBoardTargets> stored_targets_;
    uint32_t bound_device_id_ = 0;
    Hertz update_rate_hz_ = 0.0;
    uint64_t last_transaction_ = 0;
    uint64_t last_sensor_sequence_ = 0;
    uint64_t last_input_sequence_ = 0;
    bool self_test_passed_ = false;
    bool started_ = false;
    mutable std::atomic_flag invocation_active_ = ATOMIC_FLAG_INIT;
};

}
