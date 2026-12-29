#pragma once

#include "multi_fcc_hardware_architecture.h"

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace ap {

enum class FCCBoardOperation : uint8_t {
    INITIALIZE, SELF_TEST, START, COMPUTE, SHUTDOWN
};

struct FCCBoardTargets {
    Feet altitude_ft;
    Degrees heading_deg;
    double vertical_speed_fpm;
};

// These are borrowed arguments to the device driver. The driver marshals values
// for the target and translates deadlines to its clock. It must never transmit
// pointers, retain a request or copy C++ object representations onto a bus.
struct FCCBoardRequest {
    FCCBoardOperation operation = FCCBoardOperation::INITIALIZE;
    int channel_id = -1;
    uint32_t device_id = 0;
    uint64_t transaction = 0;
    TimePoint deadline{};
    const AircraftConfiguration* aircraft = nullptr;
    Hertz update_rate_hz = 0;
    const SensorData* input = nullptr;
    AutopilotMode mode = AutopilotMode::NONE;
    FMSGuidanceTargets guidance;
    std::optional<FCCBoardTargets> targets;
    uint64_t input_sequence = 0;
};

struct FCCBoardReply {
    FCCBoardOperation operation = FCCBoardOperation::INITIALIZE;
    int channel_id = -1;
    uint32_t device_id = 0;
    uint64_t transaction = 0;
    StatusCode status = StatusCode::ERROR_HARDWARE_FAILURE;
    FCCControlProcessorResponse result;
};

// Both counters cover the same completed measurement window on one processor.
// The driver timestamps a new observation once, never when reading its cache.
struct FCCBoardHealthSample {
    int channel_id = -1;
    uint32_t device_id = 0;
    TimePoint sampled_at{};
    uint64_t busy_ticks = 0;
    uint64_t total_ticks = 0;
    bool hardware_healthy = false;
    bool memory_protected = false;
};

class FCCBoardProcessorPort {
public:
    virtual ~FCCBoardProcessorPort() = default;
    virtual std::string processorIdentity() const = 0;
    // Nonblocking snapshot. The health monitor and control task read concurrently.
    virtual bool readHealth(FCCBoardHealthSample& sample) const noexcept = 0;
    // Complete or cancel by the request deadline, including transport retries.
    virtual StatusCode exchange(const FCCBoardRequest& request, FCCBoardReply& reply) = 0;
};

std::optional<double> readFCCBoardUtilization(
    const FCCBoardProcessorPort& port, int channel_id, uint32_t device_id,
    bool require_memory_protection) noexcept;

std::shared_ptr<FCCControlProcessorHandle> createFCCBoardProcessor(
    const FCCHardwareConfig& channel, std::shared_ptr<FCCBoardProcessorPort> port);

}
