#include "fcc_board_processor.h"
#include "fcc_actuator_timing.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <mutex>
#include <utility>

namespace ap {
namespace {

constexpr Hertz FCC_CONTROL_RATE_HZ = 50.0;
constexpr auto FCC_CONTROL_EXCHANGE_RESERVE = fcc_actuator_timing::channel_exchange;
constexpr auto FCC_CONTROL_TRANSPORT_BUDGET =
    (fcc_actuator_timing::command_generation - FCC_CONTROL_EXCHANGE_RESERVE) / 2;
constexpr auto FCC_LIFECYCLE_TRANSPORT_BUDGET = std::chrono::milliseconds(100);

bool validChannelId(int channel_id) {
    return channel_id == 0 || channel_id == 1;
}

class FCCBoardControlProcessor final : public FCCControlProcessorHandle {
public:
    FCCBoardControlProcessor(const FCCHardwareConfig& channel,
                             std::shared_ptr<FCCBoardProcessorPort> port)
        : channel_id_(channel.instance_id),
          device_id_(channel.expected_processor_device_id),
          expected_identity_(channel.physical_resources.processor.processor_id),
          aircraft_(channel.aircraft_configuration),
          port_(std::move(port)) {}

    ~FCCBoardControlProcessor() override {
        shutdown();
    }

    StatusCode initialize() override {
        return initializeForAircraft(aircraft_, FCC_CONTROL_RATE_HZ);
    }

    StatusCode initializeForAircraft(const AircraftConfiguration& aircraft,
                                     Hertz update_rate) override {
        std::lock_guard<std::mutex> lock(operation_mutex_);
        const auto state = state_.load(std::memory_order_acquire);
        if (state == State::INITIALIZED || state == State::SELF_TESTED ||
            state == State::STARTED) {
            return StatusCode::ALREADY_INITIALIZED;
        }
        if (state != State::READY || update_rate != FCC_CONTROL_RATE_HZ ||
            !configurationIdentityValid()) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }

        FCCBoardRequest request;
        request.operation = FCCBoardOperation::INITIALIZE;
        request.aircraft = &aircraft;
        request.update_rate_hz = FCC_CONTROL_RATE_HZ;
        const auto status = exchangeLifecycle(request, false);
        if (status != StatusCode::SUCCESS) return fail(status);
        state_.store(State::INITIALIZED, std::memory_order_release);
        return StatusCode::SUCCESS;
    }

    StatusCode performBuiltInTest() override {
        std::lock_guard<std::mutex> lock(operation_mutex_);
        const auto state = state_.load(std::memory_order_acquire);
        if (state == State::SELF_TESTED || state == State::STARTED) {
            return StatusCode::SUCCESS;
        }
        if (state != State::INITIALIZED) return StatusCode::ERROR_NOT_INITIALIZED;

        FCCBoardRequest request;
        request.operation = FCCBoardOperation::SELF_TEST;
        const auto status = exchangeLifecycle(request, false);
        if (status != StatusCode::SUCCESS) return fail(status);
        state_.store(State::SELF_TESTED, std::memory_order_release);
        return StatusCode::SUCCESS;
    }

    StatusCode start() override {
        std::lock_guard<std::mutex> lock(operation_mutex_);
        const auto state = state_.load(std::memory_order_acquire);
        if (state == State::STARTED) {
            return isHealthy() ? StatusCode::SUCCESS : fail(StatusCode::ERROR_HARDWARE_FAILURE);
        }
        if (state != State::SELF_TESTED) return StatusCode::ERROR_NOT_INITIALIZED;

        FCCBoardRequest request;
        request.operation = FCCBoardOperation::START;
        const auto status = exchangeLifecycle(request, true);
        if (status != StatusCode::SUCCESS) return fail(status);
        state_.store(State::STARTED, std::memory_order_release);
        return StatusCode::SUCCESS;
    }

    StatusCode shutdown() override {
        std::lock_guard<std::mutex> lock(operation_mutex_);
        if (shutdown_attempted_) return shutdown_status_;
        shutdown_attempted_ = true;

        const auto state = state_.load(std::memory_order_acquire);
        if (!exchange_attempted_ || state == State::STOPPED) {
            state_.store(State::STOPPED, std::memory_order_release);
            shutdown_status_ = StatusCode::SUCCESS;
            return shutdown_status_;
        }

        FCCBoardRequest request;
        request.operation = FCCBoardOperation::SHUTDOWN;
        request.deadline = std::chrono::steady_clock::now() +
                           FCC_LIFECYCLE_TRANSPORT_BUDGET;
        const auto status = exchangeRequest(request, false);
        state_.store(State::STOPPED, std::memory_order_release);
        shutdown_status_ = status;
        return shutdown_status_;
    }

    ControlCommands processSensorData(const SensorData& input,
                                      AutopilotMode mode,
                                      const FMSGuidanceTargets& guidance,
                                      uint64_t sequence) override {
        return processVerifiedInput(input, mode, guidance, sequence).commands;
    }

    bool supportsVerifiedResponses() const override {
        return true;
    }

    FCCControlProcessorResponse processVerifiedInput(
        const SensorData& input,
        AutopilotMode mode,
        const FMSGuidanceTargets& guidance,
        uint64_t sequence) override {
        return processVerifiedInputUntil(input, mode, guidance, sequence,
                                         TimePoint::max());
    }

    FCCControlProcessorResponse processVerifiedInputUntil(
        const SensorData& input,
        AutopilotMode mode,
        const FMSGuidanceTargets& guidance,
        uint64_t sequence,
        TimePoint caller_deadline) override {
        std::unique_lock<std::mutex> lock(operation_mutex_, std::try_to_lock);
        if (!lock.owns_lock()) return {};
        if (state_.load(std::memory_order_acquire) != State::STARTED ||
            sequence == 0 || input.timestamp == TimePoint{} ||
            caller_deadline == TimePoint{}) {
            fail(StatusCode::ERROR_INVALID_PARAMETER);
            return {};
        }

        const auto now = std::chrono::steady_clock::now();
        if (caller_deadline <= now) {
            fail(StatusCode::ERROR_TIMEOUT);
            return {};
        }
        TimePoint compute_deadline = now + FCC_CONTROL_TRANSPORT_BUDGET;
        if (caller_deadline != TimePoint::max()) {
            if (caller_deadline <= now + FCC_CONTROL_EXCHANGE_RESERVE) {
                fail(StatusCode::ERROR_TIMEOUT);
                return {};
            }
            compute_deadline = std::min(
                compute_deadline, caller_deadline - FCC_CONTROL_EXCHANGE_RESERVE);
        }
        FCCBoardRequest request;
        request.operation = FCCBoardOperation::COMPUTE;
        request.deadline = compute_deadline;
        request.input = &input;
        request.mode = mode;
        request.guidance = guidance;
        request.input_sequence = sequence;
        {
            std::unique_lock<std::mutex> target_lock(target_mutex_, std::try_to_lock);
            if (!target_lock.owns_lock()) return {};
            request.targets = targets_;
        }

        FCCBoardReply reply;
        const auto status = exchangeRequest(request, true, &reply);
        if (status != StatusCode::SUCCESS) {
            fail(status);
            return {};
        }
        if (std::chrono::steady_clock::now() >= compute_deadline ||
            !reply.result.matches(channel_id_, sequence, input.timestamp)) {
            fail(StatusCode::ERROR_TIMING_VIOLATION);
            return {};
        }
        return reply.result;
    }

    StatusCode setTargets(Feet altitude,
                          Degrees heading,
                          double vertical_speed) override {
        std::lock_guard<std::mutex> lock(target_mutex_);
        if (!std::isfinite(altitude) || !std::isfinite(heading) ||
            !std::isfinite(vertical_speed)) {
            targets_.reset();
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
        targets_ = FCCBoardTargets{altitude, heading, vertical_speed};
        return StatusCode::SUCCESS;
    }

    bool isHealthy() const override {
        const auto state = state_.load(std::memory_order_acquire);
        if (state != State::INITIALIZED && state != State::SELF_TESTED &&
            state != State::STARTED) {
            return false;
        }
        return deviceHealthy(state == State::STARTED);
    }

    bool isPhysicalProcessor() const override {
        return configurationIdentityValid();
    }

    std::string getProcessorIdentity() const override {
        return portIdentityMatches() ? expected_identity_ : std::string{};
    }

    double getUtilizationPercent() const override {
        if (!port_) return std::numeric_limits<double>::quiet_NaN();
        const auto state = state_.load(std::memory_order_acquire);
        const auto utilization = readFCCBoardUtilization(
            *port_, channel_id_, device_id_, state == State::STARTED);
        return utilization ? *utilization
                           : std::numeric_limits<double>::quiet_NaN();
    }

private:
    enum class State : uint8_t {
        READY,
        INITIALIZED,
        SELF_TESTED,
        STARTED,
        FAULTED,
        STOPPED
    };

    bool configurationIdentityValid() const {
        return port_ && validChannelId(channel_id_) && device_id_ != 0 &&
               !expected_identity_.empty() && portIdentityMatches();
    }

    bool portIdentityMatches() const {
        if (!port_ || expected_identity_.empty()) return false;
        try {
            return port_->processorIdentity() == expected_identity_;
        } catch (...) {
            return false;
        }
    }

    bool deviceHealthy(bool require_memory_protection) const {
        if (!port_ || device_id_ == 0) return false;
        return readFCCBoardUtilization(*port_, channel_id_, device_id_,
                                       require_memory_protection).has_value();
    }

    StatusCode exchangeLifecycle(FCCBoardRequest request,
                                 bool require_memory_protection) {
        request.deadline = std::chrono::steady_clock::now() +
                           FCC_LIFECYCLE_TRANSPORT_BUDGET;
        return exchangeRequest(request, true, nullptr, require_memory_protection);
    }

    StatusCode exchangeRequest(FCCBoardRequest request,
                               bool require_healthy,
                               FCCBoardReply* output = nullptr,
                               bool require_memory_protection = true) {
        if (!configurationIdentityValid()) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        const auto before = std::chrono::steady_clock::now();
        if (request.deadline == TimePoint{} || before >= request.deadline) {
            return StatusCode::ERROR_TIMEOUT;
        }
        if (require_healthy && !deviceHealthy(require_memory_protection)) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        if (transaction_ == std::numeric_limits<uint64_t>::max()) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        request.channel_id = channel_id_;
        request.device_id = device_id_;
        request.transaction = ++transaction_;

        FCCBoardReply reply;
        exchange_attempted_ = true;
        StatusCode transport_status = StatusCode::ERROR_HARDWARE_FAILURE;
        try {
            transport_status = port_->exchange(request, reply);
        } catch (...) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        const auto after = std::chrono::steady_clock::now();
        if (after >= request.deadline) return StatusCode::ERROR_TIMEOUT;
        if (transport_status != StatusCode::SUCCESS) return transport_status;
        if (reply.operation != request.operation ||
            reply.channel_id != channel_id_ || reply.device_id != device_id_ ||
            reply.transaction != request.transaction ||
            reply.status != StatusCode::SUCCESS) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        if (require_healthy &&
            (!portIdentityMatches() || !deviceHealthy(require_memory_protection))) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        if (output) *output = reply;
        return StatusCode::SUCCESS;
    }

    StatusCode fail(StatusCode status) {
        state_.store(State::FAULTED, std::memory_order_release);
        return status;
    }

    const int channel_id_;
    const uint32_t device_id_;
    const std::string expected_identity_;
    const AircraftConfiguration aircraft_;
    const std::shared_ptr<FCCBoardProcessorPort> port_;
    mutable std::mutex operation_mutex_;
    mutable std::mutex target_mutex_;
    std::optional<FCCBoardTargets> targets_;
    uint64_t transaction_ = 0;
    bool exchange_attempted_ = false;
    bool shutdown_attempted_ = false;
    StatusCode shutdown_status_ = StatusCode::SUCCESS;
    std::atomic<State> state_{State::READY};
};

}

std::shared_ptr<FCCControlProcessorHandle> createFCCBoardProcessor(
    const FCCHardwareConfig& channel,
    std::shared_ptr<FCCBoardProcessorPort> port) {
    if (!port || !validChannelId(channel.instance_id) ||
        channel.physical_resources.channel_id != channel.instance_id ||
        channel.expected_processor_device_id == 0 ||
        channel.update_rate_hz != FCC_CONTROL_RATE_HZ ||
        channel.physical_resources.processor.processor_id.empty()) {
        return {};
    }

    try {
        if (port->processorIdentity() !=
            channel.physical_resources.processor.processor_id) {
            return {};
        }
    } catch (...) {
        return {};
    }

    if (!readFCCBoardUtilization(*port, channel.instance_id,
                                 channel.expected_processor_device_id, false)) {
        return {};
    }

    return std::make_shared<FCCBoardControlProcessor>(channel, std::move(port));
}

}
