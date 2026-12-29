#include "fcc_board_processor.h"
#include "fcc_actuator_timing.h"
#include "fcc_processor_worker.h"

#include <atomic>
#include <cmath>
#include <limits>
#include <mutex>
#include <optional>
#include <utility>

namespace ap {
namespace {

constexpr Hertz FCC_CONTROL_RATE_HZ = 50.0;
constexpr auto FCC_LIFECYCLE_TRANSPORT_BUDGET = std::chrono::milliseconds(100);

bool validChannelId(int channel_id) {
    return channel_id == 0 || channel_id == 1;
}

// The driver borrows arguments only for the duration of exchange. Keep the
// values in the worker even if the caller has already abandoned the request.
struct BoardExchange {
    FCCBoardRequest request;
    std::unique_ptr<AircraftConfiguration> aircraft;
    std::optional<SensorData> input;
    bool require_healthy;
    bool require_memory_protection;
};

enum class BoardProbe { IDENTITY, HEALTH, PROTECTED_HEALTH };

struct BoardObservation {
    bool identity_matches = false;
    std::optional<double> utilization;
};

struct BoardConnection {
    BoardConnection(const FCCHardwareConfig& channel, std::shared_ptr<FCCBoardProcessorPort> driver)
        : port(std::move(driver)), channel_id(channel.instance_id),
          device_id(channel.expected_processor_device_id),
          identity(channel.physical_resources.processor.processor_id) {}

    bool identityMatches() const {
        try {
            return port->processorIdentity() == identity;
        } catch (...) {
            return false;
        }
    }

    std::optional<double> utilization(bool require_protection) const {
        return readFCCBoardUtilization(*port, channel_id, device_id, require_protection);
    }

    FCCBoardReply exchange(const BoardExchange& job) {
        auto request = job.request;
        request.aircraft = job.aircraft.get();
        request.input = job.input ? &*job.input : nullptr;
        const auto expired = [&] { return std::chrono::steady_clock::now() >= request.deadline; };
        if (expired() || !identityMatches() || expired() ||
            (job.require_healthy && !utilization(job.require_memory_protection))) {
            return {};
        }
        if (expired()) return {};

        FCCBoardReply reply;
        exchange_attempted.store(true, std::memory_order_release);
        try {
            const auto status = port->exchange(request, reply);
            if (status != StatusCode::SUCCESS) {
                reply.status = status;
                return reply;
            }
        } catch (...) {
            return {};
        }
        if (expired() || reply.operation != request.operation ||
            reply.channel_id != channel_id || reply.device_id != device_id ||
            reply.transaction != request.transaction || reply.status != StatusCode::SUCCESS) {
            return {};
        }
        if (job.require_healthy &&
            (!identityMatches() || expired() || !utilization(job.require_memory_protection))) {
            return {};
        }
        return reply;
    }

    const std::shared_ptr<FCCBoardProcessorPort> port;
    const int channel_id;
    const uint32_t device_id;
    const std::string identity;
    std::atomic<bool> exchange_attempted{false};
};

class FCCBoardControlProcessor final : public FCCControlProcessorHandle {
public:
    FCCBoardControlProcessor(const FCCHardwareConfig& channel,
                             std::shared_ptr<FCCBoardProcessorPort> port)
        : connection_(std::make_shared<BoardConnection>(channel, std::move(port))),
          aircraft_(channel.aircraft_configuration),
          exchange_worker_([connection = connection_](const BoardExchange& request) {
              return connection->exchange(request);
          }),
          telemetry_worker_([connection = connection_](const BoardProbe& probe) {
              BoardObservation sample;
              if (probe == BoardProbe::IDENTITY) {
                  sample.identity_matches = connection->identityMatches();
              } else {
                  sample.utilization = connection->utilization(probe == BoardProbe::PROTECTED_HEALTH);
              }
              return sample;
          }) {}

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
        if (state != State::READY || update_rate != FCC_CONTROL_RATE_HZ) {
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
            return isHealthy() ? StatusCode::SUCCESS
                               : fail(StatusCode::ERROR_HARDWARE_FAILURE);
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
        if (!connection_->exchange_attempted.load(std::memory_order_acquire) ||
            state == State::STOPPED) {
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
        const auto compute_deadline = fcc_actuator_timing::boardDeadline(caller_deadline, now);
        if (compute_deadline <= now) {
            fail(StatusCode::ERROR_TIMEOUT);
            return {};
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
            !reply.result.matches(connection_->channel_id, sequence, input.timestamp)) {
            fail(StatusCode::ERROR_TIMING_VIOLATION);
            return {};
        }
        return reply.result;
    }

    StatusCode setTargets(Feet altitude,
                          Degrees heading,
                          double vertical_speed) override {
        std::unique_lock<std::mutex> lock(target_mutex_, std::try_to_lock);
        if (!lock.owns_lock()) return StatusCode::ERROR_TIMEOUT;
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
        return std::isfinite(getUtilizationPercent());
    }

    bool isPhysicalProcessor() const override {
        return observe(BoardProbe::IDENTITY).identity_matches;
    }

    std::string getProcessorIdentity() const override {
        return isPhysicalProcessor() ? connection_->identity : std::string{};
    }

    double getUtilizationPercent() const override {
        const auto probe = state_.load(std::memory_order_acquire) == State::STARTED
            ? BoardProbe::PROTECTED_HEALTH : BoardProbe::HEALTH;
        return observe(probe).utilization.value_or(std::numeric_limits<double>::quiet_NaN());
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

    BoardObservation observe(BoardProbe probe) const {
        const auto deadline = std::chrono::steady_clock::now() + FCC_LIFECYCLE_TRANSPORT_BUDGET;
        std::unique_lock<std::timed_mutex> lock(telemetry_mutex_, std::defer_lock);
        BoardObservation sample;
        if (!lock.try_lock_until(deadline) || !telemetry_worker_.submit(probe, deadline) ||
            !telemetry_worker_.collect(sample)) return {};
        return sample;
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
        if (std::chrono::steady_clock::now() >= request.deadline) return StatusCode::ERROR_TIMEOUT;
        if (transaction_ == std::numeric_limits<uint64_t>::max()) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        request.channel_id = connection_->channel_id;
        request.device_id = connection_->device_id;
        request.transaction = ++transaction_;

        BoardExchange job{request, nullptr, std::nullopt, require_healthy, require_memory_protection};
        try {
            if (request.aircraft) job.aircraft = std::make_unique<AircraftConfiguration>(*request.aircraft);
            if (request.input) job.input = *request.input;
        } catch (const std::bad_alloc&) {
            return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
        }
        job.request.aircraft = nullptr;
        job.request.input = nullptr;
        FCCBoardReply reply;
        if (!exchange_worker_.submit(std::move(job), request.deadline) ||
            !exchange_worker_.collect(reply) ||
            std::chrono::steady_clock::now() >= request.deadline) return StatusCode::ERROR_TIMEOUT;
        if (reply.status == StatusCode::SUCCESS && output) *output = reply;
        return reply.status;
    }

    StatusCode fail(StatusCode status) {
        state_.store(State::FAULTED, std::memory_order_release);
        return status;
    }

    const std::shared_ptr<BoardConnection> connection_;
    const AircraftConfiguration aircraft_;
    mutable std::timed_mutex telemetry_mutex_;
    FCCProcessorWorker<BoardExchange, FCCBoardReply> exchange_worker_;
    mutable FCCProcessorWorker<BoardProbe, BoardObservation> telemetry_worker_;
    mutable std::mutex operation_mutex_;
    mutable std::mutex target_mutex_;
    std::optional<FCCBoardTargets> targets_;
    uint64_t transaction_ = 0;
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
        auto processor = std::make_shared<FCCBoardControlProcessor>(channel,
                                                                    std::move(port));
        if (!processor->isPhysicalProcessor() ||
            !std::isfinite(processor->getUtilizationPercent())) return {};
        return processor;
    } catch (...) {
        return {};
    }
}

}
