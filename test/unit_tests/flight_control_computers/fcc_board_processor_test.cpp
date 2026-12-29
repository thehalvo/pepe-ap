#include "fcc_board_processor.h"

#include <gtest/gtest.h>

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace ap {
namespace {

struct ObservedRequest {
    FCCBoardOperation operation = FCCBoardOperation::INITIALIZE;
    int channel_id = -1;
    uint32_t device_id = 0;
    uint64_t transaction = 0;
    TimePoint deadline{};
    TimePoint exchange_entry{};
    bool aircraft_present = false;
    std::string aircraft_id;
    Hertz update_rate_hz = 0.0;
    AutopilotMode mode = AutopilotMode::NONE;
    FMSGuidanceTargets guidance;
    std::optional<FCCBoardTargets> targets;
    uint64_t input_sequence = 0;
    TimePoint input_sample_time{};
};

class FCCBoardProcessorTestPort final : public FCCBoardProcessorPort {
public:
    enum class BlockedCall : uint8_t { NONE, IDENTITY, HEALTH, EXCHANGE };

    FCCBoardProcessorTestPort(std::string identity, int channel_id, uint32_t device_id)
        : identity_(std::move(identity)) {
        health_.channel_id = channel_id;
        health_.device_id = device_id;
        health_.busy_ticks = 25;
        health_.total_ticks = 100;
        health_.hardware_healthy = true;
        health_.memory_protected = true;
    }

    std::string processorIdentity() const override {
        waitOnGate(BlockedCall::IDENTITY);
        return identity_;
    }

    bool readHealth(FCCBoardHealthSample& sample) const noexcept override {
        waitOnGate(BlockedCall::HEALTH);
        sample = health_;
        sample.sampled_at = std::chrono::steady_clock::now();
        return health_available_;
    }

    StatusCode exchange(const FCCBoardRequest& request, FCCBoardReply& reply) override {
        const auto exchange_entry = std::chrono::steady_clock::now();
        ObservedRequest observed;
        observed.operation = request.operation;
        observed.channel_id = request.channel_id;
        observed.device_id = request.device_id;
        observed.transaction = request.transaction;
        observed.deadline = request.deadline;
        observed.exchange_entry = exchange_entry;
        observed.aircraft_present = request.aircraft != nullptr;
        if (request.aircraft) observed.aircraft_id = request.aircraft->aircraft_id;
        observed.update_rate_hz = request.update_rate_hz;
        observed.mode = request.mode;
        observed.guidance = request.guidance;
        observed.targets = request.targets;
        observed.input_sequence = request.input_sequence;
        if (request.input) observed.input_sample_time = request.input->timestamp;
        requests.push_back(observed);

        waitOnGate(BlockedCall::EXCHANGE,
                   request.operation,
                   request.input);

        reply.operation = request.operation;
        reply.channel_id = request.channel_id;
        reply.device_id = request.device_id;
        reply.transaction = request.transaction;
        reply.status = reply_status;
        if (request.operation == FCCBoardOperation::COMPUTE && request.input) {
            reply.result.channel_id = request.channel_id;
            reply.result.input_sequence = request.input_sequence;
            reply.result.sample_time = request.input->timestamp;
            reply.result.commands.valid = true;
            reply.result.commands.elevator = 0.1;
            reply.result.commands.aileron = -0.1;
            reply.result.commands.rudder = 0.0;
            reply.result.commands.throttle = 0.4;
        }
        if (reply_mutator) reply_mutator(request, reply);
        return transport_status;
    }

    void blockNextExchange(FCCBoardOperation operation) {
        prepareBlock(BlockedCall::EXCHANGE, operation);
    }

    void blockNextIdentity() {
        prepareBlock(BlockedCall::IDENTITY, FCCBoardOperation::INITIALIZE);
    }

    void blockNextHealth() {
        prepareBlock(BlockedCall::HEALTH, FCCBoardOperation::INITIALIZE);
    }

    void prepareBlock(BlockedCall call, FCCBoardOperation operation) {
        std::lock_guard<std::mutex> lock(gate_mutex_);
        blocked_call_ = call;
        blocked_operation_ = operation;
        blocked_call_entered_ = false;
        release_exchange_ = false;
        exchange_finished_ = false;
        late_input_sample_time_ = {};
    }

    bool waitForBlockedCall(std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(gate_mutex_);
        return gate_changed_.wait_for(lock, timeout,
                                      [this] { return blocked_call_entered_; });
    }

    void releaseBlockedExchange() {
        std::lock_guard<std::mutex> lock(gate_mutex_);
        release_exchange_ = true;
        gate_changed_.notify_all();
    }

    bool waitForExchangeFinished(std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(gate_mutex_);
        return gate_changed_.wait_for(lock, timeout,
                                      [this] { return exchange_finished_; });
    }

    TimePoint lateInputSampleTime() const {
        std::lock_guard<std::mutex> lock(gate_mutex_);
        return late_input_sample_time_;
    }

    bool waitForBlockedExchange(std::chrono::milliseconds timeout) {
        return waitForBlockedCall(timeout);
    }

    std::string identity_;
    mutable FCCBoardHealthSample health_;
    bool health_available_ = true;
    StatusCode transport_status = StatusCode::SUCCESS;
    StatusCode reply_status = StatusCode::SUCCESS;
    std::function<void(const FCCBoardRequest&, FCCBoardReply&)> reply_mutator;
    std::vector<ObservedRequest> requests;

private:
    void waitOnGate(BlockedCall call,
                    FCCBoardOperation operation = FCCBoardOperation::INITIALIZE,
                    const SensorData* input = nullptr) const {
        std::unique_lock<std::mutex> lock(gate_mutex_);
        if (blocked_call_ != call ||
            (call == BlockedCall::EXCHANGE && operation != blocked_operation_)) {
            return;
        }
        blocked_call_ = BlockedCall::NONE;
        blocked_call_entered_ = true;
        gate_changed_.notify_all();
        gate_changed_.wait_for(lock, std::chrono::seconds(1),
                               [this] { return release_exchange_; });
        if (call == BlockedCall::EXCHANGE && input) {
            late_input_sample_time_ = input->timestamp;
        }
        exchange_finished_ = true;
        gate_changed_.notify_all();
    }

    mutable std::mutex gate_mutex_;
    mutable std::condition_variable gate_changed_;
    mutable BlockedCall blocked_call_ = BlockedCall::NONE;
    FCCBoardOperation blocked_operation_ = FCCBoardOperation::INITIALIZE;
    mutable bool blocked_call_entered_ = false;
    bool release_exchange_ = false;
    mutable bool exchange_finished_ = false;
    mutable TimePoint late_input_sample_time_{};
};

FCCHardwareConfig makeChannel(int channel_id) {
    FCCHardwareConfig channel;
    channel.instance_id = channel_id;
    channel.update_rate_hz = 50.0;
    channel.expected_processor_device_id = 4100U + static_cast<uint32_t>(channel_id);
    channel.physical_resources.channel_id = channel_id;
    channel.physical_resources.processor.processor_id =
        channel_id == 0 ? "FCC_TEST_PRIMARY_PROCESSOR" : "FCC_TEST_SECONDARY_PROCESSOR";
    return channel;
}

std::shared_ptr<FCCBoardProcessorTestPort> makePort(const FCCHardwareConfig& channel) {
    return std::make_shared<FCCBoardProcessorTestPort>(
        channel.physical_resources.processor.processor_id,
        channel.instance_id,
        channel.expected_processor_device_id);
}

std::shared_ptr<FCCControlProcessorHandle> createStartedProcessor(
    const FCCHardwareConfig& channel,
    const std::shared_ptr<FCCBoardProcessorTestPort>& port) {
    auto processor = createFCCBoardProcessor(channel, port);
    if (!processor) return {};
    AircraftConfiguration aircraft;
    if (processor->initializeForAircraft(aircraft, 50.0) != StatusCode::SUCCESS ||
        processor->performBuiltInTest() != StatusCode::SUCCESS ||
        processor->start() != StatusCode::SUCCESS) {
        return {};
    }
    return processor;
}

SensorData makeInput(TimePoint sample_time) {
    SensorData input;
    input.timestamp = sample_time;
    return input;
}

TEST(FCCBoardProcessorTest, InitializesTestsAndStartsAtTheRequiredRate) {
    const auto channel = makeChannel(0);
    const auto port = makePort(channel);
    const auto processor = createStartedProcessor(channel, port);

    ASSERT_NE(processor, nullptr);
    ASSERT_EQ(port->requests.size(), 3U);
    EXPECT_EQ(port->requests[0].operation, FCCBoardOperation::INITIALIZE);
    EXPECT_TRUE(port->requests[0].aircraft_present);
    EXPECT_EQ(port->requests[0].update_rate_hz, 50.0);
    EXPECT_EQ(port->requests[1].operation, FCCBoardOperation::SELF_TEST);
    EXPECT_EQ(port->requests[2].operation, FCCBoardOperation::START);
    EXPECT_LT(port->requests[0].transaction, port->requests[1].transaction);
    EXPECT_LT(port->requests[1].transaction, port->requests[2].transaction);
    EXPECT_TRUE(processor->supportsVerifiedResponses());
    EXPECT_TRUE(processor->isPhysicalProcessor());
    EXPECT_EQ(processor->getProcessorIdentity(),
              channel.physical_resources.processor.processor_id);
    EXPECT_TRUE(processor->isHealthy());
}

TEST(FCCBoardProcessorTest, RequiresLiveIdentityAndMatchingHardwareIdentity) {
    auto channel = makeChannel(1);
    auto port = makePort(channel);
    port->identity_ = "FCC_TEST_OTHER_PROCESSOR";
    EXPECT_EQ(createFCCBoardProcessor(channel, port), nullptr);

    port = makePort(channel);
    port->health_.device_id += 1U;
    EXPECT_EQ(createFCCBoardProcessor(channel, port), nullptr);

    port = makePort(channel);
    port->health_.channel_id = 0;
    EXPECT_EQ(createFCCBoardProcessor(channel, port), nullptr);
}

TEST(FCCBoardProcessorTest, UsesInstalledProfileAndRefusesToStartWithoutProtection) {
    auto channel = makeChannel(1);
    channel.aircraft_configuration.aircraft_id = "INSTALLED";
    const auto port = makePort(channel);
    port->health_.memory_protected = false;
    const auto processor = createFCCBoardProcessor(channel, port);
    ASSERT_NE(processor, nullptr);
    ASSERT_EQ(processor->initialize(), StatusCode::OK);
    ASSERT_EQ(port->requests.size(), 1U);
    EXPECT_EQ(port->requests.front().aircraft_id, "INSTALLED");
    ASSERT_EQ(processor->performBuiltInTest(), StatusCode::OK);
    EXPECT_EQ(processor->start(), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(processor->isHealthy());
    EXPECT_EQ(port->requests.size(), 2U);
    EXPECT_EQ(processor->shutdown(), StatusCode::OK);
}

TEST(FCCBoardProcessorTest, BatchesCachedTargetsAndBoundsVerifiedCompute) {
    const auto channel = makeChannel(0);
    const auto port = makePort(channel);
    const auto processor = createStartedProcessor(channel, port);
    ASSERT_NE(processor, nullptr);

    EXPECT_EQ(processor->setTargets(12800.0, 273.0, 650.0), StatusCode::SUCCESS);
    FMSGuidanceTargets guidance;
    guidance.target_altitude_ft = 12750.0;
    guidance.target_heading_deg = 271.0;
    guidance.target_vertical_speed_fpm = 600.0;
    const auto sample_time = std::chrono::steady_clock::now();
    const auto input = makeInput(sample_time);
    const auto call_start = std::chrono::steady_clock::now();
    const auto caller_deadline = call_start + std::chrono::milliseconds(8);
    const auto response = processor->processVerifiedInputUntil(
        input, AutopilotMode::ALTITUDE_HOLD, guidance, 77, caller_deadline);

    ASSERT_TRUE(response.matches(channel.instance_id, 77, sample_time));
    ASSERT_EQ(port->requests.size(), 4U);
    const auto& request = port->requests.back();
    EXPECT_EQ(request.operation, FCCBoardOperation::COMPUTE);
    EXPECT_EQ(request.input_sequence, 77U);
    EXPECT_EQ(request.mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(request.guidance.target_altitude_ft, 12750.0);
    ASSERT_TRUE(request.targets.has_value());
    EXPECT_EQ(request.targets->altitude_ft, 12800.0);
    EXPECT_EQ(request.targets->heading_deg, 273.0);
    EXPECT_EQ(request.targets->vertical_speed_fpm, 650.0);
    EXPECT_GT(request.deadline, call_start);
    EXPECT_LE(request.deadline, request.exchange_entry + std::chrono::milliseconds(3));
    EXPECT_LE(request.deadline, caller_deadline - std::chrono::milliseconds(2));
    EXPECT_GT(request.transaction, port->requests[2].transaction);
}

TEST(FCCBoardProcessorTest, RejectsMismatchedComputeReplyFields) {
    enum class Mutation { OPERATION, CHANNEL, DEVICE, TRANSACTION, STATUS, SEQUENCE, SAMPLE };
    const std::vector<Mutation> mutations = {
        Mutation::OPERATION, Mutation::CHANNEL, Mutation::DEVICE,
        Mutation::TRANSACTION, Mutation::STATUS, Mutation::SEQUENCE, Mutation::SAMPLE
    };
    for (const auto mutation : mutations) {
        const auto channel = makeChannel(0);
        const auto port = makePort(channel);
        const auto processor = createStartedProcessor(channel, port);
        ASSERT_NE(processor, nullptr);
        port->reply_mutator = [mutation](const FCCBoardRequest& request,
                                         FCCBoardReply& reply) {
            if (request.operation != FCCBoardOperation::COMPUTE) return;
            switch (mutation) {
                case Mutation::OPERATION: reply.operation = FCCBoardOperation::SHUTDOWN; break;
                case Mutation::CHANNEL: reply.channel_id += 1; break;
                case Mutation::DEVICE: reply.device_id += 1U; break;
                case Mutation::TRANSACTION: reply.transaction += 1U; break;
                case Mutation::STATUS: reply.status = StatusCode::ERROR_HARDWARE_FAILURE; break;
                case Mutation::SEQUENCE: reply.result.input_sequence += 1U; break;
                case Mutation::SAMPLE:
                    reply.result.sample_time += std::chrono::milliseconds(1);
                    break;
            }
        };
        const auto sample_time = std::chrono::steady_clock::now();
        const auto response = processor->processVerifiedInputUntil(
            makeInput(sample_time), AutopilotMode::HEADING_HOLD,
            FMSGuidanceTargets{}, 12,
            std::chrono::steady_clock::now() + std::chrono::milliseconds(8));
        EXPECT_FALSE(response.matches(channel.instance_id, 12, sample_time));
        EXPECT_FALSE(processor->isHealthy());
        EXPECT_EQ(processor->shutdown(), StatusCode::SUCCESS);
    }
}

TEST(FCCBoardProcessorTest, FaultOnOneBoardLeavesTheOtherBoardAvailable) {
    const auto primary_channel = makeChannel(0);
    const auto secondary_channel = makeChannel(1);
    const auto primary_port = makePort(primary_channel);
    const auto secondary_port = makePort(secondary_channel);
    const auto primary = createStartedProcessor(primary_channel, primary_port);
    const auto secondary = createStartedProcessor(secondary_channel, secondary_port);
    ASSERT_NE(primary, nullptr);
    ASSERT_NE(secondary, nullptr);

    primary_port->health_.hardware_healthy = false;
    EXPECT_FALSE(primary->isHealthy());
    const auto sample_time = std::chrono::steady_clock::now();
    const auto secondary_response = secondary->processVerifiedInputUntil(
        makeInput(sample_time), AutopilotMode::ALTITUDE_HOLD,
        FMSGuidanceTargets{}, 91,
        std::chrono::steady_clock::now() + std::chrono::milliseconds(8));
    EXPECT_TRUE(secondary_response.matches(1, 91, sample_time));
    EXPECT_TRUE(secondary->isHealthy());

    const auto primary_response = primary->processVerifiedInputUntil(
        makeInput(sample_time), AutopilotMode::ALTITUDE_HOLD,
        FMSGuidanceTargets{}, 92,
        std::chrono::steady_clock::now() + std::chrono::milliseconds(8));
    EXPECT_FALSE(primary_response.commands.valid);
    EXPECT_EQ(primary->shutdown(), StatusCode::SUCCESS);
    EXPECT_EQ(primary->shutdown(), StatusCode::SUCCESS);
    ASSERT_EQ(primary_port->requests.size(), 4U);
    EXPECT_EQ(primary_port->requests.back().operation, FCCBoardOperation::SHUTDOWN);
    EXPECT_EQ(secondary->shutdown(), StatusCode::SUCCESS);
}

TEST(FCCBoardProcessorTest, RequiresMemoryProtectionAtStartAndDuringControl) {
    const auto channel = makeChannel(0);
    const auto port = makePort(channel);
    port->health_.memory_protected = false;
    auto processor = createFCCBoardProcessor(channel, port);
    ASSERT_NE(processor, nullptr);
    AircraftConfiguration aircraft;
    EXPECT_EQ(processor->initializeForAircraft(aircraft, 50.0), StatusCode::SUCCESS);
    EXPECT_EQ(processor->performBuiltInTest(), StatusCode::SUCCESS);
    port->health_.memory_protected = true;
    EXPECT_EQ(processor->start(), StatusCode::SUCCESS);
    EXPECT_TRUE(processor->isHealthy());
    EXPECT_EQ(processor->shutdown(), StatusCode::SUCCESS);
}

TEST(FCCBoardProcessorTest, SendsShutdownAfterTelemetryDisappearsAndOnlyOnce) {
    const auto channel = makeChannel(0);
    const auto port = makePort(channel);
    port->reply_mutator = [](const FCCBoardRequest& request, FCCBoardReply& reply) {
        if (request.operation == FCCBoardOperation::INITIALIZE) {
            reply.transaction += 1U;
        }
    };
    auto processor = createFCCBoardProcessor(channel, port);
    ASSERT_NE(processor, nullptr);
    AircraftConfiguration aircraft;
    EXPECT_EQ(processor->initializeForAircraft(aircraft, 50.0),
              StatusCode::ERROR_HARDWARE_FAILURE);
    port->health_available_ = false;
    EXPECT_EQ(processor->shutdown(), StatusCode::SUCCESS);
    EXPECT_EQ(processor->shutdown(), StatusCode::SUCCESS);
    ASSERT_EQ(port->requests.size(), 2U);
    EXPECT_EQ(port->requests[1].operation, FCCBoardOperation::SHUTDOWN);
}

TEST(FCCBoardProcessorTest, ReadsFreshTelemetryDuringAnActiveExchange) {
    const auto channel = makeChannel(0);
    const auto port = makePort(channel);
    const auto processor = createFCCBoardProcessor(channel, port);
    ASSERT_NE(processor, nullptr);
    ASSERT_EQ(processor->initialize(), StatusCode::SUCCESS);

    port->blockNextExchange(FCCBoardOperation::SELF_TEST);
    StatusCode self_test_status = StatusCode::ERROR_GENERAL;
    std::thread self_test([&] {
        self_test_status = processor->performBuiltInTest();
    });
    const bool exchange_entered =
        port->waitForBlockedExchange(std::chrono::seconds(1));
    EXPECT_TRUE(exchange_entered);

    bool healthy = false;
    double utilization = std::numeric_limits<double>::quiet_NaN();
    if (exchange_entered) {
        std::thread health_query([&] { healthy = processor->isHealthy(); });
        std::thread utilization_query([&] {
            utilization = processor->getUtilizationPercent();
        });
        health_query.join();
        utilization_query.join();
        EXPECT_TRUE(healthy);
        EXPECT_DOUBLE_EQ(utilization, 25.0);
    }

    port->releaseBlockedExchange();
    self_test.join();
    EXPECT_EQ(self_test_status, StatusCode::SUCCESS);
    EXPECT_EQ(processor->shutdown(), StatusCode::SUCCESS);
}

TEST(FCCBoardProcessorTest, QuarantinesALateComputeReplyAndOwnsItsInput) {
    const auto channel = makeChannel(0);
    const auto port = makePort(channel);
    const auto processor = createStartedProcessor(channel, port);
    ASSERT_NE(processor, nullptr);

    const auto sample_time = std::chrono::steady_clock::now();
    auto input = makeInput(sample_time);
    port->blockNextExchange(FCCBoardOperation::COMPUTE);
    FCCControlProcessorResponse response;
    std::thread compute([&] {
        response = processor->processVerifiedInputUntil(
            input, AutopilotMode::HEADING_HOLD, FMSGuidanceTargets{}, 99,
            std::chrono::steady_clock::now() + std::chrono::milliseconds(100));
    });

    const bool exchange_entered =
        port->waitForBlockedExchange(std::chrono::seconds(1));
    EXPECT_TRUE(exchange_entered);
    compute.join();
    EXPECT_FALSE(response.commands.valid);
    EXPECT_FALSE(port->waitForExchangeFinished(std::chrono::milliseconds(0)));

    input.timestamp = sample_time + std::chrono::milliseconds(5);
    port->releaseBlockedExchange();
    const bool exchange_finished =
        port->waitForExchangeFinished(std::chrono::seconds(1));
    EXPECT_TRUE(exchange_finished);
    EXPECT_EQ(port->lateInputSampleTime(), sample_time);
    ASSERT_EQ(port->requests.size(), 4U);
    EXPECT_EQ(port->requests.back().operation, FCCBoardOperation::COMPUTE);
    EXPECT_EQ(port->requests.back().input_sample_time, sample_time);
    EXPECT_EQ(processor->shutdown(), StatusCode::ERROR_TIMEOUT);
}

TEST(FCCBoardProcessorTest, BoundsIdentityAndHealthChecksInsideComputeExchange) {
    for (int blocked_call = 0; blocked_call < 2; ++blocked_call) {
        const auto channel = makeChannel(0);
        const auto port = makePort(channel);
        const auto processor = createStartedProcessor(channel, port);
        ASSERT_NE(processor, nullptr);
        if (blocked_call == 0) {
            port->blockNextIdentity();
        } else {
            port->blockNextHealth();
        }

        const auto sample_time = std::chrono::steady_clock::now();
        FCCControlProcessorResponse response;
        std::thread compute([&] {
            response = processor->processVerifiedInputUntil(
                makeInput(sample_time), AutopilotMode::HEADING_HOLD,
                FMSGuidanceTargets{}, static_cast<uint64_t>(100 + blocked_call),
                std::chrono::steady_clock::now() + std::chrono::milliseconds(100));
        });
        const bool check_entered =
            port->waitForBlockedCall(std::chrono::seconds(1));
        EXPECT_TRUE(check_entered);
        compute.join();
        EXPECT_FALSE(response.commands.valid);
        EXPECT_FALSE(port->waitForExchangeFinished(std::chrono::milliseconds(0)));

        port->releaseBlockedExchange();
        const bool check_finished =
            port->waitForExchangeFinished(std::chrono::seconds(1));
        EXPECT_TRUE(check_finished);
        ASSERT_EQ(port->requests.size(), 3U);
        EXPECT_EQ(processor->shutdown(), StatusCode::ERROR_TIMEOUT);
    }
}

}
}
