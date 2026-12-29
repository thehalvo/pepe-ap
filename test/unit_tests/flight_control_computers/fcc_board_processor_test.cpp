#include "fcc_board_processor.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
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
    FCCBoardProcessorTestPort(std::string identity, int channel_id, uint32_t device_id)
        : identity_(std::move(identity)) {
        health_.channel_id = channel_id;
        health_.device_id = device_id;
        health_.busy_ticks = 25;
        health_.total_ticks = 100;
        health_.hardware_healthy = true;
        health_.memory_protected = true;
    }

    std::string processorIdentity() const override { return identity_; }

    bool readHealth(FCCBoardHealthSample& sample) const noexcept override {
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

    std::string identity_;
    mutable FCCBoardHealthSample health_;
    bool health_available_ = true;
    StatusCode transport_status = StatusCode::SUCCESS;
    StatusCode reply_status = StatusCode::SUCCESS;
    std::function<void(const FCCBoardRequest&, FCCBoardReply&)> reply_mutator;
    std::vector<ObservedRequest> requests;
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

}
}
