#include "fcc_processor_execution.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>

namespace ap {
namespace {

using namespace std::chrono_literals;

class TestControlProcessor final : public FCCControlProcessorHandle {
public:
    StatusCode initialize() override { return StatusCode::SUCCESS; }
    StatusCode performBuiltInTest() override { return StatusCode::SUCCESS; }
    StatusCode start() override { return StatusCode::SUCCESS; }
    StatusCode shutdown() override { return StatusCode::SUCCESS; }

    ControlCommands processSensorData(const SensorData&,
                                      AutopilotMode,
                                      const FMSGuidanceTargets&,
                                      uint64_t) override {
        return {};
    }

    bool supportsVerifiedResponses() const override { return true; }

    FCCControlProcessorResponse processVerifiedInputUntil(
        const SensorData& input,
        AutopilotMode,
        const FMSGuidanceTargets&,
        uint64_t sequence,
        TimePoint deadline) override {
        ++process_calls;
        process_entered.store(true, std::memory_order_release);
        last_deadline = deadline;
        if (process_delay.count() > 0) {
            std::this_thread::sleep_for(process_delay);
        }
        FCCControlProcessorResponse response;
        response.channel_id = channel_id;
        response.input_sequence = stale_response ? sequence + 1 : sequence;
        response.sample_time = input.timestamp;
        response.commands.valid = true;
        return response;
    }

    StatusCode setTargets(Feet altitude,
                          Degrees heading,
                          double vertical_speed) override {
        ++target_calls;
        last_altitude = altitude;
        last_heading = heading;
        last_vertical_speed = vertical_speed;
        target_entered.store(true, std::memory_order_release);
        if (target_delay.count() > 0) {
            std::this_thread::sleep_for(target_delay);
        }
        return target_status;
    }

    bool isHealthy() const override {
        ++health_calls;
        if (health_delay.count() > 0) {
            std::this_thread::sleep_for(health_delay);
        }
        return healthy;
    }

    bool isPhysicalProcessor() const override { return true; }
    std::string getProcessorIdentity() const override { return "test processor"; }
    double getUtilizationPercent() const override { return 0.0; }

    int channel_id = 2;
    bool healthy = true;
    bool stale_response = false;
    StatusCode target_status = StatusCode::SUCCESS;
    std::chrono::milliseconds target_delay{0};
    std::chrono::milliseconds process_delay{0};
    std::chrono::milliseconds health_delay{0};
    std::atomic<unsigned> target_calls{0};
    mutable std::atomic<unsigned> health_calls{0};
    std::atomic<unsigned> process_calls{0};
    std::atomic<bool> target_entered{false};
    std::atomic<bool> process_entered{false};
    Feet last_altitude = 0.0;
    Degrees last_heading = 0.0;
    double last_vertical_speed = 0.0;
    TimePoint last_deadline{};
};

SensorData makeInput() {
    SensorData input;
    input.timestamp = std::chrono::steady_clock::now();
    return input;
}

bool waitForFlag(const std::atomic<bool>& flag, TimePoint deadline) {
    while (!flag.load(std::memory_order_acquire) &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(1ms);
    }
    return flag.load(std::memory_order_acquire);
}

bool waitForInactive(const FCCProcessorExecution& execution, TimePoint deadline) {
    while (execution.active() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(1ms);
    }
    return !execution.active();
}

TEST(FCCProcessorExecutionTest, TargetStallPreventsTheControlCall) {
    RecordProperty("requirements",
                   "PR-FCC-01 PR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-08");
    auto processor = std::make_shared<TestControlProcessor>();
    processor->target_delay = 250ms;
    FCCProcessorExecution execution(processor, processor->channel_id);
    const SensorData input = makeInput();
    const TimePoint deadline = std::chrono::steady_clock::now() + 150ms;
    FMSGuidanceTargets guidance;
    guidance.target_altitude_ft = 12000.0;
    guidance.target_heading_deg = 180.0;
    guidance.target_vertical_speed_fpm = 500.0;

    ASSERT_TRUE(execution.submitControl(input, AutopilotMode::CLIMB,
                                        guidance, 41, true, deadline));
    ASSERT_TRUE(waitForFlag(processor->target_entered,
                            std::chrono::steady_clock::now() + 100ms));
    FCCControlProcessorResponse response;
    response.commands.valid = true;
    EXPECT_FALSE(execution.collect(response));
    EXPECT_FALSE(response.commands.valid);
    EXPECT_TRUE(execution.active());
    ASSERT_TRUE(waitForInactive(execution,
                                std::chrono::steady_clock::now() + 500ms));
    EXPECT_EQ(processor->target_calls.load(), 1U);
    EXPECT_EQ(processor->process_calls.load(), 0U);
    EXPECT_EQ(processor->health_calls.load(), 1U);
}

TEST(FCCProcessorExecutionTest, ComputeStallSkipsTheFinalHealthCall) {
    RecordProperty("requirements",
                   "PR-FCC-01 PR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-08");
    auto processor = std::make_shared<TestControlProcessor>();
    processor->process_delay = 250ms;
    FCCProcessorExecution execution(processor, processor->channel_id);
    const SensorData input = makeInput();
    const TimePoint deadline = std::chrono::steady_clock::now() + 150ms;

    ASSERT_TRUE(execution.submitControl(input, AutopilotMode::ALTITUDE_HOLD,
                                        FMSGuidanceTargets{}, 42, false,
                                        deadline));
    ASSERT_TRUE(waitForFlag(processor->process_entered,
                            std::chrono::steady_clock::now() + 100ms));
    FCCControlProcessorResponse response;
    response.commands.valid = true;
    EXPECT_FALSE(execution.collect(response));
    EXPECT_FALSE(response.commands.valid);
    ASSERT_TRUE(waitForInactive(execution,
                                std::chrono::steady_clock::now() + 500ms));
    EXPECT_EQ(processor->process_calls.load(), 1U);
    EXPECT_EQ(processor->health_calls.load(), 1U);
}

TEST(FCCProcessorExecutionTest, RejectsAStaleProcessorReply) {
    RecordProperty("requirements",
                   "PR-FCC-01 PR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-08");
    auto processor = std::make_shared<TestControlProcessor>();
    processor->stale_response = true;
    FCCProcessorExecution execution(processor, processor->channel_id);
    const SensorData input = makeInput();
    const TimePoint deadline = std::chrono::steady_clock::now() + 1s;
    FCCControlProcessorResponse response;
    response.commands.valid = true;

    ASSERT_TRUE(execution.submitControl(input, AutopilotMode::HEADING_HOLD,
                                        FMSGuidanceTargets{}, 43, false,
                                        deadline));
    EXPECT_FALSE(execution.collect(response));
    EXPECT_FALSE(response.commands.valid);
    EXPECT_EQ(processor->process_calls.load(), 1U);
    EXPECT_EQ(processor->health_calls.load(), 2U);
}

TEST(FCCProcessorExecutionTest, AppliesTargetsAndComputesWithinTheSuppliedDeadline) {
    RecordProperty("requirements",
                   "PR-FCC-01 PR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-08");
    auto processor = std::make_shared<TestControlProcessor>();
    FCCProcessorExecution execution(processor, processor->channel_id);
    const SensorData input = makeInput();
    const TimePoint deadline = std::chrono::steady_clock::now() + 1s;
    FMSGuidanceTargets guidance;
    guidance.target_altitude_ft = 18000.0;
    guidance.target_heading_deg = 270.0;
    guidance.target_vertical_speed_fpm = 700.0;
    FCCControlProcessorResponse response;

    ASSERT_TRUE(execution.submitControl(input, AutopilotMode::CLIMB,
                                        guidance, 44, true, deadline));
    ASSERT_TRUE(execution.collect(response));
    EXPECT_TRUE(response.matches(processor->channel_id, 44, input.timestamp));
    EXPECT_EQ(processor->health_calls.load(), 2U);
    EXPECT_EQ(processor->target_calls.load(), 1U);
    EXPECT_EQ(processor->process_calls.load(), 1U);
    EXPECT_EQ(processor->last_altitude, guidance.target_altitude_ft);
    EXPECT_EQ(processor->last_heading, guidance.target_heading_deg);
    EXPECT_EQ(processor->last_vertical_speed,
              guidance.target_vertical_speed_fpm);
    EXPECT_EQ(processor->last_deadline, deadline);
}

TEST(FCCProcessorExecutionTest, StandaloneTargetRequestOnlyCallsSetTargets) {
    RecordProperty("requirements",
                   "PR-FCC-01 PR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-08");
    auto processor = std::make_shared<TestControlProcessor>();
    FCCProcessorExecution execution(processor, processor->channel_id);
    const TimePoint deadline = std::chrono::steady_clock::now() + 1s;
    FCCControlProcessorResponse response;
    response.commands.valid = true;

    ASSERT_TRUE(execution.submitTargets(15000.0, 90.0, -400.0, deadline));
    EXPECT_TRUE(execution.collect(response));
    EXPECT_FALSE(response.commands.valid);
    EXPECT_EQ(processor->target_calls.load(), 1U);
    EXPECT_EQ(processor->health_calls.load(), 0U);
    EXPECT_EQ(processor->process_calls.load(), 0U);
    EXPECT_EQ(processor->last_altitude, 15000.0);
    EXPECT_EQ(processor->last_heading, 90.0);
    EXPECT_EQ(processor->last_vertical_speed, -400.0);
}

}
}
