#include "arinc_429_interface.h"
#include "arinc_629_interface.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>
#include <vector>

namespace {

using avionics::ARINC429DataRate;
using avionics::ARINC429Interface;
using avionics::ARINC429Label;
using avionics::ARINC429LabelHandler;
using avionics::ARINC429SSM;
using avionics::ARINC429Word;
using avionics::ARINC629Interface;
using avionics::ARINC629Message;
using avionics::ARINC629MessageHandler;
using avionics::ARINC629MessageID;
using avionics::ARINC629Priority;
using avionics::StatusCode;
using namespace std::chrono_literals;

template <typename Predicate>
bool waitUntil(Predicate predicate, std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (predicate()) return true;
        std::this_thread::sleep_for(1ms);
    }
    return predicate();
}

class ARINC429TransportTimingTest : public ::testing::Test {
protected:
    void SetUp() override {
        config.port_name = "timing_429_sim";
        interface = avionics::createARINC429Interface(config);
    }

    void TearDown() override {
        if (interface) interface->shutdown();
    }

    ARINC429Interface::Config config;
    std::unique_ptr<ARINC429Interface> interface;
};

class ARINC629TransportTimingTest : public ::testing::Test {
protected:
    void SetUp() override {
        config.port_name = "timing_629_sim";
        interface = avionics::createARINC629Interface(config);
    }

    void TearDown() override {
        if (interface) interface->shutdown();
    }

    ARINC629Interface::Config config;
    std::unique_ptr<ARINC629Interface> interface;
};

TEST(ARINCTransportTimingTest, AcceptsBudgetBoundaryAndRejectsOverrun) {
    RecordProperty("requirements", "IR-SIF-01 IR-SIF-02 PR-SIF-01");
    const auto budget = std::chrono::duration_cast<std::chrono::steady_clock::duration>(50ms);
    const auto tick = std::chrono::steady_clock::duration{1};

    EXPECT_TRUE(avionics::transport_timing::isLatencyWithinBudget(budget - tick, budget));
    EXPECT_TRUE(avionics::transport_timing::isLatencyWithinBudget(budget, budget));
    EXPECT_FALSE(avionics::transport_timing::isLatencyWithinBudget(budget + tick, budget));
    EXPECT_FALSE(avionics::transport_timing::isLatencyWithinBudget(-tick, budget));
    EXPECT_TRUE(avionics::transport_timing::meetsTransportDeadline(10ms, 10ms));
    EXPECT_FALSE(avionics::transport_timing::meetsTransportDeadline(10ms + tick, 10ms));
    EXPECT_TRUE(avionics::transport_timing::meetsTransportDeadline(50ms - tick, 100ms));
    EXPECT_FALSE(avionics::transport_timing::meetsTransportDeadline(50ms, 100ms));
}

TEST_F(ARINC429TransportTimingTest, CriticalLabelTimingIgnoresUnseenLabelsAndRecovers) {
    RecordProperty("requirements", "IR-SIF-01 PR-SIF-01 PR-SIF-05");
    config.enable_performance_monitoring = false;
    interface = avionics::createARINC429Interface(config);
    ASSERT_EQ(interface->initialize(), StatusCode::OK);
    EXPECT_TRUE(interface->isWithinPerformanceConstraints());

    std::atomic<uint32_t> handler_calls{0};
    const auto label = ARINC429Label::COMPUTED_AIRSPEED;
    ASSERT_EQ(interface->registerLabelHandler(
                  label,
                  ARINC429LabelHandler(
                      [&handler_calls](const ARINC429Word&) { handler_calls.fetch_add(1); },
                      10ms,
                      true)),
              StatusCode::OK);

    ARINC429Word first_word;
    first_word.setLabel(static_cast<uint8_t>(label));
    first_word.setData(2000);
    first_word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    first_word.calculateParity();
    first_word.timestamp = std::chrono::steady_clock::now() - 1s;
    ASSERT_EQ(interface->transmitWord(first_word), StatusCode::OK);

    ARINC429Word received_word;
    ASSERT_EQ(interface->receiveWord(received_word, 100ms), StatusCode::OK);
    EXPECT_EQ(received_word.timestamp, first_word.timestamp);
    ASSERT_TRUE(waitUntil([&] { return handler_calls.load() == 1; }, 100ms));
    EXPECT_TRUE(interface->isWithinPerformanceConstraints());
    ASSERT_TRUE(waitUntil([&] { return !interface->isWithinPerformanceConstraints(); }, 100ms));
    ASSERT_EQ(interface->shutdown(), StatusCode::OK);
    ASSERT_EQ(interface->initialize(), StatusCode::OK);
    EXPECT_TRUE(interface->isWithinPerformanceConstraints());

    ARINC429Word recovery_word;
    recovery_word.setLabel(static_cast<uint8_t>(label));
    recovery_word.setData(2100);
    recovery_word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    recovery_word.calculateParity();
    ASSERT_EQ(interface->transmitWord(recovery_word), StatusCode::OK);
    ASSERT_EQ(interface->receiveWord(received_word, 100ms), StatusCode::OK);
    ASSERT_TRUE(waitUntil([&] { return handler_calls.load() == 2; }, 100ms));
    ASSERT_TRUE(waitUntil([&] { return interface->isWithinPerformanceConstraints(); }, 100ms));

    EXPECT_EQ(interface->getPerformanceMetrics().timing_violations.load(), 0U);
    EXPECT_GT(interface->getPerformanceMetrics().max_transport_latency_us.load(), 0);
    EXPECT_LT(interface->getPerformanceMetrics().max_transport_latency_us.load(), 50000);
}

TEST_F(ARINC429TransportTimingTest, RejectsTransportDeadlineBelowWordWireTime) {
    RecordProperty("requirements", "IR-SIF-01 PR-SIF-01");
    config.data_rate = ARINC429DataRate::LOW_SPEED;
    config.tx_timeout = 1ms;
    interface = avionics::createARINC429Interface(config);
    ASSERT_EQ(interface->initialize(), StatusCode::OK);

    EXPECT_FALSE(interface->isWithinPerformanceConstraints());
    EXPECT_FALSE(interface->isHealthy());
    EXPECT_EQ(interface->detectFaults(), StatusCode::WARNING);
}

TEST_F(ARINC629TransportTimingTest, CriticalMessageTimingIgnoresUnseenMessagesAndRecovers) {
    RecordProperty("requirements", "IR-SIF-02 PR-SIF-05");
    config.fault_detection_timeout = 5ms;
    interface = avionics::createARINC629Interface(config);
    ASSERT_EQ(interface->initialize(), StatusCode::OK);
    EXPECT_TRUE(interface->isWithinPerformanceConstraints());

    std::atomic<uint32_t> handler_calls{0};
    ASSERT_EQ(interface->registerMessageHandler(
                  ARINC629MessageID::SYSTEM_STATUS,
                  ARINC629MessageHandler(
                      [&handler_calls](const ARINC629Message&) { handler_calls.fetch_add(1); },
                      ARINC629Priority::HIGH,
                      10ms,
                      true)),
              StatusCode::OK);

    ARINC629Message first_message;
    first_message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::SYSTEM_STATUS);
    first_message.setData({0x01, 0x02, 0x03, 0x04});
    first_message.timestamp = std::chrono::steady_clock::now() - 1s;
    ASSERT_EQ(interface->transmitMessage(first_message), StatusCode::OK);

    ARINC629Message received_message;
    ASSERT_EQ(interface->receiveMessage(received_message, 100ms), StatusCode::OK);
    EXPECT_EQ(received_message.timestamp, first_message.timestamp);
    ASSERT_TRUE(waitUntil([&] { return handler_calls.load() == 1; }, 100ms));
    EXPECT_TRUE(interface->isWithinPerformanceConstraints());
    ASSERT_TRUE(waitUntil([&] { return !interface->isWithinPerformanceConstraints(); }, 100ms));
    ASSERT_EQ(interface->shutdown(), StatusCode::OK);
    ASSERT_EQ(interface->initialize(), StatusCode::OK);
    EXPECT_TRUE(interface->isWithinPerformanceConstraints());

    ARINC629Message recovery_message;
    recovery_message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::SYSTEM_STATUS);
    recovery_message.setData({0x05, 0x06, 0x07, 0x08});
    ASSERT_EQ(interface->transmitMessage(recovery_message), StatusCode::OK);
    ASSERT_EQ(interface->receiveMessage(received_message, 100ms), StatusCode::OK);
    ASSERT_TRUE(waitUntil([&] { return handler_calls.load() == 2; }, 100ms));
    ASSERT_TRUE(waitUntil([&] { return interface->isWithinPerformanceConstraints(); }, 100ms));

    EXPECT_EQ(interface->getPerformanceMetrics().timing_violations.load(), 0U);
    EXPECT_GT(interface->getPerformanceMetrics().max_transport_latency_us.load(), 0);
    EXPECT_LT(interface->getPerformanceMetrics().max_transport_latency_us.load(), 50000);
}

TEST_F(ARINC629TransportTimingTest, EnforcesActualMessageTransmissionLimit) {
    RecordProperty("requirements", "IR-SIF-02");
    ASSERT_EQ(interface->initialize(), StatusCode::OK);

    ARINC629Message boundary_message;
    boundary_message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::SYSTEM_STATUS);
    boundary_message.setData(std::vector<uint8_t>(242, 0x5A));
    ASSERT_EQ(interface->transmitMessage(boundary_message), StatusCode::OK);

    ARINC629Message received_message;
    ASSERT_EQ(interface->receiveMessage(received_message, 100ms), StatusCode::OK);
    EXPECT_TRUE(interface->isWithinPerformanceConstraints());

    ARINC629Message over_limit_message;
    over_limit_message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::SYSTEM_STATUS);
    over_limit_message.setData(std::vector<uint8_t>(243, 0x5A));
    EXPECT_EQ(interface->transmitMessage(over_limit_message), StatusCode::INVALID_PARAMETER);
    EXPECT_FALSE(interface->isWithinPerformanceConstraints());
    EXPECT_EQ(interface->getPerformanceMetrics().timing_violations.load(), 1U);
    ASSERT_EQ(interface->shutdown(), StatusCode::OK);
    ASSERT_EQ(interface->initialize(), StatusCode::OK);
    EXPECT_TRUE(interface->isWithinPerformanceConstraints());

    ARINC629Message recovery_message;
    recovery_message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::SYSTEM_STATUS);
    recovery_message.setData({0x01, 0x02, 0x03, 0x04});
    ASSERT_EQ(interface->transmitMessage(recovery_message), StatusCode::OK);
    ASSERT_EQ(interface->receiveMessage(received_message, 100ms), StatusCode::OK);
    EXPECT_TRUE(interface->isWithinPerformanceConstraints());
}

TEST_F(ARINC629TransportTimingTest, RejectsInvalidMessageGaps) {
    RecordProperty("requirements", "IR-SIF-02");
    config.message_gap = ARINC629Interface::MIN_MESSAGE_GAP - 1us;
    interface = avionics::createARINC629Interface(config);
    EXPECT_EQ(interface->initialize(), StatusCode::INVALID_PARAMETER);

    config.message_gap = ARINC629Interface::BUS_CYCLE_TIME + 1us;
    interface = avionics::createARINC629Interface(config);
    EXPECT_EQ(interface->initialize(), StatusCode::INVALID_PARAMETER);
}

}
