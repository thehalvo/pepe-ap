#include "arinc_629_interface.h"
#include "flight_data_recorder_interface.h"
#include "maintenance_computer_interface.h"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstring>
#include <limits>
#include <numeric>
#include <string>
#include <vector>

namespace {

using ap::StatusCode;
using avionics::ARINC629Interface;
using avionics::ARINC629Message;
using avionics::ARINC629MessageID;
using namespace std::chrono_literals;

ARINC629Interface::Config recordingBus() {
    ARINC629Interface::Config config;
    config.port_name = "simulated_recording";
    return config;
}

TEST(RecordingTransport, PreservesEveryWordAcrossConsecutiveFrames) {
    RecordProperty("requirements", "DR-SIF-04 FR-SIF-08");
    ARINC629Interface bus(recordingBus());
    ASSERT_EQ(bus.initialize(), StatusCode::OK);
    std::array<uint32_t, ap::FDRFrame::FRAME_SIZE> original{};
    uint8_t sequence = 0;
    for (uint32_t frame = 0; frame < 2; ++frame) {
        std::iota(original.begin(), original.end(), 0x9F000A50U + frame);
        ASSERT_EQ(bus.transmitWords(ARINC629MessageID::FCC_STATUS, original.data(), original.size()),
                  StatusCode::OK);
        decltype(original) received{};
        size_t count = 0;
        while (count < received.size()) {
            ARINC629Message message;
            ASSERT_EQ(bus.receiveMessage(message, 250ms), StatusCode::OK);
            ASSERT_TRUE(message.validateCRC());
            ASSERT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS));
            EXPECT_EQ(message.header.sequence_number, sequence++);
            const auto bytes = message.header.data_length;
            ASSERT_GT(bytes, 0);
            ASSERT_EQ(bytes % sizeof(uint32_t), 0U);
            ASSERT_LE(bytes / sizeof(uint32_t), received.size() - count);
            EXPECT_LE(message.getTotalLength() * 8ULL * 1000000ULL,
                      ARINC629Interface::DATA_RATE_BPS *
                          static_cast<uint64_t>(ARINC629Interface::MAX_MESSAGE_TRANSMISSION_TIME.count()));
            std::memcpy(received.data() + count, message.data.data(), bytes);
            count += bytes / sizeof(uint32_t);
        }
        EXPECT_EQ(received, original);
    }
    EXPECT_EQ(bus.shutdown(), StatusCode::OK);
    EXPECT_EQ(bus.getPerformanceMetrics().messages_transmitted.load(), sequence);
    EXPECT_EQ(bus.getPerformanceMetrics().messages_received.load(), sequence);
}

TEST(RecordingTransport, RejectsPartialAdmissionBeforeConsumingSequenceNumbers) {
    RecordProperty("requirements", "DR-SIF-04 IR-SIF-06");
    auto config = recordingBus();
    config.tx_buffer_size = 1;
    ARINC629Interface bus(config);
    ASSERT_EQ(bus.initialize(), StatusCode::OK);
    constexpr auto id = ARINC629MessageID::MAINTENANCE_DATA;
    std::array<uint32_t, 64> words{0x12345, 0xA023, 0x197, 0x100};
    EXPECT_EQ(bus.transmitWords(id, nullptr, 1), StatusCode::INVALID_PARAMETER);
    EXPECT_EQ(bus.transmitWords(id, words.data(), 0), StatusCode::INVALID_PARAMETER);
    EXPECT_EQ(bus.transmitMessageData(id, {}), StatusCode::INVALID_PARAMETER);
    EXPECT_EQ(bus.transmitMessageData(id, std::vector<uint8_t>(256)), StatusCode::INVALID_PARAMETER);
    ASSERT_EQ(bus.transmitWords(id, words.data(), words.size()), StatusCode::ERROR_QUEUE_FULL);
    ASSERT_EQ(bus.transmitWords(id, words.data(), 4), StatusCode::OK);
    ARINC629Message message;
    ASSERT_EQ(bus.receiveMessage(message, 250ms), StatusCode::OK);
    EXPECT_TRUE(message.validateCRC());
    EXPECT_EQ(message.header.sequence_number, 0);
    ASSERT_EQ(message.header.data_length, 4 * sizeof(uint32_t));
    EXPECT_EQ(std::memcmp(message.data.data(), words.data(), message.header.data_length), 0);
    EXPECT_EQ(bus.receiveMessage(message, 5ms), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(bus.shutdown(), StatusCode::OK);
    EXPECT_EQ(bus.getPerformanceMetrics().messages_transmitted.load(), 1U);
    EXPECT_EQ(bus.getPerformanceMetrics().messages_received.load(), 1U);
}

TEST(RecordingTransport, DrainsAcceptedWordsAtShutdown) {
    RecordProperty("requirements", "DR-SIF-04");
    ARINC629Interface bus(recordingBus());
    ASSERT_EQ(bus.initialize(), StatusCode::OK);
    std::array<uint32_t, ap::FDRFrame::FRAME_SIZE> frame{};
    ASSERT_EQ(bus.transmitWords(ARINC629MessageID::FCC_STATUS, frame.data(), frame.size()), StatusCode::OK);
    EXPECT_EQ(bus.shutdown(), StatusCode::OK);
    EXPECT_EQ(bus.getPerformanceMetrics().messages_transmitted.load(), 18U);
    EXPECT_EQ(bus.transmitWords(ARINC629MessageID::FCC_STATUS, frame.data(), frame.size()),
              StatusCode::NOT_INITIALIZED);
}

TEST(RecordingTransport, KeepsSensorBatchesTogetherAndRejectsInvalidValues) {
    RecordProperty("requirements", "DR-SIF-04 DR-SIF-01");
    ap::StandardFlightDataRecorderInterface recorder;
    ASSERT_EQ(recorder.initialize({}), StatusCode::OK);
    for (size_t n = 0; n < 510; ++n) {
        ASSERT_EQ(recorder.recordParameters({{1, 10000.0 + n}, {2, 215.0}}), StatusCode::OK);
    }
    EXPECT_EQ(recorder.recordParameters({{1, 10000.0}, {2, std::numeric_limits<double>::infinity()}}),
              StatusCode::INVALID_DATA);
    EXPECT_DOUBLE_EQ(recorder.getFrameFillStatus(), 1022.0 / ap::FDRFrame::FRAME_SIZE);
    EXPECT_EQ(recorder.getPerformanceMetrics().frames_transmitted, 0U);
    ASSERT_EQ(recorder.recordParameters({{1, 10510.0}, {2, 215.0}}), StatusCode::OK);
    EXPECT_DOUBLE_EQ(recorder.getFrameFillStatus(), 4.0 / ap::FDRFrame::FRAME_SIZE);
    EXPECT_EQ(recorder.getPerformanceMetrics().frames_transmitted, 1U);
    EXPECT_EQ(recorder.recordEvent("Sensor", std::string(4096, 'A'), 4), StatusCode::INVALID_PARAMETER);
    EXPECT_DOUBLE_EQ(recorder.getFrameFillStatus(), 4.0 / ap::FDRFrame::FRAME_SIZE);
    ASSERT_EQ(recorder.recordEvent("Sensor", std::string(300, 'B'), 4), StatusCode::OK);
    EXPECT_EQ(recorder.getPerformanceMetrics().frames_transmitted, 2U);
    EXPECT_EQ(recorder.getPerformanceMetrics().parameters_recorded, 1022U);
    EXPECT_EQ(recorder.getPerformanceMetrics().events_recorded, 1U);
    EXPECT_EQ(recorder.getPerformanceMetrics().transmission_errors, 0U);
    EXPECT_EQ(recorder.shutdown(), StatusCode::OK);
}

TEST(RecordingTransport, ForwardsFaultAndClearReportsToMaintenance) {
    RecordProperty("requirements", "IR-SIF-06 DR-SIF-04");
    ap::StandardMaintenanceComputerInterface maintenance;
    ASSERT_EQ(maintenance.initialize({}), StatusCode::OK);
    ap::MaintenanceMessage fault{};
    fault.priority = ap::MaintenancePriority::URGENT;
    fault.fault_code = "SIF217";
    fault.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(maintenance.reportFault(fault), StatusCode::OK);
    EXPECT_EQ(maintenance.getPerformanceMetrics().messages_sent, 1U);
    ASSERT_EQ(maintenance.clearFault(fault.fault_code), StatusCode::OK);
    EXPECT_EQ(maintenance.getPerformanceMetrics().messages_sent, 2U);
    EXPECT_EQ(maintenance.getPerformanceMetrics().transmission_errors, 0U);
    EXPECT_EQ(maintenance.shutdown(), StatusCode::OK);
}

TEST(RecordingTransport, FaultCallbackCanInspectAndRemoveItsOwnSubscription) {
    RecordProperty("requirements", "IR-SIF-06 DR-SIF-04");
    ap::StandardMaintenanceComputerInterface maintenance;
    ASSERT_EQ(maintenance.initialize({}), StatusCode::OK);
    int calls = 0;
    int subscription = 0;
    subscription = maintenance.registerMaintenanceCallback([&](const ap::MaintenanceMessage& event) {
        EXPECT_EQ(event.fault_code, "SIF217");
        EXPECT_TRUE(maintenance.unregisterMaintenanceCallback(subscription));
        EXPECT_EQ(maintenance.getPerformanceMetrics().messages_sent, 1U);
        ++calls;
    }, ap::MaintenancePriority::URGENT);
    ap::MaintenanceMessage fault{};
    fault.priority = ap::MaintenancePriority::URGENT;
    fault.fault_code = "SIF217";
    fault.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(maintenance.reportFault(fault), StatusCode::OK);
    ASSERT_EQ(maintenance.reportFault(fault), StatusCode::OK);
    EXPECT_EQ(calls, 1);
    EXPECT_EQ(maintenance.getPerformanceMetrics().messages_sent, 2U);
    EXPECT_EQ(maintenance.shutdown(), StatusCode::OK);
}

}  // namespace
