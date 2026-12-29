#include "fcc_board_processor.h"

#include <gtest/gtest.h>

#include <chrono>
#include <string>

namespace {

class TestFCCBoardProcessorPort final : public ap::FCCBoardProcessorPort {
public:
    std::string processorIdentity() const override { return "board processor"; }

    bool readHealth(ap::FCCBoardHealthSample& result) const noexcept override {
        ++read_calls;
        if (!available) return false;
        result = sample;
        return true;
    }

    ap::StatusCode exchange(
        const ap::FCCBoardRequest&, ap::FCCBoardReply&) override {
        ++exchange_calls;
        return ap::StatusCode::ERROR_NOT_SUPPORTED;
    }

    ap::FCCBoardHealthSample sample;
    bool available = true;
    mutable int read_calls = 0;
    int exchange_calls = 0;
};

TestFCCBoardProcessorPort validPort() {
    TestFCCBoardProcessorPort port;
    port.sample.channel_id = 0;
    port.sample.device_id = 0x1234;
    port.sample.sampled_at = std::chrono::steady_clock::now();
    port.sample.busy_ticks = 65;
    port.sample.total_ticks = 100;
    port.sample.hardware_healthy = true;
    port.sample.memory_protected = true;
    return port;
}

constexpr int kChannelId = 0;
constexpr uint32_t kDeviceId = 0x1234;

}

TEST(FCCBoardHealthTest, ReportsMeasuredPercentAbovePeakLimit) {
    RecordProperty("requirements", "PR-FCC-05 DR-FCC-04");
    auto port = validPort();
    port.sample.busy_ticks = 71;

    const auto utilization = ap::readFCCBoardUtilization(
        port, kChannelId, kDeviceId, true);

    ASSERT_TRUE(utilization.has_value());
    EXPECT_DOUBLE_EQ(*utilization, 71.0);
    EXPECT_EQ(port.read_calls, 1);
    EXPECT_EQ(port.exchange_calls, 0);
}

TEST(FCCBoardHealthTest, CalculatesUtilizationFromOneMeasuredWindow) {
    RecordProperty("requirements", "PR-FCC-05 DR-FCC-04");
    auto port = validPort();
    port.sample.busy_ticks = 1;
    port.sample.total_ticks = 3;

    const auto utilization = ap::readFCCBoardUtilization(
        port, kChannelId, kDeviceId, true);

    ASSERT_TRUE(utilization.has_value());
    EXPECT_NEAR(*utilization, 100.0 / 3.0, 1e-12);
}

TEST(FCCBoardHealthTest, RejectsMissingAndMismatchedBoardIdentity) {
    RecordProperty("requirements", "SR-FCC-01 SR-FCC-05 SR-FCC-06 DR-FCC-06");
    auto port = validPort();
    port.available = false;
    EXPECT_FALSE(ap::readFCCBoardUtilization(
        port, kChannelId, kDeviceId, true).has_value());

    port.available = true;
    port.sample.channel_id = 1;
    EXPECT_FALSE(ap::readFCCBoardUtilization(
        port, kChannelId, kDeviceId, true).has_value());

    port.sample.channel_id = kChannelId;
    port.sample.device_id = kDeviceId + 1;
    EXPECT_FALSE(ap::readFCCBoardUtilization(
        port, kChannelId, kDeviceId, true).has_value());

    port.sample.device_id = kDeviceId;
    EXPECT_FALSE(ap::readFCCBoardUtilization(
        port, kChannelId, 0, true).has_value());
}

TEST(FCCBoardHealthTest, RejectsEmptyStaleAndFutureObservations) {
    RecordProperty("requirements", "SR-FCC-06 DR-FCC-06");
    auto port = validPort();
    port.sample.sampled_at = ap::TimePoint{};
    EXPECT_FALSE(ap::readFCCBoardUtilization(
        port, kChannelId, kDeviceId, true).has_value());

    port.sample.sampled_at = std::chrono::steady_clock::now() -
                             std::chrono::milliseconds(201);
    EXPECT_FALSE(ap::readFCCBoardUtilization(
        port, kChannelId, kDeviceId, true).has_value());

    port.sample.sampled_at = std::chrono::steady_clock::now() +
                             std::chrono::seconds(1);
    EXPECT_FALSE(ap::readFCCBoardUtilization(
        port, kChannelId, kDeviceId, true).has_value());
}

TEST(FCCBoardHealthTest, RejectsInvalidWindowCounters) {
    RecordProperty("requirements", "PR-FCC-05 DR-FCC-04");
    auto port = validPort();
    port.sample.total_ticks = 0;
    EXPECT_FALSE(ap::readFCCBoardUtilization(
        port, kChannelId, kDeviceId, true).has_value());

    port.sample.total_ticks = 100;
    port.sample.busy_ticks = 101;
    EXPECT_FALSE(ap::readFCCBoardUtilization(
        port, kChannelId, kDeviceId, true).has_value());
}

TEST(FCCBoardHealthTest, RejectsFaultedBoardAndRequiredLostProtection) {
    RecordProperty("requirements", "SR-FCC-01 SR-FCC-05 DR-FCC-06");
    auto port = validPort();
    port.sample.hardware_healthy = false;
    EXPECT_FALSE(ap::readFCCBoardUtilization(
        port, kChannelId, kDeviceId, true).has_value());

    port.sample.hardware_healthy = true;
    port.sample.memory_protected = false;
    EXPECT_FALSE(ap::readFCCBoardUtilization(
        port, kChannelId, kDeviceId, true).has_value());
    const auto unprotected_sample = ap::readFCCBoardUtilization(
        port, kChannelId, kDeviceId, false);
    ASSERT_TRUE(unprotected_sample.has_value());
    EXPECT_DOUBLE_EQ(*unprotected_sample, 65.0);
}
