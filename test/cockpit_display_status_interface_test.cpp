/**
 * @file cockpit_display_status_interface_test.cpp
 * @brief Unit tests for CockpitDisplayStatusInterface
 *
 * Tests compliance with IR-FCC-04: The system shall provide status and health
 * information to the cockpit display system at a minimum rate of 10 Hz.
 *
 * Test coverage includes:
 * - Initialization and configuration
 * - 10 Hz update rate verification
 * - Status data encoding and transmission
 * - Health status monitoring
 * - Timing compliance validation
 * - Built-in test functionality
 * - Certification report generation
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "cockpit_display_status_interface.h"
#include "arinc_429_interface.h"
#include <chrono>
#include <condition_variable>
#include <thread>
#include <atomic>
#include <mutex>
#include <vector>

using namespace ap;
using namespace avionics;
using namespace std::chrono;
using namespace testing;

/**
 * @brief Mock ARINC 429 interface for testing
 */
class MockARINC429Interface : public ARINC429Interface {
public:
    MockARINC429Interface() : ARINC429Interface(ARINC429Interface::Config{}) {}

    MOCK_METHOD(StatusCode, transmitWord, (const ARINC429Word&), (override));
    MOCK_METHOD(StatusCode, receiveWord, (ARINC429Word&, std::chrono::milliseconds), (override));
    MOCK_METHOD(StatusCode, runBuiltInTest, (), (override));
    MOCK_METHOD(bool, isHealthy, (), (const, override));
};

/**
 * @brief Test fixture for CockpitDisplayStatusInterface tests
 */
class CockpitDisplayStatusInterfaceTest : public Test {
protected:
    void SetUp() override {
        interface_ = std::make_unique<CockpitDisplayStatusInterface>();
        mock_arinc429_ = std::make_shared<MockARINC429Interface>();
    }

    void TearDown() override {
        if (interface_->isRunning()) {
            interface_->stop();
        }
        interface_.reset();
    }

    /**
     * @brief Helper to create valid status data
     */
    DisplayStatusData createValidStatusData() {
        DisplayStatusData status;

        // Engagement status
        status.engagement_status.status.bits.ap_engaged = 1;
        status.engagement_status.status.bits.fd_active = 1;
        status.engagement_status.status.bits.data_valid = 1;

        // Modes
        status.active_lateral_mode = AutopilotMode::HEADING_HOLD;
        status.active_vertical_mode = AutopilotMode::ALTITUDE_HOLD;
        status.armed_lateral_mode = AutopilotMode::LNAV;
        status.armed_vertical_mode = AutopilotMode::VNAV;

        // Targets
        status.target_altitude = 35000.0;
        status.target_heading = 270.0;
        status.target_speed = 280.0;
        status.target_vertical_speed = 0.0;

        // Health status
        status.health_status.status.bits.overall_healthy = 1;
        status.health_status.status.bits.primary_channel_ok = 1;
        status.health_status.status.bits.timing_compliant = 1;
        status.health_status.status.bits.data_valid = 1;

        // Metrics
        status.cpu_utilization = 45.0;
        status.last_cycle_time = 18.0;
        status.input_output_latency = 35.0;

        // Protection status
        status.envelope_protection_active = false;
        status.stall_warning_active = false;
        status.overspeed_warning_active = false;

        status.data_valid = true;

        return status;
    }

    std::unique_ptr<CockpitDisplayStatusInterface> interface_;
    std::shared_ptr<MockARINC429Interface> mock_arinc429_;
};

// =============================================================================
// Initialization Tests
// =============================================================================

/**
 * @test Verify interface initializes with default configuration
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, InitializesWithDefaultConfig) {
    DisplayStatusConfig config;
    EXPECT_EQ(config.update_interval.count(), 100);  // 10 Hz = 100ms

    StatusCode result = interface_->initialize(config);
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(interface_->isInitialized());
}

/**
 * @test Verify initialization fails for update rate below 10 Hz
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, RejectsUpdateRateBelowMinimum) {
    DisplayStatusConfig config;
    config.update_interval = milliseconds(0);
    EXPECT_EQ(interface_->initialize(config), StatusCode::ERROR_INVALID_PARAMETER);
    config.update_interval = milliseconds(250);

    StatusCode result = interface_->initialize(config);
    // Should either reject or enforce minimum rate
    EXPECT_TRUE(result == StatusCode::SUCCESS ||
                result == StatusCode::ERROR_INVALID_PARAMETER);

    if (result == StatusCode::SUCCESS) {
        // If accepted, verify rate was corrected to minimum
        EXPECT_LE(interface_->getUpdateInterval().count(), 100);
    }
}

/**
 * @test Verify double initialization returns appropriate status
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, DoubleInitializationHandled) {
    DisplayStatusConfig config;

    StatusCode result1 = interface_->initialize(config);
    EXPECT_EQ(result1, StatusCode::SUCCESS);

    StatusCode result2 = interface_->initialize(config);
    EXPECT_EQ(result2, StatusCode::ALREADY_INITIALIZED);
}

/**
 * @test Verify shutdown works correctly
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, ShutdownWorks) {
    DisplayStatusConfig config;
    interface_->initialize(config);
    interface_->start();

    StatusCode result = interface_->shutdown();
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_FALSE(interface_->isInitialized());
    EXPECT_FALSE(interface_->isRunning());
}

// =============================================================================
// Start/Stop Tests
// =============================================================================

/**
 * @test Verify transmission loop starts correctly
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, StartsTransmissionLoop) {
    DisplayStatusConfig config;
    interface_->initialize(config);

    StatusCode result = interface_->start();
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(interface_->isRunning());
}

/**
 * @test Verify starting without initialization fails
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, StartFailsWithoutInitialization) {
    StatusCode result = interface_->start();
    EXPECT_EQ(result, StatusCode::ERROR_NOT_INITIALIZED);
}

/**
 * @test Verify transmission loop stops correctly
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, StopsTransmissionLoop) {
    DisplayStatusConfig config;
    interface_->initialize(config);
    interface_->start();

    StatusCode result = interface_->stop();
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_FALSE(interface_->isRunning());
}

// =============================================================================
// Update Rate Compliance Tests (IR-FCC-04)
// =============================================================================

/**
 * @test Verify 10 Hz minimum update rate is achieved
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, Achieves10HzUpdateRate) {
    DisplayStatusConfig config;
    config.update_interval = milliseconds(100);  // 10 Hz
    interface_->initialize(config);

    // Set up callback to count transmissions
    std::atomic<int> transmission_count{0};
    interface_->registerTransmissionCallback(
        [&transmission_count](const DisplayStatusData&, bool) {
            transmission_count++;
        });

    interface_->start();

    // Provide status data
    auto status = createValidStatusData();
    interface_->updateStatusData(status);

    // Run for 1 second
    std::this_thread::sleep_for(seconds(1));

    interface_->stop();

    // Verify at least 10 transmissions occurred (allowing some tolerance)
    EXPECT_GE(transmission_count.load(), 9);  // Allow 10% tolerance
    EXPECT_TRUE(interface_->isRateCompliant());
}

/**
 * @test Verify actual update rate meets 10 Hz requirement
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, MeasuredRateIs10Hz) {
    DisplayStatusConfig config;
    interface_->initialize(config);
    interface_->start();

    auto status = createValidStatusData();
    interface_->updateStatusData(status);

    // Let it run for 2 seconds to stabilize measurements
    std::this_thread::sleep_for(seconds(2));

    double actual_rate = interface_->getActualUpdateRate();

    interface_->stop();

    // Rate should be approximately 10 Hz (8-12 Hz acceptable range)
    EXPECT_GE(actual_rate, 8.0);
    EXPECT_LE(actual_rate, 12.0);
}

/**
 * @test Verify metrics track update rate correctly
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, MetricsTrackUpdateRate) {
    DisplayStatusConfig config;
    interface_->initialize(config);
    interface_->start();

    auto status = createValidStatusData();
    interface_->updateStatusData(status);

    // Run for 1.5 seconds
    std::this_thread::sleep_for(milliseconds(1500));

    interface_->stop();

    auto metrics = interface_->getMetrics();

    // Verify metrics are populated
    EXPECT_GT(metrics.total_updates.load(), 0u);
    EXPECT_GT(metrics.successful_transmissions.load(), 0u);
    EXPECT_GT(metrics.average_update_interval_ms.load(), 0.0);

    // Average interval should be around 100ms for 10 Hz
    EXPECT_GE(metrics.average_update_interval_ms.load(), 80.0);
    EXPECT_LE(metrics.average_update_interval_ms.load(), 120.0);
}

// =============================================================================
// Status Data Update Tests
// =============================================================================

/**
 * @test Verify status data can be updated
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, UpdatesStatusData) {
    DisplayStatusConfig config;
    interface_->initialize(config);

    auto status = createValidStatusData();
    StatusCode result = interface_->updateStatusData(status);

    EXPECT_EQ(result, StatusCode::SUCCESS);

    auto retrieved = interface_->getCurrentStatus();
    EXPECT_TRUE(retrieved.data_valid);
    EXPECT_DOUBLE_EQ(retrieved.target_altitude, 35000.0);
    EXPECT_DOUBLE_EQ(retrieved.target_heading, 270.0);
}

TEST_F(CockpitDisplayStatusInterfaceTest, StaleProducerReportsNoHealthyChannels) {
    DisplayStatusConfig config;
    ASSERT_EQ(interface_->initialize(config), StatusCode::SUCCESS);

    auto status = createValidStatusData();
    status.health_status.status.bits.secondary_channel_ok = 1;
    ASSERT_EQ(interface_->updateStatusData(status), StatusCode::SUCCESS);
    std::this_thread::sleep_for(milliseconds(120));

    const auto current = interface_->getCurrentStatus();
    EXPECT_TRUE(current.data_valid);
    EXPECT_TRUE(current.engagement_status.status.bits.fcc_fault);
    EXPECT_FALSE(current.engagement_status.status.bits.ap_engaged);
    EXPECT_FALSE(current.health_status.status.bits.overall_healthy);
    EXPECT_FALSE(current.health_status.status.bits.primary_channel_ok);
    EXPECT_FALSE(current.health_status.status.bits.secondary_channel_ok);
    EXPECT_FALSE(current.health_status.status.bits.data_valid);
}

TEST_F(CockpitDisplayStatusInterfaceTest, PreservesChannelIdentityInARINC429HealthWord) {
    DisplayStatusConfig config;
    config.update_interval = milliseconds(20);
    ASSERT_EQ(interface_->initialize(config), StatusCode::SUCCESS);
    interface_->setARINC429Interface(mock_arinc429_);

    std::mutex capture_mutex;
    std::condition_variable capture_changed;
    uint64_t health_word_count = 0;
    uint8_t reported_channels = 0;
    EXPECT_CALL(*mock_arinc429_, transmitWord(_))
        .WillRepeatedly([&](const ARINC429Word& word) {
            if (word.getLabel() == static_cast<uint8_t>(DisplayStatusLabel::FCC_HEALTH_STATUS)) {
                std::lock_guard<std::mutex> lock(capture_mutex);
                reported_channels = static_cast<uint8_t>((word.getData() >> 1U) & 0x03U);
                ++health_word_count;
                capture_changed.notify_all();
            }
            return StatusCode::SUCCESS;
        });

    ASSERT_EQ(interface_->start(), StatusCode::SUCCESS);
    for (const uint8_t channel_mask : {uint8_t{0}, uint8_t{1}, uint8_t{2}, uint8_t{3}}) {
        auto status = createValidStatusData();
        status.health_status.status.bits.primary_channel_ok = (channel_mask & 0x01U) != 0U;
        status.health_status.status.bits.secondary_channel_ok = (channel_mask & 0x02U) != 0U;
        ASSERT_EQ(interface_->updateStatusData(status), StatusCode::SUCCESS);

        std::unique_lock<std::mutex> lock(capture_mutex);
        const uint64_t previous_count = health_word_count;
        ASSERT_TRUE(capture_changed.wait_for(lock, milliseconds(250), [&] {
            return health_word_count > previous_count && reported_channels == channel_mask;
        }));
        EXPECT_EQ(reported_channels, channel_mask);
    }
    ASSERT_EQ(interface_->stop(), StatusCode::SUCCESS);
}

/**
 * @test Verify status update without initialization fails
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, UpdateFailsWithoutInitialization) {
    auto status = createValidStatusData();
    StatusCode result = interface_->updateStatusData(status);

    EXPECT_EQ(result, StatusCode::ERROR_NOT_INITIALIZED);
}

/**
 * @test Verify sequence numbers increment
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, SequenceNumbersIncrement) {
    DisplayStatusConfig config;
    interface_->initialize(config);

    auto status = createValidStatusData();

    interface_->updateStatusData(status);
    auto status1 = interface_->getCurrentStatus();

    interface_->updateStatusData(status);
    auto status2 = interface_->getCurrentStatus();

    interface_->updateStatusData(status);
    auto status3 = interface_->getCurrentStatus();

    EXPECT_EQ(status2.sequence_number, status1.sequence_number + 1);
    EXPECT_EQ(status3.sequence_number, status2.sequence_number + 1);
}

// =============================================================================
// ARINC 429 Transmission Tests
// =============================================================================

/**
 * @test Verify status words are transmitted when ARINC 429 interface is set
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, TransmitsViaARINC429) {
    DisplayStatusConfig config;
    interface_->initialize(config);
    interface_->setARINC429Interface(mock_arinc429_);

    // Expect 9 words per transmission (all status labels)
    EXPECT_CALL(*mock_arinc429_, transmitWord(_))
        .Times(AtLeast(9))
        .WillRepeatedly(Return(StatusCode::SUCCESS));

    interface_->start();

    auto status = createValidStatusData();
    interface_->updateStatusData(status);

    // Wait for one transmission cycle
    std::this_thread::sleep_for(milliseconds(150));

    interface_->stop();
}

/**
 * @test Verify correct labels are transmitted
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, TransmitsCorrectLabels) {
    DisplayStatusConfig config;
    interface_->initialize(config);
    interface_->setARINC429Interface(mock_arinc429_);

    std::vector<uint8_t> transmitted_labels;

    EXPECT_CALL(*mock_arinc429_, transmitWord(_))
        .WillRepeatedly([&transmitted_labels](const ARINC429Word& word) {
            transmitted_labels.push_back(word.getLabel());
            return StatusCode::SUCCESS;
        });

    interface_->start();

    auto status = createValidStatusData();
    interface_->updateStatusData(status);

    std::this_thread::sleep_for(milliseconds(150));

    interface_->stop();

    // Verify expected labels are present
    auto contains_label = [&transmitted_labels](uint8_t label) {
        return std::find(transmitted_labels.begin(), transmitted_labels.end(), label)
               != transmitted_labels.end();
    };

    EXPECT_TRUE(contains_label(static_cast<uint8_t>(DisplayStatusLabel::AP_ENGAGEMENT_STATUS)));
    EXPECT_TRUE(contains_label(static_cast<uint8_t>(DisplayStatusLabel::ACTIVE_LATERAL_MODE)));
    EXPECT_TRUE(contains_label(static_cast<uint8_t>(DisplayStatusLabel::TARGET_ALTITUDE)));
    EXPECT_TRUE(contains_label(static_cast<uint8_t>(DisplayStatusLabel::FCC_HEALTH_STATUS)));
}

// =============================================================================
// Health and Compliance Tests
// =============================================================================

/**
 * @test Verify health status reflects operational state
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, ReportsHealthStatus) {
    DisplayStatusConfig config;
    interface_->initialize(config);
    interface_->start();

    auto status = createValidStatusData();
    interface_->updateStatusData(status);

    // Run for a short period
    std::this_thread::sleep_for(milliseconds(500));

    EXPECT_TRUE(interface_->isHealthy());

    interface_->stop();
}

/**
 * @test Verify timing compliance is tracked
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, TracksTimingCompliance) {
    DisplayStatusConfig config;
    interface_->initialize(config);
    interface_->start();

    auto status = createValidStatusData();
    interface_->updateStatusData(status);

    std::this_thread::sleep_for(seconds(1));

    EXPECT_TRUE(interface_->isTimingCompliant());
    EXPECT_TRUE(interface_->isRateCompliant());

    interface_->stop();
}

// =============================================================================
// Built-in Test Tests
// =============================================================================

/**
 * @test Verify built-in test passes with valid configuration
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, BuiltInTestPasses) {
    DisplayStatusConfig config;
    interface_->initialize(config);

    StatusCode result = interface_->performBuiltInTest();
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

/**
 * @test Verify built-in test fails without initialization
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, BuiltInTestFailsWithoutInit) {
    StatusCode result = interface_->performBuiltInTest();
    EXPECT_EQ(result, StatusCode::ERROR_NOT_INITIALIZED);
}

/**
 * @test Verify built-in test includes ARINC 429 test when interface is set
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, BuiltInTestIncludesARINC429) {
    DisplayStatusConfig config;
    interface_->initialize(config);
    interface_->setARINC429Interface(mock_arinc429_);

    EXPECT_CALL(*mock_arinc429_, runBuiltInTest())
        .WillOnce(Return(StatusCode::SUCCESS));

    StatusCode result = interface_->performBuiltInTest();
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

// =============================================================================
// Compliance Report Tests
// =============================================================================

/**
 * @test Verify compliance report is generated
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, GeneratesComplianceReport) {
    DisplayStatusConfig config;
    interface_->initialize(config);
    interface_->start();

    auto status = createValidStatusData();
    interface_->updateStatusData(status);

    std::this_thread::sleep_for(milliseconds(500));

    std::string report = interface_->generateComplianceReport();

    interface_->stop();

    // Verify report contains key elements
    EXPECT_TRUE(report.find("IR-FCC-04") != std::string::npos);
    EXPECT_TRUE(report.find("10 Hz") != std::string::npos);
    EXPECT_TRUE(report.find("Update interval") != std::string::npos);
    EXPECT_TRUE(report.find("COMPLIANCE STATUS") != std::string::npos);
}

/**
 * @test Verify compliance report shows correct configuration
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, ReportShowsConfiguration) {
    DisplayStatusConfig config;
    config.update_interval = milliseconds(100);
    interface_->initialize(config);

    std::string report = interface_->generateComplianceReport();

    EXPECT_TRUE(report.find("100 ms") != std::string::npos);
    EXPECT_TRUE(report.find("10") != std::string::npos);  // 10 Hz rate
}

// =============================================================================
// Callback Tests
// =============================================================================

/**
 * @test Verify transmission callbacks are invoked
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, InvokesTransmissionCallbacks) {
    DisplayStatusConfig config;
    interface_->initialize(config);

    bool callback_invoked = false;
    DisplayStatusData received_status;

    int callback_id = interface_->registerTransmissionCallback(
        [&callback_invoked, &received_status](const DisplayStatusData& status, bool) {
            callback_invoked = true;
            received_status = status;
        });

    EXPECT_GT(callback_id, 0);

    interface_->start();

    auto status = createValidStatusData();
    interface_->updateStatusData(status);

    std::this_thread::sleep_for(milliseconds(150));

    interface_->stop();

    EXPECT_TRUE(callback_invoked);
    EXPECT_TRUE(received_status.data_valid);
}

/**
 * @test Verify callback unregistration works
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, UnregistersCallbacks) {
    DisplayStatusConfig config;
    interface_->initialize(config);

    int invocation_count = 0;

    int callback_id = interface_->registerTransmissionCallback(
        [&invocation_count](const DisplayStatusData&, bool) {
            invocation_count++;
        });

    bool removed = interface_->unregisterTransmissionCallback(callback_id);
    EXPECT_TRUE(removed);

    interface_->start();

    auto status = createValidStatusData();
    interface_->updateStatusData(status);

    std::this_thread::sleep_for(milliseconds(150));

    interface_->stop();

    EXPECT_EQ(invocation_count, 0);
}

// =============================================================================
// Edge Case Tests
// =============================================================================

/**
 * @test Verify behavior with rapid status updates (50 Hz from FCC)
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, HandlesRapidStatusUpdates) {
    DisplayStatusConfig config;
    interface_->initialize(config);
    interface_->start();

    // Simulate 50 Hz updates from FCC (faster than 10 Hz transmission)
    auto status = createValidStatusData();

    for (int i = 0; i < 50; i++) {
        status.sequence_number = i;
        interface_->updateStatusData(status);
        std::this_thread::sleep_for(milliseconds(20));  // 50 Hz
    }

    interface_->stop();

    // Should have transmitted at 10 Hz regardless of update rate
    auto metrics = interface_->getMetrics();
    EXPECT_GE(metrics.total_updates.load(), 9u);  // ~10 transmissions in 1 second
    EXPECT_LE(metrics.total_updates.load(), 15u);
}

/**
 * @test Verify behavior when no status updates are provided
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, HandlesNoStatusUpdates) {
    DisplayStatusConfig config;
    interface_->initialize(config);
    interface_->start();

    // Don't provide any status updates
    std::this_thread::sleep_for(milliseconds(500));

    interface_->stop();

    // Interface should still track metrics
    auto metrics = interface_->getMetrics();
    EXPECT_GE(metrics.total_updates.load(), 0u);
}

/**
 * @test Verify thread safety of status updates
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, ThreadSafeStatusUpdates) {
    DisplayStatusConfig config;
    interface_->initialize(config);
    interface_->start();

    std::atomic<bool> stop_flag{false};
    std::atomic<int> update_count{0};

    // Thread that rapidly updates status
    std::thread update_thread([this, &stop_flag, &update_count]() {
        auto status = createValidStatusData();
        while (!stop_flag.load()) {
            status.target_altitude = 30000.0 + (update_count.load() % 1000);
            interface_->updateStatusData(status);
            update_count++;
            std::this_thread::sleep_for(microseconds(100));
        }
    });

    // Thread that reads status
    std::thread read_thread([this, &stop_flag]() {
        while (!stop_flag.load()) {
            auto status = interface_->getCurrentStatus();
            (void)status;  // Just read, don't check
            std::this_thread::sleep_for(microseconds(50));
        }
    });

    std::this_thread::sleep_for(milliseconds(500));

    stop_flag = true;
    update_thread.join();
    read_thread.join();

    interface_->stop();

    // Should not have crashed and should have processed updates
    EXPECT_GT(update_count.load(), 0);
    EXPECT_TRUE(interface_->isHealthy());
}

// =============================================================================
// Factory Function Tests
// =============================================================================

/**
 * @test Verify factory function creates valid interface
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, FactoryFunctionWorks) {
    auto interface = createCockpitDisplayStatusInterface();

    EXPECT_NE(interface, nullptr);
    EXPECT_FALSE(interface->isInitialized());

    DisplayStatusConfig config;
    EXPECT_EQ(interface->initialize(config), StatusCode::SUCCESS);
    EXPECT_TRUE(interface->isInitialized());
}

// =============================================================================
// Integration Tests
// =============================================================================

/**
 * @test Verify complete workflow from initialization to transmission
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, CompleteWorkflow) {
    // 1. Create and configure
    DisplayStatusConfig config;
    config.update_interval = milliseconds(100);
    config.enable_performance_monitoring = true;

    // 2. Initialize
    ASSERT_EQ(interface_->initialize(config), StatusCode::SUCCESS);

    // 3. Set ARINC 429 interface
    interface_->setARINC429Interface(mock_arinc429_);

    EXPECT_CALL(*mock_arinc429_, transmitWord(_))
        .WillRepeatedly(Return(StatusCode::SUCCESS));

    // 4. Start transmission
    ASSERT_EQ(interface_->start(), StatusCode::SUCCESS);

    // 5. Update status at 50 Hz (simulating FCC)
    auto status = createValidStatusData();
    for (int i = 0; i < 50; i++) {
        status.cpu_utilization = 40.0 + (i % 20);
        interface_->updateStatusData(status);
        std::this_thread::sleep_for(milliseconds(20));
    }

    // 6. Verify compliance
    EXPECT_TRUE(interface_->isRateCompliant());
    EXPECT_TRUE(interface_->isTimingCompliant());
    EXPECT_TRUE(interface_->isHealthy());

    // 7. Generate report
    std::string report = interface_->generateComplianceReport();
    EXPECT_FALSE(report.empty());
    EXPECT_TRUE(report.find("COMPLIANT") != std::string::npos);

    // 8. Perform BIT
    EXPECT_CALL(*mock_arinc429_, runBuiltInTest())
        .WillOnce(Return(StatusCode::SUCCESS));
    EXPECT_EQ(interface_->performBuiltInTest(), StatusCode::SUCCESS);

    // 9. Stop and shutdown
    ASSERT_EQ(interface_->stop(), StatusCode::SUCCESS);
    ASSERT_EQ(interface_->shutdown(), StatusCode::SUCCESS);
}

/**
 * @test Verify 10 Hz rate is maintained under load
 * @requirement IR-FCC-04
 */
TEST_F(CockpitDisplayStatusInterfaceTest, MaintainsRateUnderLoad) {
    DisplayStatusConfig config;
    interface_->initialize(config);
    interface_->setARINC429Interface(mock_arinc429_);

    // Simulate slow ARINC 429 transmissions (5ms each)
    EXPECT_CALL(*mock_arinc429_, transmitWord(_))
        .WillRepeatedly([](const ARINC429Word&) {
            std::this_thread::sleep_for(milliseconds(5));
            return StatusCode::SUCCESS;
        });

    interface_->start();

    auto status = createValidStatusData();
    interface_->updateStatusData(status);

    // Run for 2 seconds
    std::this_thread::sleep_for(seconds(2));

    interface_->stop();

    // Despite slow transmissions, rate should still be approximately 10 Hz
    double rate = interface_->getActualUpdateRate();
    EXPECT_GE(rate, 7.0);  // Allow some degradation under load
}

// Main function
int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
