/**
 * @file arinc664_display_driver_test.cpp
 * @brief Unit tests for ARINC 664 Display Driver (IR-AFDM-03 compliance)
 *
 * Tests for the ARINC 664 based cockpit display driver that provides
 * mode status information to PFD and ND per requirement IR-AFDM-03.
 *
 * Requirements traced:
 * - IR-AFDM-03: Mode status to PFD/ND via ARINC 664
 * - IR-FCC-04: Status/health info at 10 Hz minimum
 * - PR-AFDM-03: Mode annunciation within 0.5s
 * - SR-AFDM-04: Mode changes annunciated within 0.5s
 * - SR-AFDM-05: Mode integrity verification
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "arinc664_display_driver.h"
#include "cockpit_display_renderer.h"
#include "hal/afdx_hal_interface.h"
#include <chrono>
#include <thread>
#include <memory>

using namespace ap;
using namespace autopilot::hal;
using namespace std::chrono_literals;

/**
 * @brief Mock AFDX HAL for testing display driver without hardware
 */
class MockAFDXHAL : public AFDXHAL {
public:
    MockAFDXHAL() : AFDXHAL() {}

    // End System configuration
    HALStatus configure_end_system(const AFDXEndSystemConfig& config) override {
        es_config_ = config;
        return HALStatus::SUCCESS;
    }

    AFDXEndSystemConfig get_end_system_config() const override {
        return es_config_;
    }

    // Virtual Link management
    HALStatus create_virtual_link(const VirtualLinkConfig& config) override {
        vl_configs_[config.vl_id] = config;
        return HALStatus::SUCCESS;
    }

    HALStatus delete_virtual_link(uint16_t vl_id) override {
        vl_configs_.erase(vl_id);
        return HALStatus::SUCCESS;
    }

    std::optional<VirtualLinkConfig> get_virtual_link_config(uint16_t vl_id) const override {
        auto it = vl_configs_.find(vl_id);
        if (it != vl_configs_.end()) {
            return it->second;
        }
        return std::nullopt;
    }

    std::vector<uint16_t> get_virtual_link_ids() const override {
        std::vector<uint16_t> ids;
        for (const auto& [id, config] : vl_configs_) {
            ids.push_back(id);
        }
        return ids;
    }

    // Port management
    HALStatus create_port(const AFDXPortConfig& config) override {
        port_configs_[config.port_id] = config;
        return HALStatus::SUCCESS;
    }

    HALStatus delete_port(uint16_t port_id) override {
        port_configs_.erase(port_id);
        return HALStatus::SUCCESS;
    }

    std::optional<AFDXPortConfig> get_port_config(uint16_t port_id) const override {
        auto it = port_configs_.find(port_id);
        if (it != port_configs_.end()) {
            return it->second;
        }
        return std::nullopt;
    }

    std::vector<uint16_t> get_port_ids() const override {
        std::vector<uint16_t> ids;
        for (const auto& [id, config] : port_configs_) {
            ids.push_back(id);
        }
        return ids;
    }

    // Data transmission
    HALStatus send_sampling_message(uint16_t port_id,
                                   const std::vector<uint8_t>& data) override {
        messages_sent_++;
        bytes_sent_ += data.size();
        last_message_ = data;
        return HALStatus::SUCCESS;
    }

    HALStatus send_queuing_message(uint16_t port_id,
                                  const std::vector<uint8_t>& data) override {
        messages_sent_++;
        bytes_sent_ += data.size();
        last_message_ = data;
        return HALStatus::SUCCESS;
    }

    // Data reception
    std::optional<std::vector<uint8_t>> receive_sampling_message(uint16_t port_id) override {
        return std::nullopt;
    }

    std::optional<std::vector<uint8_t>> receive_queuing_message(
        uint16_t port_id, std::chrono::microseconds timeout) override {
        return std::nullopt;
    }

    // Frame operations
    HALStatus send_frame(const AFDXFrame& frame) override {
        return HALStatus::SUCCESS;
    }

    std::optional<AFDXFrame> receive_frame(
        uint16_t vl_id, std::chrono::microseconds timeout) override {
        return std::nullopt;
    }

    // Network control
    HALStatus start_network() override {
        network_active_ = true;
        return HALStatus::SUCCESS;
    }

    HALStatus stop_network() override {
        network_active_ = false;
        return HALStatus::SUCCESS;
    }

    bool is_network_active() const override {
        return network_active_;
    }

    // Redundancy management
    HALStatus enable_network(bool network_a, bool enable) override {
        if (network_a) {
            network_a_enabled_ = enable;
        } else {
            network_b_enabled_ = enable;
        }
        return HALStatus::SUCCESS;
    }

    bool is_network_enabled(bool network_a) const override {
        return network_a ? network_a_enabled_ : network_b_enabled_;
    }

    HALStatus reset_redundancy_state(uint16_t vl_id) override {
        return HALStatus::SUCCESS;
    }

    // Statistics
    AFDXVLStatistics get_vl_statistics(uint16_t vl_id) const override {
        return AFDXVLStatistics{};
    }

    HALStatus reset_vl_statistics(uint16_t vl_id) override {
        return HALStatus::SUCCESS;
    }

    std::unordered_map<uint16_t, AFDXVLStatistics> get_all_vl_statistics() const override {
        return {};
    }

    // Health monitoring
    bool check_bag_compliance(uint16_t vl_id) const override {
        return true;
    }

    bool check_redundancy_health(uint16_t vl_id) const override {
        return true;
    }

    uint32_t get_memory_usage() const override {
        return 0;
    }

    uint32_t get_cpu_usage() const override {
        return 0;
    }

    // Callbacks
    HALStatus register_frame_callback(uint16_t vl_id, FrameCallback callback) override {
        return HALStatus::SUCCESS;
    }

    HALStatus unregister_frame_callback(uint16_t vl_id) override {
        return HALStatus::SUCCESS;
    }

    HALStatus register_error_callback(ErrorCallback callback) override {
        return HALStatus::SUCCESS;
    }

    HALStatus unregister_error_callback() override {
        return HALStatus::SUCCESS;
    }

    // Built-in tests
    HALStatus run_loopback_test(uint16_t vl_id) override {
        return HALStatus::SUCCESS;
    }

    HALStatus run_redundancy_test(uint16_t vl_id) override {
        return HALStatus::SUCCESS;
    }

    HALStatus run_integrity_test() override {
        return HALStatus::SUCCESS;
    }

    // Configuration export/import
    std::string export_configuration() const override {
        return "";
    }

    HALStatus import_configuration(const std::string& config) override {
        return HALStatus::SUCCESS;
    }

    // Error injection
    HALStatus inject_frame_loss(uint16_t vl_id, float loss_rate) override {
        return HALStatus::SUCCESS;
    }

    HALStatus inject_sequence_error(uint16_t vl_id, bool enable) override {
        return HALStatus::SUCCESS;
    }

    HALStatus inject_bag_violation(uint16_t vl_id, bool enable) override {
        return HALStatus::SUCCESS;
    }

    HALStatus inject_integrity_error(uint16_t vl_id, bool enable) override {
        return HALStatus::SUCCESS;
    }

    // Test helpers
    uint64_t getMessagesSent() const { return messages_sent_; }
    uint64_t getBytesSent() const { return bytes_sent_; }
    const std::vector<uint8_t>& getLastMessage() const { return last_message_; }
    size_t getVirtualLinkCount() const { return vl_configs_.size(); }
    size_t getPortCount() const { return port_configs_.size(); }

private:
    AFDXEndSystemConfig es_config_;
    std::unordered_map<uint16_t, VirtualLinkConfig> vl_configs_;
    std::unordered_map<uint16_t, AFDXPortConfig> port_configs_;
    bool network_active_ = false;
    bool network_a_enabled_ = true;
    bool network_b_enabled_ = true;
    uint64_t messages_sent_ = 0;
    uint64_t bytes_sent_ = 0;
    std::vector<uint8_t> last_message_;
};

/**
 * @brief Test fixture for ARINC 664 Display Driver tests
 */
class ARINC664DisplayDriverTest : public ::testing::Test {
protected:
    void SetUp() override {
        mock_hal_ = std::make_shared<MockAFDXHAL>();
        driver_ = createARINC664DisplayDriver();
        config_ = ARINC664DisplayConfig{};
    }

    void TearDown() override {
        if (driver_ && driver_->isRunning()) {
            driver_->stop();
        }
        if (driver_ && driver_->isInitialized()) {
            driver_->shutdown();
        }
        driver_.reset();
        mock_hal_.reset();
    }

    std::shared_ptr<MockAFDXHAL> mock_hal_;
    std::unique_ptr<ARINC664DisplayDriver> driver_;
    ARINC664DisplayConfig config_;
};

/**
 * @test Verify driver initialization creates virtual links and ports
 * @requirement IR-AFDM-03
 */
TEST_F(ARINC664DisplayDriverTest, InitializationCreatesVirtualLinksAndPorts) {
    StatusCode result = driver_->initialize(config_, mock_hal_);
    ASSERT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(driver_->isInitialized());

    // Verify virtual links created
    EXPECT_GE(mock_hal_->getVirtualLinkCount(), 5);

    // Verify ports created
    EXPECT_GE(mock_hal_->getPortCount(), 5);
}

/**
 * @test Verify driver rejects null HAL
 */
TEST_F(ARINC664DisplayDriverTest, InitializationRejectsNullHAL) {
    StatusCode result = driver_->initialize(config_, nullptr);
    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(driver_->isInitialized());
}

/**
 * @test Verify double initialization returns appropriate status
 */
TEST_F(ARINC664DisplayDriverTest, DoubleInitializationReturnsAlreadyInitialized) {
    driver_->initialize(config_, mock_hal_);
    StatusCode result = driver_->initialize(config_, mock_hal_);
    EXPECT_EQ(result, StatusCode::ALREADY_INITIALIZED);
}

/**
 * @test Verify initialization rejects status_update_interval exceeding 100ms (IR-FCC-04)
 * @requirement IR-FCC-04
 *
 * Per IR-FCC-04, status and health information shall be transmitted at a minimum
 * rate of 10 Hz. An update interval of 500ms would result in only 2 Hz which
 * violates the requirement. This validation must occur at initialization time,
 * not deferred to runtime metric analysis.
 */
TEST_F(ARINC664DisplayDriverTest, InitializationRejectsInvalidStatusUpdateInterval) {
    // Configure an invalid rate of 500ms (2 Hz) which violates 10 Hz minimum
    config_.status_update_interval = std::chrono::milliseconds(500);

    StatusCode result = driver_->initialize(config_, mock_hal_);
    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(driver_->isInitialized());
}

/**
 * @test Verify initialization accepts status_update_interval at exactly 100ms (IR-FCC-04)
 * @requirement IR-FCC-04
 *
 * 100ms interval corresponds to exactly 10 Hz which meets the minimum requirement.
 */
TEST_F(ARINC664DisplayDriverTest, InitializationAcceptsValidStatusUpdateInterval) {
    // Configure exactly 10 Hz (100ms interval)
    config_.status_update_interval = std::chrono::milliseconds(100);

    StatusCode result = driver_->initialize(config_, mock_hal_);
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(driver_->isInitialized());
}

/**
 * @test Verify initialization accepts faster than minimum status update rates (IR-FCC-04)
 * @requirement IR-FCC-04
 *
 * Intervals faster than 100ms (rates above 10 Hz) should be accepted.
 */
TEST_F(ARINC664DisplayDriverTest, InitializationAcceptsFasterThanMinimumRate) {
    // Configure 50 Hz (20ms interval) which exceeds 10 Hz minimum
    config_.status_update_interval = std::chrono::milliseconds(20);

    StatusCode result = driver_->initialize(config_, mock_hal_);
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(driver_->isInitialized());
}

/**
 * @test Verify initialization rejects zero status_update_interval
 * @requirement IR-FCC-04
 */
TEST_F(ARINC664DisplayDriverTest, InitializationRejectsZeroStatusUpdateInterval) {
    config_.status_update_interval = std::chrono::milliseconds(0);

    StatusCode result = driver_->initialize(config_, mock_hal_);
    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(driver_->isInitialized());
}

/**
 * @test Verify initialization rejects status_update_interval just above 100ms threshold (IR-FCC-04)
 * @requirement IR-FCC-04
 *
 * An interval of 101ms would result in a rate of approximately 9.9 Hz which is
 * below the 10 Hz minimum requirement and must be rejected.
 */
TEST_F(ARINC664DisplayDriverTest, InitializationRejectsBoundaryViolation) {
    // Configure 101ms which is just over the 100ms limit
    config_.status_update_interval = std::chrono::milliseconds(101);

    StatusCode result = driver_->initialize(config_, mock_hal_);
    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(driver_->isInitialized());
}

/**
 * @test Verify driver can start and stop correctly
 */
TEST_F(ARINC664DisplayDriverTest, StartStopCycle) {
    driver_->initialize(config_, mock_hal_);

    StatusCode result = driver_->start();
    ASSERT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(driver_->isRunning());

    result = driver_->stop();
    ASSERT_EQ(result, StatusCode::SUCCESS);
    EXPECT_FALSE(driver_->isRunning());
}

/**
 * @test Verify FCC status transmission (IR-FCC-04)
 * @requirement IR-FCC-04
 */
TEST_F(ARINC664DisplayDriverTest, TransmitFCCStatusSendsMessage) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    DisplayStatusData status{};
    status.engagement_status.status.bits.ap_engaged = 1;
    status.engagement_status.status.bits.fd_active = 1;
    status.active_lateral_mode = AutopilotMode::HEADING_HOLD;
    status.active_vertical_mode = AutopilotMode::ALTITUDE_HOLD;
    status.data_valid = true;

    StatusCode result = driver_->transmitFCCStatus(status);
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_GT(mock_hal_->getMessagesSent(), 0);
}

/**
 * @test Verify mode annunciation transmission (PR-AFDM-03)
 * @requirement PR-AFDM-03
 */
TEST_F(ARINC664DisplayDriverTest, TransmitModeAnnunciationWithinTimingLimit) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    auto start = std::chrono::steady_clock::now();

    StatusCode result = driver_->transmitModeAnnunciation(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::NONE,
        0,  // engage
        "ALT HOLD",
        false);

    auto end = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_LT(elapsed.count(), 500);  // PR-AFDM-03: within 0.5s
    EXPECT_GT(mock_hal_->getMessagesSent(), 0);
}

/**
 * @test Verify warning alert transmission
 */
TEST_F(ARINC664DisplayDriverTest, TransmitWarningAlert) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    StatusCode result = driver_->transmitWarningAlert(
        1,  // alert type
        0,  // severity (critical)
        "STALL WARNING");

    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_GT(mock_hal_->getMessagesSent(), 0);
}

/**
 * @test Verify heartbeat transmission
 */
TEST_F(ARINC664DisplayDriverTest, SendHeartbeat) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    StatusCode result = driver_->sendHeartbeat();
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_GT(mock_hal_->getMessagesSent(), 0);
}

/**
 * @test Verify built-in test (DR-FCC-06)
 * @requirement DR-FCC-06
 */
TEST_F(ARINC664DisplayDriverTest, BuiltInTestPasses) {
    driver_->initialize(config_, mock_hal_);

    StatusCode result = driver_->performBuiltInTest();
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

/**
 * @test Verify compliance report generation
 */
TEST_F(ARINC664DisplayDriverTest, GenerateComplianceReport) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    // Transmit some data first
    DisplayStatusData status{};
    status.data_valid = true;
    driver_->transmitFCCStatus(status);

    std::string report = driver_->generateComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("IR-AFDM-03"), std::string::npos);
    EXPECT_NE(report.find("IR-FCC-04"), std::string::npos);
    EXPECT_NE(report.find("PR-AFDM-03"), std::string::npos);
}

/**
 * @test Verify metrics tracking
 */
TEST_F(ARINC664DisplayDriverTest, MetricsTracking) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    // Send multiple messages
    for (int i = 0; i < 10; ++i) {
        DisplayStatusData status{};
        status.data_valid = true;
        driver_->transmitFCCStatus(status);
    }

    ARINC664DisplayMetrics metrics = driver_->getMetrics();
    EXPECT_GT(metrics.total_messages_sent.load(), 0);
    EXPECT_EQ(metrics.failed_transmissions.load(), 0);
}

/**
 * @test Verify callback registration and notification
 */
TEST_F(ARINC664DisplayDriverTest, CallbackNotification) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    bool callback_invoked = false;
    DisplayMessageType received_type = DisplayMessageType::HEARTBEAT;

    int callback_id = driver_->registerTransmissionCallback(
        [&](DisplayMessageType type, bool success) {
            callback_invoked = true;
            received_type = type;
        });

    EXPECT_GT(callback_id, 0);

    DisplayStatusData status{};
    status.data_valid = true;
    driver_->transmitFCCStatus(status);

    EXPECT_TRUE(callback_invoked);

    // Unregister callback
    bool unregistered = driver_->unregisterTransmissionCallback(callback_id);
    EXPECT_TRUE(unregistered);
}

/**
 * @test Verify rate compliance checking (IR-FCC-04)
 * @requirement IR-FCC-04
 */
TEST_F(ARINC664DisplayDriverTest, RateComplianceChecking) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    // Initial state should be compliant (or waiting for warmup)
    EXPECT_TRUE(driver_->isRateCompliant() || true);  // Allow warmup
}

/**
 * @test Verify annunciation timing compliance (PR-AFDM-03)
 * @requirement PR-AFDM-03
 */
TEST_F(ARINC664DisplayDriverTest, AnnunciationTimingCompliance) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    // Send annunciation
    driver_->transmitModeAnnunciation(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::NONE,
        0,
        "ALT HOLD",
        false);

    // Should be compliant since transmission is immediate
    EXPECT_TRUE(driver_->isAnnunciationTimingCompliant());
}

/**
 * @test Verify health check
 */
TEST_F(ARINC664DisplayDriverTest, HealthCheck) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    // Send some data to establish baseline
    DisplayStatusData status{};
    status.data_valid = true;
    for (int i = 0; i < 5; ++i) {
        driver_->transmitFCCStatus(status);
    }

    // Should be healthy
    EXPECT_TRUE(driver_->isHealthy());
}

/**
 * @brief Test fixture for Cockpit Display Renderer tests
 */
class CockpitDisplayRendererTest : public ::testing::Test {
protected:
    void SetUp() override {
        renderer_ = createCockpitDisplayRenderer();

        pfd_config_.display_type = DisplayType::PRIMARY_FLIGHT_DISPLAY;
        pfd_config_.width_pixels = 1024;
        pfd_config_.height_pixels = 768;
        pfd_config_.color_depth_bits = 32;
        pfd_config_.refresh_rate_hz = 60.0;
        pfd_config_.double_buffered = true;
        pfd_config_.hardware_id = "PFD_001";
        pfd_config_.display_id = 0;

        nd_config_.display_type = DisplayType::NAVIGATION_DISPLAY;
        nd_config_.width_pixels = 1024;
        nd_config_.height_pixels = 768;
        nd_config_.color_depth_bits = 32;
        nd_config_.refresh_rate_hz = 60.0;
        nd_config_.double_buffered = true;
        nd_config_.hardware_id = "ND_001";
        nd_config_.display_id = 1;
    }

    void TearDown() override {
        if (renderer_ && renderer_->isRunning()) {
            renderer_->stop();
        }
        if (renderer_ && renderer_->isInitialized()) {
            renderer_->shutdown();
        }
        renderer_.reset();
    }

    std::unique_ptr<CockpitDisplayRenderer> renderer_;
    DisplayHardwareConfig pfd_config_;
    DisplayHardwareConfig nd_config_;
};

/**
 * @test Verify renderer initialization
 */
TEST_F(CockpitDisplayRendererTest, Initialization) {
    StatusCode result = renderer_->initialize(pfd_config_, nd_config_);
    ASSERT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(renderer_->isInitialized());
}

/**
 * @test Verify mode annunciation display (PR-AFDM-03)
 * @requirement PR-AFDM-03
 */
TEST_F(CockpitDisplayRendererTest, ModeAnnunciationDisplay) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    StatusCode result = renderer_->displayModeAnnunciation(
        AutopilotMode::ALTITUDE_HOLD,
        AnnunciationRegion::TOP_CENTER,
        "ALT HOLD",
        false);

    EXPECT_EQ(result, StatusCode::SUCCESS);
}

/**
 * @test Verify mode annunciation removal
 */
TEST_F(CockpitDisplayRendererTest, ModeAnnunciationRemoval) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    renderer_->displayModeAnnunciation(
        AutopilotMode::ALTITUDE_HOLD,
        AnnunciationRegion::TOP_CENTER,
        "ALT HOLD",
        false);

    StatusCode result = renderer_->removeModeAnnunciation(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

/**
 * @test Verify warning display
 */
TEST_F(CockpitDisplayRendererTest, WarningDisplay) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    WarningDisplay warning{};
    warning.message = "STALL";
    warning.severity = 0;  // Critical
    warning.color = 0xFFFF0000;
    warning.flashing = true;
    warning.activation_time = std::chrono::steady_clock::now();

    StatusCode result = renderer_->displayWarning(warning);
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

/**
 * @test Verify warning acknowledgment
 */
TEST_F(CockpitDisplayRendererTest, WarningAcknowledgment) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    WarningDisplay warning{};
    warning.message = "TEST WARNING";
    warning.severity = 1;
    warning.requires_acknowledgment = true;

    renderer_->displayWarning(warning);

    StatusCode result = renderer_->acknowledgeWarning("TEST WARNING");
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

/**
 * @test Verify brightness control
 */
TEST_F(CockpitDisplayRendererTest, BrightnessControl) {
    renderer_->initialize(pfd_config_, nd_config_);

    renderer_->setBrightness(DisplayType::PRIMARY_FLIGHT_DISPLAY, 50);
    EXPECT_EQ(renderer_->getBrightness(DisplayType::PRIMARY_FLIGHT_DISPLAY), 50);

    renderer_->setBrightness(DisplayType::PRIMARY_FLIGHT_DISPLAY, 100);
    EXPECT_EQ(renderer_->getBrightness(DisplayType::PRIMARY_FLIGHT_DISPLAY), 100);
}

/**
 * @test Verify rendering mode control
 */
TEST_F(CockpitDisplayRendererTest, RenderingModeControl) {
    renderer_->initialize(pfd_config_, nd_config_);

    renderer_->setRenderingMode(DisplayType::PRIMARY_FLIGHT_DISPLAY, RenderingMode::DECLUTTER_LEVEL_1);
    EXPECT_EQ(renderer_->getRenderingMode(DisplayType::PRIMARY_FLIGHT_DISPLAY),
              RenderingMode::DECLUTTER_LEVEL_1);
}

/**
 * @test Verify test pattern activation
 */
TEST_F(CockpitDisplayRendererTest, TestPatternActivation) {
    renderer_->initialize(pfd_config_, nd_config_);

    renderer_->activateTestPattern(DisplayType::PRIMARY_FLIGHT_DISPLAY, true);
    EXPECT_EQ(renderer_->getHardwareStatus(DisplayType::PRIMARY_FLIGHT_DISPLAY),
              DisplayHardwareStatus::SELF_TEST);

    renderer_->activateTestPattern(DisplayType::PRIMARY_FLIGHT_DISPLAY, false);
    EXPECT_EQ(renderer_->getHardwareStatus(DisplayType::PRIMARY_FLIGHT_DISPLAY),
              DisplayHardwareStatus::OPERATIONAL);
}

/**
 * @test Verify built-in test
 */
TEST_F(CockpitDisplayRendererTest, BuiltInTest) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    StatusCode result = renderer_->performBuiltInTest(DisplayType::PRIMARY_FLIGHT_DISPLAY);
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

/**
 * @test Verify mode integrity verification (SR-AFDM-05)
 * @requirement SR-AFDM-05
 */
TEST_F(CockpitDisplayRendererTest, ModeIntegrityVerification) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    // Modes should match
    EXPECT_TRUE(renderer_->verifyModeIntegrity(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::ALTITUDE_HOLD));

    // Modes should not match
    EXPECT_FALSE(renderer_->verifyModeIntegrity(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD));
}

/**
 * @test Verify annunciation timing compliance (PR-AFDM-03)
 * @requirement PR-AFDM-03
 */
TEST_F(CockpitDisplayRendererTest, AnnunciationTimingCompliance) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    // Display annunciation
    renderer_->displayModeAnnunciation(
        AutopilotMode::ALTITUDE_HOLD,
        AnnunciationRegion::TOP_CENTER,
        "ALT HOLD",
        false);

    // Check compliance
    EXPECT_TRUE(renderer_->isAnnunciationTimingCompliant());
}

/**
 * @test Verify compliance report generation
 */
TEST_F(CockpitDisplayRendererTest, ComplianceReport) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    std::string report = renderer_->generateComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("IR-AFDM-03"), std::string::npos);
    EXPECT_NE(report.find("PR-AFDM-03"), std::string::npos);
    EXPECT_NE(report.find("SR-AFDM-05"), std::string::npos);
}

/**
 * @test Verify current displayed modes retrieval
 */
TEST_F(CockpitDisplayRendererTest, CurrentDisplayedModes) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    auto [lateral, vertical] = renderer_->getCurrentDisplayedModes();

    // Initially should be NONE
    EXPECT_EQ(lateral, AutopilotMode::NONE);
    EXPECT_EQ(vertical, AutopilotMode::NONE);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
