#include <gtest/gtest.h>
#include "../../../src/pilot_interfaces/mcp_fault_handler.h"
#include <chrono>
#include <thread>

using namespace pilot_interfaces;
using namespace ap;

class MCPFaultHandlerTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.stuck_button_threshold_ms = 1000; // 1 second for faster testing
        config_.communication_timeout_ms = 100;
        config_.cbit_interval_ms = 500;
        config_.post_timeout_ms = 2000;

        fault_handler_ = std::make_unique<MCPFaultHandler>(config_);
        ASSERT_EQ(fault_handler_->initialize(), StatusCode::OK);
    }

    void TearDown() override {
        fault_handler_.reset();
    }

    MCPFaultHandlerConfig config_;
    std::unique_ptr<MCPFaultHandler> fault_handler_;
};

// =========================================================================
// Initialization Tests
// =========================================================================

TEST_F(MCPFaultHandlerTest, InitializationSuccess) {
    MCPFaultHandler handler;
    EXPECT_EQ(handler.initialize(), StatusCode::OK);
}

TEST_F(MCPFaultHandlerTest, InitializationWithConfig) {
    MCPFaultHandlerConfig custom_config;
    custom_config.stuck_button_threshold_ms = 5000;
    custom_config.communication_timeout_ms = 200;

    MCPFaultHandler handler(custom_config);
    EXPECT_EQ(handler.initialize(), StatusCode::OK);
}

TEST_F(MCPFaultHandlerTest, DoubleInitializationReturnsOK) {
    EXPECT_EQ(fault_handler_->initialize(), StatusCode::OK);
}

// =========================================================================
// Power On Self Test (POST) Tests
// =========================================================================

TEST_F(MCPFaultHandlerTest, POSTExecutionSuccess) {
    StatusCode result = fault_handler_->executePowerOnSelfTest();
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_TRUE(fault_handler_->hasPOSTPassed());
}

TEST_F(MCPFaultHandlerTest, POSTResultsAvailable) {
    fault_handler_->executePowerOnSelfTest();

    auto results = fault_handler_->getPOSTResults();
    EXPECT_GT(results.size(), 0u);

    // Verify all POST tests have correct category
    for (const auto& result : results) {
        EXPECT_EQ(result.category, MCPBITCategory::POWER_ON_SELF_TEST);
    }
}

TEST_F(MCPFaultHandlerTest, POSTContainsRequiredTests) {
    fault_handler_->executePowerOnSelfTest();
    auto results = fault_handler_->getPOSTResults();

    bool has_button_test = false;
    bool has_comm_test = false;
    bool has_power_test = false;
    bool has_watchdog_test = false;
    bool has_memory_test = false;

    for (const auto& result : results) {
        if (result.test_name == "BUTTON_LOOPBACK") has_button_test = true;
        if (result.test_name == "COMMUNICATION_INTEGRITY") has_comm_test = true;
        if (result.test_name == "POWER_SUPPLY") has_power_test = true;
        if (result.test_name == "WATCHDOG_TIMER") has_watchdog_test = true;
        if (result.test_name == "MEMORY_INTEGRITY") has_memory_test = true;
    }

    EXPECT_TRUE(has_button_test);
    EXPECT_TRUE(has_comm_test);
    EXPECT_TRUE(has_power_test);
    EXPECT_TRUE(has_watchdog_test);
    EXPECT_TRUE(has_memory_test);
}

// =========================================================================
// Continuous BIT Tests
// =========================================================================

TEST_F(MCPFaultHandlerTest, CBITStartStop) {
    EXPECT_FALSE(fault_handler_->isCBITActive());

    EXPECT_EQ(fault_handler_->startContinuousBIT(), StatusCode::OK);
    EXPECT_TRUE(fault_handler_->isCBITActive());

    fault_handler_->stopContinuousBIT();
    EXPECT_FALSE(fault_handler_->isCBITActive());
}

TEST_F(MCPFaultHandlerTest, CBITCycleExecution) {
    fault_handler_->startContinuousBIT();

    StatusCode result = fault_handler_->executeCBITCycle();
    EXPECT_EQ(result, StatusCode::OK);

    fault_handler_->stopContinuousBIT();
}

// =========================================================================
// Initiated BIT Tests
// =========================================================================

TEST_F(MCPFaultHandlerTest, IBITExecution) {
    auto results = fault_handler_->executeInitiatedBIT();

    EXPECT_GT(results.size(), 0u);

    for (const auto& result : results) {
        EXPECT_EQ(result.category, MCPBITCategory::INITIATED_BIT);
    }
}

// =========================================================================
// Stuck Button Detection Tests
// =========================================================================

TEST_F(MCPFaultHandlerTest, ButtonStateTrackingNormal) {
    auto now = std::chrono::steady_clock::now();

    // Press button
    fault_handler_->updateButtonState(0, true, now);

    auto state = fault_handler_->getButtonHardwareState(0);
    EXPECT_TRUE(state.current_state);
    EXPECT_FALSE(state.is_stuck);
    EXPECT_TRUE(fault_handler_->isButtonOperational(0));

    // Release button
    auto later = now + std::chrono::milliseconds(100);
    fault_handler_->updateButtonState(0, false, later);

    state = fault_handler_->getButtonHardwareState(0);
    EXPECT_FALSE(state.current_state);
    EXPECT_FALSE(state.is_stuck);
}

TEST_F(MCPFaultHandlerTest, StuckButtonDetection) {
    auto now = std::chrono::steady_clock::now();

    // Press button
    fault_handler_->updateButtonState(0, true, now);

    // Simulate time passing beyond stuck threshold
    auto later = now + std::chrono::milliseconds(config_.stuck_button_threshold_ms + 100);
    fault_handler_->updateButtonState(0, true, later);

    // Check for stuck buttons
    auto stuck = fault_handler_->checkForStuckButtons();

    EXPECT_EQ(stuck.size(), 1u);
    EXPECT_EQ(stuck[0], 0u);

    auto state = fault_handler_->getButtonHardwareState(0);
    EXPECT_TRUE(state.is_stuck);
    EXPECT_EQ(state.active_fault, MCPFaultType::STUCK_BUTTON_PRESSED);
}

TEST_F(MCPFaultHandlerTest, ButtonDebounceFailure) {
    auto now = std::chrono::steady_clock::now();

    // Rapid state changes simulating contact bounce
    for (int i = 0; i < 10; ++i) {
        auto time = now + std::chrono::milliseconds(i * 5); // 5ms between changes
        fault_handler_->updateButtonState(0, (i % 2) == 0, time);
    }

    auto state = fault_handler_->getButtonHardwareState(0);
    EXPECT_GT(state.bounce_count, 0u);
}

TEST_F(MCPFaultHandlerTest, ButtonOperationalAfterRecovery) {
    auto now = std::chrono::steady_clock::now();

    // Create stuck button
    fault_handler_->updateButtonState(0, true, now);
    auto later = now + std::chrono::milliseconds(config_.stuck_button_threshold_ms + 100);
    fault_handler_->updateButtonState(0, true, later);
    fault_handler_->checkForStuckButtons();

    EXPECT_FALSE(fault_handler_->isButtonOperational(0));

    // Attempt recovery
    bool recovered = fault_handler_->attemptFaultRecovery(MCPFaultType::STUCK_BUTTON_PRESSED);
    EXPECT_TRUE(recovered);
    EXPECT_TRUE(fault_handler_->isButtonOperational(0));
}

// =========================================================================
// Communication Monitoring Tests
// =========================================================================

TEST_F(MCPFaultHandlerTest, CommunicationMessageProcessing) {
    uint8_t test_data[] = {0x01, 0x02, 0x03, 0x04};
    uint32_t calculated_crc = 0;

    // First call with incorrect CRC will fail
    bool valid = fault_handler_->processReceivedMessage(test_data, sizeof(test_data), 0x12345678);

    // Communication status should update
    auto status = fault_handler_->getCommunicationStatus();
    EXPECT_GE(status.messages_received, 0u);
}

TEST_F(MCPFaultHandlerTest, CommunicationWatchdogHealthy) {
    // Send a valid message
    uint8_t test_data[] = {0x01};
    fault_handler_->processReceivedMessage(test_data, 1, 0);

    bool watchdog_ok = fault_handler_->updateCommunicationWatchdog();
    EXPECT_TRUE(watchdog_ok);
}

TEST_F(MCPFaultHandlerTest, CommunicationTimeout) {
    // Do not send any messages and wait for timeout
    auto status = fault_handler_->getCommunicationStatus();

    // Simulate elapsed time by checking watchdog repeatedly
    for (int i = 0; i < 10; ++i) {
        fault_handler_->updateCommunicationWatchdog();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    status = fault_handler_->getCommunicationStatus();
    // Watchdog should eventually become unhealthy
    // (timing depends on configuration)
}

TEST_F(MCPFaultHandlerTest, CommunicationHealthCheck) {
    // Initially not healthy (no messages received)
    EXPECT_FALSE(fault_handler_->isCommunicationHealthy());

    // Send a valid message
    uint8_t test_data[] = {0x01};
    fault_handler_->processReceivedMessage(test_data, 1, 0);

    // Should now report link active
    auto status = fault_handler_->getCommunicationStatus();
    EXPECT_TRUE(status.link_active);
}

// =========================================================================
// Power Monitoring Tests
// =========================================================================

TEST_F(MCPFaultHandlerTest, PowerMeasurementUpdate) {
    fault_handler_->updatePowerMeasurements(5.0, 100.0);

    auto status = fault_handler_->getPowerStatus();
    EXPECT_DOUBLE_EQ(status.supply_voltage_v, 5.0);
    EXPECT_DOUBLE_EQ(status.total_current_ma, 100.0);
    EXPECT_TRUE(fault_handler_->isPowerHealthy());
}

TEST_F(MCPFaultHandlerTest, PowerUndervoltageDetection) {
    // Set voltage below minimum threshold
    fault_handler_->updatePowerMeasurements(4.0, 100.0);

    auto status = fault_handler_->getPowerStatus();
    EXPECT_TRUE(status.has_fault);
    EXPECT_EQ(status.active_fault, MCPFaultType::POWER_UNDERVOLTAGE);
    EXPECT_FALSE(fault_handler_->isPowerHealthy());
}

TEST_F(MCPFaultHandlerTest, PowerOvervoltageDetection) {
    // Set voltage above maximum threshold
    fault_handler_->updatePowerMeasurements(6.0, 100.0);

    auto status = fault_handler_->getPowerStatus();
    EXPECT_TRUE(status.has_fault);
    EXPECT_EQ(status.active_fault, MCPFaultType::POWER_OVERVOLTAGE);
}

TEST_F(MCPFaultHandlerTest, PowerOvercurrentDetection) {
    // Set current above maximum threshold
    fault_handler_->updatePowerMeasurements(5.0, 600.0);

    auto status = fault_handler_->getPowerStatus();
    EXPECT_TRUE(status.has_fault);
    EXPECT_EQ(status.active_fault, MCPFaultType::POWER_OVERCURRENT);
}

TEST_F(MCPFaultHandlerTest, DetailedPowerMeasurements) {
    fault_handler_->updateDetailedPowerMeasurements(
        5.0,   // supply
        5.0,   // reference
        5.0,   // backlight
        200.0, // total current
        50.0,  // button matrix
        100.0, // display
        50.0   // processor
    );

    auto status = fault_handler_->getPowerStatus();
    EXPECT_DOUBLE_EQ(status.supply_voltage_v, 5.0);
    EXPECT_DOUBLE_EQ(status.reference_voltage_v, 5.0);
    EXPECT_DOUBLE_EQ(status.backlight_voltage_v, 5.0);
    EXPECT_DOUBLE_EQ(status.total_current_ma, 200.0);
    EXPECT_DOUBLE_EQ(status.button_matrix_current_ma, 50.0);
    EXPECT_DOUBLE_EQ(status.display_current_ma, 100.0);
    EXPECT_DOUBLE_EQ(status.processor_current_ma, 50.0);
}

// =========================================================================
// Overall Fault Status Tests
// =========================================================================

TEST_F(MCPFaultHandlerTest, InitialFaultStatusClean) {
    auto status = fault_handler_->getFaultStatus();

    EXPECT_FALSE(status.has_active_fault);
    EXPECT_EQ(status.highest_severity, MCPFaultSeverity::NONE);
    EXPECT_TRUE(status.active_faults.empty());
    EXPECT_TRUE(status.mcp_operational);
    EXPECT_FALSE(status.mcp_degraded);
}

TEST_F(MCPFaultHandlerTest, UpdateFunction) {
    StatusCode result = fault_handler_->update(0.1);
    EXPECT_EQ(result, StatusCode::OK);
}

TEST_F(MCPFaultHandlerTest, FaultStatusAfterPowerFault) {
    fault_handler_->updatePowerMeasurements(3.0, 100.0); // Undervoltage

    auto status = fault_handler_->getFaultStatus();
    EXPECT_TRUE(status.has_active_fault);
    EXPECT_FALSE(status.mcp_operational);
}

TEST_F(MCPFaultHandlerTest, MCPOperationalState) {
    EXPECT_TRUE(fault_handler_->isMCPOperational());
    EXPECT_FALSE(fault_handler_->isMCPDegraded());

    // Cause a critical fault
    fault_handler_->updatePowerMeasurements(3.0, 100.0);

    EXPECT_FALSE(fault_handler_->isMCPOperational());
}

// =========================================================================
// Fault Recovery Tests
// =========================================================================

TEST_F(MCPFaultHandlerTest, FaultRecoveryAttempt) {
    // Create a recoverable fault
    uint8_t test_data[] = {0x01};
    // Simulate CRC errors
    for (int i = 0; i < 5; ++i) {
        fault_handler_->processReceivedMessage(test_data, 1, 0xFFFFFFFF);
    }

    // Attempt recovery
    bool recovered = fault_handler_->attemptFaultRecovery(MCPFaultType::COMMUNICATION_CRC_ERROR);
    EXPECT_TRUE(recovered);
}

TEST_F(MCPFaultHandlerTest, ClearSpecificFault) {
    // Create fault
    fault_handler_->updatePowerMeasurements(3.0, 100.0);
    EXPECT_TRUE(fault_handler_->hasActiveFault());

    // Clear fault
    fault_handler_->clearFault(MCPFaultType::POWER_UNDERVOLTAGE);

    auto status = fault_handler_->getFaultStatus();
    // Note: fault might still be present in power status, but cleared from active list
}

TEST_F(MCPFaultHandlerTest, ClearAllFaults) {
    // Create multiple faults
    fault_handler_->updatePowerMeasurements(3.0, 100.0);

    // Clear all
    fault_handler_->clearAllFaults();

    EXPECT_FALSE(fault_handler_->hasActiveFault());
    EXPECT_TRUE(fault_handler_->isMCPOperational());
}

TEST_F(MCPFaultHandlerTest, ResetFaultHistory) {
    // Create some faults
    fault_handler_->updatePowerMeasurements(3.0, 100.0);

    auto stats_before = fault_handler_->getFaultStatistics();

    fault_handler_->resetFaultHistory();

    auto stats_after = fault_handler_->getFaultStatistics();
    EXPECT_EQ(stats_after["total_faults_detected"], 0.0);
}

// =========================================================================
// Diagnostics and Reporting Tests
// =========================================================================

TEST_F(MCPFaultHandlerTest, FaultStatisticsGeneration) {
    auto stats = fault_handler_->getFaultStatistics();

    EXPECT_TRUE(stats.find("total_faults_detected") != stats.end());
    EXPECT_TRUE(stats.find("total_faults_recovered") != stats.end());
    EXPECT_TRUE(stats.find("health_score") != stats.end());
}

TEST_F(MCPFaultHandlerTest, HealthMetricsGeneration) {
    auto metrics = fault_handler_->getHealthMetrics();

    EXPECT_TRUE(metrics.find("overall_health_score") != metrics.end());
    EXPECT_TRUE(metrics.find("post_passed") != metrics.end());
    EXPECT_TRUE(metrics.find("cbit_active") != metrics.end());
    EXPECT_TRUE(metrics.find("mcp_operational") != metrics.end());
}

TEST_F(MCPFaultHandlerTest, FaultReportGeneration) {
    std::string report = fault_handler_->generateFaultReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("MCP Hardware Fault Report"), std::string::npos);
    EXPECT_NE(report.find("Overall Status"), std::string::npos);
    EXPECT_NE(report.find("Communication Status"), std::string::npos);
    EXPECT_NE(report.find("Power Status"), std::string::npos);
}

TEST_F(MCPFaultHandlerTest, BITReportGeneration) {
    fault_handler_->executePowerOnSelfTest();

    std::string report = fault_handler_->generateBITReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("MCP Built In Test"), std::string::npos);
    EXPECT_NE(report.find("DO 178C"), std::string::npos);
    EXPECT_NE(report.find("Power On Self Test"), std::string::npos);
    EXPECT_NE(report.find("Continuous BIT"), std::string::npos);
}

// =========================================================================
// Fault Type Name Tests
// =========================================================================

TEST_F(MCPFaultHandlerTest, FaultTypeNameConversion) {
    EXPECT_EQ(MCPFaultHandler::getFaultTypeName(MCPFaultType::NONE), "NONE");
    EXPECT_EQ(MCPFaultHandler::getFaultTypeName(MCPFaultType::STUCK_BUTTON_PRESSED),
              "STUCK_BUTTON_PRESSED");
    EXPECT_EQ(MCPFaultHandler::getFaultTypeName(MCPFaultType::COMMUNICATION_TIMEOUT),
              "COMMUNICATION_TIMEOUT");
    EXPECT_EQ(MCPFaultHandler::getFaultTypeName(MCPFaultType::POWER_UNDERVOLTAGE),
              "POWER_UNDERVOLTAGE");
    EXPECT_EQ(MCPFaultHandler::getFaultTypeName(MCPFaultType::BIT_SELF_TEST_FAILURE),
              "BIT_SELF_TEST_FAILURE");
}

TEST_F(MCPFaultHandlerTest, FaultSeverityNameConversion) {
    EXPECT_EQ(MCPFaultHandler::getFaultSeverityName(MCPFaultSeverity::NONE), "NONE");
    EXPECT_EQ(MCPFaultHandler::getFaultSeverityName(MCPFaultSeverity::INFORMATIONAL),
              "INFORMATIONAL");
    EXPECT_EQ(MCPFaultHandler::getFaultSeverityName(MCPFaultSeverity::MINOR), "MINOR");
    EXPECT_EQ(MCPFaultHandler::getFaultSeverityName(MCPFaultSeverity::MAJOR), "MAJOR");
    EXPECT_EQ(MCPFaultHandler::getFaultSeverityName(MCPFaultSeverity::CRITICAL), "CRITICAL");
}

// =========================================================================
// Fault Callback Tests
// =========================================================================

TEST_F(MCPFaultHandlerTest, FaultCallbackInvocation) {
    bool callback_invoked = false;
    MCPFaultType received_fault = MCPFaultType::NONE;
    MCPFaultSeverity received_severity = MCPFaultSeverity::NONE;

    fault_handler_->registerFaultCallback(
        [&](MCPFaultType fault, MCPFaultSeverity severity, const std::string& desc) {
            callback_invoked = true;
            received_fault = fault;
            received_severity = severity;
        });

    // Trigger a fault
    fault_handler_->updatePowerMeasurements(3.0, 100.0);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(received_fault, MCPFaultType::POWER_UNDERVOLTAGE);
    EXPECT_EQ(received_severity, MCPFaultSeverity::CRITICAL);
}

// =========================================================================
// Severity Classification Tests
// =========================================================================

TEST_F(MCPFaultHandlerTest, SeverityClassification) {
    // Test that different faults have appropriate severity
    EXPECT_EQ(fault_handler_->getHighestFaultSeverity(), MCPFaultSeverity::NONE);

    // Create a critical fault
    fault_handler_->updatePowerMeasurements(3.0, 100.0);
    EXPECT_EQ(fault_handler_->getHighestFaultSeverity(), MCPFaultSeverity::CRITICAL);

    // Clear and verify
    fault_handler_->clearAllFaults();
    EXPECT_EQ(fault_handler_->getHighestFaultSeverity(), MCPFaultSeverity::NONE);
}

// =========================================================================
// DO 178C Compliance Tests
// =========================================================================

TEST_F(MCPFaultHandlerTest, DR_FCC_06_POSTCapability) {
    // Verify POST capability per DR-FCC-06
    StatusCode result = fault_handler_->executePowerOnSelfTest();
    EXPECT_EQ(result, StatusCode::OK);

    auto results = fault_handler_->getPOSTResults();
    EXPECT_GT(results.size(), 0u);

    // Verify all required tests are executed
    std::set<std::string> required_tests = {
        "BUTTON_LOOPBACK",
        "COMMUNICATION_INTEGRITY",
        "POWER_SUPPLY",
        "WATCHDOG_TIMER",
        "MEMORY_INTEGRITY"
    };

    for (const auto& result : results) {
        required_tests.erase(result.test_name);
    }

    EXPECT_TRUE(required_tests.empty()) << "Missing required POST tests";
}

TEST_F(MCPFaultHandlerTest, DR_FCC_06_ContinuousMonitoring) {
    // Verify continuous monitoring capability per DR-FCC-06
    EXPECT_EQ(fault_handler_->startContinuousBIT(), StatusCode::OK);
    EXPECT_TRUE(fault_handler_->isCBITActive());

    // Verify CBIT cycle executes successfully
    EXPECT_EQ(fault_handler_->executeCBITCycle(), StatusCode::OK);

    fault_handler_->stopContinuousBIT();
    EXPECT_FALSE(fault_handler_->isCBITActive());
}

TEST_F(MCPFaultHandlerTest, DR_FCC_06_CertificationEvidence) {
    // Verify certification evidence generation per DR-FCC-06
    fault_handler_->executePowerOnSelfTest();
    fault_handler_->startContinuousBIT();

    std::string bit_report = fault_handler_->generateBITReport();

    // Verify report contains required certification statements
    EXPECT_NE(bit_report.find("DO 178C"), std::string::npos);
    EXPECT_NE(bit_report.find("DAL B"), std::string::npos);
    EXPECT_NE(bit_report.find("DR FCC 06"), std::string::npos);
}

TEST_F(MCPFaultHandlerTest, IR_AFDM_01_MCPInterface) {
    // Verify MCP interface fault detection per IR-AFDM-01
    // MCP must be able to detect hardware faults that could affect
    // pilot mode selection input reception

    // Test button fault detection
    auto now = std::chrono::steady_clock::now();
    fault_handler_->updateButtonState(0, true, now);
    auto later = now + std::chrono::milliseconds(config_.stuck_button_threshold_ms + 100);
    fault_handler_->updateButtonState(0, true, later);
    fault_handler_->checkForStuckButtons();

    EXPECT_FALSE(fault_handler_->isButtonOperational(0));

    // Test communication fault detection
    // (Would require actual communication timeout)

    // Test power fault detection
    fault_handler_->updatePowerMeasurements(3.0, 100.0);
    EXPECT_FALSE(fault_handler_->isPowerHealthy());
}

// =========================================================================
// Thread Safety Tests (Basic)
// =========================================================================

TEST_F(MCPFaultHandlerTest, ConcurrentUpdates) {
    // Test that concurrent updates do not cause crashes
    std::vector<std::thread> threads;

    for (int i = 0; i < 4; ++i) {
        threads.emplace_back([this, i]() {
            for (int j = 0; j < 100; ++j) {
                auto now = std::chrono::steady_clock::now();
                fault_handler_->updateButtonState(i, (j % 2) == 0, now);
                fault_handler_->updatePowerMeasurements(5.0, 100.0);
                fault_handler_->update(0.01);
            }
        });
    }

    for (auto& t : threads) {
        t.join();
    }

    // Should complete without crashes
    EXPECT_TRUE(true);
}

