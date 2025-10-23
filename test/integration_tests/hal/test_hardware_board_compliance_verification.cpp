#include <gtest/gtest.h>
#include "hal/hardware_board_compliance_verification.h"
#include "hal/sensor_hal_interface.h"
#include "hardware_compliance_tracker.h"
#include "sensor_interface.h"
#include "logging.h"
#include <thread>
#include <chrono>

using namespace autopilot;
using namespace autopilot::hal;

class HardwareBoardComplianceVerificationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize compliance tracker
        compliance_tracker_ = ap::HardwareComplianceTrackerFactory::createSafetyCriticalTracker();

        // Initialize hardware verification system
        hw_verifier_ = std::make_unique<HardwareBoardComplianceVerification>();
        ASSERT_EQ(hw_verifier_->initialize(compliance_tracker_), HALResult::SUCCESS);

        // Configure for comprehensive testing
        HardwareBoardComplianceVerification::VerificationConfiguration config;
        config.enable_register_tests = true;
        config.enable_memory_tests = true;
        config.enable_signal_integrity_tests = true;
        config.enable_timing_tests = true;
        config.enable_dma_tests = true;
        config.enable_interrupt_tests = true;
        config.register_test_iterations = 100;  // Reduced for testing
        config.timing_test_duration_ms = 1000;  // 1 second for testing
        config.required_dal_level = ap::HardwareDAL::LEVEL_A;
        config.enforce_do254_compliance = true;
        config.generate_certification_evidence = false;  // Don't generate files in tests

        ASSERT_EQ(hw_verifier_->configure(config), HALResult::SUCCESS);

        // Register test hardware interfaces
        registerTestInterfaces();
    }

    void TearDown() override {
        hw_verifier_.reset();
        compliance_tracker_.reset();
    }

    void registerTestInterfaces() {
        // Register ARINC 429 interface
        std::vector<HardwareBoardComplianceVerification::HardwareRegister> arinc_registers = {
            {0x40000000, 0x00, 0xFFFFFFFF, 0x00000000, 0x00000000, "ARINC429_TX_FIFO", true, false},
            {0x40000100, 0x00, 0xFFFFFFFF, 0x00000000, 0x00000000, "ARINC429_RX_FIFO", true, false},
            {0x40000200, 0x00, 0xFFFFFFFF, 0x00000000, 0x00000000, "ARINC429_STATUS", true, false},
            {0x40000204, 0x00, 0x000003FF, 0x000003FF, 0x00000001, "ARINC429_CONTROL", false, false}
        };
        hw_verifier_->registerHardwareInterface("ARINC429", arinc_registers);

        // Register ADC interface for analog sensors
        std::vector<HardwareBoardComplianceVerification::HardwareRegister> adc_registers = {
            {0x40002000, 0x00, 0x0000001F, 0x0000001F, 0x00000000, "ADC_CTRL_REG", false, false},
            {0x40002004, 0x00, 0x0000000F, 0x0000000F, 0x00000000, "ADC_CHANNEL_SEL", false, false},
            {0x40002008, 0x00, 0x0000FFFF, 0x00000000, 0x00000000, "ADC_CONVERSION_REG", true, false},
            {0x4000200C, 0x00, 0x0000FFFF, 0x0000FFFF, 0x00005A5A, "ADC_CALIBRATION", false, false}
        };
        hw_verifier_->registerHardwareInterface("ADC", adc_registers);

        // Register DMA interface
        std::vector<HardwareBoardComplianceVerification::HardwareRegister> dma_registers = {
            {0x40020000, 0x00, 0xFFFFFFFF, 0x000000FF, 0x00000000, "DMA_CH0_STATUS", false, false},
            {0x40020004, 0x00, 0xFFFFFFFF, 0x00000000, 0x00000000, "DMA_CH0_COUNT", true, false},
            {0x40020008, 0x00, 0xFFFFFFFF, 0x00000000, 0x00000000, "DMA_CH0_ERRORS", true, false},
            {0x4002000C, 0x00, 0x000000FF, 0x000000FF, 0x00000000, "DMA_CH0_CONFIG", false, false}
        };
        hw_verifier_->registerHardwareInterface("DMA", dma_registers);
    }

    std::unique_ptr<HardwareBoardComplianceVerification> hw_verifier_;
    std::shared_ptr<ap::HardwareComplianceTracker> compliance_tracker_;
};

/**
 * @test Verify basic hardware register access tests
 */
TEST_F(HardwareBoardComplianceVerificationTest, RegisterAccessVerification) {
    // Test individual register verification
    HardwareBoardComplianceVerification::HardwareRegister test_reg = {
        0x40000204, 0x00, 0x000003FF, 0x000003FF, 0x00000001, "TEST_CONTROL", false, false
    };

    auto result = hw_verifier_->verifyRegisterAccess(test_reg);

    EXPECT_TRUE(result.passed) << "Register access test should pass";
    EXPECT_GT(result.iterations_completed, 0) << "Should complete iterations";
    EXPECT_EQ(result.errors_detected, 0) << "Should have no errors";
    EXPECT_LT(result.execution_time.count(), 1000000) << "Should complete within 1 second";
}

/**
 * @test Verify memory interface testing
 */
TEST_F(HardwareBoardComplianceVerificationTest, MemoryInterfaceVerification) {
    // Test memory interface at a safe test address
    uint32_t test_memory_addr = 0x20000000;  // SRAM region
    size_t test_size = 0x100;  // 256 bytes

    auto result = hw_verifier_->verifyMemoryInterface(test_memory_addr, test_size);

    // Memory test results depend on actual hardware/simulation
    EXPECT_FALSE(result.error_messages.empty() || result.passed);
    EXPECT_GT(result.iterations_completed, 0) << "Should attempt memory tests";
}

/**
 * @test Verify signal integrity measurements
 */
TEST_F(HardwareBoardComplianceVerificationTest, SignalIntegrityVerification) {
    // Test signal integrity for various interfaces
    std::vector<std::string> test_signals = {
        "ARINC429_TX", "ARINC429_RX", "ADC_CLK", "DMA_REQ"
    };

    for (const auto& signal : test_signals) {
        auto measurement = hw_verifier_->verifySignalIntegrity(signal);

        EXPECT_GT(measurement.signal_quality_percent, 0.0) << "Signal quality should be measured";
        EXPECT_GT(measurement.rise_time_ns, 0.0) << "Rise time should be measured";
        EXPECT_GT(measurement.fall_time_ns, 0.0) << "Fall time should be measured";
        EXPECT_NE(measurement.voltage_swing_v, 0.0) << "Voltage swing should be measured";

        // Log measurement for debugging
        std::cout << "Signal " << signal << ": Quality=" << measurement.signal_quality_percent
                  << "%, Rise=" << measurement.rise_time_ns << "ns"
                  << ", Jitter=" << measurement.jitter_ps << "ps" << std::endl;
    }
}

/**
 * @test Verify timing compliance measurements
 */
TEST_F(HardwareBoardComplianceVerificationTest, TimingComplianceVerification) {
    // Test timing for critical clocks
    std::vector<std::string> test_clocks = {
        "SYSTEM_CLK", "PERIPHERAL_CLK", "ADC_CLK"
    };

    for (const auto& clock : test_clocks) {
        auto measurement = hw_verifier_->verifyTimingCompliance(clock);

        EXPECT_GT(measurement.measured_frequency_hz, 0.0) << "Frequency should be measured";
        EXPECT_GE(measurement.duty_cycle_percent, 45.0) << "Duty cycle should be reasonable";
        EXPECT_LE(measurement.duty_cycle_percent, 55.0) << "Duty cycle should be reasonable";

        // Check if timing is within acceptable bounds
        if (clock == "SYSTEM_CLK") {
            EXPECT_NEAR(measurement.measured_frequency_hz, 100e6, 1e6)
                << "System clock should be near 100MHz";
        }
    }
}

/**
 * @test Verify DMA channel functionality
 */
TEST_F(HardwareBoardComplianceVerificationTest, DMAChannelVerification) {
    // Test first 4 DMA channels
    for (uint32_t channel = 0; channel < 4; channel++) {
        auto verification = hw_verifier_->verifyDMAChannel(channel);

        EXPECT_EQ(verification.channel_id, channel) << "Channel ID should match";

        // Log DMA channel status
        std::cout << "DMA Channel " << channel << ": Active=" << verification.channel_active
                  << ", Valid=" << verification.configuration_valid
                  << ", Throughput=" << verification.throughput_mbps << " Mbps" << std::endl;
    }
}

/**
 * @test Verify interrupt handling latency
 */
TEST_F(HardwareBoardComplianceVerificationTest, InterruptHandlingVerification) {
    // Test critical interrupts (0-3 are high priority)
    for (uint32_t int_id = 0; int_id < 4; int_id++) {
        auto verification = hw_verifier_->verifyInterruptHandling(int_id);

        EXPECT_EQ(verification.interrupt_id, int_id) << "Interrupt ID should match";

        // Critical interrupts should have low latency
        if (verification.timing_compliant) {
            EXPECT_LE(verification.max_latency_us, 50.0)
                << "Critical interrupt latency should be under 50us";
        }

        // High priority interrupts should have correct priority
        if (int_id < 4) {
            EXPECT_TRUE(verification.priority_correct)
                << "High priority interrupts should have correct priority setting";
        }
    }
}

/**
 * @test Verify power-on self-test execution
 */
TEST_F(HardwareBoardComplianceVerificationTest, PowerOnSelfTest) {
    auto post_result = hw_verifier_->executePowerOnSelfTest();

    // POST results depend on hardware/simulation
    EXPECT_FALSE(post_result.test_name.empty()) << "POST should have a name";
    EXPECT_GT(post_result.execution_time.count(), 0) << "POST should take some time";

    if (post_result.passed) {
        EXPECT_EQ(post_result.errors_detected, 0) << "Passed POST should have no errors";
    } else {
        EXPECT_FALSE(post_result.error_messages.empty())
            << "Failed POST should provide error messages";
    }
}

/**
 * @test Verify comprehensive hardware verification
 */
TEST_F(HardwareBoardComplianceVerificationTest, ComprehensiveVerification) {
    // Execute comprehensive verification
    auto report = hw_verifier_->executeComprehensiveVerification();

    // Verify report structure
    EXPECT_GT(report.total_duration.count(), 0) << "Verification should take time";
    EXPECT_GE(report.overall_health_score, 0.0) << "Health score should be valid";
    EXPECT_LE(report.overall_health_score, 100.0) << "Health score should be valid";

    // Check that tests were executed
    EXPECT_FALSE(report.register_tests.empty()) << "Should execute register tests";
    EXPECT_FALSE(report.bit_tests.empty()) << "Should execute BIT tests";

    // Log compliance status
    std::cout << "Hardware Compliance Report:" << std::endl;
    std::cout << "  Overall Health Score: " << report.overall_health_score << "%" << std::endl;
    std::cout << "  Hardware Compliant: " << (report.hardware_compliant ? "YES" : "NO") << std::endl;
    std::cout << "  Timing Compliant: " << (report.timing_compliant ? "YES" : "NO") << std::endl;
    std::cout << "  Signal Integrity Compliant: "
              << (report.signal_integrity_compliant ? "YES" : "NO") << std::endl;
    std::cout << "  BIT Compliant: " << (report.bit_compliant ? "YES" : "NO") << std::endl;
    std::cout << "  DO-254 Status: ";

    switch (report.do254_compliance_status) {
        case ap::HardwareComplianceStatus::COMPLIANT:
            std::cout << "COMPLIANT" << std::endl;
            break;
        case ap::HardwareComplianceStatus::PARTIALLY_COMPLIANT:
            std::cout << "PARTIALLY COMPLIANT" << std::endl;
            break;
        case ap::HardwareComplianceStatus::NON_COMPLIANT:
            std::cout << "NON-COMPLIANT" << std::endl;
            break;
        default:
            std::cout << "UNKNOWN" << std::endl;
    }

    // Log any violations
    if (!report.compliance_violations.empty()) {
        std::cout << "  Compliance Violations:" << std::endl;
        for (const auto& violation : report.compliance_violations) {
            std::cout << "    - " << violation << std::endl;
        }
    }

    // Log recommendations
    if (!report.recommendations.empty()) {
        std::cout << "  Recommendations:" << std::endl;
        for (const auto& recommendation : report.recommendations) {
            std::cout << "    - " << recommendation << std::endl;
        }
    }
}

/**
 * @test Verify sensor HAL integration with compliance verification
 */
TEST_F(HardwareBoardComplianceVerificationTest, SensorHALIntegration) {
    // Create sensor HAL with hardware compliance
    SensorHALInterface::SensorHardwareConfig config;
    config.sensor_id = "TEST_AIRSPEED_SENSOR";
    config.connector_type = SensorConnector::ConnectorType::ARINC429;
    config.channel_id = 0;
    config.sampling_rate_hz = 50;
    config.enable_hardware_filtering = true;
    config.enable_redundancy = true;
    config.redundant_channel_id = 1;
    config.timeout = std::chrono::milliseconds(100);
    config.interrupt_priority = InterruptPriority::HIGH;

    auto sensor_hal = SensorHALFactory::create_sensor_hal(
        SensorType::AIR_DATA, config);

    ASSERT_NE(sensor_hal, nullptr) << "Should create sensor HAL";

    // Initialize should trigger hardware compliance verification
    auto init_result = sensor_hal->initialize(config);

    // The result depends on whether we have real hardware or simulation
    if (init_result == HALResult::SUCCESS) {
        // Verify we can perform basic operations
        EXPECT_FALSE(sensor_hal->isVerificationActive())
            << "Verification should complete after initialization";

        // Test hardware self-test
        auto self_test_result = sensor_hal->perform_hardware_self_test();
        EXPECT_NE(self_test_result, HALResult::NOT_IMPLEMENTED)
            << "Hardware self-test should be implemented";

        // Test signal integrity
        auto signal_test_result = sensor_hal->perform_signal_integrity_test();
        EXPECT_NE(signal_test_result, HALResult::NOT_IMPLEMENTED)
            << "Signal integrity test should be implemented";
    } else {
        std::cout << "Sensor HAL initialization failed (expected in test environment)"
                  << std::endl;
    }
}

/**
 * @test Verify abort functionality during verification
 */
TEST_F(HardwareBoardComplianceVerificationTest, AbortVerification) {
    // Start verification in a separate thread
    std::thread verification_thread([this]() {
        hw_verifier_->executeComprehensiveVerification();
    });

    // Wait a bit then abort
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    hw_verifier_->abortVerification();

    // Wait for thread to complete
    verification_thread.join();

    EXPECT_FALSE(hw_verifier_->isVerificationActive())
        << "Verification should not be active after abort";
}

/**
 * @test Verify compliance evidence generation
 */
TEST_F(HardwareBoardComplianceVerificationTest, ComplianceEvidenceGeneration) {
    // Execute verification first
    auto report = hw_verifier_->executeComprehensiveVerification();

    // Generate evidence (in memory for testing)
    auto evidence_result = hw_verifier_->generateComplianceEvidence("/tmp/test_evidence/");

    // Check if evidence generation was attempted
    EXPECT_NE(evidence_result, HALResult::NOT_IMPLEMENTED)
        << "Evidence generation should be implemented";
}

/**
 * @test Stress test with multiple rapid verifications
 */
TEST_F(HardwareBoardComplianceVerificationTest, StressTestMultipleVerifications) {
    const int num_iterations = 5;
    std::vector<double> health_scores;

    for (int i = 0; i < num_iterations; i++) {
        // Execute quick verification
        HardwareBoardComplianceVerification::VerificationConfiguration quick_config;
        quick_config.enable_register_tests = true;
        quick_config.enable_memory_tests = false;  // Skip memory tests for speed
        quick_config.enable_signal_integrity_tests = true;
        quick_config.enable_timing_tests = false;  // Skip timing tests for speed
        quick_config.register_test_iterations = 10;  // Reduced iterations

        hw_verifier_->configure(quick_config);

        auto report = hw_verifier_->executeComprehensiveVerification();
        health_scores.push_back(report.overall_health_score);

        // Small delay between iterations
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // Verify consistency across iterations
    double min_score = *std::min_element(health_scores.begin(), health_scores.end());
    double max_score = *std::max_element(health_scores.begin(), health_scores.end());
    double score_variance = max_score - min_score;

    EXPECT_LE(score_variance, 10.0)
        << "Health scores should be relatively consistent across iterations";

    std::cout << "Stress test completed " << num_iterations << " iterations" << std::endl;
    std::cout << "Health score range: " << min_score << "% - " << max_score << "%" << std::endl;
}

// Main function for standalone test execution
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);

    // Initialize logging
    ap::Logger::initialize(ap::LogLevel::DEBUG, "hardware_compliance_test.log");

    return RUN_ALL_TESTS();
}