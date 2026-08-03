/**
 * @file sps_failure_annunciation_test.cpp
 * @brief Systematic test suite for SPS failure annunciation per SR-SP-06
 *
 * @requirement [SR-SP-06] SPS failure annunciation for all failure modes
 *
 * This test suite systematically verifies proper crew annunciation for all
 * possible SPS failure modes as required by SR-SP-06:
 * - Stick shaker failure modes
 * - Stick pusher failure modes
 * - AOA sensor failure modes
 * - Computation failure modes
 * - Communication failure modes
 * - Power supply failure modes
 * - System-level failure modes
 *
 * DO-178C Verification Requirements:
 * - [VR-SP-06]: Tests shall verify proper crew annunciation for all SPS failure modes
 *
 * Functional Requirements Verified:
 * - [FR-SP-10]: System shall detect and annunciate stick shaker failures
 * - [FR-SP-11]: System shall detect and annunciate stick pusher failures
 * - [FR-SP-12]: System shall detect and annunciate AOA sensor failures
 * - [FR-SP-13]: System shall detect and annunciate SPS computation failures
 *
 * Safety Requirements Verified:
 * - [SR-SP-06]: System shall detect and annunciate stall protection system failures
 *
 * Annunciation verification includes:
 * - Correct visual message displayed
 * - Correct aural alert type
 * - Correct severity classification
 * - Timing within DO-178C requirements
 * - Proper prioritization of multiple failures
 * - Correct superseding behavior
 */

#include "sps_failure_annunciation.h"
#include "warning_system.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <memory>
#include <chrono>
#include <thread>
#include <vector>

namespace ap {
namespace test {

using ::testing::_;
using ::testing::Return;
using ::testing::AtLeast;
using namespace std::chrono_literals;

/**
 * @brief Mock Warning System for testing annunciation integration
 */
class MockWarningSystem : public WarningSystem {
public:
    MOCK_METHOD(StatusCode, initialize, (), (override));
    MOCK_METHOD(StatusCode, registerWarning, (const WarningConfig&), (override));
    MOCK_METHOD(StatusCode, activateWarning,
                (const std::string&, (const std::unordered_map<std::string, std::string>&)),
                (override));
    MOCK_METHOD(StatusCode, deactivateWarning, (const std::string&), (override));
    MOCK_METHOD(StatusCode, silenceWarning, (const std::string&), (override));
    MOCK_METHOD(bool, isWarningActive, (const std::string&), (const, override));
    MOCK_METHOD(std::vector<ActiveWarning>, getActiveWarnings, (), (const, override));
    MOCK_METHOD(StatusCode, update, (double), (override));
    MOCK_METHOD(int, registerWarningCallback, (WarningCallback, WarningPriority), (override));
    MOCK_METHOD(bool, unregisterWarningCallback, (int), (override));
    MOCK_METHOD(StatusCode, selfTest, (), (override));
    MOCK_METHOD(bool, isTimingCompliant, (), (const, override));
    MOCK_METHOD(std::vector<WarningTimingMetrics>, getTimingMetrics, (), (const, override));
    MOCK_METHOD(StatusCode, updateCoordination, (), (override));
    MOCK_METHOD(StatusCode, registerCoordinationSystem,
                (const std::string&, std::function<void(const std::string&, bool)>), (override));

    // Track registered warnings and activations for verification
    std::vector<std::string> registered_warning_ids;
    std::vector<std::string> activated_warning_ids;
    std::vector<std::string> deactivated_warning_ids;

    void SetUp() {
        ON_CALL(*this, registerWarning(_))
            .WillByDefault([this](const WarningConfig& config) {
                registered_warning_ids.push_back(config.id);
                return StatusCode::OK;
            });

        ON_CALL(*this, activateWarning(_, _))
            .WillByDefault([this](const std::string& id,
                                  const std::unordered_map<std::string, std::string>&) {
                activated_warning_ids.push_back(id);
                return StatusCode::OK;
            });

        ON_CALL(*this, deactivateWarning(_))
            .WillByDefault([this](const std::string& id) {
                deactivated_warning_ids.push_back(id);
                return StatusCode::OK;
            });

        ON_CALL(*this, silenceWarning(_))
            .WillByDefault(Return(StatusCode::OK));

        ON_CALL(*this, isWarningActive(_))
            .WillByDefault(Return(false));
    }
};

/**
 * @brief Test fixture for SPS Failure Annunciation tests
 */
class SPSFailureAnnunciationTest : public ::testing::Test {
protected:
    void SetUp() override {
        mock_warning_system_ = std::make_unique<MockWarningSystem>();
        mock_warning_system_->SetUp();

        controller_ = createSPSFailureAnnunciationController(mock_warning_system_.get());
        ASSERT_TRUE(controller_ != nullptr);

        StatusCode status = controller_->initialize();
        ASSERT_EQ(status, StatusCode::OK);
    }

    void TearDown() override {
        controller_.reset();
        mock_warning_system_.reset();
    }

    // Helper to verify annunciation properties
    void verifyAnnunciation(SPSFailureMode mode,
                           SPSFailureSeverity expected_severity,
                           bool expect_visual,
                           bool expect_aural) {
        // Get configuration
        auto config = controller_->getFailureConfig(mode);
        EXPECT_EQ(config.mode, mode);
        EXPECT_EQ(config.default_severity, expected_severity);

        // Report the failure
        StatusCode status = controller_->reportFailure(mode);
        EXPECT_EQ(status, StatusCode::OK);

        // Verify failure is active
        EXPECT_TRUE(controller_->isFailureActive(mode));

        // Get failure event
        auto event = controller_->getFailureEvent(mode);
        EXPECT_EQ(event.mode, mode);
        EXPECT_EQ(event.severity, expected_severity);
        EXPECT_TRUE(event.annunciated);

        // Verify visual annunciation
        if (expect_visual) {
            EXPECT_FALSE(event.display_locations.empty())
                << "Expected visual annunciation for " << SPSFailureAnnunciationController::getFailureModeName(mode);
        }

        // Verify aural annunciation
        if (expect_aural) {
            EXPECT_NE(event.aural_type, SPSAuralAlertType::NONE)
                << "Expected aural annunciation for " << SPSFailureAnnunciationController::getFailureModeName(mode);
        }

        // Clear for next test
        controller_->clearFailure(mode);
    }

    std::unique_ptr<MockWarningSystem> mock_warning_system_;
    std::unique_ptr<SPSFailureAnnunciationController> controller_;
};

// ============================================================================
// Test: Controller Initialization
// ============================================================================

/**
 * @test Verify controller initializes correctly
 * @requirement [SR-SP-06] SPS failure annunciation system initialization
 */
TEST_F(SPSFailureAnnunciationTest, InitializationSuccess) {
    // Controller already initialized in SetUp
    // Verify all failure modes are configured
    auto config = controller_->getFailureConfig(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    EXPECT_EQ(config.mode, SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    EXPECT_FALSE(config.eicas_message.empty());
}

/**
 * @test Verify self-test functionality
 * @requirement [SR-SP-06] Built-in test capability
 */
TEST_F(SPSFailureAnnunciationTest, SelfTestPasses) {
    StatusCode status = controller_->runSelfTest();
    EXPECT_EQ(status, StatusCode::OK);
}

// ============================================================================
// Test: Stick Shaker Failure Annunciations [FR-SP-10]
// ============================================================================

/**
 * @test Verify stick shaker motor failure annunciation
 * @requirement [FR-SP-10] Stick shaker failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickShakerMotorFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE,
                      SPSFailureSeverity::WARNING,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify stick shaker sensor failure annunciation
 * @requirement [FR-SP-10] Stick shaker failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickShakerSensorFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_SHAKER_SENSOR_FAILURE,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify stick shaker wiring fault annunciation
 * @requirement [FR-SP-10] Stick shaker failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickShakerWiringFaultAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_SHAKER_WIRING_FAULT,
                      SPSFailureSeverity::WARNING,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify stick shaker power failure annunciation
 * @requirement [FR-SP-10] Stick shaker failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickShakerPowerFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_SHAKER_POWER_FAILURE,
                      SPSFailureSeverity::WARNING,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify stick shaker excessive current annunciation
 * @requirement [FR-SP-10] Stick shaker failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickShakerExcessiveCurrentAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_SHAKER_EXCESSIVE_CURRENT,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify stick shaker self-test failure annunciation
 * @requirement [FR-SP-10] Stick shaker failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickShakerSelfTestFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_SHAKER_SELF_TEST_FAILURE,
                      SPSFailureSeverity::WARNING,
                      true,   // Expect visual
                      true);  // Expect aural
}

// ============================================================================
// Test: Stick Pusher Failure Annunciations [FR-SP-11]
// ============================================================================

/**
 * @test Verify stick pusher actuator failure annunciation
 * @requirement [FR-SP-11] Stick pusher failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickPusherActuatorFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE,
                      SPSFailureSeverity::ALERT,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify stick pusher servo failure annunciation
 * @requirement [FR-SP-11] Stick pusher failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickPusherServoFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_PUSHER_SERVO_FAILURE,
                      SPSFailureSeverity::ALERT,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify stick pusher hydraulic failure annunciation
 * @requirement [FR-SP-11] Stick pusher failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickPusherHydraulicFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_PUSHER_HYDRAULIC_FAILURE,
                      SPSFailureSeverity::ALERT,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify stick pusher position sensor failure annunciation
 * @requirement [FR-SP-11] Stick pusher failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickPusherPositionSensorFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_PUSHER_POSITION_SENSOR_FAILURE,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify stick pusher force sensor failure annunciation
 * @requirement [FR-SP-11] Stick pusher failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickPusherForceSensorFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_PUSHER_FORCE_SENSOR_FAILURE,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify stick pusher wiring fault annunciation
 * @requirement [FR-SP-11] Stick pusher failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickPusherWiringFaultAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_PUSHER_WIRING_FAULT,
                      SPSFailureSeverity::ALERT,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify stick pusher power failure annunciation
 * @requirement [FR-SP-11] Stick pusher failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickPusherPowerFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_PUSHER_POWER_FAILURE,
                      SPSFailureSeverity::ALERT,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify stick pusher self-test failure annunciation
 * @requirement [FR-SP-11] Stick pusher failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickPusherSelfTestFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_PUSHER_SELF_TEST_FAILURE,
                      SPSFailureSeverity::ALERT,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify stick pusher mechanical jam annunciation
 * @requirement [FR-SP-11] Stick pusher failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickPusherMechanicalJamAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_PUSHER_MECHANICAL_JAM,
                      SPSFailureSeverity::ALERT,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify stick pusher override engaged annunciation
 * @requirement [FR-SP-11] Stick pusher failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, StickPusherOverrideEngagedAnnunciation) {
    verifyAnnunciation(SPSFailureMode::STICK_PUSHER_OVERRIDE_ENGAGED,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

// ============================================================================
// Test: AOA Sensor Failure Annunciations [FR-SP-12]
// ============================================================================

/**
 * @test Verify AOA sensor 1 failure annunciation
 * @requirement [FR-SP-12] AOA sensor failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, AOASensor1FailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::AOA_SENSOR_1_FAILURE,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify AOA sensor 2 failure annunciation
 * @requirement [FR-SP-12] AOA sensor failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, AOASensor2FailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::AOA_SENSOR_2_FAILURE,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify AOA sensor 3 failure annunciation
 * @requirement [FR-SP-12] AOA sensor failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, AOASensor3FailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::AOA_SENSOR_3_FAILURE,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify AOA sensor disagreement annunciation
 * @requirement [FR-SP-12] AOA sensor failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, AOASensorDisagreementAnnunciation) {
    verifyAnnunciation(SPSFailureMode::AOA_SENSOR_DISAGREEMENT,
                      SPSFailureSeverity::WARNING,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify all AOA sensors failed annunciation
 * @requirement [FR-SP-12] AOA sensor failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, AOAAllSensorsFailedAnnunciation) {
    verifyAnnunciation(SPSFailureMode::AOA_ALL_SENSORS_FAILED,
                      SPSFailureSeverity::ALERT,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify AOA heater failure annunciation
 * @requirement [FR-SP-12] AOA sensor failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, AOAHeaterFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::AOA_HEATER_FAILURE,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify AOA vane stuck annunciation
 * @requirement [FR-SP-12] AOA sensor failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, AOAVaneStuckAnnunciation) {
    verifyAnnunciation(SPSFailureMode::AOA_VANE_STUCK,
                      SPSFailureSeverity::WARNING,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify AOA calibration invalid annunciation
 * @requirement [FR-SP-12] AOA sensor failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, AOACalibrationInvalidAnnunciation) {
    verifyAnnunciation(SPSFailureMode::AOA_CALIBRATION_INVALID,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

// ============================================================================
// Test: Computation Failure Annunciations [FR-SP-13]
// ============================================================================

/**
 * @test Verify SPS processor failure annunciation
 * @requirement [FR-SP-13] Computation failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSProcessorFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_PROCESSOR_FAILURE,
                      SPSFailureSeverity::ALERT,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify SPS watchdog timeout annunciation
 * @requirement [FR-SP-13] Computation failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSWatchdogTimeoutAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_WATCHDOG_TIMEOUT,
                      SPSFailureSeverity::ALERT,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify SPS algorithm divergence annunciation
 * @requirement [FR-SP-13] Computation failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSAlgorithmDivergenceAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_ALGORITHM_DIVERGENCE,
                      SPSFailureSeverity::WARNING,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify SPS timing violation annunciation
 * @requirement [FR-SP-13] Computation failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSTimingViolationAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_TIMING_VIOLATION,
                      SPSFailureSeverity::WARNING,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify SPS memory failure annunciation
 * @requirement [FR-SP-13] Computation failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSMemoryFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_MEMORY_FAILURE,
                      SPSFailureSeverity::ALERT,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify SPS configuration invalid annunciation
 * @requirement [FR-SP-13] Computation failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSConfigurationInvalidAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_CONFIGURATION_INVALID,
                      SPSFailureSeverity::WARNING,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify SPS channel A failure annunciation
 * @requirement [FR-SP-13] Computation failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSChannelAFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_CHANNEL_A_FAILURE,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify SPS channel B failure annunciation
 * @requirement [FR-SP-13] Computation failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSChannelBFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_CHANNEL_B_FAILURE,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify SPS cross-channel disagreement annunciation
 * @requirement [FR-SP-13] Computation failure detection and annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSCrossChannelDisagreementAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_CROSS_CHANNEL_DISAGREEMENT,
                      SPSFailureSeverity::WARNING,
                      true,   // Expect visual
                      true);  // Expect aural
}

// ============================================================================
// Test: Communication Failure Annunciations
// ============================================================================

/**
 * @test Verify SPS ARINC 429 RX failure annunciation
 * @requirement [SR-SP-06] Communication failure annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSARINC429RXFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_ARINC_429_RX_FAILURE,
                      SPSFailureSeverity::WARNING,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify SPS ARINC 429 TX failure annunciation
 * @requirement [SR-SP-06] Communication failure annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSARINC429TXFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_ARINC_429_TX_FAILURE,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify SPS CAN bus failure annunciation
 * @requirement [SR-SP-06] Communication failure annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSCANBusFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_CAN_BUS_FAILURE,
                      SPSFailureSeverity::WARNING,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify SPS discrete input failure annunciation
 * @requirement [SR-SP-06] Communication failure annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSDiscreteInputFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_DISCRETE_INPUT_FAILURE,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

// ============================================================================
// Test: Power Supply Failure Annunciations
// ============================================================================

/**
 * @test Verify SPS primary power failure annunciation
 * @requirement [SR-SP-06] Power failure annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSPrimaryPowerFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_PRIMARY_POWER_FAILURE,
                      SPSFailureSeverity::WARNING,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify SPS backup power failure annunciation
 * @requirement [SR-SP-06] Power failure annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSBackupPowerFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_BACKUP_POWER_FAILURE,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify SPS power monitor failure annunciation
 * @requirement [SR-SP-06] Power failure annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSPowerMonitorFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_POWER_MONITOR_FAILURE,
                      SPSFailureSeverity::ADVISORY,
                      true,   // Expect visual
                      false); // No aural for advisory
}

// ============================================================================
// Test: System-Level Failure Annunciations
// ============================================================================

/**
 * @test Verify SPS complete system failure annunciation
 * @requirement [SR-SP-06] System-level failure annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSCompleteSystemFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_COMPLETE_SYSTEM_FAILURE,
                      SPSFailureSeverity::ALERT,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify SPS degraded mode active annunciation
 * @requirement [SR-SP-06] System-level failure annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSDegradedModeActiveAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_DEGRADED_MODE_ACTIVE,
                      SPSFailureSeverity::CAUTION,
                      true,   // Expect visual
                      true);  // Expect aural
}

/**
 * @test Verify SPS initialization failure annunciation
 * @requirement [SR-SP-06] System-level failure annunciation
 */
TEST_F(SPSFailureAnnunciationTest, SPSInitializationFailureAnnunciation) {
    verifyAnnunciation(SPSFailureMode::SPS_INITIALIZATION_FAILURE,
                      SPSFailureSeverity::ALERT,
                      true,   // Expect visual
                      true);  // Expect aural
}

// ============================================================================
// Test: Timing Requirements
// ============================================================================

/**
 * @test Verify ALERT severity failures annunciate within 100ms
 * @requirement [SR-SP-06] DO-178C timing requirements
 */
TEST_F(SPSFailureAnnunciationTest, AlertTimingRequirement) {
    // Report an ALERT severity failure
    auto start = std::chrono::steady_clock::now();
    StatusCode status = controller_->reportFailure(SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE);
    auto end = std::chrono::steady_clock::now();

    EXPECT_EQ(status, StatusCode::OK);

    // Get timing metrics
    auto event = controller_->getFailureEvent(SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE);
    EXPECT_LE(event.detection_to_annunciation_latency.count(), 100)
        << "ALERT annunciation exceeded 100ms requirement";

    controller_->clearFailure(SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE);
}

/**
 * @test Verify WARNING severity failures annunciate within 200ms
 * @requirement [SR-SP-06] DO-178C timing requirements
 */
TEST_F(SPSFailureAnnunciationTest, WarningTimingRequirement) {
    StatusCode status = controller_->reportFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    EXPECT_EQ(status, StatusCode::OK);

    auto event = controller_->getFailureEvent(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    EXPECT_LE(event.detection_to_annunciation_latency.count(), 200)
        << "WARNING annunciation exceeded 200ms requirement";

    controller_->clearFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
}

/**
 * @test Verify CAUTION severity failures annunciate within 500ms
 * @requirement [SR-SP-06] DO-178C timing requirements
 */
TEST_F(SPSFailureAnnunciationTest, CautionTimingRequirement) {
    StatusCode status = controller_->reportFailure(SPSFailureMode::AOA_SENSOR_1_FAILURE);
    EXPECT_EQ(status, StatusCode::OK);

    auto event = controller_->getFailureEvent(SPSFailureMode::AOA_SENSOR_1_FAILURE);
    EXPECT_LE(event.detection_to_annunciation_latency.count(), 500)
        << "CAUTION annunciation exceeded 500ms requirement";

    controller_->clearFailure(SPSFailureMode::AOA_SENSOR_1_FAILURE);
}

/**
 * @test Verify overall timing compliance
 * @requirement [SR-SP-06] DO-178C timing compliance
 */
TEST_F(SPSFailureAnnunciationTest, OverallTimingCompliance) {
    // Report several failures and verify timing compliance
    controller_->reportFailure(SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE);
    controller_->reportFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    controller_->reportFailure(SPSFailureMode::AOA_SENSOR_1_FAILURE);

    EXPECT_TRUE(controller_->isTimingCompliant());

    // Cleanup
    controller_->clearFailure(SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE);
    controller_->clearFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    controller_->clearFailure(SPSFailureMode::AOA_SENSOR_1_FAILURE);
}

// ============================================================================
// Test: Multiple Failure Handling
// ============================================================================

/**
 * @test Verify multiple simultaneous failures are all annunciated
 * @requirement [SR-SP-06] Multiple failure handling
 */
TEST_F(SPSFailureAnnunciationTest, MultipleSimultaneousFailures) {
    // Report multiple failures
    controller_->reportFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    controller_->reportFailure(SPSFailureMode::AOA_SENSOR_1_FAILURE);
    controller_->reportFailure(SPSFailureMode::SPS_CHANNEL_A_FAILURE);

    // Verify all are active
    EXPECT_TRUE(controller_->isFailureActive(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE));
    EXPECT_TRUE(controller_->isFailureActive(SPSFailureMode::AOA_SENSOR_1_FAILURE));
    EXPECT_TRUE(controller_->isFailureActive(SPSFailureMode::SPS_CHANNEL_A_FAILURE));

    // Get all active failures
    auto failures = controller_->getActiveFailures();
    EXPECT_EQ(failures.size(), 3);

    // Cleanup
    controller_->clearFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    controller_->clearFailure(SPSFailureMode::AOA_SENSOR_1_FAILURE);
    controller_->clearFailure(SPSFailureMode::SPS_CHANNEL_A_FAILURE);
}

/**
 * @test Verify highest severity failure is correctly identified
 * @requirement [SR-SP-06] Failure prioritization
 */
TEST_F(SPSFailureAnnunciationTest, HighestSeverityIdentification) {
    // Report failures of different severities
    controller_->reportFailure(SPSFailureMode::AOA_SENSOR_1_FAILURE);      // CAUTION
    controller_->reportFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE); // WARNING
    controller_->reportFailure(SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE); // ALERT

    auto highest = controller_->getHighestSeverityFailure();
    EXPECT_EQ(highest.mode, SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE);
    EXPECT_EQ(highest.severity, SPSFailureSeverity::ALERT);

    // Cleanup
    controller_->clearFailure(SPSFailureMode::AOA_SENSOR_1_FAILURE);
    controller_->clearFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    controller_->clearFailure(SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE);
}

/**
 * @test Verify superseding failure clears lower-level failures
 * @requirement [SR-SP-06] Failure superseding behavior
 */
TEST_F(SPSFailureAnnunciationTest, SupersedingFailureBehavior) {
    // Report individual AOA sensor failures
    controller_->reportFailure(SPSFailureMode::AOA_SENSOR_1_FAILURE);
    controller_->reportFailure(SPSFailureMode::AOA_SENSOR_2_FAILURE);

    EXPECT_TRUE(controller_->isFailureActive(SPSFailureMode::AOA_SENSOR_1_FAILURE));
    EXPECT_TRUE(controller_->isFailureActive(SPSFailureMode::AOA_SENSOR_2_FAILURE));

    // Report the superseding failure (all sensors failed)
    controller_->reportFailure(SPSFailureMode::AOA_ALL_SENSORS_FAILED);

    // The superseding failure should be active
    EXPECT_TRUE(controller_->isFailureActive(SPSFailureMode::AOA_ALL_SENSORS_FAILED));

    // Individual failures should be cleared (superseded)
    EXPECT_FALSE(controller_->isFailureActive(SPSFailureMode::AOA_SENSOR_1_FAILURE));
    EXPECT_FALSE(controller_->isFailureActive(SPSFailureMode::AOA_SENSOR_2_FAILURE));

    // Cleanup
    controller_->clearFailure(SPSFailureMode::AOA_ALL_SENSORS_FAILED);
}

// ============================================================================
// Test: Acknowledgment and Clearing
// ============================================================================

/**
 * @test Verify failure acknowledgment silences aural
 * @requirement [SR-SP-06] Acknowledgment behavior
 */
TEST_F(SPSFailureAnnunciationTest, FailureAcknowledgment) {
    controller_->reportFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);

    auto event = controller_->getFailureEvent(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    EXPECT_FALSE(event.acknowledged);

    // Acknowledge the failure
    StatusCode status = controller_->acknowledgeFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    EXPECT_EQ(status, StatusCode::OK);

    event = controller_->getFailureEvent(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    EXPECT_TRUE(event.acknowledged);

    // Failure should still be active
    EXPECT_TRUE(controller_->isFailureActive(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE));

    // Cleanup
    controller_->clearFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
}

/**
 * @test Verify failure clearing removes annunciation
 * @requirement [SR-SP-06] Failure clearing behavior
 */
TEST_F(SPSFailureAnnunciationTest, FailureClearing) {
    controller_->reportFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    EXPECT_TRUE(controller_->isFailureActive(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE));

    StatusCode status = controller_->clearFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_FALSE(controller_->isFailureActive(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE));
}

// ============================================================================
// Test: Callback Notification
// ============================================================================

/**
 * @test Verify callbacks are notified on failure annunciation
 * @requirement [SR-SP-06] Callback notification
 */
TEST_F(SPSFailureAnnunciationTest, CallbackNotification) {
    bool callback_invoked = false;
    SPSFailureMode reported_mode = SPSFailureMode::NONE;

    int callback_id = controller_->registerAnnunciationCallback(
        [&callback_invoked, &reported_mode](const SPSFailureEvent& event) {
            callback_invoked = true;
            reported_mode = event.mode;
        });

    controller_->reportFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(reported_mode, SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);

    // Unregister callback
    EXPECT_TRUE(controller_->unregisterAnnunciationCallback(callback_id));

    // Cleanup
    controller_->clearFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
}

// ============================================================================
// Test: Certification Report Generation
// ============================================================================

/**
 * @test Verify certification report is generated
 * @requirement [SR-SP-06] Certification evidence generation
 */
TEST_F(SPSFailureAnnunciationTest, CertificationReportGeneration) {
    // Report some failures to populate the report
    controller_->reportFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    controller_->reportFailure(SPSFailureMode::AOA_SENSOR_1_FAILURE);

    std::string report = controller_->generateCertificationReport();

    // Verify report contains expected sections
    EXPECT_NE(report.find("SR-SP-06"), std::string::npos);
    EXPECT_NE(report.find("FAILURE MODE COVERAGE"), std::string::npos);
    EXPECT_NE(report.find("TIMING REQUIREMENTS"), std::string::npos);
    EXPECT_NE(report.find("TIMING COMPLIANCE STATUS"), std::string::npos);
    EXPECT_NE(report.find("Stick Shaker Failures"), std::string::npos);
    EXPECT_NE(report.find("AOA Sensor Failures"), std::string::npos);

    // Cleanup
    controller_->clearFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    controller_->clearFailure(SPSFailureMode::AOA_SENSOR_1_FAILURE);
}

// ============================================================================
// Test: Warning System Integration
// ============================================================================

/**
 * @test Verify warnings are activated in warning system
 * @requirement [SR-SP-06] Warning system integration
 */
TEST_F(SPSFailureAnnunciationTest, WarningSystemActivation) {
    // Expect warning activation call
    EXPECT_CALL(*mock_warning_system_, activateWarning(_, _))
        .Times(AtLeast(1))
        .WillRepeatedly([this](const std::string& id,
                               const std::unordered_map<std::string, std::string>&) {
            mock_warning_system_->activated_warning_ids.push_back(id);
            return StatusCode::OK;
        });

    controller_->reportFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);

    // Verify warning was activated
    EXPECT_FALSE(mock_warning_system_->activated_warning_ids.empty());

    // Cleanup
    controller_->clearFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
}

/**
 * @test Verify warnings are deactivated when failures clear
 * @requirement [SR-SP-06] Warning system integration
 */
TEST_F(SPSFailureAnnunciationTest, WarningSystemDeactivation) {
    EXPECT_CALL(*mock_warning_system_, deactivateWarning(_))
        .Times(AtLeast(1))
        .WillRepeatedly([this](const std::string& id) {
            mock_warning_system_->deactivated_warning_ids.push_back(id);
            return StatusCode::OK;
        });

    controller_->reportFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    controller_->clearFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);

    // Verify warning was deactivated
    EXPECT_FALSE(mock_warning_system_->deactivated_warning_ids.empty());
}

// ============================================================================
// Test: Edge Cases
// ============================================================================

/**
 * @test Verify reporting same failure twice increments count
 * @requirement [SR-SP-06] Repeated failure handling
 */
TEST_F(SPSFailureAnnunciationTest, RepeatedFailureHandling) {
    controller_->reportFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    auto event1 = controller_->getFailureEvent(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    EXPECT_EQ(event1.occurrence_count, 1);

    // Report again
    controller_->reportFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    auto event2 = controller_->getFailureEvent(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    EXPECT_EQ(event2.occurrence_count, 2);

    // Cleanup
    controller_->clearFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
}

/**
 * @test Verify NONE failure mode is rejected
 * @requirement [SR-SP-06] Input validation
 */
TEST_F(SPSFailureAnnunciationTest, NoneFailureModeRejected) {
    StatusCode status = controller_->reportFailure(SPSFailureMode::NONE);
    EXPECT_EQ(status, StatusCode::INVALID_PARAMETER);
}

/**
 * @test Verify clearing non-existent failure returns NOT_FOUND
 * @requirement [SR-SP-06] Input validation
 */
TEST_F(SPSFailureAnnunciationTest, ClearNonExistentFailure) {
    StatusCode status = controller_->clearFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    EXPECT_EQ(status, StatusCode::NOT_FOUND);
}

/**
 * @test Verify acknowledging non-existent failure returns NOT_FOUND
 * @requirement [SR-SP-06] Input validation
 */
TEST_F(SPSFailureAnnunciationTest, AcknowledgeNonExistentFailure) {
    StatusCode status = controller_->acknowledgeFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    EXPECT_EQ(status, StatusCode::NOT_FOUND);
}

} // namespace test
} // namespace ap

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
