/**
 * @file off_nominal_condition_tests.cpp
 * @brief Acceptance tests for off-nominal autopilot conditions per DO-178C
 *
 * This test file validates autopilot mode functions under off-nominal (abnormal)
 * operating conditions as required by the Autopilot Flight Director/Mode Manager:
 *
 * DO-178C Verification Requirements:
 * - [VR-AFDM-01]: Requirement-based testing per DO-178C Objectives A-3 and A-4 shall
 *                 exercise each mode function under nominal and OFF-NOMINAL conditions
 *
 * Functional Requirements Verified:
 * - [FR-AFDM-06]: System shall recognize pilot override inputs and disengage/suspend active mode
 * - [FR-AFDM-08]: System shall support automatic mode reversions when engagement criteria not met
 *
 * Performance Requirements Verified:
 * - [PR-AFDM-05]: System shall recognize pilot override inputs within 100ms
 *
 * Safety Requirements Verified:
 * - [SR-AFDM-03]: System shall prevent simultaneous engagement of conflicting autopilot modes
 * - [SR-AFDM-06]: System shall implement mode engagement interlocks
 *
 * This test suite exercises fault conditions, sensor failures, control surface failures,
 * communication failures, timing anomalies, and concurrent fault scenarios to verify
 * robust autopilot behavior under off-nominal conditions per VR-AFDM-01.
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <chrono>
#include <vector>
#include <memory>
#include <random>

#include "autopilot_flight_director_mode_manager.h"
#include "flight_control_computer.h"
#include "sensor_interfaces.h"
#include "comprehensive_fault_injection_framework.h"
#include "test_harness_utilities.h"
#include "certification_test_utilities.h"
#include "hil_test_framework.h"
#include "aural_alert_manager.h"

namespace autopilot {
namespace test {

using namespace std::chrono_literals;
using ::testing::_;
using ::testing::Return;
using ::testing::AtLeast;

/**
 * @brief Test fixture for off-nominal autopilot condition testing
 *
 * Provides fault injection capability for VR-AFDM-01 verification of mode
 * functions under off-nominal conditions per DO-178C Objectives A-3 and A-4.
 */
class OffNominalConditionTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize comprehensive fault injection framework
        fault_injector_ = std::make_unique<ComprehensiveFaultInjectionFramework>();
        fault_injector_->initialize();

        // Initialize test harness
        test_harness_ = std::make_unique<HILTestHarness>();
        test_harness_->initialize();

        // Create autopilot and FCC instances
        autopilot_ = std::make_unique<AutopilotFlightDirectorModeManager>();
        fcc_primary_ = std::make_unique<FlightControlComputer>("PRIMARY");
        fcc_secondary_ = std::make_unique<FlightControlComputer>("SECONDARY");

        // Initialize sensor interfaces
        sensor_interface_ = std::make_unique<SensorDataFusion>();

        // Setup certification evidence collector
        cert_evidence_ = std::make_unique<CertificationEvidenceCollector>();
        cert_evidence_->setTestCategory("Off-Nominal Condition Testing");
        cert_evidence_->setDOLevel(DOLevel::DAL_A);

        // Configure nominal operating state
        setupNominalState();
    }

    void TearDown() override {
        // Generate comprehensive certification report
        cert_evidence_->generateReport("off_nominal_condition_test_report.pdf");
    }

    void setupNominalState() {
        AircraftState state;
        state.altitude_ft = 25000;
        state.airspeed_kts = 280;
        state.bank_angle_deg = 0;
        state.pitch_angle_deg = 2.5;
        state.angle_of_attack_deg = 3.0;
        state.weight_lbs = 175000;
        state.cg_percent_mac = 25.0;

        test_harness_->setAircraftState(state);
    }

    // Helper to verify system recovery
    bool verifySystemRecovery(std::chrono::milliseconds timeout) {
        auto start = std::chrono::steady_clock::now();

        while (std::chrono::steady_clock::now() - start < timeout) {
            if (autopilot_->isOperatingNormally() &&
                fcc_primary_->getHealthStatus() == FCCHealthStatus::HEALTHY &&
                !test_harness_->hasActiveWarnings()) {
                return true;
            }
            std::this_thread::sleep_for(10ms);
        }
        return false;
    }

    std::unique_ptr<ComprehensiveFaultInjectionFramework> fault_injector_;
    std::unique_ptr<HILTestHarness> test_harness_;
    std::unique_ptr<AutopilotFlightDirectorModeManager> autopilot_;
    std::unique_ptr<FlightControlComputer> fcc_primary_;
    std::unique_ptr<FlightControlComputer> fcc_secondary_;
    std::unique_ptr<SensorDataFusion> sensor_interface_;
    std::unique_ptr<CertificationEvidenceCollector> cert_evidence_;
};

/**
 * @test Test 1: Sensor Failure During Critical Flight Phases
 * @requirement [VR-AFDM-01] Requirement-based testing shall exercise each mode function
 *              under nominal and off-nominal conditions
 * @requirement [FR-AFDM-08] System shall support automatic mode reversions when engagement
 *              criteria are no longer met
 * @requirement [SR-FCC-03] System shall detect input data discrepancies within 100ms
 */
TEST_F(OffNominalConditionTest, SensorFailureDuringCriticalPhases) {
    SCOPED_TRACE("Testing sensor failures during critical flight phases");
    cert_evidence_->beginTestCase("Sensor Failure - Critical Phases - VR-AFDM-01 Verification");

    // Define critical flight phases
    std::vector<std::tuple<std::string, AutopilotMode, AircraftState>> critical_phases = {
        {"Approach", AutopilotMode::APPROACH, {1500, 140, 0, -3, 8, 150000, 25}},
        {"Go-Around", AutopilotMode::GO_AROUND, {500, 125, 0, 12, 10, 150000, 25}},
        {"Takeoff", AutopilotMode::TAKEOFF, {50, 150, 0, 15, 12, 180000, 25}},
        {"Final Approach", AutopilotMode::APPROACH, {200, 130, 0, -3, 9, 150000, 25}}
    };

    for (const auto& [phase_name, mode, state] : critical_phases) {
        SCOPED_TRACE("Phase: " + phase_name);

        // Setup aircraft state for phase
        test_harness_->setAircraftState(state);
        autopilot_->engageMode(mode);
        std::this_thread::sleep_for(500ms);

        // Test various sensor failures
        std::vector<std::pair<std::string, SensorType>> sensor_failures = {
            {"Pitot blockage", SensorType::AIRSPEED},
            {"Altitude sensor failure", SensorType::ALTITUDE},
            {"AoA sensor failure", SensorType::ANGLE_OF_ATTACK},
            {"GPS loss", SensorType::GPS},
            {"INS degradation", SensorType::INERTIAL}
        };

        for (const auto& [failure_name, sensor_type] : sensor_failures) {
            SCOPED_TRACE("Failure: " + failure_name);

            // Inject sensor failure
            fault_injector_->injectSensorFault(sensor_type, FaultType::TOTAL_FAILURE);

            // Measure detection time
            auto detection_start = std::chrono::steady_clock::now();
            while (!sensor_interface_->isSensorFailed(sensor_type)) {
                std::this_thread::sleep_for(10ms);
                if (std::chrono::steady_clock::now() - detection_start > 300ms) {
                    FAIL() << "Sensor failure not detected within 300ms";
                }
            }
            auto detection_time = std::chrono::steady_clock::now() - detection_start;

            EXPECT_LE(detection_time, 200ms) << "Sensor failure detection too slow";

            // Verify appropriate response
            if (sensor_type == SensorType::AIRSPEED && mode == AutopilotMode::APPROACH) {
                // Critical failure - should disengage
                EXPECT_FALSE(autopilot_->isEngaged())
                    << "Autopilot should disengage on airspeed failure during approach";
                EXPECT_TRUE(test_harness_->isAuralWarningActive("AUTOPILOT"))
                    << "Missing autopilot disconnect warning";
            } else {
                // Should revert to alternate source
                EXPECT_TRUE(sensor_interface_->hasAlternateSource(sensor_type))
                    << "No alternate source for " << failure_name;
                EXPECT_TRUE(autopilot_->isEngaged())
                    << "Autopilot disengaged unnecessarily";
            }

            // Clear fault for next test
            fault_injector_->clearFault(sensor_type);
            std::this_thread::sleep_for(500ms);

            cert_evidence_->recordTestResult(
                phase_name + " - " + failure_name,
                detection_time <= 200ms,
                "Detection time: " + std::to_string(detection_time.count()) + " ms"
            );
        }
    }
}

/**
 * @test Test 2: Mode Transition Failures
 * @requirement [VR-AFDM-01] Requirement-based testing shall exercise each mode function
 *              under nominal and off-nominal conditions
 * @requirement [VR-AFDM-02] Tests shall verify successful mode transitions with no unexpected
 *              pitch or roll transients
 * @requirement [SR-AFDM-03] System shall prevent simultaneous engagement of conflicting autopilot modes
 * @requirement [SR-AFDM-06] System shall implement mode engagement interlocks
 */
TEST_F(OffNominalConditionTest, ModeTransitionFailures) {
    SCOPED_TRACE("Testing mode transition failures");
    cert_evidence_->beginTestCase("Mode Transition Failures - VR-AFDM-01/VR-AFDM-02 Verification");

    // Test invalid mode transitions
    std::vector<std::tuple<AutopilotMode, AutopilotMode, bool>> transitions = {
        // from_mode, to_mode, should_succeed
        {AutopilotMode::APPROACH, AutopilotMode::TAKEOFF, false},  // Invalid
        {AutopilotMode::GO_AROUND, AutopilotMode::APPROACH, false},  // Need stabilization
        {AutopilotMode::ALTITUDE_HOLD, AutopilotMode::APPROACH, true},  // Valid
        {AutopilotMode::APPROACH, AutopilotMode::GO_AROUND, true},  // Valid
        {AutopilotMode::LNAV, AutopilotMode::HEADING_HOLD, true}  // Valid
    };

    for (const auto& [from_mode, to_mode, should_succeed] : transitions) {
        SCOPED_TRACE("Transition: " + autopilot_->getModeString(from_mode) +
                    " -> " + autopilot_->getModeString(to_mode));

        // Engage initial mode
        setupNominalState();
        autopilot_->engageMode(from_mode);
        std::this_thread::sleep_for(1s);

        ASSERT_TRUE(autopilot_->isEngaged()) << "Failed to engage initial mode";
        ASSERT_EQ(autopilot_->getCurrentMode(), from_mode);

        // Attempt transition
        auto transition_result = autopilot_->engageMode(to_mode);

        if (should_succeed) {
            EXPECT_TRUE(transition_result.success)
                << "Valid transition failed: " << transition_result.error_message;

            // Verify smooth transition (no transients)
            double max_pitch_change = 0;
            double max_roll_change = 0;
            double initial_pitch = test_harness_->getPitchAngle();
            double initial_roll = test_harness_->getBankAngle();

            for (int i = 0; i < 100; i++) {  // Monitor for 1 second
                std::this_thread::sleep_for(10ms);
                double pitch_change = std::abs(test_harness_->getPitchAngle() - initial_pitch);
                double roll_change = std::abs(test_harness_->getBankAngle() - initial_roll);
                max_pitch_change = std::max(max_pitch_change, pitch_change);
                max_roll_change = std::max(max_roll_change, roll_change);
            }

            EXPECT_LE(max_pitch_change, 5.0)
                << "Excessive pitch transient during mode transition";
            EXPECT_LE(max_roll_change, 5.0)
                << "Excessive roll transient during mode transition";

        } else {
            EXPECT_FALSE(transition_result.success)
                << "Invalid transition should have been rejected";
            EXPECT_EQ(autopilot_->getCurrentMode(), from_mode)
                << "Mode changed despite failed transition";
        }

        cert_evidence_->recordTestResult(
            autopilot_->getModeString(from_mode) + " -> " + autopilot_->getModeString(to_mode),
            transition_result.success == should_succeed,
            should_succeed ? "Valid transition" : "Invalid transition rejected"
        );

        // Disengage for next test
        autopilot_->disengage();
        std::this_thread::sleep_for(500ms);
    }
}

/**
 * @test Test 3: Control Surface Failures
 * @requirement [VR-AFDM-01] Requirement-based testing shall exercise each mode function
 *              under nominal and off-nominal conditions
 * @requirement [SR-FCC-07] System shall not produce uncommanded control surface movements
 *              exceeding +/- 2 degrees during channel failover
 * @requirement [VR-FCC-04] Fault injection tests shall demonstrate correct channel failover
 */
TEST_F(OffNominalConditionTest, ControlSurfaceFailures) {
    SCOPED_TRACE("Testing control surface failures");
    cert_evidence_->beginTestCase("Control Surface Failures - VR-AFDM-01 Verification");

    autopilot_->engageMode(AutopilotMode::ALTITUDE_HOLD);

    // Test surface failure scenarios
    std::vector<std::tuple<std::string, ControlSurface, double>> surface_failures = {
        {"Elevator runaway", ControlSurface::ELEVATOR, 20.0},
        {"Aileron hardover", ControlSurface::AILERON, 25.0},
        {"Rudder restriction", ControlSurface::RUDDER, 15.0},
        {"Stabilizer runaway", ControlSurface::STABILIZER, 5.0}
    };

    for (const auto& [failure_name, surface, deflection] : surface_failures) {
        SCOPED_TRACE("Failure: " + failure_name);

        // Inject control surface failure
        fault_injector_->injectControlSurfaceFailure(surface, deflection);

        // Measure detection and response time
        auto response_start = std::chrono::steady_clock::now();
        bool detected = false;
        bool corrected = false;

        while (std::chrono::steady_clock::now() - response_start < 2s) {
            if (!detected && fcc_primary_->hasControlSurfaceAnomaly(surface)) {
                detected = true;
                auto detection_time = std::chrono::steady_clock::now() - response_start;
                EXPECT_LE(detection_time, 100ms)
                    << "Control surface anomaly detection too slow";
            }

            if (detected && std::abs(test_harness_->getControlSurfacePosition(surface)) < 5.0) {
                corrected = true;
                break;
            }

            std::this_thread::sleep_for(10ms);
        }

        EXPECT_TRUE(detected) << "Control surface failure not detected";
        EXPECT_TRUE(corrected) << "Control surface failure not corrected";

        // Verify autopilot response
        if (surface == ControlSurface::ELEVATOR || surface == ControlSurface::STABILIZER) {
            // Critical surfaces - should trigger disconnect
            EXPECT_FALSE(autopilot_->isEngaged())
                << "Autopilot should disconnect on critical surface failure";
        }

        // Clear failure
        fault_injector_->clearControlSurfaceFailure(surface);
        std::this_thread::sleep_for(500ms);

        cert_evidence_->recordTestResult(
            failure_name,
            detected && corrected,
            detected ? "Detected and corrected" : "Failed to handle"
        );
    }
}

// Test 4: Communication Failures Between Components
TEST_F(OffNominalConditionTest, CommunicationFailures) {
    SCOPED_TRACE("Testing communication failures");
    cert_evidence_->beginTestCase("Communication Failures");

    autopilot_->engageMode(AutopilotMode::LNAV);

    // Test various communication failure scenarios
    std::vector<std::tuple<std::string, std::string, std::string>> comm_failures = {
        {"FCC Channel Mismatch", "FCC_PRIMARY", "FCC_SECONDARY"},
        {"Autopilot to FCC", "AUTOPILOT", "FCC_PRIMARY"},
        {"FMS to Autopilot", "FMS", "AUTOPILOT"},
        {"Sensor to FCC", "SENSOR_BUS", "FCC_PRIMARY"}
    };

    for (const auto& [failure_name, source, dest] : comm_failures) {
        SCOPED_TRACE("Failure: " + failure_name);

        // Inject communication fault
        fault_injector_->injectCommunicationFault(
            source, dest, FaultType::PACKET_CORRUPTION, 0.5  // 50% corruption
        );

        // Monitor system response
        auto fault_start = std::chrono::steady_clock::now();
        bool fault_detected = false;
        bool failover_occurred = false;

        while (std::chrono::steady_clock::now() - fault_start < 1s) {
            if (fcc_primary_->getCommunicationStatus(source) != CommStatus::HEALTHY) {
                fault_detected = true;
            }

            if (source == "FCC_PRIMARY" && fcc_secondary_->isActive()) {
                failover_occurred = true;
                break;
            }

            std::this_thread::sleep_for(10ms);
        }

        EXPECT_TRUE(fault_detected) << "Communication fault not detected";

        // Verify appropriate response based on failure type
        if (failure_name == "FCC Channel Mismatch") {
            EXPECT_TRUE(failover_occurred)
                << "FCC failover did not occur on channel mismatch";
            EXPECT_TRUE(test_harness_->isAnnunciationActive("FCC FAIL"))
                << "Missing FCC failure annunciation";
        }

        // Clear fault
        fault_injector_->clearCommunicationFault(source, dest);
        std::this_thread::sleep_for(500ms);

        cert_evidence_->recordTestResult(
            failure_name,
            fault_detected,
            fault_detected ? "Handled correctly" : "Not detected"
        );
    }
}

// Test 5: Timing and Scheduling Failures
TEST_F(OffNominalConditionTest, TimingAndSchedulingFailures) {
    SCOPED_TRACE("Testing timing and scheduling failures");
    cert_evidence_->beginTestCase("Timing and Scheduling Failures");

    autopilot_->engageMode(AutopilotMode::ALTITUDE_HOLD);

    // Test various timing anomalies
    std::vector<std::tuple<std::string, TimingFaultType, double>> timing_failures = {
        {"Control loop overrun", TimingFaultType::DEADLINE_MISS, 30.0},  // 30ms overrun
        {"Clock drift", TimingFaultType::CLOCK_DRIFT, 0.05},  // 5% drift
        {"Jitter", TimingFaultType::JITTER, 10.0},  // 10ms jitter
        {"Priority inversion", TimingFaultType::PRIORITY_INVERSION, 50.0}  // 50ms block
    };

    for (const auto& [failure_name, fault_type, parameter] : timing_failures) {
        SCOPED_TRACE("Failure: " + failure_name);

        // Inject timing fault
        fault_injector_->injectTimingFault("CONTROL_LOOP", fault_type, parameter);

        // Monitor system behavior
        std::vector<double> loop_times;
        auto monitor_start = std::chrono::steady_clock::now();

        while (std::chrono::steady_clock::now() - monitor_start < 1s) {
            auto loop_start = std::chrono::steady_clock::now();
            fcc_primary_->executeControlCycle();
            auto loop_time = std::chrono::steady_clock::now() - loop_start;
            loop_times.push_back(
                std::chrono::duration_cast<std::chrono::microseconds>(loop_time).count() / 1000.0
            );
            std::this_thread::sleep_for(10ms);
        }

        // Analyze timing performance
        double max_loop_time = *std::max_element(loop_times.begin(), loop_times.end());
        double avg_loop_time = std::accumulate(loop_times.begin(), loop_times.end(), 0.0) / loop_times.size();

        if (fault_type == TimingFaultType::DEADLINE_MISS) {
            EXPECT_GT(max_loop_time, 20.0)
                << "Deadline miss not properly simulated";

            // Verify system handles gracefully
            EXPECT_TRUE(autopilot_->isEngaged())
                << "Autopilot should remain engaged with timing degradation";
            EXPECT_TRUE(fcc_primary_->getTimingMonitor()->hasTimingViolation())
                << "Timing violation not detected";
        }

        // Clear fault
        fault_injector_->clearTimingFault("CONTROL_LOOP");

        cert_evidence_->recordTestResult(
            failure_name,
            true,
            "Max loop time: " + std::to_string(max_loop_time) +
            " ms, Avg: " + std::to_string(avg_loop_time) + " ms"
        );
    }
}

// Test 6: Resource Exhaustion Scenarios
TEST_F(OffNominalConditionTest, ResourceExhaustionScenarios) {
    SCOPED_TRACE("Testing resource exhaustion scenarios");
    cert_evidence_->beginTestCase("Resource Exhaustion");

    autopilot_->engageMode(AutopilotMode::LNAV);

    // Test various resource exhaustion scenarios
    std::vector<std::tuple<std::string, ResourceType, double>> resource_scenarios = {
        {"High CPU load", ResourceType::CPU, 85.0},  // 85% CPU usage
        {"Memory pressure", ResourceType::MEMORY, 90.0},  // 90% memory usage
        {"Thread exhaustion", ResourceType::THREADS, 95.0}  // 95% thread pool usage
    };

    for (const auto& [scenario_name, resource, usage_percent] : resource_scenarios) {
        SCOPED_TRACE("Scenario: " + scenario_name);

        // Inject resource exhaustion
        fault_injector_->injectResourceExhaustion(resource, usage_percent);

        // Monitor system behavior under stress
        auto stress_start = std::chrono::steady_clock::now();
        bool performance_degraded = false;
        bool critical_functions_maintained = true;

        while (std::chrono::steady_clock::now() - stress_start < 2s) {
            // Check control loop timing
            auto cycle_start = std::chrono::steady_clock::now();
            fcc_primary_->executeControlCycle();
            auto cycle_time = std::chrono::steady_clock::now() - cycle_start;

            if (cycle_time > 25ms) {  // 25% over nominal
                performance_degraded = true;
            }

            // Verify critical functions still work
            if (!autopilot_->isEngaged() ||
                !fcc_primary_->areCriticalFunctionsOperational()) {
                critical_functions_maintained = false;
                break;
            }

            std::this_thread::sleep_for(20ms);
        }

        EXPECT_TRUE(critical_functions_maintained)
            << "Critical functions failed under " << scenario_name;

        // Verify graceful degradation
        if (usage_percent > 80) {
            EXPECT_TRUE(performance_degraded)
                << "No performance degradation detected despite high resource usage";
            EXPECT_TRUE(test_harness_->isAnnunciationActive("SYSTEM DEGRADED"))
                << "Missing system degradation annunciation";
        }

        // Clear resource stress
        fault_injector_->clearResourceExhaustion(resource);
        std::this_thread::sleep_for(1s);

        cert_evidence_->recordTestResult(
            scenario_name,
            critical_functions_maintained,
            "Functions maintained: " +
            std::string(critical_functions_maintained ? "Yes" : "No")
        );
    }
}

// Test 7: Environmental Disturbances
TEST_F(OffNominalConditionTest, EnvironmentalDisturbances) {
    SCOPED_TRACE("Testing environmental disturbances");
    cert_evidence_->beginTestCase("Environmental Disturbances");

    autopilot_->engageMode(AutopilotMode::ALTITUDE_HOLD);

    // Test various environmental conditions
    std::vector<std::tuple<std::string, EnvironmentalCondition, double>> env_conditions = {
        {"Severe turbulence", EnvironmentalCondition::TURBULENCE, 8.0},  // CAT 8
        {"Wind shear", EnvironmentalCondition::WIND_SHEAR, 30.0},  // 30 kt shear
        {"Icing conditions", EnvironmentalCondition::ICING, 2.0},  // Moderate icing
        {"Wake turbulence", EnvironmentalCondition::WAKE_TURBULENCE, 6.0}
    };

    for (const auto& [condition_name, condition, severity] : env_conditions) {
        SCOPED_TRACE("Condition: " + condition_name);

        // Inject environmental disturbance
        test_harness_->setEnvironmentalCondition(condition, severity);

        // Monitor autopilot response
        std::vector<double> altitude_deviations;
        std::vector<double> attitude_changes;
        double initial_altitude = test_harness_->getAltitude();

        auto monitor_duration = 10s;
        auto monitor_start = std::chrono::steady_clock::now();

        while (std::chrono::steady_clock::now() - monitor_start < monitor_duration) {
            altitude_deviations.push_back(
                std::abs(test_harness_->getAltitude() - initial_altitude)
            );

            attitude_changes.push_back(std::max({
                std::abs(test_harness_->getPitchRate()),
                std::abs(test_harness_->getRollRate()),
                std::abs(test_harness_->getYawRate())
            }));

            std::this_thread::sleep_for(100ms);
        }

        // Analyze performance
        double max_alt_deviation = *std::max_element(
            altitude_deviations.begin(), altitude_deviations.end()
        );
        double avg_attitude_change = std::accumulate(
            attitude_changes.begin(), attitude_changes.end(), 0.0
        ) / attitude_changes.size();

        // Verify appropriate response based on condition
        if (condition == EnvironmentalCondition::WIND_SHEAR) {
            EXPECT_TRUE(test_harness_->isAnnunciationActive("WINDSHEAR"))
                << "Missing windshear warning";
            EXPECT_TRUE(autopilot_->getCurrentMode() == AutopilotMode::GO_AROUND ||
                       !autopilot_->isEngaged())
                << "Autopilot should initiate go-around or disconnect on windshear";
        }

        // Check performance bounds
        if (condition == EnvironmentalCondition::TURBULENCE && severity >= 7) {
            // Severe turbulence - relaxed performance
            EXPECT_LE(max_alt_deviation, 200.0)
                << "Excessive altitude deviation in severe turbulence";
        } else {
            // Normal performance expectations
            EXPECT_LE(max_alt_deviation, 100.0)
                << "Excessive altitude deviation";
        }

        // Clear condition
        test_harness_->clearEnvironmentalCondition();
        std::this_thread::sleep_for(2s);

        cert_evidence_->recordTestResult(
            condition_name,
            max_alt_deviation <= 200.0,
            "Max alt deviation: " + std::to_string(max_alt_deviation) +
            " ft, Avg attitude rate: " + std::to_string(avg_attitude_change) + " deg/s"
        );
    }
}

// Test 8: Concurrent Fault Scenarios
TEST_F(OffNominalConditionTest, ConcurrentFaultScenarios) {
    SCOPED_TRACE("Testing concurrent fault scenarios");
    cert_evidence_->beginTestCase("Concurrent Fault Scenarios");

    // Test multiple simultaneous failures
    std::vector<std::tuple<std::string, std::vector<std::function<void()>>>> scenarios = {
        {
            "Sensor + Communication",
            {
                [&]() { fault_injector_->injectSensorFault(SensorType::AIRSPEED, FaultType::DRIFT); },
                [&]() { fault_injector_->injectCommunicationFault("FMS", "AUTOPILOT", FaultType::PACKET_LOSS, 0.3); }
            }
        },
        {
            "Timing + Resource",
            {
                [&]() { fault_injector_->injectTimingFault("CONTROL_LOOP", TimingFaultType::JITTER, 15.0); },
                [&]() { fault_injector_->injectResourceExhaustion(ResourceType::CPU, 75.0); }
            }
        },
        {
            "Environmental + Sensor",
            {
                [&]() { test_harness_->setEnvironmentalCondition(EnvironmentalCondition::ICING, 2.0); },
                [&]() { fault_injector_->injectSensorFault(SensorType::ANGLE_OF_ATTACK, FaultType::NOISE); }
            }
        }
    };

    for (const auto& [scenario_name, fault_injections] : scenarios) {
        SCOPED_TRACE("Scenario: " + scenario_name);

        setupNominalState();
        autopilot_->engageMode(AutopilotMode::ALTITUDE_HOLD);

        // Inject all faults
        for (const auto& inject : fault_injections) {
            inject();
        }

        // Monitor system stability
        bool system_stable = true;
        bool critical_functions_ok = true;
        auto monitor_start = std::chrono::steady_clock::now();

        while (std::chrono::steady_clock::now() - monitor_start < 5s) {
            // Check for system stability
            if (!autopilot_->isOperatingNormally() ||
                std::abs(test_harness_->getPitchRate()) > 10.0 ||
                std::abs(test_harness_->getRollRate()) > 15.0) {
                system_stable = false;
            }

            // Check critical functions
            if (!fcc_primary_->areCriticalFunctionsOperational() &&
                !fcc_secondary_->areCriticalFunctionsOperational()) {
                critical_functions_ok = false;
                break;
            }

            std::this_thread::sleep_for(100ms);
        }

        EXPECT_TRUE(critical_functions_ok)
            << "Critical functions failed under concurrent faults";

        // Clear all faults
        fault_injector_->clearAllFaults();
        test_harness_->clearEnvironmentalCondition();

        // Verify recovery
        bool recovered = verifySystemRecovery(5s);
        EXPECT_TRUE(recovered) << "System failed to recover after fault clearing";

        cert_evidence_->recordTestResult(
            scenario_name,
            critical_functions_ok && recovered,
            "Maintained operation: " +
            std::string(critical_functions_ok ? "Yes" : "No") +
            ", Recovery: " + std::string(recovered ? "Yes" : "No")
        );
    }
}

/**
 * @test Test 9: Pilot Override During Failures
 * @requirement [VR-AFDM-01] Requirement-based testing shall exercise each mode function
 *              under nominal and off-nominal conditions
 * @requirement [FR-AFDM-06] System shall recognize pilot override inputs and disengage or
 *              suspend the active mode as required
 * @requirement [PR-AFDM-05] System shall recognize pilot override inputs within 100ms
 */
TEST_F(OffNominalConditionTest, PilotOverrideDuringFailures) {
    SCOPED_TRACE("Testing pilot override during failure conditions");
    cert_evidence_->beginTestCase("Pilot Override During Failures - VR-AFDM-01 Verification");

    // Test pilot override in various failure conditions
    std::vector<std::tuple<std::string, std::function<void()>>> failure_conditions = {
        {"During runaway trim", [&]() {
            fault_injector_->injectControlSurfaceFailure(ControlSurface::STABILIZER, 3.0);
        }},
        {"During sensor failure", [&]() {
            fault_injector_->injectSensorFault(SensorType::ALTITUDE, FaultType::STUCK_VALUE);
        }},
        {"During FEP intervention", [&]() {
            test_harness_->setAngleOfAttack(18.0);  // Near stall
        }}
    };

    for (const auto& [condition_name, inject_failure] : failure_conditions) {
        SCOPED_TRACE("Condition: " + condition_name);

        setupNominalState();
        autopilot_->engageMode(AutopilotMode::ALTITUDE_HOLD);

        // Inject failure condition
        inject_failure();
        std::this_thread::sleep_for(200ms);

        // Simulate pilot override
        test_harness_->setPilotControlInput(ControlInput::PITCH, -10.0);

        // Measure override response time
        auto override_start = std::chrono::steady_clock::now();
        while (autopilot_->isEngaged() &&
               std::chrono::steady_clock::now() - override_start < 200ms) {
            std::this_thread::sleep_for(10ms);
        }
        auto override_time = std::chrono::steady_clock::now() - override_start;

        EXPECT_FALSE(autopilot_->isEngaged())
            << "Autopilot should disconnect on pilot override during " << condition_name;
        EXPECT_LE(override_time, 100ms)
            << "Pilot override response too slow";

        // Verify control authority returns to pilot
        EXPECT_TRUE(test_harness_->isPilotInControl())
            << "Pilot control authority not restored";

        // Clear conditions
        fault_injector_->clearAllFaults();
        test_harness_->clearPilotControlInput();
        setupNominalState();

        cert_evidence_->recordTestResult(
            "Pilot override - " + condition_name,
            override_time <= 100ms,
            "Override time: " + std::to_string(override_time.count()) + " ms"
        );
    }
}

// Test 10: Recovery from Transient Faults
TEST_F(OffNominalConditionTest, TransientFaultRecovery) {
    SCOPED_TRACE("Testing recovery from transient faults");
    cert_evidence_->beginTestCase("Transient Fault Recovery");

    autopilot_->engageMode(AutopilotMode::LNAV);

    // Test various transient fault patterns
    std::vector<std::tuple<std::string, int, int>> transient_patterns = {
        {"Single spike", 1, 100},      // 1 fault for 100ms
        {"Intermittent", 5, 50},        // 5 faults, 50ms each
        {"Burst", 10, 20},              // 10 faults, 20ms each
        {"Random pattern", 7, 0}        // Random duration
    };

    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<> duration_dist(10, 100);

    for (const auto& [pattern_name, fault_count, fault_duration_ms] : transient_patterns) {
        SCOPED_TRACE("Pattern: " + pattern_name);

        int total_disruptions = 0;
        int successful_recoveries = 0;

        for (int i = 0; i < fault_count; i++) {
            // Inject transient fault
            fault_injector_->injectSensorFault(
                SensorType::AIRSPEED,
                FaultType::SPIKE,
                0,  // sensor_id
                20.0  // 20 knot spike
            );

            int duration = (fault_duration_ms == 0) ?
                duration_dist(gen) : fault_duration_ms;

            std::this_thread::sleep_for(std::chrono::milliseconds(duration));

            // Clear fault
            fault_injector_->clearSensorFault(SensorType::AIRSPEED);

            // Check if system was disrupted
            if (!autopilot_->isOperatingNormally()) {
                total_disruptions++;

                // Wait for recovery
                if (verifySystemRecovery(1s)) {
                    successful_recoveries++;
                }
            }

            // Wait between faults
            std::this_thread::sleep_for(200ms);
        }

        // System should handle transient faults gracefully
        if (fault_duration_ms < 100) {
            EXPECT_EQ(total_disruptions, 0)
                << "System disrupted by short transient faults";
        } else {
            EXPECT_EQ(successful_recoveries, total_disruptions)
                << "Failed to recover from all transient faults";
        }

        cert_evidence_->recordTestResult(
            "Transient recovery - " + pattern_name,
            successful_recoveries == total_disruptions,
            "Disruptions: " + std::to_string(total_disruptions) +
            ", Recoveries: " + std::to_string(successful_recoveries)
        );
    }
}

}  // namespace test
}  // namespace autopilot