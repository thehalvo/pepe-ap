/**
 * @file cascading_sensor_failure_procedures_test.cpp
 * @brief Unit tests for cascading sensor failure procedures
 *
 * Tests explicit documented procedures for handling multiple simultaneous
 * sensor failures (2+ sensors) as required by SR-SIF-04 and SR-SIF-05.
 *
 * DO-178C Verification Requirements:
 * - [VR-SIF-01]: HIL testing shall inject artificial sensor drift, spikes, and
 *               dropouts to confirm the autopilot rejects faulty data or switches
 *               to alternate channels
 * - [VR-SIF-02]: Decision coverage or MC/DC coverage in sensor interface modules
 *               shall verify all error handling and fallback paths
 *
 * Safety Requirements Verified:
 * - [SR-SIF-04]: Sensor interface software shall run built in self tests
 * - [SR-SIF-05]: System shall perform periodic built in tests
 * - [SR-SIF-06]: System shall implement sensor voting logic for redundant inputs
 * - [SR-SIF-07]: System shall detect and annunciate sensor failures within 500ms
 *
 * Functional Requirements Verified:
 * - [FR-SIF-04]: At least two independent sources for DAL A applications
 * - [FR-SIF-07]: Trigger fallback data sources or pilot alerts
 *
 * Performance Requirements Verified:
 * - [PR-SIF-05]: Flag invalid data within 200ms
 *
 * DAL: A (catastrophic failure condition)
 */

#include <gtest/gtest.h>
#include "sensors/cascading_sensor_failure_procedures.h"
#include "analytical_redundancy_models.h"
#include "test_helpers.h"
#include <chrono>
#include <thread>
#include <vector>
#include <memory>

namespace ap {
namespace test {

class CascadingSensorFailureProceduresTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create configuration
        config_.max_procedure_execution_ms = 200.0;
        config_.max_source_switch_time_ms = 50.0;
        config_.min_analytical_model_confidence = 0.6;
        config_.min_cross_channel_confidence = 0.8;
        config_.min_last_known_good_confidence = 0.4;
        config_.max_last_known_good_age_ms = 5000.0;
        config_.max_analytical_model_duration_ms = 60000.0;
        config_.always_notify_on_degradation = true;
        config_.notify_on_analytical_fallback = true;
        config_.notify_on_multiple_failures = true;
        config_.enforce_dal_a_constraints = true;
        config_.require_two_independent_sources = true;

        // Create analytical models
        analytical_models_ = std::make_shared<AnalyticalRedundancyModels>();
        AircraftConfiguration aircraft_config;
        AnalyticalRedundancyModels::ModelConfiguration model_config;
        analytical_models_->initialize(
            std::make_shared<AircraftConfiguration>(aircraft_config),
            model_config);

        // Create procedures manager
        procedures_ = std::make_unique<CascadingSensorFailureProcedures>();
        procedures_->initialize(config_, analytical_models_);
        procedures_->registerStandardProcedures();

        // Register test sensors
        registerTestSensors();
    }

    void registerTestSensors() {
        // Register AoA sensors
        SensorFailureState aoa_primary;
        aoa_primary.sensor_id = "AOA_PRIMARY";
        aoa_primary.sensor_role = SensorId::PRIMARY;
        aoa_primary.sensor_type = CriticalSensorType::AOA;
        aoa_primary.is_failed = false;
        aoa_primary.failure_mode = SensorFallbackManager::FailureMode::NO_FAILURE;
        aoa_primary.last_valid_value = 5.0;
        aoa_primary.confidence_before_failure = 1.0;
        procedures_->updateSensorFailureState("AOA_PRIMARY", aoa_primary);

        SensorFailureState aoa_secondary = aoa_primary;
        aoa_secondary.sensor_id = "AOA_SECONDARY";
        aoa_secondary.sensor_role = SensorId::SECONDARY;
        procedures_->updateSensorFailureState("AOA_SECONDARY", aoa_secondary);

        SensorFailureState aoa_tertiary = aoa_primary;
        aoa_tertiary.sensor_id = "AOA_TERTIARY";
        aoa_tertiary.sensor_role = SensorId::TERTIARY;
        procedures_->updateSensorFailureState("AOA_TERTIARY", aoa_tertiary);

        // Register airspeed sensors
        SensorFailureState ias_primary;
        ias_primary.sensor_id = "IAS_PRIMARY";
        ias_primary.sensor_role = SensorId::PRIMARY;
        ias_primary.sensor_type = CriticalSensorType::AIRSPEED;
        ias_primary.is_failed = false;
        ias_primary.failure_mode = SensorFallbackManager::FailureMode::NO_FAILURE;
        ias_primary.last_valid_value = 250.0;
        ias_primary.confidence_before_failure = 1.0;
        procedures_->updateSensorFailureState("IAS_PRIMARY", ias_primary);

        SensorFailureState ias_secondary = ias_primary;
        ias_secondary.sensor_id = "IAS_SECONDARY";
        ias_secondary.sensor_role = SensorId::SECONDARY;
        procedures_->updateSensorFailureState("IAS_SECONDARY", ias_secondary);

        SensorFailureState ias_tertiary = ias_primary;
        ias_tertiary.sensor_id = "IAS_TERTIARY";
        ias_tertiary.sensor_role = SensorId::TERTIARY;
        procedures_->updateSensorFailureState("IAS_TERTIARY", ias_tertiary);
    }

    AircraftState createDefaultState() {
        AircraftState state = createDefaultAircraftState();
        state.airspeed = 250.0;
        state.altitude = 10000.0;
        state.angle_of_attack = 5.0;
        state.attitude.pitch = 3.0;
        state.attitude.roll = 0.0;
        state.vertical_speed = 0.0;
        state.sensor_status.aoa_primary_deg = 5.0;
        state.sensor_status.aoa_secondary_deg = 5.1;
        state.sensor_status.aoa_tertiary_deg = 4.9;
        state.sensor_status.aoa_primary_valid = true;
        state.sensor_status.aoa_secondary_valid = true;
        state.sensor_status.aoa_tertiary_valid = true;
        return state;
    }

    SensorData createDefaultSensorData() {
        SensorData data;
        data.state.airspeed = 250.0;
        data.state.altitude = 10000.0;
        data.attitude.pitch = 3.0;
        data.attitude.roll = 0.0;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        return data;
    }

    CascadingFailureConfig config_;
    std::shared_ptr<AnalyticalRedundancyModels> analytical_models_;
    std::unique_ptr<CascadingSensorFailureProcedures> procedures_;
};

// =============================================================================
// Procedure Registration Tests
// =============================================================================

// SR-SIF-04: Test that all standard procedures are registered
TEST_F(CascadingSensorFailureProceduresTest, StandardProceduresRegistered) {
    // Check AoA procedures exist
    auto aoa_procedures = procedures_->getProceduresForSensorType(CriticalSensorType::AOA);
    EXPECT_GE(aoa_procedures.size(), 4) << "Should have at least 4 AoA failure procedures";

    // Check airspeed procedures exist
    auto ias_procedures = procedures_->getProceduresForSensorType(CriticalSensorType::AIRSPEED);
    EXPECT_GE(ias_procedures.size(), 3) << "Should have at least 3 airspeed failure procedures";

    // Check altitude procedures exist
    auto alt_procedures = procedures_->getProceduresForSensorType(CriticalSensorType::ALTITUDE);
    EXPECT_GE(alt_procedures.size(), 2) << "Should have at least 2 altitude failure procedures";

    // Check attitude procedures exist
    auto att_procedures = procedures_->getProceduresForSensorType(CriticalSensorType::ATTITUDE);
    EXPECT_GE(att_procedures.size(), 2) << "Should have at least 2 attitude failure procedures";
}

// SR-SIF-04: Test procedure completeness validation
TEST_F(CascadingSensorFailureProceduresTest, ProcedureCompletenessValidation) {
    bool complete = procedures_->validateProcedureCompleteness();
    EXPECT_TRUE(complete) << "All required failure procedures should be registered";
}

// =============================================================================
// AoA Cascading Failure Tests
// =============================================================================

// FR-SIF-04, FR-SIF-07: Test primary + secondary AoA failure with tertiary fallback
TEST_F(CascadingSensorFailureProceduresTest, AoAPrimarySecondaryFailureTertiaryFallback) {
    // Simulate primary and secondary AoA failure
    SensorFailureState primary_fail;
    primary_fail.sensor_id = "AOA_PRIMARY";
    primary_fail.sensor_role = SensorId::PRIMARY;
    primary_fail.sensor_type = CriticalSensorType::AOA;
    primary_fail.is_failed = true;
    primary_fail.failure_mode = SensorFallbackManager::FailureMode::TOTAL_FAILURE;
    primary_fail.failure_time = std::chrono::steady_clock::now();
    primary_fail.last_valid_value = 5.0;
    procedures_->updateSensorFailureState("AOA_PRIMARY", primary_fail);

    SensorFailureState secondary_fail = primary_fail;
    secondary_fail.sensor_id = "AOA_SECONDARY";
    secondary_fail.sensor_role = SensorId::SECONDARY;
    procedures_->updateSensorFailureState("AOA_SECONDARY", secondary_fail);

    // Execute procedure
    std::vector<SensorFailureState> failed_sensors = {primary_fail, secondary_fail};
    AircraftState state = createDefaultState();
    SensorData sensor_data = createDefaultSensorData();

    auto result = procedures_->executeProcedure(
        CriticalSensorType::AOA, failed_sensors, state, sensor_data);

    EXPECT_TRUE(result.procedure_found) << "Should find matching procedure";
    EXPECT_EQ(result.procedure_id, "AOA-CASCADE-01") << "Should use primary+secondary procedure";
    EXPECT_TRUE(result.execution_successful) << "Procedure should execute successfully";
    EXPECT_EQ(result.selected_source, SensorId::TERTIARY)
        << "Should select tertiary as fallback";
    EXPECT_TRUE(result.pilot_notification_required)
        << "Should require pilot notification";
    EXPECT_GT(result.output_confidence, 0.5)
        << "Output confidence should be acceptable";
}

// FR-SIF-07: Test all AoA sensors failed with analytical model fallback
TEST_F(CascadingSensorFailureProceduresTest, AoAAllSensorsFailedAnalyticalFallback) {
    // Simulate all AoA sensors failed
    SensorFailureState primary_fail;
    primary_fail.sensor_id = "AOA_PRIMARY";
    primary_fail.sensor_role = SensorId::PRIMARY;
    primary_fail.sensor_type = CriticalSensorType::AOA;
    primary_fail.is_failed = true;
    primary_fail.failure_mode = SensorFallbackManager::FailureMode::TOTAL_FAILURE;
    primary_fail.failure_time = std::chrono::steady_clock::now();
    primary_fail.last_valid_value = 5.0;
    procedures_->updateSensorFailureState("AOA_PRIMARY", primary_fail);

    SensorFailureState secondary_fail = primary_fail;
    secondary_fail.sensor_id = "AOA_SECONDARY";
    secondary_fail.sensor_role = SensorId::SECONDARY;
    procedures_->updateSensorFailureState("AOA_SECONDARY", secondary_fail);

    SensorFailureState tertiary_fail = primary_fail;
    tertiary_fail.sensor_id = "AOA_TERTIARY";
    tertiary_fail.sensor_role = SensorId::TERTIARY;
    procedures_->updateSensorFailureState("AOA_TERTIARY", tertiary_fail);

    // Execute procedure
    std::vector<SensorFailureState> failed_sensors = {
        primary_fail, secondary_fail, tertiary_fail
    };
    AircraftState state = createDefaultState();
    SensorData sensor_data = createDefaultSensorData();

    auto result = procedures_->executeProcedure(
        CriticalSensorType::AOA, failed_sensors, state, sensor_data);

    EXPECT_TRUE(result.procedure_found) << "Should find matching procedure";
    EXPECT_EQ(result.procedure_id, "AOA-CASCADE-04") << "Should use all-fail procedure";
    EXPECT_TRUE(result.pilot_notification_required)
        << "Must notify pilot of total AoA failure";
}

// =============================================================================
// Timing Requirement Tests
// =============================================================================

// PR-SIF-05: Test that procedure execution meets 200ms timing requirement
TEST_F(CascadingSensorFailureProceduresTest, ProcedureExecutionMeetsTiming) {
    // Simulate cascading failure
    SensorFailureState primary_fail;
    primary_fail.sensor_id = "AOA_PRIMARY";
    primary_fail.sensor_role = SensorId::PRIMARY;
    primary_fail.sensor_type = CriticalSensorType::AOA;
    primary_fail.is_failed = true;
    primary_fail.failure_mode = SensorFallbackManager::FailureMode::TOTAL_FAILURE;
    primary_fail.failure_time = std::chrono::steady_clock::now();
    procedures_->updateSensorFailureState("AOA_PRIMARY", primary_fail);

    SensorFailureState secondary_fail = primary_fail;
    secondary_fail.sensor_id = "AOA_SECONDARY";
    secondary_fail.sensor_role = SensorId::SECONDARY;
    procedures_->updateSensorFailureState("AOA_SECONDARY", secondary_fail);

    std::vector<SensorFailureState> failed_sensors = {primary_fail, secondary_fail};
    AircraftState state = createDefaultState();
    SensorData sensor_data = createDefaultSensorData();

    // Execute multiple times to verify consistent timing
    for (int i = 0; i < 10; ++i) {
        auto result = procedures_->executeProcedure(
            CriticalSensorType::AOA, failed_sensors, state, sensor_data);

        EXPECT_TRUE(result.met_timing_requirement)
            << "Iteration " << i << ": Execution time " << result.execution_time_ms
            << "ms exceeds 200ms requirement";
        EXPECT_LT(result.execution_time_ms, 200.0)
            << "Iteration " << i << ": Execution time must be under 200ms";
    }
}

// PR-SIF-05: Test timing metrics are recorded correctly
TEST_F(CascadingSensorFailureProceduresTest, TimingMetricsRecorded) {
    // Execute some procedures
    SensorFailureState primary_fail;
    primary_fail.sensor_id = "AOA_PRIMARY";
    primary_fail.sensor_role = SensorId::PRIMARY;
    primary_fail.sensor_type = CriticalSensorType::AOA;
    primary_fail.is_failed = true;
    primary_fail.failure_mode = SensorFallbackManager::FailureMode::TOTAL_FAILURE;
    primary_fail.failure_time = std::chrono::steady_clock::now();
    procedures_->updateSensorFailureState("AOA_PRIMARY", primary_fail);

    SensorFailureState secondary_fail = primary_fail;
    secondary_fail.sensor_id = "AOA_SECONDARY";
    secondary_fail.sensor_role = SensorId::SECONDARY;
    procedures_->updateSensorFailureState("AOA_SECONDARY", secondary_fail);

    std::vector<SensorFailureState> failed_sensors = {primary_fail, secondary_fail};
    AircraftState state = createDefaultState();
    SensorData sensor_data = createDefaultSensorData();

    for (int i = 0; i < 5; ++i) {
        procedures_->executeProcedure(
            CriticalSensorType::AOA, failed_sensors, state, sensor_data);
    }

    auto metrics = procedures_->getTimingMetrics();

    EXPECT_EQ(metrics["total_executions"], 5.0);
    EXPECT_GE(metrics["successful_executions"], 1.0);
    EXPECT_EQ(metrics["timing_violations"], 0.0);
    EXPECT_GT(metrics["average_execution_ms"], 0.0);
    EXPECT_LT(metrics["worst_case_execution_ms"], 200.0);
}

// =============================================================================
// Cascading Failure Detection Tests
// =============================================================================

// SR-SIF-05: Test cascading failure detection
TEST_F(CascadingSensorFailureProceduresTest, CascadingFailureDetection) {
    // Initially no cascading failure
    EXPECT_FALSE(procedures_->isCascadingFailure(CriticalSensorType::AOA));
    EXPECT_EQ(procedures_->getFailedSensorCount(CriticalSensorType::AOA), 0);

    // Fail one sensor
    SensorFailureState primary_fail;
    primary_fail.sensor_id = "AOA_PRIMARY";
    primary_fail.sensor_role = SensorId::PRIMARY;
    primary_fail.sensor_type = CriticalSensorType::AOA;
    primary_fail.is_failed = true;
    primary_fail.failure_mode = SensorFallbackManager::FailureMode::TOTAL_FAILURE;
    procedures_->updateSensorFailureState("AOA_PRIMARY", primary_fail);

    EXPECT_FALSE(procedures_->isCascadingFailure(CriticalSensorType::AOA))
        << "Single failure should not be cascading";
    EXPECT_EQ(procedures_->getFailedSensorCount(CriticalSensorType::AOA), 1);

    // Fail second sensor
    SensorFailureState secondary_fail = primary_fail;
    secondary_fail.sensor_id = "AOA_SECONDARY";
    secondary_fail.sensor_role = SensorId::SECONDARY;
    procedures_->updateSensorFailureState("AOA_SECONDARY", secondary_fail);

    EXPECT_TRUE(procedures_->isCascadingFailure(CriticalSensorType::AOA))
        << "Two failures should be cascading";
    EXPECT_EQ(procedures_->getFailedSensorCount(CriticalSensorType::AOA), 2);
}

// =============================================================================
// Pilot Notification Tests
// =============================================================================

// SR-SIF-07, FR-SIF-07: Test pilot notification callback
TEST_F(CascadingSensorFailureProceduresTest, PilotNotificationCallback) {
    std::string received_message;
    CriticalSensorType received_type;
    bool callback_called = false;

    procedures_->setPilotNotificationCallback(
        [&](const std::string& msg, CriticalSensorType type) {
            received_message = msg;
            received_type = type;
            callback_called = true;
        });

    // Simulate cascading failure
    SensorFailureState primary_fail;
    primary_fail.sensor_id = "AOA_PRIMARY";
    primary_fail.sensor_role = SensorId::PRIMARY;
    primary_fail.sensor_type = CriticalSensorType::AOA;
    primary_fail.is_failed = true;
    primary_fail.failure_mode = SensorFallbackManager::FailureMode::TOTAL_FAILURE;
    primary_fail.failure_time = std::chrono::steady_clock::now();
    procedures_->updateSensorFailureState("AOA_PRIMARY", primary_fail);

    SensorFailureState secondary_fail = primary_fail;
    secondary_fail.sensor_id = "AOA_SECONDARY";
    secondary_fail.sensor_role = SensorId::SECONDARY;
    procedures_->updateSensorFailureState("AOA_SECONDARY", secondary_fail);

    std::vector<SensorFailureState> failed_sensors = {primary_fail, secondary_fail};
    AircraftState state = createDefaultState();
    SensorData sensor_data = createDefaultSensorData();

    procedures_->executeProcedure(
        CriticalSensorType::AOA, failed_sensors, state, sensor_data);

    EXPECT_TRUE(callback_called) << "Pilot notification callback should be called";
    EXPECT_EQ(received_type, CriticalSensorType::AOA);
    EXPECT_FALSE(received_message.empty()) << "Notification message should not be empty";
    EXPECT_NE(received_message.find("AOA"), std::string::npos)
        << "Message should mention AOA";
    EXPECT_NE(received_message.find("FAIL"), std::string::npos)
        << "Message should indicate failure";
}

// =============================================================================
// Certification Evidence Tests
// =============================================================================

// VR-SIF-02: Test certification evidence generation
TEST_F(CascadingSensorFailureProceduresTest, CertificationEvidenceGeneration) {
    // Execute some procedures
    SensorFailureState primary_fail;
    primary_fail.sensor_id = "AOA_PRIMARY";
    primary_fail.sensor_role = SensorId::PRIMARY;
    primary_fail.sensor_type = CriticalSensorType::AOA;
    primary_fail.is_failed = true;
    primary_fail.failure_mode = SensorFallbackManager::FailureMode::TOTAL_FAILURE;
    primary_fail.failure_time = std::chrono::steady_clock::now();
    procedures_->updateSensorFailureState("AOA_PRIMARY", primary_fail);

    SensorFailureState secondary_fail = primary_fail;
    secondary_fail.sensor_id = "AOA_SECONDARY";
    secondary_fail.sensor_role = SensorId::SECONDARY;
    procedures_->updateSensorFailureState("AOA_SECONDARY", secondary_fail);

    std::vector<SensorFailureState> failed_sensors = {primary_fail, secondary_fail};
    AircraftState state = createDefaultState();
    SensorData sensor_data = createDefaultSensorData();

    for (int i = 0; i < 10; ++i) {
        procedures_->executeProcedure(
            CriticalSensorType::AOA, failed_sensors, state, sensor_data);
    }

    auto evidence = procedures_->generateCertificationEvidence();

    EXPECT_EQ(evidence.total_procedure_executions, 10);
    EXPECT_GE(evidence.successful_executions, 1);
    EXPECT_EQ(evidence.timing_violations, 0);
    EXPECT_LT(evidence.worst_case_execution_time_ms, 200.0);

    // Check requirement compliance
    EXPECT_TRUE(evidence.sr_sif_04_compliant) << "SR-SIF-04 should be compliant";
    EXPECT_TRUE(evidence.sr_sif_05_compliant) << "SR-SIF-05 should be compliant";
    EXPECT_TRUE(evidence.sr_sif_06_compliant) << "SR-SIF-06 should be compliant";
    EXPECT_TRUE(evidence.fr_sif_04_compliant) << "FR-SIF-04 should be compliant";
    EXPECT_TRUE(evidence.pr_sif_05_compliant) << "PR-SIF-05 should be compliant";
}

// VR-SIF-02: Test requirement traceability matrix
TEST_F(CascadingSensorFailureProceduresTest, RequirementTraceabilityMatrix) {
    auto matrix = procedures_->getRequirementTraceabilityMatrix();

    // Check key requirements are traced
    EXPECT_FALSE(matrix["SR-SIF-04"].empty()) << "SR-SIF-04 should have traced procedures";
    EXPECT_FALSE(matrix["SR-SIF-05"].empty()) << "SR-SIF-05 should have traced procedures";
    EXPECT_FALSE(matrix["SR-SIF-06"].empty()) << "SR-SIF-06 should have traced procedures";
    EXPECT_FALSE(matrix["FR-SIF-04"].empty()) << "FR-SIF-04 should have traced procedures";
    EXPECT_FALSE(matrix["FR-SIF-07"].empty()) << "FR-SIF-07 should have traced procedures";
}

// =============================================================================
// Airspeed Cascading Failure Tests
// =============================================================================

// FR-SIF-04: Test dual pitot failure procedure
TEST_F(CascadingSensorFailureProceduresTest, DualPitotFailureProcedure) {
    SensorFailureState primary_fail;
    primary_fail.sensor_id = "IAS_PRIMARY";
    primary_fail.sensor_role = SensorId::PRIMARY;
    primary_fail.sensor_type = CriticalSensorType::AIRSPEED;
    primary_fail.is_failed = true;
    primary_fail.failure_mode = SensorFallbackManager::FailureMode::FROZEN_VALUE;
    primary_fail.failure_time = std::chrono::steady_clock::now();
    primary_fail.last_valid_value = 250.0;
    procedures_->updateSensorFailureState("IAS_PRIMARY", primary_fail);

    SensorFailureState secondary_fail = primary_fail;
    secondary_fail.sensor_id = "IAS_SECONDARY";
    secondary_fail.sensor_role = SensorId::SECONDARY;
    procedures_->updateSensorFailureState("IAS_SECONDARY", secondary_fail);

    std::vector<SensorFailureState> failed_sensors = {primary_fail, secondary_fail};
    AircraftState state = createDefaultState();
    SensorData sensor_data = createDefaultSensorData();

    auto result = procedures_->executeProcedure(
        CriticalSensorType::AIRSPEED, failed_sensors, state, sensor_data);

    EXPECT_TRUE(result.procedure_found);
    EXPECT_EQ(result.procedure_id, "IAS-CASCADE-03");
    EXPECT_TRUE(result.pilot_notification_required);
}

// =============================================================================
// Procedure Lookup Tests
// =============================================================================

// Test specific procedure lookup
TEST_F(CascadingSensorFailureProceduresTest, ProcedureLookup) {
    // Primary + Secondary AoA failure
    std::vector<SensorId> ps_fail = {SensorId::PRIMARY, SensorId::SECONDARY};
    const FallbackProcedure* proc = procedures_->getProcedureForFailure(
        CriticalSensorType::AOA, ps_fail);

    EXPECT_NE(proc, nullptr);
    EXPECT_EQ(proc->procedure_id, "AOA-CASCADE-01");
    EXPECT_EQ(proc->fallback_sequence.size(), 4);
    EXPECT_EQ(proc->fallback_sequence[0], SensorId::TERTIARY);
    EXPECT_EQ(proc->fallback_sequence[1], SensorId::ANALYTICAL_MODEL);

    // All AoA sensors failed
    std::vector<SensorId> all_fail = {
        SensorId::PRIMARY, SensorId::SECONDARY, SensorId::TERTIARY
    };
    proc = procedures_->getProcedureForFailure(CriticalSensorType::AOA, all_fail);

    EXPECT_NE(proc, nullptr);
    EXPECT_EQ(proc->procedure_id, "AOA-CASCADE-04");
    EXPECT_EQ(proc->fallback_sequence[0], SensorId::ANALYTICAL_MODEL);
}

// Test procedure not found for invalid combination
TEST_F(CascadingSensorFailureProceduresTest, ProcedureNotFoundForInvalidCombination) {
    // Invalid combination that should not have a procedure
    std::vector<SensorId> invalid = {
        SensorId::ANALYTICAL_MODEL, SensorId::CROSS_CHANNEL
    };
    const FallbackProcedure* proc = procedures_->getProcedureForFailure(
        CriticalSensorType::AOA, invalid);

    EXPECT_EQ(proc, nullptr);
}

// =============================================================================
// Decision Rationale Tests
// =============================================================================

// VR-SIF-02: Test that decision rationale is recorded
TEST_F(CascadingSensorFailureProceduresTest, DecisionRationaleRecorded) {
    SensorFailureState primary_fail;
    primary_fail.sensor_id = "AOA_PRIMARY";
    primary_fail.sensor_role = SensorId::PRIMARY;
    primary_fail.sensor_type = CriticalSensorType::AOA;
    primary_fail.is_failed = true;
    primary_fail.failure_mode = SensorFallbackManager::FailureMode::TOTAL_FAILURE;
    primary_fail.failure_time = std::chrono::steady_clock::now();
    procedures_->updateSensorFailureState("AOA_PRIMARY", primary_fail);

    SensorFailureState secondary_fail = primary_fail;
    secondary_fail.sensor_id = "AOA_SECONDARY";
    secondary_fail.sensor_role = SensorId::SECONDARY;
    procedures_->updateSensorFailureState("AOA_SECONDARY", secondary_fail);

    std::vector<SensorFailureState> failed_sensors = {primary_fail, secondary_fail};
    AircraftState state = createDefaultState();
    SensorData sensor_data = createDefaultSensorData();

    auto result = procedures_->executeProcedure(
        CriticalSensorType::AOA, failed_sensors, state, sensor_data);

    EXPECT_FALSE(result.decision_rationale.empty())
        << "Decision rationale should be recorded";
    EXPECT_FALSE(result.sources_attempted.empty())
        << "Attempted sources should be recorded";
    EXPECT_FALSE(result.requirement_trace.empty())
        << "Requirement trace should be recorded";
}

// =============================================================================
// Execution Callback Tests
// =============================================================================

// Test procedure execution callback
TEST_F(CascadingSensorFailureProceduresTest, ExecutionCallbackCalled) {
    ProcedureExecutionResult callback_result;
    bool callback_called = false;

    procedures_->setProcedureExecutionCallback(
        [&](const ProcedureExecutionResult& result) {
            callback_result = result;
            callback_called = true;
        });

    SensorFailureState primary_fail;
    primary_fail.sensor_id = "AOA_PRIMARY";
    primary_fail.sensor_role = SensorId::PRIMARY;
    primary_fail.sensor_type = CriticalSensorType::AOA;
    primary_fail.is_failed = true;
    primary_fail.failure_mode = SensorFallbackManager::FailureMode::TOTAL_FAILURE;
    primary_fail.failure_time = std::chrono::steady_clock::now();
    procedures_->updateSensorFailureState("AOA_PRIMARY", primary_fail);

    SensorFailureState secondary_fail = primary_fail;
    secondary_fail.sensor_id = "AOA_SECONDARY";
    secondary_fail.sensor_role = SensorId::SECONDARY;
    procedures_->updateSensorFailureState("AOA_SECONDARY", secondary_fail);

    std::vector<SensorFailureState> failed_sensors = {primary_fail, secondary_fail};
    AircraftState state = createDefaultState();
    SensorData sensor_data = createDefaultSensorData();

    procedures_->executeProcedure(
        CriticalSensorType::AOA, failed_sensors, state, sensor_data);

    EXPECT_TRUE(callback_called) << "Execution callback should be called";
    EXPECT_EQ(callback_result.procedure_id, "AOA-CASCADE-01");
}

// =============================================================================
// AoA Procedure Builder Tests
// =============================================================================

// Test AoA procedure builder creates valid procedures
TEST_F(CascadingSensorFailureProceduresTest, AoAProcedureBuilderValidity) {
    auto proc1 = AoACascadingFailureProcedureBuilder::buildPrimarySecondaryFailure();
    EXPECT_EQ(proc1.procedure_id, "AOA-CASCADE-01");
    EXPECT_FALSE(proc1.requirement_trace.empty());
    EXPECT_FALSE(proc1.fallback_sequence.empty());
    EXPECT_FALSE(proc1.rationale.empty());
    EXPECT_EQ(proc1.dal_level, DesignAssuranceLevel::DAL_A);

    auto proc2 = AoACascadingFailureProcedureBuilder::buildAllSensorsFailure();
    EXPECT_EQ(proc2.procedure_id, "AOA-CASCADE-04");
    EXPECT_EQ(proc2.trigger_pattern.failed_sensors.size(), 3);
    EXPECT_EQ(proc2.fallback_sequence[0], SensorId::ANALYTICAL_MODEL);
}

// Test Airspeed procedure builder creates valid procedures
TEST_F(CascadingSensorFailureProceduresTest, AirspeedProcedureBuilderValidity) {
    auto proc1 = AirspeedCascadingFailureProcedureBuilder::buildDualPitotFailure();
    EXPECT_EQ(proc1.procedure_id, "IAS-CASCADE-01");
    EXPECT_FALSE(proc1.requirement_trace.empty());

    auto proc2 = AirspeedCascadingFailureProcedureBuilder::buildFrozenPitotCondition();
    EXPECT_EQ(proc2.procedure_id, "IAS-CASCADE-03");
    EXPECT_FALSE(proc2.allow_last_known_good)
        << "Frozen pitot should not use last known good";
}

} // namespace test
} // namespace ap
