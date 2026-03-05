#include "fep_mcdc_coverage_reporter.h"
#include "certification.h"
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <ctime>

namespace ap {

FEPMCDCCoverageReporter::FEPMCDCCoverageReporter()
    : fep_(nullptr)
    , initialized_(false)
    , collection_active_(false)
    , total_decisions_(0)
    , total_conditions_(0)
    , total_test_cases_executed_(0)
    , decisions_fully_covered_(0)
    , next_test_id_(0) {

    tool_adapter_ = std::make_unique<MCDCCoverageToolAdapter>();
}

StatusCode FEPMCDCCoverageReporter::initialize(FlightEnvelopeProtection* fep_instance) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!fep_instance) {
        return StatusCode::NULL_POINTER;
    }

    fep_ = fep_instance;

    // Register all decision points in the FEP logic
    size_t registered = registerDecisionPoints();
    if (registered == 0) {
        return StatusCode::CONFIGURATION_ERROR;
    }

    // Initialize coverage tool adapter
    CoverageToolConfig config;
    config.tool_type = CoverageToolConfig::ToolType::CUSTOM;
    config.real_time_collection = true;

    StatusCode status = tool_adapter_->initialize(config);
    if (status != StatusCode::OK) {
        return status;
    }

    initialized_ = true;
    return StatusCode::OK;
}

size_t FEPMCDCCoverageReporter::registerDecisionPoints() {
    decision_points_.clear();
    dal_a_critical_decisions_.clear();

    // Register all critical decision points in FEP
    registerSpeedProtectionDecisions();
    registerAoAProtectionDecisions();
    registerBankAngleProtectionDecisions();
    registerPitchProtectionDecisions();
    registerHysteresisDecisions();
    registerSensorValidationDecisions();
    registerPilotOverrideDecisions();
    registerEmergencyRecoveryDecisions();
    registerTimingDecisions();
    registerCoordinationDecisions();

    total_decisions_ = decision_points_.size();
    total_conditions_ = 0;

    for (const auto& [id, decision] : decision_points_) {
        total_conditions_ += decision.num_conditions;
    }

    return total_decisions_;
}

void FEPMCDCCoverageReporter::registerSpeedProtectionDecisions() {
    // Speed envelope protection decision (FR-FEP-01)
    FEPDecisionPoint speed_envelope;
    speed_envelope.decision_id = "FEP_SPEED_ENVELOPE_PROTECTION";
    speed_envelope.description = "Speed envelope protection decision for overspeed and underspeed conditions";
    speed_envelope.source_location = "standard_fep.cpp:applyAirspeedProtections";
    speed_envelope.conditions = {
        "airspeed > max_speed (VMO)",
        "airspeed < min_speed"
    };
    speed_envelope.num_conditions = 2;
    speed_envelope.requires_independence = true;
    speed_envelope.protection_type = "SPEED";

    decision_points_[speed_envelope.decision_id] = speed_envelope;
    dal_a_critical_decisions_.push_back(speed_envelope.decision_id);

    // VMO overspeed prevention decision (PR-FEP-03)
    FEPDecisionPoint vmo_prevention;
    vmo_prevention.decision_id = "FEP_VMO_OVERSPEED_PREVENTION";
    vmo_prevention.description = "VMO minus 5 knots overspeed prevention logic";
    vmo_prevention.source_location = "standard_fep.cpp:applyConfigurableVMOPrevention";
    vmo_prevention.conditions = {
        "airspeed >= VMO minus 5 knots",
        "airspeed >= VMO minus 3 knots",
        "airspeed >= VMO minus 1 knot",
        "airspeed >= VMO"
    };
    vmo_prevention.num_conditions = 4;
    vmo_prevention.requires_independence = true;
    vmo_prevention.protection_type = "SPEED";

    decision_points_[vmo_prevention.decision_id] = vmo_prevention;
    dal_a_critical_decisions_.push_back(vmo_prevention.decision_id);

    // Graduated speed protection response
    FEPDecisionPoint graduated_speed;
    graduated_speed.decision_id = "FEP_GRADUATED_SPEED_RESPONSE";
    graduated_speed.description = "Graduated protection response proportional to speed exceedance";
    graduated_speed.source_location = "standard_fep.cpp:applyAirspeedProtections";
    graduated_speed.conditions = {
        "speed_margin < warning_threshold",
        "speed_margin < protection_threshold",
        "elevator_command > 0.0"
    };
    graduated_speed.num_conditions = 3;
    graduated_speed.requires_independence = true;
    graduated_speed.protection_type = "SPEED";

    decision_points_[graduated_speed.decision_id] = graduated_speed;
}

void FEPMCDCCoverageReporter::registerAoAProtectionDecisions() {
    // Basic AoA protection decision (FR-FEP-02)
    FEPDecisionPoint aoa_protection;
    aoa_protection.decision_id = "FEP_AOA_PROTECTION";
    aoa_protection.description = "Angle of attack protection against stall conditions";
    aoa_protection.source_location = "standard_fep.cpp:applyAoAProtections";
    aoa_protection.conditions = {
        "aoa > max_aoa",
        "protection_enabled",
        "rate_of_change > threshold"
    };
    aoa_protection.num_conditions = 3;
    aoa_protection.requires_independence = true;
    aoa_protection.protection_type = "AOA";

    decision_points_[aoa_protection.decision_id] = aoa_protection;
    dal_a_critical_decisions_.push_back(aoa_protection.decision_id);

    // AoA accuracy validation decision (PR-FEP-02)
    FEPDecisionPoint aoa_accuracy;
    aoa_accuracy.decision_id = "FEP_AOA_ACCURACY_VALIDATION";
    aoa_accuracy.description = "AoA limit protection with plus or minus 0.5 degree accuracy";
    aoa_accuracy.source_location = "standard_fep.cpp:validateAoAControlAccuracy";
    aoa_accuracy.conditions = {
        "aoa_error <= 0.5 degrees",
        "aoa >= max_aoa minus tolerance",
        "aoa >= max_aoa"
    };
    aoa_accuracy.num_conditions = 3;
    aoa_accuracy.requires_independence = true;
    aoa_accuracy.protection_type = "AOA";

    decision_points_[aoa_accuracy.decision_id] = aoa_accuracy;
    dal_a_critical_decisions_.push_back(aoa_accuracy.decision_id);
}

void FEPMCDCCoverageReporter::registerBankAngleProtectionDecisions() {
    // Bank angle protection decision (FR-FEP-03)
    FEPDecisionPoint bank_protection;
    bank_protection.decision_id = "FEP_BANK_ANGLE_PROTECTION";
    bank_protection.description = "Bank angle limitation protection";
    bank_protection.source_location = "standard_fep.cpp:applyBankAngleProtections";
    bank_protection.conditions = {
        "abs(bank_angle) > max_bank",
        "altitude < min_alt",
        "speed < min_speed"
    };
    bank_protection.num_conditions = 3;
    bank_protection.requires_independence = true;
    bank_protection.protection_type = "BANK";

    decision_points_[bank_protection.decision_id] = bank_protection;
    dal_a_critical_decisions_.push_back(bank_protection.decision_id);

    // Bank angle accuracy decision (PR-FEP-04)
    FEPDecisionPoint bank_accuracy;
    bank_accuracy.decision_id = "FEP_BANK_ANGLE_ACCURACY";
    bank_accuracy.description = "Bank angle limit commands to prevent exceedance within plus or minus 2 degrees";
    bank_accuracy.source_location = "fep_bank_angle_coordinator.cpp:calculateProtectionCommand";
    bank_accuracy.conditions = {
        "bank_angle >= max_bank minus 2",
        "bank_angle >= max_bank",
        "protection_command_active"
    };
    bank_accuracy.num_conditions = 3;
    bank_accuracy.requires_independence = true;
    bank_accuracy.protection_type = "BANK";

    decision_points_[bank_accuracy.decision_id] = bank_accuracy;
}

void FEPMCDCCoverageReporter::registerPitchProtectionDecisions() {
    // Pitch angle protection decision (FR-FEP-04)
    FEPDecisionPoint pitch_protection;
    pitch_protection.decision_id = "FEP_PITCH_PROTECTION";
    pitch_protection.description = "Pitch angle limitation protection for max pitch up and pitch down";
    pitch_protection.source_location = "standard_fep.cpp:applyPitchAngleProtections";
    pitch_protection.conditions = {
        "pitch > max_pitch_up",
        "pitch < max_pitch_down",
        "elevator_command_exceeds_limit"
    };
    pitch_protection.num_conditions = 3;
    pitch_protection.requires_independence = true;
    pitch_protection.protection_type = "PITCH";

    decision_points_[pitch_protection.decision_id] = pitch_protection;
    dal_a_critical_decisions_.push_back(pitch_protection.decision_id);
}

void FEPMCDCCoverageReporter::registerHysteresisDecisions() {
    // Hysteresis activation decision (DR-FEP-02)
    FEPDecisionPoint hysteresis_activation;
    hysteresis_activation.decision_id = "FEP_HYSTERESIS_ACTIVATION";
    hysteresis_activation.description = "Hysteresis in protection activation to prevent oscillation";
    hysteresis_activation.source_location = "standard_fep.cpp:updateProtectionStatus";
    hysteresis_activation.conditions = {
        "current_value > limit + hysteresis",
        "protection_active",
        "current_value > limit minus hysteresis"
    };
    hysteresis_activation.num_conditions = 3;
    hysteresis_activation.requires_independence = true;
    hysteresis_activation.protection_type = "HYSTERESIS";

    decision_points_[hysteresis_activation.decision_id] = hysteresis_activation;

    // Hysteresis deactivation decision
    FEPDecisionPoint hysteresis_deactivation;
    hysteresis_deactivation.decision_id = "FEP_HYSTERESIS_DEACTIVATION";
    hysteresis_deactivation.description = "Hysteresis logic for protection deactivation";
    hysteresis_deactivation.source_location = "standard_fep.cpp:updateProtectionStatus";
    hysteresis_deactivation.conditions = {
        "protection_active",
        "current_value < limit minus hysteresis"
    };
    hysteresis_deactivation.num_conditions = 2;
    hysteresis_deactivation.requires_independence = true;
    hysteresis_deactivation.protection_type = "HYSTERESIS";

    decision_points_[hysteresis_deactivation.decision_id] = hysteresis_deactivation;
}

void FEPMCDCCoverageReporter::registerSensorValidationDecisions() {
    // Sensor validation decision (SR-FEP-06)
    FEPDecisionPoint sensor_validation;
    sensor_validation.decision_id = "FEP_SENSOR_VALIDATION";
    sensor_validation.description = "Input sensor validation with redundant monitoring";
    sensor_validation.source_location = "fep_redundant_monitoring_channels.cpp:validateSensors";
    sensor_validation.conditions = {
        "sensor_valid",
        "value_in_range",
        "rate_check_passed"
    };
    sensor_validation.num_conditions = 3;
    sensor_validation.requires_independence = true;
    sensor_validation.protection_type = "SENSOR";

    decision_points_[sensor_validation.decision_id] = sensor_validation;
    dal_a_critical_decisions_.push_back(sensor_validation.decision_id);

    // Degraded mode entry decision
    FEPDecisionPoint degraded_mode;
    degraded_mode.decision_id = "FEP_DEGRADED_MODE_ENTRY";
    degraded_mode.description = "Protection capability with single sensor failure";
    degraded_mode.source_location = "fep_degraded_mode_controller.cpp:evaluateDegradedMode";
    degraded_mode.conditions = {
        "sensor_failure_detected",
        "redundant_sensor_available",
        "protection_capability_maintained"
    };
    degraded_mode.num_conditions = 3;
    degraded_mode.requires_independence = true;
    degraded_mode.protection_type = "SENSOR";

    decision_points_[degraded_mode.decision_id] = degraded_mode;
}

void FEPMCDCCoverageReporter::registerPilotOverrideDecisions() {
    // Pilot override detection decision
    FEPDecisionPoint pilot_override;
    pilot_override.decision_id = "FEP_PILOT_OVERRIDE";
    pilot_override.description = "Pilot override detection and response logic";
    pilot_override.source_location = "standard_fep.cpp:processPilotOverrideCoordination";
    pilot_override.conditions = {
        "stick_force >= override_threshold",
        "protection_active",
        "override_allowed"
    };
    pilot_override.num_conditions = 3;
    pilot_override.requires_independence = true;
    pilot_override.protection_type = "OVERRIDE";

    decision_points_[pilot_override.decision_id] = pilot_override;

    // Pilot override transition blending
    FEPDecisionPoint override_blend;
    override_blend.decision_id = "FEP_OVERRIDE_TRANSITION";
    override_blend.description = "Smooth transition when pilot overrides FEP";
    override_blend.source_location = "standard_fep.cpp:blendCommandsForTransition";
    override_blend.conditions = {
        "pilot_override_active",
        "blend_factor > 0.0",
        "blend_factor < 1.0"
    };
    override_blend.num_conditions = 3;
    override_blend.requires_independence = true;
    override_blend.protection_type = "OVERRIDE";

    decision_points_[override_blend.decision_id] = override_blend;
}

void FEPMCDCCoverageReporter::registerEmergencyRecoveryDecisions() {
    // Emergency recovery decision (PR-FEP-06)
    FEPDecisionPoint emergency_recovery;
    emergency_recovery.decision_id = "FEP_EMERGENCY_RECOVERY";
    emergency_recovery.description = "Emergency recovery procedures with altitude consideration";
    emergency_recovery.source_location = "fep_recovery_trajectory_optimizer.cpp:computeRecoveryTrajectory";
    emergency_recovery.conditions = {
        "emergency_condition",
        "normal_protection_failed",
        "altitude > min_recovery_alt"
    };
    emergency_recovery.num_conditions = 3;
    emergency_recovery.requires_independence = true;
    emergency_recovery.protection_type = "EMERGENCY";

    decision_points_[emergency_recovery.decision_id] = emergency_recovery;
    dal_a_critical_decisions_.push_back(emergency_recovery.decision_id);

    // Recovery timing decision (5 second requirement)
    FEPDecisionPoint recovery_timing;
    recovery_timing.decision_id = "FEP_RECOVERY_TIMING";
    recovery_timing.description = "Recovery to safe flight within 5 seconds requirement";
    recovery_timing.source_location = "fep_recovery_validation.cpp:validateRecoveryTiming";
    recovery_timing.conditions = {
        "protection_activated",
        "recovery_duration <= 5000ms",
        "safe_flight_condition_achieved"
    };
    recovery_timing.num_conditions = 3;
    recovery_timing.requires_independence = true;
    recovery_timing.protection_type = "EMERGENCY";

    decision_points_[recovery_timing.decision_id] = recovery_timing;
    dal_a_critical_decisions_.push_back(recovery_timing.decision_id);
}

void FEPMCDCCoverageReporter::registerTimingDecisions() {
    // Intervention timing decision (PR-FEP-01)
    FEPDecisionPoint intervention_timing;
    intervention_timing.decision_id = "FEP_INTERVENTION_TIMING";
    intervention_timing.description = "200ms intervention timing requirement compliance";
    intervention_timing.source_location = "standard_fep.cpp:protectCommands";
    intervention_timing.conditions = {
        "envelope_exceedance_detected",
        "detection_time < 50ms",
        "intervention_time < 150ms",
        "total_response_time < 200ms"
    };
    intervention_timing.num_conditions = 4;
    intervention_timing.requires_independence = true;
    intervention_timing.protection_type = "TIMING";

    decision_points_[intervention_timing.decision_id] = intervention_timing;
    dal_a_critical_decisions_.push_back(intervention_timing.decision_id);
}

void FEPMCDCCoverageReporter::registerCoordinationDecisions() {
    // Multiple simultaneous limits decision (FR-FEP-05)
    FEPDecisionPoint multi_limit;
    multi_limit.decision_id = "FEP_MULTIPLE_LIMITS";
    multi_limit.description = "Multiple simultaneous envelope limit handling with priority";
    multi_limit.source_location = "standard_fep.cpp:coordinateWithOtherProtections";
    multi_limit.conditions = {
        "speed_protection_active",
        "aoa_protection_active",
        "bank_protection_active",
        "pitch_protection_active"
    };
    multi_limit.num_conditions = 4;
    multi_limit.requires_independence = true;
    multi_limit.protection_type = "COORDINATION";

    decision_points_[multi_limit.decision_id] = multi_limit;
    dal_a_critical_decisions_.push_back(multi_limit.decision_id);

    // Protection priority resolution
    FEPDecisionPoint priority_resolution;
    priority_resolution.decision_id = "FEP_PRIORITY_RESOLUTION";
    priority_resolution.description = "Protection system priority resolution for conflicting commands";
    priority_resolution.source_location = "standard_fep.cpp:hasProtectionPriority";
    priority_resolution.conditions = {
        "other_protection_active",
        "fep_protection_active",
        "fep_priority > other_priority",
        "fep_activation_time <= other_activation_time"
    };
    priority_resolution.num_conditions = 4;
    priority_resolution.requires_independence = true;
    priority_resolution.protection_type = "COORDINATION";

    decision_points_[priority_resolution.decision_id] = priority_resolution;

    // Command coordination to prevent conflicting outputs (SR-FEP-05)
    FEPDecisionPoint command_coordination;
    command_coordination.decision_id = "FEP_COMMAND_COORDINATION";
    command_coordination.description = "Ensures no false protection activations causing loss of control";
    command_coordination.source_location = "standard_fep.cpp:coordinateWithOtherProtections";
    command_coordination.conditions = {
        "protection_commands_generated",
        "commands_within_limits",
        "no_conflicting_commands"
    };
    command_coordination.num_conditions = 3;
    command_coordination.requires_independence = true;
    command_coordination.protection_type = "COORDINATION";

    decision_points_[command_coordination.decision_id] = command_coordination;
    dal_a_critical_decisions_.push_back(command_coordination.decision_id);
}

StatusCode FEPMCDCCoverageReporter::startCoverageCollection(const std::string& test_suite_name) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (collection_active_) {
        return StatusCode::ALREADY_ACTIVE;
    }

    current_test_suite_ = test_suite_name;
    collection_start_time_ = std::chrono::steady_clock::now();
    collection_active_ = true;

    // Clear previous test data
    test_cases_by_decision_.clear();
    coverage_by_decision_.clear();
    total_test_cases_executed_ = 0;
    decisions_fully_covered_ = 0;
    stats_valid_ = false;

    // Start tool adapter collection
    return tool_adapter_->startCollection(test_suite_name);
}

StatusCode FEPMCDCCoverageReporter::recordTestCase(const FEPMCDCTestCase& test_case) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!collection_active_) {
        return StatusCode::NOT_ACTIVE;
    }

    // Validate test case
    if (!validateTestCase(test_case)) {
        return StatusCode::INVALID_PARAMETER;
    }

    // Record the test case
    test_cases_by_decision_[test_case.decision_id].push_back(test_case);
    total_test_cases_executed_++;
    stats_valid_ = false;

    return StatusCode::OK;
}

StatusCode FEPMCDCCoverageReporter::stopCoverageCollection() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!collection_active_) {
        return StatusCode::NOT_ACTIVE;
    }

    // Stop tool adapter collection
    StatusCode status = tool_adapter_->stopCollection();
    if (status != StatusCode::OK) {
        return status;
    }

    // Calculate coverage for all decisions
    for (const auto& [decision_id, decision] : decision_points_) {
        coverage_by_decision_[decision_id] = calculateCoverage(decision_id);

        if (coverage_by_decision_[decision_id].meets_dal_a_requirement) {
            decisions_fully_covered_++;
        }
    }

    collection_active_ = false;
    stats_valid_ = false;
    return StatusCode::OK;
}

FEPDecisionCoverage FEPMCDCCoverageReporter::getDecisionCoverage(const std::string& decision_id) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = coverage_by_decision_.find(decision_id);
    if (it != coverage_by_decision_.end()) {
        return it->second;
    }

    // Return empty coverage if not found
    return FEPDecisionCoverage();
}

double FEPMCDCCoverageReporter::getOverallCoverage() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (total_decisions_ == 0) {
        return 0.0;
    }

    double total_coverage = 0.0;
    for (const auto& [id, coverage] : coverage_by_decision_) {
        total_coverage += coverage.coverage_percentage;
    }

    return total_coverage / total_decisions_;
}

FEPMCDCStatistics FEPMCDCCoverageReporter::getOverallStatistics() const {
    std::lock_guard<std::mutex> lock(stats_mutex_);

    if (!stats_valid_) {
        calculateStatistics();
    }

    return cached_stats_;
}

void FEPMCDCCoverageReporter::calculateStatistics() const {
    cached_stats_ = FEPMCDCStatistics();

    cached_stats_.total_decisions = total_decisions_;
    cached_stats_.covered_decisions = decisions_fully_covered_;
    cached_stats_.total_conditions = total_conditions_;
    cached_stats_.total_test_cases_executed = total_test_cases_executed_;

    size_t independent_shown = 0;
    size_t timing_compliant = 0;
    size_t timing_noncompliant = 0;

    for (const auto& [decision_id, coverage] : coverage_by_decision_) {
        // Count independent conditions
        for (const auto& [idx, shown] : coverage.condition_independence_shown) {
            if (shown) {
                independent_shown++;
            }
        }

        // Count by protection type
        const std::string& ptype = coverage.decision.protection_type;
        cached_stats_.coverage_by_protection_type[ptype] += coverage.coverage_percentage;
        cached_stats_.decisions_by_protection_type[ptype]++;

        // Count timing compliance from test cases
        for (const auto& test_case : coverage.test_cases) {
            if (test_case.timing_compliant) {
                timing_compliant++;
            } else {
                timing_noncompliant++;
            }
        }
    }

    cached_stats_.independent_conditions_shown = independent_shown;
    cached_stats_.timing_compliant_tests = timing_compliant;
    cached_stats_.timing_noncompliant_tests = timing_noncompliant;

    if (timing_compliant + timing_noncompliant > 0) {
        cached_stats_.timing_compliance_percentage =
            (static_cast<double>(timing_compliant) / (timing_compliant + timing_noncompliant)) * 100.0;
    }

    // Calculate average coverage by protection type
    for (auto& [ptype, coverage] : cached_stats_.coverage_by_protection_type) {
        if (cached_stats_.decisions_by_protection_type[ptype] > 0) {
            coverage /= cached_stats_.decisions_by_protection_type[ptype];
        }
    }

    cached_stats_.overall_coverage_percentage = getOverallCoverage();

    if (total_decisions_ > 0) {
        cached_stats_.decision_coverage_percentage =
            (static_cast<double>(decisions_fully_covered_) / total_decisions_) * 100.0;
    }

    if (total_conditions_ > 0) {
        cached_stats_.condition_coverage_percentage =
            (static_cast<double>(independent_shown) / total_conditions_) * 100.0;
    }

    // Calculate required test cases (n+1 for each decision)
    cached_stats_.total_test_cases_required = 0;
    for (const auto& [id, decision] : decision_points_) {
        cached_stats_.total_test_cases_required += decision.num_conditions + 1;
    }

    stats_valid_ = true;
    last_stats_update_ = std::chrono::steady_clock::now();
}

bool FEPMCDCCoverageReporter::meetsDALARequirement() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    // For DAL A, all critical decisions must have 100% MC/DC coverage
    for (const auto& decision_id : dal_a_critical_decisions_) {
        auto it = coverage_by_decision_.find(decision_id);
        if (it == coverage_by_decision_.end() || !it->second.meets_dal_a_requirement) {
            return false;
        }
    }

    return true;
}

StatusCode FEPMCDCCoverageReporter::generateDO178CReport(const std::string& output_path) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::ofstream report(output_path);
    if (!report.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    report << "DO-178C MC/DC Coverage Report: Flight Envelope Protection System\n";
    report << "==================================================================\n\n";

    report << "Test Suite: " << current_test_suite_ << "\n";
    report << "Date: " << getCurrentDateTimeString() << "\n";
    report << "DAL: A (Catastrophic Failure Condition)\n\n";

    report << "Requirements Addressed:\n";
    report << "  SR-FEP-02: DO-178C MC/DC coverage for all protective logic\n";
    report << "  VR-FEP-07: All protective paths tested\n";
    report << "  CR-SW-01: DAL A MC/DC structural coverage\n\n";

    report << "Overall Statistics:\n";
    report << std::string(50, '-') << "\n";
    report << "Total Decisions: " << total_decisions_ << "\n";
    report << "Total Conditions: " << total_conditions_ << "\n";
    report << "Total Test Cases Executed: " << total_test_cases_executed_ << "\n";
    report << "Decisions Fully Covered: " << decisions_fully_covered_ << "\n";
    report << "Overall MC/DC Coverage: " << std::fixed << std::setprecision(2)
           << getOverallCoverage() << "%\n";
    report << "Meets DAL A Requirement: " << (meetsDALARequirement() ? "YES" : "NO") << "\n\n";

    // Coverage by protection type
    auto stats = getOverallStatistics();
    report << "Coverage by Protection Type:\n";
    report << std::string(50, '-') << "\n";
    for (const auto& [ptype, coverage] : stats.coverage_by_protection_type) {
        report << "  " << ptype << ": " << std::fixed << std::setprecision(2)
               << coverage << "% (" << stats.decisions_by_protection_type.at(ptype)
               << " decisions)\n";
    }
    report << "\n";

    // Timing compliance
    report << "Timing Compliance (200ms Requirement):\n";
    report << std::string(50, '-') << "\n";
    report << "Compliant Tests: " << stats.timing_compliant_tests << "\n";
    report << "Non-compliant Tests: " << stats.timing_noncompliant_tests << "\n";
    report << "Compliance Rate: " << std::fixed << std::setprecision(2)
           << stats.timing_compliance_percentage << "%\n\n";

    // Report for each decision
    report << "Decision Coverage Details:\n";
    report << std::string(70, '=') << "\n\n";

    for (const auto& [decision_id, coverage] : coverage_by_decision_) {
        report << "Decision: " << decision_id << "\n";
        report << "Description: " << coverage.decision.description << "\n";
        report << "Location: " << coverage.decision.source_location << "\n";
        report << "Protection Type: " << coverage.decision.protection_type << "\n";
        report << "Conditions (" << coverage.decision.num_conditions << "):\n";

        for (size_t i = 0; i < coverage.decision.conditions.size(); ++i) {
            report << "  C" << (i + 1) << ": " << coverage.decision.conditions[i] << "\n";
        }

        report << "\nCoverage Statistics:\n";
        report << "  Total Combinations: " << coverage.total_combinations << "\n";
        report << "  Covered Combinations: " << coverage.covered_combinations << "\n";
        report << "  MC/DC Pairs Required: " << coverage.mcdc_pairs_required << "\n";
        report << "  MC/DC Pairs Covered: " << coverage.mcdc_pairs_covered << "\n";
        report << "  Coverage Percentage: " << std::fixed << std::setprecision(2)
               << coverage.coverage_percentage << "%\n";
        report << "  Meets DAL A (100%): " << (coverage.meets_dal_a_requirement ? "YES" : "NO") << "\n";

        // Condition independence status
        report << "\nCondition Independence:\n";
        for (const auto& [idx, shown] : coverage.condition_independence_shown) {
            report << "  C" << (idx + 1) << ": " << (shown ? "SHOWN" : "NOT SHOWN") << "\n";
        }

        // Generate truth table
        report << "\nTruth Table:\n";
        report << generateTruthTable(coverage.decision);

        report << "\n" << std::string(70, '-') << "\n\n";
    }

    // Critical decisions summary
    report << "DAL A Critical Decisions Summary:\n";
    report << std::string(50, '-') << "\n";
    for (const auto& critical_id : dal_a_critical_decisions_) {
        auto it = coverage_by_decision_.find(critical_id);
        if (it != coverage_by_decision_.end()) {
            report << critical_id << ": "
                   << (it->second.meets_dal_a_requirement ? "PASS" : "FAIL")
                   << " (" << std::fixed << std::setprecision(1)
                   << it->second.coverage_percentage << "%)\n";
        } else {
            report << critical_id << ": NOT TESTED\n";
        }
    }
    report << "\n";

    // Missing test cases
    auto missing_cases = identifyMissingTestCases();
    if (!missing_cases.empty()) {
        report << "\nMissing Test Cases for Full Coverage:\n";
        report << std::string(50, '-') << "\n";
        for (const auto& missing : missing_cases) {
            report << "  " << missing << "\n";
        }
    }

    report << "\n" << std::string(70, '=') << "\n";
    report << "End of DO-178C MC/DC Coverage Report\n";

    report.close();
    return StatusCode::OK;
}

StatusCode FEPMCDCCoverageReporter::exportCertificationEvidence(const std::string& export_dir) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    // Export MC/DC coverage data in certification-ready format
    std::string coverage_file = export_dir + "/fep_mcdc_coverage.xml";
    std::string analysis_file = export_dir + "/fep_mcdc_analysis.txt";
    std::string matrix_file = export_dir + "/fep_mcdc_test_matrix.csv";
    std::string evidence_file = export_dir + "/fep_mcdc_evidence.json";

    // Generate XML format for certification tools
    std::ofstream xml_out(coverage_file);
    if (!xml_out.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    xml_out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    xml_out << "<MCDCCoverageReport>\n";
    xml_out << "  <System>FlightEnvelopeProtection</System>\n";
    xml_out << "  <Component>FEP</Component>\n";
    xml_out << "  <DAL>A</DAL>\n";
    xml_out << "  <TestSuite>" << current_test_suite_ << "</TestSuite>\n";
    xml_out << "  <GenerationDate>" << getCurrentDateTimeString() << "</GenerationDate>\n";
    xml_out << "  <OverallCoverage>" << std::fixed << std::setprecision(2)
            << getOverallCoverage() << "</OverallCoverage>\n";
    xml_out << "  <MeetsDALARequirement>" << (meetsDALARequirement() ? "true" : "false")
            << "</MeetsDALARequirement>\n\n";

    xml_out << "  <RequirementsTraced>\n";
    xml_out << "    <Requirement id=\"SR-FEP-02\">DO-178C MC/DC coverage for protective logic</Requirement>\n";
    xml_out << "    <Requirement id=\"VR-FEP-07\">All protective paths tested</Requirement>\n";
    xml_out << "    <Requirement id=\"CR-SW-01\">DAL A MC/DC structural coverage</Requirement>\n";
    xml_out << "    <Requirement id=\"PR-FEP-01\">200ms intervention timing</Requirement>\n";
    xml_out << "    <Requirement id=\"PR-FEP-06\">5 second recovery timing</Requirement>\n";
    xml_out << "  </RequirementsTraced>\n\n";

    xml_out << "  <Decisions>\n";
    for (const auto& [decision_id, coverage] : coverage_by_decision_) {
        xml_out << "    <Decision id=\"" << decision_id << "\">\n";
        xml_out << "      <Description>" << coverage.decision.description << "</Description>\n";
        xml_out << "      <SourceLocation>" << coverage.decision.source_location << "</SourceLocation>\n";
        xml_out << "      <ProtectionType>" << coverage.decision.protection_type << "</ProtectionType>\n";
        xml_out << "      <NumConditions>" << coverage.decision.num_conditions << "</NumConditions>\n";
        xml_out << "      <Coverage>" << std::fixed << std::setprecision(2)
                << coverage.coverage_percentage << "</Coverage>\n";
        xml_out << "      <TestCasesExecuted>" << coverage.test_cases.size() << "</TestCasesExecuted>\n";
        xml_out << "      <MeetsDALARequirement>" << (coverage.meets_dal_a_requirement ? "true" : "false")
                << "</MeetsDALARequirement>\n";
        xml_out << "      <IsCritical>"
                << (std::find(dal_a_critical_decisions_.begin(), dal_a_critical_decisions_.end(), decision_id)
                    != dal_a_critical_decisions_.end() ? "true" : "false")
                << "</IsCritical>\n";

        xml_out << "      <Conditions>\n";
        for (size_t i = 0; i < coverage.decision.conditions.size(); ++i) {
            auto ind_it = coverage.condition_independence_shown.find(i);
            bool shown = (ind_it != coverage.condition_independence_shown.end()) && ind_it->second;
            xml_out << "        <Condition index=\"" << i << "\" independence=\""
                    << (shown ? "shown" : "not_shown") << "\">"
                    << coverage.decision.conditions[i] << "</Condition>\n";
        }
        xml_out << "      </Conditions>\n";

        xml_out << "    </Decision>\n";
    }
    xml_out << "  </Decisions>\n";

    xml_out << "</MCDCCoverageReport>\n";
    xml_out.close();

    // Export detailed analysis
    std::ofstream analysis_out(analysis_file);
    if (!analysis_out.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    analysis_out << getDetailedMCDCAnalysis();
    analysis_out.close();

    // Export test case matrix as CSV
    std::ofstream matrix_out(matrix_file);
    if (!matrix_out.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    matrix_out << "Decision ID,Test ID,";
    size_t max_conditions = 0;
    for (const auto& [id, decision] : decision_points_) {
        max_conditions = std::max(max_conditions, decision.num_conditions);
    }
    for (size_t i = 0; i < max_conditions; ++i) {
        matrix_out << "C" << (i + 1) << ",";
    }
    matrix_out << "Decision Outcome,Response Time (ms),Timing Compliant,Pass/Fail\n";

    for (const auto& [decision_id, coverage] : coverage_by_decision_) {
        for (const auto& test_case : coverage.test_cases) {
            matrix_out << decision_id << "," << test_case.test_id << ",";
            for (size_t i = 0; i < max_conditions; ++i) {
                if (i < test_case.condition_values.size()) {
                    matrix_out << (test_case.condition_values[i] ? "T" : "F");
                }
                matrix_out << ",";
            }
            matrix_out << (test_case.decision_outcome ? "T" : "F") << ","
                       << std::fixed << std::setprecision(2) << test_case.response_time_ms << ","
                       << (test_case.timing_compliant ? "Y" : "N") << ","
                       << (test_case.passed ? "PASS" : "FAIL") << "\n";
        }
    }
    matrix_out.close();

    // Export JSON evidence file
    std::ofstream json_out(evidence_file);
    if (!json_out.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    json_out << "{\n";
    json_out << "  \"system\": \"FlightEnvelopeProtection\",\n";
    json_out << "  \"dal\": \"A\",\n";
    json_out << "  \"test_suite\": \"" << current_test_suite_ << "\",\n";
    json_out << "  \"generation_date\": \"" << getCurrentDateTimeString() << "\",\n";
    json_out << "  \"overall_coverage\": " << std::fixed << std::setprecision(2)
             << getOverallCoverage() << ",\n";
    json_out << "  \"meets_dal_a_requirement\": " << (meetsDALARequirement() ? "true" : "false") << ",\n";
    json_out << "  \"total_decisions\": " << total_decisions_ << ",\n";
    json_out << "  \"decisions_fully_covered\": " << decisions_fully_covered_ << ",\n";
    json_out << "  \"total_test_cases\": " << total_test_cases_executed_ << ",\n";

    auto stats = getOverallStatistics();
    json_out << "  \"timing_compliance\": {\n";
    json_out << "    \"compliant_tests\": " << stats.timing_compliant_tests << ",\n";
    json_out << "    \"noncompliant_tests\": " << stats.timing_noncompliant_tests << ",\n";
    json_out << "    \"compliance_percentage\": " << std::fixed << std::setprecision(2)
             << stats.timing_compliance_percentage << "\n";
    json_out << "  },\n";

    json_out << "  \"critical_decisions\": [\n";
    for (size_t i = 0; i < dal_a_critical_decisions_.size(); ++i) {
        const auto& critical_id = dal_a_critical_decisions_[i];
        auto it = coverage_by_decision_.find(critical_id);
        json_out << "    {\n";
        json_out << "      \"id\": \"" << critical_id << "\",\n";
        if (it != coverage_by_decision_.end()) {
            json_out << "      \"coverage\": " << std::fixed << std::setprecision(2)
                     << it->second.coverage_percentage << ",\n";
            json_out << "      \"meets_requirement\": " << (it->second.meets_dal_a_requirement ? "true" : "false") << "\n";
        } else {
            json_out << "      \"coverage\": 0.0,\n";
            json_out << "      \"meets_requirement\": false\n";
        }
        json_out << "    }" << (i < dal_a_critical_decisions_.size() - 1 ? "," : "") << "\n";
    }
    json_out << "  ]\n";
    json_out << "}\n";
    json_out.close();

    return StatusCode::OK;
}

std::vector<std::string> FEPMCDCCoverageReporter::identifyMissingTestCases() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    std::vector<std::string> missing_cases;

    for (const auto& [decision_id, coverage] : coverage_by_decision_) {
        if (!coverage.meets_dal_a_requirement) {
            // Analyze which condition combinations are missing
            size_t total_combinations = 1 << coverage.decision.num_conditions;
            std::vector<bool> tested_combinations(total_combinations, false);

            // Mark tested combinations
            for (const auto& test_case : coverage.test_cases) {
                size_t index = 0;
                for (size_t i = 0; i < test_case.condition_values.size(); ++i) {
                    if (test_case.condition_values[i]) {
                        index |= (1 << i);
                    }
                }
                tested_combinations[index] = true;
            }

            // Check for missing independence pairs
            for (size_t cond = 0; cond < coverage.decision.num_conditions; ++cond) {
                auto ind_it = coverage.condition_independence_shown.find(cond);
                if (ind_it == coverage.condition_independence_shown.end() || !ind_it->second) {
                    std::stringstream ss;
                    ss << decision_id << ": Need independence pair for C" << (cond + 1)
                       << " (" << coverage.decision.conditions[cond] << ")";
                    missing_cases.push_back(ss.str());
                }
            }
        }
    }

    return missing_cases;
}

bool FEPMCDCCoverageReporter::verifyConditionIndependence(const std::string& decision_id) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = coverage_by_decision_.find(decision_id);
    if (it == coverage_by_decision_.end()) {
        return false;
    }

    const auto& coverage = it->second;
    const auto& test_cases = coverage.test_cases;

    // For each condition, verify it independently affects the outcome
    for (size_t i = 0; i < coverage.decision.num_conditions; ++i) {
        if (!checkConditionIndependence(test_cases, i)) {
            return false;
        }
    }

    return true;
}

std::string FEPMCDCCoverageReporter::getDetailedMCDCAnalysis() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    std::stringstream analysis;

    analysis << "Detailed MC/DC Analysis for Flight Envelope Protection\n";
    analysis << "=======================================================\n\n";

    analysis << "This analysis demonstrates compliance with:\n";
    analysis << "  SR-FEP-02: DO-178C MC/DC coverage for all protective logic\n";
    analysis << "  VR-FEP-07: All protective paths shall be tested\n";
    analysis << "  PR-FEP-01: 200ms intervention timing requirement\n\n";

    for (const auto& [decision_id, coverage] : coverage_by_decision_) {
        analysis << "Decision: " << decision_id << "\n";
        analysis << "Protection Type: " << coverage.decision.protection_type << "\n";
        analysis << "MC/DC Coverage: " << std::fixed << std::setprecision(2)
                 << coverage.coverage_percentage << "%\n";

        // Analyze condition independence
        bool all_independent = verifyConditionIndependence(decision_id);
        analysis << "Condition Independence Verified: " << (all_independent ? "YES" : "NO") << "\n";

        if (!all_independent) {
            analysis << "WARNING: Not all conditions show independence. ";
            analysis << "Additional test cases required.\n";
        }

        // Analyze test efficiency
        size_t min_tests = coverage.decision.num_conditions + 1;
        size_t actual_tests = coverage.test_cases.size();
        double efficiency = (min_tests > 0) ? (static_cast<double>(min_tests) / actual_tests * 100.0) : 0.0;

        analysis << "Test Efficiency: " << std::fixed << std::setprecision(1)
                 << efficiency << "% (";
        analysis << actual_tests << " tests executed, " << min_tests << " minimum required)\n";

        // Timing analysis
        size_t timing_pass = 0;
        double max_response = 0.0;
        double avg_response = 0.0;
        for (const auto& test_case : coverage.test_cases) {
            if (test_case.timing_compliant) {
                timing_pass++;
            }
            max_response = std::max(max_response, test_case.response_time_ms);
            avg_response += test_case.response_time_ms;
        }
        if (!coverage.test_cases.empty()) {
            avg_response /= coverage.test_cases.size();
        }

        analysis << "Timing Compliance: " << timing_pass << "/" << coverage.test_cases.size()
                 << " (" << std::fixed << std::setprecision(1)
                 << (coverage.test_cases.empty() ? 0.0 : (static_cast<double>(timing_pass) / coverage.test_cases.size() * 100.0))
                 << "%)\n";
        analysis << "Response Time: avg=" << std::fixed << std::setprecision(2) << avg_response
                 << "ms, max=" << max_response << "ms\n";

        analysis << "\n";
    }

    // Critical decisions analysis
    analysis << "\nCritical Decisions (DAL A Requirements):\n";
    analysis << std::string(50, '-') << "\n";

    for (const auto& critical_id : dal_a_critical_decisions_) {
        auto it = coverage_by_decision_.find(critical_id);
        if (it != coverage_by_decision_.end()) {
            analysis << critical_id << ": "
                     << (it->second.meets_dal_a_requirement ? "PASS" : "FAIL")
                     << " (" << std::fixed << std::setprecision(1)
                     << it->second.coverage_percentage << "%)\n";
        } else {
            analysis << critical_id << ": NOT TESTED\n";
        }
    }

    return analysis.str();
}

std::vector<std::string> FEPMCDCCoverageReporter::getUncoveredDecisions() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    std::vector<std::string> uncovered;

    for (const auto& [decision_id, coverage] : coverage_by_decision_) {
        if (!coverage.meets_dal_a_requirement) {
            uncovered.push_back(decision_id);
        }
    }

    return uncovered;
}

std::vector<std::string> FEPMCDCCoverageReporter::getMissingTestCases(const std::string& decision_id) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    std::vector<std::string> missing;

    auto it = coverage_by_decision_.find(decision_id);
    if (it == coverage_by_decision_.end()) {
        missing.push_back("Decision not found: " + decision_id);
        return missing;
    }

    const auto& coverage = it->second;

    // Identify missing independence pairs
    for (size_t i = 0; i < coverage.decision.num_conditions; ++i) {
        auto ind_it = coverage.condition_independence_shown.find(i);
        if (ind_it == coverage.condition_independence_shown.end() || !ind_it->second) {
            std::stringstream ss;
            ss << "Independence pair for C" << (i + 1) << ": " << coverage.decision.conditions[i];
            missing.push_back(ss.str());
        }
    }

    return missing;
}

bool FEPMCDCCoverageReporter::validateMCDCRequirements(double min_coverage) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& [decision_id, coverage] : coverage_by_decision_) {
        if (coverage.coverage_percentage < min_coverage) {
            return false;
        }
    }

    return true;
}

void FEPMCDCCoverageReporter::clearCoverageData() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    test_cases_by_decision_.clear();
    coverage_by_decision_.clear();
    total_test_cases_executed_ = 0;
    decisions_fully_covered_ = 0;
    stats_valid_ = false;
}

bool FEPMCDCCoverageReporter::generateTestCaseMatrix(
    const std::string& decision_id,
    const std::string& filename) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = coverage_by_decision_.find(decision_id);
    if (it == coverage_by_decision_.end()) {
        return false;
    }

    std::ofstream out(filename);
    if (!out.is_open()) {
        return false;
    }

    const auto& coverage = it->second;

    out << "MC/DC Test Case Matrix for: " << decision_id << "\n";
    out << "Description: " << coverage.decision.description << "\n\n";

    // Header
    out << "Test ID,";
    for (size_t i = 0; i < coverage.decision.num_conditions; ++i) {
        out << "C" << (i + 1) << ",";
    }
    out << "Outcome,Response(ms),Timing OK,Pass\n";

    // Test cases
    for (const auto& test_case : coverage.test_cases) {
        out << test_case.test_id << ",";
        for (bool val : test_case.condition_values) {
            out << (val ? "T" : "F") << ",";
        }
        out << (test_case.decision_outcome ? "T" : "F") << ","
            << std::fixed << std::setprecision(2) << test_case.response_time_ms << ","
            << (test_case.timing_compliant ? "Y" : "N") << ","
            << (test_case.passed ? "PASS" : "FAIL") << "\n";
    }

    out.close();
    return true;
}

StatusCode FEPMCDCCoverageReporter::generateTimingComplianceReport(const std::string& output_path) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::ofstream report(output_path);
    if (!report.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    report << "FEP Timing Compliance Report (PR-FEP-01: 200ms Requirement)\n";
    report << "=============================================================\n\n";

    report << "Date: " << getCurrentDateTimeString() << "\n";
    report << "Test Suite: " << current_test_suite_ << "\n\n";

    auto stats = getOverallStatistics();

    report << "Overall Timing Compliance:\n";
    report << std::string(40, '-') << "\n";
    report << "Compliant Tests: " << stats.timing_compliant_tests << "\n";
    report << "Non-compliant Tests: " << stats.timing_noncompliant_tests << "\n";
    report << "Compliance Rate: " << std::fixed << std::setprecision(2)
           << stats.timing_compliance_percentage << "%\n\n";

    report << "Per-Decision Timing Analysis:\n";
    report << std::string(60, '-') << "\n\n";

    for (const auto& [decision_id, coverage] : coverage_by_decision_) {
        if (coverage.decision.protection_type == "TIMING" ||
            coverage.test_cases.empty()) {
            continue;
        }

        double min_time = std::numeric_limits<double>::max();
        double max_time = 0.0;
        double avg_time = 0.0;
        size_t compliant = 0;

        for (const auto& tc : coverage.test_cases) {
            min_time = std::min(min_time, tc.response_time_ms);
            max_time = std::max(max_time, tc.response_time_ms);
            avg_time += tc.response_time_ms;
            if (tc.timing_compliant) {
                compliant++;
            }
        }
        avg_time /= coverage.test_cases.size();

        report << "Decision: " << decision_id << "\n";
        report << "  Tests: " << coverage.test_cases.size() << "\n";
        report << "  Compliant: " << compliant << " ("
               << std::fixed << std::setprecision(1)
               << (static_cast<double>(compliant) / coverage.test_cases.size() * 100.0) << "%)\n";
        report << "  Response Time: min=" << std::fixed << std::setprecision(2) << min_time
               << "ms, avg=" << avg_time << "ms, max=" << max_time << "ms\n";
        if (max_time >= 200.0) {
            report << "  WARNING: Maximum response time exceeds 200ms requirement!\n";
        }
        report << "\n";
    }

    report.close();
    return StatusCode::OK;
}

FEPDecisionCoverage FEPMCDCCoverageReporter::calculateCoverage(const std::string& decision_id) const {
    FEPDecisionCoverage coverage;

    auto decision_it = decision_points_.find(decision_id);
    if (decision_it == decision_points_.end()) {
        return coverage;
    }

    coverage.decision = decision_it->second;
    coverage.total_combinations = 1 << coverage.decision.num_conditions;
    coverage.mcdc_pairs_required = coverage.decision.num_conditions + 1;

    auto test_cases_it = test_cases_by_decision_.find(decision_id);
    if (test_cases_it != test_cases_by_decision_.end()) {
        coverage.test_cases = test_cases_it->second;

        // Count unique combinations tested
        std::set<std::vector<bool>> unique_combinations;
        for (const auto& test_case : coverage.test_cases) {
            unique_combinations.insert(test_case.condition_values);
        }
        coverage.covered_combinations = unique_combinations.size();

        // Count MC/DC pairs covered and check independence for each condition
        coverage.mcdc_pairs_covered = 0;
        for (size_t i = 0; i < coverage.decision.num_conditions; ++i) {
            bool independent = checkConditionIndependence(coverage.test_cases, i);
            coverage.condition_independence_shown[i] = independent;
            if (independent) {
                coverage.mcdc_pairs_covered++;
            }
        }

        // Calculate coverage percentage
        if (coverage.decision.num_conditions > 0) {
            coverage.coverage_percentage =
                (static_cast<double>(coverage.mcdc_pairs_covered) / coverage.decision.num_conditions) * 100.0;
        } else {
            coverage.coverage_percentage = 0.0;
        }

        coverage.meets_dal_a_requirement = (coverage.coverage_percentage >= 100.0);
    } else {
        coverage.covered_combinations = 0;
        coverage.mcdc_pairs_covered = 0;
        coverage.coverage_percentage = 0.0;
        coverage.meets_dal_a_requirement = false;
    }

    return coverage;
}

bool FEPMCDCCoverageReporter::checkConditionIndependence(
    const std::vector<FEPMCDCTestCase>& test_cases,
    size_t condition_index) const {

    // Find test case pairs where only the specified condition changes
    for (size_t i = 0; i < test_cases.size(); ++i) {
        for (size_t j = i + 1; j < test_cases.size(); ++j) {
            const auto& case1 = test_cases[i];
            const auto& case2 = test_cases[j];

            // Check if only the target condition differs
            bool only_target_differs = true;
            bool target_differs = false;

            for (size_t k = 0; k < case1.condition_values.size(); ++k) {
                if (k == condition_index) {
                    if (case1.condition_values[k] != case2.condition_values[k]) {
                        target_differs = true;
                    }
                } else {
                    if (case1.condition_values[k] != case2.condition_values[k]) {
                        only_target_differs = false;
                        break;
                    }
                }
            }

            // If only target condition differs and outcome changes, independence is shown
            if (only_target_differs && target_differs &&
                case1.decision_outcome != case2.decision_outcome) {
                return true;
            }
        }
    }

    return false;
}

std::string FEPMCDCCoverageReporter::generateTruthTable(const FEPDecisionPoint& decision) const {
    std::stringstream table;

    // Header
    table << "  ";
    for (size_t i = 0; i < decision.num_conditions; ++i) {
        table << "C" << (i + 1) << " ";
    }
    table << "| D\n";
    table << "  " << std::string(decision.num_conditions * 3 + 3, '-') << "\n";

    auto test_cases_it = test_cases_by_decision_.find(decision.decision_id);
    if (test_cases_it != test_cases_by_decision_.end()) {
        // Sort test cases for consistent output
        std::vector<FEPMCDCTestCase> sorted_cases = test_cases_it->second;
        std::sort(sorted_cases.begin(), sorted_cases.end(),
            [](const FEPMCDCTestCase& a, const FEPMCDCTestCase& b) {
                return a.test_id < b.test_id;
            });

        for (const auto& test_case : sorted_cases) {
            table << "  ";
            for (bool condition : test_case.condition_values) {
                table << (condition ? "T" : "F") << "  ";
            }
            table << "| " << (test_case.decision_outcome ? "T" : "F") << "\n";
        }
    }

    return table.str();
}

bool FEPMCDCCoverageReporter::validateTestCase(const FEPMCDCTestCase& test_case) const {
    // Check if decision ID exists
    auto it = decision_points_.find(test_case.decision_id);
    if (it == decision_points_.end()) {
        return false;
    }

    // Check if condition values match expected count
    if (test_case.condition_values.size() != it->second.num_conditions) {
        return false;
    }

    return true;
}

std::vector<std::vector<bool>> FEPMCDCCoverageReporter::generateMCDCTestRequirements(
    size_t num_conditions) const {

    std::vector<std::vector<bool>> requirements;

    // Generate minimum n+1 test cases for MC/DC coverage
    // Start with all false, then flip each condition independently
    std::vector<bool> base_case(num_conditions, false);
    requirements.push_back(base_case);

    for (size_t i = 0; i < num_conditions; ++i) {
        std::vector<bool> test_case = base_case;
        test_case[i] = true;
        requirements.push_back(test_case);
    }

    return requirements;
}

bool FEPMCDCCoverageReporter::showsIndependence(
    const FEPMCDCTestCase& test1,
    const FEPMCDCTestCase& test2,
    size_t condition_index) const {

    if (test1.condition_values.size() != test2.condition_values.size()) {
        return false;
    }

    // Check that only the specified condition differs
    bool target_differs = false;
    for (size_t i = 0; i < test1.condition_values.size(); ++i) {
        if (test1.condition_values[i] != test2.condition_values[i]) {
            if (i == condition_index) {
                target_differs = true;
            } else {
                return false; // Other condition differs
            }
        }
    }

    // Check that outcome differs
    return target_differs && (test1.decision_outcome != test2.decision_outcome);
}

std::map<size_t, std::pair<std::string, std::string>> FEPMCDCCoverageReporter::findMCDCPairs(
    const std::vector<FEPMCDCTestCase>& tests) const {

    std::map<size_t, std::pair<std::string, std::string>> pairs;

    if (tests.empty()) {
        return pairs;
    }

    size_t num_conditions = tests[0].condition_values.size();

    for (size_t cond = 0; cond < num_conditions; ++cond) {
        for (size_t i = 0; i < tests.size(); ++i) {
            for (size_t j = i + 1; j < tests.size(); ++j) {
                if (showsIndependence(tests[i], tests[j], cond)) {
                    pairs[cond] = {tests[i].test_id, tests[j].test_id};
                    break;
                }
            }
            if (pairs.find(cond) != pairs.end()) {
                break;
            }
        }
    }

    return pairs;
}

std::string FEPMCDCCoverageReporter::formatTestCase(
    const FEPMCDCTestCase& test_case,
    const FEPDecisionPoint& coverage_point) const {

    std::stringstream ss;
    ss << "Test " << test_case.test_id << ": [";
    for (size_t i = 0; i < test_case.condition_values.size(); ++i) {
        ss << (test_case.condition_values[i] ? "T" : "F");
        if (i < test_case.condition_values.size() - 1) {
            ss << ",";
        }
    }
    ss << "] -> " << (test_case.decision_outcome ? "T" : "F");
    ss << " (response: " << std::fixed << std::setprecision(2) << test_case.response_time_ms << "ms)";

    return ss.str();
}

std::string FEPMCDCCoverageReporter::getCurrentDateTimeString() const {
    auto now = std::chrono::system_clock::now();
    std::time_t now_time = std::chrono::system_clock::to_time_t(now);
    std::tm* now_tm = std::localtime(&now_time);

    std::stringstream ss;
    ss << std::put_time(now_tm, "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

std::unique_ptr<FEPMCDCCoverageReporter> createFEPMCDCReporter() {
    return std::make_unique<FEPMCDCCoverageReporter>();
}

} // namespace ap
