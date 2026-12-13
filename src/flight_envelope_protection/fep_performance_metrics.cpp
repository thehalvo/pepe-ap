#include "fep_performance_metrics.h"
#include "fep_safety_allocation.h"
#include "logger.h"
#include <algorithm>
#include <iomanip>
#include <sstream>
#include <fstream>
#include <cmath>
#include <numeric>

namespace ap {

FEPPerformanceMetricsCollector::FEPPerformanceMetricsCollector()
    : next_event_id_(1) {
    current_compliance_ = {};
    current_statistics_ = {};
}

StatusCode FEPPerformanceMetricsCollector::initialize() {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    engagement_events_.clear();
    event_order_.clear();
    next_event_id_ = 1;
    
    current_compliance_ = {
        true,  // dal_a_compliance
        true,  // timing_compliance
        true,  // functional_compliance
        true,  // redundancy_compliance
        true,  // test_coverage_compliance
        0.0,   // false_positive_rate
        0.0,   // false_negative_rate
        0,     // total_engagements
        0,     // false_positives
        0,     // false_negatives
        0,     // missed_protections
        std::chrono::steady_clock::now(),  // last_compliance_check
        ComplianceStatus::COMPLIANT        // overall_compliance_status
    };
    
    current_statistics_ = {
        0,     // total_engagements
        0,     // successful_engagements
        0,     // failed_engagements
        0.0,   // average_detection_time_ms
        0.0,   // average_override_time_ms
        0.0,   // average_recovery_time_ms
        0.0,   // max_detection_time_ms
        0.0,   // max_override_time_ms
        0.0,   // max_recovery_time_ms
        0.0,   // engagement_success_rate
        0.0,   // timing_compliance_rate
        0.0,   // accuracy_compliance_rate
        {},    // engagements_by_type
        {}     // violations_by_limit
    };
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "FEP Performance Metrics Collector initialized");
    return StatusCode::OK;
}

uint64_t FEPPerformanceMetricsCollector::startEngagementTracking(
    FEPEngagementType engagement_type,
    const AircraftState& state,
    const ControlCommands& original_commands) {
    
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    uint64_t event_id = generateEventId();
    auto now = std::chrono::steady_clock::now();
    
    FEPEngagementEvent event = {};
    event.event_id = event_id;
    event.engagement_type = engagement_type;
    event.phase = EngagementPhase::DETECTION;
    event.timestamp = now;
    event.aircraft_state_at_engagement = state;
    event.original_commands = original_commands;
    event.protected_commands = original_commands; // Initially same
    
    // Initialize timing metrics
    event.timing_metrics.detection_time = now;
    event.timing_metrics.warning_time = {};
    event.timing_metrics.override_time = {};
    event.timing_metrics.recovery_time = {};
    event.timing_metrics.detection_to_warning_ms = 0;
    event.timing_metrics.warning_to_override_ms = 0;
    event.timing_metrics.override_to_recovery_ms = 0;
    event.timing_metrics.total_engagement_time_ms = 0;
    event.timing_metrics.meets_200ms_requirement = true;
    event.timing_metrics.meets_timing_specifications = true;
    
    // Initialize other metrics
    event.violation_metrics = {};
    event.override_metrics = {};
    event.accuracy_metrics = {};
    event.accuracy_metrics.meets_accuracy_requirements = true;
    event.engagement_successful = false;
    event.engagement_description = "Engagement started";
    event.engagement_result = StatusCode::OK;
    
    engagement_events_[event_id] = event;
    event_order_.push_back(event_id);
    updateStatistics();
    
    // Maintain event limit
    if (event_order_.size() > MAX_STORED_EVENTS) {
        pruneOldEvents();
    }
    
    AP_LOG_DEBUG(Subsystem::ENVELOPE_PROTECTION,
        "Started FEP engagement tracking - Event ID: " + std::to_string(event_id) +
        ", Type: " + std::to_string(static_cast<int>(engagement_type)));
    
    return event_id;
}

StatusCode FEPPerformanceMetricsCollector::updateEngagementPhase(
    uint64_t event_id,
    EngagementPhase phase,
    const AircraftState& current_state) {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return updateEngagementPhaseUnlocked(event_id, phase, current_state);
}

StatusCode FEPPerformanceMetricsCollector::updateEngagementPhaseUnlocked(
    uint64_t event_id,
    EngagementPhase phase,
    const AircraftState& current_state) {
    
    auto it = engagement_events_.find(event_id);
    if (it == engagement_events_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    FEPEngagementEvent& event = it->second;
    auto now = std::chrono::steady_clock::now();
    
    event.phase = phase;
    
    // Update timing metrics based on phase
    switch (phase) {
        case EngagementPhase::WARNING:
            event.timing_metrics.warning_time = now;
            event.timing_metrics.detection_to_warning_ms = 
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    now - event.timing_metrics.detection_time).count();
            break;
            
        case EngagementPhase::OVERRIDE:
            event.timing_metrics.override_time = now;
            if (event.timing_metrics.warning_time.time_since_epoch().count() > 0) {
                event.timing_metrics.warning_to_override_ms = 
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        now - event.timing_metrics.warning_time).count();
            }
            break;
            
        case EngagementPhase::RECOVERY:
            event.timing_metrics.recovery_time = now;
            if (event.timing_metrics.override_time.time_since_epoch().count() > 0) {
                event.timing_metrics.override_to_recovery_ms = 
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        now - event.timing_metrics.override_time).count();
            }
            
            // Calculate total engagement time
            event.timing_metrics.total_engagement_time_ms = 
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    now - event.timing_metrics.detection_time).count();
            
            // Check timing compliance
            event.timing_metrics.meets_200ms_requirement = 
                event.timing_metrics.total_engagement_time_ms <= MAX_RESPONSE_TIME_MS;
            event.timing_metrics.meets_timing_specifications = 
                event.timing_metrics.meets_200ms_requirement;
            break;
            
        default:
            break;
    }
    
    AP_LOG_DEBUG(Subsystem::ENVELOPE_PROTECTION,
        "Updated engagement phase - Event ID: " + std::to_string(event_id) +
        ", Phase: " + std::to_string(static_cast<int>(phase)));
    
    return StatusCode::OK;
}

StatusCode FEPPerformanceMetricsCollector::recordLimitViolation(
    uint64_t event_id,
    LimitType limit_type,
    double violation_value,
    double limit_value) {
    
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    auto it = engagement_events_.find(event_id);
    if (it == engagement_events_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    FEPEngagementEvent& event = it->second;
    auto now = std::chrono::steady_clock::now();
    
    event.violation_metrics.limit_type = limit_type;
    event.violation_metrics.violation_magnitude = std::abs(violation_value - limit_value);
    event.violation_metrics.violation_percentage = 
        (violation_value / limit_value - 1.0) * 100.0;
    event.violation_metrics.violation_start = now;
    event.violation_metrics.limit_exceeded = (violation_value > limit_value);
    event.violation_metrics.max_violation_value = violation_value;
    event.violation_metrics.safety_margin_remaining = 
        std::max(0.0, limit_value - violation_value);
    
    AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
        "Limit violation recorded - Event ID: " + std::to_string(event_id) +
        ", Limit: " + std::to_string(static_cast<int>(limit_type)) +
        ", Violation: " + std::to_string(violation_value) +
        ", Limit: " + std::to_string(limit_value));
    
    return StatusCode::OK;
}

StatusCode FEPPerformanceMetricsCollector::recordControlOverride(
    uint64_t event_id,
    const ControlCommands& protected_commands) {
    
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    auto it = engagement_events_.find(event_id);
    if (it == engagement_events_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    FEPEngagementEvent& event = it->second;
    event.protected_commands = protected_commands;
    
    // Calculate override magnitudes
    event.override_metrics.original_elevator_command = event.original_commands.elevator;
    event.override_metrics.protected_elevator_command = protected_commands.elevator;
    event.override_metrics.original_aileron_command = event.original_commands.aileron;
    event.override_metrics.protected_aileron_command = protected_commands.aileron;
    event.override_metrics.original_rudder_command = event.original_commands.rudder;
    event.override_metrics.protected_rudder_command = protected_commands.rudder;
    
    event.override_metrics.elevator_override_magnitude = 
        std::abs(protected_commands.elevator - event.original_commands.elevator);
    event.override_metrics.aileron_override_magnitude = 
        std::abs(protected_commands.aileron - event.original_commands.aileron);
    event.override_metrics.rudder_override_magnitude = 
        std::abs(protected_commands.rudder - event.original_commands.rudder);
    
    event.override_metrics.total_override_authority = 
        event.override_metrics.elevator_override_magnitude +
        event.override_metrics.aileron_override_magnitude +
        event.override_metrics.rudder_override_magnitude;
    
    event.override_metrics.override_active = 
        event.override_metrics.total_override_authority > 0.001; // Small threshold
    
    if (event.override_metrics.override_active) {
        event.override_metrics.override_duration = 
            std::chrono::steady_clock::now() - event.timing_metrics.detection_time;
    }
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
        "Control override recorded - Event ID: " + std::to_string(event_id) +
        ", Total Override Authority: " + std::to_string(event.override_metrics.total_override_authority));
    
    return StatusCode::OK;
}

StatusCode FEPPerformanceMetricsCollector::recordAccuracyMetrics(
    uint64_t event_id,
    const AccuracyTrackingMetrics& accuracy_metrics) {
    
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    auto it = engagement_events_.find(event_id);
    if (it == engagement_events_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    FEPEngagementEvent& event = it->second;
    event.accuracy_metrics = accuracy_metrics;
    
    // Check if accuracy requirements are met
    event.accuracy_metrics.meets_accuracy_requirements = 
        (std::abs(accuracy_metrics.aoa_accuracy_error_degrees) <= MAX_AOA_ACCURACY_ERROR) &&
        (std::abs(accuracy_metrics.airspeed_accuracy_error_knots) <= MAX_AIRSPEED_ACCURACY_ERROR) &&
        (std::abs(accuracy_metrics.bank_angle_accuracy_error_degrees) <= MAX_BANK_ACCURACY_ERROR) &&
        (std::abs(accuracy_metrics.pitch_angle_accuracy_error_degrees) <= MAX_PITCH_ACCURACY_ERROR) &&
        (std::abs(accuracy_metrics.load_factor_accuracy_error_g) <= MAX_LOAD_FACTOR_ACCURACY_ERROR);
    
    if (!event.accuracy_metrics.meets_accuracy_requirements) {
        event.accuracy_metrics.accuracy_violations_count++;
    }
    
    AP_LOG_DEBUG(Subsystem::ENVELOPE_PROTECTION,
        "Accuracy metrics recorded - Event ID: " + std::to_string(event_id) +
        ", Meets Requirements: " + (event.accuracy_metrics.meets_accuracy_requirements ? "YES" : "NO"));
    
    return StatusCode::OK;
}

StatusCode FEPPerformanceMetricsCollector::completeEngagement(
    uint64_t event_id,
    bool successful,
    const std::string& description) {
    
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    auto it = engagement_events_.find(event_id);
    if (it == engagement_events_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    FEPEngagementEvent& event = it->second;
    event.engagement_successful = successful;
    event.engagement_description = description.empty() ? 
        (successful ? "Engagement completed successfully" : "Engagement failed") : description;
    event.engagement_result = successful ? StatusCode::OK : StatusCode::FAILURE;
    
    // Finalize timing if not already done
    if (event.phase != EngagementPhase::RECOVERY) {
        updateEngagementPhaseUnlocked(event_id, EngagementPhase::RECOVERY, event.aircraft_state_at_engagement);
    }
    
    // Update violation recovery metrics if applicable
    if (event.violation_metrics.limit_exceeded) {
        event.violation_metrics.recovery_successful = successful;
        event.violation_metrics.violation_end = std::chrono::steady_clock::now();
        event.violation_metrics.violation_duration = 
            event.violation_metrics.violation_end - event.violation_metrics.violation_start;
        event.violation_metrics.recovery_time_seconds = 
            std::chrono::duration<double>(event.violation_metrics.violation_duration).count();
    }
    
    // Update override effectiveness
    if (event.override_metrics.override_active) {
        event.override_metrics.override_effectiveness = successful ? 1.0 : 0.0;
        event.override_metrics.control_accuracy_error = 
            event.accuracy_metrics.meets_accuracy_requirements ? 0.0 : 1.0;
    }
    
    updateStatistics();
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
        "Engagement completed - Event ID: " + std::to_string(event_id) +
        ", Successful: " + (successful ? "YES" : "NO") +
        ", Description: " + event.engagement_description);
    
    return StatusCode::OK;
}

StatusCode FEPPerformanceMetricsCollector::updateSafetyCompliance(
    const SafetyComplianceMetrics& compliance_metrics) {
    
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    current_compliance_ = compliance_metrics;
    current_compliance_.last_compliance_check = std::chrono::steady_clock::now();
    
    // Calculate rates
    if (current_compliance_.total_engagements > 0) {
        current_compliance_.false_positive_rate = 
            static_cast<double>(current_compliance_.false_positives) / current_compliance_.total_engagements;
        current_compliance_.false_negative_rate = 
            static_cast<double>(current_compliance_.false_negatives) / current_compliance_.total_engagements;
    }
    
    // Determine overall compliance status
    if (!current_compliance_.dal_a_compliance || 
        !current_compliance_.timing_compliance || 
        !current_compliance_.functional_compliance) {
        current_compliance_.overall_compliance_status = ComplianceStatus::NON_COMPLIANT;
    } else if (current_compliance_.false_positive_rate > 0.001 || 
               current_compliance_.false_negative_rate > 0.0001) {
        current_compliance_.overall_compliance_status = ComplianceStatus::WARNING;
    } else {
        current_compliance_.overall_compliance_status = ComplianceStatus::COMPLIANT;
    }
    
    return StatusCode::OK;
}

FEPEngagementEvent FEPPerformanceMetricsCollector::getEngagementEvent(uint64_t event_id) const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    auto it = engagement_events_.find(event_id);
    if (it != engagement_events_.end()) {
        return it->second;
    }
    
    return FEPEngagementEvent{}; // Return empty event if not found
}

std::vector<FEPEngagementEvent> FEPPerformanceMetricsCollector::getRecentEngagements(uint32_t count) const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    std::vector<FEPEngagementEvent> recent_events;
    recent_events.reserve(std::min(count, static_cast<uint32_t>(event_order_.size())));
    
    auto start_it = event_order_.size() > count ? 
        event_order_.end() - count : event_order_.begin();
    
    for (auto it = start_it; it != event_order_.end(); ++it) {
        auto event_it = engagement_events_.find(*it);
        if (event_it != engagement_events_.end()) {
            recent_events.push_back(event_it->second);
        }
    }
    
    return recent_events;
}

std::vector<FEPEngagementEvent> FEPPerformanceMetricsCollector::getEngagementsByType(
    FEPEngagementType type) const {
    
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    std::vector<FEPEngagementEvent> filtered_events;
    
    for (const auto& pair : engagement_events_) {
        if (pair.second.engagement_type == type) {
            filtered_events.push_back(pair.second);
        }
    }
    
    return filtered_events;
}

PerformanceStatistics FEPPerformanceMetricsCollector::getPerformanceStatistics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return current_statistics_;
}

SafetyComplianceMetrics FEPPerformanceMetricsCollector::getCurrentSafetyCompliance() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return current_compliance_;
}

bool FEPPerformanceMetricsCollector::meetsPerformanceRequirements() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return meets200msRequirementUnlocked() &&
           meetsAccuracyRequirementsUnlocked() &&
           meetsSafetyRequirementsUnlocked();
}

bool FEPPerformanceMetricsCollector::meets200msRequirement() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return meets200msRequirementUnlocked();
}

bool FEPPerformanceMetricsCollector::meets200msRequirementUnlocked() const {
    return current_statistics_.timing_compliance_rate >= 0.99; // 99% compliance threshold
}

bool FEPPerformanceMetricsCollector::meetsAccuracyRequirements() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return meetsAccuracyRequirementsUnlocked();
}

bool FEPPerformanceMetricsCollector::meetsAccuracyRequirementsUnlocked() const {
    return current_statistics_.accuracy_compliance_rate >= 0.95; // 95% compliance threshold
}

bool FEPPerformanceMetricsCollector::meetsSafetyRequirements() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return meetsSafetyRequirementsUnlocked();
}

bool FEPPerformanceMetricsCollector::meetsSafetyRequirementsUnlocked() const {
    return current_compliance_.overall_compliance_status == ComplianceStatus::COMPLIANT;
}

std::string FEPPerformanceMetricsCollector::generatePerformanceReport() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    std::ostringstream report;
    report << "\n========== FEP PERFORMANCE METRICS REPORT ==========\n";
    report << "Generated: " << std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count() << "\n\n";
    
    // Overall Performance Summary
    report << "OVERALL PERFORMANCE SUMMARY:\n";
    report << "  Total Engagements: " << current_statistics_.total_engagements << "\n";
    report << "  Successful Engagements: " << current_statistics_.successful_engagements << "\n";
    report << "  Failed Engagements: " << current_statistics_.failed_engagements << "\n";
    report << "  Success Rate: " << std::fixed << std::setprecision(2) 
           << (current_statistics_.engagement_success_rate * 100.0) << "%\n\n";
    
    // Timing Performance
    report << "TIMING PERFORMANCE:\n";
    report << "  Average Detection Time: " << std::fixed << std::setprecision(1) 
           << current_statistics_.average_detection_time_ms << " ms\n";
    report << "  Average Override Time: " << current_statistics_.average_override_time_ms << " ms\n";
    report << "  Average Recovery Time: " << current_statistics_.average_recovery_time_ms << " ms\n";
    report << "  Max Detection Time: " << current_statistics_.max_detection_time_ms << " ms\n";
    report << "  Max Override Time: " << current_statistics_.max_override_time_ms << " ms\n";
    report << "  Max Recovery Time: " << current_statistics_.max_recovery_time_ms << " ms\n";
    report << "  Timing Compliance Rate: " << std::fixed << std::setprecision(2)
           << (current_statistics_.timing_compliance_rate * 100.0) << "%\n";
    report << "  Meets 200ms Requirement: " << (meets200msRequirementUnlocked() ? "YES" : "NO") << "\n\n";
    
    // Accuracy Performance
    report << "ACCURACY PERFORMANCE:\n";
    report << "  Accuracy Compliance Rate: " << std::fixed << std::setprecision(2)
           << (current_statistics_.accuracy_compliance_rate * 100.0) << "%\n";
    report << "  Meets Accuracy Requirements: " << (meetsAccuracyRequirementsUnlocked() ? "YES" : "NO") << "\n\n";
    
    // Engagement Types Breakdown
    report << "ENGAGEMENTS BY TYPE:\n";
    for (const auto& pair : current_statistics_.engagements_by_type) {
        report << "  Type " << static_cast<int>(pair.first) << ": " << pair.second << " engagements\n";
    }
    report << "\n";
    
    // Limit Violations Breakdown
    report << "VIOLATIONS BY LIMIT TYPE:\n";
    for (const auto& pair : current_statistics_.violations_by_limit) {
        report << "  Limit " << static_cast<int>(pair.first) << ": " << pair.second << " violations\n";
    }
    report << "\n";
    
    // Compliance Status
    report << "SAFETY COMPLIANCE:\n";
    report << "  DAL A Compliance: " << (current_compliance_.dal_a_compliance ? "PASS" : "FAIL") << "\n";
    report << "  Timing Compliance: " << (current_compliance_.timing_compliance ? "PASS" : "FAIL") << "\n";
    report << "  Functional Compliance: " << (current_compliance_.functional_compliance ? "PASS" : "FAIL") << "\n";
    report << "  False Positive Rate: " << std::fixed << std::setprecision(4)
           << (current_compliance_.false_positive_rate * 100.0) << "%\n";
    report << "  False Negative Rate: " << (current_compliance_.false_negative_rate * 100.0) << "%\n";
    report << "  Overall Compliance: ";
    switch (current_compliance_.overall_compliance_status) {
        case ComplianceStatus::COMPLIANT: report << "COMPLIANT\n"; break;
        case ComplianceStatus::WARNING: report << "WARNING\n"; break;
        case ComplianceStatus::NON_COMPLIANT: report << "NON-COMPLIANT\n"; break;
        case ComplianceStatus::UNKNOWN: report << "UNKNOWN\n"; break;
    }
    
    report << "\n========== END REPORT ==========\n";
    
    return report.str();
}

std::string FEPPerformanceMetricsCollector::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    std::ostringstream report;
    report << "\n========== FEP CERTIFICATION COMPLIANCE REPORT ==========\n";
    report << "Generated: " << std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count() << "\n\n";
    
    report << "DO-178C DAL A REQUIREMENTS COMPLIANCE:\n\n";
    
    // Requirement 4.1: Intervention Timing (200ms)
    report << "REQ 4.1 - Intervention Timing (200ms requirement):\n";
    report << "  Status: " << (meets200msRequirementUnlocked() ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "  Average Response Time: " << std::fixed << std::setprecision(1)
           << current_statistics_.average_detection_time_ms << " ms\n";
    report << "  Maximum Response Time: " << current_statistics_.max_detection_time_ms << " ms\n";
    report << "  Compliance Rate: " << std::fixed << std::setprecision(2)
           << (current_statistics_.timing_compliance_rate * 100.0) << "%\n\n";
    
    // Requirement 4.2: Control Authority Limitation (±0.5° AoA accuracy)
    report << "REQ 4.2 - Control Authority Limitation (±0.5° AoA accuracy):\n";
    report << "  Status: " << (meetsAccuracyRequirementsUnlocked() ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "  Accuracy Compliance Rate: " << std::fixed << std::setprecision(2)
           << (current_statistics_.accuracy_compliance_rate * 100.0) << "%\n\n";
    
    // Safety Analysis per ARP4754A
    report << "ARP4754A SAFETY ANALYSIS COMPLIANCE:\n";
    report << "  DAL A Allocation: " << (current_compliance_.dal_a_compliance ? "VERIFIED" : "FAILED") << "\n";
    report << "  Hazard Mitigation: " << (current_compliance_.functional_compliance ? "EFFECTIVE" : "INADEQUATE") << "\n";
    report << "  Redundancy Requirements: " << (current_compliance_.redundancy_compliance ? "MET" : "NOT MET") << "\n\n";
    
    // Test Coverage per DO-178C
    report << "DO-178C TEST COVERAGE REQUIREMENTS:\n";
    report << "  MC/DC Coverage: " << (current_compliance_.test_coverage_compliance ? "ACHIEVED" : "INSUFFICIENT") << "\n";
    report << "  Structural Coverage: " << (current_compliance_.test_coverage_compliance ? "100%" : "< 100%") << "\n\n";
    
    // False Positive/Negative Analysis
    report << "SAFETY PERFORMANCE ANALYSIS:\n";
    report << "  False Positive Rate: " << std::fixed << std::setprecision(4)
           << (current_compliance_.false_positive_rate * 100.0) << "% (Req: < 0.1%)\n";
    report << "  False Negative Rate: " << (current_compliance_.false_negative_rate * 100.0) 
           << "% (Req: < 0.01%)\n";
    report << "  Missed Protections: " << current_compliance_.missed_protections << "\n\n";
    
    // Overall Certification Status
    report << "OVERALL CERTIFICATION STATUS:\n";
    bool certification_ready = meets200msRequirementUnlocked() &&
                              meetsAccuracyRequirementsUnlocked() &&
                              meetsSafetyRequirementsUnlocked();
    report << "  Certification Ready: " << (certification_ready ? "YES" : "NO") << "\n";
    
    if (!certification_ready) {
        report << "  CRITICAL ISSUES REQUIRING RESOLUTION:\n";
        if (!meets200msRequirementUnlocked()) {
            report << "    - Timing requirements not consistently met\n";
        }
        if (!meetsAccuracyRequirementsUnlocked()) {
            report << "    - Accuracy requirements not consistently met\n";
        }
        if (!meetsSafetyRequirementsUnlocked()) {
            report << "    - Safety compliance issues detected\n";
        }
    }
    
    report << "\n========== END CERTIFICATION REPORT ==========\n";
    
    return report.str();
}

void FEPPerformanceMetricsCollector::clearMetrics() {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    engagement_events_.clear();
    event_order_.clear();
    next_event_id_ = 1;
    current_statistics_ = {};
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "FEP performance metrics cleared");
}

void FEPPerformanceMetricsCollector::exportMetricsToCSV(const std::string& filename) const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    std::ofstream file(filename);
    if (!file.is_open()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Failed to open CSV file for export: " + filename);
        return;
    }
    
    // CSV Header
    file << "event_id,engagement_type,phase,timestamp,detection_time_ms,override_time_ms,"
         << "recovery_time_ms,total_time_ms,meets_200ms_req,successful,limit_type,"
         << "violation_magnitude,override_authority,accuracy_compliant\n";
    
    // Data rows
    for (const auto& pair : engagement_events_) {
        const FEPEngagementEvent& event = pair.second;
        file << event.event_id << ","
             << static_cast<int>(event.engagement_type) << ","
             << static_cast<int>(event.phase) << ","
             << event.timestamp.time_since_epoch().count() << ","
             << event.timing_metrics.detection_to_warning_ms << ","
             << event.timing_metrics.warning_to_override_ms << ","
             << event.timing_metrics.override_to_recovery_ms << ","
             << event.timing_metrics.total_engagement_time_ms << ","
             << (event.timing_metrics.meets_200ms_requirement ? 1 : 0) << ","
             << (event.engagement_successful ? 1 : 0) << ","
             << static_cast<int>(event.violation_metrics.limit_type) << ","
             << event.violation_metrics.violation_magnitude << ","
             << event.override_metrics.total_override_authority << ","
             << (event.accuracy_metrics.meets_accuracy_requirements ? 1 : 0) << "\n";
    }
    
    file.close();
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "FEP metrics exported to CSV: " + filename);
}

uint64_t FEPPerformanceMetricsCollector::generateEventId() {
    return next_event_id_++;
}

void FEPPerformanceMetricsCollector::updateStatistics() {
    if (engagement_events_.empty()) {
        return;
    }
    
    current_statistics_.total_engagements = engagement_events_.size();
    current_statistics_.successful_engagements = 0;
    current_statistics_.failed_engagements = 0;
    
    std::vector<double> detection_times, override_times, recovery_times;
    uint32_t timing_compliant_count = 0;
    uint32_t accuracy_compliant_count = 0;
    uint32_t completed_engagements = 0;
    
    current_statistics_.engagements_by_type.clear();
    current_statistics_.violations_by_limit.clear();
    
    for (const auto& pair : engagement_events_) {
        const FEPEngagementEvent& event = pair.second;
        const bool completed = event.phase == EngagementPhase::RECOVERY;

        if (completed) {
            completed_engagements++;
        }
        
        // Count successes/failures
        if (!completed) {
            continue;
        }

        if (event.engagement_successful) {
            current_statistics_.successful_engagements++;
        } else {
            current_statistics_.failed_engagements++;
        }
        
        // Collect timing data
        if (event.timing_metrics.warning_time != std::chrono::steady_clock::time_point{}) {
            detection_times.push_back(event.timing_metrics.detection_to_warning_ms);
        } else if (event.timing_metrics.total_engagement_time_ms > 0) {
            detection_times.push_back(event.timing_metrics.total_engagement_time_ms);
        }
        if (event.timing_metrics.warning_to_override_ms > 0) {
            override_times.push_back(event.timing_metrics.warning_to_override_ms);
        }
        if (event.timing_metrics.override_to_recovery_ms > 0) {
            recovery_times.push_back(event.timing_metrics.override_to_recovery_ms);
        }
        
        // Count compliance
        if (event.timing_metrics.meets_200ms_requirement) {
            timing_compliant_count++;
        }
        if (event.accuracy_metrics.meets_accuracy_requirements) {
            accuracy_compliant_count++;
        }
        
        // Count by type and limit
        current_statistics_.engagements_by_type[event.engagement_type]++;
        if (event.violation_metrics.limit_exceeded) {
            current_statistics_.violations_by_limit[event.violation_metrics.limit_type]++;
        }
    }
    
    // Calculate averages
    if (!detection_times.empty()) {
        current_statistics_.average_detection_time_ms = 
            std::accumulate(detection_times.begin(), detection_times.end(), 0.0) / detection_times.size();
        current_statistics_.max_detection_time_ms = 
            *std::max_element(detection_times.begin(), detection_times.end());
    }
    
    if (!override_times.empty()) {
        current_statistics_.average_override_time_ms = 
            std::accumulate(override_times.begin(), override_times.end(), 0.0) / override_times.size();
        current_statistics_.max_override_time_ms = 
            *std::max_element(override_times.begin(), override_times.end());
    }
    
    if (!recovery_times.empty()) {
        current_statistics_.average_recovery_time_ms = 
            std::accumulate(recovery_times.begin(), recovery_times.end(), 0.0) / recovery_times.size();
        current_statistics_.max_recovery_time_ms = 
            *std::max_element(recovery_times.begin(), recovery_times.end());
    }
    
    // Calculate rates
    current_statistics_.engagement_success_rate = completed_engagements > 0 ?
        static_cast<double>(current_statistics_.successful_engagements) / completed_engagements : 1.0;
    current_statistics_.timing_compliance_rate = completed_engagements > 0 ?
        static_cast<double>(timing_compliant_count) / completed_engagements : 1.0;
    current_statistics_.accuracy_compliance_rate = completed_engagements > 0 ?
        static_cast<double>(accuracy_compliant_count) / completed_engagements : 1.0;
}

void FEPPerformanceMetricsCollector::pruneOldEvents() {
    size_t events_to_remove = event_order_.size() - MAX_STORED_EVENTS + 1000; // Remove in batches
    
    for (size_t i = 0; i < events_to_remove && !event_order_.empty(); ++i) {
        uint64_t old_event_id = event_order_.front();
        event_order_.pop_front();
        engagement_events_.erase(old_event_id);
    }
}

StatusCode FEPPerformanceMetricsCollector::validateEngagementEvent(const FEPEngagementEvent& event) const {
    // Basic validation of event data
    if (event.event_id == 0) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    if (event.timing_metrics.total_engagement_time_ms > 10000) { // 10 second max
        return StatusCode::INVALID_PARAMETER;
    }
    
    return StatusCode::OK;
}

// FEPPerformanceMonitor Implementation

FEPPerformanceMonitor::FEPPerformanceMonitor(std::shared_ptr<FEPPerformanceMetricsCollector> collector)
    : metrics_collector_(collector),
      current_event_id_(0),
      monitoring_active_(false) {
}

StatusCode FEPPerformanceMonitor::initialize() {
    std::lock_guard<std::mutex> lock(monitor_mutex_);
    
    if (!metrics_collector_) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    current_event_id_ = 0;
    monitoring_active_ = false;
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "FEP Performance Monitor initialized");
    return StatusCode::OK;
}

void FEPPerformanceMonitor::beginProtectionMonitoring(
    FEPEngagementType type,
    const AircraftState& state,
    const ControlCommands& commands) {
    
    std::lock_guard<std::mutex> lock(monitor_mutex_);
    
    monitoring_start_time_ = std::chrono::steady_clock::now();
    current_engagement_type_ = type;
    initial_state_ = state;
    initial_commands_ = commands;
    
    current_event_id_ = metrics_collector_->startEngagementTracking(type, state, commands);
    monitoring_active_ = true;
    
    AP_LOG_DEBUG(Subsystem::ENVELOPE_PROTECTION,
        "Protection monitoring started - Type: " + std::to_string(static_cast<int>(type)) +
        ", Event ID: " + std::to_string(current_event_id_));
}

void FEPPerformanceMonitor::recordLimitApproach(LimitType limit_type, double current_value, double limit_value) {
    std::lock_guard<std::mutex> lock(monitor_mutex_);
    
    if (!monitoring_active_ || current_event_id_ == 0) {
        return;
    }
    
    metrics_collector_->updateEngagementPhase(current_event_id_, EngagementPhase::WARNING, initial_state_);
    
    AP_LOG_DEBUG(Subsystem::ENVELOPE_PROTECTION,
        "Limit approach recorded - Limit: " + std::to_string(static_cast<int>(limit_type)) +
        ", Current: " + std::to_string(current_value) +
        ", Limit: " + std::to_string(limit_value));
}

void FEPPerformanceMonitor::recordLimitViolation(LimitType limit_type, double violation_value, double limit_value) {
    std::lock_guard<std::mutex> lock(monitor_mutex_);
    
    if (!monitoring_active_ || current_event_id_ == 0) {
        return;
    }
    
    metrics_collector_->updateEngagementPhase(current_event_id_, EngagementPhase::OVERRIDE, initial_state_);
    metrics_collector_->recordLimitViolation(current_event_id_, limit_type, violation_value, limit_value);
    
    AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
        "Limit violation recorded - Limit: " + std::to_string(static_cast<int>(limit_type)) +
        ", Violation: " + std::to_string(violation_value) +
        ", Limit: " + std::to_string(limit_value));
}

void FEPPerformanceMonitor::recordControlProtection(const ControlCommands& original, const ControlCommands& protected_cmds) {
    (void)original;
    std::lock_guard<std::mutex> lock(monitor_mutex_);

    if (!monitoring_active_ || current_event_id_ == 0) {
        return;
    }

    metrics_collector_->recordControlOverride(current_event_id_, protected_cmds);
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
        "Control protection recorded - Event ID: " + std::to_string(current_event_id_));
}

void FEPPerformanceMonitor::recordProtectionRecovery(bool successful) {
    std::lock_guard<std::mutex> lock(monitor_mutex_);
    
    if (!monitoring_active_ || current_event_id_ == 0) {
        return;
    }
    
    metrics_collector_->updateEngagementPhase(current_event_id_, EngagementPhase::RECOVERY, initial_state_);
    metrics_collector_->completeEngagement(current_event_id_, successful);
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
        "Protection recovery recorded - Successful: " + (successful ? std::string("YES") : std::string("NO")));
}

void FEPPerformanceMonitor::endProtectionMonitoring() {
    std::lock_guard<std::mutex> lock(monitor_mutex_);
    
    if (!monitoring_active_) {
        return;
    }
    
    if (current_event_id_ != 0) {
        metrics_collector_->completeEngagement(current_event_id_, true, "Monitoring ended normally");
    }
    
    monitoring_active_ = false;
    current_event_id_ = 0;
    
    AP_LOG_DEBUG(Subsystem::ENVELOPE_PROTECTION, "Protection monitoring ended");
}

bool FEPPerformanceMonitor::isMonitoringActive() const {
    std::lock_guard<std::mutex> lock(monitor_mutex_);
    return monitoring_active_;
}

uint64_t FEPPerformanceMonitor::getCurrentEventId() const {
    std::lock_guard<std::mutex> lock(monitor_mutex_);
    return current_event_id_;
}

PerformanceStatistics FEPPerformanceMonitor::getLatestStatistics() const {
    return metrics_collector_->getPerformanceStatistics();
}

bool FEPPerformanceMonitor::checkComplianceStatus() const {
    return metrics_collector_->meetsPerformanceRequirements();
}

// Factory functions

std::shared_ptr<FEPPerformanceMetricsCollector> createFEPPerformanceCollector() {
    auto collector = std::make_shared<FEPPerformanceMetricsCollector>();
    collector->initialize();
    return collector;
}

std::unique_ptr<FEPPerformanceMonitor> createFEPPerformanceMonitor(
    std::shared_ptr<FEPPerformanceMetricsCollector> collector) {
    
    auto monitor = std::make_unique<FEPPerformanceMonitor>(collector);
    monitor->initialize();
    return monitor;
}

} // namespace ap
