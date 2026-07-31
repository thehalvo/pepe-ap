#include "fep_category_anomaly_tracker.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <numeric>
#include <cmath>

namespace ap {
namespace certification {

struct FEPCategoryAnomalyTracker::TrackerState {
    std::shared_ptr<IssueAnomalyTracker> base_tracker;
    std::shared_ptr<FlightEnvelopeProtection> fep;

    // Detection rules
    std::vector<AnomalyDetectionRule> detection_rules;

    // Anomaly records
    std::vector<FEPAnomalyRecord> detected_anomalies;
    std::map<std::string, FEPAnomalyRecord> anomaly_map;

    // Categorization criteria
    std::map<FEPAnomalyType, std::function<AnomalyCategory(const FEPAnomalyRecord&)>> category_criteria;

    // Real-time monitoring
    std::vector<std::function<void(const FEPAnomalyRecord&)>> monitoring_callbacks;

    // State tracking
    AircraftState previous_state;
    std::chrono::high_resolution_clock::time_point last_update;
    int consecutive_timing_violations = 0;

    // Statistics
    std::map<AnomalyCategory, int> category_counts;
    std::map<FEPAnomalyType, int> type_counts;
    int total_anomalies = 0;
};

FEPCategoryAnomalyTracker::FEPCategoryAnomalyTracker()
    : state_(std::make_unique<TrackerState>()) {
    initializeDefaultRules();
}

FEPCategoryAnomalyTracker::~FEPCategoryAnomalyTracker() = default;

bool FEPCategoryAnomalyTracker::initialize(
    std::shared_ptr<IssueAnomalyTracker> base_tracker,
    std::shared_ptr<FlightEnvelopeProtection> fep) {

    if (!base_tracker || !fep) {
        return false;
    }

    state_->base_tracker = base_tracker;
    state_->fep = fep;
    state_->last_update = std::chrono::high_resolution_clock::now();

    // Register standard detection rules
    auto standard_rules = StandardFEPAnomalyRules::getAllStandardRules();
    for (const auto& rule : standard_rules) {
        registerDetectionRule(rule);
    }

    return true;
}

void FEPCategoryAnomalyTracker::registerDetectionRule(const AnomalyDetectionRule& rule) {
    state_->detection_rules.push_back(rule);
}

void FEPCategoryAnomalyTracker::processState(
    const AircraftState& state,
    const ControlCommands& pilot_cmd,
    const ControlCommands& fep_cmd,
    double response_time_ms) {

    // Update timing
    auto now = std::chrono::high_resolution_clock::now();

    // Check timing requirements
    checkTimingRequirements(response_time_ms);

    // Run all detection rules
    for (const auto& rule : state_->detection_rules) {
        if (!rule.enabled) continue;

        if (rule.detector && rule.detector(state, pilot_cmd, fep_cmd)) {
            // Anomaly detected
            FEPAnomalyRecord anomaly;
            anomaly.anomaly_type = rule.anomaly_type;
            anomaly.category = rule.default_category;
            anomaly.title = "FEP Anomaly: " + rule.name;
            anomaly.description = "Anomaly detected by rule " + rule.rule_id;
            auto now = std::chrono::system_clock::now();
            auto time_t_now = std::chrono::system_clock::to_time_t(now);
            anomaly.found_date = std::ctime(&time_t_now);
            anomaly.aircraft_state_at_detection = state;
            anomaly.detection_method = "Real-time monitoring";
            anomaly.confidence_level = 0.95;

            // Capture telemetry snapshot
            anomaly.telemetry_snapshot["airspeed"] = state.airspeed;
            anomaly.telemetry_snapshot["altitude"] = state.altitude;
            anomaly.telemetry_snapshot["aoa"] = state.angle_of_attack;
            anomaly.telemetry_snapshot["bank"] = state.attitude.roll;
            anomaly.telemetry_snapshot["response_time_ms"] = response_time_ms;

            // Calculate impact scores
            anomaly.safety_impact_score = calculateSafetyImpact(anomaly);

            // Re-categorize based on impact
            anomaly.category = categorizeAnomaly(anomaly);

            // Map severity
            switch (anomaly.category) {
                case AnomalyCategory::CATEGORY_1:
                    anomaly.severity = IssueSeverity::CATASTROPHIC;
                    anomaly.affects_certification = true;
                    break;
                case AnomalyCategory::CATEGORY_2:
                    anomaly.severity = IssueSeverity::MAJOR;
                    anomaly.affects_certification = true;
                    break;
                case AnomalyCategory::CATEGORY_3:
                    anomaly.severity = IssueSeverity::MINOR;
                    break;
                default:
                    anomaly.severity = IssueSeverity::NO_EFFECT;
            }

            // Report the anomaly
            reportAnomaly(anomaly);
        }
    }

    // Additional checks
    checkEnvelopeProtection(state);
    checkControlAuthority(pilot_cmd, fep_cmd);
    analyzeRecoveryCapability(state);

    // Update state
    state_->previous_state = state;
    state_->last_update = now;
}

std::string FEPCategoryAnomalyTracker::reportAnomaly(const FEPAnomalyRecord& anomaly) {
    // Generate unique ID
    std::string anomaly_id = state_->base_tracker->createIssue(anomaly);

    if (!anomaly_id.empty()) {
        // Store in local records
        state_->detected_anomalies.push_back(anomaly);
        state_->anomaly_map[anomaly_id] = anomaly;

        // Update statistics
        state_->category_counts[anomaly.category]++;
        state_->type_counts[anomaly.anomaly_type]++;
        state_->total_anomalies++;

        // Notify callbacks for Cat 1/2
        if (anomaly.category <= AnomalyCategory::CATEGORY_2) {
            for (const auto& callback : state_->monitoring_callbacks) {
                callback(anomaly);
            }
        }

        // Log critical anomalies
        if (anomaly.category == AnomalyCategory::CATEGORY_1) {
            std::cerr << "CRITICAL: Category 1 FEP anomaly detected: "
                     << anomaly.title << std::endl;
        }
    }

    return anomaly_id;
}

std::vector<FEPAnomalyRecord> FEPCategoryAnomalyTracker::getCategory1Anomalies() const {
    std::vector<FEPAnomalyRecord> cat1_anomalies;

    for (const auto& anomaly : state_->detected_anomalies) {
        if (anomaly.category == AnomalyCategory::CATEGORY_1) {
            cat1_anomalies.push_back(anomaly);
        }
    }

    return cat1_anomalies;
}

std::vector<FEPAnomalyRecord> FEPCategoryAnomalyTracker::getCategory2Anomalies() const {
    std::vector<FEPAnomalyRecord> cat2_anomalies;

    for (const auto& anomaly : state_->detected_anomalies) {
        if (anomaly.category == AnomalyCategory::CATEGORY_2) {
            cat2_anomalies.push_back(anomaly);
        }
    }

    return cat2_anomalies;
}

std::map<std::string, int> FEPCategoryAnomalyTracker::getAnomalyStatistics() const {
    std::map<std::string, int> stats;

    stats["total_anomalies"] = state_->total_anomalies;
    stats["category_1"] = state_->category_counts.at(AnomalyCategory::CATEGORY_1);
    stats["category_2"] = state_->category_counts.at(AnomalyCategory::CATEGORY_2);
    stats["category_3"] = state_->category_counts.at(AnomalyCategory::CATEGORY_3);
    stats["category_4"] = state_->category_counts.at(AnomalyCategory::CATEGORY_4);

    // By type
    stats["timing_violations"] = state_->type_counts[FEPAnomalyType::TIMING_VIOLATION];
    stats["envelope_exceedances"] = state_->type_counts[FEPAnomalyType::ENVELOPE_EXCEEDANCE];
    stats["recovery_failures"] = state_->type_counts[FEPAnomalyType::RECOVERY_FAILURE];

    return stats;
}

bool FEPCategoryAnomalyTracker::meetsCertificationCriteria() const {
    // Check for open Category 1/2 anomalies
    auto open_issues = state_->base_tracker->getOpenCriticalIssues();

    for (const auto& issue : open_issues) {
        auto it = state_->anomaly_map.find(issue.issue_id);
        if (it != state_->anomaly_map.end()) {
            if (it->second.category <= AnomalyCategory::CATEGORY_2) {
                return false; // Open Cat 1/2 anomaly
            }
        }
    }

    return true;
}

bool FEPCategoryAnomalyTracker::generateComplianceReport(const std::string& output_path) const {
    try {
        std::ofstream report(output_path);
        if (!report.is_open()) {
            return false;
        }

        report << "FEP Category 1/2 Anomaly Compliance Report\n";
        report << "==========================================\n\n";
        auto gen_time = std::chrono::system_clock::now();
        auto gen_time_t = std::chrono::system_clock::to_time_t(gen_time);
        report << "Generated: " << std::ctime(&gen_time_t) << "\n";

        // Summary
        report << "ANOMALY SUMMARY\n";
        report << "---------------\n";
        auto stats = getAnomalyStatistics();
        report << "Total Anomalies: " << stats["total_anomalies"] << "\n";
        report << "Category 1 (Catastrophic/Hazardous): " << stats["category_1"] << "\n";
        report << "Category 2 (Major): " << stats["category_2"] << "\n";
        report << "Category 3 (Minor): " << stats["category_3"] << "\n";
        report << "Category 4 (No Effect): " << stats["category_4"] << "\n\n";

        // Certification status
        report << "CERTIFICATION STATUS\n";
        report << "-------------------\n";
        bool meets_criteria = meetsCertificationCriteria();
        report << "Meets DO-178C Criteria: " << (meets_criteria ? "YES" : "NO") << "\n";

        if (!meets_criteria) {
            report << "\nBlocking Issues:\n";
            auto cat1 = getCategory1Anomalies();
            auto cat2 = getCategory2Anomalies();

            for (const auto& anomaly : cat1) {
                if (anomaly.status != IssueStatus::CLOSED) {
                    report << "- [CAT 1] " << anomaly.title << " (ID: " << anomaly.issue_id << ")\n";
                }
            }
            for (const auto& anomaly : cat2) {
                if (anomaly.status != IssueStatus::CLOSED) {
                    report << "- [CAT 2] " << anomaly.title << " (ID: " << anomaly.issue_id << ")\n";
                }
            }
        }
        report << "\n";

        // Category 1 Details
        report << "CATEGORY 1 ANOMALIES (Catastrophic/Hazardous)\n";
        report << "----------------------------------------------\n";
        auto cat1_anomalies = getCategory1Anomalies();

        if (cat1_anomalies.empty()) {
            report << "No Category 1 anomalies detected.\n\n";
        } else {
            for (const auto& anomaly : cat1_anomalies) {
                report << "ID: " << anomaly.issue_id << "\n";
                report << "Type: " << getAnomalyTypeName(anomaly.anomaly_type) << "\n";
                report << "Description: " << anomaly.description << "\n";
                report << "Safety Impact: " << anomaly.safety_impact_score << "/100\n";
                report << "Status: " << issueStatusToString(anomaly.status) << "\n";
                report << "Detection Method: " << anomaly.detection_method << "\n";

                if (!anomaly.immediate_action.empty()) {
                    report << "Immediate Action: " << anomaly.immediate_action << "\n";
                }
                if (!anomaly.long_term_mitigation.empty()) {
                    report << "Mitigation: " << anomaly.long_term_mitigation << "\n";
                }
                report << "\n";
            }
        }

        // Category 2 Details
        report << "CATEGORY 2 ANOMALIES (Major)\n";
        report << "----------------------------\n";
        auto cat2_anomalies = getCategory2Anomalies();

        if (cat2_anomalies.empty()) {
            report << "No Category 2 anomalies detected.\n\n";
        } else {
            for (const auto& anomaly : cat2_anomalies) {
                report << "ID: " << anomaly.issue_id << "\n";
                report << "Type: " << getAnomalyTypeName(anomaly.anomaly_type) << "\n";
                report << "Description: " << anomaly.description << "\n";
                report << "Status: " << issueStatusToString(anomaly.status) << "\n";
                report << "\n";
            }
        }

        // Trend analysis
        report << "ANOMALY TRENDS\n";
        report << "--------------\n";
        auto trends = AnomalyTrendAnalyzer::analyzeTrends(state_->detected_anomalies);
        for (const auto& [metric, value] : trends) {
            report << metric << ": " << value << "\n";
        }
        report << "\n";

        // Recommendations
        report << "RECOMMENDATIONS\n";
        report << "---------------\n";
        auto systemic_issues = AnomalyTrendAnalyzer::identifySystemicIssues(state_->detected_anomalies);
        if (systemic_issues.empty()) {
            report << "No systemic issues identified.\n";
        } else {
            for (const auto& issue : systemic_issues) {
                report << "- " << issue << "\n";
            }
        }

        return true;

    } catch (const std::exception& e) {
        std::cerr << "Failed to generate compliance report: " << e.what() << std::endl;
        return false;
    }
}

void FEPCategoryAnomalyTracker::setCategoryCriteria(
    FEPAnomalyType type,
    std::function<AnomalyCategory(const FEPAnomalyRecord&)> criteria) {
    state_->category_criteria[type] = criteria;
}

void FEPCategoryAnomalyTracker::enableRealTimeMonitoring(
    std::function<void(const FEPAnomalyRecord&)> callback) {
    state_->monitoring_callbacks.push_back(callback);
}

void FEPCategoryAnomalyTracker::initializeDefaultRules() {
    // Default categorization criteria

    // Timing violations
    state_->category_criteria[FEPAnomalyType::TIMING_VIOLATION] =
        [](const FEPAnomalyRecord& anomaly) {
            if (anomaly.telemetry_snapshot.at("response_time_ms") > 500.0) {
                return AnomalyCategory::CATEGORY_1; // Severe timing violation
            } else if (anomaly.telemetry_snapshot.at("response_time_ms") > 300.0) {
                return AnomalyCategory::CATEGORY_2;
            }
            return AnomalyCategory::CATEGORY_3;
        };

    // Envelope exceedances
    state_->category_criteria[FEPAnomalyType::ENVELOPE_EXCEEDANCE] =
        [](const FEPAnomalyRecord& anomaly) {
            if (anomaly.safety_impact_score > 80.0) {
                return AnomalyCategory::CATEGORY_1;
            } else if (anomaly.safety_impact_score > 50.0) {
                return AnomalyCategory::CATEGORY_2;
            }
            return AnomalyCategory::CATEGORY_3;
        };

    // Recovery failures
    state_->category_criteria[FEPAnomalyType::RECOVERY_FAILURE] =
        [](const FEPAnomalyRecord& anomaly) {
            return AnomalyCategory::CATEGORY_1; // Always catastrophic
        };

    // Control authority loss
    state_->category_criteria[FEPAnomalyType::CONTROL_AUTHORITY_LOSS] =
        [](const FEPAnomalyRecord& anomaly) {
            if (anomaly.telemetry_snapshot.count("control_authority") &&
                anomaly.telemetry_snapshot.at("control_authority") < 10.0) {
                return AnomalyCategory::CATEGORY_1;
            }
            return AnomalyCategory::CATEGORY_2;
        };
}

AnomalyCategory FEPCategoryAnomalyTracker::categorizeAnomaly(const FEPAnomalyRecord& anomaly) {
    // Check for custom categorization criteria
    auto it = state_->category_criteria.find(anomaly.anomaly_type);
    if (it != state_->category_criteria.end() && it->second) {
        return it->second(anomaly);
    }

    // Default categorization based on severity
    switch (anomaly.severity) {
        case IssueSeverity::CATASTROPHIC:
        case IssueSeverity::HAZARDOUS:
            return AnomalyCategory::CATEGORY_1;
        case IssueSeverity::MAJOR:
            return AnomalyCategory::CATEGORY_2;
        case IssueSeverity::MINOR:
            return AnomalyCategory::CATEGORY_3;
        default:
            return AnomalyCategory::CATEGORY_4;
    }
}

double FEPCategoryAnomalyTracker::calculateSafetyImpact(const FEPAnomalyRecord& anomaly) {
    double impact = 0.0;

    // Base impact by anomaly type
    switch (anomaly.anomaly_type) {
        case FEPAnomalyType::RECOVERY_FAILURE:
            impact = 90.0;
            break;
        case FEPAnomalyType::CONTROL_AUTHORITY_LOSS:
            impact = 85.0;
            break;
        case FEPAnomalyType::ENVELOPE_EXCEEDANCE:
            impact = 70.0;
            break;
        case FEPAnomalyType::TIMING_VIOLATION:
            impact = 50.0;
            break;
        case FEPAnomalyType::MISSED_PROTECTION:
            impact = 80.0;
            break;
        default:
            impact = 30.0;
    }

    // Adjust based on flight phase
    if (anomaly.flight_phase == "APPROACH" || anomaly.flight_phase == "LANDING") {
        impact *= 1.3; // Critical phases
    } else if (anomaly.flight_phase == "TAKEOFF") {
        impact *= 1.2;
    }

    // Adjust based on altitude
    if (anomaly.aircraft_state_at_detection.altitude < 1000.0) {
        impact *= 1.4; // Low altitude
    }

    return std::min(100.0, impact);
}

void FEPCategoryAnomalyTracker::checkTimingRequirements(double response_time_ms) {
    if (response_time_ms > 200.0) {
        state_->consecutive_timing_violations++;

        FEPAnomalyRecord anomaly;
        anomaly.anomaly_type = FEPAnomalyType::TIMING_VIOLATION;
        anomaly.title = "FEP Response Time Violation";
        anomaly.description = "Response time " + std::to_string(response_time_ms) +
                            "ms exceeds 200ms requirement";
        anomaly.telemetry_snapshot["response_time_ms"] = response_time_ms;
        anomaly.telemetry_snapshot["consecutive_violations"] = state_->consecutive_timing_violations;

        // Escalate category if repeated violations
        if (state_->consecutive_timing_violations > 5) {
            anomaly.category = AnomalyCategory::CATEGORY_1;
            anomaly.description += " (REPEATED VIOLATIONS)";
        } else if (state_->consecutive_timing_violations > 2) {
            anomaly.category = AnomalyCategory::CATEGORY_2;
        } else {
            anomaly.category = AnomalyCategory::CATEGORY_3;
        }

        reportAnomaly(anomaly);
    } else {
        state_->consecutive_timing_violations = 0;
    }
}

void FEPCategoryAnomalyTracker::checkEnvelopeProtection(const AircraftState& state) {
    if (!state_->fep) return;

    auto limits = state_->fep->getLimits();

    for (const auto& limit : limits) {
        if (limit.exceeding && !state_->fep->isProtectionActive()) {
            // Unprotected exceedance
            FEPAnomalyRecord anomaly;
            anomaly.anomaly_type = FEPAnomalyType::MISSED_PROTECTION;
            anomaly.title = "Missed Envelope Protection";
            anomaly.description = "Limit " + limit.name + " exceeded without protection";
            anomaly.aircraft_state_at_detection = state;
            anomaly.active_limits.push_back(limit);

            reportAnomaly(anomaly);
        }
    }
}

void FEPCategoryAnomalyTracker::checkControlAuthority(
    const ControlCommands& pilot,
    const ControlCommands& fep) {

    // Calculate remaining authority
    double elevator_used = std::abs(fep.elevator);
    double aileron_used = std::abs(fep.aileron);
    double max_used = std::max(elevator_used, aileron_used);
    double authority_remaining = (1.0 - max_used) * 100.0;

    if (authority_remaining < 20.0) {
        FEPAnomalyRecord anomaly;
        anomaly.anomaly_type = FEPAnomalyType::CONTROL_AUTHORITY_LOSS;
        anomaly.title = "Low Control Authority";
        anomaly.description = "Control authority remaining: " +
                            std::to_string(authority_remaining) + "%";
        anomaly.telemetry_snapshot["control_authority"] = authority_remaining;

        reportAnomaly(anomaly);
    }
}

void FEPCategoryAnomalyTracker::analyzeRecoveryCapability(const AircraftState& state) {
    // Check if in recovery situation
    if (!state_->fep || !state_->fep->isProtectionActive()) {
        return;
    }

    // Simple recovery check - would be more sophisticated in practice
    static int recovery_cycles = 0;
    static double last_exceedance_magnitude = 0;

    auto limits = state_->fep->getLimits();
    double current_exceedance = 0;

    for (const auto& limit : limits) {
        if (limit.exceeding) {
            current_exceedance = std::max(current_exceedance,
                std::abs(limit.current_value - limit.hard_limit) / limit.hard_limit);
        }
    }

    if (current_exceedance > 0) {
        recovery_cycles++;

        // Check if recovery is progressing
        if (recovery_cycles > 50 && current_exceedance >= last_exceedance_magnitude * 0.9) {
            // No significant recovery progress
            FEPAnomalyRecord anomaly;
            anomaly.anomaly_type = FEPAnomalyType::RECOVERY_FAILURE;
            anomaly.title = "Recovery Not Progressing";
            anomaly.description = "No recovery progress after " +
                                std::to_string(recovery_cycles) + " cycles";
            anomaly.aircraft_state_at_detection = state;

            reportAnomaly(anomaly);
            recovery_cycles = 0; // Reset to avoid repeated reports
        }

        last_exceedance_magnitude = current_exceedance;
    } else {
        recovery_cycles = 0;
        last_exceedance_magnitude = 0;
    }
}

std::string FEPCategoryAnomalyTracker::getAnomalyTypeName(FEPAnomalyType type) const {
    switch (type) {
        case FEPAnomalyType::TIMING_VIOLATION: return "Timing Violation";
        case FEPAnomalyType::ENVELOPE_EXCEEDANCE: return "Envelope Exceedance";
        case FEPAnomalyType::RECOVERY_FAILURE: return "Recovery Failure";
        case FEPAnomalyType::CONTROL_AUTHORITY_LOSS: return "Control Authority Loss";
        case FEPAnomalyType::SENSOR_DEGRADATION: return "Sensor Degradation";
        case FEPAnomalyType::INTERVENTION_OSCILLATION: return "Intervention Oscillation";
        case FEPAnomalyType::FALSE_ACTIVATION: return "False Activation";
        case FEPAnomalyType::MISSED_PROTECTION: return "Missed Protection";
        case FEPAnomalyType::PILOT_OVERRIDE_FAILURE: return "Pilot Override Failure";
        case FEPAnomalyType::COORDINATION_CONFLICT: return "Coordination Conflict";
        default: return "Unknown";
    }
}

std::string FEPCategoryAnomalyTracker::issueStatusToString(IssueStatus status) const {
    switch (status) {
        case IssueStatus::OPEN: return "Open";
        case IssueStatus::IN_PROGRESS: return "In Progress";
        case IssueStatus::RESOLVED: return "Resolved";
        case IssueStatus::VERIFIED: return "Verified";
        case IssueStatus::CLOSED: return "Closed";
        case IssueStatus::DEFERRED: return "Deferred";
        case IssueStatus::REJECTED: return "Rejected";
        case IssueStatus::DUPLICATE: return "Duplicate";
        default: return "Unknown";
    }
}

// StandardFEPAnomalyRules implementations
AnomalyDetectionRule StandardFEPAnomalyRules::createTimingViolationRule() {
    AnomalyDetectionRule rule;
    rule.rule_id = "FEP-RULE-001";
    rule.name = "Timing Violation Detection";
    rule.anomaly_type = FEPAnomalyType::TIMING_VIOLATION;
    rule.default_category = AnomalyCategory::CATEGORY_3;
    rule.enabled = true;

    // Detection logic handled separately in checkTimingRequirements
    rule.detector = nullptr;

    return rule;
}

AnomalyDetectionRule StandardFEPAnomalyRules::createEnvelopeExceedanceRule() {
    AnomalyDetectionRule rule;
    rule.rule_id = "FEP-RULE-002";
    rule.name = "Envelope Exceedance Detection";
    rule.anomaly_type = FEPAnomalyType::ENVELOPE_EXCEEDANCE;
    rule.default_category = AnomalyCategory::CATEGORY_2;
    rule.enabled = true;

    rule.detector = [](const AircraftState& state, const ControlCommands&, const ControlCommands&) {
        // Check for exceedances (VMO=350, MMO=0.87, critical AoA=14.0)
        constexpr double VMO_KNOTS = 350.0;
        constexpr double MMO = 0.87;
        constexpr double CRITICAL_AOA_DEG = 14.0;
        if (state.airspeed > VMO_KNOTS + 5.0) return true;
        if (state.mach_number > MMO + 0.01) return true;
        if (state.angle_of_attack > CRITICAL_AOA_DEG + 1.0) return true;
        if (std::abs(state.attitude.roll) > 50.0) return true;
        if (state.nz > 2.5 || state.nz < -1.0) return true;
        return false;
    };

    return rule;
}

AnomalyDetectionRule StandardFEPAnomalyRules::createOscillationRule() {
    AnomalyDetectionRule rule;
    rule.rule_id = "FEP-RULE-005";
    rule.name = "Intervention Oscillation Detection";
    rule.anomaly_type = FEPAnomalyType::INTERVENTION_OSCILLATION;
    rule.default_category = AnomalyCategory::CATEGORY_2;
    rule.enabled = true;

    // Would need state history to properly detect oscillations
    rule.detector = nullptr;

    return rule;
}

std::vector<AnomalyDetectionRule> StandardFEPAnomalyRules::getAllStandardRules() {
    return {
        createTimingViolationRule(),
        createEnvelopeExceedanceRule(),
        createRecoveryFailureRule(),
        createControlAuthorityRule(),
        createOscillationRule(),
        createFalseActivationRule(),
        createMissedProtectionRule(),
        createOverrideFailureRule()
    };
}

AnomalyDetectionRule StandardFEPAnomalyRules::createRecoveryFailureRule() {
    AnomalyDetectionRule rule;
    rule.rule_id = "FEP-RULE-003";
    rule.name = "Recovery Failure Detection";
    rule.anomaly_type = FEPAnomalyType::RECOVERY_FAILURE;
    rule.default_category = AnomalyCategory::CATEGORY_1;
    rule.enabled = true;

    // Detection handled in analyzeRecoveryCapability
    rule.detector = nullptr;

    return rule;
}

AnomalyDetectionRule StandardFEPAnomalyRules::createControlAuthorityRule() {
    AnomalyDetectionRule rule;
    rule.rule_id = "FEP-RULE-004";
    rule.name = "Control Authority Detection";
    rule.anomaly_type = FEPAnomalyType::CONTROL_AUTHORITY_LOSS;
    rule.default_category = AnomalyCategory::CATEGORY_2;
    rule.enabled = true;

    // Detection handled in checkControlAuthority
    rule.detector = nullptr;

    return rule;
}

AnomalyDetectionRule StandardFEPAnomalyRules::createFalseActivationRule() {
    AnomalyDetectionRule rule;
    rule.rule_id = "FEP-RULE-006";
    rule.name = "False Activation Detection";
    rule.anomaly_type = FEPAnomalyType::FALSE_ACTIVATION;
    rule.default_category = AnomalyCategory::CATEGORY_3;
    rule.enabled = true;

    rule.detector = [](const AircraftState& state, const ControlCommands& pilot, const ControlCommands& fep) {
        // Detect unnecessary intervention (VMO=350, critical AoA=14.0)
        constexpr double VMO_KNOTS = 350.0;
        constexpr double CRITICAL_AOA_DEG = 14.0;
        bool safe_envelope = state.airspeed < VMO_KNOTS - 20.0 &&
                           state.angle_of_attack < CRITICAL_AOA_DEG - 3.0 &&
                           std::abs(state.attitude.roll) < 25.0;

        bool intervention_active = (pilot.elevator != fep.elevator) ||
                                 (pilot.aileron != fep.aileron);

        return safe_envelope && intervention_active;
    };

    return rule;
}

AnomalyDetectionRule StandardFEPAnomalyRules::createMissedProtectionRule() {
    AnomalyDetectionRule rule;
    rule.rule_id = "FEP-RULE-007";
    rule.name = "Missed Protection Detection";
    rule.anomaly_type = FEPAnomalyType::MISSED_PROTECTION;
    rule.default_category = AnomalyCategory::CATEGORY_1;
    rule.enabled = true;

    // Detection handled in checkEnvelopeProtection
    rule.detector = nullptr;

    return rule;
}

AnomalyDetectionRule StandardFEPAnomalyRules::createOverrideFailureRule() {
    AnomalyDetectionRule rule;
    rule.rule_id = "FEP-RULE-008";
    rule.name = "Override Failure Detection";
    rule.anomaly_type = FEPAnomalyType::PILOT_OVERRIDE_FAILURE;
    rule.default_category = AnomalyCategory::CATEGORY_1;
    rule.enabled = true;

    // Would need force sensor data
    rule.detector = nullptr;

    return rule;
}

// AnomalyTrendAnalyzer implementations
std::map<std::string, double> AnomalyTrendAnalyzer::analyzeTrends(
    const std::vector<FEPAnomalyRecord>& anomalies) {

    std::map<std::string, double> trends;

    if (anomalies.empty()) {
        return trends;
    }

    // Calculate anomaly rate over time (using string date comparison)
    std::string earliest = std::min_element(anomalies.begin(), anomalies.end(),
        [](const FEPAnomalyRecord& a, const FEPAnomalyRecord& b) {
            return a.found_date < b.found_date;
        })->found_date;

    std::string latest = std::max_element(anomalies.begin(), anomalies.end(),
        [](const FEPAnomalyRecord& a, const FEPAnomalyRecord& b) {
            return a.found_date < b.found_date;
        })->found_date;

    // Parse date strings to calculate duration (expected format: YYYY-MM-DD or similar)
    std::tm earliest_tm = {};
    std::tm latest_tm = {};
    std::istringstream earliest_ss(earliest);
    std::istringstream latest_ss(latest);
    earliest_ss >> std::get_time(&earliest_tm, "%Y-%m-%d");
    latest_ss >> std::get_time(&latest_tm, "%Y-%m-%d");

    double duration_hours = 0.0;
    if (!earliest_ss.fail() && !latest_ss.fail()) {
        std::time_t earliest_time = std::mktime(&earliest_tm);
        std::time_t latest_time = std::mktime(&latest_tm);
        duration_hours = std::difftime(latest_time, earliest_time) / 3600.0;
    }

    if (duration_hours > 0) {
        trends["anomalies_per_hour"] = anomalies.size() / duration_hours;
    }

    // Category distribution
    std::map<AnomalyCategory, int> category_counts;
    for (const auto& anomaly : anomalies) {
        category_counts[anomaly.category]++;
    }

    trends["cat1_percentage"] = 100.0 * category_counts[AnomalyCategory::CATEGORY_1] / anomalies.size();
    trends["cat2_percentage"] = 100.0 * category_counts[AnomalyCategory::CATEGORY_2] / anomalies.size();

    // Type distribution
    std::map<FEPAnomalyType, int> type_counts;
    for (const auto& anomaly : anomalies) {
        type_counts[anomaly.anomaly_type]++;
    }

    // Find most common type
    auto max_type = std::max_element(type_counts.begin(), type_counts.end(),
        [](const auto& a, const auto& b) {
            return a.second < b.second;
        });

    if (max_type != type_counts.end()) {
        trends["most_common_type_percentage"] = 100.0 * max_type->second / anomalies.size();
    }

    return trends;
}

std::vector<std::string> AnomalyTrendAnalyzer::identifySystemicIssues(
    const std::vector<FEPAnomalyRecord>& anomalies) {

    std::vector<std::string> issues;

    // Count anomalies by type
    std::map<FEPAnomalyType, int> type_counts;
    for (const auto& anomaly : anomalies) {
        type_counts[anomaly.anomaly_type]++;
    }

    // Identify patterns
    if (type_counts[FEPAnomalyType::TIMING_VIOLATION] > anomalies.size() * 0.3) {
        issues.push_back("Systemic timing performance issue - consider optimization");
    }

    if (type_counts[FEPAnomalyType::FALSE_ACTIVATION] > anomalies.size() * 0.2) {
        issues.push_back("Excessive false activations - review protection thresholds");
    }

    if (type_counts[FEPAnomalyType::RECOVERY_FAILURE] > 0) {
        issues.push_back("Critical: Recovery failures detected - immediate review required");
    }

    // Check for phase-specific issues
    std::map<std::string, int> phase_counts;
    for (const auto& anomaly : anomalies) {
        if (!anomaly.flight_phase.empty()) {
            phase_counts[anomaly.flight_phase]++;
        }
    }

    for (const auto& [phase, count] : phase_counts) {
        if (count > anomalies.size() * 0.4) {
            issues.push_back("High anomaly concentration in " + phase + " phase");
        }
    }

    return issues;
}

} // namespace certification
} // namespace ap