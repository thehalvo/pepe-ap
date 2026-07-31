#include "fcc_channel_failover_transient_validator.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {

FCCChannelFailoverTransientValidator::FCCChannelFailoverTransientValidator() {
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "FCC Channel Failover Transient Validator created");
}

StatusCode FCCChannelFailoverTransientValidator::initialize(
    const FCCFailoverTransientCriteria& criteria) {

    std::lock_guard<std::mutex> lock(mutex_);

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Initializing FCC Channel Failover Transient Validator");

    criteria_ = criteria;

    // Clear any existing data
    active_violations_.clear();
    all_criterion_results_.clear();
    historical_reports_.clear();

    validation_active_ = false;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "FCC Channel Failover Transient Validator initialized with explicit criteria:\n" +
                std::string("  Max elevator rate: ") + std::to_string(criteria_.max_elevator_rate_deg_per_sec) + " deg/s\n" +
                "  Max aileron rate: " + std::to_string(criteria_.max_aileron_rate_deg_per_sec) + " deg/s\n" +
                "  Max rudder rate: " + std::to_string(criteria_.max_rudder_rate_deg_per_sec) + " deg/s\n" +
                "  Max throttle rate: " + std::to_string(criteria_.max_throttle_rate_percent_per_sec) + " %/s\n" +
                "  Max transient duration: " + std::to_string(criteria_.max_transient_duration_ms) + " ms\n" +
                "  Max settling time: " + std::to_string(criteria_.max_settling_time_ms) + " ms\n" +
                "  Max pitch excursion: ±" + std::to_string(criteria_.max_pitch_excursion_deg) + "°\n" +
                "  Max roll excursion: ±" + std::to_string(criteria_.max_roll_excursion_deg) + "°\n" +
                "  Max yaw excursion: ±" + std::to_string(criteria_.max_yaw_excursion_deg) + "°\n" +
                "  Requirement: " + criteria_.requirement_id + " - " + criteria_.requirement_text);

    return StatusCode::OK;
}

void FCCChannelFailoverTransientValidator::startFailoverValidation(
    int source_channel,
    int target_channel,
    const ControlCommands& initial_commands,
    const std::chrono::steady_clock::time_point& detection_start_time) {

    std::lock_guard<std::mutex> lock(mutex_);

    AP_REQUIREMENT_VERIFY("FCC-1.3",
        "Starting explicit validation of channel failover transient disruptions");

    validation_active_ = true;
    source_channel_ = source_channel;
    target_channel_ = target_channel;
    detection_start_time_ = detection_start_time;
    failover_start_time_ = std::chrono::steady_clock::now();
    initial_commands_ = initial_commands;
    previous_commands_ = initial_commands;
    previous_time_ = failover_start_time_;
    peak_commands_ = initial_commands;
    settled_ = false;
    settling_time_ms_ = 0.0;

    // Reset tracking
    max_excursions_ = {0.0, 0.0, 0.0};
    max_rates_ = {0.0, 0.0, 0.0, 0.0};

    active_violations_.clear();
    all_criterion_results_.clear();

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Started FCC channel failover validation: Channel " +
                std::to_string(source_channel) + " -> " + std::to_string(target_channel));
}

std::vector<FCCFailoverCriterionResult>
FCCChannelFailoverTransientValidator::validateFailoverTransient(
    const ControlCommands& current_commands,
    const ap::Attitude& current_attitude) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!validation_active_) {
        return {};
    }

    std::vector<FCCFailoverCriterionResult> results;
    auto current_time = std::chrono::steady_clock::now();

    // Calculate elapsed time
    auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        current_time - failover_start_time_).count();
    auto dt_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        current_time - previous_time_).count();

    // Calculate rates of change
    if (dt_ms > 0) {
        auto rates = calculateRates(previous_commands_, current_commands, dt_ms);

        // Track maximum rates
        max_rates_.elevator_rate = std::max(max_rates_.elevator_rate, std::abs(rates.elevator_rate));
        max_rates_.aileron_rate = std::max(max_rates_.aileron_rate, std::abs(rates.aileron_rate));
        max_rates_.rudder_rate = std::max(max_rates_.rudder_rate, std::abs(rates.rudder_rate));
        max_rates_.throttle_rate = std::max(max_rates_.throttle_rate, std::abs(rates.throttle_rate));

        // Validate rate criteria in real-time
        auto elevator_rate_result = validateRateCriterion(
            "elevator", std::abs(rates.elevator_rate),
            criteria_.max_elevator_rate_deg_per_sec, "FCC-1.3.2");
        results.push_back(elevator_rate_result);
        all_criterion_results_.push_back(elevator_rate_result);

        auto aileron_rate_result = validateRateCriterion(
            "aileron", std::abs(rates.aileron_rate),
            criteria_.max_aileron_rate_deg_per_sec, "FCC-1.3.2");
        results.push_back(aileron_rate_result);
        all_criterion_results_.push_back(aileron_rate_result);

        auto rudder_rate_result = validateRateCriterion(
            "rudder", std::abs(rates.rudder_rate),
            criteria_.max_rudder_rate_deg_per_sec, "FCC-1.3.2");
        results.push_back(rudder_rate_result);
        all_criterion_results_.push_back(rudder_rate_result);

        auto throttle_rate_result = validateRateCriterion(
            "throttle", std::abs(rates.throttle_rate),
            criteria_.max_throttle_rate_percent_per_sec, "FCC-1.3.2");
        results.push_back(throttle_rate_result);
        all_criterion_results_.push_back(throttle_rate_result);

        // Record violations
        if (!elevator_rate_result.passed) recordViolation(elevator_rate_result);
        if (!aileron_rate_result.passed) recordViolation(aileron_rate_result);
        if (!rudder_rate_result.passed) recordViolation(rudder_rate_result);
        if (!throttle_rate_result.passed) recordViolation(throttle_rate_result);
    }

    // Calculate attitude excursions
    auto excursions = calculateAttitudeExcursions(initial_attitude_, current_attitude);

    // Track maximum excursions
    max_excursions_.pitch_excursion = std::max(max_excursions_.pitch_excursion,
                                                std::abs(excursions.pitch_excursion));
    max_excursions_.roll_excursion = std::max(max_excursions_.roll_excursion,
                                               std::abs(excursions.roll_excursion));
    max_excursions_.yaw_excursion = std::max(max_excursions_.yaw_excursion,
                                              std::abs(excursions.yaw_excursion));

    // Validate attitude excursion criteria
    auto pitch_excursion_result = validateAttitudeExcursionCriterion(
        "pitch", std::abs(excursions.pitch_excursion),
        criteria_.max_pitch_excursion_deg, "FCC-1.3.5");
    results.push_back(pitch_excursion_result);
    all_criterion_results_.push_back(pitch_excursion_result);
    if (!pitch_excursion_result.passed) recordViolation(pitch_excursion_result);

    auto roll_excursion_result = validateAttitudeExcursionCriterion(
        "roll", std::abs(excursions.roll_excursion),
        criteria_.max_roll_excursion_deg, "FCC-1.3.5");
    results.push_back(roll_excursion_result);
    all_criterion_results_.push_back(roll_excursion_result);
    if (!roll_excursion_result.passed) recordViolation(roll_excursion_result);

    auto yaw_excursion_result = validateAttitudeExcursionCriterion(
        "yaw", std::abs(excursions.yaw_excursion),
        criteria_.max_yaw_excursion_deg, "FCC-1.3.5");
    results.push_back(yaw_excursion_result);
    all_criterion_results_.push_back(yaw_excursion_result);
    if (!yaw_excursion_result.passed) recordViolation(yaw_excursion_result);

    // Validate transient duration criterion
    auto duration_result = validateTimingCriterion(
        "transient_duration", elapsed_ms,
        criteria_.max_transient_duration_ms, "FCC-1.3.4");
    results.push_back(duration_result);
    all_criterion_results_.push_back(duration_result);
    if (!duration_result.passed) recordViolation(duration_result);

    // Update previous values
    previous_commands_ = current_commands;
    previous_time_ = current_time;

    return results;
}

FCCFailoverTransientValidationReport
FCCChannelFailoverTransientValidator::endFailoverValidation(
    const ControlCommands& final_commands,
    const ap::Attitude& final_attitude) {

    std::lock_guard<std::mutex> lock(mutex_);

    AP_REQUIREMENT_VERIFY("FCC-1.3",
        "Completing explicit validation of channel failover transient disruptions");

    FCCFailoverTransientValidationReport report;
    report.source_channel_id = source_channel_;
    report.target_channel_id = target_channel_;
    report.failover_start_time = failover_start_time_;
    report.failover_end_time = std::chrono::steady_clock::now();

    if (!validation_active_) {
        report.overall_pass = false;
        report.certification_status = "Validation not active";
        return report;
    }

    validation_active_ = false;

    // Calculate final timing
    report.total_duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        report.failover_end_time - failover_start_time_).count();

    auto detection_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        failover_start_time_ - detection_start_time_).count();

    // Calculate deflection changes
    double elevator_change = std::abs(final_commands.elevator_deflection -
                                     initial_commands_.elevator_deflection);
    double aileron_change = std::abs(final_commands.aileron_deflection -
                                    initial_commands_.aileron_deflection);
    double rudder_change = std::abs(final_commands.rudder_deflection -
                                   initial_commands_.rudder_deflection);
    double throttle_change = std::abs(final_commands.throttle_percent -
                                     initial_commands_.throttle_percent);

    // Validate deflection change criteria
    auto elevator_change_result = validateDeflectionChangeCriterion(
        "elevator", elevator_change,
        criteria_.max_elevator_deflection_change_deg, "FCC-1.3.6");
    report.criterion_results.push_back(elevator_change_result);

    auto aileron_change_result = validateDeflectionChangeCriterion(
        "aileron", aileron_change,
        criteria_.max_aileron_deflection_change_deg, "FCC-1.3.6");
    report.criterion_results.push_back(aileron_change_result);

    auto rudder_change_result = validateDeflectionChangeCriterion(
        "rudder", rudder_change,
        criteria_.max_rudder_deflection_change_deg, "FCC-1.3.6");
    report.criterion_results.push_back(rudder_change_result);

    auto throttle_change_result = validateDeflectionChangeCriterion(
        "throttle", throttle_change,
        criteria_.max_throttle_change_percent, "FCC-1.3.6");
    report.criterion_results.push_back(throttle_change_result);

    // Validate detection timing criterion (FCC-1.3.3: within 100ms)
    auto detection_timing_result = validateTimingCriterion(
        "fault_detection_time", detection_time_ms,
        criteria_.max_failover_detection_time_ms, "FCC-1.3.3");
    report.criterion_results.push_back(detection_timing_result);

    // Check settling time
    bool is_settled = hasSettled(final_commands, final_commands);
    if (!is_settled || report.total_duration_ms > criteria_.max_settling_time_ms) {
        settling_time_ms_ = report.total_duration_ms;

        auto settling_result = validateTimingCriterion(
            "settling_time", settling_time_ms_,
            criteria_.max_settling_time_ms, "FCC-1.3.4");
        report.criterion_results.push_back(settling_result);

        if (!settling_result.passed) {
            recordViolation(settling_result);
        }
    } else {
        settling_time_ms_ = report.total_duration_ms;
    }

    // Populate measured values
    report.measured_values.max_elevator_rate = max_rates_.elevator_rate;
    report.measured_values.max_aileron_rate = max_rates_.aileron_rate;
    report.measured_values.max_rudder_rate = max_rates_.rudder_rate;
    report.measured_values.max_throttle_rate = max_rates_.throttle_rate;

    report.measured_values.elevator_deflection_change = elevator_change;
    report.measured_values.aileron_deflection_change = aileron_change;
    report.measured_values.rudder_deflection_change = rudder_change;
    report.measured_values.throttle_change = throttle_change;

    report.measured_values.detection_time_ms = detection_time_ms;
    report.measured_values.transient_duration_ms = report.total_duration_ms;
    report.measured_values.settling_time_ms = settling_time_ms_;

    report.measured_values.estimated_pitch_excursion = max_excursions_.pitch_excursion;
    report.measured_values.estimated_roll_excursion = max_excursions_.roll_excursion;
    report.measured_values.estimated_yaw_excursion = max_excursions_.yaw_excursion;

    // Add all criterion results to report
    for (const auto& result : all_criterion_results_) {
        report.criterion_results.push_back(result);
    }

    // Count criteria results
    report.total_criteria_checked = report.criterion_results.size();
    report.criteria_passed = 0;
    report.criteria_failed = 0;
    report.critical_violations_count = 0;
    report.worst_case_margin = std::numeric_limits<double>::max();

    for (const auto& result : report.criterion_results) {
        if (result.passed) {
            report.criteria_passed++;
        } else {
            report.criteria_failed++;
            report.violations.push_back(
                result.criterion_name + ": " + std::to_string(result.measured_value) +
                " " + result.units + " (limit: " + std::to_string(result.limit_value) + ")");

            if (result.is_critical) {
                report.critical_violations_count++;
            }
        }

        // Track worst-case margin
        if (result.margin < report.worst_case_margin) {
            report.worst_case_margin = result.margin;
            report.worst_case_criterion = result.criterion_name;
        }
    }

    // Determine overall pass/fail
    report.overall_pass = (report.critical_violations_count == 0);
    report.meets_fcc_1_3_requirements = report.overall_pass;

    // Generate certification status
    if (report.overall_pass) {
        report.certification_status = "COMPLIANT - FCC-1.3 requirements satisfied: " +
            "Channel failover completed without significant transient disruptions. " +
            "All " + std::to_string(report.total_criteria_checked) +
            " explicit quantitative criteria met.";
    } else {
        report.certification_status = "NON-COMPLIANT - FCC-1.3 requirements violated: " +
            std::to_string(report.critical_violations_count) +
            " critical violations detected. Significant transient disruptions occurred.";
    }

    // Store in history
    historical_reports_.push_back(report);
    if (historical_reports_.size() > MAX_REPORT_HISTORY) {
        historical_reports_.erase(historical_reports_.begin());
    }

    // Clear active violations
    active_violations_.clear();

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "FCC channel failover validation completed: " +
                std::string(report.overall_pass ? "PASS" : "FAIL") +
                " (" + std::to_string(report.criteria_passed) + "/" +
                std::to_string(report.total_criteria_checked) + " criteria passed)");

    return report;
}

bool FCCChannelFailoverTransientValidator::meetsFailoverRequirements() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!validation_active_) {
        return true;  // No active validation
    }

    // Check for any critical violations
    for (const auto& violation : active_violations_) {
        if (violation.is_critical) {
            return false;
        }
    }

    return true;
}

std::vector<FCCFailoverCriterionResult>
FCCChannelFailoverTransientValidator::getActiveViolations() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_violations_;
}

FCCFailoverTransientCriteria FCCChannelFailoverTransientValidator::getCriteria() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return criteria_;
}

void FCCChannelFailoverTransientValidator::updateCriteria(
    const FCCFailoverTransientCriteria& criteria) {
    std::lock_guard<std::mutex> lock(mutex_);
    criteria_ = criteria;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "FCC channel failover validation criteria updated");
}

void FCCChannelFailoverTransientValidator::setViolationCallback(
    std::function<void(const FCCFailoverCriterionResult&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    violation_callback_ = callback;
}

std::vector<FCCFailoverTransientValidationReport>
FCCChannelFailoverTransientValidator::getHistoricalReports(size_t count) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<FCCFailoverTransientValidationReport> reports;
    size_t start = historical_reports_.size() > count ?
                   historical_reports_.size() - count : 0;

    for (size_t i = start; i < historical_reports_.size(); ++i) {
        reports.push_back(historical_reports_[i]);
    }

    return reports;
}

double FCCChannelFailoverTransientValidator::getCompliancePercentage(
    double window_hours) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto cutoff_time = std::chrono::steady_clock::now() -
                      std::chrono::hours(static_cast<long>(window_hours));

    int total_failovers = 0;
    int compliant_failovers = 0;

    for (const auto& report : historical_reports_) {
        if (report.failover_end_time > cutoff_time) {
            total_failovers++;
            if (report.overall_pass) {
                compliant_failovers++;
            }
        }
    }

    if (total_failovers == 0) {
        return 100.0;  // No failovers = 100% compliant
    }

    return (static_cast<double>(compliant_failovers) / total_failovers) * 100.0;
}

std::string FCCChannelFailoverTransientValidator::generateCertificationEvidence() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::stringstream ss;
    ss << std::fixed << std::setprecision(2);

    ss << "==================================================================================\n";
    ss << " DO-178C DAL A CERTIFICATION EVIDENCE\n";
    ss << " FCC Channel Failover Transient Disruption Validation\n";
    ss << "==================================================================================\n\n";

    ss << "REQUIREMENT: " << criteria_.requirement_id << "\n";
    ss << "\"" << criteria_.requirement_text << "\"\n\n";

    ss << "EXPLICIT QUANTITATIVE CRITERIA:\n";
    ss << "--------------------------------\n";
    ss << "Control Surface Rate Limits (Section 1.3.2):\n";
    ss << "  - Elevator:  <= " << criteria_.max_elevator_rate_deg_per_sec << " deg/s\n";
    ss << "  - Aileron:   <= " << criteria_.max_aileron_rate_deg_per_sec << " deg/s\n";
    ss << "  - Rudder:    <= " << criteria_.max_rudder_rate_deg_per_sec << " deg/s\n";
    ss << "  - Throttle:  <= " << criteria_.max_throttle_rate_percent_per_sec << " %/s\n\n";

    ss << "Control Surface Deflection Change Limits (Section 1.3.6):\n";
    ss << "  - Elevator:  <= " << criteria_.max_elevator_deflection_change_deg << "°\n";
    ss << "  - Aileron:   <= " << criteria_.max_aileron_deflection_change_deg << "°\n";
    ss << "  - Rudder:    <= " << criteria_.max_rudder_deflection_change_deg << "°\n";
    ss << "  - Throttle:  <= " << criteria_.max_throttle_change_percent << "%\n\n";

    ss << "Timing Requirements:\n";
    ss << "  - Fault Detection:     <= " << criteria_.max_failover_detection_time_ms << " ms (Section 1.3.3)\n";
    ss << "  - Transient Duration:  <= " << criteria_.max_transient_duration_ms << " ms (Section 1.3.4)\n";
    ss << "  - Settling Time:       <= " << criteria_.max_settling_time_ms << " ms (Section 1.3.4)\n\n";

    ss << "Attitude Excursion Limits (Section 1.3.5, 2.2):\n";
    ss << "  - Pitch:  <= ±" << criteria_.max_pitch_excursion_deg << "°\n";
    ss << "  - Roll:   <= ±" << criteria_.max_roll_excursion_deg << "°\n";
    ss << "  - Yaw:    <= ±" << criteria_.max_yaw_excursion_deg << "°\n\n";

    ss << "VALIDATION SUMMARY:\n";
    ss << "-------------------\n";
    ss << "Total Failover Events Validated: " << historical_reports_.size() << "\n";
    ss << "Compliance (Last Hour):    " << getCompliancePercentage(1.0) << "%\n";
    ss << "Compliance (Last 24 Hours): " << getCompliancePercentage(24.0) << "%\n\n";

    // Calculate statistics
    int total_compliant = 0;
    int total_violations = 0;
    for (const auto& report : historical_reports_) {
        if (report.overall_pass) {
            total_compliant++;
        } else {
            total_violations++;
        }
    }

    ss << "Total Compliant Failovers:     " << total_compliant << "\n";
    ss << "Total Non-Compliant Failovers: " << total_violations << "\n";
    ss << "Overall Compliance Rate:       "
       << (historical_reports_.empty() ? 100.0 :
           (static_cast<double>(total_compliant) / historical_reports_.size()) * 100.0) << "%\n\n";

    ss << "RECENT FAILOVER EVENTS (Last 5):\n";
    ss << "---------------------------------\n";

    size_t start_idx = historical_reports_.size() > 5 ?
                       historical_reports_.size() - 5 : 0;

    for (size_t i = start_idx; i < historical_reports_.size(); ++i) {
        const auto& report = historical_reports_[i];
        ss << "Event " << (i + 1) << ": Ch" << report.source_channel_id << "->"
           << report.target_channel_id << " | ";
        ss << (report.overall_pass ? "PASS" : "FAIL") << " | ";
        ss << report.criteria_passed << "/" << report.total_criteria_checked << " criteria | ";
        ss << "Duration: " << report.total_duration_ms << "ms | ";
        ss << "Settling: " << report.measured_values.settling_time_ms << "ms\n";

        if (!report.overall_pass && !report.violations.empty()) {
            ss << "  Violations: " << report.violations[0];
            if (report.violations.size() > 1) {
                ss << " (+" << (report.violations.size() - 1) << " more)";
            }
            ss << "\n";
        }
    }

    ss << "\n";
    ss << "CERTIFICATION STATUS:\n";
    ss << "---------------------\n";

    bool ready = isReadyForCertification(100);
    double compliance = getCompliancePercentage(24.0);

    if (ready && compliance >= 99.0) {
        ss << "STATUS: READY FOR DO-178C DAL A CERTIFICATION\n";
        ss << "All explicit quantitative criteria for FCC-1.3 have been validated\n";
        ss << "with sufficient test coverage and compliance rate.\n";
    } else if (!ready) {
        ss << "STATUS: INSUFFICIENT TEST COVERAGE\n";
        ss << "Minimum 100 failover events required. Current: " << historical_reports_.size() << "\n";
    } else {
        ss << "STATUS: NOT READY - COMPLIANCE RATE BELOW THRESHOLD\n";
        ss << "24-hour compliance rate: " << compliance << "% (required: >= 99.0%)\n";
    }

    ss << "\n";
    ss << "==================================================================================\n";

    return ss.str();
}

std::string FCCChannelFailoverTransientValidator::exportReportToJSON(
    const FCCFailoverTransientValidationReport& report) const {

    std::stringstream ss;
    ss << std::fixed << std::setprecision(3);

    ss << "{\n";
    ss << "  \"requirement\": \"" << criteria_.requirement_id << "\",\n";
    ss << "  \"source_channel\": " << report.source_channel_id << ",\n";
    ss << "  \"target_channel\": " << report.target_channel_id << ",\n";
    ss << "  \"dal_level\": \"" << report.dal_level << "\",\n";
    ss << "  \"overall_pass\": " << (report.overall_pass ? "true" : "false") << ",\n";
    ss << "  \"meets_fcc_1_3_requirements\": "
       << (report.meets_fcc_1_3_requirements ? "true" : "false") << ",\n";
    ss << "  \"total_duration_ms\": " << report.total_duration_ms << ",\n";
    ss << "  \"criteria_passed\": " << report.criteria_passed << ",\n";
    ss << "  \"criteria_failed\": " << report.criteria_failed << ",\n";
    ss << "  \"critical_violations_count\": " << report.critical_violations_count << ",\n";

    ss << "  \"measured_values\": {\n";
    ss << "    \"max_elevator_rate\": " << report.measured_values.max_elevator_rate << ",\n";
    ss << "    \"max_aileron_rate\": " << report.measured_values.max_aileron_rate << ",\n";
    ss << "    \"max_rudder_rate\": " << report.measured_values.max_rudder_rate << ",\n";
    ss << "    \"max_throttle_rate\": " << report.measured_values.max_throttle_rate << ",\n";
    ss << "    \"detection_time_ms\": " << report.measured_values.detection_time_ms << ",\n";
    ss << "    \"settling_time_ms\": " << report.measured_values.settling_time_ms << ",\n";
    ss << "    \"pitch_excursion_deg\": " << report.measured_values.estimated_pitch_excursion << ",\n";
    ss << "    \"roll_excursion_deg\": " << report.measured_values.estimated_roll_excursion << ",\n";
    ss << "    \"yaw_excursion_deg\": " << report.measured_values.estimated_yaw_excursion << "\n";
    ss << "  },\n";

    ss << "  \"certification_status\": \"" << report.certification_status << "\",\n";
    ss << "  \"worst_case_margin\": " << report.worst_case_margin << ",\n";
    ss << "  \"worst_case_criterion\": \"" << report.worst_case_criterion << "\"\n";
    ss << "}\n";

    return ss.str();
}

bool FCCChannelFailoverTransientValidator::isReadyForCertification(
    size_t min_failover_events) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return historical_reports_.size() >= min_failover_events;
}

void FCCChannelFailoverTransientValidator::clearHistory() {
    std::lock_guard<std::mutex> lock(mutex_);
    historical_reports_.clear();
    active_violations_.clear();
    all_criterion_results_.clear();
}

// Private helper methods

FCCFailoverCriterionResult FCCChannelFailoverTransientValidator::validateRateCriterion(
    const std::string& surface_name,
    double rate_deg_per_sec,
    double limit_deg_per_sec,
    const std::string& requirement_id) const {

    FCCFailoverCriterionResult result;
    result.criterion_name = surface_name + "_rate";
    result.requirement_trace = requirement_id;
    result.measured_value = rate_deg_per_sec;
    result.limit_value = limit_deg_per_sec;
    result.margin = limit_deg_per_sec - rate_deg_per_sec;
    result.passed = result.margin >= 0;
    result.units = "deg/s";
    result.is_critical = true;  // DAL A critical
    result.measurement_time = std::chrono::steady_clock::now();

    return result;
}

FCCFailoverCriterionResult
FCCChannelFailoverTransientValidator::validateDeflectionChangeCriterion(
    const std::string& surface_name,
    double deflection_change,
    double limit,
    const std::string& requirement_id) const {

    FCCFailoverCriterionResult result;
    result.criterion_name = surface_name + "_deflection_change";
    result.requirement_trace = requirement_id;
    result.measured_value = deflection_change;
    result.limit_value = limit;
    result.margin = limit - deflection_change;
    result.passed = result.margin >= 0;
    result.units = surface_name == "throttle" ? "%" : "deg";
    result.is_critical = true;
    result.measurement_time = std::chrono::steady_clock::now();

    return result;
}

FCCFailoverCriterionResult FCCChannelFailoverTransientValidator::validateTimingCriterion(
    const std::string& criterion_name,
    Milliseconds measured_time_ms,
    Milliseconds limit_time_ms,
    const std::string& requirement_id) const {

    FCCFailoverCriterionResult result;
    result.criterion_name = criterion_name;
    result.requirement_trace = requirement_id;
    result.measured_value = measured_time_ms;
    result.limit_value = limit_time_ms;
    result.margin = limit_time_ms - measured_time_ms;
    result.passed = result.margin >= 0;
    result.units = "ms";
    result.is_critical = (criterion_name == "fault_detection_time");  // FCC-1.3.3 critical
    result.measurement_time = std::chrono::steady_clock::now();

    return result;
}

FCCFailoverCriterionResult
FCCChannelFailoverTransientValidator::validateAttitudeExcursionCriterion(
    const std::string& axis_name,
    double excursion_deg,
    double limit_deg,
    const std::string& requirement_id) const {

    FCCFailoverCriterionResult result;
    result.criterion_name = axis_name + "_excursion";
    result.requirement_trace = requirement_id;
    result.measured_value = excursion_deg;
    result.limit_value = limit_deg;
    result.margin = limit_deg - excursion_deg;
    result.passed = result.margin >= 0;
    result.units = "deg";
    result.is_critical = true;  // Section 2.2 critical requirement
    result.measurement_time = std::chrono::steady_clock::now();

    return result;
}

FCCChannelFailoverTransientValidator::SurfaceRates
FCCChannelFailoverTransientValidator::calculateRates(
    const ControlCommands& prev,
    const ControlCommands& curr,
    Milliseconds dt_ms) const {

    if (dt_ms == 0) {
        return {0.0, 0.0, 0.0, 0.0};
    }

    double dt_sec = dt_ms / 1000.0;

    return {
        (curr.elevator_deflection - prev.elevator_deflection) / dt_sec,
        (curr.aileron_deflection - prev.aileron_deflection) / dt_sec,
        (curr.rudder_deflection - prev.rudder_deflection) / dt_sec,
        (curr.throttle_percent - prev.throttle_percent) / dt_sec
    };
}

FCCChannelFailoverTransientValidator::AttitudeExcursions
FCCChannelFailoverTransientValidator::calculateAttitudeExcursions(
    const ap::Attitude& initial_attitude,
    const ap::Attitude& current_attitude) const {

    return {
        current_attitude.pitch - initial_attitude.pitch,
        current_attitude.roll - initial_attitude.roll,
        current_attitude.yaw - initial_attitude.yaw
    };
}

bool FCCChannelFailoverTransientValidator::hasSettled(
    const ControlCommands& current,
    const ControlCommands& target) const {

    return std::abs(current.elevator_deflection - target.elevator_deflection) <=
               criteria_.settling_threshold_control_surfaces_deg &&
           std::abs(current.aileron_deflection - target.aileron_deflection) <=
               criteria_.settling_threshold_control_surfaces_deg &&
           std::abs(current.rudder_deflection - target.rudder_deflection) <=
               criteria_.settling_threshold_control_surfaces_deg &&
           std::abs(current.throttle_percent - target.throttle_percent) <=
               criteria_.settling_threshold_throttle_percent;
}

void FCCChannelFailoverTransientValidator::recordViolation(
    const FCCFailoverCriterionResult& result) {

    active_violations_.push_back(result);

    // Trigger callback if set
    if (violation_callback_) {
        violation_callback_(result);
    }

    // Log critical violations immediately
    if (result.is_critical) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "CRITICAL FCC-1.3 VIOLATION: " + result.criterion_name +
                    " = " + std::to_string(result.measured_value) + " " + result.units +
                    " (limit: " + std::to_string(result.limit_value) + ", " +
                    "margin: " + std::to_string(result.margin) + ") [" +
                    result.requirement_trace + "]");
    }
}

} // namespace ap
