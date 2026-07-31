#include "timing_tolerance_specification.h"
#include "logger.h"
#include "certification.h"
#include <sstream>
#include <fstream>
#include <iomanip>
#include <algorithm>
#include <numeric>
#include <cmath>

namespace ap {

TimingToleranceSpecification::TimingToleranceSpecification(CertificationLevel dal_level)
    : dal_level_(dal_level),
      warning_threshold_(CriticalTimingTolerances::DEFAULT_WARNING_THRESHOLD_PERCENT),
      critical_threshold_(CriticalTimingTolerances::DEFAULT_CRITICAL_THRESHOLD_PERCENT) {
}

StatusCode TimingToleranceSpecification::initializeDefaultTolerances() {
    AP_REQUIREMENT_TRACE("TTS-001", "Initialize default timing tolerance specifications");

    std::lock_guard<std::mutex> lock(mutex_);

    StatusCode status = StatusCode::OK;

    status = registerToleranceBand(getFEPInterventionToleranceBand());
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::CERTIFICATION, "Failed to register FEP intervention tolerance band");
        return status;
    }

    status = registerToleranceBand(getFCCCycleToleranceBand());
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::CERTIFICATION, "Failed to register FCC cycle tolerance band");
        return status;
    }

    status = registerToleranceBand(getChannelFailoverToleranceBand());
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::CERTIFICATION, "Failed to register channel failover tolerance band");
        return status;
    }

    status = registerToleranceBand(getSensorLatencyToleranceBand());
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::CERTIFICATION, "Failed to register sensor latency tolerance band");
        return status;
    }

    TimingToleranceBand pilot_override_band;
    pilot_override_band.requirement_id = "PR-AFDM-05";
    pilot_override_band.requirement_name = "Pilot Override Recognition";
    pilot_override_band.target_time_ms = CriticalTimingTolerances::PILOT_OVERRIDE_TARGET_MS;
    pilot_override_band.band_type = ToleranceBandType::ABSOLUTE_SYMMETRIC;
    pilot_override_band.upper_absolute_tolerance_ms = CriticalTimingTolerances::PILOT_OVERRIDE_TOLERANCE_MS;
    pilot_override_band.lower_absolute_tolerance_ms = -CriticalTimingTolerances::PILOT_OVERRIDE_TOLERANCE_MS;
    pilot_override_band.upper_percentage_tolerance = 0.0;
    pilot_override_band.lower_percentage_tolerance = 0.0;
    pilot_override_band.enforcement_mode = ToleranceEnforcementMode::STRICT;
    pilot_override_band.dal_level = CertificationLevel::DAL_A;
    pilot_override_band.max_consecutive_violations = CriticalTimingTolerances::DEFAULT_MAX_CONSECUTIVE_VIOLATIONS;
    pilot_override_band.max_violation_rate_percent = CriticalTimingTolerances::DEFAULT_MAX_VIOLATION_RATE_PERCENT;
    pilot_override_band.rationale = "Pilot override must be recognized within 100ms +/- 5ms per DO-178C Section 6.3.4 "
                                     "to ensure immediate pilot authority for flight safety";
    pilot_override_band.traced_requirements = "PR-AFDM-05,SR-FCC-01";

    status = registerToleranceBand(pilot_override_band);
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::CERTIFICATION, "Failed to register pilot override tolerance band");
        return status;
    }

    TimingToleranceBand mode_engagement_band;
    mode_engagement_band.requirement_id = "PR-AFDM-01";
    mode_engagement_band.requirement_name = "Mode Engagement Time";
    mode_engagement_band.target_time_ms = CriticalTimingTolerances::MODE_ENGAGEMENT_TARGET_MS;
    mode_engagement_band.band_type = ToleranceBandType::ABSOLUTE_SYMMETRIC;
    mode_engagement_band.upper_absolute_tolerance_ms = CriticalTimingTolerances::MODE_ENGAGEMENT_TOLERANCE_MS;
    mode_engagement_band.lower_absolute_tolerance_ms = -CriticalTimingTolerances::MODE_ENGAGEMENT_TOLERANCE_MS;
    mode_engagement_band.upper_percentage_tolerance = 0.0;
    mode_engagement_band.lower_percentage_tolerance = 0.0;
    mode_engagement_band.enforcement_mode = ToleranceEnforcementMode::WARNING_THEN_FAIL;
    mode_engagement_band.dal_level = CertificationLevel::DAL_B;
    mode_engagement_band.max_consecutive_violations = 5;
    mode_engagement_band.max_violation_rate_percent = 0.5;
    mode_engagement_band.rationale = "Mode engagement must occur within 1 second +/- 50ms per PR-AFDM-01 "
                                      "to meet pilot expectation and safety requirements";
    mode_engagement_band.traced_requirements = "PR-AFDM-01,SR-AFDM-01";

    status = registerToleranceBand(mode_engagement_band);
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::CERTIFICATION, "Failed to register mode engagement tolerance band");
        return status;
    }

    TimingToleranceBand sensor_discrepancy_band;
    sensor_discrepancy_band.requirement_id = "SR-FCC-03";
    sensor_discrepancy_band.requirement_name = "Sensor Discrepancy Detection";
    sensor_discrepancy_band.target_time_ms = CriticalTimingTolerances::SENSOR_DISCREPANCY_TARGET_MS;
    sensor_discrepancy_band.band_type = ToleranceBandType::ABSOLUTE_SYMMETRIC;
    sensor_discrepancy_band.upper_absolute_tolerance_ms = CriticalTimingTolerances::SENSOR_DISCREPANCY_TOLERANCE_MS;
    sensor_discrepancy_band.lower_absolute_tolerance_ms = -CriticalTimingTolerances::SENSOR_DISCREPANCY_TOLERANCE_MS;
    sensor_discrepancy_band.upper_percentage_tolerance = 0.0;
    sensor_discrepancy_band.lower_percentage_tolerance = 0.0;
    sensor_discrepancy_band.enforcement_mode = ToleranceEnforcementMode::STRICT;
    sensor_discrepancy_band.dal_level = CertificationLevel::DAL_A;
    sensor_discrepancy_band.max_consecutive_violations = CriticalTimingTolerances::DEFAULT_MAX_CONSECUTIVE_VIOLATIONS;
    sensor_discrepancy_band.max_violation_rate_percent = CriticalTimingTolerances::DEFAULT_MAX_VIOLATION_RATE_PERCENT;
    sensor_discrepancy_band.rationale = "Sensor discrepancies must be detected within 100ms +/- 5ms per SR-FCC-03 "
                                         "to enable timely fault mitigation";
    sensor_discrepancy_band.traced_requirements = "SR-FCC-03,SR-FCC-04";

    status = registerToleranceBand(sensor_discrepancy_band);
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::CERTIFICATION, "Failed to register sensor discrepancy tolerance band");
        return status;
    }

    TimingToleranceBand watchdog_band;
    watchdog_band.requirement_id = "SR-FCC-08";
    watchdog_band.requirement_name = "Watchdog Detection";
    watchdog_band.target_time_ms = CriticalTimingTolerances::WATCHDOG_DETECTION_TARGET_MS;
    watchdog_band.band_type = ToleranceBandType::ABSOLUTE_SYMMETRIC;
    watchdog_band.upper_absolute_tolerance_ms = CriticalTimingTolerances::WATCHDOG_DETECTION_TOLERANCE_MS;
    watchdog_band.lower_absolute_tolerance_ms = -CriticalTimingTolerances::WATCHDOG_DETECTION_TOLERANCE_MS;
    watchdog_band.upper_percentage_tolerance = 0.0;
    watchdog_band.lower_percentage_tolerance = 0.0;
    watchdog_band.enforcement_mode = ToleranceEnforcementMode::STRICT;
    watchdog_band.dal_level = CertificationLevel::DAL_A;
    watchdog_band.max_consecutive_violations = 1;
    watchdog_band.max_violation_rate_percent = 0.01;
    watchdog_band.rationale = "Watchdog must detect software lockup within 50ms +/- 2.5ms per SR-FCC-08 "
                               "to prevent uncontrolled system behavior";
    watchdog_band.traced_requirements = "SR-FCC-08,SR-FCC-09";

    status = registerToleranceBand(watchdog_band);
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::CERTIFICATION, "Failed to register watchdog tolerance band");
        return status;
    }

    AP_LOG_INFO(Subsystem::CERTIFICATION, "Initialized " + std::to_string(tolerance_bands_.size()) +
                                           " default timing tolerance specifications");

    return StatusCode::OK;
}

StatusCode TimingToleranceSpecification::registerToleranceBand(const TimingToleranceBand& tolerance_band) {
    if (!tolerance_band.isValid()) {
        AP_LOG_ERROR(Subsystem::CERTIFICATION, "Invalid tolerance band configuration for " +
                                                tolerance_band.requirement_id);
        return StatusCode::INVALID_PARAMETER;
    }

    tolerance_bands_[tolerance_band.requirement_id] = tolerance_band;

    ToleranceStatistics initial_stats;
    initial_stats.requirement_id = tolerance_band.requirement_id;
    initial_stats.total_validations = 0;
    initial_stats.total_violations = 0;
    initial_stats.violation_rate_percent = 0.0;
    initial_stats.max_consecutive_violations = 0;
    initial_stats.worst_case_deviation_ms = 0.0;
    initial_stats.best_case_deviation_ms = 0.0;
    initial_stats.mean_deviation_ms = 0.0;
    initial_stats.std_deviation_ms = 0.0;
    initial_stats.percentile_95_ms = 0.0;
    initial_stats.percentile_99_ms = 0.0;
    initial_stats.meets_certification_criteria = true;
    initial_stats.certification_status = "COMPLIANT";

    statistics_[tolerance_band.requirement_id] = initial_stats;
    consecutive_violation_counts_[tolerance_band.requirement_id] = 0;

    AP_LOG_INFO(Subsystem::CERTIFICATION,
                "Registered tolerance band: " + tolerance_band.requirement_id +
                " target=" + std::to_string(tolerance_band.target_time_ms) + "ms" +
                " tolerance=+" + std::to_string(tolerance_band.upper_absolute_tolerance_ms) +
                "/" + std::to_string(tolerance_band.lower_absolute_tolerance_ms) + "ms");

    return StatusCode::OK;
}

std::optional<TimingToleranceBand> TimingToleranceSpecification::getToleranceBand(
    const std::string& requirement_id) const {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = tolerance_bands_.find(requirement_id);
    if (it != tolerance_bands_.end()) {
        return it->second;
    }
    return std::nullopt;
}

ToleranceValidationResult TimingToleranceSpecification::validateTiming(
    const std::string& requirement_id,
    Milliseconds measured_value_ms,
    const std::string& context) {

    std::lock_guard<std::mutex> lock(mutex_);

    ToleranceValidationResult result;
    result.requirement_id = requirement_id;
    result.measured_value_ms = measured_value_ms;
    result.validation_time = std::chrono::steady_clock::now();
    result.validation_context = context;

    auto it = tolerance_bands_.find(requirement_id);
    if (it == tolerance_bands_.end()) {
        result.within_tolerance = false;
        result.violation_type = "REQUIREMENT_NOT_FOUND";
        return result;
    }

    const TimingToleranceBand& band = it->second;
    result.target_value_ms = band.target_time_ms;
    result.deviation_ms = measured_value_ms - band.target_time_ms;
    result.deviation_percentage = (band.target_time_ms > 0)
        ? (result.deviation_ms / band.target_time_ms) * 100.0
        : 0.0;

    Milliseconds upper_limit = band.getUpperLimit();
    Milliseconds lower_limit = band.getLowerLimit();

    if (measured_value_ms > upper_limit) {
        result.within_tolerance = false;
        result.violation_type = "UPPER_EXCEEDED";
        result.margin_to_limit_ms = upper_limit - measured_value_ms;
    } else if (measured_value_ms < lower_limit) {
        result.within_tolerance = false;
        result.violation_type = "LOWER_EXCEEDED";
        result.margin_to_limit_ms = measured_value_ms - lower_limit;
    } else {
        result.within_tolerance = true;
        result.violation_type = "NONE";
        Milliseconds upper_margin = upper_limit - measured_value_ms;
        Milliseconds lower_margin = measured_value_ms - lower_limit;
        result.margin_to_limit_ms = std::min(upper_margin, lower_margin);
    }

    double warning_upper = band.target_time_ms +
        (band.upper_absolute_tolerance_ms * warning_threshold_);
    double warning_lower = band.target_time_ms +
        (band.lower_absolute_tolerance_ms * warning_threshold_);

    result.within_warning_threshold = (measured_value_ms <= warning_upper &&
                                        measured_value_ms >= warning_lower);

    updateStatistics(requirement_id, result);

    return result;
}

bool TimingToleranceSpecification::isWithinTolerance(
    const std::string& requirement_id,
    Milliseconds measured_value_ms) const {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = tolerance_bands_.find(requirement_id);
    if (it == tolerance_bands_.end()) {
        return false;
    }

    const TimingToleranceBand& band = it->second;
    Milliseconds upper_limit = band.getUpperLimit();
    Milliseconds lower_limit = band.getLowerLimit();

    return (measured_value_ms <= upper_limit && measured_value_ms >= lower_limit);
}

Milliseconds TimingToleranceSpecification::getMarginToLimit(
    const std::string& requirement_id,
    Milliseconds measured_value_ms) const {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = tolerance_bands_.find(requirement_id);
    if (it == tolerance_bands_.end()) {
        return 0.0;
    }

    const TimingToleranceBand& band = it->second;
    Milliseconds upper_limit = band.getUpperLimit();
    Milliseconds lower_limit = band.getLowerLimit();

    if (measured_value_ms > upper_limit) {
        return upper_limit - measured_value_ms;
    } else if (measured_value_ms < lower_limit) {
        return measured_value_ms - lower_limit;
    } else {
        Milliseconds upper_margin = upper_limit - measured_value_ms;
        Milliseconds lower_margin = measured_value_ms - lower_limit;
        return std::min(upper_margin, lower_margin);
    }
}

ToleranceViolationRecord TimingToleranceSpecification::recordViolation(
    const std::string& requirement_id,
    Milliseconds measured_value_ms,
    const std::string& system_state,
    const std::string& operational_conditions) {

    std::lock_guard<std::mutex> lock(mutex_);

    ToleranceViolationRecord record;
    record.requirement_id = requirement_id;
    record.measured_value_ms = measured_value_ms;
    record.violation_time = std::chrono::steady_clock::now();
    record.system_state = system_state;
    record.operational_conditions = operational_conditions;

    auto it = tolerance_bands_.find(requirement_id);
    if (it == tolerance_bands_.end()) {
        record.target_value_ms = 0.0;
        record.deviation_ms = 0.0;
        record.upper_limit_ms = 0.0;
        record.lower_limit_ms = 0.0;
        record.consecutive_violation_count = 0;
        record.recommended_action = "Unknown requirement ID";
        record.certification_impact = false;
        return record;
    }

    const TimingToleranceBand& band = it->second;
    record.target_value_ms = band.target_time_ms;
    record.deviation_ms = measured_value_ms - band.target_time_ms;
    record.upper_limit_ms = band.getUpperLimit();
    record.lower_limit_ms = band.getLowerLimit();

    consecutive_violation_counts_[requirement_id]++;
    record.consecutive_violation_count = consecutive_violation_counts_[requirement_id];

    record.recommended_action = generateRecommendedAction(requirement_id, record.deviation_ms);
    record.certification_impact = checkCertificationImpact(requirement_id);

    if (violation_records_.size() >= MAX_VIOLATION_RECORDS) {
        violation_records_.erase(violation_records_.begin());
    }
    violation_records_.push_back(record);

    AP_LOG_WARNING(Subsystem::CERTIFICATION,
                   "Timing tolerance violation: " + requirement_id +
                   " measured=" + std::to_string(measured_value_ms) + "ms" +
                   " target=" + std::to_string(band.target_time_ms) + "ms" +
                   " deviation=" + std::to_string(record.deviation_ms) + "ms" +
                   " consecutive=" + std::to_string(record.consecutive_violation_count));

    return record;
}

ToleranceStatistics TimingToleranceSpecification::getStatistics(
    const std::string& requirement_id) const {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = statistics_.find(requirement_id);
    if (it != statistics_.end()) {
        return it->second;
    }

    ToleranceStatistics empty_stats;
    empty_stats.requirement_id = requirement_id;
    return empty_stats;
}

std::map<std::string, TimingToleranceBand> TimingToleranceSpecification::getAllToleranceBands() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return tolerance_bands_;
}

std::vector<ToleranceViolationRecord> TimingToleranceSpecification::getViolationRecords() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return violation_records_;
}

bool TimingToleranceSpecification::meetsCertificationCriteria() const {
    std::lock_guard<std::mutex> lock(mutex_);

    for (const auto& [req_id, stats] : statistics_) {
        if (!stats.meets_certification_criteria) {
            return false;
        }
    }
    return true;
}

std::string TimingToleranceSpecification::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;

    report << "TIMING TOLERANCE SPECIFICATION CERTIFICATION REPORT\n";
    report << "====================================================\n\n";

    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    report << "Generated: " << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S") << "\n";
    report << "DAL Level: " << static_cast<int>(dal_level_) << "\n\n";

    report << "1. TIMING TOLERANCE SPECIFICATIONS\n";
    report << "-----------------------------------\n\n";

    for (const auto& [req_id, band] : tolerance_bands_) {
        report << "Requirement: " << req_id << " (" << band.requirement_name << ")\n";
        report << "  Target Time: " << std::fixed << std::setprecision(1) << band.target_time_ms << " ms\n";
        report << "  Upper Tolerance: +" << band.upper_absolute_tolerance_ms << " ms\n";
        report << "  Lower Tolerance: " << band.lower_absolute_tolerance_ms << " ms\n";
        report << "  Upper Limit: " << band.getUpperLimit() << " ms\n";
        report << "  Lower Limit: " << band.getLowerLimit() << " ms\n";
        report << "  DAL Level: " << static_cast<int>(band.dal_level) << "\n";
        report << "  Enforcement: ";
        switch (band.enforcement_mode) {
            case ToleranceEnforcementMode::STRICT:
                report << "STRICT\n";
                break;
            case ToleranceEnforcementMode::WARNING_THEN_FAIL:
                report << "WARNING_THEN_FAIL\n";
                break;
            case ToleranceEnforcementMode::STATISTICAL:
                report << "STATISTICAL\n";
                break;
            case ToleranceEnforcementMode::ADAPTIVE:
                report << "ADAPTIVE\n";
                break;
        }
        report << "  Max Consecutive Violations: " << band.max_consecutive_violations << "\n";
        report << "  Max Violation Rate: " << band.max_violation_rate_percent << "%\n";
        report << "  Traced Requirements: " << band.traced_requirements << "\n";
        report << "  Rationale: " << band.rationale << "\n\n";
    }

    report << "2. VALIDATION STATISTICS\n";
    report << "------------------------\n\n";

    for (const auto& [req_id, stats] : statistics_) {
        report << "Requirement: " << req_id << "\n";
        report << "  Total Validations: " << stats.total_validations << "\n";
        report << "  Total Violations: " << stats.total_violations << "\n";
        report << "  Violation Rate: " << std::fixed << std::setprecision(3)
               << stats.violation_rate_percent << "%\n";
        report << "  Max Consecutive Violations: " << stats.max_consecutive_violations << "\n";
        report << "  Worst Case Deviation: " << stats.worst_case_deviation_ms << " ms\n";
        report << "  Best Case Deviation: " << stats.best_case_deviation_ms << " ms\n";
        report << "  Mean Deviation: " << stats.mean_deviation_ms << " ms\n";
        report << "  Std Deviation: " << stats.std_deviation_ms << " ms\n";
        report << "  95th Percentile: " << stats.percentile_95_ms << " ms\n";
        report << "  99th Percentile: " << stats.percentile_99_ms << " ms\n";
        report << "  Certification Status: " << stats.certification_status << "\n\n";
    }

    report << "3. VIOLATION RECORDS (Last " << std::min(violation_records_.size(), size_t(10)) << ")\n";
    report << "--------------------\n\n";

    size_t start_idx = violation_records_.size() > 10 ? violation_records_.size() - 10 : 0;
    for (size_t i = start_idx; i < violation_records_.size(); ++i) {
        const auto& record = violation_records_[i];
        report << "Violation #" << (i + 1) << ":\n";
        report << "  Requirement: " << record.requirement_id << "\n";
        report << "  Measured: " << record.measured_value_ms << " ms\n";
        report << "  Target: " << record.target_value_ms << " ms\n";
        report << "  Deviation: " << record.deviation_ms << " ms\n";
        report << "  Limits: [" << record.lower_limit_ms << ", " << record.upper_limit_ms << "] ms\n";
        report << "  System State: " << record.system_state << "\n";
        report << "  Conditions: " << record.operational_conditions << "\n";
        report << "  Certification Impact: " << (record.certification_impact ? "YES" : "NO") << "\n";
        report << "  Recommended Action: " << record.recommended_action << "\n\n";
    }

    report << "4. CERTIFICATION COMPLIANCE SUMMARY\n";
    report << "------------------------------------\n\n";

    bool overall_compliant = true;
    for (const auto& [req_id, stats] : statistics_) {
        report << req_id << ": " << stats.certification_status << "\n";
        if (!stats.meets_certification_criteria) {
            overall_compliant = false;
        }
    }

    report << "\nOVERALL STATUS: " << (overall_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";

    return report.str();
}

StatusCode TimingToleranceSpecification::exportSpecification(
    const std::string& filename,
    const std::string& format) const {

    std::lock_guard<std::mutex> lock(mutex_);

    if (format == "CSV") {
        std::ofstream file(filename);
        if (!file.is_open()) {
            return StatusCode::FILE_NOT_FOUND;
        }

        file << "Requirement_ID,Requirement_Name,Target_ms,Upper_Tolerance_ms,Lower_Tolerance_ms,"
             << "Upper_Limit_ms,Lower_Limit_ms,DAL_Level,Enforcement_Mode,"
             << "Max_Consecutive_Violations,Max_Violation_Rate_Percent,Traced_Requirements\n";

        for (const auto& [req_id, band] : tolerance_bands_) {
            file << req_id << ","
                 << "\"" << band.requirement_name << "\","
                 << band.target_time_ms << ","
                 << band.upper_absolute_tolerance_ms << ","
                 << band.lower_absolute_tolerance_ms << ","
                 << band.getUpperLimit() << ","
                 << band.getLowerLimit() << ","
                 << static_cast<int>(band.dal_level) << ","
                 << static_cast<int>(band.enforcement_mode) << ","
                 << band.max_consecutive_violations << ","
                 << band.max_violation_rate_percent << ","
                 << "\"" << band.traced_requirements << "\"\n";
        }

        file.close();
        return StatusCode::OK;
    } else if (format == "JSON") {
        std::ofstream file(filename);
        if (!file.is_open()) {
            return StatusCode::FILE_NOT_FOUND;
        }

        file << "{\n  \"timing_tolerances\": [\n";

        bool first = true;
        for (const auto& [req_id, band] : tolerance_bands_) {
            if (!first) file << ",\n";
            first = false;

            file << "    {\n";
            file << "      \"requirement_id\": \"" << req_id << "\",\n";
            file << "      \"requirement_name\": \"" << band.requirement_name << "\",\n";
            file << "      \"target_time_ms\": " << band.target_time_ms << ",\n";
            file << "      \"upper_tolerance_ms\": " << band.upper_absolute_tolerance_ms << ",\n";
            file << "      \"lower_tolerance_ms\": " << band.lower_absolute_tolerance_ms << ",\n";
            file << "      \"upper_limit_ms\": " << band.getUpperLimit() << ",\n";
            file << "      \"lower_limit_ms\": " << band.getLowerLimit() << ",\n";
            file << "      \"dal_level\": " << static_cast<int>(band.dal_level) << ",\n";
            file << "      \"rationale\": \"" << band.rationale << "\"\n";
            file << "    }";
        }

        file << "\n  ]\n}\n";
        file.close();
        return StatusCode::OK;
    }

    return StatusCode::NOT_IMPLEMENTED;
}

void TimingToleranceSpecification::resetStatistics() {
    std::lock_guard<std::mutex> lock(mutex_);

    for (auto& [req_id, stats] : statistics_) {
        stats.total_validations = 0;
        stats.total_violations = 0;
        stats.violation_rate_percent = 0.0;
        stats.max_consecutive_violations = 0;
        stats.worst_case_deviation_ms = 0.0;
        stats.best_case_deviation_ms = 0.0;
        stats.mean_deviation_ms = 0.0;
        stats.std_deviation_ms = 0.0;
        stats.percentile_95_ms = 0.0;
        stats.percentile_99_ms = 0.0;
        stats.meets_certification_criteria = true;
        stats.certification_status = "COMPLIANT";
    }

    violation_records_.clear();

    for (auto& [req_id, count] : consecutive_violation_counts_) {
        count = 0;
    }
}

void TimingToleranceSpecification::setWarningThreshold(double threshold) {
    if (threshold > 0.0 && threshold < 1.0) {
        warning_threshold_ = threshold;
    }
}

void TimingToleranceSpecification::setCriticalThreshold(double threshold) {
    if (threshold > 0.0 && threshold < 1.0) {
        critical_threshold_ = threshold;
    }
}

TimingToleranceBand TimingToleranceSpecification::getFEPInterventionToleranceBand() {
    TimingToleranceBand band;
    band.requirement_id = "PR-FEP-01";
    band.requirement_name = "FEP Intervention Timing";
    band.target_time_ms = CriticalTimingTolerances::FEP_INTERVENTION_TARGET_MS;
    band.band_type = ToleranceBandType::ABSOLUTE_SYMMETRIC;
    band.upper_absolute_tolerance_ms = CriticalTimingTolerances::FEP_INTERVENTION_TOLERANCE_MS;
    band.lower_absolute_tolerance_ms = -CriticalTimingTolerances::FEP_INTERVENTION_TOLERANCE_MS;
    band.upper_percentage_tolerance = 0.0;
    band.lower_percentage_tolerance = 0.0;
    band.enforcement_mode = ToleranceEnforcementMode::STRICT;
    band.dal_level = CertificationLevel::DAL_A;
    band.max_consecutive_violations = CriticalTimingTolerances::DEFAULT_MAX_CONSECUTIVE_VIOLATIONS;
    band.max_violation_rate_percent = CriticalTimingTolerances::DEFAULT_MAX_VIOLATION_RATE_PERCENT;
    band.rationale = "FEP must detect envelope exceedance and initiate override within 200ms +/- 10ms. "
                      "The 10ms tolerance (5% of target) accounts for WCET analysis uncertainty, "
                      "measurement jitter, and system clock resolution per DO-178C Section 6.3.4. "
                      "Upper limit 210ms ensures timely protection activation. "
                      "Lower limit 190ms ensures consistent timing behavior.";
    band.traced_requirements = "PR-FEP-01,SR-FEP-01,VR-FEP-04,CR-PT-01";
    return band;
}

TimingToleranceBand TimingToleranceSpecification::getFCCCycleToleranceBand() {
    TimingToleranceBand band;
    band.requirement_id = "PR-FCC-01";
    band.requirement_name = "FCC Iteration Cycle Time";
    band.target_time_ms = CriticalTimingTolerances::FCC_CYCLE_TARGET_MS;
    band.band_type = ToleranceBandType::ABSOLUTE_SYMMETRIC;
    band.upper_absolute_tolerance_ms = CriticalTimingTolerances::FCC_CYCLE_TOLERANCE_MS;
    band.lower_absolute_tolerance_ms = -CriticalTimingTolerances::FCC_CYCLE_TOLERANCE_MS;
    band.upper_percentage_tolerance = 0.0;
    band.lower_percentage_tolerance = 0.0;
    band.enforcement_mode = ToleranceEnforcementMode::STRICT;
    band.dal_level = CertificationLevel::DAL_A;
    band.max_consecutive_violations = CriticalTimingTolerances::DEFAULT_MAX_CONSECUTIVE_VIOLATIONS;
    band.max_violation_rate_percent = CriticalTimingTolerances::DEFAULT_MAX_VIOLATION_RATE_PERCENT;
    band.rationale = "FCC must complete each iteration within 20ms +/- 1ms under all operating conditions. "
                      "The 1ms tolerance (5% of target) accounts for RTOS scheduling jitter, "
                      "interrupt handling latency, and cache effects per DO-178C Section 6.3.4. "
                      "Upper limit 21ms maintains 50Hz nominal update rate stability.";
    band.traced_requirements = "PR-FCC-01,VR-FCC-03,CR-PT-01,DR-FCC-04";
    return band;
}

TimingToleranceBand TimingToleranceSpecification::getChannelFailoverToleranceBand() {
    TimingToleranceBand band;
    band.requirement_id = "SR-FCC-06";
    band.requirement_name = "Channel Failover Time";
    band.target_time_ms = CriticalTimingTolerances::CHANNEL_FAILOVER_TARGET_MS;
    band.band_type = ToleranceBandType::ABSOLUTE_SYMMETRIC;
    band.upper_absolute_tolerance_ms = CriticalTimingTolerances::CHANNEL_FAILOVER_TOLERANCE_MS;
    band.lower_absolute_tolerance_ms = -CriticalTimingTolerances::CHANNEL_FAILOVER_TOLERANCE_MS;
    band.upper_percentage_tolerance = 0.0;
    band.lower_percentage_tolerance = 0.0;
    band.enforcement_mode = ToleranceEnforcementMode::STRICT;
    band.dal_level = CertificationLevel::DAL_A;
    band.max_consecutive_violations = 1;
    band.max_violation_rate_percent = 0.0;
    band.rationale = "Failed channels must be detected and isolated within 200ms +/- 10ms. "
                      "The 10ms tolerance accounts for cross-channel communication delays, "
                      "voting algorithm execution time, and redundancy management overhead "
                      "per DO-178C Section 6.3.4 and ARP4754A fault tolerance requirements.";
    band.traced_requirements = "SR-FCC-06,SR-FCC-05,VR-FCC-04,CR-SYS-05";
    return band;
}

TimingToleranceBand TimingToleranceSpecification::getSensorLatencyToleranceBand() {
    TimingToleranceBand band;
    band.requirement_id = "PR-FCC-02";
    band.requirement_name = "Sensor to Actuator Latency";
    band.target_time_ms = CriticalTimingTolerances::SENSOR_LATENCY_TARGET_MS;
    band.band_type = ToleranceBandType::ABSOLUTE_SYMMETRIC;
    band.upper_absolute_tolerance_ms = CriticalTimingTolerances::SENSOR_LATENCY_TOLERANCE_MS;
    band.lower_absolute_tolerance_ms = -CriticalTimingTolerances::SENSOR_LATENCY_TOLERANCE_MS;
    band.upper_percentage_tolerance = 0.0;
    band.lower_percentage_tolerance = 0.0;
    band.enforcement_mode = ToleranceEnforcementMode::WARNING_THEN_FAIL;
    band.dal_level = CertificationLevel::DAL_A;
    band.max_consecutive_violations = CriticalTimingTolerances::DEFAULT_MAX_CONSECUTIVE_VIOLATIONS;
    band.max_violation_rate_percent = CriticalTimingTolerances::DEFAULT_MAX_VIOLATION_RATE_PERCENT;
    band.rationale = "Total loop delay from sensor input to actuator command must not exceed 40ms +/- 2ms. "
                      "The 2ms tolerance (5% of target) accounts for ARINC 429 bus timing variability, "
                      "sensor fusion algorithm complexity, and actuator command processing "
                      "per DO-178C Section 6.3.4.";
    band.traced_requirements = "PR-FCC-02,IR-FCC-01,IR-FCC-02,PR-SIF-04";
    return band;
}

void TimingToleranceSpecification::updateStatistics(
    const std::string& requirement_id,
    const ToleranceValidationResult& result) {

    auto it = statistics_.find(requirement_id);
    if (it == statistics_.end()) {
        return;
    }

    ToleranceStatistics& stats = it->second;
    stats.total_validations++;

    double deviation = std::abs(result.deviation_ms);

    if (stats.total_validations == 1) {
        stats.worst_case_deviation_ms = deviation;
        stats.best_case_deviation_ms = deviation;
        stats.mean_deviation_ms = deviation;
        stats.std_deviation_ms = 0.0;
    } else {
        if (deviation > stats.worst_case_deviation_ms) {
            stats.worst_case_deviation_ms = deviation;
        }
        if (deviation < stats.best_case_deviation_ms) {
            stats.best_case_deviation_ms = deviation;
        }

        double delta = deviation - stats.mean_deviation_ms;
        stats.mean_deviation_ms += delta / stats.total_validations;

        double delta2 = deviation - stats.mean_deviation_ms;
        double variance = ((stats.total_validations - 1) * stats.std_deviation_ms * stats.std_deviation_ms +
                          delta * delta2) / stats.total_validations;
        stats.std_deviation_ms = std::sqrt(variance);
    }

    stats.percentile_95_ms = stats.mean_deviation_ms + 1.645 * stats.std_deviation_ms;
    stats.percentile_99_ms = stats.mean_deviation_ms + 2.326 * stats.std_deviation_ms;

    if (!result.within_tolerance) {
        stats.total_violations++;
        consecutive_violation_counts_[requirement_id]++;

        if (consecutive_violation_counts_[requirement_id] > stats.max_consecutive_violations) {
            stats.max_consecutive_violations = consecutive_violation_counts_[requirement_id];
        }
    } else {
        consecutive_violation_counts_[requirement_id] = 0;
    }

    stats.violation_rate_percent = (stats.total_validations > 0)
        ? (100.0 * stats.total_violations) / stats.total_validations
        : 0.0;

    auto band_it = tolerance_bands_.find(requirement_id);
    if (band_it != tolerance_bands_.end()) {
        const TimingToleranceBand& band = band_it->second;

        bool consecutive_ok = (stats.max_consecutive_violations <= band.max_consecutive_violations);
        bool rate_ok = (stats.violation_rate_percent <= band.max_violation_rate_percent);

        stats.meets_certification_criteria = consecutive_ok && rate_ok;
        stats.certification_status = stats.meets_certification_criteria ? "COMPLIANT" : "NON-COMPLIANT";
    }
}

bool TimingToleranceSpecification::checkCertificationImpact(const std::string& requirement_id) const {
    auto stats_it = statistics_.find(requirement_id);
    auto band_it = tolerance_bands_.find(requirement_id);

    if (stats_it == statistics_.end() || band_it == tolerance_bands_.end()) {
        return true;
    }

    const ToleranceStatistics& stats = stats_it->second;
    const TimingToleranceBand& band = band_it->second;

    auto consecutive_it = consecutive_violation_counts_.find(requirement_id);
    size_t consecutive = (consecutive_it != consecutive_violation_counts_.end())
        ? consecutive_it->second : 0;

    if (consecutive >= band.max_consecutive_violations) {
        return true;
    }

    if (stats.violation_rate_percent >= band.max_violation_rate_percent * 0.9) {
        return true;
    }

    if (band.dal_level == CertificationLevel::DAL_A) {
        return true;
    }

    return false;
}

std::string TimingToleranceSpecification::generateRecommendedAction(
    const std::string& requirement_id,
    Milliseconds deviation_ms) const {

    std::ostringstream action;

    auto band_it = tolerance_bands_.find(requirement_id);
    if (band_it == tolerance_bands_.end()) {
        return "Unknown requirement. Review timing tolerance configuration.";
    }

    const TimingToleranceBand& band = band_it->second;
    double deviation_percent = (band.target_time_ms > 0)
        ? std::abs(deviation_ms / band.target_time_ms) * 100.0
        : 0.0;

    if (deviation_ms > 0) {
        action << "Timing exceeded upper limit by " << std::fixed << std::setprecision(2)
               << (deviation_ms - band.upper_absolute_tolerance_ms) << "ms ("
               << deviation_percent << "% of target). ";

        if (deviation_percent > 20.0) {
            action << "CRITICAL: Investigate system load, optimize execution paths, "
                   << "verify WCET analysis assumptions.";
        } else if (deviation_percent > 10.0) {
            action << "Review task scheduling, check for interrupt interference, "
                   << "verify cache behavior.";
        } else {
            action << "Minor exceedance. Monitor for patterns, consider adjusting "
                   << "tolerance if analysis supports it.";
        }
    } else {
        action << "Timing below lower limit by " << std::fixed << std::setprecision(2)
               << std::abs(deviation_ms + band.lower_absolute_tolerance_ms) << "ms. ";
        action << "Verify measurement accuracy and check for early termination conditions.";
    }

    return action.str();
}

} // namespace ap
