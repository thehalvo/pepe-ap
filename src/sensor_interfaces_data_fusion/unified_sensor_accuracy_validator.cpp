/**
 * @file unified_sensor_accuracy_validator.cpp
 * @brief Implementation of Unified Sensor Accuracy Validator per DR-SIF-01
 *
 * DAL: B (hazardous failure condition for sensor data affecting flight control)
 */

#include "unified_sensor_accuracy_validator.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <sstream>
#include <iomanip>
#include <fstream>

namespace ap {

namespace {
    constexpr double EARTH_RADIUS_METERS = 6371000.0;
    constexpr double DEG_TO_RAD = M_PI / 180.0;
}

UnifiedSensorAccuracyValidator::UnifiedSensorAccuracyValidator(const UnifiedValidatorConfig& config)
    : config_(config)
    , core_validator_(std::make_unique<SensorAccuracyValidation>())
    , validation_start_time_(std::chrono::steady_clock::now())
{
    initializeComplianceStats();
}

StatusCode UnifiedSensorAccuracyValidator::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_.load()) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    validation_manager_ = std::make_unique<SensorValidationManager>();

    initializeComplianceStats();
    validation_start_time_ = std::chrono::steady_clock::now();
    total_validations_.store(0);
    total_violations_.store(0);
    initialized_.store(true);

    return StatusCode::OK;
}

void UnifiedSensorAccuracyValidator::initializeComplianceStats() {
    std::vector<std::pair<AccuracyRequirement, std::pair<std::string, double>>> requirements = {
        {AccuracyRequirement::PR_SIF_02_AIRSPEED, {"PR-SIF-02", config_.airspeed_tolerance_knots}},
        {AccuracyRequirement::PR_SIF_03_GPS_POSITION, {"PR-SIF-03", config_.gps_position_tolerance_meters}},
        {AccuracyRequirement::PR_SIF_06_ROLL, {"PR-SIF-06-ROLL", config_.roll_tolerance_degrees}},
        {AccuracyRequirement::PR_SIF_06_PITCH, {"PR-SIF-06-PITCH", config_.pitch_tolerance_degrees}},
        {AccuracyRequirement::PR_SIF_07_HEADING, {"PR-SIF-07", config_.heading_tolerance_degrees}},
        {AccuracyRequirement::PR_FCC_03_ALTITUDE_HOLD, {"PR-FCC-03", config_.altitude_hold_tolerance_feet}},
        {AccuracyRequirement::PR_FCC_04_HEADING_HOLD, {"PR-FCC-04", config_.heading_hold_tolerance_degrees}},
        {AccuracyRequirement::PR_FEP_02_AOA, {"PR-FEP-02", config_.aoa_tolerance_degrees}},
        {AccuracyRequirement::PR_SP_06_STALL_WARNING, {"PR-SP-06", config_.stall_warning_tolerance_degrees}}
    };

    for (const auto& [req, info] : requirements) {
        RequirementComplianceStats stats{};
        stats.requirement = req;
        stats.requirement_id = info.first;
        stats.tolerance = info.second;
        stats.total_validations = 0;
        stats.validations_within_tolerance = 0;
        stats.validations_out_of_tolerance = 0;
        stats.compliance_percentage = 100.0;
        stats.mean_error = 0.0;
        stats.std_deviation = 0.0;
        stats.max_error = 0.0;
        stats.min_error = std::numeric_limits<double>::max();
        stats.rms_error = 0.0;
        stats.percentile_95_error = 0.0;
        stats.error_trend = 0.0;
        stats.degrading_trend = false;
        stats.worst_case_error = 0.0;
        stats.certification_sample_count = 0;
        stats.sufficient_samples_for_certification = false;

        compliance_stats_[req] = stats;
        validation_history_[req] = std::deque<AccuracyValidationResult>();
    }
}

std::vector<AccuracyValidationResult> UnifiedSensorAccuracyValidator::validateAllAccuracy(
    const SensorData& sensor_data,
    const SensorData* reference_data) {

    std::vector<AccuracyValidationResult> results;

    if (!reference_data) {
        return results;
    }

    if (sensor_data.airspeed_valid && reference_data->airspeed_valid) {
        results.push_back(validateAirspeedAccuracy(
            sensor_data.airspeed_knots,
            reference_data->airspeed_knots
        ));
    }

    if (sensor_data.gps_valid && reference_data->gps_valid) {
        results.push_back(validateGPSPositionAccuracy(
            sensor_data.gps_latitude_deg,
            sensor_data.gps_longitude_deg,
            reference_data->gps_latitude_deg,
            reference_data->gps_longitude_deg
        ));
    }

    if (sensor_data.attitude_valid && reference_data->attitude_valid) {
        results.push_back(validateRollAccuracy(
            sensor_data.attitude.roll,
            reference_data->attitude.roll
        ));
        results.push_back(validatePitchAccuracy(
            sensor_data.attitude.pitch,
            reference_data->attitude.pitch
        ));
        results.push_back(validateHeadingAccuracy(
            sensor_data.attitude.yaw,
            reference_data->attitude.yaw
        ));
    }

    if (sensor_data.aoa_valid && reference_data->aoa_valid) {
        results.push_back(validateAoAAccuracy(
            sensor_data.aoa_deg,
            reference_data->aoa_deg
        ));
    }

    return results;
}

AccuracyValidationResult UnifiedSensorAccuracyValidator::validateAirspeedAccuracy(
    Knots measured_airspeed,
    Knots reference_airspeed,
    const std::string& sensor_id) {

    std::lock_guard<std::mutex> lock(mutex_);

    double error = std::abs(measured_airspeed - reference_airspeed);
    bool valid = error <= config_.airspeed_tolerance_knots;

    AccuracyValidationResult result{};
    result.requirement = AccuracyRequirement::PR_SIF_02_AIRSPEED;
    result.requirement_id = "PR-SIF-02";
    result.is_valid = valid;
    result.measured_value = measured_airspeed;
    result.reference_value = reference_airspeed;
    result.error_value = error;
    result.tolerance = config_.airspeed_tolerance_knots;
    result.margin_percentage = valid ? ((config_.airspeed_tolerance_knots - error) / config_.airspeed_tolerance_knots) * 100.0 : 0.0;
    result.timestamp = std::chrono::steady_clock::now();
    result.sensor_id = sensor_id;
    result.validation_context = "Airspeed accuracy validation per PR-SIF-02";

    updateComplianceStats(result);

    if (!valid && config_.enable_violation_callbacks) {
        invokeViolationCallbacks(result);
    }

    return result;
}

AccuracyValidationResult UnifiedSensorAccuracyValidator::validateGPSPositionAccuracy(
    double measured_lat,
    double measured_lon,
    double reference_lat,
    double reference_lon,
    const std::string& sensor_id) {

    std::lock_guard<std::mutex> lock(mutex_);

    double distance = calculateGPSDistance(measured_lat, measured_lon, reference_lat, reference_lon);
    bool valid = distance <= config_.gps_position_tolerance_meters;

    AccuracyValidationResult result{};
    result.requirement = AccuracyRequirement::PR_SIF_03_GPS_POSITION;
    result.requirement_id = "PR-SIF-03";
    result.is_valid = valid;
    result.measured_value = distance;
    result.reference_value = 0.0;
    result.error_value = distance;
    result.tolerance = config_.gps_position_tolerance_meters;
    result.margin_percentage = valid ? ((config_.gps_position_tolerance_meters - distance) / config_.gps_position_tolerance_meters) * 100.0 : 0.0;
    result.timestamp = std::chrono::steady_clock::now();
    result.sensor_id = sensor_id;
    result.validation_context = "GPS horizontal position accuracy validation per PR-SIF-03";

    updateComplianceStats(result);

    if (!valid && config_.enable_violation_callbacks) {
        invokeViolationCallbacks(result);
    }

    return result;
}

AccuracyValidationResult UnifiedSensorAccuracyValidator::validateRollAccuracy(
    Degrees measured_roll,
    Degrees reference_roll,
    const std::string& sensor_id) {

    std::lock_guard<std::mutex> lock(mutex_);

    double error = std::abs(measured_roll - reference_roll);
    bool valid = error <= config_.roll_tolerance_degrees;

    AccuracyValidationResult result{};
    result.requirement = AccuracyRequirement::PR_SIF_06_ROLL;
    result.requirement_id = "PR-SIF-06-ROLL";
    result.is_valid = valid;
    result.measured_value = measured_roll;
    result.reference_value = reference_roll;
    result.error_value = error;
    result.tolerance = config_.roll_tolerance_degrees;
    result.margin_percentage = valid ? ((config_.roll_tolerance_degrees - error) / config_.roll_tolerance_degrees) * 100.0 : 0.0;
    result.timestamp = std::chrono::steady_clock::now();
    result.sensor_id = sensor_id;
    result.validation_context = "Roll estimation accuracy validation per PR-SIF-06";

    updateComplianceStats(result);

    if (!valid && config_.enable_violation_callbacks) {
        invokeViolationCallbacks(result);
    }

    return result;
}

AccuracyValidationResult UnifiedSensorAccuracyValidator::validatePitchAccuracy(
    Degrees measured_pitch,
    Degrees reference_pitch,
    const std::string& sensor_id) {

    std::lock_guard<std::mutex> lock(mutex_);

    double error = std::abs(measured_pitch - reference_pitch);
    bool valid = error <= config_.pitch_tolerance_degrees;

    AccuracyValidationResult result{};
    result.requirement = AccuracyRequirement::PR_SIF_06_PITCH;
    result.requirement_id = "PR-SIF-06-PITCH";
    result.is_valid = valid;
    result.measured_value = measured_pitch;
    result.reference_value = reference_pitch;
    result.error_value = error;
    result.tolerance = config_.pitch_tolerance_degrees;
    result.margin_percentage = valid ? ((config_.pitch_tolerance_degrees - error) / config_.pitch_tolerance_degrees) * 100.0 : 0.0;
    result.timestamp = std::chrono::steady_clock::now();
    result.sensor_id = sensor_id;
    result.validation_context = "Pitch estimation accuracy validation per PR-SIF-06";

    updateComplianceStats(result);

    if (!valid && config_.enable_violation_callbacks) {
        invokeViolationCallbacks(result);
    }

    return result;
}

AccuracyValidationResult UnifiedSensorAccuracyValidator::validateHeadingAccuracy(
    Degrees measured_heading,
    Degrees reference_heading,
    const std::string& sensor_id) {

    std::lock_guard<std::mutex> lock(mutex_);

    double diff = normalizeHeadingDifference(measured_heading - reference_heading);
    double error = std::abs(diff);
    bool valid = error <= config_.heading_tolerance_degrees;

    AccuracyValidationResult result{};
    result.requirement = AccuracyRequirement::PR_SIF_07_HEADING;
    result.requirement_id = "PR-SIF-07";
    result.is_valid = valid;
    result.measured_value = measured_heading;
    result.reference_value = reference_heading;
    result.error_value = error;
    result.tolerance = config_.heading_tolerance_degrees;
    result.margin_percentage = valid ? ((config_.heading_tolerance_degrees - error) / config_.heading_tolerance_degrees) * 100.0 : 0.0;
    result.timestamp = std::chrono::steady_clock::now();
    result.sensor_id = sensor_id;
    result.validation_context = "Heading estimation accuracy validation per PR-SIF-07";

    updateComplianceStats(result);

    if (!valid && config_.enable_violation_callbacks) {
        invokeViolationCallbacks(result);
    }

    return result;
}

AccuracyValidationResult UnifiedSensorAccuracyValidator::validateAltitudeHoldAccuracy(
    Feet target_altitude,
    Feet actual_altitude,
    FlightPhase flight_phase) {

    std::lock_guard<std::mutex> lock(mutex_);

    double error = std::abs(actual_altitude - target_altitude);
    bool valid = error <= config_.altitude_hold_tolerance_feet;

    AccuracyValidationResult result{};
    result.requirement = AccuracyRequirement::PR_FCC_03_ALTITUDE_HOLD;
    result.requirement_id = "PR-FCC-03";
    result.is_valid = valid;
    result.measured_value = actual_altitude;
    result.reference_value = target_altitude;
    result.error_value = error;
    result.tolerance = config_.altitude_hold_tolerance_feet;
    result.margin_percentage = valid ? ((config_.altitude_hold_tolerance_feet - error) / config_.altitude_hold_tolerance_feet) * 100.0 : 0.0;
    result.timestamp = std::chrono::steady_clock::now();
    result.sensor_id = "FCC_ALT_HOLD";
    result.validation_context = "Altitude hold accuracy validation per PR-FCC-03, flight phase: " +
        std::to_string(static_cast<int>(flight_phase));

    updateComplianceStats(result);

    if (!valid && config_.enable_violation_callbacks) {
        invokeViolationCallbacks(result);
    }

    return result;
}

AccuracyValidationResult UnifiedSensorAccuracyValidator::validateHeadingHoldAccuracy(
    Degrees target_heading,
    Degrees actual_heading,
    FlightPhase flight_phase) {

    std::lock_guard<std::mutex> lock(mutex_);

    double diff = normalizeHeadingDifference(actual_heading - target_heading);
    double error = std::abs(diff);
    bool valid = error <= config_.heading_hold_tolerance_degrees;

    AccuracyValidationResult result{};
    result.requirement = AccuracyRequirement::PR_FCC_04_HEADING_HOLD;
    result.requirement_id = "PR-FCC-04";
    result.is_valid = valid;
    result.measured_value = actual_heading;
    result.reference_value = target_heading;
    result.error_value = error;
    result.tolerance = config_.heading_hold_tolerance_degrees;
    result.margin_percentage = valid ? ((config_.heading_hold_tolerance_degrees - error) / config_.heading_hold_tolerance_degrees) * 100.0 : 0.0;
    result.timestamp = std::chrono::steady_clock::now();
    result.sensor_id = "FCC_HDG_HOLD";
    result.validation_context = "Heading hold accuracy validation per PR-FCC-04, flight phase: " +
        std::to_string(static_cast<int>(flight_phase));

    updateComplianceStats(result);

    if (!valid && config_.enable_violation_callbacks) {
        invokeViolationCallbacks(result);
    }

    return result;
}

AccuracyValidationResult UnifiedSensorAccuracyValidator::validateAoAAccuracy(
    Degrees measured_aoa,
    Degrees reference_aoa,
    const std::string& sensor_id) {

    std::lock_guard<std::mutex> lock(mutex_);

    double error = std::abs(measured_aoa - reference_aoa);
    bool valid = error <= config_.aoa_tolerance_degrees;

    AccuracyValidationResult result{};
    result.requirement = AccuracyRequirement::PR_FEP_02_AOA;
    result.requirement_id = "PR-FEP-02";
    result.is_valid = valid;
    result.measured_value = measured_aoa;
    result.reference_value = reference_aoa;
    result.error_value = error;
    result.tolerance = config_.aoa_tolerance_degrees;
    result.margin_percentage = valid ? ((config_.aoa_tolerance_degrees - error) / config_.aoa_tolerance_degrees) * 100.0 : 0.0;
    result.timestamp = std::chrono::steady_clock::now();
    result.sensor_id = sensor_id;
    result.validation_context = "Angle of attack accuracy validation per PR-FEP-02";

    updateComplianceStats(result);

    if (!valid && config_.enable_violation_callbacks) {
        invokeViolationCallbacks(result);
    }

    return result;
}

AccuracyValidationResult UnifiedSensorAccuracyValidator::validateStallWarningThresholdAccuracy(
    Degrees measured_stall_aoa,
    Degrees actual_stall_aoa) {

    std::lock_guard<std::mutex> lock(mutex_);

    double error = std::abs(measured_stall_aoa - actual_stall_aoa);
    bool valid = error <= config_.stall_warning_tolerance_degrees;

    AccuracyValidationResult result{};
    result.requirement = AccuracyRequirement::PR_SP_06_STALL_WARNING;
    result.requirement_id = "PR-SP-06";
    result.is_valid = valid;
    result.measured_value = measured_stall_aoa;
    result.reference_value = actual_stall_aoa;
    result.error_value = error;
    result.tolerance = config_.stall_warning_tolerance_degrees;
    result.margin_percentage = valid ? ((config_.stall_warning_tolerance_degrees - error) / config_.stall_warning_tolerance_degrees) * 100.0 : 0.0;
    result.timestamp = std::chrono::steady_clock::now();
    result.sensor_id = "STALL_WARNING";
    result.validation_context = "Stall warning threshold accuracy validation per PR-SP-06";

    updateComplianceStats(result);

    if (!valid && config_.enable_violation_callbacks) {
        invokeViolationCallbacks(result);
    }

    return result;
}

void UnifiedSensorAccuracyValidator::updateComplianceStats(const AccuracyValidationResult& result) {
    auto& stats = compliance_stats_[result.requirement];
    auto& history = validation_history_[result.requirement];

    history.push_back(result);
    while (history.size() > config_.history_window_samples) {
        history.pop_front();
    }

    stats.total_validations++;
    total_validations_++;

    if (result.is_valid) {
        stats.validations_within_tolerance++;
    } else {
        stats.validations_out_of_tolerance++;
        total_violations_++;
    }

    stats.compliance_percentage = (static_cast<double>(stats.validations_within_tolerance) /
                                   static_cast<double>(stats.total_validations)) * 100.0;

    if (result.error_value > stats.worst_case_error) {
        stats.worst_case_error = result.error_value;
        stats.worst_case_timestamp = result.timestamp;
    }

    if (result.error_value > stats.max_error) {
        stats.max_error = result.error_value;
    }

    if (result.error_value < stats.min_error) {
        stats.min_error = result.error_value;
    }

    stats.certification_sample_count = history.size();
    stats.sufficient_samples_for_certification =
        stats.certification_sample_count >= RequirementComplianceStats::MIN_CERTIFICATION_SAMPLES;

    calculateStatistics(result.requirement);

    if (config_.enable_trend_warnings && stats.degrading_trend) {
        invokeTrendCallbacks(result.requirement, stats.error_trend);
    }
}

void UnifiedSensorAccuracyValidator::calculateStatistics(AccuracyRequirement requirement) {
    auto& stats = compliance_stats_[requirement];
    const auto& history = validation_history_[requirement];

    if (history.empty()) {
        return;
    }

    std::vector<double> errors;
    errors.reserve(history.size());
    for (const auto& result : history) {
        errors.push_back(result.error_value);
    }

    double sum = std::accumulate(errors.begin(), errors.end(), 0.0);
    stats.mean_error = sum / errors.size();

    double sq_sum = std::inner_product(errors.begin(), errors.end(), errors.begin(), 0.0);
    stats.rms_error = std::sqrt(sq_sum / errors.size());

    double variance = 0.0;
    for (double error : errors) {
        variance += (error - stats.mean_error) * (error - stats.mean_error);
    }
    stats.std_deviation = std::sqrt(variance / errors.size());

    std::vector<double> sorted_errors = errors;
    std::sort(sorted_errors.begin(), sorted_errors.end());
    size_t idx_95 = static_cast<size_t>(sorted_errors.size() * 0.95);
    if (idx_95 >= sorted_errors.size()) {
        idx_95 = sorted_errors.size() - 1;
    }
    stats.percentile_95_error = sorted_errors[idx_95];

    stats.error_trend = calculateErrorTrend(requirement);
    stats.degrading_trend = stats.error_trend > config_.trend_warning_threshold;
}

double UnifiedSensorAccuracyValidator::calculateErrorTrend(AccuracyRequirement requirement) const {
    const auto& history = validation_history_.at(requirement);

    constexpr size_t MIN_SAMPLES_FOR_TREND = 10;
    if (history.size() < MIN_SAMPLES_FOR_TREND) {
        return 0.0;
    }

    std::vector<double> errors;
    errors.reserve(history.size());
    for (const auto& result : history) {
        errors.push_back(result.error_value);
    }

    size_t n = errors.size();
    double sum_x = 0.0, sum_y = 0.0, sum_xy = 0.0, sum_xx = 0.0;

    for (size_t i = 0; i < n; ++i) {
        double x = static_cast<double>(i);
        double y = errors[i];
        sum_x += x;
        sum_y += y;
        sum_xy += x * y;
        sum_xx += x * x;
    }

    double denominator = n * sum_xx - sum_x * sum_x;
    if (std::abs(denominator) < 1e-10) {
        return 0.0;
    }

    double slope = (n * sum_xy - sum_x * sum_y) / denominator;
    double avg_error = sum_y / n;

    if (avg_error > 0.0) {
        return slope / avg_error;
    }

    return 0.0;
}

ConsolidatedComplianceReport UnifiedSensorAccuracyValidator::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    ConsolidatedComplianceReport report{};

    auto now = std::chrono::system_clock::now();
    report.generation_time = now;

    std::ostringstream report_id_stream;
    report_id_stream << "DR-SIF-01-"
                     << std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();
    report.report_id = report_id_stream.str();

    report.aircraft_id = "AIRCRAFT_001";
    report.software_version = "1.0.0";
    report.validation_period = std::chrono::steady_clock::now() - validation_start_time_;

    report.requirement_stats = compliance_stats_;
    report.total_requirements_checked = compliance_stats_.size();
    report.requirements_passed = 0;
    report.requirements_failed = 0;

    size_t total_valid = 0;
    size_t total_checks = 0;

    for (const auto& [req, stats] : compliance_stats_) {
        if (stats.total_validations > 0) {
            total_valid += stats.validations_within_tolerance;
            total_checks += stats.total_validations;

            if (stats.compliance_percentage >= config_.min_compliance_percentage) {
                report.requirements_passed++;
            } else {
                report.requirements_failed++;
            }
        }
    }

    report.all_requirements_met = (report.requirements_failed == 0);
    report.overall_compliance_percentage = total_checks > 0 ?
        (static_cast<double>(total_valid) / static_cast<double>(total_checks)) * 100.0 : 100.0;

    report.total_validations_performed = total_validations_.load();
    report.total_violations_detected = total_violations_.load();

    auto duration_hours = std::chrono::duration_cast<std::chrono::hours>(report.validation_period);
    report.system_uptime_hours = static_cast<double>(duration_hours.count());

    auto [ready, gaps] = checkCertificationReadinessUnlocked();
    report.certification_ready = ready;
    report.certification_gaps = gaps;

    report.requirement_to_test_trace = buildTraceabilityMatrix();

    report.verification_artifacts.push_back("DR-SIF-01 Unified Sensor Accuracy Validation");
    report.verification_artifacts.push_back("DO-178C Section 3.2 Accuracy Requirements");
    report.verification_artifacts.push_back("ARP4754A System Safety Assessment");

    return report;
}

bool UnifiedSensorAccuracyValidator::exportComplianceReport(
    const std::string& filename,
    const std::string& format) const {

    ConsolidatedComplianceReport report = generateComplianceReport();

    std::string content;
    if (format == "XML") {
        content = generateXMLReport(report);
    } else if (format == "JSON") {
        content = generateJSONReport(report);
    } else if (format == "HTML") {
        content = generateHTMLReport(report);
    } else {
        return false;
    }

    std::ofstream file(filename);
    if (!file.is_open()) {
        return false;
    }

    file << content;
    file.close();

    return true;
}

std::string UnifiedSensorAccuracyValidator::generateXMLReport(
    const ConsolidatedComplianceReport& report) const {

    std::ostringstream xml;
    xml << std::fixed << std::setprecision(4);

    xml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    xml << "<ComplianceReport xmlns=\"urn:do178c:sensor-accuracy\">\n";
    xml << "  <ReportMetadata>\n";
    xml << "    <ReportId>" << report.report_id << "</ReportId>\n";
    xml << "    <GenerationTime>" << std::chrono::system_clock::to_time_t(report.generation_time) << "</GenerationTime>\n";
    xml << "    <AircraftId>" << report.aircraft_id << "</AircraftId>\n";
    xml << "    <SoftwareVersion>" << report.software_version << "</SoftwareVersion>\n";
    xml << "    <ValidationPeriodHours>" << report.system_uptime_hours << "</ValidationPeriodHours>\n";
    xml << "  </ReportMetadata>\n";

    xml << "  <ComplianceSummary>\n";
    xml << "    <AllRequirementsMet>" << (report.all_requirements_met ? "true" : "false") << "</AllRequirementsMet>\n";
    xml << "    <TotalRequirementsChecked>" << report.total_requirements_checked << "</TotalRequirementsChecked>\n";
    xml << "    <RequirementsPassed>" << report.requirements_passed << "</RequirementsPassed>\n";
    xml << "    <RequirementsFailed>" << report.requirements_failed << "</RequirementsFailed>\n";
    xml << "    <OverallCompliancePercentage>" << report.overall_compliance_percentage << "</OverallCompliancePercentage>\n";
    xml << "    <TotalValidationsPerformed>" << report.total_validations_performed << "</TotalValidationsPerformed>\n";
    xml << "    <TotalViolationsDetected>" << report.total_violations_detected << "</TotalViolationsDetected>\n";
    xml << "  </ComplianceSummary>\n";

    xml << "  <RequirementDetails>\n";
    for (const auto& [req, stats] : report.requirement_stats) {
        xml << "    <Requirement>\n";
        xml << "      <RequirementId>" << stats.requirement_id << "</RequirementId>\n";
        xml << "      <Tolerance>" << stats.tolerance << "</Tolerance>\n";
        xml << "      <TotalValidations>" << stats.total_validations << "</TotalValidations>\n";
        xml << "      <ValidationsWithinTolerance>" << stats.validations_within_tolerance << "</ValidationsWithinTolerance>\n";
        xml << "      <CompliancePercentage>" << stats.compliance_percentage << "</CompliancePercentage>\n";
        xml << "      <MeanError>" << stats.mean_error << "</MeanError>\n";
        xml << "      <StdDeviation>" << stats.std_deviation << "</StdDeviation>\n";
        xml << "      <MaxError>" << stats.max_error << "</MaxError>\n";
        xml << "      <RmsError>" << stats.rms_error << "</RmsError>\n";
        xml << "      <Percentile95Error>" << stats.percentile_95_error << "</Percentile95Error>\n";
        xml << "      <WorstCaseError>" << stats.worst_case_error << "</WorstCaseError>\n";
        xml << "      <ErrorTrend>" << stats.error_trend << "</ErrorTrend>\n";
        xml << "      <DegradingTrend>" << (stats.degrading_trend ? "true" : "false") << "</DegradingTrend>\n";
        xml << "      <SufficientSamplesForCertification>" << (stats.sufficient_samples_for_certification ? "true" : "false") << "</SufficientSamplesForCertification>\n";
        xml << "    </Requirement>\n";
    }
    xml << "  </RequirementDetails>\n";

    xml << "  <CertificationReadiness>\n";
    xml << "    <Ready>" << (report.certification_ready ? "true" : "false") << "</Ready>\n";
    if (!report.certification_gaps.empty()) {
        xml << "    <Gaps>\n";
        for (const auto& gap : report.certification_gaps) {
            xml << "      <Gap>" << gap << "</Gap>\n";
        }
        xml << "    </Gaps>\n";
    }
    xml << "  </CertificationReadiness>\n";

    xml << "  <Traceability>\n";
    for (const auto& [req_id, artifacts] : report.requirement_to_test_trace) {
        xml << "    <RequirementTrace id=\"" << req_id << "\">\n";
        for (const auto& artifact : artifacts) {
            xml << "      <VerificationArtifact>" << artifact << "</VerificationArtifact>\n";
        }
        xml << "    </RequirementTrace>\n";
    }
    xml << "  </Traceability>\n";

    xml << "</ComplianceReport>\n";

    return xml.str();
}

std::string UnifiedSensorAccuracyValidator::generateJSONReport(
    const ConsolidatedComplianceReport& report) const {

    std::ostringstream json;
    json << std::fixed << std::setprecision(4);

    json << "{\n";
    json << "  \"report_id\": \"" << report.report_id << "\",\n";
    json << "  \"generation_time\": " << std::chrono::system_clock::to_time_t(report.generation_time) << ",\n";
    json << "  \"aircraft_id\": \"" << report.aircraft_id << "\",\n";
    json << "  \"software_version\": \"" << report.software_version << "\",\n";
    json << "  \"system_uptime_hours\": " << report.system_uptime_hours << ",\n";

    json << "  \"compliance_summary\": {\n";
    json << "    \"all_requirements_met\": " << (report.all_requirements_met ? "true" : "false") << ",\n";
    json << "    \"total_requirements_checked\": " << report.total_requirements_checked << ",\n";
    json << "    \"requirements_passed\": " << report.requirements_passed << ",\n";
    json << "    \"requirements_failed\": " << report.requirements_failed << ",\n";
    json << "    \"overall_compliance_percentage\": " << report.overall_compliance_percentage << ",\n";
    json << "    \"total_validations_performed\": " << report.total_validations_performed << ",\n";
    json << "    \"total_violations_detected\": " << report.total_violations_detected << "\n";
    json << "  },\n";

    json << "  \"requirement_details\": [\n";
    bool first = true;
    for (const auto& [req, stats] : report.requirement_stats) {
        if (!first) json << ",\n";
        first = false;
        json << "    {\n";
        json << "      \"requirement_id\": \"" << stats.requirement_id << "\",\n";
        json << "      \"tolerance\": " << stats.tolerance << ",\n";
        json << "      \"total_validations\": " << stats.total_validations << ",\n";
        json << "      \"validations_within_tolerance\": " << stats.validations_within_tolerance << ",\n";
        json << "      \"compliance_percentage\": " << stats.compliance_percentage << ",\n";
        json << "      \"mean_error\": " << stats.mean_error << ",\n";
        json << "      \"std_deviation\": " << stats.std_deviation << ",\n";
        json << "      \"max_error\": " << stats.max_error << ",\n";
        json << "      \"rms_error\": " << stats.rms_error << ",\n";
        json << "      \"percentile_95_error\": " << stats.percentile_95_error << ",\n";
        json << "      \"worst_case_error\": " << stats.worst_case_error << ",\n";
        json << "      \"error_trend\": " << stats.error_trend << ",\n";
        json << "      \"degrading_trend\": " << (stats.degrading_trend ? "true" : "false") << ",\n";
        json << "      \"sufficient_samples_for_certification\": " << (stats.sufficient_samples_for_certification ? "true" : "false") << "\n";
        json << "    }";
    }
    json << "\n  ],\n";

    json << "  \"certification_ready\": " << (report.certification_ready ? "true" : "false") << ",\n";
    json << "  \"certification_gaps\": [";
    first = true;
    for (const auto& gap : report.certification_gaps) {
        if (!first) json << ", ";
        first = false;
        json << "\"" << gap << "\"";
    }
    json << "]\n";

    json << "}\n";

    return json.str();
}

std::string UnifiedSensorAccuracyValidator::generateHTMLReport(
    const ConsolidatedComplianceReport& report) const {

    std::ostringstream html;
    html << std::fixed << std::setprecision(4);

    html << "<!DOCTYPE html>\n";
    html << "<html lang=\"en\">\n";
    html << "<head>\n";
    html << "  <meta charset=\"UTF-8\">\n";
    html << "  <title>Sensor Accuracy Compliance Report: " << report.report_id << "</title>\n";
    html << "  <style>\n";
    html << "    body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << "    h1 { color: #333; }\n";
    html << "    h2 { color: #555; border-bottom: 1px solid #ccc; padding-bottom: 5px; }\n";
    html << "    table { border-collapse: collapse; width: 100%; margin: 10px 0; }\n";
    html << "    th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "    th { background-color: #4472C4; color: white; }\n";
    html << "    tr:nth-child(even) { background-color: #f2f2f2; }\n";
    html << "    .pass { color: green; font-weight: bold; }\n";
    html << "    .fail { color: red; font-weight: bold; }\n";
    html << "    .warning { color: orange; }\n";
    html << "    .summary-box { background-color: #f9f9f9; border: 1px solid #ddd; padding: 15px; margin: 10px 0; }\n";
    html << "  </style>\n";
    html << "</head>\n";
    html << "<body>\n";

    html << "<h1>DO-178C Sensor Accuracy Compliance Report</h1>\n";
    html << "<p><strong>Report ID:</strong> " << report.report_id << "</p>\n";
    html << "<p><strong>Aircraft ID:</strong> " << report.aircraft_id << "</p>\n";
    html << "<p><strong>Software Version:</strong> " << report.software_version << "</p>\n";
    html << "<p><strong>Validation Period:</strong> " << report.system_uptime_hours << " hours</p>\n";

    html << "<h2>Compliance Summary</h2>\n";
    html << "<div class=\"summary-box\">\n";
    html << "  <p><strong>Overall Status:</strong> <span class=\""
         << (report.all_requirements_met ? "pass" : "fail") << "\">"
         << (report.all_requirements_met ? "ALL REQUIREMENTS MET" : "REQUIREMENTS NOT MET") << "</span></p>\n";
    html << "  <p><strong>Overall Compliance:</strong> " << report.overall_compliance_percentage << "%</p>\n";
    html << "  <p><strong>Requirements Passed:</strong> " << report.requirements_passed << " / " << report.total_requirements_checked << "</p>\n";
    html << "  <p><strong>Total Validations:</strong> " << report.total_validations_performed << "</p>\n";
    html << "  <p><strong>Total Violations:</strong> " << report.total_violations_detected << "</p>\n";
    html << "</div>\n";

    html << "<h2>Requirement Details</h2>\n";
    html << "<table>\n";
    html << "  <tr><th>Requirement</th><th>Tolerance</th><th>Validations</th><th>Compliance %</th><th>Mean Error</th><th>Max Error</th><th>RMS Error</th><th>Trend</th><th>Status</th></tr>\n";

    for (const auto& [req, stats] : report.requirement_stats) {
        bool passed = stats.compliance_percentage >= 95.0;
        html << "  <tr>\n";
        html << "    <td>" << stats.requirement_id << "</td>\n";
        html << "    <td>" << stats.tolerance << "</td>\n";
        html << "    <td>" << stats.total_validations << "</td>\n";
        html << "    <td>" << stats.compliance_percentage << "%</td>\n";
        html << "    <td>" << stats.mean_error << "</td>\n";
        html << "    <td>" << stats.max_error << "</td>\n";
        html << "    <td>" << stats.rms_error << "</td>\n";
        html << "    <td class=\"" << (stats.degrading_trend ? "warning" : "") << "\">"
             << stats.error_trend << "</td>\n";
        html << "    <td class=\"" << (passed ? "pass" : "fail") << "\">"
             << (passed ? "PASS" : "FAIL") << "</td>\n";
        html << "  </tr>\n";
    }
    html << "</table>\n";

    html << "<h2>Certification Readiness</h2>\n";
    html << "<p><strong>Status:</strong> <span class=\""
         << (report.certification_ready ? "pass" : "fail") << "\">"
         << (report.certification_ready ? "READY" : "NOT READY") << "</span></p>\n";

    if (!report.certification_gaps.empty()) {
        html << "<p><strong>Certification Gaps:</strong></p>\n";
        html << "<ul>\n";
        for (const auto& gap : report.certification_gaps) {
            html << "  <li>" << gap << "</li>\n";
        }
        html << "</ul>\n";
    }

    html << "<h2>Requirements Traceability (CR-SW-03)</h2>\n";
    html << "<table>\n";
    html << "  <tr><th>Requirement</th><th>Verification Artifacts</th></tr>\n";
    for (const auto& [req_id, artifacts] : report.requirement_to_test_trace) {
        html << "  <tr><td>" << req_id << "</td><td>";
        bool first = true;
        for (const auto& artifact : artifacts) {
            if (!first) html << ", ";
            first = false;
            html << artifact;
        }
        html << "</td></tr>\n";
    }
    html << "</table>\n";

    html << "<hr>\n";
    html << "<p><em>Generated by Unified Sensor Accuracy Validator per DR-SIF-01</em></p>\n";

    html << "</body>\n";
    html << "</html>\n";

    return html.str();
}

RequirementComplianceStats UnifiedSensorAccuracyValidator::getRequirementStats(
    AccuracyRequirement requirement) const {

    std::lock_guard<std::mutex> lock(mutex_);
    auto it = compliance_stats_.find(requirement);
    if (it != compliance_stats_.end()) {
        return it->second;
    }
    return RequirementComplianceStats{};
}

std::map<AccuracyRequirement, RequirementComplianceStats>
UnifiedSensorAccuracyValidator::getAllRequirementStats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return compliance_stats_;
}

bool UnifiedSensorAccuracyValidator::allRequirementsMet() const {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& [req, stats] : compliance_stats_) {
        if (stats.total_validations > 0 &&
            stats.compliance_percentage < config_.min_compliance_percentage) {
            return false;
        }
    }
    return true;
}

double UnifiedSensorAccuracyValidator::getOverallCompliancePercentage() const {
    std::lock_guard<std::mutex> lock(mutex_);

    size_t total_valid = 0;
    size_t total_checks = 0;

    for (const auto& [req, stats] : compliance_stats_) {
        total_valid += stats.validations_within_tolerance;
        total_checks += stats.total_validations;
    }

    if (total_checks == 0) {
        return 100.0;
    }

    return (static_cast<double>(total_valid) / static_cast<double>(total_checks)) * 100.0;
}

std::pair<bool, std::vector<std::string>> UnifiedSensorAccuracyValidator::checkCertificationReadiness() const {
    std::lock_guard<std::mutex> lock(mutex_);

    return checkCertificationReadinessUnlocked();
}

std::pair<bool, std::vector<std::string>>
UnifiedSensorAccuracyValidator::checkCertificationReadinessUnlocked() const {

    std::vector<std::string> gaps;

    for (const auto& [req, stats] : compliance_stats_) {
        if (!stats.sufficient_samples_for_certification) {
            gaps.push_back(stats.requirement_id + ": Insufficient samples (" +
                          std::to_string(stats.certification_sample_count) + "/" +
                          std::to_string(RequirementComplianceStats::MIN_CERTIFICATION_SAMPLES) + ")");
        }

        if (stats.total_validations > 0 &&
            stats.compliance_percentage < config_.min_compliance_percentage) {
            gaps.push_back(stats.requirement_id + ": Compliance below threshold (" +
                          std::to_string(stats.compliance_percentage) + "%)");
        }

        if (stats.degrading_trend) {
            gaps.push_back(stats.requirement_id + ": Degrading accuracy trend detected");
        }
    }

    return {gaps.empty(), gaps};
}

void UnifiedSensorAccuracyValidator::registerViolationCallback(
    std::function<void(const AccuracyValidationResult&)> callback) {

    std::lock_guard<std::mutex> lock(mutex_);
    violation_callbacks_.push_back(std::move(callback));
}

void UnifiedSensorAccuracyValidator::registerTrendWarningCallback(
    std::function<void(AccuracyRequirement, double)> callback) {

    std::lock_guard<std::mutex> lock(mutex_);
    trend_callbacks_.push_back(std::move(callback));
}

void UnifiedSensorAccuracyValidator::invokeViolationCallbacks(const AccuracyValidationResult& result) {
    for (const auto& callback : violation_callbacks_) {
        callback(result);
    }
}

void UnifiedSensorAccuracyValidator::invokeTrendCallbacks(AccuracyRequirement requirement, double trend_value) {
    for (const auto& callback : trend_callbacks_) {
        callback(requirement, trend_value);
    }
}

std::map<std::string, std::vector<std::string>>
UnifiedSensorAccuracyValidator::getRequirementTraceability() const {
    return buildTraceabilityMatrix();
}

std::map<std::string, std::vector<std::string>>
UnifiedSensorAccuracyValidator::buildTraceabilityMatrix() const {

    std::map<std::string, std::vector<std::string>> matrix;

    matrix["PR-SIF-02"] = {
        "Airspeed accuracy test suite",
        "Cross-sensor validation tests",
        "Environmental compensation verification",
        "DO-178C Section 3.2 compliance evidence"
    };

    matrix["PR-SIF-03"] = {
        "GPS position accuracy test suite",
        "Multi-constellation validation tests",
        "RAIM integrity verification",
        "DO-178C Section 3.2 compliance evidence"
    };

    matrix["PR-SIF-06-ROLL"] = {
        "Roll estimation accuracy test suite",
        "INS alignment verification",
        "Attitude fusion algorithm tests",
        "DO-178C Section 3.2 compliance evidence"
    };

    matrix["PR-SIF-06-PITCH"] = {
        "Pitch estimation accuracy test suite",
        "INS alignment verification",
        "Attitude fusion algorithm tests",
        "DO-178C Section 3.2 compliance evidence"
    };

    matrix["PR-SIF-07"] = {
        "Heading estimation accuracy test suite",
        "Magnetic variation validation",
        "True/magnetic heading conversion tests",
        "DO-178C Section 3.2 compliance evidence"
    };

    matrix["PR-FCC-03"] = {
        "Altitude hold accuracy test suite",
        "FCC control law verification",
        "Steady cruise condition tests",
        "DO-178C Section 1.2 compliance evidence"
    };

    matrix["PR-FCC-04"] = {
        "Heading hold accuracy test suite",
        "FCC control law verification",
        "Wind compensation tests",
        "DO-178C Section 1.2 compliance evidence"
    };

    matrix["PR-FEP-02"] = {
        "AoA accuracy test suite",
        "Flight envelope protection verification",
        "Stall margin calculation tests",
        "DO-178C Section 4.2 compliance evidence"
    };

    matrix["PR-SP-06"] = {
        "Stall warning threshold test suite",
        "Stick shaker activation tests",
        "Flight test correlation analysis",
        "DO-178C Section 5.2 compliance evidence"
    };

    return matrix;
}

void UnifiedSensorAccuracyValidator::resetStatistics() {
    std::lock_guard<std::mutex> lock(mutex_);

    for (auto& [req, stats] : compliance_stats_) {
        stats.total_validations = 0;
        stats.validations_within_tolerance = 0;
        stats.validations_out_of_tolerance = 0;
        stats.compliance_percentage = 100.0;
        stats.mean_error = 0.0;
        stats.std_deviation = 0.0;
        stats.max_error = 0.0;
        stats.min_error = std::numeric_limits<double>::max();
        stats.rms_error = 0.0;
        stats.percentile_95_error = 0.0;
        stats.error_trend = 0.0;
        stats.degrading_trend = false;
        stats.worst_case_error = 0.0;
        stats.certification_sample_count = 0;
        stats.sufficient_samples_for_certification = false;
    }

    for (auto& [req, history] : validation_history_) {
        history.clear();
    }

    total_validations_.store(0);
    total_violations_.store(0);
    validation_start_time_ = std::chrono::steady_clock::now();
}

std::vector<AccuracyValidationResult> UnifiedSensorAccuracyValidator::getValidationHistory(
    AccuracyRequirement requirement,
    size_t max_samples) const {

    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<AccuracyValidationResult> result;
    auto it = validation_history_.find(requirement);
    if (it == validation_history_.end()) {
        return result;
    }

    const auto& history = it->second;
    size_t count = std::min(max_samples, history.size());
    result.reserve(count);

    auto start = history.end() - count;
    for (auto iter = start; iter != history.end(); ++iter) {
        result.push_back(*iter);
    }

    return result;
}

bool UnifiedSensorAccuracyValidator::performSelfTest() {
    bool all_passed = true;

    auto result1 = validateAirspeedAccuracy(150.0, 151.0, "SELF_TEST");
    if (!result1.is_valid) {
        all_passed = false;
    }

    auto result2 = validateAirspeedAccuracy(150.0, 155.0, "SELF_TEST");
    if (result2.is_valid) {
        all_passed = false;
    }

    auto result3 = validateGPSPositionAccuracy(47.6062, -122.3321, 47.60621, -122.33211, "SELF_TEST");
    if (!result3.is_valid) {
        all_passed = false;
    }

    auto result4 = validateRollAccuracy(5.0, 5.3, "SELF_TEST");
    if (!result4.is_valid) {
        all_passed = false;
    }

    auto result5 = validateRollAccuracy(5.0, 6.0, "SELF_TEST");
    if (result5.is_valid) {
        all_passed = false;
    }

    auto result6 = validateHeadingAccuracy(359.5, 0.5, "SELF_TEST");
    if (!result6.is_valid) {
        all_passed = false;
    }

    return all_passed;
}

std::string UnifiedSensorAccuracyValidator::getRequirementId(AccuracyRequirement requirement) {
    switch (requirement) {
        case AccuracyRequirement::PR_SIF_02_AIRSPEED: return "PR-SIF-02";
        case AccuracyRequirement::PR_SIF_03_GPS_POSITION: return "PR-SIF-03";
        case AccuracyRequirement::PR_SIF_06_ROLL: return "PR-SIF-06-ROLL";
        case AccuracyRequirement::PR_SIF_06_PITCH: return "PR-SIF-06-PITCH";
        case AccuracyRequirement::PR_SIF_07_HEADING: return "PR-SIF-07";
        case AccuracyRequirement::PR_FCC_03_ALTITUDE_HOLD: return "PR-FCC-03";
        case AccuracyRequirement::PR_FCC_04_HEADING_HOLD: return "PR-FCC-04";
        case AccuracyRequirement::PR_FEP_02_AOA: return "PR-FEP-02";
        case AccuracyRequirement::PR_SP_06_STALL_WARNING: return "PR-SP-06";
        default: return "UNKNOWN";
    }
}

double UnifiedSensorAccuracyValidator::getTolerance(AccuracyRequirement requirement) const {
    switch (requirement) {
        case AccuracyRequirement::PR_SIF_02_AIRSPEED: return config_.airspeed_tolerance_knots;
        case AccuracyRequirement::PR_SIF_03_GPS_POSITION: return config_.gps_position_tolerance_meters;
        case AccuracyRequirement::PR_SIF_06_ROLL: return config_.roll_tolerance_degrees;
        case AccuracyRequirement::PR_SIF_06_PITCH: return config_.pitch_tolerance_degrees;
        case AccuracyRequirement::PR_SIF_07_HEADING: return config_.heading_tolerance_degrees;
        case AccuracyRequirement::PR_FCC_03_ALTITUDE_HOLD: return config_.altitude_hold_tolerance_feet;
        case AccuracyRequirement::PR_FCC_04_HEADING_HOLD: return config_.heading_hold_tolerance_degrees;
        case AccuracyRequirement::PR_FEP_02_AOA: return config_.aoa_tolerance_degrees;
        case AccuracyRequirement::PR_SP_06_STALL_WARNING: return config_.stall_warning_tolerance_degrees;
        default: return 0.0;
    }
}

double UnifiedSensorAccuracyValidator::calculateGPSDistance(
    double lat1, double lon1, double lat2, double lon2) const {

    double lat1_rad = lat1 * DEG_TO_RAD;
    double lat2_rad = lat2 * DEG_TO_RAD;
    double dlat_rad = (lat2 - lat1) * DEG_TO_RAD;
    double dlon_rad = (lon2 - lon1) * DEG_TO_RAD;

    double a = std::sin(dlat_rad / 2) * std::sin(dlat_rad / 2) +
               std::cos(lat1_rad) * std::cos(lat2_rad) *
               std::sin(dlon_rad / 2) * std::sin(dlon_rad / 2);

    double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1 - a));

    return EARTH_RADIUS_METERS * c;
}

double UnifiedSensorAccuracyValidator::normalizeHeadingDifference(double heading_diff) const {
    while (heading_diff > 180.0) {
        heading_diff -= 360.0;
    }
    while (heading_diff < -180.0) {
        heading_diff += 360.0;
    }
    return heading_diff;
}

std::unique_ptr<UnifiedSensorAccuracyValidator> UnifiedValidatorFactory::createDALAValidator() {
    UnifiedValidatorConfig config{};
    config.min_compliance_percentage = 99.0;
    config.certification_sample_target = 200000;
    config.trend_warning_threshold = 0.05;
    config.generate_continuous_reports = true;
    config.report_interval = std::chrono::seconds(1800);
    return std::make_unique<UnifiedSensorAccuracyValidator>(config);
}

std::unique_ptr<UnifiedSensorAccuracyValidator> UnifiedValidatorFactory::createDALBValidator() {
    UnifiedValidatorConfig config{};
    config.min_compliance_percentage = 95.0;
    config.certification_sample_target = 100000;
    config.trend_warning_threshold = 0.1;
    config.generate_continuous_reports = true;
    config.report_interval = std::chrono::seconds(3600);
    return std::make_unique<UnifiedSensorAccuracyValidator>(config);
}

std::unique_ptr<UnifiedSensorAccuracyValidator> UnifiedValidatorFactory::createFlightTestValidator() {
    UnifiedValidatorConfig config{};
    config.validation_rate_hz = 50.0;
    config.history_window_samples = 50000;
    config.certification_sample_target = 500000;
    config.min_compliance_percentage = 95.0;
    config.enable_violation_callbacks = true;
    config.enable_trend_warnings = true;
    config.generate_continuous_reports = true;
    config.report_interval = std::chrono::seconds(300);
    return std::make_unique<UnifiedSensorAccuracyValidator>(config);
}

std::unique_ptr<UnifiedSensorAccuracyValidator> UnifiedValidatorFactory::createHILValidator() {
    UnifiedValidatorConfig config{};
    config.validation_rate_hz = 100.0;
    config.history_window_samples = 100000;
    config.certification_sample_target = 1000000;
    config.min_compliance_percentage = 99.0;
    config.enable_violation_callbacks = true;
    config.enable_trend_warnings = true;
    config.generate_continuous_reports = true;
    config.report_interval = std::chrono::seconds(60);
    return std::make_unique<UnifiedSensorAccuracyValidator>(config);
}

} // namespace ap
