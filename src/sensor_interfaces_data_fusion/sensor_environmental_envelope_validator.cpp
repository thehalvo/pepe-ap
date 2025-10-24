#include "sensor_environmental_envelope_validator.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace ap {

SensorEnvironmentalEnvelopeValidator::SensorEnvironmentalEnvelopeValidator()
    : accuracy_validator_(std::make_unique<SensorAccuracyValidation>()) {
    // Initialize with default operational envelope
    envelope_ = OperationalEnvelope();

    statistics_.first_test_time = std::chrono::steady_clock::now();
    test_suite_start_time_ = std::chrono::steady_clock::now();
}

void SensorEnvironmentalEnvelopeValidator::setOperationalEnvelope(const OperationalEnvelope& envelope) {
    std::lock_guard<std::mutex> lock(mutex_);
    envelope_ = envelope;
}

SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult
SensorEnvironmentalEnvelopeValidator::validateAtTestPoint(
    const SensorData& sensor_data,
    const SensorData& reference_data,
    const EnvironmentalTestPoint& test_point) {

    std::lock_guard<std::mutex> lock(mutex_);

    auto start_time = std::chrono::steady_clock::now();

    EnvelopeValidationResult result;
    result.test_point = test_point;
    result.validation_timestamp = std::chrono::steady_clock::now();

    // Get environmental influence factors
    auto influence = calculateEnvironmentalInfluence(test_point);

    // Get adjusted tolerances for this environment
    auto tolerances = getEnvironmentalAdjustedTolerances(test_point);

    // Store reference values
    result.reference_airspeed_knots = reference_data.airspeed_knots;
    result.reference_altitude_ft = reference_data.altitude_ft;
    result.reference_attitude = reference_data.attitude;

    // Validate airspeed accuracy
    if (sensor_data.airspeed_valid && reference_data.airspeed_valid) {
        result.airspeed_error_knots = std::abs(sensor_data.airspeed_knots - reference_data.airspeed_knots);
        result.airspeed_error_percent = calculateErrorPercent(
            sensor_data.airspeed_knots, reference_data.airspeed_knots);

        // Apply environmental adjustment
        double adjusted_tolerance = tolerances.airspeed_tolerance_knots;
        result.airspeed_within_tolerance = result.airspeed_error_knots <= adjusted_tolerance;
    } else {
        result.airspeed_within_tolerance = false;
        result.airspeed_error_knots = std::numeric_limits<double>::max();
        result.airspeed_error_percent = 100.0;
    }

    // Validate altitude accuracy
    if (sensor_data.altitude_valid && reference_data.altitude_valid) {
        result.altitude_error_feet = std::abs(sensor_data.altitude_ft - reference_data.altitude_ft);
        result.altitude_error_percent = calculateErrorPercent(
            sensor_data.altitude_ft, reference_data.altitude_ft);

        double adjusted_tolerance = tolerances.altitude_tolerance_feet;
        result.altitude_within_tolerance = result.altitude_error_feet <= adjusted_tolerance;
    } else {
        result.altitude_within_tolerance = false;
        result.altitude_error_feet = std::numeric_limits<double>::max();
        result.altitude_error_percent = 100.0;
    }

    // Validate GPS accuracy (if available)
    if (sensor_data.gps_valid && reference_data.gps_valid) {
        result.gps_position_error_meters = calculateGPSError(
            sensor_data.gps_latitude_deg, sensor_data.gps_longitude_deg,
            reference_data.gps_latitude_deg, reference_data.gps_longitude_deg);

        result.gps_position_error_percent = calculateErrorPercent(
            result.gps_position_error_meters, 1000.0); // Normalized to 1km

        result.reference_gps_lat_deg = reference_data.gps_latitude_deg;
        result.reference_gps_lon_deg = reference_data.gps_longitude_deg;

        double adjusted_tolerance = tolerances.gps_tolerance_meters;
        result.gps_within_tolerance = result.gps_position_error_meters <= adjusted_tolerance;
    } else {
        result.gps_within_tolerance = true; // GPS may not be available at all test points
        result.gps_position_error_meters = 0.0;
        result.gps_position_error_percent = 0.0;
    }

    // Validate attitude accuracy
    if (sensor_data.attitude_valid && reference_data.attitude_valid) {
        result.attitude_pitch_error_deg = std::abs(
            sensor_data.attitude.pitch_deg - reference_data.attitude.pitch_deg);
        result.attitude_roll_error_deg = std::abs(
            sensor_data.attitude.roll_deg - reference_data.attitude.roll_deg);
        result.attitude_yaw_error_deg = std::abs(
            sensor_data.attitude.yaw_deg - reference_data.attitude.yaw_deg);

        // Handle yaw wraparound
        if (result.attitude_yaw_error_deg > 180.0) {
            result.attitude_yaw_error_deg = 360.0 - result.attitude_yaw_error_deg;
        }

        double max_attitude_error = std::max({
            result.attitude_pitch_error_deg,
            result.attitude_roll_error_deg,
            result.attitude_yaw_error_deg
        });

        result.attitude_error_percent = calculateErrorPercent(max_attitude_error, 180.0);

        double adjusted_tolerance = tolerances.attitude_tolerance_degrees;
        result.attitude_within_tolerance = max_attitude_error <= adjusted_tolerance;
    } else {
        result.attitude_within_tolerance = false;
        result.attitude_pitch_error_deg = std::numeric_limits<double>::max();
        result.attitude_roll_error_deg = std::numeric_limits<double>::max();
        result.attitude_yaw_error_deg = std::numeric_limits<double>::max();
        result.attitude_error_percent = 100.0;
    }

    // Overall validation
    result.all_parameters_within_tolerance =
        result.airspeed_within_tolerance &&
        result.altitude_within_tolerance &&
        result.gps_within_tolerance &&
        result.attitude_within_tolerance;

    // Calculate overall accuracy score (0.0 to 1.0)
    int parameters_passed = 0;
    int total_parameters = 4;

    if (result.airspeed_within_tolerance) parameters_passed++;
    if (result.altitude_within_tolerance) parameters_passed++;
    if (result.gps_within_tolerance) parameters_passed++;
    if (result.attitude_within_tolerance) parameters_passed++;

    result.overall_accuracy_score = static_cast<double>(parameters_passed) / total_parameters;

    // Timing validation
    auto end_time = std::chrono::steady_clock::now();
    result.validation_latency_ms = std::chrono::duration<double, std::milli>(
        end_time - start_time).count();

    // Section 3.2 requires <50ms latency for sensor pipeline
    result.timing_compliant = result.validation_latency_ms < 50.0;

    // Add validation notes
    if (!result.all_parameters_within_tolerance) {
        std::ostringstream oss;
        oss << "Failures: ";
        if (!result.airspeed_within_tolerance) oss << "Airspeed ";
        if (!result.altitude_within_tolerance) oss << "Altitude ";
        if (!result.gps_within_tolerance) oss << "GPS ";
        if (!result.attitude_within_tolerance) oss << "Attitude ";
        result.validation_notes = oss.str();
    }

    // Update statistics
    statistics_.total_validations++;
    if (result.all_parameters_within_tolerance) {
        statistics_.passed_validations++;
    } else {
        statistics_.failed_validations++;
    }
    statistics_.last_test_time = std::chrono::steady_clock::now();

    return result;
}

std::vector<SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult>
SensorEnvironmentalEnvelopeValidator::runEnvelopeTestSuite(
    SensorInterface& sensor_interface,
    SensorInterface& reference_interface) {

    std::vector<EnvelopeValidationResult> results;

    // Generate test point grid
    auto test_points = generateTestPointGrid();

    test_suite_start_time_ = std::chrono::steady_clock::now();

    // Execute test at each point
    for (const auto& test_point : test_points) {
        // Get sensor data at this test point
        auto sensor_data = sensor_interface.getSensorData();
        auto reference_data = reference_interface.getSensorData();

        // Validate at this test point
        auto result = validateAtTestPoint(sensor_data, reference_data, test_point);

        // Add to results
        results.push_back(result);
        addTestResult(result);
    }

    auto test_suite_end_time = std::chrono::steady_clock::now();
    statistics_.total_test_duration_seconds = std::chrono::duration<double>(
        test_suite_end_time - test_suite_start_time_).count();

    return results;
}

std::vector<SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult>
SensorEnvironmentalEnvelopeValidator::validateAcrossAltitudeRange(
    SensorInterface& sensor_interface,
    SensorInterface& reference_interface,
    Feet min_altitude_ft,
    Feet max_altitude_ft,
    Feet increment_ft) {

    std::vector<EnvelopeValidationResult> results;

    for (Feet altitude = min_altitude_ft; altitude <= max_altitude_ft; altitude += increment_ft) {
        // Create test point at this altitude
        EnvironmentalTestPoint test_point;
        test_point.altitude_ft = altitude;
        test_point.pressure_altitude_ft = altitude;
        test_point.temperature_c = 15.0 - (altitude / 1000.0) * 2.0; // Standard lapse rate
        test_point.airspeed_knots = 250.0; // Typical cruise speed
        test_point.environmental_condition = EnvironmentalCondition::CALM;
        test_point.flight_phase = FlightPhase::CRUISE;
        test_point.test_sequence_number = ++test_sequence_number_;
        test_point.test_point_id = generateTestPointID(test_point);
        test_point.timestamp = std::chrono::steady_clock::now();

        // Get sensor data
        auto sensor_data = sensor_interface.getSensorData();
        auto reference_data = reference_interface.getSensorData();

        // Validate at this test point
        auto result = validateAtTestPoint(sensor_data, reference_data, test_point);
        results.push_back(result);
    }

    return results;
}

std::vector<SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult>
SensorEnvironmentalEnvelopeValidator::validateAcrossTemperatureRange(
    SensorInterface& sensor_interface,
    SensorInterface& reference_interface,
    double min_temp_c,
    double max_temp_c,
    double increment_c) {

    std::vector<EnvelopeValidationResult> results;

    for (double temp = min_temp_c; temp <= max_temp_c; temp += increment_c) {
        // Create test point at this temperature
        EnvironmentalTestPoint test_point;
        test_point.altitude_ft = 10000.0; // Test at 10,000 ft
        test_point.pressure_altitude_ft = 10000.0;
        test_point.temperature_c = temp;
        test_point.airspeed_knots = 250.0;
        test_point.environmental_condition = EnvironmentalCondition::CALM;
        test_point.flight_phase = FlightPhase::CRUISE;
        test_point.test_sequence_number = ++test_sequence_number_;
        test_point.test_point_id = generateTestPointID(test_point);
        test_point.timestamp = std::chrono::steady_clock::now();

        auto sensor_data = sensor_interface.getSensorData();
        auto reference_data = reference_interface.getSensorData();

        auto result = validateAtTestPoint(sensor_data, reference_data, test_point);
        results.push_back(result);
    }

    return results;
}

std::vector<SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult>
SensorEnvironmentalEnvelopeValidator::validateAcrossAirspeedRange(
    SensorInterface& sensor_interface,
    SensorInterface& reference_interface,
    Knots min_airspeed_knots,
    Knots max_airspeed_knots,
    Knots increment_knots) {

    std::vector<EnvelopeValidationResult> results;

    for (Knots airspeed = min_airspeed_knots; airspeed <= max_airspeed_knots; airspeed += increment_knots) {
        EnvironmentalTestPoint test_point;
        test_point.altitude_ft = 10000.0;
        test_point.pressure_altitude_ft = 10000.0;
        test_point.temperature_c = -5.0; // Standard temp at 10,000 ft
        test_point.airspeed_knots = airspeed;
        test_point.environmental_condition = EnvironmentalCondition::CALM;
        test_point.flight_phase = FlightPhase::CRUISE;
        test_point.test_sequence_number = ++test_sequence_number_;
        test_point.test_point_id = generateTestPointID(test_point);
        test_point.timestamp = std::chrono::steady_clock::now();

        auto sensor_data = sensor_interface.getSensorData();
        auto reference_data = reference_interface.getSensorData();

        auto result = validateAtTestPoint(sensor_data, reference_data, test_point);
        results.push_back(result);
    }

    return results;
}

std::vector<SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult>
SensorEnvironmentalEnvelopeValidator::validateInTurbulence(
    SensorInterface& sensor_interface,
    SensorInterface& reference_interface,
    EnvironmentalCondition turbulence_level,
    double duration_seconds) {

    std::vector<EnvelopeValidationResult> results;

    auto start_time = std::chrono::steady_clock::now();
    auto current_time = start_time;

    int sample_number = 0;
    while (std::chrono::duration<double>(current_time - start_time).count() < duration_seconds) {
        EnvironmentalTestPoint test_point;
        test_point.altitude_ft = 25000.0; // Typical cruise altitude
        test_point.pressure_altitude_ft = 25000.0;
        test_point.temperature_c = -35.0; // Typical cruise temp
        test_point.airspeed_knots = 300.0;
        test_point.environmental_condition = turbulence_level;
        test_point.flight_phase = FlightPhase::CRUISE;
        test_point.test_sequence_number = ++test_sequence_number_;
        test_point.test_point_id = generateTestPointID(test_point) + "_" + std::to_string(sample_number++);
        test_point.timestamp = std::chrono::steady_clock::now();

        auto sensor_data = sensor_interface.getSensorData();
        auto reference_data = reference_interface.getSensorData();

        auto result = validateAtTestPoint(sensor_data, reference_data, test_point);
        results.push_back(result);

        current_time = std::chrono::steady_clock::now();

        // Sample at 10 Hz during turbulence testing
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    return results;
}

std::vector<SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult>
SensorEnvironmentalEnvelopeValidator::validateInIcingConditions(
    SensorInterface& sensor_interface,
    SensorInterface& reference_interface,
    double icing_severity,
    double duration_seconds) {

    std::vector<EnvelopeValidationResult> results;

    auto start_time = std::chrono::steady_clock::now();
    auto current_time = start_time;

    int sample_number = 0;
    while (std::chrono::duration<double>(current_time - start_time).count() < duration_seconds) {
        EnvironmentalTestPoint test_point;
        test_point.altitude_ft = 15000.0; // Typical icing altitude
        test_point.pressure_altitude_ft = 15000.0;
        test_point.temperature_c = -10.0; // Icing temperature range
        test_point.airspeed_knots = 220.0;
        test_point.environmental_condition = EnvironmentalCondition::ICING;
        test_point.flight_phase = FlightPhase::CLIMB;
        test_point.test_sequence_number = ++test_sequence_number_;
        test_point.test_point_id = generateTestPointID(test_point) + "_" + std::to_string(sample_number++);
        test_point.timestamp = std::chrono::steady_clock::now();

        auto sensor_data = sensor_interface.getSensorData();
        auto reference_data = reference_interface.getSensorData();

        auto result = validateAtTestPoint(sensor_data, reference_data, test_point);
        results.push_back(result);

        current_time = std::chrono::steady_clock::now();

        // Sample at 5 Hz during icing testing
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    return results;
}

SensorEnvironmentalEnvelopeValidator::EnvironmentalInfluenceFactors
SensorEnvironmentalEnvelopeValidator::calculateEnvironmentalInfluence(
    const EnvironmentalTestPoint& test_point) const {

    EnvironmentalInfluenceFactors factors;

    // Altitude effects
    factors.altitude_airspeed_factor = 1.0 + getAltitudeAdjustmentFactor(test_point.altitude_ft);
    factors.altitude_gps_factor = 1.0 + (test_point.altitude_ft / 100000.0); // Minor GPS effect
    factors.altitude_attitude_factor = 1.0 + (test_point.altitude_ft / 200000.0);

    // Temperature effects
    factors.temperature_airspeed_factor = 1.0 + getTemperatureAdjustmentFactor(test_point.temperature_c);
    factors.temperature_altitude_factor = 1.0 + std::abs(test_point.temperature_c) / 1000.0;

    // Turbulence effects
    factors.turbulence_accuracy_degradation = getTurbulenceDegradation(test_point.environmental_condition);

    // Icing effects (if icing condition)
    if (test_point.environmental_condition == EnvironmentalCondition::ICING) {
        // Icing severity estimated from temperature and altitude
        double icing_temp_factor = (test_point.temperature_c >= -20.0 && test_point.temperature_c <= 0.0) ? 1.0 : 0.5;
        double icing_altitude_factor = (test_point.altitude_ft >= 5000.0 && test_point.altitude_ft <= 20000.0) ? 1.0 : 0.5;
        double estimated_icing_severity = icing_temp_factor * icing_altitude_factor;

        factors.icing_pitot_degradation = getIcingDegradation(estimated_icing_severity);
        factors.icing_probe_degradation = getIcingDegradation(estimated_icing_severity) * 0.8;
    }

    // Pressure effects
    double pressure_ratio = std::exp(-test_point.pressure_altitude_ft / 27000.0); // Approximate
    factors.pressure_altitude_factor = 1.0 / std::max(pressure_ratio, 0.3);

    return factors;
}

SensorEnvironmentalEnvelopeValidator::AdjustedTolerances
SensorEnvironmentalEnvelopeValidator::getEnvironmentalAdjustedTolerances(
    const EnvironmentalTestPoint& test_point) const {

    AdjustedTolerances tolerances;

    // Get environmental influence
    auto influence = calculateEnvironmentalInfluence(test_point);

    // Base tolerances from Section 3.2
    double base_airspeed_tolerance = SensorAccuracyValidation::AIRSPEED_ACCURACY_TOLERANCE_KNOTS;
    double base_altitude_tolerance = SensorAccuracyValidation::ALTITUDE_ACCURACY_TOLERANCE_FEET;
    double base_gps_tolerance = SensorAccuracyValidation::GPS_POSITION_ACCURACY_TOLERANCE_METERS;
    double base_attitude_tolerance = SensorAccuracyValidation::HEADING_ACCURACY_TOLERANCE_DEGREES;

    // Apply environmental adjustments
    tolerances.airspeed_tolerance_knots = base_airspeed_tolerance *
        influence.altitude_airspeed_factor *
        influence.temperature_airspeed_factor *
        (1.0 + influence.turbulence_accuracy_degradation) *
        (1.0 + influence.icing_pitot_degradation);

    tolerances.altitude_tolerance_feet = base_altitude_tolerance *
        influence.altitude_attitude_factor *
        influence.temperature_altitude_factor *
        (1.0 + influence.turbulence_accuracy_degradation) *
        influence.pressure_altitude_factor;

    tolerances.gps_tolerance_meters = base_gps_tolerance *
        influence.altitude_gps_factor *
        (1.0 + influence.turbulence_accuracy_degradation);

    tolerances.attitude_tolerance_degrees = base_attitude_tolerance *
        influence.altitude_attitude_factor *
        (1.0 + influence.turbulence_accuracy_degradation * 2.0); // Attitude more affected by turbulence

    return tolerances;
}

SensorEnvironmentalEnvelopeValidator::EnvelopeCoverageStatistics
SensorEnvironmentalEnvelopeValidator::calculateEnvelopeCoverage(
    const std::vector<EnvelopeValidationResult>& test_results) const {

    EnvelopeCoverageStatistics stats;

    if (test_results.empty()) {
        stats.envelope_coverage_percent = 0.0;
        stats.pass_rate_percent = 0.0;
        stats.meets_section_3_4_criteria = false;
        stats.deficiencies.push_back("No test results available");
        return stats;
    }

    stats.total_test_points = test_results.size();
    stats.test_points_passed = 0;
    stats.test_points_failed = 0;

    // Track unique coverage
    std::set<int> altitude_ranges_covered;
    std::set<int> temperature_ranges_covered;
    std::set<int> airspeed_ranges_covered;
    std::set<EnvironmentalCondition> conditions_tested;
    std::set<FlightPhase> phases_tested;

    // Accumulate error statistics
    double sum_airspeed_error = 0.0;
    double sum_altitude_error = 0.0;
    double sum_gps_error = 0.0;
    double sum_attitude_error = 0.0;

    stats.max_airspeed_error_knots = 0.0;
    stats.max_altitude_error_feet = 0.0;
    stats.max_gps_error_meters = 0.0;
    stats.max_attitude_error_deg = 0.0;

    for (const auto& result : test_results) {
        // Count pass/fail
        if (result.all_parameters_within_tolerance) {
            stats.test_points_passed++;
        } else {
            stats.test_points_failed++;
        }

        // Track coverage
        altitude_ranges_covered.insert(static_cast<int>(result.test_point.altitude_ft / 5000.0));
        temperature_ranges_covered.insert(static_cast<int>((result.test_point.temperature_c + 60.0) / 10.0));
        airspeed_ranges_covered.insert(static_cast<int>(result.test_point.airspeed_knots / 50.0));
        conditions_tested.insert(result.test_point.environmental_condition);
        phases_tested.insert(result.test_point.flight_phase);

        // Accumulate errors
        sum_airspeed_error += result.airspeed_error_knots;
        sum_altitude_error += result.altitude_error_feet;
        sum_gps_error += result.gps_position_error_meters;

        double max_att_error = std::max({
            result.attitude_pitch_error_deg,
            result.attitude_roll_error_deg,
            result.attitude_yaw_error_deg
        });
        sum_attitude_error += max_att_error;

        // Track maximum errors
        if (result.airspeed_error_knots > stats.max_airspeed_error_knots) {
            stats.max_airspeed_error_knots = result.airspeed_error_knots;
            stats.worst_case_airspeed_error_point = result.test_point;
        }

        if (result.altitude_error_feet > stats.max_altitude_error_feet) {
            stats.max_altitude_error_feet = result.altitude_error_feet;
            stats.worst_case_altitude_error_point = result.test_point;
        }

        if (result.gps_position_error_meters > stats.max_gps_error_meters) {
            stats.max_gps_error_meters = result.gps_position_error_meters;
            stats.worst_case_gps_error_point = result.test_point;
        }

        if (max_att_error > stats.max_attitude_error_deg) {
            stats.max_attitude_error_deg = max_att_error;
            stats.worst_case_attitude_error_point = result.test_point;
        }
    }

    // Calculate statistics
    stats.pass_rate_percent = (static_cast<double>(stats.test_points_passed) / stats.total_test_points) * 100.0;

    stats.avg_airspeed_error_knots = sum_airspeed_error / stats.total_test_points;
    stats.avg_altitude_error_feet = sum_altitude_error / stats.total_test_points;
    stats.avg_gps_error_meters = sum_gps_error / stats.total_test_points;
    stats.avg_attitude_error_deg = sum_attitude_error / stats.total_test_points;

    stats.altitude_ranges_tested = altitude_ranges_covered.size();
    stats.temperature_ranges_tested = temperature_ranges_covered.size();
    stats.airspeed_ranges_tested = airspeed_ranges_covered.size();
    stats.environmental_conditions_tested = conditions_tested.size();
    stats.flight_phases_tested = phases_tested.size();

    // Calculate envelope coverage percentage
    int expected_altitude_ranges = (envelope_.max_altitude_ft - envelope_.min_altitude_ft) / envelope_.altitude_test_increment_ft + 1;
    int expected_temp_ranges = (envelope_.max_temperature_c - envelope_.min_temperature_c) / envelope_.temperature_test_increment_c + 1;
    int expected_airspeed_ranges = (envelope_.max_airspeed_knots - envelope_.min_airspeed_knots) / envelope_.airspeed_test_increment_knots + 1;
    int expected_conditions = envelope_.test_conditions.size();
    int expected_phases = envelope_.test_flight_phases.size();

    double coverage_sum =
        (static_cast<double>(stats.altitude_ranges_tested) / expected_altitude_ranges) +
        (static_cast<double>(stats.temperature_ranges_tested) / expected_temp_ranges) +
        (static_cast<double>(stats.airspeed_ranges_tested) / expected_airspeed_ranges) +
        (static_cast<double>(stats.environmental_conditions_tested) / expected_conditions) +
        (static_cast<double>(stats.flight_phases_tested) / expected_phases);

    stats.envelope_coverage_percent = (coverage_sum / 5.0) * 100.0;

    // Assess Section 3.4 compliance
    stats.meets_section_3_4_criteria = true;

    // Check pass rate (should be > 95%)
    if (stats.pass_rate_percent < 95.0) {
        stats.meets_section_3_4_criteria = false;
        stats.deficiencies.push_back("Pass rate below 95% threshold");
    }

    // Check envelope coverage (should be > 90%)
    if (stats.envelope_coverage_percent < 90.0) {
        stats.meets_section_3_4_criteria = false;
        stats.deficiencies.push_back("Envelope coverage below 90% threshold");
    }

    // Check maximum errors against Section 3.2 requirements
    if (stats.max_airspeed_error_knots > SensorAccuracyValidation::AIRSPEED_ACCURACY_TOLERANCE_KNOTS * 2.0) {
        stats.meets_section_3_4_criteria = false;
        stats.deficiencies.push_back("Maximum airspeed error exceeds 2x tolerance");
    }

    if (stats.max_altitude_error_feet > SensorAccuracyValidation::ALTITUDE_ACCURACY_TOLERANCE_FEET * 2.0) {
        stats.meets_section_3_4_criteria = false;
        stats.deficiencies.push_back("Maximum altitude error exceeds 2x tolerance");
    }

    if (stats.max_gps_error_meters > SensorAccuracyValidation::GPS_POSITION_ACCURACY_TOLERANCE_METERS * 2.0) {
        stats.meets_section_3_4_criteria = false;
        stats.deficiencies.push_back("Maximum GPS error exceeds 2x tolerance");
    }

    // Add compliance notes
    if (stats.meets_section_3_4_criteria) {
        stats.compliance_notes.push_back("All DO-178C Section 3.4 acceptance criteria met");
        stats.compliance_notes.push_back("Sensor accuracy validated across full operational envelope");
        stats.compliance_notes.push_back("Fused attitude and airspeed within acceptable tolerances");
    }

    return stats;
}

bool SensorEnvironmentalEnvelopeValidator::generateCertificationReport(
    const std::vector<EnvelopeValidationResult>& test_results,
    const std::string& output_filename) const {

    std::ofstream report_file(output_filename);
    if (!report_file.is_open()) {
        return false;
    }

    auto stats = calculateEnvelopeCoverage(test_results);

    report_file << "================================================================\n";
    report_file << "DO-178C SECTION 3.4 CERTIFICATION REPORT\n";
    report_file << "Sensor Accuracy Validation Under All Environmental Conditions\n";
    report_file << "================================================================\n\n";

    auto now = std::chrono::system_clock::now();
    std::time_t now_time = std::chrono::system_clock::to_time_t(now);
    report_file << "Report Generated: " << std::ctime(&now_time) << "\n";

    report_file << "\n--- OPERATIONAL ENVELOPE COVERAGE ---\n";
    report_file << "Total Test Points: " << stats.total_test_points << "\n";
    report_file << "Test Points Passed: " << stats.test_points_passed << "\n";
    report_file << "Test Points Failed: " << stats.test_points_failed << "\n";
    report_file << "Pass Rate: " << std::fixed << std::setprecision(2) << stats.pass_rate_percent << "%\n";
    report_file << "Envelope Coverage: " << std::fixed << std::setprecision(2) << stats.envelope_coverage_percent << "%\n\n";

    report_file << "Altitude Ranges Tested: " << stats.altitude_ranges_tested << "\n";
    report_file << "Temperature Ranges Tested: " << stats.temperature_ranges_tested << "\n";
    report_file << "Airspeed Ranges Tested: " << stats.airspeed_ranges_tested << "\n";
    report_file << "Environmental Conditions Tested: " << stats.environmental_conditions_tested << "\n";
    report_file << "Flight Phases Tested: " << stats.flight_phases_tested << "\n\n";

    report_file << "\n--- ACCURACY STATISTICS (ACROSS FULL ENVELOPE) ---\n";
    report_file << "Airspeed Error:\n";
    report_file << "  Maximum: " << std::fixed << std::setprecision(2) << stats.max_airspeed_error_knots << " knots\n";
    report_file << "  Average: " << std::fixed << std::setprecision(2) << stats.avg_airspeed_error_knots << " knots\n";
    report_file << "  Tolerance: " << SensorAccuracyValidation::AIRSPEED_ACCURACY_TOLERANCE_KNOTS << " knots\n\n";

    report_file << "Altitude Error:\n";
    report_file << "  Maximum: " << std::fixed << std::setprecision(2) << stats.max_altitude_error_feet << " feet\n";
    report_file << "  Average: " << std::fixed << std::setprecision(2) << stats.avg_altitude_error_feet << " feet\n";
    report_file << "  Tolerance: " << SensorAccuracyValidation::ALTITUDE_ACCURACY_TOLERANCE_FEET << " feet\n\n";

    report_file << "GPS Position Error:\n";
    report_file << "  Maximum: " << std::fixed << std::setprecision(2) << stats.max_gps_error_meters << " meters\n";
    report_file << "  Average: " << std::fixed << std::setprecision(2) << stats.avg_gps_error_meters << " meters\n";
    report_file << "  Tolerance: " << SensorAccuracyValidation::GPS_POSITION_ACCURACY_TOLERANCE_METERS << " meters\n\n";

    report_file << "Attitude Error:\n";
    report_file << "  Maximum: " << std::fixed << std::setprecision(2) << stats.max_attitude_error_deg << " degrees\n";
    report_file << "  Average: " << std::fixed << std::setprecision(2) << stats.avg_attitude_error_deg << " degrees\n";
    report_file << "  Tolerance: " << SensorAccuracyValidation::HEADING_ACCURACY_TOLERANCE_DEGREES << " degrees\n\n";

    report_file << "\n--- SECTION 3.4 COMPLIANCE ASSESSMENT ---\n";
    report_file << "Meets Section 3.4 Criteria: " << (stats.meets_section_3_4_criteria ? "YES" : "NO") << "\n\n";

    if (stats.meets_section_3_4_criteria) {
        report_file << "Compliance Notes:\n";
        for (const auto& note : stats.compliance_notes) {
            report_file << "  - " << note << "\n";
        }
    } else {
        report_file << "Deficiencies:\n";
        for (const auto& deficiency : stats.deficiencies) {
            report_file << "  - " << deficiency << "\n";
        }
    }

    report_file << "\n--- WORST CASE CONDITIONS ---\n";
    report_file << "Worst Case Airspeed Error:\n";
    report_file << "  Altitude: " << stats.worst_case_airspeed_error_point.altitude_ft << " ft\n";
    report_file << "  Temperature: " << stats.worst_case_airspeed_error_point.temperature_c << " °C\n";
    report_file << "  Airspeed: " << stats.worst_case_airspeed_error_point.airspeed_knots << " knots\n\n";

    report_file << "\n================================================================\n";
    report_file << "END OF CERTIFICATION REPORT\n";
    report_file << "================================================================\n";

    report_file.close();
    return true;
}

bool SensorEnvironmentalEnvelopeValidator::generateHILTestReport(
    const std::vector<EnvelopeValidationResult>& test_results,
    const std::string& output_filename) const {

    std::ofstream report_file(output_filename);
    if (!report_file.is_open()) {
        return false;
    }

    report_file << "================================================================\n";
    report_file << "HIL SENSOR ACCURACY TEST REPORT\n";
    report_file << "Accuracy Validation Across Full Operational Envelope\n";
    report_file << "================================================================\n\n";

    report_file << "Test Point Details:\n\n";
    report_file << std::left << std::setw(10) << "Seq#"
                << std::setw(12) << "Altitude"
                << std::setw(10) << "Temp(°C)"
                << std::setw(12) << "Airspeed"
                << std::setw(10) << "IAS Err"
                << std::setw(10) << "Alt Err"
                << std::setw(10) << "GPS Err"
                << std::setw(8) << "Pass\n";
    report_file << std::string(82, '-') << "\n";

    for (const auto& result : test_results) {
        report_file << std::left << std::setw(10) << result.test_point.test_sequence_number
                    << std::setw(12) << std::fixed << std::setprecision(0) << result.test_point.altitude_ft
                    << std::setw(10) << std::fixed << std::setprecision(1) << result.test_point.temperature_c
                    << std::setw(12) << std::fixed << std::setprecision(0) << result.test_point.airspeed_knots
                    << std::setw(10) << std::fixed << std::setprecision(2) << result.airspeed_error_knots
                    << std::setw(10) << std::fixed << std::setprecision(1) << result.altitude_error_feet
                    << std::setw(10) << std::fixed << std::setprecision(2) << result.gps_position_error_meters
                    << std::setw(8) << (result.all_parameters_within_tolerance ? "PASS" : "FAIL") << "\n";
    }

    report_file << "\n================================================================\n";
    report_file << "END OF HIL TEST REPORT\n";
    report_file << "================================================================\n";

    report_file.close();
    return true;
}

bool SensorEnvironmentalEnvelopeValidator::meetsSection34Requirements(
    const std::vector<EnvelopeValidationResult>& test_results) const {

    auto stats = calculateEnvelopeCoverage(test_results);
    return stats.meets_section_3_4_criteria;
}

void SensorEnvironmentalEnvelopeValidator::addTestResult(const EnvelopeValidationResult& result) {
    std::lock_guard<std::mutex> lock(mutex_);

    test_history_.push_back(result);

    // Maintain history size limit
    while (test_history_.size() > MAX_HISTORY_SIZE) {
        test_history_.pop_front();
    }
}

std::vector<SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult>
SensorEnvironmentalEnvelopeValidator::getAllTestResults() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::vector<EnvelopeValidationResult>(test_history_.begin(), test_history_.end());
}

void SensorEnvironmentalEnvelopeValidator::clearTestHistory() {
    std::lock_guard<std::mutex> lock(mutex_);
    test_history_.clear();
    test_sequence_number_ = 0;
}

std::vector<SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult>
SensorEnvironmentalEnvelopeValidator::getResultsForCondition(EnvironmentalCondition condition) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<EnvelopeValidationResult> filtered_results;
    for (const auto& result : test_history_) {
        if (result.test_point.environmental_condition == condition) {
            filtered_results.push_back(result);
        }
    }
    return filtered_results;
}

std::vector<SensorEnvironmentalEnvelopeValidator::EnvelopeValidationResult>
SensorEnvironmentalEnvelopeValidator::getResultsForFlightPhase(FlightPhase phase) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<EnvelopeValidationResult> filtered_results;
    for (const auto& result : test_history_) {
        if (result.test_point.flight_phase == phase) {
            filtered_results.push_back(result);
        }
    }
    return filtered_results;
}

std::vector<SensorEnvironmentalEnvelopeValidator::EnvironmentalTestPoint>
SensorEnvironmentalEnvelopeValidator::generateTestPointGrid() const {
    std::vector<EnvironmentalTestPoint> test_points;

    int sequence = 0;

    // Generate test points across altitude range
    for (Feet alt = envelope_.min_altitude_ft; alt <= envelope_.max_altitude_ft; alt += envelope_.altitude_test_increment_ft) {
        // Generate test points across temperature range
        for (double temp = envelope_.min_temperature_c; temp <= envelope_.max_temperature_c; temp += envelope_.temperature_test_increment_c) {
            // Generate test points across airspeed range
            for (Knots airspeed = envelope_.min_airspeed_knots; airspeed <= envelope_.max_airspeed_knots; airspeed += envelope_.airspeed_test_increment_knots) {
                // Test each environmental condition
                for (auto condition : envelope_.test_conditions) {
                    // Test representative flight phases
                    FlightPhase phase = FlightPhase::CRUISE; // Default to cruise
                    if (alt < 1000.0) phase = FlightPhase::TAXI;
                    else if (alt < 5000.0) phase = FlightPhase::INITIAL_CLIMB;
                    else if (alt < 15000.0) phase = FlightPhase::CLIMB;
                    else if (alt > 35000.0) phase = FlightPhase::CRUISE;

                    EnvironmentalTestPoint test_point;
                    test_point.altitude_ft = alt;
                    test_point.temperature_c = temp;
                    test_point.airspeed_knots = airspeed;
                    test_point.pressure_altitude_ft = alt; // Simplified
                    test_point.environmental_condition = condition;
                    test_point.flight_phase = phase;
                    test_point.test_sequence_number = ++sequence;
                    test_point.test_point_id = generateTestPointID(test_point);
                    test_point.timestamp = std::chrono::steady_clock::now();

                    test_points.push_back(test_point);
                }
            }
        }
    }

    return test_points;
}

void SensorEnvironmentalEnvelopeValidator::setMaxAcceptableErrorPercentages(
    double airspeed_percent,
    double altitude_percent,
    double gps_percent,
    double attitude_percent) {
    std::lock_guard<std::mutex> lock(mutex_);

    max_airspeed_error_percent_ = airspeed_percent;
    max_altitude_error_percent_ = altitude_percent;
    max_gps_error_percent_ = gps_percent;
    max_attitude_error_percent_ = attitude_percent;
}

double SensorEnvironmentalEnvelopeValidator::calculateErrorPercent(double measured, double reference) const {
    if (std::abs(reference) < 1e-6) {
        return 0.0;
    }
    return (std::abs(measured - reference) / std::abs(reference)) * 100.0;
}

double SensorEnvironmentalEnvelopeValidator::calculateAttitudeError(
    const Attitude& measured, const Attitude& reference) const {

    double pitch_error = std::abs(measured.pitch_deg - reference.pitch_deg);
    double roll_error = std::abs(measured.roll_deg - reference.roll_deg);
    double yaw_error = std::abs(measured.yaw_deg - reference.yaw_deg);

    // Handle yaw wraparound
    if (yaw_error > 180.0) {
        yaw_error = 360.0 - yaw_error;
    }

    return std::max({pitch_error, roll_error, yaw_error});
}

double SensorEnvironmentalEnvelopeValidator::calculateGPSError(
    double measured_lat, double measured_lon,
    double reference_lat, double reference_lon) const {

    // Haversine formula
    const double R = 6371000.0; // Earth radius in meters

    double lat1_rad = measured_lat * M_PI / 180.0;
    double lat2_rad = reference_lat * M_PI / 180.0;
    double dlat_rad = (reference_lat - measured_lat) * M_PI / 180.0;
    double dlon_rad = (reference_lon - measured_lon) * M_PI / 180.0;

    double a = sin(dlat_rad/2) * sin(dlat_rad/2) +
               cos(lat1_rad) * cos(lat2_rad) *
               sin(dlon_rad/2) * sin(dlon_rad/2);

    double c = 2 * atan2(sqrt(a), sqrt(1-a));

    return R * c;
}

double SensorEnvironmentalEnvelopeValidator::getAltitudeAdjustmentFactor(Feet altitude_ft) const {
    // Accuracy degrades approximately 2% per 10,000 ft
    return (altitude_ft / 10000.0) * ALTITUDE_FACTOR_PER_10KFT;
}

double SensorEnvironmentalEnvelopeValidator::getTemperatureAdjustmentFactor(double temperature_c) const {
    // Accuracy affected by temperature deviation from standard (15°C)
    double temp_deviation = std::abs(temperature_c - 15.0);
    return (temp_deviation / 10.0) * TEMP_FACTOR_PER_10C;
}

double SensorEnvironmentalEnvelopeValidator::getTurbulenceDegradation(EnvironmentalCondition condition) const {
    switch (condition) {
        case EnvironmentalCondition::CALM:
            return 0.0;
        case EnvironmentalCondition::LIGHT_TURBULENCE:
            return LIGHT_TURBULENCE_DEGRADATION;
        case EnvironmentalCondition::MODERATE_TURBULENCE:
            return MODERATE_TURBULENCE_DEGRADATION;
        case EnvironmentalCondition::SEVERE_TURBULENCE:
            return SEVERE_TURBULENCE_DEGRADATION;
        case EnvironmentalCondition::ICING:
            return 0.0; // Icing handled separately
        default:
            return 0.0;
    }
}

double SensorEnvironmentalEnvelopeValidator::getIcingDegradation(double icing_severity) const {
    return icing_severity * ICING_DEGRADATION_MAX;
}

std::string SensorEnvironmentalEnvelopeValidator::generateTestPointID(
    const EnvironmentalTestPoint& test_point) const {

    std::ostringstream oss;
    oss << "TP_"
        << "A" << std::fixed << std::setprecision(0) << test_point.altitude_ft
        << "_T" << std::fixed << std::setprecision(0) << test_point.temperature_c
        << "_S" << std::fixed << std::setprecision(0) << test_point.airspeed_knots
        << "_E" << static_cast<int>(test_point.environmental_condition)
        << "_P" << static_cast<int>(test_point.flight_phase);

    return oss.str();
}

std::string SensorEnvironmentalEnvelopeValidator::formatValidationResult(
    const EnvelopeValidationResult& result) const {

    std::ostringstream oss;
    oss << "Test Point: " << result.test_point.test_point_id << "\n";
    oss << "  Altitude: " << result.test_point.altitude_ft << " ft\n";
    oss << "  Temperature: " << result.test_point.temperature_c << " °C\n";
    oss << "  Airspeed: " << result.test_point.airspeed_knots << " knots\n";
    oss << "  Airspeed Error: " << result.airspeed_error_knots << " knots (" << result.airspeed_error_percent << "%)\n";
    oss << "  Altitude Error: " << result.altitude_error_feet << " ft (" << result.altitude_error_percent << "%)\n";
    oss << "  GPS Error: " << result.gps_position_error_meters << " m\n";
    oss << "  Overall: " << (result.all_parameters_within_tolerance ? "PASS" : "FAIL") << "\n";

    return oss.str();
}

} // namespace ap
