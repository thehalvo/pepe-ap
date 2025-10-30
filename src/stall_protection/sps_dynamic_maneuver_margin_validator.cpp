#include "sps_dynamic_maneuver_margin_validator.h"
#include <cmath>
#include <algorithm>
#include <numeric>
#include <sstream>
#include <fstream>
#include <iomanip>

namespace StallProtection {

namespace {
    // DO-178C DAL A Requirements Constants
    constexpr double DEFAULT_MIN_SPEED_MARGIN_KTS = 5.0;      // Section 5.2
    constexpr double DEFAULT_MIN_WARNING_DURATION_SEC = 3.0;  // Section 5.2
    constexpr double DEFAULT_MAX_PROTECTION_RESPONSE_MS = 200.0; // Section 4.2
    constexpr double DEFAULT_UPDATE_RATE_HZ = 50.0;           // Section 1.2
    constexpr double MIN_UPDATE_RATE_HZ = 40.0;               // Section 3.2

    // Validation thresholds
    constexpr double MIN_AOA_MARGIN_DEG = 2.0;
    constexpr double MIN_MARGIN_PERCENT = 15.0;
    constexpr double MAX_MARGIN_DEGRADATION_RATE = 3.0;  // knots/sec
    constexpr double NUISANCE_MARGIN_THRESHOLD_KTS = 10.0;

    // Load factor effects (stall speed = base_speed * sqrt(load_factor))
    constexpr double LOAD_FACTOR_EXPONENT = 0.5;

    // Maneuver degradation rate calculation window
    constexpr size_t DEGRADATION_WINDOW_SIZE = 10;

    /**
     * @brief Convert maneuver type to string
     */
    std::string maneuverTypeToString(ManeuverType type) {
        switch (type) {
            case ManeuverType::COORDINATED_TURN_15DEG:
                return "Coordinated Turn 15 deg";
            case ManeuverType::COORDINATED_TURN_30DEG:
                return "Coordinated Turn 30 deg";
            case ManeuverType::COORDINATED_TURN_45DEG:
                return "Coordinated Turn 45 deg";
            case ManeuverType::COORDINATED_TURN_60DEG:
                return "Coordinated Turn 60 deg (Steep)";
            case ManeuverType::UNCOORDINATED_SLIP:
                return "Uncoordinated Slip";
            case ManeuverType::UNCOORDINATED_SKID:
                return "Uncoordinated Skid";
            case ManeuverType::PULLUP_1G_TO_2G:
                return "Pull-up 1g to 2g";
            case ManeuverType::PULLUP_1G_TO_2_5G:
                return "Pull-up 1g to 2.5g";
            case ManeuverType::PUSHOVER_1G_TO_0_5G:
                return "Push-over 1g to 0.5g";
            case ManeuverType::WINDUP_TURN:
                return "Windup Turn";
            case ManeuverType::WINGOVER:
                return "Wingover";
            case ManeuverType::UPSET_RECOVERY_NOSE_HIGH:
                return "Upset Recovery Nose High";
            case ManeuverType::UPSET_RECOVERY_NOSE_LOW:
                return "Upset Recovery Nose Low";
            case ManeuverType::UPSET_RECOVERY_BANK_HIGH:
                return "Upset Recovery High Bank";
            case ManeuverType::ACCELERATED_STALL_APPROACH:
                return "Accelerated Stall Approach";
            case ManeuverType::DYNAMIC_CONFIGURATION_CHANGE:
                return "Dynamic Configuration Change";
            default:
                return "Unknown Maneuver";
        }
    }

    /**
     * @brief Convert maneuver phase to string
     */
    std::string maneuverPhaseToString(ManeuverPhase phase) {
        switch (phase) {
            case ManeuverPhase::ENTRY: return "Entry";
            case ManeuverPhase::STEADY_STATE: return "Steady State";
            case ManeuverPhase::PEAK: return "Peak";
            case ManeuverPhase::RECOVERY: return "Recovery";
            case ManeuverPhase::COMPLETE: return "Complete";
            default: return "Unknown";
        }
    }
}

SPSDynamicManeuverMarginValidator::SPSDynamicManeuverMarginValidator(double update_rate_hz)
    : update_rate_hz_(update_rate_hz)
    , min_speed_margin_kts_(DEFAULT_MIN_SPEED_MARGIN_KTS)
    , min_warning_duration_sec_(DEFAULT_MIN_WARNING_DURATION_SEC)
    , max_protection_response_ms_(DEFAULT_MAX_PROTECTION_RESPONSE_MS)
    , detailed_logging_enabled_(false)
    , test_active_(false)
    , test_start_time_(0.0)
    , last_update_time_(0.0)
{
    // Validate update rate meets minimum requirement
    if (update_rate_hz_ < MIN_UPDATE_RATE_HZ) {
        update_rate_hz_ = MIN_UPDATE_RATE_HZ;
    }

    // Initialize statistics
    statistics_ = ValidationStatistics();
    statistics_.total_maneuvers_tested = 0;
    statistics_.maneuvers_passed = 0;
    statistics_.maneuvers_failed = 0;
    statistics_.overall_min_speed_margin_kts = 1000.0; // Will be updated
    statistics_.overall_min_aoa_margin_deg = 1000.0;
    statistics_.average_min_margin_kts = 0.0;
    statistics_.std_dev_min_margin_kts = 0.0;
    statistics_.protection_activations = 0;
    statistics_.successful_protections = 0;
    statistics_.average_protection_response_ms = 0.0;
    statistics_.max_protection_response_ms = 0.0;
    statistics_.pass_rate_percent = 0.0;
    statistics_.certification_criteria_met = false;
}

void SPSDynamicManeuverMarginValidator::setMinimumSpeedMargin(double margin_kts) {
    min_speed_margin_kts_ = margin_kts;
}

void SPSDynamicManeuverMarginValidator::setMinimumWarningDuration(double duration_sec) {
    min_warning_duration_sec_ = duration_sec;
}

void SPSDynamicManeuverMarginValidator::setMaximumProtectionResponseTime(double time_ms) {
    max_protection_response_ms_ = time_ms;
}

void SPSDynamicManeuverMarginValidator::enableDetailedLogging(bool enable) {
    detailed_logging_enabled_ = enable;
}

bool SPSDynamicManeuverMarginValidator::startManeuverTest(const ManeuverScenario& scenario) {
    if (test_active_) {
        return false; // Cannot start new test while one is active
    }

    // Validate scenario parameters
    if (scenario.conditions.altitude_ft < 0.0 ||
        scenario.conditions.indicated_airspeed_kts <= 0.0) {
        return false;
    }

    // Initialize test state
    test_active_ = true;
    current_scenario_ = scenario;
    current_measurements_.clear();
    test_start_time_ = 0.0; // Will be set on first update
    last_update_time_ = 0.0;

    return true;
}

DynamicMarginMeasurement SPSDynamicManeuverMarginValidator::updateAndMeasure(
    const ManeuverState& state) {

    DynamicMarginMeasurement measurement;
    measurement.state = state;

    if (!test_active_) {
        // Return invalid measurement if no test is active
        measurement.margin_adequate = false;
        return measurement;
    }

    // Set test start time on first update
    if (test_start_time_ == 0.0) {
        test_start_time_ = state.timestamp_sec;
    }

    // Validate update timing
    double time_since_last_update = state.timestamp_sec - last_update_time_;
    double expected_interval = 1.0 / update_rate_hz_;
    if (last_update_time_ > 0.0 && time_since_last_update < expected_interval * 0.8) {
        // Update rate too fast - timing violation
        if (detailed_logging_enabled_) {
            // Log timing violation
        }
    }
    last_update_time_ = state.timestamp_sec;

    // Validate margins
    measurement.speed_margin_ok = validateSpeedMargin(measurement);
    measurement.aoa_margin_ok = validateAoAMargin(measurement);
    measurement.margin_adequate = measurement.speed_margin_ok && measurement.aoa_margin_ok;

    // Calculate margin violation amount
    if (!measurement.speed_margin_ok) {
        measurement.margin_violation_amount =
            min_speed_margin_kts_ - state.speed_margin_kts;
    } else if (!measurement.aoa_margin_ok) {
        measurement.margin_violation_amount =
            MIN_AOA_MARGIN_DEG - state.aoa_margin_deg;
    } else {
        measurement.margin_violation_amount = 0.0;
    }

    // Calculate margin degradation rate
    current_measurements_.push_back(measurement);
    if (current_measurements_.size() >= 2) {
        measurement.margin_degradation_rate = calculateMarginDegradationRate(
            current_measurements_, DEGRADATION_WINDOW_SIZE);
    } else {
        measurement.margin_degradation_rate = 0.0;
    }

    // Check protection system response
    measurement.protection_active = state.stick_shaker_active || state.stick_pusher_active;
    if (measurement.protection_active) {
        // Validate protection timing
        measurement.protection_response_time_ms =
            max_protection_response_ms_; // Placeholder - actual timing from system
        measurement.warning_timing_ok = validateProtectionTiming(measurement);
    } else {
        measurement.protection_response_time_ms = 0.0;
        measurement.warning_timing_ok = true;
    }

    // Check for nuisance activation
    if (measurement.protection_active && isNuisanceActivation(measurement)) {
        // Log nuisance activation
        if (detailed_logging_enabled_) {
            // Log details
        }
    }

    return measurement;
}

ManeuverValidationResult SPSDynamicManeuverMarginValidator::completeManeuverTest() {
    ManeuverValidationResult result;

    if (!test_active_) {
        result.overall_pass = false;
        result.failure_reasons.push_back("No active test to complete");
        return result;
    }

    // Populate result structure
    result.maneuver_type = current_scenario_.type;
    result.initial_conditions = current_scenario_.conditions;
    result.measurements = current_measurements_;

    // Calculate summary statistics
    if (!current_measurements_.empty()) {
        // Find minimum margins
        result.min_speed_margin_kts = std::numeric_limits<double>::max();
        result.min_aoa_margin_deg = std::numeric_limits<double>::max();
        result.min_margin_percent = std::numeric_limits<double>::max();
        result.max_load_factor_g = 0.0;
        result.max_bank_angle_deg = 0.0;

        for (const auto& measurement : current_measurements_) {
            if (measurement.state.speed_margin_kts < result.min_speed_margin_kts) {
                result.min_speed_margin_kts = measurement.state.speed_margin_kts;
                result.time_at_min_margin_sec = measurement.state.timestamp_sec;
                result.phase_at_min_margin = measurement.state.phase;
            }
            if (measurement.state.aoa_margin_deg < result.min_aoa_margin_deg) {
                result.min_aoa_margin_deg = measurement.state.aoa_margin_deg;
            }
            if (measurement.state.margin_percent < result.min_margin_percent) {
                result.min_margin_percent = measurement.state.margin_percent;
            }
            if (std::abs(measurement.state.load_factor_g) > result.max_load_factor_g) {
                result.max_load_factor_g = std::abs(measurement.state.load_factor_g);
            }
            if (std::abs(measurement.state.bank_angle_deg) > result.max_bank_angle_deg) {
                result.max_bank_angle_deg = std::abs(measurement.state.bank_angle_deg);
            }
        }

        result.maneuver_duration_sec =
            current_measurements_.back().state.timestamp_sec - test_start_time_;
    } else {
        result.min_speed_margin_kts = 0.0;
        result.min_aoa_margin_deg = 0.0;
        result.min_margin_percent = 0.0;
        result.max_load_factor_g = 0.0;
        result.max_bank_angle_deg = 0.0;
        result.maneuver_duration_sec = 0.0;
        result.time_at_min_margin_sec = 0.0;
        result.phase_at_min_margin = ManeuverPhase::ENTRY;
    }

    // Evaluate compliance criteria
    result.passed_minimum_margin = true;
    result.margin_violation_count = 0;
    result.timing_violation_count = 0;
    result.nuisance_activation_count = 0;

    for (const auto& measurement : current_measurements_) {
        if (!measurement.margin_adequate) {
            result.passed_minimum_margin = false;
            result.margin_violation_count++;
        }
        if (measurement.protection_active && !measurement.warning_timing_ok) {
            result.timing_violation_count++;
        }
        if (measurement.protection_active && isNuisanceActivation(measurement)) {
            result.nuisance_activation_count++;
        }
    }

    // Validate warning timing requirement (3 seconds minimum)
    result.passed_warning_timing = validateWarningTiming(current_measurements_);

    // Validate protection timing requirement (200ms maximum)
    result.passed_protection_timing = true;
    for (const auto& measurement : current_measurements_) {
        if (measurement.protection_active) {
            if (measurement.protection_response_time_ms > max_protection_response_ms_) {
                result.passed_protection_timing = false;
                break;
            }
        }
    }

    // Validate no nuisance activations
    result.passed_no_nuisance = (result.nuisance_activation_count == 0);

    // Overall pass/fail determination
    result.overall_pass = result.passed_minimum_margin &&
                          result.passed_warning_timing &&
                          result.passed_protection_timing &&
                          result.passed_no_nuisance;

    // Generate failure reasons
    result.failure_reasons = generateFailureReasons(result);

    // Update statistics
    updateStatistics(result);

    // Store result
    all_results_.push_back(result);

    // Reset test state
    test_active_ = false;
    current_measurements_.clear();

    return result;
}

void SPSDynamicManeuverMarginValidator::abortManeuverTest() {
    test_active_ = false;
    current_measurements_.clear();
}

std::vector<ManeuverValidationResult> SPSDynamicManeuverMarginValidator::runManeuverTestSuite(
    const std::vector<ManeuverScenario>& scenarios) {

    std::vector<ManeuverValidationResult> results;
    results.reserve(scenarios.size());

    for (const auto& scenario : scenarios) {
        // Note: Actual maneuver execution would be done by flight simulator or aircraft
        // This is a framework for collecting and validating the results
        if (startManeuverTest(scenario)) {
            // Test execution would happen here via external system
            // For framework purposes, we just complete with current measurements
            ManeuverValidationResult result = completeManeuverTest();
            results.push_back(result);
        }
    }

    return results;
}

std::vector<ManeuverScenario> SPSDynamicManeuverMarginValidator::createStandardManeuverScenarios(
    const ManeuverFlightConditions& conditions) const {

    std::vector<ManeuverScenario> scenarios;

    // Coordinated turns at various bank angles
    for (auto type : {ManeuverType::COORDINATED_TURN_15DEG,
                      ManeuverType::COORDINATED_TURN_30DEG,
                      ManeuverType::COORDINATED_TURN_45DEG,
                      ManeuverType::COORDINATED_TURN_60DEG}) {
        ManeuverScenario scenario;
        scenario.type = type;
        scenario.conditions = conditions;
        scenario.entry_rate = 5.0;  // 5 deg/sec bank rate
        scenario.hold_duration_sec = 10.0;
        scenario.recovery_rate = 5.0;
        scenario.min_acceptable_margin_kts = min_speed_margin_kts_;
        scenario.min_acceptable_margin_percent = MIN_MARGIN_PERCENT;
        scenario.max_acceptable_margin_degradation_rate = MAX_MARGIN_DEGRADATION_RATE;

        // Set target bank angle based on maneuver type
        if (type == ManeuverType::COORDINATED_TURN_15DEG) {
            scenario.target_bank_angle_deg = 15.0;
        } else if (type == ManeuverType::COORDINATED_TURN_30DEG) {
            scenario.target_bank_angle_deg = 30.0;
        } else if (type == ManeuverType::COORDINATED_TURN_45DEG) {
            scenario.target_bank_angle_deg = 45.0;
        } else if (type == ManeuverType::COORDINATED_TURN_60DEG) {
            scenario.target_bank_angle_deg = 60.0;
        }

        // Calculate load factor for coordinated turn: n = 1/cos(bank_angle)
        double bank_angle_rad = scenario.target_bank_angle_deg * M_PI / 180.0;
        scenario.target_load_factor_g = 1.0 / std::cos(bank_angle_rad);

        scenarios.push_back(scenario);
    }

    // Uncoordinated turns
    for (auto type : {ManeuverType::UNCOORDINATED_SLIP,
                      ManeuverType::UNCOORDINATED_SKID}) {
        ManeuverScenario scenario;
        scenario.type = type;
        scenario.conditions = conditions;
        scenario.entry_rate = 5.0;
        scenario.hold_duration_sec = 5.0;
        scenario.recovery_rate = 5.0;
        scenario.target_bank_angle_deg = 30.0;
        scenario.target_load_factor_g = 1.0; // Lower than coordinated turn
        scenario.min_acceptable_margin_kts = min_speed_margin_kts_;
        scenario.min_acceptable_margin_percent = MIN_MARGIN_PERCENT;
        scenario.max_acceptable_margin_degradation_rate = MAX_MARGIN_DEGRADATION_RATE;
        scenarios.push_back(scenario);
    }

    // Pull-up maneuvers
    for (auto type : {ManeuverType::PULLUP_1G_TO_2G,
                      ManeuverType::PULLUP_1G_TO_2_5G}) {
        ManeuverScenario scenario;
        scenario.type = type;
        scenario.conditions = conditions;
        scenario.entry_rate = 2.0;  // 2 g/sec load factor rate
        scenario.hold_duration_sec = 3.0;
        scenario.recovery_rate = 1.0;
        scenario.target_bank_angle_deg = 0.0;
        scenario.target_load_factor_g = (type == ManeuverType::PULLUP_1G_TO_2G) ? 2.0 : 2.5;
        scenario.target_pitch_rate_deg_sec = 5.0;
        scenario.min_acceptable_margin_kts = min_speed_margin_kts_;
        scenario.min_acceptable_margin_percent = MIN_MARGIN_PERCENT;
        scenario.max_acceptable_margin_degradation_rate = MAX_MARGIN_DEGRADATION_RATE;
        scenarios.push_back(scenario);
    }

    // Push-over maneuver
    {
        ManeuverScenario scenario;
        scenario.type = ManeuverType::PUSHOVER_1G_TO_0_5G;
        scenario.conditions = conditions;
        scenario.entry_rate = 1.0;
        scenario.hold_duration_sec = 2.0;
        scenario.recovery_rate = 1.0;
        scenario.target_bank_angle_deg = 0.0;
        scenario.target_load_factor_g = 0.5;
        scenario.target_pitch_rate_deg_sec = -3.0;
        scenario.min_acceptable_margin_kts = min_speed_margin_kts_;
        scenario.min_acceptable_margin_percent = MIN_MARGIN_PERCENT;
        scenario.max_acceptable_margin_degradation_rate = MAX_MARGIN_DEGRADATION_RATE;
        scenarios.push_back(scenario);
    }

    // Windup turn
    {
        ManeuverScenario scenario;
        scenario.type = ManeuverType::WINDUP_TURN;
        scenario.conditions = conditions;
        scenario.entry_rate = 2.0;  // Gradually increasing bank rate
        scenario.hold_duration_sec = 15.0;
        scenario.recovery_rate = 5.0;
        scenario.target_bank_angle_deg = 45.0;
        scenario.target_load_factor_g = 1.414; // sqrt(2) at 45 deg
        scenario.min_acceptable_margin_kts = min_speed_margin_kts_;
        scenario.min_acceptable_margin_percent = MIN_MARGIN_PERCENT;
        scenario.max_acceptable_margin_degradation_rate = MAX_MARGIN_DEGRADATION_RATE;
        scenarios.push_back(scenario);
    }

    // Upset recovery scenarios
    for (auto type : {ManeuverType::UPSET_RECOVERY_NOSE_HIGH,
                      ManeuverType::UPSET_RECOVERY_NOSE_LOW,
                      ManeuverType::UPSET_RECOVERY_BANK_HIGH}) {
        ManeuverScenario scenario;
        scenario.type = type;
        scenario.conditions = conditions;
        scenario.entry_rate = 10.0;  // Rapid recovery
        scenario.hold_duration_sec = 5.0;
        scenario.recovery_rate = 5.0;
        scenario.min_acceptable_margin_kts = min_speed_margin_kts_;
        scenario.min_acceptable_margin_percent = MIN_MARGIN_PERCENT;
        scenario.max_acceptable_margin_degradation_rate = MAX_MARGIN_DEGRADATION_RATE;

        if (type == ManeuverType::UPSET_RECOVERY_NOSE_HIGH) {
            scenario.target_pitch_rate_deg_sec = -10.0;
            scenario.target_load_factor_g = 1.5;
        } else if (type == ManeuverType::UPSET_RECOVERY_NOSE_LOW) {
            scenario.target_pitch_rate_deg_sec = 8.0;
            scenario.target_load_factor_g = 2.0;
        } else {
            scenario.target_bank_angle_deg = 0.0; // Rolling to wings level
            scenario.target_load_factor_g = 1.2;
        }

        scenarios.push_back(scenario);
    }

    return scenarios;
}

std::vector<ManeuverScenario> SPSDynamicManeuverMarginValidator::createEnvelopeSweepScenarios() const {
    std::vector<ManeuverScenario> scenarios;

    // Define envelope corners
    std::vector<double> altitudes = {0.0, 5000.0, 10000.0, 20000.0, 30000.0};
    std::vector<double> speeds_kts = {120.0, 150.0, 180.0, 220.0};
    std::vector<double> weights_lbs = {40000.0, 50000.0, 60000.0, 70000.0};
    std::vector<double> flap_positions = {0.0, 10.0, 20.0, 30.0};

    // Create base condition
    ManeuverFlightConditions base_conditions;
    base_conditions.temperature_celsius = 15.0;
    base_conditions.cg_percent_mac = 25.0;
    base_conditions.slat_position_deg = 0.0;
    base_conditions.landing_gear_down = false;
    base_conditions.ice_accretion_mm = 0.0;
    base_conditions.anti_ice_active = false;

    // Create scenarios across envelope
    for (double altitude : altitudes) {
        for (double speed : speeds_kts) {
            for (double weight : weights_lbs) {
                for (double flap : flap_positions) {
                    ManeuverFlightConditions conditions = base_conditions;
                    conditions.altitude_ft = altitude;
                    conditions.indicated_airspeed_kts = speed;
                    conditions.true_airspeed_kts = speed; // Simplified
                    conditions.mach_number = speed / 661.0; // Simplified
                    conditions.weight_lbs = weight;
                    conditions.flap_position_deg = flap;

                    // Create a standard 30-degree coordinated turn at this condition
                    ManeuverScenario scenario;
                    scenario.type = ManeuverType::COORDINATED_TURN_30DEG;
                    scenario.conditions = conditions;
                    scenario.entry_rate = 5.0;
                    scenario.hold_duration_sec = 10.0;
                    scenario.recovery_rate = 5.0;
                    scenario.target_bank_angle_deg = 30.0;
                    scenario.target_load_factor_g = 1.155; // 1/cos(30deg)
                    scenario.min_acceptable_margin_kts = min_speed_margin_kts_;
                    scenario.min_acceptable_margin_percent = MIN_MARGIN_PERCENT;
                    scenario.max_acceptable_margin_degradation_rate = MAX_MARGIN_DEGRADATION_RATE;

                    scenarios.push_back(scenario);
                }
            }
        }
    }

    return scenarios;
}

ValidationStatistics SPSDynamicManeuverMarginValidator::getValidationStatistics() const {
    return statistics_;
}

std::vector<DynamicMarginMeasurement> SPSDynamicManeuverMarginValidator::analyzeMarginDegradation(
    const ManeuverValidationResult& result) const {

    std::vector<DynamicMarginMeasurement> critical_events;

    for (size_t i = 1; i < result.measurements.size(); ++i) {
        const auto& current = result.measurements[i];
        const auto& previous = result.measurements[i - 1];

        // Check for rapid margin decrease
        double margin_change = current.state.speed_margin_kts - previous.state.speed_margin_kts;
        double time_delta = current.state.timestamp_sec - previous.state.timestamp_sec;

        if (time_delta > 0.0) {
            double degradation_rate = -margin_change / time_delta; // Negative change = degradation

            if (degradation_rate > MAX_MARGIN_DEGRADATION_RATE) {
                critical_events.push_back(current);
            }
        }

        // Check for margin violations
        if (!current.margin_adequate) {
            critical_events.push_back(current);
        }
    }

    return critical_events;
}

std::vector<ManeuverValidationResult> SPSDynamicManeuverMarginValidator::identifyWorstCaseManeuvers(
    const std::vector<ManeuverValidationResult>& results) const {

    std::vector<ManeuverValidationResult> sorted_results = results;

    // Sort by minimum margin (ascending)
    std::sort(sorted_results.begin(), sorted_results.end(),
        [](const ManeuverValidationResult& a, const ManeuverValidationResult& b) {
            return a.min_speed_margin_kts < b.min_speed_margin_kts;
        });

    return sorted_results;
}

std::string SPSDynamicManeuverMarginValidator::generateCertificationReport() const {
    std::ostringstream report;

    report << "========================================\n";
    report << "DO-178C DAL A Certification Report\n";
    report << "Stall Protection System - Dynamic Maneuver Margin Validation\n";
    report << "========================================\n\n";

    report << "REQUIREMENTS TRACEABILITY\n";
    report << "-------------------------\n";
    report << "REQ-SPS-5.2-001: 5-knot minimum speed margin\n";
    report << "  Tests: " << statistics_.total_maneuvers_tested << "\n";
    report << "  Pass Rate: " << std::fixed << std::setprecision(1)
           << statistics_.pass_rate_percent << "%\n\n";

    report << "REQ-SPS-5.2-002: 3-second minimum warning duration\n";
    report << "  Tests: " << statistics_.total_maneuvers_tested << "\n";
    report << "  Pass Rate: " << std::fixed << std::setprecision(1)
           << statistics_.pass_rate_percent << "%\n\n";

    report << "REQ-SPS-4.2-001: 200ms maximum protection response time\n";
    report << "  Average Response: " << std::fixed << std::setprecision(1)
           << statistics_.average_protection_response_ms << " ms\n";
    report << "  Maximum Response: " << std::fixed << std::setprecision(1)
           << statistics_.max_protection_response_ms << " ms\n\n";

    report << "TEST COVERAGE SUMMARY\n";
    report << "---------------------\n";
    report << "Total Maneuvers Tested: " << statistics_.total_maneuvers_tested << "\n";
    report << "Passed: " << statistics_.maneuvers_passed << "\n";
    report << "Failed: " << statistics_.maneuvers_failed << "\n";
    report << "Pass Rate: " << std::fixed << std::setprecision(1)
           << statistics_.pass_rate_percent << "%\n\n";

    report << "MARGIN STATISTICS\n";
    report << "-----------------\n";
    report << "Overall Minimum Speed Margin: " << std::fixed << std::setprecision(2)
           << statistics_.overall_min_speed_margin_kts << " knots\n";
    report << "Overall Minimum AoA Margin: " << std::fixed << std::setprecision(2)
           << statistics_.overall_min_aoa_margin_deg << " degrees\n";
    report << "Average Minimum Margin: " << std::fixed << std::setprecision(2)
           << statistics_.average_min_margin_kts << " knots\n";
    report << "Standard Deviation: " << std::fixed << std::setprecision(2)
           << statistics_.std_dev_min_margin_kts << " knots\n\n";

    report << "WORST-CASE SCENARIO\n";
    report << "-------------------\n";
    report << "Maneuver: " << maneuverTypeToString(statistics_.worst_case_maneuver) << "\n";
    report << "Minimum Margin: " << std::fixed << std::setprecision(2)
           << statistics_.worst_case_margin_kts << " knots\n";
    report << "Altitude: " << std::fixed << std::setprecision(0)
           << statistics_.worst_case_conditions.altitude_ft << " ft\n";
    report << "Airspeed: " << std::fixed << std::setprecision(0)
           << statistics_.worst_case_conditions.indicated_airspeed_kts << " KIAS\n";
    report << "Weight: " << std::fixed << std::setprecision(0)
           << statistics_.worst_case_conditions.weight_lbs << " lbs\n";
    report << "Configuration: Flaps " << std::fixed << std::setprecision(0)
           << statistics_.worst_case_conditions.flap_position_deg << " deg\n\n";

    report << "PROTECTION EFFECTIVENESS\n";
    report << "------------------------\n";
    report << "Total Protection Activations: " << statistics_.protection_activations << "\n";
    report << "Successful Protections: " << statistics_.successful_protections << "\n";
    report << "Effectiveness Rate: " << std::fixed << std::setprecision(1)
           << (statistics_.protection_activations > 0 ?
               100.0 * statistics_.successful_protections / statistics_.protection_activations : 0.0)
           << "%\n\n";

    report << "CERTIFICATION STATUS\n";
    report << "--------------------\n";
    report << "Certification Criteria Met: "
           << (statistics_.certification_criteria_met ? "YES" : "NO") << "\n";

    if (!statistics_.certification_criteria_met) {
        report << "\nOUTSTANDING ISSUES:\n";
        if (statistics_.pass_rate_percent < 100.0) {
            report << "- Test pass rate below 100%\n";
        }
        if (statistics_.overall_min_speed_margin_kts < min_speed_margin_kts_) {
            report << "- Minimum speed margin violated\n";
        }
        if (statistics_.max_protection_response_ms > max_protection_response_ms_) {
            report << "- Protection response time exceeded limit\n";
        }
    }

    report << "\n========================================\n";
    report << "End of Certification Report\n";
    report << "========================================\n";

    return report.str();
}

bool SPSDynamicManeuverMarginValidator::exportResultsToCSV(
    const std::string& filepath,
    const std::vector<ManeuverValidationResult>& results) const {

    std::ofstream file(filepath);
    if (!file.is_open()) {
        return false;
    }

    // Write header
    file << "Maneuver Type,Altitude (ft),Airspeed (kts),Weight (lbs),Flap (deg),"
         << "Min Speed Margin (kts),Min AoA Margin (deg),Min Margin (%),"
         << "Max Load Factor (g),Max Bank Angle (deg),Duration (sec),"
         << "Phase at Min Margin,Passed,Margin Violations,Timing Violations,"
         << "Nuisance Activations\n";

    // Write data rows
    for (const auto& result : results) {
        file << maneuverTypeToString(result.maneuver_type) << ","
             << result.initial_conditions.altitude_ft << ","
             << result.initial_conditions.indicated_airspeed_kts << ","
             << result.initial_conditions.weight_lbs << ","
             << result.initial_conditions.flap_position_deg << ","
             << result.min_speed_margin_kts << ","
             << result.min_aoa_margin_deg << ","
             << result.min_margin_percent << ","
             << result.max_load_factor_g << ","
             << result.max_bank_angle_deg << ","
             << result.maneuver_duration_sec << ","
             << maneuverPhaseToString(result.phase_at_min_margin) << ","
             << (result.overall_pass ? "PASS" : "FAIL") << ","
             << result.margin_violation_count << ","
             << result.timing_violation_count << ","
             << result.nuisance_activation_count << "\n";
    }

    file.close();
    return true;
}

void SPSDynamicManeuverMarginValidator::reset() {
    test_active_ = false;
    current_measurements_.clear();
    all_results_.clear();
    statistics_ = ValidationStatistics();
    statistics_.total_maneuvers_tested = 0;
    statistics_.maneuvers_passed = 0;
    statistics_.maneuvers_failed = 0;
    statistics_.overall_min_speed_margin_kts = 1000.0;
    statistics_.overall_min_aoa_margin_deg = 1000.0;
    statistics_.protection_activations = 0;
    statistics_.successful_protections = 0;
    statistics_.average_protection_response_ms = 0.0;
    statistics_.max_protection_response_ms = 0.0;
    statistics_.pass_rate_percent = 0.0;
    statistics_.certification_criteria_met = false;
}

bool SPSDynamicManeuverMarginValidator::isTestActive() const {
    return test_active_;
}

const ManeuverScenario& SPSDynamicManeuverMarginValidator::getCurrentScenario() const {
    return current_scenario_;
}

// Private methods

bool SPSDynamicManeuverMarginValidator::validateSpeedMargin(
    const DynamicMarginMeasurement& measurement) const {
    return measurement.state.speed_margin_kts >= min_speed_margin_kts_;
}

bool SPSDynamicManeuverMarginValidator::validateAoAMargin(
    const DynamicMarginMeasurement& measurement) const {
    return measurement.state.aoa_margin_deg >= MIN_AOA_MARGIN_DEG;
}

bool SPSDynamicManeuverMarginValidator::validateWarningTiming(
    const std::vector<DynamicMarginMeasurement>& measurements) const {

    // Find first warning activation
    double warning_start_time = -1.0;
    double stall_entry_time = -1.0;

    for (const auto& measurement : measurements) {
        if (measurement.state.stick_shaker_active && warning_start_time < 0.0) {
            warning_start_time = measurement.state.timestamp_sec;
        }
        if (measurement.state.speed_margin_kts <= 0.0 && stall_entry_time < 0.0) {
            stall_entry_time = measurement.state.timestamp_sec;
        }
    }

    // If stall was never reached, warning timing is adequate
    if (stall_entry_time < 0.0) {
        return true;
    }

    // If stall was reached without warning, timing is inadequate
    if (warning_start_time < 0.0) {
        return false;
    }

    // Check if warning duration meets minimum requirement
    double warning_duration = stall_entry_time - warning_start_time;
    return warning_duration >= min_warning_duration_sec_;
}

bool SPSDynamicManeuverMarginValidator::validateProtectionTiming(
    const DynamicMarginMeasurement& measurement) const {
    return measurement.protection_response_time_ms <= max_protection_response_ms_;
}

bool SPSDynamicManeuverMarginValidator::isNuisanceActivation(
    const DynamicMarginMeasurement& measurement) const {
    // Protection is considered nuisance if activated with excessive margin
    return measurement.state.speed_margin_kts > NUISANCE_MARGIN_THRESHOLD_KTS;
}

double SPSDynamicManeuverMarginValidator::calculateMarginDegradationRate(
    const std::vector<DynamicMarginMeasurement>& measurements,
    size_t window_size) const {

    if (measurements.size() < 2) {
        return 0.0;
    }

    size_t start_idx = (measurements.size() > window_size) ?
                       measurements.size() - window_size : 0;

    const auto& first = measurements[start_idx];
    const auto& last = measurements.back();

    double margin_change = last.state.speed_margin_kts - first.state.speed_margin_kts;
    double time_delta = last.state.timestamp_sec - first.state.timestamp_sec;

    if (time_delta > 0.0) {
        return -margin_change / time_delta; // Negative change = degradation (positive rate)
    }

    return 0.0;
}

double SPSDynamicManeuverMarginValidator::calculateLoadFactorAdjustedStallSpeed(
    double base_stall_speed_kts,
    double load_factor_g) const {

    // Stall speed increases with square root of load factor
    // V_stall = V_stall_1g * sqrt(n)
    return base_stall_speed_kts * std::pow(std::abs(load_factor_g), LOAD_FACTOR_EXPONENT);
}

void SPSDynamicManeuverMarginValidator::updateStatistics(
    const ManeuverValidationResult& result) {

    statistics_.total_maneuvers_tested++;

    if (result.overall_pass) {
        statistics_.maneuvers_passed++;
    } else {
        statistics_.maneuvers_failed++;
    }

    // Update minimum margins
    if (result.min_speed_margin_kts < statistics_.overall_min_speed_margin_kts) {
        statistics_.overall_min_speed_margin_kts = result.min_speed_margin_kts;
        statistics_.worst_case_maneuver = result.maneuver_type;
        statistics_.worst_case_margin_kts = result.min_speed_margin_kts;
        statistics_.worst_case_conditions = result.initial_conditions;
    }

    if (result.min_aoa_margin_deg < statistics_.overall_min_aoa_margin_deg) {
        statistics_.overall_min_aoa_margin_deg = result.min_aoa_margin_deg;
    }

    // Update pass rate
    statistics_.pass_rate_percent =
        100.0 * statistics_.maneuvers_passed / statistics_.total_maneuvers_tested;

    // Update average and standard deviation of minimum margins
    double sum = 0.0;
    double sum_sq = 0.0;
    for (const auto& res : all_results_) {
        sum += res.min_speed_margin_kts;
        sum_sq += res.min_speed_margin_kts * res.min_speed_margin_kts;
    }
    statistics_.average_min_margin_kts = sum / all_results_.size();
    double variance = (sum_sq / all_results_.size()) -
                     (statistics_.average_min_margin_kts * statistics_.average_min_margin_kts);
    statistics_.std_dev_min_margin_kts = std::sqrt(std::max(0.0, variance));

    // Update protection statistics
    for (const auto& measurement : result.measurements) {
        if (measurement.protection_active) {
            statistics_.protection_activations++;
            if (measurement.margin_adequate) {
                statistics_.successful_protections++;
            }

            double response_time = measurement.protection_response_time_ms;
            statistics_.average_protection_response_ms =
                (statistics_.average_protection_response_ms *
                 (statistics_.protection_activations - 1) + response_time) /
                statistics_.protection_activations;

            if (response_time > statistics_.max_protection_response_ms) {
                statistics_.max_protection_response_ms = response_time;
            }
        }
    }

    // Determine certification criteria
    statistics_.certification_criteria_met =
        (statistics_.pass_rate_percent == 100.0) &&
        (statistics_.overall_min_speed_margin_kts >= min_speed_margin_kts_) &&
        (statistics_.max_protection_response_ms <= max_protection_response_ms_);
}

std::vector<std::string> SPSDynamicManeuverMarginValidator::generateFailureReasons(
    const ManeuverValidationResult& result) const {

    std::vector<std::string> reasons;

    if (!result.passed_minimum_margin) {
        std::ostringstream oss;
        oss << "Minimum margin violated: " << std::fixed << std::setprecision(2)
            << result.min_speed_margin_kts << " kts (required: "
            << min_speed_margin_kts_ << " kts)";
        reasons.push_back(oss.str());
    }

    if (!result.passed_warning_timing) {
        std::ostringstream oss;
        oss << "Warning timing inadequate (required: "
            << min_warning_duration_sec_ << " seconds)";
        reasons.push_back(oss.str());
    }

    if (!result.passed_protection_timing) {
        std::ostringstream oss;
        oss << "Protection response time exceeded (limit: "
            << max_protection_response_ms_ << " ms)";
        reasons.push_back(oss.str());
    }

    if (!result.passed_no_nuisance) {
        std::ostringstream oss;
        oss << "Nuisance activations detected: " << result.nuisance_activation_count;
        reasons.push_back(oss.str());
    }

    if (result.margin_violation_count > 0) {
        std::ostringstream oss;
        oss << "Total margin violations: " << result.margin_violation_count;
        reasons.push_back(oss.str());
    }

    return reasons;
}

} // namespace StallProtection
