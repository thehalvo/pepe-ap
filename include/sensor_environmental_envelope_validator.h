#ifndef SENSOR_ENVIRONMENTAL_ENVELOPE_VALIDATOR_H
#define SENSOR_ENVIRONMENTAL_ENVELOPE_VALIDATOR_H

#include "ap_types.h"
#include "sensor_accuracy_validation.h"
#include "sensor_interface.h"
#include <chrono>
#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <vector>

namespace ap {

/**
 * @brief Sensor accuracy validation under all environmental conditions
 *
 * Validates sensor accuracy across the full operational envelope per
 * DO-178C Section 3.4 acceptance criteria:
 * - "Sensor accuracy validation under all environmental conditions"
 * - "Need validation across full operational envelope"
 * - "Fused attitude and airspeed remain within ±X% of reference across
 *    entire test flight envelopes"
 *
 * Operational Envelope Coverage:
 * - Altitude: 0 to 50,000 ft
 * - Temperature: -55°C to +50°C
 * - Airspeed: 0 to 500+ knots
 * - Turbulence: Calm to severe
 * - Icing conditions
 * - All flight phases
 *
 * DAL: B (hazardous failure condition)
 */
class SensorEnvironmentalEnvelopeValidator {
public:
    /**
     * @brief Operational envelope boundaries
     */
    struct OperationalEnvelope {
        // Altitude envelope
        Feet min_altitude_ft{0.0};
        Feet max_altitude_ft{50000.0};
        Feet altitude_test_increment_ft{5000.0};

        // Temperature envelope
        double min_temperature_c{-55.0};
        double max_temperature_c{50.0};
        double temperature_test_increment_c{10.0};

        // Airspeed envelope
        Knots min_airspeed_knots{0.0};
        Knots max_airspeed_knots{500.0};
        Knots airspeed_test_increment_knots{50.0};

        // Pressure altitude envelope
        Feet min_pressure_altitude_ft{0.0};
        Feet max_pressure_altitude_ft{50000.0};

        // Environmental conditions
        std::vector<EnvironmentalCondition> test_conditions{
            EnvironmentalCondition::CALM,
            EnvironmentalCondition::LIGHT_TURBULENCE,
            EnvironmentalCondition::MODERATE_TURBULENCE,
            EnvironmentalCondition::SEVERE_TURBULENCE,
            EnvironmentalCondition::ICING
        };

        // Flight phases
        std::vector<FlightPhase> test_flight_phases{
            FlightPhase::TAXI,
            FlightPhase::TAKEOFF_ROLL,
            FlightPhase::INITIAL_CLIMB,
            FlightPhase::CLIMB,
            FlightPhase::CRUISE,
            FlightPhase::DESCENT,
            FlightPhase::APPROACH,
            FlightPhase::LANDING,
            FlightPhase::GO_AROUND
        };
    };

    /**
     * @brief Environmental test point definition
     */
    struct EnvironmentalTestPoint {
        Feet altitude_ft;
        double temperature_c;
        Knots airspeed_knots;
        Feet pressure_altitude_ft;
        EnvironmentalCondition environmental_condition;
        FlightPhase flight_phase;
        std::chrono::steady_clock::time_point timestamp;

        // Test identification
        std::string test_point_id;
        int test_sequence_number;
    };

    /**
     * @brief Accuracy validation result for a specific environmental test point
     */
    struct EnvelopeValidationResult {
        EnvironmentalTestPoint test_point;

        // Accuracy measurements
        double airspeed_error_knots;
        double airspeed_error_percent;
        bool airspeed_within_tolerance;

        double altitude_error_feet;
        double altitude_error_percent;
        bool altitude_within_tolerance;

        double gps_position_error_meters;
        double gps_position_error_percent;
        bool gps_within_tolerance;

        double attitude_pitch_error_deg;
        double attitude_roll_error_deg;
        double attitude_yaw_error_deg;
        double attitude_error_percent;
        bool attitude_within_tolerance;

        // Overall validation
        bool all_parameters_within_tolerance;
        double overall_accuracy_score; // 0.0 to 1.0

        // Reference comparison
        double reference_airspeed_knots;
        double reference_altitude_ft;
        double reference_gps_lat_deg;
        double reference_gps_lon_deg;
        Attitude reference_attitude;

        // Timing validation
        double validation_latency_ms;
        bool timing_compliant;

        std::chrono::steady_clock::time_point validation_timestamp;
        std::string validation_notes;
    };

    /**
     * @brief Envelope coverage statistics
     */
    struct EnvelopeCoverageStatistics {
        // Test coverage metrics
        int total_test_points;
        int test_points_passed;
        int test_points_failed;
        double pass_rate_percent;

        // Envelope coverage
        int altitude_ranges_tested;
        int temperature_ranges_tested;
        int airspeed_ranges_tested;
        int environmental_conditions_tested;
        int flight_phases_tested;
        double envelope_coverage_percent;

        // Accuracy statistics
        double max_airspeed_error_knots;
        double avg_airspeed_error_knots;
        double max_altitude_error_feet;
        double avg_altitude_error_feet;
        double max_gps_error_meters;
        double avg_gps_error_meters;
        double max_attitude_error_deg;
        double avg_attitude_error_deg;

        // Worst case conditions
        EnvironmentalTestPoint worst_case_airspeed_error_point;
        EnvironmentalTestPoint worst_case_altitude_error_point;
        EnvironmentalTestPoint worst_case_gps_error_point;
        EnvironmentalTestPoint worst_case_attitude_error_point;

        // Certification compliance
        bool meets_section_3_4_criteria;
        std::vector<std::string> compliance_notes;
        std::vector<std::string> deficiencies;
    };

    /**
     * @brief Environmental condition influence on sensor accuracy
     */
    struct EnvironmentalInfluenceFactors {
        // Altitude effects
        double altitude_airspeed_factor{1.0};
        double altitude_gps_factor{1.0};
        double altitude_attitude_factor{1.0};

        // Temperature effects
        double temperature_airspeed_factor{1.0};
        double temperature_altitude_factor{1.0};

        // Turbulence effects
        double turbulence_accuracy_degradation{0.0}; // 0.0 to 1.0

        // Icing effects
        double icing_pitot_degradation{0.0}; // 0.0 to 1.0
        double icing_probe_degradation{0.0}; // 0.0 to 1.0

        // Pressure effects
        double pressure_altitude_factor{1.0};
    };

    SensorEnvironmentalEnvelopeValidator();
    ~SensorEnvironmentalEnvelopeValidator() = default;

    /**
     * @brief Set operational envelope boundaries
     * @param envelope Envelope definition
     */
    void setOperationalEnvelope(const OperationalEnvelope& envelope);

    /**
     * @brief Get operational envelope
     * @return Current envelope definition
     */
    const OperationalEnvelope& getOperationalEnvelope() const { return envelope_; }

    /**
     * @brief Validate sensor accuracy at specific environmental test point
     * @param sensor_data Current sensor data
     * @param reference_data Reference sensor data (ground truth)
     * @param test_point Environmental test point definition
     * @return Validation result for this test point
     */
    EnvelopeValidationResult validateAtTestPoint(
        const SensorData& sensor_data,
        const SensorData& reference_data,
        const EnvironmentalTestPoint& test_point);

    /**
     * @brief Run comprehensive envelope validation test suite
     * @param sensor_interface Sensor interface to test
     * @param reference_interface Reference instrumentation
     * @return Vector of all test results
     */
    std::vector<EnvelopeValidationResult> runEnvelopeTestSuite(
        SensorInterface& sensor_interface,
        SensorInterface& reference_interface);

    /**
     * @brief Validate sensor accuracy across altitude range
     * @param sensor_interface Sensor interface to test
     * @param reference_interface Reference instrumentation
     * @param min_altitude_ft Minimum altitude
     * @param max_altitude_ft Maximum altitude
     * @param increment_ft Altitude test increment
     * @return Test results for altitude sweep
     */
    std::vector<EnvelopeValidationResult> validateAcrossAltitudeRange(
        SensorInterface& sensor_interface,
        SensorInterface& reference_interface,
        Feet min_altitude_ft,
        Feet max_altitude_ft,
        Feet increment_ft);

    /**
     * @brief Validate sensor accuracy across temperature range
     * @param sensor_interface Sensor interface to test
     * @param reference_interface Reference instrumentation
     * @param min_temp_c Minimum temperature
     * @param max_temp_c Maximum temperature
     * @param increment_c Temperature test increment
     * @return Test results for temperature sweep
     */
    std::vector<EnvelopeValidationResult> validateAcrossTemperatureRange(
        SensorInterface& sensor_interface,
        SensorInterface& reference_interface,
        double min_temp_c,
        double max_temp_c,
        double increment_c);

    /**
     * @brief Validate sensor accuracy across airspeed range
     * @param sensor_interface Sensor interface to test
     * @param reference_interface Reference instrumentation
     * @param min_airspeed_knots Minimum airspeed
     * @param max_airspeed_knots Maximum airspeed
     * @param increment_knots Airspeed test increment
     * @return Test results for airspeed sweep
     */
    std::vector<EnvelopeValidationResult> validateAcrossAirspeedRange(
        SensorInterface& sensor_interface,
        SensorInterface& reference_interface,
        Knots min_airspeed_knots,
        Knots max_airspeed_knots,
        Knots increment_knots);

    /**
     * @brief Validate sensor accuracy in turbulence conditions
     * @param sensor_interface Sensor interface to test
     * @param reference_interface Reference instrumentation
     * @param turbulence_level Turbulence level to test
     * @param duration_seconds Test duration
     * @return Test results for turbulence conditions
     */
    std::vector<EnvelopeValidationResult> validateInTurbulence(
        SensorInterface& sensor_interface,
        SensorInterface& reference_interface,
        EnvironmentalCondition turbulence_level,
        double duration_seconds);

    /**
     * @brief Validate sensor accuracy in icing conditions
     * @param sensor_interface Sensor interface to test
     * @param reference_interface Reference instrumentation
     * @param icing_severity Icing severity (0.0 to 1.0)
     * @param duration_seconds Test duration
     * @return Test results for icing conditions
     */
    std::vector<EnvelopeValidationResult> validateInIcingConditions(
        SensorInterface& sensor_interface,
        SensorInterface& reference_interface,
        double icing_severity,
        double duration_seconds);

    /**
     * @brief Calculate environmental influence factors for current conditions
     * @param test_point Environmental test point
     * @return Influence factors for this test point
     */
    EnvironmentalInfluenceFactors calculateEnvironmentalInfluence(
        const EnvironmentalTestPoint& test_point) const;

    /**
     * @brief Get environmental-adjusted accuracy tolerances
     * @param test_point Environmental test point
     * @return Adjusted accuracy tolerances for this environment
     */
    struct AdjustedTolerances {
        double airspeed_tolerance_knots;
        double altitude_tolerance_feet;
        double gps_tolerance_meters;
        double attitude_tolerance_degrees;
    };

    AdjustedTolerances getEnvironmentalAdjustedTolerances(
        const EnvironmentalTestPoint& test_point) const;

    /**
     * @brief Calculate envelope coverage statistics
     * @param test_results Vector of all test results
     * @return Coverage statistics and compliance assessment
     */
    EnvelopeCoverageStatistics calculateEnvelopeCoverage(
        const std::vector<EnvelopeValidationResult>& test_results) const;

    /**
     * @brief Generate DO-178C Section 3.4 compliance certification report
     * @param test_results All test results
     * @param output_filename Output report filename
     * @return true if report generated successfully
     */
    bool generateCertificationReport(
        const std::vector<EnvelopeValidationResult>& test_results,
        const std::string& output_filename) const;

    /**
     * @brief Generate HIL test report showing accuracy across envelope
     * @param test_results All test results
     * @param output_filename Output report filename
     * @return true if report generated successfully
     */
    bool generateHILTestReport(
        const std::vector<EnvelopeValidationResult>& test_results,
        const std::string& output_filename) const;

    /**
     * @brief Check if sensor accuracy meets Section 3.4 requirements
     * @param test_results All test results
     * @return true if all requirements are met
     */
    bool meetsSection34Requirements(
        const std::vector<EnvelopeValidationResult>& test_results) const;

    /**
     * @brief Add test result to validation history
     * @param result Test result to add
     */
    void addTestResult(const EnvelopeValidationResult& result);

    /**
     * @brief Get all test results from validation history
     * @return Vector of all historical test results
     */
    std::vector<EnvelopeValidationResult> getAllTestResults() const;

    /**
     * @brief Clear validation history
     */
    void clearTestHistory();

    /**
     * @brief Get test results for specific environmental condition
     * @param condition Environmental condition to filter
     * @return Test results for this condition
     */
    std::vector<EnvelopeValidationResult> getResultsForCondition(
        EnvironmentalCondition condition) const;

    /**
     * @brief Get test results for specific flight phase
     * @param phase Flight phase to filter
     * @return Test results for this phase
     */
    std::vector<EnvelopeValidationResult> getResultsForFlightPhase(
        FlightPhase phase) const;

    /**
     * @brief Generate test point grid covering operational envelope
     * @return Vector of test points spanning the envelope
     */
    std::vector<EnvironmentalTestPoint> generateTestPointGrid() const;

    /**
     * @brief Set maximum acceptable error percentages
     * @param airspeed_percent Maximum airspeed error (%)
     * @param altitude_percent Maximum altitude error (%)
     * @param gps_percent Maximum GPS error (%)
     * @param attitude_percent Maximum attitude error (%)
     */
    void setMaxAcceptableErrorPercentages(
        double airspeed_percent,
        double altitude_percent,
        double gps_percent,
        double attitude_percent);

private:
    /**
     * @brief Calculate accuracy error percentage
     * @param measured Measured value
     * @param reference Reference value
     * @return Error percentage
     */
    double calculateErrorPercent(double measured, double reference) const;

    /**
     * @brief Calculate attitude error
     * @param measured Measured attitude
     * @param reference Reference attitude
     * @return Maximum error across pitch, roll, yaw (degrees)
     */
    double calculateAttitudeError(const Attitude& measured, const Attitude& reference) const;

    /**
     * @brief Calculate GPS position error
     * @param measured_lat Measured latitude
     * @param measured_lon Measured longitude
     * @param reference_lat Reference latitude
     * @param reference_lon Reference longitude
     * @return Error in meters
     */
    double calculateGPSError(
        double measured_lat, double measured_lon,
        double reference_lat, double reference_lon) const;

    /**
     * @brief Apply altitude-based accuracy adjustment
     * @param altitude_ft Current altitude
     * @return Altitude adjustment factor
     */
    double getAltitudeAdjustmentFactor(Feet altitude_ft) const;

    /**
     * @brief Apply temperature-based accuracy adjustment
     * @param temperature_c Current temperature
     * @return Temperature adjustment factor
     */
    double getTemperatureAdjustmentFactor(double temperature_c) const;

    /**
     * @brief Apply turbulence-based accuracy degradation
     * @param condition Environmental condition
     * @return Turbulence degradation factor (0.0 to 1.0)
     */
    double getTurbulenceDegradation(EnvironmentalCondition condition) const;

    /**
     * @brief Apply icing-based accuracy degradation
     * @param icing_severity Icing severity (0.0 to 1.0)
     * @return Icing degradation factor (0.0 to 1.0)
     */
    double getIcingDegradation(double icing_severity) const;

    /**
     * @brief Generate unique test point ID
     * @param test_point Test point definition
     * @return Unique identifier string
     */
    std::string generateTestPointID(const EnvironmentalTestPoint& test_point) const;

    /**
     * @brief Format validation result as string
     * @param result Validation result
     * @return Formatted string representation
     */
    std::string formatValidationResult(const EnvelopeValidationResult& result) const;

    // Configuration
    OperationalEnvelope envelope_;

    // Maximum acceptable error percentages per Section 3.4
    double max_airspeed_error_percent_{1.5};      // 1.5% airspeed error
    double max_altitude_error_percent_{0.5};      // 0.5% altitude error
    double max_gps_error_percent_{0.1};           // 0.1% GPS error
    double max_attitude_error_percent_{1.0};      // 1.0% attitude error

    // Environmental adjustment factors
    static constexpr double ALTITUDE_FACTOR_PER_10KFT = 0.02;    // 2% per 10,000 ft
    static constexpr double TEMP_FACTOR_PER_10C = 0.01;          // 1% per 10°C deviation
    static constexpr double LIGHT_TURBULENCE_DEGRADATION = 0.05; // 5% degradation
    static constexpr double MODERATE_TURBULENCE_DEGRADATION = 0.10; // 10% degradation
    static constexpr double SEVERE_TURBULENCE_DEGRADATION = 0.20;   // 20% degradation
    static constexpr double ICING_DEGRADATION_MAX = 0.15;        // 15% max icing degradation

    // Test history
    std::deque<EnvelopeValidationResult> test_history_;
    static constexpr size_t MAX_HISTORY_SIZE = 10000;

    // Test sequence tracking
    int test_sequence_number_{0};
    std::chrono::steady_clock::time_point test_suite_start_time_;

    // Sensor accuracy validator
    std::unique_ptr<SensorAccuracyValidation> accuracy_validator_;

    // Thread safety
    mutable std::mutex mutex_;

    // Statistics
    struct Statistics {
        int total_validations{0};
        int passed_validations{0};
        int failed_validations{0};
        double total_test_duration_seconds{0.0};
        std::chrono::steady_clock::time_point first_test_time;
        std::chrono::steady_clock::time_point last_test_time;
    };

    Statistics statistics_;
};

} // namespace ap

#endif // SENSOR_ENVIRONMENTAL_ENVELOPE_VALIDATOR_H
