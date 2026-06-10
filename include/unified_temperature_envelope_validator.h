/**
 * @file unified_temperature_envelope_validator.h
 * @brief Unified Temperature Envelope Validator per SR-SIF-02
 *
 * This module provides a centralized entry point for systematic validation of
 * sensor operating temperature ranges with explicit fault generation when sensors
 * operate outside qualified temperature envelopes.
 *
 * Consolidates temperature validation from:
 *   SensorEnvironmentalEnvelopeValidator: -55C to +50C operational
 *   Power on self test: -40C to +85C storage/startup
 *   HAL board support package: overtemperature_fault flag
 *   Air data sensor interface: TEMPERATURE_OUT_OF_RANGE fault code
 *   Kalman filter: Temperature dependent covariance adaptation
 *
 * Qualified Temperature Envelopes per DO-160G/DO-178C:
 *   Operational: -55C to +50C (standard avionics)
 *   Startup: -40C to +85C (extended range)
 *   Storage: -55C to +85C (non operating)
 *   Military: -55C to +125C (MIL-STD-810G)
 *
 * Requirements Traceability:
 *   SR-SIF-02: DAL A for advanced corrections affecting safety
 *   FR-SIF-04: Independent sources for critical sensor types
 *   DR-SIF-01: Input validation including range checks
 *   SR-SIF-04: Power up self tests for malfunctioning detection
 *   SR-SIF-05: Periodic BIT including reasonableness checks
 *   CR-SW-01: MC/DC structural coverage for DAL A
 *   CR-SW-03: Verification artifacts tracing to requirements
 *
 * DAL: A (catastrophic failure condition for temperature affecting sensor accuracy)
 */

#ifndef UNIFIED_TEMPERATURE_ENVELOPE_VALIDATOR_H
#define UNIFIED_TEMPERATURE_ENVELOPE_VALIDATOR_H

#include "ap_types.h"
#include "hal/board_support_package.h"
#include <chrono>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>
#include <atomic>

namespace ap {

/**
 * @brief Sensor categories for temperature qualification per DO-160G
 */
enum class TemperatureQualifiedSensorType {
    PITOT_STATIC,               // Air data probes: -55C to +50C operational
    ANGLE_OF_ATTACK,            // AoA vanes: -55C to +50C operational
    INERTIAL_NAVIGATION,        // INS/IMU: -40C to +71C operational
    GPS_RECEIVER,               // GPS electronics: -40C to +55C operational
    RADAR_ALTIMETER,            // Radio altimeter: -40C to +70C operational
    MAGNETOMETER,               // Magnetic sensors: -40C to +85C operational
    TEMPERATURE_PROBE,          // OAT probes: -60C to +60C operational
    FLIGHT_CONTROL_COMPUTER,    // FCC electronics: -40C to +55C operational
    PRESSURE_TRANSDUCER,        // Static/dynamic transducers: -55C to +85C
    ACTUATOR_SERVO,             // Servo electronics: -40C to +70C operational
    DISPLAY_UNIT,               // Cockpit displays: -20C to +55C operational
    POWER_SUPPLY,               // Power electronics: -40C to +70C operational
    GENERAL_AVIONICS            // Generic avionics: -40C to +55C operational
};

/**
 * @brief Temperature envelope categories per qualification standard
 */
enum class TemperatureEnvelopeCategory {
    OPERATIONAL,        // Normal operating temperature range
    STARTUP,            // Extended range for power on sequence
    STORAGE,            // Non operating storage temperature range
    SURVIVAL,           // Maximum survival temperature (damage threshold)
    DERATING            // Derated performance range
};

/**
 * @brief Temperature fault severity levels
 */
enum class TemperatureFaultSeverity {
    NORMAL,             // Temperature within qualified range
    CAUTION,            // Approaching envelope limits (80% margin consumed)
    WARNING,            // At envelope limits (95% margin consumed)
    FAULT,              // Outside qualified range (explicit fault generation)
    CRITICAL            // Far outside range, potential sensor damage
};

/**
 * @brief Temperature fault types for explicit fault generation
 */
enum class TemperatureFaultType {
    NONE,                           // No fault
    UNDERTEMPERATURE_OPERATIONAL,   // Below operational minimum
    OVERTEMPERATURE_OPERATIONAL,    // Above operational maximum
    UNDERTEMPERATURE_STARTUP,       // Below startup minimum
    OVERTEMPERATURE_STARTUP,        // Above startup maximum
    RAPID_TEMPERATURE_RISE,         // Temperature increasing too fast
    RAPID_TEMPERATURE_FALL,         // Temperature decreasing too fast
    SENSOR_THERMAL_RUNAWAY,         // Sensor self heating detected
    AMBIENT_SENSOR_DISAGREEMENT,    // Multiple temperature sensors disagree
    TEMPERATURE_SENSOR_FAILURE,     // Temperature sensor itself failed
    ICING_CONDITIONS_DETECTED,      // Temperature in icing range with moisture
    TEMPERATURE_STALE,              // Temperature reading not updated
    OUT_OF_CALIBRATION_RANGE        // Temperature outside calibration range
};

/**
 * @brief Qualified temperature limits for a sensor type
 */
struct QualifiedTemperatureLimits {
    TemperatureQualifiedSensorType sensor_type;
    std::string sensor_type_name;

    // Operational limits per DO-160G
    double operational_min_celsius = -55.0;
    double operational_max_celsius = 50.0;

    // Startup/power on limits
    double startup_min_celsius = -40.0;
    double startup_max_celsius = 85.0;

    // Storage limits (non operating)
    double storage_min_celsius = -55.0;
    double storage_max_celsius = 85.0;

    // Survival limits (damage threshold)
    double survival_min_celsius = -65.0;
    double survival_max_celsius = 95.0;

    // Derating thresholds
    double derating_start_celsius = 40.0;
    double derating_factor_per_degree = 0.02;   // 2% per degree above threshold

    // Rate of change limits
    double max_rate_rise_celsius_per_minute = 10.0;
    double max_rate_fall_celsius_per_minute = 10.0;

    // Warning margins (percentage of range to limit)
    double caution_margin_percent = 20.0;       // 80% of range to limit
    double warning_margin_percent = 5.0;        // 95% of range to limit

    // Calibration range
    double calibration_min_celsius = -40.0;
    double calibration_max_celsius = 70.0;

    // DAL level for this sensor type
    DAL sensor_dal = DAL::B;

    // DO-160G category
    std::string do160g_category;
};

/**
 * @brief Temperature validation result for a single sensor
 */
struct TemperatureValidationResult {
    std::string sensor_id;
    TemperatureQualifiedSensorType sensor_type;

    // Current temperature state
    double current_temperature_celsius = 0.0;
    double temperature_rate_celsius_per_min = 0.0;

    // Validation outcome
    bool is_within_envelope = true;
    TemperatureFaultSeverity severity = TemperatureFaultSeverity::NORMAL;
    TemperatureFaultType fault_type = TemperatureFaultType::NONE;

    // Margins to limits
    double margin_to_min_celsius = 0.0;
    double margin_to_max_celsius = 0.0;
    double margin_percentage = 100.0;           // 100% = at midpoint, 0% = at limit

    // Derating
    bool derating_active = false;
    double derating_factor = 1.0;               // 1.0 = full performance

    // Envelope category being checked
    TemperatureEnvelopeCategory envelope_category = TemperatureEnvelopeCategory::OPERATIONAL;

    // Applied limits
    double applied_min_celsius = 0.0;
    double applied_max_celsius = 0.0;

    // Timestamp
    std::chrono::steady_clock::time_point timestamp;

    // Fault message for annunciation
    std::string fault_message;

    // Requirement traceability
    std::string requirement_id;
};

/**
 * @brief Temperature fault event for logging and compliance
 */
struct TemperatureFaultEvent {
    std::string event_id;
    std::string sensor_id;
    TemperatureQualifiedSensorType sensor_type;
    TemperatureFaultType fault_type;
    TemperatureFaultSeverity severity;

    // Temperature at fault detection
    double temperature_at_fault_celsius = 0.0;
    double temperature_rate_at_fault = 0.0;

    // Applicable limits
    double limit_violated_celsius = 0.0;
    double margin_at_fault = 0.0;

    // Timing
    std::chrono::steady_clock::time_point detection_time;
    std::chrono::steady_clock::time_point cleared_time;
    std::chrono::milliseconds duration_ms{0};
    bool is_active = true;

    // Response actions taken
    std::vector<std::string> actions_taken;

    // DO-178C traceability
    std::string requirement_violated;
    DAL applicable_dal;
};

/**
 * @brief Statistics for temperature envelope compliance
 */
struct TemperatureComplianceStatistics {
    std::string sensor_id;
    TemperatureQualifiedSensorType sensor_type;

    // Validation counts
    size_t total_validations = 0;
    size_t validations_within_envelope = 0;
    size_t validations_in_caution = 0;
    size_t validations_in_warning = 0;
    size_t validations_in_fault = 0;
    size_t validations_critical = 0;

    // Compliance metrics
    double compliance_percentage = 100.0;
    double availability_percentage = 100.0;

    // Temperature statistics
    double mean_temperature_celsius = 0.0;
    double min_observed_celsius = 0.0;
    double max_observed_celsius = 0.0;
    double std_deviation_celsius = 0.0;

    // Rate statistics
    double max_rise_rate_observed = 0.0;
    double max_fall_rate_observed = 0.0;

    // Fault statistics
    size_t total_fault_events = 0;
    size_t undertemperature_faults = 0;
    size_t overtemperature_faults = 0;
    size_t rate_violation_faults = 0;
    std::chrono::milliseconds total_fault_duration_ms{0};
    std::chrono::milliseconds max_fault_duration_ms{0};

    // Derating statistics
    size_t derating_activations = 0;
    double average_derating_factor = 1.0;
    std::chrono::milliseconds total_derated_time_ms{0};

    // Time tracking
    std::chrono::steady_clock::time_point first_validation_time;
    std::chrono::steady_clock::time_point last_validation_time;
    std::chrono::steady_clock::duration total_monitoring_duration{0};

    // Certification readiness
    bool sufficient_samples_for_certification = false;
    static constexpr size_t MIN_CERTIFICATION_SAMPLES = 100000;
};

/**
 * @brief Consolidated temperature compliance report
 */
struct TemperatureComplianceReport {
    // Report metadata
    std::string report_id;
    std::chrono::system_clock::time_point generation_time;
    std::string aircraft_id;
    std::string software_version;

    // Overall compliance status
    bool all_sensors_within_envelope = true;
    size_t total_sensors_monitored = 0;
    size_t sensors_in_compliance = 0;
    size_t sensors_with_active_faults = 0;
    double overall_compliance_percentage = 100.0;

    // Per sensor statistics
    std::map<std::string, TemperatureComplianceStatistics> sensor_statistics;

    // Active fault summary
    std::vector<TemperatureFaultEvent> active_faults;
    size_t total_active_faults = 0;

    // Historical fault summary
    size_t total_historical_faults = 0;
    std::chrono::milliseconds total_fault_time_ms{0};

    // Worst case tracking
    std::string worst_case_sensor_id;
    double worst_case_temperature_celsius = 0.0;
    double worst_case_margin_celsius = 0.0;
    std::chrono::steady_clock::time_point worst_case_timestamp;

    // Certification readiness
    bool certification_ready = false;
    std::vector<std::string> certification_gaps;

    // DO-178C requirement traceability
    std::map<std::string, bool> requirement_compliance;
    std::vector<std::string> verification_artifacts;
};

/**
 * @brief Configuration for unified temperature envelope validation
 */
struct UnifiedTemperatureValidatorConfig {
    // Validation rate
    double validation_rate_hz = 10.0;           // Temperature sampling rate

    // History tracking
    size_t history_window_samples = 6000;       // 10 minutes at 10 Hz
    size_t fault_history_max_events = 10000;
    size_t certification_sample_target = 1000000;

    // Rate of change detection
    double rate_calculation_window_seconds = 1.0;
    size_t rate_samples_required = 10;

    // Fault generation thresholds
    double fault_persistence_seconds = 1.0;     // How long out of range before fault
    double hysteresis_celsius = 2.0;            // Hysteresis for fault clearing

    // Icing detection
    double icing_min_temperature_celsius = -15.0;
    double icing_max_temperature_celsius = 5.0;
    bool enable_icing_detection = true;

    // Cross sensor validation
    double max_sensor_disagreement_celsius = 10.0;
    bool enable_cross_sensor_validation = true;
    size_t min_sensors_for_voting = 2;

    // Compliance thresholds
    double min_compliance_percentage = 99.0;
    double certification_compliance_target = 99.9;

    // Callback configuration
    bool enable_fault_callbacks = true;
    bool enable_caution_callbacks = true;

    // Reporting configuration
    std::string report_output_path = "/var/log/autopilot/temperature_reports/";
    std::chrono::seconds report_interval{3600};
    bool generate_continuous_reports = true;
};

/**
 * @brief Unified Temperature Envelope Validator
 *
 * Provides centralized temperature envelope validation with explicit fault
 * generation per SR-SIF-02. Consolidates scattered temperature checks from
 * multiple modules into a single authoritative validation system.
 *
 * Key features:
 *   Qualified temperature limits per sensor type from DO-160G
 *   Explicit fault generation with severity classification
 *   Rate of change monitoring for thermal transients
 *   Cross sensor temperature validation
 *   Derating calculation for elevated temperatures
 *   Icing condition detection integration
 *   DO-178C compliant statistics and reporting
 *
 * DAL: A (direct effect on safety critical sensor accuracy)
 */
class UnifiedTemperatureEnvelopeValidator {
public:
    explicit UnifiedTemperatureEnvelopeValidator(const UnifiedTemperatureValidatorConfig& config = {});
    ~UnifiedTemperatureEnvelopeValidator() = default;

    /**
     * @brief Initialize the unified validator
     * @return Status code indicating initialization success
     *
     * @requirement SR-SIF-04 Power up self test
     */
    StatusCode initialize();

    /**
     * @brief Register a sensor for temperature envelope monitoring
     * @param sensor_id Unique sensor identifier
     * @param sensor_type Qualified sensor type
     * @param custom_limits Optional custom temperature limits
     * @return Status code
     */
    StatusCode registerSensor(
        const std::string& sensor_id,
        TemperatureQualifiedSensorType sensor_type,
        const QualifiedTemperatureLimits* custom_limits = nullptr
    );

    /**
     * @brief Unregister a sensor from monitoring
     * @param sensor_id Sensor identifier to unregister
     * @return Status code
     */
    StatusCode unregisterSensor(const std::string& sensor_id);

    /**
     * @brief Validate temperature for a single sensor
     * @param sensor_id Sensor identifier
     * @param temperature_celsius Current temperature reading
     * @param envelope_category Which envelope to check against
     * @return Validation result with fault details
     *
     * @requirement SR-SIF-02 DAL A validation
     * @requirement DR-SIF-01 Range check validation
     */
    TemperatureValidationResult validateSensorTemperature(
        const std::string& sensor_id,
        double temperature_celsius,
        TemperatureEnvelopeCategory envelope_category = TemperatureEnvelopeCategory::OPERATIONAL
    );

    /**
     * @brief Validate temperatures for all registered sensors
     * @param temperature_readings Map of sensor ID to temperature reading
     * @param envelope_category Which envelope to check
     * @return Vector of validation results
     */
    std::vector<TemperatureValidationResult> validateAllSensors(
        const std::map<std::string, double>& temperature_readings,
        TemperatureEnvelopeCategory envelope_category = TemperatureEnvelopeCategory::OPERATIONAL
    );

    /**
     * @brief Validate temperature from HAL thermal monitor
     * @param zone HAL thermal zone
     * @param thermal_status HAL thermal status
     * @return Validation result
     */
    TemperatureValidationResult validateHALThermalZone(
        autopilot::hal::TemperatureMonitor::ThermalZone zone,
        const autopilot::hal::TemperatureMonitor::ThermalStatus& thermal_status
    );

    /**
     * @brief Check for icing conditions based on temperature
     * @param ambient_temperature_celsius Ambient temperature
     * @param sensor_temperature_celsius Sensor body temperature
     * @param moisture_present Moisture detection flag
     * @return true if icing conditions detected
     */
    bool checkIcingConditions(
        double ambient_temperature_celsius,
        double sensor_temperature_celsius,
        bool moisture_present = false
    );

    /**
     * @brief Calculate temperature derating factor
     * @param sensor_id Sensor identifier
     * @param temperature_celsius Current temperature
     * @return Derating factor (1.0 = full performance, <1.0 = derated)
     */
    double calculateDeratingFactor(
        const std::string& sensor_id,
        double temperature_celsius
    );

    /**
     * @brief Get active faults for a sensor
     * @param sensor_id Sensor identifier (empty for all sensors)
     * @return Vector of active fault events
     */
    std::vector<TemperatureFaultEvent> getActiveFaults(
        const std::string& sensor_id = ""
    ) const;

    /**
     * @brief Get fault history for a sensor
     * @param sensor_id Sensor identifier (empty for all sensors)
     * @param max_events Maximum events to return
     * @return Vector of historical fault events
     */
    std::vector<TemperatureFaultEvent> getFaultHistory(
        const std::string& sensor_id = "",
        size_t max_events = 100
    ) const;

    /**
     * @brief Get compliance statistics for a sensor
     * @param sensor_id Sensor identifier
     * @return Statistics if sensor is registered
     */
    std::optional<TemperatureComplianceStatistics> getStatistics(
        const std::string& sensor_id
    ) const;

    /**
     * @brief Generate consolidated compliance report
     * @return Compliance report for all monitored sensors
     *
     * @requirement CR-SW-03 Verification artifacts
     */
    TemperatureComplianceReport generateComplianceReport() const;

    /**
     * @brief Export compliance report to file
     * @param filename Output filename
     * @param format Output format (XML, JSON, or HTML)
     * @return true if export successful
     */
    bool exportComplianceReport(
        const std::string& filename,
        const std::string& format = "XML"
    ) const;

    /**
     * @brief Get qualified temperature limits for a sensor type
     * @param sensor_type Sensor type
     * @return Temperature limits
     */
    QualifiedTemperatureLimits getQualifiedLimits(
        TemperatureQualifiedSensorType sensor_type
    ) const;

    /**
     * @brief Get all registered sensor IDs
     * @return Vector of registered sensor identifiers
     */
    std::vector<std::string> getRegisteredSensors() const;

    /**
     * @brief Check if any sensor has an active fault
     * @return true if any active temperature fault exists
     */
    bool hasActiveFault() const;

    /**
     * @brief Get count of sensors with active faults
     * @return Number of sensors currently in fault state
     */
    size_t getActiveFaultCount() const;

    /**
     * @brief Set callback for fault generation
     * @param callback Function called when fault is generated
     */
    void setFaultCallback(
        std::function<void(const TemperatureFaultEvent&)> callback
    );

    /**
     * @brief Set callback for fault clearing
     * @param callback Function called when fault is cleared
     */
    void setFaultClearedCallback(
        std::function<void(const TemperatureFaultEvent&)> callback
    );

    /**
     * @brief Set callback for caution conditions
     * @param callback Function called when entering caution state
     */
    void setCautionCallback(
        std::function<void(const TemperatureValidationResult&)> callback
    );

    /**
     * @brief Perform power on self test for temperature validation system
     * @return Status code indicating test result
     *
     * @requirement SR-SIF-04 Built in self test at power up
     */
    StatusCode performPowerOnSelfTest();

    /**
     * @brief Perform continuous built in test
     * @return Status code indicating test result
     *
     * @requirement SR-SIF-05 Periodic BIT
     */
    StatusCode performContinuousBIT();

    /**
     * @brief Reset fault history and statistics
     * @param sensor_id Sensor identifier (empty for all sensors)
     */
    void resetStatistics(const std::string& sensor_id = "");

    /**
     * @brief Get configuration
     * @return Current configuration
     */
    const UnifiedTemperatureValidatorConfig& getConfig() const { return config_; }

private:
    /**
     * @brief Internal sensor state tracking
     */
    struct SensorTemperatureState {
        std::string sensor_id;
        TemperatureQualifiedSensorType sensor_type;
        QualifiedTemperatureLimits limits;

        // Current state
        double current_temperature_celsius = 0.0;
        double temperature_rate = 0.0;
        TemperatureFaultSeverity current_severity = TemperatureFaultSeverity::NORMAL;
        bool fault_active = false;
        TemperatureFaultType active_fault_type = TemperatureFaultType::NONE;

        // Temperature history for rate calculation
        std::deque<std::pair<std::chrono::steady_clock::time_point, double>> temperature_history;

        // Fault timing
        std::chrono::steady_clock::time_point fault_start_time;
        std::chrono::steady_clock::time_point last_in_range_time;

        // Statistics
        TemperatureComplianceStatistics statistics;

        // Derating
        bool derating_active = false;
        double current_derating_factor = 1.0;
        std::chrono::steady_clock::time_point derating_start_time;
    };

    /**
     * @brief Initialize default qualified limits for all sensor types
     */
    void initializeDefaultLimits();

    /**
     * @brief Calculate temperature rate of change
     * @param state Sensor state with history
     * @param current_temperature Current reading
     * @param current_time Current timestamp
     * @return Rate of change in celsius per minute
     */
    double calculateTemperatureRate(
        SensorTemperatureState& state,
        double current_temperature,
        std::chrono::steady_clock::time_point current_time
    );

    /**
     * @brief Determine fault severity based on temperature and limits
     * @param temperature Current temperature
     * @param limits Applicable limits
     * @param envelope_category Envelope being checked
     * @return Fault severity level
     */
    TemperatureFaultSeverity determineSeverity(
        double temperature,
        const QualifiedTemperatureLimits& limits,
        TemperatureEnvelopeCategory envelope_category
    ) const;

    /**
     * @brief Determine fault type based on temperature deviation
     * @param temperature Current temperature
     * @param rate Rate of change
     * @param limits Applicable limits
     * @param envelope_category Envelope being checked
     * @return Fault type
     */
    TemperatureFaultType determineFaultType(
        double temperature,
        double rate,
        const QualifiedTemperatureLimits& limits,
        TemperatureEnvelopeCategory envelope_category
    ) const;

    /**
     * @brief Generate fault event
     * @param state Sensor state
     * @param result Validation result
     */
    void generateFaultEvent(
        SensorTemperatureState& state,
        const TemperatureValidationResult& result
    );

    /**
     * @brief Clear fault event
     * @param state Sensor state
     */
    void clearFaultEvent(SensorTemperatureState& state);

    /**
     * @brief Update compliance statistics
     * @param state Sensor state
     * @param result Validation result
     */
    void updateStatistics(
        SensorTemperatureState& state,
        const TemperatureValidationResult& result
    );

    /**
     * @brief Generate unique event ID
     * @return Unique event identifier string
     */
    std::string generateEventId() const;

    /**
     * @brief Map HAL thermal zone to qualified sensor type
     * @param zone HAL thermal zone
     * @return Mapped sensor type
     */
    TemperatureQualifiedSensorType mapHALZoneToSensorType(
        autopilot::hal::TemperatureMonitor::ThermalZone zone
    ) const;

    /**
     * @brief Get envelope limits for category
     * @param limits Full limits structure
     * @param category Envelope category
     * @return Pair of min, max limits
     */
    std::pair<double, double> getEnvelopeLimits(
        const QualifiedTemperatureLimits& limits,
        TemperatureEnvelopeCategory category
    ) const;

    /**
     * @brief Generate fault message for annunciation
     * @param sensor_id Sensor identifier
     * @param fault_type Fault type
     * @param temperature Current temperature
     * @param limit_violated Limit that was violated
     * @return Human readable fault message
     */
    std::string generateFaultMessage(
        const std::string& sensor_id,
        TemperatureFaultType fault_type,
        double temperature,
        double limit_violated
    ) const;

    /**
     * @brief Export report in XML format
     * @param filename Output filename
     * @param report Report data
     * @return true if successful
     */
    bool exportXMLReport(
        const std::string& filename,
        const TemperatureComplianceReport& report
    ) const;

    /**
     * @brief Export report in JSON format
     * @param filename Output filename
     * @param report Report data
     * @return true if successful
     */
    bool exportJSONReport(
        const std::string& filename,
        const TemperatureComplianceReport& report
    ) const;

    /**
     * @brief Export report in HTML format
     * @param filename Output filename
     * @param report Report data
     * @return true if successful
     */
    bool exportHTMLReport(
        const std::string& filename,
        const TemperatureComplianceReport& report
    ) const;

    // Configuration
    UnifiedTemperatureValidatorConfig config_;
    std::atomic<bool> initialized_{false};

    // Sensor registry and state
    mutable std::mutex mutex_;
    std::map<std::string, SensorTemperatureState> sensor_states_;
    std::map<TemperatureQualifiedSensorType, QualifiedTemperatureLimits> default_limits_;

    // Active faults
    std::map<std::string, TemperatureFaultEvent> active_faults_;

    // Fault history
    std::deque<TemperatureFaultEvent> fault_history_;

    // Callbacks
    std::function<void(const TemperatureFaultEvent&)> fault_callback_;
    std::function<void(const TemperatureFaultEvent&)> fault_cleared_callback_;
    std::function<void(const TemperatureValidationResult&)> caution_callback_;

    // Event counter for unique IDs
    mutable std::atomic<uint64_t> event_counter_{0};

    // System timing
    std::chrono::steady_clock::time_point initialization_time_;
    std::chrono::steady_clock::time_point last_bit_time_;
};

/**
 * @brief Factory for creating temperature validator configurations
 */
class TemperatureValidatorFactory {
public:
    /**
     * @brief Create validator with DAL A configuration
     * @return Configured validator instance
     */
    static std::unique_ptr<UnifiedTemperatureEnvelopeValidator> createDALAValidator();

    /**
     * @brief Create validator with DAL B configuration
     * @return Configured validator instance
     */
    static std::unique_ptr<UnifiedTemperatureEnvelopeValidator> createDALBValidator();

    /**
     * @brief Create validator for flight test configuration
     * @return Configured validator instance
     */
    static std::unique_ptr<UnifiedTemperatureEnvelopeValidator> createFlightTestValidator();

    /**
     * @brief Create validator for HIL test configuration
     * @return Configured validator instance
     */
    static std::unique_ptr<UnifiedTemperatureEnvelopeValidator> createHILTestValidator();

    /**
     * @brief Create qualified limits for specific sensor type
     * @param sensor_type Sensor type
     * @return Pre configured limits
     */
    static QualifiedTemperatureLimits createQualifiedLimits(
        TemperatureQualifiedSensorType sensor_type
    );
};

} // namespace ap

#endif // UNIFIED_TEMPERATURE_ENVELOPE_VALIDATOR_H
