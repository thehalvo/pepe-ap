#ifndef FEP_FLIGHT_DATA_LOGGER_H
#define FEP_FLIGHT_DATA_LOGGER_H

#include "ap_types.h"
#include "flight_envelope_protection.h"
#include "flight_data_recorder_interface.h"
#include "fep_performance_metrics.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <functional>
#include <atomic>

namespace ap {

/**
 * @brief FDR parameter IDs for FEP specific data
 *
 * These parameters extend the standard FDR parameters for envelope protection
 * logging per DR-FEP-03 requirements.
 */
namespace FEPFDRParameters {
    constexpr uint16_t FEP_ACTIVATION_EVENT = 100;
    constexpr uint16_t FEP_PROTECTION_TYPE = 101;
    constexpr uint16_t FEP_VIOLATION_MAGNITUDE = 102;
    constexpr uint16_t FEP_LIMIT_VALUE = 103;
    constexpr uint16_t FEP_CURRENT_VALUE = 104;
    constexpr uint16_t FEP_RECOVERY_TIME = 105;
    constexpr uint16_t FEP_OVERRIDE_ELEVATOR = 106;
    constexpr uint16_t FEP_OVERRIDE_AILERON = 107;
    constexpr uint16_t FEP_OVERRIDE_RUDDER = 108;
    constexpr uint16_t FEP_TIMING_COMPLIANCE = 109;
    constexpr uint16_t FEP_AIRCRAFT_AIRSPEED = 110;
    constexpr uint16_t FEP_AIRCRAFT_ALTITUDE = 111;
    constexpr uint16_t FEP_AIRCRAFT_AOA = 112;
    constexpr uint16_t FEP_AIRCRAFT_PITCH = 113;
    constexpr uint16_t FEP_AIRCRAFT_ROLL = 114;
    constexpr uint16_t FEP_AIRCRAFT_HEADING = 115;
    constexpr uint16_t FEP_AIRCRAFT_LOAD_FACTOR = 116;
}

/**
 * @brief FEP event type string identifiers for FDR logging
 */
namespace FEPEventTypes {
    constexpr const char* ENVELOPE_PROTECTION_ACTIVATED = "ENVELOPE_PROTECTION_ACTIVATED";
    constexpr const char* ENVELOPE_PROTECTION_DEACTIVATED = "ENVELOPE_PROTECTION_DEACTIVATED";
    constexpr const char* LIMIT_VIOLATION_DETECTED = "LIMIT_VIOLATION_DETECTED";
    constexpr const char* OVERRIDE_APPLIED = "OVERRIDE_APPLIED";
    constexpr const char* RECOVERY_INITIATED = "RECOVERY_INITIATED";
    constexpr const char* RECOVERY_COMPLETE = "RECOVERY_COMPLETE";
    constexpr const char* TIMING_VIOLATION = "TIMING_VIOLATION";
    constexpr const char* DEGRADED_MODE_ENTRY = "DEGRADED_MODE_ENTRY";
}

/**
 * @brief Configuration for FEP flight data logging
 */
struct FEPFlightDataLoggerConfig {
    bool enable_activation_logging = true;       // Log protection activations
    bool enable_parameter_logging = true;        // Log detailed parameters
    bool enable_aircraft_state_logging = true;   // Log aircraft state with events
    bool enable_certification_logging = true;    // Log certification data
    bool enable_timing_logging = true;           // Log timing metrics
    uint32_t min_event_interval_ms = 50;         // Minimum interval between similar events
    uint8_t activation_severity = 4;             // Severity level for activation events
    uint8_t violation_severity = 5;              // Severity level for violation events
    uint8_t recovery_severity = 3;               // Severity level for recovery events
};

/**
 * @brief Flight Data Logger for FEP activations per DR-FEP-03
 *
 * This class provides persistent logging of FEP protection activations
 * to the Flight Data Recorder for post flight analysis. It records:
 *   Activation timestamps and duration
 *   Protection type and limit values
 *   Aircraft state at activation
 *   Control override magnitudes
 *   Timing compliance data
 *   Recovery metrics
 *
 * Requirements traced:
 *   DR-FEP-03: Log all protection activations with timestamps and aircraft state
 *   SR-FEP-01: DAL A compliance for envelope protection software
 *
 * DAL: A (catastrophic failure condition)
 */
class FEPFlightDataLogger {
public:
    /**
     * @brief Constructor
     * @param fdr_interface Shared pointer to Flight Data Recorder interface
     */
    explicit FEPFlightDataLogger(std::shared_ptr<FlightDataRecorderInterface> fdr_interface);

    ~FEPFlightDataLogger() = default;

    /**
     * @brief Initialize the FEP flight data logger
     * @param config Logger configuration
     * @return Status code indicating success or failure
     */
    StatusCode initialize(const FEPFlightDataLoggerConfig& config = FEPFlightDataLoggerConfig());

    /**
     * @brief Shutdown the logger
     * @return Status code indicating success or failure
     */
    StatusCode shutdown();

    /**
     * @brief Register FEP specific parameters with the FDR
     * @return Status code indicating success or failure
     */
    StatusCode registerFEPParameters();

    /**
     * @brief Record FEP protection activation event to FDR
     * @param engagement_type Type of protection engagement
     * @param aircraft_state Aircraft state at activation
     * @param original_commands Original control commands
     * @param limit_type Type of limit being protected
     * @param limit_value Current limit value
     * @param current_value Current parameter value
     * @return Status code indicating success or failure
     */
    StatusCode recordProtectionActivation(
        FEPEngagementType engagement_type,
        const AircraftState& aircraft_state,
        const ControlCommands& original_commands,
        LimitType limit_type,
        double limit_value,
        double current_value);

    /**
     * @brief Record control override applied by FEP
     * @param original_commands Original control commands
     * @param protected_commands Protected control commands
     * @param aircraft_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode recordControlOverride(
        const ControlCommands& original_commands,
        const ControlCommands& protected_commands,
        const AircraftState& aircraft_state);

    /**
     * @brief Record FEP protection deactivation and recovery
     * @param engagement_type Type of protection that was active
     * @param aircraft_state Aircraft state at deactivation
     * @param successful Whether recovery was successful
     * @param recovery_time_ms Time taken to recover
     * @return Status code indicating success or failure
     */
    StatusCode recordProtectionDeactivation(
        FEPEngagementType engagement_type,
        const AircraftState& aircraft_state,
        bool successful,
        uint32_t recovery_time_ms);

    /**
     * @brief Record a limit violation detection
     * @param limit_type Type of limit violated
     * @param limit_value Current limit value
     * @param violation_value Value that violated the limit
     * @param aircraft_state Aircraft state at violation
     * @return Status code indicating success or failure
     */
    StatusCode recordLimitViolation(
        LimitType limit_type,
        double limit_value,
        double violation_value,
        const AircraftState& aircraft_state);

    /**
     * @brief Record timing compliance data for certification
     * @param detection_time_ms Time for envelope exceedance detection
     * @param intervention_time_ms Time for protection intervention
     * @param total_response_time_ms Total response time
     * @param meets_200ms_requirement Whether 200ms requirement was met
     * @return Status code indicating success or failure
     */
    StatusCode recordTimingCompliance(
        double detection_time_ms,
        double intervention_time_ms,
        double total_response_time_ms,
        bool meets_200ms_requirement);

    /**
     * @brief Record complete FEP engagement event from metrics
     * @param event Complete engagement event from metrics collector
     * @return Status code indicating success or failure
     */
    StatusCode recordEngagementEvent(const FEPEngagementEvent& event);

    /**
     * @brief Record FEP certification test data
     * @param test_id Test identifier
     * @param test_phase Test phase (ground, flight, HIL)
     * @param test_passed Whether test passed
     * @param test_results Map of test result values
     * @return Status code indicating success or failure
     */
    StatusCode recordCertificationTest(
        const std::string& test_id,
        const std::string& test_phase,
        bool test_passed,
        const std::map<std::string, double>& test_results);

    /**
     * @brief Record entry into degraded mode operation per SR-FEP-06
     * @param reason Reason for entering degraded mode
     * @param failed_sensors List of failed sensors
     * @return Status code indicating success or failure
     */
    StatusCode recordDegradedModeEntry(
        const std::string& reason,
        const std::vector<std::string>& failed_sensors);

    /**
     * @brief Check if logger is healthy and recording
     * @return true if healthy, false otherwise
     */
    bool isHealthy() const;

    /**
     * @brief Get count of recorded events
     * @return Total events recorded since initialization
     */
    uint64_t getRecordedEventCount() const;

    /**
     * @brief Get count of recording errors
     * @return Total recording errors since initialization
     */
    uint64_t getRecordingErrorCount() const;

    /**
     * @brief Generate DR-FEP-03 compliance report
     * @return String containing compliance report
     */
    std::string generateComplianceReport() const;

private:
    /**
     * @brief Convert FEP engagement type to string
     * @param type Engagement type
     * @return String representation
     */
    std::string engagementTypeToString(FEPEngagementType type) const;

    /**
     * @brief Convert limit type to string
     * @param type Limit type
     * @return String representation
     */
    std::string limitTypeToString(LimitType type) const;

    /**
     * @brief Build metadata map for aircraft state
     * @param state Aircraft state
     * @return Map of state parameters as strings
     */
    std::map<std::string, std::string> buildAircraftStateMetadata(
        const AircraftState& state) const;

    /**
     * @brief Build metadata map for control commands
     * @param commands Control commands
     * @return Map of command parameters as strings
     */
    std::map<std::string, std::string> buildControlCommandMetadata(
        const ControlCommands& commands) const;

    /**
     * @brief Check if event should be logged based on minimum interval
     * @param event_type Event type to check
     * @return true if event should be logged, false if too soon
     */
    bool shouldLogEvent(const std::string& event_type) const;

    /**
     * @brief Record aircraft state parameters to FDR
     * @param state Aircraft state to record
     * @return Status code indicating success or failure
     */
    StatusCode recordAircraftStateParameters(const AircraftState& state);

    std::shared_ptr<FlightDataRecorderInterface> fdr_interface_;
    FEPFlightDataLoggerConfig config_;

    mutable std::mutex mutex_;
    std::atomic<bool> initialized_{false};
    std::atomic<bool> healthy_{true};
    std::atomic<uint64_t> recorded_event_count_{0};
    std::atomic<uint64_t> recording_error_count_{0};

    // Event rate limiting
    mutable std::map<std::string, std::chrono::steady_clock::time_point> last_event_times_;

    // Tracking for compliance reporting
    std::atomic<uint64_t> activation_count_{0};
    std::atomic<uint64_t> violation_count_{0};
    std::atomic<uint64_t> override_count_{0};
    std::atomic<uint64_t> recovery_count_{0};
    std::atomic<uint64_t> timing_violation_count_{0};
    std::chrono::steady_clock::time_point initialization_time_;
};

/**
 * @brief Factory function to create FEP flight data logger
 * @param fdr_interface Flight Data Recorder interface
 * @return Unique pointer to logger instance
 */
std::unique_ptr<FEPFlightDataLogger> createFEPFlightDataLogger(
    std::shared_ptr<FlightDataRecorderInterface> fdr_interface);

} // namespace ap

#endif // FEP_FLIGHT_DATA_LOGGER_H
