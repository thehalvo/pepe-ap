#ifndef MODE_TRANSITION_FDR_LOGGER_H
#define MODE_TRANSITION_FDR_LOGGER_H

#include "ap_types.h"
#include "flight_data_recorder_interface.h"
#include "mode_transition_handler.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <atomic>
#include <map>

namespace ap {

/**
 * @brief FDR parameter IDs for mode transition specific data
 *
 * These parameters extend the standard FDR parameters for mode transition
 * logging per DR-AFDM-02 requirements.
 */
namespace ModeTransitionFDRParameters {
    constexpr uint16_t MODE_TRANSITION_EVENT = 200;
    constexpr uint16_t FROM_MODE = 201;
    constexpr uint16_t TO_MODE = 202;
    constexpr uint16_t TRANSITION_DURATION_MS = 203;
    constexpr uint16_t HANDOVER_SMOOTHNESS_SCORE = 204;
    constexpr uint16_t PITCH_DEVIATION_DEG = 205;
    constexpr uint16_t ROLL_DEVIATION_DEG = 206;
    constexpr uint16_t YAW_DEVIATION_DEG = 207;
    constexpr uint16_t TRANSITION_SUCCESS = 208;
    constexpr uint16_t TIMING_COMPLIANT = 209;
    constexpr uint16_t FLIGHT_PHASE = 210;
    constexpr uint16_t PILOT_OVERRIDE_ACTIVE = 211;
    constexpr uint16_t MODE_REVERSION_EVENT = 212;
    constexpr uint16_t CONFLICT_DETECTED = 213;
    constexpr uint16_t ENGAGEMENT_TIME_MS = 214;
    constexpr uint16_t ANNUNCIATION_TIME_MS = 215;
}

/**
 * @brief Mode transition event type string identifiers for FDR logging
 */
namespace ModeTransitionEventTypes {
    constexpr const char* MODE_TRANSITION_STARTED = "MODE_TRANSITION_STARTED";
    constexpr const char* MODE_TRANSITION_COMPLETED = "MODE_TRANSITION_COMPLETED";
    constexpr const char* MODE_TRANSITION_FAILED = "MODE_TRANSITION_FAILED";
    constexpr const char* MODE_TRANSITION_ABORTED = "MODE_TRANSITION_ABORTED";
    constexpr const char* PILOT_OVERRIDE_DETECTED = "PILOT_OVERRIDE_DETECTED";
    constexpr const char* MODE_REVERSION = "MODE_REVERSION";
    constexpr const char* MODE_CONFLICT_DETECTED = "MODE_CONFLICT_DETECTED";
    constexpr const char* HANDOVER_LIMIT_EXCEEDED = "HANDOVER_LIMIT_EXCEEDED";
    constexpr const char* TIMING_VIOLATION = "TIMING_VIOLATION";
    constexpr const char* MODE_ENGAGEMENT_REQUEST = "MODE_ENGAGEMENT_REQUEST";
}

/**
 * @brief Mode transition record for FDR logging
 */
struct ModeTransitionRecord {
    uint64_t record_id = 0;
    std::chrono::steady_clock::time_point timestamp;
    AutopilotMode from_mode = AutopilotMode::NONE;
    AutopilotMode to_mode = AutopilotMode::NONE;
    FlightPhase flight_phase = FlightPhase::CRUISE;
    bool transition_successful = false;
    bool timing_compliant = false;
    double engagement_time_ms = 0.0;
    double transition_duration_ms = 0.0;
    double annunciation_time_ms = 0.0;
    double pitch_deviation_deg = 0.0;
    double roll_deviation_deg = 0.0;
    double yaw_deviation_deg = 0.0;
    double handover_smoothness_score = 1.0;
    bool pilot_override_active = false;
    bool conflict_detected = false;
    std::string abort_reason;
    std::string additional_info;
};

/**
 * @brief Configuration for mode transition FDR logging
 */
struct ModeTransitionFDRLoggerConfig {
    bool enable_transition_logging = true;       // Log mode transitions
    bool enable_timing_logging = true;           // Log timing metrics
    bool enable_handover_logging = true;         // Log handover details
    bool enable_certification_logging = true;    // Log certification data
    bool enable_aircraft_state_logging = true;   // Log aircraft state with events
    uint32_t min_event_interval_ms = 50;         // Minimum interval between similar events
    uint8_t transition_start_severity = 2;       // Severity level for transition start
    uint8_t transition_complete_severity = 2;    // Severity level for transition complete
    uint8_t transition_failure_severity = 4;     // Severity level for transition failure
    uint8_t timing_violation_severity = 5;       // Severity level for timing violations
};

/**
 * @brief Flight Data Logger for Mode Transitions per DR-AFDM-02
 *
 * This class provides persistent logging of autopilot mode transitions
 * to the Flight Data Recorder for post flight analysis. It records:
 *   Transition timestamps and duration
 *   Mode pair (from/to)
 *   Aircraft state at transition
 *   Control law handover metrics
 *   Timing compliance data
 *   Pilot override events
 *   Mode reversion events
 *
 * Requirements traced:
 *   DR-AFDM-02: Log all mode transitions with timestamps for post flight analysis
 *   PR-AFDM-01: Mode engagement within 1 second
 *   PR-AFDM-02: No uncommanded attitude changes exceeding plus or minus 5 degrees
 *   PR-AFDM-03: Annunciation updates within 0.5 seconds
 *
 * DAL: B (hazardous failure condition)
 */
class ModeTransitionFDRLogger {
public:
    /**
     * @brief Constructor
     * @param fdr_interface Shared pointer to Flight Data Recorder interface
     */
    explicit ModeTransitionFDRLogger(std::shared_ptr<FlightDataRecorderInterface> fdr_interface);

    ~ModeTransitionFDRLogger() = default;

    /**
     * @brief Initialize the mode transition FDR logger
     * @param config Logger configuration
     * @return Status code indicating success or failure
     */
    StatusCode initialize(const ModeTransitionFDRLoggerConfig& config = ModeTransitionFDRLoggerConfig());

    /**
     * @brief Shutdown the logger
     * @return Status code indicating success or failure
     */
    StatusCode shutdown();

    /**
     * @brief Register mode transition specific parameters with the FDR
     * @return Status code indicating success or failure
     */
    StatusCode registerModeTransitionParameters();

    /**
     * @brief Record mode transition start event to FDR
     * @param from_mode Current autopilot mode
     * @param to_mode Target autopilot mode
     * @param flight_phase Current flight phase
     * @param aircraft_state Aircraft state at transition start
     * @return Status code indicating success or failure
     */
    StatusCode recordTransitionStart(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        FlightPhase flight_phase,
        const AircraftState& aircraft_state,
        const TimePoint& transition_timestamp = TimePoint{},
        uint64_t transition_sequence = 0U,
        const std::string& transition_reason = {});

    /**
     * @brief Record successful mode transition completion to FDR
     * @param from_mode Previous autopilot mode
     * @param to_mode New active autopilot mode
     * @param engagement_time_ms Time from request to engagement
     * @param transition_duration_ms Total transition duration
     * @param handover_metrics Handover validation metrics
     * @param aircraft_state Aircraft state at completion
     * @return Status code indicating success or failure
     */
    StatusCode recordTransitionComplete(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        double engagement_time_ms,
        double transition_duration_ms,
        const TransitionValidationResult& handover_metrics,
        const AircraftState& aircraft_state);

    /**
     * @brief Record failed mode transition to FDR
     * @param from_mode Current autopilot mode
     * @param to_mode Attempted target mode
     * @param failure_reason Reason for failure
     * @param aircraft_state Aircraft state at failure
     * @return Status code indicating success or failure
     */
    StatusCode recordTransitionFailure(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        const std::string& failure_reason,
        const AircraftState& aircraft_state);

    /**
     * @brief Record aborted mode transition to FDR
     * @param from_mode Mode being transitioned from
     * @param to_mode Target mode that was aborted
     * @param abort_reason Reason for abort
     * @param partial_progress Progress at abort (0.0 to 1.0)
     * @param aircraft_state Aircraft state at abort
     * @return Status code indicating success or failure
     */
    StatusCode recordTransitionAbort(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        const std::string& abort_reason,
        double partial_progress,
        const AircraftState& aircraft_state);

    /**
     * @brief Record pilot override event to FDR
     * @param active_mode Mode that was overridden
     * @param override_detection_time_ms Time to detect override
     * @param aircraft_state Aircraft state at override
     * @return Status code indicating success or failure
     */
    StatusCode recordPilotOverride(
        AutopilotMode active_mode,
        double override_detection_time_ms,
        const AircraftState& aircraft_state);

    /**
     * @brief Record mode reversion event to FDR
     * @param from_mode Mode being reverted from
     * @param to_mode Mode being reverted to
     * @param reversion_reason Reason for reversion
     * @param aircraft_state Aircraft state at reversion
     * @return Status code indicating success or failure
     */
    StatusCode recordModeReversion(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        const std::string& reversion_reason,
        const AircraftState& aircraft_state);

    /**
     * @brief Record mode conflict detection to FDR
     * @param requested_mode Mode that was requested
     * @param conflicting_mode Mode that conflicts
     * @param conflict_description Description of the conflict
     * @return Status code indicating success or failure
     */
    StatusCode recordModeConflict(
        AutopilotMode requested_mode,
        AutopilotMode conflicting_mode,
        const std::string& conflict_description);

    /**
     * @brief Record timing compliance data for certification
     * @param engagement_time_ms Time for mode engagement
     * @param annunciation_time_ms Time for display update
     * @param meets_1s_engagement Whether 1 second requirement was met
     * @param meets_500ms_annunciation Whether 0.5 second requirement was met
     * @return Status code indicating success or failure
     */
    StatusCode recordTimingCompliance(
        double engagement_time_ms,
        double annunciation_time_ms,
        bool meets_1s_engagement,
        bool meets_500ms_annunciation);

    /**
     * @brief Record handover limit exceedance to FDR
     * @param from_mode Mode being transitioned from
     * @param to_mode Target mode
     * @param pitch_deviation Pitch deviation in degrees
     * @param roll_deviation Roll deviation in degrees
     * @param aircraft_state Aircraft state at exceedance
     * @return Status code indicating success or failure
     */
    StatusCode recordHandoverLimitExceedance(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        double pitch_deviation,
        double roll_deviation,
        const AircraftState& aircraft_state);

    /**
     * @brief Record complete mode transition record from tracking data
     * @param record Complete transition record
     * @return Status code indicating success or failure
     */
    StatusCode recordTransitionRecord(const ModeTransitionRecord& record);

    /**
     * @brief Record certification test data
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
     * @brief Get count of mode transitions recorded
     * @return Total transitions recorded
     */
    uint64_t getTransitionCount() const;

    /**
     * @brief Generate DR-AFDM-02 compliance report
     * @return String containing compliance report
     */
    std::string generateComplianceReport() const;

private:
    /**
     * @brief Convert autopilot mode to string
     * @param mode Autopilot mode
     * @return String representation
     */
    std::string autopilotModeToString(AutopilotMode mode) const;

    /**
     * @brief Convert flight phase to string
     * @param phase Flight phase
     * @return String representation
     */
    std::string flightPhaseToString(FlightPhase phase) const;

    /**
     * @brief Build metadata map for aircraft state
     * @param state Aircraft state
     * @return Map of state parameters as strings
     */
    std::map<std::string, std::string> buildAircraftStateMetadata(
        const AircraftState& state) const;

    /**
     * @brief Build metadata map for transition details
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @param flight_phase Current flight phase
     * @return Map of transition parameters as strings
     */
    std::map<std::string, std::string> buildTransitionMetadata(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        FlightPhase flight_phase) const;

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

    /**
     * @brief Generate next unique record ID
     * @return Next record ID
     */
    uint64_t generateRecordId();

    std::shared_ptr<FlightDataRecorderInterface> fdr_interface_;
    ModeTransitionFDRLoggerConfig config_;

    mutable std::mutex mutex_;
    std::atomic<bool> initialized_{false};
    std::atomic<bool> healthy_{true};
    std::atomic<uint64_t> recorded_event_count_{0};
    std::atomic<uint64_t> recording_error_count_{0};
    std::atomic<uint64_t> transition_count_{0};
    std::atomic<uint64_t> next_record_id_{1};

    // Event rate limiting
    mutable std::map<std::string, std::chrono::steady_clock::time_point> last_event_times_;

    // Tracking for compliance reporting
    std::atomic<uint64_t> successful_transitions_{0};
    std::atomic<uint64_t> failed_transitions_{0};
    std::atomic<uint64_t> aborted_transitions_{0};
    std::atomic<uint64_t> pilot_override_count_{0};
    std::atomic<uint64_t> mode_reversion_count_{0};
    std::atomic<uint64_t> conflict_count_{0};
    std::atomic<uint64_t> timing_violation_count_{0};
    std::atomic<uint64_t> handover_violation_count_{0};
    std::chrono::steady_clock::time_point initialization_time_;
};

/**
 * @brief Factory function to create mode transition FDR logger
 * @param fdr_interface Flight Data Recorder interface
 * @return Unique pointer to logger instance
 */
std::unique_ptr<ModeTransitionFDRLogger> createModeTransitionFDRLogger(
    std::shared_ptr<FlightDataRecorderInterface> fdr_interface);

} // namespace ap

#endif // MODE_TRANSITION_FDR_LOGGER_H
