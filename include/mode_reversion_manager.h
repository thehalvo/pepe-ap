#ifndef MODE_REVERSION_MANAGER_H
#define MODE_REVERSION_MANAGER_H

#include "ap_types.h"
#include "failure_severity.h"
#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <vector>

namespace ap {

class AutopilotFlightDirector;

/**
 * @brief Failure condition that can trigger mode reversion
 */
enum class SystemFailureType : uint8_t {
    SENSOR_FAILURE,          // GPS, IRS, ADC failures
    FMS_FAILURE,            // Flight Management System failure
    CONTROL_SURFACE_FAILURE, // Elevator, aileron, rudder failures
    ENGINE_FAILURE,         // Engine or FADEC failure
    ELECTRICAL_FAILURE,     // Power supply or bus failure
    HYDRAULIC_FAILURE,      // Hydraulic system failure
    COMMUNICATION_FAILURE,  // Datalink or radio failure
    ENVELOPE_VIOLATION,     // Flight envelope protection activated
    COMPUTATIONAL_FAILURE,  // FCC or computational overload
    AIRCRAFT_STATE_UNAVAILABLE,
    APPROACH_CAPTURE_LOST
};

/**
 * @brief Safety priority level for reversion targets
 *
 * Lower values indicate higher priority (more conservative/safer choice).
 * Used for conflict resolution when multiple failures require different targets.
 */
enum class ReversionPriority : uint8_t {
    EMERGENCY = 0,      // Immediate safety critical (disconnect autopilot, go around)
    CRITICAL = 1,       // Critical safety mode (basic manual modes)
    HIGH = 2,           // High priority reversions (basic holds)
    STANDARD = 3,       // Standard mode degradation
    LOW = 4             // Low priority convenience reversions
};

/**
 * @brief Mode reversion rule defining automatic mode transitions
 */
struct ModeReversionRule {
    AutopilotMode from_mode;
    AutopilotMode to_mode;
    SystemFailureType failure_type;
    FailureSeverity min_severity;
    std::function<bool(const AircraftState&)> condition_check;
    std::string reversion_reason;
    bool requires_pilot_notification;
    std::chrono::milliseconds max_reversion_time;
    ReversionPriority priority;  // Priority for conflict resolution (lower = higher priority)
};

/**
 * @brief Candidate reversion for priority based selection
 */
struct ReversionCandidate {
    AutopilotMode target_mode;
    SystemFailureType triggering_failure;
    FailureSeverity failure_severity;
    ReversionPriority priority;
    std::string reason;
    std::chrono::milliseconds max_time;
    bool requires_notification;
};

/**
 * @brief Result of reversion conflict analysis
 */
struct ReversionConflictAnalysis {
    bool conflict_detected;
    size_t candidate_count;
    std::vector<ReversionCandidate> all_candidates;
    ReversionCandidate selected_candidate;
    std::string resolution_rationale;
    std::chrono::steady_clock::time_point analysis_timestamp;
};

/**
 * @brief Reversion event for logging and certification evidence
 */
struct ReversionEvent {
    std::chrono::steady_clock::time_point timestamp;
    AutopilotMode from_mode;
    AutopilotMode to_mode;
    SystemFailureType failure_type;
    FailureSeverity severity;
    std::string reason;
    bool successful;
    std::chrono::milliseconds reversion_duration;
    AircraftState state_at_reversion;
};

/**
 * @brief Mode Reversion Manager for automatic mode fallback on failures
 * 
 * Implements DO-178C compliant automatic mode reversion logic to ensure
 * safe operation during system failures. Provides certification evidence
 * generation and comprehensive failure handling.
 * 
 * Key Features:
 * - Automatic mode reversion based on failure conditions
 * - Configurable reversion rules per failure type
 * - Real-time failure detection and response
 * - Certification evidence logging
 * - Integration with Flight Envelope Protection
 * 
 * DAL: B (hazardous failure condition) - incorrect reversion could affect safety
 */
class ModeReversionManager {
public:
    using ReversionActionCallback =
        std::function<StatusCode(AutopilotMode, AutopilotMode)>;

    ModeReversionManager();
    ~ModeReversionManager();

    /**
     * @brief Initialize the mode reversion manager with default rules
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Register a mode reversion rule
     * @param rule Reversion rule to add
     * @return Status code indicating success or failure
     */
    StatusCode registerReversionRule(const ModeReversionRule& rule);

    /**
     * @brief Check for required mode reversions based on current failures
     * @param current_mode Current autopilot mode
     * @param state Current aircraft state
     * @param active_failures Map of active system failures
     * @return Recommended mode to revert to, or current mode if no reversion needed
     *
     * @note When multiple failures occur simultaneously requiring different reversion
     *       targets, this method uses priority based selection per FR-AFDM-08.
     *       The highest priority (lowest ReversionPriority value) candidate is selected.
     */
    AutopilotMode checkForReversion(
        AutopilotMode current_mode,
        const AircraftState& state,
        const std::map<SystemFailureType, FailureSeverity>& active_failures);

    /**
     * @brief Analyze reversion candidates with priority conflict resolution
     *
     * Collects all applicable reversion candidates from active failures and
     * applies priority matrix to select the appropriate target when conflicts exist.
     *
     * @param current_mode Current autopilot mode
     * @param state Current aircraft state
     * @param active_failures Map of active system failures
     * @return Analysis result with all candidates and selected reversion
     *
     * @requirement FR-AFDM-08 Support automatic mode reversions with conflict resolution
     */
    ReversionConflictAnalysis analyzeReversionCandidates(
        AutopilotMode current_mode,
        const AircraftState& state,
        const std::map<SystemFailureType, FailureSeverity>& active_failures);

    /**
     * @brief Get priority matrix configuration for certification evidence
     * @return Map of target modes to their assigned priorities
     */
    std::map<AutopilotMode, ReversionPriority> getReversionPriorityMatrix() const;

    /**
     * @brief Execute mode reversion with safety checks
     * @param from_mode Current mode
     * @param to_mode Target reversion mode
     * @param failure_type Triggering failure type
     * @param severity Failure severity
     * @return Status code indicating success or failure
     */
    StatusCode executeReversion(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        SystemFailureType failure_type,
        FailureSeverity severity);

    StatusCode executeReversion(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        SystemFailureType failure_type,
        FailureSeverity severity,
        const AircraftState& state);

    /**
     * @brief Get reversion history for certification evidence
     * @param max_events Maximum number of events to retrieve
     * @return Vector of reversion events
     */
    std::vector<ReversionEvent> getReversionHistory(size_t max_events = 100) const;

    /**
     * @brief Clear reversion history (for testing)
     */
    void clearReversionHistory();

    /**
     * @brief Get certification compliance metrics
     * @return Map of compliance metrics
     */
    std::map<std::string, double> getCertificationMetrics() const;

    /**
     * @brief Check if a specific reversion is allowed
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @param failure_type Type of failure
     * @return True if reversion is allowed
     */
    bool isReversionAllowed(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        SystemFailureType failure_type) const;

    /**
     * @brief Set callback for pilot notification
     * @param callback Function to call for pilot notifications
     */
    void setPilotNotificationCallback(
        std::function<void(const std::string&)> callback);

    void setReversionActionCallback(ReversionActionCallback callback);

private:
    StatusCode executeReversionInternal(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        SystemFailureType failure_type,
        FailureSeverity severity,
        const AircraftState* state);

    /**
     * @brief Load default reversion rules per DO-178C requirements
     */
    void loadDefaultReversionRules();

    /**
     * @brief Initialize the priority matrix for reversion targets
     */
    void initializeReversionPriorityMatrix();

    /**
     * @brief Collect all applicable reversion candidates for current state
     * @param current_mode Current autopilot mode
     * @param state Current aircraft state
     * @param active_failures Map of active system failures
     * @return Vector of all applicable reversion candidates
     */
    std::vector<ReversionCandidate> collectReversionCandidates(
        AutopilotMode current_mode,
        const AircraftState& state,
        const std::map<SystemFailureType, FailureSeverity>& active_failures) const;

    /**
     * @brief Select highest priority candidate using priority matrix
     * @param candidates Vector of reversion candidates
     * @return Selected candidate (first candidate if vector empty after filtering)
     */
    ReversionCandidate selectHighestPriorityCandidate(
        const std::vector<ReversionCandidate>& candidates) const;

    /**
     * @brief Generate rationale for priority based selection
     * @param selected Selected candidate
     * @param all_candidates All considered candidates
     * @return Human readable rationale string
     */
    std::string generateResolutionRationale(
        const ReversionCandidate& selected,
        const std::vector<ReversionCandidate>& all_candidates) const;

    /**
     * @brief Validate reversion safety before execution
     * @param from_mode Current mode
     * @param to_mode Target mode
     * @param state Current aircraft state
     * @return True if reversion is safe
     */
    bool validateReversionSafety(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        const AircraftState& state) const;

    /**
     * @brief Log reversion event for certification
     * @param event Reversion event to log
     */
    void logReversionEvent(const ReversionEvent& event);

    /**
     * @brief Convert priority enum to string for logging
     * @param priority Priority level
     * @return String representation
     */
    std::string priorityToString(ReversionPriority priority) const;

    // Reversion rules organized by failure type
    std::map<SystemFailureType, std::vector<ModeReversionRule>> reversion_rules_;

    // Priority matrix for target mode selection (lower value = higher priority)
    std::map<AutopilotMode, ReversionPriority> reversion_priority_matrix_;

    // Reversion history for certification evidence
    std::vector<ReversionEvent> reversion_history_;
    mutable std::mutex history_mutex_;

    // Conflict analysis history for certification
    std::vector<ReversionConflictAnalysis> conflict_history_;
    mutable std::mutex conflict_history_mutex_;

    // Pilot notification callback
    std::function<void(const std::string&)> pilot_notification_callback_;
    ReversionActionCallback reversion_action_callback_;

    bool initialized_{false};

    // Performance metrics
    std::atomic<uint32_t> total_reversions_{0};
    std::atomic<uint32_t> successful_reversions_{0};
    std::atomic<uint32_t> failed_reversions_{0};
    std::atomic<uint32_t> priority_conflicts_resolved_{0};
    std::chrono::steady_clock::time_point last_reversion_time_;
};

} // namespace ap

#endif // MODE_REVERSION_MANAGER_H
