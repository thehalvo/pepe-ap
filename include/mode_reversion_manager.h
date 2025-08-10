#ifndef MODE_REVERSION_MANAGER_H
#define MODE_REVERSION_MANAGER_H

#include "ap_types.h"
#include "autopilot_flight_director.h"
#include <chrono>
#include <map>
#include <memory>
#include <vector>
#include <functional>

namespace ap {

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
    COMPUTATIONAL_FAILURE   // FCC or computational overload
};

/**
 * @brief Severity levels for system failures
 */
enum class FailureSeverity : uint8_t {
    CATASTROPHIC,   // DAL A - Loss of aircraft
    HAZARDOUS,      // DAL B - Large reduction in safety margins
    MAJOR,          // DAL C - Significant reduction in safety margins
    MINOR,          // DAL D - Slight reduction in safety margins
    NO_EFFECT       // DAL E - No safety effect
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
     */
    AutopilotMode checkForReversion(
        AutopilotMode current_mode,
        const AircraftState& state,
        const std::map<SystemFailureType, FailureSeverity>& active_failures);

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

private:
    /**
     * @brief Load default reversion rules per DO-178C requirements
     */
    void loadDefaultReversionRules();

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

    // Reversion rules organized by failure type
    std::map<SystemFailureType, std::vector<ModeReversionRule>> reversion_rules_;
    
    // Reversion history for certification evidence
    std::vector<ReversionEvent> reversion_history_;
    mutable std::mutex history_mutex_;
    
    // Pilot notification callback
    std::function<void(const std::string&)> pilot_notification_callback_;
    
    // Performance metrics
    std::atomic<uint32_t> total_reversions_{0};
    std::atomic<uint32_t> successful_reversions_{0};
    std::atomic<uint32_t> failed_reversions_{0};
    std::chrono::steady_clock::time_point last_reversion_time_;
};

} // namespace ap

#endif // MODE_REVERSION_MANAGER_H