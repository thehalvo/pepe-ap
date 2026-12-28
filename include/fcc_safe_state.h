#ifndef FCC_SAFE_STATE_H
#define FCC_SAFE_STATE_H

#include "ap_types.h"
#include "certification.h"
#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Safe State Entry Conditions per DO-178C Section 6.3
 *
 * Defines the conditions under which the FCC shall enter safe state
 * as required by [SR-FCC-09].
 */
enum class SafeStateEntryCondition {
    NONE,                           // No condition - normal operation
    MULTIPLE_CHANNEL_FAILURE,       // Two or more FCC channels have failed
    ALL_CHANNELS_DEGRADED,          // All channels degraded below threshold
    CROSS_CHANNEL_PERSISTENT_DISAGREEMENT, // Persistent cross-channel mismatch
    SENSOR_COMPLETE_FAILURE,        // All redundant sensors failed
    WATCHDOG_TIMEOUT,               // Watchdog detected lockup on all channels
    ACTUATOR_COMPLETE_FAILURE,      // All actuator paths unavailable
    POWER_CRITICAL_FAILURE,         // Critical power loss to FCC
    MANUAL_ACTIVATION,              // Pilot/system commanded safe state
    TIMING_VIOLATION,               // FCC control cycle exceeded its deadline
    CONTROL_PATH_FAILURE,
    PROTECTION_FAILURE
};

/**
 * @brief Safe State Phase enumeration
 *
 * Defines the phases of safe state transition per ARP4754A requirements.
 */
enum class SafeStatePhase {
    NORMAL_OPERATION,       // Normal FCC operation
    TRANSITION_INITIATED,   // Safe state entry detected, initiating transition
    STABILIZING,           // Control surfaces moving to safe positions
    SAFE_STATE_ACTIVE,     // Safe state achieved and maintained
    CREW_ALERTED,          // Crew notification complete
    RECOVERY_ATTEMPTED,    // Attempting recovery to normal operation
    RECOVERY_COMPLETE,     // Successfully recovered from safe state
    UNRECOVERABLE          // Cannot recover, maintaining safe state
};

/**
 * @brief Control Surface Safe State Commands
 *
 * Defines the control surface positions for safe state per DO-178C.
 * These positions are designed to maintain stable flight with minimal
 * pilot workload when FCC control is unavailable.
 */
struct SafeStateControlCommands {
    // Control surface positions for safe state
    double elevator_deg = 0.0;      // Neutral elevator (trim position)
    double aileron_deg = 0.0;       // Wings level (neutral)
    double rudder_deg = 0.0;        // Neutral rudder
    double throttle_pct = 50.0;     // Mid-thrust setting for stable flight

    // Rate limits for transitioning to safe state
    double max_elevator_rate_deg_s = 5.0;   // Max elevator rate during transition
    double max_aileron_rate_deg_s = 10.0;   // Max aileron rate during transition
    double max_rudder_rate_deg_s = 5.0;     // Max rudder rate during transition
    double max_throttle_rate_pct_s = 10.0;  // Max throttle rate during transition

    // Valid flag
    bool valid = true;
};

/**
 * @brief Safe State Behavior Definition
 *
 * Formal definition of FCC behavior when in safe state per DO-178C.
 */
struct SafeStateBehavior {
    // Control behavior
    bool maintain_current_attitude = true;      // Attempt to hold current attitude
    bool allow_manual_override = true;          // Allow pilot manual control
    bool disengage_autopilot = true;           // Disengage autopilot modes
    bool maintain_trim = true;                  // Maintain current trim positions

    // Alerting behavior
    bool activate_master_warning = true;        // Activate master warning light
    bool activate_aural_warning = true;         // Activate aural alert
    bool display_fcc_fail_message = true;       // Display FCC FAIL on PFD
    bool record_to_fdr = true;                  // Record event to flight data recorder

    // Recovery behavior
    bool allow_automatic_recovery = true;       // Allow automatic recovery attempt
    Milliseconds min_stable_time_for_recovery = 5000.0; // Time stable before recovery
    int max_recovery_attempts = 3;              // Max recovery attempts

    // Crew notification requirements
    Milliseconds max_crew_notification_time = 500.0; // Max time to notify crew

    // Safe state commands
    SafeStateControlCommands commands;
};

/**
 * @brief Channel failure status for safe state monitoring
 */
struct ChannelFailureStatus {
    int channel_id = -1;
    bool is_failed = false;
    bool is_degraded = false;
    double health_percentage = 100.0;
    std::chrono::steady_clock::time_point failure_time;
    std::string failure_reason;
};

/**
 * @brief Safe State Event for logging and certification
 */
struct SafeStateEvent {
    SafeStateEntryCondition condition;
    SafeStatePhase phase;
    std::chrono::steady_clock::time_point timestamp;
    std::string details;
    std::vector<ChannelFailureStatus> channel_statuses;
    bool crew_notified = false;
    Milliseconds transition_time_ms = 0.0;
};

/**
 * @brief Safe State Certification Report
 */
struct SafeStateCertificationReport {
    std::string requirement_id = "SR-FCC-09";
    std::string requirement_text = "The system shall enter a safe state upon detection of multiple channel failures";

    // Entry condition documentation
    std::vector<std::string> documented_entry_conditions;

    // Behavior documentation
    std::vector<std::string> documented_behaviors;

    // Timing compliance
    Milliseconds max_transition_time_ms = 0.0;
    Milliseconds avg_transition_time_ms = 0.0;
    bool meets_timing_requirements = true;

    // Event history
    std::vector<SafeStateEvent> event_history;

    // Compliance status
    bool is_compliant = false;
    std::string compliance_notes;
};

/**
 * @brief Safe State Monitor for detecting entry conditions
 *
 * Continuously monitors FCC channels and related systems to detect
 * conditions requiring safe state entry per [SR-FCC-09].
 *
 * DAL: A (catastrophic failure condition)
 */
class FCCSafeStateMonitor {
public:
    FCCSafeStateMonitor();
    ~FCCSafeStateMonitor() = default;

    /**
     * @brief Initialize the safe state monitor
     * @param num_channels Number of FCC channels to monitor
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize(int num_channels = 3);

    /**
     * @brief Update channel status from redundancy manager
     * @param channel_id Channel identifier
     * @param status Channel failure status
     */
    void updateChannelStatus(int channel_id, const ChannelFailureStatus& status);
    uint32_t assessSoftwareChannels(const std::array<ChannelFailureStatus, 4>& statuses,
                                    int count, TimePoint deadline);

    // Before voting, return eligible boards without clearing the last result.
    // After voting, publish all channel failures together.
    uint32_t assessHardwareChannels(uint32_t healthy_boards,
                                    std::optional<uint32_t> voter_exclusions,
                                    TimePoint deadline = TimePoint::max());

    void updateExternalPartitionHealth(uint32_t source_id,
                                       int channel_id,
                                       bool healthy,
                                       const std::string& failure_reason);

    void updateExternalModuleHealth(bool failed,
                                    bool power_failure,
                                    const std::string& failure_reason);

    void clearExternalHealthState();

    /**
     * @brief Check if safe state entry is required
     * @return SafeStateEntryCondition indicating the triggering condition
     */
    SafeStateEntryCondition checkEntryConditions();
    bool assessEntry(TimePoint deadline, SafeStateEntryCondition& condition,
                     std::vector<ChannelFailureStatus>& statuses) const;

    /**
     * @brief Get the current number of failed channels
     * @return Number of failed channels
     */
    int getFailedChannelCount() const;

    /**
     * @brief Get the current number of healthy channels
     * @return Number of healthy channels (not failed or degraded)
     */
    int getHealthyChannelCount() const;

    /**
     * @brief Check if all channels are degraded
     * @return true if all channels are degraded but not completely failed
     */
    bool areAllChannelsDegraded() const;

    /**
     * @brief Record a cross-channel disagreement event
     * @param channel_a First channel in disagreement
     * @param channel_b Second channel in disagreement
     * @param deviation Deviation amount
     */
    void recordCrossChannelDisagreement(int channel_a, int channel_b, double deviation);

    /**
     * @brief Check for persistent cross-channel disagreement
     * @return true if persistent disagreement detected
     */
    bool hasPersistentDisagreement() const;

    /**
     * @brief Notify of sensor failure
     * @param sensor_type Sensor type that failed
     * @param all_redundant_failed true if all redundant sensors failed
     */
    void notifySensorFailure(const std::string& sensor_type, bool all_redundant_failed);

    /**
     * @brief Notify of watchdog timeout
     * @param channel_id Channel that timed out (-1 for all channels)
     */
    void notifyWatchdogTimeout(int channel_id);

    void notifyTimingViolation();

    /**
     * @brief Get current channel statuses
     * @return Vector of channel failure statuses
     */
    std::vector<ChannelFailureStatus> getChannelStatuses() const;
    uint32_t getHealthyChannelMask() const;

    /**
     * @brief Reset monitoring state (for recovery)
     */
    void reset();

private:
    struct ExternalPartitionHealth {
        int channel_id = -1;
        ChannelFailureStatus status;
    };

    struct ChannelHealthSummary {
        uint32_t healthy_mask = 0U;
        int failed = 0;
        int degraded = 0;
    };
    ChannelHealthSummary channelHealthUnlocked() const;
    void updateChannelStatusUnlocked(int channel_id, const ChannelFailureStatus& status);
    SafeStateEntryCondition checkEntryConditionsUnlocked() const;
    std::vector<ChannelFailureStatus> getChannelStatusesUnlocked() const;
    bool hasPersistentDisagreementUnlocked() const;

    int num_channels_;
    std::vector<ChannelFailureStatus> channel_statuses_;
    std::map<uint32_t, ExternalPartitionHealth> external_partition_health_;
    bool external_module_failed_ = false;
    bool external_module_power_failure_ = false;
    std::string external_module_failure_reason_;

    // Disagreement tracking
    struct DisagreementRecord {
        int channel_a;
        int channel_b;
        double deviation;
        std::chrono::steady_clock::time_point timestamp;
    };
    std::vector<DisagreementRecord> disagreement_history_;
    static constexpr size_t MAX_DISAGREEMENT_HISTORY = 100;
    static constexpr int PERSISTENT_DISAGREEMENT_THRESHOLD = 10;
    static constexpr Milliseconds DISAGREEMENT_WINDOW_MS = 1000.0;

    // Sensor failure tracking
    bool all_sensors_failed_ = false;
    std::atomic<bool> timing_violation_{false};

    // Watchdog tracking
    std::atomic<uint32_t> watchdog_timeouts_{0U};

    // Health thresholds
    static constexpr double CHANNEL_DEGRADED_THRESHOLD = 50.0;
    static constexpr double CHANNEL_FAILED_THRESHOLD = 10.0;

    mutable std::mutex mutex_;
};

/**
 * @brief Safe State Manager
 *
 * Manages FCC safe state transitions and behaviors per [SR-FCC-09].
 * Implements the formal safe state definition required by DO-178C.
 *
 * DAL: A (catastrophic failure condition)
 */
class FCCSafeStateManager {
public:
    using CrewAlertCallback = std::function<void(const std::string& message, bool is_warning)>;
    using ControlCommandCallback = std::function<void(const SafeStateControlCommands& commands)>;
    using RecoveryCallback = std::function<bool()>;
    using FlightDataRecorderCallback = std::function<void(const SafeStateEvent& event)>;

    FCCSafeStateManager();
    ~FCCSafeStateManager() = default;

    /**
     * @brief Initialize the safe state manager
     * @param behavior Safe state behavior configuration
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize(const SafeStateBehavior& behavior = SafeStateBehavior{});

    /**
     * @brief Process a safe state entry condition
     * @param condition The triggering condition
     * @param channel_statuses Current channel statuses
     * @return true if safe state was entered
     */
    bool enterSafeState(SafeStateEntryCondition condition,
                       const std::vector<ChannelFailureStatus>& channel_statuses);

    /**
     * @brief Attempt recovery from safe state
     * @return true if recovery was successful
     */
    bool attemptRecovery();

    /**
     * @brief Get current safe state phase
     * @return Current SafeStatePhase
     */
    SafeStatePhase getCurrentPhase() const;

    /**
     * @brief Check if currently in safe state
     * @return true if in safe state (not NORMAL_OPERATION)
     */
    bool isInSafeState() const;

    /**
     * @brief Get the current safe state commands
     * @return Current SafeStateControlCommands
     */
    SafeStateControlCommands getCurrentCommands() const;

    /**
     * @brief Get the entry condition that triggered safe state
     * @return SafeStateEntryCondition that caused entry
     */
    SafeStateEntryCondition getEntryCondition() const;

    /**
     * @brief Get time spent in safe state
     * @return Duration in safe state
     */
    std::chrono::steady_clock::duration getTimeInSafeState() const;

    /**
     * @brief Get recovery attempt count
     * @return Number of recovery attempts made
     */
    int getRecoveryAttemptCount() const;

    /**
     * @brief Set crew alert callback
     * @param callback Callback function for crew alerts
     */
    void setCrewAlertCallback(CrewAlertCallback callback);

    /**
     * @brief Set control command callback
     * @param callback Callback for issuing control commands
     */
    void setControlCommandCallback(ControlCommandCallback callback);

    /**
     * @brief Set recovery callback
     * @param callback Callback to attempt system recovery
     */
    void setRecoveryCallback(RecoveryCallback callback);

    /**
     * @brief Set flight data recorder callback
     * @param callback Callback to log events to FDR
     */
    void setFlightDataRecorderCallback(FlightDataRecorderCallback callback);

    /**
     * @brief Update safe state (call periodically)
     * @param current_sensor_data Current sensor data for attitude maintenance
     */
    void update(const SensorData& current_sensor_data);

    /**
     * @brief Get event history
     * @return Vector of safe state events
     */
    std::vector<SafeStateEvent> getEventHistory() const;

    /**
     * @brief Generate certification report
     * @return SafeStateCertificationReport for DO-178C compliance
     */
    SafeStateCertificationReport generateCertificationReport() const;

    /**
     * @brief Generate certification report to file
     * @param filepath Output file path
     * @return true if report was written successfully
     */
    bool generateCertificationReportToFile(const std::string& filepath) const;

    /**
     * @brief Reset manager (for testing)
     */
    void reset();

private:
    // Phase transition methods
    void transitionToPhase(SafeStatePhase new_phase, const std::string& details);
    void executeStabilization();
    void executeSafeStateActive();
    void executeCrewAlert();
    bool executeRecoveryAttempt();

    // Helper methods
    void logEvent(SafeStateEntryCondition condition, SafeStatePhase phase,
                 const std::string& details);
    void recordToFDR(const SafeStateEvent& event);
    std::string conditionToString(SafeStateEntryCondition condition) const;
    std::string phaseToString(SafeStatePhase phase) const;

    // Configuration
    SafeStateBehavior behavior_;
    bool initialized_ = false;

    // Current state
    std::atomic<SafeStatePhase> current_phase_{SafeStatePhase::NORMAL_OPERATION};
    SafeStateEntryCondition entry_condition_ = SafeStateEntryCondition::NONE;
    std::chrono::steady_clock::time_point safe_state_entry_time_;
    std::chrono::steady_clock::time_point last_update_time_;

    // Recovery tracking
    int recovery_attempt_count_ = 0;
    std::chrono::steady_clock::time_point last_recovery_attempt_;
    std::chrono::steady_clock::time_point stable_since_;

    // Current channel statuses (stored at entry)
    std::vector<ChannelFailureStatus> entry_channel_statuses_;

    // Current commands
    SafeStateControlCommands current_commands_;

    // Sensor data for attitude maintenance
    SensorData last_sensor_data_;

    // Event history
    std::vector<SafeStateEvent> event_history_;
    static constexpr size_t MAX_EVENT_HISTORY = 1000;

    // Callbacks
    CrewAlertCallback crew_alert_callback_;
    ControlCommandCallback control_command_callback_;
    RecoveryCallback recovery_callback_;
    FlightDataRecorderCallback fdr_callback_;

    // Timing
    static constexpr Milliseconds MAX_TRANSITION_TIME_MS = 200.0;
    static constexpr Milliseconds STABILIZATION_DURATION_MS = 500.0;

    mutable std::mutex mutex_;
};

} // namespace ap

// Requirement traceability for DO-178C compliance
AP_REQUIREMENT_TRACE("SR-FCC-09", "Safe state upon multiple channel failures");
AP_REQUIREMENT_TRACE("SR-FCC-09.1", "Formal safe state definition");
AP_REQUIREMENT_TRACE("SR-FCC-09.2", "Documented entry conditions");
AP_REQUIREMENT_TRACE("SR-FCC-09.3", "Documented behaviors");

#endif // FCC_SAFE_STATE_H
