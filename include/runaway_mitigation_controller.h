#ifndef RUNAWAY_MITIGATION_CONTROLLER_H
#define RUNAWAY_MITIGATION_CONTROLLER_H

#include "ap_types.h"
#include "certification.h"
#include "runaway_control_analyzer.h"
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Mitigation action types
 */
enum class MitigationActionType {
    NONE,
    TRIM_CUTOUT,              // Disconnect trim servo
    SERVO_DISCONNECT,         // Disconnect control surface servo
    AUTOPILOT_DISCONNECT,     // Disengage autopilot
    CONTROL_LAW_REVERSION,    // Revert to backup/direct control law
    RATE_LIMIT_ACTIVE,        // Apply reduced rate limits
    GAIN_REDUCTION,           // Reduce control gain
    MANUAL_OVERRIDE_ENABLE,   // Enable pilot manual override
    CREW_ALERT                // Alert crew without automatic action
};

/**
 * @brief Mitigation action state
 */
enum class MitigationState {
    INACTIVE,                 // No mitigation active
    PENDING,                  // Awaiting confirmation
    ACTIVE,                   // Mitigation actively engaged
    COMPLETED,                // Mitigation completed successfully
    FAILED,                   // Mitigation attempt failed
    OVERRIDDEN                // Overridden by crew
};

/**
 * @brief Safety alert priority levels
 */
enum class SafetyAlertPriority {
    INFO,                     // Informational
    CAUTION,                  // Advisory
    WARNING,                  // Requires attention
    CRITICAL,                 // Immediate action required
    EMERGENCY                 // Safety critical
};

/**
 * @brief Active mitigation record
 */
struct MitigationRecord {
    MitigationActionType action_type;
    MitigationState state;
    RunawayScenarioType triggering_scenario;
    ControlSurfaceType affected_surface;
    std::string axis;                     // For control law actions
    TimePoint activation_time;
    TimePoint completion_time;
    double duration_ms;
    std::string description;
    bool crew_acknowledged;
    bool automatic;                       // True if automatic, false if crew-initiated
};

/**
 * @brief Crew alert record
 */
struct CrewAlert {
    std::string alert_id;
    std::string message;
    std::string recommended_action;
    SafetyAlertPriority priority;
    TimePoint timestamp;
    bool acknowledged;
    bool aural_active;
    bool visual_active;
};

/**
 * @brief Mitigation controller configuration
 *
 * DAL: A (catastrophic failure condition)
 */
struct MitigationControllerConfig {
    // Automatic mitigation enables
    bool enable_auto_trim_cutout = true;
    bool enable_auto_servo_disconnect = false;  // Requires crew confirmation
    bool enable_auto_ap_disconnect = true;
    bool enable_auto_law_reversion = true;
    bool enable_auto_gain_reduction = true;

    // Timing parameters
    Milliseconds trim_cutout_delay_ms = 100.0;      // Delay before trim cutout
    Milliseconds servo_disconnect_delay_ms = 500.0; // Delay before servo disconnect
    Milliseconds ap_disconnect_delay_ms = 50.0;     // Immediate AP disconnect
    Milliseconds crew_alert_timeout_ms = 3000.0;    // Time for crew to respond

    // Severity thresholds for automatic action
    RunawaySeverity auto_trim_cutout_severity = RunawaySeverity::CRITICAL;
    RunawaySeverity auto_servo_disconnect_severity = RunawaySeverity::EMERGENCY;
    RunawaySeverity auto_ap_disconnect_severity = RunawaySeverity::CAUTION;
    RunawaySeverity auto_law_reversion_severity = RunawaySeverity::CRITICAL;

    // Gain reduction parameters
    double oscillation_gain_reduction_factor = 0.5;
    double instability_gain_reduction_factor = 0.7;

    // Alert parameters
    bool enable_aural_alerts = true;
    bool enable_visual_alerts = true;
    Milliseconds aural_repeat_interval_ms = 2000.0;
};

/**
 * @brief Callback types for mitigation actions
 */
using TrimCutoutCallback = std::function<bool(ControlSurfaceType trim_surface)>;
using ServoDisconnectCallback = std::function<bool(ControlSurfaceType surface)>;
using AutopilotDisconnectCallback = std::function<bool()>;
using ControlLawReversionCallback = std::function<bool(const std::string& axis, const std::string& target_law)>;
using GainReductionCallback = std::function<bool(const std::string& axis, double factor)>;
using CrewAlertCallback = std::function<void(const CrewAlert& alert)>;

/**
 * @brief Runaway Mitigation Controller
 *
 * Implements automatic and crew-commanded mitigation actions for runaway
 * control scenarios per DR-FCC-03 requirements. Coordinates with the
 * RunawayControlAnalyzer to provide protective responses.
 *
 * Mitigation strategies:
 * - Trim cutout for trim runaway scenarios
 * - Servo disconnect for hardover failures
 * - Autopilot disconnect for oscillatory instabilities
 * - Control law reversion for control law failures
 * - Gain reduction for oscillation control
 * - Crew alerting for all scenarios
 *
 * DAL: A (catastrophic failure condition)
 *
 * @note Maintains pilot override authority per SR-FCC requirements
 * @note Integrates with FCC safe state management
 */
class RunawayMitigationController {
public:
    /**
     * @brief Constructor
     * @param config Controller configuration
     */
    explicit RunawayMitigationController(const MitigationControllerConfig& config);

    /**
     * @brief Destructor
     */
    ~RunawayMitigationController() = default;

    /**
     * @brief Initialize the controller
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Set runaway analyzer for detection integration
     * @param analyzer Runaway control analyzer instance
     */
    void setRunawayAnalyzer(std::shared_ptr<RunawayControlAnalyzer> analyzer);

    /**
     * @brief Update controller - process detections and execute mitigations
     * @param dt Time since last update
     */
    void update(double dt);

    /**
     * @brief Process a runaway detection and determine mitigation
     * @param detection Detection result to process
     */
    void processDetection(const RunawayDetectionResult& detection);

    /**
     * @brief Request trim cutout for specified surface
     * @param trim_surface Trim surface to cut out
     * @param automatic True if automatic, false if crew-requested
     * @return true if cutout successful
     */
    bool requestTrimCutout(ControlSurfaceType trim_surface, bool automatic = true);

    /**
     * @brief Request servo disconnect for specified surface
     * @param surface Control surface to disconnect
     * @param automatic True if automatic, false if crew-requested
     * @return true if disconnect successful
     */
    bool requestServoDisconnect(ControlSurfaceType surface, bool automatic = true);

    /**
     * @brief Request autopilot disconnect
     * @param automatic True if automatic, false if crew-requested
     * @return true if disconnect successful
     */
    bool requestAutopilotDisconnect(bool automatic = true);

    /**
     * @brief Request control law reversion
     * @param axis Affected control axis
     * @param target_law Target control law (e.g., "direct", "alternate", "manual")
     * @param automatic True if automatic, false if crew-requested
     * @return true if reversion successful
     */
    bool requestControlLawReversion(const std::string& axis,
                                    const std::string& target_law,
                                    bool automatic = true);

    /**
     * @brief Request gain reduction
     * @param axis Affected control axis
     * @param factor Gain reduction factor (0.0-1.0)
     * @param automatic True if automatic, false if crew-requested
     * @return true if reduction successful
     */
    bool requestGainReduction(const std::string& axis,
                              double factor,
                              bool automatic = true);

    /**
     * @brief Issue crew alert
     * @param message Alert message
     * @param action Recommended action
     * @param priority Alert priority
     */
    void issueCrewAlert(const std::string& message,
                        const std::string& action,
                        SafetyAlertPriority priority);

    /**
     * @brief Acknowledge crew alert
     * @param alert_id Alert to acknowledge
     */
    void acknowledgeAlert(const std::string& alert_id);

    /**
     * @brief Reset trim cutout for specified surface
     * @param trim_surface Trim surface to reset
     */
    void resetTrimCutout(ControlSurfaceType trim_surface);

    /**
     * @brief Reset servo for specified surface
     * @param surface Control surface to reset
     */
    void resetServo(ControlSurfaceType surface);

    /**
     * @brief Reset all mitigations
     */
    void resetAllMitigations();

    /**
     * @brief Get active mitigations
     * @return Vector of active mitigation records
     */
    std::vector<MitigationRecord> getActiveMitigations() const;

    /**
     * @brief Get active crew alerts
     * @return Vector of active alerts
     */
    std::vector<CrewAlert> getActiveAlerts() const;

    /**
     * @brief Get mitigation history
     * @param duration Time duration to retrieve
     * @return Vector of historical mitigations
     */
    std::vector<MitigationRecord> getMitigationHistory(Duration duration) const;

    /**
     * @brief Check if trim is cut out
     * @param trim_surface Trim surface to check
     * @return true if trim is cut out
     */
    bool isTrimCutout(ControlSurfaceType trim_surface) const;

    /**
     * @brief Check if servo is disconnected
     * @param surface Surface to check
     * @return true if servo is disconnected
     */
    bool isServoDisconnected(ControlSurfaceType surface) const;

    /**
     * @brief Check if autopilot is disconnected by mitigation
     * @return true if AP disconnected by this controller
     */
    bool isAutopilotDisconnected() const;

    /**
     * @brief Check if gain reduction is active
     * @param axis Axis to check
     * @return Gain reduction factor if active, 1.0 otherwise
     */
    double getGainReductionFactor(const std::string& axis) const;

    /**
     * @brief Register trim cutout callback
     * @param callback Function to execute trim cutout
     */
    void registerTrimCutoutCallback(TrimCutoutCallback callback);

    /**
     * @brief Register servo disconnect callback
     * @param callback Function to execute servo disconnect
     */
    void registerServoDisconnectCallback(ServoDisconnectCallback callback);

    /**
     * @brief Register autopilot disconnect callback
     * @param callback Function to execute AP disconnect
     */
    void registerAutopilotDisconnectCallback(AutopilotDisconnectCallback callback);

    /**
     * @brief Register control law reversion callback
     * @param callback Function to execute law reversion
     */
    void registerControlLawReversionCallback(ControlLawReversionCallback callback);

    /**
     * @brief Register gain reduction callback
     * @param callback Function to execute gain reduction
     */
    void registerGainReductionCallback(GainReductionCallback callback);

    /**
     * @brief Register crew alert callback
     * @param callback Function to issue crew alert
     */
    void registerCrewAlertCallback(CrewAlertCallback callback);

    /**
     * @brief Get configuration
     * @return Current configuration
     */
    const MitigationControllerConfig& getConfig() const { return config_; }

    /**
     * @brief Generate mitigation report for certification
     * @param filepath Path for report file
     * @return true if successful
     */
    bool generateMitigationReport(const std::string& filepath);

    /**
     * @brief Perform built-in test
     * @return true if BIT passed
     */
    bool performBuiltInTest();

private:
    /**
     * @brief Surface mitigation state
     */
    struct SurfaceMitigationState {
        bool trim_cutout = false;
        bool servo_disconnected = false;
        TimePoint cutout_time;
        TimePoint disconnect_time;
    };

    /**
     * @brief Axis mitigation state
     */
    struct AxisMitigationState {
        double gain_factor = 1.0;
        bool law_reverted = false;
        std::string current_law = "normal";
        TimePoint reversion_time;
    };

    /**
     * @brief Execute pending mitigations
     */
    void executePendingMitigations(double dt);

    /**
     * @brief Determine appropriate mitigation for detection
     */
    std::vector<MitigationActionType> determineMitigations(
        const RunawayDetectionResult& detection);

    /**
     * @brief Create mitigation record
     */
    MitigationRecord createMitigationRecord(
        MitigationActionType action,
        RunawayScenarioType scenario,
        ControlSurfaceType surface,
        const std::string& axis,
        bool automatic);

    /**
     * @brief Log mitigation action
     */
    void logMitigation(const MitigationRecord& record);

    /**
     * @brief Get current timestamp as string
     */
    std::string getCurrentTimestamp();

    /**
     * @brief Generate unique alert ID
     */
    std::string generateAlertId();

    // Configuration
    MitigationControllerConfig config_;

    // Runaway analyzer
    std::shared_ptr<RunawayControlAnalyzer> analyzer_;

    // Surface states
    std::array<SurfaceMitigationState, 12> surface_states_;

    // Axis states
    std::map<std::string, AxisMitigationState> axis_states_;

    // Autopilot state
    bool autopilot_disconnected_ = false;
    TimePoint ap_disconnect_time_;

    // Active and pending mitigations
    std::vector<MitigationRecord> pending_mitigations_;
    std::vector<MitigationRecord> active_mitigations_;
    std::deque<MitigationRecord> mitigation_history_;
    mutable std::mutex mitigations_mutex_;

    // Crew alerts
    std::vector<CrewAlert> active_alerts_;
    std::deque<CrewAlert> alert_history_;
    mutable std::mutex alerts_mutex_;
    uint32_t next_alert_id_ = 1;

    // Callbacks
    TrimCutoutCallback trim_cutout_callback_;
    ServoDisconnectCallback servo_disconnect_callback_;
    AutopilotDisconnectCallback ap_disconnect_callback_;
    ControlLawReversionCallback law_reversion_callback_;
    GainReductionCallback gain_reduction_callback_;
    std::vector<CrewAlertCallback> crew_alert_callbacks_;

    // Timing
    TimePoint last_update_time_;

    // Statistics
    struct Statistics {
        uint32_t total_mitigations = 0;
        uint32_t trim_cutouts = 0;
        uint32_t servo_disconnects = 0;
        uint32_t ap_disconnects = 0;
        uint32_t law_reversions = 0;
        uint32_t gain_reductions = 0;
        uint32_t crew_alerts = 0;
        uint32_t failed_mitigations = 0;
        uint32_t overridden_mitigations = 0;
    } stats_;

    // Initialization flag
    bool initialized_ = false;

    // History limits
    static constexpr size_t MAX_HISTORY_SIZE = 500;
    static constexpr size_t MAX_ALERT_HISTORY_SIZE = 200;
};

} // namespace ap

AP_REQUIREMENT_TRACE("DR-FCC-03",
    "Runaway mitigation provides automatic protective responses");
AP_REQUIREMENT_TRACE("DR-FCC-03",
    "Runaway mitigation preserves crew alert and action traceability");

#endif // RUNAWAY_MITIGATION_CONTROLLER_H
