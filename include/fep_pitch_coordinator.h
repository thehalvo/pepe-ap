#ifndef FEP_PITCH_COORDINATOR_H
#define FEP_PITCH_COORDINATOR_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "stall_protection.h"
#include "fep_bank_angle_coordinator.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <deque>
#include <atomic>
#include <functional>
#include <map>
#include <vector>

namespace ap {

class FlightEnvelopeProtection;
class PitchAuthorityReserveEnforcer;

/**
 * @brief Protection types that can affect pitch commands
 */
enum class PitchProtectionType {
    STALL,              // Stall protection (AoA based)
    OVERSPEED,          // Overspeed protection (VMO/MMO)
    LOAD_FACTOR,        // Structural load factor protection
    PITCH_ATTITUDE,     // Pitch attitude limits
    ANGLE_OF_ATTACK,    // Direct AoA limiting
    AUTHORITY_RESERVE   // Pitch authority reserve
};

/**
 * @brief Active pitch protection information
 */
struct ActivePitchProtection {
    PitchProtectionType type;
    double activation_level;    // 0.0 to 1.0 intensity
    int priority;               // 1 = highest priority
    double commanded_limit;     // Pitch rate limit commanded by this protection
    std::string reason;         // Activation reason
};

/**
 * @brief Pitch protection conflict information
 */
struct PitchProtectionConflict {
    PitchProtectionType type1;
    PitchProtectionType type2;
    enum ConflictSeverity {
        LOW,
        MEDIUM,
        HIGH,
        CRITICAL
    } severity;
    std::string description;
    double conflict_magnitude;  // Difference between commanded limits
};

/**
 * @brief Pitch conflict resolution strategy
 */
struct PitchConflictResolution {
    enum ResolutionStrategy {
        MOST_CONSERVATIVE,      // Use most restrictive limit
        PRIORITY_BASED,         // Higher priority wins
        BLENDED,                // Weighted blend based on activation levels
        PHASED                  // Sequential resolution
    } strategy;

    double resolved_pitch_limit;
    std::vector<std::string> resolution_actions;
    double resolution_confidence;  // 0.0 to 1.0
};

/**
 * @brief Pitch coordination result from a single update cycle
 */
struct PitchCoordinationResult {
    std::chrono::steady_clock::time_point timestamp;

    // Input state
    double original_pitch_command;
    double current_pitch_angle;
    double current_pitch_rate;
    double current_aoa;
    double current_airspeed;

    // Coordination outputs
    double coordinated_pitch_limit;
    double coordinated_pitch_command;
    std::vector<ActivePitchProtection> active_protections;
    std::map<PitchProtectionType, double> applied_limits;

    // Conflict handling
    std::vector<PitchProtectionConflict> conflicts_detected;
    PitchConflictResolution conflict_resolution;

    // Effectiveness metrics
    double coordination_effectiveness;  // 0.0 to 1.0
    bool coordination_applied;
    double response_time_ms;
};

/**
 * @brief Pitch hysteresis configuration per DR-FEP-02
 */
struct PitchHysteresisConfig {
    double entry_threshold_pct;         // Percentage of limit to enter protection
    double exit_threshold_pct;          // Percentage of limit to exit protection
    double min_protection_duration_ms;  // Minimum time in protection state
    double rate_limit_deg_per_sec;      // Maximum rate of limit change

    bool isValid() const {
        return entry_threshold_pct > 0.0 && entry_threshold_pct <= 1.0 &&
               exit_threshold_pct > 0.0 && exit_threshold_pct < entry_threshold_pct &&
               min_protection_duration_ms >= 0.0 &&
               rate_limit_deg_per_sec > 0.0;
    }
};

/**
 * @brief Pitch coordination event for certification logging per DR-FEP-03
 */
struct PitchCoordinationEvent {
    std::chrono::steady_clock::time_point timestamp;
    std::vector<ActivePitchProtection> protections;
    std::vector<PitchProtectionConflict> conflicts;
    PitchConflictResolution resolution;
    double original_command;
    double final_command;
    double response_time_ms;
    bool timing_compliant;
    std::string event_description;
};

/**
 * @brief FEP Pitch Coordinator
 *
 * Dedicated coordinator for cross system pitch protection coordination.
 * Coordinates pitch commands across stall protection, overspeed protection,
 * load factor protection, and pitch attitude limiting to prevent conflicting
 * commands and ensure safe pitch control.
 *
 * This coordinator works alongside PitchAuthorityReserveEnforcer which handles
 * steady state authority reserve enforcement. The coordinator provides real time
 * cross system coordination for dynamic pitch protection scenarios.
 *
 * DAL: A (catastrophic failure condition per SR-FEP-01)
 *
 * Requirements implemented:
 * - FR-FEP-05: Intervene when aircraft approaches safe operating limits
 * - FR-FEP-06: Override or limit autopilot control inputs
 * - FR-FEP-09: Graduated protection response proportional to proximity
 * - PR-FEP-01: Detect and initiate override within 200ms
 * - DR-FEP-02: Implement hysteresis in protection activation/deactivation
 * - DR-FEP-03: Log all protection activations with timestamps
 * - SR-FEP-04: Implement redundant monitoring paths
 */
class FEPPitchCoordinator {
public:
    /**
     * @brief Protection status for external coordination
     */
    struct CoordinatorStatus {
        bool active;
        std::vector<PitchProtectionType> active_protection_types;
        double current_pitch_limit;
        double target_pitch_limit;
        double time_in_protection;
        std::string coordination_reason;
        std::chrono::steady_clock::time_point activation_time;
        ProtectionPriority priority;
    };

    /**
     * @brief Performance metrics for certification
     */
    struct PerformanceMetrics {
        size_t total_coordination_cycles;
        size_t total_protections_activated;
        size_t stall_protection_activations;
        size_t overspeed_protection_activations;
        size_t load_factor_protection_activations;
        size_t pitch_attitude_activations;
        size_t conflicts_detected;
        size_t conflicts_resolved;
        double average_response_time_ms;
        double max_response_time_ms;
        size_t timing_violations;
        double coordination_effectiveness_avg;
    };

    /**
     * @brief Constructor
     * @param config Aircraft configuration with pitch limits
     * @param fep Optional FEP system for coordination callbacks
     * @param pitch_enforcer Optional pitch authority reserve enforcer for integration
     */
    explicit FEPPitchCoordinator(const AircraftConfiguration& config,
                                  FlightEnvelopeProtection* fep = nullptr,
                                  PitchAuthorityReserveEnforcer* pitch_enforcer = nullptr);

    ~FEPPitchCoordinator() = default;

    /**
     * @brief Initialize the coordinator
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Update coordination logic with current aircraft state
     * @param state Current aircraft state
     * @param dt Time delta in seconds
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& state, double dt);

    /**
     * @brief Coordinate pitch protection with all systems
     * @param state Current aircraft state
     * @param protection_states States of all protection systems
     * @param requested_pitch_command Original pitch command
     * @return Coordinated pitch result
     */
    PitchCoordinationResult coordinatePitchProtection(
        const AircraftState& state,
        const ProtectionStates& protection_states,
        double requested_pitch_command);

    /**
     * @brief Check if pitch coordination is required
     * @param state Current aircraft state
     * @return true if any pitch protection is needed
     */
    bool isCoordinationRequired(const AircraftState& state) const;

    /**
     * @brief Apply coordinated pitch protection to command
     * @param commanded_pitch Original commanded pitch rate (deg/sec)
     * @param state Current aircraft state
     * @return Protected pitch rate command (deg/sec)
     */
    double applyProtection(double commanded_pitch, const AircraftState& state);

    /**
     * @brief Get pitch limit based on current coordination state
     * @param state Current aircraft state
     * @return Maximum allowed pitch rate (deg/sec)
     */
    double getPitchLimit(const AircraftState& state) const;

    /**
     * @brief Get nose up pitch limit considering all protections
     * @param state Current aircraft state
     * @return Maximum nose up pitch rate (positive value, deg/sec)
     */
    double getNoseUpLimit(const AircraftState& state) const;

    /**
     * @brief Get nose down pitch limit considering all protections
     * @param state Current aircraft state
     * @return Maximum nose down pitch rate (negative value, deg/sec)
     */
    double getNoseDownLimit(const AircraftState& state) const;

    /**
     * @brief Check if coordination is currently active
     * @return true if pitch coordination is limiting commands
     */
    bool isCoordinationActive() const;

    /**
     * @brief Get current coordination status
     * @return Current coordinator status
     */
    CoordinatorStatus getStatus() const;

    /**
     * @brief Get protection status in standard format for FEP coordination
     * @return ProtectionStatus structure for inter-system coordination
     */
    ProtectionStatus getProtectionStatusForCoordination() const;

    /**
     * @brief Configure pitch limits
     * @param max_pitch_up Maximum nose up pitch angle (deg)
     * @param max_pitch_down Maximum nose down pitch angle (deg)
     * @param max_pitch_rate Maximum pitch rate (deg/sec)
     * @return Status code indicating success or failure
     */
    StatusCode setPitchLimits(double max_pitch_up, double max_pitch_down, double max_pitch_rate);

    /**
     * @brief Configure protection margins
     * @param aoa_margin Margin below critical AoA for stall warning (deg)
     * @param speed_margin Margin below VMO for overspeed warning (knots)
     * @param pitch_margin Margin below pitch limits for warning (deg)
     * @return Status code indicating success or failure
     */
    StatusCode setProtectionMargins(double aoa_margin, double speed_margin, double pitch_margin);

    /**
     * @brief Configure hysteresis per DR-FEP-02
     * @param config Hysteresis configuration
     * @return Status code indicating success or failure
     */
    StatusCode setHysteresisConfig(const PitchHysteresisConfig& config);

    /**
     * @brief Get current hysteresis configuration
     * @return Current hysteresis configuration
     */
    PitchHysteresisConfig getHysteresisConfig() const;

    /**
     * @brief Set protection priority for a specific type
     * @param type Protection type
     * @param priority Priority level (1 = highest)
     */
    void setProtectionPriority(PitchProtectionType type, int priority);

    /**
     * @brief Get protection priority for a specific type
     * @param type Protection type
     * @return Priority level
     */
    int getProtectionPriority(PitchProtectionType type) const;

    /**
     * @brief Enable or disable the coordinator
     * @param enabled true to enable, false to disable
     */
    void setEnabled(bool enabled);

    /**
     * @brief Check if coordinator is enabled
     * @return true if enabled
     */
    bool isEnabled() const;

    /**
     * @brief Enable or disable specific protection type coordination
     * @param type Protection type to configure
     * @param enabled true to enable coordination for this type
     */
    void setProtectionTypeEnabled(PitchProtectionType type, bool enabled);

    /**
     * @brief Check if specific protection type is enabled
     * @param type Protection type to check
     * @return true if enabled
     */
    bool isProtectionTypeEnabled(PitchProtectionType type) const;

    /**
     * @brief Get performance metrics for certification
     * @return Performance metrics structure
     */
    PerformanceMetrics getMetrics() const;

    /**
     * @brief Get coordination history
     * @return Deque of coordination results
     */
    const std::deque<PitchCoordinationResult>& getCoordinationHistory() const;

    /**
     * @brief Get coordination event history for certification
     * @return Vector of coordination events
     */
    const std::vector<PitchCoordinationEvent>& getEventHistory() const;

    /**
     * @brief Generate DO-178C certification report
     * @param filepath Path for the report file
     * @return true if report was generated successfully
     */
    bool generateCertificationReport(const std::string& filepath) const;

    /**
     * @brief Generate certification report as string
     * @return Certification report string
     */
    std::string generateCertificationReportString() const;

    /**
     * @brief Register callback for coordination status changes
     * @param callback Function to call on status change
     */
    void registerStatusCallback(std::function<void(const CoordinatorStatus&)> callback);

    /**
     * @brief Check if timing requirements are being met (200ms per PR-FEP-01)
     * @return true if compliant
     */
    bool isTimingCompliant() const;

    /**
     * @brief Get timing compliance statistics
     * @return Pair of (violations, total_updates)
     */
    std::pair<size_t, size_t> getTimingComplianceStats() const;

    /**
     * @brief Reset coordination state and history
     */
    void reset();

private:
    /**
     * @brief Initialize default protection priorities
     */
    void initializeProtectionPriorities();

    bool isProtectionTypeEnabledUnlocked(PitchProtectionType type) const;
    int getProtectionPriorityUnlocked(PitchProtectionType type) const;

    /**
     * @brief Identify all active protections affecting pitch
     * @param state Current aircraft state
     * @param protection_states External protection states
     * @return Vector of active protections
     */
    std::vector<ActivePitchProtection> identifyActiveProtections(
        const AircraftState& state,
        const ProtectionStates& protection_states) const;

    /**
     * @brief Calculate pitch limits for each protection type
     * @param state Current aircraft state
     * @param protection_states External protection states
     * @return Map of protection type to pitch limit
     */
    std::map<PitchProtectionType, double> calculateProtectionLimits(
        const AircraftState& state,
        const ProtectionStates& protection_states) const;

    /**
     * @brief Apply coordination logic to determine final pitch limit
     * @param requested_command Original pitch command
     * @param protection_limits Limits from each protection
     * @param active_protections Currently active protections
     * @return Coordinated pitch limit
     */
    double applyCoordinationLogic(
        double requested_command,
        const std::map<PitchProtectionType, double>& protection_limits,
        const std::vector<ActivePitchProtection>& active_protections) const;

    /**
     * @brief Detect conflicts between active protections
     * @param active_protections Currently active protections
     * @return Vector of detected conflicts
     */
    std::vector<PitchProtectionConflict> detectConflicts(
        const std::vector<ActivePitchProtection>& active_protections) const;

    /**
     * @brief Resolve detected conflicts
     * @param conflicts Detected conflicts
     * @param state Current aircraft state
     * @return Conflict resolution
     */
    PitchConflictResolution resolveConflicts(
        const std::vector<PitchProtectionConflict>& conflicts,
        const AircraftState& state) const;

    /**
     * @brief Calculate stall protection activation level
     * @param state Current aircraft state
     * @return Activation level 0.0 to 1.0
     */
    double calculateStallActivationLevel(const AircraftState& state) const;

    /**
     * @brief Calculate overspeed protection activation level
     * @param state Current aircraft state
     * @return Activation level 0.0 to 1.0
     */
    double calculateOverspeedActivationLevel(const AircraftState& state) const;

    /**
     * @brief Calculate load factor protection activation level
     * @param state Current aircraft state
     * @return Activation level 0.0 to 1.0
     */
    double calculateLoadFactorActivationLevel(const AircraftState& state) const;

    /**
     * @brief Calculate pitch attitude protection activation level
     * @param state Current aircraft state
     * @return Activation level 0.0 to 1.0
     */
    double calculatePitchAttitudeActivationLevel(const AircraftState& state) const;

    /**
     * @brief Calculate AoA protection activation level
     * @param state Current aircraft state
     * @return Activation level 0.0 to 1.0
     */
    double calculateAoAActivationLevel(const AircraftState& state) const;

    /**
     * @brief Calculate pitch limit for stall avoidance
     * @param state Current aircraft state
     * @param aoa_margin AoA margin to stall
     * @return Pitch rate limit (deg/sec)
     */
    double calculateStallPitchLimit(const AircraftState& state, double aoa_margin) const;

    /**
     * @brief Calculate pitch limit for overspeed prevention
     * @param state Current aircraft state
     * @param speed_margin Speed margin to VMO
     * @return Pitch rate limit (deg/sec)
     */
    double calculateOverspeedPitchLimit(const AircraftState& state, double speed_margin) const;

    /**
     * @brief Calculate pitch limit for load factor protection
     * @param state Current aircraft state
     * @param g_margin G margin to limit
     * @return Pitch rate limit (deg/sec)
     */
    double calculateLoadFactorPitchLimit(const AircraftState& state, double g_margin) const;

    /**
     * @brief Apply hysteresis to protection decision
     * @param raw_limit Raw computed limit
     * @param is_activation true if checking for activation
     * @return Limit with hysteresis applied
     */
    double applyHysteresis(double raw_limit, bool is_activation) const;

    /**
     * @brief Apply smooth transition to prevent abrupt changes
     * @param new_limit New computed limit
     * @return Smoothed limit
     */
    double applySmoothTransition(double new_limit);

    /**
     * @brief Calculate coordination effectiveness
     * @param original Original command
     * @param coordinated Coordinated command
     * @param active_count Number of active protections
     * @return Effectiveness 0.0 to 1.0
     */
    double calculateEffectiveness(double original, double coordinated, size_t active_count) const;

    /**
     * @brief Update protection timer
     * @param dt Time delta
     */
    void updateProtectionTimer(double dt);

    /**
     * @brief Log coordination event for certification per DR-FEP-03
     * @param event Event to log
     */
    void logCoordinationEvent(const PitchCoordinationEvent& event);

    /**
     * @brief Validate timing requirements against 200ms threshold
     * @param start_time Start time of coordination cycle
     * @return true if timing met
     */
    bool validateTimingRequirements(std::chrono::steady_clock::time_point start_time) const;

    /**
     * @brief Add result to coordination history
     * @param result Coordination result to add
     */
    void addToHistory(const PitchCoordinationResult& result);

    /**
     * @brief Notify registered callbacks of status change
     */
    void notifyStatusChange();

    /**
     * @brief Convert protection type to string
     * @param type Protection type
     * @return String representation
     */
    std::string protectionTypeToString(PitchProtectionType type) const;

    /**
     * @brief Get current timestamp string for logging
     * @return ISO 8601 formatted timestamp
     */
    std::string getCurrentTimestamp() const;

    // Configuration
    const AircraftConfiguration& aircraft_config_;
    FlightEnvelopeProtection* fep_;
    PitchAuthorityReserveEnforcer* pitch_enforcer_;
    double max_pitch_up_deg_;
    double max_pitch_down_deg_;
    double max_pitch_rate_deg_sec_;
    double aoa_margin_deg_;
    double speed_margin_knots_;
    double pitch_margin_deg_;
    std::map<PitchProtectionType, int> protection_priorities_;
    std::map<PitchProtectionType, bool> protection_type_enabled_;
    PitchHysteresisConfig hysteresis_config_;

    // State
    std::atomic<bool> enabled_;
    std::atomic<bool> coordination_active_;
    CoordinatorStatus current_status_;
    double current_coordinated_limit_;
    std::chrono::steady_clock::time_point coordination_start_time_;
    double time_in_coordination_;
    std::chrono::steady_clock::time_point last_update_time_;
    AircraftState last_state_;

    // Hysteresis state
    bool hysteresis_active_;
    std::chrono::steady_clock::time_point hysteresis_start_time_;

    // History and logging
    std::deque<PitchCoordinationResult> coordination_history_;
    std::vector<PitchCoordinationEvent> event_history_;
    static constexpr size_t MAX_HISTORY_SIZE = 1000;
    static constexpr size_t MAX_EVENT_HISTORY_SIZE = 500;

    // Metrics
    std::atomic<size_t> total_coordination_cycles_;
    std::atomic<size_t> total_protections_activated_;
    std::atomic<size_t> stall_protection_activations_;
    std::atomic<size_t> overspeed_protection_activations_;
    std::atomic<size_t> load_factor_protection_activations_;
    std::atomic<size_t> pitch_attitude_activations_;
    std::atomic<size_t> conflicts_detected_;
    std::atomic<size_t> conflicts_resolved_;
    std::atomic<size_t> timing_violations_;
    std::atomic<size_t> total_updates_;
    double total_response_time_ms_;
    double max_response_time_ms_;
    double total_effectiveness_;

    // Callbacks
    std::vector<std::function<void(const CoordinatorStatus&)>> status_callbacks_;

    // DO-178C timing requirement: 200ms max intervention time per PR-FEP-01
    static constexpr int64_t MAX_RESPONSE_TIME_MS = 200;

    // Smooth transition rate limiting
    static constexpr double MAX_LIMIT_CHANGE_RATE = 10.0;  // deg/sec per second

    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // FEP_PITCH_COORDINATOR_H
