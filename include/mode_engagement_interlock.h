#ifndef MODE_ENGAGEMENT_INTERLOCK_H
#define MODE_ENGAGEMENT_INTERLOCK_H

#include "ap_types.h"
#include "autopilot_mode_conflict_detector.h"
#include "certification.h"
#include <chrono>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_set>
#include <vector>

namespace ap {

/**
 * @brief Interlock status indicating why engagement was blocked
 */
enum class InterlockStatus : uint8_t {
    CLEARED,                        // All interlocks cleared, engagement permitted
    BLOCKED_MODE_CONFLICT,          // Conflicting mode already active
    BLOCKED_FLIGHT_PHASE,           // Mode not valid for current flight phase
    BLOCKED_AIRCRAFT_STATE,         // Aircraft state outside engagement envelope
    BLOCKED_SENSOR_INVALID,         // Required sensor data invalid or unavailable
    BLOCKED_SYSTEM_FAULT,           // System fault prevents engagement
    BLOCKED_CONFIGURATION,          // Aircraft configuration incompatible with mode
    BLOCKED_PILOT_OVERRIDE,         // Pilot override currently active
    BLOCKED_PRECONDITION_FAILED,    // Mode specific precondition not met
    BLOCKED_TIMING_WINDOW,          // Within minimum mode change window
    BLOCKED_DANGEROUS_COMBINATION   // Dangerous mode combination detected
};

/**
 * @brief Precondition type for mode engagement
 */
enum class PreconditionType : uint8_t {
    ALTITUDE_MINIMUM,               // Minimum altitude required
    ALTITUDE_MAXIMUM,               // Maximum altitude allowed
    AIRSPEED_MINIMUM,               // Minimum airspeed required
    AIRSPEED_MAXIMUM,               // Maximum airspeed allowed
    BANK_ANGLE_MAXIMUM,             // Maximum bank angle for engagement
    PITCH_ANGLE_RANGE,              // Pitch angle within range
    VERTICAL_SPEED_RANGE,           // Vertical speed within range
    GEAR_POSITION,                  // Landing gear in required position
    FLAP_POSITION,                  // Flaps in required position range
    SENSOR_VALIDITY,                // Specific sensors must be valid
    NAVIGATION_SOURCE,              // Navigation source availability
    APPROACH_CAPTURE,               // Approach guidance signal captured
    LOCALIZER_CAPTURE,              // Localizer signal captured
    GLIDESLOPE_CAPTURE,             // Glideslope signal captured
    RADIO_ALTITUDE_VALID,           // Radio altimeter valid above threshold
    ENGINE_STATUS,                  // Engine operating status
    FLIGHT_PHASE_REQUIRED,          // Required flight phase
    NO_ACTIVE_PROTECTION            // No envelope protection active
};

/**
 * @brief Single precondition definition for mode engagement
 */
struct ModePrecondition {
    PreconditionType type;
    double min_value;                           // Minimum threshold (if applicable)
    double max_value;                           // Maximum threshold (if applicable)
    bool required;                              // True if precondition is mandatory
    std::string description;                    // Human readable description
    std::function<bool(const AircraftState&)> custom_validator;  // Custom validation function
};

/**
 * @brief Complete engagement interlock result
 */
struct InterlockResult {
    InterlockStatus status;
    bool engagement_permitted;
    AutopilotMode requested_mode;
    AutopilotMode current_mode;
    FlightPhase current_phase;
    std::vector<std::string> blocking_reasons;
    std::vector<ModePrecondition> failed_preconditions;
    ConflictDetectionResult conflict_result;
    std::chrono::steady_clock::time_point evaluation_time;
    uint64_t sequence_number;

    InterlockResult()
        : status(InterlockStatus::CLEARED)
        , engagement_permitted(true)
        , requested_mode(AutopilotMode::NONE)
        , current_mode(AutopilotMode::NONE)
        , current_phase(FlightPhase::TAXI)
        , evaluation_time(std::chrono::steady_clock::now())
        , sequence_number(0) {}
};

/**
 * @brief Dangerous mode combination definition
 *
 * Defines combinations of modes that must never be engaged together
 * regardless of aircraft state. These are hard interlocks that
 * cannot be overridden.
 */
struct DangerousCombination {
    AutopilotMode mode_a;
    AutopilotMode mode_b;
    ConflictSeverity severity;
    std::string hazard_description;
    bool is_bidirectional;                      // True if A+B and B+A are both prohibited
};

/**
 * @brief Statistics for interlock system performance tracking
 */
struct InterlockStatistics {
    uint64_t total_evaluations;
    uint64_t engagements_permitted;
    uint64_t engagements_blocked;
    uint64_t mode_conflict_blocks;
    uint64_t flight_phase_blocks;
    uint64_t aircraft_state_blocks;
    uint64_t sensor_validity_blocks;
    uint64_t precondition_failures;
    uint64_t dangerous_combination_blocks;
    std::chrono::steady_clock::time_point first_evaluation_time;
    std::chrono::steady_clock::time_point last_evaluation_time;
    double average_evaluation_time_us;
    double max_evaluation_time_us;
};

/**
 * @brief Mode Engagement Interlock System
 *
 * Implements SR-AFDM-06: Mode engagement interlocks that prevent dangerous
 * mode combinations at the engagement level BEFORE any engagement attempt
 * rather than just detecting conflicts after the fact.
 *
 * This system provides:
 * 1. Hard interlocks for dangerous mode combinations that cannot be overridden
 * 2. Precondition validation for each mode based on aircraft state
 * 3. Flight phase compatibility checking
 * 4. Sensor validity requirements
 * 5. Configuration requirements (gear, flaps, etc.)
 *
 * All interlock checks are performed atomically before any mode transition
 * logic executes, ensuring fail safe operation.
 *
 * @requirement SR-AFDM-06 Mode engagement interlocks
 * @requirement SR-AFDM-03 Prevent simultaneous engagement of conflicting modes
 * @requirement FR-AFDM-05 No abrupt or contradictory control commands
 *
 * DAL: A (incorrect interlock logic could permit dangerous mode combinations)
 */
class ModeEngagementInterlock {
public:
    /**
     * @brief Callback type for interlock violation notifications
     */
    using InterlockViolationCallback = std::function<void(const InterlockResult&)>;

    /**
     * @brief Constructor
     */
    ModeEngagementInterlock();

    ~ModeEngagementInterlock() = default;

    /**
     * @brief Initialize the interlock system
     *
     * Populates all dangerous combinations, mode preconditions, and
     * flight phase restrictions. Must be called before any evaluations.
     *
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Evaluate all interlocks for a mode engagement request
     *
     * This is the primary entry point for interlock checking. It evaluates
     * ALL interlocks atomically and returns a complete result indicating
     * whether engagement is permitted and why.
     *
     * This method MUST be called before any mode engagement attempt.
     *
     * @param requested_mode Mode being requested for engagement
     * @param current_mode Currently active autopilot mode
     * @param current_phase Current flight phase
     * @param aircraft_state Current aircraft state
     * @param pilot_override_active True if pilot override is currently active
     * @return InterlockResult with complete evaluation status
     *
     * @requirement SR-AFDM-06 Explicit interlocks preventing dangerous combinations
     */
    InterlockResult evaluateEngagementInterlocks(
        AutopilotMode requested_mode,
        AutopilotMode current_mode,
        FlightPhase current_phase,
        const AircraftState& aircraft_state,
        bool pilot_override_active = false);

    /**
     * @brief Check if a specific mode combination is dangerous
     *
     * @param mode_a First mode
     * @param mode_b Second mode
     * @return True if combination is dangerous and prohibited
     */
    bool isDangerousCombination(AutopilotMode mode_a, AutopilotMode mode_b) const;

    /**
     * @brief Get preconditions for a specific mode
     *
     * @param mode Mode to get preconditions for
     * @return Vector of preconditions, empty if mode has none
     */
    std::vector<ModePrecondition> getModePreconditions(AutopilotMode mode) const;

    /**
     * @brief Check if mode is valid for flight phase
     *
     * @param mode Mode to check
     * @param phase Flight phase to check against
     * @return True if mode is valid for phase
     */
    bool isModeValidForPhase(AutopilotMode mode, FlightPhase phase) const;

    /**
     * @brief Register callback for interlock violation notifications
     *
     * @param callback Function to call when interlock blocks engagement
     */
    void registerViolationCallback(InterlockViolationCallback callback);

    /**
     * @brief Add custom dangerous combination definition
     *
     * @param combination Dangerous combination to add
     * @return StatusCode indicating success or failure
     */
    StatusCode addDangerousCombination(const DangerousCombination& combination);

    /**
     * @brief Add custom mode precondition
     *
     * @param mode Mode to add precondition for
     * @param precondition Precondition to add
     * @return StatusCode indicating success or failure
     */
    StatusCode addModePrecondition(AutopilotMode mode, const ModePrecondition& precondition);

    /**
     * @brief Set allowed modes for a flight phase
     *
     * @param phase Flight phase
     * @param allowed_modes Set of modes allowed in this phase
     * @return StatusCode indicating success or failure
     */
    StatusCode setPhaseAllowedModes(FlightPhase phase,
                                     const std::unordered_set<AutopilotMode>& allowed_modes);

    /**
     * @brief Get interlock system statistics
     *
     * @return Current statistics for certification reporting
     */
    InterlockStatistics getStatistics() const;

    /**
     * @brief Reset statistics counters
     */
    void resetStatistics();

    /**
     * @brief Generate DO-178C compliance report
     *
     * @return Formatted compliance report string
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Check if interlock system is initialized
     *
     * @return True if system is ready for use
     */
    bool isInitialized() const { return initialized_; }

    /**
     * @brief Set the conflict detector for mode conflict checking
     *
     * @param detector Pointer to conflict detector
     */
    void setConflictDetector(AutopilotModeConflictDetector* detector);

    /**
     * @brief Enable or disable detailed logging
     *
     * @param enabled True to enable logging
     */
    void setLoggingEnabled(bool enabled) { logging_enabled_ = enabled; }

    /**
     * @brief Get detailed evaluation log for certification
     *
     * @param max_entries Maximum entries to return
     * @return Vector of evaluation log strings
     */
    std::vector<std::string> getEvaluationLog(size_t max_entries = 100) const;

private:
    /**
     * @brief Initialize dangerous mode combinations
     */
    void initializeDangerousCombinations();

    /**
     * @brief Initialize mode preconditions for each autopilot mode
     */
    void initializeModePreconditions();

    /**
     * @brief Initialize flight phase restrictions
     */
    void initializeFlightPhaseRestrictions();

    /**
     * @brief Check all dangerous combinations
     *
     * @param requested_mode Mode being requested
     * @param current_mode Currently active mode
     * @return True if dangerous combination detected
     */
    bool checkDangerousCombinations(AutopilotMode requested_mode, AutopilotMode current_mode);

    /**
     * @brief Validate all preconditions for a mode
     *
     * @param mode Mode to validate
     * @param state Current aircraft state
     * @param failed_preconditions Output vector of failed preconditions
     * @return True if all mandatory preconditions pass
     */
    bool validateModePreconditions(AutopilotMode mode,
                                    const AircraftState& state,
                                    std::vector<ModePrecondition>& failed_preconditions);

    /**
     * @brief Validate single precondition
     *
     * @param precondition Precondition to validate
     * @param state Current aircraft state
     * @return True if precondition passes
     */
    bool validateSinglePrecondition(const ModePrecondition& precondition,
                                     const AircraftState& state);

    /**
     * @brief Notify registered callbacks of interlock violation
     *
     * @param result Interlock evaluation result
     */
    void notifyViolationCallbacks(const InterlockResult& result);

    /**
     * @brief Log interlock evaluation for certification
     *
     * @param result Evaluation result to log
     */
    void logEvaluation(const InterlockResult& result);

    /**
     * @brief Create unique key for mode pair lookup
     */
    uint32_t createCombinationKey(AutopilotMode mode_a, AutopilotMode mode_b) const;

    // Dangerous mode combinations storage
    std::map<uint32_t, DangerousCombination> dangerous_combinations_;

    // Mode preconditions storage (mode -> preconditions)
    std::map<AutopilotMode, std::vector<ModePrecondition>> mode_preconditions_;

    // Flight phase mode restrictions
    std::map<FlightPhase, std::unordered_set<AutopilotMode>> phase_allowed_modes_;
    std::map<FlightPhase, std::unordered_set<AutopilotMode>> phase_prohibited_modes_;

    // External conflict detector reference
    AutopilotModeConflictDetector* conflict_detector_;

    // Registered violation callbacks
    std::vector<InterlockViolationCallback> violation_callbacks_;

    // Statistics tracking
    mutable std::mutex stats_mutex_;
    InterlockStatistics statistics_;
    uint64_t evaluation_sequence_counter_;

    // Evaluation logging
    mutable std::mutex log_mutex_;
    std::vector<std::string> evaluation_log_;
    static constexpr size_t MAX_LOG_ENTRIES = 1000;
    bool logging_enabled_;

    // Initialization state
    bool initialized_;

    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

// DO-178C requirement traceability annotations for SR-AFDM-02
AP_REQUIREMENT_TRACE("SR-AFDM-02", "Mode engagement interlocks prevent unauthorized interference from conflicting modes through explicit dangerous combination blocking and flight phase restrictions");

#endif // MODE_ENGAGEMENT_INTERLOCK_H
