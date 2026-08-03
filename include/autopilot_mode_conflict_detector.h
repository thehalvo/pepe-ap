#ifndef AUTOPILOT_MODE_CONFLICT_DETECTOR_H
#define AUTOPILOT_MODE_CONFLICT_DETECTOR_H

#include "ap_types.h"
#include "mode_specific_control_laws.h"
#include <chrono>
#include <functional>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace ap {

/**
 * @brief Conflict severity levels for mode incompatibilities
 *
 * Used to categorize the safety impact of attempting to engage
 * conflicting autopilot modes simultaneously.
 */
enum class ConflictSeverity : uint8_t {
    CRITICAL = 0,   // Could cause loss of aircraft control
    HAZARDOUS = 1,  // Could cause significant handling difficulties
    MAJOR = 2,      // Could cause pilot workload increase
    MINOR = 3,      // Operational inconvenience only
    NONE = 4        // No conflict
};

/**
 * @brief Conflict type classification
 *
 * Categorizes the nature of the conflict between modes to support
 * appropriate resolution strategies.
 */
enum class ConflictType : uint8_t {
    VERTICAL_AXIS_CONFLICT,     // Both modes control pitch/altitude
    LATERAL_AXIS_CONFLICT,      // Both modes control roll/heading
    SPEED_AXIS_CONFLICT,        // Both modes control throttle/speed
    GUIDANCE_SOURCE_CONFLICT,   // Conflicting navigation guidance sources
    FLIGHT_PHASE_CONFLICT,      // Mode incompatible with current flight phase
    CONTROL_AUTHORITY_CONFLICT, // Modes compete for same control surfaces
    LOGICAL_CONFLICT,           // Modes are logically contradictory (e.g. CLIMB and DESCENT)
    NONE                        // No conflict detected
};

/**
 * @brief Mode conflict definition structure
 *
 * Defines a pair of modes that cannot be engaged simultaneously
 * along with associated conflict metadata.
 */
struct ModeConflictDefinition {
    AutopilotMode mode_a;
    AutopilotMode mode_b;
    ConflictType conflict_type;
    ConflictSeverity severity;
    std::string reason;
    bool bidirectional;  // True if conflict applies regardless of order
};

/**
 * @brief Vertical mode conflict definition for advanced mode system
 */
struct VerticalModeConflict {
    VerticalMode mode_a;
    VerticalMode mode_b;
    ConflictType conflict_type;
    ConflictSeverity severity;
    std::string reason;
};

/**
 * @brief Lateral mode conflict definition for advanced mode system
 */
struct LateralModeConflict {
    LateralMode mode_a;
    LateralMode mode_b;
    ConflictType conflict_type;
    ConflictSeverity severity;
    std::string reason;
};

/**
 * @brief Conflict detection result containing all relevant information
 */
struct ConflictDetectionResult {
    bool conflict_detected;
    ConflictType conflict_type;
    ConflictSeverity severity;
    AutopilotMode conflicting_mode_a;
    AutopilotMode conflicting_mode_b;
    std::string conflict_reason;
    std::string recommended_action;
    std::chrono::steady_clock::time_point detection_timestamp;
    uint64_t detection_sequence_number;

    ConflictDetectionResult()
        : conflict_detected(false)
        , conflict_type(ConflictType::NONE)
        , severity(ConflictSeverity::NONE)
        , conflicting_mode_a(AutopilotMode::NONE)
        , conflicting_mode_b(AutopilotMode::NONE)
        , detection_timestamp(std::chrono::steady_clock::now())
        , detection_sequence_number(0) {}
};

/**
 * @brief Extended conflict result for multi mode scenarios
 */
struct MultiModeConflictResult {
    bool any_conflict_detected;
    std::vector<ConflictDetectionResult> conflicts;
    ConflictSeverity worst_severity;
    std::chrono::steady_clock::time_point analysis_timestamp;
    std::chrono::microseconds analysis_duration;
    uint32_t total_modes_checked;
    uint32_t total_conflicts_found;
};

/**
 * @brief Conflict resolution recommendation
 */
struct ConflictResolution {
    AutopilotMode mode_to_disengage;
    AutopilotMode mode_to_engage;
    std::string rationale;
    bool requires_pilot_action;
    bool automatic_resolution_possible;
};

/**
 * @brief Autopilot Mode Conflict Detector
 *
 * Implements active conflict detection to prevent simultaneous engagement
 * of incompatible autopilot modes per SR-AFDM-03. This class provides:
 *
 * 1. Definition of all mode conflicts based on control axis, guidance source,
 *    and logical compatibility
 * 2. Real time conflict checking when mode engagement is requested
 * 3. Conflict severity assessment for prioritized alerting
 * 4. Resolution recommendations when conflicts are detected
 *
 * @requirement SR-AFDM-03 Prevent simultaneous engagement of conflicting autopilot modes
 * @requirement DR-AFDM-01 State machine architecture for mode management
 *
 * DAL: B (hazardous failure condition if conflict detection fails)
 */
class AutopilotModeConflictDetector {
public:
    /**
     * @brief Callback type for conflict detection notifications
     */
    using ConflictCallback = std::function<void(const ConflictDetectionResult&)>;

    /**
     * @brief Construct conflict detector and initialize conflict definitions
     */
    AutopilotModeConflictDetector();

    ~AutopilotModeConflictDetector() = default;

    /**
     * @brief Initialize the conflict detector
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Check if a requested mode conflicts with the currently active mode
     *
     * This is the primary method for real time conflict prevention. It should
     * be called before any mode engagement is executed.
     *
     * @param requested_mode The mode being requested for engagement
     * @param current_mode The currently active autopilot mode
     * @return ConflictDetectionResult containing conflict status and details
     *
     * @requirement SR-AFDM-03 Prevent simultaneous engagement of conflicting modes
     */
    ConflictDetectionResult checkModeConflict(
        AutopilotMode requested_mode,
        AutopilotMode current_mode
    );

    /**
     * @brief Check if a requested mode conflicts with any active modes
     *
     * Supports scenarios where multiple modes may be active simultaneously
     * (e.g., separate lateral and vertical modes).
     *
     * @param requested_mode The mode being requested for engagement
     * @param active_modes Set of currently active modes
     * @return MultiModeConflictResult containing all detected conflicts
     */
    MultiModeConflictResult checkModeConflictMulti(
        AutopilotMode requested_mode,
        const std::unordered_set<AutopilotMode>& active_modes
    );

    /**
     * @brief Check vertical mode conflict for advanced mode system
     *
     * @param requested_mode The vertical mode being requested
     * @param current_mode The currently active vertical mode
     * @return ConflictDetectionResult for vertical axis
     */
    ConflictDetectionResult checkVerticalModeConflict(
        VerticalMode requested_mode,
        VerticalMode current_mode
    );

    /**
     * @brief Check lateral mode conflict for advanced mode system
     *
     * @param requested_mode The lateral mode being requested
     * @param current_mode The currently active lateral mode
     * @return ConflictDetectionResult for lateral axis
     */
    ConflictDetectionResult checkLateralModeConflict(
        LateralMode requested_mode,
        LateralMode current_mode
    );

    /**
     * @brief Check combined vertical and lateral mode compatibility
     *
     * Some mode combinations across axes may be incompatible (e.g., certain
     * approach modes require specific lateral guidance).
     *
     * @param vertical_mode Vertical mode to check
     * @param lateral_mode Lateral mode to check
     * @return ConflictDetectionResult for cross axis compatibility
     */
    ConflictDetectionResult checkCrossAxisConflict(
        VerticalMode vertical_mode,
        LateralMode lateral_mode
    );

    /**
     * @brief Check if mode engagement is valid for current flight phase
     *
     * @param requested_mode The mode being requested
     * @param current_phase Current flight phase
     * @return ConflictDetectionResult with flight phase compatibility status
     */
    ConflictDetectionResult checkFlightPhaseConflict(
        AutopilotMode requested_mode,
        FlightPhase current_phase
    );

    /**
     * @brief Get recommended resolution for a detected conflict
     *
     * @param conflict The detected conflict to resolve
     * @return ConflictResolution recommendation
     */
    ConflictResolution getConflictResolution(const ConflictDetectionResult& conflict);

    /**
     * @brief Register callback for conflict detection events
     *
     * @param callback Function to call when conflict is detected
     */
    void registerConflictCallback(ConflictCallback callback);

    /**
     * @brief Add custom mode conflict definition
     *
     * Allows extension of built in conflict rules for aircraft specific
     * requirements or certification testing.
     *
     * @param conflict The conflict definition to add
     * @return StatusCode indicating success or failure
     */
    StatusCode addConflictDefinition(const ModeConflictDefinition& conflict);

    /**
     * @brief Remove a conflict definition
     *
     * @param mode_a First mode in conflict pair
     * @param mode_b Second mode in conflict pair
     * @return StatusCode indicating success or failure
     */
    StatusCode removeConflictDefinition(AutopilotMode mode_a, AutopilotMode mode_b);

    /**
     * @brief Get all defined conflicts for a specific mode
     *
     * @param mode The mode to query
     * @return Vector of all conflicts involving this mode
     */
    std::vector<ModeConflictDefinition> getConflictsForMode(AutopilotMode mode) const;

    /**
     * @brief Generate DO-178C compliance report for conflict detection
     *
     * @return Formatted compliance report string
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Get conflict detection statistics
     *
     * @return Map of statistic names to values
     */
    std::unordered_map<std::string, double> getStatistics() const;

    /**
     * @brief Reset conflict detection statistics
     */
    void resetStatistics();

    /**
     * @brief Check if conflict detector is properly initialized
     *
     * @return True if ready for conflict detection
     */
    bool isInitialized() const { return initialized_; }

    /**
     * @brief Get total number of defined conflicts
     *
     * @return Number of conflict definitions
     */
    size_t getConflictDefinitionCount() const;

private:
    StatusCode addConflictDefinitionUnlocked(const ModeConflictDefinition& conflict);

    /**
     * @brief Initialize all standard autopilot mode conflicts
     */
    void initializeStandardConflicts();

    /**
     * @brief Initialize vertical axis conflicts
     */
    void initializeVerticalConflicts();

    /**
     * @brief Initialize lateral axis conflicts
     */
    void initializeLateralConflicts();

    /**
     * @brief Initialize cross axis conflicts
     */
    void initializeCrossAxisConflicts();

    /**
     * @brief Initialize flight phase restrictions
     */
    void initializeFlightPhaseRestrictions();

    /**
     * @brief Initialize guidance source conflicts
     */
    void initializeGuidanceSourceConflicts();

    /**
     * @brief Create unique key for mode pair lookup
     */
    uint32_t createConflictKey(AutopilotMode mode_a, AutopilotMode mode_b) const;

    /**
     * @brief Create unique key for vertical mode pair lookup
     */
    uint32_t createVerticalConflictKey(VerticalMode mode_a, VerticalMode mode_b) const;

    /**
     * @brief Create unique key for lateral mode pair lookup
     */
    uint32_t createLateralConflictKey(LateralMode mode_a, LateralMode mode_b) const;

    /**
     * @brief Log conflict detection event
     */
    void logConflictEvent(const ConflictDetectionResult& result);

    /**
     * @brief Notify registered callbacks of conflict
     */
    void notifyConflictCallbacks(const ConflictDetectionResult& result);

    /**
     * @brief Get severity string for logging
     */
    std::string severityToString(ConflictSeverity severity) const;

    /**
     * @brief Get conflict type string for logging
     */
    std::string conflictTypeToString(ConflictType type) const;

    // Conflict definition storage
    std::unordered_map<uint32_t, ModeConflictDefinition> autopilot_conflicts_;
    std::unordered_map<uint32_t, VerticalModeConflict> vertical_conflicts_;
    std::unordered_map<uint32_t, LateralModeConflict> lateral_conflicts_;

    // Flight phase mode restrictions
    std::unordered_map<FlightPhase, std::unordered_set<AutopilotMode>> phase_allowed_modes_;
    std::unordered_map<FlightPhase, std::unordered_set<AutopilotMode>> phase_prohibited_modes_;

    // Cross axis conflict definitions (vertical mode -> incompatible lateral modes)
    std::unordered_map<VerticalMode, std::unordered_set<LateralMode>> cross_axis_conflicts_;

    // Registered conflict callbacks
    std::vector<ConflictCallback> conflict_callbacks_;

    // Statistics
    mutable std::mutex stats_mutex_;
    uint64_t total_checks_performed_;
    uint64_t total_conflicts_detected_;
    uint64_t conflicts_by_severity_[5]; // Indexed by ConflictSeverity
    std::chrono::steady_clock::time_point last_conflict_time_;
    uint64_t detection_sequence_counter_;

    // State
    bool initialized_;
    mutable std::mutex mutex_;
};

/**
 * @brief Convert autopilot mode to string for logging
 */
std::string autopilotModeToString(AutopilotMode mode);

/**
 * @brief Convert vertical mode to string for logging
 */
std::string verticalModeToString(VerticalMode mode);

/**
 * @brief Convert lateral mode to string for logging
 */
std::string lateralModeToString(LateralMode mode);

/**
 * @brief Convert flight phase to string for logging
 */
std::string flightPhaseToString(FlightPhase phase);

} // namespace ap

#endif // AUTOPILOT_MODE_CONFLICT_DETECTOR_H
