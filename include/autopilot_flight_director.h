#ifndef AUTOPILOT_FLIGHT_DIRECTOR_H
#define AUTOPILOT_FLIGHT_DIRECTOR_H

#include "ap_types.h"
#include "annunciation_delivery.h"
#include "approach_capture_monitor.h"
#include "pilot_input_sample.h"
#include "aircraft_configuration.h"
#include "go_around_guidance.h"
#include "pilot_override_manager.h"
#include "mode_reversion_manager.h"
#include "fms_autopilot_integration.h"
#include "autopilot_mode_conflict_detector.h"
#include "afdm_sensor_input_validator.h"
#include "mode_engagement_interlock.h"
#include "flight_phase_state_machine.h"
#include "aural_alert_system.h"
#include "mode_status_integrity_validator.h"
#include "afdm_fcc_command_interface.h"
#include <atomic>
#include <array>
#include <deque>
#include <chrono>
#include <cstddef>
#include <exception>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <cstdint>
#include <functional>
#include <thread>
#include <condition_variable>
#include <queue>
#include <algorithm>
#include <optional>
#include <limits>
#include <utility>

namespace ap {

// Forward declarations
class ModeTransitionHandler;
class ModeAnnunciationManager;
class AuralAlertSystem;
class FlightControlComputer;
class FlightDataRecorderInterface;
class CoupledGoAroundSystem;
class AuralAlertTimingValidator;
class WarningSystem;
class VNAVPathFollowing;
class VNAVAutopilotIntegration;
class SmoothControlLawHandoverValidator;
class AFD_ARINC653_PartitionAdapter;
enum class AFDPartitionType : uint32_t;
class WindshearEscapeGuidance;
class CertificationTestModeManager;
enum class CertificationTestType : uint8_t;
struct CertificationTestResult;
struct AttitudeDeviationData;
struct HandoverValidationMetrics;
struct HandoverValidationConfig;

/**
 * @brief DO-178C Partition Criticality Levels for logical partitioning
 */
enum class PartitionCriticality : uint8_t {
    DAL_A = 0,      // Catastrophic failure condition - highest criticality
    DAL_B = 1,      // Hazardous failure condition
    DAL_C = 2,      // Major failure condition
    DAL_D = 3,      // Minor failure condition
    DAL_E = 4       // No safety effect - lowest criticality
};

/**
 * @brief Function isolation levels for unauthorized interference prevention
 */
enum class FunctionIsolationLevel : uint8_t {
    FLIGHT_CRITICAL = 0,        // Flight-critical functions (mode transitions, control laws)
    SAFETY_CRITICAL = 1,        // Safety-critical functions (envelope protection, stall protection)
    MISSION_CRITICAL = 2,       // Mission-critical functions (navigation, guidance)
    OPERATIONAL = 3,            // Operational functions (annunciation, monitoring)
    ANCILLARY = 4              // Ancillary functions (diagnostics, maintenance)
};

/**
 * @brief Partition access privilege levels per DO-178C Section 3.3
 */
enum class PartitionPrivilege : uint8_t {
    CRITICAL_CONTROL = 0,     // Full access to flight-critical functions
    SAFETY_MONITOR = 1,       // Read-only access to safety-critical data
    SYSTEM_MONITOR = 2,       // Access to system status data only
    USER_INTERFACE = 3,       // Display and annunciation access only
    RESTRICTED = 4            // No access to safety-critical functions
};

/**
 * @brief Authorization token for function access control
 */
struct FunctionAuthorizationToken {
    uint32_t function_id;
    FunctionIsolationLevel required_isolation_level;
    PartitionPrivilege required_privilege;
    std::chrono::steady_clock::time_point issued_time;
    std::chrono::steady_clock::time_point expiration_time;
    uint64_t sequence_number;
    uint32_t issuer_partition_id;
    bool is_valid;
    std::string authorization_reason;
    uint32_t integrity_checksum;
};

/**
 * @brief Function call authorization request
 */
struct FunctionAuthorizationRequest {
    uint32_t requesting_partition_id;
    uint32_t target_function_id;
    FunctionIsolationLevel target_isolation_level;
    std::string justification;
    std::chrono::steady_clock::time_point request_time;
    uint32_t request_sequence;
    bool emergency_override;        // For go-around and emergency functions
};

/**
 * @brief Interference detection metrics and violation tracking
 */
struct InterferenceDetectionMetrics {
    uint32_t unauthorized_access_attempts;
    uint32_t privilege_escalation_attempts;
    uint32_t timing_violations;
    uint32_t resource_boundary_violations;
    uint32_t mode_transition_interferences;
    uint32_t memory_access_violations;
    std::chrono::steady_clock::time_point last_violation_time;
    std::vector<std::string> violation_log;
    double violation_rate_per_hour;
};

/**
 * @brief Memory protection regions for partition isolation
 */
struct MemoryRegion {
    void* base_address;
    size_t size;
    PartitionPrivilege required_privilege;
    bool read_only;
    bool executable;
    std::chrono::steady_clock::time_point last_access_time;
    uint32_t access_count;
};

/**
 * @brief Partition resource allocation and limits
 */
struct PartitionResourceLimits {
    size_t max_memory_bytes;           // Maximum memory allocation
    uint32_t max_cpu_time_us;          // Maximum CPU time per cycle (microseconds)
    uint32_t max_io_operations;        // Maximum I/O operations per cycle
    std::chrono::milliseconds max_execution_time; // Maximum execution time per function call
    uint32_t max_queue_depth;          // Maximum inter-partition message queue depth
};

/**
 * @brief Partition execution context for tracking and isolation
 */
struct PartitionContext {
    uint32_t partition_id;
    PartitionCriticality criticality;
    PartitionPrivilege current_privilege;
    PartitionResourceLimits resource_limits;
    std::thread::id execution_thread_id;
    std::chrono::steady_clock::time_point start_time;
    std::chrono::steady_clock::time_point last_execution_time;
    std::chrono::steady_clock::duration last_execution_duration{};
    uint64_t total_execution_cycles;
    uint64_t total_cpu_time_us;
    bool is_healthy;
    bool resource_violation;
    std::string violation_reason;
};

/**
 * @brief Inter-partition communication message with validation
 */
struct InterPartitionMessage {
    uint32_t source_partition_id;
    uint32_t dest_partition_id;
    PartitionCriticality required_criticality;
    uint32_t message_type;
    std::vector<uint8_t> payload;
    std::chrono::steady_clock::time_point timestamp;
    uint32_t sequence_number;
    bool integrity_verified;
    uint32_t checksum;
};

/**
 * @brief Partition health monitoring data
 */
struct PartitionHealthStatus {
    uint32_t partition_id;
    bool is_responsive;
    bool memory_in_bounds;
    bool memory_usage_measured{false};
    bool cpu_time_compliant;
    bool io_rate_compliant;
    bool io_rate_measured{false};
    std::chrono::milliseconds last_response_time;
    double cpu_utilization_percent;
    size_t current_memory_usage;
    uint32_t error_count;
    std::chrono::steady_clock::time_point last_health_check;
    std::vector<std::string> active_violations;
};

/**
 * @brief Flight phase transition struct defining valid transitions between phases
 */
struct FlightPhaseTransition {
    FlightPhase from_phase;
    FlightPhase to_phase;
    bool is_valid;
    bool requires_pilot_action;
    std::string condition_description;
    double min_altitude;        // Minimum altitude for transition (feet)
    double max_altitude;        // Maximum altitude for transition (feet)
    double min_airspeed;        // Minimum airspeed for transition (knots)
    double max_airspeed;        // Maximum airspeed for transition (knots)
};

/**
 * @brief Mode transition struct defining a valid transition between modes
 */
struct ModeTransition {
    AutopilotMode from_mode;
    AutopilotMode to_mode;
    bool is_valid;
    std::string condition_description;
    FlightPhase valid_phase;    // Flight phase where this transition is valid
};

/**
 * @brief Current autopilot state for MCP and display coordination
 */
struct AutopilotState {
    AutopilotMode current_mode = AutopilotMode::NONE;
    AutopilotMode vertical_mode = AutopilotMode::NONE;
    AutopilotMode lateral_mode = AutopilotMode::NONE;
    AutopilotMode armed_vertical_mode = AutopilotMode::NONE;
    AutopilotMode armed_lateral_mode = AutopilotMode::NONE;
    double altitude = 0.0;
    double target_altitude = 0.0;
    double selected_altitude = 0.0;
    double heading = 0.0;
    double target_heading = 0.0;
    double selected_heading = 0.0;
    double vertical_speed = 0.0;
    double target_vertical_speed = 0.0;
    double selected_vertical_speed = 0.0;
    double airspeed = 0.0;
    double speed = 0.0;
    double target_airspeed = 0.0;
    double target_speed = 0.0;
    double selected_speed = 0.0;
    bool engaged = false;
    bool fd_active = false;
    bool flight_director_on = false;
    bool at_active = false;
    bool mode_transition_in_progress = false;
    FlightPhase current_flight_phase = FlightPhase::TAXI;
    // An unavailable reference must remain distinct from a selected zero.
    bool altitude_target_available = false;
    bool heading_target_available = false;
    bool vertical_speed_target_available = false;
    uint64_t mode_generation = 0U;
    std::optional<FMSPlanVersion> fms_plan_version;
    TimePoint approach_guidance_timestamp{};
    // Display validity and time belong to the FCC observation, independent of selection.
    bool mode_status_valid = true;
    bool mode_discrepancy = false;
    bool guidance_confirmed = true;
    TimePoint mode_status_timestamp{};
};

struct FlightDirectorCueSnapshot {
    AutopilotMode active_mode = AutopilotMode::NONE;
    double pitch_command_deg = 0.0;
    double roll_command_deg = 0.0;
    uint64_t mode_generation = 0U;
    std::chrono::steady_clock::time_point generated_at{};
    std::optional<FMSPlanVersion> approach_plan_version;
    TimePoint approach_guidance_timestamp{};
    bool pitch_valid = false;
    bool roll_valid = false;
    bool fresh = false;
};

enum class ModeTargetSource : uint8_t {
    UNKNOWN = 0,
    PILOT_MCP,
    FMS,
    AIRCRAFT_STATE,
    SYSTEM
};

enum class ModeTargetValidity : uint8_t {
    INVALID = 0,
    VALID,
    OUT_OF_RANGE,
    INVALID_SOURCE,
    INVALID_TIMESTAMP,
    FUTURE_TIMESTAMP,
    STALE
};

enum class ModeTargetKind : uint8_t {
    UNSPECIFIED = 0,
    ALTITUDE,
    HEADING,
    VERTICAL_SPEED,
    SPEED,
    ANGLE,
    PITCH
};

struct ModeTarget {
    double value = 0.0;
    ModeTargetSource source = ModeTargetSource::UNKNOWN;
    TimePoint timestamp{};
    uint64_t sequence_number = 0U;
    bool valid = false;
    ModeTargetKind kind = ModeTargetKind::UNSPECIFIED;
    std::optional<FMSPlanVersion> fms_plan_version;
};

struct ModeTargetValidation {
    bool valid = false;
    ModeTargetValidity status = ModeTargetValidity::INVALID;
    double minimum_value = 0.0;
    double maximum_value = 0.0;
    bool maximum_is_exclusive = false;
    std::chrono::milliseconds age{0};
    std::string reason;
    ModeTargetKind kind = ModeTargetKind::UNSPECIFIED;
};

struct ModeTargetValidationConfig {
    std::chrono::milliseconds max_target_age{1000};
    std::chrono::milliseconds max_future_skew{50};
};

/**
 * @brief Mode engagement request tracking for timing enforcement
 */
struct ModeEngagementRequest {
    AutopilotMode requested_mode;
    std::chrono::steady_clock::time_point request_time;
    bool is_pending;
    bool has_timed_out;
};

/**
 * @brief Control law handover validation tracking for smooth transitions
 */
struct ControlLawHandoverState {
    bool handover_in_progress;
    AutopilotMode from_mode;
    AutopilotMode to_mode;
    std::chrono::steady_clock::time_point handover_start_time;
    Attitude baseline_attitude;         // Attitude at start of handover
    Attitude current_attitude;          // Current attitude during handover
    double max_pitch_deviation;        // Maximum pitch deviation during handover
    double max_roll_deviation;          // Maximum roll deviation during handover
    double max_yaw_deviation;           // Maximum yaw deviation during handover
    bool validation_passed;             // True if handover met ±5° requirement
    std::chrono::milliseconds handover_duration;
};

/**
 * @brief Flight envelope constraint validation for mode commands
 */
struct EnvelopeConstraintValidation {
    bool altitude_constraint_valid;
    bool airspeed_constraint_valid;
    bool bank_angle_constraint_valid;
    bool pitch_angle_constraint_valid;
    bool aoa_constraint_valid;
    std::string constraint_violation_reason;
    double min_allowed_altitude;
    double max_allowed_altitude;
    double min_allowed_airspeed;
    double max_allowed_airspeed;
    double max_allowed_bank_angle;
    double max_allowed_pitch_angle;
    double max_allowed_aoa;
};

/**
 * @brief Mode command integrity validation structure
 * 
 * Tracks validation of mode commands against safe flight envelope parameters
 * to ensure compliance with DO-178C Section 2.2 performance requirements
 */
struct ModeCommandIntegrityValidation {
    bool command_integrity_valid;
    bool bank_angle_command_valid;
    bool pitch_angle_command_valid;
    bool speed_command_valid;
    bool rate_limits_valid;
    std::string integrity_violation_reason;
    
    // Commanded values
    double commanded_bank_angle;
    double commanded_pitch_angle;
    double commanded_speed_change;
    double commanded_pitch_rate;
    double commanded_roll_rate;
    
    // Predicted values after command execution
    double predicted_bank_angle;
    double predicted_pitch_angle;
    double predicted_airspeed;
    double predicted_aoa;
    
    // Safety margins
    double bank_angle_margin;
    double pitch_angle_margin;
    double speed_margin;
    double aoa_margin;
    
    // Timing metrics
    std::chrono::steady_clock::time_point validation_timestamp;
    std::chrono::milliseconds validation_duration;
    uint32_t validation_sequence_number;
};

/**
 * @brief Timing configuration constants for mode manager
 */
struct TimingConstraints {
    static constexpr auto FLIGHT_DIRECTOR_PERIOD = std::chrono::milliseconds(100);
    static constexpr auto PILOT_INPUT_PERIOD = std::chrono::milliseconds(50);
    static constexpr auto HANDOVER_TIMEOUT = std::chrono::milliseconds(3000);
    static constexpr auto MODE_ENGAGEMENT_TIMEOUT = std::chrono::milliseconds(1000);    // 1 second max for mode engagement
    static constexpr auto PILOT_OVERRIDE_TIMEOUT = std::chrono::milliseconds(100);      // 100ms max for pilot override recognition
    static constexpr auto ANNUNCIATION_TIMEOUT = std::chrono::milliseconds(500);       // 0.5 seconds max for annunciation updates
    static constexpr auto MODE_TRANSITION_DELAY = std::chrono::milliseconds(50);       // Minimum delay between mode transitions
};

/**
 * @brief Configuration for automatic altitude capture and mode transitions
 *
 * Implements FR-AFDM-04: The system shall implement explicit transition rules
 * between modes including transitions from Climb to Cruise.
 *
 * These parameters control the automatic CLIMB to ALTITUDE_HOLD and
 * DESCENT to ALTITUDE_HOLD transitions when the aircraft approaches
 * the target altitude.
 *
 * @requirement FR-AFDM-04 Explicit transition rules between modes
 * @requirement PR-FCC-03 Altitude hold accuracy of plus or minus 50 ft
 */
struct AltitudeCaptureConfig {
    // Altitude capture parameters
    Feet capture_distance_ft = 1000.0;              // Distance from target to begin capture (feet)
    Feet level_off_threshold_ft = 100.0;            // Threshold to consider at target altitude (feet)
    double vertical_speed_threshold_fpm = 200.0;    // VS below which capture is confirmed (ft/min)

    // Hysteresis parameters to prevent oscillation
    Feet hysteresis_band_ft = 50.0;                 // Hysteresis band width (feet)
    double rate_of_closure_factor = 0.5;            // Factor for rate of closure calculation

    // Timing parameters
    std::chrono::milliseconds capture_arm_delay = std::chrono::milliseconds(500);    // Delay before arming capture
    std::chrono::milliseconds capture_confirm_time = std::chrono::milliseconds(1000); // Time to confirm capture

    // Safety limits per PR-FCC-03 (altitude hold accuracy of plus or minus 50 ft)
    Feet max_altitude_deviation_ft = 50.0;          // Maximum deviation from target per PR-FCC-03

    // Enable automatic transitions
    bool auto_climb_to_altitude_hold_enabled = true;     // Enable CLIMB to ALTITUDE_HOLD
    bool auto_descent_to_altitude_hold_enabled = true;   // Enable DESCENT to ALTITUDE_HOLD
};

/**
 * @brief State tracking for altitude capture process
 *
 * Tracks the state of altitude capture for automatic mode transitions.
 * Used by evaluateAutomaticModeTransitions to determine when to trigger
 * CLIMB to ALTITUDE_HOLD or DESCENT to ALTITUDE_HOLD transitions.
 *
 * @requirement FR-AFDM-04 Explicit transition rules between modes
 */
struct AltitudeCaptureState {
    bool capture_armed = false;                     // Capture mode armed (approaching target)
    bool capture_in_progress = false;               // Currently in capture phase
    Feet target_altitude_ft = 0.0;                  // Target altitude for capture
    std::chrono::steady_clock::time_point arm_time; // Time when capture was armed
    std::chrono::steady_clock::time_point level_off_start_time; // Time when level off began
    double last_vertical_speed_fpm = 0.0;           // Previous vertical speed for rate calculation
    Feet altitude_at_capture_start = 0.0;           // Altitude when capture started
    bool is_climbing = true;                        // True if climbing, false if descending
    uint32_t capture_sequence_number = 0;           // Sequence number for traceability

    // Reset capture state
    void reset() {
        capture_armed = false;
        capture_in_progress = false;
        target_altitude_ft = 0.0;
        last_vertical_speed_fpm = 0.0;
        altitude_at_capture_start = 0.0;
        is_climbing = true;
    }
};

/**
 * @brief Mode-specific annunciation configuration
 */
struct ModeAnnunciationConfig {
    AutopilotMode mode;
    AnnunciationType type;
    AnnunciationPriority priority;
    std::chrono::milliseconds max_update_time;  // Mode-specific timing requirement
    bool requires_pilot_acknowledgment;
    std::string display_text;
    std::string audio_message;
};

/**
 * @brief Flight Director Mode annunciation status with timing compliance
 */
struct ModeAnnunciation {
    AutopilotMode mode = AutopilotMode::NONE;
    AutopilotMode previous_mode = AutopilotMode::NONE;
    bool previous_active = false;
    bool previous_armed = false;
    bool active = false;
    bool armed = false;
    AnnunciationType type = AnnunciationType::VISUAL_DISPLAY;
    AnnunciationPriority priority = AnnunciationPriority::STATUS;
    std::chrono::steady_clock::time_point activation_time{};
    std::chrono::steady_clock::time_point deactivation_time{};
    std::chrono::steady_clock::time_point annunciation_request_time{};
    std::chrono::steady_clock::time_point annunciation_display_time{};
    std::chrono::steady_clock::time_point last_update_time{};
    bool annunciation_pending = false;
    bool timing_compliant = true;
    double actual_display_time_ms = 0.0;
    bool pilot_acknowledged = false;
    uint32_t update_sequence_number = 0;
    uint64_t timing_event_id = 0;
    std::shared_ptr<AnnunciationDelivery> delivery;
};

/**
 * @brief Flight phase state machine context
 */
struct FlightPhaseContext {
    FlightPhase current_phase;
    FlightPhase previous_phase;
    std::chrono::steady_clock::time_point phase_entry_time;
    std::chrono::steady_clock::time_point last_transition_time;
    bool transition_in_progress;
    std::string transition_reason;
    double phase_duration_seconds;
};

/**
 * @brief Flight phase change event for callback notifications [FR-FCC-05, DR-AFDM-02]
 *
 * Contains all information about a flight phase transition for logging
 * and downstream component synchronization. Used by AFD to notify FCC
 * and other components when flight phase transitions occur.
 *
 * @requirement FR-FCC-05 Accept high level mode commands from AFD
 * @requirement DR-AFDM-02 Log all mode transitions with timestamps
 */
struct FlightPhaseChangeEvent {
    FlightPhase previous_phase;                                 // Phase before transition
    FlightPhase new_phase;                                      // Phase after transition
    std::chrono::steady_clock::time_point transition_time;      // When transition occurred
    std::string transition_reason;                              // Why transition occurred
    bool is_automatic;                                          // True if automatic transition
    double phase_duration_seconds;                              // Duration in previous phase
    uint64_t transition_sequence_number;                        // Sequential counter for all transitions

    // Default constructor
    FlightPhaseChangeEvent()
        : previous_phase(FlightPhase::TAXI)
        , new_phase(FlightPhase::TAXI)
        , transition_time(std::chrono::steady_clock::now())
        , transition_reason("")
        , is_automatic(false)
        , phase_duration_seconds(0.0)
        , transition_sequence_number(0) {}
};

/**
 * @brief DO-178C Logical Partition Manager for Autopilot Flight Director
 * 
 * Implements formal logical partitioning mechanisms to ensure DO-178C compliance.
 * Provides memory isolation, access control, and resource management between
 * different criticality levels within the autopilot system.
 * 
 * Key Features:
 * - Memory protection and access control per DO-178C Section 3.3
 * - Resource allocation and monitoring for each partition
 * - Inter-partition communication with integrity validation
 * - Real-time health monitoring and fault isolation
 * - Privilege escalation prevention
 * - Certification evidence generation
 * 
 * DAL: A (catastrophic failure condition) - partitioning failures can affect flight safety
 */
class LogicalPartitionManager {
public:
    /**
     * @brief Partition identifiers for different autopilot functions
     */
    enum PartitionId : uint32_t {
        FLIGHT_CRITICAL_CONTROL = 1,    // Flight control and mode management (DAL A)
        ENVELOPE_PROTECTION = 2,        // Flight envelope protection (DAL A)  
        MODE_MANAGEMENT = 3,            // Autopilot mode logic (DAL B)
        ANNUNCIATION = 4,              // Display and alerts (DAL C)
        PERFORMANCE_MONITORING = 5,     // System monitoring (DAL D)
        USER_INTERFACE = 6             // Non-critical UI (DAL E)
    };

    explicit LogicalPartitionManager();
    ~LogicalPartitionManager();

    /**
     * @brief Initialize partition manager with DAL allocations
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Create a new logical partition with specified criticality
     * @param partition_id Unique partition identifier
     * @param criticality DAL criticality level
     * @param resource_limits Resource allocation limits
     * @return Status code indicating success or failure
     */
    StatusCode createPartition(uint32_t partition_id, 
                              PartitionCriticality criticality,
                              const PartitionResourceLimits& resource_limits);

    /**
     * @brief Execute function within specified partition context
     * @param partition_id Target partition identifier
     * @param required_privilege Minimum privilege level required
     * @param function Function to execute
     * @return Status code indicating success or failure
     */
    template<typename Func>
    StatusCode executeInPartition(uint32_t partition_id, 
                                 PartitionPrivilege required_privilege,
                                 Func&& function);

    template<typename Func>
    StatusCode executeWithinCurrentPartition(uint32_t partition_id,
                                             PartitionPrivilege required_privilege,
                                             Func&& function);

    /**
     * @brief Validate access to memory region
     * @param partition_id Requesting partition
     * @param memory_address Target memory address
     * @param access_size Size of access request
     * @param write_access True if write access requested
     * @return True if access is permitted, false otherwise
     */
    bool validateMemoryAccess(uint32_t partition_id, 
                             void* memory_address, 
                             size_t access_size, 
                             bool write_access = false);

    /**
     * @brief Send inter-partition message with integrity validation
     * @param message Message to send
     * @return Status code indicating success or failure
     */
    StatusCode sendInterPartitionMessage(const InterPartitionMessage& message);

    /**
     * @brief Receive inter-partition message with validation
     * @param partition_id Receiving partition identifier
     * @param message Output message
     * @param timeout_ms Maximum wait time in milliseconds
     * @return Status code indicating success or failure
     */
    StatusCode receiveInterPartitionMessage(uint32_t partition_id,
                                           InterPartitionMessage& message,
                                           uint32_t timeout_ms = 100);

    /**
     * @brief Monitor partition health and resource usage
     * @param partition_id Partition to monitor
     * @return Current health status
     */
    PartitionHealthStatus monitorPartitionHealth(uint32_t partition_id);

    /**
     * @brief Enforce resource limits for partition
     * @param partition_id Partition to check
     * @return True if within limits, false if violation detected
     */
    bool enforceResourceLimits(uint32_t partition_id);

    /**
     * @brief Generate certification evidence for partitioning compliance
     * @return Map of compliance metrics and evidence
     */
    std::map<std::string, std::string> generateCertificationEvidence();

    /**
     * @brief Isolate faulty partition to prevent interference
     * @param partition_id Partition to isolate
     * @param reason Reason for isolation
     * @return Status code indicating success or failure
     */
    StatusCode isolateFaultyPartition(uint32_t partition_id, const std::string& reason);

    /**
     * @brief Get current partition context for calling thread
     * @return Current partition context, null if not in partition
     */
    PartitionContext* getCurrentPartitionContext();

    /**
     * @brief Validate partition privilege escalation request
     * @param partition_id Requesting partition
     * @param requested_privilege Target privilege level
     * @param justification Reason for escalation
     * @return True if escalation is permitted, false otherwise
     */
    bool validatePrivilegeEscalation(uint32_t partition_id,
                                    PartitionPrivilege requested_privilege,
                                    const std::string& justification);

    /**
     * @brief Issue function authorization token for controlled access
     * @param request Authorization request details
     * @return Authorization token if granted, invalid token if denied
     */
    FunctionAuthorizationToken issueFunctionAuthorization(const FunctionAuthorizationRequest& request);

    /**
     * @brief Validate function authorization token before execution
     * @param token Authorization token to validate
     * @param current_context Current execution context
     * @return True if token is valid and access is authorized, false otherwise
     */
    bool validateFunctionAuthorization(const FunctionAuthorizationToken& token,
                                      const PartitionContext& current_context);

    /**
     * @brief Detect and prevent unauthorized interference between functions
     * @param source_partition_id Source partition attempting access
     * @param target_function_id Target function being accessed
     * @param access_type Type of access being attempted
     * @return True if access is authorized, false if interference detected
     */
    bool detectUnauthorizedInterference(uint32_t source_partition_id,
                                       uint32_t target_function_id,
                                       const std::string& access_type);

    /**
     * @brief Get current interference detection metrics
     * @return Current interference detection metrics and violations
     */
    InterferenceDetectionMetrics getInterferenceMetrics() const;

    /**
     * @brief Reset interference detection counters (for testing/maintenance)
     * @param authorization_token Valid authorization token for reset operation
     * @return Status code indicating success or failure
     */
    StatusCode resetInterferenceMetrics(const FunctionAuthorizationToken& authorization_token);

private:
    StatusCode createPartitionUnlocked(uint32_t partition_id,
                                       PartitionCriticality criticality,
                                       const PartitionResourceLimits& resource_limits);

    /**
     * @brief Initialize memory protection regions
     */
    void initializeMemoryProtection();

    /**
     * @brief Create resource monitoring thread
     */
    void startResourceMonitoring();

    /**
     * @brief Calculate message integrity checksum
     * @param message Message to calculate checksum for
     * @return 32-bit checksum value
     */
    uint32_t calculateMessageChecksum(const InterPartitionMessage& message);

    /**
     * @brief Verify message integrity
     * @param message Message to verify
     * @return True if integrity is valid, false otherwise
     */
    bool verifyMessageIntegrity(const InterPartitionMessage& message);

    /**
     * @brief Resource monitoring thread function
     */
    void resourceMonitoringLoop();
    bool enforceResourceLimitsUnlocked(PartitionContext& context);
    void checkExecutionDeadlineUnlocked(PartitionContext& context,
                                        std::chrono::steady_clock::time_point now);

    /**
     * @brief Handle partition resource violation
     * @param partition_id Violating partition
     * @param violation_type Type of violation
     */
    void handleResourceViolation(uint32_t partition_id, const std::string& violation_type);

    // Partition management state
    std::map<uint32_t, PartitionContext> partitions_;
    std::map<uint32_t, std::vector<MemoryRegion>> memory_regions_;
    std::map<uint32_t, std::queue<InterPartitionMessage>> message_queues_;
    
    // Thread-local storage for current partition context
    thread_local static PartitionContext* current_partition_context_;
    thread_local static LogicalPartitionManager* current_partition_manager_;
    
    // Resource monitoring
    std::atomic<bool> monitoring_active_;
    std::thread monitoring_thread_;
    std::condition_variable monitoring_cv_;
    
    // Certification evidence
    std::map<std::string, std::string> certification_evidence_;
    
    // Synchronization
    mutable std::mutex partition_mutex_;
    mutable std::mutex message_mutex_;
    mutable std::mutex memory_mutex_;
    
    // Sequence counters
    std::atomic<uint32_t> message_sequence_counter_;
    
    // Violation tracking
    std::map<uint32_t, std::vector<std::string>> partition_violations_;
    
    // Unauthorized interference prevention
    InterferenceDetectionMetrics interference_metrics_;
    std::map<uint32_t, FunctionIsolationLevel> function_isolation_levels_;
    std::map<uint64_t, FunctionAuthorizationToken> active_authorization_tokens_;
    std::atomic<uint64_t> authorization_sequence_counter_;
    
    // Function access control
    mutable std::mutex authorization_mutex_;
    std::chrono::steady_clock::time_point last_interference_check_;
    
    // Emergency override tracking
    std::map<uint32_t, std::chrono::steady_clock::time_point> emergency_override_timestamps_;
};

template<typename Func>
StatusCode LogicalPartitionManager::executeInPartition(uint32_t partition_id,
                                                       PartitionPrivilege required_privilege,
                                                       Func&& function) {
    std::unique_lock<std::mutex> lock(partition_mutex_);

    auto it = partitions_.find(partition_id);
    if (it == partitions_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    PartitionContext& context = it->second;

    if (!context.is_healthy) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    if (context.current_privilege > required_privilege) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    if (context.execution_thread_id != std::thread::id{}) {
        return StatusCode::ERROR_TOO_FREQUENT;
    }

    auto start_time = std::chrono::steady_clock::now();
    context.execution_thread_id = std::this_thread::get_id();
    context.last_execution_time = start_time;
    context.total_execution_cycles++;

    // Keep an isolated view for the callback so the monitor can inspect live work.
    PartitionContext invocation = context;
    PartitionContext* previous_context = current_partition_context_;
    LogicalPartitionManager* previous_manager = current_partition_manager_;
    current_partition_context_ = &invocation;
    current_partition_manager_ = this;
    lock.unlock();
    monitoring_cv_.notify_one();
    StatusCode result;
    std::exception_ptr exception;
    try {
        result = function();
    } catch (...) {
        exception = std::current_exception();
        result = StatusCode::ERROR_GENERAL;
    }
    const auto end_time = std::chrono::steady_clock::now();
    current_partition_context_ = previous_context;
    current_partition_manager_ = previous_manager;
    lock.lock();
    context.last_execution_duration = end_time - start_time;
    context.total_cpu_time_us += std::chrono::duration_cast<std::chrono::microseconds>(
        context.last_execution_duration).count();
    checkExecutionDeadlineUnlocked(context, end_time);
    context.execution_thread_id = {};
    if (!context.is_healthy) {
        return context.last_execution_duration > context.resource_limits.max_execution_time
            ? StatusCode::ERROR_TIMING_VIOLATION : StatusCode::ERROR_INVALID_STATE;
    }
    if (exception) {
        context.resource_violation = true;
        context.is_healthy = false;
        try {
            std::rethrow_exception(exception);
        } catch (const std::exception& error) {
            context.violation_reason = "Exception during execution: " + std::string(error.what());
        } catch (...) {
            context.violation_reason = "Unknown exception during execution";
        }
        handleResourceViolation(partition_id, "EXCEPTION_VIOLATION");
    } else if (std::chrono::duration_cast<std::chrono::microseconds>(
                   context.last_execution_duration).count() >
               context.resource_limits.max_cpu_time_us) {
        context.resource_violation = true;
        context.is_healthy = false;
        context.violation_reason = "CPU time budget exceeded";
        handleResourceViolation(partition_id, "CPU_TIME_VIOLATION");
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    return result;
}

template<typename Func>
StatusCode LogicalPartitionManager::executeWithinCurrentPartition(
    uint32_t partition_id,
    PartitionPrivilege required_privilege,
    Func&& function) {
    if (current_partition_manager_ != this || !current_partition_context_ ||
        current_partition_context_->partition_id != partition_id) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    {
        std::lock_guard<std::mutex> lock(partition_mutex_);
        const auto it = partitions_.find(partition_id);
        if (it == partitions_.end() || !it->second.is_healthy) {
            return StatusCode::ERROR_INVALID_STATE;
        }
        if (it->second.current_privilege > required_privilege) {
            return StatusCode::ERROR_ACCESS_DENIED;
        }
    }
    return function();
}

/**
 * @brief Autopilot Flight Director and Mode Manager with Flight Phase State Machine
 * 
 * Manages autopilot modes, flight phase transitions, and pilot interface
 * Meets requirements from section 2.1 to 2.4 of the specification.
 * Implements complete state machine for flight phases per DO-178C DAL B requirements.
 * 
 * DO-178C DAL B Compliance Features:
 * - Complete flight phase state machine with defined transitions
 * - Mode engagement timing enforcement (≤ 1 second)
 * - Pilot override detection and response (≤ 100ms) 
 * - Mode annunciation timing (≤ 0.5 seconds)
 * - Thread-safe operations with mutex protection
 * - Comprehensive timing metrics for certification
 * - Mode-phase validity matrix enforcement
 * - Automatic mode disengagement on invalid phase transitions
 * 
 * Safety Features:
 * - Formal logical partitioning per DO-178C Section 3.3
 * - Memory isolation and access control
 * - Resource limits enforcement
 * - Inter-partition communication validation
 * - Input validation for all mode requests
 * - Graceful degradation on timing violations
 * - Emergency mode transitions (go-around) always available
 * - No unauthorized interference between modes and phases
 * 
 * DAL: B (hazardous failure condition)
 */
class AutopilotFlightDirector {
public:
    static constexpr uint32_t FLIGHT_DIRECTOR_CUE_MAX_AGE_MS = 500U;

    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit AutopilotFlightDirector(const AircraftConfiguration& config);
    
    virtual ~AutopilotFlightDirector();
    
    /**
     * @brief Initialize the autopilot flight director
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Configure mode transition recording
     * @requirement DR-AFDM-02
     */
    StatusCode setFlightDataRecorder(
        std::shared_ptr<FlightDataRecorderInterface> fdr_interface);

    uint64_t getModeTransitionRecordingErrorCount() const;

    StatusCode registerWithScheduler();

    // A connected director reads the accepted FCC publication at task execution.
    StatusCode setScheduledAircraftStateSource(
        const std::shared_ptr<const FlightControlComputer>& source);
    StatusCode updateScheduledPilotInput(const ControlCommands& pilot_input);
    StatusCode updateScheduledPilotInputSample(const PilotInputSample& sample);

    StatusCode updateScheduledAircraftState(const AircraftState& state);
    StatusCode updateScheduledInputSnapshot(
        const AircraftState& state,
        const ControlCommands& pilot_input);

    bool areSchedulerTasksRegistered() const;
    bool areSchedulerTasksRunning() const;
    
    /**
     * @brief Process pilot inputs and current state to update modes
     * @param state Current aircraft state
     * @param pilot_input Any pilot control inputs
     * @return Status code indicating success or failure
     */
    StatusCode processInputs(const AircraftState& state, const ControlCommands& pilot_input);
    
    /**
     * @brief Get the current active mode
     * @return Current active autopilot mode
     */
    AutopilotMode getActiveMode() const;

    virtual AutopilotMode getCurrentMode() const;
    
    /**
     * @brief Attempt to engage a specific mode with timing enforcement
     * @param mode Mode to engage
     * @return Status code indicating success or failure
     */
    StatusCode engageMode(AutopilotMode mode);

    virtual StatusCode requestModeChange(AutopilotMode mode);
    
    /**
     * @brief Request mode engagement - initiates timing-controlled process
     * @param mode Mode to engage
     * @return Status code indicating success or failure
     */
    StatusCode requestModeEngagement(AutopilotMode mode);
    
    /**
     * @brief Arm a specific mode for future engagement
     * @param mode Mode to arm
     * @return Status code indicating success or failure
     */
    StatusCode armMode(AutopilotMode mode);

    StatusCode disarmMode(AutopilotMode mode);

    // Mode Conflict Detection Methods (SR-AFDM-03)

    /**
     * @brief Check if requested mode conflicts with currently active mode
     *
     * This method implements SR-AFDM-03 requirement to prevent simultaneous
     * engagement of conflicting autopilot modes. It should be called before
     * any mode engagement attempt.
     *
     * @param requested_mode The mode being requested for engagement
     * @return ConflictDetectionResult containing conflict status and details
     *
     * @requirement SR-AFDM-03 Prevent simultaneous engagement of conflicting modes
     */
    ConflictDetectionResult checkModeConflict(AutopilotMode requested_mode) const;

    /**
     * @brief Check if requested mode conflicts with current flight phase
     *
     * @param requested_mode The mode being requested
     * @return ConflictDetectionResult with flight phase compatibility status
     */
    ConflictDetectionResult checkFlightPhaseConflict(AutopilotMode requested_mode) const;

    /**
     * @brief Get the mode conflict detector for advanced conflict checking
     *
     * @return Pointer to the conflict detector (nullptr if not initialized)
     */
    AutopilotModeConflictDetector* getModeConflictDetector();

    /**
     * @brief Get the mode conflict detector (const version)
     *
     * @return Const pointer to the conflict detector
     */
    const AutopilotModeConflictDetector* getModeConflictDetector() const;

    /**
     * @brief Generate conflict detection compliance report for certification
     *
     * @return Formatted compliance report string
     */
    std::string generateConflictDetectionReport() const;

    /**
     * @brief Register callback for conflict detection events
     *
     * @param callback Function to call when mode conflict is detected
     */
    void registerConflictCallback(AutopilotModeConflictDetector::ConflictCallback callback);

    // =====================================================================
    // SR-AFDM-06: Mode Engagement Interlock Methods
    // =====================================================================

    /**
     * @brief Evaluate all engagement interlocks before mode engagement attempt
     *
     * This method implements SR-AFDM-06 by providing explicit interlocks that
     * prevent dangerous mode combinations at the engagement level BEFORE any
     * mode transition logic executes.
     *
     * @param requested_mode Mode being requested for engagement
     * @param aircraft_state Current aircraft state for precondition validation
     * @return InterlockResult containing complete evaluation status
     *
     * @requirement SR-AFDM-06 Mode engagement interlocks preventing dangerous combinations
     * @requirement SR-AFDM-03 Prevent simultaneous engagement of conflicting modes
     */
    InterlockResult evaluateEngagementInterlocks(AutopilotMode requested_mode,
                                                  const AircraftState& aircraft_state);

    /**
     * @brief Check if a specific mode combination is dangerous
     *
     * @param mode_a First mode
     * @param mode_b Second mode
     * @return True if combination is dangerous and prohibited
     *
     * @requirement SR-AFDM-06 Explicit dangerous combination detection
     */
    bool isDangerousModeComination(AutopilotMode mode_a, AutopilotMode mode_b) const;

    /**
     * @brief Get the mode engagement interlock system
     *
     * @return Pointer to the interlock system (nullptr if not initialized)
     *
     * @requirement SR-AFDM-06 Access to interlock subsystem
     */
    ModeEngagementInterlock* getModeEngagementInterlock();

    /**
     * @brief Get the mode engagement interlock system (const version)
     *
     * @return Const pointer to the interlock system
     */
    const ModeEngagementInterlock* getModeEngagementInterlock() const;

    /**
     * @brief Generate mode engagement interlock compliance report
     *
     * @return Formatted compliance report for SR-AFDM-06
     */
    std::string generateInterlockComplianceReport() const;

    /**
     * @brief Register callback for interlock violation notifications
     *
     * @param callback Function to call when interlock blocks engagement
     */
    void registerInterlockViolationCallback(ModeEngagementInterlock::InterlockViolationCallback callback);

    /**
     * @brief Get interlock system statistics for certification
     *
     * @return Interlock statistics structure
     */
    InterlockStatistics getInterlockStatistics() const;

    /**
     * @brief Disengage all autopilot modes
     * @return Status code indicating success or failure
     */
    StatusCode disengageAll();

    /**
     * @brief Disengage autopilot (alias for disengageAll)
     * @return Status code indicating success or failure
     */
    StatusCode disengageAutopilot() { return disengageAll(); }

    /**
     * @brief Disengage autopilot (alias for disengageAll)
     * @return Status code indicating success or failure
     */
    StatusCode disengage() { return disengageAll(); }

    /**
     * @brief Select a mode for engagement
     * @param mode Mode to select
     * @return Status code indicating success or failure
     */
    StatusCode selectMode(AutopilotMode mode);
    
    /**
     * @brief Check if a specific mode is active
     * @param mode Mode to check
     * @return true if the mode is active, false otherwise
     */
    bool isModeActive(AutopilotMode mode) const;
    
    /**
     * @brief Check if a specific mode is armed
     * @param mode Mode to check
     * @return true if the mode is armed, false otherwise
     */
    bool isModeArmed(AutopilotMode mode) const;
    
    /**
     * @brief Get all active and armed mode annunciations
     * @return Vector of mode annunciations
     */
    std::vector<ModeAnnunciation> getModeAnnunciations() const;
    
    /**
     * @brief Get the mode annunciation manager for direct access
     * @return Reference to the annunciation manager
     */
    ModeAnnunciationManager& getAnnunciationManager();

    AuralAlertSystem* getAuralAlertSystem() const {
        return aural_alert_system_.get();
    }

    StatusCode setWarningSystem(std::shared_ptr<WarningSystem> warning_system);
    
    /**
     * @brief Process pilot override of autopilot with advanced detection and graceful transitions
     * @param pilot_input Current pilot control inputs
     * @param aircraft_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode processAdvancedPilotOverride(const ControlCommands& pilot_input, 
                                           const AircraftState& aircraft_state);
    
    /**
     * @brief Process pilot override of autopilot (legacy method - maintained for compatibility)
     * @param override_active true if pilot is overriding, false otherwise
     * @return Status code indicating success or failure
     */
    StatusCode processPilotOverride(bool override_active);
    
    /**
     * @brief Set target values for various modes
     * @param mode Mode to set target for
     * @param target_value Target value (interpreted based on mode)
     * @return Status code indicating success or failure
     */
    StatusCode setModeTarget(AutopilotMode mode, double target_value);

    StatusCode setModeTarget(AutopilotMode mode,
                             double target_value,
                             ModeTargetSource source,
                             TimePoint timestamp = TimePoint{});

    StatusCode setModeTarget(AutopilotMode mode, const ModeTarget& target);
    
    /**
     * @brief Get the current target value for a mode
     * @param mode Mode to get target for
     * @return Target value (returns 0.0 if mode is not active)
     */
    double getModeTarget(AutopilotMode mode) const;

    ModeTarget getModeTargetInfo(AutopilotMode mode) const;

    ModeTargetValidation getModeTargetValidation(AutopilotMode mode) const;

    ModeTargetValidation validateModeTarget(
        AutopilotMode mode,
        const ModeTarget& target) const;

    bool isModeTargetValid(AutopilotMode mode) const;

    StatusCode configureModeTargetValidation(
        const ModeTargetValidationConfig& config);

    ModeTargetValidationConfig getModeTargetValidationConfig() const;
    
    /**
     * @brief Process timing enforcement for mode engagement and annunciations
     * @return Status code indicating success or failure
     */
    StatusCode processTimingEnforcement();
    
    /**
     * @brief Check if pilot override timing requirements are met
     * @param override_time Time when override was detected
     * @return true if timing is within requirements, false otherwise
     */
    bool validatePilotOverrideTiming(const std::chrono::steady_clock::time_point& override_time) const;
    
    /**
     * @brief Get timing performance metrics for certification
     * @return Map of timing metrics for validation
     */
    std::map<std::string, double> getTimingMetrics() const;

    /**
     * @brief Get current autopilot state for MCP and display coordination
     * @return Current autopilot state
     */
    AutopilotState getCurrentState() const;

    // Command generation uses getCurrentState. Cockpit consumers use the applied modes.
    AutopilotState getCockpitState() const;

    FlightDirectorCueSnapshot getFlightDirectorCueSnapshot() const;

    ModeStatusIntegrityValidator* getModeStatusIntegrityValidator();

    const ModeStatusIntegrityValidator* getModeStatusIntegrityValidator() const;

    bool isModeStatusIntegrityHealthy() const;

    ModeStatusMessage getLastModeStatusMessage() const;

    StatusCode getLastModeStatusIntegrityStatus() const;

    /**
     * @brief Generate autopilot control commands with graceful override handling
     *
     * FR-AFDM-07: The system shall maintain flight director guidance cues consistent
     * with the active autopilot mode.
     *
     * This function generates flight director pitch and roll command bar outputs
     * based on the currently active autopilot mode. The generated guidance cues are:
     * - Mode-specific: Each mode generates appropriate pitch/roll guidance
     * - Consistent: Cues immediately reflect mode changes
     * - Neutral when NONE: Zero guidance when no mode is active
     *
     * @param state Current aircraft state
     * @param pilot_input Current pilot inputs
     * @return Control commands (blended if in transition, pure AP or manual otherwise)
     *
     * @requirement FR-AFDM-07 Flight director cue consistency
     */
    ControlCommands generateControlCommands(const AircraftState& state,
                                          const ControlCommands& pilot_input);

    StatusCode setFCCCommandInterface(
        std::shared_ptr<AFDMFCCCommandInterface> command_interface);

    std::shared_ptr<AFDMFCCCommandInterface> getFCCCommandInterface() const;

    bool isFCCCommandInterfaceConnected() const;

    StatusCode publishCommandToFCC(const ControlCommands& commands,
                                   AutopilotMode active_mode);

    StatusCode publishCommandToFCC(const ControlCommands& commands,
                                   AutopilotMode active_mode,
                                   const AutopilotState& state);
    
    /**
     * @brief Configure advanced pilot override detection and transition behavior
     * @param detection_config Override detection configuration
     * @param transition_config Graceful transition configuration
     * @return Status code indicating success or failure
     */
    StatusCode configureOverrideHandling(const OverrideDetectionConfig& detection_config,
                                        const OverrideTransitionConfig& transition_config);
    
    /**
     * @brief Check if pilot override is currently active
     * @return true if override is active, false otherwise
     */
    bool isPilotOverrideActive() const;

    /**
     * @brief Check if autopilot can be re engaged after pilot override
     * @return true if re engagement is permitted, false otherwise
     */
    bool canReengageAutopilot() const;

    /**
     * @brief Check if graceful transition is in progress
     * @return true if transition is in progress, false otherwise
     */
    bool isGracefulTransitionInProgress() const;

    OverrideState getPilotOverrideTransitionState() const;
    
    /**
     * @brief Get pilot override performance metrics
     * @return Map of override-related performance metrics
     */
    std::map<std::string, double> getOverrideMetrics() const;

    // Flight Phase State Machine Methods
    
    /**
     * @brief Get the current flight phase
     * @return Current flight phase
     */
    FlightPhase getCurrentFlightPhase() const;
    
    /**
     * @brief Process flight phase state machine and automatic transitions
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode processFlightPhaseStateMachine(const AircraftState& state);
    
    /**
     * @brief Request flight phase transition (pilot initiated)
     * @param target_phase Target flight phase
     * @return Status code indicating success or failure
     */
    StatusCode requestFlightPhaseTransition(FlightPhase target_phase);
    
    /**
     * @brief Get flight phase context for analysis and certification
     * @return Flight phase context information
     */
    FlightPhaseContext getFlightPhaseContext() const;

    // =====================================================================
    // FR-FCC-05: Flight Phase Synchronization with FCC
    // =====================================================================

    /**
     * @brief Register callback for flight phase changes [FR-FCC-05, DR-AFDM-02]
     *
     * Registers a callback function that will be invoked whenever a flight
     * phase transition occurs. This enables downstream components (like FCC)
     * to synchronize their state with AFD.
     *
     * @param callback Function to call when flight phase changes
     *
     * @requirement FR-FCC-05 Accept high level mode commands from AFD
     * @requirement DR-AFDM-02 Log all mode transitions with timestamps
     */
    void setFlightPhaseChangeCallback(
        std::function<void(const FlightPhaseChangeEvent&)> callback);

    /**
     * @brief Get flight phase transition history for certification [DR-AFDM-02]
     * @return Vector of flight phase change events
     *
     * @requirement DR-AFDM-02 Log all mode transitions with timestamps
     */
    std::vector<FlightPhaseChangeEvent> getFlightPhaseHistory() const;

    /**
     * @brief Generate flight phase transition certification report [DR-AFDM-02]
     * @return Formatted certification report string
     *
     * @requirement DR-AFDM-02 Certification evidence generation
     */
    std::string generateFlightPhaseTransitionReport() const;

    /**
     * @brief Get the total number of flight phase transitions since initialization
     * @return Count of flight phase transitions
     */
    uint64_t getFlightPhaseTransitionCount() const;

    // =====================================================================
    // DR-AFDM-01: Formal State Machine Framework
    // =====================================================================

    /**
     * @brief Enable the formal state machine framework for flight phase management
     *
     * When enabled, the formal state machine replaces manual state tracking
     * with a formally verifiable event driven architecture providing:
     *   1. Compile time transition verification
     *   2. Guard conditions for all transitions
     *   3. Entry and exit actions for states
     *   4. Complete certification evidence trail
     *
     * @param enable True to enable formal state machine, false for legacy mode
     * @return StatusCode indicating success or failure
     *
     * @requirement DR-AFDM-01 State machine architecture for mode management
     */
    StatusCode enableFormalStateMachine(bool enable = true);

    /**
     * @brief Check if formal state machine is enabled
     * @return True if formal state machine is active
     */
    bool isFormalStateMachineEnabled() const;

    /**
     * @brief Get the formal state machine for direct access
     * @return Pointer to formal state machine (nullptr if not initialized)
     *
     * @requirement DR-AFDM-01 Access to formal state machine subsystem
     */
    FlightPhaseStateMachine* getFormalStateMachine();

    /**
     * @brief Get the formal state machine (const version)
     * @return Const pointer to formal state machine
     */
    const FlightPhaseStateMachine* getFormalStateMachine() const;

    /**
     * @brief Process a flight phase event through the formal state machine
     *
     * Processes the given event and triggers state transitions if guards pass.
     * This is the primary interface for driving the formal state machine.
     *
     * @param event Event to process
     * @param state Current aircraft state for guard evaluation
     * @return TransitionResult indicating outcome
     *
     * @requirement DR-AFDM-01 Event driven state machine
     * @requirement FR-AFDM-04 Explicit transition rules
     */
    TransitionResult processFlightPhaseEvent(FlightPhaseEvent event, const AircraftState& state);

    /**
     * @brief Generate formal state machine certification report
     *
     * Produces a complete certification report for DO-178C compliance
     * including transition statistics, state coverage, and evidence trail.
     *
     * @return Formatted certification report string
     *
     * @requirement DR-AFDM-01 Certification evidence generation
     * @requirement VR-AFDM-01 DO-178C verification artifacts
     */
    std::string generateFormalStateMachineReport() const;

    /**
     * @brief Get certification evidence from formal state machine
     * @return State machine certification evidence structure
     */
    StateMachineCertificationEvidence getFormalStateMachineEvidence() const;

    // =====================================================================
    // FR-AFDM-04: Automatic Mode Transition Getters
    // =====================================================================

    /**
     * @brief Get the current altitude capture state for monitoring and certification
     *
     * Returns the current state of the altitude capture mechanism used for
     * automatic CLIMB to ALTITUDE_HOLD and DESCENT to ALTITUDE_HOLD transitions.
     *
     * @return Current altitude capture state
     *
     * @requirement FR-AFDM-04 Explicit transition rules between modes
     * @requirement DR-AFDM-02 Log all mode transitions with timestamps
     */
    AltitudeCaptureState getAltitudeCaptureState() const;

    /**
     * @brief Get the altitude capture configuration
     *
     * Returns the current configuration for automatic altitude capture,
     * including capture distance, level off threshold, and hysteresis parameters.
     *
     * @return Altitude capture configuration
     *
     * @requirement FR-AFDM-04 Explicit transition rules
     */
    AltitudeCaptureConfig getAltitudeCaptureConfig() const;

    /**
     * @brief Set altitude capture configuration
     *
     * Allows configuration of the automatic altitude capture parameters
     * for tuning the CLIMB to ALTITUDE_HOLD transition behavior.
     *
     * @param config New altitude capture configuration
     *
     * @requirement FR-AFDM-04 Explicit transition rules
     */
    void setAltitudeCaptureConfig(const AltitudeCaptureConfig& config);

    /**
     * @brief Get the count of automatic mode transitions for certification
     *
     * Returns the total number of automatic mode transitions that have
     * occurred since initialization (e.g., CLIMB to ALTITUDE_HOLD).
     *
     * @return Count of automatic mode transitions
     *
     * @requirement DR-AFDM-02 Log all mode transitions with timestamps
     */
    uint64_t getAutomaticModeTransitionCount() const;

    /**
     * @brief Get valid autopilot modes for current flight phase
     * @return Vector of valid modes for current phase
     */
    std::vector<AutopilotMode> getValidModesForCurrentPhase() const;
    
    /**
     * @brief Check if flight phase transition is valid
     * @param state Current aircraft state
     * @param target_phase Target flight phase
     * @return true if transition is valid, false otherwise
     */
    bool isFlightPhaseTransitionValid(const AircraftState& state, FlightPhase target_phase) const;

    /**
     * @brief Validate smooth control law handover (no uncommanded attitude changes > ±5°)
     * @param from_mode Source autopilot mode
     * @param to_mode Target autopilot mode
     * @param current_state Current aircraft state
     * @return Status code indicating validation result
     */
    StatusCode validateControlLawHandover(AutopilotMode from_mode, AutopilotMode to_mode, const AircraftState& current_state);

    /**
     * @brief Start control law handover validation tracking
     * @param from_mode Source autopilot mode
     * @param to_mode Target autopilot mode
     * @param baseline_attitude Aircraft attitude at handover start
     * @return Status code indicating success or failure
     */
    StatusCode startHandoverValidation(AutopilotMode from_mode, AutopilotMode to_mode, const Attitude& baseline_attitude);

    /**
     * @brief Update handover validation with current aircraft state
     * @param current_state Current aircraft state
     * @return Status code indicating validation status
     */
    StatusCode updateHandoverValidation(const AircraftState& current_state);

    /**
     * @brief Complete handover validation and check compliance
     * @return Status code indicating final validation result
     */
    StatusCode completeHandoverValidation();

    /**
     * @brief Get current handover validation state
     * @return Control law handover state information
     */
    ControlLawHandoverState getHandoverState() const;

    /**
     * @brief Validate flight envelope constraints during mode commands
     * @param mode Target autopilot mode
     * @param current_state Current aircraft state
     * @param target_value Target value for the mode (altitude, heading, etc.)
     * @return Status code indicating constraint validation result
     */
    StatusCode validateEnvelopeConstraints(AutopilotMode mode, const AircraftState& current_state, double target_value);

    /**
     * @brief Get current envelope constraint validation status
     * @return Envelope constraint validation information
     */
    EnvelopeConstraintValidation getEnvelopeConstraintStatus() const;

    /**
     * @brief Validate mode command integrity for safe flight envelope parameters
     * @param mode Autopilot mode being commanded
     * @param command Control command to validate
     * @param current_state Current aircraft state
     * @return Status code indicating command integrity validation result
     * 
     * Ensures that autopilot commands remain within safe flight envelope parameters
     * including bank angle, pitch angle, and speed constraints per DO-178C Section 2.2
     */
    StatusCode validateModeCommandIntegrity(AutopilotMode mode, 
                                          const ControlCommands& command,
                                          const AircraftState& current_state);

    /**
     * @brief Get mode command integrity validation metrics
     * @return Map of command integrity metrics for certification
     */
    std::map<std::string, double> getModeCommandIntegrityMetrics() const;

    // FMS Integration Methods
    
    /**
     * @brief Initialize FMS integration with navigation database
     * @param fms_interface FMS interface instance
     * @param nav_database Navigation database instance
     * @return Status code indicating success or failure
     */
    StatusCode initializeFMSIntegration(std::shared_ptr<FMSInterface> fms_interface,
                                       std::shared_ptr<NavigationDatabaseManager> nav_database);
    
    /**
     * @brief Update FMS guidance for LNAV/VNAV modes
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode updateFMSGuidance(const AircraftState& state);
    StatusCode setVNAVGuidance(const VerticalGuidanceCommand& guidance, TimePoint timestamp);

    // Select the initial emergency turn. A zero selection ends steering.
    StatusCode setEmergencyDescentBankTarget(Degrees bank);
    
    /**
     * @brief Get FMS integration status
     * @return FMS data validity status
     */
    FMSDataValidity getFMSStatus() const;
    
    /**
     * @brief Get navigation performance metrics
     * @return Current navigation performance data
     */
    NavigationPerformanceMetrics getNavigationPerformance() const;
    
    // Mode Reversion Methods
    
    /**
     * @brief Check for automatic mode reversion based on failures
     * @param state Current aircraft state
     * @param active_failures Map of current system failures
     * @return Status code indicating if reversion occurred
     */
    StatusCode checkModeReversion(const AircraftState& state,
                                 const std::map<SystemFailureType, FailureSeverity>& active_failures);
    
    /**
     * @brief Get mode reversion history for certification
     * @param max_events Maximum number of events to retrieve
     * @return Vector of reversion events
     */
    std::vector<ReversionEvent> getModeReversionHistory(size_t max_events = 100) const;
    
    // Certification Test Methods
    
    /**
     * @brief Start certification test mode
     * @param test_type Type of certification test to run
     * @param initial_state Initial aircraft state for test
     * @return Status code indicating success or failure
     */
    StatusCode startCertificationTest(CertificationTestType test_type,
                                     const AircraftState& initial_state);
    
    /**
     * @brief Execute certification test step
     * @param state Current aircraft state
     * @return Status code indicating test progress
     */
    StatusCode executeCertificationTestStep(const AircraftState& state);
    
    /**
     * @brief Check if certification test mode is active
     * @return True if test mode is active
     */
    bool isCertificationTestActive() const;
    
    /**
     * @brief Generate certification test report
     * @param output_path Path to write report
     * @return Status code indicating success or failure
     */
    StatusCode generateCertificationReport(const std::string& output_path);
    
    /**
     * @brief Get certification test results
     * @return Map of test results by test type
     */
    std::map<CertificationTestType, CertificationTestResult> getCertificationTestResults() const;
    
    /**
     * @brief Check if system is healthy
     * @return True if system is healthy and operational
     */
    bool isSystemHealthy() const;

    // =====================================================================
    // IR-AFDM-06: Independent Sensor Input Validation Methods
    // =====================================================================

    /**
     * @brief Validate aircraft state before using for mode logic
     *
     * Performs independent cross-check and reasonableness validation of the
     * pre-fused sensor data from the sensor fusion subsystem before AFDM uses
     * it for mode logic and flight director guidance computations.
     *
     * @param state AircraftState from sensor fusion subsystem
     * @return ValidationResult with detailed validation status
     *
     * @requirement IR-AFDM-06 Independent validation of aircraft state
     * @requirement SR-FCC-03 Detect discrepancies within 100 ms
     * @requirement DR-SIF-01 Range, rate, and cross-sensor validation
     */
    AFDMSensorInputValidator::ValidationResult validateSensorInputs(const AircraftState& state);

    /**
     * @brief Check if current sensor data is valid for autopilot operations
     *
     * Quick check that can be used before mode engagement decisions.
     *
     * @return true if sensor data is valid for autopilot operations
     *
     * @requirement IR-AFDM-06 Independent sensor validation
     */
    bool areSensorInputsValid() const;

    /**
     * @brief Get confidence score for current sensor data
     *
     * Returns a confidence score (0.0 to 1.0) indicating the reliability
     * of the sensor data based on validation history.
     *
     * @return Confidence score between 0.0 and 1.0
     */
    double getSensorDataConfidence() const;

    /**
     * @brief Get the sensor input validator
     * @return Pointer to the sensor input validator
     *
     * @requirement IR-AFDM-06 Access to validation subsystem
     */
    AFDMSensorInputValidator* getSensorInputValidator();

    /**
     * @brief Get the sensor input validator (const version)
     * @return Const pointer to the sensor input validator
     */
    const AFDMSensorInputValidator* getSensorInputValidator() const;

    /**
     * @brief Get sensor validation statistics for certification
     * @return Validation statistics structure
     *
     * @requirement VR-AFDM-01 Certification evidence generation
     */
    AFDMSensorInputValidator::ValidationStatistics getSensorValidationStatistics() const;

    /**
     * @brief Generate sensor validation compliance report
     * @return Formatted compliance report for IR-AFDM-06
     */
    std::string generateSensorValidationReport() const;

    /**
     * @brief Register callback for sensor validation failures
     *
     * The callback will be invoked when sensor validation fails,
     * allowing integration with pilot alerting systems.
     *
     * @param callback Function to call on validation failure
     *
     * @requirement SR-FCC-04 Alert pilot on sensor discrepancies
     */
    void registerSensorValidationCallback(AFDMSensorInputValidator::ValidationFailureCallback callback);

    // VNAV Integration Methods
    
    /**
     * @brief Initialize VNAV system
     * @param fcc Flight control computer
     * @return Status code
     */
    StatusCode initializeVNAV(std::shared_ptr<FlightControlComputer> fcc);
    
    /**
     * @brief Get VNAV path following system
     * @return Shared pointer to VNAV system
     */
    std::shared_ptr<VNAVPathFollowing> getVNAVSystem() const { return vnav_path_following_; }
    
    /**
     * @brief Get VNAV integration
     * @return Shared pointer to VNAV integration
     */
    std::shared_ptr<VNAVAutopilotIntegration> getVNAVIntegration() const { return vnav_integration_; }
    
    /**
     * @brief Update VNAV guidance
     * @param state Current aircraft state
     * @return Status code
     */
    StatusCode updateVNAVGuidance(const AircraftState& state);

    // =====================================================================
    // FR-AFDM-04: Windshear Escape Mode Integration
    // =====================================================================

    /**
     * @brief Set windshear escape guidance system for WINDSHEAR_ESCAPE mode
     *
     * Connects the windshear escape guidance system to the autopilot flight
     * director for mode command generation. When WINDSHEAR_ESCAPE mode is
     * active, control commands are generated by the windshear escape guidance
     * system based on the current escape phase.
     *
     * @param windshear_guidance Shared pointer to windshear escape guidance system
     *
     * @requirement FR-AFDM-04 Windshear escape mode control law integration
     * @requirement FR-FCC-04 Support windshear escape autopilot mode
     */
    void setWindshearEscapeGuidance(std::shared_ptr<WindshearEscapeGuidance> windshear_guidance);

    /**
     * @brief Get windshear escape guidance system
     * @return Shared pointer to windshear escape guidance system
     */
    std::shared_ptr<WindshearEscapeGuidance> getWindshearEscapeGuidance() const {
        return windshear_escape_guidance_;
    }

    /**
     * @brief Check if windshear escape guidance is connected and active
     * @return True if windshear escape guidance is connected
     */
    bool isWindshearEscapeGuidanceConnected() const {
        return windshear_escape_guidance_ != nullptr;
    }

    // Enhanced Handover Validation Methods

    /**
     * @brief Initialize the smooth control law handover validator
     * @return Status code indicating success or failure
     */
    StatusCode initializeHandoverValidator();

    /**
     * @brief Register callbacks for handover validation events
     */
    void registerHandoverCallbacks();

    /**
     * @brief Get handover validation telemetry data
     * @return Vector of attitude deviation samples during handover
     */
    std::vector<AttitudeDeviationData> getHandoverTelemetry() const;

    /**
     * @brief Get comprehensive handover validation metrics
     * @return Validation metrics for certification
     */
    HandoverValidationMetrics getHandoverValidationMetrics() const;

    /**
     * @brief Configure handover validation parameters
     * @param config Validation configuration
     * @return Status code
     */
    StatusCode configureHandoverValidation(const HandoverValidationConfig& config);

    /**
     * @brief Generate handover validation certification report
     * @return Formatted certification report
     */
    std::string generateHandoverCertificationReport() const;

private:
    // Private Methods for Unauthorized Interference Prevention
    
    /**
     * @brief Initialize function isolation levels and authorization policies
     */
    void initializeInterferencePreventionPolicies();
    
    /**
     * @brief Validate function call authorization against interference rules
     * @param source_partition Source partition making the call
     * @param target_function Target function identifier
     * @param required_isolation Required isolation level
     * @return True if call is authorized, false if interference detected
     */
    bool validateFunctionCallAuthorization(uint32_t source_partition,
                                          const std::string& target_function,
                                          FunctionIsolationLevel required_isolation);
    
    /**
     * @brief Log unauthorized interference attempt for audit trail
     * @param source_partition Source partition of the attempt
     * @param target_function Target function that was accessed
     * @param violation_type Type of interference violation
     * @param details Additional violation details
     */
    void logInterferenceViolation(uint32_t source_partition,
                                 const std::string& target_function,
                                 const std::string& violation_type,
                                 const std::string& details);
    
    /**
     * @brief Calculate authorization token integrity checksum
     * @param token Authorization token to calculate checksum for
     * @return 32-bit integrity checksum
     */
    uint32_t calculateAuthorizationChecksum(const FunctionAuthorizationToken& token) const;
    
    /**
     * @brief Verify authorization token integrity and validity
     * @param token Authorization token to verify
     * @return True if token is valid and not tampered with, false otherwise
     */
    bool verifyAuthorizationTokenIntegrity(const FunctionAuthorizationToken& token) const;

public:

    // Partition Management Methods

    /**
     * @brief Initialize logical partitions for autopilot functions
     * @return Status code indicating success or failure
     */
    StatusCode initializePartitions();

    /**
     * @brief Execute mode engagement within flight-critical partition with authorization
     * @param mode Mode to engage
     * @param authorization_token Valid authorization token for mode engagement
     * @return Status code indicating success or failure
     */
    StatusCode engageModeWithPartitioning(AutopilotMode mode, const FunctionAuthorizationToken& authorization_token);

    /**
     * @brief Request authorization for mode engagement
     * @param mode Mode to engage
     * @param requesting_partition Partition requesting the mode change
     * @param justification Reason for mode engagement
     * @return Authorization token if granted, invalid token if denied
     */
    FunctionAuthorizationToken requestModeEngagementAuthorization(AutopilotMode mode,
                                                                  uint32_t requesting_partition,
                                                                  const std::string& justification);

    /**
     * @brief Validate mode transition authorization against interference rules
     * @param from_mode Current mode
     * @param to_mode Target mode
     * @param authorization_token Authorization token for the transition
     * @return True if transition is authorized and safe, false otherwise
     */
    bool validateModeTransitionAuthorization(AutopilotMode from_mode,
                                            AutopilotMode to_mode,
                                            const FunctionAuthorizationToken& authorization_token);

    /**
     * @brief Process pilot override within appropriate partition context
     * @param pilot_input Current pilot control inputs
     * @param aircraft_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode processPilotOverridePartitioned(const ControlCommands& pilot_input, 
                                              const AircraftState& aircraft_state);

    /**
     * @brief Monitor all partition health status
     * @return Map of partition health status by partition ID
     */
    std::map<uint32_t, PartitionHealthStatus> getPartitionHealthStatus() const;

    /**
     * @brief Handle partition isolation due to fault
     * @param partition_id Faulty partition identifier
     * @param reason Reason for isolation
     * @return Status code indicating success or failure
     */
    StatusCode handlePartitionFault(uint32_t partition_id, const std::string& reason);

    /**
     * @brief Generate comprehensive certification evidence
     * @return Map of certification evidence for DO-178C compliance
     */
    std::map<std::string, std::string> generatePartitioningCertificationEvidence() const;

    /**
     * @brief Enforce unauthorized interference prevention policies
     * @param source_partition Source partition attempting access
     * @param target_function Target function or mode
     * @param operation_type Type of operation being attempted
     * @return Status code indicating authorization result
     */
    StatusCode enforceInterferencePrevention(uint32_t source_partition,
                                            const std::string& target_function,
                                            const std::string& operation_type);

    /**
     * @brief Monitor and audit function call patterns for unauthorized interference
     * @return Status code indicating monitoring status
     */
    StatusCode monitorFunctionCallPatterns();

    /**
     * @brief Generate interference prevention audit log
     * @return Comprehensive audit log of authorization attempts and violations
     */
    std::vector<std::string> generateInterferenceAuditLog() const;

    // ARINC 653 Partition Integration (DR-AFDM-03)

    /**
     * @brief Initialize ARINC 653 partition integration for IMA platforms
     *
     * Implements DR-AFDM-03: The system shall implement software partitioning
     * per ARINC 653 if hosted on integrated modular avionics.
     *
     * @param enable_arinc653_mode Enable ARINC 653 partition-aware execution
     * @return Status code indicating success or failure
     */
    StatusCode initializeARINC653Partitioning(bool enable_arinc653_mode);

    /**
     * @brief Check if ARINC 653 partition mode is enabled
     * @return True if ARINC 653 mode is active
     */
    bool isARINC653ModeEnabled() const;

    /**
     * @brief Execute mode engagement using ARINC 653 partition-aware APIs
     *
     * When ARINC 653 mode is enabled, mode engagement is executed within
     * the appropriate partition context with temporal isolation and
     * budget enforcement.
     *
     * @param mode Mode to engage
     * @return Status code indicating success or failure
     */
    StatusCode engageModeARINC653(AutopilotMode mode);

    /**
     * @brief Execute pilot override processing using ARINC 653 partition-aware APIs
     *
     * @param pilot_input Current pilot control inputs
     * @param aircraft_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode processPilotOverrideARINC653(const ControlCommands& pilot_input,
                                            const AircraftState& aircraft_state);

    /**
     * @brief Execute flight director guidance using ARINC 653 partition-aware APIs
     *
     * @param aircraft_state Current aircraft state
     * @param guidance_output Output guidance commands
     * @return Status code indicating success or failure
     */
    StatusCode executeFlightDirectorGuidanceARINC653(const AircraftState& aircraft_state,
                                                     ControlCommands& guidance_output);

    /**
     * @brief Execute annunciation update using ARINC 653 partition-aware APIs
     *
     * @param mode Mode to annunciate
     * @param active Whether mode is active
     * @param armed Whether mode is armed
     * @return Status code indicating success or failure
     */
    StatusCode executeAnnunciationARINC653(AutopilotMode mode, bool active, bool armed);

    /**
     * @brief Get ARINC 653 partition adapter
     * @return Pointer to partition adapter (null if not initialized)
     */
    AFD_ARINC653_PartitionAdapter* getARINC653Adapter();

    /**
     * @brief Get ARINC 653 partition adapter (const version)
     * @return Const pointer to partition adapter (null if not initialized)
     */
    const AFD_ARINC653_PartitionAdapter* getARINC653Adapter() const;

    /**
     * @brief Generate ARINC 653 partition compliance report
     *
     * Generates DO-178C compliance evidence for DR-AFDM-03 verification
     *
     * @return Formatted compliance report
     */
    std::string generateARINC653ComplianceReport() const;

    /**
     * @brief Perform ARINC 653 partition certification tests
     * @return True if all certification tests pass
     */
    bool performARINC653CertificationTests();

private:
    bool isTransitionValid(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        FlightPhase validation_phase) const;
    
    /**
     * @brief Perform a mode transition
     * @param to_mode Target mode
     * @return Status code indicating success or failure
     */
    StatusCode performTransition(
        AutopilotMode to_mode,
        bool clear_pilot_override_on_commit = false,
        const char* transition_reason = "Pilot mode request committed");

    enum class EngagementSource {
        AUTOMATIC, PILOT, REVERSION, FMS_REVERSION, CLIMB_CAPTURE, DESCENT_CAPTURE
    };
    StatusCode engageModeUnlocked(AutopilotMode mode,
                                  EngagementSource source = EngagementSource::AUTOMATIC);
    StatusCode processPilotOverrideUnlocked(bool override_active);
    StatusCode processAdvancedPilotOverrideUnlocked(
        const ControlCommands& pilot_input,
        const AircraftState& aircraft_state);
    bool beginModeSelectionUnlocked(AutopilotMode mode, std::unique_lock<std::mutex>& lock);

    StatusCode buildModeEngagementStateUnlocked(AircraftState& state);

    FlightPhase engagementPhaseForStateUnlocked(const AircraftState& state) const;
    std::optional<FlightPhase> validatedEngagementPhaseUnlocked(
        const AircraftState* observation = nullptr) const;

    StatusCode processTimingEnforcementUnlocked();

    StatusCode configureFMSMode(AutopilotMode mode);

    StatusCode checkModeReversionUnlocked(
        const std::map<SystemFailureType, FailureSeverity>& active_failures);
    StatusCode recordReversionResultUnlocked(
        StatusCode result, AutopilotMode target, TimePoint start, std::chrono::milliseconds limit);
    StatusCode validateSensorStateUnlocked(const AircraftState& state);
    bool isCriticalSensorStateValidForModeLogicUnlocked() const;
    StatusCode processFlightPhaseStateMachineUnlocked(
        const AircraftState& state,
        const ControlCommands* pilot_input = nullptr,
        bool* deferred_approach_engagement = nullptr);
    std::map<SystemFailureType, FailureSeverity>
    collectAutomaticReversionFailures(const AircraftState& state) const;
    void prepareReversionTarget(AutopilotMode target_mode,
                                const AircraftState& state);
    StatusCode executeModeReversionTransition(AutopilotMode from_mode,
                                               AutopilotMode to_mode);

    bool isHandoverAttitudeUsableUnlocked(const Attitude& attitude) const;
    void updateStoredHandoverAttitudeUnlocked(const AircraftState& state);
    StatusCode enforceHandoverDeadlineUnlocked();
    StatusCode startHandoverValidationUnlocked(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        const Attitude& baseline_attitude,
        std::optional<TimePoint> transition_sample = std::nullopt);
    StatusCode updateHandoverValidationUnlocked(const AircraftState& current_state);
    StatusCode completeHandoverValidationUnlocked();
    void cancelHandoverUnlocked(const char* reason);
    void finishHandoverTrackingUnlocked(bool passed);
    StatusCode superviseHandoverUnlocked(const AircraftState& state, bool advance_blend);
    StatusCode failHandoverUnlocked();
    StatusCode rejectHandoverTransitionUnlocked(AutopilotMode rejected_mode,
                                                AutopilotMode fallback_mode);

    StatusCode validateModeStatusIntegrityUnlocked(
        AutopilotMode active_mode,
        AutopilotMode active_vertical_mode,
        AutopilotMode active_lateral_mode,
        AutopilotMode armed_vertical_mode,
        AutopilotMode armed_lateral_mode,
        bool autopilot_engaged,
        bool flight_director_active,
        FlightPhase current_flight_phase,
        bool autothrottle_engaged,
        bool mode_transition_in_progress,
        ModeStatusMessage& message);

    void logSensorValidationFailure(
        const AFDMSensorInputValidator::ValidationResult& result,
        AutopilotMode active_mode);
    
    /**
     * @brief Notify of mode change
     * @param old_mode Previous mode
     * @param new_mode New mode
     */
    void notifyModeChange(AutopilotMode old_mode, AutopilotMode new_mode,
                          TimePoint transition_time = std::chrono::steady_clock::now());
    void announceModeChange(AutopilotMode old_mode, AutopilotMode new_mode,
                            TimePoint transition_time = std::chrono::steady_clock::now());
    void cancelDirectorModeAlert();

    /**
     * @brief Update mode annunciations
     * @param mode Mode to update
     * @param active true if mode is active, false otherwise
     * @param armed true if mode is armed, false otherwise
     */
    void updateModeAnnunciation(AutopilotMode mode, bool active, bool armed,
                                TimePoint transition_time = std::chrono::steady_clock::now());

    // Aural Alert System Methods
    /**
     * @brief Initialize aural alert system with DO-178C timing validation
     * @return Status code indicating success or failure
     */
    StatusCode initializeAuralAlertSystem();

    /**
     * @brief Configure default mode alerts for all autopilot modes
     */
    void configureDefaultModeAlerts();

    /**
     * @brief Configure flight envelope protection alerts
     */
    void configureFEPAlerts();

    /**
     * @brief Configure stall protection alerts
     */
    void configureStallProtectionAlerts();

    /**
     * @brief Trigger custom autopilot alert with timing validation
     * @param message Alert message
     * @param priority Alert priority
     * @return Status code indicating success or failure
     */
    StatusCode triggerCustomAutopilotAlert(const std::string& message, AuralAlertPriority priority);

    /**
     * @brief Process aural alerts updates
     * @param dt Time step in seconds
     * @return Status code indicating success or failure
     */
    StatusCode processAuralAlerts(double dt);

    /**
     * @brief Trigger waypoint capture alert
     * @param waypoint_id Waypoint identifier
     */
    void triggerWaypointAlert(const std::string& waypoint_id);

    /**
     * @brief Trigger altitude alert
     * @param current_altitude Current altitude
     * @param target_altitude Target altitude
     * @param approaching True if approaching target
     */
    void triggerAltitudeAlert(double current_altitude, double target_altitude, bool approaching);

    /**
     * @brief Trigger speed alert
     * @param current_speed Current speed
     * @param limit_speed Speed limit
     * @param overspeed True if overspeed condition
     */
    void triggerSpeedAlert(double current_speed, double limit_speed, bool overspeed);

    /**
     * @brief Trigger bank angle alert
     * @param bank_angle Current bank angle
     */
    void triggerBankAngleAlert(double bank_angle);

    /**
     * @brief Get aural alert timing metrics
     * @return Map of aural alert metrics
     */
    std::map<std::string, double> getAuralAlertMetrics() const;

    /**
     * @brief Generate mode alert ID for tracking
     * @param mode Autopilot mode
     * @return Unique alert identifier
     */
    std::string generateModeAlertId(AutopilotMode mode);

    /**
     * @brief Get alert priority for autopilot mode
     * @param mode Autopilot mode
     * @return Alert priority
     */
    AuralAlertPriority getAlertPriorityForMode(AutopilotMode mode);

    /**
     * @brief Validate aural alert timing for DO-178C compliance
     * @return Status code indicating compliance status
     */
    StatusCode validateAuralAlertTiming();
    
    /**
     * @brief Process pending mode engagement requests with timing validation
     * @return Status code indicating success or failure
     */
    StatusCode processPendingModeRequests();
    
    /**
     * @brief Process pending annunciation updates with timing validation
     * @return Status code indicating success or failure
     */
    StatusCode processPendingAnnunciations();
    
    /**
     * @brief Validate mode engagement timing constraint
     * @param request_time Time when mode was requested
     * @return true if within timing constraint, false otherwise
     */
    bool isEngagementTimingValid(const std::chrono::steady_clock::time_point& request_time) const;

    // Flight Phase State Machine Private Methods
    
    /**
     * @brief Initialize flight phase transitions matrix
     */
    void initializeFlightPhaseTransitions();

    StatusCode initializeFormalStateMachineUnlocked();
    void configureFormalStateMachineCallbackUnlocked();
    
    /**
     * @brief Initialize mode isolation levels for interference prevention
     */
    void initializeModeIsolationLevels();
    
    /**
     * @brief Perform flight phase transition
     * @param target_phase Target flight phase
     * @param reason Reason for transition
     * @return Status code indicating success or failure
     */
    StatusCode performFlightPhaseTransition(FlightPhase target_phase, const std::string& reason);
    
    /**
     * @brief Evaluate automatic flight phase transitions based on aircraft state
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode evaluateAutomaticFlightPhaseTransitions(const AircraftState& state);

    /**
     * @brief Evaluate automatic autopilot mode transitions based on aircraft state
     *
     * Implements FR-AFDM-04: The system shall implement explicit transition rules
     * between modes including transitions from Climb to Cruise.
     *
     * This method monitors the aircraft state and automatically triggers mode
     * transitions when capture conditions are met. Currently supports:
     * - CLIMB to ALTITUDE_HOLD: When aircraft reaches target cruise altitude
     * - DESCENT to ALTITUDE_HOLD: When aircraft reaches target descent altitude
     *
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     *
     * @requirement FR-AFDM-04 Explicit transition rules between modes
     * @requirement PR-AFDM-02 Smooth control law handover during mode transitions
     */
    StatusCode evaluateAutomaticModeTransitions(const AircraftState& state);

    /**
     * @brief Check if altitude capture conditions are met for automatic transition
     *
     * Uses hysteresis based altitude capture logic to determine when the aircraft
     * has reached the target altitude and should transition from CLIMB/DESCENT
     * to ALTITUDE_HOLD mode.
     *
     * @param state Current validated aircraft measurement
     * @param target_altitude Target altitude in feet
     * @return True if capture conditions are met
     *
     * @requirement FR-AFDM-04 Explicit transition rules
     * @requirement PR-FCC-03 Altitude hold accuracy of plus or minus 50 ft
     */
    bool isAltitudeCaptureConditionMet(const AircraftState& state,
                                       Feet target_altitude) const;

    /**
     * @brief Check if aircraft state meets transition criteria
     * @param state Current aircraft state
     * @param transition Flight phase transition to validate
     * @return true if criteria are met, false otherwise
     */
    bool meetsTransitionCriteria(const AircraftState& state, const FlightPhaseTransition& transition) const;

    StatusCode validateEnvelopeConstraintsUnlocked(
        AutopilotMode mode,
        const AircraftState& current_state,
        double target_value);

    StatusCode validateModeCommandIntegrityUnlocked(
        AutopilotMode mode,
        const ControlCommands& command,
        const AircraftState& current_state);

    ModeTargetValidation validateModeTargetUnlocked(
        AutopilotMode mode,
        const ModeTarget& target,
        TimePoint now) const;

    ModeTargetKind inferModeTargetKindUnlocked(
        AutopilotMode mode,
        double target_value) const;

    StatusCode setModeTargetUnlocked(
        AutopilotMode mode,
        double target_value,
        ModeTargetSource source,
        TimePoint timestamp,
        ModeTargetKind kind = ModeTargetKind::UNSPECIFIED,
        std::optional<FMSPlanVersion> fms_plan_version = std::nullopt);

    bool isModeTargetUsableUnlocked(AutopilotMode mode) const;

    bool hasCurrentFMSLateralGuidanceUnlocked() const;
    bool hasCurrentFMSVerticalGuidanceUnlocked() const;

    bool isModeTargetRecordUsableUnlocked(
        AutopilotMode mode,
        double value,
        ModeTargetSource source,
        TimePoint timestamp,
        std::optional<FMSPlanVersion> fms_plan_version = std::nullopt) const;

    void setActiveModeUnlocked(
        AutopilotMode mode,
        const char* transition_reason = "AFDM mode state changed");
    friend class CoupledGoAroundSystem;
    GoAroundReference selectCoupledGoAroundReference(
        const CoupledGoAroundSystem* source, GoAroundReference reference, bool initiating);
    void releaseCoupledGoAroundReference(const CoupledGoAroundSystem* source);
    StatusCode completeCoupledGoAround(const CoupledGoAroundSystem* source,
                                      AutopilotMode next_mode, Feet captured_altitude);
    double getModeTargetUnlocked(
        AutopilotMode mode,
        double fallback = 0.0) const;

    double getVerticalGuidanceTargetUnlocked(
        AutopilotMode mode,
        double fallback = 0.0) const;

    bool hasConfiguredAltitudeCaptureTargetUnlocked() const;

    StatusCode initializeEngagementTargetUnlocked(
        AutopilotMode mode,
        const AircraftState& state);
    
    /**
     * @brief Update autopilot mode availability based on flight phase
     * @param phase Current flight phase
     */
    void updateModeAvailabilityForPhase(FlightPhase phase);
    
    /**
     * @brief Check if autopilot mode is valid for given flight phase
     * @param mode Autopilot mode to check
     * @param phase Flight phase to check against
     * @return true if mode is valid for phase, false otherwise
     */
    bool isModeValidForPhase(AutopilotMode mode, FlightPhase phase) const;

    /**
     * @brief Generate autopilot control commands based on current mode and state
     * @param state Current aircraft state
     * @return Control commands for current autopilot mode
     */
    ControlCommands generateAutopilotCommands(const AircraftState& state, AutopilotMode mode);
    StatusCode generateControlCommandsUnlocked(
        const AircraftState& state, const ControlCommands& pilot_input,
        ControlCommands& output_commands);
    bool modeTransitionInProgressUnlocked() const;
    AutopilotState getCurrentStateUnlocked() const;
    void reconcileCockpitModesUnlocked(AutopilotState& state) const;
    StatusCode publishCommandToFCCUnlocked(
        const ControlCommands& commands, AutopilotMode active_mode, const AutopilotState& state);
    void recordFlightDirectorCueUnlocked(const ControlCommands& commands,
                                         bool guidance_source_valid);

    double resolveApproachTargetHeading(const AircraftState& state) const;
    double resolveApproachTargetSpeed(const AircraftState& state) const;
    
    /**
     * @brief Handle override state changes from the override manager
     * @param state New override state
     */
    void handleOverrideStateChange(const OverrideState& state);

    StatusCode registerSchedulerTasksUnlocked();
    StatusCode disengageAllUnlocked(
        const char* transition_reason = "Autopilot disengagement");
    void unregisterSchedulerTasks();
    bool refreshScheduledState(std::unique_lock<std::mutex>& director_lock);
    void synchronizeFCCCommunicationLoss();
    void applyFCCCommunicationLossUnlocked(
        const AFDMCommunicationLossStatus& status, uint64_t current_authority);
    void invalidateScheduledApprovalUnlocked(const std::string& reason);
    StatusCode acceptScheduledAircraftStateUnlocked(const AircraftState& state);
    void storeScheduledStateUnlocked(AircraftState state);
    bool sampleApproachCaptureUnlocked(ApproachCaptureMonitor& monitor) const;
    bool refreshApproachCaptureUnlocked();
    void invalidateApproachCaptureUnlocked();
    StatusCode validateScheduledStateUnlocked();
    bool hasCurrentSensorValidationUnlocked() const;
    void queueScheduledPilotSampleUnlocked(const PilotInputSample& sample);
    StatusCode processPendingPilotOverrideSamplesUnlocked();
    StatusCode processScheduledHandoverInterlocksUnlocked();
    StatusCode processScheduledPilotOverrideSampleUnlocked(const PilotInputSample& sample);
    void runScheduledModeManager();
    void runScheduledFlightDirector();
    void runScheduledPilotInputProcessing();
    void runScheduledModeTransition();
    StatusCode runScheduledModeManagerBody();
    StatusCode runScheduledFlightDirectorBody();
    StatusCode runScheduledPilotInputProcessingBody();
    StatusCode runScheduledModeTransitionBody();
    StatusCode processInputsBody(const AircraftState& state,
                                 const ControlCommands& pilot_input);
    StatusCode requestFlightPhaseTransitionBody(FlightPhase target_phase);
    StatusCode updateFMSGuidanceBody(const AircraftState& state);
    StatusCode executeScheduledPartitioned(
        PartitionPrivilege required_privilege,
        AFDPartitionType arinc_partition_type,
        const char* task_name,
        const std::function<StatusCode()>& callback);

    // Current mode state
    AutopilotMode active_mode_;
    uint64_t mode_generation_{0U};
    FlightDirectorCueSnapshot flight_director_cue_{};
    const CoupledGoAroundSystem* coupled_go_around_source_ = nullptr;
    GoAroundReference go_around_reference_;
    std::optional<GoAroundReference> accepted_coupled_reference_;
    std::optional<GoAroundReference> outgoing_coupled_reference_;
    std::map<AutopilotMode, bool> armed_modes_;
    
    // Mode targets
    std::map<AutopilotMode, double> mode_targets_;
    std::map<AutopilotMode, bool> explicit_mode_targets_;
    std::map<AutopilotMode, ModeTarget> mode_target_records_;
    ModeTargetValidationConfig mode_target_validation_config_;
    uint64_t mode_target_sequence_number_{0U};
    
    // Valid mode transitions
    std::vector<ModeTransition> valid_transitions_;
    
    // Flight Phase State Machine
    FlightPhaseContext flight_phase_context_;
    std::vector<FlightPhaseTransition> valid_flight_phase_transitions_;
    std::map<FlightPhase, std::vector<AutopilotMode>> phase_mode_matrix_;

    // DR-AFDM-01: Formal State Machine Framework
    // Replaces manual state tracking with a formally verifiable state machine
    // providing compile time transition verification, guards, and certification evidence
    // AP_REQUIREMENT_TRACE: DR-AFDM-01, DR-AFDM-02, FR-AFDM-04
    std::unique_ptr<FlightPhaseStateMachine> formal_state_machine_;
    bool use_formal_state_machine_{true};
    AircraftState previous_aircraft_state_{};  // For event detection
    bool flight_phase_state_received_{false};
    bool flight_phase_context_authoritative_{false};

    // Automatic mode transition state for FR-AFDM-04
    AltitudeCaptureConfig altitude_capture_config_;     // Configuration for altitude capture
    AltitudeCaptureState altitude_capture_state_;       // Current state of altitude capture
    uint64_t automatic_mode_transition_count_{0};       // Counter for certification traceability

    // Flight phase change callback for FCC synchronization [FR-FCC-05]
    std::function<void(const FlightPhaseChangeEvent&)> flight_phase_change_callback_;

    std::shared_ptr<AFDMFCCCommandInterface> fcc_command_interface_;
    // A lost binding must never turn a connected director into a standalone display.
    bool fcc_confirmation_required_{false};
    bool mode_selection_pending_publication_{false};
    AutopilotMode announced_fcc_mode_{AutopilotMode::NONE};
    struct ConfirmedModeChange {
        AutopilotMode mode;
        TimePoint applied_at;
    };
    mutable std::array<ConfirmedModeChange, 64> confirmed_mode_changes_{};
    mutable std::size_t confirmed_mode_count_{0U};
    mutable StatusCode annunciation_error_{StatusCode::OK};
    uint64_t published_mode_generation_{0U};
    uint64_t first_mode_sequence_{0U};
    bool fcc_communication_loss_recovery_pending_{false};
    uint64_t last_fcc_loss_authority_generation_{0U};
    uint64_t last_fcc_loss_epoch_{0U};

    // Flight phase transition history for certification [DR-AFDM-02]
    std::vector<FlightPhaseChangeEvent> flight_phase_history_;
    static constexpr size_t MAX_FLIGHT_PHASE_HISTORY = 100;

    // Transition sequence counter for certification tracing
    uint64_t flight_phase_transition_sequence_{0};

    // Timing
    std::chrono::steady_clock::time_point last_mode_change_time_;
    bool mode_transition_has_occurred_{false};
    AircraftState scheduler_aircraft_state_{};
    ApproachCaptureMonitor approach_capture_monitor_;
    bool measured_approach_capture_{false};
    bool approach_capture_loss_pending_{false};
    PilotInputSample scheduler_pilot_input_{};
    std::optional<std::weak_ptr<const FlightControlComputer>> scheduler_state_source_;
    std::optional<AFDMSensorInputValidator::ValidationResult> scheduler_validation_;
    bool scheduler_input_valid_{false};
    bool scheduler_tasks_registered_{false};
    static constexpr std::size_t MAX_PENDING_PILOT_INPUTS = 64U;
    std::array<PilotInputSample, MAX_PENDING_PILOT_INPUTS> scheduler_pending_pilot_inputs_{};
    std::size_t scheduler_pending_pilot_input_count_{0U};
    std::array<bool, 7> partition_fault_handled_{};
    mutable std::mutex scheduler_registration_mutex_;
    std::mutex scheduled_state_refresh_mutex_;
    std::mutex scheduled_mode_mutex_;
    std::mutex scheduled_control_mutex_;
    
    // Mode engagement timing enforcement
    ModeEngagementRequest pending_mode_request_;
    uint64_t mode_request_sequence_{0U};
    std::chrono::steady_clock::time_point pilot_override_detection_time_;
    
    // Pilot override state
    bool pilot_override_active_;
    AutopilotMode pilot_override_source_mode_{AutopilotMode::NONE};

    class ModeTransitionFDRRecorder;
    std::unique_ptr<ModeTransitionFDRRecorder> mode_transition_fdr_recorder_;
    uint64_t mode_transition_record_sequence_{0U};
    
    // Advanced pilot override manager
    std::unique_ptr<PilotOverrideManager> override_manager_;
    
    // Mode annunciation manager
    std::unique_ptr<ModeAnnunciationManager> annunciation_manager_;
    
    // Mode transition handler
    std::unique_ptr<ModeTransitionHandler> mode_transition_handler_;
    
    // Warning and alert systems
    std::shared_ptr<WarningSystem> warning_system_;
    std::shared_ptr<AuralAlertSystem> aural_alert_system_;
    std::unique_ptr<AuralAlertTimingValidator> aural_timing_validator_;
    std::string director_mode_alert_id_;
    
    // Timing metrics for certification
    mutable std::map<std::string, double> timing_metrics_;
    
    // Control law handover validation
    ControlLawHandoverState handover_state_;
    bool handover_tracks_mode_transition_{false};
    TimePoint handover_observation_time_{};
    TimePoint handover_blend_time_{};
    
    // Flight envelope constraint validation
    EnvelopeConstraintValidation envelope_constraint_status_;
    
    // Mode command integrity validation
    ModeCommandIntegrityValidation command_integrity_status_;
    mutable std::map<std::string, double> command_integrity_metrics_;
    
    // Aircraft configuration
    AircraftConfiguration aircraft_config_;
    
    // FMS Integration
    std::shared_ptr<FMSAutopilotIntegration> fms_integration_;
    std::optional<LateralGuidanceCommand> fms_lateral_guidance_;
    std::optional<VerticalGuidanceCommand> fms_vertical_guidance_;
    TimePoint fms_lateral_guidance_timestamp_{};
    TimePoint fms_vertical_guidance_timestamp_{};
    
    // Mode Reversion Manager
    std::unique_ptr<ModeReversionManager> mode_reversion_manager_;
    bool mode_reversion_manager_initialized_{false};

    // Mode Conflict Detector (SR-AFDM-03)
    std::unique_ptr<AutopilotModeConflictDetector> mode_conflict_detector_;

    // Mode Engagement Interlock System (SR-AFDM-06)
    // Provides explicit interlocks preventing dangerous mode combinations
    // at the engagement level before any mode transition attempt
    std::unique_ptr<ModeEngagementInterlock> mode_engagement_interlock_;

    // Independent Sensor Input Validator (IR-AFDM-06)
    // Provides independent cross-check and reasonableness validation of sensor inputs
    // before using them for mode logic and flight director guidance computations
    std::unique_ptr<AFDMSensorInputValidator> sensor_input_validator_;

    // Last sensor validation result for quick access
    AFDMSensorInputValidator::ValidationResult last_sensor_validation_;
    bool sensor_validation_failure_logged_{false};

    std::unique_ptr<ModeStatusIntegrityValidator> mode_status_integrity_validator_;
    ModeStatusMessage last_mode_status_message_;
    StatusCode last_mode_status_integrity_status_{StatusCode::ERROR_NOT_INITIALIZED};
    std::atomic<uint64_t> mode_status_integrity_failure_count_{0};

    // Certification Test Manager
    std::unique_ptr<CertificationTestModeManager> certification_test_manager_;
    
    // Logical partitioning management
    std::unique_ptr<LogicalPartitionManager> partition_manager_;

    // ARINC 653 Partition Integration (DR-AFDM-03)
    std::shared_ptr<AFD_ARINC653_PartitionAdapter> arinc653_adapter_;
    bool arinc653_partitioning_required_{false};

    // VNAV Integration
    std::shared_ptr<VNAVPathFollowing> vnav_path_following_;
    std::shared_ptr<VNAVAutopilotIntegration> vnav_integration_;

    // Windshear Escape Guidance Integration (FR-AFDM-04)
    // Connects windshear escape guidance system for WINDSHEAR_ESCAPE mode
    // control law generation per FAA AC 120-41 and DO-178C DAL A requirements
    std::shared_ptr<WindshearEscapeGuidance> windshear_escape_guidance_;

    // Smooth Control Law Handover Validation
    std::unique_ptr<SmoothControlLawHandoverValidator> handover_validator_;

    // Handover validation configuration
    struct {
        bool enable_automatic_correction = false;
        bool generate_certification_reports = true;
    } config_;

    // Certification evidence tracking
    mutable std::map<std::string, std::string> certification_evidence_;

    // Unauthorized interference prevention
    mutable std::mutex interference_prevention_mutex_;
    std::map<AutopilotMode, FunctionIsolationLevel> mode_isolation_levels_;
    std::map<std::string, uint32_t> function_access_counters_;
    std::vector<std::string> interference_audit_log_;
    std::chrono::steady_clock::time_point last_pattern_analysis_time_;

    // Mode transition authorization tracking
    std::map<AutopilotMode, std::vector<uint32_t>> authorized_mode_requesters_;
    std::map<uint64_t, std::chrono::steady_clock::time_point> authorization_token_timestamps_;

    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Flight Director Mode Logic
 * 
 * Implements the high-level mode logic for the autopilot
 * 
 * DAL: B (hazardous failure condition)
 */
class ModeLogic {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit ModeLogic(const AircraftConfiguration& config);
    
    ~ModeLogic() = default;
    
    /**
     * @brief Initialize the mode logic
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Process the current state and mode to generate target values
     * @param state Current aircraft state
     * @param mode Current autopilot mode
     * @param target_value Target value for the mode
     * @return AutopilotCommands structure with target values for FCC
     */
    ControlCommands generateCommands(const AircraftState& state, AutopilotMode mode, double target_value);
    
    /**
     * @brief Check if the current state is valid for a specific mode
     * @param state Current aircraft state
     * @param mode Mode to check
     * @return true if valid, false otherwise
     */
    bool isStateValidForMode(const AircraftState& state, AutopilotMode mode) const;

private:
    // Specific mode logic functions
    ControlCommands generateAltitudeHoldCommands(const AircraftState& state, double target_altitude);
    ControlCommands generateHeadingHoldCommands(const AircraftState& state, double target_heading);
    ControlCommands generateApproachCommands(const AircraftState& state, double target_value);
    ControlCommands generateClimbCommands(const AircraftState& state, double target_vertical_speed);
    ControlCommands generateDescentCommands(const AircraftState& state, double target_vertical_speed);
    
    // FMS navigation mode logic functions
    ControlCommands generateLNAVCommands(const AircraftState& state, double target_heading);
    ControlCommands generateVNAVCommands(const AircraftState& state, double target_altitude);
    ControlCommands generateLNAVVNAVCommands(const AircraftState& state, double target_value);
    ControlCommands generateApproachLNAVCommands(const AircraftState& state, double target_heading);
    ControlCommands generateApproachVNAVCommands(const AircraftState& state, double target_altitude);
    
    // Aircraft configuration
    AircraftConfiguration aircraft_config_;
};

/**
 * @brief Mode-specific annunciation timing manager
 * 
 * Manages mode annunciations with strict timing compliance per DO-178C requirements.
 * Ensures all annunciations are displayed within 0.5 seconds as required.
 * 
 * DAL: B (hazardous failure condition) - annunciation failures could lead to pilot confusion
 */
class ModeAnnunciationManager {
public:
    using DisplayUpdateCallback = std::function<StatusCode(
        const ModeAnnunciation&, const ModeAnnunciationConfig&)>;

    /**
     * @brief Constructor
     */
    ModeAnnunciationManager();
    ~ModeAnnunciationManager();
    
    /**
     * @brief Initialize the annunciation manager with mode-specific configurations
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Process annunciation timing and update displays
     * @return Status code indicating success or failure
     */
    StatusCode processAnnunciationTiming();
    
    /**
     * @brief Request mode annunciation with priority and timing requirements
     * @param mode Mode to annunciate
     * @param active True if mode is active, false if deactivated
     * @param armed True if mode is armed
     * @param priority Annunciation priority level
     * @return Status code indicating success or failure
     */
    StatusCode requestModeAnnunciation(AutopilotMode mode, bool active, bool armed, 
                                     AnnunciationPriority priority = AnnunciationPriority::STATUS,
                                     TimePoint transition_time = std::chrono::steady_clock::now());

    int registerDisplayUpdateCallback(DisplayUpdateCallback callback);
    bool unregisterDisplayUpdateCallback(int callback_id);
    
    /**
     * @brief Get current annunciation status for a mode
     * @param mode Mode to query
     * @return Current annunciation status
     */
    ModeAnnunciation getModeAnnunciation(AutopilotMode mode) const;
    
    /**
     * @brief Get all active annunciations
     * @return Vector of active annunciations
     */
    std::vector<ModeAnnunciation> getActiveAnnunciations() const;
    
    /**
     * @brief Acknowledge annunciation (for modes requiring pilot acknowledgment)
     * @param mode Mode to acknowledge
     * @param sequence_number Sequence number for acknowledgment validation
     * @return Status code indicating success or failure
     */
    StatusCode acknowledgeModeAnnunciation(AutopilotMode mode, uint32_t sequence_number);
    
    /**
     * @brief Get timing performance metrics for certification
     * @return Map of timing metrics
     */
    std::map<std::string, double> getTimingMetrics() const;
    
    /**
     * @brief Configure mode-specific annunciation parameters
     * @param config Vector of mode-specific configurations
     * @return Status code indicating success or failure
     */
    StatusCode configureModeAnnunciations(const std::vector<ModeAnnunciationConfig>& config);
    
    /**
     * @brief Check if any annunciations have violated timing requirements
     * @return True if timing violations detected, false otherwise
     */
    bool hasTimingViolations() const;
    
    /**
     * @brief Get detailed timing violation report for certification analysis
     * @return Vector of timing violation details
     */
    std::vector<std::string> getTimingViolationReport() const;

    /**
     * @brief Get timing validator for explicit 0.5s validation
     * @return Pointer to timing validator (may be null if not initialized)
     */
    class ModeAnnunciationTimingValidator* getTimingValidator() { return timing_validator_.get(); }

    /**
     * @brief Get timing validator for explicit 0.5s validation (const version)
     * @return Const pointer to timing validator (may be null if not initialized)
     */
    const class ModeAnnunciationTimingValidator* getTimingValidator() const { return timing_validator_.get(); }

    /**
     * @brief Generate DO-178C Section 2.2 certification report for mode annunciation timing
     * @return Formatted certification report string
     */
    std::string generateDO178CCertificationReport() const;

    /**
     * @brief Check if system meets DO-178C 0.5s timing requirements
     * @return True if compliant, false otherwise
     */
    bool meetsDoTimingRequirements() const;

private:
    friend class AutopilotFlightDirector;
    StatusCode synchronizeFCCModes(const AutopilotState& state);
    StatusCode requestModeAnnunciationUnlocked(AutopilotMode mode, bool active, bool armed,
                                                AnnunciationPriority priority, TimePoint requested_at);
    bool fcc_confirmation_required_{false};

    struct PendingAnnunciationEvent {
        ModeAnnunciation snapshot;
        ModeAnnunciationConfig config;
        bool awaiting_receipt = false;
        bool finished = false;
        TimePoint retry_not_before{};
    };

    struct DisplayCallbackRegistration {
        explicit DisplayCallbackRegistration(DisplayUpdateCallback update_callback)
            : callback(std::move(update_callback)) {}

        std::mutex mutex;
        std::condition_variable condition;
        DisplayUpdateCallback callback;
        bool connected = true;
        bool active = false;
        std::thread::id active_thread;
    };

    static constexpr size_t MAX_PENDING_ANNUNCIATIONS = 256;

    /**
     * @brief Initialize default mode annunciation configurations
     */
    void initializeDefaultConfigurations();
    
    /**
     * @brief Process pending annunciation updates with timing validation
     * @return Status code indicating success or failure
     */
    StatusCode processPendingUpdates();
    
    using DisplayCallbacks = std::vector<std::shared_ptr<DisplayCallbackRegistration>>;
    static std::optional<StatusCode> dispatchToDisplays(
        const PendingAnnunciationEvent& event, const DisplayCallbacks& callbacks);
    bool finishAnnunciationLocked(const ModeAnnunciation& snapshot,
                                  const std::optional<TimePoint>& output);
    void recordViolationLocked(const ModeAnnunciation& annunciation, const char* reason,
                               bool deadline_violation);
    void appendViolationLocked(std::string message);

    /**
     * @brief Get priority-based timeout for annunciation type
     * @param priority Annunciation priority
     * @return Maximum allowed update time
     */
    std::chrono::milliseconds getPriorityTimeout(AnnunciationPriority priority) const;
    
    /**
     * @brief Generate timing violation report entry
     * @param annunciation Annunciation with timing violation
     * @return Formatted violation report string
     */
    std::string generateViolationReport(const ModeAnnunciation& annunciation) const;
    
    struct DeliveryCounts {
        uint64_t requested = 0;
        uint64_t confirmed_on_time = 0;
        double percentage() const {
            return requested == 0 ? 0.0 : 100.0 * confirmed_on_time / requested;
        }
    };
    std::array<DeliveryCounts, static_cast<size_t>(AnnunciationType::COMBINED) + 1> type_counts_{};
    std::array<DeliveryCounts, static_cast<size_t>(AnnunciationPriority::STATUS) + 1> priority_counts_{};

    bool meetsDoTimingRequirementsUnlocked() const;

    // Annunciation state
    std::map<AutopilotMode, ModeAnnunciation> mode_annunciations_;
    std::map<AutopilotMode, ModeAnnunciationConfig> mode_configs_;
    
    // Timing tracking
    std::map<std::string, double> timing_metrics_;
    std::deque<std::string> timing_violations_;
    uint32_t sequence_counter_;
    AutopilotMode last_mode_event_{AutopilotMode::NONE};

    std::vector<PendingAnnunciationEvent> pending_annunciation_events_;
    std::map<int, std::shared_ptr<DisplayCallbackRegistration>> display_update_callbacks_;
    int next_display_update_callback_id_{1};
    bool dispatch_in_progress_{false};

    // Explicit timing validator for DO-178C Section 2.2 compliance
    std::unique_ptr<class ModeAnnunciationTimingValidator> timing_validator_;

    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // AUTOPILOT_FLIGHT_DIRECTOR_H
