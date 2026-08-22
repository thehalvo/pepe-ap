#ifndef CROSS_SYSTEM_COORDINATION_FRAMEWORK_H
#define CROSS_SYSTEM_COORDINATION_FRAMEWORK_H

#include <memory>
#include <vector>
#include <map>
#include <chrono>
#include <functional>
#include <string>
#include <mutex>
#include <atomic>

#include "ap_types.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "autopilot_flight_director.h"
#include "sps_sensor_fusion_interface.h"
#include "certification.h"

namespace ap {

/**
 * @file cross_system_coordination_framework.h
 * @brief Cross System Coordination Framework for SPS, FEP, and FCC Integration
 *
 * This framework provides deterministic coordination between the three primary
 * flight critical systems: Stall Protection System (SPS), Flight Envelope
 * Protection (FEP), and Flight Control Computer (FCC). The coordination
 * protocols ensure safe, predictable behavior when multiple systems attempt
 * to influence control surfaces simultaneously.
 *
 * COORDINATION PROTOCOL OVERVIEW
 * ==============================
 *
 * The coordination protocol operates on a priority based arbitration model
 * with the following characteristics:
 *
 * 1. COMMAND FLOW HIERARCHY
 *    Sensor Data -> FCC Control Laws -> FEP Limits -> SPS Override -> Output
 *
 *    The FCC generates base control commands from pilot input and autopilot
 *    modes. FEP applies envelope limits to prevent exceedance. SPS provides
 *    final override authority for stall prevention. Each downstream system
 *    can only restrict or override upstream commands, never amplify them
 *    beyond safe limits.
 *
 * 2. SYSTEM ROLES AND RESPONSIBILITIES
 *
 *    FCC (Flight Control Computer):
 *    Base command generation at 50 Hz (20ms cycle per PR-FCC-01)
 *    Executes control laws for pitch, roll, yaw per FR-FCC-01
 *    Accepts commands from FEP and SPS as authority limits
 *    Never generates commands that exceed FEP or SPS limits
 *
 *    FEP (Flight Envelope Protection):
 *    Monitors speed, AoA, bank, pitch per FR-FEP-01 through FR-FEP-04
 *    Intervenes within 200ms of envelope exceedance per PR-FEP-01
 *    Provides graduated response proportional to limit proximity per FR-FEP-09
 *    Coordinates with SPS for stall boundary protection per SR-SP-03
 *
 *    SPS (Stall Protection System):
 *    Monitors AoA, airspeed trends, pitch rates per FR-SP-01 through FR-SP-03
 *    Activates stick shaker at warning threshold per PR-SP-01
 *    Commands stick pusher within 1 second of sustained exceedance per PR-SP-03
 *    Has ultimate override authority for pitch axis during stall conditions
 *
 * 3. TIMING REQUIREMENTS
 *
 *    FCC cycle time: 20ms maximum per PR-FCC-01
 *    FEP intervention: 200ms maximum per PR-FEP-01
 *    SPS stick pusher: 1000ms maximum per PR-SP-03
 *    Sensor data rate: 50 Hz minimum per IR-FCC-01
 *    Cross system coordination: 40ms maximum (framework configured)
 *
 * PRIORITY RULES
 * ==============
 *
 * Priority resolution follows strict numerical ordering where lower values
 * indicate higher priority. When multiple systems request control authority:
 *
 * Level 0 (CRITICAL_SAFETY): Immediate safety threats requiring instant response
 *    Includes: Active stick pusher, coffin corner escape, windshear escape
 *    Authority: 100% override, no blending
 *    Timing: Must complete within 20ms
 *
 * Level 1 (ENVELOPE_PROTECTION): Flight envelope limit enforcement
 *    Includes: Overspeed protection, overbank limiting, pitch limiting
 *    Authority: Graduated 0% to 100% based on proximity to limit
 *    Timing: Must intervene within 200ms per PR-FEP-01
 *
 * Level 2 (STALL_PROTECTION): Stall warning and prevention
 *    Includes: Stick shaker activation, AoA limiting, speed protection
 *    Authority: Graduated during warning, 90% during pusher per configuration
 *    Timing: Warning 3 seconds before stall per PR-SP-02
 *
 * Level 3 (MODE_MANAGEMENT): Autopilot mode execution
 *    Includes: ALT HOLD, HDG SEL, APP, GA mode commands
 *    Authority: 100% when no protection active, yields to higher priorities
 *    Timing: Mode engagement within 1 second per PR-AFDM-01
 *
 * Level 4 (OPTIMIZATION): Performance optimization
 *    Includes: Fuel efficiency, ride comfort, trajectory smoothing
 *    Authority: Only active when no other priorities engaged
 *    Timing: No strict requirements
 *
 * CONFLICT RESOLUTION
 * ===================
 *
 * Conflicts occur when two or more systems request incompatible control
 * authority on the same axis. The framework resolves conflicts using:
 *
 * 1. PRIORITY CASCADE
 *    Higher priority system always wins for authority allocation.
 *    Lower priority commands are scaled or suppressed accordingly.
 *    Example: SPS pusher active -> FCC pitch commands limited to
 *    commands that reduce AoA, opposite direction commands rejected.
 *
 * 2. AUTHORITY BLENDING
 *    For graduated protections, authority is blended based on activation
 *    level and proximity to limits. The blending function:
 *      final_cmd = (1 - blend_factor) * base_cmd + blend_factor * protection_cmd
 *    Where blend_factor increases from 0 to 1 as limits are approached.
 *
 * 3. AXIS INDEPENDENCE
 *    Each control axis (elevator, aileron, rudder) is resolved independently.
 *    SPS override on pitch does not affect FEP bank limiting or FCC roll
 *    commands, unless those commands would worsen the stall condition.
 *
 * 4. MULTI PROTECTION SCENARIOS
 *
 *    Coffin Corner (Stall + Overspeed):
 *    Both SPS and FEP overspeed active simultaneously.
 *    Resolution: Most restrictive limit applies per axis.
 *    Bank angle reduced further to decrease load factor.
 *    Pitch commands must satisfy both AoA and Mach limits.
 *
 *    High G Stall (Load Factor + Stall):
 *    Elevated load factor reduces stall margin.
 *    Resolution: SPS adjusts thresholds for current G loading.
 *    FEP load factor protection coordinates with SPS AoA limits.
 *    Bank angle limited to prevent further G increase.
 *
 *    Triple Protection (Three or more protections active):
 *    Resolution: Classify by severity, apply most restrictive limits.
 *    Authority allocated: 100% to highest severity protection.
 *    Other protections provide advisory limits only.
 *
 * 5. CONFLICT DETECTION
 *    Conflicts detected when:
 *    Two systems request opposite direction commands on same axis
 *    Command magnitude difference exceeds threshold (elevator 20%, aileron 15%, rudder 10%)
 *    Priority levels are equal (requires tiebreaker)
 *    Detection must occur within 50ms per SR-FCC-03 discrepancy requirement
 *
 * 6. TRANSIENT SUPPRESSION
 *    During conflict resolution and authority transitions:
 *    Rate limiting applied to prevent abrupt command changes
 *    Maximum authority change rate: 5 degrees per second for bank limits
 *    Hysteresis bands prevent oscillation at protection boundaries
 *    No uncommanded attitude changes exceeding 5 degrees per PR-AFDM-02
 *
 * CERTIFICATION COMPLIANCE
 * ========================
 *
 * This framework supports certification per:
 *    DO-178C DAL A for all coordination logic (SR-FEP-01, SR-SP-01)
 *    ARP4754A system integration requirements (CR-SYS-02)
 *    MC/DC coverage required for all decision paths (CR-SW-01)
 *
 * Traceability maintained via requirement tags throughout implementation.
 *
 * @requirement [SR-SP-03] Coordinate with or embed within broader Envelope Protection
 * @requirement [SR-SP-04] No conflicting commands between stall and other protection
 * @requirement [SR-FEP-05] No false protection activations causing loss of control
 * @requirement [CR-SYS-02] Interface requirements reflect system safety objectives
 */

/**
 * @brief Coordination priority levels for resolving conflicts between systems
 *
 * Priority levels are numerically ordered with 0 being highest priority.
 * When multiple systems request control authority, the system with the
 * lowest numerical priority value takes precedence. Equal priorities
 * are resolved using the most restrictive command principle.
 *
 * Priority assignment follows safety criticality:
 *    CRITICAL_SAFETY: Immediate hazard requiring instant response
 *    ENVELOPE_PROTECTION: Flight envelope boundary enforcement
 *    STALL_PROTECTION: Stall warning and prevention functions
 *    MODE_MANAGEMENT: Normal autopilot mode execution
 *    OPTIMIZATION: Non safety critical optimization functions
 *
 * @requirement [SR-SP-04] Priority ensures no conflicting commands
 * @requirement [SR-FEP-05] Priority prevents false activations
 */
enum class CoordinationPriority {
    CRITICAL_SAFETY = 0,      // Highest priority: stick pusher, escape maneuvers
    ENVELOPE_PROTECTION = 1,  // Envelope limits: speed, bank, pitch boundaries
    STALL_PROTECTION = 2,     // Stall functions: shaker, AoA limiting
    MODE_MANAGEMENT = 3,      // Autopilot modes: ALT HOLD, HDG SEL, APP, GA
    OPTIMIZATION = 4          // Performance: fuel efficiency, comfort (lowest)
};

/**
 * @brief Types of coordination events between SPS, FEP, and FCC
 *
 * Coordination events represent the discrete interactions between systems
 * that require framework mediation. Each event type triggers specific
 * resolution logic and has associated timing requirements.
 *
 * COMMAND_ARBITRATION: Multiple systems requesting different control outputs
 *    Typical scenario: FCC requests pitch up, SPS requests pitch down
 *    Resolution: Priority based with authority blending
 *    Timing: Must resolve within 40ms coordination limit
 *
 * SENSOR_DATA_FUSION: Systems report different sensor interpretations
 *    Typical scenario: FEP and SPS disagree on AoA value
 *    Resolution: Weighted average or most conservative selection
 *    Timing: Must resolve within single FCC cycle (20ms)
 *
 * MODE_TRANSITION: Autopilot mode change affects protection systems
 *    Typical scenario: Transition from CRUISE to APPROACH changes limits
 *    Resolution: Coordinated limit adjustment across all systems
 *    Timing: Mode engaged within 1 second per PR-AFDM-01
 *
 * PROTECTION_ACTIVATION: Protection system becoming active or inactive
 *    Typical scenario: FEP overspeed activates, notifies FCC and SPS
 *    Resolution: Authority redistribution per priority rules
 *    Timing: FEP within 200ms, SPS shaker with 3 second warning
 *
 * PRIORITY_RESOLUTION: Priority conflict requires tiebreaker
 *    Typical scenario: Two protections at same level activate together
 *    Resolution: Most restrictive command wins, or severity based
 *    Timing: Must resolve within 20ms to maintain FCC cycle
 *
 * TIMING_SYNCHRONIZATION: Systems drifting out of timing alignment
 *    Typical scenario: FCC cycle delayed, affecting FEP response window
 *    Resolution: Re sync at next cycle boundary, log violation
 *    Timing: Synchronization within 5ms acceptable jitter
 */
enum class CoordinationEventType {
    COMMAND_ARBITRATION,      // Arbitrating between conflicting commands
    SENSOR_DATA_FUSION,       // Coordinating sensor data interpretation
    MODE_TRANSITION,          // Managing mode transition coordination
    PROTECTION_ACTIVATION,    // Protection system activation coordination
    PRIORITY_RESOLUTION,      // Resolving priority conflicts
    TIMING_SYNCHRONIZATION    // Synchronizing timing between systems
};

/**
 * @brief Coordination state between SPS, FEP, and FCC systems
 *
 * Captures the current state of cross system coordination including
 * which systems are actively participating, the type of coordination
 * event being processed, and timing information for compliance tracking.
 *
 * The participating_systems field tracks which of FCC, FEP, SPS, and AFD
 * are involved in the current coordination event. During normal operation
 * all systems participate. During protection events, the triggering system
 * and affected systems are explicitly tracked.
 *
 * Timing fields support verification of DO-178C timing requirements:
 *    start_time: When coordination began (for latency measurement)
 *    last_update: Most recent state update (for timeout detection)
 *
 * @requirement [PR-FCC-01] Track coordination time against 20ms cycle
 * @requirement [PR-FEP-01] Track FEP intervention within 200ms
 */
struct CoordinationState {
    bool active;                                        // Coordination currently in progress
    CoordinationEventType type;                         // Type of event being coordinated
    std::chrono::steady_clock::time_point start_time;   // When coordination began
    std::chrono::steady_clock::time_point last_update;  // Most recent state update
    std::vector<std::string> participating_systems;     // Systems involved: FCC, FEP, SPS, AFD
    CoordinationPriority current_priority;              // Highest active priority level
    std::string description;                            // Human readable event description
};

/**
 * @brief Result of coordination between SPS, FEP, and FCC systems
 *
 * Contains the output of the coordination process including the final
 * arbitrated control commands, how authority was distributed among
 * systems, and which protections are currently active.
 *
 * AUTHORITY ALLOCATION
 * Authority is distributed as percentages (0.0 to 1.0) indicating each
 * system's contribution to the final command output:
 *
 *    Normal operation (no protection active):
 *      FCC: 1.0, FEP: 0.0, SPS: 0.0
 *
 *    FEP overspeed active (graduated):
 *      FCC: 0.3, FEP: 0.7, SPS: 0.0
 *
 *    SPS stick pusher active (override):
 *      FCC: 0.1 (min authority), FEP: 0.0, SPS: 0.9
 *
 *    Coffin corner (FEP + SPS both active):
 *      FCC: 0.1, FEP: 0.45, SPS: 0.45 (shared priority)
 *
 * RESOLUTION STRATEGIES
 * The resolution_strategy field documents which conflict resolution
 * method was applied:
 *    "priority_cascade": Higher priority system took full authority
 *    "authority_blending": Graduated blending based on activation level
 *    "most_restrictive": Multiple protections, most limiting command selected
 *    "severity_scaled": Authority scaled by conflict severity level
 *    "no_conflict": Single system active, no resolution needed
 *
 * @requirement [SR-FCC-05] Continue valid commands without transient disruptions
 * @requirement [SR-FCC-07] No uncommanded movements exceeding 2 degrees
 */
struct CoordinationResult {
    bool success;                                       // True if coordination completed successfully
    ControlCommands coordinated_commands;               // Final arbitrated control commands
    std::map<std::string, double> authority_allocation; // System -> authority percentage (0.0 to 1.0)
    std::vector<std::string> active_protections;        // List of active protection identifiers
    std::chrono::microseconds coordination_latency;     // Time taken for coordination
    std::string resolution_strategy;                    // Method used: priority_cascade, blending, etc.
};

/**
 * @brief Sensor coordination data for reconciling readings across SPS, FEP, and FCC
 *
 * When SPS, FEP, and FCC receive sensor data from the Sensor Interface and
 * Data Fusion subsystem, slight differences may exist due to processing
 * timing or filtering differences. This structure captures how sensor
 * values are arbitrated across systems.
 *
 * ARBITRATION METHODS
 * The framework supports multiple sensor arbitration strategies:
 *
 *    "weighted_average": Weighted mean based on system confidence
 *    "median_select": Middle value from all system readings
 *    "most_conservative": Value that triggers protection earliest
 *    "primary_source": Single authoritative source (typically SIF)
 *    "voting": Majority agreement required, outliers rejected
 *
 * CONFIDENCE LEVELS
 * Confidence ranges from 0.0 (no confidence) to 1.0 (full confidence):
 *    0.9 to 1.0: All systems agree within noise margin
 *    0.7 to 0.9: Minor disagreement, weighted average reliable
 *    0.5 to 0.7: Significant disagreement, conservative value used
 *    Below 0.5: Major disagreement, sensor fault suspected
 *
 * @requirement [FR-SIF-05] Flag invalid or spurious sensor data
 * @requirement [PR-SIF-05] Flag invalid data within 200ms
 */
struct SensorCoordinationData {
    std::string sensor_type;                            // Sensor type: AoA, airspeed, altitude, etc.
    std::map<std::string, double> system_readings;      // System -> sensor value (FCC, FEP, SPS readings)
    double arbitrated_value;                            // Final coordinated sensor value
    double confidence_level;                            // Confidence in arbitrated value (0.0 to 1.0)
    std::string arbitration_method;                     // Method used for arbitration
    std::chrono::steady_clock::time_point timestamp;    // When arbitration was performed
};

/**
 * @brief Cross system coordination request from SPS, FEP, or FCC
 *
 * A coordination request is submitted when a system needs to influence
 * control authority or notify other systems of a state change. The
 * framework processes requests in priority order and applies the
 * appropriate conflict resolution strategy.
 *
 * REQUEST SUBMISSION PROTOCOL
 *
 * 1. System detects condition requiring coordination (protection activation,
 *    command conflict, sensor disagreement)
 *
 * 2. System creates CoordinationRequest with:
 *    requesting_system: Identifier (FCC, FEP, SPS, AFD)
 *    event_type: Category of coordination needed
 *    priority: Requested priority level for this event
 *    requested_commands: Control commands the system wants to execute
 *    sensor_data: Relevant sensor values informing this request
 *    max_response_time: Deadline for coordination completion
 *    context: Description for logging and certification tracing
 *
 * 3. Framework arbitrates request against other active requests
 *
 * 4. Framework returns CoordinationResult with final commands
 *
 * TIMING REQUIREMENTS BY SYSTEM
 *    FCC requests: max_response_time typically 10ms (half cycle margin)
 *    FEP requests: max_response_time up to 100ms (half intervention window)
 *    SPS requests: max_response_time up to 50ms (critical safety)
 *
 * @requirement [SR-FCC-03] Detect discrepancies within 100ms
 * @requirement [PR-FEP-01] Initiate override within 200ms
 */
struct CoordinationRequest {
    std::string requesting_system;                      // System ID: FCC, FEP, SPS, AFD
    CoordinationEventType event_type;                   // Type of coordination event
    CoordinationPriority priority;                      // Requested priority level
    ControlCommands requested_commands;                 // Control commands this system wants
    std::map<std::string, double> sensor_data;          // Sensor values informing request
    std::chrono::milliseconds max_response_time;        // Deadline for coordination completion
    std::string context;                                // Description for logging and tracing
};

/**
 * @brief Base interface for system coordinators (FCC, FEP, SPS, AFD)
 *
 * Each system that participates in cross system coordination must implement
 * this interface to enable the framework to query state, request authority
 * transfers, and process coordination events. The interface provides a
 * uniform contract for coordination regardless of the underlying system.
 *
 * IMPLEMENTATION REQUIREMENTS
 *
 * FCC Implementation (FCCCoordinator):
 *    getSystemId(): Returns "FCC"
 *    getCurrentPriority(): MODE_MANAGEMENT normally, CRITICAL_SAFETY during faults
 *    getTimingConstraints(): 20ms per PR-FCC-01
 *    canYieldAuthority(): Yields to FEP and SPS, never below 10% (min_authority)
 *
 * FEP Implementation (FEPCoordinator):
 *    getSystemId(): Returns "FEP"
 *    getCurrentPriority(): ENVELOPE_PROTECTION when active, OPTIMIZATION otherwise
 *    getTimingConstraints(): 200ms per PR-FEP-01
 *    canYieldAuthority(): Yields only to CRITICAL_SAFETY priority
 *
 * SPS Implementation (SPSCoordinator):
 *    getSystemId(): Returns "SPS"
 *    getCurrentPriority(): STALL_PROTECTION during shaker, CRITICAL_SAFETY during pusher
 *    getTimingConstraints(): 100ms for shaker, 1000ms for pusher per PR-SP-03
 *    canYieldAuthority(): Never yields during pusher activation
 *
 * AUTHORITY TRANSFER PROTOCOL
 * When the framework requests authority yield via canYieldAuthority():
 *    1. System evaluates current state and safety constraints
 *    2. Returns true if safe to yield requested percentage
 *    3. Framework proceeds with authority redistribution
 *    4. System adjusts internal command generation accordingly
 *
 * @requirement [SR-FCC-05] Continue valid commands from healthy channels
 * @requirement [SR-SP-07] Prevent inadvertent stick pusher activation
 */
class ISystemCoordinator {
public:
    virtual ~ISystemCoordinator() = default;

    /**
     * @brief Get the system identifier
     * @return System identifier string: FCC, FEP, SPS, or AFD
     */
    virtual std::string getSystemId() const = 0;

    /**
     * @brief Get current system priority based on operational state
     *
     * Priority changes dynamically based on system state:
     *    FCC: MODE_MANAGEMENT normally, CRITICAL_SAFETY during faults
     *    FEP: ENVELOPE_PROTECTION when active, OPTIMIZATION otherwise
     *    SPS: STALL_PROTECTION during shaker, CRITICAL_SAFETY during pusher
     *
     * @return Current coordination priority level
     */
    virtual CoordinationPriority getCurrentPriority() const = 0;

    /**
     * @brief Process coordination request from another system
     *
     * Called when another system requires this system to participate in
     * coordination. The system evaluates the request against its current
     * state and returns a result indicating compliance or conflict.
     *
     * @param request Coordination request from requesting system
     * @return Coordination result with this system's response
     */
    virtual CoordinationResult processCoordinationRequest(const CoordinationRequest& request) = 0;

    /**
     * @brief Get current system state for coordination decisions
     *
     * Returns state variables relevant to coordination:
     *    FCC: control_mode, cycle_time, cpu_utilization
     *    FEP: activation_level, active_limits, margin_to_limit
     *    SPS: protection_state, aoa_margin, stick_force
     *
     * @return Map of state variable name to current value
     */
    virtual std::map<std::string, double> getCoordinationState() const = 0;

    /**
     * @brief Check if system can yield authority to another system
     *
     * Authority yield is constrained by safety requirements:
     *    FCC must retain minimum 10% authority per DR-FCC-05
     *    FEP cannot yield during active protection
     *    SPS cannot yield during stick pusher activation
     *
     * @param to_system System identifier requesting authority
     * @param percentage Percentage of authority requested (0.0 to 1.0)
     * @return true if safe to yield, false if constrained
     */
    virtual bool canYieldAuthority(const std::string& to_system, double percentage) const = 0;

    /**
     * @brief Get timing constraints for this system
     *
     * Returns the maximum allowable coordination latency:
     *    FCC: 20ms (half of 40ms total loop delay per PR-FCC-02)
     *    FEP: 200ms (intervention window per PR-FEP-01)
     *    SPS: 100ms (faster than FEP for stall criticality)
     *
     * @return Maximum allowable coordination latency
     */
    virtual std::chrono::milliseconds getTimingConstraints() const = 0;
};

/**
 * @brief Cross System Coordination Framework for SPS, FEP, and FCC Integration
 *
 * Central coordinator that manages real time coordination between the Flight
 * Control Computer (FCC), Flight Envelope Protection (FEP), Stall Protection
 * System (SPS), and Autopilot Flight Director (AFD) to ensure coherent and
 * safe operation while meeting DO-178C timing requirements.
 *
 * ARCHITECTURE OVERVIEW
 *
 * The framework operates as a central hub connecting all flight critical systems.
 * Each system registers as an ISystemCoordinator implementation and participates
 * in the coordination protocol. The framework is invoked on every FCC cycle
 * (20ms) to arbitrate control authority and resolve conflicts.
 *
 *     +-------+     +-------+     +-------+     +-------+
 *     |  FCC  |     |  FEP  |     |  SPS  |     |  AFD  |
 *     +---+---+     +---+---+     +---+---+     +---+---+
 *         |             |             |             |
 *         v             v             v             v
 *     +---------------------------------------------------+
 *     |       CrossSystemCoordinationFramework            |
 *     |                                                   |
 *     |  Command Arbitration | Priority Resolution        |
 *     |  Sensor Fusion       | Authority Distribution     |
 *     |  Timing Validation   | Certification Tracking     |
 *     +---------------------------------------------------+
 *                           |
 *                           v
 *                   Coordinated Commands
 *
 * COORDINATION PROTOCOL SEQUENCE
 *
 * 1. FCC generates base commands from control laws (every 20ms)
 * 2. Framework queries all registered systems for current priority
 * 3. Framework collects coordination requests from active protections
 * 4. Conflicts detected by comparing requested commands across systems
 * 5. Priority resolution applied per CoordinationPriority ordering
 * 6. Authority distributed based on resolution strategy
 * 7. Commands blended according to authority allocation
 * 8. Timing validated against 40ms total coordination budget
 * 9. Final commands returned to FCC for output to actuators
 *
 * CONFLICT RESOLUTION STRATEGIES
 *
 * PRIORITY_CASCADE: Higher priority system takes full authority
 *    Applied when: CRITICAL_SAFETY active, or priority difference >= 2
 *    Result: authority_allocation[winner] = 1.0, others = 0.0
 *
 * AUTHORITY_BLENDING: Graduated authority based on activation level
 *    Applied when: ENVELOPE_PROTECTION or STALL_PROTECTION active
 *    Result: authority proportional to proximity to limit
 *
 * MOST_RESTRICTIVE: Multiple protections, most limiting command selected
 *    Applied when: Two or more protections at same priority level
 *    Result: Each axis uses command closest to center/neutral
 *
 * SENSOR_CONSENSUS: Sensor disagreement resolved by voting/averaging
 *    Applied when: SENSOR_DATA_FUSION event type
 *    Result: arbitrated_value using configured fusion method
 *
 * TIMING REQUIREMENTS AND VALIDATION
 *
 * The framework enforces strict timing to meet DO-178C requirements:
 *    max_coordination_latency: 40ms (configurable, matches PR-FCC-02)
 *    Per system constraints respected via ISystemCoordinator::getTimingConstraints()
 *    Timing violations logged and tracked in certification data
 *
 * CERTIFICATION DATA COLLECTION
 *
 * The framework continuously collects data for DO-178C certification:
 *    total_arbitrations: Count of coordination events processed
 *    successful_arbitrations: Events completing without error
 *    timing_compliant_arbitrations: Events within timing budget
 *    system_yields: Count of authority yields by system
 *    priority_activations: Count by priority level
 *    average_latency_ms, max_latency_ms: Latency statistics
 *
 * Key responsibilities:
 *    Command arbitration between conflicting systems
 *    Sensor data fusion and distribution across systems
 *    Priority based conflict resolution per documented rules
 *    Timing synchronization and validation against requirements
 *    Certification compliance tracking for DO-178C and ARP4754A
 *
 * @requirement [SR-SP-03] SPS coordinates with broader envelope protection
 * @requirement [SR-SP-04] No conflicting commands between protection systems
 * @requirement [CR-SYS-02] Interface requirements reflect safety objectives
 * @requirement [PR-FCC-02] Total loop delay no more than 40ms
 *
 * DAL: A (critical for system integration per ARP4754A allocation)
 */
class CrossSystemCoordinationFramework {
public:
    /**
     * @brief Configuration for the coordination framework
     */
    struct Configuration {
        std::chrono::milliseconds max_coordination_latency;
        bool enable_predictive_coordination;
        bool enable_timing_validation;
        bool enable_certification_tracking;
        double min_authority_threshold;

        Configuration()
            : max_coordination_latency(40)
            , enable_predictive_coordination(true)
            , enable_timing_validation(true)
            , enable_certification_tracking(true)
            , min_authority_threshold(0.1) {}
    };

    /**
     * @brief Constructor
     * @param config Framework configuration
     */
    explicit CrossSystemCoordinationFramework(const Configuration& config = Configuration());

    ~CrossSystemCoordinationFramework() = default;

    /**
     * @brief Register a system for coordination
     * @param coordinator System coordinator implementation
     * @return Status code
     */
    StatusCode registerSystem(std::shared_ptr<ISystemCoordinator> coordinator);

    /**
     * @brief Coordinate control commands across all systems
     * @param base_commands Base commands (typically from FCC)
     * @param state Current aircraft state
     * @return Coordinated result
     */
    CoordinationResult coordinateCommands(
        const ControlCommands& base_commands,
        const AircraftState& state);

    /**
     * @brief Coordinate sensor data across systems
     * @param sensor_type Type of sensor data
     * @param readings Map of system -> sensor reading
     * @return Coordinated sensor data
     */
    SensorCoordinationData coordinateSensorData(
        const std::string& sensor_type,
        const std::map<std::string, double>& readings);

    /**
     * @brief Notify framework of mode transition
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @param initiating_system System initiating transition
     * @return Status code
     */
    StatusCode notifyModeTransition(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        const std::string& initiating_system);

    /**
     * @brief Get current coordination state
     * @return Current coordination state
     */
    CoordinationState getCurrentState() const;

    /**
     * @brief Get coordination history
     * @return Vector of past coordination states
     */
    std::vector<CoordinationState> getCoordinationHistory() const;

    /**
     * @brief Check if framework meets timing requirements
     * @return true if all timing requirements are met
     */
    bool meetsTimingRequirements() const;

    /**
     * @brief Get performance metrics
     * @return Map of metric name -> value
     */
    std::map<std::string, double> getPerformanceMetrics() const;

    /**
     * @brief Generate coordination report for certification
     * @return Detailed coordination report
     */
    std::string generateCoordinationReport() const;

    /**
     * @brief Enable/disable specific coordination
     * @param system_id System identifier
     * @param enabled true to enable, false to disable
     */
    void setSystemCoordinationEnabled(const std::string& system_id, bool enabled);

    /**
     * @brief Set coordination strategy
     * @param strategy Strategy identifier
     */
    void setCoordinationStrategy(const std::string& strategy);

    /**
     * @brief Register callback for coordination events
     * @param callback Callback function
     */
    void registerCoordinationCallback(
        std::function<void(const CoordinationState&)> callback);

private:
    /**
     * @brief Arbitrate between conflicting commands from SPS, FEP, and FCC
     *
     * Command arbitration follows this algorithm:
     * 1. Sort requests by priority (lowest numerical value first)
     * 2. For each control axis (elevator, aileron, rudder):
     *    a. Identify all systems requesting authority on this axis
     *    b. If single system, use that command directly
     *    c. If multiple systems at same priority, apply most_restrictive
     *    d. If multiple systems at different priorities, higher wins
     * 3. Apply rate limiting to prevent abrupt command changes
     * 4. Validate final commands against safety limits
     *
     * @param requests Vector of coordination requests from registered systems
     * @param state Current aircraft state for context
     * @return Arbitrated control commands for output
     */
    ControlCommands arbitrateCommands(
        const ControlCommands& base_commands,
        const std::vector<CoordinationRequest>& requests,
        const AircraftState& state);

    /**
     * @brief Apply priority based resolution to detected conflicts
     *
     * Priority resolution follows CoordinationPriority ordering:
     *    CRITICAL_SAFETY (0) takes 100% authority, no blending
     *    ENVELOPE_PROTECTION (1) takes 70 to 100% based on activation
     *    STALL_PROTECTION (2) takes 30 to 90% based on protection state
     *    MODE_MANAGEMENT (3) receives remaining authority after protections
     *    OPTIMIZATION (4) only active when no other priorities present
     *
     * When two systems have equal priority (e.g., FEP bank + FEP pitch):
     *    Each axis resolved independently
     *    Both systems retain their requested authority on their axis
     *
     * @param conflicts Vector of (system_id, request) pairs in conflict
     * @return Resolution result with authority allocation
     */
    CoordinationResult applyPriorityResolution(
        const std::vector<std::pair<std::string, CoordinationRequest>>& conflicts);

    /**
     * @brief Fuse sensor data from SPS, FEP, and FCC using configured method
     *
     * Sensor fusion methods:
     *    "weighted_average": Sum(value * weight) / Sum(weight)
     *    "median_select": Sort values, return middle
     *    "most_conservative": Value triggering earliest protection
     *    "primary_source": Use designated authoritative source
     *    "voting": Majority required, outlier rejected
     *
     * Confidence calculation:
     *    1.0 if all readings within 1% of each other
     *    Decreases proportionally to spread of readings
     *    Below 0.5 triggers sensor disagreement alert
     *
     * @param readings Map of system_id -> sensor reading
     * @param method Fusion method string
     * @return Pair of (fused_value, confidence_level)
     */
    std::pair<double, double> fuseSensorData(
        const std::map<std::string, double>& readings,
        const std::string& method);

    /**
     * @brief Validate timing constraints against DO-178C requirements
     *
     * Timing validation checks:
     *    Coordination duration < max_coordination_latency (40ms default)
     *    Per system constraints via getTimingConstraints()
     *    FCC: 20ms, FEP: 200ms, SPS: 100ms
     *
     * Violations are logged and counted in certification data but do not
     * block command output (safety requires continuing operation).
     *
     * @param start_time When coordination began
     * @return true if all timing requirements met
     */
    bool validateTiming(std::chrono::steady_clock::time_point start_time) const;

    /**
     * @brief Update performance metrics after coordination
     * @param result Coordination result to record
     */
    void updateMetrics(const CoordinationResult& result);

    /**
     * @brief Record coordination event for certification audit trail
     * @param state Coordination state to record in history
     */
    void recordCoordinationEvent(const CoordinationState& state);

    /**
     * @brief Detect conflicts between systems requesting control authority
     *
     * Conflict detection criteria:
     *    Two systems request opposite direction commands on same axis
     *    Command magnitude difference exceeds threshold:
     *       Elevator: 20% of range (ELEVATOR_CONFLICT_THRESHOLD)
     *       Aileron: 15% of range (AILERON_CONFLICT_THRESHOLD)
     *       Rudder: 10% of range (RUDDER_CONFLICT_THRESHOLD)
     *    Two systems at same priority level
     *
     * @param requests Map of system_id -> coordination request
     * @return Vector of (system_a, system_b) pairs in conflict
     */
    std::vector<std::pair<std::string, std::string>> detectConflicts(
        const std::map<std::string, CoordinationRequest>& requests);

    /**
     * @brief Calculate authority distribution across SPS, FEP, and FCC
     *
     * Authority calculation follows these rules:
     * 1. Total authority across all systems sums to 1.0
     * 2. Higher priority systems receive proportionally more authority
     * 3. Minimum authority thresholds enforced (FCC never below 10%)
     * 4. During conflicts, authority shifted to resolving system
     *
     * Distribution formula:
     *    base_authority[i] = 1.0 / (priority[i] + 1)
     *    normalized_authority[i] = base_authority[i] / sum(base_authority)
     *    final_authority[i] = max(normalized_authority[i], min_threshold[i])
     *
     * @param priorities Map of system_id -> current priority level
     * @param conflicts Vector of (system_a, system_b) conflict pairs
     * @return Map of system_id -> authority percentage (0.0 to 1.0)
     */
    std::map<std::string, double> calculateAuthorityDistribution(
        const std::map<std::string, CoordinationPriority>& priorities,
        const std::vector<std::pair<std::string, std::string>>& conflicts);

    /**
     * @brief Apply predictive coordination based on aircraft state trends
     *
     * Predictive coordination anticipates protection needs based on:
     *    Rate of approach to envelope limits
     *    Current trajectory extrapolation
     *    Historical activation patterns
     *
     * This allows smoother transitions by beginning authority transfer
     * before protection fully activates, reducing transient disruptions
     * per SR-FCC-07 uncommanded movement limits.
     *
     * @param state Current aircraft state with rates
     * @param commands Current control commands
     * @return Predictively adjusted commands
     */
    ControlCommands applyPredictiveCoordination(
        const AircraftState& state,
        const ControlCommands& commands);

    // Configuration
    Configuration config_;
    std::string coordination_strategy_;

    // Registered systems
    std::map<std::string, std::shared_ptr<ISystemCoordinator>> systems_;
    std::map<std::string, bool> system_enabled_;

    // Current state
    CoordinationState current_state_;
    std::vector<CoordinationState> coordination_history_;
    std::atomic<bool> coordination_active_;

    // Performance tracking
    std::map<std::string, double> performance_metrics_;
    std::chrono::steady_clock::time_point last_coordination_time_;
    size_t total_coordinations_;
    size_t timing_violations_;

    // Sensor fusion state
    std::map<std::string, SensorCoordinationData> latest_sensor_data_;

    // Callbacks
    std::vector<std::function<void(const CoordinationState&)>> callbacks_;

    // Thread safety
    mutable std::mutex mutex_;

    /**
     * @brief Certification data for DO-178C and ARP4754A compliance
     *
     * Tracks metrics required for certification evidence:
     *    total_arbitrations: All coordination events processed
     *    successful_arbitrations: Events completing without errors
     *    timing_compliant_arbitrations: Events within 40ms budget
     *    system_yields: Count of authority yields per system
     *    priority_activations: Activation count per priority level
     *    average_latency_ms: Mean coordination latency
     *    max_latency_ms: Worst case coordination latency
     *
     * This data supports:
     *    CR-SW-03: Verification artifacts traceable to requirements
     *    CR-PT-03: HIL results demonstrating real time compliance
     *    VR-FCC-03: Latency tests confirming 20ms cycle time
     */
    struct CertificationData {
        size_t total_arbitrations;                              // All events processed
        size_t successful_arbitrations;                         // Events without errors
        size_t timing_compliant_arbitrations;                   // Events within timing budget
        std::map<std::string, size_t> system_yields;            // Authority yields per system
        std::map<CoordinationPriority, size_t> priority_activations;  // Count per priority level
        double average_latency_ms;                              // Mean coordination latency
        double max_latency_ms;                                  // Worst case latency observed
    } cert_data_;
};

/**
 * @brief Factory to create coordination framework
 * @param config Configuration
 * @return Unique pointer to framework
 */
std::unique_ptr<CrossSystemCoordinationFramework> createCoordinationFramework(
    const CrossSystemCoordinationFramework::Configuration& config =
        CrossSystemCoordinationFramework::Configuration{});

} // namespace ap

#endif // CROSS_SYSTEM_COORDINATION_FRAMEWORK_H
