#ifndef FLIGHT_CONTROL_COMPUTER_H
#define FLIGHT_CONTROL_COMPUTER_H

#include "ap_types.h"
#include "pilot_input_sample.h"
#include "aircraft_state_publisher.h"
#include "aircraft_configuration.h"
#include "physical_channel_separation.h"
#include "cockpit_display_status_interface.h"
#include "control_laws.h"
#include "fcc_memory_protection_controller.h"
#include "fcc_memory_protection_storage.h"
#include "fcc_control_law_bit.h"  // For DR-FCC-06 deep control law verification
#include "actuator_deep_bit.h"  // For DR-FCC-06 deep actuator verification
#include "fcc_safe_state.h"  // For SR-FCC-05 automatic safe state recovery
#include "fep_safety_allocation.h"  // For DesignAssuranceLevel [DR-FCC-04, CR-PT-05]
#include "jitter_analysis.h"
#include "mode_transition_fdr_logger.h"  // For DR-AFDM-02 mode transition logging
#include "sensor_reasonableness_bounds.h"
#include "watchdog_monitor.h"
#include "wcet_analysis_tools.h"
#include "execution_budget.h"
#include "fcc_safety_event_recorder.h"
#include "afdm_fcc_command_interface.h"
#include "protection_command_arbiter.h"
#include "processor_utilization_meter.h"
#include "hal/board_support_package.h"
#include "hal/platform/platform_hal.h"
#include <array>
#include <atomic>
#include <bitset>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <new>
#include <optional>
#include <string>
#include <thread>
#include <utility>

namespace autopilot {
namespace arinc653 {
class ActiveHealthMonitor;
}
}

namespace ap {

class MultiFCCHardwareArchitecture;
struct FCCChannelVote;

enum class FCCActuatorSource : uint8_t { NONE, CHANNEL_VOTE, SAFE_STATE };

// Set only after at least one actuator path accepted each required surface.
struct FCCActuatorDelivery {
    FCCActuatorSource source = FCCActuatorSource::NONE;
    uint32_t channel_mask = 0;  // Each set bit identifies a contributor to the accepted vote.
    uint32_t actuator_path_mask = 0;  // Each set bit identifies a manager that accepted the frame.
    uint32_t actuator_fault_mask = 0;  // Each set bit identifies a manager that missed the frame.
    int actuator_channel = -1;
    uint64_t cycle_id = 0;
    uint64_t input_sequence = 0;
    TimePoint sample_time{};
    TimePoint command_time{};
    TimePoint accepted_at{};
    TimePoint valid_until{};
    FEPInterventionDeliveryToken fep_intervention_token{};
};

struct FCCProtectedSensorMemory {
    SensorData current;
    std::array<SensorData, 2> channels{};
    size_t channel_count = 0;
    SensorData previous{};
    std::array<SensorData, 2> previous_channels{};
    bool rejected = false;
    std::atomic<bool> publication_required{false};
    uint64_t publication_sequence = 0;
    TimePoint publication_timestamp{};
};

struct alignas(4096) FCCProtectedActuatorMemory {
    ControlCommands commands;
    ControlCommands autopilot_commands;
    FCCActuatorDelivery delivery;
};

struct alignas(4096) FCCProtectedFailsafeMemory {
    SafeStateBehavior behavior;
    std::atomic<bool> failsafe_mode{false};
    std::atomic<bool> memory_protection_failure_handled{false};
    std::atomic<bool> safe_state_initialized{false};
    std::atomic<bool> control_recovery_ready{false};
    std::atomic<uint64_t> safe_state_entry_count{0};
    std::atomic<uint64_t> safe_state_recovery_count{0};
};

static_assert(sizeof(FCCProtectedActuatorMemory) <= 4096,
              "FCC actuator protection storage must fit one aligned region");
static_assert(sizeof(FCCProtectedFailsafeMemory) <= 4096,
              "FCC failsafe protection storage must fit one aligned region");

static_assert(std::atomic<double>::is_always_lock_free,
              "FCC real time metrics require lock free double atomics");
static_assert(std::atomic<TimePoint>::is_always_lock_free,
              "FCC watchdog progress timestamp requires lock free atomics");

enum class FCCModeAuthorityOwner : uint8_t {
    FCC = 0,
    AFDM = 1
};

// Forward declarations
class ControlLawManager;
class RedundancyManager;
class FaultDetector;
class FlightEnvelopeProtection;
class StallProtectionSystem;
class FCCFEPCoordinationModule;
class AFDSPSCoordinationModule;
class FEPStallProtectionCoordinator;
class ControlSurfaceMixer;
class ControlSurfaceActuatorManager;
class FCCFMSNavigationInterface;
class CockpitDisplayStatusInterface;
class FEPDisplayStatusBuilder;
class PilotOverrideManager;
class AutopilotFlightDirector;
class AFDMFCCCommandInterface;
class FCCMemoryProtectionController;
struct FlightPhaseChangeEvent;
struct FCCVerticalCommand;  // Forward declaration for TCAS RA integration

// Hardware status enumeration
enum class HardwareStatus {
    NORMAL,
    DEGRADED,
    OVERHEATING,
    POWER_ISSUE,
    COMMUNICATION_FAULT,
    CRITICAL_FAILURE
};

// Power status enumeration
enum class PowerStatus {
    NORMAL,
    LOW_VOLTAGE,
    HIGH_VOLTAGE,
    UNSTABLE,
    FAILURE
};

// Built-in test result enumeration (from sensor BIT module)
enum class BITResult {
    PASS,
    FAIL,
    INCONCLUSIVE,
    NOT_EXECUTED
};

/**
 * @brief Current FCC hardware measurement and test state
 */
struct FCCHardwareHealth {
    HardwareStatus hardware_status = HardwareStatus::NORMAL;
    PowerStatus power_status = PowerStatus::NORMAL;
    double memory_usage_percent = 0.0;
    double cpu_temperature_c = 0.0;
    bool memory_measurement_valid = false;
    bool temperature_measurement_valid = false;
    bool power_measurement_valid = false;
    bool communication_measurement_valid = false;
    bool memory_test_passed = false;
    bool processor_test_passed = false;
    bool io_test_passed = false;
    bool board_test_passed = false;
};

/**
 * @brief Pilot input integration mode for FR-FCC-06 compliance
 *
 * Defines how pilot inputs are integrated with autopilot commands
 * according to the defined control laws.
 */
enum class PilotInputIntegrationMode {
    AUTOPILOT_ONLY,      // No pilot input - pure autopilot control
    PILOT_ONLY,          // No autopilot - pure manual control
    BLENDED,             // Blending during transition (graceful handover)
    AUTOPILOT_WITH_CWS,  // Control wheel steering - pilot commands rate changes
    PILOT_WITH_STABILITY // Manual with stability augmentation
};

/**
 * @brief Pilot input state for control input integration per FR-FCC-06
 *
 * Tracks the current pilot input state and override status
 * for integration with autopilot commands.
 */
struct PilotInputState {
    // Raw pilot control inputs
    ControlCommands raw_inputs;

    // Processed/filtered pilot inputs
    ControlCommands processed_inputs;

    std::bitset<PilotInputSample::axes.size()> available_axes{};
    bool manual_authority_required = false;
    bool manual_input_degraded = false;

    // Override detection flags
    bool override_active;           // Pilot is actively overriding
    bool transition_in_progress;    // Transitioning between AP and manual
    double transition_progress;     // 0.0 = full AP, 1.0 = full manual

    // Integration mode
    PilotInputIntegrationMode integration_mode;

    // Timing information
    PilotInputSample::ReceptionTimes received_at{};
    std::chrono::steady_clock::time_point last_input_time;
    std::chrono::steady_clock::time_point override_start_time;

    // Validation flags
    bool inputs_valid;
    bool timing_compliant;

    // Constructor with default values
    PilotInputState()
        : override_active(false)
        , transition_in_progress(false)
        , transition_progress(0.0)
        , integration_mode(PilotInputIntegrationMode::AUTOPILOT_ONLY)
        , inputs_valid(false)
        , timing_compliant(true) {}
};

/**
 * @brief Integrated control output from FR-FCC-06 processing
 *
 * Contains the final control commands after integrating pilot
 * inputs with autopilot commands according to control laws.
 */
struct IntegratedControlOutput {
    // Final integrated commands
    ControlCommands commands;

    // Source attribution
    double pilot_contribution;      // 0.0-1.0 pilot contribution
    double autopilot_contribution;  // 0.0-1.0 autopilot contribution

    // Control law compliance
    bool within_envelope_limits;
    bool rate_limited_applied;
    bool authority_limited_applied;

    // Integration mode used
    PilotInputIntegrationMode mode_used;

    // Timestamp
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief Mode transition tracking state for FCC diagnostics and FDR logging
 *
 * Tracks mode transitions at the FCC level for engagement status reporting
 * and flight data recorder logging per DR-AFDM-02 requirements.
 */
struct FCCModeTransitionState {
    bool transition_active = false;              // True while mode transition is in progress
    AutopilotMode from_mode = AutopilotMode::NONE;  // Mode being transitioned from
    AutopilotMode to_mode = AutopilotMode::NONE;    // Mode being transitioned to
    std::chrono::steady_clock::time_point start_time;  // When transition started
    std::chrono::steady_clock::time_point complete_time;  // When transition completed
    double duration_ms = 0.0;                    // Transition duration in milliseconds
    uint64_t sequence_number = 0;                // Unique sequence number for this transition
    bool timing_compliant = true;                // True if completed within 1 second (PR-AFDM-01)
    FlightPhase flight_phase = FlightPhase::CRUISE;  // Flight phase at transition

    void reset() {
        transition_active = false;
        from_mode = AutopilotMode::NONE;
        to_mode = AutopilotMode::NONE;
        duration_ms = 0.0;
        timing_compliant = true;
    }
};

/**
 * @brief Mode transition tracking metrics for certification and diagnostics
 */
struct FCCModeTransitionMetrics {
    uint64_t total_transitions = 0;              // Total number of mode transitions
    uint64_t successful_transitions = 0;         // Transitions completed within timing
    uint64_t timing_violations = 0;              // Transitions exceeding 1 second limit
    double max_transition_duration_ms = 0.0;     // Maximum observed transition duration
    double avg_transition_duration_ms = 0.0;     // Average transition duration
    double total_transition_duration_ms = 0.0;   // Sum for calculating average
    std::chrono::steady_clock::time_point last_transition_time;  // Time of last transition
};

/**
 * @brief Vertical command status for TCAS RA integration
 *
 * Provides status information about the current vertical control
 * command state, including TCAS Resolution Advisory mode status.
 */
struct VerticalCommandStatus {
    bool ra_mode_active = false;                 // True if TCAS RA mode is active
    bool vertical_mode_engaged = false;          // True if any vertical mode is engaged
    double current_vertical_rate = 0.0;          // Current commanded vertical rate (fpm)
    double target_vertical_rate = 0.0;           // Target vertical rate (fpm)
    bool command_accepted = false;               // True if last command was accepted
    std::chrono::steady_clock::time_point last_command_time;  // Time of last command
};

/**
 * @brief Flight Control Computer (FCC) class
 *
 * Implements the main real-time control loop for the autopilot system.
 * Meets requirements from section 1.1 to 1.4 of the specification.
 *
 * DAL: A (catastrophic failure condition)
 */
class FlightControlComputer {
    friend class BITScheduler;
    friend class FCCHardwareInstance;

public:
    /**
     * @brief Constructor
     * @param update_rate Control loop update rate in Hertz (nominally 50Hz)
     */
    explicit FlightControlComputer(Hertz update_rate = 50.0);
    explicit FlightControlComputer(const AircraftConfiguration& config,
                                   Hertz update_rate = 50.0);
    
    /**
     * @brief Destructor
     */
    virtual ~FlightControlComputer();
    
    /**
     * @brief Initialize the FCC
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize();

    /**
     * @brief Start the FCC control loop
     * @return Status code indicating success or failure
     */
    virtual StatusCode start();

    StatusCode startWithRTOS();

    /**
     * @brief Stop the FCC control loop
     * @return Status code indicating success or failure
     */
    virtual StatusCode stop();
    
    /**
     * @brief Set the active autopilot mode
     * @param mode The autopilot mode to set
     * @return Status code indicating success or failure
     */
    StatusCode setMode(AutopilotMode mode);

    FCCModeAuthorityOwner getModeAuthorityOwner() const;
    
    /**
     * @brief Get the current autopilot mode
     * @return Current autopilot mode
     */
    AutopilotMode getMode() const;
    
    // Fused measurements need the original publication and channel evidence.
    struct PublicationEvidence {
        uint64_t sequence_number;
        TimePoint published_at;
        const std::vector<SensorData>& channels;
    };

    StatusCode updateSensorData(
        const SensorData& data,
        std::optional<PublicationEvidence> evidence = std::nullopt);
    StatusCode updateSensorData(
        const AircraftStatePublication& publication,
        const std::vector<SensorData>& channel_data);
    StatusCode updateRedundantSensorData(
        const std::vector<SensorData>& channel_data,
        SensorData* accepted_sample = nullptr);

    // Independent sources must be in configured channel order.
    static constexpr auto maximum_publication_age = AircraftStatePublisher::maximum_control_state_age;
    StatusCode updatePublishedAircraftState(
        const AircraftStatePublication& publication,
        const std::vector<SensorData>& channel_data);
    StatusCode updateStallProtectionBackupInput(
        const SensorData& sensor_data,
        TimePoint airspeed_timestamp);
    void invalidateStallProtectionBackupInput();
    std::optional<AircraftState> getAirspeedWarningInput() const;
    std::optional<AircraftState> getPublishedAircraftState() const;
    std::optional<std::array<std::string, 2>> getConfiguredSensorSourceIds() const;
    StatusCode setMultiFCCHardwareArchitecture(
        std::shared_ptr<MultiFCCHardwareArchitecture> architecture);
    StatusCode setPhysicalChannelConfigurations(
        const std::vector<FCCPhysicalChannelConfiguration>& configurations);

    StatusCode updateFEPRedundantMonitoring(
        const std::vector<AircraftState>& channel_states);
    
    /**
     * @brief Get the current control commands
     * @return Current control commands
     */
    ControlCommands getControlCommands() const;
    FCCActuatorDelivery getActuatorDelivery() const;

    // The last FCC vote before pilot integration and protection.
    ControlCommands getAutopilotCommands() const;

    // The director pitch cue used by stall protection.
    Degrees getAutopilotPitchGuidance() const;

    // Evaluate a stopped simulation without publishing to the live output.
    ControlCommands evaluateSimulationCommands();
    
    /**
     * @brief Supply commands to a standalone, stopped FCC.
     * @return Access denied while running or connected to a director.
     */
    StatusCode setControlCommands(const ControlCommands& commands);
    
    /**
     * @brief Set automatic brake command
     * @param brake_command Brake command (0.0 to 1.0)
     * @return Status code indicating success or failure
     */
    StatusCode setAutoBrake(double brake_command);
    
    /**
     * @brief Get the FCC health status
     * @return true if FCC is healthy, false otherwise
     */
    virtual bool isHealthy() const;

    bool runBuiltInTest();

    /**
     * @brief Enter failsafe mode for fault injection testing
     * @requirement [VR-FCC-04] Fault injection test support
     *
     * Forces the FCC into a failsafe state where it stops producing
     * new control commands and holds last known good values.
     */
    void enterFailsafeMode();

    /**
     * @brief Exit failsafe mode and resume normal operation
     * @requirement [VR-FCC-04] Fault injection test support
     */
    void exitFailsafeMode();

    /**
     * @brief Check if FCC is in failsafe mode
     * @return true if in failsafe mode
     * @requirement [VR-FCC-04] Fault injection test support
     */
    bool isInFailsafeMode() const;

    // =====================================================================
    // SR-FCC-05: Automatic Safe State Recovery
    // =====================================================================

    /**
     * @brief Check if FCC is currently in safe state
     * @return true if in safe state
     * @requirement [SR-FCC-05] Continue providing valid control commands from healthy channels
     * @requirement [SR-FCC-09] Enter safe state upon multiple channel failures
     */
    bool isInSafeState() const;

    /**
     * @brief Attempt automatic recovery from safe state
     *
     * This method attempts to recover the FCC from safe state to normal
     * operation. Recovery is only attempted when channel health has been
     * restored and the system has been stable for the configured period.
     *
     * @return true if recovery was successful, false otherwise
     *
     * @requirement [SR-FCC-05] Continue operation without significant transient disruptions
     */
    bool attemptSafeStateRecovery();

    /**
     * @brief Get the current safe state phase
     * @return Current safe state phase
     * @requirement [SR-FCC-05] Safe state phase monitoring
     */
    SafeStatePhase getSafeStatePhase() const;

    /**
     * @brief Get the safe state entry condition that triggered the current safe state
     * @return Safe state entry condition
     * @requirement [SR-FCC-09] Safe state entry condition tracking
     */
    SafeStateEntryCondition getSafeStateEntryCondition() const;

    /**
     * @brief Get time spent in safe state
     * @return Duration in safe state
     * @requirement [SR-FCC-05] Safe state duration monitoring
     */
    std::chrono::steady_clock::duration getTimeInSafeState() const;

    /**
     * @brief Get the number of recovery attempts made
     * @return Number of recovery attempts
     * @requirement [SR-FCC-05] Recovery attempt tracking
     */
    int getSafeStateRecoveryAttemptCount() const;

    /**
     * @brief Get safe state monitor for direct access to monitoring functions
     * @return Pointer to FCCSafeStateMonitor instance
     * @requirement [SR-FCC-05] Safe state monitoring access
     */
    FCCSafeStateMonitor* getSafeStateMonitor() const;

    /**
     * @brief Get safe state manager for direct access to management functions
     * @return Pointer to FCCSafeStateManager instance
     * @requirement [SR-FCC-05] Safe state management access
     */
    FCCSafeStateManager* getSafeStateManager() const;

    /**
     * @brief Generate safe state certification report for SR-FCC-05 and SR-FCC-09
     * @return Formatted certification report string
     * @requirement [SR-FCC-05] Certification evidence
     * @requirement [SR-FCC-09] Certification evidence
     */
    std::string generateSafeStateCertificationReport() const;

    /**
     * @brief Configure safe state behavior
     * @param behavior Safe state behavior configuration
     * @requirement [SR-FCC-05] Safe state behavior configuration
     */
    void configureSafeStateBehavior(const SafeStateBehavior& behavior);

    /**
     * @brief Manually trigger safe state entry (for testing or manual activation)
     * @return true if safe state was entered
     * @requirement [SR-FCC-09] Manual safe state activation support
     */
    bool triggerManualSafeState();

    /**
     * @brief Get the current safe state control commands
     * @return Safe state control commands being applied
     * @requirement [SR-FCC-05] Safe state command monitoring
     */
    SafeStateControlCommands getSafeStateCommands() const;

    StatusCode connectARINC653HealthMonitor(
        autopilot::arinc653::ActiveHealthMonitor& health_monitor,
        const std::map<uint32_t, int>& partition_to_channel);

    void disconnectARINC653HealthMonitor();

    bool isARINC653HealthMonitorConnected() const;

    /**
     * @brief Get the current CPU utilization
     * @return Process CPU time as a percentage of one execution processor, capped at 100 percent
     */
    double getCpuUtilization() const;
    
    /**
     * @brief Get the last cycle execution time
     * @return Last cycle execution time in milliseconds
     */
    Milliseconds getLastCycleTime() const;

    /**
     * @brief Get the execution duration of the most recently completed cycle
     * @return Measured execution duration in milliseconds
     */
    Milliseconds getLastExecutionDuration() const;
    uint64_t getExecutionBudgetOverrunCount() const noexcept;
    Milliseconds getMaximumExecutionBudgetOverrun() const noexcept;
    bool tryReadSafetyEvent(FCCSafetyEvent& event) noexcept;
    uint64_t getDroppedSafetyEventCount() const noexcept;
    
    /**
     * @brief Set aircraft configuration
     * @param config Aircraft configuration
     */
    StatusCode setAircraftConfiguration(const AircraftConfiguration& config);
    AircraftConfiguration getAircraftConfiguration() const;
    
    /**
     * @brief Set target values for control laws
     * @param altitude Target altitude in feet (for altitude hold)
     * @param heading Target heading in degrees (for heading hold)
     * @param vertical_speed Target vertical speed in ft/min (for climb/descent)
     */
    void setTargets(Feet altitude, Degrees heading, double vertical_speed = 0.0);
    StatusCode setVerticalTargets(AutopilotMode mode, Feet altitude, double vertical_speed);
    
    /**
     * @brief Get altitude tracking accuracy
     * @return Altitude tracking error in feet
     */
    Feet getAltitudeTrackingError() const;
    
    /**
     * @brief Get heading tracking accuracy
     * @return Heading tracking error in degrees
     */
    Degrees getHeadingTrackingError() const;
    
    /**
     * @brief Get sensor to actuator latency
     * @return Latency in milliseconds, or NaN when no current accepted measurement exists
     */
    Milliseconds getInputToOutputLatency() const;
    
    /**
     * @brief Validate altitude hold accuracy meets ±50 ft requirement
     * @return true if altitude accuracy is within specification
     */
    bool validateAltitudeAccuracy() const;
    
    /**
     * @brief Validate heading hold accuracy meets ±2° requirement
     * @return true if heading accuracy is within specification
     */
    bool validateHeadingAccuracy() const;
    
    /**
     * @brief Validate input-to-output latency meets 40ms requirement
     * @return true if latency is within specification
     */
    bool validateLatencyRequirement() const;
    
    /**
     * @brief Validate CPU utilization meets 70% threshold requirement
     * @return true if CPU utilization is within specification
     */
    bool validateCpuUtilization() const;

    // =====================================================================
    // TCAS Resolution Advisory Vertical Control Commands
    // =====================================================================

    /**
     * @brief Set vertical command for TCAS RA mode
     * @param command FCCVerticalCommand containing target vertical rate and mode
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode setVerticalCommand(const FCCVerticalCommand& command);

    /**
     * @brief Get current vertical command status
     * @return VerticalCommandStatus with current vertical control state
     */
    virtual VerticalCommandStatus getVerticalCommandStatus() const;

    /**
     * @brief Get jitter statistics for the control loop
     * @param jitter_type Type of jitter to analyze
     * @return Jitter statistics
     */
    JitterStats getJitterStats(JitterType jitter_type = JitterType::ABSOLUTE) const;
    
    /**
     * @brief Validate jitter is within acceptable limits
     * @return true if jitter is within specification
     */
    bool validateJitterRequirements() const;
    
    /**
     * @brief Generate jitter report for the control loop
     * @param filename Output file name
     * @return true if report was generated successfully
     */
    bool generateJitterReport(const std::string& filename) const;

    /**
     * @brief Generate sensor timing compliance report
     * @param filename Output file name
     * @return true if report was generated successfully
     */
    bool generateSensorTimingReport(const std::string& filename) const;
    
    enum class EnvelopeUpdates { INLINE, SCHEDULED };
    void setFEP(std::shared_ptr<FlightEnvelopeProtection> fep,
                EnvelopeUpdates updates = EnvelopeUpdates::INLINE);
    
    /**
     * @brief Set stall protection system
     * @param sps Stall protection system
     */
    void setSPS(std::shared_ptr<StallProtectionSystem> sps);
    bool stallTaskOverdue() const noexcept;

    bool isStallProtectionSystemConnected(
        const StallProtectionSystem* sps) const;

    void setFCCFEPCoordinationModule(
        std::shared_ptr<FCCFEPCoordinationModule> coordinator);

    void setAFDSPSCoordinationModule(
        std::shared_ptr<AFDSPSCoordinationModule> coordinator);

    void setFEPStallProtectionCoordinator(
        std::shared_ptr<FEPStallProtectionCoordinator> coordinator);

    /**
     * @brief Set watchdog monitor for control loop monitoring
     *
     * Startup requires an active watchdog with a 50 ms timeout.
     * Configure a monitor before starting or pass nullptr to restore
     * the default software watchdog on the next start.
     */
    void setWatchdogMonitor(std::shared_ptr<WatchdogMonitor> watchdog);

    /**
     * @brief Get current watchdog status
     * @return WatchdogStatus containing current watchdog state
     */
    WatchdogStatus getWatchdogStatus() const;
    
    /**
     * @brief Get current flight phase
     * @return Current flight phase
     */
    FlightPhase getFlightPhase() const;
    
    /**
     * @brief Set flight phase manually
     * @param phase Flight phase to set
     */
    void setFlightPhase(FlightPhase phase);

    // =====================================================================
    // FR-FCC-05: Flight Phase Synchronization with AFD
    // =====================================================================

    /**
     * @brief Receive flight phase update from AFD [FR-FCC-05]
     *
     * Called by AFD (via callback) to synchronize flight phase state
     * between AFD and FCC. This ensures FCC uses the same flight phase
     * as determined by AFD's state machine.
     *
     * @param event Flight phase change event from AFD
     * @return Status code indicating success or failure
     *
     * @requirement FR-FCC-05 Accept high level mode commands from AFD
     */
    StatusCode onFlightPhaseChange(const FlightPhaseChangeEvent& event);

    /**
     * @brief Get the last received flight phase change event
     * @return Last flight phase change event from AFD
     */
    const FlightPhaseChangeEvent* getLastFlightPhaseEvent() const;

    /**
     * @brief Check if FCC flight phase is synchronized with AFD
     * @return True if FCC has received at least one phase update from AFD
     */
    bool isFlightPhaseSynchronized() const;

    /**
     * @brief Get flight phase synchronization statistics for certification
     * @return Map of synchronization metrics
     */
    std::map<std::string, double> getFlightPhaseSyncMetrics() const;

    // =====================================================================
    // Mode Transition Tracking for DR-AFDM-02 and Engagement Status
    // =====================================================================

    /**
     * @brief Check if a mode transition is currently in progress
     *
     * Returns true if the FCC is currently transitioning between autopilot
     * modes. This state is reported in the engagement status mode_transition bit.
     *
     * @return True if mode transition is active
     *
     * @requirement DR-AFDM-02 Log all mode transitions with timestamps
     */
    bool isModeTransitionActive() const;

    /**
     * @brief Get the current mode transition state
     *
     * Returns detailed state information about the current or most recent
     * mode transition for diagnostics and FDR logging.
     *
     * @return Current mode transition state
     *
     * @requirement DR-AFDM-02 Log all mode transitions for post flight analysis
     */
    FCCModeTransitionState getModeTransitionState() const;

    /**
     * @brief Get mode transition metrics for certification
     *
     * Returns accumulated metrics about mode transitions including counts,
     * timing statistics, and timing compliance status.
     *
     * @return Mode transition metrics
     *
     * @requirement DR-AFDM-02 Mode transition logging for certification
     * @requirement PR-AFDM-01 Mode engagement within 1 second
     */
    FCCModeTransitionMetrics getModeTransitionMetrics() const;

    /**
     * @brief Get elapsed time of current transition in milliseconds
     *
     * Returns how long the current mode transition has been in progress.
     * Returns 0 if no transition is active.
     *
     * @return Elapsed transition time in milliseconds
     *
     * @requirement PR-AFDM-01 Mode engagement within 1 second
     */
    double getModeTransitionElapsedTime() const;

    /**
     * @brief Set Flight Data Recorder interface for mode transition logging
     *
     * Configures the FDR interface for logging mode transition events
     * per DR-AFDM-02 requirements. When set, all mode transitions are
     * automatically logged to the FDR.
     *
     * @param fdr_interface Flight Data Recorder interface
     *
     * @requirement DR-AFDM-02 Log all mode transitions with timestamps
     */
    void setFlightDataRecorder(std::shared_ptr<FlightDataRecorderInterface> fdr_interface);

    /**
     * @brief Get Flight Data Recorder interface
     * @return Shared pointer to FDR interface (nullptr if not configured)
     */
    std::shared_ptr<FlightDataRecorderInterface> getFlightDataRecorder() const;

    /**
     * @brief Get mode transition FDR logger
     * @return Pointer to mode transition FDR logger (nullptr if not configured)
     */
    ModeTransitionFDRLogger* getModeTransitionFDRLogger() const;

    /**
     * @brief Generate mode transition compliance report for certification
     *
     * Generates a report containing mode transition statistics and
     * timing compliance status for DR-AFDM-02 and PR-AFDM-01 certification.
     *
     * @return Formatted compliance report string
     *
     * @requirement DR-AFDM-02 Mode transition logging for certification
     */
    std::string generateModeTransitionComplianceReport() const;

    /**
     * @brief Mark current mode transition as complete
     *
     * Called when a mode transition has completed (control outputs stable).
     * Records completion time and calculates transition duration.
     *
     * @requirement DR-AFDM-02 Log mode transition completion
     */
    void completeModeTransition();

    /**
     * @brief Get control surface mixer
     * @return Pointer to control surface mixer
     */
    ControlSurfaceMixer* getControlSurfaceMixer() const;

    ControlLawManager* getControlLawManager() const;

    RedundancyManager* getRedundancyManager() const;

    /**
     * @brief Get control surface actuator manager
     * @return Pointer to control surface actuator manager
     */
    ControlSurfaceActuatorManager* getControlSurfaceActuatorManager() const;

    StatusCode setControlSurfaceActuatorManager(
        std::shared_ptr<ControlSurfaceActuatorManager> manager);

    /**
     * @brief Get current control surface deflections
     * @return Current control surface deflections in degrees
     */
    struct ControlSurfaceDeflections getCurrentSurfaceDeflections() const;

    /**
     * @brief Set FMS navigation interface for direct FMS-FCC communication
     * @param fms_nav_interface FMS navigation interface instance
     */
    void setFMSNavigationInterface(std::shared_ptr<FCCFMSNavigationInterface> fms_nav_interface);

    /**
     * @brief Get FMS navigation interface
     * @return Shared pointer to FMS navigation interface
     */
    std::shared_ptr<FCCFMSNavigationInterface> getFMSNavigationInterface() const;

    /**
     * @brief Check if FMS navigation data is available and valid
     * @return True if FMS navigation guidance can be used
     */
    bool isFMSNavigationValid() const;

    /**
     * @brief Get cross-track error from FMS navigation
     * @return Cross-track error in nautical miles (positive = right of course)
     */
    double getFMSCrossTrackError() const;

    /**
     * @brief Get vertical deviation from FMS navigation
     * @return Vertical deviation in feet
     */
    double getFMSVerticalDeviation() const;

    /**
     * @brief Set cockpit display status interface for status transmission [IR-FCC-04]
     *
     * The cockpit display status interface transmits status and health
     * information to the cockpit display system at a minimum rate of 10 Hz
     * per requirement IR-FCC-04.
     *
     * @param display_status_interface Cockpit display status interface instance
     */
    void setCockpitDisplayStatusInterface(
        std::shared_ptr<CockpitDisplayStatusInterface> display_status_interface);

    /**
     * @brief Get cockpit display status interface
     * @return Shared pointer to cockpit display status interface
     */
    std::shared_ptr<CockpitDisplayStatusInterface> getCockpitDisplayStatusInterface() const;

    /**
     * @brief Check if cockpit display status transmission is compliant with IR-FCC-04
     * @return True if status is being transmitted at 10 Hz or higher
     */
    bool isCockpitDisplayStatusCompliant() const;

    /**
     * @brief Get the current display status data being transmitted
     * @return Current display status data
     */
    DisplayStatusData getCurrentDisplayStatus() const;

    /**
     * @brief Generate cockpit display status compliance report for IR-FCC-04
     * @return Compliance report string
     */
    std::string generateDisplayStatusComplianceReport() const;

    // =====================================================================
    // FR-FCC-06: Pilot Control Input Integration
    // =====================================================================

    /**
     * @brief Set pilot control inputs for integration with autopilot commands
     *
     * Implements FR-FCC-06: The system shall process pilot control inputs and
     * integrate them with autopilot commands according to the defined control laws.
     *
     * @param pilot_inputs Raw pilot control inputs from control column/wheel
     * @return Status code indicating success or failure
     *
     * @requirement FR-FCC-06 Pilot control input integration
     */
    StatusCode setPilotInputs(const ControlCommands& pilot_inputs);

    // Display observations carry their original local reception times.
    StatusCode setPilotInputSample(const PilotInputSample& sample);

    /**
     * @brief Supply mode and pitch guidance to a standalone FCC.
     * Surface fields are ignored. The FCC computes them each control cycle.
     *
     * @param autopilot_commands Control commands from autopilot
     * @param active_mode Currently active autopilot mode
     * @return Status code indicating success or failure
     *
     * @requirement FR-FCC-05 Accept high-level mode commands from AFD
     * @requirement FR-FCC-06 Integrate with autopilot commands
     */
    StatusCode setAutopilotCommands(const ControlCommands& autopilot_commands,
                                   AutopilotMode active_mode);

    void setAFDMCommandInterface(
        std::shared_ptr<AFDMFCCCommandInterface> command_interface);

    std::shared_ptr<AFDMFCCCommandInterface> getAFDMCommandInterface() const;

    bool isAFDMCommandInterfaceConnected() const;

    AFDMCommunicationLossStatus getAFDMCommunicationLossStatus() const;

    StatusCode processAFDMCommandInterface(TimePoint deadline = TimePoint::max());

    /**
     * @brief Set pilot override state from Autopilot Flight Director
     *
     * Receives override state from PilotOverrideManager via AFD for proper
     * command blending during pilot override transitions.
     *
     * @param override_active True if pilot override is active
     * @param transition_in_progress True if transitioning between AP and manual
     * @param transition_progress Progress (0.0 = AP, 1.0 = manual)
     * @return Status code indicating success or failure
     *
     * @requirement FR-FCC-06 Pilot control input integration
     */
    StatusCode setPilotOverrideState(bool override_active,
                                    bool transition_in_progress,
                                    double transition_progress);

    /**
     * @brief Set pilot input integration mode
     *
     * Configures how pilot inputs are integrated with autopilot commands.
     *
     * @param mode Integration mode to use
     * @return Status code indicating success or failure
     *
     * @requirement FR-FCC-06 Pilot control input integration
     */
    StatusCode setPilotInputIntegrationMode(PilotInputIntegrationMode mode);

    /**
     * @brief Get the configured blend. The integrated output reports the mode used.
     * @return Configured integration mode
     */
    PilotInputIntegrationMode getPilotInputIntegrationMode() const;

    /**
     * @brief Get current pilot input state
     * @return Current pilot input state including override status
     */
    PilotInputState getPilotInputState() const;

    /**
     * @brief Get integrated control output
     *
     * Returns the final integrated control commands after blending pilot
     * inputs with autopilot commands according to control laws.
     *
     * @return Integrated control output with attribution
     *
     * @requirement FR-FCC-06 Pilot control input integration
     */
    IntegratedControlOutput getIntegratedControlOutput() const;

    /**
     * @brief Process pilot inputs and integrate with autopilot commands
     *
     * Main integration function that implements FR-FCC-06. Called each control
     * cycle to process pilot inputs and integrate them with autopilot commands
     * according to the defined control laws and current integration mode.
     *
     * @param state Current aircraft state
     * @return Integrated control commands
     *
     * @requirement FR-FCC-06 Pilot control input integration
     */
    ControlCommands integrateControlInputs(const AircraftState& state);

    /**
     * @brief Set callback for pilot override state changes
     *
     * Registers a callback to be invoked when pilot override state changes.
     *
     * @param callback Function to call on state change
     */
    void setPilotOverrideCallback(
        std::function<void(bool override_active, double transition_progress)> callback);

    /**
     * @brief Get pilot input integration compliance status for certification
     * @return Map of compliance metrics for FR-FCC-06 verification
     */
    std::map<std::string, double> getPilotInputIntegrationMetrics() const;

    /**
     * @brief Generate FR-FCC-06 compliance report
     * @return Formatted compliance report string
     */
    std::string generatePilotInputIntegrationReport() const;

    /**
     * @brief Validate pilot input integration timing requirements
     *
     * Ensures pilot inputs are processed within timing constraints
     * per DO-178C requirements.
     *
     * @return True if timing requirements are met
     */
    bool validatePilotInputTiming() const;

    // =====================================================================
    // DR-FCC-05: Runtime Memory Protection Enforcement
    // =====================================================================

    /**
     * @brief Set memory protection controller for runtime protection [DR-FCC-05]
     *
     * Configures the memory protection controller that enforces runtime
     * memory protection via the MPU. Must be called before start().
     *
     * @param memory_protection Memory protection controller instance
     *
     * @requirement DR-FCC-05 Runtime memory protection enforcement
     */
    void setMemoryProtectionController(
        std::shared_ptr<FCCMemoryProtectionController> memory_protection);

    /**
     * @brief Set platform HAL for hardware access [DR-FCC-05]
     *
     * Provides the platform HAL which gives access to the Memory Protection
     * Unit hardware interface. Required for DR-FCC-05 compliance.
     *
     * @param platform_hal Platform HAL instance
     *
     * @requirement DR-FCC-05 Runtime memory protection enforcement
     */
    void setPlatformHAL(
        std::shared_ptr<autopilot::hal::platform::PlatformHAL> platform_hal);

    /**
     * @brief Set the board support package used by FCC hardware checks
     * @param bsp Board support package for the FCC hardware
     *
     * The package must be configured before initialize is called. The FCC
     * uses it for power, thermal, connector, watchdog, and board self tests.
     */
    void setBoardSupportPackage(
        std::shared_ptr<autopilot::hal::BoardSupportPackage> bsp);

    void setHardwareRequiredAtStartup(bool required);

    /**
     * @brief Get the board support package used by FCC hardware checks
     * @return Configured board support package, or an empty pointer
     */
    std::shared_ptr<autopilot::hal::BoardSupportPackage>
        getBoardSupportPackage() const;

    /**
     * @brief Sample and return current FCC hardware health
     * @return Current measurements and test state
     */
    FCCHardwareHealth getHardwareHealth();

    /**
     * @brief Get memory protection controller
     * @return Shared pointer to memory protection controller
     */
    std::shared_ptr<FCCMemoryProtectionController> getMemoryProtectionController() const;

    /**
     * @brief Check if memory protection is enabled and functioning [DR-FCC-05]
     * @return True if memory protection is active
     *
     * @requirement DR-FCC-05 Runtime memory protection enforcement
     */
    bool isMemoryProtectionEnabled() const;

    /**
     * @brief Get memory protection status for monitoring [DR-FCC-05]
     * @return Current memory protection status
     *
     * @requirement DR-FCC-05 Runtime memory protection enforcement
     */
    FCCMemoryProtectionStatus getMemoryProtectionStatus() const;

    /**
     * @brief Perform memory protection self-test [DR-FCC-05]
     * @return True if self-test passes
     *
     * @requirement DR-FCC-05 Runtime memory protection enforcement
     */
    bool performMemoryProtectionSelfTest();

    /**
     * @brief Generate DR-FCC-05 certification report
     * @return Formatted certification report string
     *
     * @requirement DR-FCC-05 Certification evidence
     */
    std::string generateMemoryProtectionReport() const;

    // =====================================================================
    // SR-SIF-05: Sensor Reasonableness Bounds Checking at FCC Input
    // =====================================================================

    /**
     * @brief Check if sensor reasonableness validation is enabled
     * @return True if sensor reasonableness bounds checking is active
     *
     * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
     */
    bool isSensorReasonablenessCheckEnabled() const;

    /**
     * @brief Get the last sensor reasonableness validation results
     * @return Map of parameter names to check results from last validation
     *
     * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
     */
    std::map<std::string, SensorReasonablenessBounds::ReasonablenessCheckResult>
        getLastReasonablenessResults() const;

    /**
     * @brief Get sensor reasonableness validation statistics
     * @return Map of statistic names to values for certification evidence
     *
     * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
     */
    std::map<std::string, double> getSensorReasonablenessStatistics() const;

    /**
     * @brief Generate SR-SIF-05 certification report
     * @return Formatted certification report string for DO-178C compliance
     *
     * @requirement SR-SIF-05 Certification evidence
     */
    std::string generateSensorReasonablenessReport() const;

    /**
     * @brief Get the sensor reasonableness bounds checker
     * @return Pointer to the SensorReasonablenessBounds instance
     *
     * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
     */
    SensorReasonablenessBounds* getSensorReasonablenessBounds() const;

    // =====================================================================
    // DR-FCC-04, CR-PT-05: WCET Analysis Execution and Reporting
    // =====================================================================

    /**
     * @brief WCET analysis result for FCC functions
     *
     * Contains the results of worst case execution time analysis for
     * individual FCC functions and the overall control loop.
     */
    struct FCCWCETResult {
        std::string function_name;
        double wcet_ns;                     // Worst case execution time in nanoseconds
        double wcet_bound_ns;               // Safe upper bound with safety margin
        double bcet_ns;                     // Best case execution time
        double average_ns;                  // Average execution time
        double measured_max_ns;             // Maximum measured execution time
        double requirement_ns;              // Timing requirement in nanoseconds
        bool meets_requirement;             // True if WCET bound meets requirement
        uint64_t sample_count;              // Number of samples analyzed
        std::chrono::system_clock::time_point analysis_timestamp;
    };

    /**
     * @brief WCET analysis report for DO-178C certification
     *
     * Contains WCET analysis results for all critical FCC functions
     * with certification evidence for DR-FCC-04 and CR-PT-05.
     */
    struct FCCWCETReport {
        std::chrono::system_clock::time_point report_timestamp;
        std::string report_id;
        DesignAssuranceLevel dal;

        // Overall control loop WCET
        FCCWCETResult control_loop_wcet;

        // Individual function WCETs
        std::map<std::string, FCCWCETResult> function_wcets;

        // Compliance status
        bool all_requirements_met;
        uint64_t total_violations;
        std::vector<std::string> non_compliant_functions;

        // Analysis method used
        std::string analysis_method;
        double confidence_level;
        double safety_margin;
    };

    /**
     * @brief Enable WCET analysis for FCC control loop [DR-FCC-04]
     *
     * Enables runtime WCET analysis and recording of execution times
     * for all critical FCC functions. Must be called before start().
     *
     * @param options WCET analysis options (uses DAL A defaults if not specified)
     * @return Status code indicating success or failure
     *
     * @requirement DR-FCC-04 Deterministic real time scheduling with WCET analysis
     */
    StatusCode enableWCETAnalysis(
        const WCETAnalysisTools::AnalysisOptions& options =
            WCETAnalysisTools::getDAL_A_Options());

    /**
     * @brief Disable WCET analysis
     * @return Status code indicating success or failure
     *
     * @requirement DR-FCC-04 WCET analysis control
     */
    StatusCode disableWCETAnalysis();

    /**
     * @brief Check if WCET analysis is enabled [DR-FCC-04]
     * @return True if WCET analysis is active
     *
     * @requirement DR-FCC-04 WCET analysis status
     */
    bool isWCETAnalysisEnabled() const;

    /**
     * @brief Perform WCET analysis for control loop [DR-FCC-04, CR-PT-05]
     *
     * Executes WCET analysis using configured analysis method and
     * returns results for the FCC control loop and all critical functions.
     *
     * @return WCET analysis result for the control loop
     *
     * @requirement DR-FCC-04 Worst case execution time analysis
     * @requirement CR-PT-05 WCET analysis for time critical functions
     */
    FCCWCETResult performWCETAnalysis();

    /**
     * @brief Perform WCET analysis for specific function [CR-PT-05]
     *
     * @param function_name Name of the function to analyze
     * @return WCET analysis result for the specified function
     *
     * @requirement CR-PT-05 WCET analysis for time critical functions
     */
    FCCWCETResult analyzeFunction(const std::string& function_name);

    /**
     * @brief Get current WCET statistics [DR-FCC-04]
     *
     * Returns current WCET statistics collected during runtime
     * for the FCC control loop.
     *
     * @return Map of metric names to values
     *
     * @requirement DR-FCC-04 WCET monitoring
     */
    std::map<std::string, double> getWCETStatistics() const;

    /**
     * @brief Get WCET violations count [DR-FCC-04]
     *
     * Returns the number of times the measured execution time
     * exceeded the WCET bound during runtime.
     *
     * @return Map of function names to violation counts
     *
     * @requirement DR-FCC-04 WCET violation tracking
     */
    std::map<std::string, uint64_t> getWCETViolations() const;

    /**
     * @brief Verify WCET requirements are met [CR-PT-05]
     *
     * Checks if all time critical FCC functions meet their
     * WCET requirements based on analyzed data.
     *
     * @return True if all WCET requirements are met
     *
     * @requirement CR-PT-05 WCET requirement verification
     */
    bool verifyWCETRequirements() const;

    /**
     * @brief Generate WCET certification report [DR-FCC-04, CR-PT-05]
     *
     * Generates a DO-178C compliant WCET analysis report containing
     * all required certification evidence for timing analysis.
     *
     * @return WCET report structure with all analysis results
     *
     * @requirement DR-FCC-04 Certification evidence
     * @requirement CR-PT-05 Certification evidence
     */
    FCCWCETReport generateWCETReport() const;

    /**
     * @brief Generate WCET certification report string [DR-FCC-04, CR-PT-05]
     *
     * Generates a formatted string report suitable for inclusion
     * in DO-178C certification documentation.
     *
     * @return Formatted certification report string
     *
     * @requirement DR-FCC-04 Certification evidence
     * @requirement CR-PT-05 Certification evidence
     */
    std::string generateWCETCertificationReport() const;

    /**
     * @brief Export WCET data to file [DR-FCC-04]
     *
     * Exports all collected WCET data and analysis results
     * to the specified file for certification evidence.
     *
     * @param filename Output file path
     * @return True if export was successful
     *
     * @requirement DR-FCC-04 Certification evidence export
     */
    bool exportWCETData(const std::string& filename) const;

    /**
     * @brief Register WCET requirement for function [CR-PT-05]
     *
     * Registers a timing requirement for a specific FCC function
     * that will be validated during WCET analysis.
     *
     * @param function_name Name of the function
     * @param max_time_ns Maximum allowed execution time in nanoseconds
     * @param dal Development assurance level
     *
     * @requirement CR-PT-05 WCET requirement registration
     */
    void registerWCETRequirement(
        const std::string& function_name,
        double max_time_ns,
        DAL dal = DAL::A);

    /**
     * @brief Get WCET analysis tools instance
     *
     * Returns pointer to the WCETAnalysisTools singleton for
     * advanced analysis and configuration.
     *
     * @return Pointer to WCETAnalysisTools instance
     */
    WCETAnalysisTools* getWCETAnalysisTools() const;

private:
    /**
     * @brief Main control loop function
     */
    void controlLoop();
    StatusCode startImpl(bool use_rtos_task);
    StatusCode setModeUnlocked(AutopilotMode mode);
    bool directorGuidanceCurrentUnlocked() const;
    void resetDirectorGuidanceUnlocked(uint64_t authority);
    void latchAFDMCommunicationLossUnlocked(uint64_t authority);
    void clearAFDMCommunicationLossUnlocked();
    void recordAFDMCommandFeedbackFailureUnlocked(StatusCode status);
    uint64_t synchronizeDirectorAuthorityUnlocked();
    void capturePendingTargetsUnlocked();
    FMSGuidanceTargets selectedGuidanceUnlocked() const;
    bool selectApproachGuidanceUnlocked(FMSGuidanceTargets& guidance,
                                        const AircraftState& state, TimePoint deadline);
    FCCChannelVote computeVotedCommands(
        const SensorData& sensor_data,
        const std::vector<SensorData>& channel_sensor_data,
        MultiFCCHardwareArchitecture* architecture,
        AutopilotMode mode,
        const FMSGuidanceTargets& guidance,
        uint32_t allowed_channels = UINT32_MAX,
        TimePoint deadline = TimePoint::max());
    bool deliveryCurrentUnlocked() const;
    TimePoint controlInputDeadline(const SensorData& input) const;
    bool controlInputFresh(const SensorData& input, TimePoint now) const;
    
    /**
     * @brief Process sensor data and update internal state
     * @param sensor_data Sensor data to process
     * @return Status code indicating success or failure
     */
    StatusCode processSensorData(const SensorData& sensor_data, TimePoint deadline);
    StatusCode acceptPublicationLocked(
        const AircraftStatePublication& publication,
        const std::vector<SensorData>& channel_data,
        const SensorData* input = nullptr);

    struct CycleProtection {
        std::shared_ptr<FlightEnvelopeProtection> fep;
        std::shared_ptr<StallProtectionSystem> sps;
        std::unique_lock<std::mutex> stall_observation;
        std::shared_ptr<FCCFEPCoordinationModule> coordinator;
        FEPInterventionDeliveryToken intervention_delivery_token{};
        TimePoint deadline{};
        bool update_failed = false;
        bool complete = false;
    };

    CycleProtection updateProtectionSystems(const AircraftState& state, uint32_t cycle_id,
                                            TimePoint deadline);
    void runScheduledStallProtection();
    double pilotColumnPositionUnlocked(TimePoint now) const;
    void updateAirspeedBackupProtection(uint32_t cycle_id, TimePoint deadline);
    void recordSPSUpdateResult(
        const std::shared_ptr<StallProtectionSystem>& sps,
        StatusCode status, uint32_t cycle_id, TimePoint deadline);

    ControlCommands applyProtectionCommands(
        const ControlCommands& commands,
        const AircraftState& state,
        CycleProtection& protection, uint32_t cycle_id,
        const ControlCommands* safe_fallback = nullptr);
    ControlCommands safeActuatorCommands(
        const AircraftState& state, CycleProtection& protection, uint32_t cycle_id);

    static SensorData normalizeSensorData(const SensorData& sensor_data);

    bool validateSensorReasonableness(const SensorData& sensor_data,
                                     SensorData& previous,
                                     bool* airspeed_accepted = nullptr);
    std::optional<AircraftState> directAirspeedBackupUnlocked(
        const SensorData& sample) const;

    bool isSensorDataStructurallyValid(const SensorData& sensor_data) const;
    
    /**
     * @brief Generate control commands based on current mode and state
     * @return Generated control commands
     */
    ControlCommands generateControlCommands();
    
    /**
     * @brief Check for failures and update health status
     */
    void performHealthCheck(uint32_t cycle_id, uint32_t available_channels, bool sensor_valid);
    bool hasHealthyControlStateUnlocked(uint32_t eligible_channels, bool allow_stopped = false) const;
    bool isHealthyForStartupBIT() const;
    bool isHealthyInternal(bool allow_stopped) const;
    uint32_t getEligibleControlChannelMask() const;
    bool healthSampleFreshUnlocked(TimePoint now) const;
    
    /**
     * @brief Perform comprehensive fault detection with cross-channel analysis
     * @param sensor_data Current sensor data
     * @param cycle_time_ms Current cycle execution time in milliseconds
     */
    void performComprehensiveFaultDetection(const SensorData& sensor_data,
        const ControlCommands& commands_snapshot, Milliseconds cycle_time_ms);
    
    // Hardware monitoring and BIT methods
    
    /**
     * @brief Validate current sensor data for validity and timing
     * @return true if sensor data is valid
     */
    bool validateCurrentSensorData();
    bool validateCurrentSensorDataUnlocked() const;

    StatusCode initializeHardwareInterfaces();
    StatusCode acceptSensorInput(
        const SensorData& selected, std::vector<SensorData>&& channels);
    bool sensorPayloadsFitTarget(const SensorData& sample) const;
    bool aircraftStatePayloadsFitTarget(const AircraftState& state) const;
    StatusCode storeProtectedSensorChannels(std::vector<SensorData>&& channels);
    std::vector<SensorData> copyProtectedSensorChannels() const;
    void clearProtectedSensorChannels();
    bool validatePublicationChannel(const SensorData& published, const SensorData& raw,
                                    std::size_t index);
    StatusCode updatePublishedChannelInput(const SensorData& published,
                                           const SensorData& channel_data);
    void recordSensorRejection(StatusCode status, std::optional<TimePoint> discrepancy_occurrence_time);
    void invalidateControlInputUnlocked();
    StatusCode rejectSensorInput(
        StatusCode status,
        std::optional<TimePoint> discrepancy_occurrence_time = std::nullopt);
    
    /**
     * @brief Check hardware status of FCC components
     * @return Hardware status enumeration
     */
    HardwareStatus checkHardwareStatus();
    
    /**
     * @brief Execute built-in tests for FCC components
     * @return BIT result enumeration
     */
    BITResult executeBuiltInTests(bool startup = false);
    
    /**
     * @brief Validate timing requirements are met
     * @return true if timing requirements are satisfied
     */
    bool validateTimingRequirements();
    
    // Hardware monitoring helper methods
    double getMemoryUsage();
    double getCpuTemperature();
    PowerStatus getPowerStatus();
    bool checkCommunicationInterfaces();
    
    // Individual BIT test methods
    bool executeMemoryTest();
    bool executeProcessorTest(bool startup);
    bool executeIOTest(bool startup);
    bool executeControlLawIntegrityTest();
    
    // Status string conversion helpers
    std::string hardwareStatusToString(HardwareStatus status);

    /**
     * @brief Internal pilot input integration (no lock)
     *
     * Called from control loop when data_mutex_ is already held.
     *
     * @param voted_commands Autopilot contribution from the redundant channels
     * @return Integrated control commands
     *
     * @requirement FR-FCC-06 Pilot control input integration
     */
    ControlCommands integrateControlInputsInternal(const ControlCommands& voted_commands);
    bool automaticControlEngagedUnlocked() const noexcept;
    bool manualAuthorityRequiredUnlocked() const noexcept;
    using PilotAxisMask = std::bitset<PilotInputSample::axes.size()>;
    PilotAxisMask availablePilotAxesUnlocked(TimePoint now) const noexcept;
    Milliseconds pilotInputAgeLimit() const noexcept;
    bool pilotInputCurrentUnlocked(TimePoint now) const noexcept;
    IntegratedControlOutput currentIntegratedOutputUnlocked(TimePoint now) const noexcept;
    std::string powerStatusToString(PowerStatus status);

    // Control loop parameters
    Hertz update_rate_;
    Milliseconds cycle_time_ms_;
    
    // Current mode and state
    AutopilotMode current_mode_;
    AutopilotMode active_lateral_mode_{AutopilotMode::NONE};
    AutopilotMode active_vertical_mode_{AutopilotMode::NONE};
    AutopilotMode armed_lateral_mode_{AutopilotMode::NONE};
    AutopilotMode armed_vertical_mode_{AutopilotMode::NONE};
    FlightPhase afdm_current_flight_phase_{FlightPhase::TAXI};
    bool afdm_mode_status_valid_{false};
    bool flight_phase_authoritative_{false};
    bool afdm_autopilot_engaged_{false};
    bool afdm_flight_director_active_{false};
    bool afdm_autothrottle_engaged_{false};
    bool afdm_mode_transition_in_progress_{false};
    FCCProtectedObjectMemory<AircraftState> current_state_memory_{};
    AircraftState& current_state_ = current_state_memory_.value;

    // Mode transition tracking for DR-AFDM-02 and engagement status reporting
    FCCModeTransitionState mode_transition_state_;
    FCCModeTransitionMetrics mode_transition_metrics_;
    std::atomic<uint64_t> mode_transition_sequence_{0};

    // Mode transition timing constants (PR-AFDM-01)
    static constexpr double MODE_TRANSITION_TIMEOUT_MS = 1000.0;  // 1 second max per PR-AFDM-01
    static constexpr double MODE_TRANSITION_SETTLE_TIME_MS = 100.0;  // Settling time before complete

    // FDR logging integration for mode transitions (DR-AFDM-02)
    std::shared_ptr<FlightDataRecorderInterface> fdr_interface_;
    std::unique_ptr<ModeTransitionFDRLogger> mode_transition_fdr_logger_;

    // Target values for control laws
    Feet target_altitude_;
    Degrees target_heading_;
    double target_vertical_speed_;
    Knots target_airspeed_{0.0};
    
    // Tracking accuracy metrics
    std::atomic<Feet> current_altitude_error_;
    std::atomic<Degrees> current_heading_error_;
    std::atomic<Degrees> filtered_heading_error_;
    std::atomic<Milliseconds> current_input_output_latency_;
    std::atomic<bool> latency_measurement_valid_{false};
    
    // Aircraft configuration
    std::shared_ptr<FCCProtectedObjectMemory<AircraftConfiguration>>
        aircraft_config_memory_;
    AircraftConfiguration& aircraft_config_ = aircraft_config_memory_->value;
    
    // Control commands and sensor data
    FCCProtectedActuatorMemory actuator_memory_;
    ControlCommands& control_commands_ = actuator_memory_.commands;
    FCCActuatorDelivery& actuator_delivery_ = actuator_memory_.delivery;
    FCCProtectedObjectMemory<FCCProtectedSensorMemory> sensor_memory_storage_{};
    FCCProtectedSensorMemory& sensor_memory_ = sensor_memory_storage_.value;
    SensorData& current_sensor_data_ = sensor_memory_.current;
    FCCProtectedFailsafeMemory failsafe_memory_{};
    SafeStateBehavior& safe_state_behavior_ = failsafe_memory_.behavior;
    std::atomic<bool>& failsafe_mode_ = failsafe_memory_.failsafe_mode;
    std::atomic<bool>& memory_protection_failure_handled_ =
        failsafe_memory_.memory_protection_failure_handled;
    std::atomic<bool>& safe_state_initialized_ = failsafe_memory_.safe_state_initialized;
    std::atomic<bool>& control_recovery_ready_ = failsafe_memory_.control_recovery_ready;
    std::atomic<uint64_t>& safe_state_entry_count_ = failsafe_memory_.safe_state_entry_count;
    std::atomic<uint64_t>& safe_state_recovery_count_ =
        failsafe_memory_.safe_state_recovery_count;
    std::shared_ptr<MultiFCCHardwareArchitecture> multi_fcc_architecture_;
    std::optional<std::array<std::string, 2>> configured_sensor_sources_;
    std::optional<AircraftState> stall_protection_backup_input_;
    TimePoint last_backup_airspeed_timestamp_{};
    std::vector<FCCPhysicalChannelConfiguration> physical_channel_configurations_;
    mutable std::mutex sensor_update_mutex_;
    bool& sensor_input_rejected_ = sensor_memory_.rejected;
    std::atomic<bool>& publication_required_ = sensor_memory_.publication_required;
    uint64_t& last_publication_sequence_ = sensor_memory_.publication_sequence;
    TimePoint& last_publication_timestamp_ = sensor_memory_.publication_timestamp;

    // FR-FCC-06: Pilot control input integration
    PilotInputState pilot_input_state_;
    ControlCommands& autopilot_commands_ = actuator_memory_.autopilot_commands;
    std::atomic<uint64_t> surface_command_authority_generation_{0};
    uint64_t integrated_surface_command_authority_generation_{0};
    uint64_t actuator_delivery_authority_generation_{0};
    bool integrated_output_requires_fresh_pilot_input_{false};
    std::shared_ptr<AFDMFCCCommandInterface> afdm_command_interface_;
    std::atomic<uint64_t> afdm_binding_generation_{0};
    uint64_t afdm_authority_generation_{0};
    uint64_t last_nonzero_afdm_authority_generation_{0};
    uint64_t last_afdm_command_sequence_{0};
    AFDMCommunicationLossStatus afdm_communication_loss_{};
    uint64_t afdm_communication_loss_started_us_{0U};
    Degrees emergency_descent_bank_{0.0};
    uint32_t pending_target_capture_{0};
    Degrees autopilot_pitch_guidance_{0.0};
    std::optional<ApproachReference> director_approach_reference_;
    FMSPlanVersion approach_plan_{};
    TimePoint approach_sample_time_{};
    bool approach_loss_latched_{false};
    IntegratedControlOutput integrated_output_{};
    std::function<void(bool, double)> pilot_override_callback_;
    mutable std::map<std::string, double> pilot_input_metrics_;
    TimePoint oldest_integrated_pilot_input_{};
    bool pilot_input_rate_limited_{false};

    // Flight phase synchronization with AFD [FR-FCC-05]
    std::unique_ptr<FlightPhaseChangeEvent> last_flight_phase_event_;
    bool flight_phase_synchronized_{false};
    uint64_t flight_phase_updates_received_{0};
    std::chrono::steady_clock::time_point last_flight_phase_sync_time_;

    // Metrics and status
    std::atomic<bool> healthy_;
    std::atomic<bool> control_stopped_{false};
    std::atomic<bool> running_;
    std::atomic<double> cpu_utilization_;
    std::atomic<bool> cpu_utilization_measurement_valid_{false};
    ProcessorUtilizationMeter processor_utilization_meter_;
    std::atomic<Milliseconds> last_cycle_time_;
    std::atomic<Milliseconds> last_execution_duration_ms_{0.0};
    std::atomic<uint64_t> execution_budget_overrun_count_{0};
    std::atomic<Milliseconds> maximum_execution_budget_overrun_ms_{0.0};
    std::atomic<bool> timing_violation_latched_{false};
    std::atomic<const char*> timing_violation_stage_{nullptr};
    std::atomic<bool> cycle_time_event_latched_{false};
    std::atomic<bool> cpu_utilization_event_latched_{false};
    std::atomic<bool> input_output_latency_event_latched_{false};
    std::atomic<bool> altitude_accuracy_event_latched_{false};
    std::atomic<bool> heading_accuracy_event_latched_{false};
    std::atomic<bool> watchdog_event_latched_{false};
    std::atomic<bool> sensor_data_event_latched_{false};
    std::atomic<bool> sensor_timing_event_latched_{false};
    uint32_t recorded_health_failures_{0};
    int recorded_active_channels_{0};
    uint64_t recorded_fault_flags_{0};
    std::atomic<int64_t> timing_violation_time_ms_{0};
    FCCSafetyEventRecorder safety_event_recorder_;
    
    // Thread and synchronization
    std::unique_ptr<std::thread> control_thread_;
    std::thread status_thread_;
    std::condition_variable status_wakeup_;
    std::atomic<bool> status_pending_{false};
    std::atomic<uint32_t> periodic_health_failures_{0U};
    std::atomic<TimePoint> periodic_health_sample_{TimePoint{}};
    struct FaultDetectorStorage;
    struct ActuatorDispatcher;
    std::unique_ptr<ActuatorDispatcher> actuator_dispatcher_;
    bool rtos_task_managed_{false};
    mutable std::mutex data_mutex_;
    
    // Subcomponents
    std::unique_ptr<FCCProtectedObjectMemory<ControlLawManager>> control_law_storage_;
    ControlLawManager* control_law_{nullptr};
    std::unique_ptr<RedundancyManager> redundancy_manager_;
    std::unique_ptr<FaultDetectorStorage> fault_detector_storage_;
    FaultDetector* fault_detector_ = nullptr;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    EnvelopeUpdates envelope_updates_ = EnvelopeUpdates::INLINE;
    std::shared_ptr<StallProtectionSystem> sps_;
    bool scheduled_stall_updates_{false};
    std::atomic<TimePoint> stall_task_deadline_{TimePoint::max()};
    std::mutex stall_observation_mutex_;
    std::weak_ptr<StallProtectionSystem> stall_observer_;
    TimePoint stall_observation_time_{};
    uint32_t stall_release_{0};
    std::atomic<bool> sps_update_failed_{false};
    std::shared_ptr<FCCFEPCoordinationModule> fcc_fep_coordinator_;
    std::shared_ptr<AFDSPSCoordinationModule> afd_sps_coordinator_;
    std::shared_ptr<FEPStallProtectionCoordinator> fep_sps_coordinator_;
    ProtectionCommandArbiter protection_command_arbiter_;

    // Control surface deflection components
    std::unique_ptr<ControlSurfaceMixer> control_surface_mixer_;
    std::shared_ptr<ControlSurfaceActuatorManager> control_surface_actuator_manager_;
    std::array<std::shared_ptr<ControlSurfaceActuatorManager>, 2> physical_actuators_{};
    std::atomic<int> active_actuator_channel_{0};
    std::atomic<bool> control_surface_actuator_manager_initialized_{false};

    // Last execution timestamp
    TimePoint last_execution_time_;
    
    // Jitter analysis parameters
    std::string control_loop_name_;
    std::atomic<double> max_observed_jitter_ns_;
    mutable std::atomic<bool> jitter_requirement_violation_latched_{false};
    static constexpr uint32_t JITTER_HISTORY_CAPACITY = 1000;
    std::atomic<double> jitter_history_ns_[JITTER_HISTORY_CAPACITY]{};
    std::atomic<uint64_t> jitter_sample_count_{0};
    std::atomic<uint64_t> jitter_threshold_violation_count_{0};
    TimePoint scheduled_execution_time_;
    TimePoint actual_execution_time_;

    // DR-FCC-04, CR-PT-05: WCET analysis integration
    std::atomic<bool> wcet_analysis_enabled_{false};
    WCETAnalysisTools::AnalysisOptions wcet_options_;
    std::map<std::string, WCETAnalysisTools::WCETRequirement> wcet_requirements_;
    static constexpr Milliseconds CONTROL_LOOP_MAXIMUM_MS = 20.0;
    static constexpr double MAX_CONTROL_CYCLE_NS = CONTROL_LOOP_MAXIMUM_MS * 1000000.0;
    inline static const std::string CONTROL_CYCLE_NAME{"FCC_ControlLoop"};
    std::atomic<double> cycle_wcet_limit_ns_{MAX_CONTROL_CYCLE_NS};
    mutable std::atomic<uint64_t> total_wcet_samples_{0};
    mutable std::atomic<uint64_t> total_wcet_violations_{0};
    mutable std::atomic<double> max_measured_cycle_time_ns_{0.0};
    std::chrono::steady_clock::time_point wcet_analysis_start_time_;

    void recordControlCycleDuration(std::chrono::steady_clock::duration elapsed);

    /**
     * @brief Initialize WCET requirements for FCC functions [CR-PT-05]
     *
     * Registers default WCET requirements for all time critical
     * FCC functions per DO-178C DAL A requirements.
     *
     * @requirement CR-PT-05 WCET requirement initialization
     */
    void initializeWCETRequirements();
    void checkWatchdogProgress() noexcept;
    void unregisterRTOSCallbacks() noexcept;

    void registerWCETRequirementLocked(
        const std::string& function_name,
        double max_time_ns,
        DAL dal);

    // Performance validation helpers
    void validatePerformanceRequirements();
    void recordAccuracyMetrics(const SensorData& sensor_data,
                               AutopilotMode mode,
                               Feet target_altitude,
                               Degrees target_heading);
    void checkComplianceThresholds();
    void recordJitterMetrics(const TimePoint& scheduled_time, const TimePoint& actual_time);

    /**
     * @brief Update cockpit display status data [IR-FCC-04]
     *
     * Called each control loop iteration to update the display status
     * interface with current FCC status and health information. The interface
     * handles the 10 Hz transmission rate independently.
     */
    void updateCockpitDisplayStatus();
    void updatePeriodicStatus();
    void samplePeriodicHealth();
    void statusLoop();

    StatusCode initializeMemoryProtectionIfAvailable();

    /**
     * @brief Start tracking a mode transition [DR-AFDM-02]
     *
     * Called internally when a mode change is detected. Records the
     * transition start time and from/to modes for tracking and FDR logging.
     *
     * @param from_mode Mode being transitioned from
     * @param to_mode Mode being transitioned to
     *
     * @requirement DR-AFDM-02 Log all mode transitions with timestamps
     */
    void startModeTransition(AutopilotMode from_mode, AutopilotMode to_mode);

    /**
     * @brief Check and update mode transition status [DR-AFDM-02]
     *
     * Called periodically from the control loop to check if the current
     * mode transition should be marked complete based on timing or
     * control output stability.
     *
     * @requirement DR-AFDM-02 Mode transition tracking
     * @requirement PR-AFDM-01 Mode engagement within 1 second
     */
    void updateModeTransitionStatus();

    /**
     * @brief Internal mode transition completion (no lock) [DR-AFDM-02]
     *
     * Called internally when data_mutex_ is already held to complete
     * the current mode transition and update metrics.
     *
     * @requirement DR-AFDM-02 Mode transition completion
     */
    void completeModeTransitionInternal();

    /**
     * @brief Check safe state entry conditions and enter if required [SR-FCC-05]
     *
     * Called each control loop iteration to check if any safe state entry
     * conditions are met. If conditions are detected, automatically enters
     * safe state and invokes appropriate callbacks.
     *
     * @requirement [SR-FCC-05] Automatic safe state entry on channel failure
     * @requirement [SR-FCC-09] Enter safe state upon multiple channel failures
     */
    void checkAndEnterSafeState(
        SafeStateEntryCondition requested = SafeStateEntryCondition::NONE,
        TimePoint deadline = TimePoint::max());
    void latchTimingViolation(TimePoint now, const char* stage);

    /**
     * @brief Update safe state monitor with current channel status [SR-FCC-05]
     *
     * Synchronizes the safe state monitor with current channel health
     * information from the redundancy manager.
     *
     * @requirement [SR-FCC-05] Safe state monitoring
     */
    uint32_t updateSafeStateMonitorFromChannels(
        TimePoint deadline, std::optional<uint32_t> voter_exclusions = std::nullopt);

    /**
     * @brief Attempt automatic recovery when conditions allow [SR-FCC-05]
     *
     * Called periodically while in safe state to check if recovery
     * conditions are met and attempt recovery if appropriate.
     *
     * @requirement [SR-FCC-05] Automatic safe state recovery
     */
    void attemptAutomaticSafeStateRecovery();

    /**
     * @brief Initialize safe state system callbacks [SR-FCC-05]
     *
     * Sets up the safe state manager callbacks for crew alerting,
     * control commands, and recovery operations.
     *
     * @requirement [SR-FCC-05] Safe state callback initialization
     */
    void initializeSafeStateCallbacks();

    /**
     * @brief Safe state recovery callback implementation [SR-FCC-05]
     *
     * Called by FCCSafeStateManager when attempting recovery to verify
     * that channels have been restored to healthy operation.
     *
     * @return true if system is ready for recovery
     *
     * @requirement [SR-FCC-05] Recovery verification
     */
    bool safeStateRecoveryCheck();

    void handleARINC653PartitionHealth(uint32_t partition_id,
                                       int channel_id,
                                       uint32_t error_code,
                                       const std::string& description);

    void handleARINC653ModuleHealth(uint32_t error_code,
                                    const std::string& description);

    struct ARINC653HealthIntegrationState;

    // TCAS RA vertical command status
    VerticalCommandStatus vertical_command_status_;

    // Certification manager
    std::shared_ptr<class FCCCertificationManager> certification_manager_;

    // Watchdog monitor for control loop lockup detection [SR-FCC-08]
    std::shared_ptr<WatchdogMonitor> watchdog_monitor_;
    std::atomic<TimePoint> last_watchdog_progress_{TimePoint{}};
    std::shared_ptr<std::atomic<bool>> watchdog_timeout_latched_{
        std::make_shared<std::atomic<bool>>(false)};
    std::atomic<bool> watchdog_failure_handled_{false};

    // FMS navigation interface for direct FMS-FCC communication [IR-FCC-06]
    std::shared_ptr<FCCFMSNavigationInterface> fms_nav_interface_;

    // Cockpit display status interface for 10 Hz status transmission [IR-FCC-04]
    std::shared_ptr<CockpitDisplayStatusInterface> display_status_interface_;
    std::shared_ptr<FEPDisplayStatusBuilder> fep_display_status_builder_;

    // Memory protection controller for DR-FCC-05 compliance
    std::shared_ptr<FCCMemoryProtectionController> memory_protection_controller_;

    // Platform HAL for hardware access (MPU, timers, etc.)
    std::shared_ptr<autopilot::hal::platform::PlatformHAL> platform_hal_;
    std::shared_ptr<const autopilot::hal::platform::FCCMemoryProtectionLayout>
        memory_protection_layout_snapshot_;
    std::atomic<bool> physical_layout_required_{false};

    // Board support package interfaces for FCC hardware monitoring
    std::shared_ptr<autopilot::hal::BoardSupportPackage> board_support_package_;
    std::shared_ptr<autopilot::hal::PowerSupply> power_supply_;
    std::shared_ptr<autopilot::hal::TemperatureMonitor> temperature_monitor_;
    std::vector<std::shared_ptr<autopilot::hal::SensorConnector>>
        hardware_sensor_connectors_;
    mutable std::mutex hardware_mutex_;
    FCCHardwareHealth hardware_health_;
    bool hardware_interfaces_initialized_{false};
    bool hardware_required_at_startup_{false};

    // SR-SIF-05: Sensor reasonableness bounds checking at FCC input
    std::unique_ptr<SensorReasonablenessBounds> reasonableness_bounds_;
    mutable std::mutex reasonableness_mutex_;
    SensorData& previous_sensor_data_ = sensor_memory_.previous;
    std::array<SensorData, 2>& previous_channel_data_ = sensor_memory_.previous_channels;
    TimePoint last_reasonableness_log_time_{};
    bool has_last_reasonableness_log_time_{false};
    mutable std::map<std::string, SensorReasonablenessBounds::ReasonablenessCheckResult>
        last_reasonableness_results_;
    mutable std::atomic<uint64_t> total_reasonableness_checks_{0};
    mutable std::atomic<uint64_t> failed_reasonableness_checks_{0};
    mutable std::atomic<uint64_t> out_of_bounds_value_count_{0};
    mutable std::atomic<uint64_t> excessive_rate_count_{0};
    mutable std::atomic<uint64_t> rejected_sensor_samples_{0};

    // DR-FCC-06: Deep BIT systems for control law and actuator verification
    std::unique_ptr<FCCControlLawBIT> control_law_bit_;
    std::unique_ptr<ActuatorDeepBIT> actuator_bit_;
    mutable ControlLawBITReport last_control_law_bit_report_;
    mutable ActuatorBITReport last_actuator_bit_report_;

    // SR-FCC-05: Automatic safe state monitoring and recovery
    std::unique_ptr<FCCProtectedObjectMemory<FCCSafeStateMonitor>>
        safe_state_monitor_storage_;
    FCCSafeStateMonitor* safe_state_monitor_{nullptr};
    std::unique_ptr<FCCProtectedObjectMemory<FCCSafeStateManager>>
        safe_state_manager_storage_;
    FCCSafeStateManager* safe_state_manager_{nullptr};
    std::chrono::steady_clock::time_point last_safe_state_check_;
    std::shared_ptr<ARINC653HealthIntegrationState> arinc653_health_integration_state_;
    mutable std::mutex arinc653_integration_mutex_;
    mutable std::mutex safe_state_transition_mutex_;
    bool safe_state_reset_pending_ = false;
    static constexpr Milliseconds SAFE_STATE_CHECK_INTERVAL_MS = 20.0;  // Check every cycle

public:
    /**
     * @brief Get control law deep BIT system [DR-FCC-06]
     * @return Pointer to FCCControlLawBIT instance
     *
     * @requirement [DR-FCC-06] BIT capabilities for power up and continuous monitoring
     */
    FCCControlLawBIT* getControlLawBIT() const { return control_law_bit_.get(); }

    /**
     * @brief Get actuator deep BIT system [DR-FCC-06]
     * @return Pointer to ActuatorDeepBIT instance
     *
     * @requirement [DR-FCC-06] BIT capabilities for power up and continuous monitoring
     */
    ActuatorDeepBIT* getActuatorDeepBIT() const { return actuator_bit_.get(); }

    /**
     * @brief Execute deep control law BIT [DR-FCC-06]
     * @return Control law BIT report
     *
     * @requirement [DR-FCC-06] Deep control law verification
     */
    ControlLawBITReport executeControlLawDeepBIT();

    /**
     * @brief Execute deep actuator BIT [DR-FCC-06]
     * @return Actuator BIT report
     *
     * @requirement [DR-FCC-06] Deep actuator verification
     */
    ActuatorBITReport executeActuatorDeepBIT();

    /**
     * @brief Get last control law BIT report [DR-FCC-06]
     * @return Last control law BIT report
     */
    const ControlLawBITReport& getLastControlLawBITReport() const { return last_control_law_bit_report_; }

    /**
     * @brief Get last actuator BIT report [DR-FCC-06]
     * @return Last actuator BIT report
     */
    const ActuatorBITReport& getLastActuatorBITReport() const { return last_actuator_bit_report_; }

    /**
     * @brief Generate DR-FCC-06 BIT compliance report
     * @return Formatted compliance report combining all BIT results
     *
     * @requirement [DR-FCC-06] Certification evidence
     */
    std::string generateBITComplianceReport() const;

public:
    /**
     * @brief Get certification manager
     * @return Shared pointer to certification manager
     */
    std::shared_ptr<class FCCCertificationManager> getCertificationManager() const {
        return certification_manager_;
    }
};

} // namespace ap

#endif // FLIGHT_CONTROL_COMPUTER_H
