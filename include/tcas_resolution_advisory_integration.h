#ifndef TCAS_RESOLUTION_ADVISORY_INTEGRATION_H
#define TCAS_RESOLUTION_ADVISORY_INTEGRATION_H

#include "ap_types.h"
#include "tcas_interface.h"
#include "flight_control_computer.h"
#include <memory>
#include <mutex>
#include <thread>
#include <atomic>
#include <queue>
#include <condition_variable>
#include <chrono>
#include <vector>
#include <map>

namespace ap {

// Forward declarations
class AutopilotFlightDirector;

/**
 * @brief Vertical control mode for TCAS RA commands
 */
enum class VerticalControlMode : uint8_t {
    NORMAL = 0,         // Normal vertical control
    CLIMB = 1,          // Climb mode
    DESCEND = 2,        // Descend mode
    MAINTAIN_VS = 3,    // Maintain vertical speed
    LEVEL_OFF = 4,      // Level off
    TCAS_RA = 5         // TCAS Resolution Advisory mode
};

/**
 * @brief Command priority levels
 */
enum class CommandPriority : uint8_t {
    LOW = 0,
    NORMAL = 1,
    HIGH = 2,
    CRITICAL = 3
};
class TimingRequirementsVerification;

/**
 * @brief TCAS RA integration states
 */
enum class RAState : uint8_t {
    NO_RA = 0,          // No resolution advisory active
    RA_ISSUED = 1,      // RA has been issued
    RA_COMPLYING = 2,   // Aircraft is complying with RA
    RA_OVERRIDDEN = 3,  // Pilot has overridden RA
    RA_CLEARED = 4      // RA has been cleared
};

/**
 * @brief RA compliance result
 */
enum class ComplianceResult : uint8_t {
    PENDING = 0,        // Compliance in progress
    COMPLETED = 1,      // Successfully complied
    FAILED = 2,         // Failed to comply
    OVERRIDDEN = 3,     // Pilot override
    INHIBITED = 4       // RA was inhibited
};

/**
 * @brief FCC vertical control command for TCAS RA
 */
struct FCCVerticalCommand {
    VerticalControlMode mode = VerticalControlMode::NORMAL;
    double target_vertical_rate = 0.0;     // Target VS in fpm
    bool is_ra_command = false;            // True if TCAS RA command
    bool maintain_current_vs = false;      // Maintain current VS
    bool limit_climb = false;              // Limit climb rate
    bool limit_descent = false;            // Limit descent rate
    CommandPriority priority = CommandPriority::NORMAL;
};

/**
 * @brief RA event record for history and analysis
 */
struct RAEvent {
    std::chrono::steady_clock::time_point timestamp;
    ResolutionAdvisoryCommand ra_command;
    uint32_t threat_id = 0;                // Threat transponder code
    double initial_altitude = 0.0;          // Altitude at RA issue
    double initial_vertical_speed = 0.0;    // VS at RA issue
    double target_vertical_rate = 0.0;      // Target VS commanded
    double response_time_ms = 0.0;          // Time to FCC command
    bool fcc_command_sent = false;          // FCC command sent flag
    ComplianceResult compliance_result = ComplianceResult::PENDING;
    std::chrono::steady_clock::time_point clear_time;  // RA clear time
};

/**
 * @brief TCAS Resolution Advisory Integration Manager
 *
 * Integrates TCAS Resolution Advisories with the autopilot flight director
 * and flight control computers to provide automated collision avoidance.
 *
 * Key responsibilities:
 * - Process TCAS RAs within 300ms latency requirement
 * - Generate appropriate FCC vertical commands
 * - Monitor RA compliance
 * - Handle pilot override detection
 * - Manage autopilot mode transitions
 * - Provide certification evidence and metrics
 *
 * DO-178C DAL A Compliance:
 * - Deterministic response times
 * - Comprehensive state management
 * - Full event logging for certification
 * - Thread-safe operation
 * - Timing verification integration
 *
 * Requirements addressed:
 * - 1.3: Fault detection within 100ms (RA detection)
 * - 2.1: Pilot override recognition < 100ms
 * - 2.2: Mode transitions (RA engagement)
 * - 3.2: 40Hz minimum processing rate
 * - 4.2: FEP intervention timing < 200ms
 */
class TCASResolutionAdvisoryIntegration {
public:
    /**
     * @brief Constructor
     * @param tcas_interface Shared pointer to TCAS interface
     * @param fcc Shared pointer to flight control computer
     * @param timing_verifier Shared pointer to timing verification system
     */
    TCASResolutionAdvisoryIntegration(
        std::shared_ptr<TCASInterface> tcas_interface,
        std::shared_ptr<FlightControlComputer> fcc,
        std::shared_ptr<TimingRequirementsVerification> timing_verifier);

    /**
     * @brief Destructor
     */
    ~TCASResolutionAdvisoryIntegration();

    /**
     * @brief Initialize TCAS RA integration
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Process TCAS resolution advisory
     * @param aircraft_state Current aircraft state
     * @param autopilot Reference to autopilot flight director
     * @return StatusCode indicating processing result
     */
    StatusCode processResolutionAdvisory(const AircraftState& aircraft_state,
                                       AutopilotFlightDirector& autopilot);

    /**
     * @brief Handle RA change (new RA or RA clear)
     * @param new_ra New resolution advisory
     * @param aircraft_state Current aircraft state
     * @param autopilot Reference to autopilot flight director
     * @return StatusCode indicating handling result
     */
    StatusCode handleRAChange(const ResolutionAdvisory& new_ra,
                             const AircraftState& aircraft_state,
                             AutopilotFlightDirector& autopilot);

    /**
     * @brief Handle RA clear event
     * @param aircraft_state Current aircraft state
     * @param autopilot Reference to autopilot flight director
     * @param event RA event record to update
     * @return StatusCode indicating handling result
     */
    StatusCode handleRAClear(const AircraftState& aircraft_state,
                           AutopilotFlightDirector& autopilot,
                           RAEvent& event);

    /**
     * @brief Monitor RA compliance
     * @param ra Active resolution advisory
     * @param aircraft_state Current aircraft state
     * @param autopilot Reference to autopilot flight director
     * @return StatusCode indicating monitoring result
     */
    StatusCode monitorRACompliance(const ResolutionAdvisory& ra,
                                 const AircraftState& aircraft_state,
                                 AutopilotFlightDirector& autopilot);

    /**
     * @brief Calculate FCC command from RA
     * @param ra Resolution advisory
     * @param aircraft_state Current aircraft state
     * @param command Output FCC command
     * @return StatusCode indicating calculation result
     */
    StatusCode calculateFCCCommand(const ResolutionAdvisory& ra,
                                 const AircraftState& aircraft_state,
                                 FCCVerticalCommand& command);

    /**
     * @brief Send command to FCC
     * @param command FCC vertical command
     * @param autopilot Reference to autopilot flight director
     * @return StatusCode indicating send result
     */
    StatusCode sendCommandToFCC(const FCCVerticalCommand& command,
                              AutopilotFlightDirector& autopilot);

    /**
     * @brief Check if RA is inhibited
     * @param aircraft_state Current aircraft state
     * @return True if RA should be inhibited
     */
    bool isRAInhibited(const AircraftState& aircraft_state) const;

    /**
     * @brief Detect pilot override of RA
     * @param aircraft_state Current aircraft state
     * @return True if pilot override detected
     */
    bool detectPilotOverride(const AircraftState& aircraft_state) const;

    /**
     * @brief Set RA inhibit state
     * @param inhibit True to inhibit RAs
     * @return StatusCode indicating configuration result
     */
    StatusCode inhibitRA(bool inhibit);

    /**
     * @brief Check if RA is currently active
     * @return True if RA is active
     */
    bool isRAActive() const;

    /**
     * @brief Get active RA
     * @return Current active RA (if any)
     */
    ResolutionAdvisory getActiveRA() const;

    /**
     * @brief Get current RA state
     * @return Current RA state machine state
     */
    RAState getCurrentRAState() const;

    /**
     * @brief Get RA event history
     * @return Vector of RA events
     */
    std::vector<RAEvent> getRAHistory() const;

    /**
     * @brief Get performance metrics
     * @return Map of performance metric names to values
     */
    std::map<std::string, double> getPerformanceMetrics() const;

protected:
    /**
     * @brief Check if RA has changed
     * @param new_ra New RA
     * @param current_ra Current RA
     * @return True if RA has changed
     */
    bool hasRAChanged(const ResolutionAdvisory& new_ra,
                     const ResolutionAdvisory& current_ra) const;

    /**
     * @brief Update RA state machine
     * @param ra Current RA
     * @param aircraft_state Current aircraft state
     */
    void updateRAState(const ResolutionAdvisory& ra,
                      const AircraftState& aircraft_state);

    /**
     * @brief Setup TCAS callbacks
     * @return StatusCode indicating setup result
     */
    StatusCode setupTCASCallbacks();

    /**
     * @brief Handle TCAS callback
     * @param ra Resolution advisory from TCAS
     */
    void handleTCASCallback(const ResolutionAdvisory& ra);

    /**
     * @brief RA processing thread function
     */
    void raProcessingThreadFunction();

    /**
     * @brief Initialize performance metrics
     */
    void initializePerformanceMetrics();

    /**
     * @brief Update compliance metrics
     * @param compliant True if currently compliant
     * @param vs_error Vertical speed error
     */
    void updateComplianceMetrics(bool compliant, double vs_error);

    /**
     * @brief Log certification event
     * @param event_type Type of event
     * @param details Event details
     */
    void logCertificationEvent(const std::string& event_type,
                             const std::string& details);

    /**
     * @brief Log state transition
     * @param from_state Previous state
     * @param to_state New state
     */
    void logStateTransition(RAState from_state, RAState to_state);

    /**
     * @brief Convert RA command to string
     * @param command RA command
     * @return String representation
     */
    std::string raCommandToString(ResolutionAdvisoryCommand command) const;

    /**
     * @brief Convert RA state to string
     * @param state RA state
     * @return String representation
     */
    std::string raStateToString(RAState state) const;

    /**
     * @brief Generate RA alert text
     * @param ra Resolution advisory
     * @return Alert text for aural system
     */
    std::string generateRAAlertText(const ResolutionAdvisory& ra) const;

private:
    // System components
    std::shared_ptr<TCASInterface> tcas_interface_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<TimingRequirementsVerification> timing_verifier_;

    // Thread management
    std::thread ra_processing_thread_;
    std::atomic<bool> ra_active_;

    // RA state management
    ResolutionAdvisory active_ra_;
    RAState current_ra_state_;
    std::atomic<bool> ra_compliance_active_;
    std::atomic<bool> ra_inhibited_;
    std::atomic<bool> pilot_override_detected_;
    std::chrono::steady_clock::time_point compliance_start_time_;

    // Autopilot state restoration
    AutopilotMode previous_ap_mode_;
    double previous_ap_target_;

    // Performance tracking
    std::atomic<uint32_t> ra_sequence_number_;
    std::atomic<uint32_t> total_ra_count_;
    std::atomic<uint32_t> successful_ra_count_;
    std::atomic<double> ra_response_time_sum_;
    std::atomic<uint32_t> ra_response_count_;

    // Event history
    std::vector<RAEvent> ra_history_;

    // Performance metrics
    std::map<std::string, double> performance_metrics_;

    // Callback handling
    std::queue<ResolutionAdvisory> pending_ra_queue_;
    std::condition_variable callback_cv_;

    // Thread safety
    mutable std::mutex mutex_;
    mutable std::mutex ra_mutex_;
    mutable std::mutex state_mutex_;
    mutable std::mutex metrics_mutex_;
    mutable std::mutex callback_mutex_;
};

} // namespace ap

#endif // TCAS_RESOLUTION_ADVISORY_INTEGRATION_H