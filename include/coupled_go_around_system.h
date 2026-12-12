#ifndef COUPLED_GO_AROUND_SYSTEM_H
#define COUPLED_GO_AROUND_SYSTEM_H

#include "ap_types.h"
#include "fadec_interface.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "certification.h"
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

namespace ap {

// Forward declarations
class FlightEnvelopeProtection;
class StallProtectionSystem;
class AuralAlertSystem;
class AutomaticGoAroundTrigger;

/**
 * @brief Coupled go-around phases
 * 
 * Defines phases of the coupled go-around maneuver per FAA requirements
 * and DO-178C DAL A requirements for critical flight operations
 */
enum class CoupledGoAroundPhase {
    INACTIVE,               // Go-around not active
    INITIATION,             // Go-around button pressed, evaluating conditions
    THRUST_ADVANCE,         // Advancing thrust to TOGA setting
    ROTATION,               // Initial pitch rotation
    CLIMB_ESTABLISHED,      // Stable climb with positive rate
    ACCELERATION,           // Accelerating and retracting flaps/gear
    ALTITUDE_CAPTURE,       // Capturing missed approach altitude
    COMPLETION              // Go-around completed, transitioning to next mode
};

/**
 * @brief Coupled go-around system status
 */
struct CoupledGoAroundStatus {
    CoupledGoAroundPhase current_phase;
    bool go_around_active;
    bool thrust_coupled;
    bool autopilot_engaged;
    double time_in_phase_s;
    double total_go_around_time_s;
    
    // Thrust management
    double current_thrust_pct;
    double target_thrust_pct;
    bool toga_active;
    avionics::systems::EngineMode engine_mode;
    
    // Flight path management
    double target_pitch_deg;
    double target_airspeed_kts;
    double vertical_speed_fpm;
    double altitude_gain_ft;
    
    // Configuration management
    bool gear_retraction_commanded;
    bool flap_retraction_initiated;
    double current_flap_position_deg;
    
    std::string status_message;
    TimePoint phase_start_time;
    TimePoint go_around_start_time;
};

/**
 * @brief Performance metrics for certification compliance
 */
struct CoupledGoAroundPerformanceMetrics {
    uint32_t total_activations;
    uint32_t successful_completions;
    uint32_t pilot_interventions;
    
    // Timing metrics
    double average_thrust_response_ms;
    double average_rotation_time_ms;
    double average_positive_rate_time_ms;
    double max_mode_transition_time_ms;
    
    // Performance metrics
    double average_climb_rate_fpm;
    double minimum_altitude_loss_ft;
    double average_acceleration_kts_per_s;
    
    // Compliance flags
    bool timing_requirements_met;
    bool performance_requirements_met;
    bool thrust_asymmetry_detected;
    
    TimePoint last_update;
};

/**
 * @brief Configuration for coupled go-around system
 */
struct CoupledGoAroundConfig {
    // Thrust management parameters
    double toga_thrust_pct = 100.0;         // TOGA thrust setting percentage
    double thrust_advance_rate_pct_s = 10.0; // Thrust advance rate %/second
    double thrust_asymmetry_limit_pct = 5.0; // Maximum thrust asymmetry allowed
    
    // Pitch control parameters
    double initial_pitch_target_deg = GO_AROUND_INITIAL_PITCH_DEG;
    double max_pitch_rate_dps = GO_AROUND_MAX_PITCH_RATE_DPS;
    double pitch_limit_deg = GO_AROUND_MAX_PITCH_DEG;
    
    // Speed management
    double vref_increment_kts = 20.0;       // Speed increment above Vref
    double acceleration_altitude_agl = 400.0; // Altitude to begin acceleration
    double clean_up_speed_kts = 0.0;       // Speed for flap retraction (V2+15)
    
    // Timing requirements (DO-178C DAL A)
    double max_activation_time_ms = 200.0;  // Max time to activate go-around
    double max_thrust_response_ms = 1000.0; // Max time for thrust to reach TOGA
    double max_mode_transition_ms = 1000.0; // Max time for mode transition
    double control_update_rate_hz = 50.0;   // Minimum update rate
    
    // Safety parameters
    double min_go_around_altitude_agl = 50.0; // Minimum altitude for go-around
    double missed_approach_altitude_ft = 3000.0; // Default missed approach altitude
    bool allow_single_engine_toga = true;   // Allow TOGA with engine failure
    bool auto_configuration_management = true; // Automatic gear/flap management
};

/**
 * @brief Coupled Go-Around System
 * 
 * Implements automatic coupled go-around with thrust management per
 * DO-178C DAL A requirements. Provides integrated control of thrust,
 * pitch, and configuration during go-around maneuvers.
 * 
 * Requirements addressed:
 * - Automatic TOGA thrust engagement
 * - Coordinated pitch and thrust control
 * - Configuration management (gear/flaps)
 * - Single engine go-around capability
 * - Mode transition management
 * 
 * DAL: A (catastrophic failure condition)
 */
class CoupledGoAroundSystem {
public:
    /**
     * @brief Constructor
     */
    CoupledGoAroundSystem();
    
    /**
     * @brief Destructor
     */
    ~CoupledGoAroundSystem();
    
    /**
     * @brief Initialize the system with configuration
     * @param config System configuration
     * @return Status code
     */
    StatusCode initialize(const CoupledGoAroundConfig& config);
    
    /**
     * @brief Update system with current aircraft state
     * @param state Current aircraft state
     * @param sensor_data Current sensor data
     * @return Status code
     */
    StatusCode update(const AircraftState& state, const SensorData& sensor_data);
    
    /**
     * @brief Activate coupled go-around
     * @param pilot_initiated True if pilot pressed TOGA button
     * @return Status code
     */
    StatusCode activateGoAround(bool pilot_initiated = true);
    StatusCode activateAutomaticGoAround(const AircraftState& state, const SensorData& sensor_data);
    
    /**
     * @brief Deactivate go-around (pilot override)
     * @return Status code
     */
    StatusCode deactivateGoAround();
    
    /**
     * @brief Get control commands for FCC
     * @return Control commands
     */
    ControlCommands getControlCommands() const;
    
    /**
     * @brief Get thrust command for FADEC
     * @return FADEC command structure
     */
    avionics::systems::FADECCommand getFADECCommand() const;
    
    /**
     * @brief Get current system status
     * @return System status
     */
    CoupledGoAroundStatus getStatus() const;
    
    /**
     * @brief Check if go-around is active
     * @return True if active
     */
    bool isActive() const;
    
    /**
     * @brief Get current phase
     * @return Current go-around phase
     */
    CoupledGoAroundPhase getCurrentPhase() const;
    
    /**
     * @brief Set FADEC interface
     * @param fadec_manager FADEC system manager
     */
    void setFADECInterface(std::shared_ptr<avionics::systems::FADECSystemManager> fadec_manager);
    
    /**
     * @brief Set autopilot interface
     * @param autopilot Autopilot flight director
     */
    void setAutopilotInterface(std::shared_ptr<AutopilotFlightDirector> autopilot);
    
    /**
     * @brief Set envelope protection interface
     * @param fep Flight envelope protection
     */
    void setEnvelopeProtection(std::shared_ptr<FlightEnvelopeProtection> fep);

    /**
     * @brief Set automatic go-around trigger interface
     * @param trigger Automatic go-around trigger system
     *
     * Per FR-AFDM-04/FR-AFDM-08: Enables automatic transition from
     * Approach to Go-Around when landing abort conditions are detected.
     */
    void setAutomaticTrigger(std::shared_ptr<AutomaticGoAroundTrigger> trigger);
    
    /**
     * @brief Get performance metrics
     * @return Performance metrics
     */
    CoupledGoAroundPerformanceMetrics getPerformanceMetrics() const;
    
    /**
     * @brief Reset performance metrics
     */
    void resetPerformanceMetrics();
    
    /**
     * @brief Run built-in test
     * @return Test result
     */
    BITResult runBuiltInTest();
    
    /**
     * @brief Generate certification evidence
     * @param filepath Output file path
     * @return True if successful
     */
    bool generateCertificationEvidence(const std::string& filepath);

private:
    friend class CoupledGoAroundAutopilotIntegration;
    StatusCode updateGuidance(const AircraftState& state, const SensorData& sensor_data, bool publish);
    StatusCode activateDirectorUnlocked(AutopilotMode previous_mode);
    StatusCode publishGuidanceUnlocked() const;
    StatusCode completeGoAround();
    StatusCode completeGoAroundUnlocked();
    bool captureStableUnlocked() const;
    AutopilotMode capturedMode() const;
    AutopilotMode postGoAroundModeUnlocked() const;
    AutopilotMode initial_mode_ = AutopilotMode::NONE;

    // Phase transition management
    void transitionToPhase(CoupledGoAroundPhase new_phase);
    bool canTransitionToPhase(CoupledGoAroundPhase new_phase) const;
    
    // Phase-specific update functions
    void updateInitiationPhase();
    void updateThrustAdvancePhase(const AircraftState& state);
    void updateRotationPhase(const AircraftState& state);
    void updateClimbEstablishedPhase(const AircraftState& state);
    void updateAccelerationPhase(const AircraftState& state);
    void updateAltitudeCapturePhase(const AircraftState& state);
    
    // Control computation
    ControlCommands computeControlCommands(const AircraftState& state, bool initiating = false);
    StatusCode activateUnlocked(bool pilot_initiated);
    void deactivateUnlocked();
    avionics::systems::FADECCommand computeFADECCommand(const AircraftState& state);
    StatusCode applyFADECCommand();
    
    // Thrust management
    double computeTargetThrust() const;
    bool verifyThrustSymmetry();
    void handleEngineFailure(const AircraftState& state);
    
    // Configuration management
    void manageConfiguration(const AircraftState& state);
    bool shouldRetractGear(const AircraftState& state) const;
    bool shouldRetractFlaps(const AircraftState& state) const;
    
    // Safety monitoring
    bool checkGoAroundConditions(const AircraftState& state) const;
    bool monitorEnvelopeProtection() const;
    void updatePerformanceMetrics(const AircraftState& state);
    
    // Timing validation
    bool validateTimingRequirements() const;
    Milliseconds getPhaseElapsedTime() const;
    
    // Member variables
    CoupledGoAroundConfig config_;
    Degrees pitch_limit_deg_ = GO_AROUND_MAX_PITCH_DEG;
    Knots last_airspeed_ = 0.0;
    CoupledGoAroundStatus status_;
    CoupledGoAroundPerformanceMetrics metrics_;
    
    // Control outputs
    ControlCommands current_control_commands_;
    avionics::systems::FADECCommand current_fadec_command_;
    
    // State tracking
    AircraftState initial_state_;
    AircraftState current_state_;
    SensorData current_sensor_data_;
    
    // Timing
    TimePoint activation_time_;
    TimePoint last_update_time_;
    std::chrono::duration<double> time_since_activation_;
    
    // Interfaces
    std::shared_ptr<avionics::systems::FADECSystemManager> fadec_manager_;
    std::shared_ptr<AutopilotFlightDirector> autopilot_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    std::shared_ptr<AuralAlertSystem> aural_alerts_;
    std::shared_ptr<AutomaticGoAroundTrigger> automatic_trigger_;

    // Thread safety
    mutable std::mutex status_mutex_;
    std::atomic<bool> initialized_;
    std::atomic<bool> active_;
};

} // namespace ap

#endif // COUPLED_GO_AROUND_SYSTEM_H
