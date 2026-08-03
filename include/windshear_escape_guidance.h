#ifndef WINDSHEAR_ESCAPE_GUIDANCE_H
#define WINDSHEAR_ESCAPE_GUIDANCE_H

#include "ap_types.h"
#include "sensor_interface.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "weather_radar_interface.h"
#include "certification.h"
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ap {

// Type aliases for convenience
using WindshearSeverity = WindshearDetectionSensor::WindshearSeverity;

// Wind gradient data structure
struct WindGradient {
    double horizontal_gradient_kts_per_nm;
    double vertical_gradient_kts_per_100ft;
    Degrees direction_deg;
    double magnitude_kts;
};

// Forward declarations
class FlightEnvelopeProtection;
class StallProtectionSystem;
class AuralAlertSystem;

/**
 * @brief Windshear escape guidance phases
 * 
 * Defines the phases of windshear escape maneuver per FAA AC 120-41
 * and DO-178C DAL A requirements for catastrophic failure conditions
 */
enum class WindshearEscapePhase {
    INACTIVE,           // No windshear detected
    DETECTION,          // Windshear detected, evaluating severity
    INITIAL_RECOVERY,   // Initial recovery actions (max thrust, rotate)
    SUSTAINED_ESCAPE,   // Sustained escape maneuver
    ALTITUDE_RECOVERY,  // Recovering lost altitude
    MONITORING,         // Post-escape monitoring for re-encounter
    COMPLETION          // Escape maneuver completed
};

/**
 * @brief Windshear escape guidance status
 */
struct WindshearEscapeStatus {
    WindshearEscapePhase current_phase;
    bool guidance_active;
    bool autopilot_engaged;
    double time_in_phase_s;
    double total_escape_time_s;
    double altitude_loss_ft;
    double minimum_altitude_ft;
    double escape_heading_deg;
    double target_pitch_deg;
    double target_airspeed_kts;
    bool thrust_command_max;
    bool configuration_frozen;
    std::string guidance_message;
    TimePoint phase_start_time;
    TimePoint escape_start_time;
};

/**
 * @brief Windshear escape performance metrics for certification
 */
struct WindshearEscapePerformanceMetrics {
    uint32_t total_activations;
    uint32_t successful_escapes;
    uint32_t false_activations;
    double average_detection_time_ms;
    double average_response_time_ms;
    double average_altitude_loss_ft;
    double minimum_escape_altitude_ft;
    double maximum_pitch_angle_deg;
    double maximum_bank_angle_deg;
    bool timing_requirements_met;
    bool performance_requirements_met;
    TimePoint last_update;
};

/**
 * @brief Windshear escape guidance configuration
 */
struct WindshearEscapeConfig {
    // Detection thresholds
    double caution_threshold_fps = 3.0;      // 3 ft/s vertical windshear rate
    double warning_threshold_fps = 5.0;      // 5 ft/s vertical windshear rate
    double critical_threshold_fps = 8.0;     // 8 ft/s critical windshear
    
    // Escape parameters
    double max_pitch_angle_deg = 20.0;       // Maximum pitch during escape
    double target_pitch_rate_dps = 3.0;      // Target pitch rate degrees/second
    double speed_reference_increment_kts = 15.0; // Speed increment above stick shaker
    double minimum_escape_altitude_agl = 50.0;    // Minimum altitude to complete escape
    
    // Timing requirements (DO-178C)
    double max_detection_time_ms = 500.0;    // Maximum detection time
    double max_activation_time_ms = 200.0;   // Maximum activation time
    double max_guidance_update_rate_hz = 50.0; // Minimum guidance update rate
    
    // Configuration management
    bool allow_configuration_change = false;  // Prevent gear/flap changes during escape
    bool enable_automatic_callouts = true;    // Enable aural callouts
    bool enable_flight_director_guidance = true; // Show FD guidance
};

/**
 * @brief Windshear Escape Guidance Automation System
 * 
 * Implements automatic windshear escape guidance per FAA AC 120-41 and
 * DO-178C DAL A requirements. Provides both advisory and automatic escape
 * guidance to maximize aircraft performance during windshear encounters.
 * 
 * Key Features:
 * - Real-time windshear detection from multiple sources
 * - Automatic escape maneuver initiation and guidance
 * - Integration with autopilot for automated escape
 * - Flight director guidance for manual escape
 * - Configuration freeze during escape maneuver
 * - Post-escape monitoring for re-encounter
 * - Performance metrics and certification evidence
 * 
 * Safety Features:
 * - Dual-redundant windshear detection
 * - Escape maneuver validation against aircraft limits
 * - Automatic thrust management
 * - Stall protection coordination
 * - Terrain awareness during escape
 * 
 * DAL: A (catastrophic failure condition - windshear escape is safety critical)
 */
class WindshearEscapeGuidance {
public:
    // Performance requirements per DO-178C
    static constexpr double MAX_DETECTION_TIME_MS = 500.0;      // Max 500ms detection
    static constexpr double MAX_ACTIVATION_TIME_MS = 200.0;     // Max 200ms activation
    static constexpr double MIN_UPDATE_RATE_HZ = 50.0;          // Min 50Hz update rate
    static constexpr double MAX_RESPONSE_TIME_MS = 700.0;       // Total response time
    static constexpr double MIN_ESCAPE_SUCCESS_RATE = 0.95;     // 95% success rate
    
    /**
     * @brief Constructor
     * @param config Windshear escape configuration
     * @param name System name for logging
     */
    explicit WindshearEscapeGuidance(const WindshearEscapeConfig& config = WindshearEscapeConfig(),
                                    const std::string& name = "WindshearEscapeGuidance");
    
    /**
     * @brief Destructor
     */
    ~WindshearEscapeGuidance();
    
    /**
     * @brief Initialize the windshear escape guidance system
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Update windshear escape guidance
     * @param aircraft_state Current aircraft state
     * @param sensor_data Current sensor data including windshear detection
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& aircraft_state, const SensorData& sensor_data);
    
    /**
     * @brief Get windshear escape control commands
     * @param current_commands Current control commands
     * @return Modified commands for windshear escape
     */
    ControlCommands getEscapeCommands(const ControlCommands& current_commands) const;
    
    /**
     * @brief Check if windshear escape guidance is active
     * @return True if escape guidance is active
     */
    bool isEscapeGuidanceActive() const;
    
    /**
     * @brief Get current escape guidance status
     * @return Current windshear escape status
     */
    WindshearEscapeStatus getEscapeStatus() const;
    
    /**
     * @brief Get escape guidance for flight director
     * @return Flight director pitch and roll commands
     */
    std::pair<Degrees, Degrees> getFlightDirectorGuidance() const;
    
    /**
     * @brief Get thrust command for escape maneuver
     * @return Thrust command (0.0 to 1.0, typically 1.0 for max thrust)
     */
    double getEscapeThrustCommand() const;
    
    /**
     * @brief Get target airspeed for escape
     * @return Target airspeed in knots
     */
    Knots getEscapeTargetAirspeed() const;
    
    /**
     * @brief Check if configuration should be frozen
     * @return True if gear/flaps should not be changed
     */
    bool isConfigurationFrozen() const;
    
    /**
     * @brief Get escape guidance message for crew
     * @return Human-readable guidance message
     */
    std::string getGuidanceMessage() const;
    
    /**
     * @brief Set integration with other systems
     */
    void setFlightControlComputer(std::shared_ptr<FlightControlComputer> fcc);
    void setAutopilotFlightDirector(std::shared_ptr<AutopilotFlightDirector> afd);
    void setFlightEnvelopeProtection(std::shared_ptr<FlightEnvelopeProtection> fep);
    void setStallProtection(std::shared_ptr<StallProtectionSystem> sps);
    void setWeatherRadar(std::shared_ptr<WeatherRadarInterface> weather_radar);
    void setAuralAlertSystem(std::shared_ptr<AuralAlertSystem> aural_alerts);
    
    /**
     * @brief Enable/disable automatic autopilot engagement for escape
     * @param enabled True to enable automatic AP engagement
     */
    void setAutomaticAutopilotEngagement(bool enabled);
    
    /**
     * @brief Get performance metrics for certification
     * @return Performance metrics structure
     */
    WindshearEscapePerformanceMetrics getPerformanceMetrics() const;
    
    /**
     * @brief Validate timing requirements per DO-178C
     * @return True if all timing requirements are met
     */
    bool validateTimingRequirements() const;
    
    /**
     * @brief Run built-in test for windshear escape system
     * @return True if all tests pass
     */
    bool runBuiltInTest();
    
    /**
     * @brief Get certification evidence for DO-178C compliance
     * @return Map of certification evidence
     */
    std::map<std::string, std::string> getCertificationEvidence() const;
    
    /**
     * @brief Force activation for testing (certification use only)
     * @param severity Simulated windshear severity
     * @return Status code indicating success or failure
     */
    StatusCode forceActivationForTesting(WindshearSeverity severity);
    
    /**
     * @brief Reset escape guidance (for testing or after completion)
     * @return Status code indicating success or failure
     */
    StatusCode reset();

private:
    /**
     * @brief Process windshear detection from multiple sources
     * @param sensor_data Sensor data with windshear detection
     * @return Consolidated windshear severity
     */
    WindshearSeverity processWindshearDetection(const SensorData& sensor_data);
    
    /**
     * @brief Evaluate escape initiation criteria
     * @param severity Current windshear severity
     * @param aircraft_state Current aircraft state
     * @return True if escape should be initiated
     */
    bool evaluateEscapeInitiation(WindshearSeverity severity, const AircraftState& aircraft_state);
    
    /**
     * @brief Execute escape phase transitions
     * @param aircraft_state Current aircraft state
     */
    void executePhaseTransition(const AircraftState& aircraft_state);
    
    /**
     * @brief Calculate escape commands for current phase
     * @param aircraft_state Current aircraft state
     * @return Control commands for escape
     */
    ControlCommands calculateEscapeCommands(const AircraftState& aircraft_state) const;
    
    /**
     * @brief Monitor escape performance and safety
     * @param aircraft_state Current aircraft state
     */
    void monitorEscapePerformance(const AircraftState& aircraft_state);
    
    /**
     * @brief Update performance metrics
     * @param phase_duration Duration of current phase
     */
    void updatePerformanceMetrics(std::chrono::milliseconds phase_duration);
    
    /**
     * @brief Generate aural alerts for windshear escape
     * @param severity Current windshear severity
     */
    void generateAuralAlerts(WindshearSeverity severity);
    
    /**
     * @brief Coordinate with stall protection system
     * @param target_aoa Target angle of attack
     * @return Adjusted angle of attack considering stall margin
     */
    Degrees coordinateWithStallProtection(Degrees target_aoa) const;
    
    /**
     * @brief Validate escape commands against aircraft limits
     * @param commands Proposed escape commands
     * @param aircraft_state Current aircraft state
     * @return Validated commands within safe limits
     */
    ControlCommands validateEscapeCommands(const ControlCommands& commands, 
                                         const AircraftState& aircraft_state) const;
    
    /**
     * @brief Log escape event for analysis
     * @param event Event description
     * @param severity Windshear severity
     */
    void logEscapeEvent(const std::string& event, WindshearSeverity severity) const;
    
    /**
     * @brief Calculate optimal escape heading
     * @param aircraft_state Current aircraft state
     * @param wind_gradient Wind gradient information
     * @return Optimal escape heading in degrees
     */
    Degrees calculateOptimalEscapeHeading(const AircraftState& aircraft_state,
                                         const WindGradient& wind_gradient) const;
    
    /**
     * @brief Phase-specific guidance methods
     */
    ControlCommands executeDetectionPhase(const AircraftState& aircraft_state) const;
    ControlCommands executeInitialRecoveryPhase(const AircraftState& aircraft_state) const;
    ControlCommands executeSustainedEscapePhase(const AircraftState& aircraft_state) const;
    ControlCommands executeAltitudeRecoveryPhase(const AircraftState& aircraft_state) const;
    ControlCommands executeMonitoringPhase(const AircraftState& aircraft_state) const;
    
    // Configuration
    WindshearEscapeConfig config_;
    std::string name_;
    
    // Current state
    WindshearEscapeStatus escape_status_;
    WindshearSeverity current_severity_;
    bool automatic_autopilot_enabled_;
    
    // Performance tracking
    WindshearEscapePerformanceMetrics performance_metrics_;
    std::chrono::steady_clock::time_point detection_start_time_;
    std::chrono::steady_clock::time_point activation_time_;
    std::chrono::steady_clock::time_point last_update_time_;
    
    // Altitude tracking
    Feet initial_altitude_;
    Feet minimum_altitude_reached_;
    Feet altitude_at_detection_;
    
    // System integration
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    std::shared_ptr<WeatherRadarInterface> weather_radar_;
    std::shared_ptr<AuralAlertSystem> aural_alerts_;
    
    // State management
    std::atomic<bool> initialized_;
    std::atomic<bool> test_mode_active_;
    mutable std::mutex status_mutex_;
    
    // Timing validation
    std::chrono::milliseconds last_detection_time_;
    std::chrono::milliseconds last_activation_time_;
    std::chrono::duration<double, std::milli> average_update_interval_;
    uint32_t update_count_;
    
    // Certification tracking
    ap::certification::CertificationTracker cert_tracker_;
};

} // namespace ap

#endif // WINDSHEAR_ESCAPE_GUIDANCE_H
