#ifndef AUTOLAND_SYSTEM_H
#define AUTOLAND_SYSTEM_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "navigation_database.h"
#include <atomic>
#include <memory>
#include <mutex>
#include <chrono>
#include <vector>
#include <map>
#include <optional>

namespace ap {

// Forward declarations
class ILSReceiver;
class GPSReceiver;
class AutolandFlareController;
class AutolandSafetyMonitor;
class AutolandPerformanceMonitor;
class AutomaticGoAroundTrigger;
class CoupledGoAroundSystem;

/**
 * @brief CAT III approach category definitions
 */
enum class CATIIICategory : uint8_t {
    CAT_I = 0,      // Decision height 200 ft, RVR 1800 ft
    CAT_II = 1,     // Decision height 100 ft, RVR 1200 ft
    CAT_IIIA = 2,   // Decision height 50 ft, RVR 700 ft
    CAT_IIIB = 3,   // Decision height 0 ft, RVR 150 ft
    CAT_IIIC = 4    // Decision height 0 ft, RVR 0 ft
};

/**
 * @brief Autoland flight phase enumeration
 */
enum class AutolandPhase : uint8_t {
    DISABLED = 0,
    ARMED = 1,
    CAPTURE = 2,
    TRACK = 3,
    FINAL_APPROACH = 4,
    FLARE = 5,
    TOUCHDOWN = 6,
    ROLLOUT = 7,
    COMPLETE = 8,
    ABORT = 9
};

/**
 * @brief Autoland mode enumeration
 */
enum class AutolandMode : uint8_t {
    NONE = 0,
    ILS_APPROACH = 1,
    GPS_APPROACH = 2,
    RNAV_APPROACH = 3,
    COUPLED_APPROACH = 4,
    AUTOLAND = 5
};

/**
 * @brief Autoland safety status enumeration
 */
enum class AutolandSafetyStatus : uint8_t {
    NORMAL = 0,
    CAUTION = 1,
    WARNING = 2,
    CRITICAL = 3,
    ABORT_REQUIRED = 4
};

/**
 * @brief Runway approach data structure
 */
struct RunwayApproachData {
    std::string runway_id;
    GeoPosition runway_threshold;
    Degrees runway_heading;
    Feet runway_elevation;
    Feet runway_length;
    Feet runway_width;
    std::string ils_frequency;
    std::string localizer_frequency;
    std::string glideslope_frequency;
    Degrees glideslope_angle;
    Feet decision_height;
    Feet minimum_visibility;
    CATIIICategory category;
    bool autoland_certified;
};

/**
 * @brief ILS signal data structure
 */
struct ILSSignalData {
    double localizer_deviation;    // Degrees from centerline
    double glideslope_deviation;   // Degrees from glideslope
    double localizer_signal_strength;
    double glideslope_signal_strength;
    bool localizer_valid;
    bool glideslope_valid;
    bool ils_critical_area_clear;
    std::chrono::steady_clock::time_point last_update;
    double course_deviation_indicator; // CDI needle position
    double vertical_deviation_indicator; // VDI needle position
};

/**
 * @brief GPS approach data structure
 */
struct GPSApproachData {
    double lateral_deviation;     // Meters from approach path
    double vertical_deviation;    // Meters from approach path
    double distance_to_threshold; // Meters to runway threshold
    double approach_course;       // Degrees magnetic
    double vertical_angle;        // Degrees descent angle
    bool lateral_guidance_valid;
    bool vertical_guidance_valid;
    bool approach_active;
    GeoPosition current_waypoint;
    GeoPosition next_waypoint;
    std::chrono::steady_clock::time_point last_update;
};

/**
 * @brief Autoland guidance commands
 */
struct AutolandGuidanceCommands {
    double lateral_command;       // Degrees bank angle
    double vertical_command;      // Degrees pitch angle
    double throttle_command;      // Normalized throttle position
    double rudder_command;        // Degrees rudder deflection
    bool guidance_valid;
    AutolandPhase current_phase;
    double approach_speed;        // Knots approach speed
    double sink_rate;            // Feet per minute sink rate
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief Autoland performance metrics
 */
struct AutolandPerformanceMetrics {
    double lateral_tracking_error;    // Meters RMS error
    double vertical_tracking_error;   // Meters RMS error
    double touchdown_rate;           // Feet per minute
    double touchdown_deviation;      // Feet from centerline
    double approach_speed_deviation; // Knots from target
    double flare_initiation_height;  // Feet AGL
    double flare_rate;              // Degrees per second
    double sink_rate;               // Feet per minute sink rate
    bool performance_acceptable;
    std::chrono::steady_clock::time_point landing_time;
    std::string performance_category;
};

/**
 * @brief Autoland safety monitoring data
 */
struct AutolandSafetyMonitoring {
    bool wind_within_limits;
    bool visibility_within_limits;
    bool runway_conditions_acceptable;
    bool ils_signal_quality_acceptable;
    bool gps_signal_quality_acceptable;
    bool aircraft_configuration_valid;
    bool flight_envelope_protection_active;
    bool emergency_abort_capability;
    AutolandSafetyStatus safety_status;
    std::vector<std::string> active_warnings;
    std::vector<std::string> active_cautions;
    std::chrono::steady_clock::time_point last_safety_check;
};

/**
 * @brief Autoland configuration parameters
 */
struct AutolandConfiguration {
    CATIIICategory minimum_category;
    double maximum_crosswind_knots;
    double maximum_tailwind_knots;
    double maximum_sink_rate_fpm;
    double minimum_decision_height_ft;
    double approach_speed_vref_offset;
    double flare_height_ft;
    double touchdown_zone_length_ft;
    double centerline_deviation_limit_ft;
    bool enable_autoland;
    bool enable_rollout_guidance;
    bool enable_automatic_braking;
    std::chrono::milliseconds guidance_update_rate;
    std::chrono::milliseconds safety_monitor_rate;
};

/**
 * @brief ILS/GPS Approach Guidance System
 * 
 * Provides precision approach guidance using ILS or GPS signals
 * Meets CAT III operational requirements with dual-redundant systems
 * 
 * Key Features:
 * - ILS localizer and glideslope tracking
 * - GPS RNAV approach capability
 * - Dual-redundant signal processing
 * - Signal quality monitoring
 * - Approach mode transitions
 * - Fault detection and isolation
 * 
 * DAL: A (catastrophic failure condition)
 */
class AutolandGuidanceSystem {
public:
    explicit AutolandGuidanceSystem(const AutolandConfiguration& config);
    ~AutolandGuidanceSystem();

    /**
     * @brief Initialize the autoland guidance system
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Update guidance with current navigation data
     * @param aircraft_state Current aircraft state
     * @param ils_data ILS signal data
     * @param gps_data GPS approach data
     * @return Status code indicating success or failure
     */
    StatusCode updateGuidance(const AircraftState& aircraft_state,
                            const ILSSignalData& ils_data,
                            const GPSApproachData& gps_data);

    /**
     * @brief Get current guidance commands
     * @return Current autoland guidance commands
     */
    AutolandGuidanceCommands getGuidanceCommands() const;

    /**
     * @brief Set active runway approach data
     * @param runway_data Runway approach configuration
     * @return Status code indicating success or failure
     */
    StatusCode setActiveRunway(const RunwayApproachData& runway_data);

    /**
     * @brief Engage autoland mode
     * @param mode Autoland mode to engage
     * @return Status code indicating success or failure
     */
    StatusCode engageAutoland(AutolandMode mode);

    /**
     * @brief Disengage autoland mode
     * @return Status code indicating success or failure
     */
    StatusCode disengageAutoland();

    /**
     * @brief Get current autoland phase
     * @return Current autoland phase
     */
    AutolandPhase getCurrentPhase() const;

    /**
     * @brief Get autoland mode
     * @return Current autoland mode
     */
    AutolandMode getAutolandMode() const;

    /**
     * @brief Check if autoland is active
     * @return True if autoland is active
     */
    bool isAutolandActive() const;

    /**
     * @brief Validate approach conditions for autoland
     * @param aircraft_state Current aircraft state
     * @return True if conditions are suitable for autoland
     */
    bool validateApproachConditions(const AircraftState& aircraft_state) const;

    /**
     * @brief Get approach performance metrics
     * @return Current approach performance metrics
     */
    AutolandPerformanceMetrics getPerformanceMetrics() const;

private:
    /**
     * @brief Process ILS guidance signals
     * @param ils_data ILS signal data
     * @param aircraft_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode processILSGuidance(const ILSSignalData& ils_data,
                                const AircraftState& aircraft_state);

    /**
     * @brief Process GPS approach guidance
     * @param gps_data GPS approach data
     * @param aircraft_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode processGPSGuidance(const GPSApproachData& gps_data,
                                const AircraftState& aircraft_state);

    /**
     * @brief Update autoland phase based on current conditions
     * @param aircraft_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode updateAutolandPhase(const AircraftState& aircraft_state);

    /**
     * @brief Update performance metrics with current state
     * @param aircraft_state Current aircraft state
     */
    void updatePerformanceMetrics(const AircraftState& aircraft_state);

    /**
     * @brief Generate lateral guidance commands
     * @param lateral_deviation Lateral deviation from approach path
     * @param aircraft_state Current aircraft state
     * @return Lateral guidance command
     */
    double generateLateralGuidance(double lateral_deviation,
                                 const AircraftState& aircraft_state);

    /**
     * @brief Generate vertical guidance commands
     * @param vertical_deviation Vertical deviation from approach path
     * @param aircraft_state Current aircraft state
     * @return Vertical guidance command
     */
    double generateVerticalGuidance(double vertical_deviation,
                                  const AircraftState& aircraft_state);

    /**
     * @brief Generate throttle commands for approach speed control
     * @param speed_error Speed error from target approach speed
     * @param aircraft_state Current aircraft state
     * @return Throttle command
     */
    double generateThrottleGuidance(double speed_error,
                                  const AircraftState& aircraft_state);

    /**
     * @brief Validate signal quality for autoland operations
     * @param ils_data ILS signal data
     * @param gps_data GPS approach data
     * @return True if signal quality is acceptable
     */
    bool validateSignalQuality(const ILSSignalData& ils_data,
                             const GPSApproachData& gps_data) const;

    AutolandConfiguration config_;
    AutolandPhase current_phase_;
    AutolandMode current_mode_;
    RunwayApproachData active_runway_;
    AutolandGuidanceCommands guidance_commands_;
    AutolandPerformanceMetrics performance_metrics_;
    
    std::atomic<bool> autoland_active_;
    std::atomic<bool> initialized_;
    mutable std::mutex mutex_;
    
    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point phase_start_time_;
};

/**
 * @brief Autoland Flare Controller
 * 
 * Controls aircraft flare maneuver during final approach and touchdown
 * Implements exponential flare law with ground effect compensation
 * 
 * Key Features:
 * - Radar altimeter-based flare initiation
 * - Exponential flare law implementation
 * - Ground effect compensation
 * - Touchdown rate control
 * - Centerline tracking maintenance
 * 
 * DAL: A (catastrophic failure condition)
 */
class AutolandFlareController {
public:
    explicit AutolandFlareController(const AutolandConfiguration& config);
    ~AutolandFlareController();

    /**
     * @brief Initialize flare controller
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Update flare control with current state
     * @param aircraft_state Current aircraft state
     * @param radar_altitude Radar altitude in feet
     * @return Status code indicating success or failure
     */
    StatusCode updateFlareControl(const AircraftState& aircraft_state,
                                Feet radar_altitude);

    /**
     * @brief Get flare control commands
     * @return Flare control commands
     */
    ControlCommands getFlareCommands() const;

    /**
     * @brief Check if flare is active
     * @return True if flare is active
     */
    bool isFlareActive() const;

    /**
     * @brief Get flare performance metrics
     * @return Flare performance metrics
     */
    AutolandPerformanceMetrics getFlareMetrics() const;

private:
    /**
     * @brief Calculate exponential flare trajectory
     * @param radar_altitude Current radar altitude
     * @param airspeed Current airspeed
     * @return Target pitch angle for flare
     */
    double calculateFlareTrajectory(Feet radar_altitude, Knots airspeed);

    /**
     * @brief Apply ground effect compensation
     * @param radar_altitude Current radar altitude
     * @param base_pitch_command Base pitch command
     * @return Compensated pitch command
     */
    double applyGroundEffectCompensation(Feet radar_altitude,
                                       double base_pitch_command);

    /**
     * @brief Control touchdown rate
     * @param current_sink_rate Current sink rate
     * @param target_sink_rate Target sink rate
     * @return Pitch adjustment for sink rate control
     */
    double controlTouchdownRate(double current_sink_rate,
                              double target_sink_rate);

    AutolandConfiguration config_;
    ControlCommands flare_commands_;
    AutolandPerformanceMetrics flare_metrics_;
    
    std::atomic<bool> flare_active_;
    std::atomic<bool> initialized_;
    mutable std::mutex mutex_;
    
    Feet flare_initiation_height_;
    std::chrono::steady_clock::time_point flare_start_time_;
    double initial_sink_rate_;
    double target_touchdown_rate_;
};

/**
 * @brief Autoland Safety Monitor
 * 
 * Monitors autoland safety conditions and provides abort decisions
 * Implements comprehensive safety monitoring per CAT III requirements
 * 
 * Key Features:
 * - Weather condition monitoring
 * - Aircraft configuration validation
 * - Signal quality assessment
 * - Performance trend analysis
 * - Automatic abort decision logic
 * - Safety margin enforcement
 * 
 * DAL: A (catastrophic failure condition)
 */
class AutolandSafetyMonitor {
public:
    explicit AutolandSafetyMonitor(const AutolandConfiguration& config);
    ~AutolandSafetyMonitor();

    /**
     * @brief Initialize safety monitor
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Update safety monitoring
     * @param aircraft_state Current aircraft state
     * @param weather_data Current weather conditions
     * @param ils_data ILS signal data
     * @param gps_data GPS approach data
     * @param performance_metrics Current performance metrics
     * @return Status code indicating success or failure
     */
    StatusCode updateSafetyMonitoring(const AircraftState& aircraft_state,
                                    const WeatherData& weather_data,
                                    const ILSSignalData& ils_data,
                                    const GPSApproachData& gps_data,
                                    const AutolandPerformanceMetrics& performance_metrics);

    /**
     * @brief Get current safety status
     * @return Current safety monitoring status
     */
    AutolandSafetyMonitoring getSafetyStatus() const;

    /**
     * @brief Check if autoland abort is required
     * @return True if abort is required
     */
    bool isAbortRequired() const;

    /**
     * @brief Get abort reason
     * @return Reason for abort requirement
     */
    std::string getAbortReason() const;

    /**
     * @brief Validate landing conditions
     * @param aircraft_state Current aircraft state
     * @param weather_data Current weather conditions
     * @return True if conditions are acceptable for landing
     */
    bool validateLandingConditions(const AircraftState& aircraft_state,
                                 const WeatherData& weather_data) const;

private:
    /**
     * @brief Monitor weather conditions
     * @param weather_data Current weather conditions
     * @return Safety status for weather conditions
     */
    AutolandSafetyStatus monitorWeatherConditions(const WeatherData& weather_data);

    /**
     * @brief Monitor signal quality
     * @param ils_data ILS signal data
     * @param gps_data GPS approach data
     * @return Safety status for signal quality
     */
    AutolandSafetyStatus monitorSignalQuality(const ILSSignalData& ils_data,
                                            const GPSApproachData& gps_data);

    /**
     * @brief Monitor performance trends
     * @param performance_metrics Current performance metrics
     * @return Safety status for performance trends
     */
    AutolandSafetyStatus monitorPerformanceTrends(const AutolandPerformanceMetrics& performance_metrics);

    /**
     * @brief Evaluate abort conditions
     * @param aircraft_state Current aircraft state
     * @return True if abort conditions are met
     */
    bool evaluateAbortConditions(const AircraftState& aircraft_state);

    AutolandConfiguration config_;
    AutolandSafetyMonitoring safety_status_;
    
    std::atomic<bool> abort_required_;
    std::atomic<bool> initialized_;
    mutable std::mutex mutex_;
    
    std::string abort_reason_;
    std::chrono::steady_clock::time_point last_safety_check_;
    std::vector<AutolandPerformanceMetrics> performance_history_;
};

/**
 * @brief Complete Autoland System
 * 
 * Integrates all autoland components for CAT III operations
 * Provides unified interface for autoland functionality
 * 
 * Key Features:
 * - Complete CAT III autoland capability
 * - Dual-redundant systems
 * - Comprehensive safety monitoring
 * - Performance validation
 * - Certification evidence generation
 * - Integration with existing autopilot
 * 
 * DAL: A (catastrophic failure condition)
 */
class AutolandSystem {
public:
    explicit AutolandSystem(const AutolandConfiguration& config,
                          std::shared_ptr<FlightControlComputer> fcc,
                          std::shared_ptr<AutopilotFlightDirector> afd);
    ~AutolandSystem();

    /**
     * @brief Initialize complete autoland system
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Update autoland system
     * @param aircraft_state Current aircraft state
     * @param weather_data Current weather conditions
     * @param ils_data ILS signal data
     * @param gps_data GPS approach data
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& aircraft_state,
                     const WeatherData& weather_data,
                     const ILSSignalData& ils_data,
                     const GPSApproachData& gps_data);

    /**
     * @brief Engage autoland for specified runway
     * @param runway_data Runway approach configuration
     * @param mode Autoland mode to engage
     * @return Status code indicating success or failure
     */
    StatusCode engageAutoland(const RunwayApproachData& runway_data,
                            AutolandMode mode);

    /**
     * @brief Disengage autoland system
     * @return Status code indicating success or failure
     */
    StatusCode disengageAutoland();

    /**
     * @brief Execute autoland abort
     * @param reason Reason for abort
     * @return Status code indicating success or failure
     */
    StatusCode executeAbort(const std::string& reason);

    /**
     * @brief Get autoland status
     * @return Current autoland status
     */
    AutolandPhase getAutolandStatus() const;

    /**
     * @brief Get safety monitoring status
     * @return Current safety monitoring status
     */
    AutolandSafetyMonitoring getSafetyStatus() const;

    /**
     * @brief Get performance metrics
     * @return Current performance metrics
     */
    AutolandPerformanceMetrics getPerformanceMetrics() const;

    /**
     * @brief Generate certification evidence
     * @return Map of certification evidence
     */
    std::map<std::string, std::string> generateCertificationEvidence() const;

    /**
     * @brief Validate autoland capability for runway
     * @param runway_data Runway approach configuration
     * @param aircraft_state Current aircraft state
     * @param weather_data Current weather conditions
     * @return True if autoland is possible
     */
    bool validateAutolandCapability(const RunwayApproachData& runway_data,
                                  const AircraftState& aircraft_state,
                                  const WeatherData& weather_data) const;

    /**
     * @brief Set automatic go-around trigger interface
     * @param trigger Automatic go-around trigger system
     *
     * Per FR-AFDM-04: Enables automatic transition from Approach to
     * Go-Around when landing abort conditions are detected.
     */
    void setAutomaticGoAroundTrigger(std::shared_ptr<AutomaticGoAroundTrigger> trigger);

    /**
     * @brief Set coupled go-around system interface
     * @param go_around Coupled go-around system
     */
    void setCoupledGoAroundSystem(std::shared_ptr<CoupledGoAroundSystem> go_around);

private:
    /**
     * @brief Integrate guidance commands with FCC
     * @param guidance_commands Autoland guidance commands
     * @return Status code indicating success or failure
     */
    StatusCode integrateWithFCC(const AutolandGuidanceCommands& guidance_commands);
    bool goAroundActiveUnlocked() const;
    StatusCode abortUnlocked(const std::string& reason, const SensorData* sample,
                             std::optional<StatusCode> activation);

    /**
     * @brief Handle autoland phase transitions
     * @param new_phase New autoland phase
     * @return Status code indicating success or failure
     */
    StatusCode handlePhaseTransition(AutolandPhase new_phase);

    /**
     * @brief Monitor system health
     * @return Status code indicating system health
     */
    StatusCode monitorSystemHealth();

    AutolandConfiguration config_;
    
    std::unique_ptr<AutolandGuidanceSystem> guidance_system_;
    std::unique_ptr<AutolandFlareController> flare_controller_;
    std::unique_ptr<AutolandSafetyMonitor> safety_monitor_;
    
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<AutomaticGoAroundTrigger> automatic_go_around_trigger_;
    std::shared_ptr<CoupledGoAroundSystem> coupled_go_around_;
    StatusCode abort_result_ = StatusCode::OK;

    std::atomic<bool> autoland_active_;
    std::atomic<bool> initialized_;
    mutable std::mutex mutex_;
    
    RunwayApproachData active_runway_;
    AutolandPhase current_phase_;
    AutolandMode current_mode_;
    
    std::chrono::steady_clock::time_point engagement_time_;
    std::chrono::steady_clock::time_point last_update_time_;
    
    std::map<std::string, std::string> certification_evidence_;
};

} // namespace ap

#endif // AUTOLAND_SYSTEM_H
