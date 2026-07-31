/*
 * Ground Proximity Warning System (GPWS) Interface
 * 
 * This file defines the interface for the Ground Proximity Warning System,
 * providing terrain awareness and warning capabilities for autopilot systems.
 * 
 * DO-178C DAL B compliance required for safety-critical terrain awareness functions.
 * 
 * @file gpws_system.h
 * @author Claude Code
 * @date 2025-07-08
 * @version 1.0
 */

#pragma once

#include <memory>
#include <vector>
#include <chrono>
#include <string>
#include <functional>

#include "sensor_interface.h"
#include "navigation_database.h"
#include "warning_system.h"
#include "certification.h"

namespace autopilot {
namespace gpws {

using ap::Feet;
using ap::Knots;
using ap::Degrees;
using ap::FeetPerMinute;
using ap::Position;
using ap::StatusCode;
using ap::SensorInterface;
using ap::NavigationDatabaseManager;
using ap::WarningSystem;
using ap::WarningConfig;
using ap::WarningPriority;
using ap::WarningType;
using ap::certification::CertificationManager;

/**
 * @brief Status codes for GPWS operations
 * 
 * Standardized error codes for GPWS system operations
 * following existing codebase patterns.
 */
enum class GPWSStatusCode : uint8_t {
    SUCCESS = 0,
    INITIALIZATION_FAILED = 1,
    SENSOR_FAULT = 2,
    DATABASE_ERROR = 3,
    TIMING_VIOLATION = 4,
    CONFIGURATION_ERROR = 5,
    SYSTEM_DISABLED = 6,
    INVALID_STATE = 7,
    MEMORY_ERROR = 8,
    COMMUNICATION_ERROR = 9
};

/**
 * @brief GPWS operational modes
 * 
 * Standard GPWS modes as defined by aviation standards.
 * Each mode monitors specific flight conditions and hazards.
 */
enum class GPWSMode : uint8_t {
    MODE_1 = 1,  // Excessive descent rate
    MODE_2 = 2,  // Excessive terrain closure rate
    MODE_3 = 3,  // Altitude loss after takeoff
    MODE_4 = 4,  // Unsafe terrain clearance
    MODE_5 = 5,  // Excessive descent below glideslope
    MODE_6 = 6,  // Callouts and advisory messages
    MODE_7 = 7   // Future TAWS integration
};

/**
 * @brief Alert severity levels
 * 
 * Hierarchical alert severity system for crew notification
 * and system response coordination.
 */
enum class AlertSeverity : uint8_t {
    NONE = 0,
    ADVISORY = 1,
    CAUTION = 2,
    WARNING = 3,
    CRITICAL = 4
};

/**
 * @brief Flight phase enumeration
 * 
 * Current flight phase affects GPWS mode sensitivity
 * and alert thresholds.
 */
enum class FlightPhase : uint8_t {
    UNKNOWN = 0,
    PREFLIGHT = 1,
    TAXI = 2,
    TAKEOFF = 3,
    CLIMB = 4,
    CRUISE = 5,
    DESCENT = 6,
    APPROACH = 7,
    LANDING = 8,
    ROLLOUT = 9,
    PARKING = 10
};

/**
 * @brief GPWS alert structure
 * 
 * Complete alert information including timing, severity,
 * and required crew notifications.
 */
struct GPWSAlert {
    GPWSMode mode;
    AlertSeverity severity;
    std::string message;
    std::string aural_message;
    std::chrono::steady_clock::time_point alert_time;
    bool aural_alert_required;
    bool visual_alert_required;
    bool master_warning_required;
    uint32_t alert_id;
    
    GPWSAlert() : mode(GPWSMode::MODE_1), severity(AlertSeverity::NONE),
                  aural_alert_required(false), visual_alert_required(false),
                  master_warning_required(false), alert_id(0) {}
};

/**
 * @brief Aircraft state for GPWS processing
 * 
 * Complete aircraft state information required for
 * GPWS mode processing and alert generation.
 */
struct AircraftState {
    // Position and navigation
    Position position;
    Feet pressure_altitude;
    Feet radio_altitude;
    Degrees track_angle;
    Knots ground_speed;
    Knots indicated_airspeed;
    
    // Attitude and rates
    Degrees pitch_angle;
    Degrees roll_angle;
    Degrees heading;
    double vertical_speed;  // ft/min
    double radio_altitude_rate;  // ft/min
    
    // Flight configuration
    FlightPhase flight_phase;
    bool gear_down;
    bool flaps_extended;
    Degrees glideslope_deviation;
    bool loc_deviation_valid;
    bool glideslope_valid;
    
    // System status
    bool autopilot_engaged;
    bool flight_director_engaged;
    std::chrono::steady_clock::time_point timestamp;
    
    AircraftState() : pressure_altitude(0), radio_altitude(0),
                      track_angle(0), ground_speed(0), indicated_airspeed(0),
                      pitch_angle(0), roll_angle(0), heading(0),
                      vertical_speed(0), radio_altitude_rate(0),
                      flight_phase(FlightPhase::UNKNOWN),
                      gear_down(false), flaps_extended(false),
                      glideslope_deviation(0), loc_deviation_valid(false),
                      glideslope_valid(false), autopilot_engaged(false),
                      flight_director_engaged(false) {}
};

/**
 * @brief GPWS configuration structure
 * 
 * System configuration parameters for GPWS modes
 * and alert thresholds.
 */
struct GPWSConfiguration {
    // Mode enable/disable
    bool mode1_enabled;
    bool mode2_enabled;
    bool mode3_enabled;
    bool mode4_enabled;
    bool mode5_enabled;
    bool mode6_enabled;
    bool taws_enabled;
    
    // Timing requirements (DO-178C DAL B)
    std::chrono::milliseconds processing_cycle_time;
    std::chrono::milliseconds maximum_alert_latency;
    std::chrono::milliseconds fault_detection_time;
    
    // Alert thresholds
    Feet mode1_threshold_high;
    Feet mode1_threshold_low;
    Feet mode2_threshold;
    Feet mode3_threshold;
    Feet mode4_threshold;
    Degrees mode5_glideslope_threshold;
    
    // Callout altitudes
    std::vector<Feet> callout_altitudes;
    
    // System parameters
    bool system_enabled;
    uint32_t update_rate_hz;
    
    GPWSConfiguration() : mode1_enabled(true), mode2_enabled(true),
                          mode3_enabled(true), mode4_enabled(true),
                          mode5_enabled(true), mode6_enabled(true),
                          taws_enabled(false),
                          processing_cycle_time(std::chrono::milliseconds(20)),
                          maximum_alert_latency(std::chrono::milliseconds(200)),
                          fault_detection_time(std::chrono::milliseconds(100)),
                          mode1_threshold_high(2450), mode1_threshold_low(1000),
                          mode2_threshold(1750), mode3_threshold(200),
                          mode4_threshold(500), mode5_glideslope_threshold(2.0),
                          system_enabled(true), update_rate_hz(50) {
        callout_altitudes = {2500, 1000, 500, 400, 300, 200, 100, 50, 40, 30, 20, 10};
    }
};

/**
 * @brief GPWS System Interface
 * 
 * Main interface for Ground Proximity Warning System functionality.
 * Provides terrain awareness, alert generation, and crew notification
 * capabilities with DO-178C DAL B compliance.
 */
class GPWSSystem {
public:
    virtual ~GPWSSystem() = default;
    
    /**
     * @brief Initialize GPWS system
     * 
     * Initializes the GPWS system with configuration parameters,
     * sensor interfaces, and database connections.
     * 
     * @param config GPWS configuration parameters
     * @param sensor_interface Sensor interface for aircraft state
     * @param nav_database Navigation database for terrain data
     * @param warning_system Warning system for crew notifications
     * @return GPWSStatusCode indicating success or failure
     */
    virtual GPWSStatusCode initialize(
        const GPWSConfiguration& config,
        std::shared_ptr<SensorInterface> sensor_interface,
        std::shared_ptr<NavigationDatabaseManager> nav_database,
        std::shared_ptr<WarningSystem> warning_system
    ) = 0;
    
    /**
     * @brief Update GPWS system with current aircraft state
     * 
     * Processes current aircraft state through all enabled GPWS modes
     * and generates appropriate alerts. Must be called at configured
     * update rate (typically 50Hz).
     * 
     * @param state Current aircraft state
     * @return GPWSStatusCode indicating processing status
     */
    virtual GPWSStatusCode update(const AircraftState& state) = 0;
    
    /**
     * @brief Process and retrieve active alerts
     * 
     * Retrieves current active alerts from all GPWS modes.
     * Alerts are sorted by severity and time.
     * 
     * @param alerts Vector to receive active alerts
     * @return GPWSStatusCode indicating retrieval status
     */
    virtual GPWSStatusCode getActiveAlerts(std::vector<GPWSAlert>& alerts) const = 0;
    
    /**
     * @brief Get system operational status
     * 
     * @return true if system is operational and enabled
     */
    virtual bool isSystemOperational() const = 0;
    
    /**
     * @brief Enable or disable GPWS system
     * 
     * @param enabled true to enable, false to disable
     * @return GPWSStatusCode indicating status change result
     */
    virtual GPWSStatusCode setSystemEnabled(bool enabled) = 0;
    
    /**
     * @brief Update system configuration
     * 
     * Updates GPWS configuration parameters. Changes take effect
     * on next update cycle.
     * 
     * @param config New configuration parameters
     * @return GPWSStatusCode indicating configuration update status
     */
    virtual GPWSStatusCode updateConfiguration(const GPWSConfiguration& config) = 0;
    
    /**
     * @brief Run built-in tests
     * 
     * Executes comprehensive built-in test sequence for
     * GPWS system validation and fault detection.
     * 
     * @return GPWSStatusCode indicating test results
     */
    virtual GPWSStatusCode runBuiltInTests() = 0;
    
    /**
     * @brief Get system performance metrics
     * 
     * Retrieves timing and performance metrics for
     * DO-178C compliance validation.
     * 
     * @return System performance metrics
     */
    virtual std::string getPerformanceMetrics() const = 0;
    
    /**
     * @brief Get current configuration
     * 
     * @return Current system configuration
     */
    virtual const GPWSConfiguration& getConfiguration() const = 0;
    
    /**
     * @brief Set alert callback function
     * 
     * Registers callback function for immediate alert notification.
     * Callback is invoked when new alerts are generated.
     * 
     * @param callback Alert notification callback
     */
    virtual void setAlertCallback(std::function<void(const GPWSAlert&)> callback) = 0;
    
    /**
     * @brief Get system status information
     * 
     * @return Detailed system status string
     */
    virtual std::string getSystemStatus() const = 0;
    
    /**
     * @brief Register requirement tracing
     * 
     * Registers requirement tracing for DO-178C compliance.
     * Links implementation to specific requirements.
     * 
     * @param requirement_id Requirement identifier
     * @param description Requirement description
     */
    virtual void registerRequirementTrace(
        const std::string& requirement_id,
        const std::string& description
    ) = 0;
};

/**
 * @brief GPWS System Factory
 * 
 * Factory class for creating GPWS system instances
 * with appropriate configuration and dependencies.
 */
class GPWSSystemFactory {
public:
    /**
     * @brief Create GPWS system instance
     * 
     * Creates and configures a GPWS system instance with
     * specified configuration and dependencies.
     * 
     * @param config System configuration
     * @param sensor_interface Sensor interface
     * @param nav_database Navigation database
     * @param warning_system Warning system
     * @return Unique pointer to configured GPWS system
     */
    static std::unique_ptr<GPWSSystem> create(
        const GPWSConfiguration& config,
        std::shared_ptr<SensorInterface> sensor_interface,
        std::shared_ptr<NavigationDatabaseManager> nav_database,
        std::shared_ptr<WarningSystem> warning_system
    );
    
    /**
     * @brief Create GPWS system with default configuration
     * 
     * Creates GPWS system with default configuration parameters
     * suitable for most aircraft applications.
     * 
     * @param sensor_interface Sensor interface
     * @param nav_database Navigation database
     * @param warning_system Warning system
     * @return Unique pointer to configured GPWS system
     */
    static std::unique_ptr<GPWSSystem> createDefault(
        std::shared_ptr<SensorInterface> sensor_interface,
        std::shared_ptr<NavigationDatabaseManager> nav_database,
        std::shared_ptr<WarningSystem> warning_system
    );
};

} // namespace gpws
} // namespace autopilot