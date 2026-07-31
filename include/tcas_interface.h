/**
 * @file tcas_interface.h
 * @brief Traffic Collision Avoidance System (TCAS) Interface
 * 
 * Provides traffic collision avoidance integration with autopilot systems
 * following DO-178C DAL B compliance requirements.
 * 
 * This module interfaces with Mode S transponder systems, processes traffic
 * data, generates resolution advisories, and integrates with flight control
 * computers to provide collision avoidance capabilities.
 * 
 * @author Autopilot System
 * @version 1.0
 * @date 2024
 */

#pragma once

#include <memory>
#include <vector>
#include <chrono>
#include <functional>
#include <map>
#include <string>
#include <atomic>
#include <thread>
#include <mutex>

#include "sensor_interface.h"
#include "avionics_bus_manager.h"
#include "flight_control_computer.h"
#include "tcas_transponder_sensor.h"

namespace ap {

/**
 * @brief TCAS System Status Enumeration
 * 
 * Represents the operational status of the TCAS system
 */
enum class TCASStatus : uint8_t {
    STANDBY = 0,        ///< System on standby
    ACTIVE = 1,         ///< System active and monitoring
    TEST = 2,           ///< System in test mode
    FAILED = 3,         ///< System failure detected
    MAINTENANCE = 4     ///< System in maintenance mode
};

/**
 * @brief Traffic Advisory Types
 * 
 * Classification of traffic advisories based on threat level
 */
enum class TrafficAdvisoryType : uint8_t {
    NONE = 0,           ///< No traffic advisory
    TRAFFIC = 1,        ///< Traffic advisory (TA)
    RESOLUTION = 2,     ///< Resolution advisory (RA)
    CORRECTIVE = 3,     ///< Corrective resolution advisory
    PREVENTIVE = 4      ///< Preventive resolution advisory
};

/**
 * @brief Resolution Advisory Commands
 * 
 * Specific commands for collision avoidance maneuvers
 */
enum class ResolutionAdvisoryCommand : uint8_t {
    NONE = 0,           ///< No resolution advisory
    CLIMB = 1,          ///< Climb command
    DESCEND = 2,        ///< Descend command
    INCREASE_CLIMB = 3, ///< Increase climb rate
    INCREASE_DESCENT = 4, ///< Increase descent rate
    MAINTAIN_VERTICAL_SPEED = 5, ///< Maintain current vertical speed
    LEVEL_OFF = 6,      ///< Level off command
    DO_NOT_CLIMB = 7,   ///< Do not climb (preventive)
    DO_NOT_DESCEND = 8  ///< Do not descend (preventive)
};

/**
 * @brief Traffic Target Information
 * 
 * Contains information about a detected traffic target
 */
struct TrafficTarget {
    uint32_t transponder_code;      ///< Mode S transponder code
    double relative_altitude_ft;    ///< Relative altitude in feet
    double relative_bearing_deg;    ///< Relative bearing in degrees
    double range_nm;               ///< Range in nautical miles
    double closure_rate_kts;       ///< Closure rate in knots
    double vertical_rate_fpm;      ///< Vertical rate in feet per minute
    TrafficAdvisoryType advisory_type; ///< Current advisory type
    std::chrono::steady_clock::time_point last_update; ///< Last update time
    bool is_valid;                 ///< Data validity flag
    
    TrafficTarget() : 
        transponder_code(0),
        relative_altitude_ft(0.0),
        relative_bearing_deg(0.0),
        range_nm(0.0),
        closure_rate_kts(0.0),
        vertical_rate_fpm(0.0),
        advisory_type(TrafficAdvisoryType::NONE),
        last_update(std::chrono::steady_clock::now()),
        is_valid(false) {}
};

/**
 * @brief Resolution Advisory Information
 * 
 * Contains resolution advisory command and parameters
 */
struct ResolutionAdvisory {
    ResolutionAdvisoryCommand command;  ///< RA command
    double target_vertical_rate_fpm;    ///< Target vertical rate
    double minimum_vertical_rate_fpm;   ///< Minimum vertical rate
    double maximum_vertical_rate_fpm;   ///< Maximum vertical rate
    std::chrono::steady_clock::time_point issue_time; ///< RA issue time
    bool is_active;                     ///< RA active flag
    uint32_t threat_transponder_code;   ///< Threat transponder code
    
    ResolutionAdvisory() :
        command(ResolutionAdvisoryCommand::NONE),
        target_vertical_rate_fpm(0.0),
        minimum_vertical_rate_fpm(0.0),
        maximum_vertical_rate_fpm(0.0),
        issue_time(std::chrono::steady_clock::now()),
        is_active(false),
        threat_transponder_code(0) {}
};

/**
 * @brief TCAS Interface Class
 * 
 * Main interface for Traffic Collision Avoidance System integration
 * with autopilot systems. Provides DO-178C DAL B compliant traffic
 * monitoring and collision avoidance capabilities.
 */
class TCASInterface {
public:
    /**
     * @brief Constructor
     * 
     * Initializes TCAS interface with required system components
     * 
     * @param sensor_interface Shared pointer to sensor interface
     * @param bus_manager Shared pointer to avionics bus manager
     * @param fcc Shared pointer to flight control computer
     */
    TCASInterface(std::shared_ptr<SensorInterface> sensor_interface,
                  std::shared_ptr<avionics::AvionicsBusManager> bus_manager,
                  std::shared_ptr<FlightControlComputer> fcc);
    
    /**
     * @brief Destructor
     */
    virtual ~TCASInterface();
    
    /**
     * @brief Initialize TCAS system
     * 
     * Performs system initialization including transponder setup,
     * sensor calibration, and self-test procedures
     * 
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode initialize();
    
    /**
     * @brief Start TCAS monitoring
     * 
     * Begins active traffic monitoring and collision avoidance processing
     * 
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode start();
    
    /**
     * @brief Stop TCAS monitoring
     * 
     * Stops active monitoring and places system in standby mode
     * 
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode stop();
    
    /**
     * @brief Get current TCAS status
     * 
     * @return Current system status
     */
    virtual TCASStatus getStatus() const;
    
    /**
     * @brief Get detected traffic targets
     * 
     * Returns list of currently detected traffic targets
     * 
     * @return Vector of traffic targets
     */
    virtual std::vector<TrafficTarget> getTrafficTargets() const;
    
    /**
     * @brief Get current resolution advisory
     * 
     * Returns active resolution advisory if present
     * 
     * @return Current resolution advisory
     */
    virtual ResolutionAdvisory getCurrentResolutionAdvisory() const;
    
    /**
     * @brief Process traffic data
     * 
     * Main processing loop for traffic monitoring and threat assessment
     * This method is called at 40Hz minimum per DO-178C requirements
     * 
     * @return StatusCode indicating processing result
     */
    virtual StatusCode processTrafficData();
    
    /**
     * @brief Set traffic advisory callback
     * 
     * Registers callback function for traffic advisory notifications
     * 
     * @param callback Function to call on traffic advisory
     */
    virtual void setTrafficAdvisoryCallback(
        std::function<void(const TrafficTarget&)> callback);
    
    /**
     * @brief Set resolution advisory callback
     * 
     * Registers callback function for resolution advisory notifications
     * 
     * @param callback Function to call on resolution advisory
     */
    virtual void setResolutionAdvisoryCallback(
        std::function<void(const ResolutionAdvisory&)> callback);
    
    /**
     * @brief Perform built-in test
     * 
     * Executes comprehensive self-test procedures
     * 
     * @return StatusCode indicating test results
     */
    virtual StatusCode performBuiltInTest();
    
    /**
     * @brief Get system health metrics
     * 
     * Returns current system health and performance metrics
     * 
     * @return Map of health metrics
     */
    virtual std::map<std::string, double> getHealthMetrics() const;
    
    /**
     * @brief Set transponder mode
     * 
     * Configures Mode S transponder operating mode
     * 
     * @param mode Transponder mode (0=STBY, 1=ON, 2=ALT, 3=TEST)
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode setTransponderMode(uint8_t mode);
    
    /**
     * @brief Get transponder mode
     * 
     * @return Current transponder mode
     */
    virtual uint8_t getTransponderMode() const;

protected:
    /**
     * @brief Process Mode S transponder data
     * 
     * Processes incoming Mode S transponder messages
     * 
     * @param transponder_data Raw transponder data
     * @return StatusCode indicating processing result
     */
    virtual StatusCode processModeS(const std::vector<uint8_t>& transponder_data);
    
    /**
     * @brief Assess traffic threats
     * 
     * Analyzes traffic targets to determine threat levels
     * 
     * @return StatusCode indicating assessment result
     */
    virtual StatusCode assessTrafficThreats();
    
    /**
     * @brief Generate resolution advisory
     * 
     * Creates resolution advisory based on threat assessment
     * 
     * @param threat_target Target posing threat
     * @return Generated resolution advisory
     */
    virtual ResolutionAdvisory generateResolutionAdvisory(
        const TrafficTarget& threat_target);
    
    /**
     * @brief Send resolution advisory to FCC
     * 
     * Transmits resolution advisory to flight control computer
     * 
     * @param ra Resolution advisory to send
     * @return StatusCode indicating transmission result
     */
    virtual StatusCode sendResolutionAdvisoryToFCC(const ResolutionAdvisory& ra);
    
    /**
     * @brief Update traffic target
     * 
     * Updates or creates traffic target entry
     * 
     * @param target Traffic target to update
     * @return StatusCode indicating update result
     */
    virtual StatusCode updateTrafficTarget(const TrafficTarget& target);
    
    /**
     * @brief Remove stale traffic targets
     * 
     * Removes traffic targets that haven't been updated recently
     * 
     * @return StatusCode indicating cleanup result
     */
    virtual StatusCode removeStaleTargets();
    
    /**
     * @brief Validate traffic data
     *
     * Validates incoming traffic data for consistency and accuracy
     *
     * @param target Traffic target to validate
     * @return True if data is valid, false otherwise
     */
    virtual bool validateTrafficData(const TrafficTarget& target) const;

    /**
     * @brief Handle TCAS data from ARINC 429 bus
     *
     * Processes TCAS data received from ARINC 429 bus
     *
     * @param label ARINC 429 label
     * @param data Raw data word
     * @param ssm Sign status matrix
     * @return true if data was handled successfully
     */
    virtual bool handleTCASData(avionics::ARINC429Label label, uint32_t data, avionics::ARINC429SSM ssm);

    /**
     * @brief Process transponder reply
     *
     * Processes Mode S transponder reply message
     *
     * @param reply Mode S reply data
     */
    virtual void processTransponderReply(const ModeS_Reply& reply);

private:
    // System components
    std::shared_ptr<SensorInterface> sensor_interface_;
    std::shared_ptr<avionics::AvionicsBusManager> bus_manager_;
    std::shared_ptr<FlightControlComputer> fcc_;
    
    // TCAS subsystem components
    std::shared_ptr<class TCASThreadAssessment> threat_assessment_;
    std::shared_ptr<class TCASTransponderSensor> transponder_sensor_;
    
    // System state
    std::atomic<TCASStatus> status_;
    std::atomic<uint8_t> transponder_mode_;
    std::atomic<bool> monitoring_active_;
    
    // Traffic data
    mutable std::mutex traffic_mutex_;
    std::map<uint32_t, TrafficTarget> traffic_targets_;
    ResolutionAdvisory current_ra_;
    
    // Callbacks
    std::function<void(const TrafficTarget&)> ta_callback_;
    std::function<void(const ResolutionAdvisory&)> ra_callback_;
    
    // Processing thread
    std::thread processing_thread_;
    std::atomic<bool> shutdown_requested_;
    
    // Performance metrics
    mutable std::mutex metrics_mutex_;
    std::map<std::string, double> health_metrics_;
    
    // Timing constraints (per DO-178C requirements)
    static constexpr std::chrono::milliseconds PROCESSING_INTERVAL{25}; // 40Hz
    static constexpr std::chrono::milliseconds MAX_PROCESSING_TIME{50}; // <50ms latency
    static constexpr std::chrono::milliseconds TARGET_TIMEOUT{5000}; // 5 second timeout
    static constexpr std::chrono::milliseconds FAULT_DETECTION_TIME{200}; // 200ms fault detection
    
    // Threat assessment parameters
    static constexpr double MIN_THREAT_RANGE_NM = 6.0;     // Minimum threat range
    static constexpr double MAX_THREAT_RANGE_NM = 40.0;    // Maximum threat range
    static constexpr double MIN_THREAT_ALTITUDE_FT = 850.0; // Minimum threat altitude
    static constexpr double TA_THRESHOLD_SEC = 48.0;       // Traffic advisory threshold
    static constexpr double RA_THRESHOLD_SEC = 35.0;       // Resolution advisory threshold
    
    /**
     * @brief Processing thread function
     * 
     * Main processing loop running at 40Hz minimum
     */
    void processingThreadFunction();
    
    /**
     * @brief Update health metrics
     * 
     * Updates system health and performance metrics
     */
    void updateHealthMetrics();
    
    /**
     * @brief Calculate time to closest approach
     * 
     * Calculates time to closest approach for threat assessment
     * 
     * @param target Traffic target
     * @return Time to closest approach in seconds
     */
    double calculateTimeToClosestApproach(const TrafficTarget& target) const;
    
    /**
     * @brief Calculate threat level
     * 
     * Determines threat level based on target parameters
     * 
     * @param target Traffic target
     * @return Threat level (0=none, 1=TA, 2=RA)
     */
    uint8_t calculateThreatLevel(const TrafficTarget& target) const;
    
    /**
     * @brief Handle TCAS status data
     * 
     * Processes TCAS status data from ARINC 429 bus
     * 
     * @param data ARINC 429 data word
     * @param ssm Source/Sign/Status Matrix
     * @return StatusCode indicating processing result
     */
    StatusCode handleTCASStatus(uint32_t data, avionics::ARINC429SSM ssm);
    
    /**
     * @brief Handle traffic data
     * 
     * Processes traffic data from ARINC 429 bus
     * 
     * @param data ARINC 429 data word
     * @param ssm Source/Sign/Status Matrix
     * @return StatusCode indicating processing result
     */
    StatusCode handleTrafficData(uint32_t data, avionics::ARINC429SSM ssm);
    
    /**
     * @brief Handle resolution advisory data
     * 
     * Processes resolution advisory data from ARINC 429 bus
     * 
     * @param data ARINC 429 data word
     * @param ssm Source/Sign/Status Matrix
     * @return StatusCode indicating processing result
     */
    StatusCode handleResolutionAdvisoryData(uint32_t data, avionics::ARINC429SSM ssm);
};

} // namespace ap