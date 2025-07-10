/**
 * @file tcas_threat_assessment.h
 * @brief TCAS Threat Assessment and Resolution Advisory Logic
 * 
 * Provides traffic threat assessment and resolution advisory generation
 * for TCAS collision avoidance systems, following DO-178C DAL B compliance.
 * 
 * This module analyzes traffic targets, determines threat levels, and
 * generates appropriate resolution advisories for collision avoidance.
 * 
 * @author Autopilot System
 * @version 1.0
 * @date 2024
 */

#pragma once

#include <memory>
#include <vector>
#include <chrono>
#include <map>
#include <string>
#include <atomic>
#include <mutex>
#include <functional>

#include "tcas_interface.h"
#include "sensor_interface.h"

namespace ap {

/**
 * @brief Threat Assessment Level
 * 
 * Classification of traffic threat levels
 */
enum class ThreatLevel : uint8_t {
    NO_THREAT = 0,      ///< No threat detected
    DISTANT_TRAFFIC = 1, ///< Distant traffic, no threat
    TRAFFIC_ADVISORY = 2, ///< Traffic advisory level
    RESOLUTION_ADVISORY = 3, ///< Resolution advisory level
    CRITICAL_THREAT = 4  ///< Critical threat requiring immediate action
};

/**
 * @brief Traffic Alert Parameters
 * 
 * Configuration parameters for traffic alerts
 */
struct TrafficAlertParameters {
    double ta_time_threshold_sec;       ///< Traffic advisory time threshold
    double ra_time_threshold_sec;       ///< Resolution advisory time threshold
    double horizontal_miss_distance_ft; ///< Horizontal miss distance
    double vertical_miss_distance_ft;   ///< Vertical miss distance
    double sensitivity_level;           ///< Sensitivity level (1-7)
    double own_altitude_ft;             ///< Own aircraft altitude
    double own_vertical_rate_fpm;       ///< Own aircraft vertical rate
    
    TrafficAlertParameters() :
        ta_time_threshold_sec(48.0),
        ra_time_threshold_sec(35.0),
        horizontal_miss_distance_ft(1200.0),
        vertical_miss_distance_ft(600.0),
        sensitivity_level(3.0),
        own_altitude_ft(0.0),
        own_vertical_rate_fpm(0.0) {}
};

/**
 * @brief Threat Assessment Result
 * 
 * Result of traffic threat assessment
 */
struct ThreatAssessmentResult {
    ThreatLevel threat_level;           ///< Assessed threat level
    double time_to_closest_approach_sec; ///< Time to closest approach
    double horizontal_miss_distance_ft;  ///< Predicted horizontal miss distance
    double vertical_miss_distance_ft;    ///< Predicted vertical miss distance
    double closure_rate_kts;            ///< Closure rate
    bool requires_resolution_advisory;   ///< RA required flag
    TrafficAdvisoryType advisory_type;   ///< Recommended advisory type
    std::chrono::steady_clock::time_point assessment_time; ///< Assessment timestamp
    
    ThreatAssessmentResult() :
        threat_level(ThreatLevel::NO_THREAT),
        time_to_closest_approach_sec(0.0),
        horizontal_miss_distance_ft(0.0),
        vertical_miss_distance_ft(0.0),
        closure_rate_kts(0.0),
        requires_resolution_advisory(false),
        advisory_type(TrafficAdvisoryType::NONE),
        assessment_time(std::chrono::steady_clock::now()) {}
};

/**
 * @brief Resolution Advisory Generator
 * 
 * Generates resolution advisories based on threat assessment
 */
class ResolutionAdvisoryGenerator {
public:
    /**
     * @brief Constructor
     * 
     * Initializes resolution advisory generator
     * 
     * @param sensor_interface Shared pointer to sensor interface
     */
    ResolutionAdvisoryGenerator(std::shared_ptr<SensorInterface> sensor_interface);
    
    /**
     * @brief Destructor
     */
    virtual ~ResolutionAdvisoryGenerator();
    
    /**
     * @brief Generate resolution advisory
     * 
     * Generates appropriate resolution advisory based on threat assessment
     * 
     * @param threat_target Traffic target posing threat
     * @param assessment_result Threat assessment result
     * @param alert_params Alert parameters
     * @return Generated resolution advisory
     */
    virtual ResolutionAdvisory generateResolutionAdvisory(
        const TrafficTarget& threat_target,
        const ThreatAssessmentResult& assessment_result,
        const TrafficAlertParameters& alert_params);
    
    /**
     * @brief Update resolution advisory
     * 
     * Updates existing resolution advisory based on current conditions
     * 
     * @param current_ra Current resolution advisory
     * @param threat_target Updated threat target
     * @param assessment_result Updated threat assessment
     * @param alert_params Alert parameters
     * @return Updated resolution advisory
     */
    virtual ResolutionAdvisory updateResolutionAdvisory(
        const ResolutionAdvisory& current_ra,
        const TrafficTarget& threat_target,
        const ThreatAssessmentResult& assessment_result,
        const TrafficAlertParameters& alert_params);
    
    /**
     * @brief Check for resolution advisory termination
     * 
     * Determines if resolution advisory should be terminated
     * 
     * @param current_ra Current resolution advisory
     * @param threat_target Current threat target
     * @param assessment_result Current threat assessment
     * @return True if RA should be terminated, false otherwise
     */
    virtual bool shouldTerminateResolutionAdvisory(
        const ResolutionAdvisory& current_ra,
        const TrafficTarget& threat_target,
        const ThreatAssessmentResult& assessment_result);

protected:
    /**
     * @brief Calculate required vertical rate
     * 
     * Calculates required vertical rate for collision avoidance
     * 
     * @param threat_target Threat target
     * @param assessment_result Threat assessment
     * @param alert_params Alert parameters
     * @return Required vertical rate in feet per minute
     */
    virtual double calculateRequiredVerticalRate(
        const TrafficTarget& threat_target,
        const ThreatAssessmentResult& assessment_result,
        const TrafficAlertParameters& alert_params);
    
    /**
     * @brief Determine optimal resolution command
     * 
     * Determines optimal resolution advisory command
     * 
     * @param threat_target Threat target
     * @param assessment_result Threat assessment
     * @param alert_params Alert parameters
     * @return Optimal resolution advisory command
     */
    virtual ResolutionAdvisoryCommand determineOptimalResolutionCommand(
        const TrafficTarget& threat_target,
        const ThreatAssessmentResult& assessment_result,
        const TrafficAlertParameters& alert_params);
    
    /**
     * @brief Check command constraints
     * 
     * Validates resolution advisory command against aircraft constraints
     * 
     * @param command Proposed command
     * @param alert_params Alert parameters
     * @return True if command is valid, false otherwise
     */
    virtual bool checkCommandConstraints(
        ResolutionAdvisoryCommand command,
        const TrafficAlertParameters& alert_params);

private:
    std::shared_ptr<SensorInterface> sensor_interface_;
    
    // Resolution advisory parameters
    static constexpr double MIN_CLIMB_RATE_FPM = 1500.0;   // Minimum climb rate
    static constexpr double MIN_DESCENT_RATE_FPM = 1500.0; // Minimum descent rate
    static constexpr double MAX_CLIMB_RATE_FPM = 2500.0;   // Maximum climb rate
    static constexpr double MAX_DESCENT_RATE_FPM = 2500.0; // Maximum descent rate
    static constexpr double REVERSAL_THRESHOLD_SEC = 5.0;  // Command reversal threshold
    static constexpr double STRENGTHEN_THRESHOLD_SEC = 2.0; // Command strengthen threshold
};

/**
 * @brief TCAS Threat Assessment Engine
 * 
 * Provides comprehensive traffic threat assessment and resolution advisory
 * generation for TCAS collision avoidance systems.
 */
class TCASThreadAssessment {
public:
    /**
     * @brief Constructor
     * 
     * Initializes threat assessment engine
     * 
     * @param sensor_interface Shared pointer to sensor interface
     */
    TCASThreadAssessment(std::shared_ptr<SensorInterface> sensor_interface);
    
    /**
     * @brief Destructor
     */
    virtual ~TCASThreadAssessment();
    
    /**
     * @brief Initialize threat assessment
     * 
     * Initializes threat assessment engine with default parameters
     * 
     * @return StatusCode indicating initialization result
     */
    virtual StatusCode initialize();
    
    /**
     * @brief Assess traffic threat
     * 
     * Performs comprehensive threat assessment for traffic target
     * 
     * @param target Traffic target to assess
     * @param alert_params Alert parameters
     * @return Threat assessment result
     */
    virtual ThreatAssessmentResult assessTrafficThreat(
        const TrafficTarget& target,
        const TrafficAlertParameters& alert_params);
    
    /**
     * @brief Set alert parameters
     * 
     * Configures traffic alert parameters
     * 
     * @param params Alert parameters to set
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode setAlertParameters(const TrafficAlertParameters& params);
    
    /**
     * @brief Get alert parameters
     * 
     * @return Current alert parameters
     */
    virtual TrafficAlertParameters getAlertParameters() const;
    
    /**
     * @brief Update sensitivity level
     * 
     * Updates TCAS sensitivity level based on altitude and conditions
     * 
     * @param altitude_ft Current altitude in feet
     * @return Updated sensitivity level
     */
    virtual double updateSensitivityLevel(double altitude_ft);
    
    /**
     * @brief Get resolution advisory generator
     * 
     * @return Shared pointer to resolution advisory generator
     */
    virtual std::shared_ptr<ResolutionAdvisoryGenerator> getResolutionAdvisoryGenerator();
    
    /**
     * @brief Perform threat assessment self-test
     * 
     * Executes self-test procedures for threat assessment logic
     * 
     * @return StatusCode indicating test results
     */
    virtual StatusCode performSelfTest();

protected:
    /**
     * @brief Calculate time to closest approach
     * 
     * Calculates time to closest approach using current trajectory
     * 
     * @param target Traffic target
     * @param alert_params Alert parameters
     * @return Time to closest approach in seconds
     */
    virtual double calculateTimeToClosestApproach(
        const TrafficTarget& target,
        const TrafficAlertParameters& alert_params);
    
    /**
     * @brief Calculate miss distances
     * 
     * Calculates predicted horizontal and vertical miss distances
     * 
     * @param target Traffic target
     * @param alert_params Alert parameters
     * @return Pair of horizontal and vertical miss distances
     */
    virtual std::pair<double, double> calculateMissDistances(
        const TrafficTarget& target,
        const TrafficAlertParameters& alert_params);
    
    /**
     * @brief Determine threat level
     * 
     * Determines threat level based on assessment parameters
     * 
     * @param time_to_cpa Time to closest approach
     * @param horizontal_miss_distance Horizontal miss distance
     * @param vertical_miss_distance Vertical miss distance
     * @param alert_params Alert parameters
     * @return Assessed threat level
     */
    virtual ThreatLevel determineThreatLevel(
        double time_to_cpa,
        double horizontal_miss_distance,
        double vertical_miss_distance,
        const TrafficAlertParameters& alert_params);
    
    /**
     * @brief Validate assessment inputs
     * 
     * Validates threat assessment input parameters
     * 
     * @param target Traffic target
     * @param alert_params Alert parameters
     * @return True if inputs are valid, false otherwise
     */
    virtual bool validateAssessmentInputs(
        const TrafficTarget& target,
        const TrafficAlertParameters& alert_params);
    
    /**
     * @brief Apply sensitivity adjustments
     * 
     * Applies sensitivity adjustments to threat thresholds
     * 
     * @param base_threshold Base threshold value
     * @param sensitivity_level Sensitivity level
     * @return Adjusted threshold value
     */
    virtual double applySensitivityAdjustments(
        double base_threshold,
        double sensitivity_level);

private:
    std::shared_ptr<SensorInterface> sensor_interface_;
    std::shared_ptr<ResolutionAdvisoryGenerator> ra_generator_;
    
    // Alert parameters
    mutable std::mutex params_mutex_;
    TrafficAlertParameters alert_params_;
    
    // Sensitivity level lookup table (altitude-based)
    static const std::map<double, double> SENSITIVITY_LOOKUP_TABLE;
    
    // Threat assessment parameters
    static constexpr double MAX_ASSESSMENT_RANGE_NM = 40.0;    // Maximum assessment range
    static constexpr double MIN_ASSESSMENT_RANGE_NM = 0.1;     // Minimum assessment range
    static constexpr double MAX_ASSESSMENT_ALTITUDE_FT = 2700.0; // Maximum assessment altitude
    static constexpr double MIN_ASSESSMENT_ALTITUDE_FT = 380.0;  // Minimum assessment altitude
    static constexpr double MAX_CLOSURE_RATE_KTS = 1000.0;     // Maximum closure rate
    static constexpr double MIN_CLOSURE_RATE_KTS = 0.1;        // Minimum closure rate
    
    // Performance constraints
    static constexpr std::chrono::milliseconds MAX_ASSESSMENT_TIME{10}; // Max assessment time
    static constexpr double ASSESSMENT_ACCURACY_THRESHOLD = 0.95; // 95% accuracy requirement
};

} // namespace ap