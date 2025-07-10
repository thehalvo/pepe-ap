/**
 * @file tcas_threat_assessment.cpp
 * @brief TCAS Threat Assessment and Resolution Advisory Implementation
 * 
 * Implementation of traffic threat assessment and resolution advisory generation
 * for TCAS collision avoidance systems, following DO-178C DAL B compliance.
 * 
 * @author Autopilot System
 * @version 1.0
 * @date 2024
 */

#include "tcas_threat_assessment.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace ap {

// Static sensitivity level lookup table
const std::map<double, double> TCASThreadAssessment::SENSITIVITY_LOOKUP_TABLE = {
    {1000.0, 2.0},   // Below 1000 ft - sensitivity level 2
    {2350.0, 3.0},   // 1000-2350 ft - sensitivity level 3
    {5000.0, 4.0},   // 2350-5000 ft - sensitivity level 4
    {10000.0, 5.0},  // 5000-10000 ft - sensitivity level 5
    {20000.0, 6.0},  // 10000-20000 ft - sensitivity level 6
    {42000.0, 7.0}   // Above 20000 ft - sensitivity level 7
};

ResolutionAdvisoryGenerator::ResolutionAdvisoryGenerator(
    std::shared_ptr<SensorInterface> sensor_interface)
    : sensor_interface_(sensor_interface) {
}

ResolutionAdvisoryGenerator::~ResolutionAdvisoryGenerator() {
}

ResolutionAdvisory ResolutionAdvisoryGenerator::generateResolutionAdvisory(
    const TrafficTarget& threat_target,
    const ThreatAssessmentResult& assessment_result,
    const TrafficAlertParameters& alert_params) {
    
    try {
        ResolutionAdvisory ra;
        
        // Only generate RA if threat level requires it
        if (assessment_result.threat_level < ThreatLevel::RESOLUTION_ADVISORY) {
            return ra; // Returns default RA with NONE command
        }
        
        // Determine optimal resolution command
        ra.command = determineOptimalResolutionCommand(
            threat_target, assessment_result, alert_params);
        
        // Calculate required vertical rate
        double required_rate = calculateRequiredVerticalRate(
            threat_target, assessment_result, alert_params);
        
        // Set RA parameters
        ra.target_vertical_rate_fpm = required_rate;
        ra.minimum_vertical_rate_fpm = required_rate * 0.8; // 80% of target
        ra.maximum_vertical_rate_fpm = required_rate * 1.2; // 120% of target
        ra.issue_time = std::chrono::steady_clock::now();
        ra.is_active = true;
        ra.threat_transponder_code = threat_target.transponder_code;
        
        // Validate command constraints
        if (!checkCommandConstraints(ra.command, alert_params)) {
            // Fall back to level-off if constraints violated
            ra.command = ResolutionAdvisoryCommand::LEVEL_OFF;
            ra.target_vertical_rate_fpm = 0.0;
            ra.minimum_vertical_rate_fpm = -500.0;
            ra.maximum_vertical_rate_fpm = 500.0;
        }
        
        return ra;
        
    } catch (const std::exception& e) {
        return ResolutionAdvisory(); // Return default RA
    }
}

ResolutionAdvisory ResolutionAdvisoryGenerator::updateResolutionAdvisory(
    const ResolutionAdvisory& current_ra,
    const TrafficTarget& threat_target,
    const ThreatAssessmentResult& assessment_result,
    const TrafficAlertParameters& alert_params) {
    
    try {
        ResolutionAdvisory updated_ra = current_ra;
        
        // Check if RA should be terminated
        if (shouldTerminateResolutionAdvisory(current_ra, threat_target, assessment_result)) {
            updated_ra.is_active = false;
            updated_ra.command = ResolutionAdvisoryCommand::NONE;
            return updated_ra;
        }
        
        // Check if RA should be strengthened
        auto current_time = std::chrono::steady_clock::now();
        auto ra_duration = std::chrono::duration_cast<std::chrono::seconds>(
            current_time - current_ra.issue_time).count();
        
        if (ra_duration > STRENGTHEN_THRESHOLD_SEC && 
            assessment_result.threat_level == ThreatLevel::CRITICAL_THREAT) {
            
            // Strengthen the RA
            switch (current_ra.command) {
                case ResolutionAdvisoryCommand::CLIMB:
                    updated_ra.command = ResolutionAdvisoryCommand::INCREASE_CLIMB;
                    updated_ra.target_vertical_rate_fpm = std::max(
                        current_ra.target_vertical_rate_fpm, MAX_CLIMB_RATE_FPM);
                    break;
                case ResolutionAdvisoryCommand::DESCEND:
                    updated_ra.command = ResolutionAdvisoryCommand::INCREASE_DESCENT;
                    updated_ra.target_vertical_rate_fpm = std::min(
                        current_ra.target_vertical_rate_fpm, -MAX_DESCENT_RATE_FPM);
                    break;
                default:
                    // No strengthening needed
                    break;
            }
        }
        
        // Check for command reversal if needed
        if (ra_duration > REVERSAL_THRESHOLD_SEC && 
            assessment_result.vertical_miss_distance_ft < 200.0) {
            
            // Reverse the command if threat geometry requires it
            if (threat_target.relative_altitude_ft > 0 && 
                current_ra.command == ResolutionAdvisoryCommand::CLIMB) {
                updated_ra.command = ResolutionAdvisoryCommand::DESCEND;
                updated_ra.target_vertical_rate_fpm = -MIN_DESCENT_RATE_FPM;
            } else if (threat_target.relative_altitude_ft < 0 && 
                       current_ra.command == ResolutionAdvisoryCommand::DESCEND) {
                updated_ra.command = ResolutionAdvisoryCommand::CLIMB;
                updated_ra.target_vertical_rate_fpm = MIN_CLIMB_RATE_FPM;
            }
        }
        
        return updated_ra;
        
    } catch (const std::exception& e) {
        return current_ra; // Return unchanged on error
    }
}

bool ResolutionAdvisoryGenerator::shouldTerminateResolutionAdvisory(
    const ResolutionAdvisory& current_ra,
    const TrafficTarget& threat_target,
    const ThreatAssessmentResult& assessment_result) {
    
    try {
        // Terminate if threat level has dropped below RA threshold
        if (assessment_result.threat_level < ThreatLevel::RESOLUTION_ADVISORY) {
            return true;
        }
        
        // Terminate if target is no longer valid
        if (!threat_target.is_valid) {
            return true;
        }
        
        // Terminate if vertical separation is sufficient
        if (std::abs(threat_target.relative_altitude_ft) > 1000.0) {
            return true;
        }
        
        // Terminate if horizontal separation is sufficient
        if (threat_target.range_nm > 2.0) {
            return true;
        }
        
        // Terminate if time to closest approach is too far
        if (assessment_result.time_to_closest_approach_sec > 60.0) {
            return true;
        }
        
        return false;
        
    } catch (const std::exception& e) {
        return true; // Terminate on error for safety
    }
}

double ResolutionAdvisoryGenerator::calculateRequiredVerticalRate(
    const TrafficTarget& threat_target,
    const ThreatAssessmentResult& assessment_result,
    const TrafficAlertParameters& alert_params) {
    
    try {
        // Calculate required vertical rate based on threat geometry
        double required_rate = 0.0;
        
        // Base rate depends on threat severity
        if (assessment_result.threat_level == ThreatLevel::CRITICAL_THREAT) {
            required_rate = (threat_target.relative_altitude_ft > 0) ? 
                -MAX_DESCENT_RATE_FPM : MAX_CLIMB_RATE_FPM;
        } else {
            required_rate = (threat_target.relative_altitude_ft > 0) ? 
                -MIN_DESCENT_RATE_FPM : MIN_CLIMB_RATE_FPM;
        }
        
        // Adjust based on time to closest approach
        double time_factor = std::min(1.0, 
            30.0 / std::max(1.0, assessment_result.time_to_closest_approach_sec));
        required_rate *= time_factor;
        
        // Adjust based on closure rate
        double closure_factor = std::min(1.5, 
            std::abs(threat_target.closure_rate_kts) / 100.0);
        required_rate *= closure_factor;
        
        // Ensure minimum effective rate
        if (std::abs(required_rate) < 1000.0) {
            required_rate = (required_rate > 0) ? 1000.0 : -1000.0;
        }
        
        return required_rate;
        
    } catch (const std::exception& e) {
        return 1500.0; // Default safe climb rate
    }
}

ResolutionAdvisoryCommand ResolutionAdvisoryGenerator::determineOptimalResolutionCommand(
    const TrafficTarget& threat_target,
    const ThreatAssessmentResult& assessment_result,
    const TrafficAlertParameters& alert_params) {
    
    try {
        // Determine optimal command based on threat geometry
        
        // If threat is above, command descent
        if (threat_target.relative_altitude_ft > 200.0) {
            return ResolutionAdvisoryCommand::DESCEND;
        }
        
        // If threat is below, command climb
        if (threat_target.relative_altitude_ft < -200.0) {
            return ResolutionAdvisoryCommand::CLIMB;
        }
        
        // If threat is at similar altitude, use threat's vertical rate
        if (threat_target.vertical_rate_fpm > 500.0) {
            // Threat is climbing, we should descend
            return ResolutionAdvisoryCommand::DESCEND;
        } else if (threat_target.vertical_rate_fpm < -500.0) {
            // Threat is descending, we should climb
            return ResolutionAdvisoryCommand::CLIMB;
        }
        
        // If similar altitude and vertical rate, use own aircraft's current rate
        if (alert_params.own_vertical_rate_fpm > 0) {
            // We're climbing, continue climbing
            return ResolutionAdvisoryCommand::CLIMB;
        } else if (alert_params.own_vertical_rate_fpm < 0) {
            // We're descending, continue descending
            return ResolutionAdvisoryCommand::DESCEND;
        }
        
        // Default to climb if no clear preference
        return ResolutionAdvisoryCommand::CLIMB;
        
    } catch (const std::exception& e) {
        return ResolutionAdvisoryCommand::CLIMB; // Default safe command
    }
}

bool ResolutionAdvisoryGenerator::checkCommandConstraints(
    ResolutionAdvisoryCommand command,
    const TrafficAlertParameters& alert_params) {
    
    try {
        // Check altitude constraints
        if (command == ResolutionAdvisoryCommand::CLIMB || 
            command == ResolutionAdvisoryCommand::INCREASE_CLIMB) {
            
            // Don't climb if already at high altitude
            if (alert_params.own_altitude_ft > 40000.0) {
                return false;
            }
        }
        
        if (command == ResolutionAdvisoryCommand::DESCEND || 
            command == ResolutionAdvisoryCommand::INCREASE_DESCENT) {
            
            // Don't descend if already at low altitude
            if (alert_params.own_altitude_ft < 1000.0) {
                return false;
            }
        }
        
        // Check vertical rate constraints
        if (std::abs(alert_params.own_vertical_rate_fpm) > 3000.0) {
            // Don't command aggressive maneuvers if already maneuvering
            if (command == ResolutionAdvisoryCommand::INCREASE_CLIMB ||
                command == ResolutionAdvisoryCommand::INCREASE_DESCENT) {
                return false;
            }
        }
        
        return true;
        
    } catch (const std::exception& e) {
        return false; // Conservative approach on error
    }
}

TCASThreadAssessment::TCASThreadAssessment(
    std::shared_ptr<SensorInterface> sensor_interface)
    : sensor_interface_(sensor_interface) {
    
    ra_generator_ = std::make_shared<ResolutionAdvisoryGenerator>(sensor_interface);
}

TCASThreadAssessment::~TCASThreadAssessment() {
}

StatusCode TCASThreadAssessment::initialize() {
    try {
        // Initialize default alert parameters
        alert_params_.ta_time_threshold_sec = 48.0;
        alert_params_.ra_time_threshold_sec = 35.0;
        alert_params_.horizontal_miss_distance_ft = 1200.0;
        alert_params_.vertical_miss_distance_ft = 600.0;
        alert_params_.sensitivity_level = 3.0;
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

ThreatAssessmentResult TCASThreadAssessment::assessTrafficThreat(
    const TrafficTarget& target,
    const TrafficAlertParameters& alert_params) {
    
    try {
        ThreatAssessmentResult result;
        
        // Validate inputs
        if (!validateAssessmentInputs(target, alert_params)) {
            return result; // Returns default result with no threat
        }
        
        // Calculate time to closest approach
        result.time_to_closest_approach_sec = calculateTimeToClosestApproach(
            target, alert_params);
        
        // Calculate miss distances
        auto miss_distances = calculateMissDistances(target, alert_params);
        result.horizontal_miss_distance_ft = miss_distances.first;
        result.vertical_miss_distance_ft = miss_distances.second;
        
        // Calculate closure rate
        result.closure_rate_kts = target.closure_rate_kts;
        
        // Determine threat level
        result.threat_level = determineThreatLevel(
            result.time_to_closest_approach_sec,
            result.horizontal_miss_distance_ft,
            result.vertical_miss_distance_ft,
            alert_params);
        
        // Set advisory type based on threat level
        switch (result.threat_level) {
            case ThreatLevel::TRAFFIC_ADVISORY:
                result.advisory_type = TrafficAdvisoryType::TRAFFIC;
                break;
            case ThreatLevel::RESOLUTION_ADVISORY:
            case ThreatLevel::CRITICAL_THREAT:
                result.advisory_type = TrafficAdvisoryType::RESOLUTION;
                result.requires_resolution_advisory = true;
                break;
            default:
                result.advisory_type = TrafficAdvisoryType::NONE;
                break;
        }
        
        result.assessment_time = std::chrono::steady_clock::now();
        
        return result;
        
    } catch (const std::exception& e) {
        return ThreatAssessmentResult(); // Return default result
    }
}

StatusCode TCASThreadAssessment::setAlertParameters(
    const TrafficAlertParameters& params) {
    
    try {
        std::lock_guard<std::mutex> lock(params_mutex_);
        alert_params_ = params;
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

TrafficAlertParameters TCASThreadAssessment::getAlertParameters() const {
    std::lock_guard<std::mutex> lock(params_mutex_);
    return alert_params_;
}

double TCASThreadAssessment::updateSensitivityLevel(double altitude_ft) {
    try {
        // Find appropriate sensitivity level from lookup table
        for (const auto& entry : SENSITIVITY_LOOKUP_TABLE) {
            if (altitude_ft <= entry.first) {
                std::lock_guard<std::mutex> lock(params_mutex_);
                alert_params_.sensitivity_level = entry.second;
                return entry.second;
            }
        }
        
        // Default to maximum sensitivity for very high altitudes
        std::lock_guard<std::mutex> lock(params_mutex_);
        alert_params_.sensitivity_level = 7.0;
        return 7.0;
        
    } catch (const std::exception& e) {
        return 3.0; // Default sensitivity level
    }
}

std::shared_ptr<ResolutionAdvisoryGenerator> 
TCASThreadAssessment::getResolutionAdvisoryGenerator() {
    return ra_generator_;
}

StatusCode TCASThreadAssessment::performSelfTest() {
    try {
        // Test threat assessment with known values
        TrafficTarget test_target;
        test_target.transponder_code = 0x123456;
        test_target.range_nm = 2.0;
        test_target.relative_altitude_ft = 500.0;
        test_target.closure_rate_kts = 100.0;
        test_target.is_valid = true;
        
        TrafficAlertParameters test_params;
        test_params.ta_time_threshold_sec = 48.0;
        test_params.ra_time_threshold_sec = 35.0;
        test_params.own_altitude_ft = 10000.0;
        test_params.sensitivity_level = 5.0;
        
        // Perform assessment
        auto result = assessTrafficThreat(test_target, test_params);
        
        // Verify result is reasonable
        if (result.time_to_closest_approach_sec > 0.0 && 
            result.time_to_closest_approach_sec < 1000.0) {
            return StatusCode::SUCCESS;
        }
        
        return StatusCode::ERROR_SELF_TEST_FAILURE;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }
}

double TCASThreadAssessment::calculateTimeToClosestApproach(
    const TrafficTarget& target,
    const TrafficAlertParameters& alert_params) {
    
    try {
        // If no closure or diverging, return infinite time
        if (target.closure_rate_kts <= 0.0) {
            return std::numeric_limits<double>::max();
        }
        
        // Convert closure rate to nm/sec
        double closure_rate_nm_per_sec = target.closure_rate_kts / 3600.0;
        
        // Calculate time to closest approach
        double time_to_cpa = target.range_nm / closure_rate_nm_per_sec;
        
        // Clamp to reasonable bounds
        return std::max(0.0, std::min(time_to_cpa, 300.0));
        
    } catch (const std::exception& e) {
        return std::numeric_limits<double>::max();
    }
}

std::pair<double, double> TCASThreadAssessment::calculateMissDistances(
    const TrafficTarget& target,
    const TrafficAlertParameters& alert_params) {
    
    try {
        // Simplified miss distance calculation
        // In reality, this would use more sophisticated trajectory prediction
        
        double horizontal_miss = target.range_nm * 6076.0; // Convert to feet
        double vertical_miss = std::abs(target.relative_altitude_ft);
        
        // Account for current vertical rates
        double time_to_cpa = calculateTimeToClosestApproach(target, alert_params);
        if (time_to_cpa < 60.0) {
            // Adjust vertical miss distance based on predicted trajectories
            double own_altitude_change = alert_params.own_vertical_rate_fpm * (time_to_cpa / 60.0);
            double threat_altitude_change = target.vertical_rate_fpm * (time_to_cpa / 60.0);
            vertical_miss = std::abs(target.relative_altitude_ft + 
                                   threat_altitude_change - own_altitude_change);
        }
        
        return std::make_pair(horizontal_miss, vertical_miss);
        
    } catch (const std::exception& e) {
        return std::make_pair(10000.0, 10000.0); // Safe default values
    }
}

ThreatLevel TCASThreadAssessment::determineThreatLevel(
    double time_to_cpa,
    double horizontal_miss_distance,
    double vertical_miss_distance,
    const TrafficAlertParameters& alert_params) {
    
    try {
        // Apply sensitivity adjustments
        double ta_threshold = applySensitivityAdjustments(
            alert_params.ta_time_threshold_sec, alert_params.sensitivity_level);
        double ra_threshold = applySensitivityAdjustments(
            alert_params.ra_time_threshold_sec, alert_params.sensitivity_level);
        
        // Check if within threat volumes
        bool within_horizontal_threat = horizontal_miss_distance < 
            alert_params.horizontal_miss_distance_ft;
        bool within_vertical_threat = vertical_miss_distance < 
            alert_params.vertical_miss_distance_ft;
        
        // Critical threat - immediate action required
        if (time_to_cpa < (ra_threshold * 0.5) && 
            within_horizontal_threat && within_vertical_threat) {
            return ThreatLevel::CRITICAL_THREAT;
        }
        
        // Resolution advisory level
        if (time_to_cpa < ra_threshold && 
            within_horizontal_threat && within_vertical_threat) {
            return ThreatLevel::RESOLUTION_ADVISORY;
        }
        
        // Traffic advisory level
        if (time_to_cpa < ta_threshold && 
            within_horizontal_threat && within_vertical_threat) {
            return ThreatLevel::TRAFFIC_ADVISORY;
        }
        
        // Distant traffic - no immediate threat
        if (time_to_cpa < 120.0) {
            return ThreatLevel::DISTANT_TRAFFIC;
        }
        
        return ThreatLevel::NO_THREAT;
        
    } catch (const std::exception& e) {
        return ThreatLevel::NO_THREAT;
    }
}

bool TCASThreadAssessment::validateAssessmentInputs(
    const TrafficTarget& target,
    const TrafficAlertParameters& alert_params) {
    
    try {
        // Check target validity
        if (!target.is_valid) {
            return false;
        }
        
        // Check range bounds
        if (target.range_nm < MIN_ASSESSMENT_RANGE_NM || 
            target.range_nm > MAX_ASSESSMENT_RANGE_NM) {
            return false;
        }
        
        // Check altitude bounds
        if (std::abs(target.relative_altitude_ft) > MAX_ASSESSMENT_ALTITUDE_FT) {
            return false;
        }
        
        // Check closure rate bounds
        if (std::abs(target.closure_rate_kts) > MAX_CLOSURE_RATE_KTS) {
            return false;
        }
        
        // Check alert parameters
        if (alert_params.ta_time_threshold_sec <= 0.0 || 
            alert_params.ra_time_threshold_sec <= 0.0) {
            return false;
        }
        
        return true;
        
    } catch (const std::exception& e) {
        return false;
    }
}

double TCASThreadAssessment::applySensitivityAdjustments(
    double base_threshold,
    double sensitivity_level) {
    
    try {
        // Adjust thresholds based on sensitivity level
        // Higher sensitivity = lower thresholds (more sensitive)
        double adjustment_factor = 1.0;
        
        switch (static_cast<int>(sensitivity_level)) {
            case 2:
                adjustment_factor = 1.2; // Less sensitive
                break;
            case 3:
                adjustment_factor = 1.1;
                break;
            case 4:
                adjustment_factor = 1.0; // Nominal
                break;
            case 5:
                adjustment_factor = 0.9;
                break;
            case 6:
                adjustment_factor = 0.8;
                break;
            case 7:
                adjustment_factor = 0.7; // More sensitive
                break;
            default:
                adjustment_factor = 1.0;
                break;
        }
        
        return base_threshold * adjustment_factor;
        
    } catch (const std::exception& e) {
        return base_threshold;
    }
}

} // namespace ap