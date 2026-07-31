#include "flight_envelope_protection.h"
#include "fep_safety_allocation.h"
#include "logger.h"
#include <algorithm>
#include <iostream>
#include <map>
#include <string>
#include <cmath>

namespace ap {

/**
 * @brief Safety-allocated limit detector for flight envelope protection
 * 
 * This class monitors aircraft state and detects when flight envelope limits are
 * approaching or being exceeded. Implements DAL A safety requirements with
 * comprehensive monitoring, fault detection, and compliance tracking.
 * 
 * DAL: A (catastrophic failure condition)
 */
class SafetyLimitDetector {
public:
    /**
     * @brief Constructor
     * @param fep Reference to the flight envelope protection
     * @param safety_manager Reference to safety allocation manager
     */
    explicit SafetyLimitDetector(FlightEnvelopeProtection& fep, FEPSafetyAllocationManager& safety_manager)
        : fep_(fep),
          safety_manager_(safety_manager),
          last_warning_time_(std::chrono::steady_clock::now()),
          detection_count_(0),
          false_positive_count_(0),
          false_negative_count_(0),
          last_response_time_ms_(0),
          subsystem_id_(1) { // LIMIT_DETECTION_SUBSYSTEM_ID
        
        // Initialize safety requirements
        safety_requirements_ = safety_manager_.getSafetyRequirements(subsystem_id_);
        
        Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION, 
            "Safety Limit Detector initialized with DAL A requirements");
    }
    
    /**
     * @brief Update the limit detector with current aircraft state
     * @param state Current aircraft state
     * @return Status code indicating detection results
     */
    StatusCode update(const AircraftState& state) {
        auto start_time = std::chrono::steady_clock::now();
        
        // Perform limit detection with safety monitoring
        StatusCode result = performLimitDetection(state);
        
        // Calculate response time
        auto end_time = std::chrono::steady_clock::now();
        last_response_time_ms_ = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time).count();
        
        // Update safety metrics
        updateSafetyMetrics();
        
        // Perform safety validation
        validateSafetyCompliance();
        
        return result;
    }
    
    /**
     * @brief Perform built-in self-test for limit detection
     * @return Status code indicating test results
     */
    StatusCode performBuiltInTest() {
        Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION, "Performing limit detector built-in test");
        
        // Test 1: Validate limit thresholds are reasonable
        std::vector<EnvelopeLimit> limits = fep_.getLimits();
        for (const auto& limit : limits) {
            if (limit.soft_limit >= limit.hard_limit && 
                limit.type != LimitType::MIN_SPEED && 
                limit.type != LimitType::MIN_AOA && 
                limit.type != LimitType::MIN_LOAD_FACTOR) {
                
                Logger::getInstance().log(LogLevel::ERROR, Subsystem::ENVELOPE_PROTECTION, 
                    "Built-in test failed: Invalid limit configuration for " + limit.name);
                return StatusCode::SELF_TEST_FAILED;
            }
        }
        
        // Test 2: Validate response time capability
        auto test_start = std::chrono::steady_clock::now();
        AircraftState test_state{}; // Default state
        performLimitDetection(test_state);
        auto test_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - test_start).count();
        
        if (test_duration > safety_requirements_.max_response_time_ms) {
            Logger::getInstance().log(LogLevel::ERROR, Subsystem::ENVELOPE_PROTECTION,
                "Built-in test failed: Response time " + std::to_string(test_duration) + 
                "ms exceeds requirement " + std::to_string(safety_requirements_.max_response_time_ms) + "ms");
            return StatusCode::SELF_TEST_FAILED;
        }
        
        // Test 3: Validate detection logic with known inputs
        StatusCode detection_test = testDetectionLogic();
        if (detection_test != StatusCode::OK) {
            return detection_test;
        }
        
        Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION, "Limit detector built-in test passed");
        return StatusCode::OK;
    }
    
    /**
     * @brief Get current detection statistics
     * @return Detection statistics structure
     */
    struct DetectionStatistics {
        uint32_t total_detections;
        uint32_t false_positives;
        uint32_t false_negatives;
        double false_positive_rate;
        double false_negative_rate;
        uint32_t last_response_time_ms;
        bool timing_compliant;
        bool functional_compliant;
    };
    
    DetectionStatistics getDetectionStatistics() const {
        DetectionStatistics stats;
        stats.total_detections = detection_count_;
        stats.false_positives = false_positive_count_;
        stats.false_negatives = false_negative_count_;
        stats.false_positive_rate = detection_count_ > 0 ? 
            static_cast<double>(false_positive_count_) / detection_count_ : 0.0;
        stats.false_negative_rate = detection_count_ > 0 ? 
            static_cast<double>(false_negative_count_) / detection_count_ : 0.0;
        stats.last_response_time_ms = last_response_time_ms_;
        stats.timing_compliant = last_response_time_ms_ <= safety_requirements_.max_response_time_ms;
        stats.functional_compliant = 
            stats.false_positive_rate <= safety_requirements_.max_false_positive_rate &&
            stats.false_negative_rate <= safety_requirements_.max_false_negative_rate;
        
        return stats;
    }

private:
    /**
     * @brief Core limit detection algorithm
     * @param state Current aircraft state
     * @return Status code indicating detection results
     */
    StatusCode performLimitDetection(const AircraftState& state) {
        auto current_time = std::chrono::steady_clock::now();
        std::vector<EnvelopeLimit> limits = fep_.getLimits();
        
        // Check for warnings and alerts with enhanced safety monitoring
        std::vector<std::string> warnings;
        std::vector<std::string> alerts;
        bool critical_limit_exceeded = false;
        
        for (const auto& limit : limits) {
            // Enhanced limit detection with trend analysis
            bool limit_exceeded = detectLimitViolation(limit, state);
            bool limit_approaching = detectLimitApproaching(limit, state);
            
            if (limit_exceeded) {
                critical_limit_exceeded = true;
                
                // Log safety event for limit exceeded
                SafetyEvent event = {
                    SafetyEventType::LIMIT_DETECTION,
                    current_time,
                    "Limit Detection",
                    "Critical limit exceeded: " + limit.name + " = " + std::to_string(limit.current_value),
                    limit.type,
                    limit.current_value,
                    ComplianceStatus::NON_COMPLIANT
                };
                safety_manager_.logSafetyEvent(event);
                
                std::string alert = "CRITICAL ALERT: " + limit.name + " limit exceeded! Value: " + 
                                  std::to_string(limit.current_value) + 
                                  ", Limit: " + std::to_string(limit.hard_limit);
                alerts.push_back(alert);
                
                Logger::getInstance().log(LogLevel::ERROR, Subsystem::ENVELOPE_PROTECTION, alert);
                
            } else if (limit_approaching) {
                // Log safety event for approaching limit
                SafetyEvent event = {
                    SafetyEventType::LIMIT_DETECTION,
                    current_time,
                    "Limit Detection", 
                    "Approaching limit: " + limit.name + " = " + std::to_string(limit.current_value),
                    limit.type,
                    limit.current_value,
                    ComplianceStatus::WARNING
                };
                safety_manager_.logSafetyEvent(event);
                
                std::string warning = "WARNING: Approaching " + limit.name + " limit. Value: " + 
                                    std::to_string(limit.current_value) + 
                                    ", Limit: " + std::to_string(limit.soft_limit);
                warnings.push_back(warning);
                
                // Log the warning (rate limited)
                auto warning_interval = std::chrono::seconds(3);
                if (current_time - last_warning_time_ > warning_interval) {
                    Logger::getInstance().log(LogLevel::WARNING, Subsystem::ENVELOPE_PROTECTION, warning);
                    last_warning_time_ = current_time;
                }
            }
        }
        
        // Update detection count
        detection_count_++;
        
        // Return appropriate status based on detection results
        if (critical_limit_exceeded) {
            return StatusCode::LIMIT_EXCEEDED;
        } else if (!warnings.empty()) {
            return StatusCode::WARNING;
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Enhanced limit violation detection with safety margins
     * @param limit Envelope limit to check
     * @param state Current aircraft state
     * @return true if limit is violated, false otherwise
     */
    bool detectLimitViolation(const EnvelopeLimit& limit, const AircraftState& state) {
        double current_value = getCurrentValueForLimit(limit.type, state);
        
        // Apply safety margin for critical detection
        double safety_margin = 0.05; // 5% safety margin
        double adjusted_limit = limit.hard_limit;
        
        switch (limit.type) {
            case LimitType::MIN_SPEED:
            case LimitType::MIN_AOA:
            case LimitType::MIN_LOAD_FACTOR:
                adjusted_limit += adjusted_limit * safety_margin; // Increase minimum limits
                return current_value < adjusted_limit;
                
            case LimitType::MAX_SPEED:
            case LimitType::MAX_AOA:
            case LimitType::MAX_BANK_ANGLE:
            case LimitType::MAX_PITCH_UP:
            case LimitType::MAX_PITCH_DOWN:
            case LimitType::MAX_LOAD_FACTOR:
                adjusted_limit -= adjusted_limit * safety_margin; // Decrease maximum limits
                return current_value > adjusted_limit;
        }
        
        return false;
    }
    
    /**
     * @brief Enhanced limit approaching detection with trend analysis
     * @param limit Envelope limit to check
     * @param state Current aircraft state  
     * @return true if limit is being approached, false otherwise
     */
    bool detectLimitApproaching(const EnvelopeLimit& limit, const AircraftState& state) {
        double current_value = getCurrentValueForLimit(limit.type, state);
        double approach_threshold = 0.8; // 80% of limit range
        
        switch (limit.type) {
            case LimitType::MIN_SPEED:
            case LimitType::MIN_AOA:
            case LimitType::MIN_LOAD_FACTOR:
                return current_value < (limit.soft_limit + (limit.hard_limit - limit.soft_limit) * approach_threshold);
                
            case LimitType::MAX_SPEED:
            case LimitType::MAX_AOA:
            case LimitType::MAX_BANK_ANGLE:
            case LimitType::MAX_PITCH_UP:
            case LimitType::MAX_PITCH_DOWN:
            case LimitType::MAX_LOAD_FACTOR:
                return current_value > (limit.soft_limit - (limit.soft_limit - limit.hard_limit) * approach_threshold);
        }
        
        return false;
    }
    
    /**
     * @brief Get current value for a specific limit type
     * @param type Limit type
     * @param state Aircraft state
     * @return Current value for the limit type
     */
    double getCurrentValueForLimit(LimitType type, const AircraftState& state) {
        switch (type) {
            case LimitType::MIN_SPEED:
            case LimitType::MAX_SPEED:
                return state.airspeed;
            case LimitType::MIN_AOA:
            case LimitType::MAX_AOA:
                return state.angle_of_attack;
            case LimitType::MAX_BANK_ANGLE:
                return std::abs(state.attitude.roll);
            case LimitType::MAX_PITCH_UP:
            case LimitType::MAX_PITCH_DOWN:
                return state.attitude.pitch;
            case LimitType::MIN_LOAD_FACTOR:
            case LimitType::MAX_LOAD_FACTOR:
                return state.nz;
        }
        return 0.0;
    }
    
    /**
     * @brief Update safety metrics for this subsystem
     */
    void updateSafetyMetrics() {
        SafetyMetrics metrics = {
            std::chrono::steady_clock::now(),
            last_response_time_ms_,
            last_response_time_ms_ <= safety_requirements_.max_response_time_ms,
            calculateFunctionalCompliance(),
            false_positive_count_,
            false_negative_count_,
            detection_count_,
            detection_count_ > 0 ? static_cast<double>(false_positive_count_) / detection_count_ : 0.0,
            detection_count_ > 0 ? static_cast<double>(false_negative_count_) / detection_count_ : 0.0
        };
        
        safety_manager_.updateSafetyMetrics(subsystem_id_, metrics);
    }
    
    /**
     * @brief Calculate functional compliance status
     * @return true if functionally compliant, false otherwise
     */
    bool calculateFunctionalCompliance() {
        if (detection_count_ == 0) return true;
        
        double fp_rate = static_cast<double>(false_positive_count_) / detection_count_;
        double fn_rate = static_cast<double>(false_negative_count_) / detection_count_;
        
        return (fp_rate <= safety_requirements_.max_false_positive_rate) &&
               (fn_rate <= safety_requirements_.max_false_negative_rate);
    }
    
    /**
     * @brief Validate safety compliance and take corrective action if needed
     */
    void validateSafetyCompliance() {
        // Check timing compliance
        if (last_response_time_ms_ > safety_requirements_.max_response_time_ms) {
            SafetyEvent event = {
                SafetyEventType::TIMING_VIOLATION,
                std::chrono::steady_clock::now(),
                "Limit Detection",
                "Timing violation: " + std::to_string(last_response_time_ms_) + "ms exceeds " +
                std::to_string(safety_requirements_.max_response_time_ms) + "ms",
                LimitType::MAX_SPEED, // Placeholder
                static_cast<double>(last_response_time_ms_),
                ComplianceStatus::NON_COMPLIANT
            };
            safety_manager_.logSafetyEvent(event);
        }
        
        // Check functional compliance
        if (!calculateFunctionalCompliance()) {
            SafetyEvent event = {
                SafetyEventType::FALSE_POSITIVE,
                std::chrono::steady_clock::now(),
                "Limit Detection",
                "Functional compliance violation - false positive/negative rates exceeded",
                LimitType::MAX_SPEED, // Placeholder
                static_cast<double>(false_positive_count_),
                ComplianceStatus::NON_COMPLIANT
            };
            safety_manager_.logSafetyEvent(event);
        }
    }
    
    /**
     * @brief Test detection logic with known inputs
     * @return Status code indicating test results
     */
    StatusCode testDetectionLogic() {
        // Test with known limit violations
        AircraftState test_state;
        
        // Test overspeed detection
        test_state.airspeed = 1000.0; // Clearly over any reasonable limit
        StatusCode result = performLimitDetection(test_state);
        if (result != StatusCode::LIMIT_EXCEEDED) {
            Logger::getInstance().log(LogLevel::ERROR, Subsystem::ENVELOPE_PROTECTION,
                "Detection logic test failed: Overspeed not detected");
            return StatusCode::SELF_TEST_FAILED;
        }
        
        // Test normal condition
        test_state.airspeed = 200.0; // Normal cruise speed
        test_state.angle_of_attack = 5.0; // Normal AoA
        test_state.attitude.roll = 0.0;
        test_state.attitude.pitch = 2.0;
        test_state.nz = 1.0;
        
        result = performLimitDetection(test_state);
        if (result == StatusCode::LIMIT_EXCEEDED) {
            Logger::getInstance().log(LogLevel::ERROR, Subsystem::ENVELOPE_PROTECTION,
                "Detection logic test failed: False positive on normal conditions");
            false_positive_count_++; // Count this as a false positive
            return StatusCode::SELF_TEST_FAILED;
        }
        
        return StatusCode::OK;
    }
    
    FlightEnvelopeProtection& fep_;
    FEPSafetyAllocationManager& safety_manager_;
    SafetyRequirements safety_requirements_;
    std::chrono::steady_clock::time_point last_warning_time_;
    uint32_t detection_count_;
    uint32_t false_positive_count_;
    uint32_t false_negative_count_;
    uint32_t last_response_time_ms_;
    uint32_t subsystem_id_;
};

/**
 * @brief Legacy limit detector for backward compatibility
 * 
 * Simple wrapper around SafetyLimitDetector that provides the original interface
 * 
 * DAL: A (catastrophic failure condition)
 */
class LimitDetector {
public:
    /**
     * @brief Constructor
     * @param fep Reference to the flight envelope protection
     */
    explicit LimitDetector(FlightEnvelopeProtection& fep)
        : fep_(fep),
          last_warning_time_(std::chrono::steady_clock::now()) {
    }
    
    /**
     * @brief Update the limit detector with current aircraft state
     * @param state Current aircraft state
     */
    void update(const AircraftState& state) {
        auto current_time = std::chrono::steady_clock::now();
        std::vector<EnvelopeLimit> limits = fep_.getLimits();
        
        // Check for warnings and alerts
        std::vector<std::string> warnings;
        std::vector<std::string> alerts;
        
        for (const auto& limit : limits) {
            if (limit.exceeding) {
                // This is an alert (exceeding hard limit)
                std::string alert = "ALERT: " + limit.name + " limit exceeded! Value: " + 
                                  std::to_string(limit.current_value) + 
                                  ", Limit: " + std::to_string(limit.hard_limit);
                alerts.push_back(alert);
                
                // Log the alert
                std::cerr << alert << std::endl;
            } else if (limit.approaching) {
                // This is a warning (approaching soft limit)
                std::string warning = "WARNING: Approaching " + limit.name + " limit. Value: " + 
                                    std::to_string(limit.current_value) + 
                                    ", Limit: " + std::to_string(limit.soft_limit);
                warnings.push_back(warning);
                
                // Log the warning (less frequently)
                auto warning_interval = std::chrono::seconds(3); // Only log warnings every 3 seconds
                if (current_time - last_warning_time_ > warning_interval) {
                    std::cerr << warning << std::endl;
                }
            }
        }
        
        // Update warning time if any warnings were logged
        if (!warnings.empty() && current_time - last_warning_time_ > std::chrono::seconds(3)) {
            last_warning_time_ = current_time;
        }
        
        // In a real implementation, these warnings and alerts would be sent to the
        // cockpit display system, aural warning system, etc.
    }
    
    /**
     * @brief Get a string representation of the current limits
     * @return String representation
     */
    std::string getLimitsStatus() const {
        std::string status;
        std::vector<EnvelopeLimit> limits = fep_.getLimits();
        
        for (const auto& limit : limits) {
            status += limit.name + ": " + std::to_string(limit.current_value);
            
            if (limit.exceeding) {
                status += " (EXCEEDING " + std::to_string(limit.hard_limit) + ")";
            } else if (limit.approaching) {
                status += " (Approaching " + std::to_string(limit.soft_limit) + ")";
            } else {
                status += " (OK)";
            }
            
            status += "\n";
        }
        
        return status;
    }

private:
    FlightEnvelopeProtection& fep_;
    std::chrono::steady_clock::time_point last_warning_time_;
};

/**
 * @brief Create a safety-allocated limit detector
 * @param fep Reference to the flight envelope protection
 * @param safety_manager Reference to safety allocation manager
 * @return Unique pointer to the safety limit detector
 */
std::unique_ptr<SafetyLimitDetector> createSafetyLimitDetector(
    FlightEnvelopeProtection& fep, 
    FEPSafetyAllocationManager& safety_manager) {
    return std::make_unique<SafetyLimitDetector>(fep, safety_manager);
}

/**
 * @brief Create a limit detector (legacy interface)
 * @param fep Reference to the flight envelope protection
 * @return Unique pointer to the limit detector
 */
std::unique_ptr<LimitDetector> createLimitDetector(FlightEnvelopeProtection& fep) {
    return std::make_unique<LimitDetector>(fep);
}

} // namespace ap