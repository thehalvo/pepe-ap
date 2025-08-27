#ifndef AOA_SENSOR_REDUNDANCY_ENFORCER_H
#define AOA_SENSOR_REDUNDANCY_ENFORCER_H

#include "ap_types.h"
#include "sensor_interface.h"
#include "sensor_redundancy.h"
#include "subsystem_errors.h"
#include <vector>
#include <string>
#include <chrono>
#include <functional>
#include <unordered_map>

namespace ap {

/**
 * @brief Configuration for AoA sensor redundancy enforcement
 * 
 * DO-178C DAL A: Minimum dual AoA sensors required per Section 3.1
 */
struct AoASensorRedundancyConfig {
    // Minimum number of AoA sensors required for safe operation
    size_t minimum_sensors = 2;  // DO-178C requirement: minimum dual AoA sensors
    
    // Maximum allowed disagreement between sensors (degrees)
    double max_disagreement_threshold = 2.0;  // Section 3.2: ±0.5° accuracy tolerance
    
    // Time limit for detecting sensor failures (milliseconds)
    std::chrono::milliseconds fault_detection_time_limit{200};  // Section 3.1 requirement
    
    // Whether to enforce strict dual redundancy compliance
    bool enforce_strict_compliance = true;
    
    // Whether to allow degraded operation with single sensor
    bool allow_degraded_operation = false;
    
    // Hardware compliance level for DO-254
    std::string hardware_compliance_level = "DAL_A";
};

/**
 * @brief Enforcement status for AoA sensor redundancy
 */
enum class AoARedundancyStatus {
    COMPLIANT,                  // Meets minimum redundancy requirements
    DEGRADED_ACCEPTABLE,        // Below minimum but operation allowed
    NON_COMPLIANT,             // Does not meet requirements - unsafe
    INITIALIZATION_PENDING,     // System not yet initialized
    VALIDATION_IN_PROGRESS      // Currently validating sensors
};

/**
 * @brief AoA sensor validation result
 */
struct AoASensorValidationResult {
    std::string sensor_id;
    bool is_valid;
    double measured_value;
    std::chrono::steady_clock::time_point validation_time;
    std::vector<std::string> failure_reasons;
    
    // Hardware compliance tracking
    bool hardware_compliant;
    std::string hardware_interface_id;
    std::string compliance_certificate_id;
};

/**
 * @brief Enforces minimum dual AoA sensor redundancy requirements
 * 
 * This class ensures compliance with DO-178C DAL A requirements for
 * minimum dual AoA sensors as specified in Section 3.1
 */
class AoASensorRedundancyEnforcer {
public:
    AoASensorRedundancyEnforcer();
    ~AoASensorRedundancyEnforcer();
    
    // Initialize the redundancy enforcer with configuration
    StatusCode initialize(const AoASensorRedundancyConfig& config);
    
    // Register an AoA sensor for redundancy tracking
    StatusCode registerAoASensor(const std::string& sensor_id, 
                                 const std::string& hardware_interface_id);
    
    // Validate all registered AoA sensors
    StatusCode validateAoASensors();
    
    // Check if minimum redundancy requirements are met
    bool meetsMinimumRedundancyRequirements() const;
    
    // Get current redundancy status
    AoARedundancyStatus getRedundancyStatus() const;
    
    // Get number of currently healthy AoA sensors
    size_t getHealthyAoASensorCount() const;
    
    // Get validation results for all sensors
    std::vector<AoASensorValidationResult> getValidationResults() const;
    
    // Set callback for redundancy violations
    void setRedundancyViolationCallback(
        std::function<void(AoARedundancyStatus, const std::string&)> callback);
    
    // Get compliance report for certification
    std::unordered_map<std::string, std::string> getComplianceReport() const;
    
    // Enable/disable strict compliance enforcement
    void setStrictComplianceMode(bool enable);
    
    // Check DO-254 hardware compliance for all sensors
    StatusCode validateHardwareCompliance();
    
    // Get timing metrics for certification evidence
    std::unordered_map<std::string, double> getTimingMetrics() const;
    
private:
    // Configuration
    AoASensorRedundancyConfig config_;
    
    // Registered AoA sensors
    std::vector<std::string> registered_sensors_;
    std::unordered_map<std::string, std::string> sensor_hardware_map_;
    
    // Validation results
    std::vector<AoASensorValidationResult> validation_results_;
    std::unordered_map<std::string, bool> sensor_health_status_;
    
    // Current status
    AoARedundancyStatus current_status_;
    bool initialized_;
    
    // Timing tracking
    std::chrono::steady_clock::time_point last_validation_time_;
    double last_validation_duration_ms_;
    double max_validation_duration_ms_;
    double avg_validation_duration_ms_;
    size_t validation_count_;
    
    // Callbacks
    std::function<void(AoARedundancyStatus, const std::string&)> redundancy_violation_callback_;
    
    // Mutex for thread safety
    mutable std::mutex mutex_;
    
    // Internal validation methods
    AoASensorValidationResult validateSingleSensor(const std::string& sensor_id);
    bool checkSensorDisagreement(const std::vector<AoASensorValidationResult>& results);
    void updateRedundancyStatus();
    void enforceCompliancePolicy();
    bool validateHardwareInterface(const std::string& hardware_interface_id);
    void updateTimingMetrics(double validation_duration_ms);
};

/**
 * @brief Factory for creating AoA sensor redundancy enforcer with default config
 */
class AoASensorRedundancyEnforcerFactory {
public:
    static std::unique_ptr<AoASensorRedundancyEnforcer> createDefaultEnforcer() {
        auto enforcer = std::make_unique<AoASensorRedundancyEnforcer>();
        
        AoASensorRedundancyConfig default_config;
        default_config.minimum_sensors = 2;  // DO-178C requirement
        default_config.max_disagreement_threshold = 2.0;  // degrees
        default_config.fault_detection_time_limit = std::chrono::milliseconds(200);
        default_config.enforce_strict_compliance = true;
        default_config.allow_degraded_operation = false;
        default_config.hardware_compliance_level = "DAL_A";
        
        enforcer->initialize(default_config);
        return enforcer;
    }
    
    static std::unique_ptr<AoASensorRedundancyEnforcer> createTestEnforcer() {
        auto enforcer = std::make_unique<AoASensorRedundancyEnforcer>();
        
        AoASensorRedundancyConfig test_config;
        test_config.minimum_sensors = 2;
        test_config.max_disagreement_threshold = 5.0;  // More lenient for testing
        test_config.fault_detection_time_limit = std::chrono::milliseconds(500);
        test_config.enforce_strict_compliance = false;
        test_config.allow_degraded_operation = true;
        test_config.hardware_compliance_level = "DAL_C";
        
        enforcer->initialize(test_config);
        return enforcer;
    }
};

} // namespace ap

#endif // AOA_SENSOR_REDUNDANCY_ENFORCER_H