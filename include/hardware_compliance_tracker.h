#ifndef HARDWARE_COMPLIANCE_TRACKER_H
#define HARDWARE_COMPLIANCE_TRACKER_H

#include "ap_types.h"
#include "subsystem_errors.h"
#include <string>
#include <vector>
#include <unordered_map>
#include <chrono>
#include <memory>
#include <functional>
#include <thread>
#include <atomic>
#include <mutex>

namespace ap {

using days = std::chrono::duration<int64_t, std::ratio<86400>>;

/**
 * @brief DO-254 Design Assurance Level
 */
enum class HardwareDAL {
    LEVEL_A,  // Catastrophic failure condition
    LEVEL_B,  // Hazardous/Severe-Major failure condition  
    LEVEL_C,  // Major failure condition
    LEVEL_D,  // Minor failure condition
    LEVEL_E   // No safety effect
};

/**
 * @brief Hardware compliance status
 */
enum class HardwareComplianceStatus {
    COMPLIANT,           // Fully compliant with DO-254
    PARTIALLY_COMPLIANT, // Some compliance achieved
    NON_COMPLIANT,       // Not compliant
    PENDING_VERIFICATION,// Awaiting verification
    NOT_APPLICABLE      // DO-254 not applicable
};

/**
 * @brief Hardware interface type
 */
enum class HardwareInterfaceType {
    ARINC_429,
    ARINC_629,
    ARINC_664_AFDX,
    MIL_STD_1553,
    CAN_AEROSPACE,
    ETHERNET,
    SPI,
    I2C,
    CUSTOM
};

/**
 * @brief Hardware compliance evidence
 */
struct HardwareComplianceEvidence {
    std::string evidence_id;
    std::string evidence_type;  // "test_report", "analysis", "inspection", etc.
    std::string description;
    std::chrono::system_clock::time_point date_generated;
    std::string generated_by;
    std::string file_path;
    bool approved;
    std::string approver;
    std::chrono::system_clock::time_point approval_date;
};

/**
 * @brief Hardware component compliance record
 */
struct HardwareComponentRecord {
    // Component identification
    std::string component_id;
    std::string component_name;
    std::string part_number;
    std::string serial_number;
    std::string manufacturer;
    std::string hardware_version;
    
    // Compliance information
    HardwareDAL dal_level;
    HardwareComplianceStatus compliance_status;
    std::vector<std::string> applicable_requirements;
    std::vector<HardwareComplianceEvidence> compliance_evidence;
    
    // Interface information
    HardwareInterfaceType interface_type;
    std::vector<std::string> connected_software_components;
    
    // Validation results
    bool requirements_validated;
    bool design_verified;
    bool implementation_verified;
    bool integration_tested;
    
    // Timestamps
    std::chrono::system_clock::time_point last_verification_date;
    std::chrono::system_clock::time_point certification_expiry_date;
};

/**
 * @brief Hardware-software interface compliance
 */
struct HardwareSoftwareInterface {
    std::string interface_id;
    std::string hardware_component_id;
    std::string software_component_id;
    std::string interface_specification_id;
    
    // Data integrity measures
    bool crc_protection;
    bool redundant_transmission;
    bool time_stamping;
    bool sequence_numbering;
    
    // Performance characteristics
    double max_latency_ms;
    double min_update_rate_hz;
    double max_bit_error_rate;
    
    // Compliance status
    bool interface_validated;
    std::vector<std::string> validation_test_ids;
};

/**
 * @brief DO-254 compliance tracking configuration
 */
struct DO254ComplianceConfig {
    // Compliance levels required
    bool enforce_dal_a_compliance = true;
    bool enforce_dal_b_compliance = true;
    bool allow_dal_c_for_monitors = true;
    
    // Verification requirements
    bool require_hardware_software_integration_testing = true;
    bool require_requirements_traceability = true;
    bool require_formal_verification = false;  // For DAL A
    
    // Evidence requirements
    size_t min_test_evidence_per_requirement = 1;
    size_t min_analysis_evidence_per_component = 1;
    
    // Timing requirements
    days certification_validity_period{365};
    days evidence_retention_period{3650};  // 10 years
};

/**
 * @brief DO-254 hardware compliance tracker
 * 
 * Tracks hardware compliance for avionic systems per DO-254/ED-80
 */
class HardwareComplianceTracker {
public:
    HardwareComplianceTracker();
    ~HardwareComplianceTracker();
    
    // Initialize with configuration
    StatusCode initialize(const DO254ComplianceConfig& config);
    
    // Register hardware component
    StatusCode registerHardwareComponent(const HardwareComponentRecord& component);

    // Add a requirement trace to a registered hardware component
    StatusCode addApplicableRequirement(
        const std::string& component_id,
        const std::string& requirement_id);
    
    // Update component compliance status
    StatusCode updateComponentCompliance(
        const std::string& component_id,
        HardwareComplianceStatus status,
        const std::string& reason = ""
    );
    
    // Add compliance evidence
    StatusCode addComplianceEvidence(
        const std::string& component_id,
        const HardwareComplianceEvidence& evidence
    );
    
    // Register hardware-software interface
    StatusCode registerHardwareSoftwareInterface(
        const HardwareSoftwareInterface& interface
    );
    
    // Validate component compliance
    StatusCode validateComponentCompliance(const std::string& component_id);
    
    // Check overall system compliance
    bool isSystemCompliant() const;
    
    // Get compliance status for component
    HardwareComplianceStatus getComponentComplianceStatus(
        const std::string& component_id
    ) const;
    
    // Get compliance report
    std::unordered_map<std::string, std::string> generateComplianceReport() const;
    
    // Get components by DAL level
    std::vector<std::string> getComponentsByDAL(HardwareDAL dal) const;
    
    // Get non-compliant components
    std::vector<std::string> getNonCompliantComponents() const;
    
    // Export compliance data for certification
    StatusCode exportComplianceData(const std::string& output_path) const;
    
    // Set compliance violation callback
    void setComplianceViolationCallback(
        std::function<void(const std::string&, HardwareComplianceStatus)> callback
    );
    
    // Get hardware-software interface validation results
    std::vector<std::pair<std::string, bool>> getInterfaceValidationStatus() const;
    
    // Perform system-level compliance check
    struct SystemComplianceResult {
        bool overall_compliant;
        size_t total_components;
        size_t compliant_components;
        size_t dal_a_components;
        size_t dal_b_components;
        std::vector<std::string> blocking_issues;
        std::unordered_map<HardwareDAL, size_t> components_by_dal;
    };
    
    SystemComplianceResult performSystemComplianceCheck() const;
    
private:
    // Configuration
    DO254ComplianceConfig config_;
    bool initialized_;
    
    // Component registry
    std::unordered_map<std::string, HardwareComponentRecord> components_;
    std::unordered_map<std::string, HardwareSoftwareInterface> interfaces_;
    
    // Compliance tracking
    std::unordered_map<std::string, std::vector<std::string>> compliance_issues_;
    std::chrono::system_clock::time_point last_validation_time_;
    
    // Callbacks
    std::function<void(const std::string&, HardwareComplianceStatus)> violation_callback_;
    
    // Mutex for thread safety
    mutable std::recursive_mutex mutex_;
    
    // Internal methods
    bool validateComponentEvidence(const HardwareComponentRecord& component) const;
    bool checkDALRequirements(const HardwareComponentRecord& component) const;
    bool validateInterface(const HardwareSoftwareInterface& interface) const;
    std::vector<std::string> checkRequirementsTraceability(
        const HardwareComponentRecord& component
    ) const;
    void logComplianceViolation(
        const std::string& component_id,
        const std::string& violation
    );
};

/**
 * @brief Hardware compliance monitor for real-time checking
 */
class HardwareComplianceMonitor {
public:
    HardwareComplianceMonitor(HardwareComplianceTracker* tracker);
    
    // Start monitoring
    StatusCode startMonitoring(std::chrono::milliseconds check_interval);
    
    // Stop monitoring
    void stopMonitoring();
    
    // Get monitoring status
    bool isMonitoring() const { return monitoring_active_; }
    
    // Get last check results
    struct MonitoringResult {
        std::chrono::system_clock::time_point check_time;
        bool system_compliant;
        size_t violations_detected;
        std::vector<std::string> new_violations;
    };
    
    MonitoringResult getLastResult() const;
    
private:
    HardwareComplianceTracker* tracker_;
    std::atomic<bool> monitoring_active_;
    std::thread monitoring_thread_;
    MonitoringResult last_result_;
    mutable std::mutex result_mutex_;
    
    void monitoringLoop(std::chrono::milliseconds interval);
};

/**
 * @brief Factory for creating compliance trackers
 */
class HardwareComplianceTrackerFactory {
public:
    // Create tracker for safety-critical systems (DAL A/B)
    static std::unique_ptr<HardwareComplianceTracker> createSafetyCriticalTracker() {
        auto tracker = std::make_unique<HardwareComplianceTracker>();
        
        DO254ComplianceConfig config;
        config.enforce_dal_a_compliance = true;
        config.enforce_dal_b_compliance = true;
        config.allow_dal_c_for_monitors = false;
        config.require_formal_verification = true;
        config.min_test_evidence_per_requirement = 3;
        
        tracker->initialize(config);
        return tracker;
    }
    
    // Create tracker for standard systems (DAL C/D)
    static std::unique_ptr<HardwareComplianceTracker> createStandardTracker() {
        auto tracker = std::make_unique<HardwareComplianceTracker>();
        
        DO254ComplianceConfig config;
        config.enforce_dal_a_compliance = false;
        config.enforce_dal_b_compliance = false;
        config.allow_dal_c_for_monitors = true;
        config.require_formal_verification = false;
        config.min_test_evidence_per_requirement = 1;
        
        tracker->initialize(config);
        return tracker;
    }
};

} // namespace ap

#endif // HARDWARE_COMPLIANCE_TRACKER_H
