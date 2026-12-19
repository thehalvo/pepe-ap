#ifndef FCC_MEMORY_PROTECTION_CONTROLLER_H
#define FCC_MEMORY_PROTECTION_CONTROLLER_H

/**
 * @file fcc_memory_protection_controller.h
 * @brief Flight Control Computer Runtime Memory Protection Controller
 *
 * Implements DR-FCC-05: Runtime memory protection enforcement for the FCC.
 * This controller configures and monitors the Memory Protection Unit (MPU)
 * to protect critical FCC memory regions during runtime.
 *
 * DO-178C DAL-A Compliance:
 * - Prevents unauthorized access to safety-critical control data
 * - Detects and handles memory protection violations
 * - Provides certification evidence generation
 *
 * @requirement DR-FCC-05 Runtime memory protection enforcement
 */

#include "hal/memory_protection.h"
#include "hal/platform/platform_hal.h"
#include "ap_types.h"
#include <memory>
#include <vector>
#include <map>
#include <functional>
#include <chrono>
#include <atomic>
#include <mutex>
#include <string>

namespace ap {

// Forward declarations
class FlightControlComputer;

/**
 * @brief FCC memory region type enumeration
 *
 * Defines the types of memory regions protected by the FCC MPU configuration.
 * Each region has specific access permissions based on its function.
 */
enum class FCCMemoryRegionType {
    CODE_SEGMENT,           // Executable code (read-only, execute)
    CONTROL_LAW_DATA,       // Control law parameters (read-write, no execute)
    SENSOR_BUFFER,          // Sensor data buffers (read-write, no execute)
    ACTUATOR_COMMAND,       // Actuator command buffers (read-write, no execute)
    STATE_ESTIMATION,       // EKF/state estimation data (read-write, no execute)
    CONFIGURATION,          // Aircraft configuration (read-only after init)
    STACK_GUARD,            // Stack overflow protection (no access)
    PERIPHERAL_REGISTERS,   // Hardware peripheral access (device memory)
    SHARED_TELEMETRY,       // MAVLink telemetry buffers (read-write)
    FAILSAFE_DATA,          // Failsafe state and triggers (read-write, no execute)
    CERTIFICATION_LOG       // DO-178C certification data (read-write, no execute)
};

/**
 * @brief Memory protection violation severity levels
 */
enum class ViolationSeverity {
    ADVISORY,       // Minor violation, logged but no action
    WARNING,        // Potential issue, requires investigation
    CAUTION,        // Significant violation, may affect operation
    CRITICAL        // Safety-critical violation, triggers failsafe
};

/**
 * @brief FCC memory region configuration
 *
 * Defines the configuration for a single FCC memory region.
 */
struct FCCMemoryRegionConfig {
    FCCMemoryRegionType type;
    std::string name;
    uintptr_t base_address;
    size_t size;
    autopilot::hal::MemoryProtectionUnit::AccessPermission permission;
    autopilot::hal::MemoryProtectionUnit::MemoryAttribute attribute;
    autopilot::hal::MemoryProtectionUnit::ShareabilityDomain shareability;
    bool is_safety_critical;
    ViolationSeverity violation_severity;
    uint32_t region_number;
    bool enabled;
};

/**
 * @brief Memory protection violation event
 *
 * Contains detailed information about a memory protection violation.
 */
struct FCCMemoryViolationEvent {
    autopilot::hal::MemoryProtectionUnit::ViolationInfo hal_info;
    FCCMemoryRegionType region_type;
    std::string region_name;
    ViolationSeverity severity;
    std::chrono::steady_clock::time_point event_time;
    uint64_t violation_sequence;
    bool triggered_failsafe;
    std::string remediation_action;
};

/**
 * @brief Memory protection status for monitoring
 */
struct FCCMemoryProtectionStatus {
    bool mpu_enabled;
    bool all_regions_configured;
    uint32_t active_region_count;
    uint32_t total_violations;
    uint32_t critical_violations;
    std::chrono::steady_clock::time_point last_violation_time;
    std::chrono::steady_clock::time_point last_validation_time;
    bool validation_passed;
    double runtime_integrity_score;  // 0.0-1.0, 1.0 = no violations
};

/**
 * @brief Certification evidence for DO-178C compliance
 */
struct FCCMemoryProtectionCertificationEvidence {
    std::string requirement_id;  // DR-FCC-05
    std::chrono::system_clock::time_point generation_time;
    std::string test_case_id;
    bool test_passed;
    std::vector<FCCMemoryRegionConfig> protected_regions;
    std::vector<FCCMemoryViolationEvent> recorded_violations;
    std::map<std::string, std::string> compliance_metrics;
    std::string dal_level;
    std::string verification_notes;
};

/**
 * @brief FCC Memory Protection Controller
 *
 * Implements runtime memory protection enforcement for the Flight Control Computer
 * per DR-FCC-05. Configures MPU regions for all safety-critical FCC data structures
 * and provides violation handling and certification evidence generation.
 *
 * @requirement DR-FCC-05 Runtime memory protection enforcement
 */
class FCCMemoryProtectionController {
public:
    /**
     * @brief Memory violation callback type
     */
    using ViolationCallback = std::function<void(const FCCMemoryViolationEvent&)>;

    /**
     * @brief Failsafe trigger callback type
     */
    using FailsafeCallback = std::function<void(ViolationSeverity, const std::string&)>;

    /**
     * @brief Constructor
     */
    FCCMemoryProtectionController();

    /**
     * @brief Destructor
     */
    ~FCCMemoryProtectionController();

    /**
     * @brief Initialize memory protection with HAL MPU interface
     *
     * Configures the MPU with all FCC memory regions. Must be called before
     * the FCC control loop starts.
     *
     * @param mpu Memory Protection Unit HAL interface
     * @return StatusCode indicating success or failure
     *
     * @requirement DR-FCC-05 Initialize runtime memory protection
     */
    StatusCode initialize(std::shared_ptr<autopilot::hal::MemoryProtectionUnit> mpu);

    /**
     * @brief Enable memory protection enforcement
     *
     * Enables the MPU and begins enforcing memory protection rules.
     *
     * @return StatusCode indicating success or failure
     *
     * @requirement DR-FCC-05 Enable runtime protection
     */
    StatusCode enable();

    /**
     * @brief Disable memory protection enforcement
     *
     * Disables the MPU. Should only be used during shutdown or emergency.
     *
     * @return StatusCode indicating success or failure
     */
    StatusCode disable();

    /**
     * @brief Configure a memory region for protection
     *
     * Adds a memory region to the protection configuration.
     *
     * @param config Region configuration
     * @return StatusCode indicating success or failure
     *
     * @requirement DR-FCC-05 Configure memory regions
     */
    StatusCode configureRegion(const FCCMemoryRegionConfig& config);

    // A default is available only after the platform and live object ranges are bound.
    StatusCode configureDefaultRegions();

    // Install a complete, nonoverlapping map before enabling the MPU.
    StatusCode configureRegions(
        const autopilot::hal::platform::FCCMemoryProtectionLayout& layout,
        const std::vector<FCCMemoryRegionConfig>& application_regions,
        bool require_physical_hardware);

    /**
     * @brief Validate an address is within a protected region
     *
     * Runtime check that an address access is permitted.
     *
     * @param address Memory address to validate
     * @param permission Required access permission
     * @return true if access is valid, false otherwise
     *
     * @requirement DR-FCC-05 Runtime address validation
     */
    bool isAddressValid(uintptr_t address,
                       autopilot::hal::MemoryProtectionUnit::AccessPermission permission) const;

    /**
     * @brief Get the region containing an address
     *
     * @param address Memory address to check
     * @return Pointer to region config, nullptr if not in any region
     */
    const FCCMemoryRegionConfig* getRegionForAddress(uintptr_t address) const;

    /**
     * @brief Register a violation callback
     *
     * @param callback Function to call when violations occur
     */
    void setViolationCallback(ViolationCallback callback);

    /**
     * @brief Register a failsafe trigger callback
     *
     * @param callback Function to call when critical violations require failsafe
     */
    void setFailsafeCallback(FailsafeCallback callback);

    /**
     * @brief Get current memory protection status
     *
     * @return Current protection status
     */
    FCCMemoryProtectionStatus getStatus() const;

    /**
     * @brief Get violation history
     *
     * @param max_count Maximum number of violations to return
     * @return Vector of recent violations
     */
    std::vector<FCCMemoryViolationEvent> getViolationHistory(size_t max_count = 100) const;

    /**
     * @brief Clear violation history
     */
    void clearViolationHistory();

    /**
     * @brief Perform runtime validation of memory protection
     *
     * Validates that all configured regions are properly protected.
     *
     * @return true if validation passes
     *
     * @requirement DR-FCC-05 Runtime validation
     */
    bool performRuntimeValidation();

    /**
     * @brief Generate DO-178C certification evidence
     *
     * Creates certification evidence for DR-FCC-05 compliance.
     *
     * @return Certification evidence structure
     *
     * @requirement DR-FCC-05 Certification evidence
     */
    FCCMemoryProtectionCertificationEvidence generateCertificationEvidence() const;

    /**
     * @brief Generate formatted certification report
     *
     * @return Formatted report string for DO-178C documentation
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Update protection for control loop data
     *
     * Called at the start of each control loop iteration to ensure
     * memory protection is properly configured.
     *
     * @return true if protection is valid
     *
     * @requirement DR-FCC-05 Control loop protection check
     */
    bool validateControlLoopProtection();

    /**
     * @brief Check if memory protection is enabled and functioning
     *
     * @return true if protection is active
     */
    bool isProtectionEnabled() const;

    /**
     * @brief Check whether the optional controller is initialized
     *
     * @return true when the controller has an initialized MPU interface
     */
    bool isInitialized() const;

    /**
     * @brief Get total violation count
     *
     * @return Number of violations since initialization
     */
    uint32_t getViolationCount() const;

    /**
     * @brief Get critical violation count
     *
     * @return Number of critical violations since initialization
     */
    uint32_t getCriticalViolationCount() const;

    /**
     * @brief Perform memory protection self-test
     *
     * Executes built-in self-test for memory protection functionality.
     *
     * @return true if self-test passes
     *
     * @requirement DR-FCC-05 Built-in self-test
     */
    bool performSelfTest();

    /**
     * @brief Convert region type to string
     */
    static std::string regionTypeToString(FCCMemoryRegionType type);

private:
    /**
     * @brief HAL MPU interface
     */
    std::shared_ptr<autopilot::hal::MemoryProtectionUnit> mpu_;

    /**
     * @brief Configured memory regions
     */
    std::vector<FCCMemoryRegionConfig> regions_;

    /**
     * @brief Violation callback
     */
    ViolationCallback violation_callback_;

    /**
     * @brief Failsafe callback
     */
    FailsafeCallback failsafe_callback_;

    /**
     * @brief Violation history
     */
    std::vector<FCCMemoryViolationEvent> violation_history_;

    /**
     * @brief Mutex for thread-safe access
     */
    mutable std::mutex mutex_;

    /**
     * @brief Protection enabled flag
     */
    std::atomic<bool> protection_enabled_;

    /**
     * @brief Initialization flag
     */
    std::atomic<bool> initialized_;
    bool regions_configured_{false};

    /**
     * @brief Total violation counter
     */
    std::atomic<uint32_t> violation_count_;

    /**
     * @brief Critical violation counter
     */
    std::atomic<uint32_t> critical_violation_count_;

    /**
     * @brief Violation sequence counter
     */
    std::atomic<uint64_t> violation_sequence_;

    /**
     * @brief Last validation time
     */
    std::chrono::steady_clock::time_point last_validation_time_;

    /**
     * @brief Last validation result
     */
    bool last_validation_passed_;

    /**
     * @brief Handle MPU violation from HAL
     *
     * @param info Violation information from HAL
     */
    void handleViolation(const autopilot::hal::MemoryProtectionUnit::ViolationInfo& info);

    /**
     * @brief Classify violation severity based on region and access type
     *
     * @param region Region where violation occurred
     * @param info HAL violation info
     * @return Classified severity
     */
    ViolationSeverity classifyViolationSeverity(
        const FCCMemoryRegionConfig* region,
        const autopilot::hal::MemoryProtectionUnit::ViolationInfo& info) const;

    /**
     * @brief Determine remediation action for violation
     *
     * @param severity Violation severity
     * @param region Affected region
     * @return Remediation action description
     */
    std::string determineRemediationAction(
        ViolationSeverity severity,
        const FCCMemoryRegionConfig* region) const;

    /**
     * @brief Convert HAL permission to FCC config format
     */
    autopilot::hal::MemoryProtectionUnit::RegionConfig toHALConfig(
        const FCCMemoryRegionConfig& config) const;
    bool regionMatchesReadback(const FCCMemoryRegionConfig& expected) const;
    StatusCode enableLocked();
    StatusCode disableLocked();
    bool validateRegionsLocked();

    /**
     * @brief Get severity name as string
     */
    static std::string severityToString(ViolationSeverity severity);

    /**
     * @brief Maximum violations before failsafe trigger
     */
    static constexpr uint32_t CRITICAL_VIOLATION_THRESHOLD = 3;

    /**
     * @brief Maximum history size
     */
    static constexpr size_t MAX_VIOLATION_HISTORY = 1000;

    /**
     * @brief Validation interval in milliseconds
     */
    static constexpr uint32_t VALIDATION_INTERVAL_MS = 100;
};

/**
 * @brief Create default FCC memory region configuration
 *
 * Factory function to create standard FCC memory region configurations
 * based on typical embedded platform memory maps.
 *
 * @param type Region type to configure
 * @param base_address Base address for the region
 * @param size Size of the region
 * @return Configured region
 */
FCCMemoryRegionConfig createFCCMemoryRegion(
    FCCMemoryRegionType type,
    uintptr_t base_address,
    size_t size);

}  // namespace ap

#endif  // FCC_MEMORY_PROTECTION_CONTROLLER_H
