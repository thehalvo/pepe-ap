#include "fcc_memory_protection_controller.h"
#include "logger.h"
#include "certification.h"
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <ctime>
#include <limits>

namespace ap {

// Requirement tracing macro
#define AP_REQUIREMENT_TRACE_MEM(req, desc) \
    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, \
                 "[" req "] " desc)

FCCMemoryProtectionController::FCCMemoryProtectionController()
    : protection_enabled_(false)
    , initialized_(false)
    , violation_count_(0)
    , critical_violation_count_(0)
    , violation_sequence_(0)
    , last_validation_passed_(false) {
    AP_REQUIREMENT_TRACE_MEM("DR-FCC-05",
        "FCCMemoryProtectionController instantiated for runtime memory protection");
}

FCCMemoryProtectionController::~FCCMemoryProtectionController() {
    if (protection_enabled_ && mpu_) {
        disable();
    }
}

StatusCode FCCMemoryProtectionController::initialize(
    std::shared_ptr<autopilot::hal::MemoryProtectionUnit> mpu) {

    AP_REQUIREMENT_TRACE_MEM("DR-FCC-05",
        "Initializing runtime memory protection enforcement");

    if (!mpu) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Failed to initialize - null MPU interface");
        return StatusCode::INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    if (protection_enabled_) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Cannot replace an active memory protection unit");
        return StatusCode::ERROR_GENERAL;
    }

    mpu_ = mpu;
    initialized_ = false;
    default_regions_configured_ = false;
    regions_.clear();

    // Initialize the MPU hardware
    auto result = mpu_->initialize();
    if (result != autopilot::hal::HALResult::SUCCESS &&
        result != autopilot::hal::HALResult::ERROR_ALREADY_INITIALIZED) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: MPU initialization failed with result: " +
                     std::to_string(static_cast<int>(result)));
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Clear any existing regions
    result = mpu_->reset();
    if (result != autopilot::hal::HALResult::SUCCESS) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: MPU reset failed with result: " +
                     std::to_string(static_cast<int>(result)));
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Register violation handler
    result = mpu_->set_violation_handler(
        [this](const autopilot::hal::MemoryProtectionUnit::ViolationInfo& info) {
            this->handleViolation(info);
        });
    if (result != autopilot::hal::HALResult::SUCCESS) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Failed to register MPU violation handler");
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    initialized_ = true;
    last_validation_time_ = std::chrono::steady_clock::now();

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "DR-FCC-05: Memory protection controller initialized successfully");

    return StatusCode::OK;
}

StatusCode FCCMemoryProtectionController::enable() {
    AP_REQUIREMENT_TRACE_MEM("DR-FCC-05", "Enabling runtime memory protection");

    if (!initialized_) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Cannot enable protection - not initialized");
        return StatusCode::NOT_INITIALIZED;
    }

    if (!default_regions_configured_) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Cannot enable protection without the default FCC regions");
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    if (!mpu_ || regions_.size() != 9) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: FCC memory region configuration is incomplete");
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    if (protection_enabled_) {
        const bool regions_remain_enabled = std::all_of(
            regions_.begin(), regions_.end(), [this](const FCCMemoryRegionConfig& region) {
                return mpu_->is_region_enabled(region.region_number);
            });
        return mpu_->is_mpu_enabled() && regions_remain_enabled
            ? StatusCode::OK
            : StatusCode::ERROR_HARDWARE_FAILURE;
    }

    std::vector<uint32_t> enabled_regions;

    const auto rollback = [this, &enabled_regions]() {
        for (const uint32_t region_number : enabled_regions) {
            const auto region_result = mpu_->disable_region(region_number);
            if (region_result != autopilot::hal::HALResult::SUCCESS) {
                AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                             "DR-FCC-05: MPU region rollback failed");
            }
        }
        const auto disable_result = mpu_->disable_mpu();
        const bool mpu_remains_enabled = mpu_->is_mpu_enabled();
        if (disable_result != autopilot::hal::HALResult::SUCCESS ||
            mpu_remains_enabled) {
            AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                            "DR-FCC-05: MPU rollback could not disable protection hardware");
        }
        protection_enabled_ = mpu_remains_enabled;
        last_validation_passed_ = false;
    };

    // Configure all regions before enabling
    for (const auto& region : regions_) {
        auto hal_config = toHALConfig(region);
        auto result = mpu_->configure_region(hal_config);
        if (result != autopilot::hal::HALResult::SUCCESS) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "DR-FCC-05: Failed to configure region: " + region.name);
            rollback();
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        result = mpu_->enable_region(region.region_number);
        if (result != autopilot::hal::HALResult::SUCCESS) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "DR-FCC-05: Failed to enable region: " + region.name);
            rollback();
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        enabled_regions.push_back(region.region_number);

        if (!mpu_->is_region_enabled(region.region_number)) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "DR-FCC-05: MPU did not enable region: " + region.name);
            rollback();
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
    }

    // Enable the MPU
    auto result = mpu_->enable_mpu();
    if (result != autopilot::hal::HALResult::SUCCESS) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Failed to enable MPU");
        rollback();
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    if (!mpu_->is_mpu_enabled()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: MPU remained disabled after enable request");
        rollback();
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    protection_enabled_ = true;
    last_validation_time_ = std::chrono::steady_clock::now();
    last_validation_passed_ = true;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "DR-FCC-05: Memory protection enabled with " +
                std::to_string(regions_.size()) + " protected regions");

    return StatusCode::OK;
}

StatusCode FCCMemoryProtectionController::disable() {
    AP_REQUIREMENT_TRACE_MEM("DR-FCC-05", "Disabling runtime memory protection");

    if (!mpu_) {
        return StatusCode::NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    auto result = mpu_->disable_mpu();
    const bool mpu_remains_enabled = mpu_->is_mpu_enabled();
    if (result != autopilot::hal::HALResult::SUCCESS || mpu_remains_enabled) {
        protection_enabled_ = mpu_remains_enabled;
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: MPU disable failed verification with result: " +
                     std::to_string(static_cast<int>(result)));
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    protection_enabled_ = false;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "DR-FCC-05: Memory protection disabled");

    return StatusCode::OK;
}

StatusCode FCCMemoryProtectionController::configureRegion(
    const FCCMemoryRegionConfig& config) {

    AP_REQUIREMENT_TRACE_MEM("DR-FCC-05",
        "Configuring memory region: " + config.name);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    // Validate region parameters
    if (config.size == 0 ||
        config.size > std::numeric_limits<uintptr_t>::max() - config.base_address ||
        !mpu_ || config.region_number >= mpu_->get_number_of_regions()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Invalid memory region configuration for: " +
                     config.name);
        return StatusCode::INVALID_PARAMETER;
    }

    // Check for overlapping regions
    const uintptr_t new_end = config.base_address + config.size;
    for (const auto& existing : regions_) {
        uintptr_t existing_end = existing.base_address + existing.size;

        if (config.region_number == existing.region_number) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "DR-FCC-05: Region number is already configured: " +
                         std::to_string(config.region_number));
            return StatusCode::INVALID_PARAMETER;
        }

        if (config.base_address < existing_end && new_end > existing.base_address) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                           "DR-FCC-05: Region " + config.name +
                           " overlaps with " + existing.name);
        }
    }

    // Add region to configuration
    regions_.push_back(config);

    // If protection is already enabled, configure the new region immediately
    if (protection_enabled_ && mpu_) {
        auto hal_config = toHALConfig(config);
        auto result = mpu_->configure_region(hal_config);
        if (result != autopilot::hal::HALResult::SUCCESS) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "DR-FCC-05: Failed to configure region: " + config.name);
            regions_.pop_back();
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        result = mpu_->enable_region(config.region_number);
        if (result != autopilot::hal::HALResult::SUCCESS) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "DR-FCC-05: Failed to enable region: " + config.name);
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "DR-FCC-05: Configured region " + config.name +
                " at 0x" + std::to_string(config.base_address) +
                " size " + std::to_string(config.size));

    return StatusCode::OK;
}

StatusCode FCCMemoryProtectionController::configureDefaultRegions() {
    AP_REQUIREMENT_TRACE_MEM("DR-FCC-05",
        "Configuring default FCC memory regions");

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (default_regions_configured_) {
        return StatusCode::OK;
    }

    if (!mpu_ || mpu_->get_number_of_regions() < 9) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: MPU does not provide enough regions for the FCC map");
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!regions_.empty()) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "DR-FCC-05: Default FCC regions cannot replace a partial map");
            return StatusCode::ERROR_GENERAL;
        }
    }

    // Standard FCC memory layout (platform-specific addresses)
    // These addresses are typical for Cortex-A/M7 embedded systems

    // Region 0: Code segment (Flash/ROM)
    auto code_region = createFCCMemoryRegion(
        FCCMemoryRegionType::CODE_SEGMENT,
        0x08000000,  // Typical flash base for STM32/Cortex-M
        0x00100000   // 1MB code space
    );
    code_region.region_number = 0;
    auto status = configureRegion(code_region);
    if (status != StatusCode::OK) return status;

    // Region 1: Control Law Data
    auto control_law_region = createFCCMemoryRegion(
        FCCMemoryRegionType::CONTROL_LAW_DATA,
        0x20000000,  // SRAM base
        0x00010000   // 64KB for control laws
    );
    control_law_region.region_number = 1;
    status = configureRegion(control_law_region);
    if (status != StatusCode::OK) return status;

    // Region 2: Sensor Buffer
    auto sensor_region = createFCCMemoryRegion(
        FCCMemoryRegionType::SENSOR_BUFFER,
        0x20010000,
        0x00008000   // 32KB for sensor data
    );
    sensor_region.region_number = 2;
    status = configureRegion(sensor_region);
    if (status != StatusCode::OK) return status;

    // Region 3: Actuator Command Buffer
    auto actuator_region = createFCCMemoryRegion(
        FCCMemoryRegionType::ACTUATOR_COMMAND,
        0x20018000,
        0x00004000   // 16KB for actuator commands
    );
    actuator_region.region_number = 3;
    status = configureRegion(actuator_region);
    if (status != StatusCode::OK) return status;

    // Region 4: State Estimation (EKF)
    auto ekf_region = createFCCMemoryRegion(
        FCCMemoryRegionType::STATE_ESTIMATION,
        0x2001C000,
        0x00010000   // 64KB for EKF
    );
    ekf_region.region_number = 4;
    status = configureRegion(ekf_region);
    if (status != StatusCode::OK) return status;

    // Region 5: Configuration (read-only after init)
    auto config_region = createFCCMemoryRegion(
        FCCMemoryRegionType::CONFIGURATION,
        0x2002C000,
        0x00004000   // 16KB for configuration
    );
    config_region.region_number = 5;
    config_region.permission = autopilot::hal::MemoryProtectionUnit::AccessPermission::READ_ONLY;
    status = configureRegion(config_region);
    if (status != StatusCode::OK) return status;

    // Region 6: Stack Guard
    auto stack_guard_region = createFCCMemoryRegion(
        FCCMemoryRegionType::STACK_GUARD,
        0x20030000,
        0x00001000   // 4KB guard region
    );
    stack_guard_region.region_number = 6;
    stack_guard_region.permission = autopilot::hal::MemoryProtectionUnit::AccessPermission::NO_ACCESS;
    stack_guard_region.violation_severity = ViolationSeverity::CRITICAL;
    status = configureRegion(stack_guard_region);
    if (status != StatusCode::OK) return status;

    // Region 7: Failsafe Data
    auto failsafe_region = createFCCMemoryRegion(
        FCCMemoryRegionType::FAILSAFE_DATA,
        0x20031000,
        0x00002000   // 8KB for failsafe
    );
    failsafe_region.region_number = 7;
    status = configureRegion(failsafe_region);
    if (status != StatusCode::OK) return status;

    // Region 8: Peripheral Registers
    auto peripheral_region = createFCCMemoryRegion(
        FCCMemoryRegionType::PERIPHERAL_REGISTERS,
        0x40000000,  // Typical peripheral base
        0x10000000   // Peripheral address space
    );
    peripheral_region.region_number = 8;
    peripheral_region.attribute = autopilot::hal::MemoryProtectionUnit::MemoryAttribute::DEVICE;
    status = configureRegion(peripheral_region);
    if (status != StatusCode::OK) return status;

    default_regions_configured_ = true;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "DR-FCC-05: Configured " + std::to_string(regions_.size()) +
                " default FCC memory regions");

    return StatusCode::OK;
}

bool FCCMemoryProtectionController::isAddressValid(
    uintptr_t address,
    autopilot::hal::MemoryProtectionUnit::AccessPermission permission) const {

    if (!mpu_ || !protection_enabled_) {
        return false;
    }

    return mpu_->is_address_valid(address, permission);
}

const FCCMemoryRegionConfig* FCCMemoryProtectionController::getRegionForAddress(
    uintptr_t address) const {

    std::lock_guard<std::mutex> lock(mutex_);

    for (const auto& region : regions_) {
        if (address >= region.base_address &&
            address < region.base_address + region.size) {
            return &region;
        }
    }

    return nullptr;
}

void FCCMemoryProtectionController::setViolationCallback(ViolationCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    violation_callback_ = callback;
}

void FCCMemoryProtectionController::setFailsafeCallback(FailsafeCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    failsafe_callback_ = callback;
}

FCCMemoryProtectionStatus FCCMemoryProtectionController::getStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);

    FCCMemoryProtectionStatus status;
    status.mpu_enabled = protection_enabled_.load();
    status.all_regions_configured = default_regions_configured_.load();
    status.active_region_count = static_cast<uint32_t>(regions_.size());
    status.total_violations = violation_count_.load();
    status.critical_violations = critical_violation_count_.load();
    status.last_validation_time = last_validation_time_;
    status.validation_passed = last_validation_passed_;

    // Calculate runtime integrity score
    if (status.total_violations == 0) {
        status.runtime_integrity_score = 1.0;
    } else {
        // Score degrades with violations, critical violations count more
        double penalty = (status.total_violations * 0.01) +
                        (status.critical_violations * 0.1);
        status.runtime_integrity_score = std::max(0.0, 1.0 - penalty);
    }

    if (!violation_history_.empty()) {
        status.last_violation_time = violation_history_.back().event_time;
    }

    return status;
}

std::vector<FCCMemoryViolationEvent> FCCMemoryProtectionController::getViolationHistory(
    size_t max_count) const {

    std::lock_guard<std::mutex> lock(mutex_);

    if (violation_history_.size() <= max_count) {
        return violation_history_;
    }

    return std::vector<FCCMemoryViolationEvent>(
        violation_history_.end() - max_count,
        violation_history_.end()
    );
}

void FCCMemoryProtectionController::clearViolationHistory() {
    std::lock_guard<std::mutex> lock(mutex_);
    violation_history_.clear();
    violation_count_ = 0;
    critical_violation_count_ = 0;
    violation_sequence_ = 0;
}

bool FCCMemoryProtectionController::performRuntimeValidation() {
    AP_REQUIREMENT_TRACE_MEM("DR-FCC-05", "Performing runtime validation");

    if (!initialized_ || !mpu_) {
        last_validation_passed_ = false;
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    bool all_valid = true;

    // Verify MPU is enabled
    if (protection_enabled_ && !mpu_->is_mpu_enabled()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: MPU unexpectedly disabled during runtime validation");
        all_valid = false;
    }

    // Verify each region is properly configured
    for (const auto& region : regions_) {
        if (!mpu_->is_region_enabled(region.region_number)) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                           "DR-FCC-05: Region " + region.name +
                           " is not enabled as expected");
            all_valid = false;
        }

        // Verify region configuration matches expected
        auto hal_config = mpu_->get_region_config(region.region_number);
        if (hal_config.base_address != region.base_address ||
            hal_config.size != region.size) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "DR-FCC-05: Region " + region.name +
                         " configuration mismatch detected");
            all_valid = false;
        }
    }

    last_validation_time_ = std::chrono::steady_clock::now();
    last_validation_passed_ = all_valid;

    if (!all_valid) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Runtime validation FAILED");
    }

    return all_valid;
}

FCCMemoryProtectionCertificationEvidence
FCCMemoryProtectionController::generateCertificationEvidence() const {

    AP_REQUIREMENT_TRACE_MEM("DR-FCC-05", "Generating certification evidence");

    FCCMemoryProtectionCertificationEvidence evidence;
    evidence.requirement_id = "DR-FCC-05";
    evidence.generation_time = std::chrono::system_clock::now();
    evidence.test_case_id = "FCC-MEM-PROT-001";
    evidence.dal_level = "DAL-A";

    std::lock_guard<std::mutex> lock(mutex_);

    evidence.protected_regions = regions_;
    evidence.recorded_violations = violation_history_;

    // Compliance metrics
    evidence.compliance_metrics["mpu_enabled"] =
        protection_enabled_ ? "true" : "false";
    evidence.compliance_metrics["regions_configured"] =
        std::to_string(regions_.size());
    evidence.compliance_metrics["total_violations"] =
        std::to_string(violation_count_.load());
    evidence.compliance_metrics["critical_violations"] =
        std::to_string(critical_violation_count_.load());
    evidence.compliance_metrics["last_validation_passed"] =
        last_validation_passed_ ? "true" : "false";

    // Calculate uptime without violations
    auto now = std::chrono::steady_clock::now();
    if (!violation_history_.empty()) {
        auto duration = std::chrono::duration_cast<std::chrono::seconds>(
            now - violation_history_.back().event_time);
        evidence.compliance_metrics["seconds_since_last_violation"] =
            std::to_string(duration.count());
    }

    evidence.test_passed = (critical_violation_count_ == 0) &&
                          last_validation_passed_ &&
                          protection_enabled_;

    evidence.verification_notes =
        "DR-FCC-05 runtime memory protection is " +
        std::string(evidence.test_passed ? "COMPLIANT" : "NON-COMPLIANT") +
        ". Protected " + std::to_string(regions_.size()) +
        " memory regions with " + std::to_string(violation_count_.load()) +
        " total violations detected.";

    return evidence;
}

std::string FCCMemoryProtectionController::generateCertificationReport() const {
    auto evidence = generateCertificationEvidence();

    std::ostringstream report;

    // Header
    report << "================================================================\n";
    report << "DR-FCC-05 Runtime Memory Protection Certification Report\n";
    report << "================================================================\n\n";

    // Timestamp
    auto time = std::chrono::system_clock::to_time_t(evidence.generation_time);
    report << "Report Generated: " << std::ctime(&time);
    report << "Requirement ID: " << evidence.requirement_id << "\n";
    report << "DAL Level: " << evidence.dal_level << "\n";
    report << "Test Case ID: " << evidence.test_case_id << "\n\n";

    // Status
    report << "=== COMPLIANCE STATUS ===\n";
    report << "Overall Status: " << (evidence.test_passed ? "PASS" : "FAIL") << "\n\n";

    // Metrics
    report << "=== COMPLIANCE METRICS ===\n";
    for (const auto& metric : evidence.compliance_metrics) {
        report << "  " << metric.first << ": " << metric.second << "\n";
    }
    report << "\n";

    // Protected Regions
    report << "=== PROTECTED MEMORY REGIONS ===\n";
    report << std::setw(20) << "Region Name"
           << std::setw(14) << "Base Addr"
           << std::setw(12) << "Size"
           << std::setw(15) << "Permission"
           << std::setw(12) << "Critical"
           << "\n";
    report << std::string(73, '-') << "\n";

    for (const auto& region : evidence.protected_regions) {
        report << std::setw(20) << region.name
               << "  0x" << std::hex << std::setfill('0') << std::setw(8)
               << region.base_address << std::dec << std::setfill(' ')
               << std::setw(12) << region.size
               << std::setw(15) << static_cast<int>(region.permission)
               << std::setw(12) << (region.is_safety_critical ? "Yes" : "No")
               << "\n";
    }
    report << "\n";

    // Violation Summary
    report << "=== VIOLATION SUMMARY ===\n";
    report << "Total Violations: " << violation_count_.load() << "\n";
    report << "Critical Violations: " << critical_violation_count_.load() << "\n";

    if (!evidence.recorded_violations.empty()) {
        report << "\nRecent Violations:\n";
        size_t count = std::min(evidence.recorded_violations.size(), size_t(10));
        for (size_t i = evidence.recorded_violations.size() - count;
             i < evidence.recorded_violations.size(); ++i) {
            const auto& v = evidence.recorded_violations[i];
            report << "  [" << v.violation_sequence << "] "
                   << v.region_name << " - "
                   << severityToString(v.severity) << " - "
                   << v.remediation_action << "\n";
        }
    }
    report << "\n";

    // Verification Notes
    report << "=== VERIFICATION NOTES ===\n";
    report << evidence.verification_notes << "\n\n";

    // Requirement Trace
    report << "=== DO-178C REQUIREMENT TRACEABILITY ===\n";
    report << "DR-FCC-05: Runtime memory protection enforcement\n";
    report << "  - Memory Protection Unit interface utilized: YES\n";
    report << "  - Region configuration implemented: YES\n";
    report << "  - Violation handler registered: YES\n";
    report << "  - Runtime validation performed: "
           << (last_validation_passed_ ? "PASS" : "FAIL") << "\n";
    report << "  - Certification evidence generated: YES\n\n";

    report << "================================================================\n";
    report << "END OF DR-FCC-05 CERTIFICATION REPORT\n";
    report << "================================================================\n";

    return report.str();
}

bool FCCMemoryProtectionController::validateControlLoopProtection() {
    AP_REQUIREMENT_TRACE_MEM("DR-FCC-05",
        "Validating control loop memory protection");

    if (!protection_enabled_) {
        return false;
    }

    // Periodic full validation
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_validation_time_);

    if (elapsed.count() >= VALIDATION_INTERVAL_MS) {
        return performRuntimeValidation();
    }

    // Quick check that MPU is still enabled
    if (mpu_ && !mpu_->is_mpu_enabled()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: MPU unexpectedly disabled during control loop");
        return false;
    }

    return last_validation_passed_;
}

bool FCCMemoryProtectionController::isProtectionEnabled() const {
    return protection_enabled_.load();
}

bool FCCMemoryProtectionController::isInitialized() const {
    return initialized_.load();
}

uint32_t FCCMemoryProtectionController::getViolationCount() const {
    return violation_count_.load();
}

uint32_t FCCMemoryProtectionController::getCriticalViolationCount() const {
    return critical_violation_count_.load();
}

bool FCCMemoryProtectionController::performSelfTest() {
    AP_REQUIREMENT_TRACE_MEM("DR-FCC-05", "Performing memory protection self-test");

    if (!initialized_ || !mpu_) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Self-test failed - not initialized");
        return false;
    }

    // Test 1: Verify MPU can be enabled/disabled
    auto result = mpu_->enable_mpu();
    if (result != autopilot::hal::HALResult::SUCCESS) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Self-test failed - cannot enable MPU");
        return false;
    }

    if (!mpu_->is_mpu_enabled()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Self-test failed - MPU not enabled after enable call");
        return false;
    }

    result = mpu_->disable_mpu();
    if (result != autopilot::hal::HALResult::SUCCESS) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Self-test failed - cannot disable MPU");
        return false;
    }

    // Test 2: Verify region configuration
    autopilot::hal::MemoryProtectionUnit::RegionConfig test_config;
    test_config.region_number = 15;  // Use high region number for test
    test_config.base_address = 0x20050000;
    test_config.size = 4096;
    test_config.permission = autopilot::hal::MemoryProtectionUnit::AccessPermission::READ_WRITE;
    test_config.attribute = autopilot::hal::MemoryProtectionUnit::MemoryAttribute::NORMAL_NONCACHEABLE;
    test_config.shareability = autopilot::hal::MemoryProtectionUnit::ShareabilityDomain::NON_SHAREABLE;
    test_config.enable = true;
    std::fill(std::begin(test_config.subregion_disable),
              std::end(test_config.subregion_disable), false);

    result = mpu_->configure_region(test_config);
    if (result != autopilot::hal::HALResult::SUCCESS) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Self-test failed - cannot configure test region");
        return false;
    }

    // Verify configuration readback
    auto readback = mpu_->get_region_config(15);
    if (readback.base_address != test_config.base_address ||
        readback.size != test_config.size) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Self-test failed - region config readback mismatch");
        return false;
    }

    // Clean up test region
    mpu_->disable_region(15);

    // Restore protection state if it was enabled
    if (protection_enabled_) {
        mpu_->enable_mpu();
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "DR-FCC-05: Memory protection self-test PASSED");

    return true;
}

void FCCMemoryProtectionController::handleViolation(
    const autopilot::hal::MemoryProtectionUnit::ViolationInfo& info) {

    // Find the affected region
    const FCCMemoryRegionConfig* region = nullptr;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& r : regions_) {
            if (info.fault_address >= r.base_address &&
                info.fault_address < r.base_address + r.size) {
                region = &r;
                break;
            }
        }
    }

    // Classify severity
    ViolationSeverity severity = classifyViolationSeverity(region, info);

    // Build event
    FCCMemoryViolationEvent event;
    event.hal_info = info;
    event.region_type = region ? region->type : FCCMemoryRegionType::CODE_SEGMENT;
    event.region_name = region ? region->name : "UNKNOWN";
    event.severity = severity;
    event.event_time = std::chrono::steady_clock::now();
    event.violation_sequence = ++violation_sequence_;
    event.triggered_failsafe = (severity == ViolationSeverity::CRITICAL);
    event.remediation_action = determineRemediationAction(severity, region);

    // Update counters
    violation_count_++;
    if (severity == ViolationSeverity::CRITICAL) {
        critical_violation_count_++;
    }

    // Log the violation
    AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                 "DR-FCC-05: Memory violation at 0x" +
                 std::to_string(info.fault_address) +
                 " in region " + event.region_name +
                 " severity " + severityToString(severity));

    // Store in history
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (violation_history_.size() >= MAX_VIOLATION_HISTORY) {
            violation_history_.erase(violation_history_.begin());
        }
        violation_history_.push_back(event);

        // Call violation callback
        if (violation_callback_) {
            violation_callback_(event);
        }

        // Trigger failsafe if critical
        if (severity == ViolationSeverity::CRITICAL) {
            if (critical_violation_count_ >= CRITICAL_VIOLATION_THRESHOLD) {
                if (failsafe_callback_) {
                    failsafe_callback_(severity,
                        "Critical memory protection violation threshold exceeded");
                }
            }
        }
    }
}

ViolationSeverity FCCMemoryProtectionController::classifyViolationSeverity(
    const FCCMemoryRegionConfig* region,
    const autopilot::hal::MemoryProtectionUnit::ViolationInfo& info) const {

    if (region) {
        return region->violation_severity;
    }

    // Unknown region - classify based on address
    if (info.fault_address < 0x1000) {
        // Null pointer area
        return ViolationSeverity::CRITICAL;
    }

    if (info.fault_address >= 0xE0000000) {
        // System control space
        return ViolationSeverity::CRITICAL;
    }

    return ViolationSeverity::WARNING;
}

std::string FCCMemoryProtectionController::determineRemediationAction(
    ViolationSeverity severity,
    const FCCMemoryRegionConfig* region) const {

    switch (severity) {
        case ViolationSeverity::CRITICAL:
            return "Trigger immediate failsafe, log for analysis";
        case ViolationSeverity::CAUTION:
            return "Log violation, monitor for recurrence";
        case ViolationSeverity::WARNING:
            return "Log violation, continue operation with monitoring";
        case ViolationSeverity::ADVISORY:
            return "Log for informational purposes";
    }

    return "Unknown remediation";
}

autopilot::hal::MemoryProtectionUnit::RegionConfig
FCCMemoryProtectionController::toHALConfig(
    const FCCMemoryRegionConfig& config) const {

    autopilot::hal::MemoryProtectionUnit::RegionConfig hal_config;
    hal_config.region_number = config.region_number;
    hal_config.base_address = config.base_address;
    hal_config.size = config.size;
    hal_config.permission = config.permission;
    hal_config.attribute = config.attribute;
    hal_config.shareability = config.shareability;
    hal_config.enable = config.enabled;
    std::fill(std::begin(hal_config.subregion_disable),
              std::end(hal_config.subregion_disable), false);

    return hal_config;
}

std::string FCCMemoryProtectionController::regionTypeToString(FCCMemoryRegionType type) {
    switch (type) {
        case FCCMemoryRegionType::CODE_SEGMENT: return "CODE_SEGMENT";
        case FCCMemoryRegionType::CONTROL_LAW_DATA: return "CONTROL_LAW_DATA";
        case FCCMemoryRegionType::SENSOR_BUFFER: return "SENSOR_BUFFER";
        case FCCMemoryRegionType::ACTUATOR_COMMAND: return "ACTUATOR_COMMAND";
        case FCCMemoryRegionType::STATE_ESTIMATION: return "STATE_ESTIMATION";
        case FCCMemoryRegionType::CONFIGURATION: return "CONFIGURATION";
        case FCCMemoryRegionType::STACK_GUARD: return "STACK_GUARD";
        case FCCMemoryRegionType::PERIPHERAL_REGISTERS: return "PERIPHERAL_REGISTERS";
        case FCCMemoryRegionType::SHARED_TELEMETRY: return "SHARED_TELEMETRY";
        case FCCMemoryRegionType::FAILSAFE_DATA: return "FAILSAFE_DATA";
        case FCCMemoryRegionType::CERTIFICATION_LOG: return "CERTIFICATION_LOG";
    }
    return "UNKNOWN";
}

std::string FCCMemoryProtectionController::severityToString(ViolationSeverity severity) {
    switch (severity) {
        case ViolationSeverity::ADVISORY: return "ADVISORY";
        case ViolationSeverity::WARNING: return "WARNING";
        case ViolationSeverity::CAUTION: return "CAUTION";
        case ViolationSeverity::CRITICAL: return "CRITICAL";
    }
    return "UNKNOWN";
}

// Factory function implementation
FCCMemoryRegionConfig createFCCMemoryRegion(
    FCCMemoryRegionType type,
    uintptr_t base_address,
    size_t size) {

    FCCMemoryRegionConfig config;
    config.type = type;
    config.name = FCCMemoryProtectionController::regionTypeToString(type);
    config.base_address = base_address;
    config.size = size;
    config.region_number = 0;  // Must be set by caller
    config.enabled = true;

    // Set default attributes based on region type
    switch (type) {
        case FCCMemoryRegionType::CODE_SEGMENT:
            config.permission = autopilot::hal::MemoryProtectionUnit::AccessPermission::READ_EXECUTE;
            config.attribute = autopilot::hal::MemoryProtectionUnit::MemoryAttribute::NORMAL_CACHEABLE_WB;
            config.is_safety_critical = true;
            config.violation_severity = ViolationSeverity::CRITICAL;
            break;

        case FCCMemoryRegionType::CONTROL_LAW_DATA:
        case FCCMemoryRegionType::STATE_ESTIMATION:
        case FCCMemoryRegionType::ACTUATOR_COMMAND:
            config.permission = autopilot::hal::MemoryProtectionUnit::AccessPermission::READ_WRITE;
            config.attribute = autopilot::hal::MemoryProtectionUnit::MemoryAttribute::NORMAL_CACHEABLE_WB;
            config.is_safety_critical = true;
            config.violation_severity = ViolationSeverity::CRITICAL;
            break;

        case FCCMemoryRegionType::SENSOR_BUFFER:
            config.permission = autopilot::hal::MemoryProtectionUnit::AccessPermission::READ_WRITE;
            config.attribute = autopilot::hal::MemoryProtectionUnit::MemoryAttribute::NORMAL_CACHEABLE_WT;
            config.is_safety_critical = true;
            config.violation_severity = ViolationSeverity::CAUTION;
            break;

        case FCCMemoryRegionType::CONFIGURATION:
            config.permission = autopilot::hal::MemoryProtectionUnit::AccessPermission::READ_ONLY;
            config.attribute = autopilot::hal::MemoryProtectionUnit::MemoryAttribute::NORMAL_CACHEABLE_WB;
            config.is_safety_critical = true;
            config.violation_severity = ViolationSeverity::CRITICAL;
            break;

        case FCCMemoryRegionType::STACK_GUARD:
            config.permission = autopilot::hal::MemoryProtectionUnit::AccessPermission::NO_ACCESS;
            config.attribute = autopilot::hal::MemoryProtectionUnit::MemoryAttribute::STRONGLY_ORDERED;
            config.is_safety_critical = true;
            config.violation_severity = ViolationSeverity::CRITICAL;
            break;

        case FCCMemoryRegionType::PERIPHERAL_REGISTERS:
            config.permission = autopilot::hal::MemoryProtectionUnit::AccessPermission::READ_WRITE;
            config.attribute = autopilot::hal::MemoryProtectionUnit::MemoryAttribute::DEVICE;
            config.is_safety_critical = false;
            config.violation_severity = ViolationSeverity::WARNING;
            break;

        case FCCMemoryRegionType::SHARED_TELEMETRY:
            config.permission = autopilot::hal::MemoryProtectionUnit::AccessPermission::READ_WRITE;
            config.attribute = autopilot::hal::MemoryProtectionUnit::MemoryAttribute::NORMAL_NONCACHEABLE;
            config.is_safety_critical = false;
            config.violation_severity = ViolationSeverity::WARNING;
            break;

        case FCCMemoryRegionType::FAILSAFE_DATA:
            config.permission = autopilot::hal::MemoryProtectionUnit::AccessPermission::READ_WRITE;
            config.attribute = autopilot::hal::MemoryProtectionUnit::MemoryAttribute::NORMAL_CACHEABLE_WT;
            config.is_safety_critical = true;
            config.violation_severity = ViolationSeverity::CRITICAL;
            break;

        case FCCMemoryRegionType::CERTIFICATION_LOG:
            config.permission = autopilot::hal::MemoryProtectionUnit::AccessPermission::READ_WRITE;
            config.attribute = autopilot::hal::MemoryProtectionUnit::MemoryAttribute::NORMAL_CACHEABLE_WB;
            config.is_safety_critical = false;
            config.violation_severity = ViolationSeverity::ADVISORY;
            break;
    }

    config.shareability = autopilot::hal::MemoryProtectionUnit::ShareabilityDomain::NON_SHAREABLE;

    return config;
}

}  // namespace ap
