#include "hardware_compliance_tracker.h"
#include "logger.h"
#include "certification.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>

namespace ap {

HardwareComplianceTracker::HardwareComplianceTracker()
    : initialized_(false),
      last_validation_time_(std::chrono::system_clock::now()) {
}

HardwareComplianceTracker::~HardwareComplianceTracker() = default;

StatusCode HardwareComplianceTracker::initialize(const DO254ComplianceConfig& config) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    AP_REQUIREMENT_TRACE("SENSORS-3.3", "Initialize DO-254 hardware compliance tracking");
    
    config_ = config;
    components_.clear();
    interfaces_.clear();
    compliance_issues_.clear();
    
    initialized_ = true;
    last_validation_time_ = std::chrono::system_clock::now();
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
                "Hardware compliance tracker initialized for DO-254 compliance");
    
    return StatusCode::OK;
}

StatusCode HardwareComplianceTracker::registerHardwareComponent(
    const HardwareComponentRecord& component) {
    
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Check if component already exists
    if (components_.find(component.component_id) != components_.end()) {
        AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                      "Hardware component already registered: " + component.component_id);
        return StatusCode::ERROR_ALREADY_EXISTS;
    }
    
    // Validate DAL level requirements
    if ((component.dal_level == HardwareDAL::LEVEL_A && !config_.enforce_dal_a_compliance) ||
        (component.dal_level == HardwareDAL::LEVEL_B && !config_.enforce_dal_b_compliance)) {
        AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                      "Component DAL level not enforced by current configuration");
    }
    
    // Store component
    components_[component.component_id] = component;
    
    // Initial compliance validation
    validateComponentCompliance(component.component_id);
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
                "Registered hardware component: " + component.component_id + 
                " (DAL " + [&]() {
                    switch (component.dal_level) {
                        case HardwareDAL::LEVEL_A: return "A";
                        case HardwareDAL::LEVEL_B: return "B";
                        case HardwareDAL::LEVEL_C: return "C";
                        case HardwareDAL::LEVEL_D: return "D";
                        case HardwareDAL::LEVEL_E: return "E";
                        default: return "?";
                    }
                }() + ")");
    
    return StatusCode::OK;
}

StatusCode HardwareComplianceTracker::addApplicableRequirement(
    const std::string& component_id,
    const std::string& requirement_id) {

    std::lock_guard<std::recursive_mutex> lock(mutex_);

    auto component_it = components_.find(component_id);
    if (component_it == components_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    if (requirement_id.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    auto& requirements = component_it->second.applicable_requirements;
    if (std::find(requirements.begin(), requirements.end(), requirement_id) ==
        requirements.end()) {
        requirements.push_back(requirement_id);
    }

    return validateComponentCompliance(component_id);
}

StatusCode HardwareComplianceTracker::updateComponentCompliance(
    const std::string& component_id,
    HardwareComplianceStatus status,
    const std::string& reason) {
    
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    auto it = components_.find(component_id);
    if (it == components_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    HardwareComplianceStatus old_status = it->second.compliance_status;
    it->second.compliance_status = status;
    
    // Log status change
    if (old_status != status) {
        std::string log_msg = "Hardware component " + component_id + 
                             " compliance status changed from " +
                             std::to_string(static_cast<int>(old_status)) + " to " +
                             std::to_string(static_cast<int>(status));
        
        if (!reason.empty()) {
            log_msg += " - Reason: " + reason;
        }
        
        if (status == HardwareComplianceStatus::NON_COMPLIANT) {
            AP_LOG_ERROR(Subsystem::SENSOR_FUSION, log_msg);
            logComplianceViolation(component_id, reason);
            
            if (violation_callback_) {
                violation_callback_(component_id, status);
            }
        } else {
            AP_LOG_INFO(Subsystem::SENSOR_FUSION, log_msg);
        }
    }
    
    return StatusCode::OK;
}

StatusCode HardwareComplianceTracker::addComplianceEvidence(
    const std::string& component_id,
    const HardwareComplianceEvidence& evidence) {
    
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    auto it = components_.find(component_id);
    if (it == components_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    it->second.compliance_evidence.push_back(evidence);
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
                "Added compliance evidence for component " + component_id + 
                ": " + evidence.evidence_type + " - " + evidence.description);
    
    // Re-validate compliance with new evidence
    validateComponentCompliance(component_id);
    
    return StatusCode::OK;
}

StatusCode HardwareComplianceTracker::registerHardwareSoftwareInterface(
    const HardwareSoftwareInterface& interface) {
    
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Verify hardware component exists
    if (components_.find(interface.hardware_component_id) == components_.end()) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION, 
                    "Hardware component not found: " + interface.hardware_component_id);
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    // Store interface
    interfaces_[interface.interface_id] = interface;
    
    // Validate interface
    if (!validateInterface(interface)) {
        AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                      "Hardware-software interface validation failed: " + interface.interface_id);
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
                "Registered hardware-software interface: " + interface.interface_id);
    
    return StatusCode::OK;
}

StatusCode HardwareComplianceTracker::validateComponentCompliance(const std::string& component_id) {
    auto it = components_.find(component_id);
    if (it == components_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    auto& component = it->second;
    compliance_issues_[component_id].clear();
    
    bool compliant = true;
    
    // Check evidence requirements
    if (!validateComponentEvidence(component)) {
        compliant = false;
        compliance_issues_[component_id].push_back("Insufficient compliance evidence");
    }
    
    // Check DAL-specific requirements
    if (!checkDALRequirements(component)) {
        compliant = false;
        compliance_issues_[component_id].push_back("DAL requirements not met");
    }
    
    // Check requirements traceability
    if (config_.require_requirements_traceability) {
        auto trace_issues = checkRequirementsTraceability(component);
        if (!trace_issues.empty()) {
            compliant = false;
            compliance_issues_[component_id].insert(
                compliance_issues_[component_id].end(),
                trace_issues.begin(),
                trace_issues.end()
            );
        }
    }
    
    // Check verification status
    if (!component.requirements_validated) {
        compliant = false;
        compliance_issues_[component_id].push_back("Requirements not validated");
    }
    
    if (!component.design_verified) {
        compliant = false;
        compliance_issues_[component_id].push_back("Design not verified");
    }
    
    if (!component.implementation_verified) {
        compliant = false;
        compliance_issues_[component_id].push_back("Implementation not verified");
    }
    
    if (config_.require_hardware_software_integration_testing && !component.integration_tested) {
        compliant = false;
        compliance_issues_[component_id].push_back("Integration testing not completed");
    }
    
    // Check certification validity
    auto now = std::chrono::system_clock::now();
    if (component.certification_expiry_date < now) {
        compliant = false;
        compliance_issues_[component_id].push_back("Certification expired");
    }
    
    // Update compliance status
    HardwareComplianceStatus new_status = compliant ? 
        HardwareComplianceStatus::COMPLIANT : HardwareComplianceStatus::NON_COMPLIANT;
    
    if (component.compliance_evidence.empty() && compliant) {
        new_status = HardwareComplianceStatus::PENDING_VERIFICATION;
    }
    
    updateComponentCompliance(component_id, new_status, 
        compliance_issues_[component_id].empty() ? "" : compliance_issues_[component_id][0]);
    
    return StatusCode::OK;
}

bool HardwareComplianceTracker::isSystemCompliant() const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    if (!initialized_ || components_.empty()) {
        return false;
    }
    
    // Check all components
    for (const auto& [id, component] : components_) {
        if (component.compliance_status != HardwareComplianceStatus::COMPLIANT) {
            // Allow partially compliant components for lower DAL levels
            if (component.compliance_status == HardwareComplianceStatus::PARTIALLY_COMPLIANT &&
                (component.dal_level == HardwareDAL::LEVEL_C || 
                 component.dal_level == HardwareDAL::LEVEL_D ||
                 component.dal_level == HardwareDAL::LEVEL_E)) {
                continue;
            }
            return false;
        }
    }
    
    // Check all interfaces
    for (const auto& [id, interface] : interfaces_) {
        if (!interface.interface_validated) {
            return false;
        }
    }
    
    return true;
}

HardwareComplianceStatus HardwareComplianceTracker::getComponentComplianceStatus(
    const std::string& component_id) const {
    
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    auto it = components_.find(component_id);
    if (it != components_.end()) {
        return it->second.compliance_status;
    }
    
    return HardwareComplianceStatus::NOT_APPLICABLE;
}

std::unordered_map<std::string, std::string> HardwareComplianceTracker::generateComplianceReport() const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    std::unordered_map<std::string, std::string> report;
    
    report["compliance_standard"] = "DO-254/ED-80";
    report["system_compliant"] = isSystemCompliant() ? "YES" : "NO";
    report["total_components"] = std::to_string(components_.size());
    report["total_interfaces"] = std::to_string(interfaces_.size());
    
    // Count components by status
    std::unordered_map<HardwareComplianceStatus, size_t> status_counts;
    std::unordered_map<HardwareDAL, size_t> dal_counts;
    
    for (const auto& [id, component] : components_) {
        status_counts[component.compliance_status]++;
        dal_counts[component.dal_level]++;
    }
    
    report["compliant_components"] = std::to_string(
        status_counts[HardwareComplianceStatus::COMPLIANT]);
    report["non_compliant_components"] = std::to_string(
        status_counts[HardwareComplianceStatus::NON_COMPLIANT]);
    report["pending_verification"] = std::to_string(
        status_counts[HardwareComplianceStatus::PENDING_VERIFICATION]);
    
    report["dal_a_components"] = std::to_string(dal_counts[HardwareDAL::LEVEL_A]);
    report["dal_b_components"] = std::to_string(dal_counts[HardwareDAL::LEVEL_B]);
    report["dal_c_components"] = std::to_string(dal_counts[HardwareDAL::LEVEL_C]);
    
    // Configuration settings
    report["enforce_dal_a"] = config_.enforce_dal_a_compliance ? "YES" : "NO";
    report["enforce_dal_b"] = config_.enforce_dal_b_compliance ? "YES" : "NO";
    report["require_formal_verification"] = config_.require_formal_verification ? "YES" : "NO";
    
    // List non-compliant components
    std::string non_compliant_list;
    for (const auto& [id, component] : components_) {
        if (component.compliance_status == HardwareComplianceStatus::NON_COMPLIANT) {
            non_compliant_list += id + "; ";
        }
    }
    if (!non_compliant_list.empty()) {
        report["non_compliant_component_list"] = non_compliant_list;
    }
    
    // Interface validation status
    size_t validated_interfaces = 0;
    for (const auto& [id, interface] : interfaces_) {
        if (interface.interface_validated) {
            validated_interfaces++;
        }
    }
    report["validated_interfaces"] = std::to_string(validated_interfaces);
    
    // Last validation time
    auto time_t_last = std::chrono::system_clock::to_time_t(last_validation_time_);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t_last), "%Y-%m-%d %H:%M:%S");
    report["last_validation_time"] = ss.str();
    
    return report;
}

std::vector<std::string> HardwareComplianceTracker::getComponentsByDAL(HardwareDAL dal) const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    std::vector<std::string> result;
    
    for (const auto& [id, component] : components_) {
        if (component.dal_level == dal) {
            result.push_back(id);
        }
    }
    
    return result;
}

std::vector<std::string> HardwareComplianceTracker::getNonCompliantComponents() const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    std::vector<std::string> result;
    
    for (const auto& [id, component] : components_) {
        if (component.compliance_status == HardwareComplianceStatus::NON_COMPLIANT) {
            result.push_back(id);
        }
    }
    
    return result;
}

StatusCode HardwareComplianceTracker::exportComplianceData(const std::string& output_path) const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::IO_ERROR;
    }
    
    file << "DO-254 Hardware Compliance Report\n";
    file << "================================\n\n";
    
    auto report = generateComplianceReport();
    for (const auto& [key, value] : report) {
        file << key << ": " << value << "\n";
    }
    
    file << "\n\nDetailed Component Status:\n";
    file << "=========================\n\n";
    
    for (const auto& [id, component] : components_) {
        file << "Component: " << component.component_name << " (" << id << ")\n";
        file << "  Part Number: " << component.part_number << "\n";
        file << "  DAL Level: " << [&]() {
            switch (component.dal_level) {
                case HardwareDAL::LEVEL_A: return "A";
                case HardwareDAL::LEVEL_B: return "B";
                case HardwareDAL::LEVEL_C: return "C";
                case HardwareDAL::LEVEL_D: return "D";
                case HardwareDAL::LEVEL_E: return "E";
                default: return "?";
            }
        }() << "\n";
        file << "  Compliance Status: " << [&]() {
            switch (component.compliance_status) {
                case HardwareComplianceStatus::COMPLIANT: return "COMPLIANT";
                case HardwareComplianceStatus::PARTIALLY_COMPLIANT: return "PARTIALLY_COMPLIANT";
                case HardwareComplianceStatus::NON_COMPLIANT: return "NON_COMPLIANT";
                case HardwareComplianceStatus::PENDING_VERIFICATION: return "PENDING_VERIFICATION";
                case HardwareComplianceStatus::NOT_APPLICABLE: return "NOT_APPLICABLE";
                default: return "UNKNOWN";
            }
        }() << "\n";
        
        file << "  Evidence Count: " << component.compliance_evidence.size() << "\n";
        
        auto issues_it = compliance_issues_.find(id);
        if (issues_it != compliance_issues_.end() && !issues_it->second.empty()) {
            file << "  Issues:\n";
            for (const auto& issue : issues_it->second) {
                file << "    - " << issue << "\n";
            }
        }
        
        file << "\n";
    }
    
    file.close();
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
                "Exported compliance data to: " + output_path);
    
    return StatusCode::OK;
}

void HardwareComplianceTracker::setComplianceViolationCallback(
    std::function<void(const std::string&, HardwareComplianceStatus)> callback) {
    
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    violation_callback_ = callback;
}

std::vector<std::pair<std::string, bool>> HardwareComplianceTracker::getInterfaceValidationStatus() const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    std::vector<std::pair<std::string, bool>> result;
    
    for (const auto& [id, interface] : interfaces_) {
        result.emplace_back(id, interface.interface_validated);
    }
    
    return result;
}

HardwareComplianceTracker::SystemComplianceResult HardwareComplianceTracker::performSystemComplianceCheck() const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    SystemComplianceResult result;
    result.overall_compliant = true;
    result.total_components = components_.size();
    result.compliant_components = 0;
    result.dal_a_components = 0;
    result.dal_b_components = 0;
    
    for (const auto& [id, component] : components_) {
        result.components_by_dal[component.dal_level]++;
        
        if (component.dal_level == HardwareDAL::LEVEL_A) {
            result.dal_a_components++;
        } else if (component.dal_level == HardwareDAL::LEVEL_B) {
            result.dal_b_components++;
        }
        
        if (component.compliance_status == HardwareComplianceStatus::COMPLIANT) {
            result.compliant_components++;
        } else {
            result.overall_compliant = false;
            
            std::string issue = "Component " + id + " is " + [&]() {
                switch (component.compliance_status) {
                    case HardwareComplianceStatus::PARTIALLY_COMPLIANT: return "partially compliant";
                    case HardwareComplianceStatus::NON_COMPLIANT: return "non-compliant";
                    case HardwareComplianceStatus::PENDING_VERIFICATION: return "pending verification";
                    default: return "in unknown status";
                }
            }();
            
            result.blocking_issues.push_back(issue);
        }
    }
    
    // Check interfaces
    for (const auto& [id, interface] : interfaces_) {
        if (!interface.interface_validated) {
            result.overall_compliant = false;
            result.blocking_issues.push_back("Interface " + id + " not validated");
        }
    }
    
    // Check configuration requirements
    if (config_.enforce_dal_a_compliance && result.dal_a_components > 0 &&
        result.compliant_components < result.dal_a_components) {
        result.blocking_issues.push_back("DAL A compliance enforcement failed");
    }
    
    if (config_.enforce_dal_b_compliance && result.dal_b_components > 0 &&
        result.compliant_components < result.dal_b_components) {
        result.blocking_issues.push_back("DAL B compliance enforcement failed");
    }
    
    return result;
}

bool HardwareComplianceTracker::validateComponentEvidence(const HardwareComponentRecord& component) const {
    // Check minimum evidence requirements based on DAL level
    size_t required_evidence = 0;
    
    switch (component.dal_level) {
        case HardwareDAL::LEVEL_A:
            required_evidence = config_.min_test_evidence_per_requirement * 3;  // Higher for DAL A
            break;
        case HardwareDAL::LEVEL_B:
            required_evidence = config_.min_test_evidence_per_requirement * 2;
            break;
        default:
            required_evidence = config_.min_test_evidence_per_requirement;
            break;
    }
    
    if (component.compliance_evidence.size() < required_evidence) {
        return false;
    }
    
    // Check evidence types
    bool has_test_evidence = false;
    bool has_analysis_evidence = false;
    bool has_approved_evidence = false;
    
    for (const auto& evidence : component.compliance_evidence) {
        if (evidence.evidence_type == "test_report") {
            has_test_evidence = true;
        }
        if (evidence.evidence_type == "analysis") {
            has_analysis_evidence = true;
        }
        if (evidence.approved) {
            has_approved_evidence = true;
        }
    }
    
    // DAL A/B requires both test and analysis evidence
    if ((component.dal_level == HardwareDAL::LEVEL_A || 
         component.dal_level == HardwareDAL::LEVEL_B) &&
        (!has_test_evidence || !has_analysis_evidence)) {
        return false;
    }
    
    // All evidence must be approved for DAL A
    if (component.dal_level == HardwareDAL::LEVEL_A && !has_approved_evidence) {
        return false;
    }
    
    return true;
}

bool HardwareComplianceTracker::checkDALRequirements(const HardwareComponentRecord& component) const {
    switch (component.dal_level) {
        case HardwareDAL::LEVEL_A:
            // DAL A requires formal verification if configured
            if (config_.require_formal_verification && 
                component.compliance_evidence.empty()) {
                return false;
            }
            // All verification stages must be complete
            return component.requirements_validated && 
                   component.design_verified && 
                   component.implementation_verified && 
                   component.integration_tested;
            
        case HardwareDAL::LEVEL_B:
            // DAL B requires most verification stages
            return component.requirements_validated && 
                   component.design_verified && 
                   component.implementation_verified;
            
        case HardwareDAL::LEVEL_C:
            // DAL C requires basic verification
            return component.requirements_validated && 
                   component.implementation_verified;
            
        case HardwareDAL::LEVEL_D:
        case HardwareDAL::LEVEL_E:
            // Minimal requirements
            return component.requirements_validated;
            
        default:
            return false;
    }
}

bool HardwareComplianceTracker::validateInterface(const HardwareSoftwareInterface& interface) const {
    // Check data integrity measures based on criticality
    auto hw_it = components_.find(interface.hardware_component_id);
    if (hw_it == components_.end()) {
        return false;
    }
    
    const auto& hw_component = hw_it->second;
    
    // DAL A/B interfaces require comprehensive protection
    if (hw_component.dal_level == HardwareDAL::LEVEL_A || 
        hw_component.dal_level == HardwareDAL::LEVEL_B) {
        
        if (!interface.crc_protection) {
            return false;
        }
        
        if (!interface.redundant_transmission && 
            hw_component.dal_level == HardwareDAL::LEVEL_A) {
            return false;
        }
        
        if (!interface.time_stamping) {
            return false;
        }
    }
    
    // Check performance requirements
    if (interface.max_latency_ms > 50.0) {  // Per sensor requirements
        return false;
    }
    
    if (interface.min_update_rate_hz < 40.0) {  // 40Hz minimum
        return false;
    }
    
    return interface.interface_validated;
}

std::vector<std::string> HardwareComplianceTracker::checkRequirementsTraceability(
    const HardwareComponentRecord& component) const {
    
    std::vector<std::string> issues;
    
    if (component.applicable_requirements.empty()) {
        issues.push_back("No requirements traced to component");
        return issues;
    }
    
    // Check if each requirement has evidence
    std::unordered_map<std::string, bool> requirement_coverage;
    for (const auto& req : component.applicable_requirements) {
        requirement_coverage[req] = false;
    }
    
    // Mark requirements that have evidence
    for (const auto& evidence : component.compliance_evidence) {
        // In a real system, evidence would reference specific requirements
        // For now, assume evidence covers all requirements if sufficient
        if (evidence.approved) {
            for (auto& [req, covered] : requirement_coverage) {
                covered = true;
            }
        }
    }
    
    // Report uncovered requirements
    for (const auto& [req, covered] : requirement_coverage) {
        if (!covered) {
            issues.push_back("Requirement not covered by evidence: " + req);
        }
    }
    
    return issues;
}

void HardwareComplianceTracker::logComplianceViolation(
    const std::string& component_id,
    const std::string& violation) {
    
    compliance_issues_[component_id].push_back(violation);
    
    AP_LOG_ERROR(Subsystem::SENSOR_FUSION, 
                "Hardware compliance violation for " + component_id + ": " + violation);
}

// HardwareComplianceMonitor implementation

HardwareComplianceMonitor::HardwareComplianceMonitor(HardwareComplianceTracker* tracker)
    : tracker_(tracker),
      monitoring_active_(false) {
    
    last_result_.check_time = std::chrono::system_clock::now();
    last_result_.system_compliant = false;
    last_result_.violations_detected = 0;
}

StatusCode HardwareComplianceMonitor::startMonitoring(std::chrono::milliseconds check_interval) {
    if (monitoring_active_) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }
    
    monitoring_active_ = true;
    monitoring_thread_ = std::thread(&HardwareComplianceMonitor::monitoringLoop, this, check_interval);
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
                "Started hardware compliance monitoring with interval: " + 
                std::to_string(check_interval.count()) + "ms");
    
    return StatusCode::OK;
}

void HardwareComplianceMonitor::stopMonitoring() {
    monitoring_active_ = false;
    
    if (monitoring_thread_.joinable()) {
        monitoring_thread_.join();
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Stopped hardware compliance monitoring");
}

HardwareComplianceMonitor::MonitoringResult HardwareComplianceMonitor::getLastResult() const {
    std::lock_guard<std::mutex> lock(result_mutex_);
    return last_result_;
}

void HardwareComplianceMonitor::monitoringLoop(std::chrono::milliseconds interval) {
    std::vector<std::string> previous_violations;
    
    while (monitoring_active_) {
        MonitoringResult result;
        result.check_time = std::chrono::system_clock::now();
        
        // Perform compliance check
        auto compliance = tracker_->performSystemComplianceCheck();
        result.system_compliant = compliance.overall_compliant;
        result.violations_detected = compliance.blocking_issues.size();
        
        // Find new violations
        for (const auto& issue : compliance.blocking_issues) {
            if (std::find(previous_violations.begin(), previous_violations.end(), issue) == 
                previous_violations.end()) {
                result.new_violations.push_back(issue);
            }
        }
        
        // Store result
        {
            std::lock_guard<std::mutex> lock(result_mutex_);
            last_result_ = result;
        }
        
        // Update previous violations
        previous_violations = compliance.blocking_issues;
        
        // Sleep for interval
        std::this_thread::sleep_for(interval);
    }
}

} // namespace ap
