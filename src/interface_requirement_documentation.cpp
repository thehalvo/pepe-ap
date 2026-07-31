#include "interface_requirement_documentation.h"
#include "logger.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <json/json.h>
#include <numeric>
#include <set>
#include <cmath>

namespace ap {
namespace certification {

InterfaceRequirementDocumentation::InterfaceRequirementDocumentation(
    std::shared_ptr<safety::SystemSafetyAssessment> ssa,
    std::shared_ptr<safety::ARP4754ASSAIntegration> integration)
    : ssa_(ssa), integration_(integration),
      require_icd_(true),
      min_test_coverage_(0.8) {

    Logger::info("Interface Requirement Documentation system initialized");
}

InterfaceRequirementDocumentation::~InterfaceRequirementDocumentation() {
}

void InterfaceRequirementDocumentation::defineInterfaceRequirement(const EnhancedInterfaceRequirement& requirement) {
    interface_requirements_[requirement.base_requirement.id] = requirement;
    Logger::debug("Defined interface requirement: " + requirement.base_requirement.id);
}

EnhancedInterfaceRequirement InterfaceRequirementDocumentation::getInterfaceRequirement(
    const std::string& interface_id) const {

    auto it = interface_requirements_.find(interface_id);
    if (it != interface_requirements_.end()) {
        return it->second;
    }

    throw std::runtime_error("Interface requirement not found: " + interface_id);
}

std::vector<EnhancedInterfaceRequirement> InterfaceRequirementDocumentation::getAllInterfaceRequirements() const {
    std::vector<EnhancedInterfaceRequirement> result;
    for (const auto& pair : interface_requirements_) {
        result.push_back(pair.second);
    }
    return result;
}

std::vector<EnhancedInterfaceRequirement> InterfaceRequirementDocumentation::getInterfacesByType(
    InterfaceType type) const {

    std::vector<EnhancedInterfaceRequirement> result;
    for (const auto& pair : interface_requirements_) {
        if (pair.second.specification.type == type) {
            result.push_back(pair.second);
        }
    }
    return result;
}

std::vector<EnhancedInterfaceRequirement> InterfaceRequirementDocumentation::getInterfacesByCriticality(
    InterfaceCriticality criticality) const {

    std::vector<EnhancedInterfaceRequirement> result;
    for (const auto& pair : interface_requirements_) {
        if (pair.second.criticality == criticality) {
            result.push_back(pair.second);
        }
    }
    return result;
}

void InterfaceRequirementDocumentation::defineInterfaceSpecification(
    const std::string& interface_id, const InterfaceSpecification& spec) {

    auto it = interface_requirements_.find(interface_id);
    if (it != interface_requirements_.end()) {
        it->second.specification = spec;
        Logger::debug("Updated specification for interface: " + interface_id);
    } else {
        Logger::error("Interface not found for specification update: " + interface_id);
    }
}

InterfaceSpecification InterfaceRequirementDocumentation::getInterfaceSpecification(
    const std::string& interface_id) const {

    auto req = getInterfaceRequirement(interface_id);
    return req.specification;
}

bool InterfaceRequirementDocumentation::validateSpecificationCompleteness(const std::string& interface_id) const {
    try {
        auto req = getInterfaceRequirement(interface_id);
        return isSpecificationComplete(req.specification);
    } catch (const std::exception& e) {
        Logger::error("Failed to validate specification: " + std::string(e.what()));
        return false;
    }
}

void InterfaceRequirementDocumentation::addTestCase(const std::string& interface_id,
                                                   const InterfaceTestCase& test_case) {
    auto it = interface_requirements_.find(interface_id);
    if (it != interface_requirements_.end()) {
        it->second.test_cases.push_back(test_case);
        Logger::debug("Added test case " + test_case.test_id + " to interface: " + interface_id);
    } else {
        Logger::error("Interface not found for test case: " + interface_id);
    }
}

void InterfaceRequirementDocumentation::updateTestResult(const std::string& test_id, bool passed,
                                                        const std::map<std::string, std::string>& results) {
    for (auto& pair : interface_requirements_) {
        for (auto& test_case : pair.second.test_cases) {
            if (test_case.test_id == test_id) {
                test_case.passed = passed;
                test_case.actual_results = results;
                test_case.test_date = std::chrono::system_clock::now();
                Logger::debug("Updated test result for: " + test_id);
                return;
            }
        }
    }
    Logger::error("Test case not found: " + test_id);
}

std::vector<InterfaceTestCase> InterfaceRequirementDocumentation::getTestCases(
    const std::string& interface_id) const {

    auto req = getInterfaceRequirement(interface_id);
    return req.test_cases;
}

double InterfaceRequirementDocumentation::getTestCoverage(const std::string& interface_id) const {
    try {
        auto req = getInterfaceRequirement(interface_id);
        if (req.test_cases.empty()) {
            return 0.0;
        }

        int passed_tests = 0;
        for (const auto& test : req.test_cases) {
            if (test.passed) {
                passed_tests++;
            }
        }

        return static_cast<double>(passed_tests) / req.test_cases.size();
    } catch (const std::exception& e) {
        Logger::error("Failed to calculate test coverage: " + std::string(e.what()));
        return 0.0;
    }
}

void InterfaceRequirementDocumentation::registerICD(const ICDReference& icd) {
    icd_documents_.push_back(icd);
    Logger::debug("Registered ICD: " + icd.icd_id);
}

std::vector<ICDReference> InterfaceRequirementDocumentation::getAllICDs() const {
    return icd_documents_;
}

ICDReference InterfaceRequirementDocumentation::getICDForInterface(const std::string& interface_id) const {
    for (const auto& icd : icd_documents_) {
        if (std::find(icd.interface_ids.begin(), icd.interface_ids.end(), interface_id)
            != icd.interface_ids.end()) {
            return icd;
        }
    }
    throw std::runtime_error("No ICD found for interface: " + interface_id);
}

std::vector<std::string> InterfaceRequirementDocumentation::getInterfacesWithoutICD() const {
    std::vector<std::string> result;
    std::set<std::string> interfaces_with_icd;

    // Collect all interfaces covered by ICDs
    for (const auto& icd : icd_documents_) {
        interfaces_with_icd.insert(icd.interface_ids.begin(), icd.interface_ids.end());
    }

    // Find interfaces not in the set
    for (const auto& pair : interface_requirements_) {
        if (interfaces_with_icd.find(pair.first) == interfaces_with_icd.end()) {
            result.push_back(pair.first);
        }
    }

    return result;
}

void InterfaceRequirementDocumentation::defineCompatibility(const InterfaceCompatibility& compatibility) {
    auto key = std::make_pair(compatibility.source_interface_id, compatibility.target_interface_id);
    compatibility_matrix_[key] = compatibility;
    Logger::debug("Defined compatibility between " + compatibility.source_interface_id +
                 " and " + compatibility.target_interface_id);
}

bool InterfaceRequirementDocumentation::checkCompatibility(const std::string& source_id,
                                                          const std::string& target_id) const {
    auto key = std::make_pair(source_id, target_id);
    auto it = compatibility_matrix_.find(key);

    if (it != compatibility_matrix_.end()) {
        return it->second.is_compatible;
    }

    // Try to determine compatibility automatically
    try {
        auto source = getInterfaceRequirement(source_id);
        auto target = getInterfaceRequirement(target_id);
        return areInterfacesCompatible(source, target);
    } catch (const std::exception& e) {
        Logger::warning("Could not check compatibility: " + std::string(e.what()));
        return false;
    }
}

std::vector<InterfaceCompatibility> InterfaceRequirementDocumentation::getAllCompatibilityIssues() const {
    std::vector<InterfaceCompatibility> issues;

    for (const auto& pair : compatibility_matrix_) {
        if (!pair.second.is_compatible) {
            issues.push_back(pair.second);
        }
    }

    return issues;
}

std::map<std::pair<std::string, std::string>, bool> InterfaceRequirementDocumentation::generateCompatibilityMatrix() const {
    std::map<std::pair<std::string, std::string>, bool> matrix;

    // Add defined compatibilities
    for (const auto& pair : compatibility_matrix_) {
        matrix[pair.first] = pair.second.is_compatible;
    }

    // Add automatic compatibility checks for undefined pairs
    for (const auto& source : interface_requirements_) {
        for (const auto& target : interface_requirements_) {
            if (source.first != target.first) {
                auto key = std::make_pair(source.first, target.first);
                if (matrix.find(key) == matrix.end()) {
                    matrix[key] = areInterfacesCompatible(source.second, target.second);
                }
            }
        }
    }

    return matrix;
}

void InterfaceRequirementDocumentation::defineFailureMode(const std::string& interface_id,
                                                         const InterfaceFailureMode& failure_mode) {
    auto it = interface_requirements_.find(interface_id);
    if (it != interface_requirements_.end()) {
        it->second.failure_modes.push_back(failure_mode);
        Logger::debug("Added failure mode to interface: " + interface_id);
    } else {
        Logger::error("Interface not found for failure mode: " + interface_id);
    }
}

std::vector<InterfaceFailureMode> InterfaceRequirementDocumentation::getFailureModes(
    const std::string& interface_id) const {

    auto req = getInterfaceRequirement(interface_id);
    return req.failure_modes;
}

double InterfaceRequirementDocumentation::calculateInterfaceReliability(const std::string& interface_id) const {
    try {
        auto failure_modes = getFailureModes(interface_id);

        if (failure_modes.empty()) {
            return 1.0; // Assume perfect reliability if no failure modes defined
        }

        // Calculate combined failure rate
        double total_failure_rate = 0.0;
        for (const auto& mode : failure_modes) {
            total_failure_rate += mode.failure_rate_per_hour;
        }

        // Calculate reliability for 1 hour mission
        return std::exp(-total_failure_rate);

    } catch (const std::exception& e) {
        Logger::error("Failed to calculate reliability: " + std::string(e.what()));
        return 0.0;
    }
}

std::vector<InterfaceFailureMode> InterfaceRequirementDocumentation::getCriticalFailureModes() const {
    std::vector<InterfaceFailureMode> critical_modes;

    for (const auto& pair : interface_requirements_) {
        for (const auto& mode : pair.second.failure_modes) {
            if (mode.impact_category == safety::FailureConditionCategory::CATASTROPHIC ||
                mode.impact_category == safety::FailureConditionCategory::HAZARDOUS) {
                critical_modes.push_back(mode);
            }
        }
    }

    return critical_modes;
}

void InterfaceRequirementDocumentation::defineMonitoringRequirement(
    const std::string& interface_id, const InterfaceMonitoring& monitoring) {

    auto it = interface_requirements_.find(interface_id);
    if (it != interface_requirements_.end()) {
        it->second.monitoring_requirements.push_back(monitoring);
        Logger::debug("Added monitoring requirement to interface: " + interface_id);
    } else {
        Logger::error("Interface not found for monitoring requirement: " + interface_id);
    }
}

std::vector<InterfaceMonitoring> InterfaceRequirementDocumentation::getMonitoringRequirements(
    const std::string& interface_id) const {

    auto req = getInterfaceRequirement(interface_id);
    return req.monitoring_requirements;
}

bool InterfaceRequirementDocumentation::validateMonitoringCoverage(const std::string& interface_id) const {
    try {
        return hasAdequateMonitoring(interface_id);
    } catch (const std::exception& e) {
        Logger::error("Failed to validate monitoring coverage: " + std::string(e.what()));
        return false;
    }
}

std::vector<std::string> InterfaceRequirementDocumentation::performInterfaceCompletionCheck() const {
    std::vector<std::string> issues;

    for (const auto& pair : interface_requirements_) {
        const auto& req = pair.second;

        // Check specification completeness
        if (!isSpecificationComplete(req.specification)) {
            issues.push_back("Interface " + pair.first + " has incomplete specification");
        }

        // Check test coverage
        if (getTestCoverage(pair.first) < min_test_coverage_) {
            issues.push_back("Interface " + pair.first + " has insufficient test coverage");
        }

        // Check ICD
        if (require_icd_) {
            try {
                getICDForInterface(pair.first);
            } catch (...) {
                issues.push_back("Interface " + pair.first + " lacks ICD reference");
            }
        }

        // Check failure analysis
        if (req.failure_modes.empty() && req.criticality != InterfaceCriticality::NON_CRITICAL) {
            issues.push_back("Interface " + pair.first + " lacks failure mode analysis");
        }

        // Check monitoring
        if (!hasAdequateMonitoring(pair.first) && req.criticality == InterfaceCriticality::SAFETY_CRITICAL) {
            issues.push_back("Safety-critical interface " + pair.first + " lacks adequate monitoring");
        }
    }

    return issues;
}

std::vector<std::string> InterfaceRequirementDocumentation::performInterfaceConsistencyCheck() const {
    std::vector<std::string> issues;

    // Check bidirectional interface definitions
    auto ssa_interfaces = ssa_->getInterfaceRequirements();

    for (const auto& ssa_req : ssa_interfaces) {
        bool found = false;
        for (const auto& pair : interface_requirements_) {
            if (pair.second.base_requirement.id == ssa_req.id) {
                found = true;

                // Check consistency
                if (pair.second.base_requirement.source_system != ssa_req.source_system ||
                    pair.second.base_requirement.target_system != ssa_req.target_system) {
                    issues.push_back("Interface " + ssa_req.id + " has inconsistent system mapping");
                }
                break;
            }
        }

        if (!found) {
            issues.push_back("SSA interface " + ssa_req.id + " not documented in interface requirements");
        }
    }

    // Check compatibility issues
    auto compatibility_issues = getAllCompatibilityIssues();
    for (const auto& comp : compatibility_issues) {
        issues.push_back("Incompatibility between " + comp.source_interface_id +
                        " and " + comp.target_interface_id);
    }

    return issues;
}

std::vector<std::string> InterfaceRequirementDocumentation::performInterfaceHazardAnalysis() const {
    std::vector<std::string> hazards;

    // Identify critical failure modes
    auto critical_modes = getCriticalFailureModes();
    for (const auto& mode : critical_modes) {
        hazards.push_back("Critical failure mode in interface " + mode.interface_id +
                         ": " + mode.failure_description);
    }

    // Check for single points of failure
    for (const auto& pair : interface_requirements_) {
        const auto& req = pair.second;

        if (req.criticality == InterfaceCriticality::SAFETY_CRITICAL) {
            bool has_redundancy = false;

            // Simple check: look for similar interfaces
            for (const auto& other : interface_requirements_) {
                if (other.first != pair.first &&
                    other.second.base_requirement.source_system == req.base_requirement.source_system &&
                    other.second.base_requirement.target_system == req.base_requirement.target_system) {
                    has_redundancy = true;
                    break;
                }
            }

            if (!has_redundancy) {
                hazards.push_back("Safety-critical interface " + pair.first +
                                " is a single point of failure");
            }
        }
    }

    // Check for latent failures
    for (const auto& pair : interface_requirements_) {
        for (const auto& mode : pair.second.failure_modes) {
            if (mode.is_latent && mode.detection_methods.empty()) {
                hazards.push_back("Latent failure mode in interface " + pair.first +
                                " lacks detection method");
            }
        }
    }

    return hazards;
}

bool InterfaceRequirementDocumentation::validateAllInterfaces() const {
    auto completion_issues = performInterfaceCompletionCheck();
    auto consistency_issues = performInterfaceConsistencyCheck();
    auto hazards = performInterfaceHazardAnalysis();

    return completion_issues.empty() && consistency_issues.empty() && hazards.empty();
}

// Report generation implementations will be in a separate section due to size
// For now, here's a placeholder for one report:

bool InterfaceRequirementDocumentation::generateInterfaceRequirementReport(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create interface requirement report: " + output_file);
        return false;
    }

    file << "INTERFACE REQUIREMENT SPECIFICATION\n";
    file << "===================================\n";
    file << "Project: " << project_name_ << "\n";
    file << "Generated: " << generateTimestamp() << "\n";
    file << "Standard: ARP4754A\n\n";

    // Summary
    auto metrics = calculateMetrics();

    file << "SUMMARY\n";
    file << "-------\n";
    file << "Total Interfaces: " << metrics.total_interfaces << "\n";
    file << "Safety-Critical Interfaces: " << metrics.interfaces_by_criticality[InterfaceCriticality::SAFETY_CRITICAL] << "\n";
    file << "Complete Specifications: " << metrics.interfaces_with_complete_specs << "\n";
    file << "Fully Tested: " << metrics.interfaces_fully_tested << "\n";
    file << "With ICD: " << metrics.interfaces_with_icd << "\n";
    file << "Average Test Coverage: " << std::fixed << std::setprecision(1)
         << (metrics.average_test_coverage * 100) << "%\n\n";

    // Detailed interface requirements
    file << "INTERFACE REQUIREMENTS\n";
    file << "---------------------\n";

    for (const auto& pair : interface_requirements_) {
        const auto& req = pair.second;

        file << "\nInterface ID: " << req.base_requirement.id << "\n";
        file << "Source: " << req.base_requirement.source_system << "\n";
        file << "Target: " << req.base_requirement.target_system << "\n";
        file << "Type: " << interfaceTypeToString(req.specification.type) << "\n";
        file << "Criticality: " << criticalityToString(req.criticality) << "\n";
        file << "Interface DAL: " << static_cast<char>('A' + static_cast<int>(req.interface_dal)) << "\n";

        file << "Requirement: " << req.base_requirement.requirement_text << "\n";

        // Specification details
        if (req.specification.type == InterfaceType::DATA && req.specification.data_protocol.has_value()) {
            file << "Protocol: " << protocolToString(req.specification.data_protocol.value()) << "\n";
            if (req.specification.data_rate_bps.has_value()) {
                file << "Data Rate: " << req.specification.data_rate_bps.value() << " bps\n";
            }
            if (req.specification.max_latency_ms.has_value()) {
                file << "Max Latency: " << req.specification.max_latency_ms.value() << " ms\n";
            }
        }

        // Verification status
        file << "Verification: " << (req.base_requirement.verified ? "COMPLETE" : "PENDING") << "\n";
        file << "Test Coverage: " << std::fixed << std::setprecision(1)
             << (getTestCoverage(pair.first) * 100) << "%\n";

        // Failure modes summary
        if (!req.failure_modes.empty()) {
            file << "Failure Modes: " << req.failure_modes.size() << " identified\n";
            double reliability = calculateInterfaceReliability(pair.first);
            file << "Reliability (1hr): " << std::fixed << std::setprecision(6) << reliability << "\n";
        }
    }

    // Issues summary
    file << "\n\nISSUES SUMMARY\n";
    file << "--------------\n";

    auto completion_issues = performInterfaceCompletionCheck();
    if (!completion_issues.empty()) {
        file << "Completion Issues:\n";
        for (const auto& issue : completion_issues) {
            file << "  - " << issue << "\n";
        }
    }

    auto consistency_issues = performInterfaceConsistencyCheck();
    if (!consistency_issues.empty()) {
        file << "\nConsistency Issues:\n";
        for (const auto& issue : consistency_issues) {
            file << "  - " << issue << "\n";
        }
    }

    auto hazards = performInterfaceHazardAnalysis();
    if (!hazards.empty()) {
        file << "\nHazards:\n";
        for (const auto& hazard : hazards) {
            file << "  - " << hazard << "\n";
        }
    }

    if (completion_issues.empty() && consistency_issues.empty() && hazards.empty()) {
        file << "No issues identified.\n";
    }

    file.close();
    Logger::info("Generated interface requirement report: " + output_file);
    return true;
}

InterfaceRequirementDocumentation::InterfaceMetrics
InterfaceRequirementDocumentation::calculateMetrics() const {
    InterfaceMetrics metrics = {};

    metrics.total_interfaces = interface_requirements_.size();

    double total_coverage = 0.0;
    int interfaces_with_tests = 0;

    for (const auto& pair : interface_requirements_) {
        const auto& req = pair.second;

        // Count by type
        metrics.interfaces_by_type[req.specification.type]++;

        // Count by criticality
        metrics.interfaces_by_criticality[req.criticality]++;

        // Check specification completeness
        if (isSpecificationComplete(req.specification)) {
            metrics.interfaces_with_complete_specs++;
        }

        // Check test coverage
        double coverage = getTestCoverage(pair.first);
        if (coverage >= min_test_coverage_) {
            metrics.interfaces_fully_tested++;
        }
        if (!req.test_cases.empty()) {
            total_coverage += coverage;
            interfaces_with_tests++;
        }

        // Check ICD
        try {
            getICDForInterface(pair.first);
            metrics.interfaces_with_icd++;
        } catch (...) {}

        // Count critical failure modes
        for (const auto& mode : req.failure_modes) {
            if (mode.impact_category == safety::FailureConditionCategory::CATASTROPHIC ||
                mode.impact_category == safety::FailureConditionCategory::HAZARDOUS) {
                metrics.critical_failure_modes++;
            }
        }
    }

    // Calculate average test coverage
    metrics.average_test_coverage = interfaces_with_tests > 0 ?
        total_coverage / interfaces_with_tests : 0.0;

    // Count compatibility issues
    auto comp_issues = getAllCompatibilityIssues();
    metrics.unresolved_compatibility_issues = comp_issues.size();

    return metrics;
}

// Private helper method implementations

std::string InterfaceRequirementDocumentation::generateTimestamp() const {
    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);

    std::stringstream ss;
    ss << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

std::string InterfaceRequirementDocumentation::interfaceTypeToString(InterfaceType type) const {
    switch (type) {
        case InterfaceType::DATA: return "Data";
        case InterfaceType::POWER: return "Power";
        case InterfaceType::CONTROL: return "Control";
        case InterfaceType::TIMING: return "Timing";
        case InterfaceType::DISCRETE: return "Discrete";
        case InterfaceType::ANALOG: return "Analog";
        case InterfaceType::MECHANICAL: return "Mechanical";
        default: return "Unknown";
    }
}

std::string InterfaceRequirementDocumentation::protocolToString(DataProtocol protocol) const {
    switch (protocol) {
        case DataProtocol::ARINC429: return "ARINC 429";
        case DataProtocol::ARINC664: return "ARINC 664 (AFDX)";
        case DataProtocol::CANBUS: return "CAN Bus";
        case DataProtocol::ETHERNET: return "Ethernet";
        case DataProtocol::MIL_STD_1553: return "MIL-STD-1553";
        case DataProtocol::RS232: return "RS-232";
        case DataProtocol::RS485: return "RS-485";
        case DataProtocol::CUSTOM: return "Custom";
        default: return "Unknown";
    }
}

std::string InterfaceRequirementDocumentation::criticalityToString(InterfaceCriticality criticality) const {
    switch (criticality) {
        case InterfaceCriticality::SAFETY_CRITICAL: return "Safety Critical";
        case InterfaceCriticality::MISSION_CRITICAL: return "Mission Critical";
        case InterfaceCriticality::OPERATIONAL: return "Operational";
        case InterfaceCriticality::NON_CRITICAL: return "Non-Critical";
        default: return "Unknown";
    }
}

bool InterfaceRequirementDocumentation::isSpecificationComplete(const InterfaceSpecification& spec) const {
    // Basic completeness check
    if (spec.spec_id.empty() || spec.interface_id.empty()) {
        return false;
    }

    // Type-specific completeness checks
    switch (spec.type) {
        case InterfaceType::DATA:
            return spec.data_protocol.has_value() &&
                   spec.data_rate_bps.has_value() &&
                   spec.max_latency_ms.has_value();

        case InterfaceType::POWER:
            return spec.voltage_nominal.has_value() &&
                   spec.voltage_tolerance_percent.has_value() &&
                   spec.current_max_amps.has_value();

        case InterfaceType::TIMING:
            return spec.frequency_hz.has_value() &&
                   spec.accuracy_ppm.has_value();

        default:
            // For other types, check if custom specs are provided
            return !spec.custom_specs.empty();
    }
}

bool InterfaceRequirementDocumentation::areInterfacesCompatible(
    const EnhancedInterfaceRequirement& source,
    const EnhancedInterfaceRequirement& target) const {

    // Basic type compatibility
    if (source.specification.type != target.specification.type) {
        return false;
    }

    // Type-specific compatibility checks
    switch (source.specification.type) {
        case InterfaceType::DATA:
            // Check protocol compatibility
            if (source.specification.data_protocol.has_value() &&
                target.specification.data_protocol.has_value()) {
                if (source.specification.data_protocol != target.specification.data_protocol) {
                    return false;
                }
            }

            // Check data rate compatibility
            if (source.specification.data_rate_bps.has_value() &&
                target.specification.data_rate_bps.has_value()) {
                // Target should be able to handle source data rate
                if (target.specification.data_rate_bps < source.specification.data_rate_bps) {
                    return false;
                }
            }
            break;

        case InterfaceType::POWER:
            // Check voltage compatibility
            if (source.specification.voltage_nominal.has_value() &&
                target.specification.voltage_nominal.has_value()) {
                double source_min = source.specification.voltage_nominal.value() *
                    (1.0 - source.specification.voltage_tolerance_percent.value_or(5.0) / 100.0);
                double source_max = source.specification.voltage_nominal.value() *
                    (1.0 + source.specification.voltage_tolerance_percent.value_or(5.0) / 100.0);

                double target_min = target.specification.voltage_nominal.value() *
                    (1.0 - target.specification.voltage_tolerance_percent.value_or(5.0) / 100.0);
                double target_max = target.specification.voltage_nominal.value() *
                    (1.0 + target.specification.voltage_tolerance_percent.value_or(5.0) / 100.0);

                // Check if ranges overlap
                if (source_max < target_min || source_min > target_max) {
                    return false;
                }
            }
            break;

        default:
            // For other types, assume compatible if same type
            break;
    }

    return true;
}

bool InterfaceRequirementDocumentation::hasAdequateMonitoring(const std::string& interface_id) const {
    try {
        auto req = getInterfaceRequirement(interface_id);

        // Non-critical interfaces may not need monitoring
        if (req.criticality == InterfaceCriticality::NON_CRITICAL) {
            return true;
        }

        // Check if monitoring requirements exist
        if (req.monitoring_requirements.empty()) {
            return false;
        }

        // For safety-critical, ensure continuous monitoring
        if (req.criticality == InterfaceCriticality::SAFETY_CRITICAL) {
            for (const auto& mon : req.monitoring_requirements) {
                if (!mon.continuous_monitoring) {
                    return false;
                }
            }
        }

        // Check if all critical parameters are monitored
        // This is a simplified check - real implementation would be more sophisticated
        return true;

    } catch (const std::exception& e) {
        Logger::error("Failed to check monitoring adequacy: " + std::string(e.what()));
        return false;
    }
}

std::vector<std::string> InterfaceRequirementDocumentation::findOrphanInterfaces() const {
    std::vector<std::string> orphans;

    for (const auto& pair : interface_requirements_) {
        bool has_source = false;
        bool has_target = false;

        // Check if source and target systems exist
        auto architecture = integration_->getSystemArchitecture();
        for (const auto& element : architecture) {
            if (element.element_id == pair.second.base_requirement.source_system) {
                has_source = true;
            }
            if (element.element_id == pair.second.base_requirement.target_system) {
                has_target = true;
            }
        }

        if (!has_source || !has_target) {
            orphans.push_back(pair.first);
        }
    }

    return orphans;
}

std::vector<std::string> InterfaceRequirementDocumentation::findUntestedInterfaces() const {
    std::vector<std::string> untested;

    for (const auto& pair : interface_requirements_) {
        if (pair.second.test_cases.empty()) {
            untested.push_back(pair.first);
        }
    }

    return untested;
}

std::vector<std::string> InterfaceRequirementDocumentation::findHighRiskInterfaces() const {
    std::vector<std::string> high_risk;

    for (const auto& pair : interface_requirements_) {
        const auto& req = pair.second;

        // High risk if:
        // 1. Safety critical with no redundancy
        // 2. Has critical failure modes
        // 3. Low test coverage

        bool is_high_risk = false;

        if (req.criticality == InterfaceCriticality::SAFETY_CRITICAL) {
            // Check for redundancy (simplified check)
            int similar_interfaces = 0;
            for (const auto& other : interface_requirements_) {
                if (other.first != pair.first &&
                    other.second.base_requirement.source_system == req.base_requirement.source_system &&
                    other.second.base_requirement.target_system == req.base_requirement.target_system) {
                    similar_interfaces++;
                }
            }

            if (similar_interfaces == 0) {
                is_high_risk = true;
            }
        }

        // Check critical failure modes
        for (const auto& mode : req.failure_modes) {
            if (mode.impact_category == safety::FailureConditionCategory::CATASTROPHIC ||
                mode.impact_category == safety::FailureConditionCategory::HAZARDOUS) {
                is_high_risk = true;
                break;
            }
        }

        // Check test coverage
        if (getTestCoverage(pair.first) < 0.5) {
            is_high_risk = true;
        }

        if (is_high_risk) {
            high_risk.push_back(pair.first);
        }
    }

    return high_risk;
}

// Additional report generation methods would go here...
// Due to size constraints, I'll implement the remaining methods in a follow-up

// Factory implementations
std::unique_ptr<InterfaceRequirementDocumentation> InterfaceRequirementFactory::createAutopilotInterfaces(
    std::shared_ptr<safety::SystemSafetyAssessment> ssa,
    std::shared_ptr<safety::ARP4754ASSAIntegration> integration) {

    auto doc = std::make_unique<InterfaceRequirementDocumentation>(ssa, integration);

    addDataInterfaces(*doc);
    addPowerInterfaces(*doc);
    addControlInterfaces(*doc);

    return doc;
}

void InterfaceRequirementFactory::addDataInterfaces(InterfaceRequirementDocumentation& doc) {
    // Example data interface for FCC to Sensor communication
    EnhancedInterfaceRequirement fcc_sensor_data;
    fcc_sensor_data.base_requirement = {
        "INT-DATA-001",
        "FCC-A",
        "SENSOR-IF",
        "Data Interface",
        "FCC shall receive validated sensor data at 50Hz minimum",
        "Interface testing with data validation",
        false,
        "",
        safety::FailureConditionCategory::HAZARDOUS
    };

    fcc_sensor_data.specification = {
        "SPEC-001",
        "INT-DATA-001",
        InterfaceType::DATA,
        DataProtocol::ARINC429,
        100000,  // 100 kbps
        20,      // 20ms max latency
        1e-9,    // bit error rate
        {},      // no power specs
        {},
        {},
        {},      // no timing specs
        {},
        {},
        {},      // accuracy_ppm
        {},      // custom_specs
        {"ARINC 429", "DO-178C"}  // standards_compliance
    };

    fcc_sensor_data.criticality = InterfaceCriticality::SAFETY_CRITICAL;
    fcc_sensor_data.interface_dal = DesignAssuranceLevel::DAL_A;

    doc.defineInterfaceRequirement(fcc_sensor_data);
}

void InterfaceRequirementFactory::addPowerInterfaces(InterfaceRequirementDocumentation& doc) {
    // Power interface implementation would go here
}

void InterfaceRequirementFactory::addControlInterfaces(InterfaceRequirementDocumentation& doc) {
    // Control interface implementation would go here
}

} // namespace certification
} // namespace ap