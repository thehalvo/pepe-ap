#include "arp4754a_ssa_integration.h"
#include "logger.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <json/json.h>
#include <queue>
#include <set>

namespace ap {
namespace safety {

ARP4754ASSAIntegration::ARP4754ASSAIntegration(
    std::shared_ptr<SystemSafetyAssessment> ssa,
    std::shared_ptr<FHAArtifactGenerator> fha)
    : ssa_(ssa), fha_(fha), strict_mode_(true) {
    Logger::info("ARP4754A SSA Integration created");
}

ARP4754ASSAIntegration::~ARP4754ASSAIntegration() {
}

void ARP4754ASSAIntegration::defineSystemArchitectureElement(const SystemArchitectureElement& element) {
    architecture_elements_.push_back(element);

    // Update function-to-elements mapping
    for (const auto& function_id : element.implements_functions) {
        function_to_elements_map_[function_id].push_back(element.element_id);
    }

    // Update element dependencies based on interfaces
    for (const auto& interface : element.interfaces) {
        element_dependencies_[element.element_id].push_back(interface);
    }

    Logger::debug("Defined architecture element: " + element.element_id);
}

std::vector<SystemArchitectureElement> ARP4754ASSAIntegration::getSystemArchitecture() const {
    return architecture_elements_;
}

SystemArchitectureElement ARP4754ASSAIntegration::getArchitectureElement(const std::string& element_id) const {
    auto it = std::find_if(architecture_elements_.begin(), architecture_elements_.end(),
        [&element_id](const SystemArchitectureElement& elem) {
            return elem.element_id == element_id;
        });

    if (it != architecture_elements_.end()) {
        return *it;
    }

    throw std::runtime_error("Architecture element not found: " + element_id);
}

std::vector<SystemArchitectureElement> ARP4754ASSAIntegration::getElementsByFunction(const std::string& function_id) const {
    std::vector<SystemArchitectureElement> result;

    auto it = function_to_elements_map_.find(function_id);
    if (it != function_to_elements_map_.end()) {
        for (const auto& element_id : it->second) {
            try {
                result.push_back(getArchitectureElement(element_id));
            } catch (const std::exception& e) {
                Logger::warning("Element not found during function lookup: " + element_id);
            }
        }
    }

    return result;
}

std::vector<SystemArchitectureElement> ARP4754ASSAIntegration::getElementsByDAL(certification::DesignAssuranceLevel dal) const {
    std::vector<SystemArchitectureElement> result;

    for (const auto& element : architecture_elements_) {
        if (element.allocated_dal == dal) {
            result.push_back(element);
        }
    }

    return result;
}

void ARP4754ASSAIntegration::createHazardTraceabilityLink(const HazardTraceabilityLink& link) {
    traceability_links_.push_back(link);
    Logger::debug("Created traceability link: " + link.link_id);
}

std::vector<HazardTraceabilityLink> ARP4754ASSAIntegration::getTraceabilityLinks() const {
    return traceability_links_;
}

std::vector<HazardTraceabilityLink> ARP4754ASSAIntegration::getUpstreamLinks(const std::string& item_id) const {
    std::vector<HazardTraceabilityLink> result;

    for (const auto& link : traceability_links_) {
        if (link.target_item_id == item_id) {
            result.push_back(link);
        }
    }

    return result;
}

std::vector<HazardTraceabilityLink> ARP4754ASSAIntegration::getDownstreamLinks(const std::string& item_id) const {
    std::vector<HazardTraceabilityLink> result;

    for (const auto& link : traceability_links_) {
        if (link.source_item_id == item_id) {
            result.push_back(link);
        }
    }

    return result;
}

bool ARP4754ASSAIntegration::verifyCompleteTraceability(const std::string& hazard_id) const {
    // Check if hazard has downstream links to implementation
    auto downstream = getDownstreamLinks(hazard_id);
    if (downstream.empty()) {
        return false;
    }

    // Verify each downstream path reaches an implementation element
    for (const auto& link : downstream) {
        if (link.target_artifact_type == "Implementation") {
            return true;
        }

        // Recursively check downstream
        if (verifyCompleteTraceability(link.target_item_id)) {
            return true;
        }
    }

    return false;
}

void ARP4754ASSAIntegration::integrateWithPSSA(const std::string& pssa_file_path) {
    // Implementation would parse PSSA file and create appropriate links
    Logger::info("Integrating with PSSA from: " + pssa_file_path);
}

void ARP4754ASSAIntegration::integrateWithCCA(const std::string& cca_file_path) {
    // Implementation would parse CCA file and create appropriate links
    Logger::info("Integrating with CCA from: " + cca_file_path);
}

void ARP4754ASSAIntegration::integrateWithRTM(std::shared_ptr<certification::RequirementsTraceabilityMatrix> rtm) {
    rtm_ = rtm;
    Logger::info("Integrated with Requirements Traceability Matrix");
}

std::vector<ConsistencyCheckResult> ARP4754ASSAIntegration::performConsistencyChecks() const {
    std::vector<ConsistencyCheckResult> results;

    results.push_back(checkDALAllocationConsistency());
    results.push_back(checkInterfaceConsistency());
    results.push_back(checkFailureConditionCoverage());
    results.push_back(checkFunctionAllocation());
    results.push_back(checkRedundancyImplementation());

    return results;
}

ConsistencyCheckResult ARP4754ASSAIntegration::checkDALAllocationConsistency() const {
    ConsistencyCheckResult result;
    result.check_id = "CC-001";
    result.check_type = "DAL Allocation Consistency";
    result.description = "Verify DAL allocation follows ARP4754A guidelines";
    result.passed = true;

    // Check that no child element has lower DAL than parent
    for (const auto& element : architecture_elements_) {
        auto deps_it = element_dependencies_.find(element.element_id);
        if (deps_it == element_dependencies_.end()) continue;
        for (const auto& dep_id : deps_it->second) {
            try {
                auto dep_element = getArchitectureElement(dep_id);
                if (!checkDALDowngrade(element, dep_element)) {
                    result.passed = false;
                    result.failure_reason += "Element " + dep_element.element_id +
                                           " has lower DAL than dependent " + element.element_id + "; ";
                    result.affected_items.push_back(element.element_id);
                    result.affected_items.push_back(dep_element.element_id);
                }
            } catch (const std::exception& e) {
                // Dependency not found - skip
            }
        }
    }

    if (!result.passed) {
        result.recommended_action = "Review and update DAL allocations to ensure consistency";
        result.severity = FailureConditionCategory::MAJOR;
    }

    return result;
}

ConsistencyCheckResult ARP4754ASSAIntegration::checkInterfaceConsistency() const {
    ConsistencyCheckResult result;
    result.check_id = "CC-002";
    result.check_type = "Interface Consistency";
    result.description = "Verify all interfaces are properly defined and bidirectional";
    result.passed = true;

    // Get interface requirements from SSA
    auto interface_reqs = ssa_->getInterfaceRequirements();

    // Check each architecture element's interfaces
    for (const auto& element : architecture_elements_) {
        for (const auto& interface : element.interfaces) {
            bool found = false;
            for (const auto& req : interface_reqs) {
                if (req.source_system == element.element_id && req.target_system == interface) {
                    found = true;
                    break;
                }
            }

            if (!found) {
                result.passed = false;
                result.failure_reason += "Interface from " + element.element_id +
                                       " to " + interface + " not documented; ";
                result.affected_items.push_back(element.element_id);
            }
        }
    }

    if (!result.passed) {
        result.recommended_action = "Document all missing interface requirements";
        result.severity = FailureConditionCategory::MAJOR;
    }

    return result;
}

ConsistencyCheckResult ARP4754ASSAIntegration::checkFailureConditionCoverage() const {
    ConsistencyCheckResult result;
    result.check_id = "CC-003";
    result.check_type = "Failure Condition Coverage";
    result.description = "Verify all failure conditions are addressed by architecture";
    result.passed = true;

    auto failure_conditions = ssa_->getFailureConditions();

    for (const auto& condition : failure_conditions) {
        bool addressed = false;

        // Check if any architecture element addresses this failure mode
        for (const auto& element : architecture_elements_) {
            if (std::find(element.failure_modes.begin(), element.failure_modes.end(),
                         condition.id) != element.failure_modes.end()) {
                addressed = true;
                break;
            }
        }

        if (!addressed) {
            result.passed = false;
            result.failure_reason += "Failure condition " + condition.id + " not addressed; ";
            result.affected_items.push_back(condition.id);
        }
    }

    if (!result.passed) {
        result.recommended_action = "Ensure all failure conditions are addressed by system architecture";
        result.severity = FailureConditionCategory::HAZARDOUS;
    }

    return result;
}

ConsistencyCheckResult ARP4754ASSAIntegration::checkFunctionAllocation() const {
    ConsistencyCheckResult result;
    result.check_id = "CC-004";
    result.check_type = "Function Allocation";
    result.description = "Verify all aircraft functions are allocated to architecture elements";
    result.passed = true;

    auto functions = fha_->getAircraftFunctions();

    for (const auto& function : functions) {
        if (function_to_elements_map_.find(function.function_id) == function_to_elements_map_.end() ||
            function_to_elements_map_.at(function.function_id).empty()) {
            result.passed = false;
            result.failure_reason += "Function " + function.function_id + " not allocated; ";
            result.affected_items.push_back(function.function_id);
        }
    }

    if (!result.passed) {
        result.recommended_action = "Allocate all aircraft functions to system architecture elements";
        result.severity = FailureConditionCategory::MAJOR;
    }

    return result;
}

ConsistencyCheckResult ARP4754ASSAIntegration::checkRedundancyImplementation() const {
    ConsistencyCheckResult result;
    result.check_id = "CC-005";
    result.check_type = "Redundancy Implementation";
    result.description = "Verify redundancy requirements are properly implemented";
    result.passed = true;

    // Check elements with high DAL for proper redundancy
    auto dal_a_elements = getElementsByDAL(certification::DesignAssuranceLevel::DAL_A);

    for (const auto& element : dal_a_elements) {
        if (!checkRedundancyRequirements(element)) {
            result.passed = false;
            result.failure_reason += "Element " + element.element_id + " lacks required redundancy; ";
            result.affected_items.push_back(element.element_id);
        }
    }

    if (!result.passed) {
        result.recommended_action = "Implement redundancy for all DAL A elements";
        result.severity = FailureConditionCategory::CATASTROPHIC;
    }

    return result;
}

std::vector<IntegrationGap> ARP4754ASSAIntegration::performGapAnalysis() const {
    std::vector<IntegrationGap> gaps;

    auto missing_links = findMissingTraceabilityLinks();
    gaps.insert(gaps.end(), missing_links.begin(), missing_links.end());

    auto incomplete_analyses = findIncompleteAnalyses();
    gaps.insert(gaps.end(), incomplete_analyses.begin(), incomplete_analyses.end());

    auto unallocated_functions = findUnallocatedFunctions();
    gaps.insert(gaps.end(), unallocated_functions.begin(), unallocated_functions.end());

    auto unverified_interfaces = findUnverifiedInterfaces();
    gaps.insert(gaps.end(), unverified_interfaces.begin(), unverified_interfaces.end());

    return gaps;
}

std::vector<IntegrationGap> ARP4754ASSAIntegration::findMissingTraceabilityLinks() const {
    std::vector<IntegrationGap> gaps;

    // Check each hazard for complete traceability
    auto hazards = fha_->getEnhancedHazards();

    for (const auto& hazard : hazards) {
        if (!verifyCompleteTraceability(hazard.base_hazard.function_id)) {
            IntegrationGap gap;
            gap.gap_id = "GAP-TRC-" + hazard.base_hazard.function_id;
            gap.gap_type = "missing_traceability";
            gap.description = "Incomplete traceability for hazard: " + hazard.base_hazard.hazard_description;
            gap.source_artifact = "FHA";
            gap.target_artifact = "Implementation";
            gap.impact_description = "Cannot verify hazard is properly mitigated";
            gap.potential_impact = hazard.base_hazard.severity;
            gap.recommended_actions.push_back("Create traceability links from hazard to implementation");
            gap.is_blocking = (hazard.base_hazard.severity >= FailureConditionCategory::HAZARDOUS);

            gaps.push_back(gap);
        }
    }

    return gaps;
}

std::vector<IntegrationGap> ARP4754ASSAIntegration::findIncompleteAnalyses() const {
    std::vector<IntegrationGap> gaps;

    // Check for elements without failure mode analysis
    for (const auto& element : architecture_elements_) {
        if (element.failure_modes.empty() && element.is_safety_critical) {
            IntegrationGap gap;
            gap.gap_id = "GAP-FMA-" + element.element_id;
            gap.gap_type = "incomplete_analysis";
            gap.description = "No failure modes identified for safety-critical element: " + element.element_name;
            gap.source_artifact = "Architecture";
            gap.target_artifact = "SSA";
            gap.impact_description = "Cannot assess safety impact of element failures";
            gap.potential_impact = FailureConditionCategory::HAZARDOUS;
            gap.recommended_actions.push_back("Perform failure mode analysis for element");
            gap.is_blocking = true;

            gaps.push_back(gap);
        }
    }

    return gaps;
}

std::vector<IntegrationGap> ARP4754ASSAIntegration::findUnallocatedFunctions() const {
    std::vector<IntegrationGap> gaps;

    auto unallocated = getUnallocatedFunctions();

    for (const auto& function_id : unallocated) {
        IntegrationGap gap;
        gap.gap_id = "GAP-FAL-" + function_id;
        gap.gap_type = "unallocated_function";
        gap.description = "Aircraft function not allocated to any system element: " + function_id;
        gap.source_artifact = "FHA";
        gap.target_artifact = "Architecture";
        gap.impact_description = "Function implementation cannot be verified";
        gap.potential_impact = FailureConditionCategory::MAJOR;
        gap.recommended_actions.push_back("Allocate function to appropriate architecture elements");
        gap.is_blocking = true;

        gaps.push_back(gap);
    }

    return gaps;
}

std::vector<IntegrationGap> ARP4754ASSAIntegration::findUnverifiedInterfaces() const {
    std::vector<IntegrationGap> gaps;

    auto unverified = ssa_->getUnverifiedInterfaceRequirements();

    for (const auto& req : unverified) {
        IntegrationGap gap;
        gap.gap_id = "GAP-INT-" + req.id;
        gap.gap_type = "unverified_interface";
        gap.description = "Interface requirement not verified: " + req.requirement_text;
        gap.source_artifact = req.source_system;
        gap.target_artifact = req.target_system;
        gap.impact_description = "Interface compatibility and safety cannot be assured";
        gap.potential_impact = req.impact_if_failed;
        gap.recommended_actions.push_back("Complete interface verification testing");
        gap.recommended_actions.push_back("Document verification evidence");
        gap.is_blocking = (req.impact_if_failed >= FailureConditionCategory::HAZARDOUS);

        gaps.push_back(gap);
    }

    return gaps;
}

bool ARP4754ASSAIntegration::verifyARP4754ACompliance() const {
    auto checklist = getComplianceChecklist();

    for (const auto& item : checklist) {
        if (!item.second && strict_mode_) {
            return false;
        }
    }

    return true;
}

std::map<std::string, bool> ARP4754ASSAIntegration::getComplianceChecklist() const {
    std::map<std::string, bool> checklist;

    // Check SSA completeness
    checklist["SSA Complete"] = ssa_ && !ssa_->getFailureConditions().empty();

    // Check FHA integration
    checklist["FHA Integrated"] = fha_ && !fha_->getAircraftFunctions().empty();

    // Check architecture definition
    checklist["Architecture Defined"] = !architecture_elements_.empty();

    // Check traceability
    checklist["Traceability Established"] = !traceability_links_.empty();

    // Check consistency
    auto consistency_checks = performConsistencyChecks();
    bool all_consistent = true;
    for (const auto& check : consistency_checks) {
        if (!check.passed) {
            all_consistent = false;
            break;
        }
    }
    checklist["Consistency Verified"] = all_consistent;

    // Check gap analysis
    auto gaps = performGapAnalysis();
    bool no_blocking_gaps = true;
    for (const auto& gap : gaps) {
        if (gap.is_blocking) {
            no_blocking_gaps = false;
            break;
        }
    }
    checklist["No Blocking Gaps"] = no_blocking_gaps;

    // Check interface verification
    checklist["Interfaces Verified"] = ssa_->verifyAllInterfaceRequirements();

    // Check DAL allocation
    checklist["DAL Allocation Complete"] = ssa_->verifyDALAllocation();

    return checklist;
}

std::vector<std::string> ARP4754ASSAIntegration::getComplianceIssues() const {
    std::vector<std::string> issues;

    auto checklist = getComplianceChecklist();
    for (const auto& item : checklist) {
        if (!item.second) {
            issues.push_back("Compliance issue: " + item.first + " is incomplete");
        }
    }

    // Add specific issues from consistency checks
    auto consistency_checks = performConsistencyChecks();
    for (const auto& check : consistency_checks) {
        if (!check.passed) {
            issues.push_back("Consistency issue: " + check.failure_reason);
        }
    }

    // Add blocking gaps
    auto gaps = performGapAnalysis();
    for (const auto& gap : gaps) {
        if (gap.is_blocking) {
            issues.push_back("Blocking gap: " + gap.description);
        }
    }

    return issues;
}

bool ARP4754ASSAIntegration::generateSSAIntegrationReport(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create SSA Integration report: " + output_file);
        return false;
    }

    file << "ARP4754A SSA INTEGRATION REPORT\n";
    file << "================================\n";
    file << "Organization: " << organization_name_ << "\n";
    file << "Project: " << project_name_ << "\n";
    file << "Generated: " << generateTimestamp() << "\n\n";

    // Compliance Summary
    file << "COMPLIANCE SUMMARY\n";
    file << "------------------\n";
    bool compliant = verifyARP4754ACompliance();
    file << "Overall Compliance: " << (compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";

    // Compliance Checklist
    file << "COMPLIANCE CHECKLIST\n";
    file << "-------------------\n";
    auto checklist = getComplianceChecklist();
    for (const auto& item : checklist) {
        file << std::setw(30) << std::left << item.first << ": ";
        file << (item.second ? "PASS" : "FAIL") << "\n";
    }
    file << "\n";

    // Architecture Summary
    file << "SYSTEM ARCHITECTURE SUMMARY\n";
    file << "--------------------------\n";
    file << "Total Elements: " << architecture_elements_.size() << "\n";

    auto metrics = calculateMetrics();
    file << "Elements by DAL:\n";
    for (const auto& dal_count : metrics.elements_by_dal) {
        std::string dal_str;
        switch (dal_count.first) {
            case certification::DesignAssuranceLevel::DAL_A: dal_str = "A"; break;
            case certification::DesignAssuranceLevel::DAL_B: dal_str = "B"; break;
            case certification::DesignAssuranceLevel::DAL_C: dal_str = "C"; break;
            case certification::DesignAssuranceLevel::DAL_D: dal_str = "D"; break;
            case certification::DesignAssuranceLevel::DAL_E: dal_str = "E"; break;
        }
        file << "  DAL " << dal_str << ": " << dal_count.second << "\n";
    }
    file << "\n";

    // Traceability Summary
    file << "TRACEABILITY SUMMARY\n";
    file << "-------------------\n";
    file << "Total Links: " << traceability_links_.size() << "\n";
    file << "Verified Links: " << metrics.verified_links << "\n";
    file << "Coverage: " << std::fixed << std::setprecision(1)
         << metrics.traceability_coverage_percent << "%\n\n";

    // Consistency Check Results
    file << "CONSISTENCY CHECK RESULTS\n";
    file << "------------------------\n";
    auto consistency_results = performConsistencyChecks();
    for (const auto& result : consistency_results) {
        file << result.check_type << ": " << (result.passed ? "PASS" : "FAIL") << "\n";
        if (!result.passed) {
            file << "  Reason: " << result.failure_reason << "\n";
            file << "  Action: " << result.recommended_action << "\n";
        }
    }
    file << "\n";

    // Gap Analysis
    file << "GAP ANALYSIS\n";
    file << "------------\n";
    auto gaps = performGapAnalysis();
    file << "Total Gaps: " << gaps.size() << "\n";
    file << "Blocking Gaps: " << metrics.blocking_gaps << "\n\n";

    if (!gaps.empty()) {
        file << "Gap Details:\n";
        for (const auto& gap : gaps) {
            file << "\nGap ID: " << gap.gap_id << "\n";
            file << "Type: " << gap.gap_type << "\n";
            file << "Description: " << gap.description << "\n";
            file << "Impact: " << gap.impact_description << "\n";
            file << "Blocking: " << (gap.is_blocking ? "Yes" : "No") << "\n";
            file << "Recommended Actions:\n";
            for (const auto& action : gap.recommended_actions) {
                file << "  - " << action << "\n";
            }
        }
    }

    // Compliance Issues
    if (!compliant) {
        file << "\nCOMPLIANCE ISSUES\n";
        file << "-----------------\n";
        auto issues = getComplianceIssues();
        for (const auto& issue : issues) {
            file << "- " << issue << "\n";
        }
    }

    file.close();
    Logger::info("Generated SSA Integration report: " + output_file);
    return true;
}

bool ARP4754ASSAIntegration::generateTraceabilityMatrix(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create traceability matrix: " + output_file);
        return false;
    }

    file << "HAZARD TRACEABILITY MATRIX\n";
    file << "==========================\n";
    file << "Generated: " << generateTimestamp() << "\n\n";

    // CSV format for easy import to spreadsheet
    file << "Source Type,Source ID,Target Type,Target ID,Relationship,Status,Justification\n";

    for (const auto& link : traceability_links_) {
        file << link.source_artifact_type << ",";
        file << link.source_item_id << ",";
        file << link.target_artifact_type << ",";
        file << link.target_item_id << ",";
        file << link.relationship_type << ",";

        std::string status_str;
        switch (link.status) {
            case SSAIntegrationStatus::NOT_STARTED: status_str = "Not Started"; break;
            case SSAIntegrationStatus::IN_PROGRESS: status_str = "In Progress"; break;
            case SSAIntegrationStatus::REVIEW_PENDING: status_str = "Review Pending"; break;
            case SSAIntegrationStatus::APPROVED: status_str = "Approved"; break;
            case SSAIntegrationStatus::REQUIRES_UPDATE: status_str = "Requires Update"; break;
        }

        file << status_str << ",";
        file << "\"" << link.justification << "\"\n";
    }

    file.close();
    Logger::info("Generated traceability matrix: " + output_file);
    return true;
}

bool ARP4754ASSAIntegration::generateArchitectureAllocationReport(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create architecture allocation report: " + output_file);
        return false;
    }

    file << "SYSTEM ARCHITECTURE ALLOCATION REPORT\n";
    file << "=====================================\n";
    file << "Generated: " << generateTimestamp() << "\n\n";

    // Function Allocation
    file << "FUNCTION ALLOCATION\n";
    file << "-------------------\n";
    auto functions = fha_->getAircraftFunctions();

    for (const auto& function : functions) {
        file << "\nFunction: " << function.function_name << " (" << function.function_id << ")\n";
        file << "Description: " << function.description << "\n";
        file << "Safety Critical: " << (function.is_safety_critical ? "Yes" : "No") << "\n";
        file << "Allocated to:\n";

        auto elements = getElementsByFunction(function.function_id);
        if (elements.empty()) {
            file << "  *** UNALLOCATED ***\n";
        } else {
            for (const auto& element : elements) {
                std::string dal_str;
                switch (element.allocated_dal) {
                    case certification::DesignAssuranceLevel::DAL_A: dal_str = "A"; break;
                    case certification::DesignAssuranceLevel::DAL_B: dal_str = "B"; break;
                    case certification::DesignAssuranceLevel::DAL_C: dal_str = "C"; break;
                    case certification::DesignAssuranceLevel::DAL_D: dal_str = "D"; break;
                    case certification::DesignAssuranceLevel::DAL_E: dal_str = "E"; break;
                }
                file << "  - " << element.element_name << " (DAL " << dal_str << ")\n";
            }
        }
    }

    // Element Details
    file << "\nSYSTEM ELEMENT DETAILS\n";
    file << "----------------------\n";

    for (const auto& element : architecture_elements_) {
        file << "\nElement: " << element.element_name << " (" << element.element_id << ")\n";
        file << "Type: " << element.element_type << "\n";

        std::string dal_str;
        switch (element.allocated_dal) {
            case certification::DesignAssuranceLevel::DAL_A: dal_str = "A"; break;
            case certification::DesignAssuranceLevel::DAL_B: dal_str = "B"; break;
            case certification::DesignAssuranceLevel::DAL_C: dal_str = "C"; break;
            case certification::DesignAssuranceLevel::DAL_D: dal_str = "D"; break;
            case certification::DesignAssuranceLevel::DAL_E: dal_str = "E"; break;
        }
        file << "Allocated DAL: " << dal_str << "\n";

        file << "Implements Functions:\n";
        for (const auto& func : element.implements_functions) {
            file << "  - " << func << "\n";
        }

        file << "Failure Modes:\n";
        if (element.failure_modes.empty()) {
            file << "  *** NOT ANALYZED ***\n";
        } else {
            for (const auto& mode : element.failure_modes) {
                file << "  - " << mode << "\n";
            }
        }

        file << "Interfaces:\n";
        for (const auto& interface : element.interfaces) {
            file << "  - " << interface << "\n";
        }
    }

    file.close();
    Logger::info("Generated architecture allocation report: " + output_file);
    return true;
}

bool ARP4754ASSAIntegration::generateConsistencyReport(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create consistency report: " + output_file);
        return false;
    }

    file << "SSA CONSISTENCY ANALYSIS REPORT\n";
    file << "===============================\n";
    file << "Generated: " << generateTimestamp() << "\n\n";

    auto results = performConsistencyChecks();

    // Summary
    int passed = 0;
    int failed = 0;
    for (const auto& result : results) {
        if (result.passed) passed++;
        else failed++;
    }

    file << "SUMMARY\n";
    file << "-------\n";
    file << "Total Checks: " << results.size() << "\n";
    file << "Passed: " << passed << "\n";
    file << "Failed: " << failed << "\n\n";

    // Detailed Results
    file << "DETAILED RESULTS\n";
    file << "----------------\n";

    for (const auto& result : results) {
        file << "\nCheck ID: " << result.check_id << "\n";
        file << "Type: " << result.check_type << "\n";
        file << "Description: " << result.description << "\n";
        file << "Status: " << (result.passed ? "PASS" : "FAIL") << "\n";

        if (!result.passed) {
            file << "Failure Reason: " << result.failure_reason << "\n";
            file << "Affected Items:\n";
            for (const auto& item : result.affected_items) {
                file << "  - " << item << "\n";
            }
            file << "Recommended Action: " << result.recommended_action << "\n";

            std::string severity_str;
            switch (result.severity) {
                case FailureConditionCategory::CATASTROPHIC: severity_str = "Catastrophic"; break;
                case FailureConditionCategory::HAZARDOUS: severity_str = "Hazardous"; break;
                case FailureConditionCategory::MAJOR: severity_str = "Major"; break;
                case FailureConditionCategory::MINOR: severity_str = "Minor"; break;
                case FailureConditionCategory::NO_SAFETY_EFFECT: severity_str = "No Safety Effect"; break;
            }
            file << "Severity: " << severity_str << "\n";
        }
    }

    file.close();
    Logger::info("Generated consistency report: " + output_file);
    return true;
}

bool ARP4754ASSAIntegration::generateGapAnalysisReport(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create gap analysis report: " + output_file);
        return false;
    }

    file << "SSA INTEGRATION GAP ANALYSIS\n";
    file << "============================\n";
    file << "Generated: " << generateTimestamp() << "\n\n";

    auto gaps = performGapAnalysis();

    // Summary by type
    std::map<std::string, int> gap_counts;
    int blocking_count = 0;

    for (const auto& gap : gaps) {
        gap_counts[gap.gap_type]++;
        if (gap.is_blocking) blocking_count++;
    }

    file << "SUMMARY\n";
    file << "-------\n";
    file << "Total Gaps: " << gaps.size() << "\n";
    file << "Blocking Gaps: " << blocking_count << "\n\n";

    file << "Gaps by Type:\n";
    for (const auto& count : gap_counts) {
        file << "  " << count.first << ": " << count.second << "\n";
    }
    file << "\n";

    // Detailed gaps
    file << "DETAILED GAP ANALYSIS\n";
    file << "--------------------\n";

    // Group by type
    std::map<std::string, std::vector<IntegrationGap>> gaps_by_type;
    for (const auto& gap : gaps) {
        gaps_by_type[gap.gap_type].push_back(gap);
    }

    for (const auto& type_gaps : gaps_by_type) {
        file << "\n" << type_gaps.first << " GAPS\n";
        file << std::string(type_gaps.first.length() + 5, '-') << "\n";

        for (const auto& gap : type_gaps.second) {
            file << "\nGap ID: " << gap.gap_id << "\n";
            file << "Description: " << gap.description << "\n";
            file << "Source: " << gap.source_artifact << "\n";
            file << "Target: " << gap.target_artifact << "\n";
            file << "Impact: " << gap.impact_description << "\n";

            std::string impact_str;
            switch (gap.potential_impact) {
                case FailureConditionCategory::CATASTROPHIC: impact_str = "Catastrophic"; break;
                case FailureConditionCategory::HAZARDOUS: impact_str = "Hazardous"; break;
                case FailureConditionCategory::MAJOR: impact_str = "Major"; break;
                case FailureConditionCategory::MINOR: impact_str = "Minor"; break;
                case FailureConditionCategory::NO_SAFETY_EFFECT: impact_str = "No Safety Effect"; break;
            }
            file << "Potential Impact: " << impact_str << "\n";
            file << "Blocking: " << (gap.is_blocking ? "Yes" : "No") << "\n";

            file << "Recommended Actions:\n";
            for (const auto& action : gap.recommended_actions) {
                file << "  - " << action << "\n";
            }
        }
    }

    file.close();
    Logger::info("Generated gap analysis report: " + output_file);
    return true;
}

bool ARP4754ASSAIntegration::exportIntegrationData(const std::string& file_path) const {
    Json::Value root;

    // Export architecture elements
    Json::Value elements(Json::arrayValue);
    for (const auto& element : architecture_elements_) {
        Json::Value elem;
        elem["element_id"] = element.element_id;
        elem["element_name"] = element.element_name;
        elem["element_type"] = element.element_type;
        elem["allocated_dal"] = static_cast<int>(element.allocated_dal);
        elem["is_safety_critical"] = element.is_safety_critical;

        Json::Value functions(Json::arrayValue);
        for (const auto& func : element.implements_functions) {
            functions.append(func);
        }
        elem["implements_functions"] = functions;

        Json::Value failure_modes(Json::arrayValue);
        for (const auto& mode : element.failure_modes) {
            failure_modes.append(mode);
        }
        elem["failure_modes"] = failure_modes;

        Json::Value interfaces(Json::arrayValue);
        for (const auto& interface : element.interfaces) {
            interfaces.append(interface);
        }
        elem["interfaces"] = interfaces;

        elements.append(elem);
    }
    root["architecture_elements"] = elements;

    // Export traceability links
    Json::Value links(Json::arrayValue);
    for (const auto& link : traceability_links_) {
        Json::Value lnk;
        lnk["link_id"] = link.link_id;
        lnk["source_artifact_type"] = link.source_artifact_type;
        lnk["source_item_id"] = link.source_item_id;
        lnk["target_artifact_type"] = link.target_artifact_type;
        lnk["target_item_id"] = link.target_item_id;
        lnk["relationship_type"] = link.relationship_type;
        lnk["justification"] = link.justification;
        lnk["status"] = static_cast<int>(link.status);
        lnk["created_by"] = link.created_by;
        lnk["approved_by"] = link.approved_by;

        links.append(lnk);
    }
    root["traceability_links"] = links;

    // Export configuration
    root["organization_name"] = organization_name_;
    root["project_name"] = project_name_;
    root["strict_mode"] = strict_mode_;

    std::ofstream file(file_path);
    if (!file.is_open()) {
        Logger::error("Failed to export integration data: " + file_path);
        return false;
    }

    file << root;
    file.close();

    Logger::info("Exported integration data to: " + file_path);
    return true;
}

bool ARP4754ASSAIntegration::importIntegrationData(const std::string& file_path) {
    std::ifstream file(file_path);
    if (!file.is_open()) {
        Logger::error("Failed to import integration data: " + file_path);
        return false;
    }

    Json::Value root;
    file >> root;
    file.close();

    // Clear existing data
    architecture_elements_.clear();
    traceability_links_.clear();
    function_to_elements_map_.clear();
    element_dependencies_.clear();

    // Import architecture elements
    if (root.isMember("architecture_elements")) {
        const Json::Value& elements = root["architecture_elements"];
        for (const auto& elem : elements) {
            SystemArchitectureElement element;
            element.element_id = elem["element_id"].asString();
            element.element_name = elem["element_name"].asString();
            element.element_type = elem["element_type"].asString();
            element.allocated_dal = static_cast<certification::DesignAssuranceLevel>(elem["allocated_dal"].asInt());
            element.is_safety_critical = elem["is_safety_critical"].asBool();

            if (elem.isMember("implements_functions")) {
                for (const auto& func : elem["implements_functions"]) {
                    element.implements_functions.push_back(func.asString());
                }
            }

            if (elem.isMember("failure_modes")) {
                for (const auto& mode : elem["failure_modes"]) {
                    element.failure_modes.push_back(mode.asString());
                }
            }

            if (elem.isMember("interfaces")) {
                for (const auto& interface : elem["interfaces"]) {
                    element.interfaces.push_back(interface.asString());
                }
            }

            defineSystemArchitectureElement(element);
        }
    }

    // Import traceability links
    if (root.isMember("traceability_links")) {
        const Json::Value& links = root["traceability_links"];
        for (const auto& lnk : links) {
            HazardTraceabilityLink link;
            link.link_id = lnk["link_id"].asString();
            link.source_artifact_type = lnk["source_artifact_type"].asString();
            link.source_item_id = lnk["source_item_id"].asString();
            link.target_artifact_type = lnk["target_artifact_type"].asString();
            link.target_item_id = lnk["target_item_id"].asString();
            link.relationship_type = lnk["relationship_type"].asString();
            link.justification = lnk["justification"].asString();
            link.status = static_cast<SSAIntegrationStatus>(lnk["status"].asInt());
            link.created_by = lnk["created_by"].asString();
            link.approved_by = lnk["approved_by"].asString();

            createHazardTraceabilityLink(link);
        }
    }

    // Import configuration
    if (root.isMember("organization_name")) {
        organization_name_ = root["organization_name"].asString();
    }
    if (root.isMember("project_name")) {
        project_name_ = root["project_name"].asString();
    }
    if (root.isMember("strict_mode")) {
        strict_mode_ = root["strict_mode"].asBool();
    }

    Logger::info("Imported integration data from: " + file_path);
    return true;
}

bool ARP4754ASSAIntegration::validateArchitecture() const {
    // Check for circular dependencies
    for (const auto& element : architecture_elements_) {
        if (hasCircularDependency(element.element_id)) {
            Logger::error("Circular dependency detected for element: " + element.element_id);
            return false;
        }
    }

    // Check for orphaned elements
    for (const auto& element : architecture_elements_) {
        if (element.implements_functions.empty() && element.is_safety_critical) {
            Logger::error("Safety-critical element implements no functions: " + element.element_id);
            return false;
        }
    }

    return true;
}

bool ARP4754ASSAIntegration::validateTraceability() const {
    // Check for broken links
    for (const auto& link : traceability_links_) {
        // Verify source exists
        bool source_found = false;
        if (link.source_artifact_type == "Architecture") {
            try {
                getArchitectureElement(link.source_item_id);
                source_found = true;
            } catch (...) {}
        }

        // Verify target exists
        bool target_found = false;
        if (link.target_artifact_type == "Architecture") {
            try {
                getArchitectureElement(link.target_item_id);
                target_found = true;
            } catch (...) {}
        }

        if (!source_found && link.source_artifact_type == "Architecture") {
            Logger::error("Broken link - source not found: " + link.source_item_id);
            return false;
        }

        if (!target_found && link.target_artifact_type == "Architecture") {
            Logger::error("Broken link - target not found: " + link.target_item_id);
            return false;
        }
    }

    return true;
}

bool ARP4754ASSAIntegration::validateCompleteness() const {
    // Check all functions are allocated
    auto unallocated = getUnallocatedFunctions();
    if (!unallocated.empty()) {
        Logger::error("Unallocated functions found: " + std::to_string(unallocated.size()));
        return false;
    }

    // Check all safety-critical elements have failure analysis
    for (const auto& element : architecture_elements_) {
        if (element.is_safety_critical && element.failure_modes.empty()) {
            Logger::error("No failure modes for safety-critical element: " + element.element_id);
            return false;
        }
    }

    return true;
}

ARP4754ASSAIntegration::IntegrationMetrics ARP4754ASSAIntegration::calculateMetrics() const {
    IntegrationMetrics metrics;

    metrics.total_architecture_elements = architecture_elements_.size();
    metrics.total_traceability_links = traceability_links_.size();

    // Count verified links
    metrics.verified_links = 0;
    for (const auto& link : traceability_links_) {
        if (link.status == SSAIntegrationStatus::APPROVED) {
            metrics.verified_links++;
        }
    }

    // Count consistency checks
    auto consistency_results = performConsistencyChecks();
    metrics.consistency_checks_passed = 0;
    metrics.consistency_checks_failed = 0;
    for (const auto& result : consistency_results) {
        if (result.passed) {
            metrics.consistency_checks_passed++;
        } else {
            metrics.consistency_checks_failed++;
        }
    }

    // Count gaps
    auto gaps = performGapAnalysis();
    metrics.identified_gaps = gaps.size();
    metrics.blocking_gaps = 0;
    for (const auto& gap : gaps) {
        if (gap.is_blocking) {
            metrics.blocking_gaps++;
        }
    }

    // Calculate traceability coverage
    auto functions = fha_->getAircraftFunctions();
    int traced_functions = 0;
    for (const auto& function : functions) {
        if (verifyCompleteTraceability(function.function_id)) {
            traced_functions++;
        }
    }
    metrics.traceability_coverage_percent = functions.empty() ? 0.0 :
        (traced_functions * 100.0 / functions.size());

    // Calculate DAL allocation coverage
    int allocated_elements = 0;
    for (const auto& element : architecture_elements_) {
        if (element.allocated_dal != certification::DesignAssuranceLevel::DAL_E) {
            allocated_elements++;
        }
        metrics.elements_by_dal[element.allocated_dal]++;
    }
    metrics.dal_allocation_coverage_percent = architecture_elements_.empty() ? 0.0 :
        (allocated_elements * 100.0 / architecture_elements_.size());

    return metrics;
}

// Private helper methods

bool ARP4754ASSAIntegration::isValidTraceabilityPath(const std::string& from_id, const std::string& to_id) const {
    auto path = findTraceabilityPath(from_id, to_id);
    return !path.empty();
}

std::vector<std::string> ARP4754ASSAIntegration::findTraceabilityPath(const std::string& from_id, const std::string& to_id) const {
    std::vector<std::string> path;
    std::queue<std::pair<std::string, std::vector<std::string>>> queue;
    std::set<std::string> visited;

    queue.push({from_id, {from_id}});
    visited.insert(from_id);

    while (!queue.empty()) {
        auto current = queue.front();
        queue.pop();

        if (current.first == to_id) {
            return current.second;
        }

        auto downstream = getDownstreamLinks(current.first);
        for (const auto& link : downstream) {
            if (visited.find(link.target_item_id) == visited.end()) {
                visited.insert(link.target_item_id);
                auto new_path = current.second;
                new_path.push_back(link.target_item_id);
                queue.push({link.target_item_id, new_path});
            }
        }
    }

    return path; // Empty if no path found
}

bool ARP4754ASSAIntegration::hasCircularDependency(const std::string& element_id) const {
    std::set<std::string> visited;
    std::set<std::string> rec_stack;

    std::function<bool(const std::string&)> hasCycleDFS = [&](const std::string& current) {
        visited.insert(current);
        rec_stack.insert(current);

        auto it = element_dependencies_.find(current);
        if (it != element_dependencies_.end()) {
            for (const auto& dep : it->second) {
                if (rec_stack.find(dep) != rec_stack.end()) {
                    return true; // Cycle detected
                }
                if (visited.find(dep) == visited.end()) {
                    if (hasCycleDFS(dep)) {
                        return true;
                    }
                }
            }
        }

        rec_stack.erase(current);
        return false;
    };

    return hasCycleDFS(element_id);
}

std::string ARP4754ASSAIntegration::generateTimestamp() const {
    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);

    std::stringstream ss;
    ss << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

bool ARP4754ASSAIntegration::checkDALDowngrade(const SystemArchitectureElement& parent,
                                               const SystemArchitectureElement& child) const {
    // Child should not have lower DAL than parent
    return child.allocated_dal <= parent.allocated_dal;
}

bool ARP4754ASSAIntegration::checkInterfaceCompatibility(const std::string& source_id,
                                                         const std::string& target_id) const {
    // Check if interface is properly documented
    auto interface_reqs = ssa_->getInterfaceRequirements();
    for (const auto& req : interface_reqs) {
        if (req.source_system == source_id && req.target_system == target_id) {
            return req.verified;
        }
    }
    return false;
}

bool ARP4754ASSAIntegration::checkRedundancyRequirements(const SystemArchitectureElement& element) const {
    // DAL A elements should have redundancy
    if (element.allocated_dal == certification::DesignAssuranceLevel::DAL_A) {
        // Check for redundant implementation
        auto elements_for_functions = getElementsByFunction(element.implements_functions[0]);
        return elements_for_functions.size() > 1;
    }
    return true;
}

std::vector<std::string> ARP4754ASSAIntegration::getUnallocatedFunctions() const {
    std::vector<std::string> unallocated;

    auto functions = fha_->getAircraftFunctions();
    for (const auto& function : functions) {
        if (function_to_elements_map_.find(function.function_id) == function_to_elements_map_.end() ||
            function_to_elements_map_.at(function.function_id).empty()) {
            unallocated.push_back(function.function_id);
        }
    }

    return unallocated;
}

std::vector<std::string> ARP4754ASSAIntegration::getUnlinkedHazards() const {
    std::vector<std::string> unlinked;

    auto hazards = fha_->getEnhancedHazards();
    for (const auto& hazard : hazards) {
        bool has_link = false;
        for (const auto& link : traceability_links_) {
            if (link.source_item_id == hazard.base_hazard.function_id) {
                has_link = true;
                break;
            }
        }
        if (!has_link) {
            unlinked.push_back(hazard.base_hazard.function_id);
        }
    }

    return unlinked;
}

std::vector<std::string> ARP4754ASSAIntegration::getIncompleteElements() const {
    std::vector<std::string> incomplete;

    for (const auto& element : architecture_elements_) {
        if (element.implements_functions.empty() ||
            (element.is_safety_critical && element.failure_modes.empty())) {
            incomplete.push_back(element.element_id);
        }
    }

    return incomplete;
}

// Factory implementations

std::unique_ptr<ARP4754ASSAIntegration> SSAIntegrationFactory::createAutopilotIntegration(
    std::shared_ptr<SystemSafetyAssessment> ssa,
    std::shared_ptr<FHAArtifactGenerator> fha) {

    auto integration = std::make_unique<ARP4754ASSAIntegration>(ssa, fha);
    addStandardAutopilotArchitecture(*integration);
    addStandardTraceabilityLinks(*integration);
    addStandardInterfaceDefinitions(*integration);

    return integration;
}

std::unique_ptr<ARP4754ASSAIntegration> SSAIntegrationFactory::createFCCIntegration(
    std::shared_ptr<SystemSafetyAssessment> ssa,
    std::shared_ptr<FHAArtifactGenerator> fha) {

    auto integration = std::make_unique<ARP4754ASSAIntegration>(ssa, fha);

    // Add FCC-specific architecture
    SystemArchitectureElement fcc_primary = {
        "FCC-PRI",
        "Flight Control Computer - Primary",
        "hardware/software",
        certification::DesignAssuranceLevel::DAL_A,
        {"FC-001", "FC-002", "FC-003"}, // Function IDs
        {"FCC-001", "FCC-002"},         // Failure modes
        {"ADS", "INS", "ACTUATORS"},    // Interfaces
        {},                             // Properties
        true                            // Safety critical
    };

    SystemArchitectureElement fcc_secondary = {
        "FCC-SEC",
        "Flight Control Computer - Secondary",
        "hardware/software",
        certification::DesignAssuranceLevel::DAL_A,
        {"FC-001", "FC-002", "FC-003"},
        {"FCC-001", "FCC-002"},
        {"ADS", "INS", "ACTUATORS"},
        {},
        true
    };

    integration->defineSystemArchitectureElement(fcc_primary);
    integration->defineSystemArchitectureElement(fcc_secondary);

    return integration;
}

void SSAIntegrationFactory::addStandardAutopilotArchitecture(ARP4754ASSAIntegration& integration) {
    // Flight Control Computers
    SystemArchitectureElement fcc_a = {
        "FCC-A",
        "Flight Control Computer Channel A",
        "hardware/software",
        certification::DesignAssuranceLevel::DAL_A,
        {"AP-CTRL", "FD-MODE", "ENV-MON"},
        {"FCC-FC-001", "FCC-FC-002"},
        {"SENSORS", "ACTUATORS", "FCC-B"},
        {{"redundancy", "active-active"}},
        true
    };

    SystemArchitectureElement fcc_b = {
        "FCC-B",
        "Flight Control Computer Channel B",
        "hardware/software",
        certification::DesignAssuranceLevel::DAL_A,
        {"AP-CTRL", "FD-MODE", "ENV-MON"},
        {"FCC-FC-001", "FCC-FC-002"},
        {"SENSORS", "ACTUATORS", "FCC-A"},
        {{"redundancy", "active-active"}},
        true
    };

    // Flight Envelope Protection
    SystemArchitectureElement fep_module = {
        "FEP-MOD",
        "Flight Envelope Protection Module",
        "software",
        certification::DesignAssuranceLevel::DAL_A,
        {"FEP-PROT", "STALL-PROT"},
        {"FEP-FC-001", "FEP-FC-002"},
        {"SENSORS", "FCC-A", "FCC-B"},
        {{"override_capability", "true"}},
        true
    };

    // Sensor Interface
    SystemArchitectureElement sensor_interface = {
        "SENSOR-IF",
        "Sensor Interface Unit",
        "hardware/software",
        certification::DesignAssuranceLevel::DAL_B,
        {"SENSOR-MON", "DATA-FUSION"},
        {"SEN-FC-001"},
        {"ADS", "INS", "AOA", "FCC-A", "FCC-B"},
        {{"voting_logic", "2-out-of-3"}},
        true
    };

    integration.defineSystemArchitectureElement(fcc_a);
    integration.defineSystemArchitectureElement(fcc_b);
    integration.defineSystemArchitectureElement(fep_module);
    integration.defineSystemArchitectureElement(sensor_interface);
}

void SSAIntegrationFactory::addStandardTraceabilityLinks(ARP4754ASSAIntegration& integration) {
    // Example traceability links
    HazardTraceabilityLink link1 = {
        "TRC-001",
        "FHA",
        "HAZ-001",
        "SSA",
        "FCC-FC-001",
        "derives_from",
        "Loss of control hazard traced to FCC failure condition",
        SSAIntegrationStatus::APPROVED,
        std::chrono::system_clock::now(),
        std::chrono::system_clock::now(),
        "System Engineer",
        "Safety Lead"
    };

    HazardTraceabilityLink link2 = {
        "TRC-002",
        "SSA",
        "FCC-FC-001",
        "Architecture",
        "FCC-A",
        "implements",
        "FCC Channel A implements mitigation for FCC failure",
        SSAIntegrationStatus::APPROVED,
        std::chrono::system_clock::now(),
        std::chrono::system_clock::now(),
        "System Engineer",
        "Safety Lead"
    };

    integration.createHazardTraceabilityLink(link1);
    integration.createHazardTraceabilityLink(link2);
}

void SSAIntegrationFactory::addStandardInterfaceDefinitions(ARP4754ASSAIntegration& integration) {
    // Interface definitions would be added based on architecture elements
    // This would typically be done by parsing interface control documents
}

} // namespace safety
} // namespace ap