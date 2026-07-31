#include "dal_allocation_documentation.h"
#include "logger.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <json/json.h>
#include <set>
#include <numeric>

namespace ap {
namespace certification {

DALAllocationDocumentation::DALAllocationDocumentation(
    std::shared_ptr<safety::SystemSafetyAssessment> ssa,
    std::shared_ptr<safety::ARP4754ASSAIntegration> integration)
    : ssa_(ssa), integration_(integration),
      allow_dal_downgrade_(false),
      require_justification_(true) {

    initializeStandardObjectives();
    Logger::info("DAL Allocation Documentation system initialized");
}

DALAllocationDocumentation::~DALAllocationDocumentation() {
}

void DALAllocationDocumentation::addDALJustification(const DALJustification& justification) {
    justifications_[justification.element_id] = justification;
    Logger::debug("Added DAL justification for element: " + justification.element_id);
}

DALJustification DALAllocationDocumentation::getDALJustification(const std::string& element_id) const {
    auto it = justifications_.find(element_id);
    if (it != justifications_.end()) {
        return it->second;
    }
    throw std::runtime_error("DAL justification not found for element: " + element_id);
}

std::vector<DALJustification> DALAllocationDocumentation::getAllJustifications() const {
    std::vector<DALJustification> result;
    for (const auto& pair : justifications_) {
        result.push_back(pair.second);
    }
    return result;
}

std::vector<DALJustification> DALAllocationDocumentation::getJustificationsByDAL(DesignAssuranceLevel dal) const {
    std::vector<DALJustification> result;
    for (const auto& pair : justifications_) {
        if (pair.second.allocated_dal == dal) {
            result.push_back(pair.second);
        }
    }
    return result;
}

DesignAssuranceLevel DALAllocationDocumentation::deriveDALFromFailureConditions(const std::string& element_id) const {
    // Get the architecture element
    try {
        auto element = integration_->getArchitectureElement(element_id);

        // Get all failure conditions associated with this element
        auto all_failure_conditions = ssa_->getFailureConditions();
        std::vector<std::string> element_fc_ids;

        for (const auto& fc : all_failure_conditions) {
            // Check if this failure condition is associated with the element
            for (const auto& cause : fc.causes) {
                if (cause.find(element_id) != std::string::npos) {
                    element_fc_ids.push_back(fc.id);
                    break;
                }
            }
        }

        // Also check failure modes directly listed in the element
        element_fc_ids.insert(element_fc_ids.end(),
                            element.failure_modes.begin(),
                            element.failure_modes.end());

        // Derive DAL from highest severity failure condition
        return getHighestDALFromFailureConditions(element_fc_ids);

    } catch (const std::exception& e) {
        Logger::warning("Could not derive DAL for element " + element_id + ": " + e.what());
        return DesignAssuranceLevel::DAL_E; // Default to lowest if not found
    }
}

std::map<std::string, DesignAssuranceLevel> DALAllocationDocumentation::deriveAllDALs() const {
    std::map<std::string, DesignAssuranceLevel> result;

    auto elements = integration_->getSystemArchitecture();
    for (const auto& element : elements) {
        result[element.element_id] = deriveDALFromFailureConditions(element.element_id);
    }

    return result;
}

bool DALAllocationDocumentation::validateDALAllocation(const std::string& element_id) const {
    try {
        auto element = integration_->getArchitectureElement(element_id);
        auto derived_dal = deriveDALFromFailureConditions(element_id);

        // Check if allocated DAL is at least as stringent as derived DAL
        if (element.allocated_dal > derived_dal) {
            Logger::warning("Element " + element_id + " has insufficient DAL allocation");
            return false;
        }

        // Check justification exists if required
        if (require_justification_) {
            auto it = justifications_.find(element_id);
            if (it == justifications_.end()) {
                Logger::warning("Element " + element_id + " lacks DAL justification");
                return false;
            }
        }

        return true;
    } catch (const std::exception& e) {
        Logger::error("DAL validation failed for " + element_id + ": " + e.what());
        return false;
    }
}

void DALAllocationDocumentation::defineInheritanceRule(const DALInheritanceRule& rule) {
    inheritance_rules_.push_back(rule);
    Logger::debug("Defined DAL inheritance rule: " + rule.rule_id);
}

std::vector<DALInheritanceRule> DALAllocationDocumentation::getInheritanceRules() const {
    return inheritance_rules_;
}

bool DALAllocationDocumentation::checkInheritanceCompliance(
    const std::string& parent_id, const std::string& child_id) const {

    try {
        auto parent = integration_->getArchitectureElement(parent_id);
        auto child = integration_->getArchitectureElement(child_id);

        // Basic rule: child DAL should not be lower than parent DAL
        if (!allow_dal_downgrade_ && child.allocated_dal > parent.allocated_dal) {
            return false;
        }

        // Check specific inheritance rules
        for (const auto& rule : inheritance_rules_) {
            if (rule.parent_element_id == parent_id && rule.child_element_id == child_id) {
                return rule.is_compliant;
            }
        }

        return true;
    } catch (const std::exception& e) {
        Logger::error("Inheritance compliance check failed: " + std::string(e.what()));
        return false;
    }
}

std::vector<DALInheritanceRule> DALAllocationDocumentation::findInheritanceViolations() const {
    std::vector<DALInheritanceRule> violations;

    for (const auto& rule : inheritance_rules_) {
        if (!rule.is_compliant) {
            violations.push_back(rule);
        }
    }

    return violations;
}

std::string DALAllocationDocumentation::requestDALChange(const DALAllocationChange& change) {
    // Generate unique change ID
    std::string change_id = "CHG-DAL-" + std::to_string(change_history_.size() + 1);

    DALAllocationChange new_change = change;
    new_change.change_id = change_id;
    new_change.is_approved = false;
    new_change.change_date = std::chrono::system_clock::now();

    // Analyze affected elements
    new_change.affected_elements = getAffectedElements(change.element_id);

    change_history_.push_back(new_change);
    Logger::info("DAL change requested: " + change_id + " for element: " + change.element_id);

    return change_id;
}

bool DALAllocationDocumentation::approveDALChange(const std::string& change_id, const std::string& approver) {
    auto it = std::find_if(change_history_.begin(), change_history_.end(),
        [&change_id](const DALAllocationChange& change) {
            return change.change_id == change_id;
        });

    if (it != change_history_.end()) {
        it->approved_by = approver;
        it->is_approved = true;
        Logger::info("DAL change approved: " + change_id + " by " + approver);
        return true;
    }

    Logger::error("DAL change not found: " + change_id);
    return false;
}

std::vector<DALAllocationChange> DALAllocationDocumentation::getPendingChanges() const {
    std::vector<DALAllocationChange> pending;

    for (const auto& change : change_history_) {
        if (!change.is_approved) {
            pending.push_back(change);
        }
    }

    return pending;
}

std::vector<DALAllocationChange> DALAllocationDocumentation::getChangeHistory(const std::string& element_id) const {
    std::vector<DALAllocationChange> history;

    for (const auto& change : change_history_) {
        if (change.element_id == element_id) {
            history.push_back(change);
        }
    }

    return history;
}

void DALAllocationDocumentation::addVerificationEvidence(const DALVerificationEvidence& evidence) {
    verification_evidence_[evidence.element_id].push_back(evidence);
    Logger::debug("Added DAL verification evidence for element: " + evidence.element_id);
}

std::vector<DALVerificationEvidence> DALAllocationDocumentation::getVerificationEvidence(
    const std::string& element_id) const {

    auto it = verification_evidence_.find(element_id);
    if (it != verification_evidence_.end()) {
        return it->second;
    }

    return std::vector<DALVerificationEvidence>();
}

bool DALAllocationDocumentation::isDALVerified(const std::string& element_id) const {
    auto evidence = getVerificationEvidence(element_id);

    if (evidence.empty()) {
        return false;
    }

    // Check if all evidence passed
    for (const auto& ev : evidence) {
        if (!ev.passed) {
            return false;
        }
    }

    return true;
}

std::vector<std::string> DALAllocationDocumentation::getUnverifiedElements() const {
    std::vector<std::string> unverified;

    auto elements = integration_->getSystemArchitecture();
    for (const auto& element : elements) {
        if (!isDALVerified(element.element_id)) {
            unverified.push_back(element.element_id);
        }
    }

    return unverified;
}

void DALAllocationDocumentation::defineObjectiveMapping(const DALObjectiveMapping& mapping) {
    objective_mappings_.push_back(mapping);
}

std::vector<DALObjectiveMapping> DALAllocationDocumentation::getObjectivesForDAL(
    DesignAssuranceLevel dal, const std::string& standard) const {

    std::vector<DALObjectiveMapping> objectives;

    for (const auto& mapping : objective_mappings_) {
        if (mapping.dal_level == dal && mapping.standard == standard && mapping.is_required) {
            objectives.push_back(mapping);
        }
    }

    return objectives;
}

std::vector<DALObjectiveMapping> DALAllocationDocumentation::getApplicableObjectives(
    const std::string& element_id) const {

    try {
        auto element = integration_->getArchitectureElement(element_id);

        // Determine standard based on element type
        std::string standard = (element.element_type.find("software") != std::string::npos)
                              ? "DO-178C" : "DO-254";

        return getObjectivesForDAL(element.allocated_dal, standard);

    } catch (const std::exception& e) {
        Logger::warning("Could not get objectives for element " + element_id + ": " + e.what());
        return std::vector<DALObjectiveMapping>();
    }
}

DALAllocationStatistics DALAllocationDocumentation::calculateStatistics() const {
    DALAllocationStatistics stats;
    stats.total_elements = 0;
    stats.elements_with_justification = 0;
    stats.conservative_allocations = 0;
    stats.inheritance_violations = 0;

    auto elements = integration_->getSystemArchitecture();
    stats.total_elements = elements.size();

    for (const auto& element : elements) {
        // Count by DAL
        stats.element_count_by_dal[element.allocated_dal]++;

        // Count by type
        if (element.element_type.find("software") != std::string::npos) {
            stats.software_components_by_dal[element.allocated_dal]++;
        } else if (element.element_type.find("hardware") != std::string::npos) {
            stats.hardware_components_by_dal[element.allocated_dal]++;
        }

        // Check justification
        if (justifications_.find(element.element_id) != justifications_.end()) {
            stats.elements_with_justification++;

            auto justification = justifications_.at(element.element_id);
            if (justification.is_conservative) {
                stats.conservative_allocations++;
            }
        }

        // Map functions to DAL
        for (const auto& function : element.implements_functions) {
            stats.function_to_dal_map[function] = element.allocated_dal;
        }
    }

    // Count inheritance violations
    auto violations = findInheritanceViolations();
    stats.inheritance_violations = violations.size();

    return stats;
}

std::vector<std::string> DALAllocationDocumentation::performDALConsistencyCheck() const {
    std::vector<std::string> issues;

    auto elements = integration_->getSystemArchitecture();

    for (const auto& element : elements) {
        // Check consistency with failure conditions
        if (!checkDALConsistencyWithFailureConditions(element.element_id)) {
            issues.push_back("Element " + element.element_id +
                           " DAL inconsistent with failure conditions");
        }

        // Check consistency with interfaces
        if (!checkDALConsistencyWithInterfaces(element.element_id)) {
            issues.push_back("Element " + element.element_id +
                           " DAL inconsistent with interface requirements");
        }

        // Check consistency with dependencies
        if (!checkDALConsistencyWithDependencies(element.element_id)) {
            issues.push_back("Element " + element.element_id +
                           " DAL inconsistent with dependencies");
        }
    }

    return issues;
}

std::vector<std::pair<std::string, std::string>> DALAllocationDocumentation::findDALMismatches() const {
    std::vector<std::pair<std::string, std::string>> mismatches;

    auto elements = integration_->getSystemArchitecture();

    for (const auto& element : elements) {
        auto derived_dal = deriveDALFromFailureConditions(element.element_id);

        if (element.allocated_dal != derived_dal) {
            std::string mismatch_desc = "Allocated: " + dalToString(element.allocated_dal) +
                                       ", Derived: " + dalToString(derived_dal);
            mismatches.push_back({element.element_id, mismatch_desc});
        }
    }

    return mismatches;
}

bool DALAllocationDocumentation::generateDALAllocationReport(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create DAL allocation report: " + output_file);
        return false;
    }

    file << "DEVELOPMENT ASSURANCE LEVEL (DAL) ALLOCATION REPORT\n";
    file << "===================================================\n";
    file << "Project: " << project_name_ << "\n";
    file << "Generated: " << generateTimestamp() << "\n";
    file << "Standard: ARP4754A\n\n";

    // Summary Statistics
    auto stats = calculateStatistics();

    file << "SUMMARY STATISTICS\n";
    file << "------------------\n";
    file << "Total System Elements: " << stats.total_elements << "\n";
    file << "Elements with Justification: " << stats.elements_with_justification << "\n";
    file << "Conservative Allocations: " << stats.conservative_allocations << "\n";
    file << "Inheritance Violations: " << stats.inheritance_violations << "\n\n";

    file << "DAL DISTRIBUTION\n";
    file << "----------------\n";
    for (const auto& dal_count : stats.element_count_by_dal) {
        file << "DAL " << dalToString(dal_count.first) << ": " << dal_count.second << " elements\n";
    }
    file << "\n";

    // Detailed Allocations
    file << "DETAILED DAL ALLOCATIONS\n";
    file << "------------------------\n";

    auto elements = integration_->getSystemArchitecture();

    for (const auto& element : elements) {
        file << "\nElement: " << element.element_name << " (" << element.element_id << ")\n";
        file << "Type: " << element.element_type << "\n";
        file << "Allocated DAL: " << dalToString(element.allocated_dal) << "\n";

        auto derived_dal = deriveDALFromFailureConditions(element.element_id);
        file << "Derived DAL: " << dalToString(derived_dal) << "\n";

        if (element.allocated_dal < derived_dal) {
            file << "Status: CONSERVATIVE (allocated DAL is more stringent)\n";
        } else if (element.allocated_dal > derived_dal) {
            file << "Status: ERROR - Insufficient DAL allocation\n";
        } else {
            file << "Status: MATCHES derived requirement\n";
        }

        // Justification
        auto just_it = justifications_.find(element.element_id);
        if (just_it != justifications_.end()) {
            file << "Justification: " << just_it->second.allocation_rationale << "\n";
            file << "Approved by: " << just_it->second.approved_by << "\n";
        } else {
            file << "Justification: *** MISSING ***\n";
        }

        // Associated failure conditions
        file << "Associated Failure Conditions:\n";
        auto all_fc = ssa_->getFailureConditions();
        for (const auto& fc : all_fc) {
            for (const auto& cause : fc.causes) {
                if (cause.find(element.element_id) != std::string::npos) {
                    file << "  - " << fc.id << ": " << fc.description << " (";

                    switch (fc.category) {
                        case safety::FailureConditionCategory::CATASTROPHIC:
                            file << "Catastrophic"; break;
                        case safety::FailureConditionCategory::HAZARDOUS:
                            file << "Hazardous"; break;
                        case safety::FailureConditionCategory::MAJOR:
                            file << "Major"; break;
                        case safety::FailureConditionCategory::MINOR:
                            file << "Minor"; break;
                        case safety::FailureConditionCategory::NO_SAFETY_EFFECT:
                            file << "No Safety Effect"; break;
                    }
                    file << ")\n";
                    break;
                }
            }
        }

        // Functions implemented
        file << "Implements Functions:\n";
        for (const auto& func : element.implements_functions) {
            file << "  - " << func << "\n";
        }
    }

    // Consistency Check Results
    file << "\nCONSISTENCY CHECK RESULTS\n";
    file << "-------------------------\n";
    auto issues = performDALConsistencyCheck();
    if (issues.empty()) {
        file << "All DAL allocations are consistent.\n";
    } else {
        file << "Found " << issues.size() << " consistency issues:\n";
        for (const auto& issue : issues) {
            file << "  - " << issue << "\n";
        }
    }

    // Mismatches
    file << "\nDAL ALLOCATION MISMATCHES\n";
    file << "-------------------------\n";
    auto mismatches = findDALMismatches();
    if (mismatches.empty()) {
        file << "No mismatches found.\n";
    } else {
        for (const auto& mismatch : mismatches) {
            file << "Element " << mismatch.first << ": " << mismatch.second << "\n";
        }
    }

    file.close();
    Logger::info("Generated DAL allocation report: " + output_file);
    return true;
}

bool DALAllocationDocumentation::generateDALJustificationMatrix(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create DAL justification matrix: " + output_file);
        return false;
    }

    file << "DAL JUSTIFICATION MATRIX\n";
    file << "========================\n";
    file << "Generated: " << generateTimestamp() << "\n\n";

    // CSV format for easy import
    file << "Element ID,Element Name,Allocated DAL,Derived DAL,Conservative,Rationale,";
    file << "Failure Conditions,Mitigations,Approved By,Approval Date\n";

    auto elements = integration_->getSystemArchitecture();

    for (const auto& element : elements) {
        file << element.element_id << ",";
        file << "\"" << element.element_name << "\",";
        file << dalToString(element.allocated_dal) << ",";

        auto derived_dal = deriveDALFromFailureConditions(element.element_id);
        file << dalToString(derived_dal) << ",";

        auto just_it = justifications_.find(element.element_id);
        if (just_it != justifications_.end()) {
            const auto& just = just_it->second;
            file << (just.is_conservative ? "Yes" : "No") << ",";
            file << "\"" << just.allocation_rationale << "\",";

            // Failure conditions
            file << "\"";
            for (size_t i = 0; i < just.failure_conditions.size(); ++i) {
                if (i > 0) file << "; ";
                file << just.failure_conditions[i];
            }
            file << "\",";

            // Mitigations
            file << "\"";
            for (size_t i = 0; i < just.mitigations.size(); ++i) {
                if (i > 0) file << "; ";
                file << just.mitigations[i];
            }
            file << "\",";

            file << just.approved_by << ",";

            // Format approval date
            auto in_time_t = std::chrono::system_clock::to_time_t(just.approval_date);
            file << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d");
        } else {
            file << "No,";
            file << "\"*** NO JUSTIFICATION ***\",";
            file << "\"\",";
            file << "\"\",";
            file << "N/A,";
            file << "N/A";
        }

        file << "\n";
    }

    file.close();
    Logger::info("Generated DAL justification matrix: " + output_file);
    return true;
}

bool DALAllocationDocumentation::generateDALInheritanceReport(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create DAL inheritance report: " + output_file);
        return false;
    }

    file << "DAL INHERITANCE ANALYSIS REPORT\n";
    file << "===============================\n";
    file << "Generated: " << generateTimestamp() << "\n\n";

    file << "INHERITANCE RULES\n";
    file << "-----------------\n";
    file << "Total Rules Defined: " << inheritance_rules_.size() << "\n";

    int compliant_count = 0;
    int violation_count = 0;

    for (const auto& rule : inheritance_rules_) {
        if (rule.is_compliant) compliant_count++;
        else violation_count++;
    }

    file << "Compliant Rules: " << compliant_count << "\n";
    file << "Violations: " << violation_count << "\n\n";

    // Detailed Rules
    file << "DETAILED INHERITANCE ANALYSIS\n";
    file << "-----------------------------\n";

    for (const auto& rule : inheritance_rules_) {
        file << "\nRule ID: " << rule.rule_id << "\n";
        file << "Parent: " << rule.parent_element_id << " (DAL "
             << dalToString(rule.parent_dal) << ")\n";
        file << "Child: " << rule.child_element_id << " (DAL "
             << dalToString(rule.child_dal) << ")\n";
        file << "Inheritance Type: " << rule.inheritance_type << "\n";
        file << "Status: " << (rule.is_compliant ? "COMPLIANT" : "VIOLATION") << "\n";

        if (!rule.is_compliant) {
            file << "Issue: Child has lower DAL than parent\n";
        }

        file << "Justification: " << rule.justification << "\n";
    }

    // System-wide inheritance check
    file << "\nSYSTEM-WIDE INHERITANCE CHECK\n";
    file << "------------------------------\n";

    auto elements = integration_->getSystemArchitecture();
    std::set<std::pair<std::string, std::string>> checked_pairs;

    for (const auto& parent : elements) {
        for (const auto& interface : parent.interfaces) {
            // Check if interface is another element
            try {
                auto child = integration_->getArchitectureElement(interface);

                auto pair = std::make_pair(parent.element_id, child.element_id);
                if (checked_pairs.find(pair) == checked_pairs.end()) {
                    checked_pairs.insert(pair);

                    bool compliant = checkInheritanceCompliance(parent.element_id, child.element_id);

                    if (!compliant) {
                        file << "\nInheritance Issue Found:\n";
                        file << "  Parent: " << parent.element_name << " (DAL "
                             << dalToString(parent.allocated_dal) << ")\n";
                        file << "  Child: " << child.element_name << " (DAL "
                             << dalToString(child.allocated_dal) << ")\n";
                        file << "  Issue: Child has lower DAL than parent\n";
                    }
                }
            } catch (...) {
                // Interface is not an element, skip
            }
        }
    }

    file.close();
    Logger::info("Generated DAL inheritance report: " + output_file);
    return true;
}

bool DALAllocationDocumentation::generateDALVerificationReport(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create DAL verification report: " + output_file);
        return false;
    }

    file << "DAL VERIFICATION STATUS REPORT\n";
    file << "==============================\n";
    file << "Generated: " << generateTimestamp() << "\n\n";

    auto elements = integration_->getSystemArchitecture();
    auto unverified = getUnverifiedElements();

    file << "SUMMARY\n";
    file << "-------\n";
    file << "Total Elements: " << elements.size() << "\n";
    file << "Verified Elements: " << (elements.size() - unverified.size()) << "\n";
    file << "Unverified Elements: " << unverified.size() << "\n";
    file << "Verification Coverage: " << std::fixed << std::setprecision(1)
         << ((elements.size() - unverified.size()) * 100.0 / elements.size()) << "%\n\n";

    // Verification by DAL
    file << "VERIFICATION BY DAL\n";
    file << "-------------------\n";
    std::map<DesignAssuranceLevel, std::pair<int, int>> dal_verification;

    for (const auto& element : elements) {
        bool verified = isDALVerified(element.element_id);
        dal_verification[element.allocated_dal].first++;
        if (verified) {
            dal_verification[element.allocated_dal].second++;
        }
    }

    for (const auto& dal_stat : dal_verification) {
        file << "DAL " << dalToString(dal_stat.first) << ": ";
        file << dal_stat.second.second << "/" << dal_stat.second.first << " verified (";
        file << std::fixed << std::setprecision(1)
             << (dal_stat.second.second * 100.0 / dal_stat.second.first) << "%)\n";
    }
    file << "\n";

    // Detailed verification status
    file << "DETAILED VERIFICATION STATUS\n";
    file << "----------------------------\n";

    for (const auto& element : elements) {
        file << "\nElement: " << element.element_name << " (" << element.element_id << ")\n";
        file << "DAL: " << dalToString(element.allocated_dal) << "\n";

        auto evidence = getVerificationEvidence(element.element_id);

        if (evidence.empty()) {
            file << "Status: NO VERIFICATION EVIDENCE\n";
        } else {
            file << "Status: " << (isDALVerified(element.element_id) ? "VERIFIED" : "FAILED") << "\n";
            file << "Evidence:\n";

            for (const auto& ev : evidence) {
                file << "  - Type: " << ev.verification_type << "\n";
                file << "    Description: " << ev.verification_description << "\n";
                file << "    Result: " << (ev.passed ? "PASSED" : "FAILED") << "\n";

                if (!ev.findings.empty()) {
                    file << "    Findings: " << ev.findings << "\n";
                }

                file << "    Performed by: " << ev.performed_by << "\n";

                auto in_time_t = std::chrono::system_clock::to_time_t(ev.verification_date);
                file << "    Date: " << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d") << "\n";
            }
        }

        // Required objectives
        auto objectives = getApplicableObjectives(element.element_id);
        if (!objectives.empty()) {
            file << "Required Objectives (" << objectives[0].standard << "):\n";
            for (const auto& obj : objectives) {
                file << "  - " << obj.objective_id << ": " << obj.objective_description << "\n";
                if (obj.with_independence) {
                    file << "    (Requires Independence)\n";
                }
            }
        }
    }

    // Unverified elements summary
    if (!unverified.empty()) {
        file << "\nUNVERIFIED ELEMENTS REQUIRING ATTENTION\n";
        file << "----------------------------------------\n";
        for (const auto& elem_id : unverified) {
            try {
                auto element = integration_->getArchitectureElement(elem_id);
                file << "- " << element.element_name << " (DAL "
                     << dalToString(element.allocated_dal) << ")\n";
            } catch (...) {
                file << "- " << elem_id << "\n";
            }
        }
    }

    file.close();
    Logger::info("Generated DAL verification report: " + output_file);
    return true;
}

bool DALAllocationDocumentation::generateDO178CComplianceMatrix(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create DO-178C compliance matrix: " + output_file);
        return false;
    }

    file << "DO-178C/DO-254 COMPLIANCE MATRIX\n";
    file << "=================================\n";
    file << "Generated: " << generateTimestamp() << "\n\n";

    // Generate matrix for each DAL
    for (auto dal : {DesignAssuranceLevel::DAL_A, DesignAssuranceLevel::DAL_B,
                     DesignAssuranceLevel::DAL_C, DesignAssuranceLevel::DAL_D}) {

        file << "\nDAL " << dalToString(dal) << " OBJECTIVES\n";
        file << std::string(20 + dalToString(dal).length(), '-') << "\n\n";

        // DO-178C objectives
        file << "DO-178C Software Objectives:\n";
        auto sw_objectives = getObjectivesForDAL(dal, "DO-178C");

        if (sw_objectives.empty()) {
            file << "  No specific objectives defined\n";
        } else {
            for (const auto& obj : sw_objectives) {
                file << "  " << obj.objective_id << ": " << obj.objective_description << "\n";
                if (obj.with_independence) {
                    file << "      * Requires Independence\n";
                }
                file << "      Applicable Data: " << obj.applicable_data << "\n";
            }
        }

        // DO-254 objectives
        file << "\nDO-254 Hardware Objectives:\n";
        auto hw_objectives = getObjectivesForDAL(dal, "DO-254");

        if (hw_objectives.empty()) {
            file << "  No specific objectives defined\n";
        } else {
            for (const auto& obj : hw_objectives) {
                file << "  " << obj.objective_id << ": " << obj.objective_description << "\n";
                if (obj.with_independence) {
                    file << "      * Requires Independence\n";
                }
                file << "      Applicable Data: " << obj.applicable_data << "\n";
            }
        }

        // Elements at this DAL
        auto elements_at_dal = integration_->getElementsByDAL(dal);
        if (!elements_at_dal.empty()) {
            file << "\nElements at DAL " << dalToString(dal) << ":\n";
            for (const auto& element : elements_at_dal) {
                file << "  - " << element.element_name << " (" << element.element_type << ")\n";
            }
        }
    }

    // Summary table
    file << "\nOBJECTIVE SUMMARY BY DAL\n";
    file << "========================\n\n";
    file << "Standard | DAL | Required Objectives | With Independence\n";
    file << "---------|-----|-------------------|------------------\n";

    for (auto standard : {"DO-178C", "DO-254"}) {
        for (auto dal : {DesignAssuranceLevel::DAL_A, DesignAssuranceLevel::DAL_B,
                         DesignAssuranceLevel::DAL_C, DesignAssuranceLevel::DAL_D}) {

            auto objectives = getObjectivesForDAL(dal, standard);
            int with_independence = 0;

            for (const auto& obj : objectives) {
                if (obj.with_independence) {
                    with_independence++;
                }
            }

            file << std::setw(8) << standard << " | ";
            file << std::setw(3) << dalToString(dal) << " | ";
            file << std::setw(17) << objectives.size() << " | ";
            file << std::setw(16) << with_independence << "\n";
        }
    }

    file.close();
    Logger::info("Generated DO-178C compliance matrix: " + output_file);
    return true;
}

bool DALAllocationDocumentation::generateDALChangeReport(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create DAL change report: " + output_file);
        return false;
    }

    file << "DAL ALLOCATION CHANGE HISTORY REPORT\n";
    file << "====================================\n";
    file << "Generated: " << generateTimestamp() << "\n\n";

    file << "SUMMARY\n";
    file << "-------\n";
    file << "Total Change Requests: " << change_history_.size() << "\n";

    auto pending = getPendingChanges();
    file << "Pending Approvals: " << pending.size() << "\n";
    file << "Approved Changes: " << (change_history_.size() - pending.size()) << "\n\n";

    // Pending changes
    if (!pending.empty()) {
        file << "PENDING CHANGE REQUESTS\n";
        file << "-----------------------\n";

        for (const auto& change : pending) {
            file << "\nChange ID: " << change.change_id << "\n";
            file << "Element: " << change.element_id << "\n";
            file << "Current DAL: " << dalToString(change.previous_dal) << "\n";
            file << "Requested DAL: " << dalToString(change.new_dal) << "\n";
            file << "Reason: " << change.change_reason << "\n";
            file << "Impact Analysis: " << change.impact_analysis << "\n";
            file << "Requested By: " << change.requested_by << "\n";

            if (!change.affected_elements.empty()) {
                file << "Affected Elements:\n";
                for (const auto& elem : change.affected_elements) {
                    file << "  - " << elem << "\n";
                }
            }
        }
        file << "\n";
    }

    // Change history
    file << "COMPLETE CHANGE HISTORY\n";
    file << "-----------------------\n";

    // Group by element
    std::map<std::string, std::vector<DALAllocationChange>> changes_by_element;
    for (const auto& change : change_history_) {
        changes_by_element[change.element_id].push_back(change);
    }

    for (const auto& elem_changes : changes_by_element) {
        file << "\nElement: " << elem_changes.first << "\n";
        file << "Changes:\n";

        for (const auto& change : elem_changes.second) {
            auto in_time_t = std::chrono::system_clock::to_time_t(change.change_date);
            file << "  " << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d") << ": ";
            file << "DAL " << dalToString(change.previous_dal) << " → ";
            file << "DAL " << dalToString(change.new_dal) << " ";
            file << "(" << (change.is_approved ? "Approved" : "Pending") << ")\n";
            file << "    Reason: " << change.change_reason << "\n";
        }
    }

    file.close();
    Logger::info("Generated DAL change report: " + output_file);
    return true;
}

bool DALAllocationDocumentation::generateComprehensiveDALDocumentation(const std::string& output_dir) {
    // Create comprehensive documentation package
    bool success = true;

    success &= generateDALAllocationReport(output_dir + "/DAL_Allocation_Report.txt");
    success &= generateDALJustificationMatrix(output_dir + "/DAL_Justification_Matrix.csv");
    success &= generateDALInheritanceReport(output_dir + "/DAL_Inheritance_Analysis.txt");
    success &= generateDALVerificationReport(output_dir + "/DAL_Verification_Status.txt");
    success &= generateDO178CComplianceMatrix(output_dir + "/DO178C_DO254_Compliance_Matrix.txt");
    success &= generateDALChangeReport(output_dir + "/DAL_Change_History.txt");

    if (success) {
        // Generate index file
        std::ofstream index(output_dir + "/DAL_Documentation_Index.txt");
        if (index.is_open()) {
            index << "DAL ALLOCATION DOCUMENTATION PACKAGE\n";
            index << "====================================\n";
            index << "Generated: " << generateTimestamp() << "\n\n";
            index << "This package contains:\n";
            index << "1. DAL_Allocation_Report.txt - Complete DAL allocation analysis\n";
            index << "2. DAL_Justification_Matrix.csv - Justification for all allocations\n";
            index << "3. DAL_Inheritance_Analysis.txt - Parent-child DAL relationships\n";
            index << "4. DAL_Verification_Status.txt - Verification evidence summary\n";
            index << "5. DO178C_DO254_Compliance_Matrix.txt - Standard compliance mapping\n";
            index << "6. DAL_Change_History.txt - Configuration management history\n";
            index.close();
        }
    }

    Logger::info("Generated comprehensive DAL documentation in: " + output_dir);
    return success;
}

bool DALAllocationDocumentation::exportDALData(const std::string& file_path) const {
    Json::Value root;

    // Export justifications
    Json::Value justifications(Json::objectValue);
    for (const auto& just_pair : justifications_) {
        Json::Value just;
        const auto& j = just_pair.second;
        just["justification_id"] = j.justification_id;
        just["element_id"] = j.element_id;
        just["element_name"] = j.element_name;
        just["allocated_dal"] = static_cast<int>(j.allocated_dal);
        just["derived_dal"] = static_cast<int>(j.derived_dal);
        just["allocation_rationale"] = j.allocation_rationale;
        just["is_conservative"] = j.is_conservative;
        just["approved_by"] = j.approved_by;

        Json::Value fc_array(Json::arrayValue);
        for (const auto& fc : j.failure_conditions) {
            fc_array.append(fc);
        }
        just["failure_conditions"] = fc_array;

        Json::Value mit_array(Json::arrayValue);
        for (const auto& mit : j.mitigations) {
            mit_array.append(mit);
        }
        just["mitigations"] = mit_array;

        justifications[j.element_id] = just;
    }
    root["justifications"] = justifications;

    // Export inheritance rules
    Json::Value inheritance(Json::arrayValue);
    for (const auto& rule : inheritance_rules_) {
        Json::Value r;
        r["rule_id"] = rule.rule_id;
        r["parent_element_id"] = rule.parent_element_id;
        r["child_element_id"] = rule.child_element_id;
        r["parent_dal"] = static_cast<int>(rule.parent_dal);
        r["child_dal"] = static_cast<int>(rule.child_dal);
        r["inheritance_type"] = rule.inheritance_type;
        r["justification"] = rule.justification;
        r["is_compliant"] = rule.is_compliant;
        inheritance.append(r);
    }
    root["inheritance_rules"] = inheritance;

    // Export change history
    Json::Value changes(Json::arrayValue);
    for (const auto& change : change_history_) {
        Json::Value c;
        c["change_id"] = change.change_id;
        c["element_id"] = change.element_id;
        c["previous_dal"] = static_cast<int>(change.previous_dal);
        c["new_dal"] = static_cast<int>(change.new_dal);
        c["change_reason"] = change.change_reason;
        c["impact_analysis"] = change.impact_analysis;
        c["requested_by"] = change.requested_by;
        c["approved_by"] = change.approved_by;
        c["is_approved"] = change.is_approved;
        changes.append(c);
    }
    root["change_history"] = changes;

    // Export configuration
    root["project_name"] = project_name_;
    root["allow_dal_downgrade"] = allow_dal_downgrade_;
    root["require_justification"] = require_justification_;

    std::ofstream file(file_path);
    if (!file.is_open()) {
        Logger::error("Failed to export DAL data: " + file_path);
        return false;
    }

    file << root;
    file.close();

    Logger::info("Exported DAL data to: " + file_path);
    return true;
}

bool DALAllocationDocumentation::importDALData(const std::string& file_path) {
    std::ifstream file(file_path);
    if (!file.is_open()) {
        Logger::error("Failed to import DAL data: " + file_path);
        return false;
    }

    Json::Value root;
    file >> root;
    file.close();

    // Clear existing data
    justifications_.clear();
    inheritance_rules_.clear();
    change_history_.clear();
    verification_evidence_.clear();

    // Import justifications
    if (root.isMember("justifications")) {
        const Json::Value& justs = root["justifications"];
        for (const auto& member : justs.getMemberNames()) {
            const Json::Value& j = justs[member];
            DALJustification just;
            just.justification_id = j["justification_id"].asString();
            just.element_id = j["element_id"].asString();
            just.element_name = j["element_name"].asString();
            just.allocated_dal = static_cast<DesignAssuranceLevel>(j["allocated_dal"].asInt());
            just.derived_dal = static_cast<DesignAssuranceLevel>(j["derived_dal"].asInt());
            just.allocation_rationale = j["allocation_rationale"].asString();
            just.is_conservative = j["is_conservative"].asBool();
            just.approved_by = j["approved_by"].asString();

            if (j.isMember("failure_conditions")) {
                for (const auto& fc : j["failure_conditions"]) {
                    just.failure_conditions.push_back(fc.asString());
                }
            }

            if (j.isMember("mitigations")) {
                for (const auto& mit : j["mitigations"]) {
                    just.mitigations.push_back(mit.asString());
                }
            }

            addDALJustification(just);
        }
    }

    // Import configuration
    if (root.isMember("project_name")) {
        project_name_ = root["project_name"].asString();
    }
    if (root.isMember("allow_dal_downgrade")) {
        allow_dal_downgrade_ = root["allow_dal_downgrade"].asBool();
    }
    if (root.isMember("require_justification")) {
        require_justification_ = root["require_justification"].asBool();
    }

    Logger::info("Imported DAL data from: " + file_path);
    return true;
}

bool DALAllocationDocumentation::validateAllDALAllocations() const {
    auto elements = integration_->getSystemArchitecture();

    for (const auto& element : elements) {
        if (!validateDALAllocation(element.element_id)) {
            return false;
        }
    }

    return true;
}

bool DALAllocationDocumentation::validateDALInheritance() const {
    auto violations = findInheritanceViolations();
    return violations.empty();
}

bool DALAllocationDocumentation::validateDALCompleteness() const {
    // Check all elements have justification
    if (require_justification_) {
        auto elements = integration_->getSystemArchitecture();
        for (const auto& element : elements) {
            if (justifications_.find(element.element_id) == justifications_.end()) {
                Logger::warning("Element " + element.element_id + " lacks DAL justification");
                return false;
            }
        }
    }

    // Check all elements are verified
    auto unverified = getUnverifiedElements();
    if (!unverified.empty()) {
        Logger::warning(std::to_string(unverified.size()) + " elements are unverified");
        return false;
    }

    return true;
}

// Private helper methods

std::string DALAllocationDocumentation::generateTimestamp() const {
    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);

    std::stringstream ss;
    ss << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

std::string DALAllocationDocumentation::dalToString(DesignAssuranceLevel dal) const {
    switch (dal) {
        case DesignAssuranceLevel::DAL_A: return "A";
        case DesignAssuranceLevel::DAL_B: return "B";
        case DesignAssuranceLevel::DAL_C: return "C";
        case DesignAssuranceLevel::DAL_D: return "D";
        case DesignAssuranceLevel::DAL_E: return "E";
        default: return "Unknown";
    }
}

DesignAssuranceLevel DALAllocationDocumentation::getHighestDALFromFailureConditions(
    const std::vector<std::string>& fc_ids) const {

    DesignAssuranceLevel highest_dal = DesignAssuranceLevel::DAL_E;
    auto all_fc = ssa_->getFailureConditions();

    for (const auto& fc_id : fc_ids) {
        for (const auto& fc : all_fc) {
            if (fc.id == fc_id) {
                DesignAssuranceLevel required_dal;

                switch (fc.category) {
                    case safety::FailureConditionCategory::CATASTROPHIC:
                        required_dal = DesignAssuranceLevel::DAL_A;
                        break;
                    case safety::FailureConditionCategory::HAZARDOUS:
                        required_dal = DesignAssuranceLevel::DAL_B;
                        break;
                    case safety::FailureConditionCategory::MAJOR:
                        required_dal = DesignAssuranceLevel::DAL_C;
                        break;
                    case safety::FailureConditionCategory::MINOR:
                        required_dal = DesignAssuranceLevel::DAL_D;
                        break;
                    case safety::FailureConditionCategory::NO_SAFETY_EFFECT:
                        required_dal = DesignAssuranceLevel::DAL_E;
                        break;
                }

                if (required_dal < highest_dal) {
                    highest_dal = required_dal;
                }
                break;
            }
        }
    }

    return highest_dal;
}

bool DALAllocationDocumentation::isValidDALTransition(DesignAssuranceLevel from_dal,
                                                      DesignAssuranceLevel to_dal) const {
    // Check if transition is allowed based on configuration
    if (allow_dal_downgrade_) {
        return true;
    }

    // Otherwise, only allow same or higher DAL
    return to_dal <= from_dal;
}

std::vector<std::string> DALAllocationDocumentation::getAffectedElements(const std::string& element_id) const {
    std::vector<std::string> affected;

    // Find elements that depend on this element
    auto elements = integration_->getSystemArchitecture();

    for (const auto& elem : elements) {
        for (const auto& interface : elem.interfaces) {
            if (interface == element_id) {
                affected.push_back(elem.element_id);
            }
        }
    }

    return affected;
}

bool DALAllocationDocumentation::checkDALConsistencyWithFailureConditions(const std::string& element_id) const {
    try {
        auto element = integration_->getArchitectureElement(element_id);
        auto derived_dal = deriveDALFromFailureConditions(element_id);

        // Allocated DAL must be at least as stringent as derived
        return element.allocated_dal <= derived_dal;

    } catch (const std::exception& e) {
        Logger::error("DAL consistency check failed: " + std::string(e.what()));
        return false;
    }
}

bool DALAllocationDocumentation::checkDALConsistencyWithInterfaces(const std::string& element_id) const {
    try {
        auto element = integration_->getArchitectureElement(element_id);

        // Check all interface requirements
        auto interface_reqs = ssa_->getInterfaceRequirements();

        for (const auto& req : interface_reqs) {
            if (req.source_system == element_id || req.target_system == element_id) {
                // Derive DAL from interface failure impact
                DesignAssuranceLevel required_dal;

                switch (req.impact_if_failed) {
                    case safety::FailureConditionCategory::CATASTROPHIC:
                        required_dal = DesignAssuranceLevel::DAL_A;
                        break;
                    case safety::FailureConditionCategory::HAZARDOUS:
                        required_dal = DesignAssuranceLevel::DAL_B;
                        break;
                    case safety::FailureConditionCategory::MAJOR:
                        required_dal = DesignAssuranceLevel::DAL_C;
                        break;
                    case safety::FailureConditionCategory::MINOR:
                        required_dal = DesignAssuranceLevel::DAL_D;
                        break;
                    case safety::FailureConditionCategory::NO_SAFETY_EFFECT:
                        required_dal = DesignAssuranceLevel::DAL_E;
                        break;
                }

                if (element.allocated_dal > required_dal) {
                    return false;
                }
            }
        }

        return true;

    } catch (const std::exception& e) {
        Logger::error("Interface consistency check failed: " + std::string(e.what()));
        return false;
    }
}

bool DALAllocationDocumentation::checkDALConsistencyWithDependencies(const std::string& element_id) const {
    try {
        auto element = integration_->getArchitectureElement(element_id);

        // Check all elements that depend on this one
        auto affected = getAffectedElements(element_id);

        for (const auto& dependent_id : affected) {
            auto dependent = integration_->getArchitectureElement(dependent_id);

            // If dependent has higher criticality, this element should match
            if (dependent.allocated_dal < element.allocated_dal && !allow_dal_downgrade_) {
                return false;
            }
        }

        return true;

    } catch (const std::exception& e) {
        Logger::error("Dependency consistency check failed: " + std::string(e.what()));
        return false;
    }
}

void DALAllocationDocumentation::initializeStandardObjectives() {
    // Initialize standard DO-178C objectives
    // This is a simplified set - real implementation would have complete objectives

    // DAL A objectives
    objective_mappings_.push_back({
        DesignAssuranceLevel::DAL_A,
        "DO-178C",
        "A-1",
        "Software requirements are accurate and complete",
        true,
        false,
        "Software Requirements Data"
    });

    objective_mappings_.push_back({
        DesignAssuranceLevel::DAL_A,
        "DO-178C",
        "A-7",
        "Source code complies with software architecture",
        true,
        true,
        "Source Code and Architecture"
    });

    // DAL B objectives
    objective_mappings_.push_back({
        DesignAssuranceLevel::DAL_B,
        "DO-178C",
        "A-1",
        "Software requirements are accurate and complete",
        true,
        false,
        "Software Requirements Data"
    });

    // DO-254 objectives
    objective_mappings_.push_back({
        DesignAssuranceLevel::DAL_A,
        "DO-254",
        "1",
        "Hardware requirements capture system requirements",
        true,
        false,
        "Hardware Requirements Data"
    });
}

// Factory implementations

std::unique_ptr<DALAllocationDocumentation> DALAllocationFactory::createAutopilotDALAllocation(
    std::shared_ptr<safety::SystemSafetyAssessment> ssa,
    std::shared_ptr<safety::ARP4754ASSAIntegration> integration) {

    auto doc = std::make_unique<DALAllocationDocumentation>(ssa, integration);

    addStandardJustifications(*doc);
    addStandardInheritanceRules(*doc);
    addDO178CObjectives(*doc);
    addDO254Objectives(*doc);

    return doc;
}

void DALAllocationFactory::addStandardJustifications(DALAllocationDocumentation& doc) {
    // Add standard justifications for autopilot components

    DALJustification fcc_just = {
        "JUST-001",
        "FCC-A",
        "Flight Control Computer Channel A",
        DesignAssuranceLevel::DAL_A,
        DesignAssuranceLevel::DAL_A,
        "FCC controls primary flight surfaces; loss could be catastrophic",
        {"FCC-FC-001", "FCC-FC-002"},
        {"Dual redundant channels", "Cross-channel monitoring"},
        false,
        "Chief Safety Engineer",
        std::chrono::system_clock::now()
    };

    doc.addDALJustification(fcc_just);
}

void DALAllocationFactory::addStandardInheritanceRules(DALAllocationDocumentation& doc) {
    // Add standard inheritance rules

    DALInheritanceRule fcc_sensor_rule = {
        "INH-001",
        "FCC-A",
        "SENSOR-IF",
        DesignAssuranceLevel::DAL_A,
        DesignAssuranceLevel::DAL_B,
        "derived",
        "Sensor interface has lower criticality due to voting logic",
        true
    };

    doc.defineInheritanceRule(fcc_sensor_rule);
}

void DALAllocationFactory::addDO178CObjectives(DALAllocationDocumentation& doc) {
    // This would add complete DO-178C objective set
    // Simplified for this implementation
}

void DALAllocationFactory::addDO254Objectives(DALAllocationDocumentation& doc) {
    // This would add complete DO-254 objective set
    // Simplified for this implementation
}

// Analyzer implementations

std::map<std::string, std::string> DALAllocationAnalyzer::analyzeCompleteness(
    const DALAllocationDocumentation& doc) {

    std::map<std::string, std::string> results;

    auto stats = doc.calculateStatistics();

    results["Total Elements"] = std::to_string(stats.total_elements);
    results["Elements with Justification"] = std::to_string(stats.elements_with_justification);
    results["Justification Coverage"] = std::to_string(
        stats.total_elements > 0 ?
        (stats.elements_with_justification * 100 / stats.total_elements) : 0) + "%";

    results["Conservative Allocations"] = std::to_string(stats.conservative_allocations);
    results["Inheritance Violations"] = std::to_string(stats.inheritance_violations);

    return results;
}

std::vector<std::string> DALAllocationAnalyzer::analyzeConsistency(
    const DALAllocationDocumentation& doc) {

    return doc.performDALConsistencyCheck();
}

std::pair<DesignAssuranceLevel, std::string> DALAllocationAnalyzer::recommendDAL(
    const DALAllocationDocumentation& doc,
    const std::string& element_id) {

    auto derived_dal = doc.deriveDALFromFailureConditions(element_id);

    std::string justification = "Based on associated failure conditions";

    return {derived_dal, justification};
}

std::map<std::string, double> DALAllocationAnalyzer::analyzeCostImpact(
    const DALAllocationDocumentation& doc) {

    std::map<std::string, double> cost_impact;

    auto stats = doc.calculateStatistics();

    // Simplified cost model (relative units)
    std::map<DesignAssuranceLevel, double> dal_cost_factor = {
        {DesignAssuranceLevel::DAL_A, 1.0},
        {DesignAssuranceLevel::DAL_B, 0.8},
        {DesignAssuranceLevel::DAL_C, 0.6},
        {DesignAssuranceLevel::DAL_D, 0.4},
        {DesignAssuranceLevel::DAL_E, 0.2}
    };

    double total_cost = 0.0;

    for (const auto& dal_count : stats.element_count_by_dal) {
        double cost = dal_count.second * dal_cost_factor[dal_count.first];
        cost_impact["DAL " + std::to_string(static_cast<int>(dal_count.first))] = cost;
        total_cost += cost;
    }

    cost_impact["Total Relative Cost"] = total_cost;

    return cost_impact;
}

} // namespace certification
} // namespace ap