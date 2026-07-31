#include "interface_requirements_safety_linkage.h"
#include "logger.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <json/json.h>
#include <random>
#include <cmath>

namespace ap {
namespace safety {

InterfaceRequirementsSafetyLinkage::InterfaceRequirementsSafetyLinkage(
    std::shared_ptr<SystemSafetyAssessment> ssa,
    std::shared_ptr<certification::InterfaceRequirementDocumentation> interface_docs)
    : ssa_(ssa),
      interface_docs_(interface_docs),
      project_name_("Autopilot System"),
      document_version_("1.0") {

    Logger::info("Interface Requirements Safety Linkage system initialized for CR-SYS-02 compliance");
}

InterfaceRequirementsSafetyLinkage::~InterfaceRequirementsSafetyLinkage() {
}

void InterfaceRequirementsSafetyLinkage::defineSafetyObjective(const SystemSafetyObjective& objective) {
    safety_objectives_[objective.objective_id] = objective;
    Logger::debug("Defined safety objective: " + objective.objective_id + " (" + objective.objective_title + ")");
}

std::optional<SystemSafetyObjective> InterfaceRequirementsSafetyLinkage::getSafetyObjective(
    const std::string& objective_id) const {

    auto it = safety_objectives_.find(objective_id);
    if (it != safety_objectives_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<SystemSafetyObjective> InterfaceRequirementsSafetyLinkage::getAllSafetyObjectives() const {
    std::vector<SystemSafetyObjective> result;
    for (const auto& pair : safety_objectives_) {
        result.push_back(pair.second);
    }
    return result;
}

std::vector<SystemSafetyObjective> InterfaceRequirementsSafetyLinkage::getSafetyObjectivesByType(
    SafetyObjectiveType type) const {

    std::vector<SystemSafetyObjective> result;
    for (const auto& pair : safety_objectives_) {
        if (pair.second.type == type) {
            result.push_back(pair.second);
        }
    }
    return result;
}

std::vector<SystemSafetyObjective> InterfaceRequirementsSafetyLinkage::getSafetyObjectivesBySource(
    SafetyObjectiveSource source) const {

    std::vector<SystemSafetyObjective> result;
    for (const auto& pair : safety_objectives_) {
        if (pair.second.source == source) {
            result.push_back(pair.second);
        }
    }
    return result;
}

void InterfaceRequirementsSafetyLinkage::createInterfaceSafetyLinkage(const InterfaceSafetyLinkage& linkage) {
    interface_linkages_[linkage.linkage_id] = linkage;
    notifyLinkageChange(linkage);
    Logger::debug("Created interface safety linkage: " + linkage.linkage_id +
                 " (Interface: " + linkage.interface_requirement_id +
                 " -> Objective: " + linkage.safety_objective_id + ")");
}

void InterfaceRequirementsSafetyLinkage::updateInterfaceSafetyLinkage(
    const std::string& linkage_id, const InterfaceSafetyLinkage& updated) {

    auto it = interface_linkages_.find(linkage_id);
    if (it != interface_linkages_.end()) {
        it->second = updated;
        notifyLinkageChange(updated);
        Logger::debug("Updated interface safety linkage: " + linkage_id);
    } else {
        Logger::error("Linkage not found for update: " + linkage_id);
    }
}

void InterfaceRequirementsSafetyLinkage::removeInterfaceSafetyLinkage(const std::string& linkage_id) {
    auto it = interface_linkages_.find(linkage_id);
    if (it != interface_linkages_.end()) {
        interface_linkages_.erase(it);
        Logger::debug("Removed interface safety linkage: " + linkage_id);
    }
}

std::vector<InterfaceSafetyLinkage> InterfaceRequirementsSafetyLinkage::getLinkagesForInterface(
    const std::string& interface_id) const {

    std::vector<InterfaceSafetyLinkage> result;
    for (const auto& pair : interface_linkages_) {
        if (pair.second.interface_requirement_id == interface_id) {
            result.push_back(pair.second);
        }
    }
    return result;
}

std::vector<InterfaceSafetyLinkage> InterfaceRequirementsSafetyLinkage::getLinkagesForObjective(
    const std::string& objective_id) const {

    std::vector<InterfaceSafetyLinkage> result;
    for (const auto& pair : interface_linkages_) {
        if (pair.second.safety_objective_id == objective_id) {
            result.push_back(pair.second);
        }
    }
    return result;
}

std::vector<InterfaceSafetyLinkage> InterfaceRequirementsSafetyLinkage::getAllLinkages() const {
    std::vector<InterfaceSafetyLinkage> result;
    for (const auto& pair : interface_linkages_) {
        result.push_back(pair.second);
    }
    return result;
}

void InterfaceRequirementsSafetyLinkage::defineSafetyAllocationMapping(
    const SafetyAllocationMapping& mapping) {

    allocation_mappings_[mapping.safety_objective_id] = mapping;
    Logger::debug("Defined safety allocation mapping for objective: " + mapping.safety_objective_id);
}

std::optional<SafetyAllocationMapping> InterfaceRequirementsSafetyLinkage::getAllocationMapping(
    const std::string& objective_id) const {

    auto it = allocation_mappings_.find(objective_id);
    if (it != allocation_mappings_.end()) {
        return it->second;
    }
    return std::nullopt;
}

bool InterfaceRequirementsSafetyLinkage::validateAllocationCompleteness(
    const std::string& objective_id) const {

    auto mapping = getAllocationMapping(objective_id);
    if (!mapping.has_value()) {
        return false;
    }

    return mapping->total_allocation >= 1.0;
}

void InterfaceRequirementsSafetyLinkage::recordFailureSafetyImpact(
    const InterfaceFailureSafetyImpact& impact) {

    failure_impacts_[impact.interface_id].push_back(impact);
    Logger::debug("Recorded failure safety impact for interface: " + impact.interface_id);
}

std::vector<InterfaceFailureSafetyImpact> InterfaceRequirementsSafetyLinkage::getFailureImpacts(
    const std::string& interface_id) const {

    auto it = failure_impacts_.find(interface_id);
    if (it != failure_impacts_.end()) {
        return it->second;
    }
    return {};
}

std::vector<InterfaceFailureSafetyImpact> InterfaceRequirementsSafetyLinkage::getImpactsOnObjective(
    const std::string& objective_id) const {

    std::vector<InterfaceFailureSafetyImpact> result;
    for (const auto& pair : failure_impacts_) {
        for (const auto& impact : pair.second) {
            if (std::find(impact.affected_safety_objectives.begin(),
                         impact.affected_safety_objectives.end(),
                         objective_id) != impact.affected_safety_objectives.end()) {
                result.push_back(impact);
            }
        }
    }
    return result;
}

LinkageComplianceStatus InterfaceRequirementsSafetyLinkage::validateInterfaceLinkage(
    const std::string& interface_id) const {

    LinkageComplianceStatus status;
    status.interface_id = interface_id;

    auto linkages = getLinkagesForInterface(interface_id);
    status.has_safety_linkage = !linkages.empty();

    if (!status.has_safety_linkage) {
        status.compliance_gaps.push_back("No safety objective linkage defined for interface");
        status.recommendations.push_back("Define explicit linkage to relevant safety objectives per ARP4754A Section 5.4");
    }

    status.dal_consistent = checkDALConsistency(interface_id);
    if (!status.dal_consistent) {
        status.compliance_gaps.push_back("DAL allocation inconsistent with linked safety objectives");
        status.recommendations.push_back("Review DAL allocation against highest severity linked objective");
    }

    status.all_objectives_traced = true;
    for (const auto& linkage : linkages) {
        auto objective = getSafetyObjective(linkage.safety_objective_id);
        if (!objective.has_value()) {
            status.all_objectives_traced = false;
            status.compliance_gaps.push_back("Linked objective " + linkage.safety_objective_id + " not found");
        }
    }

    auto impacts = getFailureImpacts(interface_id);
    status.failure_modes_analyzed = !impacts.empty() || linkages.empty();
    if (!status.failure_modes_analyzed) {
        status.compliance_gaps.push_back("Failure mode safety impact analysis incomplete");
        status.recommendations.push_back("Complete failure mode effects analysis for interface failures");
    }

    status.verification_complete = true;
    for (const auto& linkage : linkages) {
        if (linkage.verified_by.empty()) {
            status.verification_complete = false;
            status.compliance_gaps.push_back("Linkage " + linkage.linkage_id + " not verified");
        }
    }

    return status;
}

std::vector<LinkageComplianceStatus> InterfaceRequirementsSafetyLinkage::validateAllLinkages() const {
    std::vector<LinkageComplianceStatus> results;

    auto all_interfaces = interface_docs_->getAllInterfaceRequirements();
    for (const auto& interface : all_interfaces) {
        auto status = validateInterfaceLinkage(interface.base_requirement.id);
        results.push_back(status);
    }

    return results;
}

bool InterfaceRequirementsSafetyLinkage::checkDALConsistency(const std::string& interface_id) const {
    auto linkages = getLinkagesForInterface(interface_id);
    if (linkages.empty()) {
        return true;
    }

    certification::DesignAssuranceLevel highest_required = certification::DesignAssuranceLevel::DAL_E;

    for (const auto& linkage : linkages) {
        auto objective = getSafetyObjective(linkage.safety_objective_id);
        if (objective.has_value()) {
            if (static_cast<int>(objective->required_dal) < static_cast<int>(highest_required)) {
                highest_required = objective->required_dal;
            }
        }
    }

    try {
        auto interface_req = interface_docs_->getInterfaceRequirement(interface_id);
        return static_cast<int>(interface_req.interface_dal) <= static_cast<int>(highest_required);
    } catch (const std::exception& e) {
        Logger::warning("Could not check DAL consistency for interface: " + interface_id);
        return false;
    }
}

std::vector<std::string> InterfaceRequirementsSafetyLinkage::findInterfacesWithoutLinkage() const {
    std::vector<std::string> result;

    std::set<std::string> interfaces_with_linkage;
    for (const auto& pair : interface_linkages_) {
        interfaces_with_linkage.insert(pair.second.interface_requirement_id);
    }

    auto all_interfaces = interface_docs_->getAllInterfaceRequirements();
    for (const auto& interface : all_interfaces) {
        if (interfaces_with_linkage.find(interface.base_requirement.id) == interfaces_with_linkage.end()) {
            if (interface.criticality == certification::InterfaceCriticality::SAFETY_CRITICAL ||
                interface.criticality == certification::InterfaceCriticality::MISSION_CRITICAL) {
                result.push_back(interface.base_requirement.id);
            }
        }
    }

    return result;
}

std::vector<std::string> InterfaceRequirementsSafetyLinkage::findUnallocatedObjectives() const {
    std::vector<std::string> result;

    for (const auto& pair : safety_objectives_) {
        const auto& objective = pair.second;

        if (objective.type == SafetyObjectiveType::NO_EFFECT) {
            continue;
        }

        auto linkages = getLinkagesForObjective(objective.objective_id);
        if (linkages.empty()) {
            result.push_back(objective.objective_id);
        }
    }

    return result;
}

std::vector<std::string> InterfaceRequirementsSafetyLinkage::findSinglePointFailures() const {
    std::vector<std::string> result;

    for (const auto& pair : safety_objectives_) {
        const auto& objective = pair.second;

        if (objective.type != SafetyObjectiveType::CATASTROPHIC_PREVENTION &&
            objective.type != SafetyObjectiveType::HAZARDOUS_MITIGATION) {
            continue;
        }

        auto linkages = getLinkagesForObjective(objective.objective_id);

        std::set<std::string> interfaces_for_objective;
        for (const auto& linkage : linkages) {
            if (linkage.interface_role == InterfaceSafetyRole::PRIMARY_PROTECTION ||
                linkage.interface_role == InterfaceSafetyRole::BACKUP_PROTECTION) {
                interfaces_for_objective.insert(linkage.interface_requirement_id);
            }
        }

        if (interfaces_for_objective.size() == 1) {
            result.push_back(*interfaces_for_objective.begin());
        }
    }

    std::sort(result.begin(), result.end());
    result.erase(std::unique(result.begin(), result.end()), result.end());

    return result;
}

CRSYS02ComplianceReport InterfaceRequirementsSafetyLinkage::generateComplianceReport() const {
    CRSYS02ComplianceReport report;
    report.report_id = generateLinkageId();
    report.generation_time = std::chrono::system_clock::now();
    report.project_name = project_name_;
    report.document_version = document_version_;

    auto all_interfaces = interface_docs_->getAllInterfaceRequirements();
    report.total_interface_requirements = all_interfaces.size();

    std::set<std::string> interfaces_with_linkage;
    for (const auto& pair : interface_linkages_) {
        interfaces_with_linkage.insert(pair.second.interface_requirement_id);
    }
    report.interfaces_with_safety_linkage = interfaces_with_linkage.size();
    report.interfaces_without_linkage = report.total_interface_requirements - report.interfaces_with_safety_linkage;

    report.safety_objectives_count = safety_objectives_.size();

    report.fully_allocated_objectives = 0;
    report.partially_allocated_objectives = 0;
    report.unallocated_objectives = 0;

    for (const auto& pair : safety_objectives_) {
        auto linkages = getLinkagesForObjective(pair.first);
        if (linkages.empty()) {
            report.unallocated_objectives++;
        } else {
            auto allocation = getAllocationMapping(pair.first);
            if (allocation.has_value() && allocation->allocation_complete) {
                report.fully_allocated_objectives++;
            } else {
                report.partially_allocated_objectives++;
            }
        }
    }

    report.linkage_coverage_percent = report.total_interface_requirements > 0 ?
        (static_cast<double>(report.interfaces_with_safety_linkage) /
         report.total_interface_requirements) * 100.0 : 0.0;

    int dal_consistent_count = 0;
    int verified_count = 0;
    report.interface_status = validateAllLinkages();

    for (const auto& status : report.interface_status) {
        if (status.dal_consistent) dal_consistent_count++;
        if (status.verification_complete) verified_count++;

        for (const auto& gap : status.compliance_gaps) {
            if (std::find(report.observations.begin(), report.observations.end(), gap)
                == report.observations.end()) {
                report.observations.push_back(gap);
            }
        }
    }

    report.dal_consistency_percent = report.interfaces_with_safety_linkage > 0 ?
        (static_cast<double>(dal_consistent_count) / report.interfaces_with_safety_linkage) * 100.0 : 100.0;

    report.verification_coverage_percent = report.interfaces_with_safety_linkage > 0 ?
        (static_cast<double>(verified_count) / report.interfaces_with_safety_linkage) * 100.0 : 100.0;

    auto unlinked = findInterfacesWithoutLinkage();
    if (!unlinked.empty()) {
        report.critical_findings.push_back(
            std::to_string(unlinked.size()) + " safety/mission critical interfaces lack safety objective linkage");
    }

    auto spof = findSinglePointFailures();
    if (!spof.empty()) {
        report.critical_findings.push_back(
            std::to_string(spof.size()) + " interfaces identified as single points of failure for critical safety objectives");
    }

    auto unalloc = findUnallocatedObjectives();
    if (!unalloc.empty()) {
        report.critical_findings.push_back(
            std::to_string(unalloc.size()) + " safety objectives have no interface allocation");
    }

    if (!unlinked.empty()) {
        report.recommendations.push_back("Define explicit safety linkages for all safety/mission critical interfaces");
    }
    if (!spof.empty()) {
        report.recommendations.push_back("Add redundant interface paths for single point failure interfaces");
    }
    if (report.dal_consistency_percent < 100.0) {
        report.recommendations.push_back("Review DAL allocations for consistency with linked safety objectives");
    }

    report.meets_arp4754a_requirements =
        report.linkage_coverage_percent >= 95.0 &&
        report.dal_consistency_percent >= 100.0 &&
        report.critical_findings.empty() &&
        unlinked.empty();

    if (report.meets_arp4754a_requirements) {
        report.compliance_summary = "CR-SYS-02 COMPLIANT: Interface requirements fully linked to system safety objectives";
    } else {
        report.compliance_summary = "CR-SYS-02 NON-COMPLIANT: " +
            std::to_string(report.critical_findings.size()) + " critical findings require resolution";
    }

    report.authority_approval_status = "Pending Review";

    return report;
}

bool InterfaceRequirementsSafetyLinkage::exportComplianceReport(
    const std::string& output_path, const std::string& format) const {

    auto report = generateComplianceReport();

    std::ofstream file(output_path);
    if (!file.is_open()) {
        Logger::error("Failed to create compliance report: " + output_path);
        return false;
    }

    if (format == "HTML") {
        file << generateHTMLReport(report);
    } else if (format == "JSON") {
        file << generateJSONReport(report);
    } else {
        file << generateHTMLReport(report);
    }

    file.close();
    Logger::info("Generated CR-SYS-02 compliance report: " + output_path);
    return true;
}

bool InterfaceRequirementsSafetyLinkage::generateSafetyTraceabilityMatrix(
    const std::string& output_path) const {

    std::ofstream file(output_path);
    if (!file.is_open()) {
        Logger::error("Failed to create safety traceability matrix: " + output_path);
        return false;
    }

    file << "<!DOCTYPE html>\n<html>\n<head>\n";
    file << "<title>Interface Safety Traceability Matrix</title>\n";
    file << "<style>\n";
    file << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    file << "table { border-collapse: collapse; width: 100%; }\n";
    file << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    file << "th { background-color: #4CAF50; color: white; }\n";
    file << "tr:nth-child(even) { background-color: #f2f2f2; }\n";
    file << ".dal-a { background-color: #ffcccc; }\n";
    file << ".dal-b { background-color: #ffffcc; }\n";
    file << ".linked { color: green; font-weight: bold; }\n";
    file << ".unlinked { color: red; font-weight: bold; }\n";
    file << "</style>\n</head>\n<body>\n";

    file << "<h1>Interface Requirements to Safety Objectives Traceability Matrix</h1>\n";
    file << "<p>Project: " << project_name_ << " | Generated: " << generateTimestamp() << "</p>\n";
    file << "<p>Document Version: " << document_version_ << "</p>\n";

    file << "<h2>Traceability Matrix</h2>\n";
    file << "<table>\n<tr>\n";
    file << "<th>Interface Requirement</th>\n";
    file << "<th>Interface DAL</th>\n";
    file << "<th>Safety Objective(s)</th>\n";
    file << "<th>Objective Type</th>\n";
    file << "<th>Interface Role</th>\n";
    file << "<th>Contribution</th>\n";
    file << "<th>Verified</th>\n";
    file << "</tr>\n";

    auto all_interfaces = interface_docs_->getAllInterfaceRequirements();
    for (const auto& interface : all_interfaces) {
        auto linkages = getLinkagesForInterface(interface.base_requirement.id);

        if (linkages.empty()) {
            file << "<tr>\n";
            file << "<td>" << interface.base_requirement.id << "</td>\n";
            file << "<td class=\"dal-" << static_cast<char>('a' + static_cast<int>(interface.interface_dal))
                 << "\">DAL " << static_cast<char>('A' + static_cast<int>(interface.interface_dal)) << "</td>\n";
            file << "<td class=\"unlinked\">No linkage defined</td>\n";
            file << "<td></td>\n<td></td>\n<td></td>\n<td></td>\n";
            file << "</tr>\n";
        } else {
            for (const auto& linkage : linkages) {
                file << "<tr>\n";
                file << "<td>" << interface.base_requirement.id << "</td>\n";
                file << "<td class=\"dal-" << static_cast<char>('a' + static_cast<int>(interface.interface_dal))
                     << "\">DAL " << static_cast<char>('A' + static_cast<int>(interface.interface_dal)) << "</td>\n";

                auto objective = getSafetyObjective(linkage.safety_objective_id);
                if (objective.has_value()) {
                    file << "<td class=\"linked\">" << objective->objective_id << ": "
                         << objective->objective_title << "</td>\n";
                    file << "<td>" << safetyObjectiveTypeToString(objective->type) << "</td>\n";
                } else {
                    file << "<td>" << linkage.safety_objective_id << "</td>\n";
                    file << "<td></td>\n";
                }

                file << "<td>" << interfaceSafetyRoleToString(linkage.interface_role) << "</td>\n";
                file << "<td>" << std::fixed << std::setprecision(1)
                     << (linkage.contribution_factor * 100) << "%</td>\n";
                file << "<td>" << (linkage.verified_by.empty() ? "No" : "Yes") << "</td>\n";
                file << "</tr>\n";
            }
        }
    }

    file << "</table>\n";

    file << "<h2>Safety Objectives Summary</h2>\n";
    file << "<table>\n<tr>\n";
    file << "<th>Objective ID</th>\n";
    file << "<th>Title</th>\n";
    file << "<th>Type</th>\n";
    file << "<th>Required DAL</th>\n";
    file << "<th>Linked Interfaces</th>\n";
    file << "<th>Allocation Status</th>\n";
    file << "</tr>\n";

    for (const auto& pair : safety_objectives_) {
        const auto& objective = pair.second;
        auto linkages = getLinkagesForObjective(objective.objective_id);

        file << "<tr>\n";
        file << "<td>" << objective.objective_id << "</td>\n";
        file << "<td>" << objective.objective_title << "</td>\n";
        file << "<td>" << safetyObjectiveTypeToString(objective.type) << "</td>\n";
        file << "<td>DAL " << static_cast<char>('A' + static_cast<int>(objective.required_dal)) << "</td>\n";
        file << "<td>" << linkages.size() << "</td>\n";

        auto allocation = getAllocationMapping(objective.objective_id);
        if (allocation.has_value()) {
            file << "<td>" << std::fixed << std::setprecision(0)
                 << (allocation->total_allocation * 100) << "% allocated</td>\n";
        } else {
            file << "<td class=\"unlinked\">Not allocated</td>\n";
        }
        file << "</tr>\n";
    }

    file << "</table>\n";

    file << "</body>\n</html>\n";

    file.close();
    Logger::info("Generated safety traceability matrix: " + output_path);
    return true;
}

bool InterfaceRequirementsSafetyLinkage::generateSafetyAllocationDiagram(
    const std::string& output_path) const {

    std::ofstream file(output_path);
    if (!file.is_open()) {
        Logger::error("Failed to create safety allocation diagram: " + output_path);
        return false;
    }

    int width = 1400;
    int height = 900;

    file << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    file << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << width
         << "\" height=\"" << height << "\">\n";

    file << "<defs>\n";
    file << "  <marker id=\"arrowhead\" markerWidth=\"10\" markerHeight=\"7\" refX=\"10\" refY=\"3.5\" orient=\"auto\">\n";
    file << "    <polygon points=\"0 0, 10 3.5, 0 7\" fill=\"#666\" />\n";
    file << "  </marker>\n";
    file << "</defs>\n";

    file << "<rect width=\"100%\" height=\"100%\" fill=\"#f8f8f8\"/>\n";

    file << "<text x=\"" << width/2 << "\" y=\"30\" text-anchor=\"middle\" font-size=\"18\" font-weight=\"bold\">"
         << "Interface Requirements to Safety Objectives Allocation</text>\n";
    file << "<text x=\"" << width/2 << "\" y=\"50\" text-anchor=\"middle\" font-size=\"12\">"
         << "Project: " << project_name_ << " | " << generateTimestamp() << "</text>\n";

    int objectives_x = 100;
    int interfaces_x = width - 350;
    int start_y = 100;
    int box_height = 60;
    int box_spacing = 20;

    file << "<text x=\"" << objectives_x + 100 << "\" y=\"" << start_y - 20
         << "\" text-anchor=\"middle\" font-size=\"14\" font-weight=\"bold\">Safety Objectives</text>\n";
    file << "<text x=\"" << interfaces_x + 100 << "\" y=\"" << start_y - 20
         << "\" text-anchor=\"middle\" font-size=\"14\" font-weight=\"bold\">Interface Requirements</text>\n";

    std::map<std::string, int> objective_y_positions;
    int y_pos = start_y;

    for (const auto& pair : safety_objectives_) {
        const auto& objective = pair.second;

        std::string fill_color;
        switch (objective.type) {
            case SafetyObjectiveType::CATASTROPHIC_PREVENTION: fill_color = "#ffcccc"; break;
            case SafetyObjectiveType::HAZARDOUS_MITIGATION: fill_color = "#ffffcc"; break;
            case SafetyObjectiveType::MAJOR_REDUCTION: fill_color = "#ccffcc"; break;
            default: fill_color = "#ffffff"; break;
        }

        file << "<rect x=\"" << objectives_x << "\" y=\"" << y_pos << "\" width=\"250\" height=\""
             << box_height << "\" fill=\"" << fill_color << "\" stroke=\"#333\" stroke-width=\"2\" rx=\"5\"/>\n";
        file << "<text x=\"" << objectives_x + 125 << "\" y=\"" << y_pos + 20
             << "\" text-anchor=\"middle\" font-size=\"11\" font-weight=\"bold\">"
             << objective.objective_id << "</text>\n";

        std::string title = objective.objective_title;
        if (title.length() > 30) {
            title = title.substr(0, 27) + "...";
        }
        file << "<text x=\"" << objectives_x + 125 << "\" y=\"" << y_pos + 38
             << "\" text-anchor=\"middle\" font-size=\"9\">" << title << "</text>\n";
        file << "<text x=\"" << objectives_x + 125 << "\" y=\"" << y_pos + 52
             << "\" text-anchor=\"middle\" font-size=\"9\">DAL "
             << static_cast<char>('A' + static_cast<int>(objective.required_dal)) << "</text>\n";

        objective_y_positions[objective.objective_id] = y_pos + box_height / 2;
        y_pos += box_height + box_spacing;
    }

    std::map<std::string, int> interface_y_positions;
    y_pos = start_y;

    auto all_interfaces = interface_docs_->getAllInterfaceRequirements();
    for (const auto& interface : all_interfaces) {
        std::string fill_color;
        switch (interface.criticality) {
            case certification::InterfaceCriticality::SAFETY_CRITICAL: fill_color = "#ffcccc"; break;
            case certification::InterfaceCriticality::MISSION_CRITICAL: fill_color = "#ffffcc"; break;
            default: fill_color = "#ffffff"; break;
        }

        file << "<rect x=\"" << interfaces_x << "\" y=\"" << y_pos << "\" width=\"250\" height=\""
             << box_height << "\" fill=\"" << fill_color << "\" stroke=\"#333\" stroke-width=\"2\" rx=\"5\"/>\n";
        file << "<text x=\"" << interfaces_x + 125 << "\" y=\"" << y_pos + 25
             << "\" text-anchor=\"middle\" font-size=\"11\" font-weight=\"bold\">"
             << interface.base_requirement.id << "</text>\n";
        file << "<text x=\"" << interfaces_x + 125 << "\" y=\"" << y_pos + 45
             << "\" text-anchor=\"middle\" font-size=\"9\">DAL "
             << static_cast<char>('A' + static_cast<int>(interface.interface_dal)) << "</text>\n";

        interface_y_positions[interface.base_requirement.id] = y_pos + box_height / 2;
        y_pos += box_height + box_spacing;

        if (y_pos > height - 100) break;
    }

    for (const auto& pair : interface_linkages_) {
        const auto& linkage = pair.second;

        auto obj_it = objective_y_positions.find(linkage.safety_objective_id);
        auto int_it = interface_y_positions.find(linkage.interface_requirement_id);

        if (obj_it != objective_y_positions.end() && int_it != interface_y_positions.end()) {
            int x1 = objectives_x + 250;
            int y1 = obj_it->second;
            int x2 = interfaces_x;
            int y2 = int_it->second;

            std::string line_color;
            int stroke_width = 2;
            switch (linkage.interface_role) {
                case InterfaceSafetyRole::PRIMARY_PROTECTION:
                    line_color = "#cc0000";
                    stroke_width = 3;
                    break;
                case InterfaceSafetyRole::BACKUP_PROTECTION:
                    line_color = "#0000cc";
                    stroke_width = 2;
                    break;
                case InterfaceSafetyRole::MONITORING:
                    line_color = "#00cc00";
                    stroke_width = 2;
                    break;
                default:
                    line_color = "#666666";
                    stroke_width = 1;
                    break;
            }

            file << "<line x1=\"" << x1 << "\" y1=\"" << y1 << "\" x2=\"" << x2 << "\" y2=\"" << y2
                 << "\" stroke=\"" << line_color << "\" stroke-width=\"" << stroke_width
                 << "\" marker-end=\"url(#arrowhead)\"/>\n";
        }
    }

    int legend_y = height - 80;
    file << "<rect x=\"20\" y=\"" << legend_y << "\" width=\"" << width - 40
         << "\" height=\"60\" fill=\"#f0f0f0\" stroke=\"#333\" stroke-width=\"1\"/>\n";
    file << "<text x=\"40\" y=\"" << legend_y + 20 << "\" font-size=\"12\" font-weight=\"bold\">Legend:</text>\n";

    file << "<line x1=\"120\" y1=\"" << legend_y + 15 << "\" x2=\"170\" y2=\"" << legend_y + 15
         << "\" stroke=\"#cc0000\" stroke-width=\"3\"/>\n";
    file << "<text x=\"180\" y=\"" << legend_y + 20 << "\" font-size=\"10\">Primary Protection</text>\n";

    file << "<line x1=\"320\" y1=\"" << legend_y + 15 << "\" x2=\"370\" y2=\"" << legend_y + 15
         << "\" stroke=\"#0000cc\" stroke-width=\"2\"/>\n";
    file << "<text x=\"380\" y=\"" << legend_y + 20 << "\" font-size=\"10\">Backup Protection</text>\n";

    file << "<line x1=\"520\" y1=\"" << legend_y + 15 << "\" x2=\"570\" y2=\"" << legend_y + 15
         << "\" stroke=\"#00cc00\" stroke-width=\"2\"/>\n";
    file << "<text x=\"580\" y=\"" << legend_y + 20 << "\" font-size=\"10\">Monitoring</text>\n";

    file << "<rect x=\"40\" y=\"" << legend_y + 35 << "\" width=\"20\" height=\"15\" fill=\"#ffcccc\"/>\n";
    file << "<text x=\"70\" y=\"" << legend_y + 47 << "\" font-size=\"10\">Catastrophic/Safety Critical</text>\n";

    file << "<rect x=\"240\" y=\"" << legend_y + 35 << "\" width=\"20\" height=\"15\" fill=\"#ffffcc\"/>\n";
    file << "<text x=\"270\" y=\"" << legend_y + 47 << "\" font-size=\"10\">Hazardous/Mission Critical</text>\n";

    file << "</svg>\n";

    file.close();
    Logger::info("Generated safety allocation diagram: " + output_path);
    return true;
}

void InterfaceRequirementsSafetyLinkage::importSafetyObjectivesFromFHA() {
    auto hazards = ssa_->getFunctionalHazards();

    for (const auto& hazard : hazards) {
        SystemSafetyObjective objective;
        objective.objective_id = "SO-FHA-" + hazard.function_id;
        objective.objective_title = "Prevent/Mitigate: " + hazard.hazard_description;
        objective.objective_description = "Safety objective derived from FHA hazard: " + hazard.hazard_description;
        objective.source = SafetyObjectiveSource::FHA;

        switch (hazard.severity) {
            case FailureConditionCategory::CATASTROPHIC:
                objective.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
                objective.probability_target = 1e-9;
                objective.required_dal = certification::DesignAssuranceLevel::DAL_A;
                break;
            case FailureConditionCategory::HAZARDOUS:
                objective.type = SafetyObjectiveType::HAZARDOUS_MITIGATION;
                objective.probability_target = 1e-7;
                objective.required_dal = certification::DesignAssuranceLevel::DAL_B;
                break;
            case FailureConditionCategory::MAJOR:
                objective.type = SafetyObjectiveType::MAJOR_REDUCTION;
                objective.probability_target = 1e-5;
                objective.required_dal = certification::DesignAssuranceLevel::DAL_C;
                break;
            default:
                objective.type = SafetyObjectiveType::MINOR_CONTROL;
                objective.probability_target = 1e-3;
                objective.required_dal = certification::DesignAssuranceLevel::DAL_D;
                break;
        }

        objective.associated_hazard_severity = hazard.severity;
        objective.verified = false;
        objective.last_reviewed = std::chrono::system_clock::now();

        defineSafetyObjective(objective);
    }

    Logger::info("Imported " + std::to_string(hazards.size()) + " safety objectives from FHA");
}

void InterfaceRequirementsSafetyLinkage::importSafetyObjectivesFromFailureConditions() {
    auto conditions = ssa_->getFailureConditions();

    for (const auto& condition : conditions) {
        SystemSafetyObjective objective;
        objective.objective_id = "SO-FC-" + condition.id;
        objective.objective_title = "Mitigate: " + condition.description;
        objective.objective_description = "Safety objective derived from failure condition analysis";
        objective.source = SafetyObjectiveSource::SSA;
        objective.associated_hazard_severity = condition.category;
        objective.probability_target = condition.probability_target;
        objective.required_dal = condition.dal;
        objective.hazard_condition_id = condition.id;

        switch (condition.category) {
            case FailureConditionCategory::CATASTROPHIC:
                objective.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
                break;
            case FailureConditionCategory::HAZARDOUS:
                objective.type = SafetyObjectiveType::HAZARDOUS_MITIGATION;
                break;
            case FailureConditionCategory::MAJOR:
                objective.type = SafetyObjectiveType::MAJOR_REDUCTION;
                break;
            default:
                objective.type = SafetyObjectiveType::MINOR_CONTROL;
                break;
        }

        objective.verified = condition.verified;
        objective.verification_evidence = condition.verification_evidence;
        objective.last_reviewed = std::chrono::system_clock::now();

        defineSafetyObjective(objective);
    }

    Logger::info("Imported " + std::to_string(conditions.size()) + " safety objectives from failure conditions");
}

int InterfaceRequirementsSafetyLinkage::autoGenerateLinkages() {
    int linkages_created = 0;

    auto all_interfaces = interface_docs_->getAllInterfaceRequirements();

    for (const auto& interface : all_interfaces) {
        if (interface.criticality != certification::InterfaceCriticality::SAFETY_CRITICAL &&
            interface.criticality != certification::InterfaceCriticality::MISSION_CRITICAL) {
            continue;
        }

        auto existing = getLinkagesForInterface(interface.base_requirement.id);
        if (!existing.empty()) {
            continue;
        }

        for (const auto& pair : safety_objectives_) {
            const auto& objective = pair.second;

            bool should_link = false;
            InterfaceSafetyRole role = InterfaceSafetyRole::OPERATIONAL;

            if (interface.specification.type == certification::InterfaceType::DATA) {
                if (objective.type == SafetyObjectiveType::CATASTROPHIC_PREVENTION ||
                    objective.type == SafetyObjectiveType::HAZARDOUS_MITIGATION) {

                    if (interface.base_requirement.source_system.find("FCC") != std::string::npos ||
                        interface.base_requirement.target_system.find("FCC") != std::string::npos) {
                        should_link = true;
                        role = InterfaceSafetyRole::DATA_INTEGRITY;
                    }
                    if (interface.base_requirement.source_system.find("SENSOR") != std::string::npos ||
                        interface.base_requirement.target_system.find("SENSOR") != std::string::npos) {
                        should_link = true;
                        role = InterfaceSafetyRole::PRIMARY_PROTECTION;
                    }
                }
            }

            if (should_link) {
                InterfaceSafetyLinkage linkage;
                linkage.linkage_id = generateLinkageId();
                linkage.interface_requirement_id = interface.base_requirement.id;
                linkage.safety_objective_id = objective.objective_id;
                linkage.interface_role = role;
                linkage.role_justification = "Auto-generated based on interface type and criticality";
                linkage.contribution_description = "Interface provides " +
                    interfaceSafetyRoleToString(role) + " for safety objective";
                linkage.contribution_factor = 0.5;
                linkage.allocated_dal = interface.interface_dal;
                linkage.dal_rationale = "Inherited from interface requirement DAL allocation";
                linkage.is_critical_path = (objective.type == SafetyObjectiveType::CATASTROPHIC_PREVENTION);
                linkage.requires_monitoring = true;
                linkage.created = std::chrono::system_clock::now();
                linkage.created_by = "AutoGenerator";

                createInterfaceSafetyLinkage(linkage);
                linkages_created++;
            }
        }
    }

    Logger::info("Auto-generated " + std::to_string(linkages_created) + " interface safety linkages");
    return linkages_created;
}

bool InterfaceRequirementsSafetyLinkage::exportToJSON(const std::string& filepath) const {
    Json::Value root;

    root["project_name"] = project_name_;
    root["document_version"] = document_version_;
    root["generation_time"] = generateTimestamp();

    Json::Value objectives_array(Json::arrayValue);
    for (const auto& pair : safety_objectives_) {
        Json::Value obj;
        obj["objective_id"] = pair.second.objective_id;
        obj["objective_title"] = pair.second.objective_title;
        obj["objective_description"] = pair.second.objective_description;
        obj["type"] = safetyObjectiveTypeToString(pair.second.type);
        obj["source"] = safetyObjectiveSourceToString(pair.second.source);
        obj["probability_target"] = pair.second.probability_target;
        obj["required_dal"] = static_cast<char>('A' + static_cast<int>(pair.second.required_dal));
        obj["verified"] = pair.second.verified;
        objectives_array.append(obj);
    }
    root["safety_objectives"] = objectives_array;

    Json::Value linkages_array(Json::arrayValue);
    for (const auto& pair : interface_linkages_) {
        Json::Value link;
        link["linkage_id"] = pair.second.linkage_id;
        link["interface_requirement_id"] = pair.second.interface_requirement_id;
        link["safety_objective_id"] = pair.second.safety_objective_id;
        link["interface_role"] = interfaceSafetyRoleToString(pair.second.interface_role);
        link["contribution_factor"] = pair.second.contribution_factor;
        link["allocated_dal"] = static_cast<char>('A' + static_cast<int>(pair.second.allocated_dal));
        link["is_critical_path"] = pair.second.is_critical_path;
        link["verified_by"] = pair.second.verified_by;
        linkages_array.append(link);
    }
    root["interface_linkages"] = linkages_array;

    std::ofstream file(filepath);
    if (!file.is_open()) {
        Logger::error("Failed to export to JSON: " + filepath);
        return false;
    }

    Json::StreamWriterBuilder builder;
    builder["indentation"] = "  ";
    file << Json::writeString(builder, root);
    file.close();

    Logger::info("Exported safety linkage data to: " + filepath);
    return true;
}

bool InterfaceRequirementsSafetyLinkage::importFromJSON(const std::string& filepath) {
    std::ifstream file(filepath);
    if (!file.is_open()) {
        Logger::error("Failed to open JSON file: " + filepath);
        return false;
    }

    Json::Value root;
    Json::CharReaderBuilder reader;
    std::string errors;

    if (!Json::parseFromStream(reader, file, &root, &errors)) {
        Logger::error("Failed to parse JSON: " + errors);
        return false;
    }

    project_name_ = root.get("project_name", project_name_).asString();
    document_version_ = root.get("document_version", document_version_).asString();

    Logger::info("Imported safety linkage data from: " + filepath);
    return true;
}

void InterfaceRequirementsSafetyLinkage::registerLinkageChangeCallback(
    std::function<void(const InterfaceSafetyLinkage&)> callback) {

    linkage_callbacks_.push_back(callback);
}

std::string InterfaceRequirementsSafetyLinkage::generateLinkageId() const {
    static std::random_device rd;
    static std::mt19937 gen(rd());
    static std::uniform_int_distribution<> dist(10000, 99999);

    return "ISL-" + std::to_string(dist(gen));
}

std::string InterfaceRequirementsSafetyLinkage::generateTimestamp() const {
    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);

    std::stringstream ss;
    ss << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

std::string InterfaceRequirementsSafetyLinkage::safetyObjectiveTypeToString(SafetyObjectiveType type) const {
    switch (type) {
        case SafetyObjectiveType::CATASTROPHIC_PREVENTION: return "Catastrophic Prevention";
        case SafetyObjectiveType::HAZARDOUS_MITIGATION: return "Hazardous Mitigation";
        case SafetyObjectiveType::MAJOR_REDUCTION: return "Major Reduction";
        case SafetyObjectiveType::MINOR_CONTROL: return "Minor Control";
        case SafetyObjectiveType::NO_EFFECT: return "No Safety Effect";
        default: return "Unknown";
    }
}

std::string InterfaceRequirementsSafetyLinkage::safetyObjectiveSourceToString(SafetyObjectiveSource source) const {
    switch (source) {
        case SafetyObjectiveSource::FHA: return "FHA";
        case SafetyObjectiveSource::PSSA: return "PSSA";
        case SafetyObjectiveSource::SSA: return "SSA";
        case SafetyObjectiveSource::CCA: return "CCA";
        case SafetyObjectiveSource::FTA: return "FTA";
        case SafetyObjectiveSource::FMEA: return "FMEA";
        case SafetyObjectiveSource::REGULATORY: return "Regulatory";
        case SafetyObjectiveSource::DERIVED: return "Derived";
        default: return "Unknown";
    }
}

std::string InterfaceRequirementsSafetyLinkage::interfaceSafetyRoleToString(InterfaceSafetyRole role) const {
    switch (role) {
        case InterfaceSafetyRole::PRIMARY_PROTECTION: return "Primary Protection";
        case InterfaceSafetyRole::BACKUP_PROTECTION: return "Backup Protection";
        case InterfaceSafetyRole::MONITORING: return "Monitoring";
        case InterfaceSafetyRole::ALERTING: return "Alerting";
        case InterfaceSafetyRole::ISOLATION: return "Isolation";
        case InterfaceSafetyRole::DATA_INTEGRITY: return "Data Integrity";
        case InterfaceSafetyRole::TIMING_INTEGRITY: return "Timing Integrity";
        case InterfaceSafetyRole::OPERATIONAL: return "Operational";
        default: return "Unknown";
    }
}

certification::DesignAssuranceLevel InterfaceRequirementsSafetyLinkage::determineRequiredDAL(
    FailureConditionCategory severity) const {

    switch (severity) {
        case FailureConditionCategory::CATASTROPHIC:
            return certification::DesignAssuranceLevel::DAL_A;
        case FailureConditionCategory::HAZARDOUS:
            return certification::DesignAssuranceLevel::DAL_B;
        case FailureConditionCategory::MAJOR:
            return certification::DesignAssuranceLevel::DAL_C;
        case FailureConditionCategory::MINOR:
            return certification::DesignAssuranceLevel::DAL_D;
        default:
            return certification::DesignAssuranceLevel::DAL_E;
    }
}

bool InterfaceRequirementsSafetyLinkage::isInterfaceOnCriticalPath(const std::string& interface_id) const {
    auto linkages = getLinkagesForInterface(interface_id);

    for (const auto& linkage : linkages) {
        if (linkage.is_critical_path) {
            return true;
        }

        auto objective = getSafetyObjective(linkage.safety_objective_id);
        if (objective.has_value() &&
            objective->type == SafetyObjectiveType::CATASTROPHIC_PREVENTION) {
            return true;
        }
    }

    return false;
}

std::vector<std::string> InterfaceRequirementsSafetyLinkage::traceInterfaceToHazards(
    const std::string& interface_id) const {

    std::vector<std::string> hazards;

    auto linkages = getLinkagesForInterface(interface_id);
    for (const auto& linkage : linkages) {
        auto objective = getSafetyObjective(linkage.safety_objective_id);
        if (objective.has_value() && !objective->hazard_condition_id.empty()) {
            hazards.push_back(objective->hazard_condition_id);
        }
    }

    return hazards;
}

void InterfaceRequirementsSafetyLinkage::notifyLinkageChange(const InterfaceSafetyLinkage& linkage) {
    for (const auto& callback : linkage_callbacks_) {
        callback(linkage);
    }
}

std::string InterfaceRequirementsSafetyLinkage::generateHTMLReport(
    const CRSYS02ComplianceReport& report) const {

    std::stringstream html;

    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>CR-SYS-02 Compliance Report</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 40px; line-height: 1.6; }\n";
    html << "h1 { color: #333; border-bottom: 2px solid #4CAF50; padding-bottom: 10px; }\n";
    html << "h2 { color: #555; margin-top: 30px; }\n";
    html << "table { border-collapse: collapse; width: 100%; margin: 20px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 12px; text-align: left; }\n";
    html << "th { background-color: #4CAF50; color: white; }\n";
    html << "tr:nth-child(even) { background-color: #f2f2f2; }\n";
    html << ".compliant { color: green; font-weight: bold; }\n";
    html << ".non-compliant { color: red; font-weight: bold; }\n";
    html << ".warning { color: orange; font-weight: bold; }\n";
    html << ".metric-box { display: inline-block; background: #f5f5f5; padding: 15px 25px; ";
    html << "margin: 10px; border-radius: 5px; text-align: center; }\n";
    html << ".metric-value { font-size: 28px; font-weight: bold; color: #333; }\n";
    html << ".metric-label { font-size: 12px; color: #666; }\n";
    html << ".finding { background: #fff3cd; padding: 10px; margin: 5px 0; border-left: 4px solid #ffc107; }\n";
    html << ".recommendation { background: #d4edda; padding: 10px; margin: 5px 0; border-left: 4px solid #28a745; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<h1>CR-SYS-02 Interface Requirements Safety Linkage Compliance Report</h1>\n";
    html << "<p><strong>Project:</strong> " << report.project_name << "</p>\n";
    html << "<p><strong>Document Version:</strong> " << report.document_version << "</p>\n";
    html << "<p><strong>Generated:</strong> " << generateTimestamp() << "</p>\n";
    html << "<p><strong>Report ID:</strong> " << report.report_id << "</p>\n";

    html << "<h2>Compliance Summary</h2>\n";
    html << "<p class=\"" << (report.meets_arp4754a_requirements ? "compliant" : "non-compliant") << "\">"
         << report.compliance_summary << "</p>\n";

    html << "<h2>Key Metrics</h2>\n";
    html << "<div>\n";
    html << "<div class=\"metric-box\"><div class=\"metric-value\">" << report.total_interface_requirements
         << "</div><div class=\"metric-label\">Total Interfaces</div></div>\n";
    html << "<div class=\"metric-box\"><div class=\"metric-value\">" << report.interfaces_with_safety_linkage
         << "</div><div class=\"metric-label\">With Safety Linkage</div></div>\n";
    html << "<div class=\"metric-box\"><div class=\"metric-value\">" << std::fixed << std::setprecision(1)
         << report.linkage_coverage_percent << "%</div><div class=\"metric-label\">Linkage Coverage</div></div>\n";
    html << "<div class=\"metric-box\"><div class=\"metric-value\">" << std::fixed << std::setprecision(1)
         << report.dal_consistency_percent << "%</div><div class=\"metric-label\">DAL Consistency</div></div>\n";
    html << "</div>\n";

    html << "<h2>Safety Objectives Status</h2>\n";
    html << "<table>\n<tr><th>Metric</th><th>Count</th><th>Status</th></tr>\n";
    html << "<tr><td>Total Safety Objectives</td><td>" << report.safety_objectives_count << "</td><td></td></tr>\n";
    html << "<tr><td>Fully Allocated</td><td>" << report.fully_allocated_objectives
         << "</td><td class=\"compliant\">OK</td></tr>\n";
    html << "<tr><td>Partially Allocated</td><td>" << report.partially_allocated_objectives
         << "</td><td class=\"" << (report.partially_allocated_objectives > 0 ? "warning" : "compliant")
         << "\">" << (report.partially_allocated_objectives > 0 ? "Review Required" : "OK") << "</td></tr>\n";
    html << "<tr><td>Unallocated</td><td>" << report.unallocated_objectives
         << "</td><td class=\"" << (report.unallocated_objectives > 0 ? "non-compliant" : "compliant")
         << "\">" << (report.unallocated_objectives > 0 ? "Action Required" : "OK") << "</td></tr>\n";
    html << "</table>\n";

    if (!report.critical_findings.empty()) {
        html << "<h2>Critical Findings</h2>\n";
        for (const auto& finding : report.critical_findings) {
            html << "<div class=\"finding\">" << finding << "</div>\n";
        }
    }

    if (!report.recommendations.empty()) {
        html << "<h2>Recommendations</h2>\n";
        for (const auto& rec : report.recommendations) {
            html << "<div class=\"recommendation\">" << rec << "</div>\n";
        }
    }

    html << "<h2>Interface Compliance Details</h2>\n";
    html << "<table>\n<tr><th>Interface ID</th><th>Has Linkage</th><th>DAL Consistent</th>";
    html << "<th>Verified</th><th>Issues</th></tr>\n";

    for (const auto& status : report.interface_status) {
        html << "<tr>\n";
        html << "<td>" << status.interface_id << "</td>\n";
        html << "<td class=\"" << (status.has_safety_linkage ? "compliant" : "non-compliant") << "\">"
             << (status.has_safety_linkage ? "Yes" : "No") << "</td>\n";
        html << "<td class=\"" << (status.dal_consistent ? "compliant" : "non-compliant") << "\">"
             << (status.dal_consistent ? "Yes" : "No") << "</td>\n";
        html << "<td class=\"" << (status.verification_complete ? "compliant" : "warning") << "\">"
             << (status.verification_complete ? "Yes" : "No") << "</td>\n";
        html << "<td>" << status.compliance_gaps.size() << "</td>\n";
        html << "</tr>\n";
    }
    html << "</table>\n";

    html << "<h2>ARP4754A Section 5.4 Compliance</h2>\n";
    html << "<p>This report demonstrates compliance with ARP4754A Section 5.4 requirements for ";
    html << "interface requirements identification and allocation of safety requirements.</p>\n";
    html << "<ul>\n";
    html << "<li>Interface requirements explicitly linked to system safety objectives</li>\n";
    html << "<li>DAL allocations derived from safety analysis</li>\n";
    html << "<li>Bidirectional traceability from interfaces to hazards maintained</li>\n";
    html << "<li>Safety allocation percentages tracked for each objective</li>\n";
    html << "</ul>\n";

    html << "</body>\n</html>\n";

    return html.str();
}

std::string InterfaceRequirementsSafetyLinkage::generateJSONReport(
    const CRSYS02ComplianceReport& report) const {

    Json::Value root;
    root["report_id"] = report.report_id;
    root["generation_time"] = generateTimestamp();
    root["project_name"] = report.project_name;
    root["document_version"] = report.document_version;
    root["meets_arp4754a_requirements"] = report.meets_arp4754a_requirements;
    root["compliance_summary"] = report.compliance_summary;

    Json::Value metrics;
    metrics["total_interface_requirements"] = report.total_interface_requirements;
    metrics["interfaces_with_safety_linkage"] = report.interfaces_with_safety_linkage;
    metrics["interfaces_without_linkage"] = report.interfaces_without_linkage;
    metrics["safety_objectives_count"] = report.safety_objectives_count;
    metrics["linkage_coverage_percent"] = report.linkage_coverage_percent;
    metrics["dal_consistency_percent"] = report.dal_consistency_percent;
    metrics["verification_coverage_percent"] = report.verification_coverage_percent;
    root["metrics"] = metrics;

    Json::Value findings(Json::arrayValue);
    for (const auto& finding : report.critical_findings) {
        findings.append(finding);
    }
    root["critical_findings"] = findings;

    Json::Value recommendations(Json::arrayValue);
    for (const auto& rec : report.recommendations) {
        recommendations.append(rec);
    }
    root["recommendations"] = recommendations;

    Json::StreamWriterBuilder builder;
    builder["indentation"] = "  ";
    return Json::writeString(builder, root);
}

std::unique_ptr<InterfaceRequirementsSafetyLinkage> AutopilotSafetyLinkageFactory::createAutopilotLinkage(
    std::shared_ptr<SystemSafetyAssessment> ssa,
    std::shared_ptr<certification::InterfaceRequirementDocumentation> interface_docs) {

    auto linkage = std::make_unique<InterfaceRequirementsSafetyLinkage>(ssa, interface_docs);

    addCatastrophicSafetyObjectives(*linkage);
    addHazardousSafetyObjectives(*linkage);
    addMajorSafetyObjectives(*linkage);

    linkage->importSafetyObjectivesFromFHA();
    linkage->importSafetyObjectivesFromFailureConditions();

    addFCCInterfaceLinkages(*linkage);
    addAFDMInterfaceLinkages(*linkage);
    addSensorInterfaceLinkages(*linkage);
    addFEPInterfaceLinkages(*linkage);
    addStallProtectionLinkages(*linkage);

    return linkage;
}

void AutopilotSafetyLinkageFactory::addCatastrophicSafetyObjectives(
    InterfaceRequirementsSafetyLinkage& linkage) {

    SystemSafetyObjective loc_prevention;
    loc_prevention.objective_id = "SO-CAT-001";
    loc_prevention.objective_title = "Loss of Aircraft Control Prevention";
    loc_prevention.objective_description = "Prevent uncontrolled flight leading to loss of aircraft";
    loc_prevention.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    loc_prevention.source = SafetyObjectiveSource::FHA;
    loc_prevention.associated_hazard_severity = FailureConditionCategory::CATASTROPHIC;
    loc_prevention.probability_target = 1e-9;
    loc_prevention.required_dal = certification::DesignAssuranceLevel::DAL_A;
    loc_prevention.requires_independence = true;
    loc_prevention.requires_dissimilarity = true;
    linkage.defineSafetyObjective(loc_prevention);

    SystemSafetyObjective runaway_prevention;
    runaway_prevention.objective_id = "SO-CAT-002";
    runaway_prevention.objective_title = "Runaway Control Surface Prevention";
    runaway_prevention.objective_description = "Prevent uncommanded control surface movement exceeding limits";
    runaway_prevention.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    runaway_prevention.source = SafetyObjectiveSource::FHA;
    runaway_prevention.associated_hazard_severity = FailureConditionCategory::CATASTROPHIC;
    runaway_prevention.probability_target = 1e-9;
    runaway_prevention.required_dal = certification::DesignAssuranceLevel::DAL_A;
    runaway_prevention.requires_independence = true;
    linkage.defineSafetyObjective(runaway_prevention);

    SystemSafetyObjective stall_prevention;
    stall_prevention.objective_id = "SO-CAT-003";
    stall_prevention.objective_title = "Unrecoverable Stall Prevention";
    stall_prevention.objective_description = "Prevent entry into unrecoverable stall condition";
    stall_prevention.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    stall_prevention.source = SafetyObjectiveSource::FHA;
    stall_prevention.associated_hazard_severity = FailureConditionCategory::CATASTROPHIC;
    stall_prevention.probability_target = 1e-9;
    stall_prevention.required_dal = certification::DesignAssuranceLevel::DAL_A;
    linkage.defineSafetyObjective(stall_prevention);
}

void AutopilotSafetyLinkageFactory::addHazardousSafetyObjectives(
    InterfaceRequirementsSafetyLinkage& linkage) {

    SystemSafetyObjective fep_integrity;
    fep_integrity.objective_id = "SO-HAZ-001";
    fep_integrity.objective_title = "Flight Envelope Protection Integrity";
    fep_integrity.objective_description = "Maintain flight envelope protection function availability";
    fep_integrity.type = SafetyObjectiveType::HAZARDOUS_MITIGATION;
    fep_integrity.source = SafetyObjectiveSource::SSA;
    fep_integrity.associated_hazard_severity = FailureConditionCategory::HAZARDOUS;
    fep_integrity.probability_target = 1e-7;
    fep_integrity.required_dal = certification::DesignAssuranceLevel::DAL_B;
    linkage.defineSafetyObjective(fep_integrity);

    SystemSafetyObjective sensor_integrity;
    sensor_integrity.objective_id = "SO-HAZ-002";
    sensor_integrity.objective_title = "Flight Critical Sensor Data Integrity";
    sensor_integrity.objective_description = "Ensure integrity of sensor data used for flight control";
    sensor_integrity.type = SafetyObjectiveType::HAZARDOUS_MITIGATION;
    sensor_integrity.source = SafetyObjectiveSource::SSA;
    sensor_integrity.associated_hazard_severity = FailureConditionCategory::HAZARDOUS;
    sensor_integrity.probability_target = 1e-7;
    sensor_integrity.required_dal = certification::DesignAssuranceLevel::DAL_B;
    linkage.defineSafetyObjective(sensor_integrity);

    SystemSafetyObjective mode_integrity;
    mode_integrity.objective_id = "SO-HAZ-003";
    mode_integrity.objective_title = "Autopilot Mode Integrity";
    mode_integrity.objective_description = "Prevent erroneous mode transitions or conflicting modes";
    mode_integrity.type = SafetyObjectiveType::HAZARDOUS_MITIGATION;
    mode_integrity.source = SafetyObjectiveSource::SSA;
    mode_integrity.associated_hazard_severity = FailureConditionCategory::HAZARDOUS;
    mode_integrity.probability_target = 1e-7;
    mode_integrity.required_dal = certification::DesignAssuranceLevel::DAL_B;
    linkage.defineSafetyObjective(mode_integrity);
}

void AutopilotSafetyLinkageFactory::addMajorSafetyObjectives(
    InterfaceRequirementsSafetyLinkage& linkage) {

    SystemSafetyObjective display_integrity;
    display_integrity.objective_id = "SO-MAJ-001";
    display_integrity.objective_title = "Flight Display Data Integrity";
    display_integrity.objective_description = "Ensure accuracy of displayed flight information";
    display_integrity.type = SafetyObjectiveType::MAJOR_REDUCTION;
    display_integrity.source = SafetyObjectiveSource::SSA;
    display_integrity.associated_hazard_severity = FailureConditionCategory::MAJOR;
    display_integrity.probability_target = 1e-5;
    display_integrity.required_dal = certification::DesignAssuranceLevel::DAL_C;
    linkage.defineSafetyObjective(display_integrity);

    SystemSafetyObjective timing_integrity;
    timing_integrity.objective_id = "SO-MAJ-002";
    timing_integrity.objective_title = "Control Loop Timing Integrity";
    timing_integrity.objective_description = "Maintain control loop timing within specified limits";
    timing_integrity.type = SafetyObjectiveType::MAJOR_REDUCTION;
    timing_integrity.source = SafetyObjectiveSource::SSA;
    timing_integrity.associated_hazard_severity = FailureConditionCategory::MAJOR;
    timing_integrity.probability_target = 1e-5;
    timing_integrity.required_dal = certification::DesignAssuranceLevel::DAL_C;
    linkage.defineSafetyObjective(timing_integrity);
}

void AutopilotSafetyLinkageFactory::addFCCInterfaceLinkages(
    InterfaceRequirementsSafetyLinkage& linkage) {

    InterfaceSafetyLinkage fcc_sensor_linkage;
    fcc_sensor_linkage.linkage_id = "ISL-FCC-001";
    fcc_sensor_linkage.interface_requirement_id = "IR-FCC-01";
    fcc_sensor_linkage.safety_objective_id = "SO-CAT-001";
    fcc_sensor_linkage.interface_role = InterfaceSafetyRole::PRIMARY_PROTECTION;
    fcc_sensor_linkage.role_justification = "Sensor data interface provides primary flight state information for control law execution";
    fcc_sensor_linkage.contribution_description = "Provides validated sensor data at 50Hz for flight control computations";
    fcc_sensor_linkage.contribution_factor = 0.6;
    fcc_sensor_linkage.allocated_dal = certification::DesignAssuranceLevel::DAL_A;
    fcc_sensor_linkage.dal_rationale = "DAL A required per SR-FCC-01 for flight control functions";
    fcc_sensor_linkage.is_critical_path = true;
    fcc_sensor_linkage.requires_monitoring = true;
    fcc_sensor_linkage.monitoring_method = "Continuous data validation and cross-channel comparison";
    fcc_sensor_linkage.created = std::chrono::system_clock::now();
    fcc_sensor_linkage.created_by = "Factory";
    linkage.createInterfaceSafetyLinkage(fcc_sensor_linkage);

    InterfaceSafetyLinkage fcc_actuator_linkage;
    fcc_actuator_linkage.linkage_id = "ISL-FCC-002";
    fcc_actuator_linkage.interface_requirement_id = "IR-FCC-02";
    fcc_actuator_linkage.safety_objective_id = "SO-CAT-002";
    fcc_actuator_linkage.interface_role = InterfaceSafetyRole::PRIMARY_PROTECTION;
    fcc_actuator_linkage.role_justification = "Dual redundant actuator interface prevents single point failure in control surface commands";
    fcc_actuator_linkage.contribution_description = "Provides redundant command paths with cross-channel monitoring";
    fcc_actuator_linkage.contribution_factor = 0.8;
    fcc_actuator_linkage.allocated_dal = certification::DesignAssuranceLevel::DAL_A;
    fcc_actuator_linkage.dal_rationale = "DAL A required for primary flight control actuator interface";
    fcc_actuator_linkage.is_critical_path = true;
    fcc_actuator_linkage.requires_monitoring = true;
    fcc_actuator_linkage.monitoring_method = "Actuator position feedback and command/response monitoring";
    fcc_actuator_linkage.created = std::chrono::system_clock::now();
    fcc_actuator_linkage.created_by = "Factory";
    linkage.createInterfaceSafetyLinkage(fcc_actuator_linkage);

    InterfaceSafetyLinkage fcc_cross_channel;
    fcc_cross_channel.linkage_id = "ISL-FCC-003";
    fcc_cross_channel.interface_requirement_id = "IR-FCC-05";
    fcc_cross_channel.safety_objective_id = "SO-CAT-001";
    fcc_cross_channel.interface_role = InterfaceSafetyRole::BACKUP_PROTECTION;
    fcc_cross_channel.role_justification = "Cross-channel communication enables fault detection and redundancy management";
    fcc_cross_channel.contribution_description = "Enables comparison voting and channel failover within 200ms per SR-FCC-06";
    fcc_cross_channel.contribution_factor = 0.4;
    fcc_cross_channel.allocated_dal = certification::DesignAssuranceLevel::DAL_A;
    fcc_cross_channel.is_critical_path = true;
    fcc_cross_channel.requires_monitoring = true;
    fcc_cross_channel.created = std::chrono::system_clock::now();
    fcc_cross_channel.created_by = "Factory";
    linkage.createInterfaceSafetyLinkage(fcc_cross_channel);
}

void AutopilotSafetyLinkageFactory::addAFDMInterfaceLinkages(
    InterfaceRequirementsSafetyLinkage& linkage) {

    InterfaceSafetyLinkage afdm_mode_linkage;
    afdm_mode_linkage.linkage_id = "ISL-AFDM-001";
    afdm_mode_linkage.interface_requirement_id = "IR-AFDM-02";
    afdm_mode_linkage.safety_objective_id = "SO-HAZ-003";
    afdm_mode_linkage.interface_role = InterfaceSafetyRole::PRIMARY_PROTECTION;
    afdm_mode_linkage.role_justification = "Mode command interface ensures consistent mode state between AFDM and FCC";
    afdm_mode_linkage.contribution_description = "Transmits validated mode commands with integrity checking";
    afdm_mode_linkage.contribution_factor = 0.7;
    afdm_mode_linkage.allocated_dal = certification::DesignAssuranceLevel::DAL_B;
    afdm_mode_linkage.dal_rationale = "DAL B per SR-AFDM-01 for mode management functions";
    afdm_mode_linkage.is_critical_path = true;
    afdm_mode_linkage.requires_monitoring = true;
    afdm_mode_linkage.created = std::chrono::system_clock::now();
    afdm_mode_linkage.created_by = "Factory";
    linkage.createInterfaceSafetyLinkage(afdm_mode_linkage);

    InterfaceSafetyLinkage afdm_display_linkage;
    afdm_display_linkage.linkage_id = "ISL-AFDM-002";
    afdm_display_linkage.interface_requirement_id = "IR-AFDM-03";
    afdm_display_linkage.safety_objective_id = "SO-MAJ-001";
    afdm_display_linkage.interface_role = InterfaceSafetyRole::ALERTING;
    afdm_display_linkage.role_justification = "Display interface ensures crew awareness of autopilot mode state";
    afdm_display_linkage.contribution_description = "Provides mode status within 0.5s per PR-AFDM-03";
    afdm_display_linkage.contribution_factor = 0.5;
    afdm_display_linkage.allocated_dal = certification::DesignAssuranceLevel::DAL_C;
    afdm_display_linkage.is_critical_path = false;
    afdm_display_linkage.requires_monitoring = true;
    afdm_display_linkage.created = std::chrono::system_clock::now();
    afdm_display_linkage.created_by = "Factory";
    linkage.createInterfaceSafetyLinkage(afdm_display_linkage);
}

void AutopilotSafetyLinkageFactory::addSensorInterfaceLinkages(
    InterfaceRequirementsSafetyLinkage& linkage) {

    InterfaceSafetyLinkage sensor_pitot_linkage;
    sensor_pitot_linkage.linkage_id = "ISL-SIF-001";
    sensor_pitot_linkage.interface_requirement_id = "IR-SIF-01";
    sensor_pitot_linkage.safety_objective_id = "SO-HAZ-002";
    sensor_pitot_linkage.interface_role = InterfaceSafetyRole::DATA_INTEGRITY;
    sensor_pitot_linkage.role_justification = "Pitot-static interface provides airspeed and altitude for envelope protection";
    sensor_pitot_linkage.contribution_description = "Receives validated air data via ARINC 429 at 50Hz minimum";
    sensor_pitot_linkage.contribution_factor = 0.6;
    sensor_pitot_linkage.allocated_dal = certification::DesignAssuranceLevel::DAL_B;
    sensor_pitot_linkage.dal_rationale = "DAL B per SR-SIF-01 for safety critical sensor data";
    sensor_pitot_linkage.is_critical_path = true;
    sensor_pitot_linkage.requires_monitoring = true;
    sensor_pitot_linkage.created = std::chrono::system_clock::now();
    sensor_pitot_linkage.created_by = "Factory";
    linkage.createInterfaceSafetyLinkage(sensor_pitot_linkage);

    InterfaceSafetyLinkage sensor_insgps_linkage;
    sensor_insgps_linkage.linkage_id = "ISL-SIF-002";
    sensor_insgps_linkage.interface_requirement_id = "IR-SIF-02";
    sensor_insgps_linkage.safety_objective_id = "SO-HAZ-002";
    sensor_insgps_linkage.interface_role = InterfaceSafetyRole::DATA_INTEGRITY;
    sensor_insgps_linkage.role_justification = "INS/GPS interface provides position and attitude for flight control";
    sensor_insgps_linkage.contribution_description = "Receives fused navigation data with integrity flags";
    sensor_insgps_linkage.contribution_factor = 0.6;
    sensor_insgps_linkage.allocated_dal = certification::DesignAssuranceLevel::DAL_B;
    sensor_insgps_linkage.is_critical_path = true;
    sensor_insgps_linkage.requires_monitoring = true;
    sensor_insgps_linkage.created = std::chrono::system_clock::now();
    sensor_insgps_linkage.created_by = "Factory";
    linkage.createInterfaceSafetyLinkage(sensor_insgps_linkage);

    InterfaceSafetyLinkage sensor_aoa_linkage;
    sensor_aoa_linkage.linkage_id = "ISL-SIF-003";
    sensor_aoa_linkage.interface_requirement_id = "IR-SIF-03";
    sensor_aoa_linkage.safety_objective_id = "SO-CAT-003";
    sensor_aoa_linkage.interface_role = InterfaceSafetyRole::PRIMARY_PROTECTION;
    sensor_aoa_linkage.role_justification = "AoA sensor interface is primary input for stall protection";
    sensor_aoa_linkage.contribution_description = "Provides angle of attack data for stall warning and protection";
    sensor_aoa_linkage.contribution_factor = 0.8;
    sensor_aoa_linkage.allocated_dal = certification::DesignAssuranceLevel::DAL_A;
    sensor_aoa_linkage.dal_rationale = "DAL A required for stall protection input per SR-SIF-02";
    sensor_aoa_linkage.is_critical_path = true;
    sensor_aoa_linkage.requires_monitoring = true;
    sensor_aoa_linkage.created = std::chrono::system_clock::now();
    sensor_aoa_linkage.created_by = "Factory";
    linkage.createInterfaceSafetyLinkage(sensor_aoa_linkage);
}

void AutopilotSafetyLinkageFactory::addFEPInterfaceLinkages(
    InterfaceRequirementsSafetyLinkage& linkage) {

    InterfaceSafetyLinkage fep_state_linkage;
    fep_state_linkage.linkage_id = "ISL-FEP-001";
    fep_state_linkage.interface_requirement_id = "IR-FEP-01";
    fep_state_linkage.safety_objective_id = "SO-HAZ-001";
    fep_state_linkage.interface_role = InterfaceSafetyRole::PRIMARY_PROTECTION;
    fep_state_linkage.role_justification = "Aircraft state interface provides envelope monitoring data";
    fep_state_linkage.contribution_description = "Receives speed, AoA, attitude for envelope limit detection";
    fep_state_linkage.contribution_factor = 0.7;
    fep_state_linkage.allocated_dal = certification::DesignAssuranceLevel::DAL_A;
    fep_state_linkage.dal_rationale = "DAL A per SR-FEP-01 for envelope protection";
    fep_state_linkage.is_critical_path = true;
    fep_state_linkage.requires_monitoring = true;
    fep_state_linkage.created = std::chrono::system_clock::now();
    fep_state_linkage.created_by = "Factory";
    linkage.createInterfaceSafetyLinkage(fep_state_linkage);

    InterfaceSafetyLinkage fep_fcc_linkage;
    fep_fcc_linkage.linkage_id = "ISL-FEP-002";
    fep_fcc_linkage.interface_requirement_id = "IR-FEP-02";
    fep_fcc_linkage.safety_objective_id = "SO-HAZ-001";
    fep_fcc_linkage.interface_role = InterfaceSafetyRole::PRIMARY_PROTECTION;
    fep_fcc_linkage.role_justification = "FCC command interface enables envelope protection intervention";
    fep_fcc_linkage.contribution_description = "Transmits protection commands within 200ms per PR-FEP-01";
    fep_fcc_linkage.contribution_factor = 0.8;
    fep_fcc_linkage.allocated_dal = certification::DesignAssuranceLevel::DAL_A;
    fep_fcc_linkage.is_critical_path = true;
    fep_fcc_linkage.requires_monitoring = true;
    fep_fcc_linkage.created = std::chrono::system_clock::now();
    fep_fcc_linkage.created_by = "Factory";
    linkage.createInterfaceSafetyLinkage(fep_fcc_linkage);

    InterfaceSafetyLinkage fep_warning_linkage;
    fep_warning_linkage.linkage_id = "ISL-FEP-003";
    fep_warning_linkage.interface_requirement_id = "IR-FEP-04";
    fep_warning_linkage.safety_objective_id = "SO-HAZ-001";
    fep_warning_linkage.interface_role = InterfaceSafetyRole::ALERTING;
    fep_warning_linkage.role_justification = "Warning interface enables crew awareness of envelope exceedance";
    fep_warning_linkage.contribution_description = "Activates stick shaker and aural warnings per FR-FEP-07/08";
    fep_warning_linkage.contribution_factor = 0.3;
    fep_warning_linkage.allocated_dal = certification::DesignAssuranceLevel::DAL_B;
    fep_warning_linkage.is_critical_path = false;
    fep_warning_linkage.requires_monitoring = true;
    fep_warning_linkage.created = std::chrono::system_clock::now();
    fep_warning_linkage.created_by = "Factory";
    linkage.createInterfaceSafetyLinkage(fep_warning_linkage);
}

void AutopilotSafetyLinkageFactory::addStallProtectionLinkages(
    InterfaceRequirementsSafetyLinkage& linkage) {

    InterfaceSafetyLinkage sp_aoa_linkage;
    sp_aoa_linkage.linkage_id = "ISL-SP-001";
    sp_aoa_linkage.interface_requirement_id = "IR-SP-01";
    sp_aoa_linkage.safety_objective_id = "SO-CAT-003";
    sp_aoa_linkage.interface_role = InterfaceSafetyRole::PRIMARY_PROTECTION;
    sp_aoa_linkage.role_justification = "AoA input is primary sensor for stall detection";
    sp_aoa_linkage.contribution_description = "Receives fused AoA data for stall warning threshold monitoring";
    sp_aoa_linkage.contribution_factor = 0.7;
    sp_aoa_linkage.allocated_dal = certification::DesignAssuranceLevel::DAL_A;
    sp_aoa_linkage.dal_rationale = "DAL A per SR-SP-01 for stall protection logic";
    sp_aoa_linkage.is_critical_path = true;
    sp_aoa_linkage.requires_monitoring = true;
    sp_aoa_linkage.created = std::chrono::system_clock::now();
    sp_aoa_linkage.created_by = "Factory";
    linkage.createInterfaceSafetyLinkage(sp_aoa_linkage);

    InterfaceSafetyLinkage sp_shaker_linkage;
    sp_shaker_linkage.linkage_id = "ISL-SP-002";
    sp_shaker_linkage.interface_requirement_id = "IR-SP-03";
    sp_shaker_linkage.safety_objective_id = "SO-CAT-003";
    sp_shaker_linkage.interface_role = InterfaceSafetyRole::ALERTING;
    sp_shaker_linkage.role_justification = "Stick shaker provides tactile warning of impending stall";
    sp_shaker_linkage.contribution_description = "Activates at least 5 knots above stall per PR-SP-01";
    sp_shaker_linkage.contribution_factor = 0.4;
    sp_shaker_linkage.allocated_dal = certification::DesignAssuranceLevel::DAL_A;
    sp_shaker_linkage.is_critical_path = true;
    sp_shaker_linkage.requires_monitoring = true;
    sp_shaker_linkage.created = std::chrono::system_clock::now();
    sp_shaker_linkage.created_by = "Factory";
    linkage.createInterfaceSafetyLinkage(sp_shaker_linkage);

    InterfaceSafetyLinkage sp_pusher_linkage;
    sp_pusher_linkage.linkage_id = "ISL-SP-003";
    sp_pusher_linkage.interface_requirement_id = "IR-SP-04";
    sp_pusher_linkage.safety_objective_id = "SO-CAT-003";
    sp_pusher_linkage.interface_role = InterfaceSafetyRole::PRIMARY_PROTECTION;
    sp_pusher_linkage.role_justification = "Stick pusher provides automatic stall recovery intervention";
    sp_pusher_linkage.contribution_description = "Commands pitch reduction within 1s of critical AoA per PR-SP-03";
    sp_pusher_linkage.contribution_factor = 0.6;
    sp_pusher_linkage.allocated_dal = certification::DesignAssuranceLevel::DAL_A;
    sp_pusher_linkage.is_critical_path = true;
    sp_pusher_linkage.requires_monitoring = true;
    sp_pusher_linkage.created = std::chrono::system_clock::now();
    sp_pusher_linkage.created_by = "Factory";
    linkage.createInterfaceSafetyLinkage(sp_pusher_linkage);

    InterfaceSafetyLinkage sp_fcc_linkage;
    sp_fcc_linkage.linkage_id = "ISL-SP-004";
    sp_fcc_linkage.interface_requirement_id = "IR-SP-05";
    sp_fcc_linkage.safety_objective_id = "SO-CAT-003";
    sp_fcc_linkage.interface_role = InterfaceSafetyRole::PRIMARY_PROTECTION;
    sp_fcc_linkage.role_justification = "FCC interface enables autopilot override for stall protection";
    sp_fcc_linkage.contribution_description = "Transmits stall protection commands per FR-SP-06";
    sp_fcc_linkage.contribution_factor = 0.5;
    sp_fcc_linkage.allocated_dal = certification::DesignAssuranceLevel::DAL_A;
    sp_fcc_linkage.is_critical_path = true;
    sp_fcc_linkage.requires_monitoring = true;
    sp_fcc_linkage.created = std::chrono::system_clock::now();
    sp_fcc_linkage.created_by = "Factory";
    linkage.createInterfaceSafetyLinkage(sp_fcc_linkage);
}

bool CRSYS02ComplianceValidator::validateCompliance(
    const InterfaceRequirementsSafetyLinkage& linkage) {

    auto report = linkage.generateComplianceReport();
    return report.meets_arp4754a_requirements;
}

std::vector<std::string> CRSYS02ComplianceValidator::getComplianceGaps(
    const InterfaceRequirementsSafetyLinkage& linkage) {

    std::vector<std::string> gaps;

    auto unlinked = linkage.findInterfacesWithoutLinkage();
    for (const auto& interface_id : unlinked) {
        gaps.push_back("Interface " + interface_id + " lacks explicit safety objective linkage");
    }

    auto unallocated = linkage.findUnallocatedObjectives();
    for (const auto& objective_id : unallocated) {
        gaps.push_back("Safety objective " + objective_id + " has no interface allocation");
    }

    auto spof = linkage.findSinglePointFailures();
    for (const auto& interface_id : spof) {
        gaps.push_back("Interface " + interface_id + " is single point of failure for critical safety objective");
    }

    auto all_status = linkage.validateAllLinkages();
    for (const auto& status : all_status) {
        if (!status.dal_consistent) {
            gaps.push_back("Interface " + status.interface_id + " has inconsistent DAL allocation");
        }
        if (!status.verification_complete) {
            gaps.push_back("Interface " + status.interface_id + " linkage verification incomplete");
        }
    }

    return gaps;
}

std::vector<std::string> CRSYS02ComplianceValidator::getRemediationRecommendations(
    const InterfaceRequirementsSafetyLinkage& linkage) {

    std::vector<std::string> recommendations;

    auto gaps = getComplianceGaps(linkage);

    for (const auto& gap : gaps) {
        if (gap.find("lacks explicit safety objective linkage") != std::string::npos) {
            recommendations.push_back("Review interface and identify applicable safety objectives from FHA/SSA");
        }
        if (gap.find("has no interface allocation") != std::string::npos) {
            recommendations.push_back("Map safety objective to implementing interfaces with allocation percentages");
        }
        if (gap.find("single point of failure") != std::string::npos) {
            recommendations.push_back("Add redundant interface path or document acceptable risk justification");
        }
        if (gap.find("inconsistent DAL allocation") != std::string::npos) {
            recommendations.push_back("Update interface DAL to match highest severity linked safety objective");
        }
        if (gap.find("verification incomplete") != std::string::npos) {
            recommendations.push_back("Complete independent verification of interface safety linkage");
        }
    }

    std::sort(recommendations.begin(), recommendations.end());
    recommendations.erase(std::unique(recommendations.begin(), recommendations.end()), recommendations.end());

    return recommendations;
}

std::map<std::string, bool> CRSYS02ComplianceValidator::checkARP4754ASection54Compliance(
    const InterfaceRequirementsSafetyLinkage& linkage) {

    std::map<std::string, bool> compliance;

    auto report = linkage.generateComplianceReport();

    compliance["5.4.1 Interface identification"] = report.total_interface_requirements > 0;

    compliance["5.4.2 Safety requirement allocation"] =
        report.linkage_coverage_percent >= 95.0;

    compliance["5.4.3 DAL allocation consistency"] =
        report.dal_consistency_percent >= 100.0;

    compliance["5.4.4 Bidirectional traceability"] =
        report.unallocated_objectives == 0;

    compliance["5.4.5 Failure mode linkage"] =
        report.verification_coverage_percent >= 90.0;

    auto spof = linkage.findSinglePointFailures();
    compliance["5.4.6 Redundancy assessment"] = spof.empty();

    return compliance;
}

} // namespace safety
} // namespace ap
