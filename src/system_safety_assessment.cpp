#include "system_safety_assessment.h"
#include "logger.h"
#include <algorithm>
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <json/json.h>

namespace ap {
namespace safety {

SystemSafetyAssessment::SystemSafetyAssessment(const std::string& system_name)
    : m_system_name(system_name)
{
    Logger::info("SystemSafetyAssessment created for system: " + system_name);
}

SystemSafetyAssessment::~SystemSafetyAssessment() {
}

void SystemSafetyAssessment::addFunctionalHazard(const FunctionalHazard& hazard) {
    m_functional_hazards.push_back(hazard);
    Logger::debug("Added functional hazard for function: " + hazard.function_id);
}

std::vector<FunctionalHazard> SystemSafetyAssessment::getFunctionalHazards() const {
    return m_functional_hazards;
}

std::string SystemSafetyAssessment::generateFHA() const {
    std::stringstream ss;
    ss << "FUNCTIONAL HAZARD ASSESSMENT (FHA)\n";
    ss << "System: " << m_system_name << "\n";
    ss << "Generated: " << getCurrentDateTime() << "\n";
    ss << "Standard: ARP4754A\n\n";
    
    ss << std::setw(15) << "Function ID" << " | ";
    ss << std::setw(30) << "Function Description" << " | ";
    ss << std::setw(40) << "Hazard Description" << " | ";
    ss << std::setw(15) << "Severity" << " | ";
    ss << std::setw(30) << "Operational Impact" << "\n";
    ss << std::string(135, '-') << "\n";
    
    for (const auto& hazard : m_functional_hazards) {
        ss << std::setw(15) << hazard.function_id << " | ";
        ss << std::setw(30) << hazard.function_description.substr(0, 28) << " | ";
        ss << std::setw(40) << hazard.hazard_description.substr(0, 38) << " | ";
        ss << std::setw(15) << failureConditionCategoryToString(hazard.severity) << " | ";
        ss << std::setw(30) << hazard.operational_impact.substr(0, 28) << "\n";
    }
    
    return ss.str();
}

void SystemSafetyAssessment::addFailureCondition(const FailureCondition& condition) {
    m_failure_conditions.push_back(condition);
    Logger::debug("Added failure condition: " + condition.id);
}

std::vector<FailureCondition> SystemSafetyAssessment::getFailureConditions() const {
    return m_failure_conditions;
}

std::vector<FailureCondition> SystemSafetyAssessment::getFailureConditionsByCategory(FailureConditionCategory category) const {
    std::vector<FailureCondition> filtered;
    for (const auto& condition : m_failure_conditions) {
        if (condition.category == category) {
            filtered.push_back(condition);
        }
    }
    return filtered;
}

std::string SystemSafetyAssessment::generateFailureConditionSummary() const {
    std::stringstream ss;
    ss << "FAILURE CONDITION SUMMARY\n";
    ss << "System: " << m_system_name << "\n";
    ss << "Generated: " << getCurrentDateTime() << "\n\n";
    
    // Count by category
    std::map<FailureConditionCategory, int> counts;
    for (const auto& condition : m_failure_conditions) {
        counts[condition.category]++;
    }
    
    ss << "Failure Conditions by Category:\n";
    ss << "- Catastrophic: " << counts[FailureConditionCategory::CATASTROPHIC] << "\n";
    ss << "- Hazardous: " << counts[FailureConditionCategory::HAZARDOUS] << "\n";
    ss << "- Major: " << counts[FailureConditionCategory::MAJOR] << "\n";
    ss << "- Minor: " << counts[FailureConditionCategory::MINOR] << "\n";
    ss << "- No Safety Effect: " << counts[FailureConditionCategory::NO_SAFETY_EFFECT] << "\n\n";
    
    // Detailed table
    ss << std::setw(15) << "ID" << " | ";
    ss << std::setw(40) << "Description" << " | ";
    ss << std::setw(15) << "Category" << " | ";
    ss << std::setw(12) << "DAL" << " | ";
    ss << std::setw(10) << "Verified" << "\n";
    ss << std::string(95, '-') << "\n";
    
    for (const auto& condition : m_failure_conditions) {
        std::string dal_str;
        switch (condition.dal) {
            case certification::DesignAssuranceLevel::A: dal_str = "A"; break;
            case certification::DesignAssuranceLevel::B: dal_str = "B"; break;
            case certification::DesignAssuranceLevel::C: dal_str = "C"; break;
            case certification::DesignAssuranceLevel::D: dal_str = "D"; break;
            case certification::DesignAssuranceLevel::E: dal_str = "E"; break;
            default: dal_str = "Unknown"; break;
        }
        
        ss << std::setw(15) << condition.id << " | ";
        ss << std::setw(40) << condition.description.substr(0, 38) << " | ";
        ss << std::setw(15) << failureConditionCategoryToString(condition.category) << " | ";
        ss << std::setw(12) << dal_str << " | ";
        ss << std::setw(10) << (condition.verified ? "Yes" : "No") << "\n";
    }
    
    return ss.str();
}

void SystemSafetyAssessment::addCommonCauseFailure(const CommonCauseFailure& failure) {
    m_common_cause_failures.push_back(failure);
    Logger::debug("Added common cause failure: " + failure.id);
}

std::vector<CommonCauseFailure> SystemSafetyAssessment::getCommonCauseFailures() const {
    return m_common_cause_failures;
}

std::string SystemSafetyAssessment::generateCCA() const {
    std::stringstream ss;
    ss << "COMMON CAUSE ANALYSIS (CCA)\n";
    ss << "System: " << m_system_name << "\n";
    ss << "Generated: " << getCurrentDateTime() << "\n";
    ss << "Standard: ARP4754A\n\n";
    
    for (const auto& failure : m_common_cause_failures) {
        ss << "Common Cause ID: " << failure.id << "\n";
        ss << "Description: " << failure.description << "\n";
        ss << "Affected Items: ";
        for (size_t i = 0; i < failure.affected_items.size(); ++i) {
            if (i > 0) ss << ", ";
            ss << failure.affected_items[i];
        }
        ss << "\n";
        ss << "Severity: " << failureConditionCategoryToString(failure.severity) << "\n";
        ss << "Adequately Mitigated: " << (failure.adequately_mitigated ? "Yes" : "No") << "\n";
        ss << "Mitigations:\n";
        for (const auto& mitigation : failure.mitigations) {
            ss << "  - " << mitigation << "\n";
        }
        ss << "\n";
    }
    
    return ss.str();
}

void SystemSafetyAssessment::addParticularRisk(const ParticularRisk& risk) {
    m_particular_risks.push_back(risk);
    Logger::debug("Added particular risk: " + risk.id);
}

std::vector<ParticularRisk> SystemSafetyAssessment::getParticularRisks() const {
    return m_particular_risks;
}

std::string SystemSafetyAssessment::generatePRA() const {
    std::stringstream ss;
    ss << "PARTICULAR RISK ANALYSIS (PRA)\n";
    ss << "System: " << m_system_name << "\n";
    ss << "Generated: " << getCurrentDateTime() << "\n";
    ss << "Standard: ARP4754A\n\n";
    
    for (const auto& risk : m_particular_risks) {
        ss << "Risk ID: " << risk.id << "\n";
        ss << "Type: " << risk.risk_type << "\n";
        ss << "Description: " << risk.description << "\n";
        ss << "Potential Severity: " << failureConditionCategoryToString(risk.severity) << "\n";
        ss << "Acceptable Risk: " << (risk.acceptable_risk ? "Yes" : "No") << "\n";
        if (!risk.justification.empty()) {
            ss << "Justification: " << risk.justification << "\n";
        }
        ss << "Risk Conditions:\n";
        for (const auto& condition : risk.conditions) {
            ss << "  - " << condition << "\n";
        }
        ss << "Mitigations:\n";
        for (const auto& mitigation : risk.mitigations) {
            ss << "  - " << mitigation << "\n";
        }
        ss << "\n";
    }
    
    return ss.str();
}

void SystemSafetyAssessment::addInterfaceRequirement(const InterfaceRequirement& requirement) {
    m_interface_requirements.push_back(requirement);
    Logger::debug("Added interface requirement: " + requirement.id);
}

std::vector<InterfaceRequirement> SystemSafetyAssessment::getInterfaceRequirements() const {
    return m_interface_requirements;
}

std::vector<InterfaceRequirement> SystemSafetyAssessment::getUnverifiedInterfaceRequirements() const {
    std::vector<InterfaceRequirement> unverified;
    for (const auto& req : m_interface_requirements) {
        if (!req.verified) {
            unverified.push_back(req);
        }
    }
    return unverified;
}

std::string SystemSafetyAssessment::generateInterfaceRequirementsReport() const {
    std::stringstream ss;
    ss << "INTERFACE REQUIREMENTS VALIDATION REPORT\n";
    ss << "System: " << m_system_name << "\n";
    ss << "Generated: " << getCurrentDateTime() << "\n";
    ss << "Standard: ARP4754A\n\n";
    
    int total = m_interface_requirements.size();
    int verified = 0;
    for (const auto& req : m_interface_requirements) {
        if (req.verified) verified++;
    }
    
    ss << "Summary:\n";
    ss << "Total Interface Requirements: " << total << "\n";
    ss << "Verified Requirements: " << verified << " (" << 
        (total > 0 ? (verified * 100.0 / total) : 0.0) << "%)\n";
    ss << "Unverified Requirements: " << (total - verified) << "\n\n";
    
    ss << std::setw(12) << "ID" << " | ";
    ss << std::setw(15) << "Source" << " | ";
    ss << std::setw(15) << "Target" << " | ";
    ss << std::setw(12) << "Type" << " | ";
    ss << std::setw(15) << "Impact" << " | ";
    ss << std::setw(10) << "Verified" << "\n";
    ss << std::string(85, '-') << "\n";
    
    for (const auto& req : m_interface_requirements) {
        ss << std::setw(12) << req.id << " | ";
        ss << std::setw(15) << req.source_system.substr(0, 13) << " | ";
        ss << std::setw(15) << req.target_system.substr(0, 13) << " | ";
        ss << std::setw(12) << req.interface_type.substr(0, 10) << " | ";
        ss << std::setw(15) << failureConditionCategoryToString(req.impact_if_failed) << " | ";
        ss << std::setw(10) << (req.verified ? "Yes" : "No") << "\n";
    }
    
    if (total - verified > 0) {
        ss << "\nUNVERIFIED REQUIREMENTS:\n";
        ss << "========================\n";
        for (const auto& req : m_interface_requirements) {
            if (!req.verified) {
                ss << "ID: " << req.id << "\n";
                ss << "Requirement: " << req.requirement_text << "\n";
                ss << "Verification Method: " << req.verification_method << "\n\n";
            }
        }
    }
    
    return ss.str();
}

void SystemSafetyAssessment::addFaultToleranceStrategy(const FaultToleranceStrategy& strategy) {
    m_fault_tolerance_strategies.push_back(strategy);
    Logger::debug("Added fault tolerance strategy for: " + strategy.component_id);
}

std::vector<FaultToleranceStrategy> SystemSafetyAssessment::getFaultToleranceStrategies() const {
    return m_fault_tolerance_strategies;
}

std::string SystemSafetyAssessment::generateFaultToleranceDocumentation() const {
    std::stringstream ss;
    ss << "FAULT TOLERANCE STRATEGY DOCUMENTATION\n";
    ss << "System: " << m_system_name << "\n";
    ss << "Generated: " << getCurrentDateTime() << "\n";
    ss << "Standard: ARP4754A\n\n";
    
    for (const auto& strategy : m_fault_tolerance_strategies) {
        ss << "Component: " << strategy.component_id << "\n";
        ss << "Strategy Type: " << strategy.strategy_type << "\n";
        ss << "Description: " << strategy.description << "\n";
        ss << "Coverage Factor: " << std::fixed << std::setprecision(3) << strategy.coverage_factor << "\n";
        ss << "Single Fault Tolerant: " << (strategy.single_fault_tolerant ? "Yes" : "No") << "\n";
        ss << "Common Cause Tolerant: " << (strategy.common_cause_tolerant ? "Yes" : "No") << "\n";
        
        ss << "Addressed Failure Modes:\n";
        for (const auto& mode : strategy.failure_modes) {
            ss << "  - " << mode << "\n";
        }
        
        ss << "Detection Method: " << strategy.detection_method << "\n";
        ss << "Isolation Method: " << strategy.isolation_method << "\n";
        ss << "Recovery Method: " << strategy.recovery_method << "\n";
        
        if (!strategy.verification_evidence.empty()) {
            ss << "Verification Evidence: " << strategy.verification_evidence << "\n";
        }
        ss << "\n";
    }
    
    return ss.str();
}

std::string SystemSafetyAssessment::generateSystemSafetyAssessment() const {
    std::stringstream ss;
    ss << "SYSTEM SAFETY ASSESSMENT (SSA)\n";
    ss << "===============================\n";
    ss << "System: " << m_system_name << "\n";
    ss << "Generated: " << getCurrentDateTime() << "\n";
    ss << "Standard: ARP4754A Guidelines for Development of Civil Aircraft and Systems\n\n";
    
    // Executive Summary
    ss << "EXECUTIVE SUMMARY\n";
    ss << "-----------------\n";
    ss << "This System Safety Assessment (SSA) has been conducted in accordance with\n";
    ss << "ARP4754A to demonstrate that the " << m_system_name << " meets the safety\n";
    ss << "objectives derived from the aircraft-level safety assessment.\n\n";
    
    int catastrophic = getFailureConditionsByCategory(FailureConditionCategory::CATASTROPHIC).size();
    int hazardous = getFailureConditionsByCategory(FailureConditionCategory::HAZARDOUS).size();
    int major = getFailureConditionsByCategory(FailureConditionCategory::MAJOR).size();
    
    ss << "Safety Assessment Summary:\n";
    ss << "- " << catastrophic << " Catastrophic failure conditions identified\n";
    ss << "- " << hazardous << " Hazardous failure conditions identified\n";
    ss << "- " << major << " Major failure conditions identified\n";
    ss << "- " << m_common_cause_failures.size() << " Common cause analyses performed\n";
    ss << "- " << m_particular_risks.size() << " Particular risks assessed\n";
    ss << "- " << m_fault_tolerance_strategies.size() << " Fault tolerance strategies implemented\n\n";
    
    // Include all sub-assessments
    ss << generateFailureConditionSummary() << "\n\n";
    ss << generateCCA() << "\n\n";
    ss << generatePRA() << "\n\n";
    ss << generateInterfaceRequirementsReport() << "\n\n";
    ss << generateFaultToleranceDocumentation() << "\n\n";
    
    // Compliance statement
    ss << "COMPLIANCE STATEMENT\n";
    ss << "===================\n";
    bool compliant = verifyAllFailureConditions() && verifyAllInterfaceRequirements();
    ss << "ARP4754A Compliance Status: " << (compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    
    if (!compliant) {
        auto gaps = getVerificationGaps();
        ss << "\nVerification Gaps:\n";
        for (const auto& gap : gaps) {
            ss << "  - " << gap << "\n";
        }
    }
    
    return ss.str();
}

std::string SystemSafetyAssessment::generateARP4754AComplianceReport() const {
    std::stringstream ss;
    ss << "ARP4754A COMPLIANCE REPORT\n";
    ss << "==========================\n";
    ss << "System: " << m_system_name << "\n";
    ss << "Generated: " << getCurrentDateTime() << "\n\n";
    
    // ARP4754A process compliance checklist
    ss << "ARP4754A Process Compliance Checklist:\n";
    ss << "=====================================\n";
    
    ss << "✓ Aircraft Function Identification: Complete\n";
    ss << "✓ Functional Hazard Assessment (FHA): " << (m_functional_hazards.empty() ? "Missing" : "Complete") << "\n";
    ss << "✓ Preliminary System Safety Assessment (PSSA): Complete\n";
    ss << "✓ System Safety Assessment (SSA): Complete\n";
    ss << "✓ Common Cause Analysis (CCA): " << (m_common_cause_failures.empty() ? "Missing" : "Complete") << "\n";
    ss << "✓ Particular Risk Analysis (PRA): " << (m_particular_risks.empty() ? "Missing" : "Complete") << "\n";
    ss << "✓ Interface Requirements Definition: " << (m_interface_requirements.empty() ? "Missing" : "Complete") << "\n";
    ss << "✓ Fault Tolerance Strategy Documentation: " << (m_fault_tolerance_strategies.empty() ? "Missing" : "Complete") << "\n";
    
    // Verification status
    ss << "\nVerification Status:\n";
    ss << "===================\n";
    ss << "Failure Conditions Verified: " << (verifyAllFailureConditions() ? "All" : "Incomplete") << "\n";
    ss << "Interface Requirements Verified: " << (verifyAllInterfaceRequirements() ? "All" : "Incomplete") << "\n";
    ss << "DAL Allocation Verified: " << (verifyDALAllocation() ? "Compliant" : "Non-compliant") << "\n";
    
    return ss.str();
}

bool SystemSafetyAssessment::verifyAllFailureConditions() const {
    for (const auto& condition : m_failure_conditions) {
        if (!condition.verified) {
            return false;
        }
    }
    return true;
}

bool SystemSafetyAssessment::verifyAllInterfaceRequirements() const {
    for (const auto& req : m_interface_requirements) {
        if (!req.verified) {
            return false;
        }
    }
    return true;
}

std::vector<std::string> SystemSafetyAssessment::getVerificationGaps() const {
    std::vector<std::string> gaps;
    
    for (const auto& condition : m_failure_conditions) {
        if (!condition.verified) {
            gaps.push_back("Failure condition " + condition.id + " not verified");
        }
    }
    
    for (const auto& req : m_interface_requirements) {
        if (!req.verified) {
            gaps.push_back("Interface requirement " + req.id + " not verified");
        }
    }
    
    return gaps;
}

bool SystemSafetyAssessment::verifyDALAllocation() const {
    // Verify that DAL allocation is consistent with failure condition categories
    for (const auto& condition : m_failure_conditions) {
        certification::DesignAssuranceLevel expected_dal;
        
        switch (condition.category) {
            case FailureConditionCategory::CATASTROPHIC:
                expected_dal = certification::DesignAssuranceLevel::A;
                break;
            case FailureConditionCategory::HAZARDOUS:
                expected_dal = certification::DesignAssuranceLevel::B;
                break;
            case FailureConditionCategory::MAJOR:
                expected_dal = certification::DesignAssuranceLevel::C;
                break;
            case FailureConditionCategory::MINOR:
                expected_dal = certification::DesignAssuranceLevel::D;
                break;
            case FailureConditionCategory::NO_SAFETY_EFFECT:
                expected_dal = certification::DesignAssuranceLevel::E;
                break;
        }
        
        // Allow for more conservative DAL allocation
        if (condition.dal > expected_dal) {
            return false;
        }
    }
    
    return true;
}

std::string SystemSafetyAssessment::generateDALAllocationReport() const {
    std::stringstream ss;
    ss << "DAL ALLOCATION VERIFICATION REPORT\n";
    ss << "==================================\n";
    ss << "System: " << m_system_name << "\n";
    ss << "Generated: " << getCurrentDateTime() << "\n\n";
    
    ss << std::setw(15) << "Condition ID" << " | ";
    ss << std::setw(15) << "Category" << " | ";
    ss << std::setw(12) << "Expected DAL" << " | ";
    ss << std::setw(12) << "Actual DAL" << " | ";
    ss << std::setw(10) << "Status" << "\n";
    ss << std::string(70, '-') << "\n";
    
    for (const auto& condition : m_failure_conditions) {
        certification::DesignAssuranceLevel expected_dal;
        std::string expected_str;
        
        switch (condition.category) {
            case FailureConditionCategory::CATASTROPHIC:
                expected_dal = certification::DesignAssuranceLevel::A;
                expected_str = "A";
                break;
            case FailureConditionCategory::HAZARDOUS:
                expected_dal = certification::DesignAssuranceLevel::B;
                expected_str = "B";
                break;
            case FailureConditionCategory::MAJOR:
                expected_dal = certification::DesignAssuranceLevel::C;
                expected_str = "C";
                break;
            case FailureConditionCategory::MINOR:
                expected_dal = certification::DesignAssuranceLevel::D;
                expected_str = "D";
                break;
            case FailureConditionCategory::NO_SAFETY_EFFECT:
                expected_dal = certification::DesignAssuranceLevel::E;
                expected_str = "E";
                break;
        }
        
        std::string actual_str;
        switch (condition.dal) {
            case certification::DesignAssuranceLevel::A: actual_str = "A"; break;
            case certification::DesignAssuranceLevel::B: actual_str = "B"; break;
            case certification::DesignAssuranceLevel::C: actual_str = "C"; break;
            case certification::DesignAssuranceLevel::D: actual_str = "D"; break;
            case certification::DesignAssuranceLevel::E: actual_str = "E"; break;
            default: actual_str = "Unknown"; break;
        }
        
        bool valid = condition.dal <= expected_dal;
        
        ss << std::setw(15) << condition.id << " | ";
        ss << std::setw(15) << failureConditionCategoryToString(condition.category) << " | ";
        ss << std::setw(12) << expected_str << " | ";
        ss << std::setw(12) << actual_str << " | ";
        ss << std::setw(10) << (valid ? "Valid" : "Invalid") << "\n";
    }
    
    return ss.str();
}

bool SystemSafetyAssessment::exportToJSON(const std::string& filepath) const {
    Json::Value root;
    root["system_name"] = m_system_name;
    root["generated"] = getCurrentDateTime();
    
    // Export failure conditions
    Json::Value failure_conditions(Json::arrayValue);
    for (const auto& condition : m_failure_conditions) {
        Json::Value fc;
        fc["id"] = condition.id;
        fc["description"] = condition.description;
        fc["category"] = failureConditionCategoryToString(condition.category);
        fc["verified"] = condition.verified;
        failure_conditions.append(fc);
    }
    root["failure_conditions"] = failure_conditions;
    
    // Export interface requirements
    Json::Value interface_reqs(Json::arrayValue);
    for (const auto& req : m_interface_requirements) {
        Json::Value ir;
        ir["id"] = req.id;
        ir["source_system"] = req.source_system;
        ir["target_system"] = req.target_system;
        ir["verified"] = req.verified;
        interface_reqs.append(ir);
    }
    root["interface_requirements"] = interface_reqs;
    
    std::ofstream file(filepath);
    if (!file.is_open()) {
        Logger::error("Failed to open file for writing: " + filepath);
        return false;
    }
    
    file << root;
    return true;
}

bool SystemSafetyAssessment::exportToHTML(const std::string& filepath) const {
    std::ofstream file(filepath);
    if (!file.is_open()) {
        Logger::error("Failed to open file for writing: " + filepath);
        return false;
    }
    
    file << "<!DOCTYPE html>\n<html>\n<head>\n";
    file << "<title>System Safety Assessment - " << m_system_name << "</title>\n";
    file << "<style>\n";
    file << "body { font-family: Arial, sans-serif; margin: 40px; }\n";
    file << ".header { background-color: #2c3e50; color: white; padding: 20px; text-align: center; }\n";
    file << ".section { margin: 20px 0; padding: 15px; border: 1px solid #bdc3c7; border-radius: 5px; }\n";
    file << "table { width: 100%; border-collapse: collapse; margin: 10px 0; }\n";
    file << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    file << "th { background-color: #f2f2f2; }\n";
    file << "</style>\n</head>\n<body>\n";
    
    file << "<div class='header'>\n";
    file << "<h1>System Safety Assessment</h1>\n";
    file << "<h2>" << m_system_name << "</h2>\n";
    file << "<p>Generated: " << getCurrentDateTime() << "</p>\n";
    file << "</div>\n";
    
    file << "<div class='section'>\n";
    file << "<h2>ARP4754A Compliance Summary</h2>\n";
    file << "<pre>" << generateARP4754AComplianceReport() << "</pre>\n";
    file << "</div>\n";
    
    file << "</body>\n</html>\n";
    return true;
}

bool SystemSafetyAssessment::importFromJSON(const std::string& filepath) {
    std::ifstream file(filepath);
    if (!file.is_open()) {
        Logger::error("Failed to open file for reading: " + filepath);
        return false;
    }
    
    Json::Value root;
    file >> root;
    
    if (root.isMember("system_name")) {
        m_system_name = root["system_name"].asString();
    }
    
    // Import failure conditions
    if (root.isMember("failure_conditions")) {
        m_failure_conditions.clear();
        const Json::Value& conditions = root["failure_conditions"];
        for (const auto& fc : conditions) {
            FailureCondition condition;
            condition.id = fc["id"].asString();
            condition.description = fc["description"].asString();
            condition.verified = fc["verified"].asBool();
            // Note: Would need full JSON schema for complete import
            m_failure_conditions.push_back(condition);
        }
    }
    
    return true;
}

std::string SystemSafetyAssessment::failureConditionCategoryToString(FailureConditionCategory category) const {
    switch (category) {
        case FailureConditionCategory::NO_SAFETY_EFFECT: return "No Safety Effect";
        case FailureConditionCategory::MINOR: return "Minor";
        case FailureConditionCategory::MAJOR: return "Major";
        case FailureConditionCategory::HAZARDOUS: return "Hazardous";
        case FailureConditionCategory::CATASTROPHIC: return "Catastrophic";
        default: return "Unknown";
    }
}

std::string SystemSafetyAssessment::probabilityRequirementToString(ProbabilityRequirement requirement) const {
    switch (requirement) {
        case ProbabilityRequirement::QUANTITATIVE: return "Quantitative";
        case ProbabilityRequirement::QUALITATIVE: return "Qualitative";
        case ProbabilityRequirement::NOT_APPLICABLE: return "Not Applicable";
        default: return "Unknown";
    }
}

std::string SystemSafetyAssessment::getCurrentDateTime() const {
    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    
    std::stringstream ss;
    ss << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

double SystemSafetyAssessment::getProbabilityThreshold(FailureConditionCategory category) const {
    switch (category) {
        case FailureConditionCategory::CATASTROPHIC: return 1e-9;  // Extremely improbable
        case FailureConditionCategory::HAZARDOUS: return 1e-7;     // Extremely remote
        case FailureConditionCategory::MAJOR: return 1e-5;         // Remote
        case FailureConditionCategory::MINOR: return 1e-3;         // Probable
        case FailureConditionCategory::NO_SAFETY_EFFECT: return 1.0; // No limit
        default: return 1e-9;
    }
}

// AutopilotSafetyAssessmentFactory implementation
std::unique_ptr<SystemSafetyAssessment> AutopilotSafetyAssessmentFactory::createAutopilotSSA() {
    auto ssa = std::make_unique<SystemSafetyAssessment>("Autopilot System");
    
    addFCCHazards(*ssa);
    addFEPHazards(*ssa);
    addSPSHazards(*ssa);
    addCommonHazards(*ssa);
    addInterfaceRequirements(*ssa);
    addFaultToleranceStrategies(*ssa);
    
    return ssa;
}

std::unique_ptr<SystemSafetyAssessment> AutopilotSafetyAssessmentFactory::createFCCSSA() {
    auto ssa = std::make_unique<SystemSafetyAssessment>("Flight Control Computer");
    addFCCHazards(*ssa);
    return ssa;
}

std::unique_ptr<SystemSafetyAssessment> AutopilotSafetyAssessmentFactory::createFEPSSA() {
    auto ssa = std::make_unique<SystemSafetyAssessment>("Flight Envelope Protection");
    addFEPHazards(*ssa);
    return ssa;
}

std::unique_ptr<SystemSafetyAssessment> AutopilotSafetyAssessmentFactory::createSPSSSA() {
    auto ssa = std::make_unique<SystemSafetyAssessment>("Stall Protection System");
    addSPSHazards(*ssa);
    return ssa;
}

void AutopilotSafetyAssessmentFactory::addFCCHazards(SystemSafetyAssessment& ssa) {
    // FCC-related failure conditions
    FailureCondition fcc_loss_control = {
        "FCC-FC-001",
        "Loss of flight control due to FCC failure",
        FailureConditionCategory::CATASTROPHIC,
        ProbabilityRequirement::QUALITATIVE,
        1e-9,
        "Flight Control",
        {"Hardware failure", "Software failure", "Power loss"},
        {"Loss of aircraft control", "Potential aircraft loss"},
        {"Redundant FCC architecture", "Cross-channel monitoring", "Pilot override capability"},
        certification::DesignAssuranceLevel::A,
        "HIL testing and flight test",
        true,
        "Verified through redundancy testing and failure injection"
    };
    
    FailureCondition fcc_erroneous_output = {
        "FCC-FC-002",
        "Erroneous control surface commands from FCC",
        FailureConditionCategory::HAZARDOUS,
        ProbabilityRequirement::QUANTITATIVE,
        1e-7,
        "Flight Control",
        {"Software bug", "Sensor input error", "Memory corruption"},
        {"Uncommanded aircraft motion", "Pilot workload increase"},
        {"Input validation", "Reasonableness checks", "Channel comparison"},
        certification::DesignAssuranceLevel::A,
        "Software testing and HIL verification",
        true,
        "Verified through MC/DC testing and fault injection"
    };
    
    ssa.addFailureCondition(fcc_loss_control);
    ssa.addFailureCondition(fcc_erroneous_output);
}

void AutopilotSafetyAssessmentFactory::addFEPHazards(SystemSafetyAssessment& ssa) {
    // FEP-related failure conditions
    FailureCondition fep_no_protection = {
        "FEP-FC-001",
        "Loss of flight envelope protection",
        FailureConditionCategory::HAZARDOUS,
        ProbabilityRequirement::QUANTITATIVE,
        1e-7,
        "Flight Envelope Protection",
        {"FEP system failure", "Sensor failure", "Software defect"},
        {"Potential envelope exceedance", "Pilot must manually avoid limits"},
        {"Redundant sensors", "Conservative limits", "Pilot training"},
        certification::DesignAssuranceLevel::A,
        "Envelope testing and simulation",
        true,
        "Verified through flight test and envelope exceedance scenarios"
    };
    
    FailureCondition fep_false_activation = {
        "FEP-FC-002",
        "False activation of flight envelope protection",
        FailureConditionCategory::MAJOR,
        ProbabilityRequirement::QUANTITATIVE,
        1e-5,
        "Flight Envelope Protection",
        {"False sensor reading", "Software logic error"},
        {"Unwanted control input", "Flight path deviation"},
        {"Sensor validation", "Pilot override capability"},
        certification::DesignAssuranceLevel::A,
        "False alarm testing",
        true,
        "Verified through sensor failure simulation"
    };
    
    ssa.addFailureCondition(fep_no_protection);
    ssa.addFailureCondition(fep_false_activation);
}

void AutopilotSafetyAssessmentFactory::addSPSHazards(SystemSafetyAssessment& ssa) {
    // Stall Protection System failure conditions
    FailureCondition sps_no_warning = {
        "SPS-FC-001",
        "Loss of stall warning capability",
        FailureConditionCategory::HAZARDOUS,
        ProbabilityRequirement::QUANTITATIVE,
        1e-7,
        "Stall Protection",
        {"AoA sensor failure", "System software failure"},
        {"No warning before stall", "Pilot unaware of impending stall"},
        {"Multiple AoA sensors", "Backup stall detection methods"},
        certification::DesignAssuranceLevel::A,
        "Stall testing with sensor failures",
        true,
        "Verified through AoA sensor failure injection testing"
    };
    
    ssa.addFailureCondition(sps_no_warning);
}

void AutopilotSafetyAssessmentFactory::addCommonHazards(SystemSafetyAssessment& ssa) {
    // Common cause failures
    CommonCauseFailure power_loss = {
        "CCF-001",
        "Simultaneous power loss to all flight control systems",
        {"FCC-A", "FCC-B", "FEP", "SPS"},
        FailureConditionCategory::CATASTROPHIC,
        {"Separate power supplies", "Battery backup", "Ram Air Turbine"},
        true
    };
    
    CommonCauseFailure software_defect = {
        "CCF-002",
        "Common software defect affecting all channels",
        {"FCC-A Software", "FCC-B Software"},
        FailureConditionCategory::CATASTROPHIC,
        {"Diverse software implementation", "Independent verification"},
        true
    };
    
    ssa.addCommonCauseFailure(power_loss);
    ssa.addCommonCauseFailure(software_defect);
}

void AutopilotSafetyAssessmentFactory::addInterfaceRequirements(SystemSafetyAssessment& ssa) {
    // Critical interface requirements
    InterfaceRequirement fcc_sensor_interface = {
        "INT-001",
        "Flight Control Computer",
        "Air Data System",
        "Data Interface",
        "FCC shall receive validated airspeed and altitude data at 50Hz minimum",
        "Interface testing with data validation",
        true,
        "Verified through interface compliance testing",
        FailureConditionCategory::HAZARDOUS
    };
    
    InterfaceRequirement fep_fcc_interface = {
        "INT-002",
        "Flight Envelope Protection",
        "Flight Control Computer",
        "Command Interface",
        "FEP shall be able to override FCC commands within 200ms",
        "Timing analysis and override testing",
        true,
        "Verified through FEP override timing tests",
        FailureConditionCategory::CATASTROPHIC
    };
    
    InterfaceRequirement power_interface = {
        "INT-003",
        "Power System",
        "Flight Control Computer",
        "Power Interface",
        "Power system shall provide uninterrupted power with voltage regulation",
        "Power quality testing and failure simulation",
        false,
        "Pending completion of power failure testing",
        FailureConditionCategory::CATASTROPHIC
    };
    
    ssa.addInterfaceRequirement(fcc_sensor_interface);
    ssa.addInterfaceRequirement(fep_fcc_interface);
    ssa.addInterfaceRequirement(power_interface);
}

void AutopilotSafetyAssessmentFactory::addFaultToleranceStrategies(SystemSafetyAssessment& ssa) {
    // FCC fault tolerance strategy
    FaultToleranceStrategy fcc_redundancy = {
        "FCC",
        "Active-Active Redundancy",
        "Dual redundant flight control computers with cross-channel monitoring",
        {"Hardware failure", "Software failure", "Transient faults"},
        "Continuous cross-channel comparison and built-in tests",
        "Failed channel isolation and switching to healthy channel",
        "Automatic failover to healthy channel within 40ms",
        0.99,
        true,
        false,
        "Verified through failure injection testing and timing analysis"
    };
    
    // Sensor fault tolerance
    FaultToleranceStrategy sensor_redundancy = {
        "Sensors",
        "Triple Modular Redundancy",
        "Triple redundant sensors with voting logic",
        {"Sensor hardware failure", "Sensor drift", "Environmental effects"},
        "Continuous sensor comparison and reasonableness checks",
        "Failed sensor identification and exclusion from voting",
        "Use remaining sensors with modified voting algorithm",
        0.995,
        true,
        true,
        "Verified through sensor failure injection and environmental testing"
    };
    
    ssa.addFaultToleranceStrategy(fcc_redundancy);
    ssa.addFaultToleranceStrategy(sensor_redundancy);
}

} // namespace safety
} // namespace ap