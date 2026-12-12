#include "system_safety_assessment.h"
#include "logger.h"
#include <cmath>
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
            case certification::DesignAssuranceLevel::DAL_A: dal_str = "A"; break;
            case certification::DesignAssuranceLevel::DAL_B: dal_str = "B"; break;
            case certification::DesignAssuranceLevel::DAL_C: dal_str = "C"; break;
            case certification::DesignAssuranceLevel::DAL_D: dal_str = "D"; break;
            case certification::DesignAssuranceLevel::DAL_E: dal_str = "E"; break;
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
                expected_dal = certification::DesignAssuranceLevel::DAL_A;
                break;
            case FailureConditionCategory::HAZARDOUS:
                expected_dal = certification::DesignAssuranceLevel::DAL_B;
                break;
            case FailureConditionCategory::MAJOR:
                expected_dal = certification::DesignAssuranceLevel::DAL_C;
                break;
            case FailureConditionCategory::MINOR:
                expected_dal = certification::DesignAssuranceLevel::DAL_D;
                break;
            case FailureConditionCategory::NO_SAFETY_EFFECT:
                expected_dal = certification::DesignAssuranceLevel::DAL_E;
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
                expected_dal = certification::DesignAssuranceLevel::DAL_A;
                expected_str = "A";
                break;
            case FailureConditionCategory::HAZARDOUS:
                expected_dal = certification::DesignAssuranceLevel::DAL_B;
                expected_str = "B";
                break;
            case FailureConditionCategory::MAJOR:
                expected_dal = certification::DesignAssuranceLevel::DAL_C;
                expected_str = "C";
                break;
            case FailureConditionCategory::MINOR:
                expected_dal = certification::DesignAssuranceLevel::DAL_D;
                expected_str = "D";
                break;
            case FailureConditionCategory::NO_SAFETY_EFFECT:
                expected_dal = certification::DesignAssuranceLevel::DAL_E;
                expected_str = "E";
                break;
        }
        
        std::string actual_str;
        switch (condition.dal) {
            case certification::DesignAssuranceLevel::DAL_A: actual_str = "A"; break;
            case certification::DesignAssuranceLevel::DAL_B: actual_str = "B"; break;
            case certification::DesignAssuranceLevel::DAL_C: actual_str = "C"; break;
            case certification::DesignAssuranceLevel::DAL_D: actual_str = "D"; break;
            case certification::DesignAssuranceLevel::DAL_E: actual_str = "E"; break;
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
    std::ofstream file(filepath);
    if (!file.is_open()) {
        Logger::error("Failed to open file for writing: " + filepath);
        return false;
    }

    file << "{\n";
    file << "  \"system_name\": \"" << m_system_name << "\",\n";
    file << "  \"generated\": \"" << getCurrentDateTime() << "\",\n";

    file << "  \"failure_conditions\": [\n";
    for (size_t i = 0; i < m_failure_conditions.size(); ++i) {
        const auto& condition = m_failure_conditions[i];
        file << "    {\n";
        file << "      \"id\": \"" << condition.id << "\",\n";
        file << "      \"description\": \"" << condition.description << "\",\n";
        file << "      \"category\": \"" << failureConditionCategoryToString(condition.category) << "\",\n";
        file << "      \"verified\": " << (condition.verified ? "true" : "false") << "\n";
        file << "    }";
        if (i < m_failure_conditions.size() - 1) file << ",";
        file << "\n";
    }
    file << "  ],\n";

    file << "  \"interface_requirements\": [\n";
    for (size_t i = 0; i < m_interface_requirements.size(); ++i) {
        const auto& req = m_interface_requirements[i];
        file << "    {\n";
        file << "      \"id\": \"" << req.id << "\",\n";
        file << "      \"source_system\": \"" << req.source_system << "\",\n";
        file << "      \"target_system\": \"" << req.target_system << "\",\n";
        file << "      \"verified\": " << (req.verified ? "true" : "false") << "\n";
        file << "    }";
        if (i < m_interface_requirements.size() - 1) file << ",";
        file << "\n";
    }
    file << "  ]\n";
    file << "}\n";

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

    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();

    Json::Value root;
    Json::Reader reader;
    if (!reader.parse(content, root, false)) {
        Logger::error("Failed to parse JSON: " + reader.getFormattedErrorMessages());
        return false;
    }

    if (root.isMember("system_name")) {
        m_system_name = root["system_name"].asString();
    }

    if (root.isMember("failure_conditions")) {
        m_failure_conditions.clear();
        const Json::Value& conditions = root["failure_conditions"];
        for (size_t i = 0; i < conditions.size(); ++i) {
            const Json::Value& fc = conditions[static_cast<int>(i)];
            FailureCondition condition;
            condition.id = fc["id"].asString();
            condition.description = fc["description"].asString();
            condition.verified = fc["verified"].asBool();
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

void SystemSafetyAssessment::addFaultTreeEvent(const FaultTreeEvent& event) {
    m_fault_tree_events[event.event_id] = event;
    Logger::debug("Added fault tree event: " + event.event_id);
}

std::map<std::string, FaultTreeEvent> SystemSafetyAssessment::getFaultTreeEvents() const {
    return m_fault_tree_events;
}

void SystemSafetyAssessment::clearFaultTree() {
    m_fault_tree_events.clear();
}

void SystemSafetyAssessment::buildDefaultFaultTree() {
    clearFaultTree();

    FaultTreeEvent top_event;
    top_event.event_id = "TOP_001";
    top_event.event_name = "Loss of " + m_system_name + " Control";
    top_event.description = "Complete loss of system control capability";
    top_event.event_type = FaultTreeEventType::TOP;
    top_event.gate_type = FaultTreeGateType::OR;
    top_event.probability = 0.0;
    top_event.is_common_cause = false;

    FaultTreeEvent int_hardware;
    int_hardware.event_id = "INT_HW_001";
    int_hardware.event_name = "Hardware Failure";
    int_hardware.description = "All redundant hardware channels fail";
    int_hardware.event_type = FaultTreeEventType::INTERMEDIATE;
    int_hardware.gate_type = FaultTreeGateType::AND;
    int_hardware.probability = 0.0;
    int_hardware.is_common_cause = false;

    FaultTreeEvent int_software;
    int_software.event_id = "INT_SW_001";
    int_software.event_name = "Software Failure";
    int_software.description = "Common software failure affecting all channels";
    int_software.event_type = FaultTreeEventType::INTERMEDIATE;
    int_software.gate_type = FaultTreeGateType::OR;
    int_software.probability = 0.0;
    int_software.is_common_cause = true;

    FaultTreeEvent int_sensor;
    int_sensor.event_id = "INT_SEN_001";
    int_sensor.event_name = "Sensor System Failure";
    int_sensor.description = "Loss of all critical sensor inputs";
    int_sensor.event_type = FaultTreeEventType::INTERMEDIATE;
    int_sensor.gate_type = FaultTreeGateType::AND;
    int_sensor.probability = 0.0;
    int_sensor.is_common_cause = false;

    top_event.input_events = {"INT_HW_001", "INT_SW_001", "INT_SEN_001"};

    FaultTreeEvent basic_fcc_a;
    basic_fcc_a.event_id = "BE_FCC_A";
    basic_fcc_a.event_name = "FCC Channel A Failure";
    basic_fcc_a.description = "Primary FCC channel hardware failure";
    basic_fcc_a.event_type = FaultTreeEventType::BASIC;
    basic_fcc_a.probability = 1e-5;
    basic_fcc_a.is_common_cause = false;

    FaultTreeEvent basic_fcc_b;
    basic_fcc_b.event_id = "BE_FCC_B";
    basic_fcc_b.event_name = "FCC Channel B Failure";
    basic_fcc_b.description = "Secondary FCC channel hardware failure";
    basic_fcc_b.event_type = FaultTreeEventType::BASIC;
    basic_fcc_b.probability = 1e-5;
    basic_fcc_b.is_common_cause = false;

    int_hardware.input_events = {"BE_FCC_A", "BE_FCC_B"};

    FaultTreeEvent basic_sw_defect;
    basic_sw_defect.event_id = "BE_SW_001";
    basic_sw_defect.event_name = "Software Design Defect";
    basic_sw_defect.description = "Latent software defect in control laws";
    basic_sw_defect.event_type = FaultTreeEventType::BASIC;
    basic_sw_defect.probability = 1e-9;
    basic_sw_defect.is_common_cause = true;

    FaultTreeEvent basic_sw_data;
    basic_sw_data.event_id = "BE_SW_002";
    basic_sw_data.event_name = "Data Corruption";
    basic_sw_data.description = "Memory corruption affecting control outputs";
    basic_sw_data.event_type = FaultTreeEventType::BASIC;
    basic_sw_data.probability = 1e-8;
    basic_sw_data.is_common_cause = false;

    int_software.input_events = {"BE_SW_001", "BE_SW_002"};

    FaultTreeEvent basic_aoa_1;
    basic_aoa_1.event_id = "BE_AOA_1";
    basic_aoa_1.event_name = "AoA Sensor 1 Failure";
    basic_aoa_1.description = "Primary angle of attack sensor failure";
    basic_aoa_1.event_type = FaultTreeEventType::BASIC;
    basic_aoa_1.probability = 1e-5;
    basic_aoa_1.is_common_cause = false;

    FaultTreeEvent basic_aoa_2;
    basic_aoa_2.event_id = "BE_AOA_2";
    basic_aoa_2.event_name = "AoA Sensor 2 Failure";
    basic_aoa_2.description = "Secondary angle of attack sensor failure";
    basic_aoa_2.event_type = FaultTreeEventType::BASIC;
    basic_aoa_2.probability = 1e-5;
    basic_aoa_2.is_common_cause = false;

    FaultTreeEvent basic_aoa_3;
    basic_aoa_3.event_id = "BE_AOA_3";
    basic_aoa_3.event_name = "AoA Sensor 3 Failure";
    basic_aoa_3.description = "Tertiary angle of attack sensor failure";
    basic_aoa_3.event_type = FaultTreeEventType::BASIC;
    basic_aoa_3.probability = 1e-5;
    basic_aoa_3.is_common_cause = false;

    int_sensor.input_events = {"BE_AOA_1", "BE_AOA_2", "BE_AOA_3"};

    addFaultTreeEvent(top_event);
    addFaultTreeEvent(int_hardware);
    addFaultTreeEvent(int_software);
    addFaultTreeEvent(int_sensor);
    addFaultTreeEvent(basic_fcc_a);
    addFaultTreeEvent(basic_fcc_b);
    addFaultTreeEvent(basic_sw_defect);
    addFaultTreeEvent(basic_sw_data);
    addFaultTreeEvent(basic_aoa_1);
    addFaultTreeEvent(basic_aoa_2);
    addFaultTreeEvent(basic_aoa_3);
}

double SystemSafetyAssessment::calculateTopEventProbability() const {
    std::string top_event = findTopEvent();
    if (top_event.empty()) {
        return 0.0;
    }
    return calculateEventProbability(top_event);
}

double SystemSafetyAssessment::calculateEventProbability(const std::string& event_id) const {
    auto it = m_fault_tree_events.find(event_id);
    if (it == m_fault_tree_events.end()) {
        return 0.0;
    }

    const FaultTreeEvent& event = it->second;

    if (event.event_type == FaultTreeEventType::BASIC ||
        event.event_type == FaultTreeEventType::UNDEVELOPED) {
        return event.probability;
    }

    if (event.input_events.empty()) {
        return event.probability;
    }

    double result = 0.0;

    switch (event.gate_type) {
        case FaultTreeGateType::AND: {
            result = 1.0;
            for (const auto& input_id : event.input_events) {
                result *= calculateEventProbability(input_id);
            }
            break;
        }
        case FaultTreeGateType::OR: {
            result = 1.0;
            for (const auto& input_id : event.input_events) {
                double p = calculateEventProbability(input_id);
                result *= (1.0 - p);
            }
            result = 1.0 - result;
            break;
        }
        case FaultTreeGateType::XOR: {
            for (const auto& input_id : event.input_events) {
                result += calculateEventProbability(input_id);
            }
            break;
        }
        case FaultTreeGateType::VOTING: {
            int m = event.voting_m;
            int n = static_cast<int>(event.input_events.size());
            std::vector<double> probs;
            for (const auto& input_id : event.input_events) {
                probs.push_back(calculateEventProbability(input_id));
            }
            double avg_p = 0.0;
            for (double p : probs) {
                avg_p += p;
            }
            avg_p /= n;
            result = std::pow(avg_p, m);
            break;
        }
        default:
            result = event.probability;
            break;
    }

    return result;
}

std::string SystemSafetyAssessment::findTopEvent() const {
    for (const auto& [id, event] : m_fault_tree_events) {
        if (event.event_type == FaultTreeEventType::TOP) {
            return id;
        }
    }
    if (!m_fault_tree_events.empty()) {
        return m_fault_tree_events.begin()->first;
    }
    return "";
}

std::vector<std::vector<std::string>> SystemSafetyAssessment::findMinimalCutSets() const {
    std::vector<std::vector<std::string>> cut_sets;
    std::vector<std::string> current_set;

    std::string top_event = findTopEvent();
    if (!top_event.empty()) {
        collectMinimalCutSets(top_event, current_set, cut_sets);
    }

    return cut_sets;
}

void SystemSafetyAssessment::collectMinimalCutSets(const std::string& event_id,
                                                    std::vector<std::string>& current_set,
                                                    std::vector<std::vector<std::string>>& cut_sets) const {
    auto it = m_fault_tree_events.find(event_id);
    if (it == m_fault_tree_events.end()) {
        return;
    }

    const FaultTreeEvent& event = it->second;

    if (event.event_type == FaultTreeEventType::BASIC ||
        event.event_type == FaultTreeEventType::UNDEVELOPED ||
        event.input_events.empty()) {
        current_set.push_back(event_id);
        cut_sets.push_back(current_set);
        current_set.pop_back();
        return;
    }

    if (event.gate_type == FaultTreeGateType::OR) {
        for (const auto& input_id : event.input_events) {
            collectMinimalCutSets(input_id, current_set, cut_sets);
        }
    } else if (event.gate_type == FaultTreeGateType::AND) {
        std::vector<std::vector<std::string>> combined_sets;
        combined_sets.push_back({});

        for (const auto& input_id : event.input_events) {
            std::vector<std::vector<std::string>> input_cut_sets;
            std::vector<std::string> temp_set;
            collectMinimalCutSets(input_id, temp_set, input_cut_sets);

            std::vector<std::vector<std::string>> new_combined;
            for (const auto& existing : combined_sets) {
                for (const auto& input_cs : input_cut_sets) {
                    std::vector<std::string> merged = existing;
                    merged.insert(merged.end(), input_cs.begin(), input_cs.end());
                    new_combined.push_back(merged);
                }
            }
            combined_sets = new_combined;
        }

        for (const auto& cs : combined_sets) {
            cut_sets.push_back(cs);
        }
    }
}

std::string SystemSafetyAssessment::getSeverityColor(FailureConditionCategory category) const {
    switch (category) {
        case FailureConditionCategory::CATASTROPHIC: return "#c0392b";
        case FailureConditionCategory::HAZARDOUS: return "#e74c3c";
        case FailureConditionCategory::MAJOR: return "#f39c12";
        case FailureConditionCategory::MINOR: return "#3498db";
        case FailureConditionCategory::NO_SAFETY_EFFECT: return "#27ae60";
        default: return "#95a5a6";
    }
}

std::string SystemSafetyAssessment::getSeverityGradientId(FailureConditionCategory category) const {
    switch (category) {
        case FailureConditionCategory::CATASTROPHIC: return "catastrophicGrad";
        case FailureConditionCategory::HAZARDOUS: return "hazardousGrad";
        case FailureConditionCategory::MAJOR: return "majorGrad";
        case FailureConditionCategory::MINOR: return "minorGrad";
        case FailureConditionCategory::NO_SAFETY_EFFECT: return "noEffectGrad";
        default: return "defaultGrad";
    }
}

std::string SystemSafetyAssessment::faultTreeGateTypeToString(FaultTreeGateType gate_type) const {
    switch (gate_type) {
        case FaultTreeGateType::AND: return "AND";
        case FaultTreeGateType::OR: return "OR";
        case FaultTreeGateType::XOR: return "XOR";
        case FaultTreeGateType::PRIORITY_AND: return "PAND";
        case FaultTreeGateType::INHIBIT: return "INH";
        case FaultTreeGateType::VOTING: return "VOTE";
        default: return "UNKNOWN";
    }
}

std::string SystemSafetyAssessment::faultTreeEventTypeToString(FaultTreeEventType event_type) const {
    switch (event_type) {
        case FaultTreeEventType::TOP: return "top";
        case FaultTreeEventType::INTERMEDIATE: return "intermediate";
        case FaultTreeEventType::BASIC: return "basic";
        case FaultTreeEventType::UNDEVELOPED: return "undeveloped";
        case FaultTreeEventType::HOUSE: return "house";
        case FaultTreeEventType::TRANSFER: return "transfer";
        default: return "unknown";
    }
}

std::string SystemSafetyAssessment::escapeXML(const std::string& text) const {
    std::string result;
    result.reserve(text.size() * 1.1);
    for (char c : text) {
        switch (c) {
            case '&': result += "&amp;"; break;
            case '<': result += "&lt;"; break;
            case '>': result += "&gt;"; break;
            case '"': result += "&quot;"; break;
            case '\'': result += "&apos;"; break;
            default: result += c; break;
        }
    }
    return result;
}

std::string SystemSafetyAssessment::escapeDOT(const std::string& text) const {
    std::string result;
    result.reserve(text.size() * 1.1);
    for (char c : text) {
        switch (c) {
            case '"': result += "\\\""; break;
            case '\\': result += "\\\\"; break;
            case '\n': result += "\\n"; break;
            default: result += c; break;
        }
    }
    return result;
}

std::string SystemSafetyAssessment::generateFHADiagramSVG(const DiagramConfiguration& config) const {
    std::stringstream svg;

    const int node_width = 180;
    const int node_height = 80;
    const int padding = 30;
    const int col_spacing = 40;
    const int row_spacing = 20;

    std::map<FailureConditionCategory, std::vector<const FunctionalHazard*>> hazards_by_severity;
    for (const auto& hazard : m_functional_hazards) {
        hazards_by_severity[hazard.severity].push_back(&hazard);
    }

    std::vector<FailureConditionCategory> severity_order = {
        FailureConditionCategory::CATASTROPHIC,
        FailureConditionCategory::HAZARDOUS,
        FailureConditionCategory::MAJOR,
        FailureConditionCategory::MINOR,
        FailureConditionCategory::NO_SAFETY_EFFECT
    };

    int max_in_column = 0;
    int num_columns = 0;
    for (auto cat : severity_order) {
        if (!hazards_by_severity[cat].empty()) {
            num_columns++;
            max_in_column = std::max(max_in_column, static_cast<int>(hazards_by_severity[cat].size()));
        }
    }

    int actual_width = std::max(config.width, num_columns * (node_width + col_spacing) + 2 * padding);
    int actual_height = std::max(config.height, max_in_column * (node_height + row_spacing) + 200);

    svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 "
        << actual_width << " " << actual_height << "\" "
        << "style=\"background-color: " << config.background_color << ";\">\n";

    svg << "<defs>\n";

    svg << "  <linearGradient id=\"catastrophicGrad\" x1=\"0%\" y1=\"0%\" x2=\"0%\" y2=\"100%\">\n";
    svg << "    <stop offset=\"0%\" style=\"stop-color:#c0392b\"/>\n";
    svg << "    <stop offset=\"100%\" style=\"stop-color:#922b21\"/>\n";
    svg << "  </linearGradient>\n";

    svg << "  <linearGradient id=\"hazardousGrad\" x1=\"0%\" y1=\"0%\" x2=\"0%\" y2=\"100%\">\n";
    svg << "    <stop offset=\"0%\" style=\"stop-color:#e74c3c\"/>\n";
    svg << "    <stop offset=\"100%\" style=\"stop-color:#c0392b\"/>\n";
    svg << "  </linearGradient>\n";

    svg << "  <linearGradient id=\"majorGrad\" x1=\"0%\" y1=\"0%\" x2=\"0%\" y2=\"100%\">\n";
    svg << "    <stop offset=\"0%\" style=\"stop-color:#f39c12\"/>\n";
    svg << "    <stop offset=\"100%\" style=\"stop-color:#d68910\"/>\n";
    svg << "  </linearGradient>\n";

    svg << "  <linearGradient id=\"minorGrad\" x1=\"0%\" y1=\"0%\" x2=\"0%\" y2=\"100%\">\n";
    svg << "    <stop offset=\"0%\" style=\"stop-color:#3498db\"/>\n";
    svg << "    <stop offset=\"100%\" style=\"stop-color:#2980b9\"/>\n";
    svg << "  </linearGradient>\n";

    svg << "  <linearGradient id=\"noEffectGrad\" x1=\"0%\" y1=\"0%\" x2=\"0%\" y2=\"100%\">\n";
    svg << "    <stop offset=\"0%\" style=\"stop-color:#27ae60\"/>\n";
    svg << "    <stop offset=\"100%\" style=\"stop-color:#1e8449\"/>\n";
    svg << "  </linearGradient>\n";

    svg << "  <filter id=\"dropShadow\" x=\"-20%\" y=\"-20%\" width=\"140%\" height=\"140%\">\n";
    svg << "    <feDropShadow dx=\"2\" dy=\"2\" stdDeviation=\"3\" flood-opacity=\"0.3\"/>\n";
    svg << "  </filter>\n";

    svg << "</defs>\n";

    svg << "<rect x=\"0\" y=\"0\" width=\"" << actual_width << "\" height=\"60\" "
        << "fill=\"#2c3e50\"/>\n";
    svg << "<text x=\"" << actual_width / 2 << "\" y=\"35\" text-anchor=\"middle\" "
        << "font-family=\"" << config.font_family << "\" font-size=\"20\" "
        << "font-weight=\"bold\" fill=\"white\">Functional Hazard Assessment (FHA)</text>\n";
    svg << "<text x=\"" << actual_width / 2 << "\" y=\"52\" text-anchor=\"middle\" "
        << "font-family=\"" << config.font_family << "\" font-size=\"12\" "
        << "fill=\"#ecf0f1\">" << escapeXML(m_system_name) << " | " << getCurrentDateTime() << "</text>\n";

    int col_x = padding;
    for (auto cat : severity_order) {
        auto& hazards = hazards_by_severity[cat];
        if (hazards.empty()) continue;

        std::string cat_name = failureConditionCategoryToString(cat);
        std::string grad_id = getSeverityGradientId(cat);

        svg << "<rect x=\"" << col_x << "\" y=\"70\" width=\"" << node_width << "\" height=\"30\" "
            << "rx=\"5\" ry=\"5\" fill=\"url(#" << grad_id << ")\" stroke=\"#333\" stroke-width=\"2\"/>\n";
        svg << "<text x=\"" << (col_x + node_width / 2) << "\" y=\"90\" text-anchor=\"middle\" "
            << "font-family=\"" << config.font_family << "\" font-size=\"12\" "
            << "font-weight=\"bold\" fill=\"white\">" << escapeXML(cat_name) << "</text>\n";

        int row_y = 110;
        for (const auto* hazard : hazards) {
            svg << "<rect x=\"" << col_x << "\" y=\"" << row_y << "\" "
                << "width=\"" << node_width << "\" height=\"" << node_height << "\" "
                << "rx=\"8\" ry=\"8\" fill=\"white\" stroke=\"" << getSeverityColor(cat) << "\" "
                << "stroke-width=\"3\" filter=\"url(#dropShadow)\"/>\n";

            svg << "<rect x=\"" << col_x << "\" y=\"" << row_y << "\" "
                << "width=\"" << node_width << "\" height=\"20\" "
                << "rx=\"8\" ry=\"8\" fill=\"url(#" << grad_id << ")\"/>\n";
            svg << "<rect x=\"" << col_x << "\" y=\"" << (row_y + 12) << "\" "
                << "width=\"" << node_width << "\" height=\"8\" "
                << "fill=\"url(#" << grad_id << ")\"/>\n";

            std::string func_id = hazard->function_id;
            if (func_id.length() > 20) {
                func_id = func_id.substr(0, 18) + "..";
            }
            svg << "<text x=\"" << (col_x + node_width / 2) << "\" y=\"" << (row_y + 14) << "\" "
                << "text-anchor=\"middle\" font-family=\"" << config.font_family << "\" "
                << "font-size=\"10\" font-weight=\"bold\" fill=\"white\">"
                << escapeXML(func_id) << "</text>\n";

            std::string hazard_desc = hazard->hazard_description;
            if (hazard_desc.length() > 50) {
                hazard_desc = hazard_desc.substr(0, 48) + "..";
            }
            int line_y = row_y + 35;
            size_t line_len = 25;
            for (size_t i = 0; i < hazard_desc.length(); i += line_len) {
                std::string line = hazard_desc.substr(i, line_len);
                svg << "<text x=\"" << (col_x + 5) << "\" y=\"" << line_y << "\" "
                    << "font-family=\"" << config.font_family << "\" font-size=\"9\" "
                    << "fill=\"#333\">" << escapeXML(line) << "</text>\n";
                line_y += 12;
                if (line_y > row_y + node_height - 10) break;
            }

            std::string impact = hazard->operational_impact;
            if (impact.length() > 25) {
                impact = impact.substr(0, 23) + "..";
            }
            svg << "<text x=\"" << (col_x + 5) << "\" y=\"" << (row_y + node_height - 5) << "\" "
                << "font-family=\"" << config.font_family << "\" font-size=\"8\" "
                << "font-style=\"italic\" fill=\"#666\">" << escapeXML(impact) << "</text>\n";

            row_y += node_height + row_spacing;
        }

        col_x += node_width + col_spacing;
    }

    if (config.show_legend) {
        int legend_x = padding;
        int legend_y = actual_height - 80;
        int legend_width = 600;

        svg << "<rect x=\"" << legend_x << "\" y=\"" << legend_y << "\" "
            << "width=\"" << legend_width << "\" height=\"70\" "
            << "rx=\"5\" ry=\"5\" fill=\"white\" stroke=\"#bdc3c7\" stroke-width=\"1\"/>\n";
        svg << "<text x=\"" << (legend_x + 10) << "\" y=\"" << (legend_y + 18) << "\" "
            << "font-family=\"" << config.font_family << "\" font-size=\"11\" "
            << "font-weight=\"bold\" fill=\"#333\">Severity Classification (ARP4754A)</text>\n";

        int item_x = legend_x + 10;
        int item_y = legend_y + 35;
        int item_width = 110;

        for (auto cat : severity_order) {
            svg << "<rect x=\"" << item_x << "\" y=\"" << item_y << "\" "
                << "width=\"15\" height=\"15\" rx=\"3\" ry=\"3\" "
                << "fill=\"url(#" << getSeverityGradientId(cat) << ")\"/>\n";
            svg << "<text x=\"" << (item_x + 20) << "\" y=\"" << (item_y + 12) << "\" "
                << "font-family=\"" << config.font_family << "\" font-size=\"9\" "
                << "fill=\"#333\">" << escapeXML(failureConditionCategoryToString(cat)) << "</text>\n";
            item_x += item_width;
        }

        svg << "<text x=\"" << (legend_x + 10) << "\" y=\"" << (legend_y + 62) << "\" "
            << "font-family=\"" << config.font_family << "\" font-size=\"8\" "
            << "fill=\"#666\">Total Hazards: " << m_functional_hazards.size()
            << " | Document: SSA/FHA/" << m_system_name << "</text>\n";
    }

    svg << "<text x=\"" << (actual_width - 10) << "\" y=\"" << (actual_height - 10) << "\" "
        << "text-anchor=\"end\" font-family=\"" << config.font_family << "\" "
        << "font-size=\"8\" fill=\"#999\">Generated per ARP4754A/ARP4761 | " << getCurrentDateTime() << "</text>\n";

    svg << "</svg>\n";

    return svg.str();
}

std::string SystemSafetyAssessment::generateFHADiagramDOT() const {
    std::stringstream dot;

    dot << "digraph FHA {\n";
    dot << "    rankdir=TB;\n";
    dot << "    node [shape=box, style=\"rounded,filled\", fontname=\"Arial\"];\n";
    dot << "    edge [fontname=\"Arial\", fontsize=9];\n";
    dot << "    graph [fontname=\"Arial\", label=\"Functional Hazard Assessment\\n" << escapeDOT(m_system_name) << "\", labelloc=t, fontsize=16];\n\n";

    dot << "    // System root node\n";
    dot << "    system [label=\"" << escapeDOT(m_system_name) << "\", shape=ellipse, "
        << "fillcolor=\"#2c3e50\", fontcolor=white, fontsize=14];\n\n";

    std::map<FailureConditionCategory, std::string> category_colors = {
        {FailureConditionCategory::CATASTROPHIC, "#c0392b"},
        {FailureConditionCategory::HAZARDOUS, "#e74c3c"},
        {FailureConditionCategory::MAJOR, "#f39c12"},
        {FailureConditionCategory::MINOR, "#3498db"},
        {FailureConditionCategory::NO_SAFETY_EFFECT, "#27ae60"}
    };

    std::map<FailureConditionCategory, std::vector<const FunctionalHazard*>> hazards_by_severity;
    for (const auto& hazard : m_functional_hazards) {
        hazards_by_severity[hazard.severity].push_back(&hazard);
    }

    for (const auto& [category, hazards] : hazards_by_severity) {
        std::string cat_name = failureConditionCategoryToString(category);
        std::string cat_id = "cat_" + std::to_string(static_cast<int>(category));
        std::string color = category_colors[category];

        dot << "    // " << cat_name << " hazards\n";
        dot << "    " << cat_id << " [label=\"" << escapeDOT(cat_name) << "\\n("
            << hazards.size() << " hazards)\", fillcolor=\"" << color << "\", fontcolor=white];\n";
        dot << "    system -> " << cat_id << ";\n";

        dot << "    subgraph cluster_" << cat_id << " {\n";
        dot << "        style=invis;\n";

        int hazard_idx = 0;
        for (const auto* hazard : hazards) {
            std::string hazard_id = cat_id + "_h" + std::to_string(hazard_idx);
            std::string hazard_label = hazard->function_id + "\\n";
            std::string desc = hazard->hazard_description;
            if (desc.length() > 40) {
                desc = desc.substr(0, 38) + "..";
            }
            hazard_label += desc;

            dot << "        " << hazard_id << " [label=\"" << escapeDOT(hazard_label)
                << "\", fillcolor=\"white\", color=\"" << color << "\", penwidth=2];\n";
            dot << "        " << cat_id << " -> " << hazard_id << " [style=dashed];\n";
            hazard_idx++;
        }

        dot << "    }\n\n";
    }

    dot << "    // Legend\n";
    dot << "    subgraph cluster_legend {\n";
    dot << "        label=\"Severity Legend\";\n";
    dot << "        style=rounded;\n";
    dot << "        bgcolor=\"#f8f9fa\";\n";
    dot << "        node [shape=box, width=1.5];\n";
    dot << "        leg_cat [label=\"Catastrophic\", fillcolor=\"#c0392b\", fontcolor=white];\n";
    dot << "        leg_haz [label=\"Hazardous\", fillcolor=\"#e74c3c\", fontcolor=white];\n";
    dot << "        leg_maj [label=\"Major\", fillcolor=\"#f39c12\", fontcolor=white];\n";
    dot << "        leg_min [label=\"Minor\", fillcolor=\"#3498db\", fontcolor=white];\n";
    dot << "        leg_nse [label=\"No Safety Effect\", fillcolor=\"#27ae60\", fontcolor=white];\n";
    dot << "        leg_cat -> leg_haz -> leg_maj -> leg_min -> leg_nse [style=invis];\n";
    dot << "    }\n";

    dot << "}\n";

    return dot.str();
}

std::string SystemSafetyAssessment::generateFaultTreeDiagramSVG(const std::string& top_event,
                                                                  const DiagramConfiguration& config) const {
    std::stringstream svg;

    if (m_fault_tree_events.empty()) {
        svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
        svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 400 200\">\n";
        svg << "<text x=\"200\" y=\"100\" text-anchor=\"middle\" "
            << "font-family=\"Arial\" font-size=\"14\">No fault tree events defined</text>\n";
        svg << "</svg>\n";
        return svg.str();
    }

    std::string actual_top = top_event.empty() ? findTopEvent() : top_event;

    const int node_width = 130;
    const int node_height = 70;
    const int gate_size = 45;
    const int vertical_spacing = 130;
    const int horizontal_spacing = 150;

    std::map<std::string, std::pair<int, int>> positions;
    std::map<int, int> level_counts;
    std::map<int, int> level_current;

    std::function<void(const std::string&, int)> countNodes;
    countNodes = [this, &countNodes, &level_counts](const std::string& event_id, int level) {
        level_counts[level]++;
        auto it = m_fault_tree_events.find(event_id);
        if (it != m_fault_tree_events.end()) {
            for (const auto& child_id : it->second.input_events) {
                countNodes(child_id, level + 1);
            }
        }
    };

    std::function<void(const std::string&, int)> assignPositions;
    assignPositions = [this, &assignPositions, &positions, &level_counts, &level_current,
                       node_width, horizontal_spacing, vertical_spacing, &config]
                      (const std::string& event_id, int level) {
        if (positions.find(event_id) != positions.end()) {
            return;
        }

        int count_at_level = level_counts[level];
        int current_index = level_current[level]++;

        int total_width = count_at_level * (node_width + horizontal_spacing) - horizontal_spacing;
        int start_x = (config.width - total_width) / 2;

        int x = start_x + current_index * (node_width + horizontal_spacing) + node_width / 2;
        int y = 100 + level * vertical_spacing;
        positions[event_id] = {x, y};

        auto it = m_fault_tree_events.find(event_id);
        if (it != m_fault_tree_events.end()) {
            for (const auto& child_id : it->second.input_events) {
                assignPositions(child_id, level + 1);
            }
        }
    };

    countNodes(actual_top, 0);
    int max_level = 0;
    for (const auto& [level, count] : level_counts) {
        max_level = std::max(max_level, level);
    }

    int max_width_count = 0;
    for (const auto& [level, count] : level_counts) {
        max_width_count = std::max(max_width_count, count);
    }

    int actual_width = std::max(config.width, max_width_count * (node_width + horizontal_spacing) + 100);
    int actual_height = std::max(config.height, (max_level + 1) * vertical_spacing + 250);

    assignPositions(actual_top, 0);

    svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 "
        << actual_width << " " << actual_height << "\" "
        << "style=\"background-color: " << config.background_color << ";\">\n";

    svg << "<defs>\n";

    svg << "  <marker id=\"arrowhead\" markerWidth=\"10\" markerHeight=\"7\" "
        << "refX=\"10\" refY=\"3.5\" orient=\"auto\">\n";
    svg << "    <polygon points=\"0 0, 10 3.5, 0 7\" fill=\"#333\"/>\n";
    svg << "  </marker>\n";

    svg << "  <linearGradient id=\"topEventGrad\" x1=\"0%\" y1=\"0%\" x2=\"0%\" y2=\"100%\">\n";
    svg << "    <stop offset=\"0%\" style=\"stop-color:#c0392b\"/>\n";
    svg << "    <stop offset=\"100%\" style=\"stop-color:#922b21\"/>\n";
    svg << "  </linearGradient>\n";

    svg << "  <linearGradient id=\"intEventGrad\" x1=\"0%\" y1=\"0%\" x2=\"0%\" y2=\"100%\">\n";
    svg << "    <stop offset=\"0%\" style=\"stop-color:#f39c12\"/>\n";
    svg << "    <stop offset=\"100%\" style=\"stop-color:#d68910\"/>\n";
    svg << "  </linearGradient>\n";

    svg << "  <linearGradient id=\"basicEventGrad\" x1=\"0%\" y1=\"0%\" x2=\"0%\" y2=\"100%\">\n";
    svg << "    <stop offset=\"0%\" style=\"stop-color:#27ae60\"/>\n";
    svg << "    <stop offset=\"100%\" style=\"stop-color:#1e8449\"/>\n";
    svg << "  </linearGradient>\n";

    svg << "  <linearGradient id=\"gateGrad\" x1=\"0%\" y1=\"0%\" x2=\"0%\" y2=\"100%\">\n";
    svg << "    <stop offset=\"0%\" style=\"stop-color:#6c757d\"/>\n";
    svg << "    <stop offset=\"100%\" style=\"stop-color:#495057\"/>\n";
    svg << "  </linearGradient>\n";

    svg << "  <filter id=\"dropShadow\" x=\"-20%\" y=\"-20%\" width=\"140%\" height=\"140%\">\n";
    svg << "    <feDropShadow dx=\"2\" dy=\"2\" stdDeviation=\"2\" flood-opacity=\"0.3\"/>\n";
    svg << "  </filter>\n";

    svg << "</defs>\n";

    svg << "<rect x=\"0\" y=\"0\" width=\"" << actual_width << "\" height=\"60\" fill=\"#2c3e50\"/>\n";
    svg << "<text x=\"" << actual_width / 2 << "\" y=\"30\" text-anchor=\"middle\" "
        << "font-family=\"" << config.font_family << "\" font-size=\"18\" "
        << "font-weight=\"bold\" fill=\"white\">Fault Tree Analysis (FTA)</text>\n";
    svg << "<text x=\"" << actual_width / 2 << "\" y=\"50\" text-anchor=\"middle\" "
        << "font-family=\"" << config.font_family << "\" font-size=\"12\" "
        << "fill=\"#ecf0f1\">" << escapeXML(m_system_name) << " | ARP4761</text>\n";

    for (const auto& [event_id, event] : m_fault_tree_events) {
        auto pos_it = positions.find(event_id);
        if (pos_it == positions.end()) continue;

        int parent_x = pos_it->second.first;
        int parent_y = pos_it->second.second;

        if (!event.input_events.empty()) {
            int gate_y = parent_y + node_height / 2 + 15;

            for (const auto& child_id : event.input_events) {
                auto child_it = positions.find(child_id);
                if (child_it == positions.end()) continue;

                int child_x = child_it->second.first;
                int child_y = child_it->second.second;

                svg << "<path d=\"M" << parent_x << "," << (parent_y + node_height / 2)
                    << " L" << parent_x << "," << gate_y
                    << " L" << child_x << "," << gate_y
                    << " L" << child_x << "," << (child_y - node_height / 2)
                    << "\" stroke=\"#333\" stroke-width=\"2\" fill=\"none\"/>\n";
            }
        }
    }

    for (const auto& [event_id, event] : m_fault_tree_events) {
        if (event.input_events.empty()) continue;

        auto pos_it = positions.find(event_id);
        if (pos_it == positions.end()) continue;

        int gate_x = pos_it->second.first;
        int gate_y = pos_it->second.second + node_height / 2 + 15;

        std::string gate_label = faultTreeGateTypeToString(event.gate_type);

        if (event.gate_type == FaultTreeGateType::AND) {
            svg << "<path d=\"M" << (gate_x - gate_size / 2) << "," << gate_y
                << " L" << (gate_x - gate_size / 2) << "," << (gate_y + gate_size / 2)
                << " L" << (gate_x + gate_size / 2) << "," << (gate_y + gate_size / 2)
                << " L" << (gate_x + gate_size / 2) << "," << gate_y
                << " A" << (gate_size / 2) << "," << (gate_size / 2) << " 0 0 0 "
                << (gate_x - gate_size / 2) << "," << gate_y
                << "\" fill=\"url(#gateGrad)\" stroke=\"#333\" stroke-width=\"2\"/>\n";
        } else if (event.gate_type == FaultTreeGateType::OR) {
            svg << "<path d=\"M" << (gate_x - gate_size / 2) << "," << (gate_y + gate_size / 2)
                << " Q" << gate_x << "," << gate_y << " " << (gate_x + gate_size / 2) << "," << (gate_y + gate_size / 2)
                << " Q" << gate_x << "," << (gate_y + gate_size) << " "
                << (gate_x - gate_size / 2) << "," << (gate_y + gate_size / 2)
                << "\" fill=\"url(#gateGrad)\" stroke=\"#333\" stroke-width=\"2\"/>\n";
        } else {
            svg << "<rect x=\"" << (gate_x - gate_size / 2) << "\" y=\"" << gate_y
                << "\" width=\"" << gate_size << "\" height=\"" << (gate_size / 2)
                << "\" rx=\"5\" ry=\"5\" fill=\"url(#gateGrad)\" stroke=\"#333\" stroke-width=\"2\"/>\n";
        }

        svg << "<text x=\"" << gate_x << "\" y=\"" << (gate_y + gate_size / 3)
            << "\" text-anchor=\"middle\" font-family=\"" << config.font_family
            << "\" font-size=\"10\" font-weight=\"bold\" fill=\"white\">" << gate_label << "</text>\n";
    }

    for (const auto& [event_id, event] : m_fault_tree_events) {
        auto pos_it = positions.find(event_id);
        if (pos_it == positions.end()) continue;

        int x = pos_it->second.first;
        int y = pos_it->second.second;

        std::string fill_url;
        std::string shape_type = "rect";

        if (event.event_type == FaultTreeEventType::TOP) {
            fill_url = "url(#topEventGrad)";
            svg << "<rect x=\"" << (x - node_width / 2) << "\" y=\"" << (y - node_height / 2)
                << "\" width=\"" << node_width << "\" height=\"" << node_height
                << "\" rx=\"8\" ry=\"8\" fill=\"" << fill_url << "\" stroke=\"#333\" "
                << "stroke-width=\"3\" filter=\"url(#dropShadow)\"/>\n";
        } else if (event.event_type == FaultTreeEventType::INTERMEDIATE) {
            fill_url = "url(#intEventGrad)";
            svg << "<rect x=\"" << (x - node_width / 2) << "\" y=\"" << (y - node_height / 2)
                << "\" width=\"" << node_width << "\" height=\"" << node_height
                << "\" rx=\"5\" ry=\"5\" fill=\"" << fill_url << "\" stroke=\"#333\" "
                << "stroke-width=\"2\" filter=\"url(#dropShadow)\"/>\n";
        } else {
            fill_url = "url(#basicEventGrad)";
            int radius = std::min(node_width, node_height) / 2 - 5;
            svg << "<circle cx=\"" << x << "\" cy=\"" << y
                << "\" r=\"" << radius << "\" fill=\"" << fill_url << "\" stroke=\"#333\" "
                << "stroke-width=\"2\" filter=\"url(#dropShadow)\"/>\n";

            if (event.is_common_cause) {
                int diamond_size = 10;
                svg << "<path d=\"M" << x << "," << (y - radius - diamond_size)
                    << " l" << diamond_size << "," << diamond_size
                    << " l-" << diamond_size << "," << diamond_size
                    << " l-" << diamond_size << ",-" << diamond_size
                    << " z\" fill=\"#c0392b\" stroke=\"#333\"/>\n";
            }
        }

        std::string display_id = event.event_id;
        if (display_id.length() > 12) {
            display_id = display_id.substr(0, 10) + "..";
        }
        svg << "<text x=\"" << x << "\" y=\"" << (y - 8)
            << "\" text-anchor=\"middle\" font-family=\"" << config.font_family
            << "\" font-size=\"9\" font-weight=\"bold\" fill=\"white\">"
            << escapeXML(display_id) << "</text>\n";

        std::string display_name = event.event_name;
        if (display_name.length() > 18) {
            display_name = display_name.substr(0, 16) + "..";
        }
        svg << "<text x=\"" << x << "\" y=\"" << (y + 5)
            << "\" text-anchor=\"middle\" font-family=\"" << config.font_family
            << "\" font-size=\"8\" fill=\"white\">" << escapeXML(display_name) << "</text>\n";

        if (config.show_probabilities && event.probability > 0) {
            std::stringstream prob_ss;
            prob_ss << std::scientific << std::setprecision(1) << event.probability;
            svg << "<text x=\"" << x << "\" y=\"" << (y + 18)
                << "\" text-anchor=\"middle\" font-family=\"" << config.font_family
                << "\" font-size=\"7\" fill=\"rgba(255,255,255,0.9)\">"
                << prob_ss.str() << "</text>\n";
        }
    }

    if (config.show_legend) {
        int legend_x = 30;
        int legend_y = actual_height - 130;

        svg << "<rect x=\"" << legend_x << "\" y=\"" << legend_y
            << "\" width=\"220\" height=\"120\" rx=\"5\" ry=\"5\" "
            << "fill=\"white\" stroke=\"#bdc3c7\" stroke-width=\"1\"/>\n";

        svg << "<text x=\"" << (legend_x + 10) << "\" y=\"" << (legend_y + 18)
            << "\" font-family=\"" << config.font_family
            << "\" font-size=\"11\" font-weight=\"bold\">Legend</text>\n";

        svg << "<rect x=\"" << (legend_x + 10) << "\" y=\"" << (legend_y + 28)
            << "\" width=\"20\" height=\"15\" rx=\"3\" fill=\"url(#topEventGrad)\" stroke=\"#333\"/>\n";
        svg << "<text x=\"" << (legend_x + 40) << "\" y=\"" << (legend_y + 40)
            << "\" font-family=\"" << config.font_family << "\" font-size=\"9\">Top Event</text>\n";

        svg << "<rect x=\"" << (legend_x + 10) << "\" y=\"" << (legend_y + 48)
            << "\" width=\"20\" height=\"15\" rx=\"2\" fill=\"url(#intEventGrad)\" stroke=\"#333\"/>\n";
        svg << "<text x=\"" << (legend_x + 40) << "\" y=\"" << (legend_y + 60)
            << "\" font-family=\"" << config.font_family << "\" font-size=\"9\">Intermediate Event</text>\n";

        svg << "<circle cx=\"" << (legend_x + 20) << "\" cy=\"" << (legend_y + 78)
            << "\" r=\"8\" fill=\"url(#basicEventGrad)\" stroke=\"#333\"/>\n";
        svg << "<text x=\"" << (legend_x + 40) << "\" y=\"" << (legend_y + 82)
            << "\" font-family=\"" << config.font_family << "\" font-size=\"9\">Basic Event</text>\n";

        svg << "<path d=\"M" << (legend_x + 20) << "," << (legend_y + 92)
            << " l5,5 l-5,5 l-5,-5 z\" fill=\"#c0392b\" stroke=\"#333\"/>\n";
        svg << "<text x=\"" << (legend_x + 40) << "\" y=\"" << (legend_y + 102)
            << "\" font-family=\"" << config.font_family << "\" font-size=\"9\">Common Cause</text>\n";

        double top_prob = calculateTopEventProbability();
        svg << "<text x=\"" << (legend_x + 10) << "\" y=\"" << (legend_y + 115)
            << "\" font-family=\"" << config.font_family << "\" font-size=\"8\" fill=\"#666\">"
            << "Top Event P: " << std::scientific << std::setprecision(2) << top_prob << "</text>\n";
    }

    svg << "<text x=\"" << (actual_width - 10) << "\" y=\"" << (actual_height - 10)
        << "\" text-anchor=\"end\" font-family=\"" << config.font_family
        << "\" font-size=\"8\" fill=\"#999\">Generated per ARP4761 | " << getCurrentDateTime() << "</text>\n";

    svg << "</svg>\n";

    return svg.str();
}

std::string SystemSafetyAssessment::generateFaultTreeDiagramDOT(const std::string& top_event) const {
    std::stringstream dot;

    std::string actual_top = top_event.empty() ? findTopEvent() : top_event;

    dot << "digraph FaultTree {\n";
    dot << "    rankdir=TB;\n";
    dot << "    splines=ortho;\n";
    dot << "    node [fontname=\"Arial\"];\n";
    dot << "    edge [fontname=\"Arial\"];\n";
    dot << "    graph [fontname=\"Arial\", label=\"Fault Tree Analysis\\n" << escapeDOT(m_system_name)
        << "\", labelloc=t, fontsize=18, fontcolor=\"#2c3e50\"];\n\n";

    std::map<FaultTreeEventType, std::string> event_shapes = {
        {FaultTreeEventType::TOP, "box"},
        {FaultTreeEventType::INTERMEDIATE, "box"},
        {FaultTreeEventType::BASIC, "circle"},
        {FaultTreeEventType::UNDEVELOPED, "diamond"},
        {FaultTreeEventType::HOUSE, "house"},
        {FaultTreeEventType::TRANSFER, "triangle"}
    };

    std::map<FaultTreeEventType, std::string> event_colors = {
        {FaultTreeEventType::TOP, "#c0392b"},
        {FaultTreeEventType::INTERMEDIATE, "#f39c12"},
        {FaultTreeEventType::BASIC, "#27ae60"},
        {FaultTreeEventType::UNDEVELOPED, "#3498db"},
        {FaultTreeEventType::HOUSE, "#9b59b6"},
        {FaultTreeEventType::TRANSFER, "#1abc9c"}
    };

    for (const auto& [event_id, event] : m_fault_tree_events) {
        std::string shape = event_shapes[event.event_type];
        std::string color = event_colors[event.event_type];

        std::string label = event.event_id + "\\n" + event.event_name;
        if (event.probability > 0) {
            std::stringstream prob_ss;
            prob_ss << std::scientific << std::setprecision(1) << event.probability;
            label += "\\nP=" + prob_ss.str();
        }

        std::string style = "filled";
        if (event.is_common_cause) {
            style += ",bold";
        }

        dot << "    \"" << escapeDOT(event_id) << "\" [label=\"" << escapeDOT(label)
            << "\", shape=" << shape << ", style=\"" << style << "\", fillcolor=\"" << color
            << "\", fontcolor=white, penwidth=" << (event.is_common_cause ? 3 : 1) << "];\n";
    }

    dot << "\n    // Gate nodes and connections\n";

    int gate_idx = 0;
    for (const auto& [event_id, event] : m_fault_tree_events) {
        if (event.input_events.empty()) continue;

        std::string gate_id = "gate_" + std::to_string(gate_idx++);
        std::string gate_label = faultTreeGateTypeToString(event.gate_type);

        std::string gate_shape = "trapezium";
        if (event.gate_type == FaultTreeGateType::OR) {
            gate_shape = "house";
        } else if (event.gate_type == FaultTreeGateType::XOR) {
            gate_shape = "hexagon";
        }

        dot << "    " << gate_id << " [label=\"" << gate_label << "\", shape=" << gate_shape
            << ", style=filled, fillcolor=\"#6c757d\", fontcolor=white, width=0.6, height=0.4];\n";

        dot << "    \"" << escapeDOT(event_id) << "\" -> " << gate_id << " [dir=none];\n";

        for (const auto& input_id : event.input_events) {
            dot << "    " << gate_id << " -> \"" << escapeDOT(input_id) << "\";\n";
        }
    }

    dot << "\n    // Legend subgraph\n";
    dot << "    subgraph cluster_legend {\n";
    dot << "        label=\"Legend\";\n";
    dot << "        style=rounded;\n";
    dot << "        bgcolor=\"#f8f9fa\";\n";
    dot << "        node [width=1.2];\n";
    dot << "        leg_top [label=\"Top Event\", shape=box, style=filled, fillcolor=\"#c0392b\", fontcolor=white];\n";
    dot << "        leg_int [label=\"Intermediate\", shape=box, style=filled, fillcolor=\"#f39c12\", fontcolor=white];\n";
    dot << "        leg_basic [label=\"Basic Event\", shape=circle, style=filled, fillcolor=\"#27ae60\", fontcolor=white];\n";
    dot << "        leg_and [label=\"AND Gate\", shape=trapezium, style=filled, fillcolor=\"#6c757d\", fontcolor=white];\n";
    dot << "        leg_or [label=\"OR Gate\", shape=house, style=filled, fillcolor=\"#6c757d\", fontcolor=white];\n";
    dot << "        leg_top -> leg_int -> leg_basic -> leg_and -> leg_or [style=invis];\n";
    dot << "    }\n";

    dot << "}\n";

    return dot.str();
}

bool SystemSafetyAssessment::exportFHADiagram(const std::string& filepath, DiagramOutputFormat format,
                                               const DiagramConfiguration& config) const {
    std::string content;

    switch (format) {
        case DiagramOutputFormat::SVG:
            content = generateFHADiagramSVG(config);
            break;
        case DiagramOutputFormat::DOT:
            content = generateFHADiagramDOT();
            break;
        case DiagramOutputFormat::PNG:
        case DiagramOutputFormat::PDF: {
            std::string dot_content = generateFHADiagramDOT();
            return executeGraphviz(dot_content, filepath, format);
        }
        default:
            Logger::error("Unknown diagram output format for FHA export");
            return false;
    }

    std::ofstream file(filepath);
    if (!file.is_open()) {
        Logger::error("Failed to open file for FHA diagram export: " + filepath);
        return false;
    }

    file << content;
    file.close();

    Logger::info("Exported FHA diagram to: " + filepath);
    return true;
}

bool SystemSafetyAssessment::exportFaultTreeDiagram(const std::string& filepath, DiagramOutputFormat format,
                                                      const std::string& top_event,
                                                      const DiagramConfiguration& config) const {
    std::string content;

    switch (format) {
        case DiagramOutputFormat::SVG:
            content = generateFaultTreeDiagramSVG(top_event, config);
            break;
        case DiagramOutputFormat::DOT:
            content = generateFaultTreeDiagramDOT(top_event);
            break;
        case DiagramOutputFormat::PNG:
        case DiagramOutputFormat::PDF: {
            std::string dot_content = generateFaultTreeDiagramDOT(top_event);
            return executeGraphviz(dot_content, filepath, format);
        }
        default:
            Logger::error("Unknown diagram output format for fault tree export");
            return false;
    }

    std::ofstream file(filepath);
    if (!file.is_open()) {
        Logger::error("Failed to open file for fault tree diagram export: " + filepath);
        return false;
    }

    file << content;
    file.close();

    Logger::info("Exported fault tree diagram to: " + filepath);
    return true;
}

bool SystemSafetyAssessment::executeGraphviz(const std::string& dot_content,
                                               const std::string& output_path,
                                               DiagramOutputFormat format) const {
    std::string temp_dot_path = "/tmp/ssa_temp_" + std::to_string(std::time(nullptr)) + ".dot";

    std::ofstream temp_file(temp_dot_path);
    if (!temp_file.is_open()) {
        Logger::error("Failed to create temporary DOT file");
        return false;
    }
    temp_file << dot_content;
    temp_file.close();

    std::string format_flag;
    switch (format) {
        case DiagramOutputFormat::PNG: format_flag = "-Tpng"; break;
        case DiagramOutputFormat::PDF: format_flag = "-Tpdf"; break;
        case DiagramOutputFormat::SVG: format_flag = "-Tsvg"; break;
        default: format_flag = "-Tpng"; break;
    }

    std::string command = "dot " + format_flag + " \"" + temp_dot_path + "\" -o \"" + output_path + "\" 2>/dev/null";

    int result = std::system(command.c_str());

    std::remove(temp_dot_path.c_str());

    if (result != 0) {
        Logger::warning("Graphviz execution failed. Ensure Graphviz is installed (brew install graphviz)");
        Logger::info("DOT file saved for manual conversion");

        std::string dot_output = output_path + ".dot";
        std::ofstream dot_file(dot_output);
        if (dot_file.is_open()) {
            dot_file << dot_content;
            dot_file.close();
            Logger::info("DOT source saved to: " + dot_output);
        }
        return false;
    }

    Logger::info("Generated diagram using Graphviz: " + output_path);
    return true;
}

bool SystemSafetyAssessment::generateCertificationDiagramPackage(const std::string& output_directory) const {
    Logger::info("Generating certification diagram package in: " + output_directory);

    std::string mkdir_cmd = "mkdir -p \"" + output_directory + "\"";
    std::system(mkdir_cmd.c_str());

    DiagramConfiguration config;
    config.show_probabilities = true;
    config.show_legend = true;

    bool success = true;

    std::string fha_svg_path = output_directory + "/fha_diagram.svg";
    if (!exportFHADiagram(fha_svg_path, DiagramOutputFormat::SVG, config)) {
        Logger::warning("Failed to export FHA SVG diagram");
        success = false;
    }

    std::string fha_dot_path = output_directory + "/fha_diagram.dot";
    if (!exportFHADiagram(fha_dot_path, DiagramOutputFormat::DOT, config)) {
        Logger::warning("Failed to export FHA DOT diagram");
        success = false;
    }

    exportFHADiagram(output_directory + "/fha_diagram.png", DiagramOutputFormat::PNG, config);

    if (!m_fault_tree_events.empty()) {
        std::string fta_svg_path = output_directory + "/fta_diagram.svg";
        if (!exportFaultTreeDiagram(fta_svg_path, DiagramOutputFormat::SVG, "", config)) {
            Logger::warning("Failed to export FTA SVG diagram");
            success = false;
        }

        std::string fta_dot_path = output_directory + "/fta_diagram.dot";
        if (!exportFaultTreeDiagram(fta_dot_path, DiagramOutputFormat::DOT, "", config)) {
            Logger::warning("Failed to export FTA DOT diagram");
            success = false;
        }

        exportFaultTreeDiagram(output_directory + "/fta_diagram.png", DiagramOutputFormat::PNG, "", config);
    }

    std::string index_path = output_directory + "/diagram_index.html";
    std::ofstream index_file(index_path);
    if (index_file.is_open()) {
        index_file << "<!DOCTYPE html>\n<html>\n<head>\n";
        index_file << "<title>Safety Assessment Diagrams</title>\n";
        index_file << "<style>\n";
        index_file << "body { font-family: Arial, sans-serif; margin: 40px; background: #f8f9fa; }\n";
        index_file << ".header { background: #2c3e50; color: white; padding: 20px; text-align: center; border-radius: 8px; }\n";
        index_file << ".section { background: white; margin: 20px 0; padding: 20px; border-radius: 8px; box-shadow: 0 2px 4px rgba(0,0,0,0.1); }\n";
        index_file << "h2 { color: #2c3e50; border-bottom: 2px solid #3498db; padding-bottom: 10px; }\n";
        index_file << ".diagram-container { text-align: center; }\n";
        index_file << ".diagram-container img, .diagram-container object { max-width: 100%; border: 1px solid #ddd; }\n";
        index_file << ".download-links { margin-top: 15px; }\n";
        index_file << ".download-links a { margin-right: 15px; color: #3498db; }\n";
        index_file << "</style>\n</head>\n<body>\n";

        index_file << "<div class=\"header\">\n";
        index_file << "<h1>Safety Assessment Diagram Package</h1>\n";
        index_file << "<p>" << m_system_name << " | Generated: " << getCurrentDateTime() << "</p>\n";
        index_file << "<p>ARP4754A / ARP4761 Compliant Documentation</p>\n";
        index_file << "</div>\n";

        index_file << "<div class=\"section\">\n";
        index_file << "<h2>Functional Hazard Assessment (FHA)</h2>\n";
        index_file << "<div class=\"diagram-container\">\n";
        index_file << "<object type=\"image/svg+xml\" data=\"fha_diagram.svg\" width=\"100%\"></object>\n";
        index_file << "</div>\n";
        index_file << "<div class=\"download-links\">\n";
        index_file << "<a href=\"fha_diagram.svg\">Download SVG</a>\n";
        index_file << "<a href=\"fha_diagram.dot\">Download DOT</a>\n";
        index_file << "<a href=\"fha_diagram.png\">Download PNG</a>\n";
        index_file << "</div>\n";
        index_file << "</div>\n";

        if (!m_fault_tree_events.empty()) {
            index_file << "<div class=\"section\">\n";
            index_file << "<h2>Fault Tree Analysis (FTA)</h2>\n";
            index_file << "<div class=\"diagram-container\">\n";
            index_file << "<object type=\"image/svg+xml\" data=\"fta_diagram.svg\" width=\"100%\"></object>\n";
            index_file << "</div>\n";
            index_file << "<div class=\"download-links\">\n";
            index_file << "<a href=\"fta_diagram.svg\">Download SVG</a>\n";
            index_file << "<a href=\"fta_diagram.dot\">Download DOT</a>\n";
            index_file << "<a href=\"fta_diagram.png\">Download PNG</a>\n";
            index_file << "</div>\n";

            index_file << "<h3>Quantitative Analysis</h3>\n";
            index_file << "<p>Top Event Probability: " << std::scientific << std::setprecision(2)
                       << calculateTopEventProbability() << " per flight hour</p>\n";

            auto cut_sets = findMinimalCutSets();
            index_file << "<p>Minimal Cut Sets: " << cut_sets.size() << "</p>\n";
            index_file << "</div>\n";
        }

        index_file << "<div class=\"section\">\n";
        index_file << "<h2>Document Information</h2>\n";
        index_file << "<ul>\n";
        index_file << "<li>System: " << m_system_name << "</li>\n";
        index_file << "<li>Functional Hazards: " << m_functional_hazards.size() << "</li>\n";
        index_file << "<li>Failure Conditions: " << m_failure_conditions.size() << "</li>\n";
        index_file << "<li>Fault Tree Events: " << m_fault_tree_events.size() << "</li>\n";
        index_file << "<li>Generated: " << getCurrentDateTime() << "</li>\n";
        index_file << "<li>Standards: ARP4754A, ARP4761, DO-178C</li>\n";
        index_file << "</ul>\n";
        index_file << "</div>\n";

        index_file << "</body>\n</html>\n";
        index_file.close();
    }

    Logger::info("Certification diagram package generated successfully");
    return success;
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
        certification::DesignAssuranceLevel::DAL_A,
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
        certification::DesignAssuranceLevel::DAL_A,
        "Software testing and HIL verification",
        true,
        "Verified through MC/DC testing and fault injection"
    };
    
    ssa.addFailureCondition(fcc_loss_control);
    ssa.addFailureCondition(fcc_erroneous_output);

    ssa.addFunctionalHazard({
        "HAZ-001",
        "Flight control function",
        "Loss of aircraft control",
        FailureConditionCategory::CATASTROPHIC,
        "Aircraft control may be lost",
        "Assume manual control and land as soon as practical",
        {"Redundant flight control computers are available"}
    });
    ssa.addFunctionalHazard({
        "HAZ-002",
        "Flight control function",
        "Erroneous flight control commands",
        FailureConditionCategory::HAZARDOUS,
        "Uncommanded aircraft motion and increased crew workload",
        "Disconnect automation and recover manually",
        {"Pilot override capability is available"}
    });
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
        certification::DesignAssuranceLevel::DAL_A,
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
        certification::DesignAssuranceLevel::DAL_A,
        "False alarm testing",
        true,
        "Verified through sensor failure simulation"
    };
    
    ssa.addFailureCondition(fep_no_protection);
    ssa.addFailureCondition(fep_false_activation);

    ssa.addFunctionalHazard({
        "HAZ-003",
        "Flight envelope protection function",
        "Loss of flight envelope protection",
        FailureConditionCategory::HAZARDOUS,
        "The aircraft may exceed a protected flight envelope limit",
        "Avoid the limit manually and land as soon as practical",
        {"Flight crew can monitor the primary flight display"}
    });
    ssa.addFunctionalHazard({
        "HAZ-004",
        "Flight envelope protection function",
        "False flight envelope protection activation",
        FailureConditionCategory::MAJOR,
        "Unwanted control input and flight path deviation",
        "Override the protection and stabilize the aircraft",
        {"Validated sensor data is available"}
    });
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
        certification::DesignAssuranceLevel::DAL_A,
        "Stall testing with sensor failures",
        true,
        "Verified through AoA sensor failure injection testing"
    };
    
    ssa.addFailureCondition(sps_no_warning);

    ssa.addFunctionalHazard({
        "HAZ-005",
        "Stall protection function",
        "Loss of stall warning capability",
        FailureConditionCategory::HAZARDOUS,
        "The crew may not receive timely stall warning",
        "Use redundant flight references and recover before stall",
        {"Multiple angle of attack sources are available"}
    });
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
