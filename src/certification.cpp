#include "certification.h"
#include "local_timestamp.h"
#include "logger.h"
#include <algorithm>
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <numeric>
#include <utility>

namespace ap {
namespace certification {

// Static members initialization
std::vector<TimingRequirement> TimingVerifier::s_requirements;
std::map<std::string, std::vector<double>> TimingVerifier::s_measurements;

TimingVerifier::TimingVerifier(const std::string& component, const std::string& operation)
    : m_component(component)
    , m_operation(operation)
    , m_elapsed_ms(0.0)
    , m_started(false)
    , m_completed(false)
{
}

TimingVerifier::~TimingVerifier() {
    if (m_started && !m_completed) {
        end();
    }
}

void TimingVerifier::start() {
    m_start_time = std::chrono::steady_clock::now();
    m_started = true;
    m_completed = false;
}

bool TimingVerifier::end() {
    if (!m_started) {
        Logger::getInstance().log(LogLevel::ERROR, Subsystem::CERTIFICATION,
            "TimingVerifier::end called without start for " + m_component + ":" + m_operation);
        return false;
    }

    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - m_start_time);
    m_elapsed_ms = duration.count() / 1000.0;
    m_completed = true;

    // Record measurement
    std::string key = m_component + ":" + m_operation;
    s_measurements[key].push_back(m_elapsed_ms);

    // Verify against requirements
    bool result = verifyTiming();
    if (!result) {
        Logger::getInstance().log(LogLevel::WARNING, Subsystem::CERTIFICATION,
            "Timing requirement exceeded for " + key + ": " + std::to_string(m_elapsed_ms) + " ms");
    }

    return result;
}

double TimingVerifier::getElapsedMs() const {
    return m_elapsed_ms;
}

bool TimingVerifier::verifyTiming() const {
    if (!m_completed) {
        return false;
    }
    
    std::string key = m_component + ":" + m_operation;
    for (const auto& req : s_requirements) {
        if (req.component == m_component && req.operation == m_operation) {
            return m_elapsed_ms <= req.max_time_ms;
        }
    }
    
    // No specific requirement found, assume it passes
    return true;
}

void TimingVerifier::registerRequirement(const TimingRequirement& requirement) {
    // Check if requirement already exists
    auto it = std::find_if(s_requirements.begin(), s_requirements.end(),
                          [&](const TimingRequirement& req) {
                              return req.component == requirement.component &&
                                     req.operation == requirement.operation;
                          });
    
    if (it != s_requirements.end()) {
        // Update existing requirement
        *it = requirement;
    } else {
        // Add new requirement
        s_requirements.push_back(requirement);
    }
}

std::string TimingVerifier::generateReport() {
    std::stringstream ss;
    ss << "DO-178C Timing Verification Report\n";
    ss << "=================================\n\n";
    ss << std::setw(20) << "Component" << " | ";
    ss << std::setw(20) << "Operation" << " | ";
    ss << std::setw(10) << "Max (ms)" << " | ";
    ss << std::setw(10) << "Avg (ms)" << " | ";
    ss << std::setw(10) << "Max (ms)" << " | ";
    ss << std::setw(10) << "Samples" << " | ";
    ss << std::setw(10) << "DAL" << " | ";
    ss << std::setw(15) << "Status" << " | ";
    ss << std::setw(15) << "Requirement ID" << "\n";
    ss << std::string(120, '-') << "\n";
    
    for (const auto& req : s_requirements) {
        std::string key = req.component + ":" + req.operation;
        auto it = s_measurements.find(key);
        
        double avg_ms = 0.0;
        double max_ms = 0.0;
        int samples = 0;
        
        if (it != s_measurements.end() && !it->second.empty()) {
            const auto& measurements = it->second;
            samples = measurements.size();
            avg_ms = std::accumulate(measurements.begin(), measurements.end(), 0.0) / samples;
            max_ms = *std::max_element(measurements.begin(), measurements.end());
        }
        
        std::string status = "UNKNOWN";
        if (samples > 0) {
            status = (max_ms <= req.max_time_ms) ? "PASS" : "FAIL";
        }
        
        std::string dal_string;
        switch (req.dal) {
            case DesignAssuranceLevel::DAL_A: dal_string = "A"; break;
            case DesignAssuranceLevel::DAL_B: dal_string = "B"; break;
            case DesignAssuranceLevel::DAL_C: dal_string = "C"; break;
            case DesignAssuranceLevel::DAL_D: dal_string = "D"; break;
            case DesignAssuranceLevel::DAL_E: dal_string = "E"; break;
            default: dal_string = "Unknown"; break;
        }
        
        ss << std::setw(20) << req.component << " | ";
        ss << std::setw(20) << req.operation << " | ";
        ss << std::setw(10) << std::fixed << std::setprecision(2) << req.max_time_ms << " | ";
        ss << std::setw(10) << std::fixed << std::setprecision(2) << avg_ms << " | ";
        ss << std::setw(10) << std::fixed << std::setprecision(2) << max_ms << " | ";
        ss << std::setw(10) << samples << " | ";
        ss << std::setw(10) << dal_string << " | ";
        ss << std::setw(15) << status << " | ";
        ss << std::setw(15) << req.requirement_id << "\n";
    }
    
    return ss.str();
}

// CertificationVerifier implementation
CertificationVerifier::CertificationVerifier() {
}

void CertificationVerifier::registerTimingRequirement(const TimingRequirement& requirement) {
    // Check if requirement already exists
    auto it = std::find_if(m_timing_requirements.begin(), m_timing_requirements.end(),
                          [&](const TimingRequirement& req) {
                              return req.requirement_id == requirement.requirement_id;
                          });
    
    if (it != m_timing_requirements.end()) {
        // Update existing requirement
        *it = requirement;
    } else {
        // Add new requirement
        m_timing_requirements.push_back(requirement);
    }
    
    // Register with TimingVerifier
    TimingVerifier::registerRequirement(requirement);
}

void CertificationVerifier::registerCoverageRequirement(const CoverageRequirement& requirement) {
    // Check if requirement already exists
    auto it = std::find_if(m_coverage_requirements.begin(), m_coverage_requirements.end(),
                          [&](const CoverageRequirement& req) {
                              return req.requirement_id == requirement.requirement_id;
                          });
    
    if (it != m_coverage_requirements.end()) {
        // Update existing requirement
        *it = requirement;
    } else {
        // Add new requirement
        m_coverage_requirements.push_back(requirement);
    }
}

void CertificationVerifier::registerSafetyRequirement(const SafetyRequirement& requirement) {
    // Check if requirement already exists
    auto it = std::find_if(m_safety_requirements.begin(), m_safety_requirements.end(),
                          [&](const SafetyRequirement& req) {
                              return req.requirement_id == requirement.requirement_id;
                          });
    
    if (it != m_safety_requirements.end()) {
        // Update existing requirement
        *it = requirement;
    } else {
        // Add new requirement
        m_safety_requirements.push_back(requirement);
    }
}

void CertificationVerifier::setVerificationStatus(const std::string& requirement_id, 
                                                 VerificationStatus status,
                                                 const std::string& evidence) {
    m_verification_status[requirement_id] = std::make_pair(status, evidence);
}

std::string CertificationVerifier::generateComplianceReport() const {
    std::stringstream ss;
    ss << "DO-178C Compliance Report\n";
    ss << "=======================\n\n";
    ss << "Generated: " << detail::localTimestamp() << "\n\n";
    
    // Timing Requirements
    ss << "1. Timing Requirements\n";
    ss << "---------------------\n\n";
    ss << std::setw(15) << "Requirement ID" << " | ";
    ss << std::setw(20) << "Component" << " | ";
    ss << std::setw(20) << "Operation" << " | ";
    ss << std::setw(10) << "Max (ms)" << " | ";
    ss << std::setw(10) << "DAL" << " | ";
    ss << std::setw(15) << "Status" << " | ";
    ss << std::setw(30) << "Evidence" << "\n";
    ss << std::string(130, '-') << "\n";
    
    for (const auto& req : m_timing_requirements) {
        auto it = m_verification_status.find(req.requirement_id);
        std::string status_str = "UNVERIFIED";
        std::string evidence_str = "";
        
        if (it != m_verification_status.end()) {
            auto status = it->second.first;
            switch (status) {
                case VerificationStatus::UNVERIFIED: status_str = "UNVERIFIED"; break;
                case VerificationStatus::VERIFIED: status_str = "VERIFIED"; break;
                case VerificationStatus::PARTIAL: status_str = "PARTIAL"; break;
                case VerificationStatus::NON_COMPLIANT: status_str = "NON_COMPLIANT"; break;
                case VerificationStatus::DEFERRED: status_str = "DEFERRED"; break;
                case VerificationStatus::NOT_APPLICABLE: status_str = "NOT_APPLICABLE"; break;
            }
            evidence_str = it->second.second;
        }
        
        std::string dal_string;
        switch (req.dal) {
            case DesignAssuranceLevel::DAL_A: dal_string = "A"; break;
            case DesignAssuranceLevel::DAL_B: dal_string = "B"; break;
            case DesignAssuranceLevel::DAL_C: dal_string = "C"; break;
            case DesignAssuranceLevel::DAL_D: dal_string = "D"; break;
            case DesignAssuranceLevel::DAL_E: dal_string = "E"; break;
            default: dal_string = "Unknown"; break;
        }
        
        ss << std::setw(15) << req.requirement_id << " | ";
        ss << std::setw(20) << req.component << " | ";
        ss << std::setw(20) << req.operation << " | ";
        ss << std::setw(10) << std::fixed << std::setprecision(2) << req.max_time_ms << " | ";
        ss << std::setw(10) << dal_string << " | ";
        ss << std::setw(15) << status_str << " | ";
        ss << std::setw(30) << evidence_str << "\n";
    }
    
    // Coverage Requirements
    ss << "\n\n2. Coverage Requirements\n";
    ss << "-----------------------\n\n";
    ss << std::setw(15) << "Requirement ID" << " | ";
    ss << std::setw(20) << "Component" << " | ";
    ss << std::setw(10) << "DAL" << " | ";
    ss << std::setw(10) << "MC/DC" << " | ";
    ss << std::setw(10) << "Decision" << " | ";
    ss << std::setw(10) << "Statement" << " | ";
    ss << std::setw(10) << "Min %" << " | ";
    ss << std::setw(15) << "Status" << " | ";
    ss << std::setw(30) << "Evidence" << "\n";
    ss << std::string(140, '-') << "\n";
    
    for (const auto& req : m_coverage_requirements) {
        auto it = m_verification_status.find(req.requirement_id);
        std::string status_str = "UNVERIFIED";
        std::string evidence_str = "";
        
        if (it != m_verification_status.end()) {
            auto status = it->second.first;
            switch (status) {
                case VerificationStatus::UNVERIFIED: status_str = "UNVERIFIED"; break;
                case VerificationStatus::VERIFIED: status_str = "VERIFIED"; break;
                case VerificationStatus::PARTIAL: status_str = "PARTIAL"; break;
                case VerificationStatus::NON_COMPLIANT: status_str = "NON_COMPLIANT"; break;
                case VerificationStatus::DEFERRED: status_str = "DEFERRED"; break;
                case VerificationStatus::NOT_APPLICABLE: status_str = "NOT_APPLICABLE"; break;
            }
            evidence_str = it->second.second;
        }
        
        std::string dal_string;
        switch (req.dal) {
            case DesignAssuranceLevel::DAL_A: dal_string = "A"; break;
            case DesignAssuranceLevel::DAL_B: dal_string = "B"; break;
            case DesignAssuranceLevel::DAL_C: dal_string = "C"; break;
            case DesignAssuranceLevel::DAL_D: dal_string = "D"; break;
            case DesignAssuranceLevel::DAL_E: dal_string = "E"; break;
            default: dal_string = "Unknown"; break;
        }
        
        ss << std::setw(15) << req.requirement_id << " | ";
        ss << std::setw(20) << req.component << " | ";
        ss << std::setw(10) << dal_string << " | ";
        ss << std::setw(10) << (req.requires_mcdc ? "Yes" : "No") << " | ";
        ss << std::setw(10) << (req.requires_decision ? "Yes" : "No") << " | ";
        ss << std::setw(10) << (req.requires_statement ? "Yes" : "No") << " | ";
        ss << std::setw(10) << std::fixed << std::setprecision(2) << req.minimum_coverage << " | ";
        ss << std::setw(15) << status_str << " | ";
        ss << std::setw(30) << evidence_str << "\n";
    }
    
    // Safety Requirements
    ss << "\n\n3. Safety Requirements\n";
    ss << "---------------------\n\n";
    ss << std::setw(15) << "Requirement ID" << " | ";
    ss << std::setw(20) << "Component" << " | ";
    ss << std::setw(15) << "Hazard Class" << " | ";
    ss << std::setw(10) << "DAL" << " | ";
    ss << std::setw(30) << "Mitigation" << " | ";
    ss << std::setw(15) << "Status" << " | ";
    ss << std::setw(30) << "Evidence" << "\n";
    ss << std::string(145, '-') << "\n";
    
    for (const auto& req : m_safety_requirements) {
        auto it = m_verification_status.find(req.requirement_id);
        std::string status_str = "UNVERIFIED";
        std::string evidence_str = "";
        
        if (it != m_verification_status.end()) {
            auto status = it->second.first;
            switch (status) {
                case VerificationStatus::UNVERIFIED: status_str = "UNVERIFIED"; break;
                case VerificationStatus::VERIFIED: status_str = "VERIFIED"; break;
                case VerificationStatus::PARTIAL: status_str = "PARTIAL"; break;
                case VerificationStatus::NON_COMPLIANT: status_str = "NON_COMPLIANT"; break;
                case VerificationStatus::DEFERRED: status_str = "DEFERRED"; break;
                case VerificationStatus::NOT_APPLICABLE: status_str = "NOT_APPLICABLE"; break;
            }
            evidence_str = it->second.second;
        }
        
        std::string dal_string;
        switch (req.dal) {
            case DesignAssuranceLevel::DAL_A: dal_string = "A"; break;
            case DesignAssuranceLevel::DAL_B: dal_string = "B"; break;
            case DesignAssuranceLevel::DAL_C: dal_string = "C"; break;
            case DesignAssuranceLevel::DAL_D: dal_string = "D"; break;
            case DesignAssuranceLevel::DAL_E: dal_string = "E"; break;
            default: dal_string = "Unknown"; break;
        }
        
        std::string hazard_string;
        switch (req.classification) {
            case HazardClassification::CATASTROPHIC: hazard_string = "CATASTROPHIC"; break;
            case HazardClassification::HAZARDOUS: hazard_string = "HAZARDOUS"; break;
            case HazardClassification::MAJOR: hazard_string = "MAJOR"; break;
            case HazardClassification::MINOR: hazard_string = "MINOR"; break;
            case HazardClassification::NO_EFFECT: hazard_string = "NO_EFFECT"; break;
            default: hazard_string = "Unknown"; break;
        }
        
        ss << std::setw(15) << req.requirement_id << " | ";
        ss << std::setw(20) << req.component << " | ";
        ss << std::setw(15) << hazard_string << " | ";
        ss << std::setw(10) << dal_string << " | ";
        ss << std::setw(30) << req.mitigation << " | ";
        ss << std::setw(15) << status_str << " | ";
        ss << std::setw(30) << evidence_str << "\n";
    }
    
    // Summary
    ss << "\n\n4. Verification Summary\n";
    ss << "---------------------\n\n";
    
    int total_reqs = m_timing_requirements.size() + m_coverage_requirements.size() + 
                     m_safety_requirements.size();
    int verified_reqs = 0;
    int partial_reqs = 0;
    int non_compliant_reqs = 0;
    int deferred_reqs = 0;
    int not_applicable_reqs = 0;
    
    for (const auto& pair : m_verification_status) {
        auto status = pair.second.first;
        switch (status) {
            case VerificationStatus::VERIFIED: verified_reqs++; break;
            case VerificationStatus::PARTIAL: partial_reqs++; break;
            case VerificationStatus::NON_COMPLIANT: non_compliant_reqs++; break;
            case VerificationStatus::DEFERRED: deferred_reqs++; break;
            case VerificationStatus::NOT_APPLICABLE: not_applicable_reqs++; break;
            default: break;
        }
    }
    
    int unverified_reqs = total_reqs - verified_reqs - partial_reqs - 
                          non_compliant_reqs - deferred_reqs - not_applicable_reqs;
    
    ss << "Total Requirements: " << total_reqs << "\n";
    ss << "Verified Requirements: " << verified_reqs << " (" << 
       (total_reqs > 0 ? (verified_reqs * 100.0 / total_reqs) : 0.0) << "%)\n";
    ss << "Partially Verified Requirements: " << partial_reqs << " (" << 
       (total_reqs > 0 ? (partial_reqs * 100.0 / total_reqs) : 0.0) << "%)\n";
    ss << "Non-Compliant Requirements: " << non_compliant_reqs << " (" << 
       (total_reqs > 0 ? (non_compliant_reqs * 100.0 / total_reqs) : 0.0) << "%)\n";
    ss << "Deferred Requirements: " << deferred_reqs << " (" << 
       (total_reqs > 0 ? (deferred_reqs * 100.0 / total_reqs) : 0.0) << "%)\n";
    ss << "Not Applicable Requirements: " << not_applicable_reqs << " (" << 
       (total_reqs > 0 ? (not_applicable_reqs * 100.0 / total_reqs) : 0.0) << "%)\n";
    ss << "Unverified Requirements: " << unverified_reqs << " (" << 
       (total_reqs > 0 ? (unverified_reqs * 100.0 / total_reqs) : 0.0) << "%)\n";
    
    ss << "\n";
    ss << "DO-178C Compliance Status: ";
    if (unverified_reqs > 0 || non_compliant_reqs > 0) {
        ss << "NON-COMPLIANT\n";
    } else if (deferred_reqs > 0 || partial_reqs > 0) {
        ss << "PARTIAL\n";
    } else {
        ss << "COMPLIANT\n";
    }
    
    return ss.str();
}

bool CertificationVerifier::allRequirementsVerified() const {
    for (const auto& req : m_timing_requirements) {
        auto it = m_verification_status.find(req.requirement_id);
        if (it == m_verification_status.end() || 
            it->second.first != VerificationStatus::VERIFIED) {
            return false;
        }
    }
    
    for (const auto& req : m_coverage_requirements) {
        auto it = m_verification_status.find(req.requirement_id);
        if (it == m_verification_status.end() || 
            it->second.first != VerificationStatus::VERIFIED) {
            return false;
        }
    }
    
    for (const auto& req : m_safety_requirements) {
        auto it = m_verification_status.find(req.requirement_id);
        if (it == m_verification_status.end() || 
            it->second.first != VerificationStatus::VERIFIED) {
            return false;
        }
    }
    
    return true;
}

std::vector<std::string> CertificationVerifier::getVerificationGaps() const {
    std::vector<std::string> gaps;
    
    // Check timing requirements
    for (const auto& req : m_timing_requirements) {
        auto it = m_verification_status.find(req.requirement_id);
        if (it == m_verification_status.end() || 
            (it->second.first != VerificationStatus::VERIFIED && 
             it->second.first != VerificationStatus::NOT_APPLICABLE)) {
            gaps.push_back(req.requirement_id);
        }
    }
    
    // Check coverage requirements
    for (const auto& req : m_coverage_requirements) {
        auto it = m_verification_status.find(req.requirement_id);
        if (it == m_verification_status.end() || 
            (it->second.first != VerificationStatus::VERIFIED && 
             it->second.first != VerificationStatus::NOT_APPLICABLE)) {
            gaps.push_back(req.requirement_id);
        }
    }
    
    // Check safety requirements
    for (const auto& req : m_safety_requirements) {
        auto it = m_verification_status.find(req.requirement_id);
        if (it == m_verification_status.end() || 
            (it->second.first != VerificationStatus::VERIFIED && 
             it->second.first != VerificationStatus::NOT_APPLICABLE)) {
            gaps.push_back(req.requirement_id);
        }
    }
    
    return gaps;
}

// CoverageMonitor implementation
CoverageMonitor::CoverageMonitor(const std::string& component)
    : m_component(component)
    , m_statement_coverage(0.0)
    , m_decision_coverage(0.0)
    , m_mcdc_coverage(0.0)
    , m_coverage_set(false)
{
}

void CoverageMonitor::registerRequirement(const CoverageRequirement& requirement) {
    if (requirement.component == m_component) {
        m_requirements.push_back(requirement);
    } else {
        Logger::getInstance().log(LogLevel::WARNING, Subsystem::CERTIFICATION,
            "Attempt to register coverage requirement for " +
            requirement.component + " with monitor for " + m_component);
    }
}

void CoverageMonitor::setMeasuredCoverage(double statement_coverage, 
                                         double decision_coverage, 
                                         double mcdc_coverage) {
    m_statement_coverage = statement_coverage;
    m_decision_coverage = decision_coverage;
    m_mcdc_coverage = mcdc_coverage;
    m_coverage_set = true;
}

const std::string& CoverageMonitor::component() const {
    return m_component;
}

double CoverageMonitor::statementCoverage() const {
    return m_statement_coverage;
}

double CoverageMonitor::decisionCoverage() const {
    return m_decision_coverage;
}

double CoverageMonitor::mcdcCoverage() const {
    return m_mcdc_coverage;
}

bool CoverageMonitor::hasMeasuredCoverage() const {
    return m_coverage_set;
}

bool CoverageMonitor::verifyCoverage() const {
    if (!m_coverage_set) {
        return false;
    }
    
    for (const auto& req : m_requirements) {
        if (req.requires_statement && m_statement_coverage < req.minimum_coverage) {
            return false;
        }
        
        if (req.requires_decision && m_decision_coverage < req.minimum_coverage) {
            return false;
        }
        
        if (req.requires_mcdc && m_mcdc_coverage < req.minimum_coverage) {
            return false;
        }
    }
    
    return true;
}

std::string CoverageMonitor::generateReport() const {
    std::stringstream ss;
    ss << "Code Coverage Report for " << m_component << "\n";
    ss << std::string(30 + m_component.length(), '=') << "\n\n";
    
    if (!m_coverage_set) {
        ss << "Coverage data not set.\n";
        return ss.str();
    }
    
    ss << "Statement Coverage: " << std::fixed << std::setprecision(2) << m_statement_coverage << "%\n";
    ss << "Decision Coverage: " << std::fixed << std::setprecision(2) << m_decision_coverage << "%\n";
    ss << "MC/DC Coverage: " << std::fixed << std::setprecision(2) << m_mcdc_coverage << "%\n\n";
    
    ss << "Coverage Requirements:\n";
    ss << std::string(21, '-') << "\n";
    ss << std::setw(15) << "Requirement ID" << " | ";
    ss << std::setw(10) << "DAL" << " | ";
    ss << std::setw(10) << "Statement" << " | ";
    ss << std::setw(10) << "Decision" << " | ";
    ss << std::setw(10) << "MC/DC" << " | ";
    ss << std::setw(10) << "Min %" << " | ";
    ss << std::setw(10) << "Status" << "\n";
    ss << std::string(85, '-') << "\n";
    
    for (const auto& req : m_requirements) {
        bool statement_ok = !req.requires_statement || m_statement_coverage >= req.minimum_coverage;
        bool decision_ok = !req.requires_decision || m_decision_coverage >= req.minimum_coverage;
        bool mcdc_ok = !req.requires_mcdc || m_mcdc_coverage >= req.minimum_coverage;
        bool all_ok = statement_ok && decision_ok && mcdc_ok;
        
        std::string dal_string;
        switch (req.dal) {
            case DesignAssuranceLevel::DAL_A: dal_string = "A"; break;
            case DesignAssuranceLevel::DAL_B: dal_string = "B"; break;
            case DesignAssuranceLevel::DAL_C: dal_string = "C"; break;
            case DesignAssuranceLevel::DAL_D: dal_string = "D"; break;
            case DesignAssuranceLevel::DAL_E: dal_string = "E"; break;
            default: dal_string = "Unknown"; break;
        }
        
        ss << std::setw(15) << req.requirement_id << " | ";
        ss << std::setw(10) << dal_string << " | ";
        ss << std::setw(10) << (req.requires_statement ? (statement_ok ? "PASS" : "FAIL") : "N/A") << " | ";
        ss << std::setw(10) << (req.requires_decision ? (decision_ok ? "PASS" : "FAIL") : "N/A") << " | ";
        ss << std::setw(10) << (req.requires_mcdc ? (mcdc_ok ? "PASS" : "FAIL") : "N/A") << " | ";
        ss << std::setw(10) << std::fixed << std::setprecision(2) << req.minimum_coverage << " | ";
        ss << std::setw(10) << (all_ok ? "PASS" : "FAIL") << "\n";
    }
    
    return ss.str();
}

// CertificationManager implementation
CertificationManager& CertificationManager::getInstance() {
    static CertificationManager instance;
    return instance;
}

CertificationManager::CertificationManager() {
}

CertificationManager::~CertificationManager() {
}

CertificationVerifier& CertificationManager::getVerifier() {
    return m_verifier;
}

BasicRequirementsTraceabilityMatrix& CertificationManager::getTraceabilityMatrix() {
    return m_traceability_matrix;
}

std::shared_ptr<TimingVerifier> CertificationManager::createTimingVerifier(
    const std::string& component, const std::string& operation) {
    return std::make_shared<TimingVerifier>(component, operation);
}

std::shared_ptr<CoverageMonitor> CertificationManager::createCoverageMonitor(
    const std::string& component) {
    auto it = m_coverage_monitors.find(component);
    if (it != m_coverage_monitors.end()) {
        return it->second;
    }
    
    auto monitor = std::make_shared<CoverageMonitor>(component);
    m_coverage_monitors[component] = monitor;
    return monitor;
}

void CertificationManager::initialize() {
    // Set up detailed requirements from specification
    std::vector<std::string> expected_requirements = {
        // FCC Requirements (Section 1)
        "FCC-1.1", "FCC-1.2", "FCC-1.3",  // Functional Requirements
        "FCC-2.1", "FCC-2.2", "FCC-2.3", "FCC-2.4",  // Performance Requirements
        "FCC-3.1", "FCC-3.2", "FCC-3.3", "FCC-3.4",  // Safety & Redundancy Requirements
        "FCC-4.1", "FCC-4.2",  // Acceptance Criteria
        
        // AFD Requirements (Section 2)
        "AFD-1.1", "AFD-1.2", "AFD-1.3",  // Functional Requirements
        "AFD-2.1", "AFD-2.2", "AFD-2.3",  // Performance Requirements
        "AFD-3.1", "AFD-3.2",  // Safety & Partitioning Requirements
        "AFD-4.1", "AFD-4.2",  // Acceptance Criteria
        
        // Sensor Requirements (Section 3)
        "SENSOR-1.1", "SENSOR-1.2",  // Functional Requirements
        "SENSOR-2.1", "SENSOR-2.2", "SENSOR-2.3",  // Performance Requirements
        "SENSOR-3.1", "SENSOR-3.2",  // Safety & Reliability Requirements
        "SENSOR-4.1", "SENSOR-4.2", "SENSOR-4.3",  // Acceptance Criteria
        
        // FEP Requirements (Section 4)
        "FEP-1.1", "FEP-1.2",  // Functional Requirements
        "FEP-2.1", "FEP-2.2", "FEP-2.3",  // Performance Requirements
        "FEP-3.1", "FEP-3.2",  // Safety & ARP4754A Requirements
        "FEP-4.1", "FEP-4.2", "FEP-4.3",  // Acceptance Criteria
        
        // Stall Protection Requirements (Section 5)
        "STALL-1.1", "STALL-1.2",  // Functional Requirements
        "STALL-2.1", "STALL-2.2",  // Performance Requirements
        "STALL-3.1", "STALL-3.2",  // Safety & DO-178C Requirements
        "STALL-4.1", "STALL-4.2"   // Acceptance Criteria
    };
    
    m_traceability_matrix.setExpectedRequirements(expected_requirements);
    
    // FCC timing requirements
    TimingRequirement fcc_cycle_req = {
        "FCC", "cycle", 20, DesignAssuranceLevel::DAL_A, "FCC-2.1"
    };
    TimingRequirement fcc_io_req = {
        "FCC", "io_latency", 40, DesignAssuranceLevel::DAL_A, "FCC-2.2"
    };
    TimingRequirement fcc_fault_req = {
        "FCC", "fault_detection", 100, DesignAssuranceLevel::DAL_A, "FCC-3.2"
    };
    
    // AFD timing requirements
    TimingRequirement afd_mode_req = {
        "AFD", "mode_transition", 1000, DesignAssuranceLevel::DAL_B, "AFD-2.1"
    };
    TimingRequirement afd_override_req = {
        "AFD", "pilot_override", 100, DesignAssuranceLevel::DAL_B, "AFD-1.3"
    };
    TimingRequirement afd_annunciation_req = {
        "AFD", "mode_annunciation", 500, DesignAssuranceLevel::DAL_B, "AFD-2.3"
    };
    
    // Sensor timing requirements
    TimingRequirement sensor_update_req = {
        "SENSOR", "update_rate", 25, DesignAssuranceLevel::DAL_B, "SENSOR-2.1"
    };
    TimingRequirement sensor_validation_req = {
        "SENSOR", "validation", 200, DesignAssuranceLevel::DAL_B, "SENSOR-1.2"
    };
    TimingRequirement sensor_pipeline_req = {
        "SENSOR", "pipeline_latency", 50, DesignAssuranceLevel::DAL_B, "SENSOR-2.3"
    };
    
    // FEP timing requirements
    TimingRequirement fep_intervention_req = {
        "FEP", "intervention", 200, DesignAssuranceLevel::DAL_A, "FEP-2.1"
    };
    
    // Stall protection timing requirements
    TimingRequirement stall_warning_req = {
        "STALL", "warning", 3000, DesignAssuranceLevel::DAL_A, "STALL-2.1"
    };
    TimingRequirement stall_pusher_req = {
        "STALL", "pusher", 1000, DesignAssuranceLevel::DAL_A, "STALL-2.2"
    };
    
    // Register timing requirements
    m_verifier.registerTimingRequirement(fcc_cycle_req);
    m_verifier.registerTimingRequirement(fcc_io_req);
    m_verifier.registerTimingRequirement(fcc_fault_req);
    m_verifier.registerTimingRequirement(afd_mode_req);
    m_verifier.registerTimingRequirement(afd_override_req);
    m_verifier.registerTimingRequirement(afd_annunciation_req);
    m_verifier.registerTimingRequirement(sensor_update_req);
    m_verifier.registerTimingRequirement(sensor_validation_req);
    m_verifier.registerTimingRequirement(sensor_pipeline_req);
    m_verifier.registerTimingRequirement(fep_intervention_req);
    m_verifier.registerTimingRequirement(stall_warning_req);
    m_verifier.registerTimingRequirement(stall_pusher_req);
    
    // FCC coverage requirements
    CoverageRequirement fcc_dal_a_req = {
        "FCC", DesignAssuranceLevel::DAL_A, true, true, true, 100.0, "FCC-3.4"
    };
    
    // AFD coverage requirements
    CoverageRequirement afd_dal_b_req = {
        "AFD", DesignAssuranceLevel::DAL_B, false, true, true, 100.0, "AFD-3.1"
    };
    
    // Sensor coverage requirements
    CoverageRequirement sensor_dal_b_req = {
        "SENSOR", DesignAssuranceLevel::DAL_B, false, true, true, 100.0, "SENSOR-3.1"
    };
    
    // FEP coverage requirements
    CoverageRequirement fep_dal_a_req = {
        "FEP", DesignAssuranceLevel::DAL_A, true, true, true, 100.0, "FEP-3.1"
    };
    
    // Stall protection coverage requirements
    CoverageRequirement stall_dal_a_req = {
        "STALL", DesignAssuranceLevel::DAL_A, true, true, true, 100.0, "STALL-3.1"
    };
    
    // Register coverage requirements
    m_verifier.registerCoverageRequirement(fcc_dal_a_req);
    m_verifier.registerCoverageRequirement(afd_dal_b_req);
    m_verifier.registerCoverageRequirement(sensor_dal_b_req);
    m_verifier.registerCoverageRequirement(fep_dal_a_req);
    m_verifier.registerCoverageRequirement(stall_dal_a_req);
    
    // FCC safety requirements
    SafetyRequirement fcc_control_loss_req = {
        "FCC", HazardClassification::CATASTROPHIC, DesignAssuranceLevel::DAL_A,
        "Redundant channel architecture with cross-check logic",
        "FCC-3.1"
    };
    
    SafetyRequirement fcc_fault_detection_req = {
        "FCC", HazardClassification::HAZARDOUS, DesignAssuranceLevel::DAL_A,
        "Fault detection and isolation within 100ms",
        "FCC-3.2"
    };
    
    // AFD safety requirements
    SafetyRequirement afd_mode_confusion_req = {
        "AFD", HazardClassification::MAJOR, DesignAssuranceLevel::DAL_B,
        "Clear mode annunciation and transition logic",
        "AFD-3.1"
    };
    
    SafetyRequirement afd_pilot_override_req = {
        "AFD", HazardClassification::HAZARDOUS, DesignAssuranceLevel::DAL_A,
        "Immediate pilot override recognition and mode disengagement",
        "AFD-1.3"
    };
    
    // FEP safety requirements
    SafetyRequirement fep_envelope_exceedance_req = {
        "FEP", HazardClassification::CATASTROPHIC, DesignAssuranceLevel::DAL_A,
        "Continuous monitoring and intervention for envelope exceedances",
        "FEP-3.2"
    };
    
    // Stall protection safety requirements
    SafetyRequirement stall_detection_req = {
        "STALL", HazardClassification::CATASTROPHIC, DesignAssuranceLevel::DAL_A,
        "Reliable stall detection with at least 5 knots margin",
        "STALL-3.1"
    };
    
    SafetyRequirement stall_intervention_req = {
        "STALL", HazardClassification::CATASTROPHIC, DesignAssuranceLevel::DAL_A,
        "Automatic intervention if pilot does not correct approach-to-stall",
        "STALL-3.2"
    };
    
    // Register safety requirements
    m_verifier.registerSafetyRequirement(fcc_control_loss_req);
    m_verifier.registerSafetyRequirement(fcc_fault_detection_req);
    m_verifier.registerSafetyRequirement(afd_mode_confusion_req);
    m_verifier.registerSafetyRequirement(afd_pilot_override_req);
    m_verifier.registerSafetyRequirement(fep_envelope_exceedance_req);
    m_verifier.registerSafetyRequirement(stall_detection_req);
    m_verifier.registerSafetyRequirement(stall_intervention_req);
    
    // Create coverage monitors for each component
    createCoverageMonitor("FCC");
    createCoverageMonitor("AFD");
    createCoverageMonitor("SENSOR");
    createCoverageMonitor("FEP");
    createCoverageMonitor("STALL");
    
    // Register coverage requirements with monitors
    m_coverage_monitors["FCC"]->registerRequirement(fcc_dal_a_req);
    m_coverage_monitors["AFD"]->registerRequirement(afd_dal_b_req);
    m_coverage_monitors["SENSOR"]->registerRequirement(sensor_dal_b_req);
    m_coverage_monitors["FEP"]->registerRequirement(fep_dal_a_req);
    m_coverage_monitors["STALL"]->registerRequirement(stall_dal_a_req);
    
    Logger::getInstance().log(LogLevel::INFO, Subsystem::CERTIFICATION,
        "CertificationManager initialized with default requirements.");
}

bool CertificationManager::loadRequirementsFromConfig(const std::string& config_file) {
    Logger::getInstance().log(LogLevel::INFO, Subsystem::CERTIFICATION,
        "Loading certification requirements from " + config_file);
    // TODO: Implement loading from configuration file
    return true;
}

bool CertificationManager::generateCertificationReport(const std::string& output_file) const {
    std::ofstream report_file(output_file);
    if (!report_file.is_open()) {
        Logger::getInstance().log(LogLevel::ERROR, Subsystem::CERTIFICATION,
            "Failed to open output file for certification report: " + output_file);
        return false;
    }
    
    report_file << "DO-178C Certification Report\n";
    report_file << "============================\n\n";
    report_file << "Generated: " << detail::localTimestamp() << "\n\n";
    
    // Add compliance report
    report_file << m_verifier.generateComplianceReport() << "\n\n";
    
    // Add timing report
    report_file << TimingVerifier::generateReport() << "\n\n";
    
    // Add coverage reports
    for (const auto& pair : m_coverage_monitors) {
        report_file << pair.second->generateReport() << "\n\n";
    }
    
    report_file.close();
    Logger::getInstance().log(LogLevel::INFO, Subsystem::CERTIFICATION,
        "Certification report generated: " + output_file);
    return true;
}

// BasicRequirementsTraceabilityMatrix implementation
BasicRequirementsTraceabilityMatrix::BasicRequirementsTraceabilityMatrix() = default;
BasicRequirementsTraceabilityMatrix::~BasicRequirementsTraceabilityMatrix() = default;

BasicRequirementsTraceabilityMatrix::BasicRequirementsTraceabilityMatrix(
    const BasicRequirementsTraceabilityMatrix& other) {
    std::lock_guard<std::mutex> lock(other.trace_mutex_);
    m_traces = other.m_traces;
    m_expected_requirements = other.m_expected_requirements;
}

BasicRequirementsTraceabilityMatrix& BasicRequirementsTraceabilityMatrix::operator=(
    const BasicRequirementsTraceabilityMatrix& other) {
    if (this != &other) {
        BasicRequirementsTraceabilityMatrix snapshot(other);
        std::lock_guard<std::mutex> lock(trace_mutex_);
        m_traces.swap(snapshot.m_traces);
        m_expected_requirements.swap(snapshot.m_expected_requirements);
    }
    return *this;
}

void BasicRequirementsTraceabilityMatrix::addTrace(const RequirementTrace& trace) {
    std::lock_guard<std::mutex> lock(trace_mutex_);
    addTraceLocked(trace);
}

void BasicRequirementsTraceabilityMatrix::addTraceLocked(const RequirementTrace& trace) {
    // Check if trace already exists
    auto it = std::find_if(m_traces.begin(), m_traces.end(),
                          [&](const RequirementTrace& existing) {
                              return existing.requirement_id == trace.requirement_id &&
                                     existing.source_file == trace.source_file &&
                                     existing.source_line == trace.source_line;
                          });
    
    if (it != m_traces.end()) {
        // Update existing trace
        *it = trace;
    } else {
        // Add new trace
        m_traces.push_back(trace);
    }
}

void BasicRequirementsTraceabilityMatrix::addTraces(const std::vector<RequirementTrace>& traces) {
    std::lock_guard<std::mutex> lock(trace_mutex_);
    for (const auto& trace : traces) {
        addTraceLocked(trace);
    }
}

std::vector<RequirementTrace> BasicRequirementsTraceabilityMatrix::getTracesForRequirement(const std::string& requirement_id) const {
    std::lock_guard<std::mutex> lock(trace_mutex_);
    std::vector<RequirementTrace> traces;
    for (const auto& trace : m_traces) {
        if (trace.requirement_id == requirement_id) {
            traces.push_back(trace);
        }
    }
    return traces;
}

std::vector<RequirementTrace> BasicRequirementsTraceabilityMatrix::getTracesInFile(const std::string& source_file) const {
    std::lock_guard<std::mutex> lock(trace_mutex_);
    std::vector<RequirementTrace> traces;
    for (const auto& trace : m_traces) {
        if (trace.source_file == source_file) {
            traces.push_back(trace);
        }
    }
    return traces;
}

std::vector<std::string> BasicRequirementsTraceabilityMatrix::getUntracedRequirements() const {
    std::lock_guard<std::mutex> lock(trace_mutex_);
    std::vector<std::string> untraced;
    
    for (const auto& req_id : m_expected_requirements) {
        bool found = false;
        for (const auto& trace : m_traces) {
            if (trace.requirement_id == req_id) {
                found = true;
                break;
            }
        }
        if (!found) {
            untraced.push_back(req_id);
        }
    }
    
    return untraced;
}

std::vector<std::string> BasicRequirementsTraceabilityMatrix::getOrphanedImplementations() const {
    std::lock_guard<std::mutex> lock(trace_mutex_);
    std::vector<std::string> orphaned;
    
    for (const auto& trace : m_traces) {
        if (std::find(m_expected_requirements.begin(), m_expected_requirements.end(), 
                     trace.requirement_id) == m_expected_requirements.end()) {
            orphaned.push_back(trace.requirement_id + " (" + trace.source_file + ":" + 
                              std::to_string(trace.source_line) + ")");
        }
    }
    
    return orphaned;
}

bool BasicRequirementsTraceabilityMatrix::verifyTraceabilityCoverage() const {
    return getUntracedRequirements().empty();
}

std::string BasicRequirementsTraceabilityMatrix::generateTraceabilityReport() const {
    // Keep report formatting outside the lock used by flight tasks.
    return BasicRequirementsTraceabilityMatrix(*this).formatTraceabilityReport();
}

std::string BasicRequirementsTraceabilityMatrix::formatTraceabilityReport() const {
    std::stringstream ss;
    ss << "Requirements Traceability Matrix Report\n";
    ss << "======================================\n\n";
    ss << "Generated: " << detail::localTimestamp() << "\n\n";
    
    ss << std::setw(15) << "Requirement ID" << " | ";
    ss << std::setw(30) << "Source File" << " | ";
    ss << std::setw(6) << "Line" << " | ";
    ss << std::setw(25) << "Function" << " | ";
    ss << std::setw(15) << "Status" << " | ";
    ss << std::setw(40) << "Description" << "\n";
    ss << std::string(135, '-') << "\n";
    
    for (const auto& trace : m_traces) {
        std::string status_str;
        switch (trace.status) {
            case VerificationStatus::UNVERIFIED: status_str = "UNVERIFIED"; break;
            case VerificationStatus::VERIFIED: status_str = "VERIFIED"; break;
            case VerificationStatus::PARTIAL: status_str = "PARTIAL"; break;
            case VerificationStatus::NON_COMPLIANT: status_str = "NON_COMPLIANT"; break;
            case VerificationStatus::DEFERRED: status_str = "DEFERRED"; break;
            case VerificationStatus::NOT_APPLICABLE: status_str = "NOT_APPLICABLE"; break;
        }
        
        // Extract filename from full path
        std::string filename = trace.source_file;
        size_t last_slash = filename.find_last_of("/\\");
        if (last_slash != std::string::npos) {
            filename = filename.substr(last_slash + 1);
        }
        
        ss << std::setw(15) << trace.requirement_id << " | ";
        ss << std::setw(30) << filename << " | ";
        ss << std::setw(6) << trace.source_line << " | ";
        ss << std::setw(25) << trace.function_name << " | ";
        ss << std::setw(15) << status_str << " | ";
        ss << std::setw(40) << trace.description << "\n";
    }
    
    // Summary section
    ss << "\n\nTraceability Summary\n";
    ss << "===================\n";
    ss << "Total Requirements Expected: " << m_expected_requirements.size() << "\n";
    ss << "Requirements with Traces: " << m_traces.size() << "\n";
    
    auto untraced = getUntracedRequirements();
    ss << "Untraced Requirements: " << untraced.size() << "\n";
    if (!untraced.empty()) {
        ss << "Missing traces for: ";
        for (size_t i = 0; i < untraced.size(); ++i) {
            if (i > 0) ss << ", ";
            ss << untraced[i];
        }
        ss << "\n";
    }
    
    auto orphaned = getOrphanedImplementations();
    ss << "Orphaned Implementations: " << orphaned.size() << "\n";
    if (!orphaned.empty()) {
        ss << "Orphaned traces: ";
        for (size_t i = 0; i < orphaned.size(); ++i) {
            if (i > 0) ss << ", ";
            ss << orphaned[i];
        }
        ss << "\n";
    }
    
    ss << "\nTraceability Coverage: " << 
        (m_expected_requirements.empty() ? 0.0 : 
         ((m_expected_requirements.size() - untraced.size()) * 100.0 / m_expected_requirements.size())) 
       << "%\n";
    
    return ss.str();
}

std::string BasicRequirementsTraceabilityMatrix::generateGapAnalysisReport() const {
    return BasicRequirementsTraceabilityMatrix(*this).formatGapAnalysisReport();
}

std::string BasicRequirementsTraceabilityMatrix::formatGapAnalysisReport() const {
    std::stringstream ss;
    ss << "Requirements Traceability Gap Analysis\n";
    ss << "=====================================\n\n";
    ss << "Generated: " << detail::localTimestamp() << "\n\n";
    
    auto untraced = getUntracedRequirements();
    auto orphaned = getOrphanedImplementations();
    
    if (untraced.empty() && orphaned.empty()) {
        ss << "No traceability gaps found. All requirements are properly traced.\n";
        return ss.str();
    }
    
    if (!untraced.empty()) {
        ss << "CRITICAL: Untraced Requirements\n";
        ss << "===============================\n";
        ss << "The following requirements have no implementation traces:\n\n";
        for (const auto& req : untraced) {
            ss << "  - " << req << "\n";
        }
        ss << "\nAction Required: Add AP_REQUIREMENT_TRACE() macros to implementation code.\n\n";
    }
    
    if (!orphaned.empty()) {
        ss << "WARNING: Orphaned Implementations\n";
        ss << "=================================\n";
        ss << "The following implementations reference unknown requirements:\n\n";
        for (const auto& orphan : orphaned) {
            ss << "  - " << orphan << "\n";
        }
        ss << "\nAction Required: Verify requirement IDs or update expected requirements list.\n\n";
    }
    
    // Verification status analysis
    int unverified_count = 0;
    int verified_count = 0;
    int non_compliant_count = 0;
    
    for (const auto& trace : m_traces) {
        switch (trace.status) {
            case VerificationStatus::VERIFIED: verified_count++; break;
            case VerificationStatus::NON_COMPLIANT: non_compliant_count++; break;
            case VerificationStatus::UNVERIFIED: 
            case VerificationStatus::PARTIAL:
            case VerificationStatus::DEFERRED:
                unverified_count++; break;
            default: break;
        }
    }
    
    ss << "Verification Status Summary\n";
    ss << "===========================\n";
    ss << "Verified: " << verified_count << "\n";
    ss << "Unverified/Partial: " << unverified_count << "\n";
    ss << "Non-Compliant: " << non_compliant_count << "\n";
    
    if (unverified_count > 0 || non_compliant_count > 0) {
        ss << "\nAction Required: Complete verification for all requirement traces.\n";
    }
    
    return ss.str();
}

void BasicRequirementsTraceabilityMatrix::setExpectedRequirements(const std::vector<std::string>& requirement_ids) {
    std::lock_guard<std::mutex> lock(trace_mutex_);
    m_expected_requirements = requirement_ids;
}

void BasicRequirementsTraceabilityMatrix::updateVerificationStatus(const std::string& requirement_id,
                                                             const std::string& source_file,
                                                             int source_line,
                                                             VerificationStatus status,
                                                             const std::string& evidence) {
    std::lock_guard<std::mutex> lock(trace_mutex_);
    for (auto& trace : m_traces) {
        if (trace.requirement_id == requirement_id &&
            trace.source_file == source_file &&
            trace.source_line == source_line) {
            trace.status = status;
            trace.test_evidence = evidence;
            return;
        }
    }
    
    // If trace doesn't exist, create it
    RequirementTrace trace;
    trace.requirement_id = requirement_id;
    trace.source_file = source_file;
    trace.source_line = source_line;
    trace.function_name = ""; // Unknown at verification time
    trace.description = "Verified via test";
    trace.status = status;
    trace.test_evidence = evidence;
    m_traces.push_back(std::move(trace));
}

} // namespace certification

std::string developmentAssuranceLevelToString(DesignAssuranceLevel dal) {
    switch (dal) {
        case DesignAssuranceLevel::DAL_A: return "DAL A";
        case DesignAssuranceLevel::DAL_B: return "DAL B";
        case DesignAssuranceLevel::DAL_C: return "DAL C";
        case DesignAssuranceLevel::DAL_D: return "DAL D";
        case DesignAssuranceLevel::DAL_E: return "DAL E";
        default: return "UNKNOWN";
    }
}

} // namespace ap
