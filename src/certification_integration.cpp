#include "certification_integration.h"
#include "certification.h"
#include "issue_anomaly_tracker.h"
#include <fstream>
#include <iostream>
#include <algorithm>
#include <sstream>

namespace ap {
namespace certification {

namespace {
    std::string IssueSeverityToString(IssueSeverity severity) {
        switch (severity) {
            case IssueSeverity::CATASTROPHIC: return "CATASTROPHIC";
            case IssueSeverity::HAZARDOUS: return "HAZARDOUS";
            case IssueSeverity::MAJOR: return "MAJOR";
            case IssueSeverity::MINOR: return "MINOR";
            case IssueSeverity::NO_EFFECT: return "NO_EFFECT";
            default: return "UNKNOWN";
        }
    }
}

CertificationIntegration::CertificationIntegration() 
    : m_initialized(false) {
}

CertificationIntegration::~CertificationIntegration() = default;

bool CertificationIntegration::initialize() {
    if (m_initialized) {
        return true;
    }
    
    try {
        // Initialize certification manager
        CertificationManager::getInstance().initialize();
        
        // Initialize issue tracking manager
        IssueTrackingManager::getInstance().initialize();
        
        // Integrate systems
        IssueTrackingManager::getInstance().integrateWithCertificationManager(
            &CertificationManager::getInstance()
        );
        
        // Setup default requirements
        setupDefaultRequirements();
        
        // Setup default compliance rules
        setupDefaultComplianceRules();
        
        // Setup notification callbacks
        setupNotificationCallbacks();
        
        m_initialized = true;
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Failed to initialize certification integration: " << e.what() << std::endl;
        return false;
    }
}

void CertificationIntegration::setupDefaultRequirements() {
    auto& verifier = CertificationManager::getInstance().getVerifier();
    
    // Flight Control Computer requirements
    TimingRequirement fcc_cycle_req;
    fcc_cycle_req.component = "FCC";
    fcc_cycle_req.operation = "control_cycle";
    fcc_cycle_req.max_time_ms = 20;
    fcc_cycle_req.dal = DesignAssuranceLevel::DAL_A;
    fcc_cycle_req.requirement_id = "FCC-1.2";
    verifier.registerTimingRequirement(fcc_cycle_req);
    
    // Flight Envelope Protection requirements
    TimingRequirement fep_response_req;
    fep_response_req.component = "FEP";
    fep_response_req.operation = "intervention_response";
    fep_response_req.max_time_ms = 200;
    fep_response_req.dal = DesignAssuranceLevel::DAL_A;
    fep_response_req.requirement_id = "FEP-4.2";
    verifier.registerTimingRequirement(fep_response_req);
    
    // Sensor Pipeline requirements
    TimingRequirement sensor_pipeline_req;
    sensor_pipeline_req.component = "SENSOR";
    sensor_pipeline_req.operation = "data_processing";
    sensor_pipeline_req.max_time_ms = 50;
    sensor_pipeline_req.dal = DesignAssuranceLevel::DAL_B;
    sensor_pipeline_req.requirement_id = "SENSOR-3.2";
    verifier.registerTimingRequirement(sensor_pipeline_req);
    
    // Stall Protection requirements
    TimingRequirement stall_pusher_req;
    stall_pusher_req.component = "STALL_PROTECTION";
    stall_pusher_req.operation = "pusher_activation";
    stall_pusher_req.max_time_ms = 1000;
    stall_pusher_req.dal = DesignAssuranceLevel::DAL_A;
    stall_pusher_req.requirement_id = "STALL-5.2";
    verifier.registerTimingRequirement(stall_pusher_req);
    
    // Coverage requirements for DAL A components
    CoverageRequirement fcc_coverage_req;
    fcc_coverage_req.component = "FCC";
    fcc_coverage_req.dal = DesignAssuranceLevel::DAL_A;
    fcc_coverage_req.requires_mcdc = true;
    fcc_coverage_req.requires_decision = true;
    fcc_coverage_req.requires_statement = true;
    fcc_coverage_req.minimum_coverage = 100.0;
    fcc_coverage_req.requirement_id = "FCC-COVERAGE";
    verifier.registerCoverageRequirement(fcc_coverage_req);
    
    CoverageRequirement fep_coverage_req;
    fep_coverage_req.component = "FEP";
    fep_coverage_req.dal = DesignAssuranceLevel::DAL_A;
    fep_coverage_req.requires_mcdc = true;
    fep_coverage_req.requires_decision = true;
    fep_coverage_req.requires_statement = true;
    fep_coverage_req.minimum_coverage = 100.0;
    fep_coverage_req.requirement_id = "FEP-COVERAGE";
    verifier.registerCoverageRequirement(fep_coverage_req);
    
    // Safety requirements
    SafetyRequirement catastrophic_safety_req;
    catastrophic_safety_req.component = "FLIGHT_CONTROL";
    catastrophic_safety_req.classification = HazardClassification::CATASTROPHIC;
    catastrophic_safety_req.dal = DesignAssuranceLevel::DAL_A;
    catastrophic_safety_req.mitigation = "Dual-redundant architecture with cross-monitoring";
    catastrophic_safety_req.requirement_id = "SAFETY-CATASTROPHIC";
    verifier.registerSafetyRequirement(catastrophic_safety_req);
}

void CertificationIntegration::setupDefaultComplianceRules() {
    auto& tracker = IssueTrackingManager::getInstance().getTracker();
    
    std::map<std::string, std::string> compliance_rules;
    compliance_rules["no_open_catastrophic"] = "true";
    compliance_rules["no_open_hazardous"] = "true";
    compliance_rules["max_resolution_days"] = "30";
    compliance_rules["require_root_cause_analysis"] = "true";
    compliance_rules["require_verification_evidence"] = "true";
    compliance_rules["regression_testing_required"] = "true";
    
    tracker.setComplianceRules(compliance_rules);
    
    // Setup workflow transitions
    std::map<IssueStatus, std::vector<IssueStatus>> workflow;
    workflow[IssueStatus::OPEN] = {
        IssueStatus::IN_PROGRESS, IssueStatus::REJECTED, IssueStatus::DUPLICATE
    };
    workflow[IssueStatus::IN_PROGRESS] = {
        IssueStatus::RESOLVED, IssueStatus::DEFERRED, IssueStatus::OPEN
    };
    workflow[IssueStatus::RESOLVED] = {
        IssueStatus::VERIFIED, IssueStatus::IN_PROGRESS
    };
    workflow[IssueStatus::VERIFIED] = {
        IssueStatus::CLOSED, IssueStatus::IN_PROGRESS
    };
    
    tracker.configureWorkflow(workflow);
}

void CertificationIntegration::setupNotificationCallbacks() {
    auto& notification_system = IssueTrackingManager::getInstance().getNotificationSystem();
    
    // Register callback for critical issues
    notification_system.registerCallback("ISSUE_CRITICAL", 
        [this](const std::string& event, const IssueRecord& issue) {
            this->handleCriticalIssueNotification(event, issue);
        });
    
    // Register callback for compliance violations
    notification_system.registerCallback("COMPLIANCE_VIOLATION",
        [this](const std::string& event, const IssueRecord& issue) {
            this->handleComplianceViolationNotification(event, issue);
        });
}

std::string CertificationIntegration::createPerformanceIssue(
    const std::string& component,
    const std::string& operation,
    double actual_time_ms,
    double max_time_ms) {
    
    auto& tracker = IssueTrackingManager::getInstance().getTracker();
    
    IssueRecord issue;
    issue.title = "Performance violation in " + component;
    issue.description = "Operation '" + operation + "' took " + 
                       std::to_string(actual_time_ms) + "ms, exceeding limit of " +
                       std::to_string(max_time_ms) + "ms";
    issue.category = IssueCategory::PERFORMANCE_ISSUE;
    issue.component = component;
    issue.found_by = "AUTOMATED_MONITORING";
    issue.status = IssueStatus::OPEN;
    
    // Classify severity based on timing violation magnitude
    double violation_ratio = actual_time_ms / max_time_ms;
    if (violation_ratio > 2.0) {
        issue.severity = IssueSeverity::MAJOR;
    } else if (violation_ratio > 1.5) {
        issue.severity = IssueSeverity::MINOR;
    } else {
        issue.severity = IssueSeverity::NO_EFFECT;
    }
    
    // Set DAL impact based on component criticality
    if (component == "FCC" || component == "FEP" || component == "STALL_PROTECTION") {
        issue.dal_impact = DesignAssuranceLevel::DAL_A;
    } else {
        issue.dal_impact = DesignAssuranceLevel::DAL_B;
    }
    
    issue.affects_certification_artifacts = (issue.severity >= IssueSeverity::MAJOR);
    issue.requires_regression_testing = true;
    
    return tracker.createIssue(issue);
}

std::string CertificationIntegration::createAssertionFailureIssue(
    const std::string& file,
    int line,
    const std::string& condition,
    const std::string& component) {
    
    auto& tracker = IssueTrackingManager::getInstance().getTracker();
    
    IssueRecord issue;
    issue.title = "Assertion failure in " + component;
    issue.description = "Assertion failed: " + condition + " at " + file + ":" + std::to_string(line);
    issue.category = IssueCategory::SOFTWARE_DEFECT;
    issue.severity = IssueSeverity::MAJOR; // Default to major for assertions
    issue.component = component;
    issue.source_file = file;
    issue.source_line = line;
    issue.found_by = "AUTOMATED_TESTING";
    issue.status = IssueStatus::OPEN;
    issue.dal_impact = DesignAssuranceLevel::DAL_A; // Assume critical until assessed
    issue.affects_certification_artifacts = true;
    issue.requires_regression_testing = true;
    
    return tracker.createIssue(issue);
}

std::string CertificationIntegration::createRequirementViolationIssue(
    const std::string& requirement_id,
    const std::string& violation_description,
    const std::string& component) {
    
    auto& tracker = IssueTrackingManager::getInstance().getTracker();
    
    IssueRecord issue;
    issue.title = "Requirement violation: " + requirement_id;
    issue.description = violation_description;
    issue.category = IssueCategory::REQUIREMENT_DEFECT;
    issue.severity = IssueSeverity::HAZARDOUS; // Requirements violations are typically serious
    issue.component = component;
    issue.requirement_id = requirement_id;
    issue.found_by = "VERIFICATION_TESTING";
    issue.status = IssueStatus::OPEN;
    issue.dal_impact = DesignAssuranceLevel::DAL_A;
    issue.affects_certification_artifacts = true;
    issue.requires_regression_testing = true;
    
    return tracker.createIssue(issue);
}

bool CertificationIntegration::validateCertificationReadiness() {
    if (!m_initialized) {
        return false;
    }
    
    auto& tracker = IssueTrackingManager::getInstance().getTracker();
    auto& verifier = CertificationManager::getInstance().getVerifier();
    
    // Check issue/anomaly compliance
    bool issues_compliant = tracker.validateCertificationReadiness();
    
    // Check requirements verification
    bool requirements_compliant = verifier.allRequirementsVerified();
    
    return issues_compliant && requirements_compliant;
}

CertificationReadinessReport CertificationIntegration::generateReadinessReport() {
    CertificationReadinessReport report;
    
    if (!m_initialized) {
        report.overall_status = "NOT_INITIALIZED";
        report.blocking_issues.push_back("Certification integration not initialized");
        return report;
    }
    
    auto& tracker = IssueTrackingManager::getInstance().getTracker();
    auto& verifier = CertificationManager::getInstance().getVerifier();
    
    // Issue tracking status
    report.issue_compliance = tracker.validateCertificationReadiness();
    auto blocking_issues = tracker.getCertificationBlockingIssues();
    report.blocking_issues.insert(report.blocking_issues.end(), 
                                 blocking_issues.begin(), blocking_issues.end());
    
    // Requirements verification status
    report.requirements_compliance = verifier.allRequirementsVerified();
    auto verification_gaps = verifier.getVerificationGaps();
    for (const auto& gap : verification_gaps) {
        report.blocking_issues.push_back("Unverified requirement: " + gap);
    }
    
    // Calculate metrics
    auto issue_metrics = tracker.calculateMetrics();
    report.total_issues = issue_metrics.total_issues;
    report.open_issues = issue_metrics.open_issues;
    report.critical_issues = issue_metrics.catastrophic_issues + issue_metrics.hazardous_issues;
    
    // Overall status
    if (report.issue_compliance && report.requirements_compliance && report.blocking_issues.empty()) {
        report.overall_status = "READY_FOR_CERTIFICATION";
    } else if (report.critical_issues > 0) {
        report.overall_status = "CRITICAL_ISSUES_BLOCKING";
    } else {
        report.overall_status = "ISSUES_REQUIRE_RESOLUTION";
    }
    
    return report;
}

bool CertificationIntegration::exportCertificationPackage(const std::string& output_dir) {
    if (!m_initialized) {
        return false;
    }
    
    try {
        auto& tracker = IssueTrackingManager::getInstance().getTracker();
        auto& verifier = CertificationManager::getInstance().getVerifier();
        auto& traceability = CertificationManager::getInstance().getTraceabilityMatrix();
        
        // Export issue tracking data
        if (!tracker.exportToCertificationFormat(output_dir)) {
            return false;
        }
        
        // Generate compliance reports
        std::string compliance_report = tracker.generateComplianceReport();
        std::ofstream compliance_file(output_dir + "/issue_compliance_report.txt");
        compliance_file << compliance_report;
        compliance_file.close();
        
        // Generate requirements verification report
        std::string verification_report = verifier.generateComplianceReport();
        std::ofstream verification_file(output_dir + "/requirements_verification_report.txt");
        verification_file << verification_report;
        verification_file.close();
        
        // Generate traceability matrix
        std::string traceability_report = traceability.generateTraceabilityReport();
        std::ofstream traceability_file(output_dir + "/requirements_traceability_matrix.txt");
        traceability_file << traceability_report;
        traceability_file.close();
        
        // Generate integrated readiness report
        auto readiness_report = generateReadinessReport();
        std::ofstream readiness_file(output_dir + "/certification_readiness_report.txt");
        readiness_file << generateReadinessReportText(readiness_report);
        readiness_file.close();
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Failed to export certification package: " << e.what() << std::endl;
        return false;
    }
}

void CertificationIntegration::handleCriticalIssueNotification(
    const std::string& event, const IssueRecord& issue) {
    
    std::cout << "CRITICAL ISSUE ALERT: " << issue.issue_id << " - " << issue.title << std::endl;
    std::cout << "Severity: " << IssueSeverityToString(issue.severity) << std::endl;
    std::cout << "Component: " << issue.component << std::endl;
    std::cout << "Description: " << issue.description << std::endl;
    
    // Automatically update certification status
    auto& verifier = CertificationManager::getInstance().getVerifier();
    if (!issue.requirement_id.empty()) {
        verifier.setVerificationStatus(issue.requirement_id, 
                                     VerificationStatus::NON_COMPLIANT,
                                     "Critical issue: " + issue.issue_id);
    }
}

void CertificationIntegration::handleComplianceViolationNotification(
    const std::string& event, const IssueRecord& issue) {
    
    std::cout << "COMPLIANCE VIOLATION: " << issue.issue_id << " - " << issue.title << std::endl;
    std::cout << "This violation may impact certification readiness" << std::endl;
    
    // Log compliance violation for audit trail
    // TODO: Implement audit logging
}

std::string CertificationIntegration::generateReadinessReportText(
    const CertificationReadinessReport& report) {
    
    std::stringstream ss;
    
    ss << "CERTIFICATION READINESS REPORT\n";
    ss << "==============================\n\n";
    
    ss << "Overall Status: " << report.overall_status << "\n";
    ss << "Issue Compliance: " << (report.issue_compliance ? "PASS" : "FAIL") << "\n";
    ss << "Requirements Compliance: " << (report.requirements_compliance ? "PASS" : "FAIL") << "\n\n";
    
    ss << "Issue Summary:\n";
    ss << "- Total Issues: " << report.total_issues << "\n";
    ss << "- Open Issues: " << report.open_issues << "\n";
    ss << "- Critical Issues: " << report.critical_issues << "\n\n";
    
    if (!report.blocking_issues.empty()) {
        ss << "Blocking Issues:\n";
        for (const auto& issue : report.blocking_issues) {
            ss << "- " << issue << "\n";
        }
        ss << "\n";
    }
    
    if (report.overall_status == "READY_FOR_CERTIFICATION") {
        ss << "CERTIFICATION STATUS: READY FOR SUBMISSION\n";
        ss << "All requirements have been verified and no blocking issues remain.\n";
    } else {
        ss << "CERTIFICATION STATUS: NOT READY\n";
        ss << "Address blocking issues before certification submission.\n";
    }
    
    return ss.str();
}

// Global integration instance
CertificationIntegration& getCertificationIntegration() {
    static CertificationIntegration instance;
    return instance;
}

} // namespace certification
} // namespace ap