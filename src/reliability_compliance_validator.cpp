#include "reliability_compliance_validator.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <iomanip>

namespace ap {

// Constructor
ReliabilityComplianceValidator::ReliabilityComplianceValidator()
    : hours_tracker_(nullptr),
      fleet_database_(nullptr),
      initialized_(false) {
}

// Initialization
StatusCode ReliabilityComplianceValidator::initialize(
    const ComponentOperationalHoursTracker* hours_tracker,
    const FleetReliabilityDatabase* fleet_database) {

    if (hours_tracker == nullptr || fleet_database == nullptr) {
        return StatusCode::INVALID_PARAMETER;
    }

    hours_tracker_ = hours_tracker;
    fleet_database_ = fleet_database;
    initialized_ = true;

    return StatusCode::SUCCESS;
}

StatusCode ReliabilityComplianceValidator::shutdown() {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    requirements_.clear();
    evidence_links_.clear();
    component_dal_assignments_.clear();
    initialized_ = false;

    return StatusCode::SUCCESS;
}

// Requirements management
StatusCode ReliabilityComplianceValidator::loadRequirements(
    const std::string& requirements_file) {

    std::ifstream file(requirements_file);
    if (!file.is_open()) {
        return StatusCode::FILE_READ_ERROR;
    }

    // Parse requirements file (simplified)
    // Production code would parse JSON/XML requirements format
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode ReliabilityComplianceValidator::addRequirement(
    const ComplianceRequirement& requirement) {

    if (requirement.requirement_id.empty()) {
        return StatusCode::INVALID_PARAMETER;
    }

    requirements_.push_back(requirement);
    return StatusCode::SUCCESS;
}

StatusCode ReliabilityComplianceValidator::removeRequirement(
    const std::string& requirement_id) {

    auto it = std::remove_if(
        requirements_.begin(),
        requirements_.end(),
        [&requirement_id](const ComplianceRequirement& req) {
            return req.requirement_id == requirement_id;
        }
    );

    if (it == requirements_.end()) {
        return StatusCode::COMPONENT_NOT_FOUND;
    }

    requirements_.erase(it, requirements_.end());
    return StatusCode::SUCCESS;
}

std::vector<ComplianceRequirement> ReliabilityComplianceValidator::getRequirements(
    CertificationStandard standard) const {

    std::vector<ComplianceRequirement> filtered;

    for (const auto& req : requirements_) {
        if (req.standard == standard) {
            filtered.push_back(req);
        }
    }

    return filtered;
}

// Component DAL assignment
StatusCode ReliabilityComplianceValidator::assignComponentDAL(
    const std::string& component_type,
    DevelopmentAssuranceLevel dal) {

    component_dal_assignments_[component_type] = dal;
    return StatusCode::SUCCESS;
}

DevelopmentAssuranceLevel ReliabilityComplianceValidator::getComponentDAL(
    const std::string& component_type) const {

    auto it = component_dal_assignments_.find(component_type);
    if (it != component_dal_assignments_.end()) {
        return it->second;
    }

    return DevelopmentAssuranceLevel::DAL_A;  // Default to most stringent
}

// Compliance validation
RequirementValidationResult ReliabilityComplianceValidator::validateRequirement(
    const std::string& requirement_id,
    const std::string& component_type) const {

    if (!initialized_) {
        return createValidationResult(requirement_id, false, "Validator not initialized");
    }

    // Find the requirement
    auto req_it = std::find_if(
        requirements_.begin(),
        requirements_.end(),
        [&requirement_id](const ComplianceRequirement& req) {
            return req.requirement_id == requirement_id;
        }
    );

    if (req_it == requirements_.end()) {
        return createValidationResult(requirement_id, false, "Requirement not found");
    }

    const ComplianceRequirement& req = *req_it;

    // Validate based on requirement type
    if (req.max_failure_rate_per_million_hours.has_value()) {
        bool passed = validateFailureRate(
            component_type,
            req.max_failure_rate_per_million_hours.value()
        );

        ReliabilityStatistics stats =
            fleet_database_->calculateFleetReliabilityStatistics(component_type);

        return createValidationResult(
            requirement_id,
            passed,
            passed ? "Failure rate within limits" : "Failure rate exceeds limits",
            stats.observed_failure_rate,
            req.max_failure_rate_per_million_hours.value()
        );
    }

    if (req.minimum_test_hours_ms.has_value()) {
        bool passed = validateMinimumOperationalHours(
            component_type,
            req.minimum_test_hours_ms.value()
        );

        ReliabilityStatistics stats =
            fleet_database_->calculateFleetReliabilityStatistics(component_type);

        return createValidationResult(
            requirement_id,
            passed,
            passed ? "Sufficient operational hours" : "Insufficient operational hours",
            millisecondsToHours(stats.total_fleet_hours_ms),
            millisecondsToHours(req.minimum_test_hours_ms.value())
        );
    }

    return createValidationResult(requirement_id, true, "Validated");
}

ComponentComplianceAssessment ReliabilityComplianceValidator::assessComponentCompliance(
    const std::string& component_type) const {

    ComponentComplianceAssessment assessment;
    assessment.component_type = component_type;
    assessment.assigned_dal = getComponentDAL(component_type);

    // Get reliability statistics
    ReliabilityStatistics stats =
        fleet_database_->calculateFleetReliabilityStatistics(component_type);

    // Operational hours validation
    assessment.accumulated_operational_hours_ms = stats.total_fleet_hours_ms;
    assessment.minimum_required_hours_ms =
        getMinimumHoursForDAL(assessment.assigned_dal);
    assessment.sufficient_operational_hours =
        (assessment.accumulated_operational_hours_ms >=
         assessment.minimum_required_hours_ms);

    if (!assessment.sufficient_operational_hours) {
        assessment.requirements_not_met.push_back("Insufficient operational hours");
    }

    // Failure rate validation
    assessment.observed_failure_rate_per_million_hours = stats.observed_failure_rate;
    assessment.maximum_allowed_failure_rate_per_million_hours =
        getMaxFailureRateForDAL(assessment.assigned_dal);

    if (assessment.maximum_allowed_failure_rate_per_million_hours > 0) {
        assessment.failure_rate_compliant =
            (assessment.observed_failure_rate_per_million_hours <=
             assessment.maximum_allowed_failure_rate_per_million_hours);

        if (assessment.observed_failure_rate_per_million_hours > 0) {
            assessment.failure_rate_margin =
                assessment.maximum_allowed_failure_rate_per_million_hours /
                assessment.observed_failure_rate_per_million_hours;
        } else {
            assessment.failure_rate_margin = 1000.0;  // Very high margin
        }

        if (!assessment.failure_rate_compliant) {
            assessment.requirements_not_met.push_back("Failure rate exceeds limit");
        } else if (assessment.failure_rate_margin < 1.1) {
            assessment.requirements_marginal.push_back("Failure rate within 10% of limit");
        }
    }

    // MTBF validation
    assessment.observed_mtbf_hours = stats.mean_time_between_failures_hours;
    assessment.minimum_required_mtbf_hours =
        getMinimumMTBFForDAL(assessment.assigned_dal);

    if (assessment.minimum_required_mtbf_hours > 0) {
        assessment.mtbf_compliant =
            (assessment.observed_mtbf_hours >= assessment.minimum_required_mtbf_hours);

        if (!assessment.mtbf_compliant) {
            assessment.requirements_not_met.push_back("MTBF below minimum");
        }
    }

    // Reliability prediction
    uint64_t mission_time_ms = hoursToMilliseconds(10.0);  // 10 hour mission
    assessment.predicted_reliability_at_mission_time =
        fleet_database_->predictReliability(component_type, mission_time_ms);
    assessment.minimum_required_reliability =
        getMinimumReliabilityForDAL(assessment.assigned_dal);

    assessment.reliability_compliant =
        (assessment.predicted_reliability_at_mission_time >=
         assessment.minimum_required_reliability);

    if (!assessment.reliability_compliant) {
        assessment.requirements_not_met.push_back("Reliability below minimum");
    }

    // Weibull analysis
    auto [beta, eta] = fleet_database_->fitFleetWeibullModel(component_type);
    if (beta > 0) {
        assessment.weibull_shape_parameter = beta;
        assessment.weibull_scale_parameter = eta;
        assessment.wear_out_assessment = assessWearOutPhase(beta);

        if (beta > 2.0) {
            assessment.requirements_marginal.push_back("Wear-out phase detected");
        }
    }

    // Trend analysis
    assessment.failure_rate_trend_stable =
        !fleet_database_->detectDegradingTrend(component_type);
    assessment.trend_assessment =
        assessment.failure_rate_trend_stable ? "STABLE" : "DEGRADING";

    if (!assessment.failure_rate_trend_stable) {
        assessment.requirements_not_met.push_back("Failure rate trend degrading");
    }

    // Overall compliance
    assessment.all_requirements_met = assessment.requirements_not_met.empty();

    return assessment;
}

SystemComplianceReport ReliabilityComplianceValidator::assessSystemCompliance() const {
    SystemComplianceReport report;
    report.report_date = std::chrono::system_clock::now();
    report.system_name = "Autopilot System";

    if (!initialized_) {
        report.blocking_issues.push_back("Validator not initialized");
        return report;
    }

    // Get fleet summary
    auto fleet_summary = fleet_database_->getFleetSummary();
    report.total_system_operational_hours_ms = fleet_summary.total_fleet_hours_ms;

    // Assess each component type
    std::set<std::string> component_types;
    for (const auto& [type, dal] : component_dal_assignments_) {
        component_types.insert(type);
    }

    for (const auto& type : component_types) {
        ComponentComplianceAssessment comp_assessment =
            assessComponentCompliance(type);

        report.component_assessments[type] = comp_assessment;
        report.total_components_assessed++;

        if (comp_assessment.all_requirements_met) {
            report.components_compliant++;
        } else {
            report.components_non_compliant++;
        }
    }

    // Calculate system-level failure rates by severity
    double total_flight_hours =
        millisecondsToHours(fleet_summary.total_flight_hours_ms);

    if (total_flight_hours > 0) {
        // Count failures by severity from fleet
        std::map<FailureSeverity, uint32_t> severity_counts;
        auto all_failures = fleet_database_->getAllFleetFailures();

        for (const auto& failure : all_failures) {
            severity_counts[failure.severity]++;
        }

        // Calculate rates
        report.catastrophic_failure_rate =
            static_cast<double>(severity_counts[FailureSeverity::CATASTROPHIC]) /
            total_flight_hours;
        report.hazardous_failure_rate =
            static_cast<double>(severity_counts[FailureSeverity::HAZARDOUS]) /
            total_flight_hours;
        report.major_failure_rate =
            static_cast<double>(severity_counts[FailureSeverity::MAJOR]) /
            total_flight_hours;

        // Validate against ARP4754A requirements
        report.catastrophic_compliant =
            validateCatastrophicFailureRate(
                total_flight_hours,
                severity_counts[FailureSeverity::CATASTROPHIC]
            );
        report.hazardous_compliant =
            validateHazardousFailureRate(
                total_flight_hours,
                severity_counts[FailureSeverity::HAZARDOUS]
            );
        report.major_compliant =
            validateMajorFailureRate(
                total_flight_hours,
                severity_counts[FailureSeverity::MAJOR]
            );
    } else {
        report.blocking_issues.push_back("Insufficient flight hours for validation");
    }

    // Statistical confidence assessment
    uint32_t total_failures = fleet_summary.total_failures;
    report.confidence_assessment =
        assessConfidenceLevel(total_failures, fleet_summary.total_fleet_hours_ms);

    report.statistical_confidence_level =
        calculateStatisticalConfidence(total_failures, fleet_summary.total_fleet_hours_ms);

    // Validate all requirements
    for (const auto& req : requirements_) {
        for (const auto& type : component_types) {
            RequirementValidationResult result =
                validateRequirement(req.requirement_id, type);
            report.requirement_validation_results.push_back(result);

            if (!result.passed) {
                report.blocking_issues.push_back(
                    "Requirement " + req.requirement_id + " not met for " + type
                );
            }
        }
    }

    // Certification readiness
    report.ready_for_type_certification =
        (report.components_non_compliant == 0) &&
        report.catastrophic_compliant &&
        report.hazardous_compliant &&
        report.major_compliant &&
        (report.statistical_confidence_level >= 0.90);

    report.ready_for_production_approval =
        report.ready_for_type_certification &&
        (report.statistical_confidence_level >= 0.95);

    if (!report.ready_for_type_certification) {
        report.blocking_issues.push_back("System not ready for type certification");
    }

    return report;
}

// Specific validation functions
bool ReliabilityComplianceValidator::validateMinimumOperationalHours(
    const std::string& component_type,
    uint64_t minimum_hours_ms) const {

    if (!initialized_) {
        return false;
    }

    ReliabilityStatistics stats =
        fleet_database_->calculateFleetReliabilityStatistics(component_type);

    return (stats.total_fleet_hours_ms >= minimum_hours_ms);
}

bool ReliabilityComplianceValidator::validateFailureRate(
    const std::string& component_type,
    double maximum_rate_per_million_hours) const {

    if (!initialized_) {
        return false;
    }

    ReliabilityStatistics stats =
        fleet_database_->calculateFleetReliabilityStatistics(component_type);

    return (stats.observed_failure_rate <= maximum_rate_per_million_hours);
}

bool ReliabilityComplianceValidator::validateMTBF(
    const std::string& component_type,
    double minimum_mtbf_hours) const {

    if (!initialized_) {
        return false;
    }

    double mtbf = fleet_database_->predictFleetMTBF(component_type);
    return (mtbf >= minimum_mtbf_hours);
}

bool ReliabilityComplianceValidator::validateReliability(
    const std::string& component_type,
    double minimum_reliability,
    uint64_t mission_time_ms) const {

    if (!initialized_) {
        return false;
    }

    double predicted = fleet_database_->predictReliability(component_type, mission_time_ms);
    return (predicted >= minimum_reliability);
}

bool ReliabilityComplianceValidator::validateFailureRateTrend(
    const std::string& component_type) const {

    if (!initialized_) {
        return false;
    }

    return !fleet_database_->detectDegradingTrend(component_type);
}

// ARP4754A severity-based validation
bool ReliabilityComplianceValidator::validateCatastrophicFailureRate(
    double flight_hours,
    uint32_t catastrophic_failures) const {

    if (flight_hours <= 0) {
        return false;
    }

    double rate = static_cast<double>(catastrophic_failures) / flight_hours;
    return (rate < 1e-9);  // ARP4754A requirement
}

bool ReliabilityComplianceValidator::validateHazardousFailureRate(
    double flight_hours,
    uint32_t hazardous_failures) const {

    if (flight_hours <= 0) {
        return false;
    }

    double rate = static_cast<double>(hazardous_failures) / flight_hours;
    return (rate < 1e-7);  // ARP4754A requirement
}

bool ReliabilityComplianceValidator::validateMajorFailureRate(
    double flight_hours,
    uint32_t major_failures) const {

    if (flight_hours <= 0) {
        return false;
    }

    double rate = static_cast<double>(major_failures) / flight_hours;
    return (rate < 1e-5);  // ARP4754A requirement
}

// Statistical confidence assessment
double ReliabilityComplianceValidator::calculateStatisticalConfidence(
    uint32_t failures,
    uint64_t total_hours_ms) const {

    if (total_hours_ms == 0) {
        return 0.0;
    }

    // Simplified confidence calculation based on sample size
    // More failures and more hours = higher confidence
    double hours = millisecondsToHours(total_hours_ms);

    // Using rule of thumb: confidence increases with sqrt(n)
    double confidence = std::min(0.99, hours / 10000.0);

    // Reduce confidence if too few failures observed
    if (failures < 3) {
        confidence *= 0.5;
    }

    return confidence;
}

std::string ReliabilityComplianceValidator::assessConfidenceLevel(
    uint32_t failures,
    uint64_t total_hours_ms) const {

    double confidence = calculateStatisticalConfidence(failures, total_hours_ms);

    if (confidence >= 0.95) {
        return "HIGH_CONFIDENCE";
    } else if (confidence >= 0.80) {
        return "MODERATE_CONFIDENCE";
    } else if (confidence >= 0.60) {
        return "LOW_CONFIDENCE";
    } else {
        return "INSUFFICIENT_DATA";
    }
}

// Weibull analysis for wear-out detection
std::string ReliabilityComplianceValidator::assessWearOutPhase(
    double weibull_shape_parameter) const {

    if (weibull_shape_parameter < 1.0) {
        return "INFANT_MORTALITY";  // Decreasing failure rate (beta < 1)
    } else if (weibull_shape_parameter <= 2.0) {
        return "USEFUL_LIFE";       // Constant or slowly increasing (1 <= beta <= 2)
    } else {
        return "WEAR_OUT";          // Increasing failure rate (beta > 2)
    }
}

bool ReliabilityComplianceValidator::detectEarlyWearOut(
    const std::string& component_type) const {

    auto [beta, eta] = fleet_database_->fitFleetWeibullModel(component_type);

    if (beta <= 0) {
        return false;  // Insufficient data
    }

    // Wear-out phase detected if beta > 2.0
    return (beta > 2.0);
}

// Certification evidence generation
CertificationEvidencePackage ReliabilityComplianceValidator::generateEvidencePackage(
    const std::string& package_id) const {

    CertificationEvidencePackage package;
    package.package_id = package_id;
    package.generation_date = std::chrono::system_clock::now();

    // Collect all requirements
    for (const auto& req : requirements_) {
        package.requirements_list.push_back(req.requirement_id);
    }

    // Map requirements to evidence
    for (const auto& [req_id, evidence_list] : evidence_links_) {
        package.requirement_to_evidence_map[req_id] = evidence_list;
    }

    // Generate compliance statements
    SystemComplianceReport system_report = assessSystemCompliance();

    if (system_report.ready_for_type_certification) {
        package.compliance_statements.push_back(
            "System meets all DO-178C DAL A requirements for type certification"
        );
    }

    if (system_report.catastrophic_compliant) {
        package.compliance_statements.push_back(
            "Catastrophic failure rate <1e-9 per flight hour (ARP4754A)"
        );
    }

    if (system_report.hazardous_compliant) {
        package.compliance_statements.push_back(
            "Hazardous failure rate <1e-7 per flight hour (ARP4754A)"
        );
    }

    // Record any deviations
    if (!system_report.blocking_issues.empty()) {
        package.deviations = system_report.blocking_issues;
    }

    // Package completeness
    package.package_complete =
        system_report.ready_for_type_certification &&
        !package.requirements_list.empty() &&
        !package.compliance_statements.empty();

    return package;
}

StatusCode ReliabilityComplianceValidator::exportComplianceReport(
    const std::string& output_file_path) const {

    std::ofstream file(output_file_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    SystemComplianceReport report = assessSystemCompliance();

    file << "RELIABILITY COMPLIANCE VALIDATION REPORT\n";
    file << "========================================\n\n";
    file << "Report Date: "
         << std::chrono::system_clock::to_time_t(report.report_date) << "\n";
    file << "System: " << report.system_name << "\n\n";

    file << "OVERALL SYSTEM ASSESSMENT\n";
    file << "-------------------------\n";
    file << "Total System Hours: "
         << millisecondsToHours(report.total_system_operational_hours_ms) << " hrs\n";
    file << "Components Assessed: " << report.total_components_assessed << "\n";
    file << "Components Compliant: " << report.components_compliant << "\n";
    file << "Components Non-Compliant: " << report.components_non_compliant << "\n\n";

    file << "FAILURE RATE COMPLIANCE (ARP4754A)\n";
    file << "-----------------------------------\n";
    file << "Catastrophic Rate: " << report.catastrophic_failure_rate
         << " per FH (Limit: <1e-9) - "
         << (report.catastrophic_compliant ? "PASS" : "FAIL") << "\n";
    file << "Hazardous Rate: " << report.hazardous_failure_rate
         << " per FH (Limit: <1e-7) - "
         << (report.hazardous_compliant ? "PASS" : "FAIL") << "\n";
    file << "Major Rate: " << report.major_failure_rate
         << " per FH (Limit: <1e-5) - "
         << (report.major_compliant ? "PASS" : "FAIL") << "\n\n";

    file << "COMPONENT COMPLIANCE ASSESSMENTS\n";
    file << "--------------------------------\n";
    for (const auto& [type, assessment] : report.component_assessments) {
        file << "\nComponent Type: " << type << "\n";
        file << "  Assigned DAL: " << dalToString(assessment.assigned_dal) << "\n";
        file << "  Operational Hours: "
             << millisecondsToHours(assessment.accumulated_operational_hours_ms)
             << " hrs (Required: "
             << millisecondsToHours(assessment.minimum_required_hours_ms) << " hrs)\n";
        file << "  Failure Rate: " << assessment.observed_failure_rate_per_million_hours
             << " per million hrs (Limit: "
             << assessment.maximum_allowed_failure_rate_per_million_hours << ")\n";
        file << "  MTBF: " << assessment.observed_mtbf_hours << " hrs\n";
        file << "  Reliability: " << assessment.predicted_reliability_at_mission_time << "\n";
        file << "  Trend: " << assessment.trend_assessment << "\n";
        file << "  Overall: "
             << (assessment.all_requirements_met ? "COMPLIANT" : "NON-COMPLIANT") << "\n";

        if (!assessment.requirements_not_met.empty()) {
            file << "  Issues:\n";
            for (const auto& issue : assessment.requirements_not_met) {
                file << "    - " << issue << "\n";
            }
        }
    }

    file << "\nCERTIFICATION READINESS\n";
    file << "-----------------------\n";
    file << "Ready for Type Certification: "
         << (report.ready_for_type_certification ? "YES" : "NO") << "\n";
    file << "Ready for Production Approval: "
         << (report.ready_for_production_approval ? "YES" : "NO") << "\n";
    file << "Statistical Confidence: " << report.statistical_confidence_level << "\n";
    file << "Confidence Level: " << report.confidence_assessment << "\n";

    if (!report.blocking_issues.empty()) {
        file << "\nBLOCKING ISSUES:\n";
        for (const auto& issue : report.blocking_issues) {
            file << "  - " << issue << "\n";
        }
    }

    file.close();
    return StatusCode::SUCCESS;
}

StatusCode ReliabilityComplianceValidator::exportEvidencePackage(
    const std::string& output_directory,
    const std::string& package_id) const {

    CertificationEvidencePackage package = generateEvidencePackage(package_id);

    // Export package manifest
    std::string manifest_path = output_directory + "/evidence_package_manifest.txt";
    std::ofstream manifest(manifest_path);

    if (!manifest.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    manifest << "CERTIFICATION EVIDENCE PACKAGE\n";
    manifest << "==============================\n\n";
    manifest << "Package ID: " << package.package_id << "\n";
    manifest << "Generation Date: "
             << std::chrono::system_clock::to_time_t(package.generation_date) << "\n\n";

    manifest << "REQUIREMENTS:\n";
    for (const auto& req_id : package.requirements_list) {
        manifest << "  - " << req_id << "\n";
    }

    manifest << "\nCOMPLIANCE STATEMENTS:\n";
    for (const auto& statement : package.compliance_statements) {
        manifest << "  - " << statement << "\n";
    }

    if (!package.deviations.empty()) {
        manifest << "\nDEVIATIONS:\n";
        for (const auto& deviation : package.deviations) {
            manifest << "  - " << deviation << "\n";
        }
    }

    manifest << "\nPackage Complete: " << (package.package_complete ? "YES" : "NO") << "\n";

    manifest.close();

    // Export compliance report
    exportComplianceReport(output_directory + "/compliance_report.txt");

    return StatusCode::SUCCESS;
}

// Certification readiness assessment
bool ReliabilityComplianceValidator::isReadyForTypeCertification() const {
    SystemComplianceReport report = assessSystemCompliance();
    return report.ready_for_type_certification;
}

bool ReliabilityComplianceValidator::isReadyForProductionApproval() const {
    SystemComplianceReport report = assessSystemCompliance();
    return report.ready_for_production_approval;
}

std::vector<std::string> ReliabilityComplianceValidator::getBlockingIssues() const {
    SystemComplianceReport report = assessSystemCompliance();
    return report.blocking_issues;
}

// Gap analysis
std::vector<std::string> ReliabilityComplianceValidator::identifyComplianceGaps() const {
    std::vector<std::string> gaps;

    SystemComplianceReport report = assessSystemCompliance();

    for (const auto& [type, assessment] : report.component_assessments) {
        if (!assessment.all_requirements_met) {
            for (const auto& issue : assessment.requirements_not_met) {
                gaps.push_back(type + ": " + issue);
            }
        }
    }

    return gaps;
}

std::map<std::string, uint64_t> ReliabilityComplianceValidator::calculateRequiredAdditionalHours() const {
    std::map<std::string, uint64_t> additional_hours;

    for (const auto& [type, dal] : component_dal_assignments_) {
        ComponentComplianceAssessment assessment = assessComponentCompliance(type);

        if (!assessment.sufficient_operational_hours) {
            uint64_t required = assessment.minimum_required_hours_ms;
            uint64_t accumulated = assessment.accumulated_operational_hours_ms;

            if (required > accumulated) {
                additional_hours[type] = required - accumulated;
            }
        }
    }

    return additional_hours;
}

// Traceability
std::map<std::string, std::vector<std::string>> ReliabilityComplianceValidator::getRequirementTraceability() const {
    return evidence_links_;
}

StatusCode ReliabilityComplianceValidator::linkEvidenceToRequirement(
    const std::string& requirement_id,
    const std::string& evidence_reference) {

    evidence_links_[requirement_id].push_back(evidence_reference);
    return StatusCode::SUCCESS;
}

// Periodic compliance monitoring
StatusCode ReliabilityComplianceValidator::runPeriodicComplianceCheck() {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    SystemComplianceReport report = assessSystemCompliance();

    // Check for non-compliance
    if (!report.ready_for_type_certification) {
        if (compliance_alert_callback_.has_value()) {
            std::string alert = "COMPLIANCE ALERT: System not ready for certification. " +
                              std::to_string(report.blocking_issues.size()) + " blocking issues.";
            compliance_alert_callback_.value()(alert);
        }
    }

    return StatusCode::SUCCESS;
}

void ReliabilityComplianceValidator::setComplianceAlertCallback(
    std::function<void(const std::string&)> callback) {
    compliance_alert_callback_ = callback;
}

// Private helper methods
double ReliabilityComplianceValidator::getMaxFailureRateForDAL(
    DevelopmentAssuranceLevel dal) const {

    switch (dal) {
        case DevelopmentAssuranceLevel::DAL_A:
            return 1.0;      // 1 failure per million hours (catastrophic)
        case DevelopmentAssuranceLevel::DAL_B:
            return 100.0;    // 100 failures per million hours (hazardous)
        case DevelopmentAssuranceLevel::DAL_C:
            return 10000.0;  // 10,000 failures per million hours (major)
        case DevelopmentAssuranceLevel::DAL_D:
            return 1000000.0;
        default:
            return 1.0;
    }
}

uint64_t ReliabilityComplianceValidator::getMinimumHoursForDAL(
    DevelopmentAssuranceLevel dal) const {

    switch (dal) {
        case DevelopmentAssuranceLevel::DAL_A:
            return hoursToMilliseconds(10000.0);  // 10,000 hours for DAL A
        case DevelopmentAssuranceLevel::DAL_B:
            return hoursToMilliseconds(5000.0);   // 5,000 hours for DAL B
        case DevelopmentAssuranceLevel::DAL_C:
            return hoursToMilliseconds(2000.0);   // 2,000 hours for DAL C
        case DevelopmentAssuranceLevel::DAL_D:
            return hoursToMilliseconds(1000.0);
        default:
            return hoursToMilliseconds(10000.0);
    }
}

double ReliabilityComplianceValidator::getMinimumMTBFForDAL(
    DevelopmentAssuranceLevel dal) const {

    switch (dal) {
        case DevelopmentAssuranceLevel::DAL_A:
            return 1000000.0;  // 1 million hours MTBF
        case DevelopmentAssuranceLevel::DAL_B:
            return 10000.0;
        case DevelopmentAssuranceLevel::DAL_C:
            return 1000.0;
        default:
            return 1000000.0;
    }
}

double ReliabilityComplianceValidator::getMinimumReliabilityForDAL(
    DevelopmentAssuranceLevel dal) const {

    switch (dal) {
        case DevelopmentAssuranceLevel::DAL_A:
            return 0.99999;  // 99.999% reliability
        case DevelopmentAssuranceLevel::DAL_B:
            return 0.9999;   // 99.99% reliability
        case DevelopmentAssuranceLevel::DAL_C:
            return 0.999;    // 99.9% reliability
        default:
            return 0.99999;
    }
}

std::string ReliabilityComplianceValidator::dalToString(
    DevelopmentAssuranceLevel dal) const {

    return developmentAssuranceLevelToString(dal);
}

std::string ReliabilityComplianceValidator::standardToString(
    CertificationStandard standard) const {

    return certificationStandardToString(standard);
}

bool ReliabilityComplianceValidator::validateAgainstDAL(
    const std::string& component_type,
    DevelopmentAssuranceLevel dal) const {

    ComponentComplianceAssessment assessment = assessComponentCompliance(component_type);
    return assessment.all_requirements_met;
}

RequirementValidationResult ReliabilityComplianceValidator::createValidationResult(
    const std::string& requirement_id,
    bool passed,
    const std::string& message,
    double measured,
    double required) const {

    RequirementValidationResult result;
    result.requirement_id = requirement_id;
    result.passed = passed;
    result.status_message = message;

    if (measured > 0 || required > 0) {
        result.measured_value = measured;
        result.required_value = required;

        if (required > 0) {
            result.margin = measured / required;
        }
    }

    return result;
}

// Utility functions
std::string certificationStandardToString(CertificationStandard standard) {
    switch (standard) {
        case CertificationStandard::DO_178C: return "DO-178C";
        case CertificationStandard::ARP4754A: return "ARP4754A";
        case CertificationStandard::DO_160G: return "DO-160G";
        case CertificationStandard::DO_254: return "DO-254";
        case CertificationStandard::AC_25_1309_1A: return "AC 25.1309-1A";
        case CertificationStandard::EASA_CS_25: return "EASA CS-25";
        case CertificationStandard::FAA_PART_25: return "FAA Part 25";
        default: return "UNKNOWN";
    }
}

std::string developmentAssuranceLevelToString(DevelopmentAssuranceLevel dal) {
    switch (dal) {
        case DevelopmentAssuranceLevel::DAL_A: return "DAL A";
        case DevelopmentAssuranceLevel::DAL_B: return "DAL B";
        case DevelopmentAssuranceLevel::DAL_C: return "DAL C";
        case DevelopmentAssuranceLevel::DAL_D: return "DAL D";
        case DevelopmentAssuranceLevel::DAL_E: return "DAL E";
        default: return "UNKNOWN";
    }
}

}  // namespace ap
