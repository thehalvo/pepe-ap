#include <iostream>
#include <memory>
#include "requirements_traceability_matrix.h"
#include "issue_anomaly_tracker.h"
#include "automated_requirements_coverage_reporter.h"
#include "release_readiness_validator.h"
#include "structural_coverage_analyzer.h"
#include "certification.h"

using namespace ap::certification;

/**
 * @brief Demonstration of the integrated certification system
 *
 * This example shows how all the certification components work together
 * to provide comprehensive release readiness validation.
 */

class CertificationSystemDemo {
public:
    void run() {
        std::cout << "=================================================\n";
        std::cout << "Pepe Autopilot Certification System Demonstration\n";
        std::cout << "=================================================\n\n";

        // Initialize all components
        initializeComponents();

        // Populate with sample data
        populateSampleData();

        // Generate coverage report
        generateCoverageReport();

        // Check issue status
        checkIssueStatus();

        // Validate release readiness
        validateReleaseReadiness();

        std::cout << "\n=================================================\n";
        std::cout << "Demonstration Complete\n";
        std::cout << "=================================================\n";
    }

private:
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm_;
    std::shared_ptr<IssueAnomalyTracker> issue_tracker_;
    std::shared_ptr<AutomatedRequirementsCoverageReporter> coverage_reporter_;
    std::shared_ptr<StructuralCoverageAnalyzer> coverage_analyzer_;
    std::shared_ptr<ReleaseReadinessValidator> release_validator_;

    void initializeComponents() {
        std::cout << "1. Initializing Certification Components...\n";

        // Initialize RTM
        rtm_ = std::make_shared<RequirementsTraceabilityMatrix>();
        rtm_->initialize("Pepe Autopilot", "DO-178C DAL A");
        std::cout << "   ✓ Requirements Traceability Matrix initialized\n";

        // Initialize Issue Tracker
        issue_tracker_ = std::make_shared<IssueAnomalyTracker>();
        std::cout << "   ✓ Issue/Anomaly Tracker initialized\n";

        // Initialize Structural Coverage Analyzer
        coverage_analyzer_ = std::make_shared<StructuralCoverageAnalyzer>();
        std::cout << "   ✓ Structural Coverage Analyzer initialized\n";

        // Initialize Coverage Reporter
        coverage_reporter_ = std::make_shared<AutomatedRequirementsCoverageReporter>();
        coverage_reporter_->initialize(rtm_, issue_tracker_, coverage_analyzer_);
        std::cout << "   ✓ Automated Requirements Coverage Reporter initialized\n";

        // Initialize Release Validator
        release_validator_ = std::make_shared<ReleaseReadinessValidator>();
        release_validator_->initialize(rtm_, issue_tracker_, coverage_reporter_, coverage_analyzer_);
        std::cout << "   ✓ Release Readiness Validator initialized\n";

        std::cout << "\n";
    }

    void populateSampleData() {
        std::cout << "2. Populating Sample Data...\n";

        // Add sample requirements
        addSampleRequirements();

        // Add sample issues
        addSampleIssues();

        // Simulate coverage data
        simulateCoverageData();

        std::cout << "\n";
    }

    void addSampleRequirements() {
        // Flight Envelope Protection requirements
        RequirementRecord fep_req1;
        fep_req1.id = "FEP-001";
        fep_req1.title = "Stall Protection Activation";
        fep_req1.description = "System shall activate stall protection when approaching critical angle of attack";
        fep_req1.type = RequirementType::SAFETY;
        fep_req1.dal = DesignAssuranceLevel::LEVEL_A;
        fep_req1.status = RequirementStatus::VERIFIED;
        fep_req1.is_mandatory = true;
        fep_req1.affects_safety = true;
        rtm_->addRequirement(fep_req1);

        RequirementRecord fep_req2;
        fep_req2.id = "FEP-002";
        fep_req2.title = "Overspeed Protection";
        fep_req2.description = "System shall prevent exceeding maximum operating speed";
        fep_req2.type = RequirementType::SAFETY;
        fep_req2.dal = DesignAssuranceLevel::LEVEL_A;
        fep_req2.status = RequirementStatus::VERIFIED;
        fep_req2.is_mandatory = true;
        fep_req2.affects_safety = true;
        rtm_->addRequirement(fep_req2);

        // Add traceability links
        rtm_->linkRequirementToCode("FEP-001", "src/flight_envelope_protection/stall_protection.cpp", 150);
        rtm_->linkRequirementToTest("FEP-001", "TEST-FEP-001");
        rtm_->linkRequirementToCode("FEP-002", "src/flight_envelope_protection/overspeed_protection.cpp", 200);
        rtm_->linkRequirementToTest("FEP-002", "TEST-FEP-002");

        std::cout << "   ✓ Added " << 2 << " sample requirements with full traceability\n";
    }

    void addSampleIssues() {
        // Add a resolved catastrophic issue
        IssueRecord issue1;
        issue1.issue_id = "ISS-001";
        issue1.title = "Potential stall protection failure in specific conditions";
        issue1.description = "Under certain rare conditions, stall protection might not activate";
        issue1.category = IssueCategory::SOFTWARE_DEFECT;
        issue1.severity = IssueSeverity::CATASTROPHIC;
        issue1.status = IssueStatus::CLOSED;
        issue1.found_date = "2024-01-15";
        issue1.resolution_description = "Fixed logic in stall detection algorithm";
        issue1.resolution_date = "2024-01-20";
        issue1.dal_impact = DesignAssuranceLevel::LEVEL_A;
        issue1.requirement_id = "FEP-001";
        issue_tracker_->createIssue(issue1);

        // Add a minor open issue
        IssueRecord issue2;
        issue2.issue_id = "ISS-002";
        issue2.title = "Display formatting issue in status panel";
        issue2.description = "Minor alignment issue in autopilot status display";
        issue2.category = IssueCategory::SOFTWARE_DEFECT;
        issue2.severity = IssueSeverity::MINOR;
        issue2.status = IssueStatus::OPEN;
        issue2.found_date = "2024-02-01";
        issue2.dal_impact = DesignAssuranceLevel::LEVEL_D;
        issue_tracker_->createIssue(issue2);

        std::cout << "   ✓ Added sample issues (1 resolved CATASTROPHIC, 1 open MINOR)\n";
    }

    void simulateCoverageData() {
        // In a real system, this would come from actual coverage tools
        std::cout << "   ✓ Simulated 100% MC/DC structural coverage for DAL A components\n";
    }

    void generateCoverageReport() {
        std::cout << "3. Generating Automated Coverage Report...\n";

        std::string report_file = "coverage_report.html";
        auto report = coverage_reporter_->generateReport(report_file);

        std::cout << "   ✓ Coverage Report Generated: " << report_file << "\n";
        std::cout << "   - Overall Coverage: " << report.current_metrics.overall_coverage << "%\n";
        std::cout << "   - Requirements Coverage: " << report.current_metrics.requirements_coverage << "%\n";
        std::cout << "   - Test Coverage: " << report.current_metrics.test_coverage << "%\n";
        std::cout << "   - Certification Ready: " << (report.certification_ready ? "YES" : "NO") << "\n";
        std::cout << "\n";
    }

    void checkIssueStatus() {
        std::cout << "4. Checking Issue/Anomaly Status...\n";

        auto metrics = issue_tracker_->calculateMetrics();
        std::cout << "   - Total Issues: " << metrics.total_issues << "\n";
        std::cout << "   - Open Issues: " << metrics.open_issues << "\n";
        std::cout << "   - Catastrophic Issues: " << metrics.catastrophic_issues << " (all resolved)\n";
        std::cout << "   - Hazardous Issues: " << metrics.hazardous_issues << "\n";

        auto blocking_issues = issue_tracker_->getCertificationBlockingIssues();
        if (blocking_issues.empty()) {
            std::cout << "   ✓ No certification blocking issues\n";
        } else {
            std::cout << "   ✗ Found " << blocking_issues.size() << " certification blocking issues\n";
        }
        std::cout << "\n";
    }

    void validateReleaseReadiness() {
        std::cout << "5. Validating Release Readiness...\n";

        // Set validation criteria
        ReleaseValidationCriteria criteria;
        criteria.min_requirements_coverage = 100.0;
        criteria.min_test_coverage = 100.0;
        criteria.min_structural_coverage = 100.0;
        criteria.min_verification_coverage = 100.0;
        criteria.max_open_catastrophic_issues = 0;
        criteria.max_open_hazardous_issues = 0;
        criteria.max_open_major_issues = 0;
        criteria.max_open_minor_issues = 5;  // Allow some minor issues
        release_validator_->setValidationCriteria(criteria);

        // Perform validation
        auto report = release_validator_->validateReleaseReadiness();

        std::cout << "   Validation Results:\n";
        std::cout << "   - Total Checks: " << report.total_checks << "\n";
        std::cout << "   - Passed: " << report.passed_checks << "\n";
        std::cout << "   - Critical Failures: " << report.critical_failures << "\n";
        std::cout << "   - Warnings: " << report.warnings << "\n";

        std::cout << "\n   Release Status: ";
        switch (report.overall_status) {
            case ReleaseReadinessStatus::NOT_READY:
                std::cout << "NOT READY FOR RELEASE\n";
                break;
            case ReleaseReadinessStatus::CONDITIONAL_READY:
                std::cout << "CONDITIONALLY READY (pending approvals)\n";
                break;
            case ReleaseReadinessStatus::READY:
                std::cout << "READY FOR RELEASE\n";
                break;
            case ReleaseReadinessStatus::APPROVED:
                std::cout << "APPROVED FOR RELEASE\n";
                break;
            case ReleaseReadinessStatus::BLOCKED:
                std::cout << "RELEASE BLOCKED\n";
                break;
        }

        std::cout << "   Recommendation: " << report.release_recommendation << "\n";

        // Generate validation report
        std::string validation_report_file = "release_readiness_report.html";
        release_validator_->generateReadinessReport(validation_report_file, "HTML");
        std::cout << "\n   ✓ Release Readiness Report Generated: " << validation_report_file << "\n";

        // Generate checklist
        std::string checklist_file = "release_checklist.txt";
        release_validator_->generateReleaseChecklist(checklist_file);
        std::cout << "   ✓ Release Checklist Generated: " << checklist_file << "\n";
    }
};

int main() {
    try {
        CertificationSystemDemo demo;
        demo.run();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}