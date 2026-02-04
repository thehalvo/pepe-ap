#include <gtest/gtest.h>
#include "issue_anomaly_log_generator.h"
#include "issue_anomaly_tracker.h"
#include <fstream>
#include <filesystem>
#include <regex>

using namespace ap;
using namespace ap::certification;

/**
 * @brief Test fixture for Issue and Anomaly Log Generator
 *
 * Tests CR-DEL-04 compliance: Issue and Anomaly Log shall be produced
 * with no open catastrophic or hazardous defects at release.
 */
class IssueAnomalyLogGeneratorTest : public ::testing::Test {
protected:
    std::unique_ptr<IssueAndAnomalyLogGenerator> generator_;
    std::shared_ptr<IssueAnomalyTracker> tracker_;

    void SetUp() override {
        generator_ = std::make_unique<IssueAndAnomalyLogGenerator>();
        tracker_ = std::make_shared<IssueAnomalyTracker>();

        IssueLogGeneratorConfig config;
        config.project_name = "Autopilot System";
        config.project_version = "1.0.0";
        config.system_name = "Flight Control Computer";
        config.dal_level = DesignAssuranceLevel::A;
        config.certification_authority = "FAA";
        config.applicant_organization = "Aerospace Company";
        config.document_number = "IAL-AP-001";
        config.revision = "A";
        config.output_directory = "/tmp/test_ial";
        config.include_closed_issues = true;
        config.include_rejected_issues = false;
        config.include_root_cause_analysis = true;
        config.include_verification_records = true;
        config.include_trend_analysis = true;
        config.include_executive_summary = true;

        generator_->initialize(config);
        generator_->integrateIssueTracker(tracker_);
        generator_->setSignatory("Test Engineer", "DER", "Test Organization");
    }

    void TearDown() override {
        // Clean up test files
        std::filesystem::remove_all("/tmp/test_ial");
        std::filesystem::remove("test_issue_log.html");
        std::filesystem::remove("test_issue_log.xml");
        std::filesystem::remove("test_issue_log.json");
        std::filesystem::remove("test_issue_log.csv");
        std::filesystem::remove("test_executive_summary.html");
        std::filesystem::remove("test_root_cause.html");
        std::filesystem::remove("test_trends.html");
    }

    // Helper to create test issues
    IssueRecord createTestIssue(const std::string& id,
                                const std::string& title,
                                IssueSeverity severity,
                                IssueStatus status,
                                const std::string& component) {
        IssueRecord issue;
        issue.issue_id = id;
        issue.title = title;
        issue.description = "Test issue description for " + id;
        issue.severity = severity;
        issue.status = status;
        issue.category = IssueCategory::SOFTWARE_DEFECT;
        issue.component = component;
        issue.dal_impact = DesignAssuranceLevel::A;
        issue.found_date = "2025-01-15";
        issue.found_by = "Test Engineer";
        issue.requires_regression_testing = true;
        return issue;
    }
};

/**
 * @brief Test initialization with valid configuration
 */
TEST_F(IssueAnomalyLogGeneratorTest, InitializationWithValidConfig) {
    auto config = generator_->getConfig();
    EXPECT_EQ(config.project_name, "Autopilot System");
    EXPECT_EQ(config.system_name, "Flight Control Computer");
    EXPECT_EQ(config.dal_level, DesignAssuranceLevel::A);
    EXPECT_EQ(config.certification_authority, "FAA");
}

/**
 * @brief Test initialization with invalid configuration fails
 */
TEST_F(IssueAnomalyLogGeneratorTest, InitializationWithInvalidConfigFails) {
    auto new_generator = std::make_unique<IssueAndAnomalyLogGenerator>();

    IssueLogGeneratorConfig invalid_config;
    // Missing required fields
    invalid_config.project_name = "";
    invalid_config.system_name = "";

    EXPECT_EQ(new_generator->initialize(invalid_config), StatusCode::ERROR_INVALID_PARAMETER);
}

/**
 * @brief Test CR-DEL-04: Compliance with no issues
 *
 * Verifies that an empty issue log is compliant per CR-DEL-04.
 */
TEST_F(IssueAnomalyLogGeneratorTest, CRDEL04_EmptyLogIsCompliant) {
    auto compliance = generator_->assessCompliance();

    EXPECT_EQ(compliance.status, CertificationComplianceStatus::COMPLIANT);
    EXPECT_TRUE(compliance.certification_ready);
    EXPECT_TRUE(compliance.open_catastrophic_issues.empty());
    EXPECT_TRUE(compliance.open_hazardous_issues.empty());
    EXPECT_TRUE(generator_->validateCertificationReadiness());
}

/**
 * @brief Test CR-DEL-04: Non-compliance with open catastrophic issue
 *
 * Verifies that open catastrophic issues block certification per CR-DEL-04.
 */
TEST_F(IssueAnomalyLogGeneratorTest, CRDEL04_OpenCatastrophicBlocksCertification) {
    // Create open catastrophic issue
    IssueRecord catastrophic = createTestIssue(
        "ISS-CAT-001",
        "Loss of flight control authority",
        IssueSeverity::CATASTROPHIC,
        IssueStatus::OPEN,
        "FCC"
    );
    tracker_->createIssue(catastrophic);

    auto compliance = generator_->assessCompliance();

    EXPECT_EQ(compliance.status, CertificationComplianceStatus::NON_COMPLIANT);
    EXPECT_FALSE(compliance.certification_ready);
    EXPECT_EQ(compliance.open_catastrophic_issues.size(), 1);
    EXPECT_FALSE(generator_->validateCertificationReadiness());

    auto blocking = generator_->getCertificationBlockingIssues();
    EXPECT_FALSE(blocking.empty());
}

/**
 * @brief Test CR-DEL-04: Non-compliance with open hazardous issue
 *
 * Verifies that open hazardous issues block certification per CR-DEL-04.
 */
TEST_F(IssueAnomalyLogGeneratorTest, CRDEL04_OpenHazardousBlocksCertification) {
    // Create open hazardous issue
    IssueRecord hazardous = createTestIssue(
        "ISS-HAZ-001",
        "Reduced autopilot authority during approach",
        IssueSeverity::HAZARDOUS,
        IssueStatus::IN_PROGRESS,
        "AFDS"
    );
    tracker_->createIssue(hazardous);

    auto compliance = generator_->assessCompliance();

    EXPECT_EQ(compliance.status, CertificationComplianceStatus::NON_COMPLIANT);
    EXPECT_FALSE(compliance.certification_ready);
    EXPECT_EQ(compliance.open_hazardous_issues.size(), 1);
    EXPECT_FALSE(generator_->validateCertificationReadiness());
}

/**
 * @brief Test CR-DEL-04: Compliance with closed critical issues
 *
 * Verifies that closed catastrophic/hazardous issues allow certification.
 */
TEST_F(IssueAnomalyLogGeneratorTest, CRDEL04_ClosedCriticalIssuesAllowCertification) {
    // Create closed catastrophic issue
    IssueRecord catastrophic = createTestIssue(
        "ISS-CAT-001",
        "Loss of flight control authority",
        IssueSeverity::CATASTROPHIC,
        IssueStatus::CLOSED,
        "FCC"
    );
    catastrophic.actual_resolution_date = "2025-01-20";
    catastrophic.resolution_description = "Fixed control law algorithm";
    catastrophic.verification_evidence = "HIL Test TC-001";
    tracker_->createIssue(catastrophic);

    // Create closed hazardous issue
    IssueRecord hazardous = createTestIssue(
        "ISS-HAZ-001",
        "Autopilot mode confusion",
        IssueSeverity::HAZARDOUS,
        IssueStatus::CLOSED,
        "AFDS"
    );
    hazardous.actual_resolution_date = "2025-01-22";
    tracker_->createIssue(hazardous);

    auto compliance = generator_->assessCompliance();

    EXPECT_EQ(compliance.status, CertificationComplianceStatus::COMPLIANT);
    EXPECT_TRUE(compliance.certification_ready);
    EXPECT_TRUE(compliance.open_catastrophic_issues.empty());
    EXPECT_TRUE(compliance.open_hazardous_issues.empty());
    EXPECT_TRUE(generator_->validateCertificationReadiness());
}

/**
 * @brief Test CR-DEL-04: Open major issues generate warning but allow certification
 */
TEST_F(IssueAnomalyLogGeneratorTest, CRDEL04_OpenMajorIssuesGenerateWarning) {
    // Create open major issue
    IssueRecord major = createTestIssue(
        "ISS-MAJ-001",
        "Performance degradation in turbulence",
        IssueSeverity::MAJOR,
        IssueStatus::OPEN,
        "FCC"
    );
    tracker_->createIssue(major);

    auto compliance = generator_->assessCompliance();

    // Major issues are warnings, not blockers
    EXPECT_TRUE(compliance.certification_ready);
    EXPECT_FALSE(compliance.open_major_issues.empty());
}

/**
 * @brief Test statistics calculation
 */
TEST_F(IssueAnomalyLogGeneratorTest, StatisticsCalculation) {
    // Create various issues
    tracker_->createIssue(createTestIssue("ISS-001", "Issue 1",
        IssueSeverity::CATASTROPHIC, IssueStatus::CLOSED, "FCC"));
    tracker_->createIssue(createTestIssue("ISS-002", "Issue 2",
        IssueSeverity::HAZARDOUS, IssueStatus::CLOSED, "FCC"));
    tracker_->createIssue(createTestIssue("ISS-003", "Issue 3",
        IssueSeverity::MAJOR, IssueStatus::OPEN, "AFDS"));
    tracker_->createIssue(createTestIssue("ISS-004", "Issue 4",
        IssueSeverity::MINOR, IssueStatus::CLOSED, "FEP"));
    tracker_->createIssue(createTestIssue("ISS-005", "Issue 5",
        IssueSeverity::NO_EFFECT, IssueStatus::CLOSED, "SIF"));

    auto stats = generator_->calculateStatistics();

    EXPECT_EQ(stats.total_issues_discovered, 5);
    EXPECT_EQ(stats.total_issues_closed, 4);
    EXPECT_EQ(stats.total_issues_open, 1);
    EXPECT_EQ(stats.catastrophic_total, 1);
    EXPECT_EQ(stats.catastrophic_closed, 1);
    EXPECT_EQ(stats.catastrophic_open, 0);
    EXPECT_EQ(stats.hazardous_total, 1);
    EXPECT_EQ(stats.major_total, 1);
    EXPECT_EQ(stats.major_open, 1);
    EXPECT_EQ(stats.minor_total, 1);
    EXPECT_EQ(stats.no_effect_total, 1);

    // Check component breakdown
    EXPECT_EQ(stats.issues_by_component["FCC"], 2);
    EXPECT_EQ(stats.issues_by_component["AFDS"], 1);
}

/**
 * @brief Test root cause analysis management
 */
TEST_F(IssueAnomalyLogGeneratorTest, RootCauseAnalysisManagement) {
    IssueRecord issue = createTestIssue("ISS-RCA-001", "Timing violation",
        IssueSeverity::MAJOR, IssueStatus::CLOSED, "FCC");
    tracker_->createIssue(issue);

    auto rca = IssueLogEntryFactory::createRootCauseAnalysis(
        "ISS-RCA-001",
        RootCauseCategory::TIMING_ERROR,
        "Control loop exceeded 20ms due to unoptimized matrix multiplication",
        "Analysis Engineer"
    );
    rca.corrective_action = "Optimized control law algorithm";
    rca.preventive_action = "Added timing budget checks to CI pipeline";
    rca.recurrence_prevention_verified = true;

    EXPECT_EQ(generator_->addRootCauseAnalysis(rca), StatusCode::SUCCESS);

    auto retrieved = generator_->getRootCauseAnalysis("ISS-RCA-001");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->category, RootCauseCategory::TIMING_ERROR);
    EXPECT_EQ(retrieved->analyst_name, "Analysis Engineer");
    EXPECT_TRUE(retrieved->recurrence_prevention_verified);
}

/**
 * @brief Test resolution verification management
 */
TEST_F(IssueAnomalyLogGeneratorTest, ResolutionVerificationManagement) {
    IssueRecord issue = createTestIssue("ISS-VER-001", "Sensor fusion error",
        IssueSeverity::HAZARDOUS, IssueStatus::RESOLVED, "SIF");
    tracker_->createIssue(issue);

    auto verification = IssueLogEntryFactory::createVerificationRecord(
        "ISS-VER-001",
        "HIL Testing",
        "Test Engineer",
        true
    );
    verification.test_case_ids = {"TC-SIF-001", "TC-SIF-002"};
    verification.regression_test_status = "Pass";
    verification.evidence_files = {"test_report_sif_001.pdf"};

    EXPECT_EQ(generator_->addResolutionVerification(verification), StatusCode::SUCCESS);

    auto retrieved = generator_->getVerificationRecord("ISS-VER-001");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_TRUE(retrieved->verification_passed);
    EXPECT_EQ(retrieved->verification_method, "HIL Testing");
    EXPECT_EQ(retrieved->test_case_ids.size(), 2);
}

/**
 * @brief Test waiver registration
 */
TEST_F(IssueAnomalyLogGeneratorTest, WaiverRegistration) {
    IssueRecord issue = createTestIssue("ISS-WAV-001", "Minor display anomaly",
        IssueSeverity::MINOR, IssueStatus::DEFERRED, "Display");
    tracker_->createIssue(issue);

    auto waiver = IssueLogEntryFactory::createWaiver(
        "ISS-WAV-001",
        "Display anomaly has no safety impact and will be fixed in next release",
        "Chief Engineer"
    );
    waiver.safety_impact_assessment = "No safety impact - cosmetic issue only";
    waiver.operational_restriction = "None required";

    EXPECT_EQ(generator_->registerWaiver(waiver), StatusCode::SUCCESS);
}

/**
 * @brief Test HTML log generation
 */
TEST_F(IssueAnomalyLogGeneratorTest, HTMLLogGeneration) {
    // Create test data
    tracker_->createIssue(createTestIssue("ISS-001", "Test Issue 1",
        IssueSeverity::MAJOR, IssueStatus::CLOSED, "FCC"));
    tracker_->createIssue(createTestIssue("ISS-002", "Test Issue 2",
        IssueSeverity::MINOR, IssueStatus::OPEN, "AFDS"));

    StatusCode status = generator_->generateIssueLog(
        IssueLogExportFormat::HTML, "test_issue_log.html");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    // Verify file exists and contains expected content
    std::ifstream file("test_issue_log.html");
    ASSERT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("Issue and Anomaly Log") != std::string::npos);
    EXPECT_TRUE(content.find("Autopilot System") != std::string::npos);
    EXPECT_TRUE(content.find("CR-DEL-04") != std::string::npos);
    EXPECT_TRUE(content.find("ISS-001") != std::string::npos);
    EXPECT_TRUE(content.find("ISS-002") != std::string::npos);
}

/**
 * @brief Test XML log generation
 */
TEST_F(IssueAnomalyLogGeneratorTest, XMLLogGeneration) {
    tracker_->createIssue(createTestIssue("ISS-001", "Test Issue",
        IssueSeverity::MAJOR, IssueStatus::CLOSED, "FCC"));

    StatusCode status = generator_->generateIssueLog(
        IssueLogExportFormat::XML, "test_issue_log.xml");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    std::ifstream file("test_issue_log.xml");
    ASSERT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("<?xml version=\"1.0\"") != std::string::npos);
    EXPECT_TRUE(content.find("<IssueAndAnomalyLog") != std::string::npos);
    EXPECT_TRUE(content.find("<ComplianceStatus>") != std::string::npos);
    EXPECT_TRUE(content.find("<Statistics>") != std::string::npos);
    EXPECT_TRUE(content.find("<Issues>") != std::string::npos);
}

/**
 * @brief Test JSON log generation
 */
TEST_F(IssueAnomalyLogGeneratorTest, JSONLogGeneration) {
    tracker_->createIssue(createTestIssue("ISS-001", "Test Issue",
        IssueSeverity::MAJOR, IssueStatus::CLOSED, "FCC"));

    StatusCode status = generator_->generateIssueLog(
        IssueLogExportFormat::JSON, "test_issue_log.json");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    std::ifstream file("test_issue_log.json");
    ASSERT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("\"documentInfo\"") != std::string::npos);
    EXPECT_TRUE(content.find("\"complianceStatus\"") != std::string::npos);
    EXPECT_TRUE(content.find("\"statistics\"") != std::string::npos);
    EXPECT_TRUE(content.find("\"issues\"") != std::string::npos);
}

/**
 * @brief Test CSV export
 */
TEST_F(IssueAnomalyLogGeneratorTest, CSVExport) {
    tracker_->createIssue(createTestIssue("ISS-001", "Test Issue",
        IssueSeverity::MAJOR, IssueStatus::CLOSED, "FCC"));

    StatusCode status = generator_->exportToCSV("test_issue_log.csv");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    std::ifstream file("test_issue_log.csv");
    ASSERT_TRUE(file.good());

    std::string header;
    std::getline(file, header);
    file.close();

    EXPECT_TRUE(header.find("Issue ID") != std::string::npos);
    EXPECT_TRUE(header.find("Severity") != std::string::npos);
    EXPECT_TRUE(header.find("Status") != std::string::npos);
}

/**
 * @brief Test executive summary generation
 */
TEST_F(IssueAnomalyLogGeneratorTest, ExecutiveSummaryGeneration) {
    tracker_->createIssue(createTestIssue("ISS-001", "Test Issue",
        IssueSeverity::MAJOR, IssueStatus::CLOSED, "FCC"));

    StatusCode status = generator_->generateExecutiveSummary("test_executive_summary.html");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    std::ifstream file("test_executive_summary.html");
    ASSERT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("Executive Summary") != std::string::npos);
    EXPECT_TRUE(content.find("Key Metrics") != std::string::npos);
}

/**
 * @brief Test root cause report generation
 */
TEST_F(IssueAnomalyLogGeneratorTest, RootCauseReportGeneration) {
    IssueRecord issue = createTestIssue("ISS-001", "Test Issue",
        IssueSeverity::MAJOR, IssueStatus::CLOSED, "FCC");
    tracker_->createIssue(issue);

    auto rca = IssueLogEntryFactory::createRootCauseAnalysis(
        "ISS-001",
        RootCauseCategory::IMPLEMENTATION_ERROR,
        "Off-by-one error in control loop",
        "Analyst"
    );
    generator_->addRootCauseAnalysis(rca);

    StatusCode status = generator_->generateRootCauseReport("test_root_cause.html");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    std::ifstream file("test_root_cause.html");
    ASSERT_TRUE(file.good());
    file.close();
}

/**
 * @brief Test trend report generation
 */
TEST_F(IssueAnomalyLogGeneratorTest, TrendReportGeneration) {
    tracker_->createIssue(createTestIssue("ISS-001", "Test Issue",
        IssueSeverity::MAJOR, IssueStatus::CLOSED, "FCC"));

    StatusCode status = generator_->generateTrendReport("test_trends.html");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    std::ifstream file("test_trends.html");
    ASSERT_TRUE(file.good());
    file.close();
}

/**
 * @brief Test certification evidence package generation
 */
TEST_F(IssueAnomalyLogGeneratorTest, CertificationEvidencePackageGeneration) {
    // Create comprehensive test data
    tracker_->createIssue(createTestIssue("ISS-001", "Catastrophic Issue",
        IssueSeverity::CATASTROPHIC, IssueStatus::CLOSED, "FCC"));
    tracker_->createIssue(createTestIssue("ISS-002", "Hazardous Issue",
        IssueSeverity::HAZARDOUS, IssueStatus::CLOSED, "AFDS"));
    tracker_->createIssue(createTestIssue("ISS-003", "Major Issue",
        IssueSeverity::MAJOR, IssueStatus::CLOSED, "FEP"));

    // Add root cause analyses
    generator_->addRootCauseAnalysis(IssueLogEntryFactory::createRootCauseAnalysis(
        "ISS-001", RootCauseCategory::DESIGN_ERROR, "Design flaw", "Analyst"));
    generator_->addRootCauseAnalysis(IssueLogEntryFactory::createRootCauseAnalysis(
        "ISS-002", RootCauseCategory::IMPLEMENTATION_ERROR, "Code bug", "Analyst"));

    StatusCode status = generator_->generateCertificationEvidencePackage("/tmp/test_ial");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    // Verify all expected files exist
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_ial/index.html"));
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_ial/issue_anomaly_log.html"));
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_ial/issue_anomaly_log.xml"));
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_ial/issue_anomaly_log.json"));
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_ial/executive_summary.html"));
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_ial/root_cause_analysis.html"));
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_ial/defect_trends.html"));
    EXPECT_TRUE(std::filesystem::exists("/tmp/test_ial/issue_data.csv"));
}

/**
 * @brief Test getting issues by severity
 */
TEST_F(IssueAnomalyLogGeneratorTest, GetIssuesBySeverity) {
    tracker_->createIssue(createTestIssue("ISS-001", "Cat 1",
        IssueSeverity::CATASTROPHIC, IssueStatus::CLOSED, "FCC"));
    tracker_->createIssue(createTestIssue("ISS-002", "Cat 2",
        IssueSeverity::CATASTROPHIC, IssueStatus::CLOSED, "AFDS"));
    tracker_->createIssue(createTestIssue("ISS-003", "Major 1",
        IssueSeverity::MAJOR, IssueStatus::CLOSED, "FEP"));

    auto catastrophic = generator_->getIssuesBySeverity(IssueSeverity::CATASTROPHIC);
    EXPECT_EQ(catastrophic.size(), 2);

    auto major = generator_->getIssuesBySeverity(IssueSeverity::MAJOR);
    EXPECT_EQ(major.size(), 1);
}

/**
 * @brief Test getting issues by status
 */
TEST_F(IssueAnomalyLogGeneratorTest, GetIssuesByStatus) {
    tracker_->createIssue(createTestIssue("ISS-001", "Open 1",
        IssueSeverity::MAJOR, IssueStatus::OPEN, "FCC"));
    tracker_->createIssue(createTestIssue("ISS-002", "Closed 1",
        IssueSeverity::MAJOR, IssueStatus::CLOSED, "AFDS"));
    tracker_->createIssue(createTestIssue("ISS-003", "Closed 2",
        IssueSeverity::MINOR, IssueStatus::CLOSED, "FEP"));

    auto open_issues = generator_->getIssuesByStatus(IssueStatus::OPEN);
    EXPECT_EQ(open_issues.size(), 1);

    auto closed_issues = generator_->getIssuesByStatus(IssueStatus::CLOSED);
    EXPECT_EQ(closed_issues.size(), 2);
}

/**
 * @brief Test IssueLogUtils CR-DEL-04 validation
 */
TEST_F(IssueAnomalyLogGeneratorTest, UtilsCRDEL04Validation) {
    // Create compliant scenario
    tracker_->createIssue(createTestIssue("ISS-001", "Closed Issue",
        IssueSeverity::CATASTROPHIC, IssueStatus::CLOSED, "FCC"));

    auto findings = IssueLogUtils::validateCRDEL04Compliance(*generator_);
    EXPECT_EQ(findings.size(), 1);
    EXPECT_TRUE(findings[0].find("COMPLIANT") != std::string::npos);

    // Create non-compliant scenario
    tracker_->createIssue(createTestIssue("ISS-002", "Open Catastrophic",
        IssueSeverity::CATASTROPHIC, IssueStatus::OPEN, "AFDS"));

    findings = IssueLogUtils::validateCRDEL04Compliance(*generator_);
    EXPECT_GT(findings.size(), 0);
    EXPECT_TRUE(findings[0].find("VIOLATION") != std::string::npos);
}

/**
 * @brief Test defect density calculation
 */
TEST_F(IssueAnomalyLogGeneratorTest, DefectDensityCalculation) {
    double density = IssueLogUtils::calculateDefectDensity(50, 100000);
    EXPECT_NEAR(density, 0.5, 0.001);  // 0.5 defects per KLOC

    density = IssueLogUtils::calculateDefectDensity(0, 100000);
    EXPECT_NEAR(density, 0.0, 0.001);

    density = IssueLogUtils::calculateDefectDensity(100, 0);
    EXPECT_NEAR(density, 0.0, 0.001);  // Division by zero protection
}

/**
 * @brief Test root cause category inference
 */
TEST_F(IssueAnomalyLogGeneratorTest, RootCauseCategoryInference) {
    EXPECT_EQ(IssueLogUtils::inferRootCauseCategory("Requirement was ambiguous"),
              RootCauseCategory::REQUIREMENTS_ERROR);
    EXPECT_EQ(IssueLogUtils::inferRootCauseCategory("Design pattern was incorrect"),
              RootCauseCategory::DESIGN_ERROR);
    EXPECT_EQ(IssueLogUtils::inferRootCauseCategory("Interface mismatch"),
              RootCauseCategory::INTERFACE_ERROR);
    EXPECT_EQ(IssueLogUtils::inferRootCauseCategory("Timing constraint violated"),
              RootCauseCategory::TIMING_ERROR);
    EXPECT_EQ(IssueLogUtils::inferRootCauseCategory("Memory leak detected"),
              RootCauseCategory::RESOURCE_ERROR);
    EXPECT_EQ(IssueLogUtils::inferRootCauseCategory("Build configuration error"),
              RootCauseCategory::CONFIGURATION_ERROR);
    EXPECT_EQ(IssueLogUtils::inferRootCauseCategory("Test case was wrong"),
              RootCauseCategory::TESTING_ERROR);
    EXPECT_EQ(IssueLogUtils::inferRootCauseCategory("Some other error"),
              RootCauseCategory::IMPLEMENTATION_ERROR);
}

/**
 * @brief Test issue ID generation
 */
TEST_F(IssueAnomalyLogGeneratorTest, IssueIdGeneration) {
    std::string id1 = IssueLogUtils::generateIssueId(1, "FCC");
    std::string id2 = IssueLogUtils::generateIssueId(42, "AFDS");

    EXPECT_EQ(id1, "ISS-FCC-0001");
    EXPECT_EQ(id2, "ISS-AFDS-0042");
}

/**
 * @brief Test string conversion functions
 */
TEST_F(IssueAnomalyLogGeneratorTest, StringConversions) {
    EXPECT_EQ(RootCauseCategoryToString(RootCauseCategory::DESIGN_ERROR), "DESIGN_ERROR");
    EXPECT_EQ(StringToRootCauseCategory("DESIGN_ERROR"), RootCauseCategory::DESIGN_ERROR);

    EXPECT_EQ(CertificationComplianceStatusToString(CertificationComplianceStatus::COMPLIANT),
              "COMPLIANT");
    EXPECT_EQ(CertificationComplianceStatusToString(CertificationComplianceStatus::NON_COMPLIANT),
              "NON-COMPLIANT");

    EXPECT_EQ(IssueLogExportFormatToString(IssueLogExportFormat::HTML), "HTML");
    EXPECT_EQ(IssueLogExportFormatToString(IssueLogExportFormat::XML), "XML");
    EXPECT_EQ(IssueLogExportFormatToString(IssueLogExportFormat::JSON), "JSON");
}

/**
 * @brief Test pending verification status
 */
TEST_F(IssueAnomalyLogGeneratorTest, PendingVerificationStatus) {
    // Create resolved but unverified critical issue
    IssueRecord issue = createTestIssue("ISS-001", "Resolved but unverified",
        IssueSeverity::CATASTROPHIC, IssueStatus::RESOLVED, "FCC");
    tracker_->createIssue(issue);

    auto compliance = generator_->assessCompliance();

    EXPECT_EQ(compliance.status, CertificationComplianceStatus::PENDING_VERIFICATION);
    EXPECT_FALSE(compliance.certification_ready);
    EXPECT_EQ(compliance.unverified_resolutions.size(), 1);
}

/**
 * @brief Test conditional compliance with waiver
 */
TEST_F(IssueAnomalyLogGeneratorTest, ConditionalComplianceWithWaiver) {
    // Create issue that would block certification
    IssueRecord issue = createTestIssue("ISS-001", "Deferred critical",
        IssueSeverity::HAZARDOUS, IssueStatus::DEFERRED, "FCC");
    tracker_->createIssue(issue);

    // Without waiver - should be non-compliant
    auto compliance = generator_->assessCompliance();
    EXPECT_EQ(compliance.status, CertificationComplianceStatus::NON_COMPLIANT);

    // Register waiver
    auto waiver = IssueLogEntryFactory::createWaiver(
        "ISS-001",
        "Issue deferred with operational restriction",
        "DER"
    );
    generator_->registerWaiver(waiver);

    // With waiver - should be conditional
    compliance = generator_->assessCompliance();
    EXPECT_EQ(compliance.status, CertificationComplianceStatus::CONDITIONAL);
    EXPECT_TRUE(compliance.certification_ready);
    EXPECT_EQ(compliance.active_waivers.size(), 1);
}

/**
 * @brief Test requirement traceability - verifies CR-DEL-04 link in output
 */
TEST_F(IssueAnomalyLogGeneratorTest, RequirementTraceabilityCRDEL04) {
    tracker_->createIssue(createTestIssue("ISS-001", "Test",
        IssueSeverity::MINOR, IssueStatus::CLOSED, "FCC"));

    generator_->generateIssueLog(IssueLogExportFormat::HTML, "test_issue_log.html");

    std::ifstream file("test_issue_log.html");
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    // Verify CR-DEL-04 requirement is referenced
    EXPECT_TRUE(content.find("CR-DEL-04") != std::string::npos);
    EXPECT_TRUE(content.find("Issue and Anomaly Log shall be produced") != std::string::npos);
    EXPECT_TRUE(content.find("no open catastrophic or hazardous defects") != std::string::npos);
}

/**
 * @brief Test VR-FEP-06 requirement reference
 */
TEST_F(IssueAnomalyLogGeneratorTest, RequirementTraceabilityVRFEP06) {
    tracker_->createIssue(createTestIssue("ISS-001", "Test",
        IssueSeverity::MINOR, IssueStatus::CLOSED, "FCC"));

    generator_->generateIssueLog(IssueLogExportFormat::HTML, "test_issue_log.html");

    std::ifstream file("test_issue_log.html");
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    // Verify VR-FEP-06 requirement is referenced
    EXPECT_TRUE(content.find("VR-FEP-06") != std::string::npos);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
