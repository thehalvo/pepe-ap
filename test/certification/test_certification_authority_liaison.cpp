#include "certification_authority_liaison.h"
#include "certification_package_generator.h"
#include "automated_certification_report_builder.h"
#include "certification_evidence_database.h"
#include "release_readiness_validator.h"
#include <gtest/gtest.h>
#include <memory>
#include <filesystem>

using namespace ap::certification;

class CertificationAuthorityLiaisonTest : public ::testing::Test {
protected:
    void SetUp() override {
        liaison_ = std::make_unique<CertificationAuthorityLiaison>();

        // Create mock certification components
        package_gen_ = std::make_shared<CertificationPackageGenerator>();
        report_builder_ = std::make_shared<AutomatedCertificationReportBuilder>();
        evidence_db_ = std::make_shared<CertificationEvidenceDatabase>();
        readiness_validator_ = std::make_shared<ReleaseReadinessValidator>();

        // Initialize evidence database
        test_db_path_ = "test_evidence.db";
        evidence_db_->initialize(test_db_path_);

        // Initialize liaison
        StatusCode init_status = liaison_->initialize(
            package_gen_,
            report_builder_,
            evidence_db_,
            readiness_validator_
        );

        ASSERT_EQ(init_status, StatusCode::SUCCESS);

        // Create test output directory
        test_output_dir_ = "test_liaison_output";
        std::filesystem::create_directories(test_output_dir_);
    }

    void TearDown() override {
        // Cleanup test files
        if (std::filesystem::exists(test_db_path_)) {
            std::filesystem::remove(test_db_path_);
        }
        if (std::filesystem::exists(test_output_dir_)) {
            std::filesystem::remove_all(test_output_dir_);
        }
    }

    std::unique_ptr<CertificationAuthorityLiaison> liaison_;
    std::shared_ptr<CertificationPackageGenerator> package_gen_;
    std::shared_ptr<AutomatedCertificationReportBuilder> report_builder_;
    std::shared_ptr<CertificationEvidenceDatabase> evidence_db_;
    std::shared_ptr<ReleaseReadinessValidator> readiness_validator_;

    std::string test_db_path_;
    std::string test_output_dir_;
};

TEST_F(CertificationAuthorityLiaisonTest, TestInitialization) {
    // Test that liaison initializes successfully
    auto new_liaison = std::make_unique<CertificationAuthorityLiaison>();

    StatusCode status = new_liaison->initialize(
        package_gen_,
        report_builder_,
        evidence_db_,
        readiness_validator_
    );

    EXPECT_EQ(status, StatusCode::SUCCESS);
}

TEST_F(CertificationAuthorityLiaisonTest, TestCreateSubmissionPackage) {
    // Create test configuration
    CertificationPackageConfig config;
    config.project_name = "Autopilot System Certification";
    config.project_version = "1.0.0";
    config.applicant_name = "Test Aircraft Company";
    config.aircraft_type = "Boeing 737";
    config.dal_level = DesignAssuranceLevel::DAL_A;

    // Create FAA submission package
    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    EXPECT_FALSE(package_id.empty());
    EXPECT_TRUE(package_id.find("PKG_") == 0);

    // Verify package was created
    SubmissionPackage package = liaison_->getSubmissionPackage(package_id);
    EXPECT_EQ(package.package_id, package_id);
    EXPECT_EQ(package.authority, CertificationAuthority::FAA);
    EXPECT_EQ(package.submission_type, SubmissionType::INITIAL_SUBMISSION);
    EXPECT_EQ(package.applicant_name, "Test Aircraft Company");
    EXPECT_EQ(package.project_name, "Autopilot System Certification");
}

TEST_F(CertificationAuthorityLiaisonTest, TestGenerateTransmittalLetter) {
    // Create submission package
    CertificationPackageConfig config;
    config.project_name = "Autopilot System";
    config.applicant_name = "Test Company";
    config.aircraft_type = "A320";

    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    // Generate transmittal letter
    std::string output_file = test_output_dir_ + "/transmittal_letter.txt";
    bool success = liaison_->generateTransmittalLetter(package_id, output_file);

    EXPECT_TRUE(success);
    EXPECT_TRUE(std::filesystem::exists(output_file));

    // Verify file content
    std::ifstream file(output_file);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("Federal Aviation Administration") != std::string::npos);
    EXPECT_TRUE(content.find("Autopilot System") != std::string::npos);
    EXPECT_TRUE(content.find("Test Company") != std::string::npos);
}

TEST_F(CertificationAuthorityLiaisonTest, TestGenerateComplianceStatement) {
    // Create submission package
    CertificationPackageConfig config;
    config.project_name = "Flight Control System";
    config.project_version = "2.0";
    config.applicant_name = "Aircraft Corp";

    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::EASA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    // Generate compliance statement
    std::string output_file = test_output_dir_ + "/compliance_statement.txt";
    bool success = liaison_->generateComplianceStatement(package_id, output_file);

    EXPECT_TRUE(success);
    EXPECT_TRUE(std::filesystem::exists(output_file));

    // Verify content
    std::ifstream file(output_file);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("COMPLIANCE STATEMENT") != std::string::npos);
    EXPECT_TRUE(content.find("DO-178C") != std::string::npos);
    EXPECT_TRUE(content.find("DAL A") != std::string::npos);
}

TEST_F(CertificationAuthorityLiaisonTest, TestGenerateAuthorityChecklist) {
    // Create submission package
    CertificationPackageConfig config;
    config.project_name = "Navigation System";
    config.applicant_name = "Test Avionics";

    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    // Generate checklist
    std::string output_file = test_output_dir_ + "/authority_checklist.html";
    bool success = liaison_->generateAuthorityChecklist(package_id, output_file);

    EXPECT_TRUE(success);
    EXPECT_TRUE(std::filesystem::exists(output_file));

    // Verify HTML content
    std::ifstream file(output_file);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("<!DOCTYPE html>") != std::string::npos);
    EXPECT_TRUE(content.find("Submission Checklist") != std::string::npos);
    EXPECT_TRUE(content.find("Required Documentation") != std::string::npos);
}

TEST_F(CertificationAuthorityLiaisonTest, TestRecordFinding) {
    // Create submission package
    CertificationPackageConfig config;
    config.project_name = "Autopilot";

    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    // Create a finding
    AuthorityFinding finding;
    finding.submission_id = package_id;
    finding.authority = CertificationAuthority::FAA;
    finding.finding_reference = "FAA-2024-001";
    finding.severity = FindingSeverity::MAJOR;
    finding.status = FindingStatus::OPEN;
    finding.finding_title = "Incomplete Requirements Coverage";
    finding.finding_description = "Requirements traceability matrix shows gaps";
    finding.affected_section = "Section 3.2";

    // Record finding
    std::string finding_id = liaison_->recordFinding(finding);

    EXPECT_FALSE(finding_id.empty());
    EXPECT_TRUE(finding_id.find("FIND_") == 0);

    // Verify finding was recorded
    auto open_findings = liaison_->getOpenFindings(package_id);
    EXPECT_EQ(open_findings.size(), 1);
    EXPECT_EQ(open_findings[0].finding_reference, "FAA-2024-001");
    EXPECT_EQ(open_findings[0].severity, FindingSeverity::MAJOR);
}

TEST_F(CertificationAuthorityLiaisonTest, TestUpdateFindingStatus) {
    // Create finding
    CertificationPackageConfig config;
    config.project_name = "Test System";

    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    AuthorityFinding finding;
    finding.submission_id = package_id;
    finding.authority = CertificationAuthority::FAA;
    finding.finding_reference = "FAA-2024-002";
    finding.severity = FindingSeverity::CRITICAL;
    finding.status = FindingStatus::OPEN;
    finding.finding_title = "Critical Safety Issue";

    std::string finding_id = liaison_->recordFinding(finding);

    // Update status
    StatusCode status = liaison_->updateFindingStatus(
        finding_id,
        FindingStatus::RESOLVED,
        "Issue addressed per corrective action plan"
    );

    EXPECT_EQ(status, StatusCode::SUCCESS);

    // Verify no open findings
    auto open_findings = liaison_->getOpenFindings(package_id);
    EXPECT_EQ(open_findings.size(), 0);
}

TEST_F(CertificationAuthorityLiaisonTest, TestGenerateFindingResponse) {
    // Create finding
    CertificationPackageConfig config;
    config.project_name = "Flight Management System";

    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::EASA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    AuthorityFinding finding;
    finding.submission_id = package_id;
    finding.authority = CertificationAuthority::EASA;
    finding.finding_reference = "EASA-2024-003";
    finding.severity = FindingSeverity::MINOR;
    finding.status = FindingStatus::OPEN;
    finding.finding_title = "Documentation Format Issue";

    std::string finding_id = liaison_->recordFinding(finding);

    // Generate response
    std::string response_summary = "Documentation has been reformatted per EASA guidelines";
    std::string output_file = test_output_dir_ + "/finding_response.txt";

    bool success = liaison_->generateFindingResponse(finding_id, response_summary, output_file);

    EXPECT_TRUE(success);
    EXPECT_TRUE(std::filesystem::exists(output_file));

    // Verify response content
    std::ifstream file(output_file);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("FINDING RESPONSE") != std::string::npos);
    EXPECT_TRUE(content.find("EASA-2024-003") != std::string::npos);
    EXPECT_TRUE(content.find(response_summary) != std::string::npos);
}

TEST_F(CertificationAuthorityLiaisonTest, TestGenerateFindingsSummaryReport) {
    // Create package with multiple findings
    CertificationPackageConfig config;
    config.project_name = "Autopilot Control System";

    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    // Add multiple findings
    for (int i = 0; i < 3; i++) {
        AuthorityFinding finding;
        finding.submission_id = package_id;
        finding.authority = CertificationAuthority::FAA;
        finding.finding_reference = "FAA-2024-00" + std::to_string(i + 1);
        finding.severity = (i == 0) ? FindingSeverity::CRITICAL :
                          (i == 1) ? FindingSeverity::MAJOR :
                                    FindingSeverity::MINOR;
        finding.status = FindingStatus::OPEN;
        finding.finding_title = "Finding " + std::to_string(i + 1);

        liaison_->recordFinding(finding);
    }

    // Generate summary report
    std::string output_file = test_output_dir_ + "/findings_summary.html";
    bool success = liaison_->generateFindingsSummaryReport(package_id, output_file);

    EXPECT_TRUE(success);
    EXPECT_TRUE(std::filesystem::exists(output_file));

    // Verify summary includes all findings
    std::ifstream file(output_file);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("Total Findings") != std::string::npos);
    EXPECT_TRUE(content.find("3") != std::string::npos);
}

TEST_F(CertificationAuthorityLiaisonTest, TestRecordCorrespondence) {
    // Create submission package
    CertificationPackageConfig config;
    config.project_name = "Navigation System";

    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    // Create correspondence record
    AuthorityCorrespondence corr;
    corr.submission_id = package_id;
    corr.authority = CertificationAuthority::FAA;
    corr.correspondence_type = "email";
    corr.direction = "outbound";
    corr.subject = "Submission Schedule Update";
    corr.summary = "Requested extension for submission deadline";
    corr.sender = "Technical Lead";
    corr.recipient = "FAA ACO";

    // Record correspondence
    std::string corr_id = liaison_->recordCorrespondence(corr);

    EXPECT_FALSE(corr_id.empty());
    EXPECT_TRUE(corr_id.find("CORR_") == 0);

    // Verify correspondence was recorded
    auto history = liaison_->getCorrespondenceHistory(package_id);
    EXPECT_GE(history.size(), 1);  // At least one correspondence item

    bool found = false;
    for (const auto& c : history) {
        if (c.subject == "Submission Schedule Update") {
            found = true;
            EXPECT_EQ(c.correspondence_type, "email");
            EXPECT_EQ(c.direction, "outbound");
            break;
        }
    }
    EXPECT_TRUE(found);
}

TEST_F(CertificationAuthorityLiaisonTest, TestRecordMeeting) {
    // Create submission package
    CertificationPackageConfig config;
    config.project_name = "Flight Control Computer";

    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::EASA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    // Create meeting record
    AuthorityMeeting meeting;
    meeting.submission_id = package_id;
    meeting.authority = CertificationAuthority::EASA;
    meeting.meeting_type = "technical";
    meeting.location = "EASA Office, Cologne";
    meeting.attendees = {"Tech Lead", "EASA Inspector", "DER"};
    meeting.agenda_items = {"Review software design", "Discuss test procedures"};
    meeting.decisions = {"Approved design approach", "Additional testing required"};
    meeting.action_items = {"Submit updated test plan by next week"};

    // Record meeting
    std::string meeting_id = liaison_->recordMeeting(meeting);

    EXPECT_FALSE(meeting_id.empty());
    EXPECT_TRUE(meeting_id.find("MTG_") == 0);
}

TEST_F(CertificationAuthorityLiaisonTest, TestGenerateMeetingMinutesTemplate) {
    // Create meeting
    CertificationPackageConfig config;
    config.project_name = "Autopilot System";

    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    AuthorityMeeting meeting;
    meeting.submission_id = package_id;
    meeting.authority = CertificationAuthority::FAA;
    meeting.meeting_type = "kickoff";
    meeting.location = "Seattle ACO";
    meeting.attendees = {"Project Manager", "FAA ACO Representative"};
    meeting.agenda_items = {"Project introduction", "Certification basis"};

    std::string meeting_id = liaison_->recordMeeting(meeting);

    // Generate meeting minutes
    std::string output_file = test_output_dir_ + "/meeting_minutes.html";
    bool success = liaison_->generateMeetingMinutesTemplate(meeting_id, output_file);

    EXPECT_TRUE(success);
    EXPECT_TRUE(std::filesystem::exists(output_file));

    // Verify content
    std::ifstream file(output_file);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("Meeting Minutes") != std::string::npos);
    EXPECT_TRUE(content.find("kickoff") != std::string::npos);
    EXPECT_TRUE(content.find("Seattle ACO") != std::string::npos);
}

TEST_F(CertificationAuthorityLiaisonTest, TestGenerateDERReviewPackage) {
    // Create submission package
    CertificationPackageConfig config;
    config.project_name = "Avionics System";

    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    // Create DER review package
    DERReviewPackage der_info;
    der_info.der_name = "John Smith";
    der_info.der_authorization_number = "DER-SW-12345";
    der_info.review_scope = "Software DO-178C DAL A compliance";
    der_info.review_items = {"SDP", "SVP", "RTM", "Coverage Analysis"};

    std::string der_output_dir = test_output_dir_ + "/der_package";
    std::string der_package_id = liaison_->generateDERReviewPackage(
        package_id,
        der_info,
        der_output_dir
    );

    EXPECT_FALSE(der_package_id.empty());
    EXPECT_TRUE(der_package_id.find("DER_") == 0);
    EXPECT_TRUE(std::filesystem::exists(der_output_dir));
}

TEST_F(CertificationAuthorityLiaisonTest, TestUpdateSubmissionStatus) {
    // Create submission
    CertificationPackageConfig config;
    config.project_name = "Test System";

    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    // Update status
    StatusCode status = liaison_->updateSubmissionStatus(
        package_id,
        SubmissionStatus::SUBMITTED,
        "Package submitted to FAA on 2024-01-15"
    );

    EXPECT_EQ(status, StatusCode::SUCCESS);

    // Verify status update
    SubmissionPackage package = liaison_->getSubmissionPackage(package_id);
    EXPECT_EQ(package.status, SubmissionStatus::SUBMITTED);

    // Verify correspondence was created
    auto history = liaison_->getCorrespondenceHistory(package_id);
    EXPECT_GT(history.size(), 0);
}

TEST_F(CertificationAuthorityLiaisonTest, TestValidateSubmissionPackage) {
    // Create incomplete submission
    CertificationPackageConfig config;
    config.project_name = "Test System";
    // Intentionally leave some fields empty

    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    // Validate package
    std::vector<std::string> issues = liaison_->validateSubmissionPackage(package_id);

    // Should have validation issues for missing fields
    EXPECT_GT(issues.size(), 0);
}

TEST_F(CertificationAuthorityLiaisonTest, TestGetAuthorityRequirements) {
    // Test FAA requirements
    AuthorityRequirements faa_req = liaison_->getAuthorityRequirements(
        CertificationAuthority::FAA
    );

    EXPECT_EQ(faa_req.authority, CertificationAuthority::FAA);
    EXPECT_FALSE(faa_req.authority_name.empty());
    EXPECT_FALSE(faa_req.regulatory_basis.empty());
    EXPECT_GT(faa_req.required_documents.size(), 0);

    // Test EASA requirements
    AuthorityRequirements easa_req = liaison_->getAuthorityRequirements(
        CertificationAuthority::EASA
    );

    EXPECT_EQ(easa_req.authority, CertificationAuthority::EASA);
    EXPECT_FALSE(easa_req.authority_name.empty());
}

TEST_F(CertificationAuthorityLiaisonTest, TestGenerateSubmissionStatusReport) {
    // Create submission with various activities
    CertificationPackageConfig config;
    config.project_name = "Complete Test System";
    config.applicant_name = "Test Aviation Corp";
    config.aircraft_type = "Boeing 787";

    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    // Add some findings
    AuthorityFinding finding;
    finding.submission_id = package_id;
    finding.authority = CertificationAuthority::FAA;
    finding.finding_reference = "FAA-2024-010";
    finding.severity = FindingSeverity::MINOR;
    finding.status = FindingStatus::OPEN;
    finding.finding_title = "Test Finding";
    liaison_->recordFinding(finding);

    // Generate status report
    std::string output_file = test_output_dir_ + "/status_report.html";
    bool success = liaison_->generateSubmissionStatusReport(package_id, output_file);

    EXPECT_TRUE(success);
    EXPECT_TRUE(std::filesystem::exists(output_file));

    // Verify report content
    std::ifstream file(output_file);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("Submission Status Report") != std::string::npos);
    EXPECT_TRUE(content.find("Complete Test System") != std::string::npos);
    EXPECT_TRUE(content.find("Boeing 787") != std::string::npos);
}

TEST_F(CertificationAuthorityLiaisonTest, TestGenerateLiaisonSummary) {
    // Create multiple submissions
    for (int i = 0; i < 2; i++) {
        CertificationPackageConfig config;
        config.project_name = "System " + std::to_string(i + 1);
        config.applicant_name = "Test Company";

        liaison_->createSubmissionPackage(
            (i == 0) ? CertificationAuthority::FAA : CertificationAuthority::EASA,
            SubmissionType::INITIAL_SUBMISSION,
            config
        );
    }

    // Generate liaison summary
    std::string output_file = test_output_dir_ + "/liaison_summary.html";
    bool success = liaison_->generateLiaisonSummary(output_file);

    EXPECT_TRUE(success);
    EXPECT_TRUE(std::filesystem::exists(output_file));

    // Verify summary includes all submissions
    std::ifstream file(output_file);
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("Active Submissions") != std::string::npos);
    EXPECT_TRUE(content.find("System 1") != std::string::npos);
    EXPECT_TRUE(content.find("System 2") != std::string::npos);
}

TEST_F(CertificationAuthorityLiaisonTest, TestGetAllSubmissionPackages) {
    // Create multiple submissions
    std::vector<std::string> package_ids;

    for (int i = 0; i < 3; i++) {
        CertificationPackageConfig config;
        config.project_name = "Project " + std::to_string(i);

        std::string package_id = liaison_->createSubmissionPackage(
            CertificationAuthority::FAA,
            SubmissionType::INITIAL_SUBMISSION,
            config
        );
        package_ids.push_back(package_id);
    }

    // Get all packages
    std::vector<SubmissionPackage> packages = liaison_->getAllSubmissionPackages();

    EXPECT_EQ(packages.size(), 3);

    // Verify all package IDs are present
    for (const auto& expected_id : package_ids) {
        bool found = false;
        for (const auto& package : packages) {
            if (package.package_id == expected_id) {
                found = true;
                break;
            }
        }
        EXPECT_TRUE(found);
    }
}

TEST_F(CertificationAuthorityLiaisonTest, TestOverdueFindings) {
    // Create submission
    CertificationPackageConfig config;
    config.project_name = "Test System";

    std::string package_id = liaison_->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    // Create finding with past due date
    AuthorityFinding finding;
    finding.submission_id = package_id;
    finding.authority = CertificationAuthority::FAA;
    finding.finding_reference = "FAA-2024-OVERDUE";
    finding.severity = FindingSeverity::MAJOR;
    finding.status = FindingStatus::OPEN;
    finding.finding_title = "Overdue Finding";
    finding.due_date = std::chrono::system_clock::now() - std::chrono::hours(24 * 7); // 1 week ago

    liaison_->recordFinding(finding);

    // Get overdue findings
    auto overdue = liaison_->getOverdueFindings(package_id);

    EXPECT_EQ(overdue.size(), 1);
    EXPECT_EQ(overdue[0].finding_reference, "FAA-2024-OVERDUE");
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
