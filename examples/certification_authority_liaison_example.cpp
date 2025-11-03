/**
 * @file certification_authority_liaison_example.cpp
 * @brief Example demonstrating Certification Authority Liaison Documentation System
 *
 * This example shows how to use the Certification Authority Liaison system
 * to create formal certification submission packages for FAA/EASA and manage
 * authority interactions including findings, correspondence, and meetings.
 */

#include "certification_authority_liaison.h"
#include "certification_package_generator.h"
#include "automated_certification_report_builder.h"
#include "certification_evidence_database.h"
#include "release_readiness_validator.h"
#include <iostream>
#include <memory>
#include <filesystem>

using namespace ap::certification;

void printHeader(const std::string& title) {
    std::cout << "\n";
    std::cout << "========================================\n";
    std::cout << title << "\n";
    std::cout << "========================================\n\n";
}

void demonstrateBasicSubmissionPackageCreation() {
    printHeader("Basic Submission Package Creation");

    // Create and initialize liaison system
    auto liaison = std::make_unique<CertificationAuthorityLiaison>();

    auto package_gen = std::make_shared<CertificationPackageGenerator>();
    auto report_builder = std::make_shared<AutomatedCertificationReportBuilder>();
    auto evidence_db = std::make_shared<CertificationEvidenceDatabase>();
    auto readiness_validator = std::make_shared<ReleaseReadinessValidator>();

    evidence_db->initialize("example_evidence.db");

    StatusCode status = liaison->initialize(
        package_gen,
        report_builder,
        evidence_db,
        readiness_validator
    );

    if (status != StatusCode::SUCCESS) {
        std::cout << "Failed to initialize liaison system\n";
        return;
    }

    std::cout << "Certification Authority Liaison system initialized successfully\n";

    // Create submission package configuration
    CertificationPackageConfig config;
    config.project_name = "Advanced Autopilot System";
    config.project_version = "3.1.0";
    config.applicant_name = "Example Aviation Systems Inc.";
    config.aircraft_type = "Boeing 737 MAX";
    config.dal_level = DesignAssuranceLevel::DAL_A;
    config.certification_authority = "FAA";

    std::cout << "\nCreating FAA submission package...\n";

    // Create FAA submission package
    std::string package_id = liaison->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    std::cout << "Created submission package: " << package_id << "\n";

    // Get and display package information
    SubmissionPackage package = liaison->getSubmissionPackage(package_id);

    std::cout << "\nSubmission Package Details:\n";
    std::cout << "  Package ID: " << package.package_id << "\n";
    std::cout << "  Project: " << package.project_name << "\n";
    std::cout << "  Applicant: " << package.applicant_name << "\n";
    std::cout << "  Aircraft: " << package.aircraft_model << "\n";
    std::cout << "  Software Version: " << package.software_version << "\n";
    std::cout << "  Authority: FAA\n";
    std::cout << "  Type: Initial Submission\n";
    std::cout << "  Status: In Preparation\n";
}

void demonstrateFormalDocumentGeneration() {
    printHeader("Formal Document Generation");

    auto liaison = std::make_unique<CertificationAuthorityLiaison>();

    // Initialize components
    auto package_gen = std::make_shared<CertificationPackageGenerator>();
    auto report_builder = std::make_shared<AutomatedCertificationReportBuilder>();
    auto evidence_db = std::make_shared<CertificationEvidenceDatabase>();
    auto readiness_validator = std::make_shared<ReleaseReadinessValidator>();

    evidence_db->initialize("example_evidence.db");
    liaison->initialize(package_gen, report_builder, evidence_db, readiness_validator);

    // Create submission package
    CertificationPackageConfig config;
    config.project_name = "Flight Management Computer";
    config.project_version = "2.5.1";
    config.applicant_name = "Avionics Technology Corp";
    config.aircraft_type = "Airbus A350";

    std::string package_id = liaison->createSubmissionPackage(
        CertificationAuthority::EASA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    std::cout << "Generating formal certification documents...\n\n";

    // Create output directory
    std::string output_dir = "example_certification_submission";
    std::filesystem::create_directories(output_dir);

    // Generate transmittal letter
    std::string transmittal_path = output_dir + "/TransmittalLetter.txt";
    if (liaison->generateTransmittalLetter(package_id, transmittal_path)) {
        std::cout << "Generated: Transmittal Letter -> " << transmittal_path << "\n";
    }

    // Generate compliance statement
    std::string compliance_path = output_dir + "/ComplianceStatement.txt";
    if (liaison->generateComplianceStatement(package_id, compliance_path)) {
        std::cout << "Generated: Compliance Statement -> " << compliance_path << "\n";
    }

    // Generate authority checklist
    std::string checklist_path = output_dir + "/SubmissionChecklist.html";
    if (liaison->generateAuthorityChecklist(package_id, checklist_path)) {
        std::cout << "Generated: Submission Checklist -> " << checklist_path << "\n";
    }

    std::cout << "\nAll documents generated successfully in: " << output_dir << "\n";
}

void demonstrateFindingManagement() {
    printHeader("Authority Finding Management");

    auto liaison = std::make_unique<CertificationAuthorityLiaison>();

    // Initialize components
    auto package_gen = std::make_shared<CertificationPackageGenerator>();
    auto report_builder = std::make_shared<AutomatedCertificationReportBuilder>();
    auto evidence_db = std::make_shared<CertificationEvidenceDatabase>();
    auto readiness_validator = std::make_shared<ReleaseReadinessValidator>();

    evidence_db->initialize("example_evidence.db");
    liaison->initialize(package_gen, report_builder, evidence_db, readiness_validator);

    // Create submission
    CertificationPackageConfig config;
    config.project_name = "Navigation System";

    std::string package_id = liaison->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    std::cout << "Recording certification authority findings...\n\n";

    // Record multiple findings
    std::vector<std::string> finding_ids;

    // Critical finding
    AuthorityFinding finding1;
    finding1.submission_id = package_id;
    finding1.authority = CertificationAuthority::FAA;
    finding1.finding_reference = "FAA-2024-001";
    finding1.severity = FindingSeverity::CRITICAL;
    finding1.status = FindingStatus::OPEN;
    finding1.finding_title = "Incomplete MC/DC Coverage";
    finding1.finding_description = "MC/DC coverage analysis shows 87% coverage, below required 100% for DAL A";
    finding1.affected_section = "Structural Coverage Analysis Report";
    finding1.assigned_to = "Software Verification Lead";

    std::string find1_id = liaison->recordFinding(finding1);
    finding_ids.push_back(find1_id);

    std::cout << "Recorded CRITICAL finding: " << finding1.finding_reference << "\n";
    std::cout << "  Title: " << finding1.finding_title << "\n";

    // Major finding
    AuthorityFinding finding2;
    finding2.submission_id = package_id;
    finding2.authority = CertificationAuthority::FAA;
    finding2.finding_reference = "FAA-2024-002";
    finding2.severity = FindingSeverity::MAJOR;
    finding2.status = FindingStatus::OPEN;
    finding2.finding_title = "Requirements Traceability Gap";
    finding2.finding_description = "Several low-level requirements lack traceability to verification procedures";
    finding2.affected_section = "Requirements Traceability Matrix";
    finding2.assigned_to = "Requirements Engineer";

    std::string find2_id = liaison->recordFinding(finding2);
    finding_ids.push_back(find2_id);

    std::cout << "Recorded MAJOR finding: " << finding2.finding_reference << "\n";
    std::cout << "  Title: " << finding2.finding_title << "\n";

    // Minor finding
    AuthorityFinding finding3;
    finding3.submission_id = package_id;
    finding3.authority = CertificationAuthority::FAA;
    finding3.finding_reference = "FAA-2024-003";
    finding3.severity = FindingSeverity::MINOR;
    finding3.status = FindingStatus::OPEN;
    finding3.finding_title = "Documentation Formatting";
    finding3.finding_description = "Table of contents page numbers do not match in SDD";
    finding3.affected_section = "Software Design Document";
    finding3.assigned_to = "Documentation Specialist";

    std::string find3_id = liaison->recordFinding(finding3);
    finding_ids.push_back(find3_id);

    std::cout << "Recorded MINOR finding: " << finding3.finding_reference << "\n";
    std::cout << "  Title: " << finding3.finding_title << "\n\n";

    // Get open findings
    auto open_findings = liaison->getOpenFindings(package_id);
    std::cout << "Total open findings: " << open_findings.size() << "\n\n";

    // Demonstrate updating finding status
    std::cout << "Resolving minor finding...\n";
    liaison->updateFindingStatus(
        find3_id,
        FindingStatus::RESOLVED,
        "Table of contents has been corrected and verified"
    );

    // Generate finding response
    std::string response_dir = "example_certification_submission";
    std::filesystem::create_directories(response_dir);

    std::string response_path = response_dir + "/FindingResponse_FAA-2024-003.txt";
    liaison->generateFindingResponse(
        find3_id,
        "The table of contents discrepancy has been corrected. All page numbers now accurately "
        "reference the corresponding sections. The updated SDD has been reviewed and approved.",
        response_path
    );

    std::cout << "Generated finding response: " << response_path << "\n\n";

    // Generate findings summary report
    std::string summary_path = response_dir + "/FindingsSummary.html";
    if (liaison->generateFindingsSummaryReport(package_id, summary_path)) {
        std::cout << "Generated findings summary report: " << summary_path << "\n";
    }

    // Display current status
    open_findings = liaison->getOpenFindings(package_id);
    std::cout << "\nRemaining open findings: " << open_findings.size() << "\n";
    for (const auto& finding : open_findings) {
        std::cout << "  - " << finding.finding_reference << ": " << finding.finding_title << "\n";
    }
}

void demonstrateCorrespondenceTracking() {
    printHeader("Authority Correspondence Tracking");

    auto liaison = std::make_unique<CertificationAuthorityLiaison>();

    // Initialize components
    auto package_gen = std::make_shared<CertificationPackageGenerator>();
    auto report_builder = std::make_shared<AutomatedCertificationReportBuilder>();
    auto evidence_db = std::make_shared<CertificationEvidenceDatabase>();
    auto readiness_validator = std::make_shared<ReleaseReadinessValidator>();

    evidence_db->initialize("example_evidence.db");
    liaison->initialize(package_gen, report_builder, evidence_db, readiness_validator);

    // Create submission
    CertificationPackageConfig config;
    config.project_name = "Flight Control System";

    std::string package_id = liaison->createSubmissionPackage(
        CertificationAuthority::EASA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    std::cout << "Recording authority correspondence...\n\n";

    // Record initial submission correspondence
    AuthorityCorrespondence corr1;
    corr1.submission_id = package_id;
    corr1.authority = CertificationAuthority::EASA;
    corr1.correspondence_type = "letter";
    corr1.direction = "outbound";
    corr1.subject = "Initial Certification Package Submission";
    corr1.summary = "Formal submission of complete certification package for Flight Control System";
    corr1.sender = "Project Manager - Example Aviation Systems";
    corr1.recipient = "EASA Certification Manager";

    liaison->recordCorrespondence(corr1);
    std::cout << "Recorded: " << corr1.subject << " (outbound)\n";

    // Record response from authority
    AuthorityCorrespondence corr2;
    corr2.submission_id = package_id;
    corr2.authority = CertificationAuthority::EASA;
    corr2.correspondence_type = "email";
    corr2.direction = "inbound";
    corr2.subject = "Receipt of Certification Package";
    corr2.summary = "EASA acknowledges receipt of certification package and assigns review team";
    corr2.sender = "EASA Certification Manager";
    corr2.recipient = "Project Manager - Example Aviation Systems";

    liaison->recordCorrespondence(corr2);
    std::cout << "Recorded: " << corr2.subject << " (inbound)\n";

    // Record technical question
    AuthorityCorrespondence corr3;
    corr3.submission_id = package_id;
    corr3.authority = CertificationAuthority::EASA;
    corr3.correspondence_type = "email";
    corr3.direction = "inbound";
    corr3.subject = "Technical Question on Safety Analysis";
    corr3.summary = "EASA reviewer requests clarification on failure mode mitigation in SSA";
    corr3.sender = "EASA Technical Reviewer";
    corr3.recipient = "Technical Lead - Example Aviation Systems";
    corr3.requires_response = true;

    liaison->recordCorrespondence(corr3);
    std::cout << "Recorded: " << corr3.subject << " (inbound, requires response)\n\n";

    // Generate correspondence log
    std::string log_path = "example_certification_submission/CorrespondenceLog.html";
    if (liaison->generateCorrespondenceLog(package_id, log_path)) {
        std::cout << "Generated correspondence log: " << log_path << "\n";
    }

    // Display correspondence history
    auto history = liaison->getCorrespondenceHistory(package_id);
    std::cout << "\nTotal correspondence items: " << history.size() << "\n";
}

void demonstrateMeetingDocumentation() {
    printHeader("Authority Meeting Documentation");

    auto liaison = std::make_unique<CertificationAuthorityLiaison>();

    // Initialize components
    auto package_gen = std::make_shared<CertificationPackageGenerator>();
    auto report_builder = std::make_shared<AutomatedCertificationReportBuilder>();
    auto evidence_db = std::make_shared<CertificationEvidenceDatabase>();
    auto readiness_validator = std::make_shared<ReleaseReadinessValidator>();

    evidence_db->initialize("example_evidence.db");
    liaison->initialize(package_gen, report_builder, evidence_db, readiness_validator);

    // Create submission
    CertificationPackageConfig config;
    config.project_name = "Integrated Avionics Suite";

    std::string package_id = liaison->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    std::cout << "Recording certification authority meetings...\n\n";

    // Record kickoff meeting
    AuthorityMeeting meeting1;
    meeting1.submission_id = package_id;
    meeting1.authority = CertificationAuthority::FAA;
    meeting1.meeting_type = "kickoff";
    meeting1.location = "FAA Seattle Aircraft Certification Office";
    meeting1.attendees = {
        "John Smith - FAA ACO Manager",
        "Jane Doe - FAA Software Specialist",
        "Bob Johnson - Project Manager, Example Aviation",
        "Alice Williams - Technical Lead, Example Aviation"
    };
    meeting1.agenda_items = {
        "Project overview and certification basis",
        "Review of certification plan",
        "Schedule and milestone discussion",
        "Identification of key technical areas"
    };
    meeting1.decisions = {
        "Certification basis: DO-178C DAL A, ARP4754A",
        "Target submission date: June 30, 2024",
        "Monthly progress meetings scheduled"
    };
    meeting1.action_items = {
        "Submit detailed project schedule by next week (Example Aviation)",
        "Provide list of applicable AC's and policy memos (FAA)",
        "Schedule technical deep-dive on novel features (Both)"
    };

    std::string meeting1_id = liaison->recordMeeting(meeting1);
    std::cout << "Recorded kickoff meeting at " << meeting1.location << "\n";
    std::cout << "  Attendees: " << meeting1.attendees.size() << "\n";
    std::cout << "  Decisions: " << meeting1.decisions.size() << "\n";
    std::cout << "  Action items: " << meeting1.action_items.size() << "\n\n";

    // Generate meeting minutes
    std::string minutes_path = "example_certification_submission/Meeting_Kickoff_Minutes.html";
    if (liaison->generateMeetingMinutesTemplate(meeting1_id, minutes_path)) {
        std::cout << "Generated meeting minutes template: " << minutes_path << "\n";
    }

    // Record technical review meeting
    AuthorityMeeting meeting2;
    meeting2.submission_id = package_id;
    meeting2.authority = CertificationAuthority::FAA;
    meeting2.meeting_type = "technical";
    meeting2.location = "Virtual (WebEx)";
    meeting2.attendees = {
        "Jane Doe - FAA Software Specialist",
        "Mike Chen - FAA Systems Engineer",
        "Alice Williams - Technical Lead",
        "David Brown - Software Verification Lead"
    };
    meeting2.agenda_items = {
        "Review of software architecture",
        "Discussion of partitioning strategy",
        "MC/DC coverage approach",
        "Tool qualification status"
    };
    meeting2.decisions = {
        "Architecture approach acceptable",
        "Additional analysis required for inter-partition communication",
        "Tool qualification package to be submitted separately"
    };
    meeting2.action_items = {
        "Provide detailed partitioning analysis by March 15",
        "Submit tool qualification data by April 1",
        "Schedule follow-up meeting in 4 weeks"
    };

    std::string meeting2_id = liaison->recordMeeting(meeting2);
    std::cout << "Recorded technical review meeting (virtual)\n";
    std::cout << "  Agenda items: " << meeting2.agenda_items.size() << "\n";
    std::cout << "  Action items: " << meeting2.action_items.size() << "\n\n";

    // Generate action items tracker
    std::string tracker_path = "example_certification_submission/MeetingActionItemsTracker.html";
    if (liaison->generateMeetingActionItemsTracker(package_id, tracker_path)) {
        std::cout << "Generated action items tracker: " << tracker_path << "\n";
    }
}

void demonstrateDERReviewPackage() {
    printHeader("DER Review Package Generation");

    auto liaison = std::make_unique<CertificationAuthorityLiaison>();

    // Initialize components
    auto package_gen = std::make_shared<CertificationPackageGenerator>();
    auto report_builder = std::make_shared<AutomatedCertificationReportBuilder>();
    auto evidence_db = std::make_shared<CertificationEvidenceDatabase>();
    auto readiness_validator = std::make_shared<ReleaseReadinessValidator>();

    evidence_db->initialize("example_evidence.db");
    liaison->initialize(package_gen, report_builder, evidence_db, readiness_validator);

    // Create submission
    CertificationPackageConfig config;
    config.project_name = "Autopilot Control Laws";

    std::string package_id = liaison->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );

    std::cout << "Creating DER review package...\n\n";

    // Create DER review package
    DERReviewPackage der_info;
    der_info.der_name = "Dr. Robert Anderson";
    der_info.der_authorization_number = "DER-SW-2024-1234";
    der_info.review_scope = "DO-178C DAL A Software Compliance Review for Autopilot Control Laws";
    der_info.review_items = {
        "Plan for Software Aspects of Certification (PSAC)",
        "Software Development Plan (SDP)",
        "Software Verification Plan (SVP)",
        "Software Configuration Management Plan (SCMP)",
        "Software Quality Assurance Plan (SQAP)",
        "Software Requirements Data",
        "Software Design Data",
        "Source Code",
        "Verification Procedures and Results",
        "Requirements Traceability Matrix",
        "Structural Coverage Analysis (MC/DC)",
        "Software Accomplishment Summary"
    };
    der_info.review_checklists = {
        "DO-178C Table A-1 checklist",
        "DO-178C Table A-2 checklist",
        "DO-178C Table A-3 checklist",
        "DO-178C Table A-4 checklist",
        "DO-178C Table A-5 checklist",
        "DO-178C Table A-6 checklist",
        "DO-178C Table A-7 checklist"
    };

    std::string der_output_dir = "example_certification_submission/DER_Review_Package";
    std::string der_package_id = liaison->generateDERReviewPackage(
        package_id,
        der_info,
        der_output_dir
    );

    std::cout << "Generated DER review package: " << der_package_id << "\n";
    std::cout << "  DER: " << der_info.der_name << "\n";
    std::cout << "  Authorization: " << der_info.der_authorization_number << "\n";
    std::cout << "  Review items: " << der_info.review_items.size() << "\n";
    std::cout << "  Output directory: " << der_output_dir << "\n\n";

    std::cout << "DER review package created successfully\n";
}

void demonstrateCompleteSubmissionWorkflow() {
    printHeader("Complete Submission Workflow");

    auto liaison = std::make_unique<CertificationAuthorityLiaison>();

    // Initialize components
    auto package_gen = std::make_shared<CertificationPackageGenerator>();
    auto report_builder = std::make_shared<AutomatedCertificationReportBuilder>();
    auto evidence_db = std::make_shared<CertificationEvidenceDatabase>();
    auto readiness_validator = std::make_shared<ReleaseReadinessValidator>();

    evidence_db->initialize("example_evidence.db");
    liaison->initialize(package_gen, report_builder, evidence_db, readiness_validator);

    std::cout << "Demonstrating complete certification submission workflow...\n\n";

    // Step 1: Create submission package
    std::cout << "Step 1: Creating submission package\n";
    CertificationPackageConfig config;
    config.project_name = "Advanced Flight Control System";
    config.project_version = "4.2.0";
    config.applicant_name = "Example Aviation Systems Inc.";
    config.aircraft_type = "Airbus A350-1000";
    config.dal_level = DesignAssuranceLevel::DAL_A;

    std::string package_id = liaison->createSubmissionPackage(
        CertificationAuthority::FAA,
        SubmissionType::INITIAL_SUBMISSION,
        config
    );
    std::cout << "  Created package: " << package_id << "\n\n";

    // Step 2: Generate submission documents
    std::cout << "Step 2: Generating formal submission documents\n";
    std::string submission_dir = "complete_certification_submission";
    std::filesystem::create_directories(submission_dir);

    liaison->generateTransmittalLetter(package_id, submission_dir + "/TransmittalLetter.txt");
    liaison->generateComplianceStatement(package_id, submission_dir + "/ComplianceStatement.txt");
    liaison->generateAuthorityChecklist(package_id, submission_dir + "/SubmissionChecklist.html");
    std::cout << "  Generated formal documents\n\n";

    // Step 3: Update status to submitted
    std::cout << "Step 3: Submitting package to authority\n";
    liaison->updateSubmissionStatus(
        package_id,
        SubmissionStatus::SUBMITTED,
        "Package submitted to FAA Seattle ACO on 2024-01-15"
    );
    std::cout << "  Status updated: SUBMITTED\n\n";

    // Step 4: Record authority response
    std::cout << "Step 4: Recording authority acknowledgment\n";
    AuthorityCorrespondence ack;
    ack.submission_id = package_id;
    ack.authority = CertificationAuthority::FAA;
    ack.correspondence_type = "email";
    ack.direction = "inbound";
    ack.subject = "Acknowledgment of Receipt - Certification Package";
    ack.summary = "FAA acknowledges receipt and begins review process";
    ack.sender = "FAA ACO Manager";
    ack.recipient = "Project Manager";

    liaison->recordCorrespondence(ack);
    std::cout << "  Recorded correspondence\n\n";

    // Step 5: Update status to under review
    std::cout << "Step 5: Package under authority review\n";
    liaison->updateSubmissionStatus(
        package_id,
        SubmissionStatus::UNDER_REVIEW,
        "FAA review initiated on 2024-01-20"
    );
    std::cout << "  Status updated: UNDER_REVIEW\n\n";

    // Step 6: Generate status report
    std::cout << "Step 6: Generating submission status report\n";
    std::string status_report = submission_dir + "/SubmissionStatusReport.html";
    liaison->generateSubmissionStatusReport(package_id, status_report);
    std::cout << "  Generated: " << status_report << "\n\n";

    // Step 7: Generate certification timeline
    std::cout << "Step 7: Generating certification timeline\n";
    std::string timeline = submission_dir + "/CertificationTimeline.html";
    liaison->generateCertificationTimeline(package_id, timeline);
    std::cout << "  Generated: " << timeline << "\n\n";

    std::cout << "Complete submission workflow demonstrated successfully!\n";
    std::cout << "All files generated in: " << submission_dir << "\n";
}

int main() {
    std::cout << "\n";
    std::cout << "================================================\n";
    std::cout << " Certification Authority Liaison System Example\n";
    std::cout << "================================================\n";

    try {
        // Run all demonstrations
        demonstrateBasicSubmissionPackageCreation();
        demonstrateFormalDocumentGeneration();
        demonstrateFindingManagement();
        demonstrateCorrespondenceTracking();
        demonstrateMeetingDocumentation();
        demonstrateDERReviewPackage();
        demonstrateCompleteSubmissionWorkflow();

        std::cout << "\n";
        std::cout << "================================================\n";
        std::cout << " All examples completed successfully!\n";
        std::cout << "================================================\n";
        std::cout << "\n";

        std::cout << "Generated files can be found in:\n";
        std::cout << "  - example_certification_submission/\n";
        std::cout << "  - complete_certification_submission/\n";

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }

    return 0;
}
