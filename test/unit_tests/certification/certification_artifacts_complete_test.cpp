#include <gtest/gtest.h>
#include "certification_artifacts_complete.h"
#include <thread>
#include <chrono>
#include <fstream>

using namespace ap;
using namespace ap::certification;

class CertificationArtifactsTest : public ::testing::Test {
protected:
    std::unique_ptr<CertificationArtifactsManager> manager_;
    
    void SetUp() override {
        manager_ = std::make_unique<CertificationArtifactsManager>();
        
        // Create test config file
        std::ofstream config("test_project_config.json");
        config << R"({
            "project_name": "Autopilot System",
            "dal_level": "DAL-A",
            "version": "1.0.0"
        })";
        config.close();
        
        manager_->initialize("test_project_config.json");
    }
    
    void TearDown() override {
        std::remove("test_project_config.json");
    }
};

/**
 * @brief Test ICD Manager functionality
 */
TEST_F(CertificationArtifactsTest, TestICDManager) {
    auto& icd_manager = manager_->getICDManager();
    
    // Create an ICD
    InterfaceControlDocument icd;
    icd.icd_id = "ICD-FCC-001";
    icd.title = "FCC Hardware/Software Interface";
    icd.version = "1.0";
    icd.type = ICDType::HARDWARE_SOFTWARE;
    icd.issue_date = std::chrono::system_clock::now();
    
    // Add interface definition
    InterfaceControlDocument::InterfaceDefinition interface_def;
    interface_def.interface_name = "FCC_SENSOR_DATA";
    interface_def.source_component = "SENSOR_SUBSYSTEM";
    interface_def.target_component = "FLIGHT_CONTROL_COMPUTER";
    interface_def.protocol = "ARINC-429";
    interface_def.data_format = "BNR";
    
    // Add signal
    InterfaceControlDocument::InterfaceDefinition::Signal signal;
    signal.name = "AIRSPEED";
    signal.type = "float32";
    signal.units = "knots";
    signal.min_value = 0.0;
    signal.max_value = 600.0;
    signal.resolution = 0.1;
    signal.update_rate_hz = 50.0;
    signal.validity_criteria = "SSM bits = NORMAL_OPERATION";
    interface_def.signals.push_back(signal);
    
    // Add timing requirement
    InterfaceControlDocument::InterfaceDefinition::TimingRequirement timing;
    timing.requirement_id = "TIM-001";
    timing.max_latency_ms = 10.0;
    timing.min_update_rate_hz = 40.0;
    timing.max_jitter_ms = 2.0;
    timing.synchronization_method = "TIME_STAMP";
    interface_def.timing_requirements.push_back(timing);
    
    // Set data integrity
    interface_def.data_integrity.crc_required = true;
    interface_def.data_integrity.crc_polynomial = "CRC-32";
    interface_def.data_integrity.sequence_numbering = true;
    interface_def.data_integrity.timestamp_required = true;
    
    icd.interfaces.push_back(interface_def);
    
    // Create ICD
    EXPECT_EQ(icd_manager.createICD(icd), StatusCode::SUCCESS);
    
    // Retrieve ICD
    auto retrieved = icd_manager.getICD("ICD-FCC-001");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->icd_id, "ICD-FCC-001");
    EXPECT_EQ(retrieved->interfaces.size(), 1);
    
    // Export to XML
    EXPECT_EQ(icd_manager.exportICDToXML("ICD-FCC-001", "test_icd.xml"), StatusCode::SUCCESS);
    
    // Verify file exists
    std::ifstream file("test_icd.xml");
    EXPECT_TRUE(file.good());
    file.close();
    std::remove("test_icd.xml");
}

/**
 * @brief Test Formal Methods Verification
 */
TEST_F(CertificationArtifactsTest, TestFormalMethodsVerification) {
    auto& formal_methods = manager_->getFormalMethodsVerification();
    
    // Create formal methods evidence
    FormalMethodsEvidence evidence;
    evidence.evidence_id = "FME-001";
    evidence.method_type = FormalMethodType::MODEL_CHECKING;
    evidence.tool_name = "TLA+ TLC";
    evidence.tool_version = "2.16";
    evidence.tool_qualification_id = "TQL-001";
    
    // Set formal model
    evidence.formal_model.model_id = "MODEL-FCC-001";
    evidence.formal_model.model_language = "TLA+";
    evidence.formal_model.model_file_path = "/models/fcc_control_law.tla";
    evidence.formal_model.properties_verified = {
        "SafetyProperty1: []<>ControlSurfaceInSafeRange",
        "LivenessProperty1: []<>ResponseWithin20ms"
    };
    evidence.formal_model.assumptions = {
        "ValidSensorData",
        "NoByzantineFaults"
    };
    
    // Set verification result
    evidence.result.verification_date = std::chrono::system_clock::now();
    evidence.result.verifier_name = "John Doe";
    evidence.result.verification_passed = true;
    evidence.result.properties_proven = evidence.formal_model.properties_verified;
    evidence.result.verification_time_seconds = 120.5;
    evidence.result.states_explored = 2500000;
    evidence.result.memory_used_mb = 4096;
    
    // Set coverage
    evidence.coverage.state_coverage_percent = 99.2;
    evidence.coverage.transition_coverage_percent = 98.5;
    evidence.coverage.property_coverage_percent = 100.0;
    
    // Add evidence
    EXPECT_EQ(formal_methods.addEvidence(evidence), StatusCode::SUCCESS);
    
    // Link to requirements
    EXPECT_EQ(formal_methods.linkToRequirement("FME-001", "REQ-FCC-001"), StatusCode::SUCCESS);
    EXPECT_EQ(formal_methods.linkToRequirement("FME-001", "REQ-FCC-002"), StatusCode::SUCCESS);
    
    // Run verification (async)
    auto future = formal_methods.runVerification(
        "/models/new_model.tla",
        {"Property1", "Property2"},
        FormalMethodType::MODEL_CHECKING
    );
    
    // Wait for completion
    auto result = future.get();
    EXPECT_TRUE(result.result.verification_passed);
}

/**
 * @brief Test Problem Report Tracker
 */
TEST_F(CertificationArtifactsTest, TestProblemReportTracker) {
    auto& tracker = manager_->getProblemReportTracker();
    
    // Create Category 1 problem report
    ProblemReport report1;
    report1.problem_id = "PR-001";
    report1.title = "FCC cycle time exceeds 20ms limit";
    report1.description = "During stress testing, FCC control loop exceeded timing requirement";
    report1.category = ProblemReportCategory::CATEGORY_1;
    report1.severity = "Critical";
    report1.priority = "High";
    
    report1.details.detected_by = "HIL Testing Team";
    report1.details.detection_date = std::chrono::system_clock::now();
    report1.details.detection_method = "Testing";
    report1.details.affected_component = "FCC";
    report1.details.affected_version = "1.0.0";
    report1.details.affected_requirements = {"REQ-FCC-PERF-001"};
    report1.details.reproducibility = "Always";
    
    report1.analysis.root_cause = "Inefficient matrix operations in control law";
    report1.analysis.safety_impact = true;
    report1.analysis.safety_assessment = "Could lead to delayed control response";
    
    report1.resolution.status = "Open";
    
    // Create problem report
    EXPECT_EQ(tracker.createProblemReport(report1), StatusCode::SUCCESS);
    
    // Update status
    EXPECT_EQ(tracker.updateStatus("PR-001", "In Progress"), StatusCode::SUCCESS);
    
    // Add resolution
    ProblemReport::Resolution resolution;
    resolution.resolution_description = "Optimized control law algorithms";
    resolution.changed_artifacts = {"src/fcc/control_law.cpp"};
    resolution.resolution_date = std::chrono::system_clock::now();
    
    EXPECT_EQ(tracker.addResolution("PR-001", resolution), StatusCode::SUCCESS);
    EXPECT_EQ(tracker.updateStatus("PR-001", "Resolved"), StatusCode::SUCCESS);
    
    // Verify resolution
    EXPECT_EQ(tracker.verifyResolution("PR-001", "Jane Smith", "HIL Regression Test"), 
              StatusCode::SUCCESS);
    EXPECT_EQ(tracker.updateStatus("PR-001", "Verified"), StatusCode::SUCCESS);
    
    // Check Category 1 closure (should be false - not closed yet)
    EXPECT_FALSE(tracker.checkCategory1Closure());
    
    // Close the report
    EXPECT_EQ(tracker.updateStatus("PR-001", "Closed"), StatusCode::SUCCESS);
    EXPECT_TRUE(tracker.checkCategory1Closure());
    
    // Get metrics
    auto metrics = tracker.getMetrics();
    EXPECT_EQ(metrics.total_reports, 1);
    EXPECT_EQ(metrics.open_reports, 0);
}

/**
 * @brief Test ProblemReportTracker root cause analysis and linking
 */
TEST_F(CertificationArtifactsTest, TestProblemReportRootCauseAndLinks) {
    auto& tracker = manager_->getProblemReportTracker();

    ProblemReport report;
    report.problem_id = "PR-RCA-001";
    report.title = "Timing violation in sensor processing";
    report.description = "Sensor data processing exceeds latency requirements";
    report.category = ProblemReportCategory::CATEGORY_1;
    report.severity = "Critical";
    report.priority = "High";
    report.details.affected_component = "SensorInterface";
    report.details.detection_method = "Testing";
    report.resolution.status = "Open";

    EXPECT_EQ(tracker.createProblemReport(report), StatusCode::SUCCESS);

    ProblemReport::RootCauseAnalysis rca;
    rca.root_cause = "Inefficient data buffering in sensor driver";
    rca.contributing_factors = "Legacy code, insufficient profiling";
    rca.impact_analysis = "May cause delayed control response";
    rca.safety_impact = true;
    rca.safety_assessment = "Could affect flight control timing";

    EXPECT_EQ(tracker.addRootCauseAnalysis("PR-RCA-001", rca), StatusCode::SUCCESS);

    EXPECT_EQ(tracker.linkToChangeRequest("PR-RCA-001", "CR-001"), StatusCode::SUCCESS);
    EXPECT_EQ(tracker.linkToChangeRequest("PR-RCA-001", "CR-002"), StatusCode::SUCCESS);
    EXPECT_EQ(tracker.linkToTestCase("PR-RCA-001", "TC-SENSOR-001"), StatusCode::SUCCESS);
    EXPECT_EQ(tracker.linkToTestCase("PR-RCA-001", "TC-SENSOR-002"), StatusCode::SUCCESS);

    auto retrieved = tracker.getProblemReport("PR-RCA-001");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->analysis.root_cause, "Inefficient data buffering in sensor driver");
    EXPECT_TRUE(retrieved->analysis.safety_impact);
    EXPECT_EQ(retrieved->related_change_requests.size(), 2);
}

/**
 * @brief Test ProblemReportTracker pending verifications
 */
TEST_F(CertificationArtifactsTest, TestProblemReportPendingVerifications) {
    auto& tracker = manager_->getProblemReportTracker();

    for (int i = 1; i <= 3; ++i) {
        ProblemReport report;
        report.problem_id = "PR-PEND-00" + std::to_string(i);
        report.title = "Test issue " + std::to_string(i);
        report.category = ProblemReportCategory::CATEGORY_2;
        report.severity = "Major";
        report.resolution.status = "Open";
        tracker.createProblemReport(report);
    }

    tracker.updateStatus("PR-PEND-001", "In Progress");
    tracker.updateStatus("PR-PEND-002", "In Progress");
    tracker.updateStatus("PR-PEND-003", "In Progress");

    ProblemReport::Resolution res;
    res.resolution_description = "Fixed";
    res.resolution_date = std::chrono::system_clock::now();

    tracker.addResolution("PR-PEND-001", res);
    tracker.updateStatus("PR-PEND-001", "Resolved");

    tracker.addResolution("PR-PEND-002", res);
    tracker.updateStatus("PR-PEND-002", "Resolved");

    auto pending = tracker.getPendingVerifications();
    EXPECT_EQ(pending.size(), 2);

    EXPECT_EQ(tracker.verifyResolution("PR-PEND-001", "Verifier1", "Unit Test"),
              StatusCode::SUCCESS);

    pending = tracker.getPendingVerifications();
    EXPECT_EQ(pending.size(), 1);
}

/**
 * @brief Test ProblemReportTracker similar problems detection
 */
TEST_F(CertificationArtifactsTest, TestProblemReportSimilarProblems) {
    auto& tracker = manager_->getProblemReportTracker();

    ProblemReport report1;
    report1.problem_id = "PR-SIM-001";
    report1.title = "Memory leak in FCC module";
    report1.category = ProblemReportCategory::CATEGORY_2;
    report1.severity = "Major";
    report1.details.affected_component = "FCC";
    report1.details.affected_requirements = {"REQ-FCC-001", "REQ-FCC-002"};
    report1.analysis.root_cause = "Buffer not freed after use";
    report1.resolution.status = "Open";
    tracker.createProblemReport(report1);

    ProblemReport report2;
    report2.problem_id = "PR-SIM-002";
    report2.title = "Memory corruption in FCC module";
    report2.category = ProblemReportCategory::CATEGORY_2;
    report2.severity = "Major";
    report2.details.affected_component = "FCC";
    report2.details.affected_requirements = {"REQ-FCC-001", "REQ-FCC-003"};
    report2.analysis.root_cause = "Buffer overflow";
    report2.resolution.status = "Open";
    tracker.createProblemReport(report2);

    ProblemReport report3;
    report3.problem_id = "PR-SIM-003";
    report3.title = "Display glitch";
    report3.category = ProblemReportCategory::CATEGORY_3;
    report3.severity = "Minor";
    report3.details.affected_component = "Display";
    report3.details.affected_requirements = {"REQ-DISP-001"};
    report3.resolution.status = "Open";
    tracker.createProblemReport(report3);

    auto similar = tracker.getSimilarProblems("PR-SIM-001");
    EXPECT_GE(similar.size(), 1);

    bool found_sim_002 = std::find(similar.begin(), similar.end(), "PR-SIM-002") != similar.end();
    EXPECT_TRUE(found_sim_002);
}

/**
 * @brief Test ProblemReportTracker summary generation
 */
TEST_F(CertificationArtifactsTest, TestProblemReportSummaryGeneration) {
    auto& tracker = manager_->getProblemReportTracker();

    ProblemReport report;
    report.problem_id = "PR-SUM-001";
    report.title = "Summary test issue";
    report.description = "Testing summary generation";
    report.category = ProblemReportCategory::CATEGORY_1;
    report.severity = "Critical";
    report.details.affected_component = "TestComponent";
    report.resolution.status = "Open";
    tracker.createProblemReport(report);

    std::string summary_path = "test_problem_report_summary.html";
    EXPECT_EQ(tracker.generateProblemReportSummary(summary_path), StatusCode::SUCCESS);

    std::ifstream file(summary_path);
    EXPECT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                         std::istreambuf_iterator<char>());
    file.close();

    EXPECT_TRUE(content.find("Problem Report Summary") != std::string::npos);
    EXPECT_TRUE(content.find("PR-SUM-001") != std::string::npos);
    EXPECT_TRUE(content.find("Category 1") != std::string::npos);
    EXPECT_TRUE(content.find("CR-DEL-04") != std::string::npos);

    std::remove(summary_path.c_str());
}

/**
 * @brief Test ProblemReportTracker list filtering
 */
TEST_F(CertificationArtifactsTest, TestProblemReportListFiltering) {
    auto& tracker = manager_->getProblemReportTracker();

    ProblemReport cat1;
    cat1.problem_id = "PR-LIST-CAT1";
    cat1.title = "Category 1 issue";
    cat1.category = ProblemReportCategory::CATEGORY_1;
    cat1.resolution.status = "Open";
    tracker.createProblemReport(cat1);

    ProblemReport cat2;
    cat2.problem_id = "PR-LIST-CAT2";
    cat2.title = "Category 2 issue";
    cat2.category = ProblemReportCategory::CATEGORY_2;
    cat2.resolution.status = "Open";
    tracker.createProblemReport(cat2);

    ProblemReport cat3;
    cat3.problem_id = "PR-LIST-CAT3";
    cat3.title = "Category 3 issue";
    cat3.category = ProblemReportCategory::CATEGORY_3;
    cat3.resolution.status = "Open";
    tracker.createProblemReport(cat3);

    auto cat1_list = tracker.listProblemReports(ProblemReportCategory::CATEGORY_1);
    EXPECT_GE(cat1_list.size(), 1);
    EXPECT_TRUE(std::find(cat1_list.begin(), cat1_list.end(), "PR-LIST-CAT1") != cat1_list.end());

    auto all_list = tracker.listProblemReports(ProblemReportCategory::TBD);
    EXPECT_GE(all_list.size(), 3);
}

/**
 * @brief Test Configuration Index Manager
 */
TEST_F(CertificationArtifactsTest, TestConfigurationIndexManager) {
    auto& config_manager = manager_->getConfigurationIndexManager();
    
    // Create configuration items
    ConfigurationIndexEntry source_item;
    source_item.item_id = "CI-SRC-001";
    source_item.item_name = "fcc_main.cpp";
    source_item.type = ConfigurationItemType::SOURCE_CODE;
    source_item.version = "1.0.0";
    source_item.details.file_path = "src/fcc/fcc_main.cpp";
    source_item.details.size_bytes = 15000;
    source_item.details.author = "Development Team";
    source_item.certification.dal_level = "DAL-A";
    
    ConfigurationIndexEntry req_item;
    req_item.item_id = "CI-REQ-001";
    req_item.item_name = "FCC Requirements";
    req_item.type = ConfigurationItemType::REQUIREMENT;
    req_item.version = "1.0.0";
    req_item.details.file_path = "docs/requirements/fcc_requirements.md";
    
    // Add items
    EXPECT_EQ(config_manager.addConfigurationItem(source_item), StatusCode::SUCCESS);
    EXPECT_EQ(config_manager.addConfigurationItem(req_item), StatusCode::SUCCESS);
    
    // Add dependency
    EXPECT_EQ(config_manager.addDependency("CI-SRC-001", "CI-REQ-001"), StatusCode::SUCCESS);
    
    // Create baseline
    EXPECT_EQ(config_manager.createBaseline("BASELINE-1.0", {"CI-SRC-001", "CI-REQ-001"}), 
              StatusCode::SUCCESS);
    
    // Mark as reviewed
    EXPECT_EQ(config_manager.markAsReviewed("CI-SRC-001", "John Reviewer", 
              std::chrono::system_clock::now()), StatusCode::SUCCESS);
    EXPECT_EQ(config_manager.markAsReviewed("CI-REQ-001", "Jane Reviewer", 
              std::chrono::system_clock::now()), StatusCode::SUCCESS);
    
    // Check coverage
    EXPECT_EQ(config_manager.getReviewCoverage(), 100.0);
    EXPECT_EQ(config_manager.getApprovalCoverage(), 0.0);
    
    // Mark as approved
    EXPECT_EQ(config_manager.markAsApproved("CI-SRC-001", "Manager", 
              std::chrono::system_clock::now()), StatusCode::SUCCESS);
    EXPECT_EQ(config_manager.markAsApproved("CI-REQ-001", "Manager", 
              std::chrono::system_clock::now()), StatusCode::SUCCESS);
    
    EXPECT_EQ(config_manager.getApprovalCoverage(), 100.0);
}

/**
 * @brief Test Software Accomplishment Summary
 */
TEST_F(CertificationArtifactsTest, TestSoftwareAccomplishmentSummary) {
    auto& sas_gen = manager_->getSASGenerator();
    
    // Set system overview
    SoftwareAccomplishmentSummaryData::SystemOverview sys_overview;
    sys_overview.system_name = "Advanced Autopilot System";
    sys_overview.system_function = "Automatic flight control and navigation";
    sys_overview.certification_basis = "DO-178C";
    sys_overview.software_level = "DAL-A";
    sys_overview.applicable_standards = {"DO-178C", "DO-254", "ARP4754A", "DO-333"};
    sys_overview.target_aircraft = "Commercial Transport";
    sys_overview.certification_authority = "FAA";
    
    EXPECT_EQ(sas_gen.setSystemOverview(sys_overview), StatusCode::SUCCESS);
    
    // Set software overview
    SoftwareAccomplishmentSummaryData::SoftwareOverview sw_overview;
    sw_overview.software_id = "AP-SW-001";
    sw_overview.software_version = "1.0.0";
    sw_overview.software_description = "Flight control and autopilot software";
    sw_overview.software_components = {"FCC", "FMS", "AFDS", "FEP"};
    sw_overview.total_lines_of_code = 150000;
    sw_overview.programming_languages = {"C++", "C"};
    
    EXPECT_EQ(sas_gen.setSoftwareOverview(sw_overview), StatusCode::SUCCESS);
    
    // Set compliance matrix
    SoftwareAccomplishmentSummaryData::ComplianceMatrix compliance;
    
    SoftwareAccomplishmentSummaryData::ComplianceMatrix::Objective obj1;
    obj1.objective_id = "A-1";
    obj1.objective_text = "Software planning process objectives";
    obj1.compliance_method = "Satisfied";
    obj1.evidence_references = {"PSAC Rev 1.0", "SDP Rev 1.0"};
    compliance.do178c_objectives.push_back(obj1);
    
    EXPECT_EQ(sas_gen.setComplianceMatrix(compliance), StatusCode::SUCCESS);
    
    // Check missing objectives
    auto missing = sas_gen.getMissingObjectives();
    EXPECT_GT(missing.size(), 0);  // Should have missing objectives for DAL-A
    
    // Add certification statement
    SoftwareAccomplishmentSummaryData::CertificationStatement statement;
    statement.statement_text = "This software has been developed in compliance with DO-178C DAL-A";
    statement.signatory_name = "Chief Engineer";
    statement.signatory_title = "DER";
    statement.signature_date = std::chrono::system_clock::now();
    statement.organization = "Aerospace Company";
    
    EXPECT_EQ(sas_gen.setCertificationStatement(statement), StatusCode::SUCCESS);
    
    // Generate SAS
    EXPECT_EQ(sas_gen.generateSAS("test_sas.html"), StatusCode::SUCCESS);
    
    // Verify file exists
    std::ifstream file("test_sas.html");
    EXPECT_TRUE(file.good());
    file.close();
    std::remove("test_sas.html");
}

/**
 * @brief Test Parameter Data Item Manager
 */
TEST_F(CertificationArtifactsTest, TestParameterDataItemManager) {
    auto& pdi_manager = manager_->getPDIManager();
    
    // Create PDI
    ParameterDataItem pdi;
    pdi.pdi_id = "PDI-001";
    pdi.pdi_name = "FCC Control Parameters";
    pdi.type = PDIType::CONTROL_GAINS;
    pdi.version = "1.0.0";
    pdi.part_number = "PN-12345";
    
    // Add parameter definitions
    ParameterDataItem::DataDefinition param1;
    param1.parameter_name = "PITCH_GAIN_KP";
    param1.parameter_type = "float";
    param1.units = "dimensionless";
    param1.description = "Pitch control proportional gain";
    param1.default_value = 1.5;
    param1.min_value = 0.5;
    param1.max_value = 3.0;
    pdi.parameters.push_back(param1);
    
    ParameterDataItem::DataDefinition param2;
    param2.parameter_name = "ROLL_LIMIT";
    param2.parameter_type = "float";
    param2.units = "degrees";
    param2.description = "Maximum roll angle";
    param2.default_value = 30.0;
    param2.min_value = 0.0;
    param2.max_value = 45.0;
    pdi.parameters.push_back(param2);
    
    // Set aircraft configuration
    pdi.configuration.aircraft_type = "B737";
    pdi.configuration.aircraft_model = "737-800";
    pdi.configuration.engine_type = "CFM56-7B";
    pdi.configuration.applicable_msns = {"12345", "12346", "12347"};
    
    // Create PDI
    EXPECT_EQ(pdi_manager.createPDI(pdi), StatusCode::SUCCESS);
    
    // Set parameter value
    EXPECT_EQ(pdi_manager.setParameterValue("PDI-001", "PITCH_GAIN_KP", 2.0), StatusCode::SUCCESS);
    
    // Get parameter value
    auto value = pdi_manager.getParameterValue("PDI-001", "PITCH_GAIN_KP");
    ASSERT_TRUE(value.has_value());
    EXPECT_EQ(std::get<double>(*value), 2.0);
    
    // Validate PDI
    EXPECT_EQ(pdi_manager.validatePDI("PDI-001"), StatusCode::SUCCESS);
    
    // Check aircraft applicability
    EXPECT_TRUE(pdi_manager.isApplicableToAircraft("PDI-001", "B737", "12345"));
    EXPECT_FALSE(pdi_manager.isApplicableToAircraft("PDI-001", "A320", "12345"));
    
    // Export to JSON
    EXPECT_EQ(pdi_manager.exportPDIToFormat("PDI-001", "test_pdi.json", "JSON"), 
              StatusCode::SUCCESS);
    
    // Verify file exists
    std::ifstream file("test_pdi.json");
    EXPECT_TRUE(file.good());
    file.close();
    std::remove("test_pdi.json");
}

/**
 * @brief Test integrated certification readiness assessment
 */
TEST_F(CertificationArtifactsTest, TestCertificationReadiness) {
    // Set up a complete certification scenario
    auto& icd_manager = manager_->getICDManager();
    auto& problem_tracker = manager_->getProblemReportTracker();
    auto& config_manager = manager_->getConfigurationIndexManager();
    auto& sas_gen = manager_->getSASGenerator();
    
    // Create and approve ICDs
    InterfaceControlDocument icd;
    icd.icd_id = "ICD-001";
    icd.title = "System ICD";
    icd.version = "1.0";
    icd.type = ICDType::HARDWARE_SOFTWARE;
    icd_manager.createICD(icd);
    
    // Create and close problem reports
    ProblemReport report;
    report.problem_id = "PR-CAT1-001";
    report.title = "Critical Issue";
    report.category = ProblemReportCategory::CATEGORY_1;
    report.resolution.status = "Open";
    problem_tracker.createProblemReport(report);
    
    // Create and approve configuration items
    ConfigurationIndexEntry item;
    item.item_id = "CI-001";
    item.item_name = "source.cpp";
    item.type = ConfigurationItemType::SOURCE_CODE;
    item.certification.dal_level = "DAL-A";
    config_manager.addConfigurationItem(item);
    config_manager.markAsReviewed("CI-001", "Reviewer", std::chrono::system_clock::now());
    config_manager.markAsApproved("CI-001", "Approver", std::chrono::system_clock::now());
    
    // Set up SAS
    SoftwareAccomplishmentSummaryData::SystemOverview overview;
    overview.system_name = "Test System";
    overview.software_level = "DAL-A";
    sas_gen.setSystemOverview(overview);
    
    // Assess readiness (should not be ready due to open Cat 1 PR)
    auto readiness = manager_->assessReadiness();
    EXPECT_FALSE(readiness.ready_for_submission);
    EXPECT_GT(readiness.blocking_issues.size(), 0);
    
    // Close the problem report
    problem_tracker.updateStatus("PR-CAT1-001", "Closed");
    
    // Re-assess (might still have other issues)
    readiness = manager_->assessReadiness();
    
    // Generate certification package
    StatusCode status = manager_->generateCertificationPackage("test_cert_package");
    EXPECT_EQ(status, StatusCode::SUCCESS);
    
    // Clean up
    system("rm -rf test_cert_package");
}

/**
 * @brief Test concurrent access to certification artifacts
 */
TEST_F(CertificationArtifactsTest, TestConcurrentAccess) {
    auto& problem_tracker = manager_->getProblemReportTracker();
    
    // Create multiple threads accessing problem tracker
    std::vector<std::thread> threads;
    std::atomic<int> success_count(0);
    
    for (int i = 0; i < 10; ++i) {
        threads.emplace_back([&problem_tracker, &success_count, i]() {
            ProblemReport report;
            report.problem_id = "PR-THREAD-" + std::to_string(i);
            report.title = "Issue from thread " + std::to_string(i);
            report.category = ProblemReportCategory::CATEGORY_2;
            report.resolution.status = "Open";
            
            if (problem_tracker.createProblemReport(report) == StatusCode::SUCCESS) {
                success_count++;
            }
        });
    }
    
    // Wait for all threads
    for (auto& t : threads) {
        t.join();
    }
    
    EXPECT_EQ(success_count, 10);
    
    // Verify all reports were created
    auto reports = problem_tracker.listProblemReports();
    EXPECT_GE(reports.size(), 10);
}

/**
 * @brief Test error handling and validation
 */
TEST_F(CertificationArtifactsTest, TestErrorHandlingAndValidation) {
    auto& pdi_manager = manager_->getPDIManager();
    
    // Test invalid parameter value
    ParameterDataItem pdi;
    pdi.pdi_id = "PDI-INVALID";
    pdi.pdi_name = "Invalid PDI";
    pdi.type = PDIType::CONFIGURATION;
    
    ParameterDataItem::DataDefinition param;
    param.parameter_name = "TEST_PARAM";
    param.parameter_type = "float";
    param.default_value = 5.0;
    param.min_value = 0.0;
    param.max_value = 10.0;
    pdi.parameters.push_back(param);
    
    pdi_manager.createPDI(pdi);
    
    // Try to set invalid value (out of range)
    EXPECT_EQ(pdi_manager.setParameterValue("PDI-INVALID", "TEST_PARAM", 15.0), 
              StatusCode::INVALID_PARAMETER);
    
    // Try to set wrong type
    EXPECT_EQ(pdi_manager.setParameterValue("PDI-INVALID", "TEST_PARAM", std::string("wrong")), 
              StatusCode::INVALID_PARAMETER);
    
    // Test non-existent PDI
    EXPECT_EQ(pdi_manager.setParameterValue("NON-EXISTENT", "PARAM", 1.0), 
              StatusCode::NOT_FOUND);
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}