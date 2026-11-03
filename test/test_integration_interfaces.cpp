#include <gtest/gtest.h>
#include "external_warning_interface.h"
#include "flight_data_recorder_interface.h"
#include "maintenance_computer_interface.h"
#include "ground_support_equipment_interface.h"
#include <thread>
#include <chrono>

namespace ap {
namespace test {

/**
 * @brief Integration test suite for all external interfaces
 * 
 * Tests the integration of:
 * - External Warning System Interface (master caution/warning)
 * - Flight Data Recorder Interface
 * - Maintenance Computer Interface
 * - Ground Support Equipment Interface
 */
class IntegrationInterfacesTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create all interfaces
        external_warning_ = createExternalWarningInterface();
        fdr_ = createFlightDataRecorderInterface();
        maintenance_ = createMaintenanceComputerInterface();
        gse_ = createGroundSupportEquipmentInterface();
    }
    
    void TearDown() override {
        // Shutdown all interfaces
        if (external_warning_) external_warning_->shutdown();
        if (fdr_) fdr_->shutdown();
        if (maintenance_) maintenance_->shutdown();
        if (gse_) gse_->shutdown();
    }
    
    std::unique_ptr<ExternalWarningInterface> external_warning_;
    std::unique_ptr<FlightDataRecorderInterface> fdr_;
    std::unique_ptr<MaintenanceComputerInterface> maintenance_;
    std::unique_ptr<GroundSupportEquipmentInterface> gse_;
};

/**
 * @brief Test basic initialization of all interfaces
 */
TEST_F(IntegrationInterfacesTest, InitializeAllInterfaces) {
    // Initialize External Warning Interface
    ExternalWarningConfig warning_config;
    warning_config.enable_performance_monitoring = true;
    ASSERT_EQ(external_warning_->initialize(warning_config), StatusCode::SUCCESS);
    EXPECT_TRUE(external_warning_->isHealthy());
    
    // Initialize Flight Data Recorder Interface
    FDRInterfaceConfig fdr_config;
    fdr_config.enable_certification_data = true;
    fdr_config.enable_do178c_compliance = true;
    ASSERT_EQ(fdr_->initialize(fdr_config), StatusCode::SUCCESS);
    EXPECT_TRUE(fdr_->isHealthy());
    
    // Initialize Maintenance Computer Interface
    MaintenanceComputerConfig maint_config;
    maint_config.enable_continuous_monitoring = true;
    maint_config.enable_predictive_maintenance = true;
    ASSERT_EQ(maintenance_->initialize(maint_config), StatusCode::SUCCESS);
    EXPECT_TRUE(maintenance_->isHealthy());
    
    // Initialize Ground Support Equipment Interface
    GSEInterfaceConfig gse_config;
    gse_config.enable_authentication = false; // Disable for testing
    gse_config.enable_safety_interlocks = true;
    ASSERT_EQ(gse_->initialize(gse_config), StatusCode::SUCCESS);
    EXPECT_TRUE(gse_->isHealthy());
}

/**
 * @brief Test warning propagation through interfaces
 */
TEST_F(IntegrationInterfacesTest, WarningPropagation) {
    // Initialize interfaces
    ASSERT_EQ(external_warning_->initialize(ExternalWarningConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(maintenance_->initialize(MaintenanceComputerConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(fdr_->initialize(FDRInterfaceConfig{}), StatusCode::SUCCESS);
    
    // Register a warning in external warning system
    ASSERT_EQ(external_warning_->registerWarning(
        "TEST_WARNING",
        MasterCautionPriority::CAUTION,
        "Test warning for integration"
    ), StatusCode::SUCCESS);
    
    // Activate the warning
    ASSERT_EQ(external_warning_->activateWarning("TEST_WARNING"), StatusCode::SUCCESS);
    
    // Report corresponding fault to maintenance computer
    MaintenanceMessage fault;
    fault.type = MaintenanceMessageType::FAULT_MESSAGE;
    fault.priority = MaintenancePriority::ADVISORY;
    fault.ata_chapter = "22";
    fault.fault_code = "AP-TEST-001";
    fault.description = "Test warning active";
    fault.classification = FaultClassification::MEL_ITEM;
    fault.corrective_action = "No action required - test only";
    
    ASSERT_EQ(maintenance_->reportFault(fault), StatusCode::SUCCESS);
    
    // Record event in FDR
    ASSERT_EQ(fdr_->recordEvent(
        "WARNING",
        "Test warning activated",
        2,
        {{"warning_id", "TEST_WARNING"}, {"fault_code", "AP-TEST-001"}}
    ), StatusCode::SUCCESS);
    
    // Verify warning is active
    auto active_warnings = external_warning_->getActiveWarnings();
    ASSERT_EQ(active_warnings.size(), 1);
    EXPECT_EQ(active_warnings[0].event_id, "TEST_WARNING");
    
    // Verify fault is recorded
    auto active_faults = maintenance_->getActiveFaults();
    ASSERT_EQ(active_faults.size(), 1);
    EXPECT_EQ(active_faults[0].fault_code, "AP-TEST-001");
    
    // Deactivate warning
    ASSERT_EQ(external_warning_->deactivateWarning("TEST_WARNING"), StatusCode::SUCCESS);
    
    // Clear fault
    ASSERT_EQ(maintenance_->clearFault("AP-TEST-001"), StatusCode::SUCCESS);
}

/**
 * @brief Test FDR recording of system parameters
 */
TEST_F(IntegrationInterfacesTest, FDRParameterRecording) {
    // Initialize FDR
    FDRInterfaceConfig config;
    config.enable_mandatory_params = true;
    config.enable_certification_data = true;
    ASSERT_EQ(fdr_->initialize(config), StatusCode::SUCCESS);
    
    // Record multiple parameters
    std::map<uint16_t, double> params = {
        {FDRStandardParameters::ALTITUDE.parameter_id, 35000.0},
        {FDRStandardParameters::AIRSPEED.parameter_id, 250.0},
        {FDRStandardParameters::HEADING.parameter_id, 270.0},
        {FDRStandardParameters::AUTOPILOT_ENGAGED.parameter_id, 1.0}
    };
    
    ASSERT_EQ(fdr_->recordParameters(params), StatusCode::SUCCESS);
    
    // Record certification data
    FDRCertificationData cert_data;
    cert_data.test_id = "INTEGRATION_TEST_001";
    cert_data.test_phase = "Ground Test";
    cert_data.start_time = std::chrono::steady_clock::now();
    cert_data.test_conditions = {"Normal operation", "All systems online"};
    cert_data.pass_criteria = {"No errors", "Performance within limits"};
    cert_data.results = {{"param_recording", 1.0}, {"timing", 1.0}};
    cert_data.test_passed = true;
    cert_data.certification_level = "DO-178C DAL A";
    cert_data.approver = "Test System";
    
    ASSERT_EQ(fdr_->recordCertificationData(cert_data), StatusCode::SUCCESS);
    
    // Verify metrics
    auto metrics = fdr_->getPerformanceMetrics();
    EXPECT_GT(metrics.parameters_recorded, 0);
    EXPECT_TRUE(metrics.timing_compliant);
    EXPECT_TRUE(metrics.do178c_compliant);
}

TEST_F(IntegrationInterfacesTest, HighSeverityFdrEventIsFramedAndTransmitted) {
    ASSERT_EQ(fdr_->initialize(FDRInterfaceConfig{}), StatusCode::SUCCESS);

    const StatusCode event_status = fdr_->recordEvent(
        "ENVELOPE_PROTECTION_ACTIVATED",
        "FEP protection applied to a control command",
        4,
        {{"airspeed_kts", "75.0"}, {"limit_type", "MIN_SPEED"}});

    EXPECT_EQ(event_status, StatusCode::SUCCESS);
    const auto metrics = fdr_->getPerformanceMetrics();
    EXPECT_EQ(metrics.events_recorded, 1U);
    EXPECT_EQ(metrics.frames_transmitted, 1U);
}

/**
 * @brief Test maintenance computer diagnostics
 */
TEST_F(IntegrationInterfacesTest, MaintenanceDiagnostics) {
    // Initialize maintenance interface
    ASSERT_EQ(maintenance_->initialize(MaintenanceComputerConfig{}), StatusCode::SUCCESS);
    
    // Register a diagnostic test
    DiagnosticTest test;
    test.test_id = "integration_test";
    test.test_name = "Integration Test";
    test.description = "Test diagnostic functionality";
    test.estimated_duration = std::chrono::seconds(1);
    test.requires_ground_mode = false;
    test.interruptible = true;
    test.test_function = []() { return StatusCode::SUCCESS; };
    
    ASSERT_EQ(maintenance_->registerDiagnosticTest(test), StatusCode::SUCCESS);
    
    // Run the diagnostic test
    std::map<std::string, std::string> results;
    ASSERT_EQ(maintenance_->runDiagnosticTest("integration_test", results), StatusCode::SUCCESS);
    
    EXPECT_EQ(results["result"], "PASS");
    EXPECT_EQ(results["test_name"], "Integration Test");
    
    // Update system health
    SystemHealthSnapshot health;
    health.timestamp = std::chrono::steady_clock::now();
    health.system_id = "AUTOPILOT";
    health.operational = true;
    health.health_score = 0.95;
    health.vital_parameters = {
        {"cpu_utilization", 45.0},
        {"memory_utilization", 62.0},
        {"temperature", 35.5}
    };
    health.cpu_utilization = 45.0;
    health.memory_utilization = 62.0;
    health.temperature_celsius = 35.5;
    health.operating_hours = 1234;
    health.power_cycles = 56;
    
    ASSERT_EQ(maintenance_->updateSystemHealth(health), StatusCode::SUCCESS);
}

/**
 * @brief Test GSE session management and commands
 */
TEST_F(IntegrationInterfacesTest, GSESessionAndCommands) {
    // Initialize GSE interface
    GSEInterfaceConfig config;
    config.enable_authentication = false; // Disable for testing
    ASSERT_EQ(gse_->initialize(config), StatusCode::SUCCESS);
    
    // Start a session
    GSESession session;
    ASSERT_EQ(gse_->startSession(
        "test_user",
        GSEAccessLevel::TECHNICIAN,
        {{"equipment_id", "TEST-GSE-001"}},
        session
    ), StatusCode::SUCCESS);
    
    EXPECT_TRUE(session.session_active);
    EXPECT_EQ(session.user_id, "test_user");
    
    // Execute a command
    GSECommand cmd;
    cmd.command_id = "TEST_CMD_001";
    cmd.command_type = GSECommands::VERIFY_CONFIGURATION;
    cmd.required_access_level = GSEAccessLevel::BASIC;
    cmd.timestamp = std::chrono::steady_clock::now();
    cmd.originator = "test_user";
    cmd.requires_confirmation = false;
    
    std::map<std::string, std::string> response;
    ASSERT_EQ(gse_->executeCommand(session.session_id, cmd, response), StatusCode::SUCCESS);
    
    EXPECT_EQ(response["configuration_valid"], "true");
    
    // Get system status
    std::map<std::string, std::string> status;
    ASSERT_EQ(gse_->getSystemStatus(session.session_id, status), StatusCode::SUCCESS);
    
    EXPECT_EQ(status["system_id"], "AUTOPILOT");
    EXPECT_EQ(status["system_healthy"], "true");
    
    // End session
    ASSERT_EQ(gse_->endSession(session.session_id), StatusCode::SUCCESS);
    
    // Verify session ended
    auto active_sessions = gse_->getActiveSessions();
    EXPECT_EQ(active_sessions.size(), 0);
}

/**
 * @brief Test cross-interface data flow
 */
TEST_F(IntegrationInterfacesTest, CrossInterfaceDataFlow) {
    // Initialize all interfaces
    ASSERT_EQ(external_warning_->initialize(ExternalWarningConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(fdr_->initialize(FDRInterfaceConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(maintenance_->initialize(MaintenanceComputerConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(gse_->initialize(GSEInterfaceConfig{.enable_authentication = false}), StatusCode::SUCCESS);
    
    // Start GSE session
    GSESession gse_session;
    ASSERT_EQ(gse_->startSession("engineer", GSEAccessLevel::ENGINEER, {}, gse_session), 
              StatusCode::SUCCESS);
    
    // GSE triggers a test that generates warnings
    GSECommand test_cmd;
    test_cmd.command_type = GSECommands::RUN_SELF_TEST;
    test_cmd.required_access_level = GSEAccessLevel::BASIC;
    
    std::map<std::string, std::string> test_response;
    ASSERT_EQ(gse_->executeCommand(gse_session.session_id, test_cmd, test_response), 
              StatusCode::SUCCESS);
    
    // System generates a warning during test
    ASSERT_EQ(external_warning_->registerWarning(
        "SELF_TEST_WARNING",
        MasterCautionPriority::ADVISORY,
        "Self-test in progress"
    ), StatusCode::SUCCESS);
    
    ASSERT_EQ(external_warning_->activateWarning("SELF_TEST_WARNING"), StatusCode::SUCCESS);
    
    // Record in FDR
    ASSERT_EQ(fdr_->recordEvent(
        "SELF_TEST",
        "GSE-initiated self-test",
        1,
        {{"session_id", gse_session.session_id}, {"warning", "SELF_TEST_WARNING"}}
    ), StatusCode::SUCCESS);
    
    // Report to maintenance computer
    MaintenanceMessage maint_msg;
    maint_msg.type = MaintenanceMessageType::TEST_RESULT;
    maint_msg.priority = MaintenancePriority::ROUTINE;
    maint_msg.ata_chapter = "22";
    maint_msg.fault_code = "TEST-001";
    maint_msg.description = "GSE self-test completed";
    maint_msg.classification = FaultClassification::NO_DISPATCH_IMPACT;
    
    ASSERT_EQ(maintenance_->reportFault(maint_msg), StatusCode::SUCCESS);
    
    // Clear warning after test
    ASSERT_EQ(external_warning_->deactivateWarning("SELF_TEST_WARNING"), StatusCode::SUCCESS);
    
    // Download test results via GSE
    GSEDataRequest data_req;
    data_req.request_id = "REQ-001";
    data_req.data_type = "fault_history";
    data_req.format = "JSON";
    data_req.max_size_bytes = 10000;
    
    std::vector<uint8_t> downloaded_data;
    ASSERT_EQ(gse_->downloadData(gse_session.session_id, data_req, downloaded_data), 
              StatusCode::SUCCESS);
    
    EXPECT_GT(downloaded_data.size(), 0);
    
    // End GSE session
    ASSERT_EQ(gse_->endSession(gse_session.session_id), StatusCode::SUCCESS);
}

/**
 * @brief Test interface performance monitoring
 */
TEST_F(IntegrationInterfacesTest, PerformanceMonitoring) {
    // Initialize all interfaces
    ASSERT_EQ(external_warning_->initialize(ExternalWarningConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(fdr_->initialize(FDRInterfaceConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(maintenance_->initialize(MaintenanceComputerConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(gse_->initialize(GSEInterfaceConfig{.enable_authentication = false}), StatusCode::SUCCESS);
    
    // Generate some activity
    for (int i = 0; i < 10; ++i) {
        // Record FDR parameters
        ASSERT_EQ(fdr_->recordParameter(
            FDRStandardParameters::ALTITUDE.parameter_id,
            35000.0 + i * 100.0
        ), StatusCode::SUCCESS);
        
        // Small delay to simulate real-time operation
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    // Check performance metrics
    auto warning_metrics = external_warning_->getPerformanceMetrics();
    EXPECT_TRUE(warning_metrics.timing_compliant);
    
    auto fdr_metrics = fdr_->getPerformanceMetrics();
    EXPECT_EQ(fdr_metrics.parameters_recorded, 10);
    EXPECT_GT(fdr_metrics.average_latency_us, 0);
    EXPECT_TRUE(fdr_metrics.timing_compliant);
    
    auto maint_metrics = maintenance_->getPerformanceMetrics();
    EXPECT_TRUE(maint_metrics.communication_healthy);
    
    auto gse_metrics = gse_->getPerformanceMetrics();
    EXPECT_TRUE(gse_metrics.interface_healthy);
}

/**
 * @brief Test interface built-in tests
 */
TEST_F(IntegrationInterfacesTest, BuiltInTests) {
    // Initialize all interfaces
    ASSERT_EQ(external_warning_->initialize(ExternalWarningConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(fdr_->initialize(FDRInterfaceConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(maintenance_->initialize(MaintenanceComputerConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(gse_->initialize(GSEInterfaceConfig{.enable_authentication = false}), StatusCode::SUCCESS);
    
    // Run built-in tests
    EXPECT_EQ(external_warning_->performBuiltInTest(), StatusCode::SUCCESS);
    EXPECT_EQ(fdr_->performBuiltInTest(), StatusCode::SUCCESS);
    EXPECT_EQ(maintenance_->performBuiltInTest(), StatusCode::SUCCESS);
    EXPECT_EQ(gse_->performBuiltInTest(), StatusCode::SUCCESS);
    
    // Verify all interfaces remain healthy after BIT
    EXPECT_TRUE(external_warning_->isHealthy());
    EXPECT_TRUE(fdr_->isHealthy());
    EXPECT_TRUE(maintenance_->isHealthy());
    EXPECT_TRUE(gse_->isHealthy());
}

/**
 * @brief Test DO-178C compliance features
 */
TEST_F(IntegrationInterfacesTest, DO178CCompliance) {
    // Initialize FDR with DO-178C compliance enabled
    FDRInterfaceConfig fdr_config;
    fdr_config.enable_do178c_compliance = true;
    fdr_config.max_latency = std::chrono::microseconds(5000); // 5ms max
    fdr_config.max_data_loss_rate = 0.0001; // 0.01%
    
    ASSERT_EQ(fdr_->initialize(fdr_config), StatusCode::SUCCESS);
    
    // Record certification data
    FDRCertificationData cert_data;
    cert_data.test_id = "DO178C_COMPLIANCE_TEST";
    cert_data.test_phase = "Integration Test";
    cert_data.start_time = std::chrono::steady_clock::now();
    cert_data.test_conditions = {
        "All interfaces operational",
        "Normal environmental conditions",
        "DO-178C DAL A requirements"
    };
    cert_data.pass_criteria = {
        "Timing requirements met",
        "Data integrity maintained",
        "No data loss"
    };
    
    // Perform timing-critical operations
    auto start = std::chrono::steady_clock::now();
    
    for (int i = 0; i < 100; ++i) {
        ASSERT_EQ(fdr_->recordParameter(
            FDRStandardParameters::PITCH_ATTITUDE.parameter_id,
            15.0 + i * 0.1
        ), StatusCode::SUCCESS);
    }
    
    auto end = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
    
    cert_data.end_time = end;
    cert_data.results = {
        {"timing_test", 1.0},
        {"parameters_recorded", 100.0},
        {"total_duration_ms", static_cast<double>(duration.count())}
    };
    cert_data.test_passed = true;
    cert_data.certification_level = "DO-178C DAL A";
    cert_data.approver = "Integration Test System";
    
    ASSERT_EQ(fdr_->recordCertificationData(cert_data), StatusCode::SUCCESS);
    
    // Generate compliance report
    ASSERT_EQ(fdr_->generateComplianceReport("test_compliance_report.txt"), StatusCode::SUCCESS);
    
    // Verify DO-178C compliance
    auto metrics = fdr_->getPerformanceMetrics();
    EXPECT_TRUE(metrics.do178c_compliant);
    EXPECT_LT(metrics.data_loss_rate, 0.0001);
}

/**
 * @brief Test error handling and recovery
 */
TEST_F(IntegrationInterfacesTest, ErrorHandlingAndRecovery) {
    // Initialize interfaces
    ASSERT_EQ(external_warning_->initialize(ExternalWarningConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(maintenance_->initialize(MaintenanceComputerConfig{}), StatusCode::SUCCESS);
    
    // Try to activate non-existent warning
    EXPECT_EQ(external_warning_->activateWarning("NON_EXISTENT"), StatusCode::INVALID_PARAMETER);
    
    // Try to clear non-existent fault
    EXPECT_EQ(maintenance_->clearFault("NON_EXISTENT"), StatusCode::NOT_FOUND);
    
    // Try to use uninitialized GSE interface
    GSESession session;
    EXPECT_EQ(gse_->startSession("user", GSEAccessLevel::BASIC, {}, session), 
              StatusCode::NOT_INITIALIZED);
    
    // Verify interfaces remain healthy after errors
    EXPECT_TRUE(external_warning_->isHealthy());
    EXPECT_TRUE(maintenance_->isHealthy());
}

} // namespace test
} // namespace ap
