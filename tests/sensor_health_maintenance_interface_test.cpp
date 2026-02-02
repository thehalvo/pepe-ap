/**
 * @file sensor_health_maintenance_interface_test.cpp
 * @brief Unit tests for Sensor Health to Maintenance Data System Interface
 *
 * Tests requirement IR-SIF-06: Sensor health information to maintenance data system
 *
 * DO-178C Level: DAL B
 * Coverage: Decision coverage required, MC/DC recommended
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "sensor_health_maintenance_interface.h"
#include "sensor_health_prediction_system.h"
#include "maintenance_computer_interface.h"
#include <memory>
#include <chrono>
#include <thread>

using namespace autopilot;
using namespace ap;
using namespace testing;

// Mock Maintenance Computer Interface
class MockMaintenanceComputerInterface : public MaintenanceComputerInterface {
public:
    MOCK_METHOD(StatusCode, initialize, (const MaintenanceComputerConfig& config), (override));
    MOCK_METHOD(StatusCode, shutdown, (), (override));
    MOCK_METHOD(StatusCode, reportFault, (const MaintenanceMessage& fault), (override));
    MOCK_METHOD(StatusCode, clearFault, (const std::string& fault_code), (override));
    MOCK_METHOD(StatusCode, updateSystemHealth, (const SystemHealthSnapshot& snapshot), (override));
    MOCK_METHOD(std::vector<MaintenanceMessage>, getActiveFaults, (), (const, override));
    MOCK_METHOD(std::vector<MaintenanceMessage>, getFaultHistory,
                (const TimePoint& start_time, const TimePoint& end_time), (const, override));
    MOCK_METHOD(StatusCode, registerDiagnosticTest, (const DiagnosticTest& test), (override));
    MOCK_METHOD(StatusCode, runDiagnosticTest,
                (const std::string& test_id, std::map<std::string, std::string>& results), (override));
    MOCK_METHOD((std::map<std::string, std::map<std::string, std::string>>), runAllDiagnostics,
                (bool ground_mode_only), (override));
    MOCK_METHOD((std::map<std::string, std::string>), getConfigurationData, (), (const, override));
    MOCK_METHOD((std::vector<std::pair<TimePoint, double>>), getPerformanceTrend,
                (const std::string& parameter, std::chrono::hours duration), (const, override));
    MOCK_METHOD(StatusCode, generateMaintenanceReport,
                (const std::string& filepath, bool include_history), (const, override));
    MOCK_METHOD(int, registerMaintenanceCallback,
                (std::function<void(const MaintenanceMessage&)> callback, MaintenancePriority min_priority),
                (override));
    MOCK_METHOD(bool, unregisterMaintenanceCallback, (int callback_id), (override));
    MOCK_METHOD(StatusCode, performBuiltInTest, (), (override));
    MOCK_METHOD(bool, isHealthy, (), (const, override));
    MOCK_METHOD(PerformanceMetrics, getPerformanceMetrics, (), (const, override));
};

class SensorHealthMaintenanceInterfaceTest : public Test {
protected:
    void SetUp() override {
        interface_ = createSensorHealthMaintenanceInterface();
        mock_maintenance_ = std::make_shared<MockMaintenanceComputerInterface>();

        config_.system_id = "TEST_SENSOR_HEALTH";
        config_.ata_chapter = "34";
        config_.health_update_interval = std::chrono::milliseconds(100);
        config_.fault_check_interval = std::chrono::milliseconds(50);
        config_.rul_update_interval = std::chrono::milliseconds(1000);
        config_.degradation_fault_threshold = 0.7;
        config_.critical_fault_threshold = 0.5;
        config_.failed_fault_threshold = 0.3;
        config_.rul_warning_hours = 168.0;
        config_.rul_critical_hours = 24.0;
        config_.failure_probability_threshold = 0.3;
        config_.enable_periodic_updates = true;
        config_.enable_anomaly_detection = true;
        config_.enable_rul_prediction = true;
        config_.enable_maintenance_recommendations = true;
    }

    void TearDown() override {
        if (interface_) {
            interface_->shutdown();
        }
    }

    SensorHealthPredictionSystem::HealthReport createHealthyReport() {
        SensorHealthPredictionSystem::HealthReport report;
        report.currentHealthScore = 0.95;
        report.healthStatus = "HEALTHY";
        report.remainingUsefulLife = 5000.0;
        report.confidenceInterval = 500.0;
        report.failureProbability = 0.01;
        report.degradationRate = 0.0001;
        report.healthTrend = 0.0;
        report.maintenanceRequired = false;
        report.maintenanceUrgency = "ROUTINE";
        report.lastAssessment = std::chrono::steady_clock::now();
        return report;
    }

    SensorHealthPredictionSystem::HealthReport createDegradingReport() {
        SensorHealthPredictionSystem::HealthReport report;
        report.currentHealthScore = 0.65;
        report.healthStatus = "DEGRADING";
        report.remainingUsefulLife = 500.0;
        report.confidenceInterval = 100.0;
        report.failureProbability = 0.15;
        report.degradationRate = 0.01;
        report.healthTrend = -0.05;
        report.dominantFailureMode = "DRIFT";
        report.degradationModes = {"DRIFT", "BIAS"};
        report.maintenanceRequired = true;
        report.maintenanceUrgency = "SOON";
        report.maintenanceActions = {"Check calibration", "Verify sensor alignment"};
        report.lastAssessment = std::chrono::steady_clock::now();
        return report;
    }

    SensorHealthPredictionSystem::HealthReport createCriticalReport() {
        SensorHealthPredictionSystem::HealthReport report;
        report.currentHealthScore = 0.4;
        report.healthStatus = "CRITICAL";
        report.remainingUsefulLife = 20.0;
        report.confidenceInterval = 5.0;
        report.failureProbability = 0.6;
        report.degradationRate = 0.05;
        report.healthTrend = -0.2;
        report.dominantFailureMode = "PRECISION_LOSS";
        report.degradationModes = {"PRECISION_LOSS", "DRIFT", "INTERMITTENT"};
        report.maintenanceRequired = true;
        report.maintenanceUrgency = "URGENT";
        report.maintenanceActions = {"Replace sensor immediately", "Ground aircraft until fixed"};
        report.lastAssessment = std::chrono::steady_clock::now();
        return report;
    }

    SensorHealthPredictionSystem::HealthReport createFailedReport() {
        SensorHealthPredictionSystem::HealthReport report;
        report.currentHealthScore = 0.1;
        report.healthStatus = "FAILED";
        report.remainingUsefulLife = 0.0;
        report.confidenceInterval = 0.0;
        report.failureProbability = 1.0;
        report.degradationRate = 1.0;
        report.healthTrend = -1.0;
        report.dominantFailureMode = "STUCK";
        report.degradationModes = {"STUCK"};
        report.maintenanceRequired = true;
        report.maintenanceUrgency = "CRITICAL";
        report.maintenanceActions = {"Replace sensor before flight", "AOG - Aircraft on Ground"};
        report.lastAssessment = std::chrono::steady_clock::now();
        return report;
    }

    SensorHealthPredictionSystem::HealthIndicators createNormalIndicators() {
        SensorHealthPredictionSystem::HealthIndicators indicators;
        indicators.meanAbsoluteError = 0.1;
        indicators.rootMeanSquareError = 0.15;
        indicators.biasError = 0.02;
        indicators.noiseLevel = 0.05;
        indicators.availabilityRate = 0.999;
        indicators.failureRate = 0.0001;
        indicators.meanTimeBetweenFailures = 10000.0;
        indicators.validationFailures = 0;
        indicators.responseTime = 5.0;
        indicators.signalToNoiseRatio = 80.0;
        indicators.dynamicRange = 0.95;
        indicators.linearity = 0.99;
        indicators.dataCompleteness = 0.998;
        indicators.outlierRate = 0.001;
        indicators.correlationStability = 0.98;
        indicators.spectralPurity = 0.97;
        return indicators;
    }

    std::unique_ptr<SensorHealthMaintenanceInterface> interface_;
    std::shared_ptr<MockMaintenanceComputerInterface> mock_maintenance_;
    SensorHealthMaintenanceConfig config_;
};

// =============================================================================
// Initialization Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, InitializeSuccess) {
    StatusCode result = interface_->initialize(config_);
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(interface_->isHealthy());
}

TEST_F(SensorHealthMaintenanceInterfaceTest, InitializeAlreadyInitialized) {
    interface_->initialize(config_);
    StatusCode result = interface_->initialize(config_);
    EXPECT_EQ(result, StatusCode::ALREADY_INITIALIZED);
}

TEST_F(SensorHealthMaintenanceInterfaceTest, ShutdownSuccess) {
    interface_->initialize(config_);
    StatusCode result = interface_->shutdown();
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_FALSE(interface_->isHealthy());
}

TEST_F(SensorHealthMaintenanceInterfaceTest, ShutdownNotInitialized) {
    StatusCode result = interface_->shutdown();
    EXPECT_EQ(result, StatusCode::NOT_INITIALIZED);
}

// =============================================================================
// Interface Connection Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, SetMaintenanceInterfaceSuccess) {
    StatusCode result = interface_->setMaintenanceInterface(mock_maintenance_);
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

TEST_F(SensorHealthMaintenanceInterfaceTest, SetMaintenanceInterfaceNull) {
    StatusCode result = interface_->setMaintenanceInterface(nullptr);
    EXPECT_EQ(result, StatusCode::INVALID_PARAMETER);
}

// =============================================================================
// Health Report Processing Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, ProcessHealthyReportNoFault) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    // Healthy sensor should not trigger fault report
    EXPECT_CALL(*mock_maintenance_, reportFault(_)).Times(0);
    EXPECT_CALL(*mock_maintenance_, isHealthy()).WillRepeatedly(Return(true));

    auto report = createHealthyReport();
    StatusCode result = interface_->processHealthReport("AIRSPEED_1", report);
    EXPECT_EQ(result, StatusCode::SUCCESS);

    // Verify sensor summary was created
    auto summary = interface_->getSensorHealthSummary("AIRSPEED_1");
    ASSERT_TRUE(summary.has_value());
    EXPECT_EQ(summary->health_status, "HEALTHY");
    EXPECT_DOUBLE_EQ(summary->health_score, 0.95);
}

TEST_F(SensorHealthMaintenanceInterfaceTest, ProcessDegradingReportFaultReported) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    MaintenanceMessage captured_message;
    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillRepeatedly(DoAll(SaveArg<0>(&captured_message), Return(StatusCode::SUCCESS)));
    EXPECT_CALL(*mock_maintenance_, isHealthy()).WillRepeatedly(Return(true));

    auto report = createDegradingReport();
    StatusCode result = interface_->processHealthReport("ALTITUDE_1", report);
    EXPECT_EQ(result, StatusCode::SUCCESS);

    // Verify fault was reported with correct priority
    EXPECT_EQ(captured_message.priority, MaintenancePriority::ADVISORY);
    EXPECT_EQ(captured_message.ata_chapter, "34");
    EXPECT_TRUE(captured_message.description.find("ALTITUDE_1") != std::string::npos);
    EXPECT_TRUE(captured_message.description.find("DEGRADING") != std::string::npos);
}

TEST_F(SensorHealthMaintenanceInterfaceTest, ProcessCriticalReportUrgentFault) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    MaintenanceMessage captured_message;
    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillRepeatedly(DoAll(SaveArg<0>(&captured_message), Return(StatusCode::SUCCESS)));
    EXPECT_CALL(*mock_maintenance_, isHealthy()).WillRepeatedly(Return(true));

    auto report = createCriticalReport();
    StatusCode result = interface_->processHealthReport("AOA_1", report);
    EXPECT_EQ(result, StatusCode::SUCCESS);

    // Critical sensors should have IMMEDIATE priority due to low RUL
    EXPECT_EQ(captured_message.priority, MaintenancePriority::IMMEDIATE);
    EXPECT_TRUE(captured_message.parameters.count("rul_hours") > 0);
}

TEST_F(SensorHealthMaintenanceInterfaceTest, ProcessFailedReportImmediateFault) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    MaintenanceMessage captured_message;
    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillRepeatedly(DoAll(SaveArg<0>(&captured_message), Return(StatusCode::SUCCESS)));
    EXPECT_CALL(*mock_maintenance_, isHealthy()).WillRepeatedly(Return(true));

    auto report = createFailedReport();
    StatusCode result = interface_->processHealthReport("INS_1", report);
    EXPECT_EQ(result, StatusCode::SUCCESS);

    EXPECT_EQ(captured_message.priority, MaintenancePriority::IMMEDIATE);
    EXPECT_EQ(captured_message.classification, FaultClassification::NO_GO_ITEM);
    EXPECT_EQ(captured_message.fault_code, SensorHealthFaultCodes::SENSOR_FAILED);
}

TEST_F(SensorHealthMaintenanceInterfaceTest, ProcessHealthReportNotInitialized) {
    auto report = createHealthyReport();
    StatusCode result = interface_->processHealthReport("TEST", report);
    EXPECT_EQ(result, StatusCode::NOT_INITIALIZED);
}

TEST_F(SensorHealthMaintenanceInterfaceTest, ProcessHealthReportNoMaintenanceInterface) {
    interface_->initialize(config_);

    auto report = createHealthyReport();
    StatusCode result = interface_->processHealthReport("TEST", report);
    EXPECT_EQ(result, StatusCode::ERROR_NOT_INITIALIZED);
}

// =============================================================================
// Health Indicators Processing Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, ProcessHealthIndicatorsSuccess) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    SystemHealthSnapshot captured_snapshot;
    EXPECT_CALL(*mock_maintenance_, updateSystemHealth(_))
        .WillOnce(DoAll(SaveArg<0>(&captured_snapshot), Return(StatusCode::SUCCESS)));

    auto indicators = createNormalIndicators();
    StatusCode result = interface_->processHealthIndicators("GPS_1", indicators);
    EXPECT_EQ(result, StatusCode::SUCCESS);

    // Verify snapshot contains correct data
    EXPECT_TRUE(captured_snapshot.system_id.find("GPS_1") != std::string::npos);
    EXPECT_TRUE(captured_snapshot.operational);
    EXPECT_GT(captured_snapshot.health_score, 0.5);
    EXPECT_TRUE(captured_snapshot.vital_parameters.count("availability_rate") > 0);
}

// =============================================================================
// Anomaly Reporting Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, ReportSensorAnomalySuccess) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    MaintenanceMessage captured_message;
    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillOnce(DoAll(SaveArg<0>(&captured_message), Return(StatusCode::SUCCESS)));

    StatusCode result = interface_->reportSensorAnomaly(
        "PITOT_1",
        "FROZEN_DATA",
        "Pitot tube data appears frozen for 5 seconds",
        MaintenancePriority::URGENT);

    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_EQ(captured_message.priority, MaintenancePriority::URGENT);
    EXPECT_TRUE(captured_message.description.find("PITOT_1") != std::string::npos);
    EXPECT_TRUE(captured_message.description.find("frozen") != std::string::npos);
}

// =============================================================================
// Failure Mode Detection Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, ReportFailureModeHighProbability) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    MaintenanceMessage captured_message;
    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillOnce(DoAll(SaveArg<0>(&captured_message), Return(StatusCode::SUCCESS)));

    StatusCode result = interface_->reportFailureModeDetection(
        "STATIC_1",
        SensorHealthPredictionSystem::FailureMode::DRIFT,
        0.85);

    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_EQ(captured_message.priority, MaintenancePriority::URGENT);
    EXPECT_EQ(captured_message.fault_code, SensorHealthFaultCodes::SENSOR_DRIFT_DETECTED);
    EXPECT_TRUE(captured_message.description.find("85%") != std::string::npos);
}

TEST_F(SensorHealthMaintenanceInterfaceTest, ReportFailureModeLowProbability) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    MaintenanceMessage captured_message;
    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillOnce(DoAll(SaveArg<0>(&captured_message), Return(StatusCode::SUCCESS)));

    StatusCode result = interface_->reportFailureModeDetection(
        "STATIC_1",
        SensorHealthPredictionSystem::FailureMode::BIAS,
        0.3);

    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_EQ(captured_message.priority, MaintenancePriority::ROUTINE);
}

// =============================================================================
// RUL Prediction Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, ReportRULCritical) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    MaintenanceMessage captured_message;
    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillOnce(DoAll(SaveArg<0>(&captured_message), Return(StatusCode::SUCCESS)));

    StatusCode result = interface_->reportRULPrediction("TEMP_1", 12.0, 3.0);
    EXPECT_EQ(result, StatusCode::SUCCESS);

    EXPECT_EQ(captured_message.priority, MaintenancePriority::IMMEDIATE);
    EXPECT_EQ(captured_message.classification, FaultClassification::NO_GO_ITEM);
    EXPECT_EQ(captured_message.fault_code, SensorHealthFaultCodes::SENSOR_RUL_CRITICAL);
    EXPECT_TRUE(captured_message.corrective_action.find("IMMEDIATE") != std::string::npos);
}

TEST_F(SensorHealthMaintenanceInterfaceTest, ReportRULWarning) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    MaintenanceMessage captured_message;
    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillOnce(DoAll(SaveArg<0>(&captured_message), Return(StatusCode::SUCCESS)));

    StatusCode result = interface_->reportRULPrediction("GYRO_1", 100.0, 20.0);
    EXPECT_EQ(result, StatusCode::SUCCESS);

    EXPECT_EQ(captured_message.priority, MaintenancePriority::ADVISORY);
    EXPECT_EQ(captured_message.classification, FaultClassification::MEL_ITEM);
}

TEST_F(SensorHealthMaintenanceInterfaceTest, ReportRULNormal) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    MaintenanceMessage captured_message;
    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillOnce(DoAll(SaveArg<0>(&captured_message), Return(StatusCode::SUCCESS)));

    StatusCode result = interface_->reportRULPrediction("ACCEL_1", 5000.0, 500.0);
    EXPECT_EQ(result, StatusCode::SUCCESS);

    EXPECT_EQ(captured_message.priority, MaintenancePriority::ROUTINE);
    EXPECT_EQ(captured_message.classification, FaultClassification::NO_DISPATCH_IMPACT);
}

// =============================================================================
// Maintenance Recommendation Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, ReportMaintenanceRecommendationCritical) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    MaintenanceMessage captured_message;
    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillOnce(DoAll(SaveArg<0>(&captured_message), Return(StatusCode::SUCCESS)));

    StatusCode result = interface_->reportMaintenanceRecommendation(
        "MAG_1",
        "Replace magnetometer sensor unit",
        "CRITICAL");

    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_EQ(captured_message.priority, MaintenancePriority::IMMEDIATE);
    EXPECT_TRUE(captured_message.corrective_action.find("Replace") != std::string::npos);
}

// =============================================================================
// Fault Clearing Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, ClearSensorFaultSuccess) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    EXPECT_CALL(*mock_maintenance_, clearFault(_))
        .WillOnce(Return(StatusCode::SUCCESS));

    StatusCode result = interface_->clearSensorFault("AOA_1", "SH-002");
    EXPECT_EQ(result, StatusCode::SUCCESS);

    auto metrics = interface_->getMetrics();
    EXPECT_EQ(metrics.faults_cleared, 1);
}

// =============================================================================
// Callback Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, RegisterAndUnregisterCallback) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    bool callback_invoked = false;
    std::string callback_sensor;

    int callback_id = interface_->registerAlertCallback(
        [&callback_invoked, &callback_sensor](const std::string& sensor_name,
                                              const MaintenanceMessage& message) {
            callback_invoked = true;
            callback_sensor = sensor_name;
        });

    EXPECT_GT(callback_id, 0);

    // Trigger a fault to invoke callback
    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillOnce(Return(StatusCode::SUCCESS));
    EXPECT_CALL(*mock_maintenance_, isHealthy()).WillRepeatedly(Return(true));

    auto report = createCriticalReport();
    interface_->processHealthReport("TEST_SENSOR", report);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(callback_sensor, "TEST_SENSOR");

    // Unregister
    bool removed = interface_->unregisterAlertCallback(callback_id);
    EXPECT_TRUE(removed);

    // Try to unregister again
    removed = interface_->unregisterAlertCallback(callback_id);
    EXPECT_FALSE(removed);
}

// =============================================================================
// Sensor Summary Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, GetAllSensorSummaries) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillRepeatedly(Return(StatusCode::SUCCESS));
    EXPECT_CALL(*mock_maintenance_, isHealthy()).WillRepeatedly(Return(true));

    // Add multiple sensors
    interface_->processHealthReport("SENSOR_A", createHealthyReport());
    interface_->processHealthReport("SENSOR_B", createDegradingReport());
    interface_->processHealthReport("SENSOR_C", createCriticalReport());

    auto summaries = interface_->getAllSensorHealthSummaries();
    EXPECT_EQ(summaries.size(), 3);

    // Verify each sensor is present
    bool found_a = false, found_b = false, found_c = false;
    for (const auto& summary : summaries) {
        if (summary.sensor_name == "SENSOR_A") {
            found_a = true;
            EXPECT_EQ(summary.health_status, "HEALTHY");
        } else if (summary.sensor_name == "SENSOR_B") {
            found_b = true;
            EXPECT_EQ(summary.health_status, "DEGRADING");
        } else if (summary.sensor_name == "SENSOR_C") {
            found_c = true;
            EXPECT_EQ(summary.health_status, "CRITICAL");
        }
    }
    EXPECT_TRUE(found_a && found_b && found_c);
}

TEST_F(SensorHealthMaintenanceInterfaceTest, GetNonExistentSensorSummary) {
    interface_->initialize(config_);

    auto summary = interface_->getSensorHealthSummary("NON_EXISTENT");
    EXPECT_FALSE(summary.has_value());
}

// =============================================================================
// Built-In Test Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, BuiltInTestPassWithConnections) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    EXPECT_CALL(*mock_maintenance_, isHealthy()).WillOnce(Return(true));

    StatusCode result = interface_->performBuiltInTest();
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(interface_->isHealthy());
}

TEST_F(SensorHealthMaintenanceInterfaceTest, BuiltInTestFailNoMaintenanceInterface) {
    interface_->initialize(config_);

    StatusCode result = interface_->performBuiltInTest();
    EXPECT_EQ(result, StatusCode::SELF_TEST_FAILED);
    EXPECT_FALSE(interface_->isHealthy());
}

TEST_F(SensorHealthMaintenanceInterfaceTest, BuiltInTestNotInitialized) {
    StatusCode result = interface_->performBuiltInTest();
    EXPECT_EQ(result, StatusCode::NOT_INITIALIZED);
}

// =============================================================================
// Metrics Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, MetricsTracking) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillRepeatedly(Return(StatusCode::SUCCESS));
    EXPECT_CALL(*mock_maintenance_, isHealthy()).WillRepeatedly(Return(true));

    // Initial metrics
    auto metrics = interface_->getMetrics();
    EXPECT_EQ(metrics.health_updates_sent, 0);
    EXPECT_EQ(metrics.faults_reported, 0);

    // Process reports
    interface_->processHealthReport("S1", createCriticalReport());
    interface_->processHealthReport("S2", createFailedReport());

    metrics = interface_->getMetrics();
    EXPECT_EQ(metrics.health_updates_sent, 2);
    EXPECT_GE(metrics.faults_reported, 2);
}

// =============================================================================
// Compliance Report Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, GenerateComplianceReport) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillRepeatedly(Return(StatusCode::SUCCESS));
    EXPECT_CALL(*mock_maintenance_, isHealthy()).WillRepeatedly(Return(true));

    interface_->processHealthReport("TEST_SENSOR", createHealthyReport());

    std::string report = interface_->generateComplianceReport();

    // Verify report contains required sections
    EXPECT_TRUE(report.find("IR-SIF-06") != std::string::npos);
    EXPECT_TRUE(report.find("INTERFACE STATUS") != std::string::npos);
    EXPECT_TRUE(report.find("CONFIGURATION") != std::string::npos);
    EXPECT_TRUE(report.find("PERFORMANCE METRICS") != std::string::npos);
    EXPECT_TRUE(report.find("MONITORED SENSORS") != std::string::npos);
    EXPECT_TRUE(report.find("REQUIREMENT COMPLIANCE") != std::string::npos);
    EXPECT_TRUE(report.find("CERTIFICATION EVIDENCE") != std::string::npos);
    EXPECT_TRUE(report.find("DAL Level: B") != std::string::npos);
}

// =============================================================================
// Configuration Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, UpdateConfiguration) {
    interface_->initialize(config_);

    SensorHealthMaintenanceConfig new_config = config_;
    new_config.system_id = "NEW_SYSTEM_ID";
    new_config.rul_critical_hours = 48.0;

    interface_->updateConfig(new_config);

    const auto& current_config = interface_->getConfig();
    EXPECT_EQ(current_config.system_id, "NEW_SYSTEM_ID");
    EXPECT_DOUBLE_EQ(current_config.rul_critical_hours, 48.0);
}

// =============================================================================
// Edge Case Tests
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, ProcessMultipleSensorsConcurrently) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillRepeatedly(Return(StatusCode::SUCCESS));
    EXPECT_CALL(*mock_maintenance_, isHealthy()).WillRepeatedly(Return(true));

    // Simulate concurrent processing
    std::vector<std::thread> threads;
    for (int i = 0; i < 10; ++i) {
        threads.emplace_back([this, i]() {
            std::string sensor_name = "SENSOR_" + std::to_string(i);
            auto report = (i % 2 == 0) ? createHealthyReport() : createDegradingReport();
            interface_->processHealthReport(sensor_name, report);
        });
    }

    for (auto& t : threads) {
        t.join();
    }

    auto summaries = interface_->getAllSensorHealthSummaries();
    EXPECT_EQ(summaries.size(), 10);
}

TEST_F(SensorHealthMaintenanceInterfaceTest, FailureModeToFaultCodeMapping) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    // Test all failure mode mappings
    std::vector<std::pair<SensorHealthPredictionSystem::FailureMode, std::string>> test_cases = {
        {SensorHealthPredictionSystem::FailureMode::DRIFT, SensorHealthFaultCodes::SENSOR_DRIFT_DETECTED},
        {SensorHealthPredictionSystem::FailureMode::BIAS, SensorHealthFaultCodes::SENSOR_BIAS_DETECTED},
        {SensorHealthPredictionSystem::FailureMode::PRECISION_LOSS, SensorHealthFaultCodes::SENSOR_PRECISION_LOSS},
        {SensorHealthPredictionSystem::FailureMode::INTERMITTENT, SensorHealthFaultCodes::SENSOR_INTERMITTENT_FAILURE},
        {SensorHealthPredictionSystem::FailureMode::STUCK, SensorHealthFaultCodes::SENSOR_STUCK_VALUE},
        {SensorHealthPredictionSystem::FailureMode::SPIKE, SensorHealthFaultCodes::SENSOR_SPIKE_DETECTED},
        {SensorHealthPredictionSystem::FailureMode::CALIBRATION_LOSS, SensorHealthFaultCodes::SENSOR_CALIBRATION_LOSS},
        {SensorHealthPredictionSystem::FailureMode::RESPONSE_LAG, SensorHealthFaultCodes::SENSOR_RESPONSE_LAG},
        {SensorHealthPredictionSystem::FailureMode::NONLINEARITY, SensorHealthFaultCodes::SENSOR_NONLINEARITY},
        {SensorHealthPredictionSystem::FailureMode::CROSS_TALK, SensorHealthFaultCodes::SENSOR_CROSS_TALK},
    };

    for (const auto& [mode, expected_code] : test_cases) {
        MaintenanceMessage captured_message;
        EXPECT_CALL(*mock_maintenance_, reportFault(_))
            .WillOnce(DoAll(SaveArg<0>(&captured_message), Return(StatusCode::SUCCESS)));

        interface_->reportFailureModeDetection("TEST", mode, 0.9);
        EXPECT_EQ(captured_message.fault_code, expected_code);
    }
}

// =============================================================================
// Factory Function Test
// =============================================================================

TEST_F(SensorHealthMaintenanceInterfaceTest, FactoryFunctionCreatesInstance) {
    auto instance = createSensorHealthMaintenanceInterface();
    EXPECT_NE(instance, nullptr);

    StatusCode result = instance->initialize(config_);
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

// =============================================================================
// Requirement Traceability Tests
// =============================================================================

/**
 * @test IR-SIF-06 Requirement Test
 * Verifies that sensor health information is provided to maintenance data system
 */
TEST_F(SensorHealthMaintenanceInterfaceTest, RequirementIRSIF06_SensorHealthToMaintenance) {
    // Setup
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    // Expect health data to be transmitted to maintenance system
    EXPECT_CALL(*mock_maintenance_, updateSystemHealth(_))
        .WillOnce(Return(StatusCode::SUCCESS));

    auto indicators = createNormalIndicators();
    StatusCode result = interface_->processHealthIndicators("AIRSPEED_PRIMARY", indicators);

    // Verify requirement: sensor health information provided to maintenance data system
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

/**
 * @test DR-SIF-04 Requirement Test
 * Verifies that sensor anomalies are logged for post-flight analysis
 */
TEST_F(SensorHealthMaintenanceInterfaceTest, RequirementDRSIF04_LogSensorAnomalies) {
    // Setup
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    MaintenanceMessage captured_message;
    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillOnce(DoAll(SaveArg<0>(&captured_message), Return(StatusCode::SUCCESS)));

    // Report anomaly
    StatusCode result = interface_->reportSensorAnomaly(
        "ALTITUDE_SENSOR",
        "SPIKE_DETECTED",
        "Altitude spike of 500ft detected",
        MaintenancePriority::ADVISORY);

    // Verify requirement: anomaly logged with details for post-flight analysis
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(captured_message.parameters.count("anomaly_type") > 0);
    EXPECT_TRUE(captured_message.timestamp != TimePoint());
}

/**
 * @test SR-SIF-07 Requirement Test
 * Verifies that sensor failures are annunciated within 500ms
 * (This test verifies the interface is capable of quick response)
 */
TEST_F(SensorHealthMaintenanceInterfaceTest, RequirementSRSIF07_FailureAnnunciationTiming) {
    interface_->initialize(config_);
    interface_->setMaintenanceInterface(mock_maintenance_);

    EXPECT_CALL(*mock_maintenance_, reportFault(_))
        .WillOnce(Return(StatusCode::SUCCESS));
    EXPECT_CALL(*mock_maintenance_, isHealthy()).WillRepeatedly(Return(true));

    auto start = std::chrono::steady_clock::now();

    auto report = createFailedReport();
    StatusCode result = interface_->processHealthReport("FAILED_SENSOR", report);

    auto end = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

    // Verify requirement: failure reported quickly (much less than 500ms)
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_LT(duration.count(), 100);  // Should be well under 100ms
}

