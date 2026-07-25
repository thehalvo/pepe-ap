#include <gtest/gtest.h>
#include "fep_arinc653_partition_adapter.h"
#include "flight_envelope_protection.h"
#include "fep_recovery_trajectory_optimizer.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include "arinc653_partition_manager.h"
#include <chrono>
#include <thread>

namespace ap {
namespace test {

class MockFEP : public FlightEnvelopeProtection {
public:
    MockFEP() : enabled_(true), protection_active_(false) {}

    StatusCode initialize() override { return StatusCode::SUCCESS; }
    StatusCode update(const AircraftState& state) override {
        current_state_ = state;
        return StatusCode::SUCCESS;
    }
    ControlCommands protectCommands(const ControlCommands& commands) override {
        last_protected_commands_ = commands;
        return commands;
    }
    void setEnabled(bool enabled) override { enabled_ = enabled; }
    bool isEnabled() const override { return enabled_; }
    bool isProtectionActive() const override { return protection_active_; }
    std::vector<EnvelopeLimit> getLimits() const override { return limits_; }
    ProtectionStatus getProtectionStatus(LimitType type) const override {
        ProtectionStatus status;
        return status;
    }
    StatusCode registerCoordinationCallback(ProtectionCoordinationCallback callback) override {
        return StatusCode::SUCCESS;
    }
    StatusCode notifyProtectionStatus(const ProtectionStatus& status) override {
        return StatusCode::SUCCESS;
    }
    StatusCode onAircraftConfigurationChange(const AircraftConfigurationChangeData& config_data) override {
        return StatusCode::SUCCESS;
    }
    StatusCode registerConfigurationChangeCallback(AircraftConfigurationChangeCallback callback) override {
        return StatusCode::SUCCESS;
    }
    AircraftConfigurationChangeData getCurrentConfiguration() const override {
        return AircraftConfigurationChangeData{};
    }
    bool isConfigurationChangeInterfaceActive() const override { return true; }

    void setProtectionActive(bool active) { protection_active_ = active; }
    AircraftState getLastState() const { return current_state_; }
    ControlCommands getLastProtectedCommands() const { return last_protected_commands_; }

private:
    bool enabled_;
    bool protection_active_;
    AircraftState current_state_;
    ControlCommands last_protected_commands_;
    std::vector<EnvelopeLimit> limits_;
};

class FEP_ARINC653_PartitionAdapterTest : public ::testing::Test {
protected:
    void SetUp() override {
        mock_fep_ = std::make_unique<MockFEP>();
        adapter_ = std::make_unique<FEP_ARINC653_PartitionAdapter>(*mock_fep_);
    }

    void TearDown() override {
        if (adapter_) {
            adapter_->shutdown();
        }
    }

    FEP_ARINC653_PartitionAdapter::Configuration createDefaultConfig() {
        FEP_ARINC653_PartitionAdapter::Configuration config;
        config.enable_arinc653_mode = true;
        config.enable_temporal_partitioning = true;
        config.enable_spatial_partitioning = true;
        config.enable_health_monitoring = true;
        config.enable_fcc_isolation = true;
        config.enable_independent_watchdog = true;
        config.major_frame_duration = std::chrono::milliseconds(100);
        config.envelope_monitoring_budget = std::chrono::milliseconds(10);
        config.protection_logic_budget = std::chrono::milliseconds(10);
        config.warning_generation_budget = std::chrono::milliseconds(5);
        config.max_consecutive_deadline_misses = 3;
        config.fcc_heartbeat_timeout_ms = 100;
        config.fep_watchdog_timeout_ms = 50;
        config.message_validity_ms = 50;
        return config;
    }

    std::unique_ptr<MockFEP> mock_fep_;
    std::unique_ptr<FEP_ARINC653_PartitionAdapter> adapter_;
};

TEST_F(FEP_ARINC653_PartitionAdapterTest, InitializationSuccess) {
    auto config = createDefaultConfig();
    StatusCode status = adapter_->initialize(config);
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(adapter_->isARINC653ModeEnabled());
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, InitializationAlreadyInitialized) {
    auto config = createDefaultConfig();
    StatusCode status = adapter_->initialize(config);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    status = adapter_->initialize(config);
    EXPECT_EQ(status, StatusCode::ALREADY_INITIALIZED);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, ShutdownSuccess) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    StatusCode status = adapter_->shutdown();
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_FALSE(adapter_->isARINC653ModeEnabled());
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, ShutdownNotInitialized) {
    StatusCode status = adapter_->shutdown();
    EXPECT_EQ(status, StatusCode::NOT_INITIALIZED);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, IndependentWatchdogInitialization) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    EXPECT_TRUE(adapter_->isWatchdogIndependent());

    WatchdogStatus status = adapter_->getWatchdogStatus();
    EXPECT_TRUE(status.enabled);
    EXPECT_EQ(status.timeout_ms, 50u);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, WatchdogKick) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    StatusCode status = adapter_->kickWatchdog();
    EXPECT_EQ(status, StatusCode::SUCCESS);

    WatchdogStatus watchdog_status = adapter_->getWatchdogStatus();
    EXPECT_GE(watchdog_status.kick_count, 1u);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, FCCIsolationEnable) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    StatusCode status = adapter_->enableFCCIsolation();
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_TRUE(adapter_->isOperatingIndependently());
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, FCCIsolationDisable) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);
    adapter_->enableFCCIsolation();

    StatusCode status = adapter_->disableFCCIsolation();
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_FALSE(adapter_->isOperatingIndependently());
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, FCCFailureHandling) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    FCCFailureNotification notification;
    notification.fcc_partition_id = 1;
    notification.error_code = 100;
    notification.error_description = "Test FCC failure";
    notification.failure_time = std::chrono::steady_clock::now();
    notification.requires_fep_isolation = true;

    StatusCode status = adapter_->handleFCCFailure(notification);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    EXPECT_TRUE(adapter_->isOperatingIndependently());
    EXPECT_FALSE(adapter_->isFCCPartitionHealthy());

    FEPPartitionIsolationStatus isolation_status = adapter_->getIsolationStatus();
    EXPECT_TRUE(isolation_status.fcc_failure_detected);
    EXPECT_TRUE(isolation_status.fep_operating_independently);
    EXPECT_EQ(isolation_status.fcc_failure_count, 1u);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, FCCHeartbeatRegistration) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    adapter_->enableFCCIsolation();
    EXPECT_TRUE(adapter_->isOperatingIndependently());

    adapter_->registerFCCHeartbeat();

    EXPECT_TRUE(adapter_->isFCCPartitionHealthy());
    EXPECT_FALSE(adapter_->isOperatingIndependently());
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, EnvelopeMonitoringPartitioned) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    AircraftState state;
    state.airspeed = 250.0;
    state.altitude = 10000.0;
    state.angle_of_attack = 5.0;
    state.attitude.pitch = 3.0;
    state.attitude.roll = 0.0;
    state.sensor_validity_flags = 0xFFFF;

    StatusCode status = adapter_->executeEnvelopeMonitoringPartitioned(state);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    AircraftState updated_state = mock_fep_->getLastState();
    EXPECT_DOUBLE_EQ(updated_state.airspeed, 250.0);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, ProtectionLogicPartitioned) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    ControlCommands commands;
    commands.pitch = 5.0;
    commands.roll = 10.0;
    commands.yaw = 0.0;

    ControlCommands protected_commands;
    StatusCode status = adapter_->executeProtectionLogicPartitioned(commands, protected_commands);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    EXPECT_DOUBLE_EQ(protected_commands.pitch, 5.0);
    EXPECT_DOUBLE_EQ(protected_commands.roll, 10.0);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, WarningGenerationPartitioned) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    std::vector<EnvelopeLimit> limits;
    EnvelopeLimit limit;
    limit.type = LimitType::MAX_BANK_ANGLE;
    limit.soft_limit = 25.0;
    limit.hard_limit = 30.0;
    limit.current_value = 28.0;
    limit.approaching = true;
    limit.exceeding = false;
    limits.push_back(limit);

    StatusCode status = adapter_->executeWarningGenerationPartitioned(limits);
    EXPECT_EQ(status, StatusCode::SUCCESS);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, SensorValidationPartitioned) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    FEPSensorDataMessage sensor_data;
    sensor_data.airspeed_kts = 250.0;
    sensor_data.altitude_ft = 10000.0;
    sensor_data.aoa_deg = 5.0;
    sensor_data.pitch_deg = 3.0;
    sensor_data.roll_deg = 0.0;
    sensor_data.vertical_speed_fpm = 500.0;
    sensor_data.load_factor_g = 1.0;
    sensor_data.data_valid = true;
    sensor_data.sequence_number = 1;

    const uint8_t* data_bytes = reinterpret_cast<const uint8_t*>(&sensor_data);
    uint32_t checksum = 0;
    size_t checksum_size = sizeof(sensor_data) - sizeof(uint32_t);
    for (size_t i = 0; i < checksum_size; ++i) {
        checksum = ((checksum << 5) + checksum) + data_bytes[i];
    }
    sensor_data.checksum = checksum;

    AircraftState validated_state;
    StatusCode status = adapter_->executeSensorValidationPartitioned(sensor_data, validated_state);
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_DOUBLE_EQ(validated_state.airspeed, 250.0);
    EXPECT_EQ(validated_state.sensor_validity_flags, 0xFFFFu);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, SensorValidationInvalidChecksum) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    FEPSensorDataMessage sensor_data;
    sensor_data.airspeed_kts = 250.0;
    sensor_data.data_valid = true;
    sensor_data.checksum = 12345;

    AircraftState validated_state;
    StatusCode status = adapter_->executeSensorValidationPartitioned(sensor_data, validated_state);
    EXPECT_EQ(status, StatusCode::INVALID_DATA);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, PartitionHealthTracking) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    AircraftState state;
    state.sensor_validity_flags = 0xFFFF;
    adapter_->executeEnvelopeMonitoringPartitioned(state);

    FEPPartitionHealthStatus health =
        adapter_->getPartitionHealth(FEPPartitionType::ENVELOPE_MONITORING);
    EXPECT_TRUE(health.is_healthy);
    EXPECT_EQ(health.partition_type, FEPPartitionType::ENVELOPE_MONITORING);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, AllPartitionHealthStatus) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    auto all_health = adapter_->getAllPartitionHealth();
    EXPECT_EQ(all_health.size(), 5u);

    EXPECT_TRUE(all_health.find(FEPPartitionType::ENVELOPE_MONITORING) != all_health.end());
    EXPECT_TRUE(all_health.find(FEPPartitionType::PROTECTION_LOGIC) != all_health.end());
    EXPECT_TRUE(all_health.find(FEPPartitionType::WARNING_GENERATION) != all_health.end());
    EXPECT_TRUE(all_health.find(FEPPartitionType::SENSOR_VALIDATION) != all_health.end());
    EXPECT_TRUE(all_health.find(FEPPartitionType::RECOVERY_TRAJECTORY) != all_health.end());
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, HealthCallbackInvocation) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    bool callback_invoked = false;
    FEPPartitionType callback_partition_type = FEPPartitionType::ENVELOPE_MONITORING;

    adapter_->registerHealthCallback(
        [&callback_invoked, &callback_partition_type](
            FEPPartitionType type, const FEPPartitionHealthStatus& status) {
            callback_invoked = true;
            callback_partition_type = type;
        });

    AircraftState state;
    state.sensor_validity_flags = 0xFFFF;
    adapter_->executeEnvelopeMonitoringPartitioned(state);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(callback_partition_type, FEPPartitionType::ENVELOPE_MONITORING);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, FCCFailureCallbackInvocation) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    bool callback_invoked = false;
    uint32_t callback_error_code = 0;

    adapter_->registerFCCFailureCallback(
        [&callback_invoked, &callback_error_code](const FCCFailureNotification& notification) {
            callback_invoked = true;
            callback_error_code = notification.error_code;
        });

    FCCFailureNotification notification;
    notification.fcc_partition_id = 1;
    notification.error_code = 500;
    notification.error_description = "Test failure";
    notification.failure_time = std::chrono::steady_clock::now();
    notification.requires_fep_isolation = true;

    adapter_->handleFCCFailure(notification);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(callback_error_code, 500u);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, CertificationDataGeneration) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    AircraftState state;
    state.sensor_validity_flags = 0xFFFF;
    adapter_->executeEnvelopeMonitoringPartitioned(state);
    adapter_->kickWatchdog();

    FEPPartitionCertificationData cert_data = adapter_->getCertificationData();
    EXPECT_TRUE(cert_data.arinc653_mode_enabled);
    EXPECT_TRUE(cert_data.fep_partition_independent);
    EXPECT_GE(cert_data.total_partition_switches, 1u);
    EXPECT_GE(cert_data.watchdog_kicks_total, 1u);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, ComplianceReportGeneration) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    adapter_->kickWatchdog();

    std::string report = adapter_->generateComplianceReport();
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("FEP ARINC 653 PARTITION ADAPTER"), std::string::npos);
    EXPECT_NE(report.find("DO-178C DAL A COMPLIANCE REPORT"), std::string::npos);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, DRFEP04ComplianceReport) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    std::string report = adapter_->generateDRFEP04ComplianceReport();
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("DR-FEP-04 COMPLIANCE REPORT"), std::string::npos);
    EXPECT_NE(report.find("FEP Protection Logic Independence"), std::string::npos);
    EXPECT_NE(report.find("Independent Watchdog Timer"), std::string::npos);
    EXPECT_NE(report.find("FCC Failure Isolation"), std::string::npos);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, IndependentOperationVerification) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    bool result = adapter_->verifyIndependentOperation();
    EXPECT_TRUE(result);

    EXPECT_FALSE(adapter_->isOperatingIndependently());
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, CertificationTestExecution) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    bool result = adapter_->performCertificationTests();
    EXPECT_TRUE(result);

    FEPPartitionCertificationData cert_data = adapter_->getCertificationData();
    EXPECT_TRUE(cert_data.fcc_isolation_verified);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, ExecutionContextTracking) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    AircraftState state;
    state.sensor_validity_flags = 0xFFFF;
    adapter_->executeEnvelopeMonitoringPartitioned(state);

    FEP_ARINC653ExecutionContext context = adapter_->getCurrentContext();
    EXPECT_EQ(context.partition_type, FEPPartitionType::ENVELOPE_MONITORING);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, ProtectionStatusWrite) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    FEPProtectionMessage status;
    status.protection_active = true;
    status.active_limit = LimitType::MAX_AOA;
    status.action = ProtectionAction::LIMIT_CONTROL_RANGE;
    status.protection_authority = 0.8;
    status.sequence_number = 1;

    StatusCode result = adapter_->writeProtectionStatus(status);
    EXPECT_EQ(result, StatusCode::SUCCESS);

    FEPPartitionCertificationData cert_data = adapter_->getCertificationData();
    EXPECT_GE(cert_data.inter_partition_messages_sent, 1u);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, SensorDataRead) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    FEPSensorDataMessage data;
    bool validity = false;

    StatusCode result = adapter_->readSensorData(data, validity);
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(validity);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, ApplicationErrorReporting) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    StatusCode status = adapter_->reportApplicationError(999, "Test error message");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    FEPPartitionCertificationData cert_data = adapter_->getCertificationData();
    bool found_error_log = false;
    for (const auto& log : cert_data.verification_logs) {
        if (log.find("999") != std::string::npos) {
            found_error_log = true;
            break;
        }
    }
    EXPECT_TRUE(found_error_log);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, PartitionModeChange) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    StatusCode status = adapter_->setPartitionMode(
        FEPPartitionType::ENVELOPE_MONITORING,
        autopilot::arinc653::PartitionOperatingMode::NORMAL);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    FEP_ARINC653ExecutionContext context = adapter_->getCurrentContext();
    EXPECT_EQ(context.operating_mode, autopilot::arinc653::PartitionOperatingMode::NORMAL);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, IsolationStatusDetails) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    FEPPartitionIsolationStatus status = adapter_->getIsolationStatus();
    EXPECT_TRUE(status.fep_partition_active);
    EXPECT_TRUE(status.fcc_partition_active);
    EXPECT_FALSE(status.isolation_enforced);
    EXPECT_FALSE(status.fcc_failure_detected);
    EXPECT_EQ(status.fcc_failure_count, 0u);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, MultipleFCCFailures) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    for (int i = 0; i < 5; ++i) {
        FCCFailureNotification notification;
        notification.fcc_partition_id = 1;
        notification.error_code = 100 + i;
        notification.error_description = "Test failure " + std::to_string(i);
        notification.failure_time = std::chrono::steady_clock::now();
        notification.requires_fep_isolation = true;

        adapter_->handleFCCFailure(notification);

        adapter_->registerFCCHeartbeat();
    }

    FEPPartitionCertificationData cert_data = adapter_->getCertificationData();
    EXPECT_EQ(cert_data.fcc_failures_survived, 5u);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, ARINC653ModeDisabled) {
    FEP_ARINC653_PartitionAdapter::Configuration config;
    config.enable_arinc653_mode = false;

    StatusCode status = adapter_->initialize(config);
    EXPECT_EQ(status, StatusCode::SUCCESS);
    EXPECT_FALSE(adapter_->isARINC653ModeEnabled());
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, FactoryFunction) {
    auto adapter = createFEPPartitionAdapter(*mock_fep_);
    EXPECT_NE(adapter, nullptr);

    auto config = createDefaultConfig();
    StatusCode status = adapter->initialize(config);
    EXPECT_EQ(status, StatusCode::SUCCESS);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, TimingAPIs) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    StatusCode status = adapter_->periodicWait();
    EXPECT_EQ(status, StatusCode::SUCCESS);

    status = adapter_->timedWait(std::chrono::milliseconds(10));
    EXPECT_EQ(status, StatusCode::SUCCESS);
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, IsolationWithFCCRecovery) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    FCCFailureNotification notification;
    notification.fcc_partition_id = 1;
    notification.error_code = 100;
    notification.error_description = "FCC failure";
    notification.failure_time = std::chrono::steady_clock::now();
    notification.requires_fep_isolation = true;

    adapter_->handleFCCFailure(notification);
    EXPECT_TRUE(adapter_->isOperatingIndependently());
    EXPECT_FALSE(adapter_->isFCCPartitionHealthy());

    adapter_->registerFCCHeartbeat();
    EXPECT_FALSE(adapter_->isOperatingIndependently());
    EXPECT_TRUE(adapter_->isFCCPartitionHealthy());
}

TEST_F(FEP_ARINC653_PartitionAdapterTest, FEPContinuesOperationDuringFCCFailure) {
    auto config = createDefaultConfig();
    adapter_->initialize(config);

    FCCFailureNotification notification;
    notification.fcc_partition_id = 1;
    notification.error_code = 100;
    notification.error_description = "FCC failure";
    notification.failure_time = std::chrono::steady_clock::now();
    notification.requires_fep_isolation = true;

    adapter_->handleFCCFailure(notification);
    EXPECT_TRUE(adapter_->isOperatingIndependently());

    AircraftState state;
    state.airspeed = 280.0;
    state.altitude = 12000.0;
    state.angle_of_attack = 8.0;
    state.sensor_validity_flags = 0xFFFF;

    StatusCode status = adapter_->executeEnvelopeMonitoringPartitioned(state);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    ControlCommands commands;
    commands.pitch = 10.0;
    ControlCommands protected_commands;
    status = adapter_->executeProtectionLogicPartitioned(commands, protected_commands);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    FEP_ARINC653ExecutionContext context = adapter_->getCurrentContext();
    EXPECT_TRUE(context.fcc_isolated);
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
