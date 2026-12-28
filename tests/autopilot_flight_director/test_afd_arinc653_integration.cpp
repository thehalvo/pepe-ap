/**
 * @file test_afd_arinc653_integration.cpp
 * @brief Unit tests for AFD ARINC 653 Partition Integration (DR-AFDM-03)
 *
 * Tests verify compliance with DO-178C requirement DR-AFDM-03:
 * "The system shall implement software partitioning per ARINC 653
 *  if hosted on integrated modular avionics."
 */

#include <gtest/gtest.h>
#include "autopilot_flight_director.h"
#include "afd_arinc653_partition_adapter.h"
#include <chrono>
#include <condition_variable>
#include <future>
#include <thread>
#include <memory>

namespace ap {
namespace testing {

class AFD_ARINC653_IntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        config_.max_bank_angle_deg = 30.0;
        config_.max_pitch_up_deg = 25.0;
        config_.max_pitch_down_deg = 15.0;
        config_.vmo_kts = 350.0;
        config_.vne_kts = 380.0;
        config_.max_operating_altitude_ft = 45000.0;
        config_.stall_speed_clean_kts = 120.0;

        // Create AFD instance
        afd_ = std::make_unique<AutopilotFlightDirector>(config_);
        afd_->initialize();
    }

    void TearDown() override {
        afd_.reset();
    }

    // Create test aircraft state
    AircraftState createTestState() {
        AircraftState state;
        state.altitude = 35000.0;
        state.airspeed = 280.0;
        state.heading = 180.0;
        state.pitch = 2.0;
        state.roll = 0.0;
        state.vertical_speed = 0.0;
        state.angle_of_attack = 3.5;
        state.timestamp = std::chrono::steady_clock::now();
        return state;
    }

    // Create test control commands
    ControlCommands createTestCommands() {
        ControlCommands commands;
        commands.pitch_command = 0.0;
        commands.roll_command = 0.0;
        commands.yaw_command = 0.0;
        commands.throttle_command = 0.5;
        return commands;
    }

    AircraftConfiguration config_;
    std::unique_ptr<AutopilotFlightDirector> afd_;
};

// Test 1: ARINC 653 mode initialization in standalone mode
TEST_F(AFD_ARINC653_IntegrationTest, InitializeStandaloneMode) {
    // Initialize with ARINC 653 mode disabled
    StatusCode result = afd_->initializeARINC653Partitioning(false);
    EXPECT_EQ(result, StatusCode::OK);

    // Verify ARINC 653 mode is not enabled
    EXPECT_FALSE(afd_->isARINC653ModeEnabled());
}

// Test 2: ARINC 653 mode initialization in IMA mode
TEST_F(AFD_ARINC653_IntegrationTest, InitializeIMAMode) {
    // Initialize with ARINC 653 mode enabled
    StatusCode result = afd_->initializeARINC653Partitioning(true);
    EXPECT_EQ(result, StatusCode::OK);

    // Verify ARINC 653 mode is enabled
    EXPECT_TRUE(afd_->isARINC653ModeEnabled());
}

// Test 3: Mode engagement via ARINC 653 partitioned execution
TEST_F(AFD_ARINC653_IntegrationTest, ModeEngagementPartitioned) {
    // Initialize ARINC 653 mode
    StatusCode result = afd_->initializeARINC653Partitioning(true);
    ASSERT_EQ(result, StatusCode::OK);

    // Engage altitude hold mode via ARINC 653 execution
    result = afd_->engageModeARINC653(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(result, StatusCode::OK);

    // Verify mode is active
    EXPECT_TRUE(afd_->isModeActive(AutopilotMode::ALTITUDE_HOLD));
}

// Test 4: Pilot override via ARINC 653 partitioned execution
TEST_F(AFD_ARINC653_IntegrationTest, PilotOverridePartitioned) {
    // Initialize ARINC 653 mode
    StatusCode result = afd_->initializeARINC653Partitioning(true);
    ASSERT_EQ(result, StatusCode::OK);

    // Engage a mode first
    result = afd_->engageModeARINC653(AutopilotMode::ALTITUDE_HOLD);
    ASSERT_EQ(result, StatusCode::OK);

    // Create pilot override input
    ControlCommands pilot_input;
    pilot_input.pitch_command = 0.3;  // Significant pitch input
    pilot_input.roll_command = 0.2;   // Significant roll input
    pilot_input.yaw_command = 0.0;
    pilot_input.throttle_command = 0.5;

    AircraftState state = createTestState();

    // Process pilot override via ARINC 653 execution
    result = afd_->processPilotOverrideARINC653(pilot_input, state);
    EXPECT_EQ(result, StatusCode::OK);
}

// Test 5: Flight director guidance via ARINC 653 partitioned execution
TEST_F(AFD_ARINC653_IntegrationTest, FlightDirectorGuidancePartitioned) {
    // Initialize ARINC 653 mode
    StatusCode result = afd_->initializeARINC653Partitioning(true);
    ASSERT_EQ(result, StatusCode::OK);

    // Engage a mode
    result = afd_->engageModeARINC653(AutopilotMode::HEADING_HOLD);
    ASSERT_EQ(result, StatusCode::OK);

    AircraftState state = createTestState();
    ControlCommands guidance_output;

    // Execute flight director guidance via ARINC 653
    result = afd_->executeFlightDirectorGuidanceARINC653(state, guidance_output);
    EXPECT_EQ(result, StatusCode::OK);
}

// Test 6: Annunciation via ARINC 653 partitioned execution
TEST_F(AFD_ARINC653_IntegrationTest, AnnunciationPartitioned) {
    // Initialize ARINC 653 mode
    StatusCode result = afd_->initializeARINC653Partitioning(true);
    ASSERT_EQ(result, StatusCode::OK);

    // Execute annunciation via ARINC 653
    result = afd_->executeAnnunciationARINC653(AutopilotMode::ALTITUDE_HOLD, true, false);
    EXPECT_EQ(result, StatusCode::OK);
}

// Test 7: ARINC 653 compliance report generation
TEST_F(AFD_ARINC653_IntegrationTest, ComplianceReportGeneration) {
    // Initialize ARINC 653 mode
    StatusCode result = afd_->initializeARINC653Partitioning(true);
    ASSERT_EQ(result, StatusCode::OK);

    // Generate compliance report
    std::string report = afd_->generateARINC653ComplianceReport();

    // Verify report contains expected sections
    EXPECT_FALSE(report.empty());
    EXPECT_TRUE(report.find("DR-AFDM-03") != std::string::npos);
    EXPECT_TRUE(report.find("COMPLIANCE REPORT") != std::string::npos);
    EXPECT_NE(report.find("Host MPU Enforcement: NOT CONFIGURED"), std::string::npos);
}

// Test 8: ARINC 653 certification tests
TEST_F(AFD_ARINC653_IntegrationTest, CertificationTests) {
    // Initialize ARINC 653 mode
    StatusCode result = afd_->initializeARINC653Partitioning(true);
    ASSERT_EQ(result, StatusCode::OK);

    // Run certification tests
    bool tests_passed = afd_->performARINC653CertificationTests();

    // Certification tests should pass in a properly initialized system
    EXPECT_TRUE(tests_passed);
}

// Test 9: Fallback to non-partitioned mode when ARINC 653 disabled
TEST_F(AFD_ARINC653_IntegrationTest, FallbackToNonPartitioned) {
    // Initialize in standalone mode (ARINC 653 disabled)
    StatusCode result = afd_->initializeARINC653Partitioning(false);
    ASSERT_EQ(result, StatusCode::OK);

    // Mode engagement should still work via fallback path
    result = afd_->engageModeARINC653(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(result, StatusCode::OK);

    // Verify mode is active
    EXPECT_TRUE(afd_->isModeActive(AutopilotMode::ALTITUDE_HOLD));
}

// Test 10: Get ARINC 653 adapter reference
TEST_F(AFD_ARINC653_IntegrationTest, GetAdapterReference) {
    // Initialize ARINC 653 mode
    StatusCode result = afd_->initializeARINC653Partitioning(true);
    ASSERT_EQ(result, StatusCode::OK);

    // Get adapter reference
    AFD_ARINC653_PartitionAdapter* adapter = afd_->getARINC653Adapter();
    EXPECT_NE(adapter, nullptr);

    // Verify adapter is in ARINC 653 mode
    EXPECT_TRUE(adapter->isARINC653ModeEnabled());
}

// Test class for AFD ARINC 653 Partition Adapter specific tests
class AFD_ARINC653_AdapterTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        config_.max_bank_angle_deg = 30.0;
        config_.max_pitch_up_deg = 25.0;
        config_.max_pitch_down_deg = 15.0;
        config_.vmo_kts = 350.0;
        config_.vne_kts = 380.0;
        config_.max_operating_altitude_ft = 45000.0;
        config_.stall_speed_clean_kts = 120.0;

        // Create AFD instance
        afd_ = std::make_unique<AutopilotFlightDirector>(config_);
        afd_->initialize();

        // Create adapter
        adapter_ = std::make_unique<AFD_ARINC653_PartitionAdapter>(*afd_);
    }

    void TearDown() override {
        adapter_.reset();
        afd_.reset();
    }

    AircraftConfiguration config_;
    std::unique_ptr<AutopilotFlightDirector> afd_;
    std::unique_ptr<AFD_ARINC653_PartitionAdapter> adapter_;
};

// Test 11: Adapter initialization
TEST_F(AFD_ARINC653_AdapterTest, AdapterInitialization) {
    AFD_ARINC653_PartitionAdapter::Configuration config;
    config.enable_arinc653_mode = true;
    config.enable_temporal_partitioning = true;
    config.enable_spatial_partitioning = true;
    config.enable_health_monitoring = true;
    config.major_frame_duration = std::chrono::milliseconds(100);
    config.mode_management_budget = std::chrono::milliseconds(20);
    config.flight_director_budget = std::chrono::milliseconds(20);
    config.annunciation_budget = std::chrono::milliseconds(10);
    config.max_consecutive_deadline_misses = 3;
    config.message_validity_ms = 100;

    StatusCode result = adapter_->initialize(config);
    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_TRUE(adapter_->isARINC653ModeEnabled());
}

// Test 12: Mode command message structure
TEST_F(AFD_ARINC653_AdapterTest, ModeCommandMessageStructure) {
    ModeCommandMessage command;
    command.requested_mode = AutopilotMode::ALTITUDE_HOLD;
    command.source_partition_id = 1;
    command.sequence_number = 42;
    command.timestamp = std::chrono::steady_clock::now();
    command.requires_acknowledgment = true;
    command.priority = 1;
    command.checksum = 0;

    // Verify message structure is properly formed
    EXPECT_EQ(command.requested_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(command.source_partition_id, 1);
    EXPECT_EQ(command.sequence_number, 42);
    EXPECT_TRUE(command.requires_acknowledgment);
}

// Test 13: Mode status message structure
TEST_F(AFD_ARINC653_AdapterTest, ModeStatusMessageStructure) {
    ModeStatusMessage status;
    status.current_mode = AutopilotMode::HEADING_HOLD;
    status.armed_mode = AutopilotMode::ALTITUDE_HOLD;
    status.current_phase = FlightPhase::CRUISE;
    status.autopilot_engaged = true;
    status.flight_director_active = true;
    status.last_update = std::chrono::steady_clock::now();
    status.sequence_number = 100;
    status.checksum = 0;

    // Verify message structure is properly formed
    EXPECT_EQ(status.current_mode, AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(status.armed_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(status.current_phase, FlightPhase::CRUISE);
    EXPECT_TRUE(status.autopilot_engaged);
    EXPECT_TRUE(status.flight_director_active);
}

// Test 14: Aircraft state message structure
TEST_F(AFD_ARINC653_AdapterTest, AircraftStateMessageStructure) {
    AircraftStateMessage state;
    state.altitude_ft = 35000.0;
    state.airspeed_kts = 280.0;
    state.heading_deg = 180.0;
    state.pitch_deg = 2.0;
    state.roll_deg = 0.0;
    state.vertical_speed_fpm = 0.0;
    state.aoa_deg = 3.5;
    state.data_valid = true;
    state.timestamp = std::chrono::steady_clock::now();
    state.checksum = 0;

    // Verify message structure is properly formed
    EXPECT_DOUBLE_EQ(state.altitude_ft, 35000.0);
    EXPECT_DOUBLE_EQ(state.airspeed_kts, 280.0);
    EXPECT_DOUBLE_EQ(state.heading_deg, 180.0);
    EXPECT_TRUE(state.data_valid);
}

// Test 15: Partition health status
TEST_F(AFD_ARINC653_AdapterTest, PartitionHealthStatus) {
    AFD_ARINC653_PartitionAdapter::Configuration config;
    config.enable_arinc653_mode = true;
    config.enable_temporal_partitioning = true;
    config.enable_spatial_partitioning = true;
    config.enable_health_monitoring = true;
    config.major_frame_duration = std::chrono::milliseconds(100);
    config.mode_management_budget = std::chrono::milliseconds(20);
    config.flight_director_budget = std::chrono::milliseconds(20);
    config.annunciation_budget = std::chrono::milliseconds(10);
    config.max_consecutive_deadline_misses = 3;
    config.message_validity_ms = 100;

    StatusCode result = adapter_->initialize(config);
    ASSERT_EQ(result, StatusCode::OK);

    // Get partition health for MODE_MANAGEMENT
    AFDPartitionHealthStatus health =
        adapter_->getPartitionHealth(AFDPartitionType::MODE_MANAGEMENT);

    // Newly initialized partition should be healthy
    EXPECT_TRUE(health.is_healthy);
    EXPECT_EQ(health.partition_type, AFDPartitionType::MODE_MANAGEMENT);
    EXPECT_EQ(health.consecutive_deadline_misses, 0);
    EXPECT_EQ(health.consecutive_budget_overruns, 0);
}

// Test 16: Get all partition health statuses
TEST_F(AFD_ARINC653_AdapterTest, GetAllPartitionHealth) {
    AFD_ARINC653_PartitionAdapter::Configuration config;
    config.enable_arinc653_mode = true;
    config.enable_temporal_partitioning = true;
    config.enable_spatial_partitioning = true;
    config.enable_health_monitoring = true;
    config.major_frame_duration = std::chrono::milliseconds(100);
    config.mode_management_budget = std::chrono::milliseconds(20);
    config.flight_director_budget = std::chrono::milliseconds(20);
    config.annunciation_budget = std::chrono::milliseconds(10);
    config.max_consecutive_deadline_misses = 3;
    config.message_validity_ms = 100;

    StatusCode result = adapter_->initialize(config);
    ASSERT_EQ(result, StatusCode::OK);

    // Get all partition health statuses
    auto all_health = adapter_->getAllPartitionHealth();

    // Should have health status for all AFD partitions
    EXPECT_GT(all_health.size(), 0);

    // All partitions should be healthy after initialization
    for (const auto& [type, health] : all_health) {
        EXPECT_TRUE(health.is_healthy);
    }
}

// Test 17: Certification data retrieval
TEST_F(AFD_ARINC653_AdapterTest, CertificationDataRetrieval) {
    AFD_ARINC653_PartitionAdapter::Configuration config;
    config.enable_arinc653_mode = true;
    config.enable_temporal_partitioning = true;
    config.enable_spatial_partitioning = true;
    config.enable_health_monitoring = true;
    config.major_frame_duration = std::chrono::milliseconds(100);
    config.mode_management_budget = std::chrono::milliseconds(20);
    config.flight_director_budget = std::chrono::milliseconds(20);
    config.annunciation_budget = std::chrono::milliseconds(10);
    config.max_consecutive_deadline_misses = 3;
    config.message_validity_ms = 100;

    StatusCode result = adapter_->initialize(config);
    ASSERT_EQ(result, StatusCode::OK);

    // Get certification data
    AFDPartitionCertificationData cert_data = adapter_->getCertificationData();

    // Verify certification data is populated
    EXPECT_TRUE(cert_data.arinc653_mode_enabled);
    EXPECT_EQ(cert_data.total_budget_overruns, 0);
    EXPECT_EQ(cert_data.total_deadline_misses, 0);
    EXPECT_EQ(cert_data.message_integrity_failures, 0);
}

// Test 18: Execution context retrieval
TEST_F(AFD_ARINC653_AdapterTest, ExecutionContextRetrieval) {
    AFD_ARINC653_PartitionAdapter::Configuration config;
    config.enable_arinc653_mode = true;
    config.enable_temporal_partitioning = true;
    config.enable_spatial_partitioning = true;
    config.enable_health_monitoring = true;
    config.major_frame_duration = std::chrono::milliseconds(100);
    config.mode_management_budget = std::chrono::milliseconds(20);
    config.flight_director_budget = std::chrono::milliseconds(20);
    config.annunciation_budget = std::chrono::milliseconds(10);
    config.max_consecutive_deadline_misses = 3;
    config.message_validity_ms = 100;

    StatusCode result = adapter_->initialize(config);
    ASSERT_EQ(result, StatusCode::OK);

    // Get current execution context
    ARINC653ExecutionContext context = adapter_->getCurrentContext();

    // Context should be available (may not be active if not in a partition)
    // Just verify we can retrieve it without error
}

// Test 19: Mode engagement updates certification metrics
TEST_F(AFD_ARINC653_AdapterTest, ModeEngagementUpdatesCertificationMetrics) {
    AFD_ARINC653_PartitionAdapter::Configuration config;
    config.enable_arinc653_mode = true;
    config.enable_temporal_partitioning = true;
    config.enable_spatial_partitioning = true;
    config.enable_health_monitoring = true;
    config.major_frame_duration = std::chrono::milliseconds(100);
    config.mode_management_budget = std::chrono::milliseconds(20);
    config.flight_director_budget = std::chrono::milliseconds(20);
    config.annunciation_budget = std::chrono::milliseconds(10);
    config.max_consecutive_deadline_misses = 3;
    config.message_validity_ms = 100;

    StatusCode result = adapter_->initialize(config);
    ASSERT_EQ(result, StatusCode::OK);

    // Get initial certification data
    AFDPartitionCertificationData initial_cert = adapter_->getCertificationData();
    uint32_t initial_switches = initial_cert.total_partition_switches;

    // Execute mode engagement
    result = adapter_->executeModeEngagementPartitioned(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(result, StatusCode::OK);

    // Get updated certification data
    AFDPartitionCertificationData updated_cert = adapter_->getCertificationData();

    // Partition switches should have increased
    EXPECT_GT(updated_cert.total_partition_switches, initial_switches);
    const auto mode_health = adapter_->getPartitionHealth(AFDPartitionType::MODE_MANAGEMENT);
    EXPECT_GT(mode_health.metrics.context_switches, 0U);
    EXPECT_GT(mode_health.metrics.execution_time_allocated, 0U);
}

// Test 20: Compliance report contains required sections
TEST_F(AFD_ARINC653_AdapterTest, ComplianceReportContainsRequiredSections) {
    AFD_ARINC653_PartitionAdapter::Configuration config;
    config.enable_arinc653_mode = true;
    config.enable_temporal_partitioning = true;
    config.enable_spatial_partitioning = true;
    config.enable_health_monitoring = true;
    config.major_frame_duration = std::chrono::milliseconds(100);
    config.mode_management_budget = std::chrono::milliseconds(20);
    config.flight_director_budget = std::chrono::milliseconds(20);
    config.annunciation_budget = std::chrono::milliseconds(10);
    config.max_consecutive_deadline_misses = 3;
    config.message_validity_ms = 100;

    StatusCode result = adapter_->initialize(config);
    ASSERT_EQ(result, StatusCode::OK);

    // Generate compliance report
    std::string report = adapter_->generateComplianceReport();

    // Verify report contains required sections
    EXPECT_TRUE(report.find("CONFIGURATION STATUS") != std::string::npos);
    EXPECT_TRUE(report.find("PARTITION STATISTICS") != std::string::npos);
    EXPECT_TRUE(report.find("INTER-PARTITION COMMUNICATION") != std::string::npos);
    EXPECT_TRUE(report.find("PARTITION HEALTH STATUS") != std::string::npos);
    EXPECT_TRUE(report.find("DO-178C DAL B COMPLIANCE") != std::string::npos);
    EXPECT_TRUE(report.find("DR-AFDM-03") != std::string::npos);
    EXPECT_NE(report.find("Host MPU Enforcement: NOT CONFIGURED"), std::string::npos);
}

TEST_F(AFD_ARINC653_AdapterTest, ShutdownDrainsStandalonePartitionCallbacks) {
    AFD_ARINC653_PartitionAdapter::Configuration config;
    config.enable_arinc653_mode = false;
    ASSERT_EQ(adapter_->initialize(config), StatusCode::OK);

    std::mutex callback_mutex;
    std::condition_variable callback_entered;
    std::condition_variable callback_release;
    bool entered = false;
    bool release = false;
    StatusCode callback_result = StatusCode::ERROR_GENERAL;
    StatusCode shutdown_result = StatusCode::ERROR_GENERAL;

    std::thread callback_thread([&] {
        callback_result = adapter_->executePartitioned(
            AFDPartitionType::MODE_MANAGEMENT,
            [&] {
                std::unique_lock<std::mutex> lock(callback_mutex);
                entered = true;
                callback_entered.notify_one();
                callback_release.wait(lock, [&] { return release; });
                return StatusCode::OK;
            });
    });

    {
        std::unique_lock<std::mutex> lock(callback_mutex);
        callback_entered.wait(lock, [&] { return entered; });
    }

    std::promise<void> shutdown_started;
    std::promise<void> shutdown_finished;
    auto finished = shutdown_finished.get_future();
    std::thread shutdown_thread([&] {
        shutdown_started.set_value();
        shutdown_result = adapter_->shutdown();
        shutdown_finished.set_value();
    });
    shutdown_started.get_future().wait();
    EXPECT_EQ(finished.wait_for(std::chrono::milliseconds(5)),
              std::future_status::timeout);

    {
        std::lock_guard<std::mutex> lock(callback_mutex);
        release = true;
    }
    callback_release.notify_one();
    callback_thread.join();
    shutdown_thread.join();

    EXPECT_EQ(callback_result, StatusCode::OK);
    EXPECT_EQ(shutdown_result, StatusCode::OK);
}

} // namespace testing
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
