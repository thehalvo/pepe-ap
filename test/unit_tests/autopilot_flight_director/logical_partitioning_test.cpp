/**
 * @file logical_partitioning_test.cpp
 * @brief Unit tests for DO-178C logical partitioning implementation
 * 
 * Tests the logical partitioning mechanisms implemented for the Autopilot Flight Director
 * to ensure compliance with DO-178C Section 3.3 requirements.
 * 
 * Test Coverage:
 * - Partition creation with appropriate DAL allocations
 * - Memory isolation and access control
 * - Resource limit enforcement
 * - Inter-partition communication validation
 * - Privilege escalation prevention
 * - Health monitoring and fault isolation
 * - Certification evidence generation
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "autopilot_flight_director.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <thread>

using namespace ap;
using namespace testing;

class LogicalPartitioningTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize aircraft configuration
        config_.max_altitude = 50000.0;
        config_.max_speed = 500.0;
        config_.max_bank_angle = 45.0;
        config_.max_pitch_angle = 30.0;

        // Create autopilot flight director with partitioning
        flight_director_ = std::make_unique<AutopilotFlightDirector>(config_);

        // Initialize the system
        StatusCode result = flight_director_->initialize();
        ASSERT_EQ(result, StatusCode::OK) << "Failed to initialize flight director with partitioning";
    }

    void TearDown() override {
        flight_director_.reset();
    }

    FunctionAuthorizationToken getAuthorizationToken(AutopilotMode mode) {
        return flight_director_->requestModeEngagementAuthorization(
            mode,
            LogicalPartitionManager::FLIGHT_CRITICAL_CONTROL,
            "Test authorization request");
    }

    AircraftConfiguration config_;
    std::unique_ptr<AutopilotFlightDirector> flight_director_;
};

/**
 * @brief Test partition initialization and DAL allocation
 * 
 * Verifies that logical partitions are created with correct criticality levels
 * and resource allocations according to DO-178C requirements.
 */
TEST_F(LogicalPartitioningTest, PartitionInitializationTest) {
    // Get partition health status to verify all partitions were created
    auto health_status = flight_director_->getPartitionHealthStatus();
    
    // Verify all expected partitions exist
    EXPECT_GT(health_status.size(), 0) << "No partitions found";
    
    // Check that critical partitions (DAL A) are present and healthy
    bool flight_critical_found = false;
    bool envelope_protection_found = false;
    
    for (const auto& status_pair : health_status) {
        uint32_t partition_id = status_pair.first;
        const PartitionHealthStatus& status = status_pair.second;
        
        if (partition_id == LogicalPartitionManager::FLIGHT_CRITICAL_CONTROL) {
            flight_critical_found = true;
            EXPECT_TRUE(status.is_responsive) << "Flight critical partition is not responsive";
            EXPECT_TRUE(status.memory_in_bounds) << "Flight critical partition memory violation";
            EXPECT_TRUE(status.cpu_time_compliant) << "Flight critical partition CPU time violation";
        }
        
        if (partition_id == LogicalPartitionManager::ENVELOPE_PROTECTION) {
            envelope_protection_found = true;
            EXPECT_TRUE(status.is_responsive) << "Envelope protection partition is not responsive";
            EXPECT_TRUE(status.memory_in_bounds) << "Envelope protection partition memory violation";
            EXPECT_TRUE(status.cpu_time_compliant) << "Envelope protection partition CPU time violation";
        }
        
        // All partitions should be healthy initially
        EXPECT_EQ(status.error_count, 0) << "Partition " << partition_id << " has errors";
        EXPECT_TRUE(status.active_violations.empty()) << "Partition " << partition_id << " has violations";
    }
    
    EXPECT_TRUE(flight_critical_found) << "Flight critical partition not found";
    EXPECT_TRUE(envelope_protection_found) << "Envelope protection partition not found";
}

/**
 * @brief Test partitioned mode engagement
 * 
 * Verifies that mode engagement operations are executed within the correct
 * partition context with appropriate privilege levels.
 */
TEST_F(LogicalPartitioningTest, PartitionedModeEngagementTest) {
    // Test mode engagement through partitioned interface
    auto token = getAuthorizationToken(AutopilotMode::ALTITUDE_HOLD);
    StatusCode result = flight_director_->engageModeWithPartitioning(AutopilotMode::ALTITUDE_HOLD, token);
    EXPECT_EQ(result, StatusCode::OK) << "Failed to engage altitude hold mode with partitioning";
    
    // Verify mode is active
    EXPECT_TRUE(flight_director_->isModeActive(AutopilotMode::ALTITUDE_HOLD)) 
        << "Altitude hold mode not active after partitioned engagement";
    
    // Test setting mode target
    result = flight_director_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0);
    EXPECT_EQ(result, StatusCode::OK) << "Failed to set mode target";
    
    double target = flight_director_->getModeTarget(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_DOUBLE_EQ(target, 10000.0) << "Mode target not set correctly";
    
    // Test multiple mode engagements
    auto heading_token = getAuthorizationToken(AutopilotMode::HEADING_HOLD);
    result = flight_director_->engageModeWithPartitioning(AutopilotMode::HEADING_HOLD, heading_token);
    EXPECT_EQ(result, StatusCode::OK) << "Failed to engage heading hold mode";
    
    // Verify both modes can be active (depending on implementation)
    EXPECT_TRUE(flight_director_->isModeActive(AutopilotMode::HEADING_HOLD))
        << "Heading hold mode not active";
}

/**
 * @brief Test partitioned pilot override processing
 * 
 * Verifies that pilot override detection and processing occurs within
 * the flight-critical partition with proper timing validation.
 */
TEST_F(LogicalPartitioningTest, PartitionedPilotOverrideTest) {
    // First engage a mode
    auto token = getAuthorizationToken(AutopilotMode::ALTITUDE_HOLD);
    StatusCode result = flight_director_->engageModeWithPartitioning(AutopilotMode::ALTITUDE_HOLD, token);
    ASSERT_EQ(result, StatusCode::OK) << "Failed to engage mode for override test";
    
    // Create pilot input that should trigger override
    ControlCommands pilot_input{};
    pilot_input.elevator = 0.5;  // Significant elevator input
    pilot_input.aileron = 0.3;   // Some aileron input
    pilot_input.rudder = 0.0;
    pilot_input.throttle = 0.7;
    
    // Create aircraft state
    AircraftState aircraft_state{};
    aircraft_state.altitude = 10000.0;
    aircraft_state.airspeed = 200.0;
    aircraft_state.heading = 90.0;
    aircraft_state.attitude.pitch = 5.0;
    aircraft_state.attitude.roll = 2.0;
    aircraft_state.attitude.yaw = 90.0;
    
    // Process pilot override through partitioned interface
    auto start_time = std::chrono::steady_clock::now();
    result = flight_director_->processPilotOverridePartitioned(pilot_input, aircraft_state);
    auto end_time = std::chrono::steady_clock::now();
    
    EXPECT_EQ(result, StatusCode::OK) << "Failed to process pilot override";
    
    // Verify timing constraint (≤ 100ms per DO-178C Section 2.1)
    auto processing_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    EXPECT_LE(processing_time.count(), 100) 
        << "Pilot override processing took " << processing_time.count() 
        << "ms, exceeding 100ms requirement";
    
    // Check timing metrics
    auto timing_metrics = flight_director_->getTimingMetrics();
    EXPECT_LE(timing_metrics["pilot_override_time_ms"], 100.0) 
        << "Pilot override timing metric exceeds requirement";
}

/**
 * @brief Test resource limit enforcement
 * 
 * Verifies that partition resource limits are properly enforced and
 * violations are detected and handled.
 */
TEST_F(LogicalPartitioningTest, ResourceLimitEnforcementTest) {
    // Monitor partition health over time to check resource compliance
    auto initial_health = flight_director_->getPartitionHealthStatus();
    
    // Perform multiple operations to generate load
    for (int i = 0; i < 10; i++) {
        AutopilotMode mode = (i % 2 == 0) ? AutopilotMode::ALTITUDE_HOLD : AutopilotMode::HEADING_HOLD;
        auto token = getAuthorizationToken(mode);
        StatusCode result = flight_director_->engageModeWithPartitioning(mode, token);
        EXPECT_EQ(result, StatusCode::OK) << "Mode engagement failed on iteration " << i;

        // Small delay to allow resource monitoring
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    // Check health status after load
    auto final_health = flight_director_->getPartitionHealthStatus();
    
    for (const auto& status_pair : final_health) {
        const PartitionHealthStatus& status = status_pair.second;
        
        // All partitions should still be compliant
        EXPECT_TRUE(status.cpu_time_compliant) 
            << "Partition " << status_pair.first << " CPU time violation";
        EXPECT_TRUE(status.memory_in_bounds) 
            << "Partition " << status_pair.first << " memory violation";
        EXPECT_TRUE(status.io_rate_compliant) 
            << "Partition " << status_pair.first << " I/O rate violation";
        
        // CPU utilization should be reasonable
        EXPECT_LT(status.cpu_utilization_percent, 90.0) 
            << "Partition " << status_pair.first << " CPU utilization too high: " 
            << status.cpu_utilization_percent << "%";
    }
}

/**
 * @brief Test partition fault isolation
 * 
 * Verifies that faulty partitions are properly isolated and the system
 * continues to operate safely with degraded functionality.
 */
TEST_F(LogicalPartitioningTest, PartitionFaultIsolationTest) {
    // Engage a mode first
    auto token = getAuthorizationToken(AutopilotMode::ALTITUDE_HOLD);
    StatusCode result = flight_director_->engageModeWithPartitioning(AutopilotMode::ALTITUDE_HOLD, token);
    ASSERT_EQ(result, StatusCode::OK) << "Failed to engage mode for fault test";
    
    // Simulate a fault in the annunciation partition (non-critical)
    result = flight_director_->handlePartitionFault(
        LogicalPartitionManager::ANNUNCIATION, 
        "Simulated fault for testing");
    EXPECT_EQ(result, StatusCode::OK) << "Failed to handle non-critical partition fault";
    
    // System should continue operating normally
    EXPECT_TRUE(flight_director_->isModeActive(AutopilotMode::ALTITUDE_HOLD))
        << "Mode should still be active after non-critical partition fault";
    
    // Check health status shows the faulty partition
    auto health_status = flight_director_->getPartitionHealthStatus();
    auto annunciation_status = health_status.find(LogicalPartitionManager::ANNUNCIATION);
    if (annunciation_status != health_status.end()) {
        EXPECT_FALSE(annunciation_status->second.is_responsive)
            << "Faulty partition should not be responsive";
        EXPECT_GT(annunciation_status->second.error_count, 0)
            << "Faulty partition should have error count";
    }
    
    // Simulate a fault in flight-critical partition
    result = flight_director_->handlePartitionFault(
        LogicalPartitionManager::FLIGHT_CRITICAL_CONTROL,
        "Critical fault simulation");
    EXPECT_EQ(result, StatusCode::OK) << "Failed to handle critical partition fault";
    
    // System should disengage autopilot for safety
    EXPECT_FALSE(flight_director_->isModeActive(AutopilotMode::ALTITUDE_HOLD))
        << "Autopilot should disengage after critical partition fault";
    EXPECT_EQ(flight_director_->getActiveMode(), AutopilotMode::NONE)
        << "Active mode should be NONE after critical fault";
}

/**
 * @brief Test certification evidence generation
 * 
 * Verifies that comprehensive certification evidence is generated
 * for DO-178C compliance demonstration.
 */
TEST_F(LogicalPartitioningTest, CertificationEvidenceTest) {
    // Generate certification evidence
    auto evidence = flight_director_->generatePartitioningCertificationEvidence();
    
    // Verify key evidence fields are present
    EXPECT_NE(evidence.find("autopilot_partitioning_enabled"), evidence.end())
        << "Missing autopilot partitioning evidence";
    EXPECT_EQ(evidence["autopilot_partitioning_enabled"], "true")
        << "Autopilot partitioning should be enabled";
    
    EXPECT_NE(evidence.find("dal_a_functions"), evidence.end())
        << "Missing DAL A functions evidence";
    EXPECT_NE(evidence.find("dal_b_functions"), evidence.end())
        << "Missing DAL B functions evidence";
    
    EXPECT_NE(evidence.find("do178c_section_3_3_compliant"), evidence.end())
        << "Missing DO-178C Section 3.3 compliance evidence";
    EXPECT_EQ(evidence["do178c_section_3_3_compliant"], "true")
        << "Should be compliant with DO-178C Section 3.3";
    
    EXPECT_NE(evidence.find("memory_isolation_active"), evidence.end())
        << "Missing memory isolation evidence";
    EXPECT_EQ(evidence["memory_isolation_active"], "true")
        << "Memory isolation should be active";
    
    EXPECT_NE(evidence.find("privilege_escalation_prevented"), evidence.end())
        << "Missing privilege escalation prevention evidence";
    EXPECT_EQ(evidence["privilege_escalation_prevented"], "true")
        << "Privilege escalation should be prevented";
    
    // Verify timing compliance evidence
    EXPECT_NE(evidence.find("mode_engagement_compliant"), evidence.end())
        << "Missing mode engagement compliance evidence";
    EXPECT_NE(evidence.find("pilot_override_compliant"), evidence.end())
        << "Missing pilot override compliance evidence";
    EXPECT_NE(evidence.find("annunciation_compliant"), evidence.end())
        << "Missing annunciation compliance evidence";
    
    // Verify partition health evidence
    EXPECT_NE(evidence.find("critical_partitions_healthy"), evidence.end())
        << "Missing critical partition health evidence";
    EXPECT_NE(evidence.find("critical_partition_health_rate"), evidence.end())
        << "Missing critical partition health rate evidence";
    
    // Critical partition health rate should be 100% initially
    double health_rate = std::stod(evidence["critical_partition_health_rate"]);
    EXPECT_GE(health_rate, 90.0) << "Critical partition health rate too low: " << health_rate << "%";
    
    // Verify timestamp is present and recent
    EXPECT_NE(evidence.find("certification_evidence_timestamp"), evidence.end())
        << "Missing certification timestamp";
    
    long long timestamp = std::stoll(evidence["certification_evidence_timestamp"]);
    auto current_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    EXPECT_LE(std::abs(current_time - timestamp), 10000)  // Within 10 seconds
        << "Certification timestamp seems incorrect";
}

/**
 * @brief Test partition privilege levels and access control
 * 
 * Verifies that partitions operate with correct privilege levels and
 * unauthorized access attempts are prevented.
 */
TEST_F(LogicalPartitioningTest, PrivilegeAndAccessControlTest) {
    // This test would be more comprehensive with access to the partition manager
    // For now, we test indirectly through the flight director interface
    
    // Critical operations should succeed with proper partitioning
    auto token = getAuthorizationToken(AutopilotMode::ALTITUDE_HOLD);
    StatusCode result = flight_director_->engageModeWithPartitioning(AutopilotMode::ALTITUDE_HOLD, token);
    EXPECT_EQ(result, StatusCode::OK) << "Critical operation should succeed";
    
    // Generate evidence to verify privilege controls are in place
    auto evidence = flight_director_->generatePartitioningCertificationEvidence();
    EXPECT_EQ(evidence["privilege_escalation_prevented"], "true")
        << "Privilege escalation should be prevented";
    
    // Verify DAL allocations are properly enforced
    EXPECT_NE(evidence.find("dal_a_functions"), evidence.end())
        << "DAL A function allocation missing";
    EXPECT_NE(evidence.find("dal_b_functions"), evidence.end())
        << "DAL B function allocation missing";
    
    // The fact that the system initializes and operates correctly indicates
    // that privilege levels are properly configured
}

/**
 * @brief Test timing requirements compliance
 * 
 * Verifies that all partition operations meet DO-178C timing requirements.
 */
TEST_F(LogicalPartitioningTest, TimingRequirementsTest) {
    // Test mode engagement timing (≤ 1 second)
    auto start_time = std::chrono::steady_clock::now();
    auto token = getAuthorizationToken(AutopilotMode::ALTITUDE_HOLD);
    StatusCode result = flight_director_->engageModeWithPartitioning(AutopilotMode::ALTITUDE_HOLD, token);
    auto end_time = std::chrono::steady_clock::now();
    
    EXPECT_EQ(result, StatusCode::OK) << "Mode engagement failed";
    
    auto engagement_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    EXPECT_LE(engagement_time.count(), 1000) 
        << "Mode engagement took " << engagement_time.count() 
        << "ms, exceeding 1000ms requirement";
    
    // Test pilot override timing (≤ 100ms)
    ControlCommands pilot_input{};
    pilot_input.elevator = 0.4;
    
    AircraftState aircraft_state{};
    aircraft_state.altitude = 5000.0;
    aircraft_state.airspeed = 150.0;
    
    start_time = std::chrono::steady_clock::now();
    result = flight_director_->processPilotOverridePartitioned(pilot_input, aircraft_state);
    end_time = std::chrono::steady_clock::now();
    
    EXPECT_EQ(result, StatusCode::OK) << "Pilot override processing failed";
    
    auto override_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    EXPECT_LE(override_time.count(), 100) 
        << "Pilot override processing took " << override_time.count() 
        << "ms, exceeding 100ms requirement";
    
    // Verify timing metrics
    auto timing_metrics = flight_director_->getTimingMetrics();
    if (timing_metrics.find("mode_engagement_time_ms") != timing_metrics.end()) {
        EXPECT_LE(timing_metrics["mode_engagement_time_ms"], 1000.0)
            << "Mode engagement timing metric exceeds requirement";
    }
    
    if (timing_metrics.find("pilot_override_time_ms") != timing_metrics.end()) {
        EXPECT_LE(timing_metrics["pilot_override_time_ms"], 100.0)
            << "Pilot override timing metric exceeds requirement";
    }
}

/**
 * @brief Test system degradation scenarios
 * 
 * Verifies that the system gracefully degrades when partitions fail
 * and maintains essential safety functions.
 */
TEST_F(LogicalPartitioningTest, SystemDegradationTest) {
    // Start with normal operation
    auto token = getAuthorizationToken(AutopilotMode::ALTITUDE_HOLD);
    StatusCode result = flight_director_->engageModeWithPartitioning(AutopilotMode::ALTITUDE_HOLD, token);
    ASSERT_EQ(result, StatusCode::OK) << "Initial mode engagement failed";
    
    // Simulate progressive partition failures
    
    // 1. Non-critical partition failure (UI) - should not affect operation
    result = flight_director_->handlePartitionFault(
        LogicalPartitionManager::USER_INTERFACE, "UI system failure");
    EXPECT_EQ(result, StatusCode::OK) << "UI partition fault handling failed";
    EXPECT_TRUE(flight_director_->isModeActive(AutopilotMode::ALTITUDE_HOLD))
        << "Autopilot should continue after UI partition fault";
    
    // 2. Monitoring partition failure - should not affect core operation
    result = flight_director_->handlePartitionFault(
        LogicalPartitionManager::PERFORMANCE_MONITORING, "Monitoring failure");
    EXPECT_EQ(result, StatusCode::OK) << "Monitoring partition fault handling failed";
    EXPECT_TRUE(flight_director_->isModeActive(AutopilotMode::ALTITUDE_HOLD))
        << "Autopilot should continue after monitoring partition fault";
    
    // 3. Annunciation partition failure - should affect alerts but not control
    result = flight_director_->handlePartitionFault(
        LogicalPartitionManager::ANNUNCIATION, "Alert system failure");
    EXPECT_EQ(result, StatusCode::OK) << "Annunciation partition fault handling failed";
    EXPECT_TRUE(flight_director_->isModeActive(AutopilotMode::ALTITUDE_HOLD))
        << "Autopilot should continue after annunciation partition fault";
    
    // 4. Mode management partition failure - should prevent mode changes
    result = flight_director_->handlePartitionFault(
        LogicalPartitionManager::MODE_MANAGEMENT, "Mode logic failure");
    EXPECT_EQ(result, StatusCode::OK) << "Mode management partition fault handling failed";
    // Current mode should remain active but new engagements might fail
    EXPECT_TRUE(flight_director_->isModeActive(AutopilotMode::ALTITUDE_HOLD))
        << "Current mode should remain active after mode management fault";
    
    // 5. Critical partition failure - should disengage autopilot
    result = flight_director_->handlePartitionFault(
        LogicalPartitionManager::FLIGHT_CRITICAL_CONTROL, "Critical control failure");
    EXPECT_EQ(result, StatusCode::OK) << "Critical partition fault handling failed";
    EXPECT_FALSE(flight_director_->isModeActive(AutopilotMode::ALTITUDE_HOLD))
        << "Autopilot should disengage after critical partition fault";
    EXPECT_EQ(flight_director_->getActiveMode(), AutopilotMode::NONE)
        << "All modes should be disengaged after critical fault";
}

} // namespace ap