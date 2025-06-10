#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include "autopilot_flight_director.h"
#include "aircraft_configuration.h"

namespace ap {
namespace test {

/**
 * @brief Test suite for unauthorized interference prevention between autopilot functions
 * 
 * Tests the implementation of DO-178C Section 2.3 requirements for preventing
 * unauthorized interference between autopilot flight director and mode manager functions.
 * 
 * Key requirements tested:
 * - Logical partitioning per DO-178C Section 3.3
 * - Function isolation levels and access control
 * - Authorization token validation
 * - Memory protection and access controls
 * - Interference detection and violation logging
 * - Emergency override mechanisms
 */
class UnauthorizedInterferencePreventionTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration for testing
        config_.max_altitude = 45000.0;
        config_.max_speed = 500.0;
        config_.max_bank_angle = 30.0;
        config_.max_pitch_angle = 20.0;
        
        // Initialize autopilot flight director
        autopilot_ = std::make_unique<AutopilotFlightDirector>(config_);
        
        // Initialize the system
        ASSERT_EQ(StatusCode::OK, autopilot_->initialize());
        
        // Allow time for initialization
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    void TearDown() override {
        autopilot_.reset();
    }

    AircraftConfiguration config_;
    std::unique_ptr<AutopilotFlightDirector> autopilot_;
};

/**
 * @brief Test basic partition initialization and isolation level setup
 */
TEST_F(UnauthorizedInterferencePreventionTest, TestPartitionInitialization) {
    // Get partition health status to verify initialization
    auto partition_health = autopilot_->getPartitionHealthStatus();
    
    // Verify all critical partitions are healthy
    EXPECT_TRUE(partition_health[LogicalPartitionManager::FLIGHT_CRITICAL_CONTROL].is_responsive);
    EXPECT_TRUE(partition_health[LogicalPartitionManager::ENVELOPE_PROTECTION].is_responsive);
    EXPECT_TRUE(partition_health[LogicalPartitionManager::MODE_MANAGEMENT].is_responsive);
    
    // Verify partitioning certification evidence
    auto evidence = autopilot_->generatePartitioningCertificationEvidence();
    EXPECT_EQ("true", evidence["autopilot_partitioning_enabled"]);
    EXPECT_EQ("true", evidence["do178c_section_3_3_compliant"]);
    EXPECT_EQ("true", evidence["memory_isolation_active"]);
    EXPECT_EQ("true", evidence["privilege_escalation_prevented"]);
    
    std::cout << "✓ Partition initialization test passed" << std::endl;
}

/**
 * @brief Test function authorization token issuance and validation
 */
TEST_F(UnauthorizedInterferencePreventionTest, TestAuthorizationTokenValidation) {
    // Test valid authorization request
    FunctionAuthorizationToken token = autopilot_->requestModeEngagementAuthorization(
        AutopilotMode::ALTITUDE_HOLD,
        LogicalPartitionManager::FLIGHT_CRITICAL_CONTROL,
        "Test altitude hold engagement"
    );
    
    EXPECT_TRUE(token.is_valid);
    EXPECT_EQ(static_cast<uint32_t>(AutopilotMode::ALTITUDE_HOLD), token.function_id);
    EXPECT_EQ(FunctionIsolationLevel::FLIGHT_CRITICAL, token.required_isolation_level);
    EXPECT_EQ(PartitionPrivilege::CRITICAL_CONTROL, token.required_privilege);
    EXPECT_FALSE(token.authorization_reason.empty());
    
    // Test invalid authorization request (wrong partition)
    FunctionAuthorizationToken invalid_token = autopilot_->requestModeEngagementAuthorization(
        AutopilotMode::ALTITUDE_HOLD,
        LogicalPartitionManager::USER_INTERFACE,  // UI partition shouldn't access flight-critical functions
        "Invalid request from UI partition"
    );
    
    EXPECT_FALSE(invalid_token.is_valid);
    
    std::cout << "✓ Authorization token validation test passed" << std::endl;
}

/**
 * @brief Test unauthorized mode engagement prevention
 */
TEST_F(UnauthorizedInterferencePreventionTest, TestUnauthorizedModeEngagement) {
    // Test that unauthorized partition cannot engage flight-critical modes
    StatusCode result = autopilot_->enforceInterferencePrevention(
        LogicalPartitionManager::USER_INTERFACE,  // UI partition
        "mode_" + std::to_string(static_cast<int>(AutopilotMode::ALTITUDE_HOLD)),
        "mode_engagement"
    );
    
    EXPECT_EQ(StatusCode::ERROR_ACCESS_DENIED, result);
    
    // Test that authorized partition can engage modes
    result = autopilot_->enforceInterferencePrevention(
        LogicalPartitionManager::FLIGHT_CRITICAL_CONTROL,  // Flight control partition
        "mode_" + std::to_string(static_cast<int>(AutopilotMode::ALTITUDE_HOLD)),
        "mode_engagement"
    );
    
    EXPECT_EQ(StatusCode::OK, result);
    
    std::cout << "✓ Unauthorized mode engagement prevention test passed" << std::endl;
}

/**
 * @brief Test emergency override mechanism for go-around
 */
TEST_F(UnauthorizedInterferencePreventionTest, TestEmergencyOverrideMechanism) {
    // Test emergency override for go-around from envelope protection partition
    FunctionAuthorizationToken emergency_token = autopilot_->requestModeEngagementAuthorization(
        AutopilotMode::GO_AROUND,
        LogicalPartitionManager::ENVELOPE_PROTECTION,  // Envelope protection can trigger go-around
        "Emergency go-around due to terrain warning"
    );
    
    EXPECT_TRUE(emergency_token.is_valid);
    EXPECT_EQ(static_cast<uint32_t>(AutopilotMode::GO_AROUND), emergency_token.function_id);
    EXPECT_TRUE(emergency_token.authorization_reason.find("EMERGENCY_OVERRIDE") != std::string::npos);
    
    // Test that emergency override has time limits (should not allow repeated rapid overrides)
    std::this_thread::sleep_for(std::chrono::milliseconds(50));  // Short delay
    
    FunctionAuthorizationToken second_emergency_token = autopilot_->requestModeEngagementAuthorization(
        AutopilotMode::GO_AROUND,
        LogicalPartitionManager::ENVELOPE_PROTECTION,
        "Rapid second emergency attempt"
    );
    
    // Second emergency request should be denied due to timing restrictions
    EXPECT_FALSE(second_emergency_token.is_valid);
    
    std::cout << "✓ Emergency override mechanism test passed" << std::endl;
}

/**
 * @brief Test mode transition authorization validation
 */
TEST_F(UnauthorizedInterferencePreventionTest, TestModeTransitionAuthorization) {
    // Get valid authorization token for altitude hold
    FunctionAuthorizationToken token = autopilot_->requestModeEngagementAuthorization(
        AutopilotMode::ALTITUDE_HOLD,
        LogicalPartitionManager::MODE_MANAGEMENT,
        "Normal altitude hold engagement"
    );
    
    ASSERT_TRUE(token.is_valid);
    
    // Test valid mode transition authorization
    bool valid_transition = autopilot_->validateModeTransitionAuthorization(
        AutopilotMode::NONE,
        AutopilotMode::ALTITUDE_HOLD,
        token
    );
    
    EXPECT_TRUE(valid_transition);
    
    // Test invalid transition (wrong token function)
    bool invalid_transition = autopilot_->validateModeTransitionAuthorization(
        AutopilotMode::NONE,
        AutopilotMode::HEADING_HOLD,  // Different mode than token
        token
    );
    
    EXPECT_FALSE(invalid_transition);
    
    // Test expired token handling
    // Create a token and manually set expiration time to past
    FunctionAuthorizationToken expired_token = token;
    expired_token.expiration_time = std::chrono::steady_clock::now() - std::chrono::minutes(1);
    
    bool expired_transition = autopilot_->validateModeTransitionAuthorization(
        AutopilotMode::NONE,
        AutopilotMode::ALTITUDE_HOLD,
        expired_token
    );
    
    EXPECT_FALSE(expired_transition);
    
    std::cout << "✓ Mode transition authorization test passed" << std::endl;
}

/**
 * @brief Test interference pattern detection
 */
TEST_F(UnauthorizedInterferencePreventionTest, TestInterferencePatternDetection) {
    // Test rapid access pattern detection (potential timing-based interference)
    for (int i = 0; i < 5; i++) {
        StatusCode result = autopilot_->enforceInterferencePrevention(
            LogicalPartitionManager::MODE_MANAGEMENT,
            "mode_" + std::to_string(static_cast<int>(AutopilotMode::ALTITUDE_HOLD)),
            "mode_transition"
        );
        
        if (i < 3) {
            EXPECT_EQ(StatusCode::OK, result);  // First few should succeed
        } else {
            // Later attempts should be blocked due to rapid access pattern
            EXPECT_EQ(StatusCode::ERROR_ACCESS_DENIED, result);
        }
        
        // Small delay between attempts
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    
    std::cout << "✓ Interference pattern detection test passed" << std::endl;
}

/**
 * @brief Test privilege escalation prevention
 */
TEST_F(UnauthorizedInterferencePreventionTest, TestPrivilegeEscalationPrevention) {
    // Test that lower-privilege partition cannot access higher-privilege functions
    StatusCode result = autopilot_->enforceInterferencePrevention(
        LogicalPartitionManager::ANNUNCIATION,  // Lower privilege partition
        "mode_" + std::to_string(static_cast<int>(AutopilotMode::GO_AROUND)),  // Safety-critical function
        "unauthorized_access"
    );
    
    EXPECT_EQ(StatusCode::ERROR_ACCESS_DENIED, result);
    
    // Test that higher-privilege partition can access lower-privilege functions
    result = autopilot_->enforceInterferencePrevention(
        LogicalPartitionManager::FLIGHT_CRITICAL_CONTROL,  // Higher privilege
        "annunciation_update",  // Lower privilege function
        "valid_access"
    );
    
    EXPECT_EQ(StatusCode::OK, result);
    
    std::cout << "✓ Privilege escalation prevention test passed" << std::endl;
}

/**
 * @brief Test interference violation logging and audit trail
 */
TEST_F(UnauthorizedInterferencePreventionTest, TestViolationLoggingAndAuditTrail) {
    // Generate some violations
    autopilot_->enforceInterferencePrevention(
        LogicalPartitionManager::USER_INTERFACE,
        "mode_" + std::to_string(static_cast<int>(AutopilotMode::ALTITUDE_HOLD)),
        "unauthorized_attempt"
    );
    
    autopilot_->enforceInterferencePrevention(
        LogicalPartitionManager::PERFORMANCE_MONITORING,
        "mode_" + std::to_string(static_cast<int>(AutopilotMode::GO_AROUND)),
        "privilege_violation"
    );
    
    // Get audit log
    std::vector<std::string> audit_log = autopilot_->generateInterferenceAuditLog();
    
    EXPECT_FALSE(audit_log.empty());
    
    // Check that audit log contains violation entries
    bool found_violation = false;
    for (const auto& entry : audit_log) {
        if (entry.find("VIOLATION") != std::string::npos) {
            found_violation = true;
            break;
        }
    }
    
    EXPECT_TRUE(found_violation);
    
    // Check audit log contains status and metrics information
    bool found_status = false;
    bool found_metrics = false;
    for (const auto& entry : audit_log) {
        if (entry.find("[STATUS]") != std::string::npos) {
            found_status = true;
        }
        if (entry.find("[METRICS]") != std::string::npos) {
            found_metrics = true;
        }
    }
    
    EXPECT_TRUE(found_status);
    EXPECT_TRUE(found_metrics);
    
    std::cout << "✓ Violation logging and audit trail test passed" << std::endl;
}

/**
 * @brief Test memory protection and resource boundary validation
 */
TEST_F(UnauthorizedInterferencePreventionTest, TestMemoryProtectionAndResourceBoundaries) {
    // Get partition health status to check resource compliance
    auto partition_health = autopilot_->getPartitionHealthStatus();
    
    for (const auto& health_pair : partition_health) {
        const PartitionHealthStatus& health = health_pair.second;
        
        // Verify memory boundaries are enforced
        EXPECT_TRUE(health.memory_in_bounds);
        
        // Verify CPU time compliance
        EXPECT_TRUE(health.cpu_time_compliant);
        
        // Verify I/O rate compliance
        EXPECT_TRUE(health.io_rate_compliant);
        
        // Verify partition is responsive
        EXPECT_TRUE(health.is_responsive);
    }
    
    // Check that resource management is active in certification evidence
    auto evidence = autopilot_->generatePartitioningCertificationEvidence();
    EXPECT_EQ("true", evidence["do178c_resource_management_active"]);
    EXPECT_EQ("true", evidence["inter_partition_communication_validated"]);
    
    std::cout << "✓ Memory protection and resource boundaries test passed" << std::endl;
}

/**
 * @brief Test DO-178C compliance metrics and certification evidence
 */
TEST_F(UnauthorizedInterferencePreventionTest, TestDO178CComplianceEvidence) {
    // Generate certification evidence
    auto evidence = autopilot_->generatePartitioningCertificationEvidence();
    
    // Verify all required DO-178C compliance markers are present
    EXPECT_EQ("true", evidence["do178c_section_3_3_compliant"]);
    EXPECT_EQ("true", evidence["do178c_dal_allocation_enforced"]);
    EXPECT_EQ("true", evidence["do178c_resource_management_active"]);
    
    // Verify partition count and health metrics
    EXPECT_FALSE(evidence["total_critical_partitions"].empty());
    EXPECT_FALSE(evidence["critical_partitions_healthy"].empty());
    
    // Verify timing compliance evidence
    EXPECT_FALSE(evidence["mode_engagement_compliant"].empty());
    EXPECT_FALSE(evidence["pilot_override_compliant"].empty());
    EXPECT_FALSE(evidence["annunciation_compliant"].empty());
    
    // Verify interference prevention is documented
    EXPECT_EQ("true", evidence["autopilot_partitioning_enabled"]);
    EXPECT_EQ("true", evidence["privilege_escalation_prevented"]);
    
    // Verify timestamp is present for audit trail
    EXPECT_FALSE(evidence["certification_evidence_timestamp"].empty());
    
    std::cout << "✓ DO-178C compliance evidence test passed" << std::endl;
}

/**
 * @brief Test function call pattern monitoring
 */
TEST_F(UnauthorizedInterferencePreventionTest, TestFunctionCallPatternMonitoring) {
    // Trigger some function calls to generate patterns
    for (int i = 0; i < 10; i++) {
        autopilot_->enforceInterferencePrevention(
            LogicalPartitionManager::MODE_MANAGEMENT,
            "monitoring_function_" + std::to_string(i),
            "pattern_test"
        );
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    // Call pattern monitoring function
    StatusCode monitoring_result = autopilot_->monitorFunctionCallPatterns();
    EXPECT_EQ(StatusCode::OK, monitoring_result);
    
    // Check that monitoring is reflected in audit log
    auto audit_log = autopilot_->generateInterferenceAuditLog();
    
    bool found_stats = false;
    for (const auto& entry : audit_log) {
        if (entry.find("[STATS]") != std::string::npos) {
            found_stats = true;
            break;
        }
    }
    
    EXPECT_TRUE(found_stats);
    
    std::cout << "✓ Function call pattern monitoring test passed" << std::endl;
}

/**
 * @brief Integration test for complete unauthorized interference prevention workflow
 */
TEST_F(UnauthorizedInterferencePreventionTest, TestCompleteInterferencePreventionWorkflow) {
    std::cout << "\n=== Running Complete Unauthorized Interference Prevention Workflow Test ===" << std::endl;
    
    // Step 1: Request valid authorization
    FunctionAuthorizationToken valid_token = autopilot_->requestModeEngagementAuthorization(
        AutopilotMode::ALTITUDE_HOLD,
        LogicalPartitionManager::FLIGHT_CRITICAL_CONTROL,
        "Pilot-requested altitude hold engagement"
    );
    
    ASSERT_TRUE(valid_token.is_valid);
    std::cout << "✓ Step 1: Valid authorization token issued" << std::endl;
    
    // Step 2: Attempt authorized mode engagement
    StatusCode auth_result = autopilot_->engageModeWithPartitioning(AutopilotMode::ALTITUDE_HOLD, valid_token);
    EXPECT_EQ(StatusCode::OK, auth_result);
    std::cout << "✓ Step 2: Authorized mode engagement succeeded" << std::endl;
    
    // Step 3: Attempt unauthorized interference
    StatusCode unauth_result = autopilot_->enforceInterferencePrevention(
        LogicalPartitionManager::USER_INTERFACE,
        "mode_" + std::to_string(static_cast<int>(AutopilotMode::GO_AROUND)),
        "unauthorized_emergency_activation"
    );
    
    EXPECT_EQ(StatusCode::ERROR_ACCESS_DENIED, unauth_result);
    std::cout << "✓ Step 3: Unauthorized interference prevented" << std::endl;
    
    // Step 4: Verify violation was logged
    auto audit_log = autopilot_->generateInterferenceAuditLog();
    bool found_violation = false;
    for (const auto& entry : audit_log) {
        if (entry.find("UNAUTHORIZED_INTERFERENCE") != std::string::npos) {
            found_violation = true;
            break;
        }
    }
    
    EXPECT_TRUE(found_violation);
    std::cout << "✓ Step 4: Interference violation logged in audit trail" << std::endl;
    
    // Step 5: Verify system integrity
    auto partition_health = autopilot_->getPartitionHealthStatus();
    for (const auto& health_pair : partition_health) {
        EXPECT_TRUE(health_pair.second.is_responsive);
    }
    std::cout << "✓ Step 5: System integrity maintained after interference attempt" << std::endl;
    
    // Step 6: Verify certification evidence
    auto evidence = autopilot_->generatePartitioningCertificationEvidence();
    EXPECT_EQ("true", evidence["do178c_section_3_3_compliant"]);
    EXPECT_EQ("true", evidence["privilege_escalation_prevented"]);
    std::cout << "✓ Step 6: DO-178C certification evidence validated" << std::endl;
    
    std::cout << "✓ Complete unauthorized interference prevention workflow test PASSED" << std::endl;
}

} // namespace test
} // namespace ap