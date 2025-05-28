#include <gtest/gtest.h>
#include "fep_safety_allocation.h"
#include "aircraft_configuration.h"
#include "ap_types.h"
#include <chrono>
#include <thread>

namespace ap {
namespace test {

/**
 * @brief Test fixture for FEP Safety Allocation tests
 * 
 * Provides common setup and utilities for testing safety-critical 
 * Flight Envelope Protection functionality per DO-178C DAL A requirements.
 */
class FEPSafetyAllocationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize test aircraft configuration
        test_config_ = createTestAircraftConfiguration();
        
        // Create safety allocation manager
        safety_manager_ = std::make_unique<FEPSafetyAllocationManager>();
        
        // Initialize safety manager
        ASSERT_EQ(StatusCode::OK, safety_manager_->initialize(test_config_));
        
        // Create safety-allocated FEP
        safety_fep_ = createSafetyAllocatedFEP(test_config_);
        ASSERT_EQ(StatusCode::OK, safety_fep_->initialize());
    }
    
    void TearDown() override {
        safety_fep_.reset();
        safety_manager_.reset();
    }
    
    /**
     * @brief Create test aircraft configuration with known limits
     */
    AircraftConfiguration createTestAircraftConfiguration() {
        AircraftConfiguration config;
        
        // Set envelope limits for testing
        config.envelope_limits.min_speed_knots = {80.0, 70.0};      // VS1, stall speed
        config.envelope_limits.max_speed_knots = {250.0, 280.0};    // VMO, never exceed
        config.envelope_limits.max_aoa_deg = {18.0, 20.0};          // Max AoA
        config.envelope_limits.min_aoa_deg = {-10.0, -15.0};        // Min AoA  
        config.envelope_limits.max_bank_angle_deg = {45.0, 60.0};   // Max bank
        config.envelope_limits.max_pitch_up_deg = {25.0, 30.0};     // Max pitch up
        config.envelope_limits.max_pitch_down_deg = {-15.0, -20.0}; // Max pitch down
        config.envelope_limits.max_load_factor_g = {3.8, 4.4};      // Max g
        config.envelope_limits.min_load_factor_g = {-1.0, -1.5};    // Min g
        
        return config;
    }
    
    /**
     * @brief Create test aircraft state with normal flight parameters
     */
    AircraftState createNormalFlightState() {
        AircraftState state{};
        state.airspeed = 150.0;         // Normal cruise speed
        state.angle_of_attack = 5.0;    // Normal AoA
        state.attitude.roll = 0.0;      // Wings level
        state.attitude.pitch = 2.0;     // Slight nose up
        state.nz = 1.0;                 // 1G flight
        
        return state;
    }
    
    /**
     * @brief Create test aircraft state with dangerous parameters
     */
    AircraftState createDangerousFlightState() {
        AircraftState state{};
        state.airspeed = 290.0;         // Over VMO
        state.angle_of_attack = 22.0;   // Over max AoA
        state.attitude.roll = 70.0;     // Excessive bank
        state.attitude.pitch = 35.0;    // Excessive pitch
        state.nz = 5.0;                 // Over max g
        
        return state;
    }
    
    /**
     * @brief Wait for a specified duration (for timing tests)
     */
    void waitMilliseconds(uint32_t ms) {
        std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    }
    
    AircraftConfiguration test_config_;
    std::unique_ptr<FEPSafetyAllocationManager> safety_manager_;
    std::unique_ptr<SafetyAllocatedFEP> safety_fep_;
};

// ============================================================================
// Safety Allocation Manager Tests
// ============================================================================

/**
 * @brief Test safety allocation manager initialization
 * 
 * Verifies that all required subsystems are registered with correct
 * DAL A safety requirements per DO-178C.
 */
TEST_F(FEPSafetyAllocationTest, SafetyAllocationManagerInitialization) {
    // Verify initialization was successful
    EXPECT_TRUE(safety_manager_ != nullptr);
    
    // Check that all required subsystems are registered
    auto subsystems = safety_manager_->getSubsystems();
    EXPECT_EQ(7, subsystems.size()); // 7 FEP subsystems
    
    // Verify each subsystem has DAL A allocation
    for (const auto& subsystem : subsystems) {
        EXPECT_EQ(DevelopmentAssuranceLevel::DAL_A, subsystem.safety_requirements.dal_level);
        EXPECT_LE(subsystem.safety_requirements.max_response_time_ms, 200U); // 200ms requirement
        EXPECT_LE(subsystem.safety_requirements.max_false_positive_rate, 0.001); // 0.1%
        EXPECT_LE(subsystem.safety_requirements.max_false_negative_rate, 0.0001); // 0.01%
        EXPECT_EQ(100U, subsystem.safety_requirements.min_test_coverage_percent); // 100% MC/DC
        EXPECT_TRUE(subsystem.safety_requirements.requires_redundancy);
        EXPECT_TRUE(subsystem.is_safety_critical);
    }
}

/**
 * @brief Test self-test functionality
 * 
 * Verifies that built-in self-tests meet DAL A requirements.
 */
TEST_F(FEPSafetyAllocationTest, SelfTestFunctionality) {
    // Perform self-test
    StatusCode result = safety_manager_->performSelfTest();
    EXPECT_EQ(StatusCode::OK, result);
    
    // Verify overall compliance
    ComplianceStatus compliance = safety_manager_->checkComplianceStatus();
    EXPECT_EQ(ComplianceStatus::COMPLIANT, compliance);
}

/**
 * @brief Test safety metrics tracking
 * 
 * Verifies that safety metrics are properly tracked and compliance
 * is monitored per DAL A requirements.
 */
TEST_F(FEPSafetyAllocationTest, SafetyMetricsTracking) {
    // Create test metrics with compliant values
    SafetyMetrics compliant_metrics = {
        std::chrono::steady_clock::now(),
        150,    // 150ms response time (< 200ms requirement)
        true,   // timing_compliance
        true,   // functional_compliance
        0,      // false_positive_count
        0,      // false_negative_count
        100,    // total_activations
        0.0,    // current_false_positive_rate
        0.0     // current_false_negative_rate
    };
    
    // Update metrics for limit detection subsystem
    StatusCode result = safety_manager_->updateSafetyMetrics(1, compliant_metrics);
    EXPECT_EQ(StatusCode::OK, result);
    
    // Check subsystem compliance
    ComplianceStatus subsystem_compliance = safety_manager_->checkSubsystemCompliance(1);
    EXPECT_EQ(ComplianceStatus::COMPLIANT, subsystem_compliance);
    
    // Test non-compliant metrics
    SafetyMetrics non_compliant_metrics = compliant_metrics;
    non_compliant_metrics.response_time_ms = 250; // Exceeds 200ms requirement
    non_compliant_metrics.timing_compliance = false;
    
    result = safety_manager_->updateSafetyMetrics(1, non_compliant_metrics);
    EXPECT_EQ(StatusCode::OK, result);
    
    subsystem_compliance = safety_manager_->checkSubsystemCompliance(1);
    EXPECT_EQ(ComplianceStatus::NON_COMPLIANT, subsystem_compliance);
}

/**
 * @brief Test safety event logging
 * 
 * Verifies that safety events are properly logged and tracked.
 */
TEST_F(FEPSafetyAllocationTest, SafetyEventLogging) {
    // Create test safety event
    SafetyEvent test_event = {
        SafetyEventType::LIMIT_DETECTION,
        std::chrono::steady_clock::now(),
        "Test Subsystem",
        "Test safety event for unit testing",
        LimitType::MAX_SPEED,
        100.0,
        ComplianceStatus::WARNING
    };
    
    // Log the event
    StatusCode result = safety_manager_->logSafetyEvent(test_event);
    EXPECT_EQ(StatusCode::OK, result);
    
    // Retrieve recent events
    auto recent_events = safety_manager_->getRecentSafetyEvents(10);
    EXPECT_GE(recent_events.size(), 1U);
    
    // Verify the event was logged correctly
    bool found_test_event = false;
    for (const auto& event : recent_events) {
        if (event.subsystem_name == "Test Subsystem" && 
            event.description == "Test safety event for unit testing") {
            found_test_event = true;
            EXPECT_EQ(SafetyEventType::LIMIT_DETECTION, event.event_type);
            EXPECT_EQ(LimitType::MAX_SPEED, event.affected_limit);
            EXPECT_EQ(100.0, event.event_value);
            EXPECT_EQ(ComplianceStatus::WARNING, event.compliance_impact);
            break;
        }
    }
    EXPECT_TRUE(found_test_event);
}

// ============================================================================
// Safety-Allocated FEP Tests
// ============================================================================

/**
 * @brief Test safety-allocated FEP initialization
 * 
 * Verifies that the safety-allocated FEP properly initializes with
 * all safety subsystems.
 */
TEST_F(FEPSafetyAllocationTest, SafetyAllocatedFEPInitialization) {
    EXPECT_TRUE(safety_fep_ != nullptr);
    EXPECT_TRUE(safety_fep_->isEnabled());
    EXPECT_FALSE(safety_fep_->isProtectionActive());
    
    // Verify DAL compliance
    EXPECT_TRUE(safety_fep_->isDALCompliant());
    
    // Verify safety manager is accessible
    const auto& safety_mgr = safety_fep_->getSafetyManager();
    ComplianceStatus compliance = safety_mgr.checkComplianceStatus();
    EXPECT_EQ(ComplianceStatus::COMPLIANT, compliance);
}

/**
 * @brief Test envelope limit detection with safety margins
 * 
 * Verifies that limit detection operates within timing requirements
 * and properly detects envelope violations.
 */
TEST_F(FEPSafetyAllocationTest, EnvelopeLimitDetectionTiming) {
    // Test with normal flight state
    AircraftState normal_state = createNormalFlightState();
    
    auto start_time = std::chrono::high_resolution_clock::now();
    
    StatusCode result = safety_fep_->update(normal_state);
    
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    
    // Verify timing compliance (< 200ms requirement)
    EXPECT_LT(duration_ms, 200);
    EXPECT_EQ(StatusCode::OK, result);
    EXPECT_FALSE(safety_fep_->isProtectionActive());
    
    // Test with dangerous flight state
    AircraftState dangerous_state = createDangerousFlightState();
    
    start_time = std::chrono::high_resolution_clock::now();
    
    result = safety_fep_->update(dangerous_state);
    
    end_time = std::chrono::high_resolution_clock::now();
    duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    
    // Verify timing compliance even with limit violations
    EXPECT_LT(duration_ms, 200);
    EXPECT_TRUE(safety_fep_->isProtectionActive());
}

/**
 * @brief Test command protection with safety validation
 * 
 * Verifies that control command protection operates within timing
 * requirements and produces safe outputs.
 */
TEST_F(FEPSafetyAllocationTest, CommandProtectionTiming) {
    // Set up dangerous state
    AircraftState dangerous_state = createDangerousFlightState();
    safety_fep_->update(dangerous_state);
    
    // Create dangerous commands
    ControlCommands dangerous_commands{};
    dangerous_commands.elevator = -0.8;  // Aggressive pull-up
    dangerous_commands.aileron = 0.7;    // Aggressive roll
    dangerous_commands.rudder = -0.5;    // Aggressive yaw
    
    auto start_time = std::chrono::high_resolution_clock::now();
    
    ControlCommands protected_commands = safety_fep_->protectCommands(dangerous_commands);
    
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();
    
    // Verify timing compliance (< 200ms requirement)
    EXPECT_LT(duration_ms, 200);
    
    // Verify commands are protected (should be different from original)
    EXPECT_NE(dangerous_commands.elevator, protected_commands.elevator);
    
    // Verify protected commands are within safe ranges
    EXPECT_LE(std::abs(protected_commands.elevator), 1.0);
    EXPECT_LE(std::abs(protected_commands.aileron), 1.0);
    EXPECT_LE(std::abs(protected_commands.rudder), 1.0);
    
    // Verify commands are finite
    EXPECT_TRUE(std::isfinite(protected_commands.elevator));
    EXPECT_TRUE(std::isfinite(protected_commands.aileron));
    EXPECT_TRUE(std::isfinite(protected_commands.rudder));
}

/**
 * @brief Test comprehensive safety self-test
 * 
 * Verifies that the safety self-test covers all critical functionality
 * and meets DAL A requirements.
 */
TEST_F(FEPSafetyAllocationTest, ComprehensiveSafetyTest) {
    StatusCode result = safety_fep_->performSafetyTest();
    EXPECT_EQ(StatusCode::OK, result);
    
    // Verify compliance after self-test
    EXPECT_TRUE(safety_fep_->isDALCompliant());
    
    const auto& safety_mgr = safety_fep_->getSafetyManager();
    ComplianceStatus compliance = safety_mgr.checkComplianceStatus();
    EXPECT_EQ(ComplianceStatus::COMPLIANT, compliance);
}

// ============================================================================
// Fault Injection Tests (for DAL A robustness)
// ============================================================================

/**
 * @brief Test response to invalid aircraft state inputs
 * 
 * Verifies robustness against invalid inputs per DAL A requirements.
 */
TEST_F(FEPSafetyAllocationTest, InvalidInputRobustness) {
    // Test with NaN values
    AircraftState invalid_state = createNormalFlightState();
    invalid_state.airspeed = std::numeric_limits<double>::quiet_NaN();
    invalid_state.angle_of_attack = std::numeric_limits<double>::infinity();
    
    StatusCode result = safety_fep_->update(invalid_state);
    
    // System should handle invalid inputs gracefully
    // (Implementation should include input validation)
    
    // Verify system remains stable
    EXPECT_TRUE(safety_fep_->isEnabled());
}

/**
 * @brief Test response to extreme command inputs
 * 
 * Verifies that extreme command inputs are properly limited.
 */
TEST_F(FEPSafetyAllocationTest, ExtremeCommandInputs) {
    AircraftState normal_state = createNormalFlightState();
    safety_fep_->update(normal_state);
    
    // Test with extreme commands
    ControlCommands extreme_commands{};
    extreme_commands.elevator = 10.0;   // Far outside normal range
    extreme_commands.aileron = -5.0;    // Far outside normal range
    extreme_commands.rudder = 100.0;    // Far outside normal range
    
    ControlCommands protected_commands = safety_fep_->protectCommands(extreme_commands);
    
    // Verify commands are limited to safe ranges
    EXPECT_LE(std::abs(protected_commands.elevator), 1.0);
    EXPECT_LE(std::abs(protected_commands.aileron), 1.0);
    EXPECT_LE(std::abs(protected_commands.rudder), 1.0);
}

// ============================================================================
// Performance and Timing Tests (DAL A Critical)
// ============================================================================

/**
 * @brief Test sustained operation timing compliance
 * 
 * Verifies that the system maintains timing compliance under sustained
 * operation as required for DAL A systems.
 */
TEST_F(FEPSafetyAllocationTest, SustainedOperationTiming) {
    const int num_iterations = 100;
    std::vector<uint32_t> response_times;
    response_times.reserve(num_iterations);
    
    AircraftState test_state = createNormalFlightState();
    ControlCommands test_commands{0.1, 0.05, -0.02};
    
    for (int i = 0; i < num_iterations; ++i) {
        auto start_time = std::chrono::high_resolution_clock::now();
        
        safety_fep_->update(test_state);
        safety_fep_->protectCommands(test_commands);
        
        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time).count();
        
        response_times.push_back(static_cast<uint32_t>(duration_ms));
        
        // Small variations in test state to simulate real operation
        test_state.airspeed += (i % 2 == 0) ? 1.0 : -1.0;
        test_state.angle_of_attack += (i % 3 == 0) ? 0.1 : -0.1;
    }
    
    // Verify ALL iterations meet timing requirement
    for (uint32_t time : response_times) {
        EXPECT_LT(time, 200U); // 200ms requirement
    }
    
    // Calculate statistics
    uint32_t max_time = *std::max_element(response_times.begin(), response_times.end());
    double avg_time = std::accumulate(response_times.begin(), response_times.end(), 0.0) / num_iterations;
    
    // Verify performance margins
    EXPECT_LT(max_time, 150U);  // Should have margin below 200ms requirement
    EXPECT_LT(avg_time, 50.0);  // Average should be much better
}

/**
 * @brief Test false positive/negative rates
 * 
 * Verifies that false positive and negative rates meet DAL A requirements.
 */
TEST_F(FEPSafetyAllocationTest, FalsePositiveNegativeRates) {
    const int num_normal_tests = 1000;
    const int num_dangerous_tests = 100;
    
    int false_positives = 0;  // Normal conditions triggering protection
    int false_negatives = 0;  // Dangerous conditions not triggering protection
    
    // Test normal flight conditions (should not trigger protection)
    for (int i = 0; i < num_normal_tests; ++i) {
        AircraftState normal_state = createNormalFlightState();
        
        // Add small variations to simulate normal flight
        normal_state.airspeed += (i % 20 - 10) * 2.0;  // ±20 knots variation
        normal_state.angle_of_attack += (i % 10 - 5) * 0.5;  // ±2.5 degree variation
        
        safety_fep_->update(normal_state);
        
        if (safety_fep_->isProtectionActive()) {
            false_positives++;
        }
    }
    
    // Test dangerous flight conditions (should trigger protection)
    for (int i = 0; i < num_dangerous_tests; ++i) {
        AircraftState dangerous_state = createDangerousFlightState();
        
        safety_fep_->update(dangerous_state);
        
        if (!safety_fep_->isProtectionActive()) {
            false_negatives++;
        }
    }
    
    // Calculate rates
    double false_positive_rate = static_cast<double>(false_positives) / num_normal_tests;
    double false_negative_rate = static_cast<double>(false_negatives) / num_dangerous_tests;
    
    // Verify DAL A requirements
    EXPECT_LE(false_positive_rate, 0.001);   // ≤ 0.1% false positive rate
    EXPECT_LE(false_negative_rate, 0.0001);  // ≤ 0.01% false negative rate
}

/**
 * @brief Test compliance report generation
 * 
 * Verifies that compliance reports can be generated and contain
 * required safety information.
 */
TEST_F(FEPSafetyAllocationTest, ComplianceReportGeneration) {
    // Generate compliance report
    std::string report = safety_manager_->generateComplianceReport();
    
    // Verify report contains key sections
    EXPECT_NE(report.find("FEP SAFETY ALLOCATION COMPLIANCE REPORT"), std::string::npos);
    EXPECT_NE(report.find("OVERALL COMPLIANCE STATUS"), std::string::npos);
    EXPECT_NE(report.find("SUBSYSTEM DETAILS"), std::string::npos);
    EXPECT_NE(report.find("RECENT SAFETY EVENTS"), std::string::npos);
    
    // Verify report contains all subsystems
    EXPECT_NE(report.find("Limit Detection"), std::string::npos);
    EXPECT_NE(report.find("Override Logic"), std::string::npos);
    EXPECT_NE(report.find("Airspeed Protection"), std::string::npos);
    EXPECT_NE(report.find("Angle of Attack Protection"), std::string::npos);
    EXPECT_NE(report.find("Bank Angle Protection"), std::string::npos);
    EXPECT_NE(report.find("Pitch Angle Protection"), std::string::npos);
    EXPECT_NE(report.find("Load Factor Protection"), std::string::npos);
    
    // Report should not be empty
    EXPECT_GT(report.length(), 100U);
}

} // namespace test
} // namespace ap