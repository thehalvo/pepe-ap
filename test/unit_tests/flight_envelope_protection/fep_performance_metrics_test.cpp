#include "fep_performance_metrics.h"
#include "aircraft_configuration.h"
#include "logger.h"
#include <gtest/gtest.h>
#include <chrono>
#include <thread>

namespace ap {
namespace test {

class FEPPerformanceMetricsTest : public ::testing::Test {
protected:
    void SetUp() override {
        aircraft_config_ = AircraftConfiguration{};
        metrics_collector_ = createFEPPerformanceCollector();
        performance_monitor_ = createFEPPerformanceMonitor(metrics_collector_);
        
        ASSERT_EQ(metrics_collector_->initialize(), StatusCode::OK);
        ASSERT_EQ(performance_monitor_->initialize(), StatusCode::OK);
        
        // Setup test aircraft state
        test_state_.airspeed = 250.0;
        test_state_.altitude = 10000.0;
        test_state_.angle_of_attack = 5.0;
        test_state_.bank_angle = 0.0;
        test_state_.attitude.pitch = 3.0;
        test_state_.load_factor_g = 1.0;
        
        // Setup test control commands
        test_commands_.elevator = 0.1;
        test_commands_.aileron = 0.0;
        test_commands_.rudder = 0.0;
        test_commands_.throttle = 0.5;
    }
    
    void TearDown() override {
        metrics_collector_->clearMetrics();
    }
    
    AircraftConfiguration aircraft_config_;
    std::shared_ptr<FEPPerformanceMetricsCollector> metrics_collector_;
    std::unique_ptr<FEPPerformanceMonitor> performance_monitor_;
    AircraftState test_state_;
    ControlCommands test_commands_;
};

// Test FEPPerformanceMetricsCollector Basic Functionality

TEST_F(FEPPerformanceMetricsTest, InitializationTest) {
    auto collector = std::make_shared<FEPPerformanceMetricsCollector>();
    EXPECT_EQ(collector->initialize(), StatusCode::OK);
    
    auto stats = collector->getPerformanceStatistics();
    EXPECT_EQ(stats.total_engagements, 0);
    EXPECT_EQ(stats.successful_engagements, 0);
    EXPECT_EQ(stats.failed_engagements, 0);
    
    auto compliance = collector->getCurrentSafetyCompliance();
    EXPECT_TRUE(compliance.dal_a_compliance);
    EXPECT_TRUE(compliance.timing_compliance);
    EXPECT_TRUE(compliance.functional_compliance);
    EXPECT_EQ(compliance.overall_compliance_status, ComplianceStatus::COMPLIANT);
}

TEST_F(FEPPerformanceMetricsTest, StartEngagementTrackingTest) {
    uint64_t event_id = metrics_collector_->startEngagementTracking(
        FEPEngagementType::AOA_PROTECTION, test_state_, test_commands_);
    
    EXPECT_GT(event_id, 0);
    
    FEPEngagementEvent event = metrics_collector_->getEngagementEvent(event_id);
    EXPECT_EQ(event.event_id, event_id);
    EXPECT_EQ(event.engagement_type, FEPEngagementType::AOA_PROTECTION);
    EXPECT_EQ(event.phase, EngagementPhase::DETECTION);
    EXPECT_FALSE(event.engagement_successful); // Not completed yet
    
    auto stats = metrics_collector_->getPerformanceStatistics();
    EXPECT_EQ(stats.total_engagements, 1);
}

TEST_F(FEPPerformanceMetricsTest, UpdateEngagementPhaseTest) {
    uint64_t event_id = metrics_collector_->startEngagementTracking(
        FEPEngagementType::AIRSPEED_PROTECTION, test_state_, test_commands_);
    
    // Test phase progression
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    EXPECT_EQ(metrics_collector_->updateEngagementPhase(
        event_id, EngagementPhase::WARNING, test_state_), StatusCode::OK);

    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    EXPECT_EQ(metrics_collector_->updateEngagementPhase(
        event_id, EngagementPhase::OVERRIDE, test_state_), StatusCode::OK);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    
    EXPECT_EQ(metrics_collector_->updateEngagementPhase(
        event_id, EngagementPhase::RECOVERY, test_state_), StatusCode::OK);
    
    FEPEngagementEvent event = metrics_collector_->getEngagementEvent(event_id);
    EXPECT_EQ(event.phase, EngagementPhase::RECOVERY);
    EXPECT_GT(event.timing_metrics.detection_to_warning_ms, 0);
    EXPECT_GT(event.timing_metrics.warning_to_override_ms, 0);
    EXPECT_GT(event.timing_metrics.override_to_recovery_ms, 0);
    EXPECT_GT(event.timing_metrics.total_engagement_time_ms, 0);
}

TEST_F(FEPPerformanceMetricsTest, RecordLimitViolationTest) {
    uint64_t event_id = metrics_collector_->startEngagementTracking(
        FEPEngagementType::AOA_PROTECTION, test_state_, test_commands_);
    
    double violation_value = 18.0; // degrees AoA
    double limit_value = 15.0;     // max safe AoA
    
    EXPECT_EQ(metrics_collector_->recordLimitViolation(
        event_id, LimitType::MAX_AOA, violation_value, limit_value), StatusCode::OK);
    
    FEPEngagementEvent event = metrics_collector_->getEngagementEvent(event_id);
    EXPECT_EQ(event.violation_metrics.limit_type, LimitType::MAX_AOA);
    EXPECT_TRUE(event.violation_metrics.limit_exceeded);
    EXPECT_DOUBLE_EQ(event.violation_metrics.violation_magnitude, 3.0);
    EXPECT_DOUBLE_EQ(event.violation_metrics.max_violation_value, 18.0);
    EXPECT_DOUBLE_EQ(event.violation_metrics.violation_percentage, 20.0); // (18/15 - 1) * 100
}

TEST_F(FEPPerformanceMetricsTest, RecordControlOverrideTest) {
    uint64_t event_id = metrics_collector_->startEngagementTracking(
        FEPEngagementType::PITCH_ANGLE_PROTECTION, test_state_, test_commands_);
    
    ControlCommands protected_commands = test_commands_;
    protected_commands.elevator = -0.2; // Override with nose-down command
    
    EXPECT_EQ(metrics_collector_->recordControlOverride(
        event_id, protected_commands), StatusCode::OK);
    
    FEPEngagementEvent event = metrics_collector_->getEngagementEvent(event_id);
    EXPECT_DOUBLE_EQ(event.override_metrics.original_elevator_command, 0.1);
    EXPECT_DOUBLE_EQ(event.override_metrics.protected_elevator_command, -0.2);
    EXPECT_DOUBLE_EQ(event.override_metrics.elevator_override_magnitude, 0.3);
    EXPECT_TRUE(event.override_metrics.override_active);
}

TEST_F(FEPPerformanceMetricsTest, RecordAccuracyMetricsTest) {
    uint64_t event_id = metrics_collector_->startEngagementTracking(
        FEPEngagementType::AOA_PROTECTION, test_state_, test_commands_);
    
    AccuracyTrackingMetrics accuracy_metrics = {};
    accuracy_metrics.aoa_accuracy_error_degrees = 0.3;  // Within ±0.5° requirement
    accuracy_metrics.airspeed_accuracy_error_knots = 2.0; // Within ±3 knots requirement
    accuracy_metrics.bank_angle_accuracy_error_degrees = 1.5; // Within ±2° requirement
    accuracy_metrics.pitch_angle_accuracy_error_degrees = 1.0; // Within ±2° requirement
    accuracy_metrics.load_factor_accuracy_error_g = 0.05; // Within ±0.1g requirement
    
    EXPECT_EQ(metrics_collector_->recordAccuracyMetrics(
        event_id, accuracy_metrics), StatusCode::OK);
    
    FEPEngagementEvent event = metrics_collector_->getEngagementEvent(event_id);
    EXPECT_TRUE(event.accuracy_metrics.meets_accuracy_requirements);
    EXPECT_EQ(event.accuracy_metrics.accuracy_violations_count, 0);
}

TEST_F(FEPPerformanceMetricsTest, AccuracyRequirementsViolationTest) {
    uint64_t event_id = metrics_collector_->startEngagementTracking(
        FEPEngagementType::AOA_PROTECTION, test_state_, test_commands_);
    
    AccuracyTrackingMetrics accuracy_metrics = {};
    accuracy_metrics.aoa_accuracy_error_degrees = 0.8;  // Exceeds ±0.5° requirement
    accuracy_metrics.airspeed_accuracy_error_knots = 1.0; // Within requirements
    accuracy_metrics.bank_angle_accuracy_error_degrees = 1.0; // Within requirements
    accuracy_metrics.pitch_angle_accuracy_error_degrees = 1.0; // Within requirements
    accuracy_metrics.load_factor_accuracy_error_g = 0.05; // Within requirements
    
    EXPECT_EQ(metrics_collector_->recordAccuracyMetrics(
        event_id, accuracy_metrics), StatusCode::OK);
    
    FEPEngagementEvent event = metrics_collector_->getEngagementEvent(event_id);
    EXPECT_FALSE(event.accuracy_metrics.meets_accuracy_requirements);
    EXPECT_GT(event.accuracy_metrics.accuracy_violations_count, 0);
}

TEST_F(FEPPerformanceMetricsTest, CompleteEngagementTest) {
    uint64_t event_id = metrics_collector_->startEngagementTracking(
        FEPEngagementType::BANK_ANGLE_PROTECTION, test_state_, test_commands_);
    
    EXPECT_EQ(metrics_collector_->completeEngagement(
        event_id, true, "Successful protection engagement"), StatusCode::OK);
    
    FEPEngagementEvent event = metrics_collector_->getEngagementEvent(event_id);
    EXPECT_TRUE(event.engagement_successful);
    EXPECT_EQ(event.engagement_result, StatusCode::OK);
    EXPECT_EQ(event.engagement_description, "Successful protection engagement");
    
    auto stats = metrics_collector_->getPerformanceStatistics();
    EXPECT_EQ(stats.successful_engagements, 1);
    EXPECT_EQ(stats.failed_engagements, 0);
}

TEST_F(FEPPerformanceMetricsTest, TimingComplianceTest) {
    uint64_t event_id = metrics_collector_->startEngagementTracking(
        FEPEngagementType::OVERSPEED_PREVENTION, test_state_, test_commands_);
    
    // Simulate fast response (should meet 200ms requirement)
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    EXPECT_EQ(metrics_collector_->updateEngagementPhase(
        event_id, EngagementPhase::WARNING, test_state_), StatusCode::OK);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    
    EXPECT_EQ(metrics_collector_->updateEngagementPhase(
        event_id, EngagementPhase::OVERRIDE, test_state_), StatusCode::OK);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    
    EXPECT_EQ(metrics_collector_->updateEngagementPhase(
        event_id, EngagementPhase::RECOVERY, test_state_), StatusCode::OK);
    
    EXPECT_EQ(metrics_collector_->completeEngagement(event_id, true), StatusCode::OK);
    
    FEPEngagementEvent event = metrics_collector_->getEngagementEvent(event_id);
    EXPECT_TRUE(event.timing_metrics.meets_200ms_requirement);
    EXPECT_LT(event.timing_metrics.total_engagement_time_ms, 200);
    
    EXPECT_TRUE(metrics_collector_->meets200msRequirement());
}

TEST_F(FEPPerformanceMetricsTest, TimingViolationTest) {
    uint64_t event_id = metrics_collector_->startEngagementTracking(
        FEPEngagementType::STALL_PREVENTION, test_state_, test_commands_);
    
    // Simulate slow response (should violate 200ms requirement)
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    
    EXPECT_EQ(metrics_collector_->updateEngagementPhase(
        event_id, EngagementPhase::RECOVERY, test_state_), StatusCode::OK);
    
    EXPECT_EQ(metrics_collector_->completeEngagement(event_id, true), StatusCode::OK);
    
    FEPEngagementEvent event = metrics_collector_->getEngagementEvent(event_id);
    EXPECT_FALSE(event.timing_metrics.meets_200ms_requirement);
    EXPECT_GT(event.timing_metrics.total_engagement_time_ms, 200);
}

TEST_F(FEPPerformanceMetricsTest, SafetyComplianceUpdateTest) {
    SafetyComplianceMetrics compliance = {};
    compliance.dal_a_compliance = true;
    compliance.timing_compliance = true;
    compliance.functional_compliance = true;
    compliance.redundancy_compliance = true;
    compliance.test_coverage_compliance = true;
    compliance.total_engagements = 100;
    compliance.false_positives = 0;
    compliance.false_negatives = 0;
    compliance.missed_protections = 0;
    
    EXPECT_EQ(metrics_collector_->updateSafetyCompliance(compliance), StatusCode::OK);
    
    auto updated_compliance = metrics_collector_->getCurrentSafetyCompliance();
    EXPECT_EQ(updated_compliance.overall_compliance_status, ComplianceStatus::COMPLIANT);
    EXPECT_DOUBLE_EQ(updated_compliance.false_positive_rate, 0.0);
    EXPECT_DOUBLE_EQ(updated_compliance.false_negative_rate, 0.0);
    
    EXPECT_TRUE(metrics_collector_->meetsSafetyRequirements());
}

TEST_F(FEPPerformanceMetricsTest, SafetyComplianceViolationTest) {
    SafetyComplianceMetrics compliance = {};
    compliance.dal_a_compliance = false; // Violation
    compliance.timing_compliance = true;
    compliance.functional_compliance = true;
    compliance.redundancy_compliance = true;
    compliance.test_coverage_compliance = true;
    compliance.total_engagements = 100;
    compliance.false_positives = 2;  // 2% false positive rate (exceeds 0.1% requirement)
    compliance.false_negatives = 1;  // 1% false negative rate (exceeds 0.01% requirement)
    compliance.missed_protections = 0;
    
    EXPECT_EQ(metrics_collector_->updateSafetyCompliance(compliance), StatusCode::OK);
    
    auto updated_compliance = metrics_collector_->getCurrentSafetyCompliance();
    EXPECT_EQ(updated_compliance.overall_compliance_status, ComplianceStatus::NON_COMPLIANT);
    EXPECT_FALSE(metrics_collector_->meetsSafetyRequirements());
}

TEST_F(FEPPerformanceMetricsTest, PerformanceStatisticsTest) {
    // Create multiple engagements
    for (int i = 0; i < 5; ++i) {
        uint64_t event_id = metrics_collector_->startEngagementTracking(
            static_cast<FEPEngagementType>(i % 7), test_state_, test_commands_);
        
        std::this_thread::sleep_for(std::chrono::milliseconds(10 + i * 10));
        
        EXPECT_EQ(metrics_collector_->updateEngagementPhase(
            event_id, EngagementPhase::RECOVERY, test_state_), StatusCode::OK);
        
        bool successful = (i % 2 == 0); // Alternate success/failure
        EXPECT_EQ(metrics_collector_->completeEngagement(event_id, successful), StatusCode::OK);
    }
    
    auto stats = metrics_collector_->getPerformanceStatistics();
    EXPECT_EQ(stats.total_engagements, 5);
    EXPECT_EQ(stats.successful_engagements, 3); // 0, 2, 4 were successful
    EXPECT_EQ(stats.failed_engagements, 2);     // 1, 3 were failed
    EXPECT_DOUBLE_EQ(stats.engagement_success_rate, 0.6);
    EXPECT_GT(stats.average_detection_time_ms, 0);
}

TEST_F(FEPPerformanceMetricsTest, GetEngagementsByTypeTest) {
    // Create engagements of different types
    uint64_t aoa_event = metrics_collector_->startEngagementTracking(
        FEPEngagementType::AOA_PROTECTION, test_state_, test_commands_);
    uint64_t airspeed_event = metrics_collector_->startEngagementTracking(
        FEPEngagementType::AIRSPEED_PROTECTION, test_state_, test_commands_);
    uint64_t another_aoa_event = metrics_collector_->startEngagementTracking(
        FEPEngagementType::AOA_PROTECTION, test_state_, test_commands_);
    
    auto aoa_events = metrics_collector_->getEngagementsByType(FEPEngagementType::AOA_PROTECTION);
    auto airspeed_events = metrics_collector_->getEngagementsByType(FEPEngagementType::AIRSPEED_PROTECTION);
    
    EXPECT_EQ(aoa_events.size(), 2);
    EXPECT_EQ(airspeed_events.size(), 1);
    
    for (const auto& event : aoa_events) {
        EXPECT_EQ(event.engagement_type, FEPEngagementType::AOA_PROTECTION);
    }
}

TEST_F(FEPPerformanceMetricsTest, RecentEngagementsTest) {
    // Create more engagements than requested in getRecentEngagements
    for (int i = 0; i < 10; ++i) {
        uint64_t event_id = metrics_collector_->startEngagementTracking(
            FEPEngagementType::AOA_PROTECTION, test_state_, test_commands_);
        EXPECT_EQ(metrics_collector_->completeEngagement(event_id, true), StatusCode::OK);
    }
    
    auto recent_events = metrics_collector_->getRecentEngagements(5);
    EXPECT_EQ(recent_events.size(), 5);
    
    // Events should be in chronological order (most recent last)
    for (size_t i = 1; i < recent_events.size(); ++i) {
        EXPECT_GE(recent_events[i].timestamp, recent_events[i-1].timestamp);
    }
}

TEST_F(FEPPerformanceMetricsTest, ClearMetricsTest) {
    // Add some engagements
    for (int i = 0; i < 3; ++i) {
        uint64_t event_id = metrics_collector_->startEngagementTracking(
            FEPEngagementType::AOA_PROTECTION, test_state_, test_commands_);
        EXPECT_EQ(metrics_collector_->completeEngagement(event_id, true), StatusCode::OK);
    }
    
    auto stats_before = metrics_collector_->getPerformanceStatistics();
    EXPECT_EQ(stats_before.total_engagements, 3);
    
    metrics_collector_->clearMetrics();
    
    auto stats_after = metrics_collector_->getPerformanceStatistics();
    EXPECT_EQ(stats_after.total_engagements, 0);
    EXPECT_EQ(stats_after.successful_engagements, 0);
}

// Test FEPPerformanceMonitor Functionality

TEST_F(FEPPerformanceMetricsTest, PerformanceMonitorInitializationTest) {
    auto monitor = createFEPPerformanceMonitor(metrics_collector_);
    EXPECT_EQ(monitor->initialize(), StatusCode::OK);
    EXPECT_FALSE(monitor->isMonitoringActive());
    EXPECT_EQ(monitor->getCurrentEventId(), 0);
}

TEST_F(FEPPerformanceMetricsTest, PerformanceMonitorWorkflowTest) {
    EXPECT_FALSE(performance_monitor_->isMonitoringActive());
    
    // Begin monitoring
    performance_monitor_->beginProtectionMonitoring(
        FEPEngagementType::AOA_PROTECTION, test_state_, test_commands_);
    
    EXPECT_TRUE(performance_monitor_->isMonitoringActive());
    EXPECT_GT(performance_monitor_->getCurrentEventId(), 0);
    
    uint64_t event_id = performance_monitor_->getCurrentEventId();
    
    // Record limit approach
    performance_monitor_->recordLimitApproach(LimitType::MAX_AOA, 14.5, 15.0);
    
    // Record limit violation
    performance_monitor_->recordLimitViolation(LimitType::MAX_AOA, 16.0, 15.0);
    
    // Record control protection
    ControlCommands protected_commands = test_commands_;
    protected_commands.elevator = -0.3;
    performance_monitor_->recordControlProtection(test_commands_, protected_commands);
    
    // Record recovery
    performance_monitor_->recordProtectionRecovery(true);
    
    // End monitoring
    performance_monitor_->endProtectionMonitoring();
    
    EXPECT_FALSE(performance_monitor_->isMonitoringActive());
    
    // Verify the event was properly recorded
    FEPEngagementEvent event = metrics_collector_->getEngagementEvent(event_id);
    EXPECT_EQ(event.engagement_type, FEPEngagementType::AOA_PROTECTION);
    EXPECT_TRUE(event.engagement_successful);
    EXPECT_TRUE(event.violation_metrics.limit_exceeded);
    EXPECT_TRUE(event.override_metrics.override_active);
}

TEST_F(FEPPerformanceMetricsTest, GeneratePerformanceReportTest) {
    // Create some test data
    uint64_t event_id = metrics_collector_->startEngagementTracking(
        FEPEngagementType::AOA_PROTECTION, test_state_, test_commands_);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    EXPECT_EQ(metrics_collector_->updateEngagementPhase(
        event_id, EngagementPhase::RECOVERY, test_state_), StatusCode::OK);
    EXPECT_EQ(metrics_collector_->completeEngagement(event_id, true), StatusCode::OK);
    
    std::string report = metrics_collector_->generatePerformanceReport();
    
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("FEP PERFORMANCE METRICS REPORT"), std::string::npos);
    EXPECT_NE(report.find("Total Engagements: 1"), std::string::npos);
    EXPECT_NE(report.find("Successful Engagements: 1"), std::string::npos);
}

TEST_F(FEPPerformanceMetricsTest, GenerateCertificationReportTest) {
    // Create test data that meets requirements
    uint64_t event_id = metrics_collector_->startEngagementTracking(
        FEPEngagementType::AOA_PROTECTION, test_state_, test_commands_);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(100)); // Within 200ms requirement
    
    EXPECT_EQ(metrics_collector_->updateEngagementPhase(
        event_id, EngagementPhase::RECOVERY, test_state_), StatusCode::OK);
    EXPECT_EQ(metrics_collector_->completeEngagement(event_id, true), StatusCode::OK);
    
    // Update compliance metrics
    SafetyComplianceMetrics compliance = {};
    compliance.dal_a_compliance = true;
    compliance.timing_compliance = true;
    compliance.functional_compliance = true;
    compliance.redundancy_compliance = true;
    compliance.test_coverage_compliance = true;
    compliance.total_engagements = 1;
    compliance.false_positives = 0;
    compliance.false_negatives = 0;
    
    EXPECT_EQ(metrics_collector_->updateSafetyCompliance(compliance), StatusCode::OK);
    
    std::string report = metrics_collector_->generateCertificationReport();
    
    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("FEP CERTIFICATION COMPLIANCE REPORT"), std::string::npos);
    EXPECT_NE(report.find("DO-178C DAL A REQUIREMENTS COMPLIANCE"), std::string::npos);
    EXPECT_NE(report.find("Certification Ready: YES"), std::string::npos);
}

TEST_F(FEPPerformanceMetricsTest, ErrorHandlingTest) {
    // Test invalid event ID
    EXPECT_EQ(metrics_collector_->updateEngagementPhase(
        999999, EngagementPhase::WARNING, test_state_), StatusCode::NOT_FOUND);
    
    EXPECT_EQ(metrics_collector_->recordLimitViolation(
        999999, LimitType::MAX_AOA, 16.0, 15.0), StatusCode::NOT_FOUND);
    
    EXPECT_EQ(metrics_collector_->recordControlOverride(
        999999, test_commands_), StatusCode::NOT_FOUND);
    
    EXPECT_EQ(metrics_collector_->completeEngagement(
        999999, true), StatusCode::NOT_FOUND);
    
    // Test empty event
    FEPEngagementEvent empty_event = metrics_collector_->getEngagementEvent(999999);
    EXPECT_EQ(empty_event.event_id, 0); // Should be empty/default
}

TEST_F(FEPPerformanceMetricsTest, CSVExportTest) {
    // Create test data
    uint64_t event_id = metrics_collector_->startEngagementTracking(
        FEPEngagementType::AOA_PROTECTION, test_state_, test_commands_);
    
    EXPECT_EQ(metrics_collector_->recordLimitViolation(
        event_id, LimitType::MAX_AOA, 16.0, 15.0), StatusCode::OK);
    
    ControlCommands protected_commands = test_commands_;
    protected_commands.elevator = -0.2;
    EXPECT_EQ(metrics_collector_->recordControlOverride(
        event_id, protected_commands), StatusCode::OK);
    
    EXPECT_EQ(metrics_collector_->completeEngagement(event_id, true), StatusCode::OK);
    
    // Export to CSV (would create file in real environment)
    std::string filename = "/tmp/fep_metrics_test.csv";
    EXPECT_NO_THROW(metrics_collector_->exportMetricsToCSV(filename));
}

// Integration tests combining multiple components

TEST_F(FEPPerformanceMetricsTest, EndToEndPerformanceMonitoringTest) {
    // Simulate a complete FEP engagement scenario
    
    // 1. Aircraft approaching stall condition
    test_state_.angle_of_attack = 14.5; // Approaching 15° limit
    
    performance_monitor_->beginProtectionMonitoring(
        FEPEngagementType::AOA_PROTECTION, test_state_, test_commands_);
    
    uint64_t event_id = performance_monitor_->getCurrentEventId();
    EXPECT_GT(event_id, 0);
    
    // 2. Limit approach detected
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    performance_monitor_->recordLimitApproach(LimitType::MAX_AOA, 14.5, 15.0);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    
    // 3. Limit violation occurs
    test_state_.angle_of_attack = 16.0; // Exceed limit
    performance_monitor_->recordLimitViolation(LimitType::MAX_AOA, 16.0, 15.0);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    
    // 4. FEP applies protective control
    ControlCommands protected_commands = test_commands_;
    protected_commands.elevator = -0.3; // Nose down to reduce AoA
    performance_monitor_->recordControlProtection(test_commands_, protected_commands);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    
    // 5. Recovery achieved
    performance_monitor_->recordProtectionRecovery(true);
    
    // 6. End monitoring
    performance_monitor_->endProtectionMonitoring();
    
    // Verify complete engagement was recorded correctly
    FEPEngagementEvent event = metrics_collector_->getEngagementEvent(event_id);
    
    EXPECT_EQ(event.engagement_type, FEPEngagementType::AOA_PROTECTION);
    EXPECT_TRUE(event.engagement_successful);
    EXPECT_EQ(event.phase, EngagementPhase::RECOVERY);
    
    // Check timing metrics
    EXPECT_GT(event.timing_metrics.detection_to_warning_ms, 0);
    EXPECT_GT(event.timing_metrics.warning_to_override_ms, 0);
    EXPECT_GT(event.timing_metrics.override_to_recovery_ms, 0);
    EXPECT_TRUE(event.timing_metrics.meets_200ms_requirement);
    
    // Check violation metrics
    EXPECT_TRUE(event.violation_metrics.limit_exceeded);
    EXPECT_EQ(event.violation_metrics.limit_type, LimitType::MAX_AOA);
    EXPECT_DOUBLE_EQ(event.violation_metrics.violation_magnitude, 1.0);
    
    // Check override metrics
    EXPECT_TRUE(event.override_metrics.override_active);
    EXPECT_DOUBLE_EQ(event.override_metrics.elevator_override_magnitude, 0.4);
    
    // Verify statistics updated
    auto stats = metrics_collector_->getPerformanceStatistics();
    EXPECT_EQ(stats.total_engagements, 1);
    EXPECT_EQ(stats.successful_engagements, 1);
    EXPECT_GT(stats.average_detection_time_ms, 0);
    EXPECT_LT(stats.max_detection_time_ms, 200);
    
    // Verify compliance requirements met
    EXPECT_TRUE(metrics_collector_->meets200msRequirement());
    EXPECT_TRUE(performance_monitor_->checkComplianceStatus());
}

} // namespace test
} // namespace ap
