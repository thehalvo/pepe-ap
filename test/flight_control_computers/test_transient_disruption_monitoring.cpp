#include <gtest/gtest.h>
#include "redundancy_manager.h"
#include "transient_disruption_validator.h"
#include "failover_transient_metrics_collector.h"
#include "transient_disruption_certification_reporter.h"
#include "test_utils.h"
#include <chrono>
#include <thread>
#include <random>

namespace ap {
namespace test {

class TransientDisruptionMonitoringTest : public ::testing::Test {
protected:
    void SetUp() override {
        redundancy_manager_ = std::make_unique<RedundancyManager>();
        ASSERT_EQ(StatusCode::SUCCESS, redundancy_manager_->initialize(3)); // Triplex system
    }

    void TearDown() override {
        redundancy_manager_.reset();
    }

    // Helper to create sensor data
    SensorData createSensorData(double altitude = 10000.0, double airspeed = 250.0) {
        SensorData data;
        data.altitude_ft = altitude;
        data.airspeed_kts = airspeed;
        data.pitch_angle = 2.5;
        data.roll_angle = 0.0;
        data.heading = 090.0;
        data.vertical_speed_fpm = 0.0;
        data.angle_of_attack = 3.0;
        data.timestamp = std::chrono::steady_clock::now();
        return data;
    }

    // Helper to simulate gradual sensor drift
    SensorData createDriftingSensorData(int channel_id, double drift_factor) {
        auto base_data = createSensorData();

        // Add channel-specific drift
        if (channel_id == 1) {
            base_data.altitude_ft += drift_factor * 50.0;
            base_data.pitch_angle += drift_factor * 1.0;
        } else if (channel_id == 2) {
            base_data.airspeed_kts += drift_factor * 10.0;
            base_data.roll_angle += drift_factor * 2.0;
        }

        return base_data;
    }

    std::unique_ptr<RedundancyManager> redundancy_manager_;
};

/**
 * Test 1: Verify transient monitoring initialization
 */
TEST_F(TransientDisruptionMonitoringTest, InitializationTest) {
    // Verify all monitoring components are accessible
    const auto& validator = redundancy_manager_->getTransientValidator();
    const auto& collector = redundancy_manager_->getMetricsCollector();
    const auto& reporter = redundancy_manager_->getCertificationReporter();
    const auto& analyzer = redundancy_manager_->getTransientAnalyzer();

    // Verify initial states
    EXPECT_TRUE(validator.isTransientCompliant());
    EXPECT_FALSE(collector.isCollecting());
    EXPECT_FALSE(reporter.isCertificationReady());
    EXPECT_TRUE(analyzer.areTransientsHealthy());
}

/**
 * Test 2: Normal failover within DO-178C constraints
 */
TEST_F(TransientDisruptionMonitoringTest, NormalFailoverCompliance) {
    // Process some cycles to establish baseline
    auto sensor_data = createSensorData();
    for (int i = 0; i < 10; i++) {
        redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
        std::this_thread::sleep_for(std::chrono::milliseconds(20)); // 50Hz
    }

    // Force a failover with small command difference
    EXPECT_TRUE(redundancy_manager_->forceChannelFailover(0, 1));

    // Verify compliance
    const auto& validator = redundancy_manager_->getTransientValidator();
    auto violations = validator.getActiveViolations();
    EXPECT_TRUE(violations.empty()) << "Expected no violations during normal failover";

    // Check transient analyzer results
    const auto& analyzer = redundancy_manager_->getTransientAnalyzer();
    auto recent_transients = analyzer.getRecentTransients(1);
    ASSERT_FALSE(recent_transients.empty());
    EXPECT_FALSE(recent_transients[0].exceeded_threshold);
    EXPECT_LT(recent_transients[0].settling_time_ms, 500.0);
}

/**
 * Test 3: Failover with rate limit violation
 */
TEST_F(TransientDisruptionMonitoringTest, RateLimitViolation) {
    // Create channels with significantly different commands
    auto sensor_data1 = createSensorData();
    auto sensor_data2 = createDriftingSensorData(1, 5.0); // Large drift

    // Process to create divergence
    for (int i = 0; i < 5; i++) {
        redundancy_manager_->process(sensor_data1, AutopilotMode::HEADING_HOLD);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // Force failover - should trigger rate violations
    bool failover_success = redundancy_manager_->forceChannelFailover(0, 1);
    EXPECT_TRUE(failover_success); // Failover should complete despite violations

    // Check for violations
    const auto& validator = redundancy_manager_->getTransientValidator();
    auto compliance_pct = validator.getCompliancePercentage(1); // Last minute
    EXPECT_LT(compliance_pct, 100.0) << "Expected compliance violations";

    // Verify specific violation types
    auto reports = validator.getHistoricalReports(1);
    if (!reports.empty()) {
        const auto& report = reports[0];
        EXPECT_GT(report.constraints_failed, 0);

        // Check for rate violations in report
        bool found_rate_violation = false;
        for (const auto& violation : report.violations) {
            if (violation.type == ConstraintViolation::RATE_LIMIT_EXCEEDED) {
                found_rate_violation = true;
                break;
            }
        }
        EXPECT_TRUE(found_rate_violation) << "Expected rate limit violations";
    }
}

/**
 * Test 4: Settling time validation
 */
TEST_F(TransientDisruptionMonitoringTest, SettlingTimeValidation) {
    // Setup channels with moderate difference
    auto sensor_data = createSensorData();

    // Process baseline
    for (int i = 0; i < 10; i++) {
        redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // Inject a disturbance in channel 1
    auto disturbed_data = createDriftingSensorData(1, 2.0);
    redundancy_manager_->process(disturbed_data, AutopilotMode::ALTITUDE_HOLD);

    // Force failover
    auto start_time = std::chrono::steady_clock::now();
    redundancy_manager_->forceChannelFailover(0, 1);
    auto end_time = std::chrono::steady_clock::now();

    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();

    // Verify settling time
    const auto& collector = redundancy_manager_->getMetricsCollector();
    auto metrics = collector.getHistoricalMetrics(1);
    if (!metrics.empty()) {
        EXPECT_LT(metrics[0].statistics.settling_time_ms, 500.0)
            << "Settling time exceeded DO-178C limit";
        EXPECT_GT(metrics[0].quality_score, 70.0)
            << "Quality score too low";
    }
}

/**
 * Test 5: Metrics collection and statistical analysis
 */
TEST_F(TransientDisruptionMonitoringTest, MetricsCollectionTest) {
    const auto& collector = redundancy_manager_->getMetricsCollector();

    // Perform multiple failovers
    auto sensor_data = createSensorData();
    for (int failover = 0; failover < 3; failover++) {
        // Process baseline
        for (int i = 0; i < 10; i++) {
            redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }

        // Alternate between channels
        int from_channel = failover % 2;
        int to_channel = (failover + 1) % 2;
        redundancy_manager_->forceChannelFailover(from_channel, to_channel);

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    // Analyze trends
    auto trend_analysis = collector.analyzeTrends(1.0); // Last hour
    EXPECT_EQ(trend_analysis.sample_count, 3);
    EXPECT_GT(trend_analysis.average_settling_time_ms, 0.0);
    EXPECT_LT(trend_analysis.average_overshoot, 10.0); // Less than 10% overshoot

    // Verify metrics export capability
    auto historical = collector.getHistoricalMetrics(1);
    if (!historical.empty()) {
        auto csv_export = collector.exportToCSV(historical[0]);
        EXPECT_FALSE(csv_export.empty());
        EXPECT_NE(csv_export.find("timestamp"), std::string::npos);
        EXPECT_NE(csv_export.find("elevator_rate"), std::string::npos);
    }
}

/**
 * Test 6: Certification report generation
 */
TEST_F(TransientDisruptionMonitoringTest, CertificationReportGeneration) {
    const auto& reporter = redundancy_manager_->getCertificationReporter();

    // Generate test data through multiple failovers
    auto sensor_data = createSensorData();

    for (int test_run = 0; test_run < 5; test_run++) {
        // Process normally
        for (int i = 0; i < 20; i++) {
            redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }

        // Force failover
        redundancy_manager_->forceChannelFailover(0, 1);

        // Add some variation
        sensor_data.altitude_ft += 100.0;
    }

    // Generate certification report
    std::string report_path = "/tmp/transient_disruption_cert_report.html";
    bool success = redundancy_manager_->generateTransientCertificationReport(report_path);
    EXPECT_TRUE(success) << "Failed to generate certification report";

    // Check certification readiness
    auto compliance_summary = reporter.getComplianceSummary();
    EXPECT_GT(compliance_summary.total_requirements, 0);
    EXPECT_GE(compliance_summary.compliance_percentage, 0.0);
    EXPECT_LE(compliance_summary.compliance_percentage, 100.0);

    // Verify requirement coverage
    auto requirement_coverage = reporter.getRequirementCoverage();
    EXPECT_FALSE(requirement_coverage.empty());

    // Check for specific DO-178C requirements
    bool found_rate_requirement = false;
    bool found_settling_requirement = false;
    for (const auto& [req_id, coverage] : requirement_coverage) {
        if (req_id.find("FCC-1.3.5.1") != std::string::npos) {
            found_rate_requirement = true;
            EXPECT_GT(coverage.test_count, 0) << "No tests for rate requirement";
        }
        if (req_id.find("FCC-1.3.5.6") != std::string::npos) {
            found_settling_requirement = true;
            EXPECT_GT(coverage.test_count, 0) << "No tests for settling requirement";
        }
    }
    EXPECT_TRUE(found_rate_requirement) << "Rate requirement not covered";
    EXPECT_TRUE(found_settling_requirement) << "Settling requirement not covered";
}

/**
 * Test 7: Stress test with rapid failovers
 */
TEST_F(TransientDisruptionMonitoringTest, RapidFailoverStress) {
    // Test system behavior under rapid successive failovers
    auto sensor_data = createSensorData();
    const int num_rapid_failovers = 10;
    int violations_count = 0;

    for (int i = 0; i < num_rapid_failovers; i++) {
        // Minimal processing between failovers
        redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);

        // Rapid failover
        int from = i % 3;
        int to = (i + 1) % 3;

        bool success = redundancy_manager_->forceChannelFailover(from, to);
        EXPECT_TRUE(success) << "Failover " << i << " failed";

        // Check for violations
        const auto& validator = redundancy_manager_->getTransientValidator();
        auto violations = validator.getActiveViolations();
        if (!violations.empty()) {
            violations_count++;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    // System should handle stress but may have some violations
    EXPECT_LT(violations_count, num_rapid_failovers / 2)
        << "Too many violations under stress";

    // Verify system still healthy
    EXPECT_TRUE(redundancy_manager_->isHealthy());
    EXPECT_GT(redundancy_manager_->getActiveChannelCount(), 0);
}

/**
 * Test 8: Edge case - failover during transient
 */
TEST_F(TransientDisruptionMonitoringTest, FailoverDuringTransient) {
    auto sensor_data = createSensorData();

    // Start first failover
    redundancy_manager_->forceChannelFailover(0, 1);

    // Immediately attempt another failover (during transient)
    std::this_thread::sleep_for(std::chrono::milliseconds(10)); // Mid-transient
    bool second_success = redundancy_manager_->forceChannelFailover(1, 2);

    // System should handle this gracefully
    EXPECT_TRUE(second_success);

    // Check for cascading violations
    const auto& analyzer = redundancy_manager_->getTransientAnalyzer();
    auto transients = analyzer.getRecentTransients(2);

    if (transients.size() >= 2) {
        // Second transient may be larger due to cascading
        double transient_ratio = transients[0].max_rate_of_change /
                               transients[1].max_rate_of_change;
        EXPECT_LT(transient_ratio, 2.0)
            << "Cascading transient amplification too high";
    }
}

/**
 * Test 9: Frequency domain analysis
 */
TEST_F(TransientDisruptionMonitoringTest, FrequencyAnalysisTest) {
    const auto& collector = redundancy_manager_->getMetricsCollector();

    // Create oscillating disturbance
    auto base_data = createSensorData();

    for (int i = 0; i < 50; i++) {
        // Add sinusoidal disturbance
        double phase = (i * 2.0 * M_PI) / 10.0; // 5Hz oscillation at 50Hz sample rate
        base_data.pitch_angle = 2.5 + 0.5 * sin(phase);

        redundancy_manager_->process(base_data, AutopilotMode::ALTITUDE_HOLD);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // Trigger failover
    redundancy_manager_->forceChannelFailover(0, 1);

    // Get frequency analysis
    auto metrics = collector.getHistoricalMetrics(1);
    if (!metrics.empty()) {
        const auto& event = metrics[0];

        // Check frequency spectrum
        if (!event.statistics.frequency_spectrum.empty()) {
            // Find dominant frequency
            double max_magnitude = 0.0;
            double dominant_freq = 0.0;

            for (const auto& [freq, magnitude] : event.statistics.frequency_spectrum) {
                if (magnitude > max_magnitude) {
                    max_magnitude = magnitude;
                    dominant_freq = freq;
                }
            }

            // Should detect oscillation frequency
            EXPECT_GT(dominant_freq, 0.0) << "No dominant frequency detected";
            EXPECT_LT(dominant_freq, 25.0) << "Frequency above Nyquist limit";
        }
    }
}

/**
 * Test 10: Long-term compliance tracking
 */
TEST_F(TransientDisruptionMonitoringTest, LongTermComplianceTracking) {
    const auto& validator = redundancy_manager_->getTransientValidator();

    // Simulate extended operation with periodic failovers
    auto sensor_data = createSensorData();
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> drift_dist(0.0, 3.0);

    for (int hour = 0; hour < 2; hour++) { // Simulate 2 hours
        for (int minute = 0; minute < 60; minute += 10) { // Every 10 minutes
            // Normal operation
            for (int i = 0; i < 100; i++) {
                redundancy_manager_->process(sensor_data, AutopilotMode::ALTITUDE_HOLD);
                std::this_thread::sleep_for(std::chrono::milliseconds(1)); // Fast sim
            }

            // Random disturbance and failover
            double drift = drift_dist(gen);
            auto disturbed_data = createDriftingSensorData(minute % 3, drift);
            redundancy_manager_->process(disturbed_data, AutopilotMode::ALTITUDE_HOLD);

            // Failover between random channels
            int from = minute % 3;
            int to = (minute + 1 + (hour % 2)) % 3;
            redundancy_manager_->forceChannelFailover(from, to);
        }
    }

    // Check long-term compliance
    double hour_compliance = validator.getCompliancePercentage(60);
    double two_hour_compliance = validator.getCompliancePercentage(120);

    // Compliance should be reasonable over time
    EXPECT_GT(hour_compliance, 80.0) << "Hour compliance too low";
    EXPECT_GT(two_hour_compliance, 85.0) << "Two-hour compliance too low";

    // Generate evidence
    std::string evidence = validator.generateCertificationEvidence();
    EXPECT_FALSE(evidence.empty());
    EXPECT_NE(evidence.find("DO-178C"), std::string::npos);
    EXPECT_NE(evidence.find("Compliance"), std::string::npos);
}

} // namespace test
} // namespace ap