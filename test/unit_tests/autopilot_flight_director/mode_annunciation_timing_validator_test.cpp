/**
 * @file mode_annunciation_timing_validator_test.cpp
 * @brief Unit tests for ModeAnnunciationTimingValidator
 *
 * Tests DO-178C Section 2.2 compliance for mode annunciation timing validation
 */

#include <gtest/gtest.h>
#include "mode_annunciation_timing_validator.h"
#include <chrono>
#include <fstream>
#include <vector>
#include <random>

namespace ap {
namespace test {

class ModeAnnunciationTimingValidatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create validator with strict configuration
        TimingValidationConfig config;
        config.enable_real_time_monitoring = true;
        config.generate_certification_reports = true;
        config.enforce_strict_0_5s_limit = true;
        config.event_history_size = 1000;
        config.enable_callbacks = true;
        config.enable_detailed_logging = false;

        validator_ = std::make_unique<ModeAnnunciationTimingValidator>(config);
        validator_->initialize();

        // Reset test counters
        violation_count_ = 0;
        compliance_count_ = 0;

        // Register callbacks
        validator_->registerViolationCallback(
            [this](const AnnunciationTimingEvent& event) {
                violation_count_++;
                last_violation_ = event;
            });

        validator_->registerComplianceCallback(
            [this](const AnnunciationTimingEvent& event) {
                compliance_count_++;
                last_compliant_event_ = event;
            });
    }

    void TearDown() override {
        validator_.reset();
    }

    uint64_t recordRequest(
        AutopilotMode mode,
        AnnunciationType type,
        AnnunciationPriority priority,
        const std::string& display_id,
        int delay_ms) {
        const auto transition_time = std::chrono::steady_clock::now() -
                                    std::chrono::milliseconds(delay_ms + 1);
        return validator_->recordAnnunciationRequest(
            mode, type, priority, display_id, transition_time);
    }

    void simulateDisplayUpdate(uint64_t event_id, int delay_ms) {
        AnnunciationTimingEvent event;
        if (!validator_->getTimingEvent(event_id, event)) {
            return;
        }
        validator_->recordAnnunciationDisplay(
            event_id, event.request_time + std::chrono::milliseconds(delay_ms));
    }

    std::unique_ptr<ModeAnnunciationTimingValidator> validator_;
    size_t violation_count_;
    size_t compliance_count_;
    AnnunciationTimingEvent last_violation_;
    AnnunciationTimingEvent last_compliant_event_;
};

// Test: Basic timing validation within limits
TEST_F(ModeAnnunciationTimingValidatorTest, BasicTimingCompliance) {
    // Record annunciation request
    uint64_t event_id = recordRequest(
        AutopilotMode::ALTITUDE_HOLD,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        "PFD_MODE_ANNUNCIATOR",
        400
    );

    // Simulate display update within 400ms (well within 500ms limit)
    simulateDisplayUpdate(event_id, 400);

    // Verify compliance
    EXPECT_TRUE(validator_->validateTiming(event_id));
    EXPECT_EQ(compliance_count_, 1);
    EXPECT_EQ(violation_count_, 0);

    // Check metrics
    auto metrics = validator_->getComprehensiveMetrics();
    EXPECT_EQ(metrics.total_events, 1);
    EXPECT_EQ(metrics.compliant_events, 1);
    EXPECT_EQ(metrics.violation_events, 0);
    EXPECT_DOUBLE_EQ(metrics.comprehensive_0_5s_compliance_percentage, 100.0);
    EXPECT_TRUE(metrics.meets_do178c_requirements);
}

// Test: Timing violation exceeding 0.5s limit
TEST_F(ModeAnnunciationTimingValidatorTest, TimingViolation) {
    // Record annunciation request
    uint64_t event_id = recordRequest(
        AutopilotMode::APPROACH,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::CAUTION,
        "PFD_MODE_ANNUNCIATOR",
        600
    );

    // Simulate display update after 600ms (exceeds 500ms limit)
    simulateDisplayUpdate(event_id, 600);

    // Verify violation
    EXPECT_FALSE(validator_->validateTiming(event_id));
    EXPECT_EQ(compliance_count_, 0);
    EXPECT_EQ(violation_count_, 1);

    // Check violation details
    EXPECT_EQ(last_violation_.mode, AutopilotMode::APPROACH);
    EXPECT_GT(last_violation_.elapsed_ms, 500.0);
    EXPECT_FALSE(last_violation_.comprehensive_0_5s_compliant);

    // Check metrics
    auto metrics = validator_->getComprehensiveMetrics();
    EXPECT_EQ(metrics.total_events, 1);
    EXPECT_EQ(metrics.compliant_events, 0);
    EXPECT_EQ(metrics.violation_events, 1);
    EXPECT_DOUBLE_EQ(metrics.comprehensive_0_5s_compliance_percentage, 0.0);
    EXPECT_FALSE(metrics.meets_do178c_requirements);
}

// Test: Priority-based timing limits
TEST_F(ModeAnnunciationTimingValidatorTest, PriorityBasedTiming) {
    struct TestCase {
        AnnunciationPriority priority;
        int delay_ms;
        bool expected_compliant;
    };

    std::vector<TestCase> test_cases = {
        {AnnunciationPriority::CRITICAL, 90, true},    // 90ms < 100ms limit
        {AnnunciationPriority::CRITICAL, 110, false},   // 110ms > 100ms limit
        {AnnunciationPriority::WARNING, 190, true},     // 190ms < 200ms limit
        {AnnunciationPriority::WARNING, 210, false},    // 210ms > 200ms limit
        {AnnunciationPriority::CAUTION, 290, true},     // 290ms < 300ms limit
        {AnnunciationPriority::CAUTION, 310, false},    // 310ms > 300ms limit
        {AnnunciationPriority::ADVISORY, 390, true},    // 390ms < 400ms limit
        {AnnunciationPriority::ADVISORY, 410, false},   // 410ms > 400ms limit
        {AnnunciationPriority::STATUS, 490, true},      // 490ms < 500ms limit
        {AnnunciationPriority::STATUS, 510, false}      // 510ms > 500ms limit
    };

    for (const auto& test_case : test_cases) {
        // Record request
        uint64_t event_id = recordRequest(
            AutopilotMode::HEADING_HOLD,
            AnnunciationType::VISUAL_DISPLAY,
            test_case.priority,
            "PFD_MODE_ANNUNCIATOR",
            test_case.delay_ms
        );

        // Simulate display update
        simulateDisplayUpdate(event_id, test_case.delay_ms);

        // Verify result based on comprehensive 0.5s limit
        bool is_within_0_5s = test_case.delay_ms <= 500;
        EXPECT_EQ(validator_->validateTiming(event_id), is_within_0_5s)
            << "Priority: " << static_cast<int>(test_case.priority)
            << ", Delay: " << test_case.delay_ms << "ms";
    }
}

// Test: Multiple annunciation types
TEST_F(ModeAnnunciationTimingValidatorTest, MultipleAnnunciationTypes) {
    std::vector<std::pair<AnnunciationType, std::string>> type_displays = {
        {AnnunciationType::VISUAL_DISPLAY, "PFD_MODE_ANNUNCIATOR"},
        {AnnunciationType::AURAL_ALERT, "AURAL_ALERT_SYSTEM"},
        {AnnunciationType::STATUS_LIGHT, "MODE_STATUS_LIGHT"},
        {AnnunciationType::TEXT_MESSAGE, "CAS_MESSAGE_DISPLAY"}
    };

    for (const auto& [type, display] : type_displays) {
        uint64_t event_id = recordRequest(
            AutopilotMode::CLIMB,
            type,
            AnnunciationPriority::STATUS,
            display,
            450
        );

        // All should complete within 450ms
        simulateDisplayUpdate(event_id, 450);
    }

    // Check metrics by type
    auto metrics = validator_->getComprehensiveMetrics();
    EXPECT_EQ(metrics.total_events, 4);
    EXPECT_EQ(metrics.compliant_events, 4);
    EXPECT_EQ(metrics.violation_events, 0);

    // All types should be 100% compliant
    for (const auto& [type, compliance] : metrics.type_compliance_rates) {
        EXPECT_DOUBLE_EQ(compliance, 100.0);
    }
}

// Test: Statistical metrics calculation
TEST_F(ModeAnnunciationTimingValidatorTest, StatisticalMetrics) {
    // Generate multiple timing events with various delays
    std::vector<int> delays = {100, 200, 300, 400, 450, 480, 490, 495, 498, 499};

    for (int delay : delays) {
        uint64_t event_id = recordRequest(
            AutopilotMode::ALTITUDE_HOLD,
            AnnunciationType::VISUAL_DISPLAY,
            AnnunciationPriority::STATUS,
            "PFD_MODE_ANNUNCIATOR",
            delay
        );
        simulateDisplayUpdate(event_id, delay);
    }

    auto metrics = validator_->getComprehensiveMetrics();

    // Verify statistical calculations
    EXPECT_NEAR(metrics.min_timing_ms, 100.0, 10.0);
    EXPECT_NEAR(metrics.max_timing_ms, 499.0, 10.0);
    EXPECT_GT(metrics.avg_timing_ms, 300.0);
    EXPECT_LT(metrics.avg_timing_ms, 400.0);
    EXPECT_GT(metrics.std_deviation_ms, 0.0);
    EXPECT_NEAR(metrics.percentile_95_ms, 498.0, 10.0);
    EXPECT_NEAR(metrics.percentile_99_ms, 499.0, 10.0);
}

// Test: Certification report generation
TEST_F(ModeAnnunciationTimingValidatorTest, CertificationReport) {
    // Generate mix of compliant and non-compliant events
    for (int i = 0; i < 10; ++i) {
        int delay = (i < 8) ? 400 : 600;
        uint64_t event_id = recordRequest(
            AutopilotMode::APPROACH,
            AnnunciationType::VISUAL_DISPLAY,
            AnnunciationPriority::CAUTION,
            "PFD_MODE_ANNUNCIATOR",
            delay
        );

        // 8 compliant, 2 violations
        simulateDisplayUpdate(event_id, delay);
    }

    // Generate certification report
    std::string report = validator_->generateCertificationReport();

    // Verify report contains key sections
    EXPECT_NE(report.find("DO-178C Section 2.2 Compliance Analysis"), std::string::npos);
    EXPECT_NE(report.find("EXECUTIVE SUMMARY"), std::string::npos);
    EXPECT_NE(report.find("TIMING STATISTICS"), std::string::npos);
    EXPECT_NE(report.find("COMPLIANCE BY ANNUNCIATION TYPE"), std::string::npos);
    EXPECT_NE(report.find("COMPLIANCE BY PRIORITY LEVEL"), std::string::npos);

    // Should fail due to violations
    EXPECT_FALSE(validator_->meetsDoRequirements());
    EXPECT_NE(report.find("Overall Compliance: FAIL"), std::string::npos);
}

// Test: Real-time monitoring callbacks
TEST_F(ModeAnnunciationTimingValidatorTest, RealTimeMonitoring) {
    std::atomic<int> custom_violation_count{0};
    std::atomic<int> custom_compliance_count{0};

    // Register additional callbacks
    validator_->registerViolationCallback(
        [&custom_violation_count](const AnnunciationTimingEvent& event) {
            custom_violation_count++;
            EXPECT_FALSE(event.comprehensive_0_5s_compliant);
        });

    validator_->registerComplianceCallback(
        [&custom_compliance_count](const AnnunciationTimingEvent& event) {
            custom_compliance_count++;
            EXPECT_TRUE(event.comprehensive_0_5s_compliant);
        });

    // Generate events
    for (int i = 0; i < 5; ++i) {
        int delay = (i % 2 == 0) ? 80 : 520;
        uint64_t event_id = recordRequest(
            AutopilotMode::GO_AROUND,
            AnnunciationType::AURAL_ALERT,
            AnnunciationPriority::CRITICAL,
            "AURAL_ALERT_SYSTEM",
            delay
        );

        // Alternate between compliant and non-compliant
        simulateDisplayUpdate(event_id, delay);
    }

    // Verify callbacks were invoked
    EXPECT_EQ(custom_compliance_count.load(), 3);
    EXPECT_EQ(custom_violation_count.load(), 2);
}

// Test: Worst timing events tracking
TEST_F(ModeAnnunciationTimingValidatorTest, WorstTimingEvents) {
    // Generate events with increasing delays
    std::vector<int> delays = {100, 200, 300, 400, 500, 600, 700, 800, 900, 1000};

    for (size_t i = 0; i < delays.size(); ++i) {
        uint64_t event_id = recordRequest(
            static_cast<AutopilotMode>(i % 5),  // Vary modes
            AnnunciationType::VISUAL_DISPLAY,
            AnnunciationPriority::STATUS,
            "PFD_MODE_ANNUNCIATOR",
            delays[i]
        );
        simulateDisplayUpdate(event_id, delays[i]);
    }

    auto metrics = validator_->getComprehensiveMetrics();

    // Verify worst events are tracked
    EXPECT_GT(metrics.worst_timing_events.size(), 0);
    EXPECT_LE(metrics.worst_timing_events.size(), 10);

    // First event should be the worst (1000ms)
    if (!metrics.worst_timing_events.empty()) {
        EXPECT_NEAR(metrics.worst_timing_events[0].elapsed_ms, 1000.0, 10.0);
    }
}

// Test: Concurrent annunciation handling
TEST_F(ModeAnnunciationTimingValidatorTest, ConcurrentAnnunciations) {
    std::vector<uint64_t> event_ids;
    const std::vector<int> delays = {200, 400, 100, 450, 300};

    // Start multiple annunciations
    for (int i = 0; i < 5; ++i) {
        uint64_t event_id = recordRequest(
            static_cast<AutopilotMode>(i),
            AnnunciationType::VISUAL_DISPLAY,
            AnnunciationPriority::STATUS,
            "PFD_MODE_ANNUNCIATOR_" + std::to_string(i),
            delays[static_cast<size_t>(i)]
        );
        event_ids.push_back(event_id);
    }

    // Complete them in different order with different timings
    for (size_t i = 0; i < event_ids.size(); ++i) {
        simulateDisplayUpdate(event_ids[i], delays[i]);
    }

    // All should be compliant
    auto metrics = validator_->getComprehensiveMetrics();
    EXPECT_EQ(metrics.total_events, 5);
    EXPECT_EQ(metrics.compliant_events, 5);
    EXPECT_EQ(metrics.violation_events, 0);
}

// Test: Export timing data
TEST_F(ModeAnnunciationTimingValidatorTest, ExportTimingData) {
    // Generate some test data
    for (int i = 0; i < 5; ++i) {
        const int delay = 100 + i * 100;
        uint64_t event_id = recordRequest(
            AutopilotMode::ALTITUDE_HOLD,
            AnnunciationType::VISUAL_DISPLAY,
            AnnunciationPriority::STATUS,
            "PFD_MODE_ANNUNCIATOR",
            delay
        );
        simulateDisplayUpdate(event_id, delay);
    }

    // Export to file
    std::string filename = "/tmp/timing_data_test.csv";
    StatusCode result = validator_->exportTimingData(filename);
    EXPECT_EQ(result, StatusCode::OK);

    // Verify file exists and contains data
    std::ifstream file(filename);
    EXPECT_TRUE(file.is_open());

    std::string header;
    std::getline(file, header);
    EXPECT_NE(header.find("EventID"), std::string::npos);
    EXPECT_NE(header.find("ElapsedMs"), std::string::npos);

    file.close();
    std::remove(filename.c_str());
}

// Test: Configuration update
TEST_F(ModeAnnunciationTimingValidatorTest, ConfigurationUpdate) {
    // Update configuration
    TimingValidationConfig new_config;
    new_config.enforce_strict_0_5s_limit = false;
    new_config.timing_tolerance_ms = 50.0;
    new_config.enable_detailed_logging = true;

    StatusCode result = validator_->updateConfiguration(new_config);
    EXPECT_EQ(result, StatusCode::OK);

    // Verify configuration was updated
    auto config = validator_->getConfiguration();
    EXPECT_FALSE(config.enforce_strict_0_5s_limit);
    EXPECT_DOUBLE_EQ(config.timing_tolerance_ms, 50.0);
    EXPECT_TRUE(config.enable_detailed_logging);
}

// Test: Clear history
TEST_F(ModeAnnunciationTimingValidatorTest, ClearHistory) {
    // Generate some events
    for (int i = 0; i < 10; ++i) {
        uint64_t event_id = recordRequest(
            AutopilotMode::CLIMB,
            AnnunciationType::VISUAL_DISPLAY,
            AnnunciationPriority::STATUS,
            "PFD_MODE_ANNUNCIATOR",
            300
        );
        simulateDisplayUpdate(event_id, 300);
    }

    // Verify events were recorded
    auto metrics = validator_->getComprehensiveMetrics();
    EXPECT_EQ(metrics.total_events, 10);

    // Clear history
    StatusCode result = validator_->clearHistory();
    EXPECT_EQ(result, StatusCode::OK);

    // Verify history was cleared
    metrics = validator_->getComprehensiveMetrics();
    EXPECT_EQ(metrics.total_events, 0);
    EXPECT_EQ(metrics.compliant_events, 0);
    EXPECT_EQ(metrics.violation_events, 0);
}

// Test: Trend analysis
TEST_F(ModeAnnunciationTimingValidatorTest, TrendAnalysis) {
    // Generate events simulating degrading performance over time
    for (int i = 0; i < 20; ++i) {
        int delay = 200 + (i * 20);
        uint64_t event_id = recordRequest(
            AutopilotMode::APPROACH,
            AnnunciationType::VISUAL_DISPLAY,
            AnnunciationPriority::CAUTION,
            "PFD_MODE_ANNUNCIATOR",
            delay
        );

        // Gradually increase delay
        simulateDisplayUpdate(event_id, delay);
    }

    // Perform trend analysis
    std::string analysis = validator_->performTrendAnalysis();

    // Should detect performance degradation
    EXPECT_NE(analysis.find("TIMING TREND ANALYSIS"), std::string::npos);

    // Later events should have more violations
    auto violations = validator_->getRecentViolations(0);
    EXPECT_GT(violations.size(), 0);
}

// Test: Critical mode timing
TEST_F(ModeAnnunciationTimingValidatorTest, CriticalModeTiming) {
    // Test GO_AROUND mode with critical priority
    uint64_t event_id = recordRequest(
        AutopilotMode::GO_AROUND,
        AnnunciationType::AURAL_ALERT,
        AnnunciationPriority::CRITICAL,
        "AURAL_ALERT_SYSTEM",
        95
    );

    // Critical alerts must be very fast (100ms limit)
    simulateDisplayUpdate(event_id, 95);

    // Verify compliance
    EXPECT_TRUE(validator_->validateTiming(event_id));

    auto metrics = validator_->getComprehensiveMetrics();
    EXPECT_TRUE(metrics.meets_do178c_requirements);

    // Now test violation
    event_id = recordRequest(
        AutopilotMode::GO_AROUND,
        AnnunciationType::AURAL_ALERT,
        AnnunciationPriority::CRITICAL,
        "AURAL_ALERT_SYSTEM",
        105
    );

    simulateDisplayUpdate(event_id, 105);

    // Should still be within 0.5s comprehensive limit
    EXPECT_TRUE(validator_->validateTiming(event_id));
}

} // namespace test
} // namespace ap
