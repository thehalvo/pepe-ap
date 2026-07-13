#include <gtest/gtest.h>
#include "channel_isolation_timing_monitor.h"
#include <thread>
#include <chrono>

namespace ap {
namespace test {

class ChannelIsolationTimingMonitorTest : public ::testing::Test {
protected:
    void SetUp() override {
        monitor_.reset();
    }

    ChannelIsolationTimingMonitor monitor_;
};

// SR-FCC-06: Basic timing measurement validation
TEST_F(ChannelIsolationTimingMonitorTest, BasicTimingMeasurement) {
    uint64_t handle = monitor_.startIsolationTiming(0, IsolationEventType::CHANNEL_FAILURE_DETECTED);

    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    Milliseconds duration = monitor_.endIsolationTiming(handle, 1);

    EXPECT_GE(duration, 50.0);
    EXPECT_LT(duration, 100.0);
    EXPECT_TRUE(monitor_.isTimingRequirementMet());
}

// SR-FCC-06: Validates 200ms requirement compliance
TEST_F(ChannelIsolationTimingMonitorTest, TimingRequirementCompliance) {
    uint64_t handle = monitor_.startIsolationTiming(0, IsolationEventType::CHANNEL_HEALTH_DEGRADED);

    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    Milliseconds duration = monitor_.endIsolationTiming(handle, 1);

    EXPECT_TRUE(monitor_.isTimingRequirementMet());
    EXPECT_LE(duration, ChannelIsolationTimingMonitor::MAX_CHANNEL_ISOLATION_TIME_MS);
}

// SR-FCC-06: Detects timing violations exceeding 200ms
TEST_F(ChannelIsolationTimingMonitorTest, TimingViolationDetection) {
    uint64_t handle = monitor_.startIsolationTiming(0, IsolationEventType::CHANNEL_FAILURE_DETECTED);

    std::this_thread::sleep_for(std::chrono::milliseconds(250));

    Milliseconds duration = monitor_.endIsolationTiming(handle, 1);

    EXPECT_FALSE(monitor_.isTimingRequirementMet());
    EXPECT_GT(duration, ChannelIsolationTimingMonitor::MAX_CHANNEL_ISOLATION_TIME_MS);

    auto metrics = monitor_.getMetrics();
    EXPECT_EQ(metrics.timing_violations, 1);
    EXPECT_EQ(metrics.total_isolations, 1);
    EXPECT_DOUBLE_EQ(metrics.violation_rate, 1.0);
}

// SR-FCC-06: Warning threshold detection at 90% of limit
TEST_F(ChannelIsolationTimingMonitorTest, WarningThresholdDetection) {
    uint64_t handle = monitor_.startIsolationTiming(0, IsolationEventType::CROSS_CHECK_DISCREPANCY);

    std::this_thread::sleep_for(std::chrono::milliseconds(185));

    monitor_.endIsolationTiming(handle, 1);

    EXPECT_TRUE(monitor_.isTimingRequirementMet());
    EXPECT_TRUE(monitor_.isApproachingLimit());
}

// SR-FCC-06: Multiple isolation events statistics tracking
TEST_F(ChannelIsolationTimingMonitorTest, MultipleEventsStatistics) {
    for (int i = 0; i < 10; i++) {
        uint64_t handle = monitor_.startIsolationTiming(
            i % 2, IsolationEventType::CHANNEL_HEALTH_DEGRADED);

        std::this_thread::sleep_for(std::chrono::milliseconds(30 + i * 5));

        monitor_.endIsolationTiming(handle, (i + 1) % 2);
    }

    auto metrics = monitor_.getMetrics();
    EXPECT_EQ(metrics.total_isolations, 10);
    EXPECT_EQ(metrics.timing_violations, 0);
    EXPECT_GT(metrics.avg_isolation_time_ms, 0.0);
    EXPECT_GT(metrics.max_isolation_time_ms, metrics.min_isolation_time_ms);
}

// SR-FCC-06: Event type categorization
TEST_F(ChannelIsolationTimingMonitorTest, EventTypeCategorization) {
    IsolationEventType types[] = {
        IsolationEventType::CHANNEL_FAILURE_DETECTED,
        IsolationEventType::CHANNEL_HEALTH_DEGRADED,
        IsolationEventType::CROSS_CHECK_DISCREPANCY,
        IsolationEventType::WATCHDOG_TIMEOUT,
        IsolationEventType::MANUAL_ISOLATION,
        IsolationEventType::BIST_FAILURE
    };

    for (int i = 0; i < 6; i++) {
        uint64_t handle = monitor_.startIsolationTiming(0, types[i], "Test event");
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        monitor_.endIsolationTiming(handle, 1);
    }

    auto metrics = monitor_.getMetrics();
    EXPECT_EQ(metrics.total_isolations, 6);

    for (int i = 0; i < 6; i++) {
        EXPECT_EQ(metrics.isolations_by_type[i], 1);
        EXPECT_GT(metrics.avg_time_by_type[i], 0.0);
    }
}

// SR-FCC-06: Event audit trail
TEST_F(ChannelIsolationTimingMonitorTest, EventAuditTrail) {
    for (int i = 0; i < 5; i++) {
        uint64_t handle = monitor_.startIsolationTiming(
            i, IsolationEventType::CHANNEL_FAILURE_DETECTED, "Failure " + std::to_string(i));
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        monitor_.endIsolationTiming(handle, (i + 1) % 5);
    }

    auto events = monitor_.getRecentEvents();
    EXPECT_EQ(events.size(), 5);

    auto channel_events = monitor_.getEventsForChannel(2);
    EXPECT_GE(channel_events.size(), 2);  // Channel 2 is source once and target once

    for (const auto& event : events) {
        EXPECT_TRUE(event.timing_compliant);
        EXPECT_GT(event.duration_ms, 0.0);
    }
}

// SR-FCC-06: Timing health assessment
TEST_F(ChannelIsolationTimingMonitorTest, TimingHealthAssessment) {
    // Initial state should be healthy (not enough data)
    EXPECT_TRUE(monitor_.isTimingHealthy());

    // Add compliant events
    for (int i = 0; i < 15; i++) {
        uint64_t handle = monitor_.startIsolationTiming(
            0, IsolationEventType::CHANNEL_HEALTH_DEGRADED);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        monitor_.endIsolationTiming(handle, 1);
    }

    EXPECT_TRUE(monitor_.isTimingHealthy(0.01));
}

// SR-FCC-06: Invalid handle handling
TEST_F(ChannelIsolationTimingMonitorTest, InvalidHandleHandling) {
    Milliseconds duration = monitor_.endIsolationTiming(999999, 1);

    EXPECT_LT(duration, 0.0);
}

// SR-FCC-06: Concurrent timing events
TEST_F(ChannelIsolationTimingMonitorTest, ConcurrentTimingEvents) {
    uint64_t handle1 = monitor_.startIsolationTiming(
        0, IsolationEventType::CHANNEL_FAILURE_DETECTED, "First failure");
    uint64_t handle2 = monitor_.startIsolationTiming(
        1, IsolationEventType::CHANNEL_HEALTH_DEGRADED, "Second degradation");

    EXPECT_NE(handle1, handle2);
    EXPECT_EQ(monitor_.getActiveEventCount(), 2);

    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    monitor_.endIsolationTiming(handle1, 2);
    EXPECT_EQ(monitor_.getActiveEventCount(), 1);

    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    monitor_.endIsolationTiming(handle2, 2);
    EXPECT_EQ(monitor_.getActiveEventCount(), 0);

    auto metrics = monitor_.getMetrics();
    EXPECT_EQ(metrics.total_isolations, 2);
}

// SR-FCC-06: Timing report generation
TEST_F(ChannelIsolationTimingMonitorTest, TimingReportGeneration) {
    for (int i = 0; i < 5; i++) {
        uint64_t handle = monitor_.startIsolationTiming(
            0, IsolationEventType::CHANNEL_FAILURE_DETECTED);
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        monitor_.endIsolationTiming(handle, 1);
    }

    std::string report = monitor_.generateTimingReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("SR-FCC-06"), std::string::npos);
    EXPECT_NE(report.find("200ms"), std::string::npos);
    EXPECT_NE(report.find("Total isolations"), std::string::npos);
}

// SR-FCC-06: Certification report generation
TEST_F(ChannelIsolationTimingMonitorTest, CertificationReportGeneration) {
    for (int i = 0; i < 10; i++) {
        uint64_t handle = monitor_.startIsolationTiming(
            i % 2, IsolationEventType::CHANNEL_HEALTH_DEGRADED);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        monitor_.endIsolationTiming(handle, (i + 1) % 2);
    }

    std::string cert_report = monitor_.generateCertificationReport();

    EXPECT_FALSE(cert_report.empty());
    EXPECT_NE(cert_report.find("SR-FCC-06"), std::string::npos);
    EXPECT_NE(cert_report.find("CERTIFICATION"), std::string::npos);
    EXPECT_NE(cert_report.find("COMPLIANT"), std::string::npos);
    EXPECT_NE(cert_report.find("TLA+"), std::string::npos);
}

// SR-FCC-06: Percentile timing calculation
TEST_F(ChannelIsolationTimingMonitorTest, PercentileTimingCalculation) {
    for (int i = 0; i < 20; i++) {
        uint64_t handle = monitor_.startIsolationTiming(
            0, IsolationEventType::CHANNEL_FAILURE_DETECTED);
        std::this_thread::sleep_for(std::chrono::milliseconds(10 + i * 5));
        monitor_.endIsolationTiming(handle, 1);
    }

    Milliseconds p50 = monitor_.getPercentileTiming(0.5);
    Milliseconds p95 = monitor_.getPercentileTiming(0.95);
    Milliseconds p99 = monitor_.getPercentileTiming(0.99);

    EXPECT_GT(p50, 0.0);
    EXPECT_GT(p95, p50);
    EXPECT_GE(p99, p95);
}

// SR-FCC-06: Average time by event type
TEST_F(ChannelIsolationTimingMonitorTest, AverageTimeByEventType) {
    for (int i = 0; i < 5; i++) {
        uint64_t handle = monitor_.startIsolationTiming(
            0, IsolationEventType::CHANNEL_FAILURE_DETECTED);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        monitor_.endIsolationTiming(handle, 1);
    }

    for (int i = 0; i < 5; i++) {
        uint64_t handle = monitor_.startIsolationTiming(
            0, IsolationEventType::WATCHDOG_TIMEOUT);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        monitor_.endIsolationTiming(handle, 1);
    }

    Milliseconds avg_failure = monitor_.getAverageTimeForType(
        IsolationEventType::CHANNEL_FAILURE_DETECTED);
    Milliseconds avg_watchdog = monitor_.getAverageTimeForType(
        IsolationEventType::WATCHDOG_TIMEOUT);

    EXPECT_GT(avg_failure, avg_watchdog);
    EXPECT_GT(avg_failure, 40.0);
    EXPECT_GT(avg_watchdog, 20.0);
}

// SR-FCC-06: Reset functionality
TEST_F(ChannelIsolationTimingMonitorTest, ResetFunctionality) {
    for (int i = 0; i < 5; i++) {
        uint64_t handle = monitor_.startIsolationTiming(
            0, IsolationEventType::CHANNEL_FAILURE_DETECTED);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        monitor_.endIsolationTiming(handle, 1);
    }

    auto metrics_before = monitor_.getMetrics();
    EXPECT_EQ(metrics_before.total_isolations, 5);

    monitor_.reset();

    auto metrics_after = monitor_.getMetrics();
    EXPECT_EQ(metrics_after.total_isolations, 0);
    EXPECT_EQ(metrics_after.timing_violations, 0);
    EXPECT_EQ(monitor_.getTimingHistory().size(), 0);
    EXPECT_EQ(monitor_.getRecentEvents().size(), 0);
}

// SR-FCC-06: Timing degradation detection
TEST_F(ChannelIsolationTimingMonitorTest, TimingDegradationDetection) {
    // Not enough data
    EXPECT_FALSE(monitor_.isTimingDegrading());

    // Add events with increasing duration
    for (int i = 0; i < 30; i++) {
        uint64_t handle = monitor_.startIsolationTiming(
            0, IsolationEventType::CHANNEL_HEALTH_DEGRADED);
        std::this_thread::sleep_for(std::chrono::milliseconds(20 + i * 2));
        monitor_.endIsolationTiming(handle, 1);
    }

    EXPECT_TRUE(monitor_.isTimingDegrading());
}

// SR-FCC-06: Event type string conversion
TEST_F(ChannelIsolationTimingMonitorTest, EventTypeStringConversion) {
    EXPECT_STREQ(isolationEventTypeToString(IsolationEventType::CHANNEL_FAILURE_DETECTED),
                 "CHANNEL_FAILURE_DETECTED");
    EXPECT_STREQ(isolationEventTypeToString(IsolationEventType::CHANNEL_HEALTH_DEGRADED),
                 "CHANNEL_HEALTH_DEGRADED");
    EXPECT_STREQ(isolationEventTypeToString(IsolationEventType::CROSS_CHECK_DISCREPANCY),
                 "CROSS_CHECK_DISCREPANCY");
    EXPECT_STREQ(isolationEventTypeToString(IsolationEventType::WATCHDOG_TIMEOUT),
                 "WATCHDOG_TIMEOUT");
    EXPECT_STREQ(isolationEventTypeToString(IsolationEventType::MANUAL_ISOLATION),
                 "MANUAL_ISOLATION");
    EXPECT_STREQ(isolationEventTypeToString(IsolationEventType::BIST_FAILURE),
                 "BIST_FAILURE");
}

// SR-FCC-06: Timing constant values
TEST_F(ChannelIsolationTimingMonitorTest, TimingConstantValues) {
    EXPECT_DOUBLE_EQ(ChannelIsolationTimingMonitor::MAX_CHANNEL_ISOLATION_TIME_MS, 200.0);
    EXPECT_DOUBLE_EQ(ChannelIsolationTimingMonitor::ISOLATION_TOLERANCE_MS, 10.0);
    EXPECT_DOUBLE_EQ(ChannelIsolationTimingMonitor::WARNING_THRESHOLD_MS, 180.0);
    EXPECT_EQ(ChannelIsolationTimingMonitor::TIMING_HISTORY_SIZE, 100);
    EXPECT_EQ(ChannelIsolationTimingMonitor::EVENT_LOG_SIZE, 1000);
}

// SR-FCC-06: Requirement traceability validation
TEST_F(ChannelIsolationTimingMonitorTest, RequirementTraceability) {
    // The MAX_CHANNEL_ISOLATION_TIME_MS constant should match the SR-FCC-06 requirement
    // which states: "detect and isolate failed channels within 200ms of failure occurrence"
    EXPECT_DOUBLE_EQ(ChannelIsolationTimingMonitor::MAX_CHANNEL_ISOLATION_TIME_MS, 200.0);

    // The tolerance should match timing_tolerance_specification.h CHANNEL_FAILOVER_TOLERANCE_MS
    EXPECT_DOUBLE_EQ(ChannelIsolationTimingMonitor::ISOLATION_TOLERANCE_MS, 10.0);
}

// SR-FCC-06: Integration with formal verification
TEST_F(ChannelIsolationTimingMonitorTest, FormalVerificationAlignment) {
    // This test validates alignment with TLA+ specification FlightControlComputer.tla
    // where FAILURE_DETECT_MS = 200

    constexpr Milliseconds TLA_FAILURE_DETECT_MS = 200.0;

    EXPECT_DOUBLE_EQ(ChannelIsolationTimingMonitor::MAX_CHANNEL_ISOLATION_TIME_MS,
                     TLA_FAILURE_DETECT_MS);
}

}  // namespace test
}  // namespace ap
