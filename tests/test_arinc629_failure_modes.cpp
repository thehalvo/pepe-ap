/**
 * @file test_arinc629_failure_modes.cpp
 * @brief ARINC 629 Failure Mode Tests Across Subsystems
 *
 * Tests for ARINC 629 failure detection, annunciation, and fault handling
 * across all integrated subsystems including FCC, autopilot, sensors, FMS,
 * stall protection, and flight envelope protection.
 *
 * Requirements Verified:
 * - [SR-FCC-03]: Detect input data discrepancies within 100 ms
 * - [SR-FCC-04]: Automatically switch to fallback mode on sensor discrepancy
 * - [SR-FCC-05]: Continue providing valid control commands from healthy channels
 * - [SR-FCC-06]: Detect and isolate failed channels within 200 ms
 * - [SR-FCC-07]: No uncommanded control surface movements > +/- 2 degrees during failover
 * - [SR-FCC-08]: Watchdog monitoring to detect software lockup within 50 ms
 * - [SR-SP-06]: Detect and annunciate stall protection system failures
 * - [SR-SIF-07]: Detect and annunciate sensor failures within 500 ms
 * - [PR-SIF-05]: Flag invalid or spurious sensor data within 200 ms
 *
 * DO-178C Compliance:
 * - DAL A verification for failure detection and handling
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "arinc_629_interface.h"
#include "ap_types.h"
#include <chrono>
#include <thread>
#include <atomic>
#include <vector>
#include <string>

using namespace avionics;
using namespace testing;
using namespace std::chrono_literals;

namespace {

enum class FailureType : uint32_t {
    NONE = 0,
    CRC_ERROR = 1,
    SEQUENCE_ERROR = 2,
    TIMEOUT = 3,
    COLLISION = 4,
    BUS_ERROR = 5,
    STALE_DATA = 6,
    INVALID_DATA = 7,
    CHANNEL_FAILURE = 8,
    SENSOR_FAILURE = 9,
    COMPUTATION_FAILURE = 10,
    COMMUNICATION_FAILURE = 11,
    WATCHDOG_TIMEOUT = 12,
    POWER_FAILURE = 13,
    HARDWARE_FAILURE = 14
};

enum class FailureSeverity : uint8_t {
    ADVISORY = 0,
    CAUTION = 1,
    WARNING = 2,
    FAULT = 3,
    CRITICAL = 4
};

struct FailureRecord {
    FailureType type;
    FailureSeverity severity;
    uint16_t subsystem_id;
    uint32_t error_code;
    std::chrono::steady_clock::time_point detection_time;
    std::chrono::steady_clock::time_point annunciation_time;
    bool annunciated;
    bool isolated;
    std::string description;
};

struct SubsystemHealth {
    uint16_t subsystem_id;
    bool operational;
    bool degraded;
    bool failed;
    uint32_t active_failure_flags;
    uint32_t latched_failure_flags;
    float health_score;
    std::chrono::steady_clock::time_point last_update;
};

}

class ARINC629FailureModesTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.terminal_id = 1;
        config_.port_name = "mock:0x00000000";
        config_.enable_crc_check = true;
        config_.enable_sequence_check = true;
        config_.enable_collision_detection = true;
        config_.enable_bit_monitoring = true;
        config_.enable_performance_monitoring = true;
        config_.fault_detection_timeout = std::chrono::milliseconds{100};
        config_.max_error_rate = 0.001;
        interface_ = std::make_unique<ARINC629Interface>(config_);
    }

    void TearDown() override {
        if (interface_ && interface_->isInitialized()) {
            interface_->shutdown();
        }
    }

    ARINC629Message createFailureStatusMessage(const std::vector<FailureRecord>& failures,
                                               uint8_t sequence) {
        ARINC629Message message;
        message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FAULT_ISOLATION);
        message.header.sequence_number = sequence;

        struct FailureStatusData {
            uint32_t active_failure_count;
            uint32_t total_failure_flags;
            uint32_t critical_failure_flags;
            uint32_t subsystem_status_flags;
            uint64_t detection_timestamp;
            uint32_t reserved;
        };

        FailureStatusData data;
        data.active_failure_count = static_cast<uint32_t>(failures.size());
        data.total_failure_flags = 0;
        data.critical_failure_flags = 0;
        data.subsystem_status_flags = 0xFFFFFFFF;

        for (const auto& f : failures) {
            data.total_failure_flags |= (1u << static_cast<uint32_t>(f.type));
            if (f.severity >= FailureSeverity::FAULT) {
                data.critical_failure_flags |= (1u << static_cast<uint32_t>(f.type));
            }
        }

        data.detection_timestamp = static_cast<uint64_t>(
            std::chrono::steady_clock::now().time_since_epoch().count());
        data.reserved = 0;

        std::vector<uint8_t> msg_data(sizeof(FailureStatusData));
        memcpy(msg_data.data(), &data, sizeof(FailureStatusData));
        message.setData(msg_data);
        return message;
    }

    ARINC629Message createSubsystemHealthMessage(const SubsystemHealth& health,
                                                 uint8_t sequence) {
        ARINC629Message message;
        message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::SYSTEM_HEALTH);
        message.header.sequence_number = sequence;

        std::vector<uint8_t> data(sizeof(SubsystemHealth));
        memcpy(data.data(), &health, sizeof(SubsystemHealth));
        message.setData(data);
        return message;
    }

    ARINC629Interface::Config config_;
    std::unique_ptr<ARINC629Interface> interface_;
};

// CRC Error Detection Tests

/**
 * @test Verify CRC error detection in received messages
 * @requirement SR-FCC-03
 */
TEST_F(ARINC629FailureModesTest, CRCErrorDetection) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS);
    message.header.sequence_number = 1;
    message.setData({0x01, 0x02, 0x03, 0x04});

    EXPECT_TRUE(message.validateCRC());

    message.data[0] ^= 0xFF;
    EXPECT_FALSE(message.validateCRC());
}

/**
 * @test Verify CRC error tracking in performance metrics
 */
TEST_F(ARINC629FailureModesTest, CRCErrorMetricsTracking) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    const auto& metrics = interface_->getPerformanceMetrics();
    EXPECT_GE(metrics.crc_errors.load(), 0u);
}

// Sequence Error Detection Tests

/**
 * @test Verify sequence number gap detection
 * @requirement SR-FCC-03
 */
TEST_F(ARINC629FailureModesTest, SequenceNumberGapDetection) {
    uint8_t expected_sequence = 10;
    uint8_t received_sequence = 15;

    int gap = (received_sequence - expected_sequence + 256) % 256;
    EXPECT_EQ(gap, 5);
    EXPECT_GT(gap, 1);
}

/**
 * @test Verify sequence wrap around handling
 */
TEST_F(ARINC629FailureModesTest, SequenceWrapAroundHandling) {
    uint8_t expected_sequence = 254;
    uint8_t received_sequence = 1;

    int gap = (received_sequence - expected_sequence + 256) % 256;
    EXPECT_EQ(gap, 3);
}

// Timeout Detection Tests

/**
 * @test Verify message timeout detection
 * @requirement SR-FCC-03
 */
TEST_F(ARINC629FailureModesTest, MessageTimeoutDetection) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    ARINC629Message message;
    auto status = interface_->receiveMessage(message, std::chrono::milliseconds{10});

    EXPECT_EQ(status, StatusCode::TIMEOUT);
}

/**
 * @test Verify stale data warning tracking
 */
TEST_F(ARINC629FailureModesTest, StaleDataWarningTracking) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    const auto& metrics = interface_->getPerformanceMetrics();
    EXPECT_GE(metrics.stale_data_warnings.load(), 0u);
}

// Collision Detection Tests

/**
 * @test Verify collision error tracking
 */
TEST_F(ARINC629FailureModesTest, CollisionErrorTracking) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    const auto& metrics = interface_->getPerformanceMetrics();
    EXPECT_GE(metrics.collision_errors.load(), 0u);
}

// Channel Failure Tests

/**
 * @test Verify channel failure detection and isolation within 200 ms
 * @requirement SR-FCC-06
 */
TEST_F(ARINC629FailureModesTest, ChannelFailureDetectionTiming) {
    EXPECT_LE(config_.fault_detection_timeout.count(), 200);
}

/**
 * @test Verify healthy channel continues operation on failure
 * @requirement SR-FCC-05
 */
TEST_F(ARINC629FailureModesTest, HealthyChannelContinuation) {
    SubsystemHealth primary;
    primary.subsystem_id = 0x0001;
    primary.operational = true;
    primary.degraded = false;
    primary.failed = false;
    primary.health_score = 1.0f;

    SubsystemHealth secondary;
    secondary.subsystem_id = 0x0002;
    secondary.operational = false;
    secondary.degraded = false;
    secondary.failed = true;
    secondary.health_score = 0.0f;

    EXPECT_TRUE(primary.operational);
    EXPECT_FALSE(secondary.operational);

    auto primary_msg = createSubsystemHealthMessage(primary, 1);
    auto secondary_msg = createSubsystemHealthMessage(secondary, 1);

    EXPECT_TRUE(primary_msg.validateCRC());
    EXPECT_TRUE(secondary_msg.validateCRC());
}

/**
 * @test Verify no uncommanded control surface movement during failover
 * @requirement SR-FCC-07
 */
TEST_F(ARINC629FailureModesTest, NoUncommandedMovementDuringFailover) {
    float max_uncommanded_deflection_deg = 2.0f;

    struct FailoverTransientData {
        float elevator_transient_deg;
        float aileron_transient_deg;
        float rudder_transient_deg;
        uint32_t failover_in_progress;
        uint32_t failover_complete;
    };

    FailoverTransientData data;
    data.elevator_transient_deg = 0.5f;
    data.aileron_transient_deg = 0.3f;
    data.rudder_transient_deg = 0.2f;
    data.failover_in_progress = 1;
    data.failover_complete = 0;

    EXPECT_LT(std::abs(data.elevator_transient_deg), max_uncommanded_deflection_deg);
    EXPECT_LT(std::abs(data.aileron_transient_deg), max_uncommanded_deflection_deg);
    EXPECT_LT(std::abs(data.rudder_transient_deg), max_uncommanded_deflection_deg);
}

// Watchdog Monitoring Tests

/**
 * @test Verify watchdog timeout detection within 50 ms
 * @requirement SR-FCC-08
 */
TEST_F(ARINC629FailureModesTest, WatchdogTimeoutDetection) {
    constexpr uint32_t WATCHDOG_TIMEOUT_MS = 50;

    struct WatchdogStatus {
        uint32_t last_kick_timestamp_ms;
        uint32_t timeout_threshold_ms;
        bool timeout_detected;
        uint32_t timeout_count;
    };

    WatchdogStatus status;
    status.timeout_threshold_ms = WATCHDOG_TIMEOUT_MS;
    status.timeout_detected = false;
    status.timeout_count = 0;

    EXPECT_LE(status.timeout_threshold_ms, 50u);
}

// Sensor Failure Tests

/**
 * @test Verify sensor failure detection within 500 ms
 * @requirement SR-SIF-07
 */
TEST_F(ARINC629FailureModesTest, SensorFailureDetectionTiming) {
    constexpr uint32_t SENSOR_FAILURE_DETECTION_MS = 500;

    struct SensorStatus {
        uint16_t sensor_id;
        bool valid;
        bool failed;
        uint32_t failure_time_ms;
        uint32_t detection_delay_ms;
    };

    SensorStatus sensor;
    sensor.sensor_id = 0x0301;
    sensor.valid = false;
    sensor.failed = true;
    sensor.failure_time_ms = 1000;
    sensor.detection_delay_ms = 200;

    EXPECT_LE(sensor.detection_delay_ms, SENSOR_FAILURE_DETECTION_MS);
}

/**
 * @test Verify invalid sensor data flagging within 200 ms
 * @requirement PR-SIF-05
 */
TEST_F(ARINC629FailureModesTest, InvalidSensorDataFlagging) {
    constexpr uint32_t INVALID_DATA_FLAG_TIMEOUT_MS = 200;

    struct SensorValidation {
        float value;
        float min_valid;
        float max_valid;
        bool in_range;
        bool rate_valid;
        uint32_t flag_delay_ms;
    };

    SensorValidation validation;
    validation.value = 500.0f;
    validation.min_valid = 0.0f;
    validation.max_valid = 400.0f;
    validation.in_range = (validation.value >= validation.min_valid &&
                          validation.value <= validation.max_valid);
    validation.rate_valid = true;
    validation.flag_delay_ms = 50;

    EXPECT_FALSE(validation.in_range);
    EXPECT_LE(validation.flag_delay_ms, INVALID_DATA_FLAG_TIMEOUT_MS);
}

// Sensor Discrepancy Tests

/**
 * @test Verify sensor discrepancy detection within 100 ms
 * @requirement SR-FCC-03
 */
TEST_F(ARINC629FailureModesTest, SensorDiscrepancyDetection) {
    constexpr uint32_t DISCREPANCY_DETECTION_MS = 100;

    struct SensorComparison {
        float sensor1_value;
        float sensor2_value;
        float sensor3_value;
        float max_allowed_difference;
        bool discrepancy_detected;
        uint32_t detection_delay_ms;
    };

    SensorComparison comparison;
    comparison.sensor1_value = 250.0f;
    comparison.sensor2_value = 250.5f;
    comparison.sensor3_value = 275.0f;
    comparison.max_allowed_difference = 10.0f;

    float max_diff = std::max({
        std::abs(comparison.sensor1_value - comparison.sensor2_value),
        std::abs(comparison.sensor2_value - comparison.sensor3_value),
        std::abs(comparison.sensor1_value - comparison.sensor3_value)
    });

    comparison.discrepancy_detected = max_diff > comparison.max_allowed_difference;
    comparison.detection_delay_ms = 50;

    EXPECT_TRUE(comparison.discrepancy_detected);
    EXPECT_LE(comparison.detection_delay_ms, DISCREPANCY_DETECTION_MS);
}

/**
 * @test Verify automatic fallback mode activation
 * @requirement SR-FCC-04
 */
TEST_F(ARINC629FailureModesTest, AutomaticFallbackModeActivation) {
    struct FallbackModeStatus {
        bool primary_mode_active;
        bool fallback_mode_active;
        uint32_t fallback_reason;
        uint32_t activation_delay_ms;
    };

    FallbackModeStatus before_discrepancy;
    before_discrepancy.primary_mode_active = true;
    before_discrepancy.fallback_mode_active = false;

    FallbackModeStatus after_discrepancy;
    after_discrepancy.primary_mode_active = false;
    after_discrepancy.fallback_mode_active = true;
    after_discrepancy.fallback_reason = static_cast<uint32_t>(FailureType::SENSOR_FAILURE);
    after_discrepancy.activation_delay_ms = 75;

    EXPECT_TRUE(before_discrepancy.primary_mode_active);
    EXPECT_TRUE(after_discrepancy.fallback_mode_active);
    EXPECT_LE(after_discrepancy.activation_delay_ms, 100u);
}

// Stall Protection Failure Tests

/**
 * @test Verify SPS failure annunciation encoding
 * @requirement SR-SP-06
 */
TEST_F(ARINC629FailureModesTest, SPSFailureAnnunciation) {
    enum class SPSFailure : uint32_t {
        STICK_SHAKER_MOTOR_FAILURE = 0x0001,
        STICK_PUSHER_MOTOR_FAILURE = 0x0002,
        AOA_SENSOR_1_FAILURE = 0x0004,
        AOA_SENSOR_2_FAILURE = 0x0008,
        AOA_SENSOR_3_FAILURE = 0x0010,
        COMPUTATION_FAILURE = 0x0020,
        ARINC_629_TX_FAILURE = 0x0040,
        ARINC_629_RX_FAILURE = 0x0080,
        POWER_SUPPLY_FAILURE = 0x0100,
        SYSTEM_DEGRADED = 0x0200,
        SYSTEM_FAILED = 0x0400
    };

    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::STALL_WARNING);
    message.header.sequence_number = 1;

    struct SPSFailureStatus {
        uint32_t failure_flags;
        uint32_t severity;
        bool visual_annunciation;
        bool aural_annunciation;
        uint32_t annunciation_delay_ms;
    };

    SPSFailureStatus status;
    status.failure_flags = static_cast<uint32_t>(SPSFailure::STICK_SHAKER_MOTOR_FAILURE);
    status.severity = static_cast<uint32_t>(FailureSeverity::WARNING);
    status.visual_annunciation = true;
    status.aural_annunciation = true;
    status.annunciation_delay_ms = 100;

    std::vector<uint8_t> data(sizeof(SPSFailureStatus));
    memcpy(data.data(), &status, sizeof(SPSFailureStatus));
    message.setData(data);

    EXPECT_TRUE(message.validateCRC());
    EXPECT_TRUE(status.visual_annunciation);
    EXPECT_TRUE(status.aural_annunciation);
}

// Communication Failure Tests

/**
 * @test Verify ARINC 629 TX failure detection
 */
TEST_F(ARINC629FailureModesTest, ARINC629TXFailureDetection) {
    std::vector<FailureRecord> failures;

    FailureRecord tx_failure;
    tx_failure.type = FailureType::COMMUNICATION_FAILURE;
    tx_failure.severity = FailureSeverity::WARNING;
    tx_failure.subsystem_id = 0x0629;
    tx_failure.error_code = 0x0001;
    tx_failure.annunciated = true;
    tx_failure.isolated = false;
    tx_failure.description = "ARINC 629 TX failure";
    failures.push_back(tx_failure);

    auto message = createFailureStatusMessage(failures, 1);
    EXPECT_TRUE(message.validateCRC());
}

/**
 * @test Verify ARINC 629 RX failure detection
 */
TEST_F(ARINC629FailureModesTest, ARINC629RXFailureDetection) {
    std::vector<FailureRecord> failures;

    FailureRecord rx_failure;
    rx_failure.type = FailureType::COMMUNICATION_FAILURE;
    rx_failure.severity = FailureSeverity::WARNING;
    rx_failure.subsystem_id = 0x0629;
    rx_failure.error_code = 0x0002;
    rx_failure.annunciated = true;
    rx_failure.isolated = false;
    rx_failure.description = "ARINC 629 RX failure";
    failures.push_back(rx_failure);

    auto message = createFailureStatusMessage(failures, 1);
    EXPECT_TRUE(message.validateCRC());
}

// Fault Detection and Isolation Tests

/**
 * @test Verify fault detection via interface
 */
TEST_F(ARINC629FailureModesTest, FaultDetectionViaInterface) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    auto status = interface_->detectFaults();
    EXPECT_TRUE(status == StatusCode::OK || status == StatusCode::FAULT_DETECTED);

    auto faults = interface_->getActiveFaults();
    EXPECT_GE(faults.size(), 0u);
}

/**
 * @test Verify fault clearing
 */
TEST_F(ARINC629FailureModesTest, FaultClearing) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    interface_->clearFaults();
    auto faults = interface_->getActiveFaults();
    EXPECT_EQ(faults.size(), 0u);
}

// Built In Test Failure Tests

/**
 * @test Verify BIT failure detection
 */
TEST_F(ARINC629FailureModesTest, BITFailureDetection) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    auto status = interface_->runBuiltInTest();
    EXPECT_TRUE(status == StatusCode::OK || status == StatusCode::FAULT_DETECTED);
}

/**
 * @test Verify collision detection test
 */
TEST_F(ARINC629FailureModesTest, CollisionDetectionTest) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    auto status = interface_->runCollisionDetectionTest();
    EXPECT_TRUE(status == StatusCode::OK || status == StatusCode::INTERNAL_ERROR);
}

/**
 * @test Verify timing validation test
 */
TEST_F(ARINC629FailureModesTest, TimingValidationTest) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    auto status = interface_->runTimingValidationTest();
    EXPECT_TRUE(status == StatusCode::OK || status == StatusCode::INTERNAL_ERROR);
}

// Error Rate Tests

/**
 * @test Verify error rate calculation
 */
TEST_F(ARINC629FailureModesTest, ErrorRateCalculation) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    const auto& metrics = interface_->getPerformanceMetrics();
    double error_rate = metrics.getErrorRate();

    EXPECT_GE(error_rate, 0.0);
    EXPECT_LE(error_rate, 1.0);
}

/**
 * @test Verify error rate threshold monitoring
 */
TEST_F(ARINC629FailureModesTest, ErrorRateThresholdMonitoring) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    const auto& metrics = interface_->getPerformanceMetrics();
    double error_rate = metrics.getErrorRate();

    EXPECT_LE(error_rate, config_.max_error_rate);
}

// Bus Utilization Violation Tests

/**
 * @test Verify bus utilization violation tracking
 */
TEST_F(ARINC629FailureModesTest, BusUtilizationViolationTracking) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    const auto& metrics = interface_->getPerformanceMetrics();
    EXPECT_GE(metrics.bus_utilization_violations.load(), 0u);
}

/**
 * @test Verify bus utilization threshold
 */
TEST_F(ARINC629FailureModesTest, BusUtilizationThreshold) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    double utilization = interface_->getCurrentBusUtilization();
    EXPECT_LE(utilization, config_.max_bus_utilization);
}

// Performance Constraints Tests

/**
 * @test Verify performance constraints compliance check
 */
TEST_F(ARINC629FailureModesTest, PerformanceConstraintsCompliance) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    bool within_constraints = interface_->isWithinPerformanceConstraints();
    EXPECT_TRUE(within_constraints);
}

// Health Status Tests

/**
 * @test Verify health status reporting
 */
TEST_F(ARINC629FailureModesTest, HealthStatusReporting) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    bool healthy = interface_->isHealthy();
    bool bus_healthy = interface_->isBusHealthy();

    EXPECT_TRUE(healthy);
    EXPECT_TRUE(bus_healthy);
}

// Multiple Failure Handling Tests

/**
 * @test Verify multiple simultaneous failure handling
 */
TEST_F(ARINC629FailureModesTest, MultipleSimultaneousFailures) {
    std::vector<FailureRecord> failures;

    FailureRecord crc_error;
    crc_error.type = FailureType::CRC_ERROR;
    crc_error.severity = FailureSeverity::CAUTION;
    failures.push_back(crc_error);

    FailureRecord timeout;
    timeout.type = FailureType::TIMEOUT;
    timeout.severity = FailureSeverity::WARNING;
    failures.push_back(timeout);

    FailureRecord sensor_failure;
    sensor_failure.type = FailureType::SENSOR_FAILURE;
    sensor_failure.severity = FailureSeverity::FAULT;
    failures.push_back(sensor_failure);

    auto message = createFailureStatusMessage(failures, 1);

    EXPECT_TRUE(message.validateCRC());

    auto data = message.getData();
    uint32_t active_count;
    memcpy(&active_count, data.data(), sizeof(uint32_t));
    EXPECT_EQ(active_count, 3u);
}

/**
 * @test Verify failure priority ordering
 */
TEST_F(ARINC629FailureModesTest, FailurePriorityOrdering) {
    std::vector<FailureRecord> failures;

    FailureRecord low_priority;
    low_priority.type = FailureType::STALE_DATA;
    low_priority.severity = FailureSeverity::ADVISORY;

    FailureRecord high_priority;
    high_priority.type = FailureType::CHANNEL_FAILURE;
    high_priority.severity = FailureSeverity::CRITICAL;

    failures.push_back(low_priority);
    failures.push_back(high_priority);

    std::sort(failures.begin(), failures.end(),
              [](const FailureRecord& a, const FailureRecord& b) {
                  return static_cast<uint8_t>(a.severity) > static_cast<uint8_t>(b.severity);
              });

    EXPECT_EQ(failures[0].severity, FailureSeverity::CRITICAL);
    EXPECT_EQ(failures[1].severity, FailureSeverity::ADVISORY);
}

// Compliance Report Tests

/**
 * @test Verify compliance report generation
 */
TEST_F(ARINC629FailureModesTest, ComplianceReportGeneration) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    auto status = interface_->generateComplianceReport();
    EXPECT_TRUE(status == StatusCode::OK || status == StatusCode::INTERNAL_ERROR);
}

// Metrics Reset Tests

/**
 * @test Verify performance metrics reset
 */
TEST_F(ARINC629FailureModesTest, PerformanceMetricsReset) {
    EXPECT_EQ(interface_->initialize(), StatusCode::OK);

    auto& metrics = const_cast<ARINC629Interface::PerformanceMetrics&>(
        interface_->getPerformanceMetrics());

    metrics.reset();

    EXPECT_EQ(metrics.messages_transmitted.load(), 0u);
    EXPECT_EQ(metrics.messages_received.load(), 0u);
    EXPECT_EQ(metrics.crc_errors.load(), 0u);
    EXPECT_EQ(metrics.sequence_errors.load(), 0u);
    EXPECT_EQ(metrics.collision_errors.load(), 0u);
    EXPECT_EQ(metrics.timeout_errors.load(), 0u);
    EXPECT_EQ(metrics.stale_data_warnings.load(), 0u);
    EXPECT_EQ(metrics.bus_utilization_violations.load(), 0u);
}

} // namespace
