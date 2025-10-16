#include <gtest/gtest.h>
#include "sensor_timing_validation.h"
#include "sensor_interface.h"
#include "flight_control_computer.h"
#include <chrono>
#include <thread>
#include <vector>
#include <random>

using namespace ap;
using namespace std::chrono;

/**
 * @brief Test fixture for sensor timing validation
 */
class SensorTimingValidationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Get instance and initialize
        sensor_timing_validator_ = &SensorTimingValidation::getInstance();
        sensor_timing_validator_->initialize();
        sensor_timing_validator_->enableRealTimeMonitoring(true);

        // Reset statistics before each test
        sensor_timing_validator_->resetStatistics();

        // Register test sensors
        sensor_timing_validator_->registerSensor("test_airspeed", "airspeed");
        sensor_timing_validator_->registerSensor("test_altitude", "altitude");
        sensor_timing_validator_->registerSensor("test_attitude", "attitude");
    }

    void TearDown() override {
        // Reset statistics after each test
        sensor_timing_validator_->resetStatistics();
    }

    // Helper to simulate sensor update at specific rate
    void simulateSensorUpdate(const std::string& sensor_id, double rate_hz, int cycles) {
        auto period = milliseconds(static_cast<int>(1000.0 / rate_hz));

        for (int i = 0; i < cycles; i++) {
            auto monitor = sensor_timing_validator_->createMonitor(sensor_id);

            // Simulate sensor read
            monitor->recordReadStart();
            std::this_thread::sleep_for(microseconds(500)); // 0.5ms sensor read

            // Simulate validation
            monitor->recordValidationStart();
            std::this_thread::sleep_for(microseconds(200)); // 0.2ms validation

            // Simulate processing
            monitor->recordProcessingEnd();

            // Simulate loop end (total should be ~1ms)
            std::this_thread::sleep_for(microseconds(300));
            monitor->recordLoopEnd();

            // Sleep to maintain rate
            if (i < cycles - 1) {
                std::this_thread::sleep_for(period - milliseconds(1));
            }
        }
    }

    // Helper to simulate timing violations
    void simulateTimingViolations(const std::string& sensor_id, int violation_count) {
        for (int i = 0; i < violation_count; i++) {
            auto monitor = sensor_timing_validator_->createMonitor(sensor_id);

            monitor->recordReadStart();
            std::this_thread::sleep_for(milliseconds(30)); // Excessive read time

            monitor->recordValidationStart();
            std::this_thread::sleep_for(milliseconds(25)); // Excessive validation

            monitor->recordProcessingEnd();
            monitor->recordLoopEnd();

            // This creates ~55ms latency, exceeding 50ms requirement
            std::this_thread::sleep_for(milliseconds(10));
        }
    }

    SensorTimingValidation* sensor_timing_validator_;
};

// Test 1: Basic initialization and registration
TEST_F(SensorTimingValidationTest, InitializationAndRegistration) {
    // Test initialization
    EXPECT_EQ(sensor_timing_validator_->initialize(), StatusCode::OK);

    // Test sensor registration
    EXPECT_EQ(sensor_timing_validator_->registerSensor("new_sensor", "test_type"), StatusCode::OK);

    // Test duplicate registration
    EXPECT_EQ(sensor_timing_validator_->registerSensor("new_sensor", "test_type"),
              StatusCode::ERROR_ALREADY_EXISTS);
}

// Test 2: Nominal 50Hz update rate compliance
TEST_F(SensorTimingValidationTest, NominalUpdateRateCompliance) {
    const std::string sensor_id = "test_airspeed";

    // Simulate sensor updates at 50Hz for 100 cycles
    simulateSensorUpdate(sensor_id, 50.0, 100);

    // Check statistics
    auto stats = sensor_timing_validator_->getSensorStatistics(sensor_id);

    // Verify rate is close to 50Hz (allow 2% tolerance)
    EXPECT_NEAR(stats.avg_rate_hz, 50.0, 1.0);
    EXPECT_GE(stats.min_rate_hz, 48.0);
    EXPECT_LE(stats.max_rate_hz, 52.0);

    // Verify no violations
    EXPECT_EQ(stats.rate_violations, 0);
    EXPECT_EQ(stats.latency_violations, 0);
    EXPECT_EQ(stats.loop_delay_violations, 0);

    // Verify compliance
    EXPECT_TRUE(sensor_timing_validator_->isSensorCompliant(sensor_id));
    EXPECT_TRUE(sensor_timing_validator_->enforceNominalUpdateRate(sensor_id));
}

// Test 3: Rate violation detection (below 40Hz)
TEST_F(SensorTimingValidationTest, RateViolationDetection) {
    const std::string sensor_id = "test_altitude";

    // Simulate sensor updates at 35Hz (below 40Hz minimum)
    simulateSensorUpdate(sensor_id, 35.0, 50);

    auto stats = sensor_timing_validator_->getSensorStatistics(sensor_id);

    // Verify rate violations detected
    EXPECT_GT(stats.rate_violations, 0);
    EXPECT_LT(stats.min_rate_hz, 40.0);

    // Verify sensor is non-compliant
    EXPECT_FALSE(sensor_timing_validator_->isSensorCompliant(sensor_id));

    // Verify system is non-compliant
    EXPECT_FALSE(sensor_timing_validator_->isSystemCompliant());
}

// Test 4: Pipeline latency validation
TEST_F(SensorTimingValidationTest, PipelineLatencyValidation) {
    const std::string sensor_id = "test_attitude";

    // Create measurements with different latencies
    std::vector<double> latencies_ms = {10.0, 20.0, 45.0, 55.0, 30.0}; // One exceeds 50ms

    for (double latency : latencies_ms) {
        SensorTimingValidation::SensorTimingMeasurement measurement;
        measurement.sensor_id = sensor_id;
        measurement.total_pipeline_latency_ms = latency;
        measurement.loop_delay_ms = latency + 5.0;
        measurement.instantaneous_rate_hz = 50.0;
        measurement.update_period_ms = 20.0;

        // Check compliance
        measurement.pipeline_latency_compliant = (latency <= 50.0);
        measurement.loop_delay_compliant = (measurement.loop_delay_ms <= 40.0);
        measurement.rate_compliant = true;
        measurement.overall_compliant = measurement.pipeline_latency_compliant &&
                                       measurement.loop_delay_compliant &&
                                       measurement.rate_compliant;

        sensor_timing_validator_->recordMeasurement(measurement);
    }

    auto stats = sensor_timing_validator_->getSensorStatistics(sensor_id);

    // Verify latency violation detected (55ms > 50ms limit)
    EXPECT_GT(stats.latency_violations, 0);
    EXPECT_GT(stats.max_pipeline_latency_ms, 50.0);
}

// Test 5: Loop delay validation (40ms requirement)
TEST_F(SensorTimingValidationTest, LoopDelayValidation) {
    const std::string sensor_id = "test_airspeed";

    // Test measurements with various loop delays
    std::vector<double> loop_delays_ms = {20.0, 35.0, 42.0, 38.0}; // One exceeds 40ms

    for (double delay : loop_delays_ms) {
        bool compliant = sensor_timing_validator_->validateLoopDelay(sensor_id, delay);

        if (delay > 40.0) {
            EXPECT_FALSE(compliant);
        } else {
            EXPECT_TRUE(compliant);
        }
    }
}

// Test 6: Fault detection timing (100ms requirement)
TEST_F(SensorTimingValidationTest, FaultDetectionTiming) {
    // Test various fault detection times
    EXPECT_TRUE(sensor_timing_validator_->validateFaultDetectionTiming(50.0));   // 50ms - OK
    EXPECT_TRUE(sensor_timing_validator_->validateFaultDetectionTiming(99.0));   // 99ms - OK
    EXPECT_TRUE(sensor_timing_validator_->validateFaultDetectionTiming(100.0));  // 100ms - OK
    EXPECT_FALSE(sensor_timing_validator_->validateFaultDetectionTiming(101.0)); // 101ms - Fail
    EXPECT_FALSE(sensor_timing_validator_->validateFaultDetectionTiming(150.0)); // 150ms - Fail
}

// Test 7: Real-time monitoring with timing violations
TEST_F(SensorTimingValidationTest, RealTimeMonitoringWithViolations) {
    const std::string sensor_id = "test_altitude";

    // Set up violation callback
    int violation_count = 0;
    sensor_timing_validator_->setViolationCallback(
        [&violation_count](const SensorTimingValidation::TimingViolationEvent& event) {
            violation_count++;
            EXPECT_FALSE(event.sensor_id.empty());
            EXPECT_FALSE(event.violation_type.empty());
            EXPECT_GT(event.measured_value, 0.0);
        }
    );

    // Simulate timing violations
    simulateTimingViolations(sensor_id, 5);

    // Allow time for callbacks
    std::this_thread::sleep_for(milliseconds(10));

    // Verify violations were detected and callback was triggered
    EXPECT_GT(violation_count, 0);

    auto violations = sensor_timing_validator_->getRecentViolations(sensor_id);
    EXPECT_FALSE(violations.empty());
}

// Test 8: System-wide timing health
TEST_F(SensorTimingValidationTest, SystemTimingHealth) {
    // Simulate good sensor
    simulateSensorUpdate("test_airspeed", 50.0, 20);

    // Simulate problematic sensor
    simulateSensorUpdate("test_altitude", 35.0, 20); // Below 40Hz

    // Get system health
    auto health = sensor_timing_validator_->getSystemHealth();

    // System should be non-compliant due to one bad sensor
    EXPECT_FALSE(health.overall_compliant);
    EXPECT_GT(health.total_rate_violations, 0);

    // Check individual sensor compliance
    EXPECT_TRUE(health.sensor_compliance["test_airspeed"]);
    EXPECT_FALSE(health.sensor_compliance["test_altitude"]);
}

// Test 9: Timing margins calculation
TEST_F(SensorTimingValidationTest, TimingMargins) {
    const std::string sensor_id = "test_attitude";

    // Simulate sensor at 45Hz (above 40Hz minimum but below 50Hz nominal)
    simulateSensorUpdate(sensor_id, 45.0, 50);

    auto margins = sensor_timing_validator_->getTimingMargins(sensor_id);

    // Check update rate margin (should be positive but small)
    EXPECT_GT(margins["update_rate"], 0.0);  // Above minimum
    EXPECT_LT(margins["update_rate"], 25.0); // But not by much
}

// Test 10: Compliance reporting
TEST_F(SensorTimingValidationTest, ComplianceReporting) {
    // Simulate mixed compliance scenarios
    simulateSensorUpdate("test_airspeed", 50.0, 30);  // Good
    simulateSensorUpdate("test_altitude", 42.0, 30);  // Marginal
    simulateTimingViolations("test_attitude", 3);     // Bad

    // Generate compliance report
    std::string report_file = "test_sensor_timing_compliance.txt";
    EXPECT_TRUE(sensor_timing_validator_->generateComplianceReport(report_file));

    // Export timing data
    std::string data_file = "test_sensor_timing_data.csv";
    EXPECT_TRUE(sensor_timing_validator_->exportTimingData(data_file));

    // Verify system compliance status
    EXPECT_FALSE(sensor_timing_validator_->isSystemCompliant());
}

// Test 11: Integration with SensorInterface
TEST_F(SensorTimingValidationTest, SensorInterfaceIntegration) {
    // Create sensor interface
    SensorInterface sensor_interface;

    // Initialize (which should register sensors with timing validation)
    EXPECT_EQ(sensor_interface.initialize(), StatusCode::OK);

    // Check if timing is compliant initially
    EXPECT_TRUE(sensor_interface.isSensorTimingCompliant());

    // Generate timing report
    std::string report_file = "test_sensor_interface_timing.txt";
    EXPECT_TRUE(sensor_interface.generateSensorTimingComplianceReport(report_file));
}

// Test 12: FCC integration test
TEST_F(SensorTimingValidationTest, FCCIntegration) {
    // Create FCC at 50Hz
    FlightControlComputer fcc(50.0);

    // Initialize FCC
    EXPECT_EQ(fcc.initialize(), StatusCode::OK);

    // Create sensor data
    SensorData sensor_data;
    sensor_data.airspeed_valid = true;
    sensor_data.altitude_valid = true;
    sensor_data.attitude_valid = true;
    sensor_data.state.airspeed = 150.0;
    sensor_data.state.altitude = 10000.0;
    sensor_data.state.attitude = {0.0, 0.0, 90.0};

    // Update sensor data
    EXPECT_EQ(fcc.updateSensorData(sensor_data), StatusCode::OK);

    // Generate sensor timing report
    std::string report_file = "test_fcc_sensor_timing.txt";
    EXPECT_TRUE(fcc.generateSensorTimingReport(report_file));
}

// Test 13: Stress test - high frequency updates
TEST_F(SensorTimingValidationTest, StressTestHighFrequency) {
    const std::string sensor_id = "test_airspeed";

    // Simulate very high frequency updates (100Hz)
    auto start = steady_clock::now();
    int update_count = 0;

    while (duration_cast<seconds>(steady_clock::now() - start).count() < 2) {
        auto monitor = sensor_timing_validator_->createMonitor(sensor_id);
        monitor->recordReadStart();
        monitor->recordValidationStart();
        monitor->recordProcessingEnd();
        monitor->recordLoopEnd();

        update_count++;
        std::this_thread::sleep_for(microseconds(9000)); // ~100Hz
    }

    auto stats = sensor_timing_validator_->getSensorStatistics(sensor_id);

    // Should handle high frequency without issues
    EXPECT_GT(stats.avg_rate_hz, 90.0);
    EXPECT_GT(update_count, 180); // At least 90% of expected updates
}

// Test 14: Concurrent sensor updates
TEST_F(SensorTimingValidationTest, ConcurrentSensorUpdates) {
    std::vector<std::thread> threads;
    std::vector<std::string> sensors = {"sensor1", "sensor2", "sensor3", "sensor4"};

    // Register sensors
    for (const auto& sensor : sensors) {
        sensor_timing_validator_->registerSensor(sensor, "concurrent_test");
    }

    // Start concurrent updates
    for (const auto& sensor : sensors) {
        threads.emplace_back([this, sensor]() {
            simulateSensorUpdate(sensor, 50.0, 20);
        });
    }

    // Wait for all threads
    for (auto& thread : threads) {
        thread.join();
    }

    // Check all sensors are compliant
    for (const auto& sensor : sensors) {
        EXPECT_TRUE(sensor_timing_validator_->isSensorCompliant(sensor));
    }
}

// Test 15: Reset and recovery
TEST_F(SensorTimingValidationTest, ResetAndRecovery) {
    const std::string sensor_id = "test_airspeed";

    // Simulate violations
    simulateTimingViolations(sensor_id, 5);

    auto stats_before = sensor_timing_validator_->getSensorStatistics(sensor_id);
    EXPECT_GT(stats_before.latency_violations, 0);

    // Reset statistics
    sensor_timing_validator_->resetStatistics(sensor_id);

    auto stats_after = sensor_timing_validator_->getSensorStatistics(sensor_id);
    EXPECT_EQ(stats_after.latency_violations, 0);
    EXPECT_EQ(stats_after.total_measurements, 0);

    // Simulate good behavior
    simulateSensorUpdate(sensor_id, 50.0, 20);

    // Should be compliant again
    EXPECT_TRUE(sensor_timing_validator_->isSensorCompliant(sensor_id));
}

// Main test runner
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}