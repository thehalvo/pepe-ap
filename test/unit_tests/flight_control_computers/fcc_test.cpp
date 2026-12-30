#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "fcc_memory_protection_test_support.h"
#include "control_laws.h"
#include "ap_types.h"
#include "logger.h"
#include "redundancy_manager.h"
#include "timing_validation.h"
#include <gtest/gtest.h>
#include <atomic>
#include <cmath>
#include <string>
#include <memory>
#include <thread>
#include <chrono>
#include <limits>

namespace ap {
namespace test {

class FlightControlComputerTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create a flight control computer with 100Hz update rate for faster tests
        fcc = std::make_unique<FlightControlComputer>(100.0);
        ASSERT_TRUE(fcc != nullptr);
        ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
        
        // Initialize the FCC
        StatusCode status = fcc->initialize();
        ASSERT_EQ(status, StatusCode::OK);
    }
    
    void TearDown() override {
        // Ensure the FCC is stopped
        if (fcc) {
            fcc->stop();
        }
    }
    
    // Helper to create valid sensor data
    static SensorData createValidSensorData() {
        SensorData data;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        
        data.state.airspeed = 250.0;
        data.state.altitude = 10000.0;
        data.state.attitude.pitch = 2.5;
        data.state.attitude.roll = 0.0;
        data.state.attitude.yaw = 45.0;
        data.state.angle_of_attack = 2.0;
        
        return data;
    }

    void deliverNominalSample(SensorData sample) {
        using namespace std::chrono_literals;
        sample.timestamp = sample.state.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(fcc->updateSensorData(sample), StatusCode::OK);
        // The first cycle establishes the CPU baseline. Observe the next receipt
        // while this input is still within its nominal latency budget.
        double first_delay = -1.0;
        do {
            const auto timing = FCCTimingValidation::getLatestBreakdown();
            if (timing.loopDelayMeasured && timing.sensorInputTime == sample.timestamp) {
                if (first_delay >= 0.0 && timing.totalLoopDelay > first_delay) return;
                first_delay = timing.totalLoopDelay;
            }
            std::this_thread::sleep_for(1ms);
        } while (std::chrono::steady_clock::now() < sample.timestamp + 40ms);
        FAIL() << "Expected two measured deliveries within 40 ms at 100 Hz. First delay "
               << first_delay << " ms, latest delay " << fcc->getInputToOutputLatency() << " ms";
    }

    void allowAccuracyScenarioTransitions() {
        auto* bounds = fcc->getSensorReasonablenessBounds();
        ASSERT_NE(bounds, nullptr);

        for (const char* parameter : {"heading", "altitude"}) {
            auto parameter_bounds = bounds->getParameterBounds(
                parameter, SensorReasonablenessBounds::FlightPhase::CRUISE);
            ASSERT_TRUE(parameter_bounds.has_value());
            parameter_bounds->max_rate_of_change = std::numeric_limits<double>::max();
            bounds->setParameterBounds(parameter, parameter_bounds.value());
            bounds->setPhaseSpecificBounds(
                parameter, SensorReasonablenessBounds::FlightPhase::CRUISE,
                parameter_bounds.value());
        }
    }

    std::unique_ptr<FlightControlComputer> fcc;
};

TEST_F(FlightControlComputerTest, SynchronizedPhasePersistsAcrossSensorUpdates) {
    RecordProperty("requirements", "FR-AFDM-04");
    FlightPhaseChangeEvent phase_change;
    phase_change.previous_phase = FlightPhase::TAXI;
    phase_change.new_phase = FlightPhase::TAKEOFF_ROLL;
    phase_change.is_automatic = true;

    ASSERT_EQ(fcc->onFlightPhaseChange(phase_change), StatusCode::OK);

    ASSERT_EQ(fcc->start(), StatusCode::OK);

    SensorData sensor_data = createValidSensorData();
    sensor_data.state.flight_phase = FlightPhase::CRUISE;
    sensor_data.timestamp = sensor_data.state.timestamp =
        std::chrono::steady_clock::now();
    ASSERT_EQ(fcc->updateSensorData(sensor_data), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    ASSERT_EQ(fcc->stop(), StatusCode::OK);

    const auto sync_metrics = fcc->getFlightPhaseSyncMetrics();
    EXPECT_EQ(sync_metrics.at("synchronized"), 1.0);
    EXPECT_EQ(sync_metrics.at("current_phase"),
              static_cast<double>(FlightPhase::TAKEOFF_ROLL));
    EXPECT_EQ(sensor_data.state.flight_phase, FlightPhase::CRUISE);
}

// Test FCC initialization
TEST_F(FlightControlComputerTest, Initialization) {
    // Verify initial state
    EXPECT_EQ(fcc->getMode(), AutopilotMode::NONE);
    EXPECT_TRUE(fcc->isHealthy());
    EXPECT_EQ(fcc->getCpuUtilization(), 0.0);
    EXPECT_EQ(fcc->getLastCycleTime(), 0.0);
    
    // Control commands should be neutral after initialization
    ControlCommands cmds = fcc->getControlCommands();
    EXPECT_NEAR(cmds.elevator, 0.0, 1e-6);
    EXPECT_NEAR(cmds.aileron, 0.0, 1e-6);
    EXPECT_NEAR(cmds.rudder, 0.0, 1e-6);
    EXPECT_NEAR(cmds.throttle, 0.0, 1e-6);
}

// Test mode setting
TEST_F(FlightControlComputerTest, ModeSelection) {
    // Set various modes and verify
    EXPECT_EQ(fcc->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::ALTITUDE_HOLD);
    
    EXPECT_EQ(fcc->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::HEADING_HOLD);
    
    EXPECT_EQ(fcc->setMode(AutopilotMode::APPROACH), StatusCode::OK);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::APPROACH);
    
    EXPECT_EQ(fcc->setMode(AutopilotMode::NONE), StatusCode::OK);
    EXPECT_EQ(fcc->getMode(), AutopilotMode::NONE);
}

// Test sensor data update
TEST_F(FlightControlComputerTest, SensorDataUpdate) {
    SensorData data = createValidSensorData();
    
    // Update sensor data
    StatusCode status = fcc->updateSensorData(data);
    EXPECT_EQ(status, StatusCode::OK);
    
    // Since the FCC is not running, the control commands should still be neutral
    ControlCommands cmds = fcc->getControlCommands();
    EXPECT_NEAR(cmds.elevator, 0.0, 1e-6);
    EXPECT_NEAR(cmds.aileron, 0.0, 1e-6);
    EXPECT_NEAR(cmds.rudder, 0.0, 1e-6);
    EXPECT_NEAR(cmds.throttle, 0.0, 1e-6);
}

// Test start/stop behavior
TEST_F(FlightControlComputerTest, StartStop) {
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Starting an already running FCC should still return OK
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Update with valid sensor data
    SensorData data = createValidSensorData();
    fcc->updateSensorData(data);
    
    // Wait a bit for the control loop to run
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // Verify that after running for a bit, cycle time and CPU utilization are populated
    EXPECT_GT(fcc->getLastCycleTime(), 0.0);
    EXPECT_GT(fcc->getCpuUtilization(), 0.0);
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
    
    // Stopping an already stopped FCC should still return OK
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test health monitoring
TEST_F(FlightControlComputerTest, HealthMonitoring) {
    // Initially, the FCC should be healthy
    EXPECT_TRUE(fcc->isHealthy());
    
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Update with valid sensor data
    SensorData data = createValidSensorData();
    fcc->updateSensorData(data);
    
    // Let the FCC run for a bit
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // With normal operation, the FCC should remain healthy
    EXPECT_TRUE(fcc->isHealthy());
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test invalid sensor data handling
TEST_F(FlightControlComputerTest, InvalidSensorData) {
    // Create invalid sensor data
    SensorData invalid_data;
    invalid_data.airspeed_valid = false;
    invalid_data.altitude_valid = false;
    invalid_data.attitude_valid = false;
    
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Update with invalid sensor data
    fcc->updateSensorData(invalid_data);
    
    // Let the FCC run for a bit
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // Since we're supplying invalid sensor data, we expect neutral control commands
    ControlCommands cmds = fcc->getControlCommands();
    EXPECT_NEAR(cmds.elevator, 0.0, 1e-6);
    EXPECT_NEAR(cmds.aileron, 0.0, 1e-6);
    EXPECT_NEAR(cmds.rudder, 0.0, 1e-6);
    EXPECT_NEAR(cmds.throttle, 0.0, 1e-6);
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test timing constraints are met
TEST_F(FlightControlComputerTest, TimingConstraints) {
    // The specification requires FCC loops to complete in < 20ms
    // We'll start the FCC and check if the cycle time meets this requirement
    
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Update with valid sensor data
    SensorData data = createValidSensorData();
    fcc->updateSensorData(data);
    
    // Let the FCC run for multiple cycles
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Check cycle time
    EXPECT_LT(fcc->getLastCycleTime(), 20.0) << "FCC cycle time exceeds 20ms requirement";
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test comprehensive fault detection - sensor validation
TEST_F(FlightControlComputerTest, ComprehensiveFaultDetection_SensorValidation) {
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Test with out-of-range airspeed
    SensorData bad_airspeed_data = createValidSensorData();
    bad_airspeed_data.state.airspeed = 600.0; // Above maximum operating airspeed
    fcc->updateSensorData(bad_airspeed_data);
    
    // Let the FCC run and detect faults
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // The system should still be healthy for single fault in envelope protection
    EXPECT_TRUE(fcc->isHealthy());
    
    // Test with critical pitch angle
    SensorData critical_pitch_data = createValidSensorData();
    critical_pitch_data.state.attitude.pitch = 55.0; // Critical pitch angle
    fcc->updateSensorData(critical_pitch_data);
    
    // Let the FCC run and detect critical fault
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test comprehensive fault detection - control loop health
TEST_F(FlightControlComputerTest, ComprehensiveFaultDetection_ControlLoop) {
    // Start the FCC with altitude hold mode
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    EXPECT_EQ(fcc->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Provide valid sensor data
    SensorData data = createValidSensorData();
    fcc->updateSensorData(data);
    
    // Let the system run and generate control commands
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Check that control commands are being generated
    ControlCommands cmds = fcc->getControlCommands();
    // With altitude hold mode, there may be some control activity
    
    // The system should remain healthy during normal operation
    EXPECT_TRUE(fcc->isHealthy());
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test comprehensive fault detection - timing violations
TEST_F(FlightControlComputerTest, ComprehensiveFaultDetection_TimingViolations) {
    // Start the FCC with a lower update rate to potentially cause timing issues
    auto slow_fcc = std::make_unique<FlightControlComputer>(10.0); // 10Hz instead of 100Hz
    ASSERT_TRUE(connectSimulationMemoryProtection(*slow_fcc));
    ASSERT_EQ(slow_fcc->initialize(), StatusCode::OK);
    EXPECT_EQ(slow_fcc->start(), StatusCode::OK);
    
    // Provide sensor data
    SensorData data = createValidSensorData();
    slow_fcc->updateSensorData(data);
    
    // Let it run for a while to see if timing violations are detected
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    
    // Check cycle time - should be much larger for 10Hz operation
    EXPECT_GT(slow_fcc->getLastCycleTime(), 50.0); // 100ms cycle time expected for 10Hz
    
    // Stop the FCC
    EXPECT_EQ(slow_fcc->stop(), StatusCode::OK);
}

// Test comprehensive fault detection - flight envelope protection
TEST_F(FlightControlComputerTest, ComprehensiveFaultDetection_EnvelopeProtection) {
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Test minimum airspeed violation
    SensorData low_speed_data = createValidSensorData();
    low_speed_data.state.airspeed = 40.0; // Below minimum safe airspeed
    fcc->updateSensorData(low_speed_data);
    
    // Let the system detect the fault
    std::this_thread::sleep_for(std::chrono::milliseconds(150)); // Allow time for detection
    
    // Test maximum altitude violation
    SensorData high_alt_data = createValidSensorData();
    high_alt_data.state.altitude = 50000.0; // Above maximum operating altitude
    fcc->updateSensorData(high_alt_data);
    
    // Let the system detect the fault
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    
    // Test critical angle of attack
    SensorData high_aoa_data = createValidSensorData();
    high_aoa_data.state.angle_of_attack = 25.0; // Critical AOA
    fcc->updateSensorData(high_aoa_data);
    
    // Let the system detect the critical fault
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test comprehensive fault detection - sensor trend analysis
TEST_F(FlightControlComputerTest, ComprehensiveFaultDetection_TrendAnalysis) {
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    RecordProperty("requirements", "FR-FCC-02 FR-FCC-03 SR-FCC-03 FR-SIF-06 SR-SIF-05");
    ASSERT_EQ(fcc->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc->setTargets(10000.0, 45.0);
    // Provide consistent sensor data for several cycles to build history
    SensorData consistent_data = createValidSensorData();
    consistent_data.state.airspeed = 250.0;
    
    for (int i = 0; i < 15; ++i) {
        consistent_data.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(fcc->updateSensorData(consistent_data), StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    ASSERT_TRUE(fcc->getAutopilotCommands().valid);
    
    // Now provide anomalous data that should trigger trend detection
    SensorData anomaly_data = createValidSensorData();
    anomaly_data.state.airspeed = 350.0; // Sudden jump in airspeed
    ASSERT_EQ(fcc->updateSensorData(anomaly_data), StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(fcc->getAutopilotCommands().valid);
    EXPECT_FALSE(fcc->getControlCommands().valid);
    
    // Let the system detect the trend anomaly
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // The previous observation remains current only for device health.
    // The accepted control source must be the configured safe target.
    EXPECT_TRUE(fcc->isHealthy());
    EXPECT_FALSE(fcc->getAutopilotCommands().valid);
    EXPECT_FALSE(fcc->getControlCommands().valid);
    const auto safe_delivery = fcc->getActuatorDelivery();
    EXPECT_EQ(safe_delivery.source, FCCActuatorSource::SAFE_STATE);
    EXPECT_EQ(safe_delivery.channel_mask, 0U);
    EXPECT_EQ(safe_delivery.input_sequence, 0U);
    std::this_thread::sleep_until(consistent_data.timestamp + std::chrono::milliseconds(151));
    EXPECT_FALSE(fcc->isHealthy());
    EXPECT_FALSE(fcc->getControlCommands().valid);
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test fault detection performance and statistics
TEST_F(FlightControlComputerTest, FaultDetectionPerformance) {
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Run the system with various fault conditions
    std::vector<SensorData> test_data;
    
    // Normal data
    test_data.push_back(createValidSensorData());
    
    // Envelope violation data
    SensorData envelope_violation = createValidSensorData();
    envelope_violation.state.airspeed = 550.0; // High airspeed
    test_data.push_back(envelope_violation);
    
    // Invalid sensor data
    SensorData invalid_data = createValidSensorData();
    invalid_data.airspeed_valid = false;
    invalid_data.altitude_valid = false;
    test_data.push_back(invalid_data);
    
    // Run through test scenarios
    for (const auto& data : test_data) {
        fcc->updateSensorData(data);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    
    // Verify fault detection is operating within timing requirements
    // The fault detection should complete within 100ms per DO-178C requirements
    EXPECT_LT(fcc->getLastCycleTime(), 20.0) << "Total cycle time exceeds requirements";
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test altitude hold accuracy verification (±50 ft requirement)
TEST_F(FlightControlComputerTest, AltitudeHoldAccuracyVerification) {
    // Set altitude hold mode and target altitude
    EXPECT_EQ(fcc->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc->setTargets(10000.0, 0.0, 0.0); // Target 10,000 ft altitude
    
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Test case 1: Within accuracy requirement (±50 ft)
    SensorData data_within_spec = createValidSensorData();
    data_within_spec.state.altitude = 10025.0; // 25 ft error - within spec
    fcc->updateSensorData(data_within_spec);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // Should validate altitude accuracy as true
    EXPECT_TRUE(fcc->validateAltitudeAccuracy());
    EXPECT_LE(fcc->getAltitudeTrackingError(), 50.0);
    
    // Test case 2: Outside accuracy requirement (>±50 ft)
    SensorData data_outside_spec = createValidSensorData();
    data_outside_spec.state.altitude = 10075.0; // 75 ft error - outside spec
    fcc->updateSensorData(data_outside_spec);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // Should validate altitude accuracy as false
    EXPECT_FALSE(fcc->validateAltitudeAccuracy());
    EXPECT_GT(fcc->getAltitudeTrackingError(), 50.0);
    
    // Test case 3: Exactly at boundary
    SensorData data_at_boundary = createValidSensorData();
    data_at_boundary.state.altitude = 10050.0; // Exactly 50 ft error
    fcc->updateSensorData(data_at_boundary);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // Should validate altitude accuracy as true (at boundary)
    EXPECT_TRUE(fcc->validateAltitudeAccuracy());
    EXPECT_EQ(fcc->getAltitudeTrackingError(), 50.0);
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test heading hold accuracy verification (±2° requirement)
TEST_F(FlightControlComputerTest, HeadingHoldAccuracyVerification) {
    allowAccuracyScenarioTransitions();

    // Set heading hold mode and target heading
    EXPECT_EQ(fcc->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    fcc->setTargets(0.0, 90.0, 0.0); // Target 90° heading
    
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Test case 1: Within accuracy requirement (±2°)
    SensorData data_within_spec = createValidSensorData();
    data_within_spec.state.attitude.yaw = 91.5; // 1.5° error - within spec
    fcc->updateSensorData(data_within_spec);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // Should validate heading accuracy as true
    EXPECT_TRUE(fcc->validateHeadingAccuracy());
    EXPECT_LE(fcc->getHeadingTrackingError(), 2.0);
    
    // Test case 2: Outside accuracy requirement (>±2°)
    SensorData data_outside_spec = createValidSensorData();
    data_outside_spec.state.attitude.yaw = 93.5; // 3.5° error - outside spec
    fcc->updateSensorData(data_outside_spec);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // Should validate heading accuracy as false
    EXPECT_FALSE(fcc->validateHeadingAccuracy());
    EXPECT_GT(fcc->getHeadingTrackingError(), 2.0);
    
    // Test case 3: Test heading wraparound (359° to 1°)
    fcc->setTargets(0.0, 359.0, 0.0); // Target 359°
    SensorData data_wraparound = createValidSensorData();
    data_wraparound.state.attitude.yaw = 1.0; // 2° error across 0°/360° boundary
    fcc->updateSensorData(data_wraparound);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    
    // Should correctly handle wraparound and validate as true
    EXPECT_TRUE(fcc->validateHeadingAccuracy());
    EXPECT_LE(fcc->getHeadingTrackingError(), 2.0);
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test input-to-output latency validation (40ms requirement)
TEST_F(FlightControlComputerTest, InputOutputLatencyValidation) {
    RecordProperty("requirements", "PR-FCC-02 CR-PT-02");
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    ASSERT_NO_FATAL_FAILURE(deliverNominalSample(createValidSensorData()));
    
    // Check that latency is recorded
    Milliseconds latency = fcc->getInputToOutputLatency();
    EXPECT_GT(latency, 0.0); // Latency should be recorded
    
    // For normal operation with 100Hz update rate, latency should be well under 40ms
    EXPECT_LT(latency, 40.0) << "Input-to-output latency exceeds 40ms requirement";
    
    // Validate latency requirement
    EXPECT_TRUE(fcc->validateLatencyRequirement());
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

TEST_F(FlightControlComputerTest, BackdatedAcquisitionTimeReachesActuatorReceipt) {
    RecordProperty("requirements", "PR-FCC-02 CR-PT-02");
    using namespace std::chrono_literals;

    ASSERT_EQ(fcc->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc->setTargets(10000.0, 45.0);
    ASSERT_EQ(fcc->start(), StatusCode::OK);

    const auto newest_sample = std::chrono::steady_clock::now() - 4ms;
    const auto acquired_at = newest_sample - 12ms;
    SensorData sample = createValidSensorData();
    sample.timestamp = newest_sample;
    sample.state.timestamp = newest_sample;
    sample.state.oldest_contributing_sample = acquired_at;

    ASSERT_EQ(fcc->updateSensorData(sample), StatusCode::OK);

    FCCActuatorDelivery delivery;
    const auto deadline = std::chrono::steady_clock::now() + 250ms;
    while (std::chrono::steady_clock::now() < deadline) {
        delivery = fcc->getActuatorDelivery();
        if (delivery.source == FCCActuatorSource::CHANNEL_VOTE &&
            delivery.sample_time == acquired_at) {
            break;
        }
        std::this_thread::sleep_for(1ms);
    }

    ASSERT_EQ(delivery.source, FCCActuatorSource::CHANNEL_VOTE);
    ASSERT_EQ(delivery.sample_time, acquired_at);
    ASSERT_GE(delivery.accepted_at, acquired_at);
    const double acquisition_to_receipt_ms =
        std::chrono::duration<double, std::milli>(delivery.accepted_at - acquired_at).count();
    EXPECT_GT(acquisition_to_receipt_ms, 12.0);
    const double measured_latency_ms = fcc->getInputToOutputLatency();
    EXPECT_TRUE(std::isfinite(measured_latency_ms));
    EXPECT_GE(measured_latency_ms + 0.5, acquisition_to_receipt_ms);

    SensorData invalid_sample = sample;
    invalid_sample.timestamp = TimePoint{};
    invalid_sample.state.oldest_contributing_sample = TimePoint{};
    EXPECT_EQ(fcc->updateSensorData(invalid_sample), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_TRUE(std::isnan(fcc->getInputToOutputLatency()));
    EXPECT_FALSE(fcc->validateLatencyRequirement());
    invalid_sample.timestamp = newest_sample;
    invalid_sample.state.oldest_contributing_sample = newest_sample + 1ms;
    EXPECT_EQ(fcc->updateSensorData(invalid_sample), StatusCode::ERROR_TIMING_VIOLATION);

    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

TEST_F(FlightControlComputerTest, CpuSamplingDoesNotLogFromTheControlCycle) {
    RecordProperty("requirements", "PR-FCC-01 PR-FCC-05");
    ASSERT_EQ(fcc->updateSensorData(createValidSensorData()), StatusCode::OK);
    std::atomic<unsigned int> callbacks{0};
    auto& logger = Logger::getInstance();
    const int handler = logger.addLogHandler([&callbacks](const LogMessage& message) {
        if (message.function == "validateCpuUtilization" ||
            (message.function == "isHealthy" &&
             message.message.find("CPU utilization") != std::string::npos)) {
            ++callbacks;
        }
    }, LogLevel::WARNING);
    ASSERT_GE(handler, 0);
    EXPECT_FALSE(fcc->validateCpuUtilization());
    EXPECT_TRUE(fcc->isHealthy());
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (!fcc->validateCpuUtilization() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_TRUE(fcc->validateCpuUtilization());
    EXPECT_FALSE(fcc->isInSafeState());
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
    EXPECT_TRUE(logger.removeLogHandler(handler));
    EXPECT_EQ(callbacks.load(), 0U);
    EXPECT_EQ(fcc->getExecutionBudgetOverrunCount(), 0U)
        << "Maximum excess cycle time in ms " << fcc->getMaximumExecutionBudgetOverrun();
}

TEST_F(FlightControlComputerTest, PersistentChannelLossRecordsHealthWithoutSynchronousCallbacks) {
    RecordProperty("requirements", "SR-FCC-06 SR-FCC-09 PR-FCC-01 DR-FCC-04");
    auto* channels = fcc->getRedundancyManager();
    ASSERT_NE(channels, nullptr);
    ASSERT_GE(channels->getChannelCount(), 2);
    ASSERT_EQ(fcc->updateSensorData(createValidSensorData()), StatusCode::OK);
    ASSERT_EQ(fcc->start(), StatusCode::OK);

    std::atomic<unsigned int> callbacks{0};
    auto& logger = Logger::getInstance();
    const int handler = logger.addLogHandler([&callbacks](const LogMessage& message) {
        if (message.function == "checkSubcomponentHealth" ||
            message.function == "performHealthCheck") {
            ++callbacks;
        }
    }, LogLevel::WARNING);
    ASSERT_GE(handler, 0);
    for (int channel = 0; channel < channels->getChannelCount(); ++channel) {
        channels->reportChannelFailure(channel, "Health event test");
    }

    for (int sample = 0; sample < 20; ++sample) {
        auto data = createValidSensorData();
        data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
        EXPECT_EQ(fcc->updateSensorData(data), StatusCode::OK);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_FALSE(fcc->isHealthy());
    EXPECT_TRUE(fcc->isInSafeState());
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
    EXPECT_TRUE(logger.removeLogHandler(handler));
    EXPECT_EQ(callbacks.load(), 0U);
    EXPECT_EQ(fcc->getDroppedSafetyEventCount(), 0U);

    FCCSafetyEvent event;
    uint32_t previous_failures = 0;
    while (fcc->tryReadSafetyEvent(event)) {
        if (event.code != FCCSafetyEventCode::HEALTH_CHECK_FAILED ||
            event.auxiliary_value != 0.0) continue;
        const auto failures = static_cast<uint32_t>(event.value);
        EXPECT_GT(event.cycle_id, 0U);
        EXPECT_NE(failures & FCCHealthFailure::REDUNDANCY_MANAGER_UNHEALTHY, 0U);
        EXPECT_NE(failures & FCCHealthFailure::SUBCOMPONENT, 0U);
        EXPECT_NE(failures, previous_failures);
        previous_failures = failures;
    }
    EXPECT_NE(previous_failures, 0U);
}

// Test CPU utilization monitoring with 70% threshold enforcement
TEST_F(FlightControlComputerTest, CpuUtilizationThresholdEnforcement) {
    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Update sensor data to generate some CPU load
    SensorData data = createValidSensorData();
    fcc->updateSensorData(data);
    
    // Wait for processing cycles
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Check CPU utilization is being tracked
    double cpu_util = fcc->getCpuUtilization();
    EXPECT_GT(cpu_util, 0.0); // Should have some utilization
    
    // For normal test conditions, CPU utilization should be well under 70%
    EXPECT_LT(cpu_util, 70.0) << "CPU utilization exceeds 70% threshold";
    
    // Validate CPU utilization requirement
    EXPECT_TRUE(fcc->validateCpuUtilization());
    
    // The system should remain healthy with normal CPU utilization
    EXPECT_TRUE(fcc->isHealthy());
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test performance requirements validation in different modes
TEST_F(FlightControlComputerTest, PerformanceValidationDifferentModes) {
    allowAccuracyScenarioTransitions();

    // Start the FCC
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Test in NONE mode (no tracking requirements apply)
    EXPECT_EQ(fcc->setMode(AutopilotMode::NONE), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(deliverNominalSample(createValidSensorData()));
    
    // Altitude and heading validation should return true (not applicable)
    EXPECT_TRUE(fcc->validateAltitudeAccuracy());
    EXPECT_TRUE(fcc->validateHeadingAccuracy());
    // Latency and CPU validation should still apply
    EXPECT_TRUE(fcc->validateLatencyRequirement());
    EXPECT_TRUE(fcc->validateCpuUtilization());
    
    // Test in APPROACH mode
    EXPECT_EQ(fcc->setMode(AutopilotMode::APPROACH), StatusCode::OK);
    fcc->setTargets(3000.0, 270.0, -500.0); // Approach altitude, heading, and descent rate
    
    SensorData approach_data = createValidSensorData();
    approach_data.state.altitude = 3010.0; // 10 ft error - within spec
    approach_data.state.attitude.yaw = 271.0; // 1° error - within spec
    ASSERT_NO_FATAL_FAILURE(deliverNominalSample(approach_data));
    
    // All requirements should be met in approach mode
    EXPECT_TRUE(fcc->validateAltitudeAccuracy());
    EXPECT_TRUE(fcc->validateHeadingAccuracy());
    EXPECT_TRUE(fcc->validateLatencyRequirement());
    EXPECT_TRUE(fcc->validateCpuUtilization());
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

// Test comprehensive performance monitoring
TEST_F(FlightControlComputerTest, ComprehensivePerformanceMonitoring) {
    allowAccuracyScenarioTransitions();

    // Start the FCC in altitude and heading hold mode
    EXPECT_EQ(fcc->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc->setTargets(15000.0, 180.0, 0.0);
    EXPECT_EQ(fcc->start(), StatusCode::OK);
    
    // Run through a series of test scenarios
    std::vector<std::pair<double, double>> test_scenarios = {
        {15000.0, 180.0},  // Perfect tracking
        {15025.0, 181.0},  // Small errors within spec
        {15045.0, 179.5},  // Boundary case for altitude
        {15010.0, 182.0},  // Both within spec
        {15070.0, 183.5}   // Both outside spec
    };
    
    for (const auto& scenario : test_scenarios) {
        SensorData test_data = createValidSensorData();
        test_data.state.altitude = scenario.first;
        test_data.state.attitude.yaw = scenario.second;
        ASSERT_NO_FATAL_FAILURE(deliverNominalSample(test_data));
        
        // Verify metrics are being recorded
        EXPECT_GE(fcc->getAltitudeTrackingError(), 0.0);
        EXPECT_GE(fcc->getHeadingTrackingError(), 0.0);
        EXPECT_GT(fcc->getInputToOutputLatency(), 0.0);
        EXPECT_GT(fcc->getCpuUtilization(), 0.0);
        
        // Check that validation functions work correctly
        bool alt_valid = fcc->validateAltitudeAccuracy();
        bool hdg_valid = fcc->validateHeadingAccuracy();
        bool lat_valid = fcc->validateLatencyRequirement();
        bool cpu_valid = fcc->validateCpuUtilization();
        
        // Validate accuracy based on expected results
        if (std::abs(scenario.first - 15000.0) <= 50.0) {
            EXPECT_TRUE(alt_valid) << "Altitude error: " << std::abs(scenario.first - 15000.0);
        } else {
            EXPECT_FALSE(alt_valid) << "Altitude error: " << std::abs(scenario.first - 15000.0);
        }
        
        // Latency and CPU should always be valid in test conditions
        EXPECT_TRUE(lat_valid);
        EXPECT_TRUE(cpu_valid);
    }
    
    // Stop the FCC
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
}

} // namespace test
} // namespace ap
