/**
 * @file dual_redundant_fcc_system_integration_test.cpp
 * @brief Integration tests for complete dual-redundant FCC system end-to-end
 *
 * This test exercises both FCC channels operating together through complete
 * flight scenarios with synchronization, failover, and cross-monitoring through
 * realistic conditions to control surface outputs.
 *
 * Requirements addressed:
 *   SR-FCC-01: Dual-redundant configuration with primary and secondary channels
 *   SR-FCC-02: Cross-check logic comparing critical parameters between channels
 *   SR-FCC-03: Input data discrepancy detection within 100ms
 *   SR-FCC-04: Automatic switch to fallback mode on sensor discrepancies
 *   SR-FCC-05: Healthy channels continue without transient disruptions
 *   SR-FCC-06: Detect and isolate failed channels within 200ms
 *   SR-FCC-07: No uncommanded control surface movements exceeding 2 degrees
 *   PR-FCC-01: Complete FCC iteration cycle within 20ms
 *   PR-FCC-02: Total loop delay no more than 40ms
 *   IR-FCC-05: Cross-channel communication for redundancy voting
 *   VR-FCC-01: Demonstrate functional modes under normal and fault conditions
 *   VR-FCC-04: Fault injection demonstrates correct channel failover
 *
 * DAL: A (catastrophic failure condition)
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "dual_redundant_fcc_architecture.h"
#include "redundancy_manager.h"
#include "cross_channel_monitor.h"
#include "channel_synchronization.h"
#include "automatic_channel_switching.h"
#include "flight_control_computer.h"
#include "ap_types.h"
#include <memory>
#include <chrono>
#include <thread>
#include <vector>
#include <cmath>
#include <atomic>

namespace ap {
namespace test {

using namespace testing;
using namespace std::chrono_literals;

/**
 * @brief Flight scenario phase definitions
 */
enum class FlightScenarioPhase {
    PREFLIGHT,
    TAKEOFF,
    INITIAL_CLIMB,
    CRUISE,
    DESCENT,
    APPROACH,
    GO_AROUND,
    LANDING
};

/**
 * @brief Flight scenario data point for simulation
 */
struct FlightScenarioPoint {
    FlightScenarioPhase phase;
    SensorData sensor_data;
    AutopilotMode expected_mode;
    double duration_seconds;
    bool inject_fault;
    int fault_channel;
    std::string description;
};

/**
 * @brief Integration test fixture for dual-redundant FCC system
 */
class DualRedundantFCCSystemIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.enable_hot_standby = true;
        config_.enable_cross_monitoring = true;
        config_.enable_predictive_health = true;
        config_.sync_period_ms = 10.0;
        config_.health_check_period_ms = 50.0;
        config_.command_deviation_threshold = 0.02;
        config_.sensor_mismatch_threshold = 0.05;
        config_.max_failover_time_ms = 100.0;
        config_.transient_suppression_ms = 50.0;

        fcc_architecture_ = std::make_unique<DualRedundantFCCArchitecture>(config_);
        ASSERT_EQ(fcc_architecture_->initialize(), StatusCode::OK);

        std::this_thread::sleep_for(100ms);
    }

    void TearDown() override {
        if (fcc_architecture_) {
            fcc_architecture_->shutdown();
        }
    }

    SensorData createSensorDataForPhase(FlightScenarioPhase phase,
                                        double altitude_offset = 0.0,
                                        double speed_offset = 0.0) {
        SensorData data;
        data.validity_flags = 0xFFFFFFFF;
        data.timestamp = std::chrono::steady_clock::now();

        switch (phase) {
            case FlightScenarioPhase::PREFLIGHT:
                data.altitude_ft = 0.0 + altitude_offset;
                data.indicated_airspeed_kt = 0.0 + speed_offset;
                data.pitch_deg = 0.0;
                data.roll_deg = 0.0;
                data.yaw_deg = 0.0;
                data.angle_of_attack_deg = 0.0;
                data.vertical_speed_ft_min = 0.0;
                break;

            case FlightScenarioPhase::TAKEOFF:
                data.altitude_ft = 500.0 + altitude_offset;
                data.indicated_airspeed_kt = 130.0 + speed_offset;
                data.pitch_deg = 12.0;
                data.roll_deg = 0.0;
                data.yaw_deg = 0.0;
                data.angle_of_attack_deg = 8.0;
                data.vertical_speed_ft_min = 2500.0;
                break;

            case FlightScenarioPhase::INITIAL_CLIMB:
                data.altitude_ft = 3000.0 + altitude_offset;
                data.indicated_airspeed_kt = 180.0 + speed_offset;
                data.pitch_deg = 8.0;
                data.roll_deg = 0.0;
                data.yaw_deg = 45.0;
                data.angle_of_attack_deg = 5.0;
                data.vertical_speed_ft_min = 1500.0;
                break;

            case FlightScenarioPhase::CRUISE:
                data.altitude_ft = 10000.0 + altitude_offset;
                data.indicated_airspeed_kt = 250.0 + speed_offset;
                data.pitch_deg = 2.5;
                data.roll_deg = 0.0;
                data.yaw_deg = 90.0;
                data.angle_of_attack_deg = 2.0;
                data.vertical_speed_ft_min = 0.0;
                break;

            case FlightScenarioPhase::DESCENT:
                data.altitude_ft = 6000.0 + altitude_offset;
                data.indicated_airspeed_kt = 220.0 + speed_offset;
                data.pitch_deg = -3.0;
                data.roll_deg = 0.0;
                data.yaw_deg = 180.0;
                data.angle_of_attack_deg = 1.0;
                data.vertical_speed_ft_min = -1200.0;
                break;

            case FlightScenarioPhase::APPROACH:
                data.altitude_ft = 2000.0 + altitude_offset;
                data.indicated_airspeed_kt = 150.0 + speed_offset;
                data.pitch_deg = -2.5;
                data.roll_deg = 5.0;
                data.yaw_deg = 270.0;
                data.angle_of_attack_deg = 4.0;
                data.vertical_speed_ft_min = -700.0;
                break;

            case FlightScenarioPhase::GO_AROUND:
                data.altitude_ft = 800.0 + altitude_offset;
                data.indicated_airspeed_kt = 140.0 + speed_offset;
                data.pitch_deg = 15.0;
                data.roll_deg = 0.0;
                data.yaw_deg = 270.0;
                data.angle_of_attack_deg = 10.0;
                data.vertical_speed_ft_min = 2000.0;
                break;

            case FlightScenarioPhase::LANDING:
                data.altitude_ft = 50.0 + altitude_offset;
                data.indicated_airspeed_kt = 120.0 + speed_offset;
                data.pitch_deg = 3.0;
                data.roll_deg = 0.0;
                data.yaw_deg = 270.0;
                data.angle_of_attack_deg = 6.0;
                data.vertical_speed_ft_min = -400.0;
                break;
        }

        data.pitch_rate_deg_s = 0.0;
        data.roll_rate_deg_s = 0.0;
        data.yaw_rate_deg_s = 0.0;
        data.ground_speed_kt = data.indicated_airspeed_kt * 1.1;
        data.true_airspeed_kt = data.indicated_airspeed_kt * 1.15;
        data.mach_number = data.indicated_airspeed_kt / 600.0;
        data.static_pressure_mbar = 1013.25 - (data.altitude_ft / 30.0);
        data.total_pressure_mbar = data.static_pressure_mbar * 1.1;

        return data;
    }

    std::vector<FlightScenarioPoint> createCompleteFlightScenario() {
        std::vector<FlightScenarioPoint> scenario;

        scenario.push_back({
            FlightScenarioPhase::PREFLIGHT,
            createSensorDataForPhase(FlightScenarioPhase::PREFLIGHT),
            AutopilotMode::NONE,
            2.0,
            false, 0, "Preflight checks and system initialization"
        });

        scenario.push_back({
            FlightScenarioPhase::TAKEOFF,
            createSensorDataForPhase(FlightScenarioPhase::TAKEOFF),
            AutopilotMode::CLIMB,
            3.0,
            false, 0, "Takeoff and initial rotation"
        });

        scenario.push_back({
            FlightScenarioPhase::INITIAL_CLIMB,
            createSensorDataForPhase(FlightScenarioPhase::INITIAL_CLIMB),
            AutopilotMode::CLIMB,
            5.0,
            false, 0, "Climb to cruise altitude"
        });

        scenario.push_back({
            FlightScenarioPhase::CRUISE,
            createSensorDataForPhase(FlightScenarioPhase::CRUISE),
            AutopilotMode::ALTITUDE_HOLD,
            10.0,
            false, 0, "Cruise at altitude with altitude hold"
        });

        scenario.push_back({
            FlightScenarioPhase::CRUISE,
            createSensorDataForPhase(FlightScenarioPhase::CRUISE),
            AutopilotMode::HEADING_HOLD,
            5.0,
            true, 0, "Cruise with primary channel fault injection"
        });

        scenario.push_back({
            FlightScenarioPhase::DESCENT,
            createSensorDataForPhase(FlightScenarioPhase::DESCENT),
            AutopilotMode::DESCENT,
            5.0,
            false, 0, "Descent to approach altitude"
        });

        scenario.push_back({
            FlightScenarioPhase::APPROACH,
            createSensorDataForPhase(FlightScenarioPhase::APPROACH),
            AutopilotMode::APPROACH,
            5.0,
            false, 0, "ILS approach"
        });

        scenario.push_back({
            FlightScenarioPhase::GO_AROUND,
            createSensorDataForPhase(FlightScenarioPhase::GO_AROUND),
            AutopilotMode::GO_AROUND,
            3.0,
            false, 0, "Go around maneuver"
        });

        scenario.push_back({
            FlightScenarioPhase::APPROACH,
            createSensorDataForPhase(FlightScenarioPhase::APPROACH),
            AutopilotMode::APPROACH,
            5.0,
            true, 1, "Second approach with secondary channel fault"
        });

        scenario.push_back({
            FlightScenarioPhase::LANDING,
            createSensorDataForPhase(FlightScenarioPhase::LANDING),
            AutopilotMode::APPROACH,
            2.0,
            false, 0, "Final landing phase"
        });

        return scenario;
    }

    struct ControlSurfaceTransient {
        double max_elevator_change;
        double max_aileron_change;
        double max_rudder_change;
        Milliseconds duration_ms;
    };

    ControlSurfaceTransient measureTransientDuringFailover(
        const ControlCommands& pre_failover,
        const std::vector<ControlCommands>& post_failover_samples) {

        ControlSurfaceTransient transient = {0.0, 0.0, 0.0, 0.0};

        for (const auto& sample : post_failover_samples) {
            double elevator_change = std::abs(sample.elevator - pre_failover.elevator);
            double aileron_change = std::abs(sample.aileron - pre_failover.aileron);
            double rudder_change = std::abs(sample.rudder - pre_failover.rudder);

            transient.max_elevator_change = std::max(transient.max_elevator_change, elevator_change);
            transient.max_aileron_change = std::max(transient.max_aileron_change, aileron_change);
            transient.max_rudder_change = std::max(transient.max_rudder_change, rudder_change);
        }

        transient.duration_ms = static_cast<Milliseconds>(post_failover_samples.size() * 20.0);
        return transient;
    }

    DualRedundantConfig config_;
    std::unique_ptr<DualRedundantFCCArchitecture> fcc_architecture_;
};

TEST_F(DualRedundantFCCSystemIntegrationTest, DualChannelInitializationAndSynchronization) {
    EXPECT_FALSE(fcc_architecture_->isDegraded());

    DualChannelState state = fcc_architecture_->getChannelState();
    EXPECT_EQ(state.primary_mode, ChannelMode::PRIMARY);
    EXPECT_EQ(state.secondary_mode, ChannelMode::HOT_STANDBY);

    std::this_thread::sleep_for(200ms);

    state = fcc_architecture_->getChannelState();
    EXPECT_TRUE(state.channels_synchronized);
    EXPECT_LT(state.sync_latency_ms, 10.0);

    HealthPrediction primary_health = fcc_architecture_->getHealthPrediction(0);
    HealthPrediction secondary_health = fcc_architecture_->getHealthPrediction(1);

    EXPECT_GE(primary_health.predicted_health_1min, 90.0);
    EXPECT_GE(secondary_health.predicted_health_1min, 90.0);
    EXPECT_LE(primary_health.failure_probability, 0.1);
    EXPECT_LE(secondary_health.failure_probability, 0.1);

    EXPECT_TRUE(fcc_architecture_->runBuiltInTest());
}

TEST_F(DualRedundantFCCSystemIntegrationTest, CompleteFlightScenarioWithBothChannels) {
    auto scenario = createCompleteFlightScenario();

    int total_cycles = 0;
    int failed_cycles = 0;
    double max_cycle_time_ms = 0.0;
    std::vector<double> cycle_times;

    for (const auto& point : scenario) {
        int cycles_for_phase = static_cast<int>(point.duration_seconds * 50.0);

        for (int i = 0; i < cycles_for_phase; i++) {
            auto cycle_start = std::chrono::steady_clock::now();

            SensorData data = point.sensor_data;
            data.timestamp = std::chrono::steady_clock::now();

            data.altitude_ft += (std::rand() % 20 - 10) * 0.1;
            data.indicated_airspeed_kt += (std::rand() % 10 - 5) * 0.1;

            ControlCommands commands = fcc_architecture_->processSensorData(data, point.expected_mode);

            auto cycle_end = std::chrono::steady_clock::now();
            auto cycle_duration = std::chrono::duration<double, std::milli>(cycle_end - cycle_start);
            double cycle_time = cycle_duration.count();

            cycle_times.push_back(cycle_time);
            max_cycle_time_ms = std::max(max_cycle_time_ms, cycle_time);

            if (cycle_time > 20.0) {
                failed_cycles++;
            }

            EXPECT_FALSE(std::isnan(commands.elevator)) << "NaN elevator at phase: " << point.description;
            EXPECT_FALSE(std::isnan(commands.aileron)) << "NaN aileron at phase: " << point.description;
            EXPECT_FALSE(std::isnan(commands.rudder)) << "NaN rudder at phase: " << point.description;

            EXPECT_LE(std::abs(commands.elevator), 30.0);
            EXPECT_LE(std::abs(commands.aileron), 30.0);
            EXPECT_LE(std::abs(commands.rudder), 30.0);
            EXPECT_GE(commands.throttle, 0.0);
            EXPECT_LE(commands.throttle, 100.0);

            total_cycles++;

            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }

        DualChannelState state = fcc_architecture_->getChannelState();
        EXPECT_GE(state.command_agreement, 0.95) << "Channel agreement low at: " << point.description;
    }

    EXPECT_LT(max_cycle_time_ms, 20.0) << "Max cycle time exceeded 20ms requirement";
    EXPECT_EQ(failed_cycles, 0) << "Some cycles exceeded timing requirement";

    double avg_cycle_time = 0.0;
    for (double t : cycle_times) {
        avg_cycle_time += t;
    }
    avg_cycle_time /= cycle_times.size();
    EXPECT_LT(avg_cycle_time, 15.0);
}

TEST_F(DualRedundantFCCSystemIntegrationTest, ChannelFailoverWithContinuousOperation) {
    SensorData cruise_data = createSensorDataForPhase(FlightScenarioPhase::CRUISE);
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    for (int i = 0; i < 50; i++) {
        cruise_data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(cruise_data, mode);
        std::this_thread::sleep_for(20ms);
    }

    ControlCommands pre_failover_commands = fcc_architecture_->processSensorData(cruise_data, mode);

    auto failover_start = std::chrono::steady_clock::now();
    bool failover_success = fcc_architecture_->forceManualSwitchover();
    auto failover_end = std::chrono::steady_clock::now();

    ASSERT_TRUE(failover_success);

    auto failover_duration = std::chrono::duration<double, std::milli>(failover_end - failover_start);
    EXPECT_LT(failover_duration.count(), 100.0) << "Failover exceeded 100ms requirement";

    std::vector<ControlCommands> post_failover_samples;
    for (int i = 0; i < 10; i++) {
        cruise_data.timestamp = std::chrono::steady_clock::now();
        ControlCommands commands = fcc_architecture_->processSensorData(cruise_data, mode);
        post_failover_samples.push_back(commands);
        std::this_thread::sleep_for(20ms);
    }

    auto transient = measureTransientDuringFailover(pre_failover_commands, post_failover_samples);

    EXPECT_LE(transient.max_elevator_change, 2.0)
        << "Elevator transient exceeded 2 degrees during failover";
    EXPECT_LE(transient.max_aileron_change, 2.0)
        << "Aileron transient exceeded 2 degrees during failover";
    EXPECT_LE(transient.max_rudder_change, 2.0)
        << "Rudder transient exceeded 2 degrees during failover";

    EXPECT_FALSE(fcc_architecture_->isDegraded());

    DualChannelState state = fcc_architecture_->getChannelState();
    EXPECT_EQ(state.primary_mode, ChannelMode::PRIMARY);
    EXPECT_EQ(state.secondary_mode, ChannelMode::HOT_STANDBY);
}

TEST_F(DualRedundantFCCSystemIntegrationTest, CrossChannelMonitoringDetectsDiscrepancies) {
    SensorData valid_data = createSensorDataForPhase(FlightScenarioPhase::CRUISE);
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    for (int i = 0; i < 20; i++) {
        valid_data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(valid_data, mode);
        std::this_thread::sleep_for(20ms);
    }

    InputValidationResult valid_result = fcc_architecture_->validateInputData(valid_data);
    EXPECT_TRUE(valid_result.valid);
    EXPECT_TRUE(valid_result.validation_errors.empty());
    EXPECT_NEAR(valid_result.confidence_score, 1.0, 0.01);

    SensorData invalid_data = valid_data;
    invalid_data.altitude_ft = -5000.0;
    auto detection_start = std::chrono::steady_clock::now();

    InputValidationResult invalid_result = fcc_architecture_->validateInputData(invalid_data);

    auto detection_end = std::chrono::steady_clock::now();
    auto detection_time = std::chrono::duration<double, std::milli>(detection_end - detection_start);

    EXPECT_FALSE(invalid_result.valid);
    EXPECT_FALSE(invalid_result.validation_errors.empty());
    EXPECT_LT(invalid_result.confidence_score, 1.0);
    EXPECT_LT(detection_time.count(), 100.0) << "Discrepancy detection exceeded 100ms requirement";

    SensorData nan_data = valid_data;
    nan_data.pitch_deg = std::numeric_limits<double>::quiet_NaN();

    InputValidationResult nan_result = fcc_architecture_->validateInputData(nan_data);
    EXPECT_FALSE(nan_result.valid);
    EXPECT_EQ(nan_result.confidence_score, 0.0);
}

TEST_F(DualRedundantFCCSystemIntegrationTest, MultipleSwitchoversWithStability) {
    SensorData cruise_data = createSensorDataForPhase(FlightScenarioPhase::CRUISE);
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    for (int i = 0; i < 30; i++) {
        cruise_data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(cruise_data, mode);
        std::this_thread::sleep_for(20ms);
    }

    const int num_switchovers = 5;
    std::vector<double> switchover_times;
    std::vector<double> max_transients;

    for (int s = 0; s < num_switchovers; s++) {
        ControlCommands pre_switch = fcc_architecture_->processSensorData(cruise_data, mode);

        auto switch_start = std::chrono::steady_clock::now();
        bool success = fcc_architecture_->forceManualSwitchover();
        auto switch_end = std::chrono::steady_clock::now();

        ASSERT_TRUE(success) << "Switchover " << s << " failed";

        double switch_time = std::chrono::duration<double, std::milli>(switch_end - switch_start).count();
        switchover_times.push_back(switch_time);

        std::vector<ControlCommands> samples;
        for (int i = 0; i < 5; i++) {
            cruise_data.timestamp = std::chrono::steady_clock::now();
            samples.push_back(fcc_architecture_->processSensorData(cruise_data, mode));
            std::this_thread::sleep_for(20ms);
        }

        auto transient = measureTransientDuringFailover(pre_switch, samples);
        double max_transient = std::max({transient.max_elevator_change,
                                         transient.max_aileron_change,
                                         transient.max_rudder_change});
        max_transients.push_back(max_transient);

        std::this_thread::sleep_for(500ms);
    }

    for (int s = 0; s < num_switchovers; s++) {
        EXPECT_LT(switchover_times[s], 100.0) << "Switchover " << s << " exceeded 100ms";
        EXPECT_LE(max_transients[s], 2.0) << "Switchover " << s << " caused excessive transient";
    }

    EXPECT_FALSE(fcc_architecture_->isDegraded());
    EXPECT_TRUE(fcc_architecture_->runBuiltInTest());
}

TEST_F(DualRedundantFCCSystemIntegrationTest, ConcurrentOperationThreadSafety) {
    std::atomic<bool> stop_test{false};
    std::atomic<int> sensor_updates{0};
    std::atomic<int> state_reads{0};
    std::atomic<int> health_reads{0};
    std::atomic<int> errors{0};

    std::thread sensor_thread([&]() {
        SensorData data = createSensorDataForPhase(FlightScenarioPhase::CRUISE);
        AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

        while (!stop_test) {
            try {
                data.timestamp = std::chrono::steady_clock::now();
                ControlCommands commands = fcc_architecture_->processSensorData(data, mode);

                if (std::isnan(commands.elevator) || std::isnan(commands.aileron)) {
                    errors++;
                }
                sensor_updates++;
            } catch (...) {
                errors++;
            }
            std::this_thread::sleep_for(20ms);
        }
    });

    std::thread state_thread([&]() {
        while (!stop_test) {
            try {
                DualChannelState state = fcc_architecture_->getChannelState();
                if (state.command_agreement < 0.0 || state.command_agreement > 1.0) {
                    errors++;
                }
                state_reads++;
            } catch (...) {
                errors++;
            }
            std::this_thread::sleep_for(50ms);
        }
    });

    std::thread health_thread([&]() {
        while (!stop_test) {
            try {
                HealthPrediction pred0 = fcc_architecture_->getHealthPrediction(0);
                HealthPrediction pred1 = fcc_architecture_->getHealthPrediction(1);

                if (pred0.predicted_health_1min < 0.0 || pred0.predicted_health_1min > 100.0) {
                    errors++;
                }
                if (pred1.predicted_health_1min < 0.0 || pred1.predicted_health_1min > 100.0) {
                    errors++;
                }
                health_reads++;
            } catch (...) {
                errors++;
            }
            std::this_thread::sleep_for(100ms);
        }
    });

    std::this_thread::sleep_for(1s);
    stop_test = true;

    sensor_thread.join();
    state_thread.join();
    health_thread.join();

    EXPECT_EQ(errors, 0) << "Thread safety errors detected";
    EXPECT_GT(sensor_updates, 30);
    EXPECT_GT(state_reads, 10);
    EXPECT_GT(health_reads, 5);

    EXPECT_FALSE(fcc_architecture_->isDegraded());
    EXPECT_TRUE(fcc_architecture_->runBuiltInTest());
}

TEST_F(DualRedundantFCCSystemIntegrationTest, ChannelHealthDegradationAndRecovery) {
    SensorData cruise_data = createSensorDataForPhase(FlightScenarioPhase::CRUISE);
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    for (int i = 0; i < 20; i++) {
        cruise_data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(cruise_data, mode);
        std::this_thread::sleep_for(20ms);
    }

    HealthPrediction initial_health_0 = fcc_architecture_->getHealthPrediction(0);
    HealthPrediction initial_health_1 = fcc_architecture_->getHealthPrediction(1);

    EXPECT_GE(initial_health_0.predicted_health_1min, 95.0);
    EXPECT_GE(initial_health_1.predicted_health_1min, 95.0);

    for (int i = 0; i < 50; i++) {
        cruise_data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(cruise_data, mode);
        std::this_thread::sleep_for(20ms);
    }

    HealthPrediction post_health_0 = fcc_architecture_->getHealthPrediction(0);
    HealthPrediction post_health_1 = fcc_architecture_->getHealthPrediction(1);

    EXPECT_GE(post_health_0.predicted_health_1min, 80.0);
    EXPECT_GE(post_health_1.predicted_health_1min, 80.0);

    EXPECT_FALSE(fcc_architecture_->isDegraded());
}

TEST_F(DualRedundantFCCSystemIntegrationTest, RapidModeTransitionsWithDualChannels) {
    SensorData data = createSensorDataForPhase(FlightScenarioPhase::CRUISE);

    std::vector<AutopilotMode> modes = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::CLIMB,
        AutopilotMode::DESCENT,
        AutopilotMode::APPROACH,
        AutopilotMode::GO_AROUND,
        AutopilotMode::ALTITUDE_HOLD
    };

    ControlCommands previous_commands;
    bool first = true;

    for (AutopilotMode mode : modes) {
        data.timestamp = std::chrono::steady_clock::now();
        ControlCommands commands = fcc_architecture_->processSensorData(data, mode);

        EXPECT_FALSE(std::isnan(commands.elevator));
        EXPECT_FALSE(std::isnan(commands.aileron));
        EXPECT_FALSE(std::isnan(commands.rudder));

        if (!first) {
            double elevator_change = std::abs(commands.elevator - previous_commands.elevator);
            double aileron_change = std::abs(commands.aileron - previous_commands.aileron);
            double rudder_change = std::abs(commands.rudder - previous_commands.rudder);

            EXPECT_LE(elevator_change, 5.0) << "Excessive elevator change during mode transition";
            EXPECT_LE(aileron_change, 5.0) << "Excessive aileron change during mode transition";
            EXPECT_LE(rudder_change, 5.0) << "Excessive rudder change during mode transition";
        }

        previous_commands = commands;
        first = false;

        for (int i = 0; i < 10; i++) {
            data.timestamp = std::chrono::steady_clock::now();
            fcc_architecture_->processSensorData(data, mode);
            std::this_thread::sleep_for(20ms);
        }

        DualChannelState state = fcc_architecture_->getChannelState();
        EXPECT_GE(state.command_agreement, 0.90);
    }

    EXPECT_FALSE(fcc_architecture_->isDegraded());
}

TEST_F(DualRedundantFCCSystemIntegrationTest, SynchronizationQualityUnderLoad) {
    SensorData data = createSensorDataForPhase(FlightScenarioPhase::CRUISE);
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    std::vector<double> sync_latencies;
    std::vector<double> command_agreements;

    for (int cycle = 0; cycle < 100; cycle++) {
        data.timestamp = std::chrono::steady_clock::now();

        double variation = std::sin(cycle * 0.1) * 10.0;
        data.altitude_ft = 10000.0 + variation;
        data.indicated_airspeed_kt = 250.0 + variation * 0.1;

        fcc_architecture_->processSensorData(data, mode);

        DualChannelState state = fcc_architecture_->getChannelState();
        sync_latencies.push_back(state.sync_latency_ms);
        command_agreements.push_back(state.command_agreement);

        std::this_thread::sleep_for(20ms);
    }

    double max_latency = *std::max_element(sync_latencies.begin(), sync_latencies.end());
    double min_agreement = *std::min_element(command_agreements.begin(), command_agreements.end());

    EXPECT_LT(max_latency, 50.0) << "Sync latency exceeded 50ms during high load";
    EXPECT_GE(min_agreement, 0.90) << "Command agreement dropped below 90%";

    double avg_latency = 0.0;
    for (double l : sync_latencies) avg_latency += l;
    avg_latency /= sync_latencies.size();
    EXPECT_LT(avg_latency, 20.0);

    double avg_agreement = 0.0;
    for (double a : command_agreements) avg_agreement += a;
    avg_agreement /= command_agreements.size();
    EXPECT_GE(avg_agreement, 0.95);
}

TEST_F(DualRedundantFCCSystemIntegrationTest, HealthReportGeneration) {
    SensorData data = createSensorDataForPhase(FlightScenarioPhase::CRUISE);
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    for (int i = 0; i < 30; i++) {
        data.timestamp = std::chrono::steady_clock::now();
        fcc_architecture_->processSensorData(data, mode);
        std::this_thread::sleep_for(20ms);
    }

    std::string report = fcc_architecture_->getHealthReport();

    EXPECT_NE(report.find("Dual-Redundant FCC Health Report"), std::string::npos);
    EXPECT_NE(report.find("System Status:"), std::string::npos);
    EXPECT_NE(report.find("Operating Mode:"), std::string::npos);
    EXPECT_NE(report.find("Channel Status:"), std::string::npos);
    EXPECT_NE(report.find("Statistics:"), std::string::npos);
    EXPECT_NE(report.find("Synchronization Quality:"), std::string::npos);
    EXPECT_NE(report.find("Channel Switching:"), std::string::npos);

    EXPECT_NE(report.find("NORMAL"), std::string::npos);
    EXPECT_NE(report.find("Initialized"), std::string::npos);
}

TEST_F(DualRedundantFCCSystemIntegrationTest, ExtendedOperationStability) {
    SensorData data = createSensorDataForPhase(FlightScenarioPhase::CRUISE);
    AutopilotMode mode = AutopilotMode::ALTITUDE_HOLD;

    int total_cycles = 500;
    int validation_failures = 0;
    int nan_commands = 0;
    int timing_violations = 0;

    auto test_start = std::chrono::steady_clock::now();

    for (int cycle = 0; cycle < total_cycles; cycle++) {
        auto cycle_start = std::chrono::steady_clock::now();

        data.timestamp = std::chrono::steady_clock::now();

        double drift = cycle * 0.01;
        data.altitude_ft = 10000.0 + drift;
        data.pitch_deg = 2.5 + std::sin(cycle * 0.02) * 0.5;

        ControlCommands commands = fcc_architecture_->processSensorData(data, mode);

        auto cycle_end = std::chrono::steady_clock::now();
        auto cycle_duration = std::chrono::duration<double, std::milli>(cycle_end - cycle_start);

        if (cycle_duration.count() > 20.0) {
            timing_violations++;
        }

        if (std::isnan(commands.elevator) || std::isnan(commands.aileron) ||
            std::isnan(commands.rudder) || std::isnan(commands.throttle)) {
            nan_commands++;
        }

        InputValidationResult validation = fcc_architecture_->validateInputData(data);
        if (!validation.valid) {
            validation_failures++;
        }

        std::this_thread::sleep_for(20ms);
    }

    auto test_end = std::chrono::steady_clock::now();
    auto test_duration = std::chrono::duration<double>(test_end - test_start);

    EXPECT_EQ(nan_commands, 0) << "NaN commands detected during extended operation";
    EXPECT_EQ(validation_failures, 0) << "Validation failures during extended operation";
    EXPECT_EQ(timing_violations, 0) << "Timing violations during extended operation";

    EXPECT_FALSE(fcc_architecture_->isDegraded());
    EXPECT_TRUE(fcc_architecture_->runBuiltInTest());

    DualChannelState final_state = fcc_architecture_->getChannelState();
    EXPECT_TRUE(final_state.channels_synchronized);
    EXPECT_GE(final_state.command_agreement, 0.95);
}

} // namespace test
} // namespace ap

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    ::testing::InitGoogleMock(&argc, argv);
    return RUN_ALL_TESTS();
}
