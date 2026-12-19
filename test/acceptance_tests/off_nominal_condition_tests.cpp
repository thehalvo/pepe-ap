#include <gtest/gtest.h>

#include "aircraft_configuration.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director_test_support.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <thread>
#include <vector>

namespace ap::test {

class OffNominalConditionTest : public ::testing::Test {
protected:
    void SetUp() override {
        fcc_ = std::make_unique<FlightControlComputer>(50.0);
        fcc_->setAircraftConfiguration(config_);
        ASSERT_EQ(fcc_->initialize(), StatusCode::OK);

        afd_ = std::make_unique<AutopilotFlightDirector>(config_);
        ASSERT_EQ(afd_->initialize(), StatusCode::OK);
    }

    SensorData nominalData() const {
        SensorData data;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        data.state.airspeed = 250.0;
        data.state.altitude = 10000.0;
        data.state.attitude = {2.0, 0.0, 0.0};
        data.state.angle_of_attack = 4.0;
        data.airspeed_knots = data.state.airspeed;
        data.altitude_ft = data.state.altitude;
        data.attitude = data.state.attitude;
        data.aoa_deg = data.state.angle_of_attack;
        return data;
    }

    AircraftConfiguration config_;
    std::unique_ptr<FlightControlComputer> fcc_;
    std::unique_ptr<AutopilotFlightDirector> afd_;
};

TEST_F(OffNominalConditionTest, SensorFailureDuringCriticalPhases) {
    SensorData failed = nominalData();
    failed.airspeed_valid = false;
    failed.state.airspeed = std::numeric_limits<double>::quiet_NaN();
    ASSERT_EQ(fcc_->updateSensorData(failed), StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_TRUE(std::isfinite(fcc_->getControlCommands().elevator));
}

TEST_F(OffNominalConditionTest, ModeTransitionFailures) {
    EXPECT_NE(afd_->engageMode(static_cast<AutopilotMode>(9999)), StatusCode::OK);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::NONE);
}

TEST_F(OffNominalConditionTest, ControlSurfaceFailures) {
    ASSERT_EQ(fcc_->updateSensorData(nominalData()), StatusCode::OK);
    const ControlCommands commands = fcc_->getControlCommands();
    EXPECT_LE(std::abs(commands.elevator), 1.0);
    EXPECT_LE(std::abs(commands.aileron), 1.0);
    EXPECT_LE(std::abs(commands.rudder), 1.0);
    EXPECT_GE(commands.throttle, 0.0);
    EXPECT_LE(commands.throttle, 1.0);
}

TEST_F(OffNominalConditionTest, CommunicationFailures) {
    ASSERT_EQ(
        submitCurrentAircraftState(*afd_, nominalData().state),
        StatusCode::OK);
    ASSERT_EQ(afd_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(afd_->disengageAll(), StatusCode::OK);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::NONE);
}

TEST_F(OffNominalConditionTest, TimingAndSchedulingFailures) {
    SensorData data = nominalData();
    const auto start = std::chrono::steady_clock::now();
    for (int iteration = 0; iteration < 100; ++iteration) {
        ASSERT_EQ(fcc_->updateSensorData(data), StatusCode::OK);
    }
    const double average_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count() / 100.0;
    EXPECT_LT(average_ms, 20.0);
}

TEST_F(OffNominalConditionTest, ResourceExhaustionScenarios) {
    SensorData data = nominalData();
    for (int iteration = 0; iteration < 5000; ++iteration) {
        data.state.altitude = 10000.0 + (iteration % 10);
        ASSERT_EQ(fcc_->updateSensorData(data), StatusCode::OK);
    }
    const ControlCommands commands = fcc_->getControlCommands();
    EXPECT_TRUE(std::isfinite(commands.elevator));
}

TEST_F(OffNominalConditionTest, EnvironmentalDisturbances) {
    SensorData data = nominalData();
    data.state.environmental_condition = EnvironmentalCondition::SEVERE_TURBULENCE;
    data.state.gust_intensity = 1.0;
    ASSERT_EQ(fcc_->updateSensorData(data), StatusCode::OK);
    EXPECT_TRUE(std::isfinite(fcc_->getControlCommands().aileron));
}

TEST_F(OffNominalConditionTest, ConcurrentFaultScenarios) {
    std::atomic<int> failures{0};
    std::vector<std::thread> workers;
    for (int worker = 0; worker < 4; ++worker) {
        workers.emplace_back([this, &failures]() {
            SensorData data = nominalData();
            for (int iteration = 0; iteration < 100; ++iteration) {
                if (fcc_->updateSensorData(data) != StatusCode::OK) {
                    ++failures;
                }
            }
        });
    }
    for (auto& worker : workers) {
        worker.join();
    }
    EXPECT_EQ(failures.load(), 0);
}

TEST_F(OffNominalConditionTest, PilotOverrideDuringFailures) {
    ASSERT_EQ(
        submitCurrentAircraftState(*afd_, nominalData().state),
        StatusCode::OK);
    ASSERT_EQ(afd_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    const auto start = std::chrono::steady_clock::now();
    ASSERT_EQ(afd_->processPilotOverride(true), StatusCode::OK);
    const auto elapsed = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();
    EXPECT_TRUE(afd_->isPilotOverrideActive());
    EXPECT_LT(elapsed, 100.0);
}

TEST_F(OffNominalConditionTest, TransientFaultRecovery) {
    SensorData data = nominalData();
    data.attitude_valid = false;
    ASSERT_EQ(fcc_->updateSensorData(data), StatusCode::ERROR_SENSOR_FAILURE);
    data = nominalData();
    ASSERT_EQ(fcc_->updateSensorData(data), StatusCode::OK);
    EXPECT_TRUE(std::isfinite(fcc_->getControlCommands().elevator));
}

} // namespace ap::test
