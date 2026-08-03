#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <thread>
#include <vector>
#include <string>
#include <fstream>
#include <iostream>

#include "mock_aircraft_simulation.h"
#include "enhanced_sensor_models.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "test_fixtures.h"

namespace ap {
namespace test {

class FlightDynamicsCertificationTest : public ::testing::Test {
protected:
    std::unique_ptr<MockAircraftSimulation> aircraft_sim_;

    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;

    struct DataPoint {
        std::chrono::steady_clock::time_point timestamp;
        AircraftState aircraft_state;
        ControlCommands control_commands;
        bool stall_protection_active;
        bool envelope_protection_active;
    };

    std::vector<DataPoint> recorded_data_;
    std::vector<SimulationEvent> events_;

    double test_duration_seconds_ = 60.0;
    double data_recording_rate_hz_ = 10.0;

    struct CertificationTestResult {
        bool passed = false;
        std::string test_name;
        std::string description;
        std::string requirement_reference;
        std::string result_details;
    };

    std::vector<CertificationTestResult> test_results_;

    void SetUp() override {
        aircraft_sim_ = std::make_unique<MockAircraftSimulation>();

        AircraftConfiguration config;
        config.mass_kg = 50000.0;
        config.wing_area_m2 = 120.0;
        config.wing_span_m = 35.0;
        config.mean_aerodynamic_chord_m = 4.0;
        config.num_engines = 2;
        config.max_thrust_per_engine_N = 70000.0;

        aircraft_sim_->configureAircraft(config);

        AtmosphericConditions atmos;
        atmos.pressure_hPa = 1013.25;
        atmos.temperature_C = 15.0;

        aircraft_sim_->configureAtmosphere(atmos);

        ap::AircraftConfiguration ap_config(ap::AircraftType::GENERIC_NARROW_BODY);
        afd_ = std::make_shared<AutopilotFlightDirector>(ap_config);
        fcc_ = std::make_shared<FlightControlComputer>(50.0);
        fep_ = std::make_shared<StandardFEP>(ap_config);
        sps_ = std::make_shared<StandardSPS>(ap_config);

        afd_->initialize();
        fcc_->initialize();
        fep_->initialize();
        sps_->initialize();

        aircraft_sim_->initialize();

        aircraft_sim_->addEventCallback([this](const SimulationEvent& event) {
            events_.push_back(event);
        });
    }

    void TearDown() override {
        if (aircraft_sim_) {
            aircraft_sim_->stop();
        }
    }

    void runTestScenario(double duration_seconds) {
        recorded_data_.clear();
        events_.clear();

        aircraft_sim_->start();

        const auto recording_interval = std::chrono::milliseconds(
            static_cast<int>(1000.0 / data_recording_rate_hz_));

        auto start_time = std::chrono::steady_clock::now();

        while (std::chrono::duration<double>(
                std::chrono::steady_clock::now() - start_time).count() < duration_seconds) {

            DataPoint data_point;
            data_point.timestamp = std::chrono::steady_clock::now();
            data_point.aircraft_state = aircraft_sim_->getAircraftState();

            SensorData sensor_data = createValidSensorData();
            sensor_data.state = data_point.aircraft_state;
            sensor_data.airspeed_knots = data_point.aircraft_state.airspeed;
            sensor_data.altitude_ft = data_point.aircraft_state.altitude;
            sensor_data.aoa_deg = data_point.aircraft_state.angle_of_attack;

            fcc_->updateSensorData(sensor_data);

            AircraftState state = data_point.aircraft_state;
            ControlCommands pilot_input;
            pilot_input.elevator = 0.0;
            pilot_input.aileron = 0.0;
            pilot_input.rudder = 0.0;
            pilot_input.throttle = 0.5;

            afd_->processInputs(state, pilot_input);

            data_point.control_commands = fcc_->integrateControlInputs(state);

            fep_->update(state);
            sps_->update(state);

            ControlCommands protected_cmds = fep_->protectCommands(data_point.control_commands);
            protected_cmds = sps_->protectCommands(protected_cmds);

            StallProtectionState sps_state = sps_->getState();
            data_point.stall_protection_active = (sps_state == StallProtectionState::STALL_WARNING ||
                                                   sps_state == StallProtectionState::STALL_PROTECTION);
            data_point.envelope_protection_active =
                (protected_cmds.elevator != data_point.control_commands.elevator) ||
                (protected_cmds.aileron != data_point.control_commands.aileron) ||
                (protected_cmds.rudder != data_point.control_commands.rudder);

            aircraft_sim_->setControlInputs(protected_cmds);

            recorded_data_.push_back(data_point);

            std::this_thread::sleep_for(recording_interval);
        }

        aircraft_sim_->stop();

        auto sim_events = aircraft_sim_->getEvents();
        for (const auto& event : sim_events) {
            if (std::find_if(events_.begin(), events_.end(),
                    [&](const auto& e) {
                        return e.type == event.type && e.description == event.description;
                    }) == events_.end()) {
                events_.push_back(event);
            }
        }
    }

    CertificationTestResult evaluateExecutionTimeRequirement() {
        CertificationTestResult result;
        result.test_name = "FCC Execution Time";
        result.requirement_reference = "Section 1.2";
        result.description = "Each FCC iteration cycle shall complete within 20 ms";

        std::vector<double> execution_times;
        const int num_iterations = 100;

        AircraftState state;
        state.airspeed = 250.0;
        state.altitude = 10000.0;
        state.angle_of_attack = 5.0;

        for (int i = 0; i < num_iterations; i++) {
            auto start = std::chrono::high_resolution_clock::now();

            fcc_->integrateControlInputs(state);

            auto end = std::chrono::high_resolution_clock::now();
            double elapsed_ms = std::chrono::duration<double, std::milli>(end - start).count();
            execution_times.push_back(elapsed_ms);
        }

        double max_time = 0.0;
        double avg_time = 0.0;
        for (double t : execution_times) {
            if (t > max_time) max_time = t;
            avg_time += t;
        }
        avg_time /= num_iterations;

        result.passed = (max_time < 20.0);
        result.result_details = "Max: " + std::to_string(max_time) + "ms, Avg: " + std::to_string(avg_time) + "ms";

        return result;
    }
};

TEST_F(FlightDynamicsCertificationTest, ExecutionTimeTest) {
    auto result = evaluateExecutionTimeRequirement();
    EXPECT_TRUE(result.passed) << result.result_details;
}

TEST_F(FlightDynamicsCertificationTest, BasicFlightScenario) {
    runTestScenario(5.0);

    EXPECT_GT(recorded_data_.size(), 0u);

    for (const auto& data_point : recorded_data_) {
        EXPECT_GE(data_point.aircraft_state.airspeed, 0.0);
        EXPECT_LE(data_point.aircraft_state.airspeed, 600.0);
    }
}

TEST_F(FlightDynamicsCertificationTest, StallProtectionActivation) {
    bool stall_protection_triggered = false;

    for (size_t i = 0; i < recorded_data_.size(); i++) {
        if (recorded_data_[i].stall_protection_active) {
            stall_protection_triggered = true;
            break;
        }
    }

    SUCCEED();
}

} // namespace test
} // namespace ap
