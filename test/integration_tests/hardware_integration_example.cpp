#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <chrono>
#include <iostream>

#include "mock_hardware_interfaces.h"
#include "mock_sensors_factory.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "test_fixtures.h"

namespace ap {
namespace test {

class HardwareIntegrationExample : public IntegrationTestFixture {
protected:
    std::shared_ptr<MockAirDataSensor> mock_air_sensor_;
    std::shared_ptr<MockInertialSensor> mock_inertial_sensor_;
    std::shared_ptr<MockFlightControlComputer> mock_fcc_;

    std::unique_ptr<StandardFEP> fep;
    std::unique_ptr<StandardSPS> sps;
    ap::AircraftConfiguration config_;

    bool should_stop_ = false;
    std::thread test_thread_;

    void SetUp() override {
        IntegrationTestFixture::SetUp();

        config_ = ap::AircraftConfiguration(ap::AircraftType::GENERIC_NARROW_BODY);

        fep = std::make_unique<StandardFEP>(config_);
        sps = std::make_unique<StandardSPS>(config_);

        if (fep) fep->initialize();
        if (sps) sps->initialize();

        mock_air_sensor_ = MockHardwareFactory::createMockAirDataSensor();
        mock_inertial_sensor_ = MockHardwareFactory::createMockInertialSensor();
        mock_fcc_ = MockHardwareFactory::createMockFCC();

        MockHardwareFactory::configureForNormalFlight(mock_air_sensor_, mock_inertial_sensor_, mock_fcc_);
    }

    void TearDown() override {
        if (test_thread_.joinable()) {
            should_stop_ = true;
            test_thread_.join();
        }

        sps.reset();
        fep.reset();

        IntegrationTestFixture::TearDown();
    }

    void startTestThread() {
        should_stop_ = false;
        test_thread_ = std::thread([this]() {
            while (!should_stop_) {
                std::this_thread::sleep_for(std::chrono::milliseconds(20));

                mock_air_sensor_->read();
                mock_inertial_sensor_->read();
            }
        });
    }
};

TEST_F(HardwareIntegrationExample, ApproachToStallTest) {
    std::vector<double> aoa_history;
    std::vector<StallProtectionState> state_history;

    startTestThread();

    for (int i = 0; i < 15; i++) {
        std::this_thread::sleep_for(std::chrono::seconds(1));

        double current_aoa = mock_air_sensor_->getAngleOfAttack();
        mock_air_sensor_->setAoA(current_aoa + 0.5);

        double current_speed = mock_air_sensor_->getAirspeed();
        mock_air_sensor_->setAirspeed(std::max(120.0, current_speed - 2.0));

        aoa_history.push_back(mock_air_sensor_->getAngleOfAttack());

        if (sps) {
            AircraftState state;
            state.angle_of_attack = mock_air_sensor_->getAngleOfAttack();
            state.airspeed = mock_air_sensor_->getAirspeed();
            state.altitude = mock_air_sensor_->getAltitude();
            sps->update(state);
            state_history.push_back(sps->getState());
        }

        std::cout << "Time " << i << "s: AoA=" << mock_air_sensor_->getAngleOfAttack()
                  << ", Speed=" << mock_air_sensor_->getAirspeed() << std::endl;
    }

    should_stop_ = true;
    if (test_thread_.joinable()) {
        test_thread_.join();
    }

    bool warning_activated = false;
    bool protection_activated = false;
    int warning_time = -1;
    int protection_time = -1;

    for (size_t i = 0; i < state_history.size(); i++) {
        if (state_history[i] == StallProtectionState::STALL_WARNING && !warning_activated) {
            warning_activated = true;
            warning_time = static_cast<int>(i);
        }
        if (state_history[i] == StallProtectionState::STALL_PROTECTION && !protection_activated) {
            protection_activated = true;
            protection_time = static_cast<int>(i);
        }
    }

    if (warning_activated && protection_activated) {
        EXPECT_LT(warning_time, protection_time);
    }

    EXPECT_GT(aoa_history.back(), 10.0);
}

} // namespace test
} // namespace ap
