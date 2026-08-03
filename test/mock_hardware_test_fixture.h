#ifndef MOCK_HARDWARE_TEST_FIXTURE_H
#define MOCK_HARDWARE_TEST_FIXTURE_H

#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <chrono>
#include <functional>
#include <vector>

#include "mock_hardware_interfaces.h"
#include "mock_sensors_factory.h"
#include "flight_control_computer.h"
#include "sensor_interface.h"

namespace ap {
namespace test {

class MockHardwareTestFixture : public ::testing::Test {
protected:
    std::vector<std::shared_ptr<AirDataSensor>> air_data_sensors_;
    std::vector<std::shared_ptr<InertialSensor>> inertial_sensors_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<MockTimingSource> timing_source_;

    bool should_stop_ = false;
    std::thread background_thread_;

    virtual void SetUp() override {
        air_data_sensors_ = MockSensorsFactory::createNormalAirDataSensors(2);
        inertial_sensors_ = MockSensorsFactory::createNormalInertialSensors(2);
        fcc_ = MockHardwareFactory::createMockFlightControlComputer("normal");
        timing_source_ = MockHardwareFactory::createMockTimingSource(50.0);
    }

    virtual void TearDown() override {
        stopBackgroundThread();
    }

    void startBackgroundThread(const std::function<void()>& update_func, int update_rate_hz = 50) {
        should_stop_ = false;
        background_thread_ = std::thread([this, update_func, update_rate_hz]() {
            auto interval = std::chrono::milliseconds(1000 / update_rate_hz);
            auto next_time = std::chrono::steady_clock::now();

            while (!should_stop_) {
                update_func();

                next_time += interval;
                auto now = std::chrono::steady_clock::now();

                if (next_time > now) {
                    std::this_thread::sleep_until(next_time);
                } else {
                    next_time = now + interval;
                }
            }
        });
    }

    void stopBackgroundThread() {
        if (background_thread_.joinable()) {
            should_stop_ = true;
            background_thread_.join();
        }
    }

    template<typename Func>
    std::chrono::microseconds measureExecutionTime(Func func) {
        auto start = std::chrono::high_resolution_clock::now();
        func();
        auto end = std::chrono::high_resolution_clock::now();
        return std::chrono::duration_cast<std::chrono::microseconds>(end - start);
    }

    std::shared_ptr<MockAirDataSensor> getMockAirDataSensor(size_t index = 0) {
        if (index >= air_data_sensors_.size()) {
            return nullptr;
        }
        return std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[index]);
    }

    std::shared_ptr<MockInertialSensor> getMockInertialSensor(size_t index = 0) {
        if (index >= inertial_sensors_.size()) {
            return nullptr;
        }
        return std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_[index]);
    }

    SensorData createStandardSensorData() {
        SensorData data;
        data.state.airspeed = 250.0;
        data.state.altitude = 20000.0;
        data.state.attitude.pitch = 5.0;
        data.state.attitude.roll = 0.0;
        data.state.attitude.yaw = 90.0;
        data.state.vertical_speed = 0.0;
        data.state.angle_of_attack = 5.0;
        data.state.sideslip_angle = 0.0;
        data.state.mach_number = 0.5;
        data.state.ground_speed = 250.0;
        data.state.position.latitude = 0.0;
        data.state.position.longitude = 0.0;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        data.gps_valid = true;
        return data;
    }
};

class FCCMockHardwareTestFixture : public MockHardwareTestFixture {
protected:
    void SetUp() override {
        MockHardwareTestFixture::SetUp();
    }

    void testFCCLatency() {
        auto sensor_data = createStandardSensorData();

        auto execution_time = measureExecutionTime([&]() {
            fcc_->updateSensorData(sensor_data);
        });

        EXPECT_LE(execution_time.count(), 20000);
    }
};

class SensorDataFusionMockHardwareTestFixture : public MockHardwareTestFixture {
protected:
    void SetUp() override {
        MockHardwareTestFixture::SetUp();
    }

    void testSensorUpdateRate() {
        int update_count = 0;

        auto start_time = std::chrono::steady_clock::now();
        while (std::chrono::duration_cast<std::chrono::seconds>(
                std::chrono::steady_clock::now() - start_time).count() < 1) {

            for (auto& sensor : air_data_sensors_) {
                sensor->read();
            }
            update_count++;

            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        EXPECT_GE(update_count, 40);
    }

    void testSensorDataValidation() {
        air_data_sensors_ = MockSensorsFactory::createInconsistentAirDataSensors();

        bool has_valid = false;
        for (auto& sensor : air_data_sensors_) {
            if (sensor->isValid()) {
                has_valid = true;
                break;
            }
        }
        EXPECT_TRUE(has_valid);

        for (auto& sensor : air_data_sensors_) {
            auto mock_sensor = std::dynamic_pointer_cast<MockAirDataSensor>(sensor);
            if (mock_sensor) {
                mock_sensor->setValid(false);
            }
        }

        has_valid = false;
        for (auto& sensor : air_data_sensors_) {
            if (sensor->isValid()) {
                has_valid = true;
                break;
            }
        }
        EXPECT_FALSE(has_valid);
    }
};

} // namespace test
} // namespace ap

#endif // MOCK_HARDWARE_TEST_FIXTURE_H
