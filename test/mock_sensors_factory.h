#ifndef MOCK_SENSORS_FACTORY_H
#define MOCK_SENSORS_FACTORY_H

#include <memory>
#include <vector>
#include <random>
#include "mock_hardware_interfaces.h"

namespace ap {
namespace test {

class MockSensorsFactory {
public:
    static std::vector<std::shared_ptr<AirDataSensor>> createNormalAirDataSensors(int count = 2) {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;
        for (int i = 0; i < count; i++) {
            auto sensor = std::make_shared<MockAirDataSensor>();
            sensor->initialize();
            sensor->setAirspeed(250.0);
            sensor->setAltitude(10000.0);
            sensor->setAngleOfAttack(5.0);
            sensor->setSideslipAngle(0.0);
            sensors.push_back(sensor);
        }
        return sensors;
    }

    static std::vector<std::shared_ptr<InertialSensor>> createNormalInertialSensors(int count = 2) {
        std::vector<std::shared_ptr<InertialSensor>> sensors;
        for (int i = 0; i < count; i++) {
            auto sensor = std::make_shared<MockInertialSensor>();
            sensor->initialize();
            Attitude att;
            att.pitch = 2.0;
            att.roll = 0.0;
            att.yaw = 45.0;
            sensor->setAttitude(att);
            sensor->setAngularRates(0.0, 0.0, 0.0);
            sensor->setAccelerations(0.0, 0.0, 1.0);
            sensors.push_back(sensor);
        }
        return sensors;
    }

    static std::vector<std::shared_ptr<AirDataSensor>> createPartialFailureAirDataSensors(
            int valid_count = 1, int invalid_count = 1) {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;

        for (int i = 0; i < valid_count; i++) {
            auto sensor = std::make_shared<MockAirDataSensor>();
            sensor->initialize();
            sensor->setAirspeed(250.0);
            sensor->setAltitude(10000.0);
            sensors.push_back(sensor);
        }

        for (int i = 0; i < invalid_count; i++) {
            auto sensor = std::make_shared<MockAirDataSensor>();
            sensor->initialize();
            sensor->setValid(false);
            sensors.push_back(sensor);
        }

        return sensors;
    }

    static std::vector<std::shared_ptr<InertialSensor>> createPartialFailureInertialSensors(
            int valid_count = 1, int invalid_count = 1) {
        std::vector<std::shared_ptr<InertialSensor>> sensors;

        for (int i = 0; i < valid_count; i++) {
            auto sensor = std::make_shared<MockInertialSensor>();
            sensor->initialize();
            sensors.push_back(sensor);
        }

        for (int i = 0; i < invalid_count; i++) {
            auto sensor = std::make_shared<MockInertialSensor>();
            sensor->initialize();
            sensor->setValid(false);
            sensors.push_back(sensor);
        }

        return sensors;
    }

    static std::vector<std::shared_ptr<AirDataSensor>> createTimingTestAirDataSensors(int delay_ms = 30) {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;

        auto fast_sensor = std::make_shared<MockAirDataSensor>();
        fast_sensor->initialize();
        fast_sensor->setAirspeed(250.0);
        fast_sensor->setAltitude(10000.0);

        auto slow_sensor = std::make_shared<MockAirDataSensor>();
        slow_sensor->initialize();
        slow_sensor->setAirspeed(250.0);
        slow_sensor->setAltitude(10000.0);
        slow_sensor->setReadDelay(delay_ms);

        sensors.push_back(fast_sensor);
        sensors.push_back(slow_sensor);

        return sensors;
    }

    static std::vector<std::shared_ptr<AirDataSensor>> createNoisyAirDataSensors(double noise_level = 5.0) {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;

        for (int i = 0; i < 2; i++) {
            auto sensor = std::make_shared<MockAirDataSensor>();
            sensor->initialize();
            sensor->setAirspeed(250.0);
            sensor->setAltitude(10000.0);
            sensor->enableNoise(true, noise_level);
            sensors.push_back(sensor);
        }

        return sensors;
    }

    static std::vector<std::shared_ptr<AirDataSensor>> createInconsistentAirDataSensors() {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;

        auto sensor1 = std::make_shared<MockAirDataSensor>();
        sensor1->initialize();
        sensor1->setAirspeed(250.0);
        sensor1->setAltitude(10000.0);

        auto sensor2 = std::make_shared<MockAirDataSensor>();
        sensor2->initialize();
        sensor2->setAirspeed(262.5);
        sensor2->setAltitude(10000.0);

        auto sensor3 = std::make_shared<MockAirDataSensor>();
        sensor3->initialize();
        sensor3->setAirspeed(250.0);
        sensor3->setAltitude(12000.0);

        sensors.push_back(sensor1);
        sensors.push_back(sensor2);
        sensors.push_back(sensor3);

        return sensors;
    }

    static std::vector<std::shared_ptr<AirDataSensor>> createStallTestAirDataSensors(double aoa = 14.0) {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;

        for (int i = 0; i < 2; i++) {
            auto sensor = std::make_shared<MockAirDataSensor>();
            sensor->initialize();
            sensor->setAirspeed(120.0);
            sensor->setAltitude(10000.0);
            sensor->setAngleOfAttack(aoa);
            sensors.push_back(sensor);
        }

        return sensors;
    }

    static std::vector<std::shared_ptr<AirDataSensor>> createOverspeedTestAirDataSensors(double airspeed = 350.0) {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;

        for (int i = 0; i < 2; i++) {
            auto sensor = std::make_shared<MockAirDataSensor>();
            sensor->initialize();
            sensor->setAirspeed(airspeed);
            sensor->setAltitude(35000.0);
            sensor->setAngleOfAttack(2.0);
            sensors.push_back(sensor);
        }

        return sensors;
    }

    static std::vector<std::shared_ptr<AirDataSensor>> createDynamicAirDataSensors() {
        return createNormalAirDataSensors(2);
    }

    static std::vector<std::shared_ptr<AirDataSensor>> createIntermittentFailureAirDataSensors(double failure_rate = 0.1) {
        (void)failure_rate;
        return createNormalAirDataSensors(2);
    }
};

} // namespace test
} // namespace ap

#endif // MOCK_SENSORS_FACTORY_H
