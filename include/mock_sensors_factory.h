#ifndef MOCK_SENSORS_FACTORY_H
#define MOCK_SENSORS_FACTORY_H

#include "mock_hardware_interfaces.h"
#include <memory>

namespace ap {
namespace test {

class MockHardwareFactory {
public:
    static std::shared_ptr<MockAirDataSensor> createMockAirDataSensor() {
        return std::make_shared<MockAirDataSensor>();
    }

    static std::shared_ptr<MockInertialSensor> createMockInertialSensor() {
        return std::make_shared<MockInertialSensor>();
    }

    static std::shared_ptr<MockFlightControlComputer> createMockFCC() {
        return std::make_shared<MockFlightControlComputer>();
    }

    static void configureForNormalFlight(
        std::shared_ptr<MockAirDataSensor> air_sensor,
        std::shared_ptr<MockInertialSensor> inertial_sensor,
        std::shared_ptr<MockFlightControlComputer> fcc) {

        if (air_sensor) {
            air_sensor->setValid(true);
            air_sensor->setAirspeed(250.0);
            air_sensor->setAltitude(20000.0);
            air_sensor->setAoA(3.0);
        }

        if (inertial_sensor) {
            inertial_sensor->setValid(true);
            inertial_sensor->setPitch(2.0);
            inertial_sensor->setRoll(0.0);
            inertial_sensor->setHeading(90.0);
        }

        if (fcc) {
            fcc->clearFaults();
        }
    }

    static void configureForApproach(
        std::shared_ptr<MockAirDataSensor> air_sensor,
        std::shared_ptr<MockInertialSensor> inertial_sensor,
        std::shared_ptr<MockFlightControlComputer> fcc) {

        if (air_sensor) {
            air_sensor->setValid(true);
            air_sensor->setAirspeed(140.0);
            air_sensor->setAltitude(3000.0);
            air_sensor->setAoA(6.0);
        }

        if (inertial_sensor) {
            inertial_sensor->setValid(true);
            inertial_sensor->setPitch(3.0);
            inertial_sensor->setRoll(0.0);
            inertial_sensor->setHeading(180.0);
        }

        if (fcc) {
            fcc->clearFaults();
        }
    }

    static void configureForStallCondition(
        std::shared_ptr<MockAirDataSensor> air_sensor,
        std::shared_ptr<MockInertialSensor> inertial_sensor) {

        if (air_sensor) {
            air_sensor->setValid(true);
            air_sensor->setAirspeed(100.0);
            air_sensor->setAltitude(5000.0);
            air_sensor->setAoA(15.0);
        }

        if (inertial_sensor) {
            inertial_sensor->setValid(true);
            inertial_sensor->setPitch(15.0);
            inertial_sensor->setRoll(30.0);
        }
    }

    static void configureForEnvelopeExceedance(
        std::shared_ptr<MockAirDataSensor> air_sensor,
        std::shared_ptr<MockInertialSensor> inertial_sensor) {

        if (air_sensor) {
            air_sensor->setValid(true);
            air_sensor->setAirspeed(450.0);
            air_sensor->setAltitude(45000.0);
            air_sensor->setAoA(5.0);
        }

        if (inertial_sensor) {
            inertial_sensor->setValid(true);
            inertial_sensor->setPitch(0.0);
            inertial_sensor->setRoll(45.0);
        }
    }
};

} // namespace test
} // namespace ap

#endif // MOCK_SENSORS_FACTORY_H
