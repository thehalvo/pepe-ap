#include "application_sensor_registration.h"
#include "sensor_interface.h"
#include <gtest/gtest.h>

namespace ap {
namespace test {

TEST(ApplicationSensorRegistrationTest, RegistersRedundantSources) {
    SensorInterface sensor_interface;

    ASSERT_EQ(registerApplicationSensors(sensor_interface), StatusCode::OK);
    EXPECT_EQ(sensor_interface.getValidAirDataSensorCount(), 0);
    EXPECT_EQ(sensor_interface.getValidInertialSensorCount(), 0);

    ASSERT_EQ(sensor_interface.initialize(), StatusCode::OK);
    EXPECT_EQ(sensor_interface.getValidAirDataSensorCount(), 2);
    EXPECT_EQ(sensor_interface.getValidInertialSensorCount(), 2);
    EXPECT_TRUE(sensor_interface.checkDALARedundancyCompliance());

    ASSERT_EQ(sensor_interface.update(), StatusCode::OK);
    const SensorData sensor_data = sensor_interface.getSensorData();
    EXPECT_TRUE(sensor_data.airspeed_valid);
    EXPECT_TRUE(sensor_data.altitude_valid);
    EXPECT_TRUE(sensor_data.attitude_valid);
    EXPECT_TRUE(sensor_data.aoa_valid);
    EXPECT_TRUE(sensor_data.rates_valid);
}

TEST(ApplicationSensorRegistrationTest, RegistersRedundantBusSources) {
    SensorInterface sensor_interface;

    ASSERT_EQ(registerApplicationBusSensors(
                  sensor_interface,
                  "primary_sensor_bus",
                  "secondary_sensor_bus"),
              StatusCode::OK);
    EXPECT_EQ(sensor_interface.getRegisteredBusSensorSourceCount(), 8U);
    EXPECT_TRUE(sensor_interface.checkBusSensorRedundancyCompliance());

    EXPECT_EQ(registerApplicationBusSensors(
                  sensor_interface,
                  "primary_sensor_bus",
                  "secondary_sensor_bus"),
              StatusCode::ERROR_ALREADY_EXISTS);

    ASSERT_EQ(sensor_interface.unregisterBusSensorSource(
                  "ARINC429_PRIMARY_AIR_DATA"),
              StatusCode::OK);
    EXPECT_EQ(sensor_interface.getRegisteredBusSensorSourceCount(), 7U);
    EXPECT_FALSE(sensor_interface.checkBusSensorRedundancyCompliance());
}

}
}
