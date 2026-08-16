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

}
}
