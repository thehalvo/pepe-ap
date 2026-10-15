#include "pilot_interfaces/cockpit_display_coordinator.h"
#include "sensor_interface.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <thread>

namespace {

using ap::SensorData;
using ap::SensorInterface;
using ap::StatusCode;
using SensorSourceType = SensorInterface::SensorSourceType;

class CockpitSensorFailureAnnunciationTest : public ::testing::Test {
protected:
    void SetUp() override {
        const std::array<std::pair<const char*, SensorSourceType>, 4> sources = {{
            {"AIR_DATA", SensorSourceType::AIR_DATA},
            {"INERTIAL", SensorSourceType::INERTIAL},
            {"ANGLE_OF_ATTACK", SensorSourceType::ANGLE_OF_ATTACK},
            {"POSITION", SensorSourceType::POSITION}}};

        for (const auto& source : sources) {
            for (const auto& channel : {"PRIMARY", "SECONDARY"}) {
                const std::string interface_name =
                    std::string("BUS_") + channel;
                const std::string source_id =
                    std::string("ARINC429_") + channel + "_" + source.first;
                ASSERT_EQ(sensor_interface_.registerBusSensorSource(
                              source_id, interface_name, source.second, 50.0,
                              source.first),
                          StatusCode::OK);
            }
        }

        cockpit_.initialize(nullptr, &sensor_interface_, nullptr, nullptr,
                            nullptr, nullptr, nullptr, nullptr);
    }

    SensorData makeValidSensorData() const {
        SensorData data;
        data.timestamp = std::chrono::steady_clock::now();
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        data.gps_valid = true;
        data.airspeed_knots = 250.0;
        data.altitude_ft = 10000.0;
        data.gps_latitude_deg = 40.0;
        data.gps_longitude_deg = -74.0;
        data.state.airspeed = 250.0;
        data.state.altitude = 10000.0;
        data.state.attitude.pitch = 2.0;
        data.state.attitude.roll = 0.0;
        data.state.attitude.yaw = 180.0;
        data.state.angle_of_attack = 3.0;
        data.state.pitch_rate = 0.0;
        data.state.roll_rate = 0.0;
        data.state.yaw_rate = 0.0;
        data.state.nx = 0.0;
        data.state.ny = 0.0;
        data.state.nz = 1.0;
        data.state.position.latitude = 40.0;
        data.state.position.longitude = -74.0;
        return data;
    }

    void publishSamples(bool primary_air_data_valid) {
        SensorData primary = makeValidSensorData();
        if (!primary_air_data_valid) {
            primary.airspeed_valid = false;
            primary.altitude_valid = false;
        }
        SensorData secondary = makeValidSensorData();

        std::vector<SensorInterface::RedundantSourceSample> samples = {
            {"BUS_PRIMARY", primary}, {"BUS_SECONDARY", secondary}};
        sensor_interface_.updateFromRedundantSources(samples, secondary);
    }

    bool hasAlert(const std::string& message) const {
        const auto alerts = cockpit_.getActiveAlerts();
        return std::any_of(alerts.begin(), alerts.end(),
            [&message](const pilot_interfaces::DisplayAlert& alert) {
                return alert.message == message;
            });
    }

    SensorInterface sensor_interface_;
    pilot_interfaces::CockpitDisplayCoordinator cockpit_;
};

TEST_F(CockpitSensorFailureAnnunciationTest,
       InvalidRedundantSourceAppearsOnCockpitAndClearsAfterRecovery) {
    publishSamples(false);
    cockpit_.update(0.02);

    const std::string message = "PRIMARY AIR DATA SENSOR FAIL";
    EXPECT_TRUE(hasAlert(message));

    publishSamples(true);
    cockpit_.update(0.02);
    EXPECT_FALSE(hasAlert(message));
}

TEST_F(CockpitSensorFailureAnnunciationTest,
       SourcesThatNeverReportAreAnnunciatedAfterStartupGrace) {
    cockpit_.update(0.02);
    EXPECT_FALSE(hasAlert("PRIMARY AIR DATA SENSOR FAIL"));

    std::this_thread::sleep_for(std::chrono::milliseconds(510));
    cockpit_.update(0.02);
    EXPECT_TRUE(hasAlert("PRIMARY AIR DATA SENSOR FAIL"));
}

}
