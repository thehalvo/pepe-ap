#include "pilot_interfaces/cockpit_display_coordinator.h"
#include "aural_alert_system.h"
#include "cockpit_display_renderer.h"
#include "sensor_interface.h"
#include "sensor_reasonableness_bounds.h"
#include "stall_protection.h"
#include "warning_system.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <memory>
#include <thread>
#include <vector>

namespace {

using ap::SensorData;
using ap::SensorInterface;
using ap::StatusCode;
using SensorSourceType = SensorInterface::SensorSourceType;

class RecordingDisplayCallback final : public ap::DisplayRenderCallback {
public:
    void onModeAnnunciation(const ap::ModeAnnunciationDisplay&) override {}

    void onWarningDisplay(const ap::WarningDisplay& warning) override {
        warnings.push_back(warning);
    }

    void onDisplayUpdate(ap::DisplayType, bool) override {}

    void onHardwareStatusChange(
        ap::DisplayType,
        ap::DisplayHardwareStatus) override {}

    std::vector<ap::WarningDisplay> warnings;
};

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
                const std::string physical_sensor_id =
                    source.second == SensorSourceType::ANGLE_OF_ATTACK
                        ? std::string("AOA_PROBE_") + channel
                        : std::string();
                ASSERT_EQ(sensor_interface_.registerBusSensorSource(
                              source_id, interface_name, source.second, 50.0,
                              source.first, physical_sensor_id),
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
       BothDisplaysUseTheSameConfirmedModesAfterARejectedSelection) {
    ap::AutopilotState observed;
    observed.mode_status_valid = true;
    observed.mode_discrepancy = true;
    observed.guidance_confirmed = false;
    observed.engaged = true;
    observed.fd_active = true;
    observed.flight_director_on = true;
    observed.current_mode = ap::AutopilotMode::HEADING_HOLD;
    observed.lateral_mode = ap::AutopilotMode::HEADING_HOLD;
    observed.vertical_mode = ap::AutopilotMode::ALTITUDE_HOLD;
    observed.armed_lateral_mode = ap::AutopilotMode::LNAV;
    observed.armed_vertical_mode = ap::AutopilotMode::VNAV;
    observed.mode_generation = 7;
    observed.selected_speed = 240.0;
    observed.selected_altitude = 12000.0;
    observed.selected_heading = 270.0;
    observed.selected_vertical_speed = 600.0;

    auto* pfd = cockpit_.getPFD();
    auto* nd = cockpit_.getND();
    ASSERT_NE(pfd, nullptr);
    ASSERT_NE(nd, nullptr);
    pfd->update(0.02, observed);
    nd->update(0.02, observed);

    const auto& pfd_data = pfd->getDisplayData();
    const auto& nd_data = nd->getDisplayData();
    EXPECT_TRUE(pfd_data.autopilot.mode_status_valid);
    EXPECT_TRUE(nd_data.autopilot.mode_status_valid);
    EXPECT_EQ(pfd_data.autopilot.lateral_mode, observed.lateral_mode);
    EXPECT_EQ(pfd_data.autopilot.vertical_mode, observed.vertical_mode);
    EXPECT_EQ(pfd_data.autopilot.armed_lateral_mode,
              observed.armed_lateral_mode);
    EXPECT_EQ(pfd_data.autopilot.armed_vertical_mode,
              observed.armed_vertical_mode);
    EXPECT_EQ(nd_data.autopilot.lateral_mode, observed.lateral_mode);
    EXPECT_EQ(nd_data.autopilot.vertical_mode, observed.vertical_mode);
    EXPECT_EQ(nd_data.autopilot.armed_lateral_mode,
              observed.armed_lateral_mode);
    EXPECT_EQ(nd_data.autopilot.armed_vertical_mode,
              observed.armed_vertical_mode);
    EXPECT_EQ(pfd_data.bugs.selected_speed, 240U);
    EXPECT_EQ(pfd_data.bugs.selected_altitude, 12000U);
    EXPECT_EQ(pfd_data.bugs.selected_heading, 270U);
    EXPECT_EQ(pfd_data.bugs.selected_vertical_speed, 600);
    EXPECT_FALSE(pfd_data.flight_director.valid);
    EXPECT_FALSE(pfd_data.flight_director.pitch_valid);
    EXPECT_FALSE(pfd_data.flight_director.roll_valid);

    const auto pfd_active = pfd->getActiveModeAnnunciations();
    const auto nd_active = nd->getActiveModeAnnunciations();
    const auto pfd_armed = pfd->getArmedModeAnnunciations();
    const auto nd_armed = nd->getArmedModeAnnunciations();
    EXPECT_NE(std::find(pfd_active.begin(), pfd_active.end(), "HDG"),
              pfd_active.end());
    EXPECT_NE(std::find(pfd_active.begin(), pfd_active.end(), "ALT"),
              pfd_active.end());
    EXPECT_NE(std::find(nd_active.begin(), nd_active.end(), "HDG"),
              nd_active.end());
    EXPECT_NE(std::find(nd_active.begin(), nd_active.end(), "ALT"),
              nd_active.end());
    EXPECT_NE(std::find(pfd_armed.begin(), pfd_armed.end(), "LNAV ARM"),
              pfd_armed.end());
    EXPECT_NE(std::find(pfd_armed.begin(), pfd_armed.end(), "VNAV ARM"),
              pfd_armed.end());
    EXPECT_NE(std::find(nd_armed.begin(), nd_armed.end(), "LNAV ARM"),
              nd_armed.end());
    EXPECT_NE(std::find(nd_armed.begin(), nd_armed.end(), "VNAV ARM"),
              nd_armed.end());

    observed.mode_status_valid = false;
    pfd->update(0.02, observed);
    nd->update(0.02, observed);
    EXPECT_FALSE(pfd->getDisplayData().autopilot.mode_status_valid);
    EXPECT_FALSE(nd->getDisplayData().autopilot.mode_status_valid);
    EXPECT_EQ(pfd->getDisplayData().autopilot.lateral_mode,
              ap::AutopilotMode::NONE);
    EXPECT_EQ(pfd->getDisplayData().autopilot.vertical_mode,
              ap::AutopilotMode::NONE);
    EXPECT_EQ(pfd->getDisplayData().autopilot.armed_lateral_mode,
              ap::AutopilotMode::NONE);
    EXPECT_EQ(pfd->getDisplayData().autopilot.armed_vertical_mode,
              ap::AutopilotMode::NONE);
    EXPECT_EQ(nd->getDisplayData().autopilot.lateral_mode,
              ap::AutopilotMode::NONE);
    EXPECT_EQ(nd->getDisplayData().autopilot.vertical_mode,
              ap::AutopilotMode::NONE);
    EXPECT_TRUE(pfd->getActiveModeAnnunciations().empty());
    EXPECT_TRUE(pfd->getArmedModeAnnunciations().empty());
    EXPECT_TRUE(nd->getActiveModeAnnunciations().empty());
    EXPECT_TRUE(nd->getArmedModeAnnunciations().empty());
}

TEST_F(CockpitSensorFailureAnnunciationTest,
       DisengagementClearsModesAndMissingDirectorClearsThePayload) {
    ap::AutopilotState observed;
    observed.mode_status_valid = true;
    observed.engaged = true;
    observed.flight_director_on = true;
    observed.fd_active = true;
    observed.current_mode = ap::AutopilotMode::HEADING_HOLD;
    observed.lateral_mode = ap::AutopilotMode::HEADING_HOLD;
    observed.armed_vertical_mode = ap::AutopilotMode::VNAV;

    auto* pfd = cockpit_.getPFD();
    auto* nd = cockpit_.getND();
    ASSERT_NE(pfd, nullptr);
    ASSERT_NE(nd, nullptr);
    pfd->update(0.02, observed);
    nd->update(0.02, observed);

    observed.engaged = false;
    observed.flight_director_on = false;
    observed.fd_active = false;
    observed.current_mode = ap::AutopilotMode::NONE;
    observed.lateral_mode = ap::AutopilotMode::NONE;
    observed.armed_vertical_mode = ap::AutopilotMode::NONE;
    pfd->update(0.02, observed);
    nd->update(0.02, observed);
    EXPECT_TRUE(pfd->getDisplayData().autopilot.mode_status_valid);
    EXPECT_TRUE(nd->getDisplayData().autopilot.mode_status_valid);
    EXPECT_FALSE(pfd->getDisplayData().autopilot.autopilot_engaged);
    EXPECT_FALSE(pfd->getDisplayData().autopilot.flight_director_on);
    EXPECT_FALSE(nd->getDisplayData().autopilot.autopilot_engaged);
    EXPECT_FALSE(nd->getDisplayData().autopilot.flight_director_on);
    EXPECT_TRUE(pfd->getActiveModeAnnunciations().empty());
    EXPECT_TRUE(pfd->getArmedModeAnnunciations().empty());
    EXPECT_TRUE(nd->getActiveModeAnnunciations().empty());
    EXPECT_TRUE(nd->getArmedModeAnnunciations().empty());

    pfd->update(0.02);
    nd->update(0.02);
    EXPECT_FALSE(pfd->getDisplayData().autopilot.mode_status_valid);
    EXPECT_FALSE(nd->getDisplayData().autopilot.mode_status_valid);
    EXPECT_TRUE(pfd->getActiveModeAnnunciations().empty());
    EXPECT_TRUE(pfd->getArmedModeAnnunciations().empty());
    EXPECT_TRUE(nd->getActiveModeAnnunciations().empty());
    EXPECT_TRUE(nd->getArmedModeAnnunciations().empty());
}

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
       ExpiredProbesInvalidateTheDisplayedAngleUntilRecovery) {
    RecordProperty("requirements", "IR-SIF-05 SR-SIF-07");
    using namespace std::chrono_literals;
    auto data = makeValidSensorData();
    SensorInterface::RedundantSourceSample left{"BUS_PRIMARY", data};
    SensorInterface::RedundantSourceSample right{"BUS_SECONDARY", data};
    left.aoa_timestamp = right.aoa_timestamp = data.timestamp - 25ms;
    left.freshness_timeout = right.freshness_timeout = 120ms;
    ASSERT_EQ(sensor_interface_.updateFromRedundantSources({left, right}, data), StatusCode::OK);
    cockpit_.update(0.02);
    const auto* pfd = cockpit_.getPFD();
    ASSERT_NE(pfd, nullptr);
    ASSERT_TRUE(pfd->getDisplayData().airspeed.angle_of_attack_valid);
    EXPECT_FLOAT_EQ(pfd->getDisplayData().airspeed.angle_of_attack, 3.0f);

    std::this_thread::sleep_until(data.timestamp + 105ms);
    cockpit_.update(0.02);
    EXPECT_TRUE(hasAlert("PRIMARY AOA SENSOR FAIL"));
    EXPECT_TRUE(hasAlert("SECONDARY AOA SENSOR FAIL"));
    EXPECT_FALSE(pfd->getDisplayData().airspeed.angle_of_attack_valid);
    EXPECT_TRUE(pfd->getDisplayData().status.data_valid);

    std::this_thread::sleep_for(40ms);
    publishSamples(true);
    cockpit_.update(0.02);
    EXPECT_TRUE(pfd->getDisplayData().airspeed.angle_of_attack_valid);
    EXPECT_FALSE(hasAlert("PRIMARY AOA SENSOR FAIL"));
    EXPECT_FALSE(hasAlert("SECONDARY AOA SENSOR FAIL"));
}

TEST_F(CockpitSensorFailureAnnunciationTest,
       SourcesThatNeverReportAreAnnunciatedAfterStartupGrace) {
    cockpit_.update(0.02);
    EXPECT_FALSE(hasAlert("PRIMARY AIR DATA SENSOR FAIL"));

    std::this_thread::sleep_for(std::chrono::milliseconds(510));
    cockpit_.update(0.02);
    EXPECT_TRUE(hasAlert("PRIMARY AIR DATA SENSOR FAIL"));
}

TEST_F(CockpitSensorFailureAnnunciationTest,
       ValidationFaultTimingRecordsCockpitDisplayDelivery) {
    ap::CockpitDisplayRenderer renderer;
    ap::DisplayHardwareConfig pfd_config{};
    pfd_config.display_type = ap::DisplayType::PRIMARY_FLIGHT_DISPLAY;
    pfd_config.width_pixels = 1024;
    pfd_config.height_pixels = 768;
    pfd_config.color_depth_bits = 32;
    pfd_config.refresh_rate_hz = 60.0;
    pfd_config.double_buffered = true;
    pfd_config.hardware_id = "PFD_TEST";
    pfd_config.display_id = 0;

    ap::DisplayHardwareConfig nd_config = pfd_config;
    nd_config.display_type = ap::DisplayType::NAVIGATION_DISPLAY;
    nd_config.hardware_id = "ND_TEST";
    nd_config.display_id = 1;

    ASSERT_EQ(renderer.initialize(pfd_config, nd_config), StatusCode::SUCCESS);
    ASSERT_EQ(renderer.start(), StatusCode::SUCCESS);
    ASSERT_TRUE(cockpit_.connectDisplayRenderer(&renderer));

    auto& manager = sensor_interface_.getValidationManager();
    ASSERT_EQ(manager.initialize(
                  std::make_shared<ap::SensorReasonablenessBounds>()),
              StatusCode::OK);
    ap::SensorValidationManager::ValidationConfig config;
    config.sensor_type = "airspeed";
    config.enable_range_check = true;
    config.enable_rate_check = false;
    config.enable_spike_detection = false;
    config.enable_noise_detection = false;
    config.enable_frozen_detection = false;
    config.consecutive_failures_allowed = 1;
    ASSERT_EQ(manager.configureValidation(config), StatusCode::OK);

    SensorData invalid_data = makeValidSensorData();
    invalid_data.airspeed_knots = 600.0;
    invalid_data.state.airspeed = 600.0;
    const auto sample_time = std::chrono::steady_clock::now();
    const auto fault_time = sample_time - std::chrono::milliseconds(20);
    const auto result = manager.validateSensorData(
        "airspeed_primary", "airspeed", invalid_data, sample_time, fault_time);

    ASSERT_FALSE(result.is_valid);
    const auto history = manager.getFaultTimingHistory();
    ASSERT_EQ(history.size(), 1u);
    EXPECT_TRUE(history.front().crew_alert_recorded);
    EXPECT_TRUE(history.front().crew_alert_within_500ms);
    EXPECT_TRUE(hasAlert("SENSOR FAULT: AIRSPEED PRIMARY"));

    cockpit_.disconnectDisplayRenderer();
    EXPECT_EQ(renderer.stop(), StatusCode::SUCCESS);
    EXPECT_EQ(renderer.shutdown(), StatusCode::SUCCESS);
}

TEST_F(CockpitSensorFailureAnnunciationTest,
       FEPWarningReachesCockpitDisplayAndAuralSystem) {
    std::shared_ptr<ap::WarningSystem> warning_system(
        ap::createWarningSystem().release());
    ASSERT_NE(warning_system, nullptr);
    ASSERT_EQ(warning_system->initialize(), StatusCode::OK);

    ap::WarningConfig warning_config;
    warning_config.id = "FEP_OVERSPEED_APPROACHING";
    warning_config.message = "APPROACHING MAXIMUM SPEED";
    warning_config.priority = ap::WarningPriority::MEDIUM;
    warning_config.type = ap::WarningType::COMBINED;
    warning_config.repeatable = true;
    warning_config.repeat_interval = std::chrono::milliseconds(10);
    warning_config.auto_reset = true;
    warning_config.source = ap::Subsystem::ENVELOPE_PROTECTION;
    ASSERT_EQ(warning_system->registerWarning(warning_config), StatusCode::OK);

    auto aural_system = ap::createAuralAlertSystem();
    ASSERT_NE(aural_system, nullptr);
    ASSERT_EQ(aural_system->initialize(warning_system), StatusCode::OK);

    ap::CockpitDisplayRenderer renderer;
    ap::DisplayHardwareConfig pfd_config{};
    pfd_config.display_type = ap::DisplayType::PRIMARY_FLIGHT_DISPLAY;
    pfd_config.width_pixels = 1024;
    pfd_config.height_pixels = 768;
    pfd_config.color_depth_bits = 32;
    pfd_config.refresh_rate_hz = 60.0;
    pfd_config.double_buffered = true;
    pfd_config.hardware_id = "PFD_FEP_TEST";
    pfd_config.display_id = 0;

    ap::DisplayHardwareConfig nd_config = pfd_config;
    nd_config.display_type = ap::DisplayType::NAVIGATION_DISPLAY;
    nd_config.hardware_id = "ND_FEP_TEST";
    nd_config.display_id = 1;

    ASSERT_EQ(renderer.initialize(pfd_config, nd_config), StatusCode::SUCCESS);
    auto display_callback = std::make_shared<RecordingDisplayCallback>();
    renderer.registerRenderCallback(display_callback);
    ASSERT_EQ(renderer.start(), StatusCode::SUCCESS);

    cockpit_.initialize(nullptr, &sensor_interface_, nullptr, nullptr, nullptr,
                        nullptr, nullptr, warning_system.get());
    ASSERT_TRUE(cockpit_.connectDisplayRenderer(&renderer));

    ASSERT_EQ(warning_system->activateWarning(warning_config.id), StatusCode::OK);
    cockpit_.update(0.02);

    const auto alerts = cockpit_.getActiveAlerts();
    auto display_alert = std::find_if(alerts.begin(), alerts.end(),
        [&warning_config](const pilot_interfaces::DisplayAlert& alert) {
            return alert.source_id == "WARNING:" + warning_config.id;
        });
    ASSERT_NE(display_alert, alerts.end());
    EXPECT_EQ(display_alert->message, warning_config.message);
    ASSERT_FALSE(display_callback->warnings.empty());
    EXPECT_EQ(display_callback->warnings.back().message, warning_config.message);
    EXPECT_EQ(display_callback->warnings.back().severity, 2);
    EXPECT_TRUE(display_callback->warnings.back().aural_active);

    const auto aural_alerts = aural_system->getActiveAlerts();
    EXPECT_NE(aural_alerts.find(warning_config.id), aural_alerts.end());

    ASSERT_EQ(aural_system->cancelAlert(warning_config.id), StatusCode::OK);
    ASSERT_EQ(aural_system->update(0.02), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    ASSERT_EQ(warning_system->update(0.02), StatusCode::OK);
    EXPECT_EQ(aural_system->getPlaybackStatus().queue_size, 1);

    ASSERT_EQ(warning_system->deactivateWarning(warning_config.id), StatusCode::OK);
    cockpit_.update(0.02);
    const size_t warnings_after_clear = display_callback->warnings.size();
    EXPECT_EQ(renderer.renderPFDFrame(pilot_interfaces::PFDData{}),
              StatusCode::SUCCESS);
    EXPECT_EQ(display_callback->warnings.size(), warnings_after_clear);
    EXPECT_TRUE(cockpit_.getActiveAlerts().empty());
    EXPECT_EQ(aural_system->getPlaybackStatus().queue_size, 0);
    const auto aural_alerts_after_clear = aural_system->getActiveAlerts();
    EXPECT_EQ(aural_alerts_after_clear.find(warning_config.id),
              aural_alerts_after_clear.end());

    cockpit_.disconnectDisplayRenderer();
    EXPECT_EQ(renderer.stop(), StatusCode::SUCCESS);
    EXPECT_EQ(renderer.shutdown(), StatusCode::SUCCESS);
}

TEST_F(CockpitSensorFailureAnnunciationTest,
       StallProtectionStateReachesPrimaryDisplayAndWarningAnnunciation) {
    auto stall_protection = std::make_shared<ap::StandardSPS>(
        ap::AircraftConfiguration{});
    ASSERT_EQ(stall_protection->initialize(), StatusCode::OK);

    ap::AircraftState state;
    state.airspeed = 120.0;
    state.altitude = 10000.0;
    state.angle_of_attack = 2.0;
    state.vstall_current = 112.0;
    state.nx = 0.0;
    state.ny = 0.0;
    state.nz = 1.0;
    ASSERT_EQ(stall_protection->update(state), StatusCode::OK);
    ASSERT_TRUE(stall_protection->getStickShakerStatus().active);

    cockpit_.initialize(nullptr, &sensor_interface_, nullptr, nullptr, nullptr,
                        nullptr, nullptr, nullptr, stall_protection);

    ap::CockpitDisplayRenderer renderer;
    ap::DisplayHardwareConfig pfd_config{};
    pfd_config.display_type = ap::DisplayType::PRIMARY_FLIGHT_DISPLAY;
    pfd_config.width_pixels = 1024;
    pfd_config.height_pixels = 768;
    pfd_config.color_depth_bits = 32;
    pfd_config.refresh_rate_hz = 60.0;
    pfd_config.double_buffered = true;
    pfd_config.hardware_id = "PFD_STALL_TEST";
    pfd_config.display_id = 0;

    ap::DisplayHardwareConfig nd_config = pfd_config;
    nd_config.display_type = ap::DisplayType::NAVIGATION_DISPLAY;
    nd_config.hardware_id = "ND_STALL_TEST";
    nd_config.display_id = 1;

    ASSERT_EQ(renderer.initialize(pfd_config, nd_config), StatusCode::SUCCESS);
    auto display_callback = std::make_shared<RecordingDisplayCallback>();
    renderer.registerRenderCallback(display_callback);
    ASSERT_EQ(renderer.start(), StatusCode::SUCCESS);
    ASSERT_TRUE(cockpit_.connectDisplayRenderer(&renderer));

    cockpit_.update(0.02);

    ASSERT_TRUE(cockpit_.getPFD()->getDisplayData().warnings.stall_warning);
    const auto alerts = cockpit_.getActiveAlerts();
    const auto stall_alert = std::find_if(
        alerts.begin(), alerts.end(),
        [](const pilot_interfaces::DisplayAlert& alert) {
            return alert.source_id == "STALL_PROTECTION_DIRECT";
        });
    ASSERT_NE(stall_alert, alerts.end());
    ASSERT_FALSE(display_callback->warnings.empty());
    EXPECT_EQ(display_callback->warnings.back().message, "STALL WARNING");
    EXPECT_EQ(display_callback->warnings.back().severity, 0);
    EXPECT_TRUE(display_callback->warnings.back().aural_active);

    stall_protection->setEnabled(false);
    cockpit_.update(0.02);
    EXPECT_FALSE(cockpit_.getPFD()->getDisplayData().warnings.stall_warning);
    EXPECT_TRUE(cockpit_.getActiveAlerts().empty());

    cockpit_.disconnectDisplayRenderer();
    EXPECT_EQ(renderer.stop(), StatusCode::SUCCESS);
    EXPECT_EQ(renderer.shutdown(), StatusCode::SUCCESS);
}

}
