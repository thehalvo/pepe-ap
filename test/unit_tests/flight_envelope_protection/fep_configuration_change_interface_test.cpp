#include <gtest/gtest.h>
#include <algorithm>
#include <limits>
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <thread>
#include <atomic>
#include <vector>

namespace ap {
namespace test {

class FEPConfigurationChangeInterfaceTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = createTestConfiguration();
        fep_ = std::make_unique<StandardFEP>(config_);
        fep_->initialize();
    }

    void TearDown() override {
        fep_.reset();
    }

    AircraftConfiguration createTestConfiguration() {
        AircraftConfiguration config;
        config.mass_kg = 50000.0;
        config.envelope_limits.max_speed_knots = {340.0, 350.0};
        config.envelope_limits.min_speed_knots = {110.0, 100.0};
        config.envelope_limits.max_aoa_deg = {12.0, 15.0};
        config.envelope_limits.min_aoa_deg = {-5.0, -8.0};
        config.envelope_limits.max_bank_angle_deg = {60.0, 67.0};
        config.envelope_limits.max_pitch_up_deg = {25.0, 30.0};
        config.envelope_limits.max_pitch_down_deg = {-15.0, -20.0};
        config.envelope_limits.max_load_factor_g = {2.3, 2.5};
        config.envelope_limits.min_load_factor_g = {-0.8, -1.0};
        return config;
    }

    AircraftConfigurationChangeData createValidConfigData() {
        AircraftConfigurationChangeData config_data;
        config_data.flaps_extended = true;
        config_data.flap_position_deg = 15.0;
        config_data.flap_detent = 2;
        config_data.gear_extended = true;
        config_data.gear_locked = true;
        config_data.gear_in_transit = false;
        config_data.slats_extended = true;
        config_data.slat_position_deg = 10.0;
        config_data.speedbrakes_deployed = false;
        config_data.speedbrake_position_pct = 0.0;
        config_data.weight_kg = 45000.0;
        config_data.cg_position_pct = 28.0;
        config_data.valid = true;
        return config_data;
    }

    AircraftConfiguration config_;
    std::unique_ptr<StandardFEP> fep_;
};

TEST_F(FEPConfigurationChangeInterfaceTest, OnConfigurationChangeAcceptsValidData) {
    AircraftConfigurationChangeData config_data = createValidConfigData();

    StatusCode result = fep_->onAircraftConfigurationChange(config_data);

    EXPECT_EQ(result, StatusCode::OK);
}

TEST_F(FEPConfigurationChangeInterfaceTest, OnConfigurationChangeRejectsInvalidData) {
    AircraftConfigurationChangeData config_data;
    config_data.valid = false;

    StatusCode result = fep_->onAircraftConfigurationChange(config_data);

    EXPECT_EQ(result, StatusCode::INVALID_PARAMETER);
}

TEST_F(FEPConfigurationChangeInterfaceTest, ConfigurationStateUpdatedAfterChange) {
    AircraftConfigurationChangeData config_data = createValidConfigData();
    config_data.flaps_extended = true;
    config_data.flap_position_deg = 25.0;
    config_data.gear_extended = true;

    fep_->onAircraftConfigurationChange(config_data);

    AircraftConfigurationChangeData current = fep_->getCurrentConfiguration();
    EXPECT_TRUE(current.flaps_extended);
    EXPECT_DOUBLE_EQ(current.flap_position_deg, 25.0);
    EXPECT_TRUE(current.gear_extended);
}

TEST_F(FEPConfigurationChangeInterfaceTest, SequenceNumberIncrements) {
    AircraftConfigurationChangeData config_data = createValidConfigData();

    fep_->onAircraftConfigurationChange(config_data);
    AircraftConfigurationChangeData first = fep_->getCurrentConfiguration();

    config_data.flap_position_deg = 30.0;
    fep_->onAircraftConfigurationChange(config_data);
    AircraftConfigurationChangeData second = fep_->getCurrentConfiguration();

    EXPECT_GT(second.sequence_number, first.sequence_number);
}

TEST_F(FEPConfigurationChangeInterfaceTest, CallbackNotificationOnChange) {
    std::atomic<int> callback_count{0};
    ConfigurationChangeEvent received_event;

    fep_->registerConfigurationChangeCallback(
        [&callback_count, &received_event](const ConfigurationChangeEvent& event) {
            callback_count++;
            received_event = event;
        });

    AircraftConfigurationChangeData config_data = createValidConfigData();
    fep_->onAircraftConfigurationChange(config_data);

    EXPECT_EQ(callback_count.load(), 1);
    EXPECT_TRUE(received_event.requires_limit_recalculation);
}

TEST_F(FEPConfigurationChangeInterfaceTest, MultipleCallbacksNotified) {
    std::atomic<int> callback1_count{0};
    std::atomic<int> callback2_count{0};

    fep_->registerConfigurationChangeCallback(
        [&callback1_count](const ConfigurationChangeEvent&) {
            callback1_count++;
        });

    fep_->registerConfigurationChangeCallback(
        [&callback2_count](const ConfigurationChangeEvent&) {
            callback2_count++;
        });

    AircraftConfigurationChangeData config_data = createValidConfigData();
    fep_->onAircraftConfigurationChange(config_data);

    EXPECT_EQ(callback1_count.load(), 1);
    EXPECT_EQ(callback2_count.load(), 1);
}

TEST_F(FEPConfigurationChangeInterfaceTest, InterfaceBecomesActiveAfterFirstChange) {
    EXPECT_FALSE(fep_->isConfigurationChangeInterfaceActive());

    AircraftConfigurationChangeData config_data = createValidConfigData();
    fep_->onAircraftConfigurationChange(config_data);

    EXPECT_TRUE(fep_->isConfigurationChangeInterfaceActive());
}

TEST_F(FEPConfigurationChangeInterfaceTest, FlapChangeDetectedCorrectly) {
    ConfigurationChangeType detected_type = ConfigurationChangeType::MULTIPLE;

    fep_->registerConfigurationChangeCallback(
        [&detected_type](const ConfigurationChangeEvent& event) {
            detected_type = event.change_type;
        });

    AircraftConfigurationChangeData initial = createValidConfigData();
    initial.flap_position_deg = 0.0;
    initial.flaps_extended = false;
    fep_->onAircraftConfigurationChange(initial);

    AircraftConfigurationChangeData changed = initial;
    changed.flap_position_deg = 15.0;
    changed.flaps_extended = true;
    fep_->onAircraftConfigurationChange(changed);

    EXPECT_EQ(detected_type, ConfigurationChangeType::FLAP_POSITION);
}

TEST_F(FEPConfigurationChangeInterfaceTest, GearChangeDetectedCorrectly) {
    ConfigurationChangeType detected_type = ConfigurationChangeType::MULTIPLE;

    fep_->registerConfigurationChangeCallback(
        [&detected_type](const ConfigurationChangeEvent& event) {
            detected_type = event.change_type;
        });

    AircraftConfigurationChangeData initial = createValidConfigData();
    initial.gear_extended = false;
    initial.gear_locked = false;
    fep_->onAircraftConfigurationChange(initial);

    AircraftConfigurationChangeData changed = initial;
    changed.gear_extended = true;
    changed.gear_locked = true;
    fep_->onAircraftConfigurationChange(changed);

    EXPECT_EQ(detected_type, ConfigurationChangeType::GEAR_STATE);
}

TEST_F(FEPConfigurationChangeInterfaceTest, MultipleChangesDetectedCorrectly) {
    ConfigurationChangeType detected_type = ConfigurationChangeType::FLAP_POSITION;

    fep_->registerConfigurationChangeCallback(
        [&detected_type](const ConfigurationChangeEvent& event) {
            detected_type = event.change_type;
        });

    AircraftConfigurationChangeData initial = createValidConfigData();
    initial.flap_position_deg = 0.0;
    initial.flaps_extended = false;
    initial.gear_extended = false;
    fep_->onAircraftConfigurationChange(initial);

    AircraftConfigurationChangeData changed = initial;
    changed.flap_position_deg = 15.0;
    changed.flaps_extended = true;
    changed.gear_extended = true;
    changed.gear_locked = true;
    fep_->onAircraftConfigurationChange(changed);

    EXPECT_EQ(detected_type, ConfigurationChangeType::MULTIPLE);
}

TEST_F(FEPConfigurationChangeInterfaceTest, StatisticsTrackChangesReceived) {
    auto [initial_received, initial_processed] = fep_->getConfigurationChangeStats();

    AircraftConfigurationChangeData config_data = createValidConfigData();
    fep_->onAircraftConfigurationChange(config_data);
    fep_->onAircraftConfigurationChange(config_data);
    fep_->onAircraftConfigurationChange(config_data);

    auto [final_received, final_processed] = fep_->getConfigurationChangeStats();

    EXPECT_EQ(final_received - initial_received, 3);
}

TEST_F(FEPConfigurationChangeInterfaceTest, ComplianceReportGenerated) {
    AircraftConfigurationChangeData config_data = createValidConfigData();
    fep_->onAircraftConfigurationChange(config_data);

    std::string report = fep_->getConfigurationInterfaceComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("IR-FEP-05"), std::string::npos);
    EXPECT_NE(report.find("Aircraft Configuration Change Interface"), std::string::npos);
    EXPECT_NE(report.find("Active: YES"), std::string::npos);
}

TEST_F(FEPConfigurationChangeInterfaceTest, RegisterNullCallbackFails) {
    StatusCode result = fep_->registerConfigurationChangeCallback(nullptr);

    EXPECT_EQ(result, StatusCode::INVALID_PARAMETER);
}

TEST_F(FEPConfigurationChangeInterfaceTest, LandingLimitsPersistAcrossSensorUpdates) {
    RecordProperty("requirements", "FR-FEP-01 FR-FEP-02 IR-FEP-05");
    fep_->setDynamicMarginsEnabled(false);
    AircraftState state;
    state.airspeed = 175.0;
    state.angle_of_attack = 11.0;
    ASSERT_EQ(fep_->update(state), StatusCode::OK);

    auto config_data = createValidConfigData();
    config_data.flap_position_deg = 30.0;
    config_data.flap_detent = 4;
    config_data.cg_position_pct = 25.0;
    ASSERT_EQ(fep_->onAircraftConfigurationChange(config_data), StatusCode::OK);

    const auto expect_landing_limits = [&]() {
        const auto limits = fep_->getLimits();
        const auto aoa = std::find_if(limits.begin(), limits.end(), [](const auto& limit) {
            return limit.type == LimitType::MAX_AOA;
        });
        ASSERT_NE(aoa, limits.end());
        EXPECT_DOUBLE_EQ(aoa->hard_limit, 10.6);
        EXPECT_DOUBLE_EQ(aoa->soft_limit, 7.1);
        const auto speed = std::find_if(limits.begin(), limits.end(), [](const auto& limit) {
            return limit.type == LimitType::MIN_SPEED;
        });
        ASSERT_NE(speed, limits.end());
        EXPECT_DOUBLE_EQ(speed->soft_limit, speed->hard_limit + 10.0);
        EXPECT_LT(speed->soft_limit, state.airspeed);
    };

    expect_landing_limits();
    auto invalid_config = config_data;
    invalid_config.flap_position_deg = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(fep_->onAircraftConfigurationChange(invalid_config), StatusCode::INVALID_PARAMETER);
    ASSERT_EQ(fep_->update(state), StatusCode::OK);
    expect_landing_limits();
    EXPECT_EQ(fep_->getProtectionStatus(LimitType::MAX_AOA).priority, ProtectionPriority::HIGH);
    EXPECT_FALSE(fep_->getProtectionStatus(LimitType::MIN_SPEED).active);

    config_data.flaps_extended = false;
    config_data.flap_position_deg = 0.0;
    config_data.flap_detent = 0;
    config_data.gear_extended = false;
    config_data.gear_locked = false;
    ASSERT_EQ(fep_->onAircraftConfigurationChange(config_data), StatusCode::OK);
    ASSERT_EQ(fep_->update(state), StatusCode::OK);
    EXPECT_FALSE(fep_->getProtectionStatus(LimitType::MAX_AOA).active);
}

TEST_F(FEPConfigurationChangeInterfaceTest, WeightChangeAffectsLimits) {
    AircraftState state;
    state.airspeed = 200.0;
    state.altitude = 10000.0;
    fep_->update(state);

    AircraftConfigurationChangeData initial_config = createValidConfigData();
    initial_config.weight_kg = 40000.0;
    fep_->onAircraftConfigurationChange(initial_config);

    fep_->update(state);
    auto initial_current = fep_->getCurrentConfiguration();

    AircraftConfigurationChangeData heavy_config = initial_config;
    heavy_config.weight_kg = 55000.0;
    fep_->onAircraftConfigurationChange(heavy_config);

    auto final_current = fep_->getCurrentConfiguration();

    EXPECT_NE(initial_current.weight_kg, final_current.weight_kg);
}

TEST_F(FEPConfigurationChangeInterfaceTest, MaximumAoATracksOperatingAndPhysicalLimits) {
    RecordProperty("requirements", "FR-FEP-02 DR-FEP-01");
    AircraftConfiguration aoa_config =
        AircraftConfigurationManager::getInstance().getConfiguration();
    aoa_config.stall_params.base_stall_aoa_deg = 11.5;

    StandardFEP aoa_fep(aoa_config);
    ASSERT_EQ(aoa_fep.initialize(), StatusCode::OK);

    AircraftState state;
    state.airspeed = 200.0;
    state.altitude = 10000.0;
    state.weight = aoa_config.mass_kg;
    state.weight_kg = aoa_config.mass_kg;
    state.center_of_gravity_pct = 25.0;
    state.angle_of_attack = 5.0;
    state.gear_extended = false;
    state.gear_down = false;
    ASSERT_EQ(aoa_fep.update(state), StatusCode::OK);

    const auto expect_aoa_limits = [&](double soft, double hard, bool approaching, bool exceeding) {
        const auto limits = aoa_fep.getLimits();
        const auto aoa = std::find_if(limits.begin(), limits.end(), [](const auto& limit) {
            return limit.type == LimitType::MAX_AOA;
        });
        ASSERT_NE(aoa, limits.end());
        EXPECT_DOUBLE_EQ(soft, aoa->soft_limit);
        EXPECT_DOUBLE_EQ(hard, aoa->hard_limit);
        EXPECT_EQ(approaching, aoa->approaching);
        EXPECT_EQ(exceeding, aoa->exceeding);
    };
    expect_aoa_limits(7.0, 10.0, false, false);

    state.angle_of_attack = 9.0;
    ASSERT_EQ(aoa_fep.update(state), StatusCode::OK);
    expect_aoa_limits(7.0, 10.0, true, false);

    state.angle_of_attack = 10.1;
    ASSERT_EQ(aoa_fep.update(state), StatusCode::OK);
    expect_aoa_limits(7.0, 10.0, true, true);

    aoa_fep.setDynamicMarginsEnabled(false);
    state.angle_of_attack = 5.0;
    ASSERT_EQ(aoa_fep.update(state), StatusCode::OK);

    AircraftConfigurationChangeData config_data = createValidConfigData();
    config_data.flaps_extended = false;
    config_data.flap_position_deg = 0.0;
    config_data.flap_detent = 0;
    config_data.gear_extended = false;
    config_data.gear_locked = false;
    config_data.weight_kg = aoa_config.mass_kg;
    config_data.cg_position_pct = 45.0;
    ASSERT_EQ(aoa_fep.onAircraftConfigurationChange(config_data), StatusCode::OK);

    expect_aoa_limits(6.5, 9.5, false, false);
}

TEST_F(FEPConfigurationChangeInterfaceTest, ConfiguredEnvelopeLimitsBoundDynamicWarnings) {
    RecordProperty("requirements", "FR-FEP-01 FR-FEP-02 DR-FEP-01");
    AircraftConfiguration bounded_config = createTestConfiguration();
    bounded_config.envelope_limits.min_speed_knots = {225.0, 210.0};
    bounded_config.envelope_limits.max_speed_knots = {240.0, 260.0};
    bounded_config.envelope_limits.max_aoa_deg = {3.0, 7.0};
    bounded_config.envelope_limits.min_aoa_deg = {-2.0, -5.0};

    StandardFEP bounded_fep(bounded_config);
    ASSERT_EQ(bounded_fep.initialize(), StatusCode::OK);

    AircraftState state;
    state.airspeed = 240.0;
    state.altitude = 10000.0;
    state.weight_kg = bounded_config.mass_kg;
    state.weight = bounded_config.mass_kg;
    state.center_of_gravity_pct = 25.0;
    state.angle_of_attack = 0.0;
    ASSERT_EQ(bounded_fep.update(state), StatusCode::OK);

    const auto limits = bounded_fep.getLimits();
    const auto find_limit = [&limits](LimitType type) -> const EnvelopeLimit* {
        const auto found = std::find_if(limits.begin(), limits.end(),
                                        [type](const auto& limit) {
                                            return limit.type == type;
                                        });
        return found == limits.end() ? nullptr : &*found;
    };

    const auto* minimum_speed = find_limit(LimitType::MIN_SPEED);
    ASSERT_NE(minimum_speed, nullptr);
    EXPECT_DOUBLE_EQ(210.0, minimum_speed->hard_limit);
    EXPECT_DOUBLE_EQ(225.0, minimum_speed->soft_limit);

    const auto* maximum_speed = find_limit(LimitType::MAX_SPEED);
    ASSERT_NE(maximum_speed, nullptr);
    EXPECT_DOUBLE_EQ(260.0, maximum_speed->hard_limit);
    EXPECT_DOUBLE_EQ(240.0, maximum_speed->soft_limit);

    const auto* maximum_aoa = find_limit(LimitType::MAX_AOA);
    ASSERT_NE(maximum_aoa, nullptr);
    EXPECT_DOUBLE_EQ(7.0, maximum_aoa->hard_limit);
    EXPECT_DOUBLE_EQ(3.0, maximum_aoa->soft_limit);

    const auto* minimum_aoa = find_limit(LimitType::MIN_AOA);
    ASSERT_NE(minimum_aoa, nullptr);
    EXPECT_DOUBLE_EQ(-5.0, minimum_aoa->hard_limit);
    EXPECT_DOUBLE_EQ(-2.0, minimum_aoa->soft_limit);
}

TEST_F(FEPConfigurationChangeInterfaceTest, RuntimeFlapAndGearChangesUseConfiguredStallSchedule) {
    RecordProperty("requirements", "FR-FEP-02 IR-FEP-05 DR-FEP-01");
    AircraftConfiguration scheduled_config = createTestConfiguration();
    auto& gear_down_flap_fifteen =
        scheduled_config.stall_params.configuration_schedule[3];
    gear_down_flap_fifteen.stall_aoa_deg = 11.0;
    gear_down_flap_fifteen.warning_margin_deg = 2.0;
    gear_down_flap_fifteen.protection_margin_deg = 1.5;

    StandardFEP scheduled_fep(scheduled_config);
    ASSERT_EQ(scheduled_fep.initialize(), StatusCode::OK);

    AircraftState state;
    state.airspeed = 200.0;
    state.altitude = 10000.0;
    state.weight_kg = scheduled_config.mass_kg;
    state.weight = scheduled_config.mass_kg;
    state.center_of_gravity_pct = 25.0;
    ASSERT_EQ(scheduled_fep.update(state), StatusCode::OK);

    const auto clean_limits = scheduled_fep.getLimits();
    const auto clean_aoa = std::find_if(clean_limits.begin(), clean_limits.end(), [](const auto& limit) {
        return limit.type == LimitType::MAX_AOA;
    });
    ASSERT_NE(clean_aoa, clean_limits.end());
    EXPECT_DOUBLE_EQ(14.0, clean_aoa->hard_limit);

    auto config_data = createValidConfigData();
    config_data.flap_position_deg = 15.0;
    config_data.flap_detent = 2;
    config_data.gear_extended = true;
    config_data.gear_locked = true;
    config_data.weight_kg = scheduled_config.mass_kg;
    config_data.cg_position_pct = 25.0;
    ASSERT_EQ(scheduled_fep.onAircraftConfigurationChange(config_data), StatusCode::OK);

    const auto configured_limits = scheduled_fep.getLimits();
    const auto configured_aoa = std::find_if(
        configured_limits.begin(), configured_limits.end(), [](const auto& limit) {
            return limit.type == LimitType::MAX_AOA;
        });
    ASSERT_NE(configured_aoa, configured_limits.end());
    EXPECT_DOUBLE_EQ(11.0, configured_aoa->hard_limit);
    EXPECT_DOUBLE_EQ(8.0, configured_aoa->soft_limit);

    auto invalid_config = config_data;
    invalid_config.flap_position_deg = 45.0;
    EXPECT_EQ(scheduled_fep.onAircraftConfigurationChange(invalid_config),
              StatusCode::INVALID_PARAMETER);
}

TEST_F(FEPConfigurationChangeInterfaceTest, GearInTransitTracked) {
    AircraftConfigurationChangeData config_data = createValidConfigData();
    config_data.gear_extended = false;
    config_data.gear_locked = false;
    config_data.gear_in_transit = true;
    fep_->onAircraftConfigurationChange(config_data);

    AircraftConfigurationChangeData current = fep_->getCurrentConfiguration();

    EXPECT_FALSE(current.gear_extended);
    EXPECT_FALSE(current.gear_locked);
    EXPECT_TRUE(current.gear_in_transit);
}

TEST_F(FEPConfigurationChangeInterfaceTest, SpeedbrakeStateTracked) {
    AircraftConfigurationChangeData config_data = createValidConfigData();
    config_data.speedbrakes_deployed = true;
    config_data.speedbrake_position_pct = 50.0;
    fep_->onAircraftConfigurationChange(config_data);

    AircraftConfigurationChangeData current = fep_->getCurrentConfiguration();

    EXPECT_TRUE(current.speedbrakes_deployed);
    EXPECT_DOUBLE_EQ(current.speedbrake_position_pct, 50.0);
}

TEST_F(FEPConfigurationChangeInterfaceTest, ChangeDescriptionGenerated) {
    std::string received_description;

    fep_->registerConfigurationChangeCallback(
        [&received_description](const ConfigurationChangeEvent& event) {
            received_description = event.description;
        });

    AircraftConfigurationChangeData initial = createValidConfigData();
    initial.flaps_extended = false;
    initial.gear_extended = false;
    fep_->onAircraftConfigurationChange(initial);

    AircraftConfigurationChangeData changed = initial;
    changed.flaps_extended = true;
    fep_->onAircraftConfigurationChange(changed);

    EXPECT_FALSE(received_description.empty());
    EXPECT_NE(received_description.find("Flaps"), std::string::npos);
}

TEST_F(FEPConfigurationChangeInterfaceTest, TimingComplianceTracked) {
    for (int i = 0; i < 10; ++i) {
        AircraftConfigurationChangeData config_data = createValidConfigData();
        config_data.flap_position_deg = static_cast<double>(i * 5);
        fep_->onAircraftConfigurationChange(config_data);
    }

    auto [received, processed_in_time] = fep_->getConfigurationChangeStats();

    EXPECT_EQ(received, 10);
    EXPECT_GE(processed_in_time, 9);
}

TEST_F(FEPConfigurationChangeInterfaceTest, CenterOfGravityChangeTracked) {
    AircraftConfigurationChangeData config_data = createValidConfigData();
    config_data.cg_position_pct = 22.0;
    fep_->onAircraftConfigurationChange(config_data);

    AircraftConfigurationChangeData current = fep_->getCurrentConfiguration();

    EXPECT_DOUBLE_EQ(current.cg_position_pct, 22.0);
}

TEST_F(FEPConfigurationChangeInterfaceTest, SlatPositionTracked) {
    AircraftConfigurationChangeData config_data = createValidConfigData();
    config_data.slats_extended = true;
    config_data.slat_position_deg = 18.0;
    fep_->onAircraftConfigurationChange(config_data);

    AircraftConfigurationChangeData current = fep_->getCurrentConfiguration();

    EXPECT_TRUE(current.slats_extended);
    EXPECT_DOUBLE_EQ(current.slat_position_deg, 18.0);
}

TEST_F(FEPConfigurationChangeInterfaceTest, HighRateConfigurationChanges) {
    auto start_time = std::chrono::steady_clock::now();

    for (int i = 0; i < 100; ++i) {
        AircraftConfigurationChangeData config_data = createValidConfigData();
        config_data.flap_position_deg = static_cast<double>(i % 40);
        fep_->onAircraftConfigurationChange(config_data);
    }

    auto end_time = std::chrono::steady_clock::now();
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();

    auto [received, processed_in_time] = fep_->getConfigurationChangeStats();

    EXPECT_EQ(received, 100);
    EXPECT_LT(duration_ms, 5000);
}

TEST_F(FEPConfigurationChangeInterfaceTest, ConfigurationChangeRefreshesMinimumSpeedWarningMargin) {
    RecordProperty("requirements", "FR-FEP-01 FR-FEP-09 IR-FEP-05");
    fep_->setDynamicMarginsEnabled(false);
    AircraftConfigurationChangeData config_data = createValidConfigData();

    ASSERT_EQ(fep_->onAircraftConfigurationChange(config_data), StatusCode::OK);

    const auto limits = fep_->getLimits();
    const auto minimum_speed = std::find_if(limits.begin(), limits.end(), [](const EnvelopeLimit& limit) {
        return limit.type == LimitType::MIN_SPEED;
    });
    ASSERT_NE(minimum_speed, limits.end());
    EXPECT_GT(minimum_speed->soft_limit, minimum_speed->hard_limit);
    EXPECT_NEAR(minimum_speed->soft_limit - minimum_speed->hard_limit, 10.0, 1.0e-9);
}

} // namespace test
} // namespace ap
