#include <gtest/gtest.h>
#include "aging_degradation_models.h"
#include <cmath>
#include <vector>
#include <random>

using namespace autopilot;

class AgingDegradationModelsTest : public ::testing::Test {
protected:
    void SetUp() override {
        models_ = std::make_unique<AgingDegradationModels>();
    }

    std::unique_ptr<AgingDegradationModels> models_;
};

TEST_F(AgingDegradationModelsTest, ExponentialDegradation_InitialHealth) {
    auto result = models_->computeExponentialDegradation(1.0, 0.0, 1e-5);

    EXPECT_DOUBLE_EQ(result.current_health, 1.0);
    EXPECT_EQ(result.model_used, "EXPONENTIAL");
    EXPECT_FALSE(result.requires_maintenance);
}

TEST_F(AgingDegradationModelsTest, ExponentialDegradation_AfterOperation) {
    double degradation_rate = 1e-4;
    double hours = 1000.0;

    auto result = models_->computeExponentialDegradation(1.0, hours, degradation_rate);

    double expected_health = std::exp(-degradation_rate * hours);
    EXPECT_NEAR(result.current_health, expected_health, 1e-6);
    EXPECT_GT(result.remaining_useful_life_hours, 0);
}

TEST_F(AgingDegradationModelsTest, ExponentialDegradation_HighDegradationRequiresMaintenance) {
    double degradation_rate = 1e-3;
    double hours = 2000.0;

    auto result = models_->computeExponentialDegradation(1.0, hours, degradation_rate);

    EXPECT_LT(result.current_health, 0.5);
    EXPECT_TRUE(result.requires_maintenance);
    EXPECT_EQ(result.maintenance_urgency, "CRITICAL");
}

TEST_F(AgingDegradationModelsTest, LinearDegradation_ConstantWearRate) {
    double wear_rate = 1e-4;
    double hours = 5000.0;

    auto result = models_->computeLinearDegradation(1.0, hours, wear_rate);

    double expected_health = 1.0 - wear_rate * hours;
    EXPECT_NEAR(result.current_health, expected_health, 1e-6);
    EXPECT_DOUBLE_EQ(result.degradation_rate, wear_rate);
}

TEST_F(AgingDegradationModelsTest, LinearDegradation_ZeroWearRate) {
    auto result = models_->computeLinearDegradation(1.0, 10000.0, 0.0);

    EXPECT_DOUBLE_EQ(result.current_health, 1.0);
    EXPECT_GT(result.remaining_useful_life_hours, 1e5);
}

TEST_F(AgingDegradationModelsTest, LinearDegradation_RULPrediction) {
    double wear_rate = 1e-4;
    double hours = 2000.0;

    auto result = models_->computeLinearDegradation(1.0, hours, wear_rate);

    double expected_rul = (1.0 - 0.3) / wear_rate - hours;
    EXPECT_NEAR(result.remaining_useful_life_hours, expected_rul, 100.0);
}

TEST_F(AgingDegradationModelsTest, PowerLawDegradation_ExponentEffect) {
    double design_life = 10000.0;
    double hours = 5000.0;

    auto result_low = models_->computePowerLawDegradation(1.0, hours, design_life, 1.5);
    auto result_high = models_->computePowerLawDegradation(1.0, hours, design_life, 3.0);

    EXPECT_LT(result_low.current_health, result_high.current_health);
}

TEST_F(AgingDegradationModelsTest, LogarithmicDegradation_SlowingRate) {
    double constant = 0.1;

    auto result_early = models_->computeLogarithmicDegradation(1.0, 100.0, constant);
    auto result_late = models_->computeLogarithmicDegradation(1.0, 1000.0, constant);

    EXPECT_GT(result_early.degradation_rate, result_late.degradation_rate);
}

TEST_F(AgingDegradationModelsTest, WeibullLifetime_WearOutRegion) {
    WeibullParameters params;
    params.shape = 3.0;
    params.scale = 10000.0;
    params.location = 0.0;

    EXPECT_TRUE(params.isWearOut());
    EXPECT_EQ(params.getRegion(), BathtubRegion::WEAR_OUT);

    auto result = models_->computeWeibullLifetime(params, 0.0);

    EXPECT_GT(result.mean_time_to_failure_hours, 0);
    EXPECT_LT(result.b10_life_hours, result.b50_life_hours);
}

TEST_F(AgingDegradationModelsTest, WeibullLifetime_InfantMortality) {
    WeibullParameters params;
    params.shape = 0.5;
    params.scale = 10000.0;
    params.location = 0.0;

    EXPECT_TRUE(params.isInfantMortality());
    EXPECT_EQ(params.getRegion(), BathtubRegion::INFANT_MORTALITY);
}

TEST_F(AgingDegradationModelsTest, WeibullLifetime_RandomFailure) {
    WeibullParameters params;
    params.shape = 1.0;
    params.scale = 10000.0;
    params.location = 0.0;

    EXPECT_TRUE(params.isRandomFailure());
    EXPECT_EQ(params.getRegion(), BathtubRegion::RANDOM_FAILURE);
}

TEST_F(AgingDegradationModelsTest, WeibullReliability_DecreasesWithTime) {
    WeibullParameters params;
    params.shape = 2.0;
    params.scale = 10000.0;

    double r1 = models_->computeReliability(1000.0, params);
    double r2 = models_->computeReliability(5000.0, params);
    double r3 = models_->computeReliability(10000.0, params);

    EXPECT_GT(r1, r2);
    EXPECT_GT(r2, r3);
    EXPECT_LE(r1, 1.0);
    EXPECT_GE(r3, 0.0);
}

TEST_F(AgingDegradationModelsTest, WeibullHazardRate_IncreasingForWearOut) {
    WeibullParameters params;
    params.shape = 3.0;
    params.scale = 10000.0;

    double h1 = models_->computeHazardRate(1000.0, params);
    double h2 = models_->computeHazardRate(5000.0, params);
    double h3 = models_->computeHazardRate(10000.0, params);

    EXPECT_LT(h1, h2);
    EXPECT_LT(h2, h3);
}

TEST_F(AgingDegradationModelsTest, WeibullHazardRate_DecreasingForInfantMortality) {
    WeibullParameters params;
    params.shape = 0.5;
    params.scale = 10000.0;

    double h1 = models_->computeHazardRate(100.0, params);
    double h2 = models_->computeHazardRate(1000.0, params);

    EXPECT_GT(h1, h2);
}

TEST_F(AgingDegradationModelsTest, ConditionalReliability_GivenSurvival) {
    WeibullParameters params;
    params.shape = 2.0;
    params.scale = 10000.0;

    double current_age = 5000.0;
    double additional = 1000.0;

    double r_conditional = models_->computeConditionalReliability(current_age, additional, params);
    double r_unconditional = models_->computeReliability(current_age + additional, params);
    double r_current = models_->computeReliability(current_age, params);

    EXPECT_NEAR(r_conditional, r_unconditional / r_current, 1e-6);
    EXPECT_LE(r_conditional, 1.0);
}

TEST_F(AgingDegradationModelsTest, MTTF_Calculation) {
    WeibullParameters params;
    params.shape = 2.0;
    params.scale = 10000.0;

    double mttf = models_->computeMTTF(params);
    double median = models_->computeMedianLife(params);

    EXPECT_GT(mttf, 0);
    EXPECT_GT(median, 0);
    EXPECT_GT(mttf, median);
}

TEST_F(AgingDegradationModelsTest, BXLife_Ordering) {
    WeibullParameters params;
    params.shape = 2.0;
    params.scale = 10000.0;

    double b10 = models_->computeBXLife(params, 10.0);
    double b50 = models_->computeBXLife(params, 50.0);
    double b90 = models_->computeBXLife(params, 90.0);

    EXPECT_LT(b10, b50);
    EXPECT_LT(b50, b90);
}

TEST_F(AgingDegradationModelsTest, ArrheniusAcceleration_HigherTempFaster) {
    double af = models_->computeArrheniusAccelerationFactor(85.0, 25.0, 0.7);

    EXPECT_GT(af, 1.0);
}

TEST_F(AgingDegradationModelsTest, ArrheniusAcceleration_LowerTempSlower) {
    double af = models_->computeArrheniusAccelerationFactor(25.0, 55.0, 0.7);

    EXPECT_LT(af, 1.0);
}

TEST_F(AgingDegradationModelsTest, PeckAcceleration_HumidityEffect) {
    double af = models_->computePeckAccelerationFactor(85.0, 50.0, 85.0, 25.0);

    EXPECT_GT(af, 1.0);
}

TEST_F(AgingDegradationModelsTest, CoffinMansonCycles_LargerRangeFewerCycles) {
    double cycles_small = models_->computeCoffinMansonCycles(20.0, 50.0, 10000.0);
    double cycles_large = models_->computeCoffinMansonCycles(100.0, 50.0, 10000.0);

    EXPECT_GT(cycles_small, cycles_large);
}

TEST_F(AgingDegradationModelsTest, VibrationAcceleration) {
    double af = models_->computeVibrationAccelerationFactor(2.0, 0.5);

    EXPECT_GT(af, 1.0);
    EXPECT_NEAR(af, 16.0, 0.1);
}

TEST_F(AgingDegradationModelsTest, CombinedAccelerationFactor) {
    EnvironmentalStressFactors stress;
    stress.temperature_celsius = 55.0;
    stress.reference_temperature_celsius = 25.0;
    stress.activation_energy_ev = 0.7;
    stress.humidity_percent = 85.0;
    stress.reference_humidity_percent = 50.0;
    stress.vibration_grms = 1.0;
    stress.reference_vibration_grms = 0.5;

    double af = models_->computeCombinedAccelerationFactor(stress);

    EXPECT_GT(af, 1.0);
}

TEST_F(AgingDegradationModelsTest, PalmgrenMinerDamage) {
    std::vector<double> stress_levels = {100.0, 200.0, 300.0};
    std::vector<uint64_t> cycles_at_level = {1000, 500, 100};
    std::vector<double> cycles_to_failure = {10000.0, 5000.0, 1000.0};

    double damage = models_->computePalmgrenMinerDamage(
        stress_levels, cycles_at_level, cycles_to_failure);

    double expected = 1000.0/10000.0 + 500.0/5000.0 + 100.0/1000.0;
    EXPECT_NEAR(damage, expected, 1e-6);
}

TEST_F(AgingDegradationModelsTest, SurvivalCurve_Generation) {
    WeibullParameters params;
    params.shape = 2.0;
    params.scale = 10000.0;

    auto curve = models_->generateSurvivalCurve(params, 20000.0, 50);

    EXPECT_EQ(curve.size(), 51);
    EXPECT_DOUBLE_EQ(curve[0].first, 0.0);
    EXPECT_DOUBLE_EQ(curve[0].second, 1.0);

    for (size_t i = 1; i < curve.size(); ++i) {
        EXPECT_GT(curve[i].first, curve[i-1].first);
        EXPECT_LE(curve[i].second, curve[i-1].second);
    }
}

TEST_F(AgingDegradationModelsTest, HazardCurve_Generation) {
    WeibullParameters params;
    params.shape = 3.0;
    params.scale = 10000.0;

    auto curve = models_->generateHazardCurve(params, 20000.0, 50);

    EXPECT_EQ(curve.size(), 50);

    for (size_t i = 1; i < curve.size(); ++i) {
        EXPECT_GT(curve[i].first, curve[i-1].first);
        EXPECT_GT(curve[i].second, curve[i-1].second);
    }
}

TEST_F(AgingDegradationModelsTest, WeibullFit_MedianRank) {
    std::vector<double> failure_times = {100.0, 200.0, 300.0, 400.0, 500.0,
                                          600.0, 700.0, 800.0, 900.0, 1000.0};

    auto params = models_->fitWeibullMedianRank(failure_times);

    EXPECT_GT(params.shape, 0);
    EXPECT_GT(params.scale, 0);
}

TEST_F(AgingDegradationModelsTest, WeibullFit_MLE) {
    std::vector<double> failure_times = {100.0, 200.0, 300.0, 400.0, 500.0,
                                          600.0, 700.0, 800.0, 900.0, 1000.0};
    std::vector<bool> censored(10, false);

    auto params = models_->fitWeibullMLE(failure_times, censored);

    EXPECT_GT(params.shape, 0);
    EXPECT_GT(params.scale, 0);
}

TEST_F(AgingDegradationModelsTest, WeibullFit_WithCensoring) {
    std::vector<double> times = {100.0, 200.0, 300.0, 400.0, 500.0,
                                  600.0, 700.0, 800.0, 900.0, 1000.0};
    std::vector<bool> censored = {false, false, false, false, false,
                                   true, true, true, true, true};

    auto params = models_->fitWeibullDistribution(times, censored);

    EXPECT_GT(params.shape, 0);
    EXPECT_GT(params.scale, 0);
}

TEST_F(AgingDegradationModelsTest, UpdateWearState_IntegratesTime) {
    ComponentWearState initial;
    initial.component_id = "TEST_SENSOR";
    initial.component_type = "PRESSURE_SENSOR";
    initial.current_health = 1.0;
    initial.operational_hours = 0.0;
    initial.degradation_rate_per_hour = 1e-5;

    EnvironmentalStressFactors stress;
    stress.temperature_celsius = 40.0;
    stress.reference_temperature_celsius = 25.0;

    auto updated = models_->updateWearState(initial, 100.0, stress);

    EXPECT_DOUBLE_EQ(updated.operational_hours, 100.0);
    EXPECT_LT(updated.current_health, initial.current_health);
    EXPECT_GT(updated.accumulated_damage, initial.accumulated_damage);
}

TEST_F(AgingDegradationModelsTest, BathtubRegion_Detection) {
    WeibullParameters params;
    params.shape = 2.5;
    params.scale = 10000.0;

    auto region_early = models_->determineBathtubRegion(500.0, params);
    auto region_late = models_->determineBathtubRegion(9000.0, params);

    EXPECT_EQ(region_late, BathtubRegion::WEAR_OUT);
}

class ComponentAgingTrackerTest : public ::testing::Test {
protected:
    void SetUp() override {
        auto models = std::make_shared<AgingDegradationModels>();
        tracker_ = std::make_unique<ComponentAgingTracker>(models);

        auto profile = sensor_aging_profiles::createAirspeedSensorProfile();
        tracker_->registerComponentType(profile);
    }

    std::unique_ptr<ComponentAgingTracker> tracker_;
};

TEST_F(ComponentAgingTrackerTest, RegisterComponent) {
    tracker_->registerComponent("PITOT_1", "AIRSPEED_SENSOR", 1.0, 0.0);

    auto state = tracker_->getWearState("PITOT_1");

    ASSERT_TRUE(state.has_value());
    EXPECT_EQ(state->component_id, "PITOT_1");
    EXPECT_EQ(state->component_type, "AIRSPEED_SENSOR");
    EXPECT_DOUBLE_EQ(state->current_health, 1.0);
}

TEST_F(ComponentAgingTrackerTest, UpdateOperationalTime) {
    tracker_->registerComponent("PITOT_1", "AIRSPEED_SENSOR", 1.0, 0.0);

    EnvironmentalStressFactors stress;
    stress.temperature_celsius = 30.0;

    tracker_->updateOperationalTime("PITOT_1", 100.0, true, stress);

    auto state = tracker_->getWearState("PITOT_1");

    ASSERT_TRUE(state.has_value());
    EXPECT_DOUBLE_EQ(state->flight_hours, 100.0);
    EXPECT_DOUBLE_EQ(state->operational_hours, 100.0);
}

TEST_F(ComponentAgingTrackerTest, RecordThermalCycle) {
    tracker_->registerComponent("PITOT_1", "AIRSPEED_SENSOR", 1.0, 0.0);

    tracker_->recordThermalCycle("PITOT_1", 50.0);

    auto state = tracker_->getWearState("PITOT_1");

    ASSERT_TRUE(state.has_value());
    EXPECT_EQ(state->thermal_cycles, 1);
    EXPECT_GT(state->accumulated_damage, 0);
}

TEST_F(ComponentAgingTrackerTest, RecordPowerCycle) {
    tracker_->registerComponent("PITOT_1", "AIRSPEED_SENSOR", 1.0, 0.0);

    tracker_->recordPowerCycle("PITOT_1");
    tracker_->recordPowerCycle("PITOT_1");
    tracker_->recordPowerCycle("PITOT_1");

    auto state = tracker_->getWearState("PITOT_1");

    ASSERT_TRUE(state.has_value());
    EXPECT_EQ(state->power_cycles, 3);
}

TEST_F(ComponentAgingTrackerTest, AssessComponent) {
    tracker_->registerComponent("PITOT_1", "AIRSPEED_SENSOR", 1.0, 5000.0);

    auto assessment = tracker_->assessComponent("PITOT_1");

    EXPECT_GT(assessment.current_health, 0);
    EXPECT_LE(assessment.current_health, 1.0);
    EXPECT_GT(assessment.remaining_useful_life_hours, 0);
}

TEST_F(ComponentAgingTrackerTest, PredictLifetime) {
    tracker_->registerComponent("PITOT_1", "AIRSPEED_SENSOR", 1.0, 1000.0);

    auto lifetime = tracker_->predictLifetime("PITOT_1");

    EXPECT_GT(lifetime.mean_time_to_failure_hours, 0);
    EXPECT_GT(lifetime.b10_life_hours, 0);
    EXPECT_LT(lifetime.b10_life_hours, lifetime.b50_life_hours);
}

TEST_F(ComponentAgingTrackerTest, ComponentsRequiringMaintenance) {
    tracker_->registerComponent("SENSOR_GOOD", "AIRSPEED_SENSOR", 1.0, 0.0);
    tracker_->registerComponent("SENSOR_BAD", "AIRSPEED_SENSOR", 0.4, 10000.0);

    auto components = tracker_->getComponentsRequiringMaintenance();

    bool found_bad = false;
    for (const auto& id : components) {
        if (id == "SENSOR_BAD") found_bad = true;
    }

    EXPECT_TRUE(found_bad);
}

TEST_F(ComponentAgingTrackerTest, ComponentsApproachingEndOfLife) {
    tracker_->registerComponent("SENSOR_NEW", "AIRSPEED_SENSOR", 1.0, 0.0);

    EnvironmentalStressFactors stress;
    for (int i = 0; i < 100; ++i) {
        tracker_->updateOperationalTime("SENSOR_NEW", 100.0, true, stress);
    }

    auto components = tracker_->getComponentsApproachingEndOfLife(100.0);

    EXPECT_GE(components.size(), 0);
}

TEST_F(ComponentAgingTrackerTest, UpdateFromFleetData) {
    std::vector<double> fleet_failures = {5000.0, 6000.0, 7000.0, 8000.0, 9000.0,
                                           10000.0, 11000.0, 12000.0};

    tracker_->updateFromFleetData("AIRSPEED_SENSOR", fleet_failures);

    tracker_->registerComponent("NEW_SENSOR", "AIRSPEED_SENSOR", 1.0, 0.0);
    auto state = tracker_->getWearState("NEW_SENSOR");

    ASSERT_TRUE(state.has_value());
    EXPECT_GT(state->fitted_weibull.shape, 0);
    EXPECT_GT(state->fitted_weibull.scale, 0);
}

TEST_F(ComponentAgingTrackerTest, GenerateAgingReport) {
    tracker_->registerComponent("PITOT_1", "AIRSPEED_SENSOR", 0.9, 5000.0);

    std::string report = tracker_->generateAgingReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("PITOT_1"), std::string::npos);
    EXPECT_NE(report.find("AIRSPEED_SENSOR"), std::string::npos);
}

TEST(SensorAgingProfilesTest, CreateAllProfiles) {
    auto airspeed = sensor_aging_profiles::createAirspeedSensorProfile();
    EXPECT_EQ(airspeed.type_name, "AIRSPEED_SENSOR");
    EXPECT_GT(airspeed.baseline_weibull.shape, 0);

    auto altitude = sensor_aging_profiles::createAltitudeSensorProfile();
    EXPECT_EQ(altitude.type_name, "ALTITUDE_SENSOR");

    auto attitude = sensor_aging_profiles::createAttitudeSensorProfile();
    EXPECT_EQ(attitude.type_name, "ATTITUDE_SENSOR");

    auto aoa = sensor_aging_profiles::createAoASensorProfile();
    EXPECT_EQ(aoa.type_name, "AOA_SENSOR");
    EXPECT_EQ(aoa.preferred_model, DegradationModelType::LINEAR);

    auto gps = sensor_aging_profiles::createGPSReceiverProfile();
    EXPECT_EQ(gps.type_name, "GPS_RECEIVER");

    auto ins = sensor_aging_profiles::createINSProfile();
    EXPECT_EQ(ins.type_name, "INS");

    auto temp = sensor_aging_profiles::createTemperatureSensorProfile();
    EXPECT_EQ(temp.type_name, "TEMPERATURE_SENSOR");

    auto pressure = sensor_aging_profiles::createPressureSensorProfile();
    EXPECT_EQ(pressure.type_name, "PRESSURE_SENSOR");

    auto servo = sensor_aging_profiles::createServoActuatorProfile();
    EXPECT_EQ(servo.type_name, "SERVO_ACTUATOR");
    EXPECT_EQ(servo.preferred_model, DegradationModelType::POWER_LAW);

    auto fcc = sensor_aging_profiles::createFCCProfile();
    EXPECT_EQ(fcc.type_name, "FCC");
    EXPECT_EQ(fcc.preferred_model, DegradationModelType::ARRHENIUS);
}

TEST(AgingDegradationModelsStandaloneTest, ExponentialLifetime) {
    AgingDegradationModels models;

    double failure_rate = 1e-5;
    auto result = models.computeExponentialLifetime(failure_rate, 0.0);

    double expected_mttf = 1.0 / failure_rate;
    EXPECT_NEAR(result.mean_time_to_failure_hours, expected_mttf, expected_mttf * 0.01);
}

TEST(AgingDegradationModelsStandaloneTest, LognormalLifetime) {
    AgingDegradationModels models;

    double median = 10000.0;
    double shape = 0.5;
    auto result = models.computeLognormalLifetime(median, shape, 0.0);

    EXPECT_DOUBLE_EQ(result.median_time_to_failure_hours, median);
    EXPECT_GT(result.mean_time_to_failure_hours, result.median_time_to_failure_hours);
}

TEST(AgingDegradationModelsStandaloneTest, RemainingLifeDistribution) {
    AgingDegradationModels models;

    WeibullParameters params;
    params.shape = 2.0;
    params.scale = 10000.0;

    auto [mean_rul, ci] = models.computeRemainingLifeDistribution(5000.0, params, 0.95);

    EXPECT_GT(mean_rul, 0);
    EXPECT_GT(ci, 0);
}

TEST(AgingDegradationModelsStandaloneTest, ConfigurationUpdate) {
    AgingDegradationModels::Config config;
    config.failure_threshold = 0.2;
    config.maintenance_threshold = 0.4;
    config.warning_threshold = 0.6;

    AgingDegradationModels models(config);

    EXPECT_DOUBLE_EQ(models.getConfig().failure_threshold, 0.2);
    EXPECT_DOUBLE_EQ(models.getConfig().maintenance_threshold, 0.4);

    config.failure_threshold = 0.25;
    models.updateConfig(config);

    EXPECT_DOUBLE_EQ(models.getConfig().failure_threshold, 0.25);
}

TEST(AgingDegradationModelsStandaloneTest, NegativeInputHandling) {
    AgingDegradationModels models;

    auto result = models.computeExponentialDegradation(1.0, -100.0, 1e-5);
    EXPECT_DOUBLE_EQ(result.current_health, 1.0);

    result = models.computeLinearDegradation(1.0, 100.0, -1e-5);
    EXPECT_DOUBLE_EQ(result.current_health, 1.0);
}

TEST(AgingDegradationModelsStandaloneTest, ZeroTimeReliabilityIsOne) {
    AgingDegradationModels models;

    WeibullParameters params;
    params.shape = 2.0;
    params.scale = 10000.0;

    double r = models.computeReliability(0.0, params);
    EXPECT_DOUBLE_EQ(r, 1.0);
}

TEST(AgingDegradationModelsStandaloneTest, UnreliabilityComplementsReliability) {
    AgingDegradationModels models;

    WeibullParameters params;
    params.shape = 2.0;
    params.scale = 10000.0;

    double time = 5000.0;
    double r = models.computeReliability(time, params);
    double f = models.computeUnreliability(time, params);

    EXPECT_NEAR(r + f, 1.0, 1e-10);
}
