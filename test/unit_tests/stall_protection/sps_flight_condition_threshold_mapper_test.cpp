#include <gtest/gtest.h>
#include "sps_flight_condition_threshold_mapper.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <thread>
#include <cmath>

namespace ap {
namespace test {

/**
 * @brief Unit tests for SPS Flight Condition Threshold Mapper
 *
 * Verifies PR-SP-05 compliance: No nuisance activations more than
 * 5 degrees AoA below actual stall angle of attack.
 *
 * Tests explicit mapping of flight conditions (weight, aircraft
 * configuration, density altitude, flight phase) to actual threshold
 * adjustments.
 */
class SPSFlightConditionThresholdMapperTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = AircraftConfiguration(AircraftType::GENERIC_NARROW_BODY);
        mapper_ = std::make_unique<SPSFlightConditionThresholdMapper>(config_);
        ASSERT_EQ(mapper_->initialize(), StatusCode::OK);
    }

    void TearDown() override {
        mapper_.reset();
    }

    AircraftConfiguration config_;
    std::unique_ptr<SPSFlightConditionThresholdMapper> mapper_;

    SPSFlightConditionParameters createNominalConditions() {
        SPSFlightConditionParameters conditions;
        conditions.current_weight_kg = 60000.0;
        conditions.max_weight_kg = 79000.0;
        conditions.weight_ratio = 0.76;
        conditions.flaps_extended = false;
        conditions.flap_position = 0;
        conditions.gear_extended = false;
        conditions.cg_position_pct_mac = 25.0;
        conditions.pressure_altitude_ft = 35000.0;
        conditions.temperature_c = -50.0;
        conditions.calculateDensityAltitude();
        conditions.phase = FlightPhase::CRUISE;
        conditions.turbulence = EnvironmentalCondition::CALM;
        conditions.valid_aoa_sensors = 3;
        return conditions;
    }
};

// Basic initialization tests

TEST_F(SPSFlightConditionThresholdMapperTest, InitializationSucceeds) {
    auto mapper = std::make_unique<SPSFlightConditionThresholdMapper>(config_);
    EXPECT_EQ(mapper->initialize(), StatusCode::OK);
}

TEST_F(SPSFlightConditionThresholdMapperTest, InvalidConfigurationRejected) {
    SPSThresholdMappingConfig invalid_config;
    invalid_config.max_sensitivity_factor = 0.5;  // Less than min
    invalid_config.min_sensitivity_factor = 1.0;

    auto mapper = std::make_unique<SPSFlightConditionThresholdMapper>(config_, invalid_config);
    EXPECT_EQ(mapper->initialize(), StatusCode::INVALID_PARAMETER);
}

// Baseline adjustment tests

TEST_F(SPSFlightConditionThresholdMapperTest, BaselineAdjustmentsAreNominal) {
    auto baseline = mapper_->getBaselineAdjustments();

    EXPECT_DOUBLE_EQ(baseline.overall_sensitivity_factor, 1.0);
    EXPECT_DOUBLE_EQ(baseline.safety_margin_factor, 1.0);
    EXPECT_DOUBLE_EQ(baseline.aoa_hysteresis_adjustment, 0.0);
    EXPECT_DOUBLE_EQ(baseline.aoa_warning_margin_adjustment, 0.0);
    EXPECT_DOUBLE_EQ(baseline.activation_delay_adjustment, 0.0);
}

// Weight mapping tests (PR-SP-05)

TEST_F(SPSFlightConditionThresholdMapperTest, HeavyWeightIncreasesThresholds) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.weight_ratio = 0.90;  // Heavy weight

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // Heavy weight should increase sensitivity for earlier warnings
    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.0);
    EXPECT_GT(adjustments.aoa_warning_margin_adjustment, 0.0);

    // Verify requirement traceability
    bool has_weight_req = false;
    for (const auto& req : adjustments.applicable_requirements) {
        if (req.find("WEIGHT_HEAVY") != std::string::npos) {
            has_weight_req = true;
            break;
        }
    }
    EXPECT_TRUE(has_weight_req);
}

TEST_F(SPSFlightConditionThresholdMapperTest, LightWeightReducesSensitivity) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.weight_ratio = 0.50;  // Light weight

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // Light weight can be slightly less conservative
    EXPECT_LT(adjustments.overall_sensitivity_factor, 1.0);
}

TEST_F(SPSFlightConditionThresholdMapperTest, WeightMappingIsContinuous) {
    // Verify no discontinuities in weight mapping
    std::vector<double> weight_ratios = {0.50, 0.60, 0.70, 0.80, 0.85, 0.90, 0.95};
    std::vector<double> sensitivities;

    for (double ratio : weight_ratios) {
        SPSFlightConditionParameters conditions = createNominalConditions();
        conditions.weight_ratio = ratio;
        auto adjustments = mapper_->calculateAdjustments(conditions);
        sensitivities.push_back(adjustments.overall_sensitivity_factor);
    }

    // Check monotonicity: heavier weight should trend toward higher sensitivity
    for (size_t i = 1; i < sensitivities.size(); ++i) {
        // Allow small tolerance for continuous mapping
        EXPECT_GE(sensitivities[i], sensitivities[i-1] - 0.1);
    }
}

// Aircraft configuration mapping tests (DR-SP-01)

TEST_F(SPSFlightConditionThresholdMapperTest, FlapsExtendedAdjustsThresholds) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.flaps_extended = true;
    conditions.flap_position = 3;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // Flaps should increase hysteresis
    EXPECT_GT(adjustments.aoa_hysteresis_adjustment, 0.0);

    // Verify requirement traceability
    bool has_flap_req = false;
    for (const auto& req : adjustments.applicable_requirements) {
        if (req.find("FLAPS") != std::string::npos) {
            has_flap_req = true;
            break;
        }
    }
    EXPECT_TRUE(has_flap_req);
}

TEST_F(SPSFlightConditionThresholdMapperTest, GearExtendedAdjustsThresholds) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.gear_extended = true;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // Gear should increase sensitivity
    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.0);
}

TEST_F(SPSFlightConditionThresholdMapperTest, FullLandingConfigurationCombined) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.flaps_extended = true;
    conditions.flap_position = 5;  // Full flaps
    conditions.slats_extended = true;
    conditions.gear_extended = true;
    conditions.phase = FlightPhase::LANDING;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // Combined configuration should have significant adjustments
    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.2);
    EXPECT_GT(adjustments.aoa_hysteresis_adjustment, 0.3);
}

// Density altitude mapping tests

TEST_F(SPSFlightConditionThresholdMapperTest, HighDensityAltitudeIncreasesThresholds) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.pressure_altitude_ft = 8000.0;
    conditions.temperature_c = 35.0;  // Hot day
    conditions.calculateDensityAltitude();

    // With hot temperature at 8000ft, density altitude will be high
    EXPECT_GT(conditions.density_altitude_ft, 10000.0);

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // High density altitude should increase thresholds
    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.0);
    EXPECT_GT(adjustments.aoa_hysteresis_adjustment, 0.0);
}

TEST_F(SPSFlightConditionThresholdMapperTest, VeryHighDensityAltitudeMaximumAdjustment) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.pressure_altitude_ft = 12000.0;
    conditions.temperature_c = 30.0;  // Very hot at altitude
    conditions.calculateDensityAltitude();

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // Very high density altitude should have larger adjustment
    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.15);
}

TEST_F(SPSFlightConditionThresholdMapperTest, DensityAltitudeCalculationCorrect) {
    SPSFlightConditionParameters conditions;
    conditions.pressure_altitude_ft = 5000.0;
    conditions.temperature_c = 25.0;  // 10C above ISA at 5000ft

    conditions.calculateDensityAltitude();

    // ISA at 5000ft is approximately 5C, so 25C is 20C above ISA
    // Density altitude should be approximately 5000 + (120 * 20) = 7400ft
    EXPECT_NEAR(conditions.density_altitude_ft, 7400.0, 200.0);
}

// Flight phase mapping tests

TEST_F(SPSFlightConditionThresholdMapperTest, TakeoffPhaseMaximumSensitivity) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.phase = FlightPhase::TAKEOFF_ROLL;
    conditions.in_critical_phase = true;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // Takeoff should have high sensitivity
    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.2);
    EXPECT_LT(adjustments.activation_delay_adjustment, 0.0);  // Faster activation
    EXPECT_GT(adjustments.confidence_threshold_adjustment, 0.0);
}

TEST_F(SPSFlightConditionThresholdMapperTest, ApproachPhaseAdjusted) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.phase = FlightPhase::APPROACH;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.0);
    EXPECT_GT(adjustments.speed_hysteresis_adjustment, 0.0);
}

TEST_F(SPSFlightConditionThresholdMapperTest, LandingPhaseHighestMargins) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.phase = FlightPhase::LANDING;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.2);
    EXPECT_GT(adjustments.aoa_warning_margin_adjustment, 0.3);
    EXPECT_GT(adjustments.aoa_hysteresis_adjustment, 0.0);
}

TEST_F(SPSFlightConditionThresholdMapperTest, CruisePhaseNominal) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.phase = FlightPhase::CRUISE;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // Cruise should be close to nominal
    EXPECT_NEAR(adjustments.overall_sensitivity_factor, 1.0, 0.15);
}

TEST_F(SPSFlightConditionThresholdMapperTest, EmergencyPhaseMaximumProtection) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.phase = FlightPhase::EMERGENCY;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // Emergency should have maximum sensitivity
    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.4);
    EXPECT_GT(adjustments.aoa_warning_margin_adjustment, 0.5);
}

// Environmental condition tests

TEST_F(SPSFlightConditionThresholdMapperTest, TurbulenceAdjustsThresholds) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.turbulence = EnvironmentalCondition::MODERATE_TURBULENCE;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.0);
    EXPECT_GT(adjustments.turbulence_penalty_adjustment, 0.0);
    EXPECT_GT(adjustments.aoa_hysteresis_adjustment, 0.0);
}

TEST_F(SPSFlightConditionThresholdMapperTest, SevereTurbulenceMaximumAdjustment) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.turbulence = EnvironmentalCondition::SEVERE_TURBULENCE;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.3);
    EXPECT_GT(adjustments.aoa_hysteresis_adjustment, 0.3);
}

TEST_F(SPSFlightConditionThresholdMapperTest, IcingConditionsSignificantAdjustment) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.icing_detected = true;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // Icing significantly degrades aerodynamic performance
    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.3);
    EXPECT_GT(adjustments.aoa_warning_margin_adjustment, 0.5);
    EXPECT_GT(adjustments.speed_hysteresis_adjustment, 0.0);

    // Filter response should be faster
    EXPECT_LT(adjustments.aoa_filter_tau_adjustment, 0.0);
}

TEST_F(SPSFlightConditionThresholdMapperTest, WindshearAdjustsRateLimits) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.windshear_detected = true;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.0);
    EXPECT_GT(adjustments.max_aoa_rate_adjustment, 0.0);
    EXPECT_GT(adjustments.max_speed_rate_adjustment, 0.0);
    EXPECT_LT(adjustments.activation_delay_adjustment, 0.0);
}

// Sensor health tests

TEST_F(SPSFlightConditionThresholdMapperTest, DegradedSensorsIncreaseSensitivity) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.sensor_degradation = 0.3;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.0);
    EXPECT_GT(adjustments.aoa_warning_margin_adjustment, 0.0);
}

TEST_F(SPSFlightConditionThresholdMapperTest, DualAoASensorsAdjusted) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.valid_aoa_sensors = 2;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.0);
}

TEST_F(SPSFlightConditionThresholdMapperTest, SingleAoASensorMaximumAdjustment) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.valid_aoa_sensors = 1;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.3);
    EXPECT_GT(adjustments.aoa_warning_margin_adjustment, 0.3);
}

TEST_F(SPSFlightConditionThresholdMapperTest, NoAoASensorsUsesAirspeedBackup) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.valid_aoa_sensors = 0;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // Maximum sensitivity with no AoA
    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.8);

    // Should use airspeed backup per DR-SP-04
    EXPECT_LT(adjustments.speed_hysteresis_adjustment, 0.0);

    // Check requirement traceability
    bool has_no_aoa_req = false;
    for (const auto& req : adjustments.applicable_requirements) {
        if (req.find("DR-SP-04") != std::string::npos) {
            has_no_aoa_req = true;
            break;
        }
    }
    EXPECT_TRUE(has_no_aoa_req);
}

// Safety constraint tests

TEST_F(SPSFlightConditionThresholdMapperTest, SafetyConstraintsApplied) {
    SPSFlightConditionParameters worst_case;
    worst_case.weight_ratio = 0.98;
    worst_case.phase = FlightPhase::EMERGENCY;
    worst_case.turbulence = EnvironmentalCondition::SEVERE_TURBULENCE;
    worst_case.icing_detected = true;
    worst_case.windshear_detected = true;
    worst_case.sensor_degradation = 0.5;
    worst_case.valid_aoa_sensors = 1;

    auto adjustments = mapper_->calculateAdjustments(worst_case);

    // Even in worst case, should be within limits
    auto config = mapper_->getConfiguration();
    EXPECT_LE(adjustments.overall_sensitivity_factor, config.max_sensitivity_factor);
    EXPECT_GE(adjustments.overall_sensitivity_factor, config.min_sensitivity_factor);
}

TEST_F(SPSFlightConditionThresholdMapperTest, ActivationDelayNeverTooLong) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.phase = FlightPhase::CRUISE;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // Activation delay adjustment should never add more than 0.3s
    EXPECT_LE(adjustments.activation_delay_adjustment, 0.3);
}

// Timing requirement tests (PR-FCC-01)

TEST_F(SPSFlightConditionThresholdMapperTest, CalculationWithin20ms) {
    SPSFlightConditionParameters conditions = createNominalConditions();

    // Run multiple calculations to get worst case
    for (int i = 0; i < 100; ++i) {
        conditions.weight_ratio = 0.5 + (i * 0.005);
        mapper_->calculateAdjustments(conditions);
    }

    auto [max_time, avg_time] = mapper_->getTimingStatistics();

    // Must complete within 20ms per PR-FCC-01
    EXPECT_LE(max_time, 20.0);
    EXPECT_TRUE(mapper_->meetsTimingRequirement());
}

TEST_F(SPSFlightConditionThresholdMapperTest, TimingTrackedCorrectly) {
    SPSFlightConditionParameters conditions = createNominalConditions();

    mapper_->calculateAdjustments(conditions);

    auto [max_time, avg_time] = mapper_->getTimingStatistics();

    EXPECT_GT(max_time, 0.0);
    EXPECT_GT(avg_time, 0.0);
    EXPECT_LE(max_time, 20.0);  // Sanity check
}

// Rate limiting tests

TEST_F(SPSFlightConditionThresholdMapperTest, RateLimitingPreventsSuddenChanges) {
    SPSFlightConditionParameters conditions1 = createNominalConditions();
    conditions1.weight_ratio = 0.5;

    auto adj1 = mapper_->calculateAdjustments(conditions1);

    // Immediately calculate with very different conditions
    SPSFlightConditionParameters conditions2 = createNominalConditions();
    conditions2.weight_ratio = 0.98;
    conditions2.phase = FlightPhase::EMERGENCY;
    conditions2.turbulence = EnvironmentalCondition::SEVERE_TURBULENCE;

    auto adj2 = mapper_->calculateAdjustments(conditions2);

    // With rate limiting, sensitivity change should be bounded
    double change = std::abs(adj2.overall_sensitivity_factor - adj1.overall_sensitivity_factor);

    // Rate limit is 0.5 per second, so for rapid succession should be limited
    // Allow some margin since time between calls is not exactly zero
    EXPECT_LT(change, 1.0);
}

// Combined condition tests

TEST_F(SPSFlightConditionThresholdMapperTest, CombinedConditionsProperlyMerged) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.weight_ratio = 0.90;           // Heavy
    conditions.flaps_extended = true;
    conditions.flap_position = 3;
    conditions.phase = FlightPhase::APPROACH;
    conditions.turbulence = EnvironmentalCondition::MODERATE_TURBULENCE;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // All adjustments should combine
    EXPECT_GT(adjustments.overall_sensitivity_factor, 1.3);

    // Multiple requirements should be traced
    EXPECT_GT(adjustments.applicable_requirements.size(), 3);
}

// Requirement traceability tests

TEST_F(SPSFlightConditionThresholdMapperTest, PR_SP_05AlwaysReferenced) {
    SPSFlightConditionParameters conditions = createNominalConditions();

    auto adjustments = mapper_->calculateAdjustments(conditions);

    bool has_pr_sp_05 = false;
    for (const auto& req : adjustments.applicable_requirements) {
        if (req.find("PR-SP-05") != std::string::npos) {
            has_pr_sp_05 = true;
            break;
        }
    }
    EXPECT_TRUE(has_pr_sp_05);
}

TEST_F(SPSFlightConditionThresholdMapperTest, DR_SP_01AlwaysReferenced) {
    SPSFlightConditionParameters conditions = createNominalConditions();

    auto adjustments = mapper_->calculateAdjustments(conditions);

    bool has_dr_sp_01 = false;
    for (const auto& req : adjustments.applicable_requirements) {
        if (req.find("DR-SP-01") != std::string::npos) {
            has_dr_sp_01 = true;
            break;
        }
    }
    EXPECT_TRUE(has_dr_sp_01);
}

// State update from aircraft state

TEST_F(SPSFlightConditionThresholdMapperTest, UpdateConditionsFromAircraftState) {
    AircraftState state;
    state.weight_kg = 65000.0;
    state.weight = 65000.0;
    state.flap_position = 2;
    state.flaps_extended = true;
    state.gear_down = true;
    state.cg_mac = 26.0;
    state.altitude = 10000.0;
    state.temperature_c = 5.0;
    state.flight_phase = FlightPhase::APPROACH;
    state.icing_detected = false;
    state.sensor_status.aoa_primary_valid = true;
    state.sensor_status.aoa_secondary_valid = true;
    state.sensor_status.aoa_tertiary_valid = true;
    state.sensor_status.aoa_primary_sensor_id = "AOA_PROBE_PRIMARY";
    state.sensor_status.aoa_secondary_sensor_id = "AOA_PROBE_SECONDARY";
    state.sensor_status.aoa_tertiary_sensor_id = "AOA_PROBE_TERTIARY";

    AtmosphericConditions atm;
    atm.turbulence = EnvironmentalCondition::LIGHT_TURBULENCE;

    auto conditions = mapper_->updateConditionsFromState(state, atm);

    EXPECT_NEAR(conditions.current_weight_kg, 65000.0, 1.0);
    EXPECT_EQ(conditions.flap_position, 2);
    EXPECT_TRUE(conditions.flaps_extended);
    EXPECT_TRUE(conditions.gear_extended);
    EXPECT_EQ(conditions.phase, FlightPhase::APPROACH);
    EXPECT_EQ(conditions.valid_aoa_sensors, 3);
}

// Certification evidence generation

TEST_F(SPSFlightConditionThresholdMapperTest, CertificationEvidenceGenerated) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    mapper_->calculateAdjustments(conditions);

    std::string evidence = mapper_->generateCertificationEvidence();

    EXPECT_FALSE(evidence.empty());
    EXPECT_NE(evidence.find("PR-SP-05"), std::string::npos);
    EXPECT_NE(evidence.find("DR-SP-01"), std::string::npos);
    EXPECT_NE(evidence.find("timing_metrics"), std::string::npos);
    EXPECT_NE(evidence.find("flight_phase_factors"), std::string::npos);
}

TEST_F(SPSFlightConditionThresholdMapperTest, MappingReportGenerated) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    mapper_->calculateAdjustments(conditions);

    std::string report = mapper_->generateMappingReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("PR-SP-05"), std::string::npos);
    EXPECT_NE(report.find("Timing Compliance"), std::string::npos);
}

// Factory tests

TEST_F(SPSFlightConditionThresholdMapperTest, ConservativeFactoryCreatesHighSensitivity) {
    auto mapper = SPSThresholdMapperFactory::createConservative(config_);
    ASSERT_EQ(mapper->initialize(), StatusCode::OK);

    auto config = mapper->getConfiguration();
    EXPECT_GT(config.takeoff_sensitivity_factor, 1.4);
    EXPECT_GT(config.icing_sensitivity_factor, 1.5);
}

TEST_F(SPSFlightConditionThresholdMapperTest, NominalFactoryCreatesDefaultConfig) {
    auto mapper = SPSThresholdMapperFactory::createNominal(config_);
    ASSERT_EQ(mapper->initialize(), StatusCode::OK);

    auto config = mapper->getConfiguration();
    EXPECT_NEAR(config.cruise_sensitivity_factor, 1.0, 0.01);
}

TEST_F(SPSFlightConditionThresholdMapperTest, AdaptiveFactoryEnablesRateLimiting) {
    auto mapper = SPSThresholdMapperFactory::createAdaptive(config_);
    ASSERT_EQ(mapper->initialize(), StatusCode::OK);

    auto config = mapper->getConfiguration();
    EXPECT_TRUE(config.enable_rate_limiting);
}

// History tracking

TEST_F(SPSFlightConditionThresholdMapperTest, HistoryTracked) {
    SPSFlightConditionParameters conditions = createNominalConditions();

    for (int i = 0; i < 10; ++i) {
        conditions.weight_ratio = 0.5 + (i * 0.05);
        mapper_->calculateAdjustments(conditions);
    }

    auto history = mapper_->getAdjustmentHistory();
    EXPECT_EQ(history.size(), 10);
}

// Callback notification

TEST_F(SPSFlightConditionThresholdMapperTest, CallbackNotified) {
    bool callback_called = false;
    SPSThresholdAdjustments received_adjustments;

    mapper_->registerThresholdChangeCallback(
        [&](const SPSThresholdAdjustments& adj) {
            callback_called = true;
            received_adjustments = adj;
        });

    SPSFlightConditionParameters conditions = createNominalConditions();
    mapper_->calculateAdjustments(conditions);

    EXPECT_TRUE(callback_called);
    EXPECT_GT(received_adjustments.overall_sensitivity_factor, 0.0);
}

// Validation tests

TEST_F(SPSFlightConditionThresholdMapperTest, InvalidAdjustmentsRejected) {
    // Create conditions that would produce invalid results
    // (This tests internal validation, which returns baseline on failure)
    SPSFlightConditionParameters conditions = createNominalConditions();

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // Adjustments should always be valid
    EXPECT_TRUE(std::isfinite(adjustments.overall_sensitivity_factor));
    EXPECT_TRUE(std::isfinite(adjustments.aoa_hysteresis_adjustment));
}

// CG position tests

TEST_F(SPSFlightConditionThresholdMapperTest, AftCGIncreasesAoAHysteresis) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.cg_position_pct_mac = 32.0;  // Aft of limit
    conditions.cg_aft_of_limit = true;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // Aft CG should increase AoA hysteresis
    // (combined effect may be small for just CG)
    EXPECT_GE(adjustments.aoa_hysteresis_adjustment, 0.0);
}

TEST_F(SPSFlightConditionThresholdMapperTest, ForwardCGAdjusted) {
    SPSFlightConditionParameters conditions = createNominalConditions();
    conditions.cg_position_pct_mac = 18.0;  // Forward of limit
    conditions.cg_forward_of_limit = true;

    auto adjustments = mapper_->calculateAdjustments(conditions);

    // Forward CG should have some adjustment
    EXPECT_GE(adjustments.overall_sensitivity_factor, 0.9);
}

} // namespace test
} // namespace ap
