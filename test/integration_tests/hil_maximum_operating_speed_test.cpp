#include <gtest/gtest.h>
#include <algorithm>
#include <memory>
#include <chrono>
#include <optional>
#include <string>
#include <cmath>

#include "hil_test_framework.h"
#include "autopilot_flight_director_test_support.h"
#include "flight_envelope_calculator.h"
#include "mock_hardware_interfaces.h"
#include "mock_sensors_factory.h"
#include "aircraft_dynamics_model.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "data_fusion.h"
#include "warning_system.h"

namespace ap {
namespace test {

/**
 * @brief HIL test scenarios for maximum operating speed conditions
 * 
 * This test suite validates system behavior during high-speed operations including:
 * - Approach to VMO (Maximum Operating Speed)
 * - Overspeed warning activation (VMO-5 knots)
 * - Flight envelope protection intervention
 * - Speed recovery mechanisms
 * - Mach number limitations at altitude
 * 
 * Tests validate DO-178C requirements for overspeed protection
 */
class HILMaximumOperatingSpeedTest : public ::testing::Test {
protected:
    std::unique_ptr<HILTestFramework> hil_framework_;
    
    // System components
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    std::shared_ptr<DataFusionManager> data_fusion_manager_;
    std::shared_ptr<AircraftDynamicsModel> aircraft_model_;
    std::shared_ptr<WarningSystem> warning_system_;
    
    // Test configuration
    ap::AircraftConfiguration profile_;
    std::shared_ptr<MockAirDataSensor> air_;
    
    void SetUp() override {
        // Create HIL framework
        hil_framework_ = std::make_unique<HILTestFramework>();
        
        // Create system components
        createSystemComponents();
        
        // Create aircraft dynamics model
        createAircraftModel();
        
        // Create mock sensors
        createMockSensors();
        
        // Configure HIL framework
        configureHILFramework();
        
        air_ = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_.front());
        ASSERT_NE(air_, nullptr);
    }
    
    void TearDown() override {
        if (hil_framework_) {
            hil_framework_->shutdown();
        }
    }
    
protected:
    std::vector<std::shared_ptr<AirDataSensor>> air_data_sensors_;
    std::vector<std::shared_ptr<InertialSensor>> inertial_sensors_;
    
    void createSystemComponents() {
        auto& configuration_manager = ap::AircraftConfigurationManager::getInstance();
        ASSERT_TRUE(configuration_manager.loadConfiguration(ap::AircraftType::GENERIC_NARROW_BODY));
        profile_ = configuration_manager.getConfiguration();
        warning_system_ = std::make_shared<StandardWarningSystem>();
        fcc_ = std::make_shared<FlightControlComputer>();
        afd_ = std::make_shared<AutopilotFlightDirector>(profile_);
        fep_ = std::make_shared<StandardFEP>(profile_, warning_system_.get());
        sps_ = std::make_shared<StandardSPS>(profile_, warning_system_.get());
        
        ASSERT_EQ(warning_system_->initialize(), StatusCode::SUCCESS);
        ASSERT_EQ(fcc_->initialize(), StatusCode::SUCCESS);
        ASSERT_EQ(afd_->initialize(), StatusCode::SUCCESS);
        ASSERT_EQ(fep_->initialize(), StatusCode::SUCCESS);
        ASSERT_EQ(sps_->initialize(), StatusCode::SUCCESS);
    }
    
    void createAircraftModel() {
        aircraft_model_ = HILTestUtils::createStandardAircraft();
        ASSERT_TRUE(aircraft_model_->initialize());
        aircraft_model_->setAtmosphericConditions(HILTestUtils::createStandardAtmosphere());
    }
    
    void createMockSensors() {
        // Create triple-redundant sensors for DAL A compliance
        for (int i = 0; i < 3; i++) {
            air_data_sensors_.push_back(MockHardwareFactory::createMockAirDataSensor());
            inertial_sensors_.push_back(MockHardwareFactory::createMockInertialSensor());
        }
        
        // Initialize all sensors
        for (auto& sensor : air_data_sensors_) {
            ASSERT_EQ(sensor->initialize(), StatusCode::SUCCESS);
        }
        for (auto& sensor : inertial_sensors_) {
            ASSERT_EQ(sensor->initialize(), StatusCode::SUCCESS);
        }
        
        // Create data fusion manager
        data_fusion_manager_ = std::make_shared<DataFusionManager>();
        ASSERT_EQ(data_fusion_manager_->initialize(), StatusCode::SUCCESS);
    }
    
    void configureHILFramework() {
        hil_framework_->addFlightControlComputer(fcc_);
        hil_framework_->addAutopilotFlightDirector(afd_);
        hil_framework_->addFlightEnvelopeProtection(fep_);
        hil_framework_->addStallProtectionSystem(sps_);
        hil_framework_->addDataFusionManager(data_fusion_manager_);
        hil_framework_->setAircraftDynamicsModel(aircraft_model_);
        hil_framework_->addAirDataSensors(air_data_sensors_);
        hil_framework_->addInertialSensors(inertial_sensors_);
        
    }
    
    FEPInterventionTimingRecord speedEvent() const {
        const auto evidence = fep_->getInterventionTimingEvidence();
        return evidence.latest_by_limit[static_cast<size_t>(LimitType::MAX_SPEED)];
    }

    void setInitialConditions(double altitude, double airspeed, double pitch = 0.0) {
        AircraftModelState initial;
        initial.altitude = altitude;
        initial.airspeed = airspeed;
        initial.heading = initial.yaw = 90.0;
        initial.pitch = pitch;
        initial.angle_of_attack_deg = 3.0;
        aircraft_model_->setState(initial);
        air_->setAltitude(altitude);
        air_->setAirspeed(airspeed);
        auto inertial = std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_.front());
        ASSERT_NE(inertial, nullptr);
        inertial->setIndividualValue("pitch", pitch);
    }

    void engageForProfile(AutopilotMode mode, double target, double altitude, double speed) {
        for (const auto phase : {FlightPhase::TAKEOFF_ROLL, FlightPhase::INITIAL_CLIMB,
                                 FlightPhase::CLIMB, FlightPhase::CRUISE}) {
            ASSERT_EQ(requestPhaseTransitionWithObservedState(*afd_, phase), StatusCode::OK);
        }
        AircraftState state;
        state.flight_phase = FlightPhase::CRUISE;
        if (mode == AutopilotMode::DESCENT) {
            ASSERT_EQ(requestPhaseTransitionWithObservedState(*afd_, FlightPhase::DESCENT),
                      StatusCode::OK);
            state.flight_phase = FlightPhase::DESCENT;
        }
        state.altitude = state.radar_altitude = state.radio_altitude = altitude;
        state.airspeed = state.ground_speed = state.airspeed_reference = speed;
        state.heading = state.track = state.attitude.yaw = 90.0;
        state.angle_of_attack = 3.0;
        state.temperature_c = std::max(-56.5, 15.0 - 0.0019812 * altitude);
        state.sensor_validity_flags = 0xFFFFU;
        state.sensor_status.updateAggregateStatus();
        ASSERT_EQ(submitCurrentAircraftState(*afd_, state), StatusCode::OK);
        ASSERT_EQ(afd_->setModeTarget(mode, target), StatusCode::OK);
        ASSERT_EQ(afd_->engageMode(mode), StatusCode::OK);
        ASSERT_EQ(afd_->getActiveMode(), mode);
    }

    void expectSpeedDelivery(const HILTestResults& results) const {
        for (const auto& error : results.error_messages) ADD_FAILURE() << error;
        EXPECT_TRUE(results.test_passed);
        EXPECT_TRUE(results.envelope_protection_triggered);
        const auto event = speedEvent();
        ASSERT_TRUE(event.delivered);
        ASSERT_GT(event.delivered_at, event.detected_at);
        const double elapsed_ms = std::chrono::duration<double, std::milli>(
            event.delivered_at - event.detected_at).count();
        EXPECT_DOUBLE_EQ(event.response_time_ms, elapsed_ms);
        EXPECT_LE(event.response_time_ms, results.max_fep_response_time_ms);
        EXPECT_LE(results.max_fep_response_time_ms, 200.0);
        EXPECT_EQ(results.fep_timing_violations, 0);
        EXPECT_FALSE(event.timing_violation);
    }

    // Start decelerating only after the model has accepted a nose up correction.
    void accelerateUntilRecovery(double rate_kts_per_sec) {
        air_->setDynamicParameter("indicated_airspeed",
            [this, rate_kts_per_sec, onset = std::optional<double>{}]
            (double initial, double elapsed) mutable {
                if (!onset && speedEvent().delivered &&
                    hil_framework_->getCurrentControlCommands().elevator < 0.0) {
                    onset = elapsed;
                }
                const double uncorrected = initial + rate_kts_per_sec * elapsed;
                if (!onset) return uncorrected;
                const double recovering = elapsed - *onset;
                // Reverse the acceleration over one second without a speed discontinuity.
                const double adjustment = recovering < 1.0
                    ? recovering * recovering : 2.0 * recovering - 1.0;
                return std::max(initial, uncorrected - rate_kts_per_sec * adjustment);
            });
    }
};

TEST_F(HILMaximumOperatingSpeedTest, OverspeedWarningActivation) {
    RecordProperty("requirements", "VR-FEP-01 VR-FEP-02 PR-FEP-03");
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "overspeed_warning_activation";
    config.max_test_duration_sec = 45.0;
    const auto& limits = profile_.envelope_limits;
    std::optional<double> first_warning;
    std::optional<double> first_correction;
    const auto results = hil_framework_->runTest(config, [this] {
        setInitialConditions(18000.0, 300.0);
        air_->setDynamicParameter("indicated_airspeed",
            [](double start, double elapsed) { return start + 3.0 * elapsed; });
    }, [&] {
        const auto speed = hil_framework_->getCurrentAirData().indicated_airspeed;
        const auto warnings = warning_system_->getActiveWarnings();
        if (!first_warning && std::any_of(warnings.begin(), warnings.end(),
                [](const auto& warning) {
                    return warning.config.id.find("OVERSPEED") != std::string::npos;
                })) {
            first_warning = speed;
        }
        const auto command = hil_framework_->getCurrentControlCommands();
        if (!first_correction && command.valid && command.elevator < 0.0 &&
            fep_->getProtectionStatus(LimitType::MAX_SPEED).active) {
            first_correction = speed;
        }
        return speedEvent().delivered;
    }, {});
    ASSERT_TRUE(first_warning);
    EXPECT_NEAR(*first_warning, limits.max_speed_knots.soft_limit, 2.0);
    ASSERT_TRUE(first_correction);
    EXPECT_NEAR(*first_correction, limits.max_operating_speed -
        limits.vmo_overspeed_margin_knots, 2.0);
    EXPECT_LT(*first_correction, limits.max_operating_speed);
    expectSpeedDelivery(results);
}

TEST_F(HILMaximumOperatingSpeedTest, OverspeedInterventionTiming) {
    RecordProperty("requirements", "VR-FEP-04 PR-FEP-01");
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "overspeed_intervention_timing";
    config.max_fep_response_time_ms = 200.0;
    const double vmo = profile_.envelope_limits.max_operating_speed;
    const auto results = hil_framework_->runTest(config, [this, vmo] {
        setInitialConditions(18000.0, vmo - 10.0);
        air_->setDynamicParameter("indicated_airspeed",
            [vmo](double start, double elapsed) { return std::min(vmo + 10.0, start + elapsed * 10.0); });
    }, [this] { return speedEvent().delivered; }, {});
    expectSpeedDelivery(results);
    EXPECT_GT(hil_framework_->getCurrentAirData().indicated_airspeed, vmo);
    EXPECT_LT(hil_framework_->getCurrentControlCommands().elevator, 0.0);
}

// Each point starts with its own sensor history. A sudden altitude change would
// invalidate the FCC input before the speed command could be delivered.
struct MachTestPoint {
    double altitude_ft;
    double mach;
};

class HILMachLimitTest : public HILMaximumOperatingSpeedTest,
                         public ::testing::WithParamInterface<MachTestPoint> {};

TEST_P(HILMachLimitTest, MachNumberLimitations) {
    RecordProperty("requirements", "VR-FEP-01 VR-FEP-04");
    const auto point = GetParam();
    FlightEnvelopeCalculator calculator(profile_);
    ASSERT_EQ(calculator.initialize(), StatusCode::OK);
    const double indicated = calculator.machToIAS(point.mach, point.altitude_ft);
    const double mmo = profile_.flight_envelope_params.mmo;
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "mach_number_limitations_" + std::to_string(static_cast<int>(point.altitude_ft));
    config.max_test_duration_sec = 5.0;
    const auto results = hil_framework_->runTest(config, [&] {
        setInitialConditions(point.altitude_ft, indicated);
        air_->setIndividualValue("mach", point.mach);
    }, {}, {});
    ASSERT_TRUE(results.test_passed);
    const auto measured = hil_framework_->getCurrentAirData();
    EXPECT_NEAR(measured.mach, point.mach, 1e-6);
    EXPECT_NEAR(measured.indicated_airspeed, indicated, 0.1);
    EXPECT_EQ(fep_->getProtectionStatus(LimitType::MAX_SPEED).active, point.mach > mmo);
    if (point.mach > mmo) {
        expectSpeedDelivery(results);
        EXPECT_LT(hil_framework_->getCurrentControlCommands().elevator, 0.0);
    } else {
        EXPECT_FALSE(speedEvent().delivered);
    }
}

INSTANTIATE_TEST_SUITE_P(OperatingSpeeds, HILMachLimitTest,
    ::testing::Values(MachTestPoint{35000.0, 0.78}, MachTestPoint{37000.0, 0.80},
                      MachTestPoint{39000.0, 0.83}, MachTestPoint{41000.0, 0.85}));

TEST_F(HILMaximumOperatingSpeedTest, OverspeedRecoveryMechanisms) {
    RecordProperty("requirements", "VR-FEP-03 VR-FEP-04 PR-FEP-06");
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "overspeed_recovery_mechanisms";
    // Stay below Mach crossover so the dive crosses VMO from a safe speed.
    constexpr double altitude = 18000.0;
    const double vmo = profile_.envelope_limits.max_operating_speed;
    const double initial_speed = vmo - 20.0;
    ASSERT_NO_FATAL_FAILURE(engageForProfile(
        AutopilotMode::ALTITUDE_HOLD, altitude, altitude, initial_speed));
    double peak_speed = initial_speed;
    bool nose_up = false;
    const auto results = hil_framework_->runTest(config, [&] {
        setInitialConditions(altitude, initial_speed);
        accelerateUntilRecovery(5.0);
    }, [&] {
        const auto speed = hil_framework_->getCurrentAirData().indicated_airspeed;
        const auto command = hil_framework_->getCurrentControlCommands();
        peak_speed = std::max(peak_speed, speed);
        if (speed > vmo && command.valid && command.elevator < -0.2) nose_up = true;
        return speedEvent().delivered && speed <= vmo - 5.0;
    }, {});
    expectSpeedDelivery(results);
    EXPECT_GT(peak_speed, vmo);
    EXPECT_TRUE(nose_up);
    EXPECT_LE(hil_framework_->getCurrentAirData().indicated_airspeed, vmo - 5.0);
    EXPECT_LE(std::chrono::steady_clock::now() - speedEvent().detected_at, std::chrono::seconds(5));
}

TEST_F(HILMaximumOperatingSpeedTest, EmergencyDescentSpeedControl) {
    RecordProperty("requirements", "VR-FEP-01 VR-FEP-04");
    auto config = HILTestUtils::createStandardTestConfig();
    config.test_name = "emergency_descent_speed_control";
    config.max_test_duration_sec = 90.0;
    constexpr double altitude = 41000.0;
    constexpr double target_altitude = 10000.0;
    FlightEnvelopeCalculator calculator(profile_);
    ASSERT_EQ(calculator.initialize(), StatusCode::OK);
    // Cross the limit while the FCC is still commanding entry into the descent.
    // Once the aircraft descends faster than requested the FCC already commands recovery.
    const double margin = profile_.envelope_limits.vmo_overspeed_margin_knots;
    const double initial_speed = calculator.calculateVmoMmoLimit(altitude, 0.0) - margin - 1.0;
    // The flight director permits DESCENT in this phase. The imposed vertical
    // speed exercises envelope protection during the emergency descent profile.
    ASSERT_NO_FATAL_FAILURE(engageForProfile(
        AutopilotMode::DESCENT, -profile_.max_descent_rate, altitude, initial_speed));
    double peak_speed = initial_speed;
    double peak_descent_rate = 0.0;
    const auto results = hil_framework_->runTest(config, [&] {
        setInitialConditions(altitude, initial_speed);
        // Enter the descent over four seconds so the first sample agrees with cruise.
        constexpr double entry_seconds = 4.0;
        constexpr double descent_rate_fps = 4000.0 / 60.0;
        auto inertial = std::dynamic_pointer_cast<MockInertialSensor>(inertial_sensors_.front());
        ASSERT_NE(inertial, nullptr);
        // Near MMO the descent path is about five degrees below level at three degrees AoA.
        inertial->setDynamicParameter("pitch", [](double, double elapsed) {
            return -2.0 * std::min(1.0, elapsed / entry_seconds);
        });
        air_->setDynamicParameter("pressure_altitude", [target_altitude](double start, double elapsed) {
            const double descent_seconds = elapsed < entry_seconds
                ? 0.5 * elapsed * elapsed / entry_seconds
                : elapsed - 0.5 * entry_seconds;
            return std::max(target_altitude, start - descent_rate_fps * descent_seconds);
        });
        accelerateUntilRecovery(2.0);
    }, [&] {
        const auto data = hil_framework_->getCurrentAirData();
        peak_speed = std::max(peak_speed, data.indicated_airspeed);
        peak_descent_rate = std::max(peak_descent_rate, -data.vertical_speed);
        const auto limit = calculator.calculateVmoMmoLimit(data.pressure_altitude, data.mach);
        return speedEvent().delivered && data.indicated_airspeed < limit - margin;
    }, {});
    expectSpeedDelivery(results);
    EXPECT_EQ(afd_->getActiveMode(), AutopilotMode::DESCENT);
    const auto final_data = hil_framework_->getCurrentAirData();
    EXPECT_LT(final_data.pressure_altitude, altitude);
    EXPECT_GT(peak_descent_rate, 3000.0);
    EXPECT_LE(peak_speed, profile_.envelope_limits.max_operating_speed);
    EXPECT_LT(final_data.indicated_airspeed,
              calculator.calculateVmoMmoLimit(final_data.pressure_altitude, final_data.mach));
}

} // namespace test
} // namespace ap
