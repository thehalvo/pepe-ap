#include <gtest/gtest.h>
#include "flight_phase_sensor_weighting_adapter.h"
#include <cmath>
#include <thread>

namespace ap {
namespace test {

/**
 * @brief Test fixture for FlightPhaseSensorWeightingAdapter
 *
 * Tests implementation of DR-SIF-03: Configurable sensor weighting for fusion algorithms
 */
class FlightPhaseSensorWeightingAdapterTest : public ::testing::Test {
protected:
    void SetUp() override {
        adapter_ = std::make_unique<FlightPhaseSensorWeightingAdapter>();
        ASSERT_EQ(StatusCode::SUCCESS, adapter_->initialize());
    }

    void TearDown() override {
        adapter_.reset();
    }

    std::unique_ptr<FlightPhaseSensorWeightingAdapter> adapter_;

    // Helper to create sensor data for a given flight phase
    SensorData createSensorDataForPhase(FlightPhase phase) {
        SensorData data;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.rates_valid = true;
        data.gps_valid = true;

        switch (phase) {
            case FlightPhase::TAXI:
                data.state.on_ground = true;
                data.state.airspeed = 15.0;
                data.state.altitude = 50.0;
                data.state.vertical_speed = 0.0;
                break;
            case FlightPhase::TAKEOFF_ROLL:
                data.state.on_ground = true;
                data.state.airspeed = 100.0;
                data.state.altitude = 50.0;
                data.state.vertical_speed = 0.0;
                break;
            case FlightPhase::INITIAL_CLIMB:
                data.state.on_ground = false;
                data.state.airspeed = 180.0;
                data.state.altitude = 1000.0;
                data.state.vertical_speed = 2000.0;
                break;
            case FlightPhase::CLIMB:
                data.state.on_ground = false;
                data.state.airspeed = 280.0;
                data.state.altitude = 15000.0;
                data.state.vertical_speed = 1500.0;
                break;
            case FlightPhase::CRUISE:
                data.state.on_ground = false;
                data.state.airspeed = 450.0;
                data.state.altitude = 35000.0;
                data.state.vertical_speed = 0.0;
                break;
            case FlightPhase::DESCENT:
                data.state.on_ground = false;
                data.state.airspeed = 350.0;
                data.state.altitude = 20000.0;
                data.state.vertical_speed = -1500.0;
                break;
            case FlightPhase::APPROACH:
                data.state.on_ground = false;
                data.state.airspeed = 180.0;
                data.state.altitude = 2000.0;
                data.state.vertical_speed = -700.0;
                data.state.gear_down = true;
                break;
            case FlightPhase::LANDING:
                data.state.on_ground = false;
                data.state.airspeed = 140.0;
                data.state.altitude = 200.0;
                data.state.vertical_speed = -700.0;
                data.state.gear_down = true;
                data.state.flaps_configured = true;
                break;
            case FlightPhase::ROLLOUT:
                data.state.on_ground = true;
                data.state.airspeed = 80.0;
                data.state.altitude = 50.0;
                data.state.vertical_speed = 0.0;
                data.state.gear_down = true;
                break;
            case FlightPhase::EMERGENCY:
                data.state.on_ground = false;
                data.state.airspeed = 300.0;
                data.state.altitude = 10000.0;
                data.state.vertical_speed = -2000.0;
                data.state.flight_phase = FlightPhase::EMERGENCY;
                break;
            default:
                break;
        }
        return data;
    }
};

// Test initialization
TEST_F(FlightPhaseSensorWeightingAdapterTest, InitializationSucceeds) {
    EXPECT_TRUE(adapter_->isInitialized());
}

// Test double initialization returns appropriate status
TEST_F(FlightPhaseSensorWeightingAdapterTest, DoubleInitializationReturnsAlreadyInitialized) {
    EXPECT_EQ(StatusCode::ALREADY_INITIALIZED, adapter_->initialize());
}

// Test default phase is cruise
TEST_F(FlightPhaseSensorWeightingAdapterTest, DefaultPhaseIsCruise) {
    EXPECT_EQ(FlightPhase::CRUISE, adapter_->getCurrentPhase());
}

// Test phase change
TEST_F(FlightPhaseSensorWeightingAdapterTest, PhaseChangeUpdatesWeights) {
    auto cruise_weights = adapter_->getEffectiveWeights();
    EXPECT_EQ(FlightPhase::CRUISE, cruise_weights.current_phase);

    adapter_->setCurrentFlightPhase(FlightPhase::APPROACH, true);
    auto approach_weights = adapter_->getEffectiveWeights();
    EXPECT_EQ(FlightPhase::APPROACH, approach_weights.current_phase);

    // Approach should have different weights than cruise
    // Radar altimeter should be higher in approach
    double cruise_radar = cruise_weights.weights[static_cast<size_t>(SensorType::RADAR_ALTITUDE)];
    double approach_radar = approach_weights.weights[static_cast<size_t>(SensorType::RADAR_ALTITUDE)];
    EXPECT_GT(approach_radar, cruise_radar);
}

// Test weight profiles exist for all flight phases
TEST_F(FlightPhaseSensorWeightingAdapterTest, AllPhasesHaveProfiles) {
    std::vector<FlightPhase> phases = {
        FlightPhase::TAXI,
        FlightPhase::TAKEOFF_ROLL,
        FlightPhase::INITIAL_CLIMB,
        FlightPhase::CLIMB,
        FlightPhase::CRUISE,
        FlightPhase::DESCENT,
        FlightPhase::APPROACH,
        FlightPhase::LANDING,
        FlightPhase::ROLLOUT,
        FlightPhase::EMERGENCY
    };

    for (FlightPhase phase : phases) {
        FlightPhaseWeightProfile profile = adapter_->getPhaseWeightProfile(phase);
        EXPECT_EQ(phase, profile.phase) << "Missing profile for phase " << static_cast<int>(phase);
    }
}

// Test weights are within valid range (0.0 to 1.0)
TEST_F(FlightPhaseSensorWeightingAdapterTest, WeightsAreInValidRange) {
    std::vector<FlightPhase> phases = {
        FlightPhase::TAXI, FlightPhase::CRUISE, FlightPhase::APPROACH,
        FlightPhase::LANDING, FlightPhase::EMERGENCY
    };

    for (FlightPhase phase : phases) {
        adapter_->setCurrentFlightPhase(phase, true);
        auto weights = adapter_->getEffectiveWeights();

        for (size_t i = 0; i < static_cast<size_t>(SensorType::COUNT); ++i) {
            EXPECT_GE(weights.weights[i], 0.0)
                << "Weight below 0 for sensor " << i << " in phase " << static_cast<int>(phase);
            EXPECT_LE(weights.weights[i], 1.0)
                << "Weight above 1 for sensor " << i << " in phase " << static_cast<int>(phase);
        }
    }
}

// Test radar altimeter weight varies with phase appropriately
TEST_F(FlightPhaseSensorWeightingAdapterTest, RadarAltimeterWeightVariesByPhase) {
    // Cruise: radar altimeter should have low weight (too high altitude)
    adapter_->setCurrentFlightPhase(FlightPhase::CRUISE, true);
    double cruise_radar = adapter_->getSensorWeight(SensorType::RADAR_ALTITUDE);

    // Landing: radar altimeter should have high weight
    adapter_->setCurrentFlightPhase(FlightPhase::LANDING, true);
    double landing_radar = adapter_->getSensorWeight(SensorType::RADAR_ALTITUDE);

    EXPECT_GT(landing_radar, cruise_radar);
    EXPECT_GT(landing_radar, 0.95);  // Should be very high for landing
}

// Test GPS weight reduction during landing (multipath concerns)
TEST_F(FlightPhaseSensorWeightingAdapterTest, GPSWeightReducedDuringLanding) {
    adapter_->setCurrentFlightPhase(FlightPhase::CRUISE, true);
    double cruise_gps = adapter_->getSensorWeight(SensorType::GPS_POSITION);

    adapter_->setCurrentFlightPhase(FlightPhase::LANDING, true);
    double landing_gps = adapter_->getSensorWeight(SensorType::GPS_POSITION);

    EXPECT_LT(landing_gps, cruise_gps);
}

// Test INS weight increases during high dynamics phases
TEST_F(FlightPhaseSensorWeightingAdapterTest, INSWeightHigherDuringTakeoff) {
    adapter_->setCurrentFlightPhase(FlightPhase::TAXI, true);
    double taxi_ins_attitude = adapter_->getSensorWeight(SensorType::INS_ATTITUDE);

    adapter_->setCurrentFlightPhase(FlightPhase::TAKEOFF_ROLL, true);
    double takeoff_ins_attitude = adapter_->getSensorWeight(SensorType::INS_ATTITUDE);

    EXPECT_GT(takeoff_ins_attitude, taxi_ins_attitude);
}

// Test AoA weight high during approach and landing
TEST_F(FlightPhaseSensorWeightingAdapterTest, AoAWeightHighDuringApproachLanding) {
    adapter_->setCurrentFlightPhase(FlightPhase::APPROACH, true);
    double approach_aoa = adapter_->getSensorWeight(SensorType::AOA_VANE);

    adapter_->setCurrentFlightPhase(FlightPhase::LANDING, true);
    double landing_aoa = adapter_->getSensorWeight(SensorType::AOA_VANE);

    EXPECT_GT(approach_aoa, 0.90);
    EXPECT_GT(landing_aoa, 0.90);
}

// Test smooth transition between phases
TEST_F(FlightPhaseSensorWeightingAdapterTest, SmoothTransitionBetweenPhases) {
    adapter_->setCurrentFlightPhase(FlightPhase::CRUISE, true);
    auto initial_weights = adapter_->getEffectiveWeights();

    // Start smooth transition to approach
    adapter_->setCurrentFlightPhase(FlightPhase::APPROACH, false);

    // Transition should be active
    auto transition_state = adapter_->getTransitionState();
    EXPECT_TRUE(transition_state.transition_active);
    EXPECT_EQ(FlightPhase::CRUISE, transition_state.from_phase);
    EXPECT_EQ(FlightPhase::APPROACH, transition_state.to_phase);

    // Wait for transition to complete
    std::this_thread::sleep_for(std::chrono::milliseconds(3000));

    auto final_weights = adapter_->getEffectiveWeights();
    transition_state = adapter_->getTransitionState();
    EXPECT_FALSE(transition_state.transition_active);
    EXPECT_DOUBLE_EQ(1.0, transition_state.transition_progress);
}

// Test immediate transition bypasses smooth transition
TEST_F(FlightPhaseSensorWeightingAdapterTest, ImmediateTransitionBypassesSmooth) {
    adapter_->setCurrentFlightPhase(FlightPhase::CRUISE, true);
    adapter_->setCurrentFlightPhase(FlightPhase::EMERGENCY, true);  // Immediate

    auto transition_state = adapter_->getTransitionState();
    EXPECT_FALSE(transition_state.transition_active);
    EXPECT_EQ(FlightPhase::EMERGENCY, adapter_->getCurrentPhase());
}

// Test flight dynamics adjustment: GPS degradation
TEST_F(FlightPhaseSensorWeightingAdapterTest, GPSDegradationReducesGPSWeight) {
    adapter_->setCurrentFlightPhase(FlightPhase::CRUISE, true);

    FlightDynamicsState normal_dynamics;
    normal_dynamics.gps_available = true;
    normal_dynamics.gps_dilution_of_precision = 1.0;
    adapter_->updateFlightDynamics(normal_dynamics);
    double normal_gps = adapter_->getSensorWeight(SensorType::GPS_POSITION);

    FlightDynamicsState degraded_dynamics;
    degraded_dynamics.gps_available = true;
    degraded_dynamics.gps_dilution_of_precision = 10.0;  // High DOP = degraded
    adapter_->updateFlightDynamics(degraded_dynamics);
    double degraded_gps = adapter_->getSensorWeight(SensorType::GPS_POSITION);

    EXPECT_LT(degraded_gps, normal_gps);
}

// Test flight dynamics adjustment: GPS unavailable
TEST_F(FlightPhaseSensorWeightingAdapterTest, GPSUnavailableReducesGPSWeight) {
    adapter_->setCurrentFlightPhase(FlightPhase::CRUISE, true);

    FlightDynamicsState gps_available;
    gps_available.gps_available = true;
    adapter_->updateFlightDynamics(gps_available);
    double with_gps = adapter_->getSensorWeight(SensorType::GPS_POSITION);

    FlightDynamicsState gps_unavailable;
    gps_unavailable.gps_available = false;
    adapter_->updateFlightDynamics(gps_unavailable);
    double without_gps = adapter_->getSensorWeight(SensorType::GPS_POSITION);

    EXPECT_LT(without_gps, with_gps);
    EXPECT_GT(without_gps, 0.0);  // Should not be zero
}

// Test flight dynamics adjustment: turbulence
TEST_F(FlightPhaseSensorWeightingAdapterTest, TurbulenceReducesAirDataSensorWeights) {
    adapter_->setCurrentFlightPhase(FlightPhase::CRUISE, true);

    FlightDynamicsState calm;
    calm.turbulence_detected = false;
    adapter_->updateFlightDynamics(calm);
    double calm_pitot = adapter_->getSensorWeight(SensorType::PITOT_AIRSPEED);
    double calm_aoa = adapter_->getSensorWeight(SensorType::AOA_VANE);

    FlightDynamicsState turbulent;
    turbulent.turbulence_detected = true;
    adapter_->updateFlightDynamics(turbulent);
    double turbulent_pitot = adapter_->getSensorWeight(SensorType::PITOT_AIRSPEED);
    double turbulent_aoa = adapter_->getSensorWeight(SensorType::AOA_VANE);

    EXPECT_LT(turbulent_pitot, calm_pitot);
    EXPECT_LT(turbulent_aoa, calm_aoa);
}

// Test flight dynamics adjustment: high alpha regime
TEST_F(FlightPhaseSensorWeightingAdapterTest, HighAlphaIncreasesAoAWeight) {
    adapter_->setCurrentFlightPhase(FlightPhase::APPROACH, true);

    FlightDynamicsState normal;
    normal.high_alpha_regime = false;
    adapter_->updateFlightDynamics(normal);
    double normal_aoa = adapter_->getSensorWeight(SensorType::AOA_VANE);

    FlightDynamicsState high_alpha;
    high_alpha.high_alpha_regime = true;
    adapter_->updateFlightDynamics(high_alpha);
    double high_alpha_aoa = adapter_->getSensorWeight(SensorType::AOA_VANE);

    EXPECT_GT(high_alpha_aoa, normal_aoa);
}

// Test update from sensor data
TEST_F(FlightPhaseSensorWeightingAdapterTest, UpdateFromSensorDataDetectsPhase) {
    SensorData cruise_data = createSensorDataForPhase(FlightPhase::CRUISE);
    adapter_->updateFromSensorData(cruise_data);

    // Allow time for transition
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    EXPECT_EQ(FlightPhase::CRUISE, adapter_->getCurrentPhase());
}

// Test weights as map
TEST_F(FlightPhaseSensorWeightingAdapterTest, GetWeightsAsMapReturnsAllSensors) {
    auto weights_map = adapter_->getWeightsAsMap();

    EXPECT_FALSE(weights_map.empty());
    EXPECT_GT(weights_map.size(), 10);  // Should have all sensor types

    // Check some expected keys exist
    EXPECT_NE(weights_map.find("gps_position"), weights_map.end());
    EXPECT_NE(weights_map.find("pitot_airspeed"), weights_map.end());
    EXPECT_NE(weights_map.find("radar_altitude"), weights_map.end());
    EXPECT_NE(weights_map.find("ins_attitude"), weights_map.end());
}

// Test sensor type string conversion
TEST_F(FlightPhaseSensorWeightingAdapterTest, SensorTypeStringConversion) {
    // Test round trip conversion
    for (size_t i = 0; i < static_cast<size_t>(SensorType::COUNT); ++i) {
        SensorType type = static_cast<SensorType>(i);
        std::string name = FlightPhaseSensorWeightingAdapter::sensorTypeToString(type);
        SensorType converted = FlightPhaseSensorWeightingAdapter::stringToSensorType(name);
        EXPECT_EQ(type, converted) << "Conversion failed for sensor type " << i;
    }
}

// Test performance metrics tracking
TEST_F(FlightPhaseSensorWeightingAdapterTest, PerformanceMetricsTracked) {
    // Perform several weight computations
    for (int i = 0; i < 100; ++i) {
        adapter_->getEffectiveWeights();
    }

    auto metrics = adapter_->getPerformanceMetrics();
    EXPECT_GE(metrics.total_weight_computations, 100);
    EXPECT_GT(metrics.avg_computation_time_us, 0.0);
    EXPECT_GT(metrics.max_computation_time_us, 0.0);
    EXPECT_TRUE(metrics.timing_compliance);  // Should meet 40 Hz requirement
}

// Test certification report generation
TEST_F(FlightPhaseSensorWeightingAdapterTest, CertificationReportGeneration) {
    // Make some changes to generate data
    adapter_->setCurrentFlightPhase(FlightPhase::APPROACH, true);
    adapter_->setCurrentFlightPhase(FlightPhase::LANDING, true);
    adapter_->getEffectiveWeights();

    std::string report = adapter_->generateCertificationReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("DR-SIF-03"), std::string::npos);
    EXPECT_NE(report.find("FR-SIF-05"), std::string::npos);
    EXPECT_NE(report.find("performance_metrics"), std::string::npos);
}

// Test weight change history
TEST_F(FlightPhaseSensorWeightingAdapterTest, WeightChangeHistoryTracked) {
    // Enable certification logging via configuration
    FlightPhaseSensorWeightingAdapter::Configuration config;
    config.enable_certification_logging = true;
    adapter_->setConfiguration(config);

    // Set custom profile to trigger weight changes
    FlightPhaseWeightProfile profile = adapter_->getPhaseWeightProfile(FlightPhase::CRUISE);
    profile.sensor_weights[0].base_weight = 0.5;  // Change GPS position weight
    adapter_->setPhaseWeightProfile(profile);

    auto history = adapter_->getWeightChangeHistory(100);
    EXPECT_GT(history.size(), 0);
}

// Test configuration changes
TEST_F(FlightPhaseSensorWeightingAdapterTest, ConfigurationChangesApplied) {
    FlightPhaseSensorWeightingAdapter::Configuration config;
    config.enable_dynamic_adjustment = false;
    config.min_weight_floor = 0.2;

    adapter_->setConfiguration(config);

    auto retrieved_config = adapter_->getConfiguration();
    EXPECT_FALSE(retrieved_config.enable_dynamic_adjustment);
    EXPECT_DOUBLE_EQ(0.2, retrieved_config.min_weight_floor);
}

// Test weight profile validation
TEST_F(FlightPhaseSensorWeightingAdapterTest, WeightProfileValidation) {
    EXPECT_TRUE(adapter_->validateWeightProfiles());
}

// Test clear history
TEST_F(FlightPhaseSensorWeightingAdapterTest, ClearHistoryWorks) {
    adapter_->setCurrentFlightPhase(FlightPhase::APPROACH, true);
    adapter_->getEffectiveWeights();

    adapter_->clearHistory();

    auto history = adapter_->getWeightChangeHistory();
    EXPECT_TRUE(history.empty());
}

// Test factory function
TEST_F(FlightPhaseSensorWeightingAdapterTest, FactoryFunctionCreatesInitializedAdapter) {
    auto created_adapter = createDefaultWeightingAdapter();
    EXPECT_TRUE(created_adapter->isInitialized());
    EXPECT_EQ(FlightPhase::CRUISE, created_adapter->getCurrentPhase());
}

// Test detectFlightPhaseFromState utility
TEST_F(FlightPhaseSensorWeightingAdapterTest, FlightPhaseDetectionFromState) {
    // Test taxi detection
    AircraftState taxi_state;
    taxi_state.on_ground = true;
    taxi_state.airspeed = 10.0;
    taxi_state.altitude = 50.0;
    EXPECT_EQ(FlightPhase::TAXI, detectFlightPhaseFromState(taxi_state));

    // Test cruise detection
    AircraftState cruise_state;
    cruise_state.on_ground = false;
    cruise_state.airspeed = 450.0;
    cruise_state.altitude = 35000.0;
    cruise_state.vertical_speed = 0.0;
    EXPECT_EQ(FlightPhase::CRUISE, detectFlightPhaseFromState(cruise_state));

    // Test landing detection
    AircraftState landing_state;
    landing_state.on_ground = false;
    landing_state.airspeed = 140.0;
    landing_state.altitude = 200.0;
    landing_state.vertical_speed = -700.0;
    landing_state.gear_down = true;
    EXPECT_EQ(FlightPhase::LANDING, detectFlightPhaseFromState(landing_state));
}

// Test that emergency phase has high weight on critical sensors
TEST_F(FlightPhaseSensorWeightingAdapterTest, EmergencyPhaseHasHighCriticalSensorWeights) {
    adapter_->setCurrentFlightPhase(FlightPhase::EMERGENCY, true);

    double pitot = adapter_->getSensorWeight(SensorType::PITOT_AIRSPEED);
    double altitude = adapter_->getSensorWeight(SensorType::STATIC_ALTITUDE);
    double aoa = adapter_->getSensorWeight(SensorType::AOA_VANE);
    double radar = adapter_->getSensorWeight(SensorType::RADAR_ALTITUDE);

    // Critical sensors should have high weights in emergency
    EXPECT_GT(pitot, 0.90);
    EXPECT_GT(altitude, 0.90);
    EXPECT_GT(aoa, 0.90);
    EXPECT_GT(radar, 0.90);
}

// Test pitot airspeed weight high during V-speed critical phases
TEST_F(FlightPhaseSensorWeightingAdapterTest, PitotWeightHighDuringVSpeedCriticalPhases) {
    // Takeoff: V1, Vr, V2 critical
    adapter_->setCurrentFlightPhase(FlightPhase::TAKEOFF_ROLL, true);
    double takeoff_pitot = adapter_->getSensorWeight(SensorType::PITOT_AIRSPEED);
    EXPECT_GT(takeoff_pitot, 0.95);

    // Approach: Vref critical
    adapter_->setCurrentFlightPhase(FlightPhase::APPROACH, true);
    double approach_pitot = adapter_->getSensorWeight(SensorType::PITOT_AIRSPEED);
    EXPECT_GT(approach_pitot, 0.95);

    // Landing: Vref, Vls critical
    adapter_->setCurrentFlightPhase(FlightPhase::LANDING, true);
    double landing_pitot = adapter_->getSensorWeight(SensorType::PITOT_AIRSPEED);
    EXPECT_GT(landing_pitot, 0.95);
}

// Test timing compliance requirement (must support 40 Hz updates)
TEST_F(FlightPhaseSensorWeightingAdapterTest, MeetsTiming40HzRequirement) {
    // Perform 1000 weight computations and verify timing
    auto start = std::chrono::steady_clock::now();

    for (int i = 0; i < 1000; ++i) {
        adapter_->getEffectiveWeights();
    }

    auto end = std::chrono::steady_clock::now();
    double total_ms = std::chrono::duration<double, std::milli>(end - start).count();
    double avg_ms = total_ms / 1000.0;

    // 40 Hz = 25ms per cycle, weight computation should take less than 1ms
    EXPECT_LT(avg_ms, 1.0) << "Average computation time " << avg_ms << "ms exceeds 1ms budget";

    auto metrics = adapter_->getPerformanceMetrics();
    EXPECT_TRUE(metrics.timing_compliance);
}

} // namespace test
} // namespace ap
