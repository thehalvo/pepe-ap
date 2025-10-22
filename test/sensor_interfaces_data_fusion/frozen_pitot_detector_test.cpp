#include <gtest/gtest.h>
#include "../../include/sensors/frozen_pitot_detector.h"
#include "../../include/sensors/frozen_pitot_physics_validator.h"
#include "../../include/sensor_spurious_frozen_pitot_extension.h"
#include "../../include/frozen_pitot_cross_sensor_validator.h"
#include <thread>
#include <random>

namespace autopilot {
namespace sensors {
namespace test {

class FrozenPitotDetectorTest : public ::testing::Test {
protected:
    void SetUp() override {
        detector_ = std::make_unique<FrozenPitotDetector>();
        physicsValidator_ = std::make_unique<FrozenPitotPhysicsValidator>();
        systemDetector_ = std::make_unique<SystemFrozenPitotDetector>();
    }

    // Helper to create test air data
    AirDataMeasurements createAirData(float ias, float altitude, float vs, float temp) {
        AirDataMeasurements data;
        data.indicated_airspeed_kts = ias;
        data.calibrated_airspeed_kts = ias + 2; // Small correction
        data.pressure_altitude_ft = altitude;
        data.filtered_vs_ft_min = vs;
        data.static_air_temperature_c = temp;

        // Calculate TAS (simplified)
        float density_ratio = std::pow(1.0f - 0.0065f * altitude * 0.3048f / 288.15f, 4.256f);
        data.true_airspeed_kts = ias / std::sqrt(density_ratio);

        // Pressures
        data.static_pressure_pa = 101325.0f * std::pow(1.0f - 0.0065f * altitude * 0.3048f / 288.15f, 5.256f);
        data.dynamic_pressure_pa = 0.5f * 1.225f * density_ratio * std::pow(ias * 0.514444f, 2);
        data.impact_pressure_pa = data.static_pressure_pa + data.dynamic_pressure_pa;

        // Mach number
        float temp_k = temp + 273.15f;
        float speed_of_sound = std::sqrt(1.4f * 287.05f * temp_k);
        data.mach_number = data.true_airspeed_kts * 0.514444f / speed_of_sound;

        data.data_valid = true;
        data.num_valid_probes = 3;
        data.failure_mode = PitotStaticFailureMode::NONE;

        return data;
    }

    // Helper to create test aircraft state
    AircraftState createAircraftState(float altitude, float vs, float pitch, float bank) {
        AircraftState state;
        state.timestamp = std::chrono::steady_clock::now();
        state.altitude_ft = altitude;
        state.vertical_speed_ft_min = vs;
        state.pitch_angle_deg = pitch;
        state.roll_angle_deg = bank;
        state.heading_deg = 90.0f;
        state.ground_speed_kts = 200.0f;
        state.track_deg = 90.0f;
        state.angle_of_attack_deg = 3.0f;
        state.sideslip_deg = 0.0f;
        state.load_factor_g = 1.0f;
        state.has_ins_data = true;
        state.has_gps_data = true;
        state.has_aoa_data = true;
        state.velocity_n_ms = 100.0f;
        state.velocity_e_ms = 0.0f;
        state.velocity_d_ms = -vs * 0.00508f;
        state.weight_kg = 70000.0f;
        return state;
    }

    // Helper to create probe status
    std::vector<PitotProbeStatus> createProbeStatus(size_t count, float temp) {
        std::vector<PitotProbeStatus> status(count);
        for (size_t i = 0; i < count; ++i) {
            status[i].probe_id = i;
            status[i].is_active = (i == 0);
            status[i].is_valid = true;
            status[i].heater_on = true;
            status[i].heater_fault = false;
            status[i].probe_temperature_c = temp + 20.0f; // Probe warmer than ambient
            status[i].heater_current_a = 2.5f;
            status[i].last_valid_time = std::chrono::steady_clock::now();
        }
        return status;
    }

    std::unique_ptr<FrozenPitotDetector> detector_;
    std::unique_ptr<FrozenPitotPhysicsValidator> physicsValidator_;
    std::unique_ptr<SystemFrozenPitotDetector> systemDetector_;
};

// Test 1: Normal flight - no frozen pitot
TEST_F(FrozenPitotDetectorTest, NormalFlightNoFrozenPitot) {
    // Simulate normal climb
    float altitude = 10000.0f;
    float vs = 500.0f; // Climbing at 500 fpm

    for (int i = 0; i < 20; ++i) {
        float ias = 250.0f - altitude / 1000.0f * 2.0f; // IAS decreases with altitude (normal)
        auto airData = createAirData(ias, altitude, vs, 0.0f);
        auto state = createAircraftState(altitude, vs, 5.0f, 0.0f);
        auto probeStatus = createProbeStatus(3, 0.0f);

        auto result = detector_->detect(airData, state, probeStatus);

        EXPECT_EQ(result.status, FrozenPitotDetector::DetectionStatus::NORMAL);
        EXPECT_FALSE(result.indicators.inverse_ias_altitude_correlation);
        EXPECT_LT(result.indicators.confidence_score, 0.5f);

        altitude += 50.0f; // Climb 50 feet per iteration
        std::this_thread::sleep_for(std::chrono::milliseconds(20)); // 50Hz update
    }
}

// Test 2: Classic frozen pitot signature - IAS increases with altitude
TEST_F(FrozenPitotDetectorTest, FrozenPitotClassicSignature) {
    // Simulate frozen pitot during climb
    float altitude = 10000.0f;
    float vs = 500.0f;
    float baseIAS = 200.0f;

    std::chrono::steady_clock::time_point startTime;
    bool detectionStarted = false;

    for (int i = 0; i < 30; ++i) {
        // Frozen pitot: IAS incorrectly increases with altitude
        float ias = baseIAS + (altitude - 10000.0f) / 100.0f; // Wrong behavior
        auto airData = createAirData(ias, altitude, vs, -5.0f); // Cold temp
        auto state = createAircraftState(altitude, vs, 5.0f, 0.0f);
        auto probeStatus = createProbeStatus(3, -5.0f);

        auto result = detector_->detect(airData, state, probeStatus);

        if (result.status == FrozenPitotDetector::DetectionStatus::SUSPECTED && !detectionStarted) {
            startTime = std::chrono::steady_clock::now();
            detectionStarted = true;
        }

        if (result.status == FrozenPitotDetector::DetectionStatus::CONFIRMED) {
            // Check detection time
            EXPECT_LE(result.time_to_detect_ms, 200.0f); // Must detect within 200ms
            EXPECT_TRUE(result.indicators.inverse_ias_altitude_correlation);
            EXPECT_GT(result.indicators.confidence_score, 0.7f);
            break;
        }

        altitude += 50.0f;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // Should have detected frozen pitot
    EXPECT_TRUE(detectionStarted);
}

// Test 3: Physics validation catches frozen pitot
TEST_F(FrozenPitotDetectorTest, PhysicsValidationDetection) {
    // Create physically impossible conditions
    auto airData = createAirData(350.0f, 35000.0f, 0.0f, -50.0f); // Too fast for altitude
    auto state = createAircraftState(35000.0f, 0.0f, 2.0f, 0.0f);

    auto physicsResult = physicsValidator_->validate(state, airData);
    EXPECT_FALSE(physicsResult.passed);

    float anomalyScore = 0.0f;
    bool frozenDetected = physicsValidator_->checkFrozenPitotSignature(state, airData, anomalyScore);
    EXPECT_TRUE(frozenDetected);
    EXPECT_GT(anomalyScore, 0.5f);
}

// Test 4: Cross-sensor validation detects frozen pitot
TEST_F(FrozenPitotDetectorTest, CrossSensorValidation) {
    FrozenPitotCrossSensorValidator crossValidator;

    auto airData = createAirData(250.0f, 20000.0f, 500.0f, -20.0f);
    auto state = createAircraftState(20000.0f, 500.0f, 5.0f, 0.0f);

    // Create GPS data with ground speed mismatch
    GPSData gpsData;
    gpsData.ground_speed_kts = 150.0f; // Much lower than IAS at altitude
    gpsData.track_deg = 90.0f;
    gpsData.altitude_ft = 20000.0f;
    gpsData.vertical_speed_ft_min = 500.0f;
    gpsData.valid = true;

    // Create engine data
    EngineData engineData;
    engineData.n1_percent = 85.0f;
    engineData.n2_percent = 92.0f;
    engineData.fuel_flow_pph = 5000.0f;

    // Run validation multiple times to build history
    FrozenPitotCrossSensorValidator::FrozenPitotValidationResult crossResult;
    for (int i = 0; i < 15; ++i) {
        crossResult = crossValidator.validateForFrozenPitot(airData, state, gpsData, engineData);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    EXPECT_GT(crossResult.confidence, 0.5f);
    EXPECT_FALSE(crossResult.failedChecks.empty());
}

// Test 5: 200ms timing requirement verification
TEST_F(FrozenPitotDetectorTest, TimingRequirement200ms) {
    EnhancedSpuriousDataDetector enhancedDetector({});

    // Create frozen pitot conditions
    float altitude = 15000.0f;
    auto timestamp = std::chrono::steady_clock::now();

    // Measure detection time
    auto startTime = std::chrono::steady_clock::now();
    std::optional<SpuriousDataEvent> detectionEvent;

    while (std::chrono::steady_clock::now() - startTime < std::chrono::milliseconds(300)) {
        float ias = 220.0f + (altitude - 15000.0f) / 100.0f; // Frozen pitot behavior
        auto airData = createAirData(ias, altitude, 1000.0f, -10.0f);
        auto state = createAircraftState(altitude, 1000.0f, 5.0f, 0.0f);

        detectionEvent = enhancedDetector.process_air_data(airData, state, timestamp);

        if (detectionEvent && detectionEvent->type == SpuriousDataType::FREEZE) {
            break;
        }

        altitude += 20.0f;
        timestamp += std::chrono::milliseconds(20);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    ASSERT_TRUE(detectionEvent.has_value());
    EXPECT_EQ(detectionEvent->type, SpuriousDataType::FREEZE);
    EXPECT_LE(detectionEvent->detection_latency_us.count(), 200000); // 200ms in microseconds
}

// Test 6: Multiple probe frozen pitot detection
TEST_F(FrozenPitotDetectorTest, MultipleProbeDetection) {
    std::vector<AirDataMeasurements> probeMeasurements;

    // Probe 1: Frozen
    auto probe1 = createAirData(250.0f, 20000.0f, 0.0f, -20.0f);
    probe1.active_pitot_probe = 0;

    // Probe 2: Also frozen but different reading
    auto probe2 = createAirData(240.0f, 20000.0f, 0.0f, -20.0f);
    probe2.active_pitot_probe = 1;

    // Probe 3: Normal
    auto probe3 = createAirData(180.0f, 20000.0f, 0.0f, -20.0f);
    probe3.active_pitot_probe = 2;

    probeMeasurements = {probe1, probe2, probe3};

    auto state = createAircraftState(20000.0f, 0.0f, 2.0f, 0.0f);
    auto probeStatus = createProbeStatus(3, -20.0f);

    // Build history
    for (int i = 0; i < 10; ++i) {
        systemDetector_->detectSystemWide(probeMeasurements, state, probeStatus);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    auto result = systemDetector_->detectSystemWide(probeMeasurements, state, probeStatus);

    EXPECT_GE(result.num_affected_probes, 1);
    EXPECT_FALSE(result.probe_results.empty());
}

// Test 7: Trend analysis detection
TEST_F(FrozenPitotDetectorTest, TrendAnalysisDetection) {
    FrozenPitotTrendAnalyzer trendAnalyzer;

    std::vector<AircraftState> stateHistory;
    std::vector<AirDataMeasurements> airDataHistory;

    // Generate climbing flight with frozen pitot trend
    float altitude = 10000.0f;
    for (int i = 0; i < 30; ++i) {
        float ias = 200.0f + i * 2.0f; // IAS increasing (wrong for climb)
        auto airData = createAirData(ias, altitude, 500.0f, -5.0f);
        auto state = createAircraftState(altitude, 500.0f, 5.0f, 0.0f);

        airDataHistory.push_back(airData);
        stateHistory.push_back(state);

        altitude += 100.0f;
    }

    auto trendResult = trendAnalyzer.analyzeTrends(stateHistory, airDataHistory);

    EXPECT_TRUE(trendResult.frozen_pitot_trend_detected);
    EXPECT_GT(trendResult.ias_altitude_gradient, 0.0f); // Positive gradient = frozen
    EXPECT_GT(trendResult.trend_confidence, 0.7f);
}

// Test 8: Edge case - rapid altitude change
TEST_F(FrozenPitotDetectorTest, RapidAltitudeChange) {
    float altitude = 15000.0f;

    for (int i = 0; i < 20; ++i) {
        float vs = 3000.0f; // Rapid climb
        float ias = 200.0f + (altitude - 15000.0f) / 50.0f; // Frozen behavior

        auto airData = createAirData(ias, altitude, vs, -10.0f);
        auto state = createAircraftState(altitude, vs, 15.0f, 0.0f);
        auto probeStatus = createProbeStatus(3, -10.0f);

        auto result = detector_->detect(airData, state, probeStatus);

        if (result.status == FrozenPitotDetector::DetectionStatus::CONFIRMED) {
            EXPECT_LE(result.time_to_detect_ms, 200.0f);
            EXPECT_TRUE(result.indicators.inverse_ias_altitude_correlation);
            break;
        }

        altitude += 100.0f;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

// Test 9: False positive prevention - turbulence
TEST_F(FrozenPitotDetectorTest, TurbulenceFalsePositivePrevention) {
    std::random_device rd;
    std::mt19937 gen(rd());
    std::normal_distribution<> turbulence(0.0, 5.0); // ±5 knot turbulence

    float altitude = 20000.0f;

    for (int i = 0; i < 30; ++i) {
        float baseIAS = 200.0f - altitude / 1000.0f * 2.0f; // Normal behavior
        float ias = baseIAS + turbulence(gen); // Add turbulence

        auto airData = createAirData(ias, altitude, 0.0f, -20.0f);
        auto state = createAircraftState(altitude, 0.0f, 2.0f, 0.0f);
        auto probeStatus = createProbeStatus(3, -20.0f);

        auto result = detector_->detect(airData, state, probeStatus);

        // Should not detect frozen pitot in turbulence
        EXPECT_NE(result.status, FrozenPitotDetector::DetectionStatus::CONFIRMED);

        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

// Test 10: Recovery detection - pitot unfreezes
TEST_F(FrozenPitotDetectorTest, RecoveryDetection) {
    float altitude = 15000.0f;

    // First, create frozen condition
    for (int i = 0; i < 15; ++i) {
        float ias = 200.0f + i * 2.0f; // Frozen behavior
        auto airData = createAirData(ias, altitude, 500.0f, -10.0f);
        auto state = createAircraftState(altitude, 500.0f, 5.0f, 0.0f);
        auto probeStatus = createProbeStatus(3, -10.0f);

        detector_->detect(airData, state, probeStatus);
        altitude += 50.0f;
    }

    // Now simulate recovery - normal behavior
    for (int i = 0; i < 20; ++i) {
        float ias = 220.0f - altitude / 1000.0f * 2.0f; // Normal behavior
        auto airData = createAirData(ias, altitude, 500.0f, 5.0f); // Warmer temp
        auto state = createAircraftState(altitude, 500.0f, 5.0f, 0.0f);
        auto probeStatus = createProbeStatus(3, 5.0f);

        auto result = detector_->detect(airData, state, probeStatus);

        // Should eventually return to normal
        if (i > 10) {
            EXPECT_NE(result.status, FrozenPitotDetector::DetectionStatus::CRITICAL);
        }

        altitude += 50.0f;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

} // namespace test
} // namespace sensors
} // namespace autopilot