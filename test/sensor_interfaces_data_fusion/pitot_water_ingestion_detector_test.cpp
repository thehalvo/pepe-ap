#include <gtest/gtest.h>
#include "sensors/pitot_water_ingestion_detector.h"
#include <chrono>
#include <thread>

namespace autopilot {
namespace sensors {
namespace test {

class PitotWaterIngestionDetectorTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.moisture_detection_threshold = 0.15f;
        config_.moisture_warning_threshold = 0.35f;
        config_.moisture_critical_threshold = 0.60f;
        config_.moisture_saturation_threshold = 0.85f;
        config_.max_detection_latency = std::chrono::milliseconds(200);
        config_.confirmation_sample_count = 3;
        detector_ = std::make_unique<PitotWaterIngestionDetector>(config_);
    }

    MoistureSensorReading createValidReading(uint8_t id, float moisture_level) {
        MoistureSensorReading reading;
        reading.sensor_id = id;
        reading.sensor_type = MoistureSensorType::CAPACITIVE;
        reading.moisture_level = moisture_level;
        reading.raw_value = moisture_level * 4096.0f;
        reading.temperature_c = 15.0f;
        reading.sensor_valid = true;
        reading.calibration_valid = true;
        reading.timestamp = std::chrono::steady_clock::now();
        reading.signal_to_noise_ratio = 25.0f;
        reading.drift_from_baseline = 0.0f;
        reading.consecutive_valid_samples = 10;
        return reading;
    }

    DrainLineStatus createFunctionalDrain(uint8_t id, float flow_rate) {
        DrainLineStatus drain;
        drain.drain_id = id;
        drain.drain_functional = true;
        drain.flow_detected = flow_rate > 0.0f;
        drain.blockage_detected = false;
        drain.partial_blockage = false;
        drain.flow_rate_ml_per_min = flow_rate;
        drain.accumulated_volume_ml = 0.0f;
        drain.pressure_differential_pa = 50.0f;
        drain.last_flow_time = std::chrono::steady_clock::now();
        drain.time_since_last_flow = std::chrono::milliseconds(0);
        drain.heater_equipped = true;
        drain.heater_active = false;
        drain.heater_power_watts = 0.0f;
        drain.heater_effectiveness = 1.0f;
        return drain;
    }

    DrainLineStatus createBlockedDrain(uint8_t id) {
        DrainLineStatus drain = createFunctionalDrain(id, 0.0f);
        drain.drain_functional = false;
        drain.blockage_detected = true;
        drain.pressure_differential_pa = 800.0f;
        drain.time_since_last_flow = std::chrono::seconds(600);
        return drain;
    }

    AirDataMeasurements createNominalAirData() {
        AirDataMeasurements air_data;
        air_data.indicated_airspeed_kts = 250.0f;
        air_data.calibrated_airspeed_kts = 252.0f;
        air_data.true_airspeed_kts = 280.0f;
        air_data.mach_number = 0.45f;
        air_data.pressure_altitude_ft = 25000.0f;
        air_data.static_air_temperature_c = -30.0f;
        air_data.dynamic_pressure_pa = 12000.0f;
        air_data.static_pressure_pa = 37600.0f;
        air_data.data_valid = true;
        air_data.failure_mode = PitotStaticFailureMode::NONE;
        return air_data;
    }

    std::vector<PitotProbeStatus> createNominalProbeStatus() {
        std::vector<PitotProbeStatus> status(2);
        for (int i = 0; i < 2; i++) {
            status[i].probe_id = i;
            status[i].is_active = (i == 0);
            status[i].is_valid = true;
            status[i].heater_on = true;
            status[i].heater_fault = false;
            status[i].probe_temperature_c = 20.0f;
            status[i].differential_pressure_pa = 12000.0f;
            status[i].static_pressure_pa = 37600.0f;
            status[i].fault_flags = 0;
        }
        return status;
    }

    WaterIngestionDetectorConfig config_;
    std::unique_ptr<PitotWaterIngestionDetector> detector_;
};

TEST_F(PitotWaterIngestionDetectorTest, InitialStateIsDry) {
    auto state = detector_->getAccumulationState();
    EXPECT_EQ(state.phase, MoistureAccumulationState::MoisturePhase::DRY);
    EXPECT_FLOAT_EQ(state.pitot_tube_accumulation, 0.0f);
    EXPECT_FLOAT_EQ(state.static_port_accumulation, 0.0f);
}

TEST_F(PitotWaterIngestionDetectorTest, NoDetectionWithDryConditions) {
    std::vector<MoistureSensorReading> readings = {
        createValidReading(0, 0.0f),
        createValidReading(1, 0.02f)
    };
    std::vector<DrainLineStatus> drains = {createFunctionalDrain(0, 0.5f)};
    auto air_data = createNominalAirData();
    auto probe_status = createNominalProbeStatus();

    auto result = detector_->detect(readings, drains, air_data, probe_status, 15.0f, 5.0f);

    EXPECT_FALSE(result.water_ingestion_detected);
    EXPECT_EQ(result.severity, WaterIngestionDetectionResult::Severity::NONE);
    EXPECT_LT(result.confidence_score, 0.3f);
}

TEST_F(PitotWaterIngestionDetectorTest, DetectsModerateWaterIngestion) {
    std::vector<MoistureSensorReading> readings = {
        createValidReading(0, 0.45f),
        createValidReading(1, 0.42f)
    };
    std::vector<DrainLineStatus> drains = {createFunctionalDrain(0, 0.05f)};
    auto air_data = createNominalAirData();
    auto probe_status = createNominalProbeStatus();

    WaterIngestionDetectionResult result;
    for (int i = 0; i < 5; i++) {
        result = detector_->detect(readings, drains, air_data, probe_status, 0.0f, -2.0f);
    }

    EXPECT_TRUE(result.water_ingestion_detected);
    EXPECT_GE(result.severity, WaterIngestionDetectionResult::Severity::MODERATE);
    EXPECT_TRUE(result.sources.moisture_sensor_triggered);
}

TEST_F(PitotWaterIngestionDetectorTest, DetectsCriticalWaterIngestion) {
    std::vector<MoistureSensorReading> readings = {
        createValidReading(0, 0.90f),
        createValidReading(1, 0.88f)
    };
    std::vector<DrainLineStatus> drains = {createBlockedDrain(0)};
    auto air_data = createNominalAirData();
    auto probe_status = createNominalProbeStatus();

    WaterIngestionDetectionResult result;
    for (int i = 0; i < 5; i++) {
        result = detector_->detect(readings, drains, air_data, probe_status, -5.0f, -8.0f);
    }

    EXPECT_TRUE(result.water_ingestion_detected);
    EXPECT_EQ(result.severity, WaterIngestionDetectionResult::Severity::CRITICAL);
    EXPECT_TRUE(result.drain_system_affected);
    EXPECT_GT(result.confidence_score, 0.7f);
}

TEST_F(PitotWaterIngestionDetectorTest, DetectsDrainBlockage) {
    DrainLineStatus blocked_drain = createBlockedDrain(0);

    EXPECT_TRUE(detector_->detectDrainBlockage(blocked_drain));

    DrainLineStatus functional_drain = createFunctionalDrain(0, 1.0f);
    EXPECT_FALSE(detector_->detectDrainBlockage(functional_drain));
}

TEST_F(PitotWaterIngestionDetectorTest, DetectsHighPressureDifferentialBlockage) {
    DrainLineStatus drain = createFunctionalDrain(0, 0.5f);
    drain.pressure_differential_pa = 600.0f;

    EXPECT_TRUE(detector_->detectDrainBlockage(drain));
}

TEST_F(PitotWaterIngestionDetectorTest, ChecksDrainLineHealth) {
    std::vector<DrainLineStatus> healthy_drains = {
        createFunctionalDrain(0, 0.5f),
        createFunctionalDrain(1, 0.6f)
    };
    EXPECT_TRUE(detector_->checkDrainLineHealth(healthy_drains));

    std::vector<DrainLineStatus> unhealthy_drains = {
        createFunctionalDrain(0, 0.5f),
        createBlockedDrain(1)
    };
    EXPECT_FALSE(detector_->checkDrainLineHealth(unhealthy_drains));

    std::vector<DrainLineStatus> empty_drains;
    EXPECT_FALSE(detector_->checkDrainLineHealth(empty_drains));
}

TEST_F(PitotWaterIngestionDetectorTest, CalculatesCondensationRisk) {
    float risk_high = detector_->calculateCondensationRisk(5.0f, 4.0f, std::nullopt);
    EXPECT_GT(risk_high, 0.7f);

    float risk_low = detector_->calculateCondensationRisk(25.0f, 5.0f, std::nullopt);
    EXPECT_LT(risk_low, 0.2f);

    float risk_at_dew_point = detector_->calculateCondensationRisk(10.0f, 10.0f, std::nullopt);
    EXPECT_FLOAT_EQ(risk_at_dew_point, 1.0f);

    float risk_icing = detector_->calculateCondensationRisk(0.0f, -2.0f, std::nullopt);
    EXPECT_GT(risk_icing, 0.5f);
}

TEST_F(PitotWaterIngestionDetectorTest, RecommendsHeaterActivation) {
    EXPECT_TRUE(detector_->shouldActivateHeater(-5.0f, 0.1f, false));
    EXPECT_TRUE(detector_->shouldActivateHeater(15.0f, 0.5f, false));
    EXPECT_TRUE(detector_->shouldActivateHeater(5.0f, 0.1f, true));
    EXPECT_FALSE(detector_->shouldActivateHeater(25.0f, 0.05f, false));
}

TEST_F(PitotWaterIngestionDetectorTest, TracksAccumulationOverTime) {
    std::vector<MoistureSensorReading> readings = {
        createValidReading(0, 0.30f),
        createValidReading(1, 0.28f)
    };
    std::vector<DrainLineStatus> drains = {createFunctionalDrain(0, 0.1f)};

    for (int i = 0; i < 10; i++) {
        detector_->updateAccumulationModel(readings, drains, 0.1);
    }

    auto state = detector_->getAccumulationState();
    EXPECT_GT(state.pitot_tube_accumulation, 0.0f);
    EXPECT_GT(state.time_weighted_accumulation, 0.0f);
}

TEST_F(PitotWaterIngestionDetectorTest, PhaseTransitionsCorrectly) {
    std::vector<DrainLineStatus> drains = {createFunctionalDrain(0, 0.1f)};

    std::vector<MoistureSensorReading> light_moisture = {createValidReading(0, 0.20f)};
    detector_->updateAccumulationModel(light_moisture, drains, 0.1);

    std::vector<MoistureSensorReading> moderate_moisture = {createValidReading(0, 0.50f)};
    for (int i = 0; i < 20; i++) {
        detector_->updateAccumulationModel(moderate_moisture, drains, 0.1);
    }

    auto state = detector_->getAccumulationState();
    EXPECT_GE(state.phase_transitions_count, 1u);
}

TEST_F(PitotWaterIngestionDetectorTest, ResetClearsState) {
    std::vector<MoistureSensorReading> readings = {createValidReading(0, 0.50f)};
    std::vector<DrainLineStatus> drains = {createFunctionalDrain(0, 0.1f)};
    auto air_data = createNominalAirData();
    auto probe_status = createNominalProbeStatus();

    for (int i = 0; i < 10; i++) {
        detector_->detect(readings, drains, air_data, probe_status, 5.0f, 3.0f);
        detector_->updateAccumulationModel(readings, drains, 0.1);
    }

    detector_->reset();

    auto state = detector_->getAccumulationState();
    EXPECT_EQ(state.phase, MoistureAccumulationState::MoisturePhase::DRY);
    EXPECT_FLOAT_EQ(state.pitot_tube_accumulation, 0.0f);
    EXPECT_TRUE(detector_->getDetectionHistory().empty());
}

TEST_F(PitotWaterIngestionDetectorTest, BuiltInTestPasses) {
    EXPECT_TRUE(detector_->performBuiltInTest());

    auto metrics = detector_->getComplianceMetrics();
    EXPECT_TRUE(metrics.last_bit_passed);
}

TEST_F(PitotWaterIngestionDetectorTest, MeetsTimingRequirements) {
    std::vector<MoistureSensorReading> readings = {
        createValidReading(0, 0.50f),
        createValidReading(1, 0.48f)
    };
    std::vector<DrainLineStatus> drains = {createFunctionalDrain(0, 0.2f)};
    auto air_data = createNominalAirData();
    auto probe_status = createNominalProbeStatus();

    for (int i = 0; i < 10; i++) {
        auto result = detector_->detect(readings, drains, air_data, probe_status, 0.0f, -2.0f);
        EXPECT_LT(result.detection_latency_ms, 200.0f);
    }

    auto metrics = detector_->getComplianceMetrics();
    EXPECT_TRUE(metrics.meets_timing_requirements);
    EXPECT_LT(metrics.max_detection_latency_ms, 200.0f);
}

TEST_F(PitotWaterIngestionDetectorTest, RejectsInvalidSensorReadings) {
    MoistureSensorReading invalid_sensor = createValidReading(0, 0.50f);
    invalid_sensor.sensor_valid = false;

    MoistureSensorReading low_snr = createValidReading(1, 0.50f);
    low_snr.signal_to_noise_ratio = 5.0f;

    MoistureSensorReading invalid_cal = createValidReading(2, 0.50f);
    invalid_cal.calibration_valid = false;

    MoistureSensorReading valid = createValidReading(3, 0.05f);

    std::vector<MoistureSensorReading> readings = {invalid_sensor, low_snr, invalid_cal, valid};
    std::vector<DrainLineStatus> drains = {createFunctionalDrain(0, 0.5f)};
    auto air_data = createNominalAirData();
    auto probe_status = createNominalProbeStatus();

    auto result = detector_->detect(readings, drains, air_data, probe_status, 15.0f, 5.0f);

    EXPECT_FALSE(result.water_ingestion_detected);
}

TEST_F(PitotWaterIngestionDetectorTest, DetectsCrossProbeDisagreement) {
    std::vector<MoistureSensorReading> disagreeing_readings = {
        createValidReading(0, 0.10f),
        createValidReading(1, 0.50f)
    };
    std::vector<DrainLineStatus> drains = {createFunctionalDrain(0, 0.3f)};
    auto air_data = createNominalAirData();
    auto probe_status = createNominalProbeStatus();

    WaterIngestionDetectionResult result;
    for (int i = 0; i < 5; i++) {
        result = detector_->detect(disagreeing_readings, drains, air_data, probe_status, 5.0f, 3.0f);
    }

    EXPECT_TRUE(result.sources.cross_probe_disagreement);
}

TEST_F(PitotWaterIngestionDetectorTest, GeneratesRecommendedActions) {
    std::vector<MoistureSensorReading> readings = {createValidReading(0, 0.90f)};
    std::vector<DrainLineStatus> drains = {createBlockedDrain(0)};
    auto air_data = createNominalAirData();
    auto probe_status = createNominalProbeStatus();

    WaterIngestionDetectionResult result;
    for (int i = 0; i < 5; i++) {
        result = detector_->detect(readings, drains, air_data, probe_status, -5.0f, -8.0f);
    }

    EXPECT_FALSE(result.recommended_actions.empty());
    EXPECT_GE(result.recommended_actions.size(), 3u);
}

TEST_F(PitotWaterIngestionDetectorTest, GeneratesDiagnosticEvidence) {
    std::vector<MoistureSensorReading> readings = {createValidReading(0, 0.70f)};
    std::vector<DrainLineStatus> drains = {createFunctionalDrain(0, 0.2f)};
    auto air_data = createNominalAirData();
    auto probe_status = createNominalProbeStatus();

    WaterIngestionDetectionResult result;
    for (int i = 0; i < 5; i++) {
        result = detector_->detect(readings, drains, air_data, probe_status, 0.0f, -2.0f);
    }

    EXPECT_FALSE(result.diagnostic_evidence.empty());
    EXPECT_NE(result.diagnostic_evidence.find("Water Ingestion Detection Evidence"), std::string::npos);
}

TEST_F(PitotWaterIngestionDetectorTest, ConfigurationUpdate) {
    WaterIngestionDetectorConfig new_config;
    new_config.moisture_detection_threshold = 0.20f;
    new_config.moisture_warning_threshold = 0.40f;

    detector_->updateConfig(new_config);

    auto config = detector_->getConfig();
    EXPECT_FLOAT_EQ(config.moisture_detection_threshold, 0.20f);
    EXPECT_FLOAT_EQ(config.moisture_warning_threshold, 0.40f);
}

class IntegratedWaterIngestionSystemTest : public ::testing::Test {
protected:
    void SetUp() override {
        system_ = std::make_unique<IntegratedWaterIngestionSystem>();
    }

    std::unique_ptr<IntegratedWaterIngestionSystem> system_;
};

TEST_F(IntegratedWaterIngestionSystemTest, InitializesWithoutSensors) {
    EXPECT_TRUE(system_->initialize());
}

TEST_F(IntegratedWaterIngestionSystemTest, AddsCapacitiveSensor) {
    auto sensor = std::make_unique<CapacitiveMoistureSensor>(0);
    system_->addMoistureSensor(std::move(sensor));
    EXPECT_TRUE(system_->initialize());
}

TEST_F(IntegratedWaterIngestionSystemTest, ReturnsCorrectFailureMode) {
    WaterIngestionDetectionResult result;
    result.water_ingestion_detected = true;
    result.severity = WaterIngestionDetectionResult::Severity::SEVERE;
    result.drain_system_affected = false;

    auto mode = system_->getRecommendedFailureMode(result);
    EXPECT_EQ(mode, PitotStaticFailureMode::WATER_INGESTION);

    result.water_ingestion_detected = false;
    result.drain_system_affected = true;
    mode = system_->getRecommendedFailureMode(result);
    EXPECT_EQ(mode, PitotStaticFailureMode::DRAIN_HOLE_BLOCKAGE);

    result.water_ingestion_detected = false;
    result.drain_system_affected = false;
    mode = system_->getRecommendedFailureMode(result);
    EXPECT_EQ(mode, PitotStaticFailureMode::NONE);
}

TEST_F(IntegratedWaterIngestionSystemTest, SystemBITPassesWithoutSensors) {
    system_->initialize();
    EXPECT_TRUE(system_->performSystemBIT());
}

class CapacitiveMoistureSensorTest : public ::testing::Test {
protected:
    void SetUp() override {
        sensor_ = std::make_unique<CapacitiveMoistureSensor>(1);
    }

    std::unique_ptr<CapacitiveMoistureSensor> sensor_;
};

TEST_F(CapacitiveMoistureSensorTest, InitializesSuccessfully) {
    EXPECT_TRUE(sensor_->initialize());
}

TEST_F(CapacitiveMoistureSensorTest, ReturnsValidReading) {
    sensor_->initialize();
    auto reading = sensor_->read();

    EXPECT_EQ(reading.sensor_id, 1);
    EXPECT_EQ(reading.sensor_type, MoistureSensorType::CAPACITIVE);
    EXPECT_TRUE(reading.sensor_valid);
    EXPECT_GE(reading.moisture_level, 0.0f);
    EXPECT_LE(reading.moisture_level, 1.0f);
}

TEST_F(CapacitiveMoistureSensorTest, CalibratesSuccessfully) {
    sensor_->initialize();
    EXPECT_TRUE(sensor_->calibrate(0.1f, 0.9f));
    EXPECT_FALSE(sensor_->calibrate(0.9f, 0.1f));
}

TEST_F(CapacitiveMoistureSensorTest, SelfTestPasses) {
    sensor_->initialize();
    EXPECT_TRUE(sensor_->selfTest());
}

TEST_F(CapacitiveMoistureSensorTest, ReportsSensorType) {
    EXPECT_EQ(sensor_->getSensorType(), MoistureSensorType::CAPACITIVE);
    EXPECT_EQ(sensor_->getSensorId(), 1);
}

} // namespace test
} // namespace sensors
} // namespace autopilot

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
