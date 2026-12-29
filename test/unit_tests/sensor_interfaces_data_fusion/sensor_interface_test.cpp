#include "sensor_interface.h"
#include "sensor_fallback_manager.h"
#include "sensor_timing_validation.h"
#include "sensor_voting_algorithms.h"
#include "data_fusion.h"
#include "sensor_fusion_metadata.h"
#include "fault_detector.h"
#include "fep_redundant_monitoring_channels.h"
#include "cross_sensor_reasonableness_validator.h"
#include "sensor_sample_validation.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>
#include <algorithm>
#include <array>
#include <numeric>
#include <optional>
#include <limits>

namespace ap {
namespace test {

TEST(SensorSampleValidation, AppliesOneBoundedFreshnessRule) {
    const TimePoint now = TimePoint(std::chrono::seconds(12));
    const auto maximum_age = std::chrono::milliseconds(200);
    EXPECT_FALSE(isSensorSampleFresh(TimePoint{}, now, maximum_age));
    EXPECT_TRUE(isSensorSampleFresh(now - maximum_age, now, maximum_age));
    EXPECT_FALSE(isSensorSampleFresh(now - maximum_age - std::chrono::milliseconds(1),
                                     now, maximum_age));
    EXPECT_FALSE(isSensorSampleFresh(now + std::chrono::milliseconds(1),
                                     now, maximum_age));
}

TEST(SensorValidationDecision, SharesRangeAndRateAcceptanceByField) {
    SensorReasonablenessBounds bounds;
    SensorReasonablenessBounds::ParameterBounds airspeed_bounds;
    airspeed_bounds.min_value = 40.0;
    airspeed_bounds.max_value = 500.0;
    airspeed_bounds.max_rate_of_change = 100.0;
    airspeed_bounds.rate_limiting_enabled = true;
    airspeed_bounds.units = "knots";
    bounds.setParameterBounds("airspeed", airspeed_bounds);

    SensorData previous;
    previous.airspeed_valid = true;
    previous.altitude_valid = true;
    previous.airspeed_knots = previous.state.airspeed = 250.0;
    previous.altitude_ft = previous.state.altitude = 10000.0;
    SensorData candidate = previous;
    candidate.airspeed_knots = candidate.state.airspeed = 260.0;

    const auto rate_decision = bounds.evaluateSensorData(
        candidate, previous, 0.05, candidate);
    EXPECT_FALSE(rate_decision.accepted);
    EXPECT_FALSE(rate_decision.fieldAccepted("airspeed"));

    candidate.airspeed_knots = candidate.state.airspeed = 550.0;
    const auto range_decision = bounds.evaluateSensorData(
        candidate, previous, 1.0, candidate);
    EXPECT_FALSE(range_decision.accepted);
    EXPECT_FALSE(range_decision.fieldAccepted("airspeed"));
}

TEST(SensorValidationDecision, ChecksTurnRateAcrossNorthInBothDirections) {
    SensorReasonablenessBounds bounds;
    const auto right = bounds.checkReasonableness("heading", 0.25, 359.75, 0.02);
    EXPECT_TRUE(right.overall_reasonable);
    EXPECT_DOUBLE_EQ(right.actual_rate, 25.0);
    const auto left = bounds.checkReasonableness("heading", 359.75, 0.25, 0.02);
    EXPECT_TRUE(left.overall_reasonable);
    EXPECT_DOUBLE_EQ(left.actual_rate, -25.0);
    EXPECT_FALSE(bounds.checkReasonableness("heading", 0.5, 359.75, 0.02).rate_in_bounds);
}

TEST(SensorSourceCoverage, ChecksAoAAndInertialFieldsThroughSharedPolicy) {
    SensorData data;
    data.timestamp = std::chrono::steady_clock::now();
    data.airspeed_valid = true;
    data.altitude_valid = true;
    data.attitude_valid = true;
    data.aoa_valid = true;
    data.rates_valid = true;
    data.gps_valid = true;
    data.state.airspeed = data.airspeed_knots = 200.0;
    data.state.altitude = data.altitude_ft = 10000.0;
    data.attitude = data.state.attitude = Attitude{2.0, 1.0, 45.0};
    data.aoa_deg = data.state.angle_of_attack = 3.0;
    data.state.nx = 0.0;
    data.state.ny = 0.0;
    data.state.nz = 1.0;
    data.gps_latitude_deg = 41.0;
    data.gps_longitude_deg = -87.0;

    EXPECT_TRUE(SensorInterface::sourceSampleCoversType(
        data, SensorInterface::SensorSourceType::AIR_DATA));
    EXPECT_TRUE(SensorInterface::sourceSampleCoversType(
        data, SensorInterface::SensorSourceType::INERTIAL));
    EXPECT_TRUE(SensorInterface::sourceSampleCoversType(
        data, SensorInterface::SensorSourceType::ANGLE_OF_ATTACK));
    EXPECT_TRUE(SensorInterface::sourceSampleCoversType(
        data, SensorInterface::SensorSourceType::POSITION));

    data.aoa_deg = data.state.angle_of_attack = 31.0;
    EXPECT_FALSE(SensorInterface::sourceSampleCoversType(
        data, SensorInterface::SensorSourceType::ANGLE_OF_ATTACK));
    data.aoa_deg = data.state.angle_of_attack = 3.0;
    data.state.pitch_rate = 51.0;
    EXPECT_FALSE(SensorInterface::sourceSampleCoversType(
        data, SensorInterface::SensorSourceType::INERTIAL));
}

TEST(CrossSensorCandidateValidation, UsesMeasuredOperandsAndKeepsTurnAdvisory) {
    autopilot::CrossSensorReasonablenessValidator validator;
    SensorData candidate;
    candidate.timestamp = std::chrono::steady_clock::now();
    candidate.airspeed_valid = true;
    candidate.altitude_valid = true;
    candidate.temperature_valid = true;
    candidate.attitude_valid = true;
    candidate.rates_valid = true;
    candidate.state.airspeed = 250.0;
    candidate.state.altitude = 10000.0;
    candidate.state.temperature_c = -5.0;
    candidate.state.mach_number = 0.392;
    candidate.state.attitude.roll = 45.0;
    candidate.state.yaw_rate = 0.0;

    auto decision = validator.validateCandidateData(candidate, FlightPhase::CRUISE);
    EXPECT_TRUE(decision.passed);
    EXPECT_FALSE(decision.warnings.empty());

    candidate.state.mach_number = 0.7;
    decision = validator.validateCandidateData(candidate, FlightPhase::CRUISE);
    EXPECT_FALSE(decision.passed);

    validator.setPhysicsRelationshipEnabled(
        autopilot::CrossSensorReasonablenessValidator::PhysicsRelationship::MACH_AIRSPEED_TEMPERATURE,
        false);
    decision = validator.validateCandidateData(candidate, FlightPhase::CRUISE);
    EXPECT_TRUE(decision.passed);
}

TEST(SensorFallbackTiming, DistinguishesGradualMotionFromFrozenMeasurements) {
    RecordProperty("requirements", "FR-SIF-06 FR-SIF-07 DR-SIF-01");
    SensorFallbackManager manager;
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    SensorFallbackManager::FallbackConfig config{};
    config.sensor_type = "airspeed";
    config.primary_sensor_ids = {"pitot"};
    config.fallback_sensor_ids = {"backup"};
    config.default_safe_value = 200.0;
    ASSERT_EQ(manager.configureFallback(config), StatusCode::OK);
    SensorData sample;
    sample.airspeed_valid = true;
    sample.timestamp = std::chrono::steady_clock::now() - std::chrono::seconds(5);
    SensorData output;
    using Failure = SensorFallbackManager::FailureMode;
    const auto observe = [&] {
        SensorData backup = sample;
        backup.state.airspeed = 215.0;
        backup.timestamp = std::chrono::steady_clock::now();
        backup.fusion_metadata.source_id = "backup";
        EXPECT_EQ(manager.processSensorData("airspeed", sample, {sample, backup}, output), StatusCode::OK);
        return manager.getSensorHealth("pitot").current_failure_mode;
    };
    for (size_t index = 0; index < 60; ++index) {
        sample.timestamp += std::chrono::milliseconds(20);
        sample.state.airspeed = 210.0 + index / 16.0;
        EXPECT_EQ(observe(), Failure::NO_FAILURE);
        EXPECT_DOUBLE_EQ(output.state.airspeed, sample.state.airspeed);
    }
    // Repeated polls of the same reading cannot create new measurements.
    for (size_t index = 0; index < 30; ++index) {
        EXPECT_EQ(observe(), Failure::NO_FAILURE);
    }

    // The peak to trough movement is a full count, split across the two votes.
    const double center = sample.state.airspeed + 0.25;
    constexpr std::array<double, 4> offsets{0.0, 0.0625, 0.0, -0.0625};
    for (size_t i = 0; i < 52; ++i) {
        sample.state.airspeed = center + offsets[i % offsets.size()];
        sample.timestamp += std::chrono::milliseconds(20);
        ASSERT_EQ(observe(), Failure::NO_FAILURE);
    }

    // Start the stationary interval at a distinct measured speed.
    sample.state.airspeed += 0.5;
    sample.timestamp += std::chrono::milliseconds(20);
    ASSERT_EQ(observe(), Failure::NO_FAILURE);
    for (size_t index = 1; index < 25; ++index) {
        sample.timestamp += std::chrono::milliseconds(20);
        EXPECT_EQ(observe(), Failure::NO_FAILURE);
    }
    sample.timestamp += std::chrono::milliseconds(20);
    EXPECT_EQ(observe(), Failure::FROZEN_VALUE);
    EXPECT_DOUBLE_EQ(output.state.airspeed, 215.0);
    EXPECT_EQ(observe(), Failure::FROZEN_VALUE);
    sample.timestamp += std::chrono::milliseconds(20);
    sample.state.airspeed += 0.25;
    EXPECT_EQ(observe(), Failure::NO_FAILURE);
    EXPECT_DOUBLE_EQ(output.state.airspeed, sample.state.airspeed);
}

TEST(SensorFallbackTiming, BindsTheSelectedSensorToItsOwnValidMeasurement) {
    RecordProperty("requirements", "FR-SIF-07 DR-SIF-01 DR-SIF-02");
    SensorFallbackManager manager;
    ASSERT_EQ(manager.initialize(), StatusCode::OK);
    SensorFallbackManager::FallbackConfig config{};
    config.sensor_type = "altitude";
    config.primary_sensor_ids = {"primary"};
    config.fallback_sensor_ids = {"alternate", "standby"};
    config.default_safe_value = 10000.0;
    ASSERT_EQ(manager.configureFallback(config), StatusCode::OK);

    SensorData primary;
    primary.airspeed_valid = false;
    primary.aoa_valid = false;
    primary.attitude_valid = false;
    primary.altitude_valid = false;
    primary.fusion_metadata.source_id = "primary";
    SensorData backup = primary;
    backup.altitude_valid = true;
    backup.timestamp = std::chrono::steady_clock::now();
    backup.fusion_metadata.source_id = "standby";
    backup.state.altitude = 12000.0;
    SensorData stale = backup;
    stale.fusion_metadata.source_id = "alternate";
    stale.state.altitude = 11500.0;
    stale.timestamp -= std::chrono::seconds(1);
    SensorData output;
    ASSERT_EQ(manager.processSensorData("altitude", primary, {primary, stale, backup}, output),
              StatusCode::OK);
    EXPECT_EQ(manager.getFallbackStatus("altitude").active_sensor_id, "standby");
    EXPECT_EQ(output.fusion_metadata.source_id, "standby");
    EXPECT_EQ(output.timestamp, backup.timestamp);
    EXPECT_DOUBLE_EQ(output.state.altitude, 12000.0);
    EXPECT_DOUBLE_EQ(output.altitude_ft, 12000.0);

    backup.fusion_metadata.source_id = "primary";
    ASSERT_EQ(manager.processSensorData("altitude", primary, {primary, stale, backup}, output),
              StatusCode::OK);
    EXPECT_EQ(manager.getFallbackStatus("altitude").active_source,
              SensorFallbackManager::DataSourceType::DEFAULT_SAFE_VALUE);
    EXPECT_DOUBLE_EQ(output.state.altitude, config.default_safe_value);
}

/**
 * @brief Mock Air Data Sensor for testing
 */
class MockAirDataSensor : public AirDataSensor {
public:
    MockAirDataSensor(const std::string& name, bool valid = true)
        : name_(name),
          valid_(valid),
          airspeed_(250.0),
          altitude_(10000.0),
          aoa_(2.0),
          sideslip_(0.0),
          last_update_time_(std::chrono::steady_clock::now()) {
    }
    
    StatusCode initialize() override {
        return StatusCode::OK;
    }
    
    StatusCode read() override {
        last_update_time_ = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }
    
    bool isValid() const override {
        return valid_;
    }
    
    std::string getName() const override {
        return name_;
    }
    
    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_time_;
    }
    
    Knots getAirspeed() const override {
        return airspeed_;
    }
    
    Feet getAltitude() const override {
        return altitude_;
    }
    
    Degrees getAngleOfAttack() const override {
        return aoa_;
    }
    
    Degrees getSideslipAngle() const override {
        return sideslip_;
    }
    
    // Test helpers to set sensor values
    void setValid(bool valid) {
        valid_ = valid;
    }
    
    void setAirspeed(Knots airspeed) {
        airspeed_ = airspeed;
    }
    
    void setAltitude(Feet altitude) {
        altitude_ = altitude;
    }
    
    void setAngleOfAttack(Degrees aoa) {
        aoa_ = aoa;
    }
    
    void setSideslipAngle(Degrees sideslip) {
        sideslip_ = sideslip;
    }
    
private:
    std::string name_;
    bool valid_;
    Knots airspeed_;
    Feet altitude_;
    Degrees aoa_;
    Degrees sideslip_;
    std::chrono::steady_clock::time_point last_update_time_;
};

TEST(SensorAnomalyTiming, BothBusesScoreTheMeasuredChangeWithTheSameModel) {
    RecordProperty("requirements", "FR-FCC-02 FR-SIF-06 DR-SIF-01 DR-SIF-02");
    using Detector = autopilot::SensorAnomalyDetectionEngine;
    class Sample final : public MockAirDataSensor {
    public:
        using MockAirDataSensor::MockAirDataSensor;
        autopilot::SensorData getSensorData() const override {
            auto data = MockAirDataSensor::getSensorData();
            data.value = getAirspeed();
            return data;
        }
    };
    Detector::Config config;
    config.enabledAlgorithms = {Detector::DetectionAlgorithm::ISOLATION_FOREST};
    Detector primary(config);
    Detector secondary(config);
    auto a = std::make_shared<Sample>("primary");
    auto b = std::make_shared<Sample>("secondary");
    auto other = std::make_shared<Sample>("unrelated");
    auto observe = [&](double speed) {
        a->setAirspeed(speed);
        b->setAirspeed(speed);
        other->setAirspeed(speed + 100.0);
        const auto left = primary.detectAnomaly(a, {other, b});
        const auto right = secondary.detectAnomaly(b);
        EXPECT_DOUBLE_EQ(left.anomalyScore, right.anomalyScore);
        EXPECT_EQ(left.isAnomaly, right.isAnomaly);
        return left;
    };
    for (int i = 0; i < 49; ++i) {
        const auto warmup = observe(240.0 + std::sin(0.4 * i));
        EXPECT_TRUE(warmup.detectorScores.empty());
    }
    const auto trained = observe(240.0 + std::sin(0.4 * 49));
    ASSERT_EQ(trained.detectorScores.count("isolation_score"), 1U);
    const auto normal = observe(240.0 + std::sin(0.4 * 50));
    const auto spike = observe(320.0);
    EXPECT_FALSE(normal.isAnomaly);
    EXPECT_GT(spike.anomalyScore, normal.anomalyScore);
    EXPECT_EQ(spike.isAnomaly, spike.anomalyScore > config.anomalyThreshold);
    EXPECT_LT(observe(240.0).anomalyScore, 1.0);

    // A statistical score cannot clear a physically impossible rate.
    SensorValidationManager manager;
    ASSERT_EQ(manager.initialize(std::make_shared<SensorReasonablenessBounds>()), StatusCode::OK);
    SensorValidationManager::ValidationConfig validation{};
    validation.sensor_type = "airspeed";
    validation.enable_rate_check = true;
    validation.consecutive_failures_allowed = 3;
    ASSERT_EQ(manager.configureValidation(validation), StatusCode::OK);
    const auto latest = std::chrono::steady_clock::now();
    const auto validate = [&](double speed, TimePoint acquired) {
        SensorData measurement{};
        measurement.airspeed_valid = true;
        measurement.timestamp = measurement.state.timestamp = acquired;
        measurement.state.airspeed = measurement.airspeed_knots = speed;
        return manager.validateSensorData("primary", "airspeed", measurement, acquired);
    };
    ASSERT_TRUE(validate(normal.actualValue, latest - std::chrono::milliseconds(20)).is_valid);
    const auto rejected = validate(spike.actualValue, latest);
    EXPECT_FALSE(rejected.is_valid);
    EXPECT_EQ(rejected.failure_type, SensorValidationManager::ValidationFailureType::RATE_EXCEEDED);
}

/**
 * @brief Mock Inertial Sensor for testing
 */
class MockInertialSensor : public InertialSensor {
public:
    MockInertialSensor(const std::string& name, bool valid = true)
        : name_(name),
          valid_(valid),
          attitude_({2.5, 0.0, 45.0}),
          pitch_rate_(0.0),
          roll_rate_(0.0),
          yaw_rate_(0.0),
          nx_(0.0),
          ny_(0.0),
          nz_(1.0),
          last_update_time_(std::chrono::steady_clock::now()) {
    }
    
    StatusCode initialize() override {
        return StatusCode::OK;
    }
    
    StatusCode read() override {
        last_update_time_ = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }
    
    bool isValid() const override {
        return valid_;
    }
    
    std::string getName() const override {
        return name_;
    }
    
    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_time_;
    }
    
    Attitude getAttitude() const override {
        return attitude_;
    }
    
    void getAngularRates(DegreesPerSecond& pitch_rate, DegreesPerSecond& roll_rate, DegreesPerSecond& yaw_rate) const override {
        pitch_rate = pitch_rate_;
        roll_rate = roll_rate_;
        yaw_rate = yaw_rate_;
    }
    
    void getAccelerations(double& nx, double& ny, double& nz) const override {
        nx = nx_;
        ny = ny_;
        nz = nz_;
    }
    
    // Test helpers to set sensor values
    void setValid(bool valid) {
        valid_ = valid;
    }
    
    void setAttitude(const Attitude& attitude) {
        attitude_ = attitude;
    }
    
    void setAngularRates(DegreesPerSecond pitch_rate, DegreesPerSecond roll_rate, DegreesPerSecond yaw_rate) {
        pitch_rate_ = pitch_rate;
        roll_rate_ = roll_rate;
        yaw_rate_ = yaw_rate;
    }
    
    void setAccelerations(double nx, double ny, double nz) {
        nx_ = nx;
        ny_ = ny;
        nz_ = nz;
    }
    
private:
    std::string name_;
    bool valid_;
    Attitude attitude_;
    DegreesPerSecond pitch_rate_;
    DegreesPerSecond roll_rate_;
    DegreesPerSecond yaw_rate_;
    double nx_;
    double ny_;
    double nz_;
    std::chrono::steady_clock::time_point last_update_time_;
};

/**
 * @brief Mock Data Fusion Filter for testing
 */
class MockDataFusionFilter : public DataFusionFilter {
public:
    MockDataFusionFilter(bool valid = true)
        : valid_(valid),
          initialized_(false) {
        // Initialize filtered state with some values
        filtered_state_.airspeed = 250.0;
        filtered_state_.altitude = 10000.0;
        filtered_state_.attitude.pitch = 2.5;
        filtered_state_.attitude.roll = 0.0;
        filtered_state_.attitude.yaw = 45.0;
        filtered_state_.angle_of_attack = 2.0;
        filtered_state_.pitch_rate = 0.0;
        filtered_state_.roll_rate = 0.0;
        filtered_state_.yaw_rate = 0.0;
        filtered_state_.nx = 0.0;
        filtered_state_.ny = 0.0;
        filtered_state_.nz = 1.0;
    }
    
    StatusCode initialize() override {
        initialized_ = true;
        return StatusCode::OK;
    }
    
    void reset() override {
        output_override_.reset();
        filtered_state_ = AircraftState();
    }
    
    StatusCode update(const SensorData& sensor_data) override {
        if (!initialized_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }

        last_input_ = sensor_data;
        
        if (sensor_data.attitude_valid && sensor_data.airspeed_valid && sensor_data.altitude_valid) {
            filtered_state_ = output_override_.value_or(sensor_data.state);
            filtered_state_.timestamp = sensor_data.timestamp;
            return StatusCode::OK;
        }
        
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    
    AircraftState getFilteredState() const override {
        return filtered_state_;
    }
    
    bool isValid() const override {
        return valid_ && initialized_;
    }
    
    // Test helpers
    void setValid(bool valid) {
        valid_ = valid;
    }
    
    void setFilteredState(const AircraftState& state) {
        output_override_ = state;
    }

    SensorData getLastInput() const {
        return last_input_;
    }
    
private:
    bool valid_;
    bool initialized_;
    AircraftState filtered_state_;
    SensorData last_input_;
    std::optional<AircraftState> output_override_;
};

/**
 * Test fixture for SensorInterface tests
 */
class SensorInterfaceTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create sensor interface
        sensor_interface = std::make_unique<SensorInterface>();
        ASSERT_TRUE(sensor_interface != nullptr);
        
        // Add two mock air data sensors
        auto air_data_sensor1 = std::make_unique<MockAirDataSensor>("Air Data 1", true);
        auto air_data_sensor2 = std::make_unique<MockAirDataSensor>("Air Data 2", true);
        
        // Store raw pointers for test access
        air_data_sensor1_ptr = air_data_sensor1.get();
        air_data_sensor2_ptr = air_data_sensor2.get();
        
        // Add sensors to interface
        ASSERT_EQ(sensor_interface->addAirDataSensor(std::move(air_data_sensor1)), StatusCode::OK);
        ASSERT_EQ(sensor_interface->addAirDataSensor(std::move(air_data_sensor2)), StatusCode::OK);
        
        // Add two mock inertial sensors
        auto inertial_sensor1 = std::make_unique<MockInertialSensor>("Inertial 1", true);
        auto inertial_sensor2 = std::make_unique<MockInertialSensor>("Inertial 2", true);
        
        // Store raw pointers for test access
        inertial_sensor1_ptr = inertial_sensor1.get();
        inertial_sensor2_ptr = inertial_sensor2.get();
        
        // Add sensors to interface
        ASSERT_EQ(sensor_interface->addInertialSensor(std::move(inertial_sensor1)), StatusCode::OK);
        ASSERT_EQ(sensor_interface->addInertialSensor(std::move(inertial_sensor2)), StatusCode::OK);
        
        // Initialize sensor interface
        ASSERT_EQ(sensor_interface->initialize(), StatusCode::OK);
    }
    
    void TearDown() override {
        // Clean up
        sensor_interface.reset();
    }

    static SensorData createExternalSensorData() {
        SensorData data;
        data.timestamp = std::chrono::steady_clock::now();
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        data.state.airspeed = 250.0;
        data.state.altitude = 10000.0;
        data.state.attitude.pitch = 2.5;
        data.state.attitude.roll = 0.0;
        data.state.attitude.yaw = 45.0;
        data.state.heading = 45.0;
        data.state.angle_of_attack = 2.0;
        data.state.pitch_rate = 0.0;
        data.state.roll_rate = 0.0;
        data.state.yaw_rate = 0.0;
        data.state.nx = 0.0;
        data.state.ny = 0.0;
        data.state.nz = 1.0;
        return data;
    }
    
    std::unique_ptr<SensorInterface> sensor_interface;
    
    // Raw pointers for test access (not owned)
    MockAirDataSensor* air_data_sensor1_ptr;
    MockAirDataSensor* air_data_sensor2_ptr;
    MockInertialSensor* inertial_sensor1_ptr;
    MockInertialSensor* inertial_sensor2_ptr;
};

/**
 * Test fixture for DataFusionManager tests
 */
class DataFusionManagerTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create data fusion manager
        data_fusion_manager = std::make_unique<DataFusionManager>();
        ASSERT_TRUE(data_fusion_manager != nullptr);
        
        // Add two mock filters
        auto filter1 = std::make_unique<MockDataFusionFilter>(true);
        auto filter2 = std::make_unique<MockDataFusionFilter>(true);
        
        // Store raw pointers for test access
        filter1_ptr = filter1.get();
        filter2_ptr = filter2.get();
        
        // Add filters to manager
        ASSERT_EQ(data_fusion_manager->addFilter(std::move(filter1)), StatusCode::OK);
        ASSERT_EQ(data_fusion_manager->addFilter(std::move(filter2)), StatusCode::OK);
        
        // Initialize data fusion manager
        ASSERT_EQ(data_fusion_manager->initialize(), StatusCode::OK);
    }
    
    void TearDown() override {
        // Clean up
        data_fusion_manager.reset();
    }
    
    // Helper to create valid sensor data
    static SensorData createValidSensorData() {
        SensorData data;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        
        data.state.airspeed = 250.0;
        data.state.altitude = 10000.0;
        data.state.attitude.pitch = 2.5;
        data.state.attitude.roll = 0.0;
        data.state.attitude.yaw = 45.0;
        data.state.heading = 45.0;
        data.state.angle_of_attack = 2.0;
        data.state.pitch_rate = 0.0;
        data.state.roll_rate = 0.0;
        data.state.yaw_rate = 0.0;
        data.state.nx = 0.0;
        data.state.ny = 0.0;
        data.state.nz = 1.0;
        
        return data;
    }
    
    std::unique_ptr<DataFusionManager> data_fusion_manager;
    
    // Raw pointers for test access (not owned)
    MockDataFusionFilter* filter1_ptr;
    MockDataFusionFilter* filter2_ptr;
};

namespace {

DataFusionManager::SensorChannelInput makeIndependentInput(
    const std::string& source_id, double angle_of_attack, TimePoint timestamp) {
    SensorData data;
    data.airspeed_valid = true;
    data.altitude_valid = true;
    data.attitude_valid = true;
    data.aoa_valid = true;
    data.rates_valid = true;
    data.state.airspeed = 220.0;
    data.airspeed_knots = data.state.airspeed;
    data.state.altitude = 12000.0;
    data.altitude_ft = data.state.altitude;
    data.state.attitude.pitch = 1.0;
    data.state.attitude.roll = 0.5;
    data.state.attitude.yaw = 45.0;
    data.attitude = data.state.attitude;
    data.state.heading = 45.0;
    data.state.angle_of_attack = angle_of_attack;
    data.aoa_deg = angle_of_attack;
    data.state.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    data.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    data.timestamp = timestamp;
    data.state.timestamp = timestamp;
    data.fusion_metadata.source_id = source_id;
    data.fusion_metadata.contributing_sources = {source_id};
    data.fusion_metadata.valid = true;
    data.fusion_metadata.quality_factor = 1.0;
    data.fusion_metadata.confidence = 1.0;
    data.fusion_metadata.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    data.fusion_metadata.fusion_time = timestamp;
    return {source_id, data, true};
}

}

TEST(DataFusionManagerDefaultConfigurationTest, RedundantFiltersUseTheSameMeasurementInterval) {
    RecordProperty("requirements", "FR-SIF-05 FR-SIF-08 PR-SIF-07");
    KalmanFilter first;
    KalmanFilter second;
    ASSERT_EQ(first.initialize(), StatusCode::OK);
    ASSERT_EQ(second.initialize(), StatusCode::OK);

    const auto now = std::chrono::steady_clock::now();
    auto sample = makeIndependentInput("PRIMARY", 3.0, now - std::chrono::milliseconds(20)).sensor_data;
    sample.state.yaw_rate = 5.0;
    ASSERT_EQ(first.update(sample), StatusCode::OK);
    ASSERT_EQ(second.update(sample), StatusCode::OK);

    sample.timestamp = sample.state.timestamp = sample.fusion_metadata.fusion_time = now;
    sample.state.attitude.yaw = sample.attitude.yaw = 45.1;
    ASSERT_EQ(first.update(sample), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    ASSERT_EQ(second.update(sample), StatusCode::OK);
    EXPECT_GT(first.getFilteredState().attitude.yaw, 45.0);
    EXPECT_DOUBLE_EQ(first.getFilteredState().attitude.yaw, second.getFilteredState().attitude.yaw);
}

TEST(DataFusionManagerDefaultConfigurationTest, BothFiltersPublishCurrentStallScheduleInputs) {
    RecordProperty("requirements", "IR-FEP-05 PR-SP-01 PR-SP-06");
    DataFusionManager manager;
    ASSERT_EQ(manager.addFilter(std::make_unique<KalmanFilter>()), StatusCode::OK);
    ASSERT_EQ(manager.addFilter(std::make_unique<ComplementaryFilter>()), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);

    const auto now = std::chrono::steady_clock::now();
    const auto first = now - std::chrono::milliseconds(20);
    auto primary = makeIndependentInput("PRIMARY", 3.0, first);
    auto secondary = makeIndependentInput("SECONDARY", 3.0, first);
    primary.physical_aoa_sensor_id = "LEFT";
    secondary.physical_aoa_sensor_id = "RIGHT";
    ASSERT_EQ(manager.updateWithIndependentSources({primary, secondary}), StatusCode::OK);

    primary = makeIndependentInput("PRIMARY", 3.0, now);
    secondary = makeIndependentInput("SECONDARY", 3.0, now);
    primary.physical_aoa_sensor_id = "LEFT";
    secondary.physical_aoa_sensor_id = "RIGHT";
    for (auto* input : {&primary, &secondary}) {
        auto& state = input->sensor_data.state;
        state.mach_number = 0.6;
        state.center_of_gravity_pct = state.cg_mac = 28.0;
        state.weight_kg = 60000.0;
        state.weight_lbs = state.weight_kg * 2.20462;
    }
    ASSERT_EQ(manager.updateWithIndependentSources({primary, secondary}), StatusCode::OK);
    const auto publication = manager.getLatestPublishedState();
    ASSERT_TRUE(publication);
    EXPECT_DOUBLE_EQ(publication->state.mach_number, 0.6);
    EXPECT_DOUBLE_EQ(publication->state.center_of_gravity_pct, 28.0);
    EXPECT_DOUBLE_EQ(publication->state.cg_mac, 28.0);
    EXPECT_DOUBLE_EQ(publication->state.weight_kg, 60000.0);
    EXPECT_DOUBLE_EQ(publication->state.weight_lbs, 60000.0 * 2.20462);
}

TEST(DataFusionManagerDefaultConfigurationTest, PublishesCorrectedHeadingFromRealFiltersAcrossWraparound) {
    RecordProperty("requirements", "PR-SIF-07 FR-SIF-05 FR-SIF-08");
    DataFusionManager manager;
    ASSERT_EQ(manager.addFilter(std::make_unique<KalmanFilter>()), StatusCode::OK);
    ASSERT_EQ(manager.addFilter(std::make_unique<ComplementaryFilter>()), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);

    auto timestamp = std::chrono::steady_clock::now();
    auto primary = makeIndependentInput("PRIMARY", 2.9, timestamp);
    auto secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    primary.physical_aoa_sensor_id = "LEFT";
    secondary.physical_aoa_sensor_id = "RIGHT";
    const auto set_heading = [](DataFusionManager::SensorChannelInput& input,
                                double heading, double yaw) {
        input.sensor_data.state.heading = heading;
        input.sensor_data.state.attitude.yaw = yaw;
        input.sensor_data.attitude.yaw = yaw;
    };
    set_heading(primary, 359.5, 120.0);
    set_heading(secondary, 359.5, 120.0);
    ASSERT_EQ(manager.updateWithIndependentSources({primary, secondary}), StatusCode::OK);

    timestamp = std::chrono::steady_clock::now();
    primary = makeIndependentInput("PRIMARY", 2.9, timestamp);
    secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    primary.physical_aoa_sensor_id = "LEFT";
    secondary.physical_aoa_sensor_id = "RIGHT";
    set_heading(primary, 0.5, 120.5);
    set_heading(secondary, 0.5, 120.5);
    ASSERT_EQ(manager.updateWithIndependentSources({primary, secondary}), StatusCode::OK);

    const auto publication = manager.getLatestPublishedState();
    ASSERT_TRUE(publication.has_value());
    EXPECT_EQ(publication->state.timestamp, timestamp);
    EXPECT_LT(std::abs(std::remainder(publication->state.heading, 360.0)), 1.0);
    EXPECT_GT(std::abs(std::remainder(publication->state.heading - 0.5, 360.0)), 0.1);

    SensorAccuracyValidation accuracy_validator;
    EXPECT_TRUE(accuracy_validator.validateHeadingAccuracy(publication->state.heading, 0.0));
}

TEST(DataFusionManagerDefaultConfigurationTest,
     PreservesValidatedQualityInPublishedProbeAndAirspeedStatus) {
    RecordProperty("requirements", "FR-SIF-08 IR-SIF-04 IR-FEP-01 IR-SP-01 IR-SP-02");
    DataFusionManager manager;
    ASSERT_EQ(manager.addFilter(std::make_unique<MockDataFusionFilter>()), StatusCode::OK);
    ASSERT_EQ(manager.addFilter(std::make_unique<MockDataFusionFilter>()), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);

    const auto acquired = std::chrono::steady_clock::now();
    auto primary = makeIndependentInput("PRIMARY", 2.9, acquired);
    auto secondary = makeIndependentInput("SECONDARY", 3.0, acquired);
    primary.physical_aoa_sensor_id = "LEFT";
    secondary.physical_aoa_sensor_id = "RIGHT";
    for (auto* input : {&primary, &secondary}) {
        auto& status = input->sensor_data.state.sensor_status;
        status.aoa_primary_sensor_id = input->physical_aoa_sensor_id;
        status.aoa_primary_reading_available = true;
        status.aoa_primary_timestamp = acquired;
        status.aoa_primary_deg = input->sensor_data.aoa_deg;
        status.aoa_secondary_valid = false;
    }
    primary.sensor_data.fusion_metadata.quality_factor = 0.75;
    secondary.sensor_data.signalQuality = 0.875;
    ASSERT_EQ(manager.updateWithIndependentSources({primary, secondary}), StatusCode::OK);
    const auto publication = manager.getLatestPublishedState();
    ASSERT_TRUE(publication);
    const auto& status = publication->state.sensor_status;
    EXPECT_TRUE(status.independent_quality_available);
    EXPECT_DOUBLE_EQ(status.aoa_primary_quality, 0.75);
    EXPECT_DOUBLE_EQ(status.airspeed_primary_quality, 0.75);
    EXPECT_DOUBLE_EQ(status.aoa_secondary_quality, 0.875);
    EXPECT_DOUBLE_EQ(status.airspeed_secondary_quality, 0.875);
    EXPECT_TRUE(publication->metadata.degraded);
    EXPECT_DOUBLE_EQ(publication->metadata.quality_factor, 0.75);
    EXPECT_DOUBLE_EQ(publication->state.sensor_degradation, 0.25);
}

TEST_F(DataFusionManagerTest, ChecksIndependentAirspeedOnDirectAndSynchronizedUpdates) {
    RecordProperty("requirements", "PR-SIF-02 VR-SIF-03");
    const auto now = std::chrono::steady_clock::now();
    auto sample = makeIndependentInput("PITOT", 3.0, now).sensor_data;
    auto reference = makeIndependentInput("INSTRUMENT", 3.0, now).sensor_data;
    reference.state.airspeed = reference.airspeed_knots = sample.state.airspeed + 4.0;
    prepareSensorFusionMetadata(reference, "INSTRUMENT");
    EXPECT_EQ(data_fusion_manager->update(sample, &reference),
              StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(data_fusion_manager->getLatestPublishedState());

    SynchronizedSensorData synchronized;
    synchronized.fused_data = sample;
    synchronized.sync_timestamp = now;
    synchronized.contributing_sensors = {"PITOT"};
    synchronized.sync_quality_acceptable = true;
    EXPECT_EQ(data_fusion_manager->updateWithSynchronizedData(synchronized, &reference),
              StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(data_fusion_manager->getLatestPublishedState());
    const auto metrics = data_fusion_manager->getAirspeedAccuracyMetrics();
    EXPECT_EQ(metrics.violation_count, 2U);
    EXPECT_EQ(metrics.validation_count, 2U);
}

TEST_F(DataFusionManagerTest, DetectsCommonAirspeedBiasAgainstIndependentReference) {
    RecordProperty("requirements", "PR-SIF-02 VR-SIF-03");
    const auto timestamp = std::chrono::steady_clock::now() - std::chrono::milliseconds(1);
    auto primary = makeIndependentInput("PRIMARY", 3.0, timestamp);
    auto secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    primary.sensor_data.state.airspeed = primary.sensor_data.airspeed_knots = 160.0;
    secondary.sensor_data.state.airspeed = secondary.sensor_data.airspeed_knots = 160.0;
    auto reference = makeIndependentInput("REFERENCE_INSTRUMENT", 3.0, timestamp).sensor_data;
    reference.state.airspeed = reference.airspeed_knots = 150.0;
    prepareSensorFusionMetadata(reference, "REFERENCE_INSTRUMENT");

    EXPECT_EQ(data_fusion_manager->updateWithIndependentSources(
                  {primary, secondary}, &reference),
              StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_TRUE(data_fusion_manager->getCrossValidationMetrics().filters_consistent);
    const auto accuracy = data_fusion_manager->getAirspeedAccuracyMetrics();
    EXPECT_EQ(accuracy.status,
              DataFusionManager::AirspeedAccuracyStatus::OUTSIDE_TOLERANCE);
    ASSERT_TRUE(accuracy.absolute_error_knots.has_value());
    EXPECT_NEAR(*accuracy.absolute_error_knots, 10.0, 1e-9);
    EXPECT_EQ(accuracy.validation_count, 1U);
    EXPECT_EQ(accuracy.violation_count, 1U);
}

TEST_F(DataFusionManagerTest, AcceptsInclusiveThreeKnotAirspeedAccuracyBoundary) {
    RecordProperty("requirements", "PR-SIF-02 VR-SIF-03");
    const auto timestamp = std::chrono::steady_clock::now() - std::chrono::milliseconds(1);
    auto primary = makeIndependentInput("PRIMARY", 3.0, timestamp);
    auto secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    primary.sensor_data.state.airspeed = primary.sensor_data.airspeed_knots = 160.0;
    secondary.sensor_data.state.airspeed = secondary.sensor_data.airspeed_knots = 160.0;
    auto reference = makeIndependentInput("REFERENCE_INSTRUMENT", 3.0, timestamp).sensor_data;
    reference.state.airspeed = reference.airspeed_knots = 157.0;
    prepareSensorFusionMetadata(reference, "REFERENCE_INSTRUMENT");

    EXPECT_EQ(data_fusion_manager->updateWithIndependentSources(
                  {primary, secondary}, &reference), StatusCode::OK);
    const auto accuracy = data_fusion_manager->getAirspeedAccuracyMetrics();
    EXPECT_EQ(accuracy.status,
              DataFusionManager::AirspeedAccuracyStatus::WITHIN_TOLERANCE);
    ASSERT_TRUE(accuracy.absolute_error_knots.has_value());
    EXPECT_DOUBLE_EQ(*accuracy.absolute_error_knots,
                     SensorAccuracyValidation::AIRSPEED_ACCURACY_TOLERANCE_KNOTS);
}

TEST_F(DataFusionManagerTest, RejectsSharedAttitudeBiasAgainstIndependentReference) {
    RecordProperty("requirements", "PR-SIF-06 VR-SIF-03");
    const auto update = [&](double roll_error, double pitch_error) {
        const auto now = std::chrono::steady_clock::now();
        const auto primary = makeIndependentInput("PRIMARY", 3.0, now);
        const auto secondary = makeIndependentInput("SECONDARY", 3.0, now);
        auto reference = makeIndependentInput("REFERENCE_INSTRUMENT", 3.0, now).sensor_data;
        reference.state.attitude.roll -= roll_error;
        reference.state.attitude.pitch -= pitch_error;
        reference.attitude = reference.state.attitude;
        prepareSensorFusionMetadata(reference, "REFERENCE_INSTRUMENT");
        return data_fusion_manager->updateWithIndependentSources(
            {primary, secondary}, &reference);
    };

    ASSERT_EQ(update(0.5, -0.5), StatusCode::OK);
    const auto previous = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(previous);
    EXPECT_EQ(update(0.500001, 0.0), StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_EQ(update(0.0, -0.500001), StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_TRUE(data_fusion_manager->getCrossValidationMetrics().filters_consistent);
    EXPECT_EQ(data_fusion_manager->getAirspeedAccuracyMetrics().status,
              DataFusionManager::AirspeedAccuracyStatus::WITHIN_TOLERANCE);
    const auto retained = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(retained);
    EXPECT_EQ(retained->sequence_number, previous->sequence_number);
    EXPECT_EQ(update(0.0, 0.0), StatusCode::OK);
}

TEST_F(DataFusionManagerTest, KeepsAirspeedOnlyReferenceBehavior) {
    RecordProperty("requirements", "PR-SIF-02 PR-SIF-06");
    const auto timestamp = std::chrono::steady_clock::now() - std::chrono::milliseconds(1);
    auto primary = makeIndependentInput("PRIMARY", 3.0, timestamp);
    auto secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    for (auto* input : {&primary, &secondary}) {
        input->sensor_data.state.attitude.roll = 0.75;
        input->sensor_data.attitude = input->sensor_data.state.attitude;
    }
    auto reference = makeIndependentInput("REFERENCE_INSTRUMENT", 3.0, timestamp).sensor_data;
    reference.state.airspeed = reference.airspeed_knots = 218.0;
    reference.attitude_valid = false;
    reference.state.attitude.roll = -10.0;
    prepareSensorFusionMetadata(reference, "REFERENCE_INSTRUMENT");

    EXPECT_EQ(data_fusion_manager->updateWithIndependentSources(
                  {primary, secondary}, &reference), StatusCode::OK);
    EXPECT_TRUE(data_fusion_manager->getLatestPublishedState());
    EXPECT_EQ(data_fusion_manager->getAirspeedAccuracyMetrics().status,
              DataFusionManager::AirspeedAccuracyStatus::WITHIN_TOLERANCE);
}

TEST_F(DataFusionManagerTest, EnforcesInclusiveHalfDegreeFilterAttitudeAgreement) {
    RecordProperty("requirements", "PR-SIF-06");
    auto sample = createValidSensorData();
    sample.state.attitude.roll = 0.0;
    auto second_filter_state = sample.state;
    second_filter_state.attitude.roll = 0.5;
    filter2_ptr->setFilteredState(second_filter_state);
    sample.timestamp = sample.state.timestamp = std::chrono::steady_clock::now();

    ASSERT_EQ(data_fusion_manager->update(sample), StatusCode::OK);
    EXPECT_TRUE(data_fusion_manager->getCrossValidationMetrics().filters_consistent);
    EXPECT_DOUBLE_EQ(data_fusion_manager->getCrossValidationMetrics().max_attitude_disagreement,
                     SensorAccuracyValidation::ATTITUDE_ACCURACY_TOLERANCE_DEGREES);

    second_filter_state.attitude.roll = 0.500001;
    filter2_ptr->setFilteredState(second_filter_state);
    sample.timestamp = sample.state.timestamp = std::chrono::steady_clock::now();
    EXPECT_EQ(data_fusion_manager->update(sample), StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(data_fusion_manager->getCrossValidationMetrics().filters_consistent);
}

TEST(AircraftStatePublisherTest, AppliesHalfDegreeToleranceToRollAndPitchOnly) {
    RecordProperty("requirements", "PR-SIF-06");
    AircraftState first;
    AircraftState second;
    first.attitude.roll = 179.75;
    second.attitude.roll = -179.75;
    first.attitude.pitch = 0.5;
    ASSERT_TRUE(AircraftStatePublisher::criticalMeasurementsAgree(first, second));

    second.attitude.roll = 0.0;
    first.attitude.roll = 0.500001;
    EXPECT_FALSE(AircraftStatePublisher::criticalMeasurementsAgree(first, second));
    first.attitude.roll = 0.0;
    first.attitude.pitch = 0.500001;
    EXPECT_FALSE(AircraftStatePublisher::criticalMeasurementsAgree(first, second));

    first.attitude.pitch = 0.0;
    first.attitude.yaw = 1.5;
    first.heading = 1.5;
    EXPECT_TRUE(AircraftStatePublisher::criticalMeasurementsAgree(first, second));

    first.attitude.roll = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(AircraftStatePublisher::criticalMeasurementsAgree(first, second));
}

TEST(SensorAccuracyValidationTest, ChecksHalfDegreeBoundaryWrappedRollAndInvalidAngles) {
    RecordProperty("requirements", "PR-SIF-06");
    SensorAccuracyValidation validator;
    EXPECT_TRUE(validator.validateRollAccuracy(179.75, -179.75));
    EXPECT_TRUE(validator.validatePitchAccuracy(0.5, 0.0));
    EXPECT_FALSE(validator.validateRollAccuracy(0.500001, 0.0));
    EXPECT_FALSE(validator.validatePitchAccuracy(0.500001, 0.0));
    EXPECT_FALSE(validator.validateRollAccuracy(
        std::numeric_limits<double>::quiet_NaN(), 0.0));
    EXPECT_FALSE(validator.validatePitchAccuracy(
        0.0, std::numeric_limits<double>::infinity()));

    const auto status = validator.getAccuracyStatus();
    EXPECT_FALSE(status.roll_accurate);
    EXPECT_FALSE(status.pitch_accurate);
    EXPECT_TRUE(std::isinf(status.pitch_error_degrees));
}

TEST_F(DataFusionManagerTest, ReportsMissingAndStaleAccuracyReferencesWithoutBlockingFusion) {
    RecordProperty("requirements", "PR-SIF-02 VR-SIF-03");
    auto timestamp = std::chrono::steady_clock::now() - std::chrono::milliseconds(1);
    auto primary = makeIndependentInput("PRIMARY", 3.0, timestamp);
    auto secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    primary.sensor_data.state.airspeed = primary.sensor_data.airspeed_knots = 160.0;
    secondary.sensor_data.state.airspeed = secondary.sensor_data.airspeed_knots = 160.0;

    ASSERT_EQ(data_fusion_manager->updateWithIndependentSources({primary, secondary}),
              StatusCode::OK);
    auto accuracy = data_fusion_manager->getAirspeedAccuracyMetrics();
    EXPECT_EQ(accuracy.status, DataFusionManager::AirspeedAccuracyStatus::UNAVAILABLE);
    EXPECT_FALSE(accuracy.absolute_error_knots.has_value());

    const auto now = std::chrono::steady_clock::now();
    timestamp = now;
    primary = makeIndependentInput("PRIMARY", 3.0, timestamp);
    secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    primary.sensor_data.state.airspeed = primary.sensor_data.airspeed_knots = 160.0;
    secondary.sensor_data.state.airspeed = secondary.sensor_data.airspeed_knots = 160.0;
    auto stale_reference = makeIndependentInput(
        "REFERENCE_INSTRUMENT", 3.0,
        now - std::chrono::milliseconds(60)).sensor_data;
    stale_reference.state.airspeed = stale_reference.airspeed_knots = 160.0;
    prepareSensorFusionMetadata(stale_reference, "REFERENCE_INSTRUMENT");

    EXPECT_EQ(data_fusion_manager->updateWithIndependentSources(
                  {primary, secondary}, &stale_reference), StatusCode::OK);
    accuracy = data_fusion_manager->getAirspeedAccuracyMetrics();
    EXPECT_EQ(accuracy.status,
              DataFusionManager::AirspeedAccuracyStatus::STALE_REFERENCE);
    EXPECT_FALSE(accuracy.absolute_error_knots.has_value());
}

TEST_F(DataFusionManagerTest, InvalidAccuracyReferenceCannotEstablishCompliance) {
    RecordProperty("requirements", "PR-SIF-02 VR-SIF-03");
    const auto timestamp = std::chrono::steady_clock::now() - std::chrono::milliseconds(1);
    auto primary = makeIndependentInput("PRIMARY", 3.0, timestamp);
    auto secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    primary.sensor_data.state.airspeed = primary.sensor_data.airspeed_knots = 160.0;
    secondary.sensor_data.state.airspeed = secondary.sensor_data.airspeed_knots = 160.0;
    auto invalid_reference = makeIndependentInput(
        "REFERENCE_INSTRUMENT", 3.0, timestamp).sensor_data;
    invalid_reference.state.airspeed = invalid_reference.airspeed_knots = 150.0;
    prepareSensorFusionMetadata(invalid_reference, "REFERENCE_INSTRUMENT");
    invalid_reference.fusion_metadata.valid = false;

    EXPECT_EQ(data_fusion_manager->updateWithIndependentSources(
                  {primary, secondary}, &invalid_reference), StatusCode::OK);
    EXPECT_TRUE(data_fusion_manager->getLatestPublishedState());
    const auto accuracy = data_fusion_manager->getAirspeedAccuracyMetrics();
    EXPECT_EQ(accuracy.status, DataFusionManager::AirspeedAccuracyStatus::INVALID_REFERENCE);
    EXPECT_FALSE(accuracy.absolute_error_knots.has_value());
    EXPECT_EQ(accuracy.validation_count, 0U);
}

TEST_F(DataFusionManagerTest, DoesNotUseReferenceFromAContributingSource) {
    RecordProperty("requirements", "PR-SIF-02 VR-SIF-03");
    const auto timestamp = std::chrono::steady_clock::now() - std::chrono::milliseconds(1);
    auto primary = makeIndependentInput("PRIMARY", 3.0, timestamp);
    auto secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    auto reference = makeIndependentInput("PRIMARY", 3.0, timestamp).sensor_data;
    prepareSensorFusionMetadata(reference, "PRIMARY");

    EXPECT_EQ(data_fusion_manager->updateWithIndependentSources(
                  {primary, secondary}, &reference), StatusCode::OK);
    const auto accuracy = data_fusion_manager->getAirspeedAccuracyMetrics();
    EXPECT_EQ(accuracy.status,
              DataFusionManager::AirspeedAccuracyStatus::NON_INDEPENDENT_REFERENCE);
    EXPECT_EQ(accuracy.validation_count, 0U);
}

TEST(DataFusionManagerDefaultConfigurationTest,
     RejectsAmbiguousStartupPairBeforeUpdatingFilters) {
    RecordProperty("requirements", "FR-SIF-05 FR-SIF-06");
    auto primary_filter = std::make_unique<MockDataFusionFilter>();
    auto secondary_filter = std::make_unique<MockDataFusionFilter>();
    auto* primary_filter_ptr = primary_filter.get();
    auto* secondary_filter_ptr = secondary_filter.get();
    DataFusionManager manager;
    ASSERT_EQ(manager.addFilter(std::move(primary_filter)), StatusCode::OK);
    ASSERT_EQ(manager.addFilter(std::move(secondary_filter)), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);

    const auto timestamp = std::chrono::steady_clock::now();
    auto primary = makeIndependentInput("PRIMARY", 2.9, timestamp);
    auto secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    primary.sensor_data.state.airspeed = 210.0;
    primary.sensor_data.airspeed_knots = 210.0;
    secondary.sensor_data.state.airspeed = 230.0;
    secondary.sensor_data.airspeed_knots = 230.0;

    EXPECT_EQ(manager.updateWithIndependentSources({primary, secondary}),
              StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(manager.getCrossValidationMetrics().filters_consistent);
    EXPECT_EQ(manager.getCrossValidationMetrics().num_valid_filters, 2);
    EXPECT_FALSE(manager.getLatestPublishedState().has_value());
    EXPECT_TRUE(primary_filter_ptr->getLastInput().fusion_metadata.source_id.empty());
    EXPECT_TRUE(secondary_filter_ptr->getLastInput().fusion_metadata.source_id.empty());
}

TEST(DataFusionManagerDefaultConfigurationTest,
     ExcludesIdentifiedTwoSourceAoAOutlierAndRecoversWithoutFilterContamination) {
    RecordProperty("requirements", "FR-SIF-04 FR-SIF-05 FR-SIF-06 DR-SIF-02");
    auto primary_filter = std::make_unique<MockDataFusionFilter>();
    auto secondary_filter = std::make_unique<MockDataFusionFilter>();
    auto* primary_filter_ptr = primary_filter.get();
    auto* secondary_filter_ptr = secondary_filter.get();
    DataFusionManager manager;
    ASSERT_EQ(manager.addFilter(std::move(primary_filter)), StatusCode::OK);
    ASSERT_EQ(manager.addFilter(std::move(secondary_filter)), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);

    auto timestamp = std::chrono::steady_clock::now();
    auto primary = makeIndependentInput("PRIMARY", 2.9, timestamp);
    auto secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    ASSERT_EQ(manager.updateWithIndependentSources({primary, secondary}), StatusCode::OK);
    const auto initial = manager.getLatestPublishedState();
    ASSERT_TRUE(initial.has_value());
    ASSERT_EQ(initial->metadata.contributing_sources,
              (std::vector<std::string>{"PRIMARY", "SECONDARY"}));

    timestamp = std::chrono::steady_clock::now();
    primary = makeIndependentInput("PRIMARY", 20.0, timestamp);
    secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    ASSERT_EQ(manager.updateWithIndependentSources({secondary, primary}), StatusCode::OK);
    const auto first_exclusion = manager.getLatestPublishedState();
    ASSERT_TRUE(first_exclusion.has_value());
    EXPECT_EQ(first_exclusion->metadata.contributing_sources,
              std::vector<std::string>{"SECONDARY"});
    EXPECT_EQ(first_exclusion->metadata.rejected_sources,
              std::vector<std::string>{"PRIMARY"});
    EXPECT_DOUBLE_EQ(first_exclusion->state.angle_of_attack, 3.0);
    EXPECT_EQ(first_exclusion->state.timestamp, timestamp);
    EXPECT_EQ(first_exclusion->state.oldest_contributing_sample, timestamp);
    EXPECT_EQ(primary_filter_ptr->getLastInput().fusion_metadata.source_id,
              "PRIMARY");
    EXPECT_EQ(primary_filter_ptr->getLastInput().timestamp,
              initial->state.timestamp);
    EXPECT_EQ(secondary_filter_ptr->getLastInput().timestamp, timestamp);

    timestamp = std::chrono::steady_clock::now();
    primary = makeIndependentInput("PRIMARY", 20.0, timestamp);
    secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    ASSERT_EQ(manager.updateWithIndependentSources({primary, secondary}), StatusCode::OK);
    const auto repeated_exclusion = manager.getLatestPublishedState();
    ASSERT_TRUE(repeated_exclusion.has_value());
    EXPECT_EQ(repeated_exclusion->metadata.contributing_sources,
              std::vector<std::string>{"SECONDARY"});
    EXPECT_EQ(repeated_exclusion->metadata.rejected_sources,
              std::vector<std::string>{"PRIMARY"});
    EXPECT_EQ(secondary_filter_ptr->getLastInput().timestamp, timestamp);

    secondary.valid = false;
    EXPECT_EQ(manager.updateWithIndependentSources({primary, secondary}),
              StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_EQ(manager.updateWithIndependentSources({primary}),
              StatusCode::ERROR_SENSOR_FAILURE);
    const auto held = manager.getLatestPublishedState();
    ASSERT_TRUE(held);
    EXPECT_EQ(held->sequence_number, repeated_exclusion->sequence_number);
    EXPECT_EQ(primary_filter_ptr->getLastInput().timestamp, initial->state.timestamp);

    timestamp = std::chrono::steady_clock::now();
    primary = makeIndependentInput("PRIMARY", 2.9, timestamp);
    secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    ASSERT_EQ(manager.updateWithIndependentSources({primary, secondary}), StatusCode::OK);
    const auto recovered = manager.getLatestPublishedState();
    ASSERT_TRUE(recovered.has_value());
    EXPECT_EQ(recovered->metadata.contributing_sources,
              (std::vector<std::string>{"PRIMARY", "SECONDARY"}));
    EXPECT_TRUE(recovered->metadata.rejected_sources.empty());
    EXPECT_DOUBLE_EQ(primary_filter_ptr->getLastInput().state.angle_of_attack, 2.9);
    EXPECT_EQ(primary_filter_ptr->getLastInput().timestamp, timestamp);
}

TEST_F(DataFusionManagerTest, DoesNotChooseBetweenTwoDivergentMeasurementsByWeight) {
    RecordProperty("requirements", "FR-SIF-05 FR-SIF-06 DR-SIF-03");
    ASSERT_EQ(data_fusion_manager->setFilterWeight(1, 5.0), StatusCode::OK);
    auto timestamp = std::chrono::steady_clock::now();
    auto first = makeIndependentInput("A", 3.0, timestamp);
    auto second = makeIndependentInput("B", 3.0, timestamp);
    ASSERT_EQ(data_fusion_manager->updateWithIndependentSources({first, second}), StatusCode::OK);
    const auto previous = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(previous);

    timestamp = std::chrono::steady_clock::now();
    first = makeIndependentInput("A", 3.0, timestamp);
    second = makeIndependentInput("B", 3.0, timestamp);
    first.sensor_data.airspeed_knots = first.sensor_data.state.airspeed = 250.0;
    second.sensor_data.airspeed_knots = second.sensor_data.state.airspeed = 280.0;
    first.sensor_data.attitude.roll = first.sensor_data.state.attitude.roll = 0.0;
    second.sensor_data.attitude.roll = second.sensor_data.state.attitude.roll = 12.0;
    EXPECT_EQ(data_fusion_manager->updateWithIndependentSources({first, second}),
              StatusCode::ERROR_SENSOR_FAILURE);
    const auto metrics = data_fusion_manager->getCrossValidationMetrics();
    EXPECT_FALSE(metrics.filters_consistent);
    EXPECT_DOUBLE_EQ(metrics.max_attitude_disagreement, 12.0);
    const auto current = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(current);
    EXPECT_EQ(current->sequence_number, previous->sequence_number);
    EXPECT_EQ(current->published_at, previous->published_at);
    EXPECT_EQ(filter1_ptr->getLastInput().timestamp, previous->state.timestamp);
    EXPECT_EQ(filter2_ptr->getLastInput().timestamp, previous->state.timestamp);
}

TEST(DataFusionManagerDefaultConfigurationTest,
     PublishesOneFreshSourceAndRecordsTheMissingPeer) {
    RecordProperty("requirements", "FR-SIF-05 FR-SIF-06");
    DataFusionManager manager;
    ASSERT_EQ(manager.addFilter(std::make_unique<MockDataFusionFilter>()), StatusCode::OK);
    ASSERT_EQ(manager.addFilter(std::make_unique<MockDataFusionFilter>()), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);

    auto timestamp = std::chrono::steady_clock::now();
    auto primary = makeIndependentInput("PRIMARY", 2.9, timestamp);
    auto secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    ASSERT_EQ(manager.updateWithIndependentSources({primary, secondary}), StatusCode::OK);

    timestamp = std::chrono::steady_clock::now();
    primary.valid = false;
    secondary = makeIndependentInput("SECONDARY", 3.0, timestamp);
    ASSERT_EQ(manager.updateWithIndependentSources({primary, secondary}), StatusCode::OK);
    const auto publication = manager.getLatestPublishedState();
    ASSERT_TRUE(publication.has_value());
    EXPECT_EQ(publication->metadata.contributing_sources,
              std::vector<std::string>{"SECONDARY"});
    EXPECT_EQ(publication->metadata.rejected_sources,
              std::vector<std::string>{"PRIMARY"});
    EXPECT_EQ(publication->state.timestamp, timestamp);
    EXPECT_EQ(publication->state.oldest_contributing_sample, timestamp);
}

TEST(DataFusionManagerDefaultConfigurationTest, CreatesRedundantKalmanFilters) {
    DataFusionManager data_fusion_manager;
    ASSERT_EQ(data_fusion_manager.initialize(), StatusCode::OK);

    SensorData data;
    data.airspeed_valid = true;
    data.altitude_valid = true;
    data.attitude_valid = true;
    data.aoa_valid = true;
    data.sideslip_valid = true;
    data.rates_valid = true;
    data.gps_valid = true;
    data.state.airspeed = 250.0;
    data.state.altitude = 10000.0;
    data.state.attitude.pitch = 2.5;
    data.state.attitude.roll = 0.0;
    data.state.attitude.yaw = 45.0;
    data.state.heading = 45.0;
    data.state.angle_of_attack = 2.0;
    data.state.nx = 0.0;
    data.state.ny = 0.0;
    data.state.nz = 1.0;

    ASSERT_EQ(data_fusion_manager.update(data), StatusCode::OK);
    EXPECT_EQ(data_fusion_manager.getValidFilterCount(),
              static_cast<int>(DataFusionManager::DEFAULT_FILTER_COUNT));

    const auto metrics = data_fusion_manager.getCrossValidationMetrics();
    EXPECT_EQ(metrics.num_valid_filters,
              static_cast<int>(DataFusionManager::DEFAULT_FILTER_COUNT));
    EXPECT_TRUE(metrics.filters_consistent);
}

TEST(DataFusionManagerDefaultConfigurationTest, FeedsIndependentSourceStreams) {
    DataFusionManager manager;
    auto primary_filter = std::make_unique<MockDataFusionFilter>();
    auto secondary_filter = std::make_unique<MockDataFusionFilter>();
    MockDataFusionFilter* primary_filter_ptr = primary_filter.get();
    MockDataFusionFilter* secondary_filter_ptr = secondary_filter.get();
    ASSERT_EQ(manager.addFilter(std::move(primary_filter)), StatusCode::OK);
    ASSERT_EQ(manager.addFilter(std::move(secondary_filter)), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);

    const auto make_source_data = [](const std::string& source_id,
                                     double position_x,
                                     double north_velocity) {
        SensorData data;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.rates_valid = true;
        data.state.airspeed = 220.0;
        data.state.altitude = 12000.0;
        data.state.attitude.pitch = 1.5;
        data.state.attitude.roll = 0.5;
        data.state.attitude.yaw = 30.0;
        data.state.position_x = position_x;
        data.state.velocity_x = north_velocity;
        data.fusion_metadata.source_id = source_id;
        data.fusion_metadata.contributing_sources = {source_id};
        data.fusion_metadata.valid = true;
        data.fusion_metadata.quality_factor = 1.0;
        data.fusion_metadata.confidence = 1.0;
        return data;
    };

    std::vector<DataFusionManager::SensorChannelInput> inputs;
    inputs.push_back({"SENSOR_PRIMARY", make_source_data("SENSOR_PRIMARY", 10.0, 120.0), true});
    inputs.push_back({"SENSOR_SECONDARY", make_source_data("SENSOR_SECONDARY", 20.0, 125.0), true});

    ASSERT_EQ(manager.updateWithIndependentSources(inputs), StatusCode::OK);
    EXPECT_EQ(primary_filter_ptr->getLastInput().fusion_metadata.source_id,
              "SENSOR_PRIMARY");
    EXPECT_EQ(secondary_filter_ptr->getLastInput().fusion_metadata.source_id,
              "SENSOR_SECONDARY");
    EXPECT_DOUBLE_EQ(primary_filter_ptr->getLastInput().state.position_x, 10.0);
    EXPECT_DOUBLE_EQ(secondary_filter_ptr->getLastInput().state.position_x, 20.0);
    EXPECT_DOUBLE_EQ(primary_filter_ptr->getLastInput().state.velocity_x, 120.0);
    EXPECT_DOUBLE_EQ(secondary_filter_ptr->getLastInput().state.velocity_x, 125.0);
}

TEST(AircraftStatePublisherTest, PublishesValidatedStateWithSequenceAndFreshness) {
    AircraftStatePublisher publisher;
    AircraftState state;
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp = std::chrono::steady_clock::now();
    state.oldest_contributing_sample = state.timestamp;
    state.airspeed = 210.0;
    state.altitude = 8000.0;

    SensorFusionMetadata metadata;
    metadata.valid = true;
    metadata.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    metadata.quality_factor = 0.95;
    metadata.confidence = 0.9;
    metadata.fusion_time = state.timestamp;

    EXPECT_EQ(publisher.publish(state, metadata), StatusCode::OK);
    ASSERT_TRUE(publisher.hasPublication());

    const auto publication = publisher.getLatestPublication();
    ASSERT_TRUE(publication.has_value());
    EXPECT_EQ(publication->sequence_number, 1U);
    EXPECT_DOUBLE_EQ(publication->state.airspeed, 210.0);
    EXPECT_EQ(publication->metadata.origin,
              SensorDataOrigin::FUSED_STATE_ESTIMATE);
    EXPECT_TRUE(publisher.isFresh(std::chrono::milliseconds(100)));
}

TEST(AircraftStatePublisherTest, RejectsInvalidAndOutOfOrderState) {
    AircraftStatePublisher publisher;
    AircraftState state;
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp = std::chrono::steady_clock::now();
    state.oldest_contributing_sample = state.timestamp;

    SensorFusionMetadata metadata;
    metadata.valid = true;
    metadata.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    metadata.quality_factor = 1.0;
    metadata.confidence = 1.0;
    metadata.fusion_time = state.timestamp;

    AircraftState unfused_state = state;
    unfused_state.origin = SensorDataOrigin::DIRECT_SENSOR_CHANNEL;
    EXPECT_EQ(publisher.publish(unfused_state, metadata),
              StatusCode::ERROR_INVALID_STATE);
    EXPECT_FALSE(publisher.hasPublication());

    AircraftState nonfinite_state = state;
    nonfinite_state.vertical_speed = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(publisher.publish(nonfinite_state, metadata),
              StatusCode::ERROR_INVALID_STATE);

    metadata.unresolved_disagreement = true;
    EXPECT_EQ(publisher.publish(state, metadata), StatusCode::ERROR_INVALID_STATE);
    EXPECT_FALSE(publisher.hasPublication());
    metadata.unresolved_disagreement = false;
    EXPECT_EQ(publisher.publish(state, metadata), StatusCode::OK);
    AircraftState stale_state = state;
    stale_state.timestamp -= std::chrono::milliseconds(1);
    stale_state.oldest_contributing_sample = stale_state.timestamp;
    metadata.fusion_time = stale_state.timestamp;
    EXPECT_EQ(publisher.publish(stale_state, metadata),
              StatusCode::ERROR_INVALID_STATE);

    const auto publication = publisher.getLatestPublication();
    ASSERT_TRUE(publication.has_value());
    EXPECT_EQ(publication->sequence_number, 1U);
}

TEST(AircraftStatePublisherTest, ReportsStaleSamplesAndClearsOnReset) {
    AircraftStatePublisher publisher;
    AircraftState state;
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp = std::chrono::steady_clock::now() -
                      std::chrono::milliseconds(200);
    state.oldest_contributing_sample = state.timestamp;

    SensorFusionMetadata metadata;
    metadata.valid = true;
    metadata.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    metadata.quality_factor = 1.0;
    metadata.confidence = 1.0;
    metadata.fusion_time = state.timestamp;

    EXPECT_EQ(publisher.publish(state, metadata), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_FALSE(publisher.isFresh(std::chrono::milliseconds(100)));

    publisher.reset();
    EXPECT_FALSE(publisher.hasPublication());
    EXPECT_FALSE(publisher.getLatestPublication().has_value());
}

TEST(AircraftStatePublisherTest, DoesNotTreatFutureSimulationTimeAsFresh) {
    AircraftStatePublisher publisher;
    AircraftState state;
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp = std::chrono::steady_clock::now() +
                      std::chrono::seconds(1);
    state.oldest_contributing_sample = state.timestamp;

    SensorFusionMetadata metadata;
    metadata.valid = true;
    metadata.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    metadata.quality_factor = 1.0;
    metadata.confidence = 1.0;
    metadata.fusion_time = state.timestamp;

    EXPECT_EQ(publisher.publish(state, metadata), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_FALSE(publisher.isFresh(std::chrono::milliseconds(100)));
}

TEST(AircraftStatePublisherTest, RejectsInputAtTheAgeDeadline) {
    RecordProperty("requirements", "PR-SIF-04 FR-SIF-08");
    AircraftStatePublisher publisher;
    AircraftState state;
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp = std::chrono::steady_clock::now() -
                      AircraftStatePublisher::maximum_control_state_age;
    state.oldest_contributing_sample = state.timestamp;

    SensorFusionMetadata metadata;
    metadata.valid = true;
    metadata.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    metadata.quality_factor = 1.0;
    metadata.confidence = 1.0;
    metadata.fusion_time = state.timestamp;

    EXPECT_EQ(publisher.publish(state, metadata), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_FALSE(publisher.hasPublication());
}

// Test sensor interface initialization
TEST_F(SensorInterfaceTest, Initialization) {
    // All sensors should be valid
    EXPECT_EQ(sensor_interface->getValidAirDataSensorCount(), 2);
    EXPECT_EQ(sensor_interface->getValidInertialSensorCount(), 2);
    
    // Built-in tests should pass
    EXPECT_TRUE(sensor_interface->runBuiltInTests());
}

TEST_F(SensorInterfaceTest, PeriodicBITStartsAndRunsAfterInitialization) {
    auto& periodic_bit = sensor_interface->getPeriodicBIT();
    ASSERT_TRUE(periodic_bit.isPeriodicTestingActive());

    SensorPeriodicBIT::TestSchedule schedule;
    schedule.test_type = SensorPeriodicBIT::PeriodicTestType::CONNECTIVITY_CHECK;
    schedule.interval = std::chrono::milliseconds(100);
    schedule.enabled = true;
    schedule.priority = 10;
    schedule.run_in_flight = true;
    schedule.run_on_ground = true;
    schedule.last_run = std::chrono::steady_clock::now();
    schedule.next_scheduled = schedule.last_run;
    ASSERT_EQ(StatusCode::OK, periodic_bit.configureTestSchedule(schedule));

    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(500);
    while (periodic_bit.getPerformanceMetrics().total_tests_executed == 0 &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    EXPECT_GT(periodic_bit.getPerformanceMetrics().total_tests_executed, 0);
}

// Test sensor interface update with all sensors valid
TEST_F(SensorInterfaceTest, UpdateWithValidSensors) {
    // Update sensor interface
    EXPECT_EQ(sensor_interface->update(), StatusCode::OK);
    
    // Get sensor data
    SensorData data = sensor_interface->getSensorData();
    
    // All validity flags should be set
    EXPECT_TRUE(data.airspeed_valid);
    EXPECT_TRUE(data.altitude_valid);
    EXPECT_TRUE(data.attitude_valid);
    EXPECT_TRUE(data.aoa_valid);
    EXPECT_TRUE(data.rates_valid);
    
    // Values should be averages of the two sensors
    EXPECT_DOUBLE_EQ(data.state.airspeed, 250.0);
    EXPECT_DOUBLE_EQ(data.state.altitude, 10000.0);
    EXPECT_DOUBLE_EQ(data.state.attitude.pitch, 2.5);
    EXPECT_DOUBLE_EQ(data.state.attitude.roll, 0.0);
    EXPECT_DOUBLE_EQ(data.state.attitude.yaw, 45.0);
    EXPECT_DOUBLE_EQ(data.state.heading, 45.0);
    EXPECT_DOUBLE_EQ(data.state.angle_of_attack, 2.0);
}

TEST(SensorInterfaceVotingTest, UsesTriplexVoteForDriverAggregation) {
    SensorInterface sensor_interface;

    auto air_data_sensor1 = std::make_unique<MockAirDataSensor>("Air Data 1", true);
    auto air_data_sensor2 = std::make_unique<MockAirDataSensor>("Air Data 2", true);
    auto air_data_sensor3 = std::make_unique<MockAirDataSensor>("Air Data 3", true);
    air_data_sensor1->setAirspeed(250.0);
    air_data_sensor2->setAirspeed(251.0);
    air_data_sensor3->setAirspeed(450.0);
    air_data_sensor1->setAngleOfAttack(2.0);
    air_data_sensor2->setAngleOfAttack(2.1);
    air_data_sensor3->setAngleOfAttack(20.0);

    ASSERT_EQ(sensor_interface.addAirDataSensor(std::move(air_data_sensor1)),
              StatusCode::OK);
    ASSERT_EQ(sensor_interface.addAirDataSensor(std::move(air_data_sensor2)),
              StatusCode::OK);
    ASSERT_EQ(sensor_interface.addAirDataSensor(std::move(air_data_sensor3)),
              StatusCode::OK);
    ASSERT_EQ(sensor_interface.addInertialSensor(
                  std::make_unique<MockInertialSensor>("Inertial 1", true)),
              StatusCode::OK);
    ASSERT_EQ(sensor_interface.addInertialSensor(
                  std::make_unique<MockInertialSensor>("Inertial 2", true)),
              StatusCode::OK);

    ASSERT_EQ(sensor_interface.initialize(), StatusCode::OK);
    ASSERT_EQ(sensor_interface.update(), StatusCode::OK);

    const SensorData data = sensor_interface.getSensorData();
    EXPECT_TRUE(data.airspeed_valid);
    EXPECT_NEAR(data.state.airspeed, 250.5, 0.1);
    EXPECT_TRUE(data.fusion_metadata.valid);
    EXPECT_FALSE(data.fusion_metadata.source_id.empty());
    EXPECT_NE(std::find(data.fusion_metadata.contributing_sources.begin(),
                        data.fusion_metadata.contributing_sources.end(),
                        "Air Data 1"),
              data.fusion_metadata.contributing_sources.end());
    EXPECT_NE(std::find(data.fusion_metadata.contributing_sources.begin(),
                        data.fusion_metadata.contributing_sources.end(),
                        "Air Data 2"),
              data.fusion_metadata.contributing_sources.end());
    EXPECT_NE(std::find(data.fusion_metadata.rejected_sources.begin(),
                        data.fusion_metadata.rejected_sources.end(),
                        "Air Data 3"),
              data.fusion_metadata.rejected_sources.end());
    EXPECT_EQ(std::find(data.fusion_metadata.contributing_sources.begin(),
                        data.fusion_metadata.contributing_sources.end(),
                        "Air Data 3"),
              data.fusion_metadata.contributing_sources.end());
    EXPECT_GT(data.fusion_metadata.quality_factor, 0.0);
    EXPECT_GT(data.fusion_metadata.confidence, 0.0);
    EXPECT_TRUE(data.state.sensor_status.aoa_primary_reading_available);
    EXPECT_TRUE(data.state.sensor_status.aoa_secondary_reading_available);
    EXPECT_TRUE(data.state.sensor_status.aoa_tertiary_reading_available);
    EXPECT_TRUE(data.state.sensor_status.aoa_primary_valid);
    EXPECT_TRUE(data.state.sensor_status.aoa_secondary_valid);
    EXPECT_FALSE(data.state.sensor_status.aoa_tertiary_valid);
    EXPECT_DOUBLE_EQ(data.state.sensor_status.aoa_tertiary_deg, 20.0);
}

TEST(SensorVotingAlgorithmsTest, RejectsAnUnresolvedPairAndKeepsAnInvalidSourceOut) {
    SensorVotingAlgorithms voter;
    SensorVotingAlgorithms::VotingConfiguration config;
    ASSERT_EQ(voter.initialize(config), StatusCode::OK);

    SensorMeasurement first;
    first.sensor_id = "FIRST";
    first.value = 200.0;
    first.health = SensorHealth::HEALTHY;
    first.timestamp = std::chrono::steady_clock::now();
    first.quality_factor = 1.0;
    first.is_valid = true;
    SensorMeasurement second = first;
    second.sensor_id = "SECOND";
    second.value = 230.0;

    const auto disagreement = voter.adaptiveVoting(
        {first, second}, RedundancyLevel::DUPLEX);
    EXPECT_TRUE(disagreement.valid_sensors.empty());
    EXPECT_EQ(disagreement.rejected_sensors,
              (std::vector<std::string>{"FIRST", "SECOND"}));
    EXPECT_FALSE(disagreement.rejection_reason.empty());

    second.is_valid = false;
    second.health = SensorHealth::FAILED;
    const auto identified_failure = voter.adaptiveVoting(
        {first, second}, RedundancyLevel::DUPLEX);
    EXPECT_EQ(identified_failure.valid_sensors,
              std::vector<std::string>{"FIRST"});
    EXPECT_EQ(identified_failure.rejected_sensors,
              std::vector<std::string>{"SECOND"});
    EXPECT_DOUBLE_EQ(identified_failure.voted_value, first.value);
}

TEST(SensorVotingAlgorithmsTest, UsesSuppliedAbsoluteToleranceAndWrapsAngles) {
    SensorVotingAlgorithms voter;
    SensorVotingAlgorithms::VotingConfiguration config;
    ASSERT_EQ(voter.initialize(config), StatusCode::OK);

    SensorMeasurement first;
    first.sensor_id = "FIRST";
    first.value = 0.0;
    first.health = SensorHealth::HEALTHY;
    first.timestamp = std::chrono::steady_clock::now();
    first.quality_factor = 1.0;
    first.is_valid = true;
    SensorMeasurement second = first;
    second.sensor_id = "SECOND";
    second.value = 0.4;

    const auto agreement = voter.adaptiveVoting(
        {first, second}, RedundancyLevel::DUPLEX, 0.5);
    ASSERT_EQ(agreement.valid_sensors.size(), 2U);
    EXPECT_DOUBLE_EQ(agreement.voted_value, 0.2);
    EXPECT_TRUE(SensorVotingAlgorithms::angularMeasurementsAgreeWithinTolerance(
        359.5, 0.5, 1.0));
    EXPECT_FALSE(SensorVotingAlgorithms::angularMeasurementsAgreeWithinTolerance(
        359.5, 0.5, 0.999));
}

TEST(SensorInterfaceVotingTest, WithholdsAnUnresolvedDuplexField) {
    SensorInterface sensor_interface;
    auto first = std::make_unique<MockAirDataSensor>("Air Data First", true);
    auto second = std::make_unique<MockAirDataSensor>("Air Data Second", true);
    first->setAirspeed(215.0);
    second->setAirspeed(245.0);
    ASSERT_EQ(sensor_interface.addAirDataSensor(std::move(first)), StatusCode::OK);
    ASSERT_EQ(sensor_interface.addAirDataSensor(std::move(second)), StatusCode::OK);
    ASSERT_EQ(sensor_interface.addInertialSensor(
                  std::make_unique<MockInertialSensor>("Inertial First", true)),
              StatusCode::OK);
    ASSERT_EQ(sensor_interface.addInertialSensor(
                  std::make_unique<MockInertialSensor>("Inertial Second", true)),
              StatusCode::OK);
    ASSERT_EQ(sensor_interface.initialize(), StatusCode::OK);
    EXPECT_EQ(sensor_interface.update(), StatusCode::ERROR_SENSOR_FAILURE);

    const auto data = sensor_interface.getSensorData();
    EXPECT_FALSE(data.airspeed_valid);
    EXPECT_TRUE(data.fusion_metadata.unresolved_disagreement);
    EXPECT_TRUE(data.fusion_metadata.degraded);
    EXPECT_NE(data.state.airspeed, 230.0);
    EXPECT_TRUE(data.altitude_valid);
    EXPECT_TRUE(data.attitude_valid);
}

TEST_F(SensorInterfaceTest, PreservesIndividualDirectAoAReadingsAndValidity) {
    RecordProperty("requirements", "IR-SIF-03 IR-SIF-05 SR-SIF-06");
    air_data_sensor1_ptr->setValid(false);
    air_data_sensor1_ptr->setAngleOfAttack(7.0);
    air_data_sensor2_ptr->setAngleOfAttack(9.0);

    ASSERT_EQ(sensor_interface->update(), StatusCode::OK);

    const SensorData data = sensor_interface->getSensorData();
    ASSERT_TRUE(data.aoa_valid);
    const auto& status = data.state.sensor_status;
    EXPECT_EQ(status.aoa_primary_sensor_id, "Air Data 1");
    EXPECT_EQ(status.aoa_secondary_sensor_id, "Air Data 2");
    EXPECT_TRUE(status.aoa_primary_reading_available);
    EXPECT_TRUE(status.aoa_secondary_reading_available);
    EXPECT_FALSE(status.aoa_primary_valid);
    EXPECT_TRUE(status.aoa_secondary_valid);
    EXPECT_DOUBLE_EQ(status.aoa_primary_deg, 7.0);
    EXPECT_DOUBLE_EQ(status.aoa_secondary_deg, 9.0);
    EXPECT_EQ(status.aoa_primary_timestamp, air_data_sensor1_ptr->getLastUpdateTime());
    EXPECT_EQ(status.aoa_secondary_timestamp, air_data_sensor2_ptr->getLastUpdateTime());
    EXPECT_EQ(status.countValidPhysicalAoASensors(), 1);
    EXPECT_DOUBLE_EQ(data.state.angle_of_attack, 9.0);

    std::this_thread::sleep_until(status.aoa_secondary_timestamp +
        SensorInterface::MAX_BUS_SOURCE_AGE + std::chrono::milliseconds(1));
    const auto stale = sensor_interface->getSensorData();
    EXPECT_FALSE(stale.aoa_valid);
    EXPECT_FALSE(stale.state.sensor_status.aoa_primary_reading_available);
    EXPECT_FALSE(stale.state.sensor_status.aoa_secondary_reading_available);
    EXPECT_TRUE(stale.state.sensor_status.all_aoa_invalid);
}

TEST_F(SensorInterfaceTest, ExternalUpdatePublishesValidatedData) {
    SensorData input = createExternalSensorData();
    input.state.airspeed = 280.0;
    input.state.altitude = 12000.0;
    input.state.attitude.pitch = 4.0;
    input.state.heading = 123.0;

    ASSERT_EQ(sensor_interface->update(input), StatusCode::OK);

    const SensorData output = sensor_interface->getSensorData();
    EXPECT_DOUBLE_EQ(output.state.airspeed, 280.0);
    EXPECT_DOUBLE_EQ(output.airspeed_knots, 280.0);
    EXPECT_DOUBLE_EQ(output.state.altitude, 12000.0);
    EXPECT_DOUBLE_EQ(output.altitude_ft, 12000.0);
    EXPECT_DOUBLE_EQ(output.state.attitude.pitch, 4.0);
    EXPECT_DOUBLE_EQ(output.attitude.pitch, 4.0);
    EXPECT_DOUBLE_EQ(output.state.attitude.yaw, 45.0);
    EXPECT_DOUBLE_EQ(output.state.heading, 123.0);
}

TEST_F(SensorInterfaceTest, ExternalCrossValidationUsesTheCurrentCandidate) {
    SensorInterface::CrossSensorValidationConfig config;
    config.enableCorrelationAnalysis = false;
    config.enableAnomalyDetection = false;
    config.enableHealthPrediction = false;
    ASSERT_EQ(sensor_interface->initializeCrossSensorValidation(config), StatusCode::OK);

    SensorData input = createExternalSensorData();
    input.temperature_valid = true;
    input.state.temperature_c = -5.0;
    input.state.mach_number = 0.7;
    EXPECT_EQ(sensor_interface->update(input), StatusCode::ERROR_SENSOR_FAILURE);

    sensor_interface->setPhysicsValidationEnabled(
        autopilot::CrossSensorReasonablenessValidator::PhysicsRelationship::MACH_AIRSPEED_TEMPERATURE,
        false);
    EXPECT_EQ(sensor_interface->update(input), StatusCode::OK);
}

TEST_F(SensorInterfaceTest, ExpiredFrameCannotAdvanceTheDeliveryRate) {
    RecordProperty("requirements", "PR-SIF-01 PR-SIF-04");
    SensorData input = createExternalSensorData();
    input.timestamp = TimePoint{};
    EXPECT_EQ(sensor_interface->update(input), StatusCode::ERROR_TIMING_VIOLATION);
    input.timestamp = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    EXPECT_EQ(sensor_interface->update(input), StatusCode::ERROR_TIMING_VIOLATION);
    input.timestamp = std::chrono::steady_clock::now();
    input.state.oldest_contributing_sample = input.timestamp + std::chrono::milliseconds(1);
    EXPECT_EQ(sensor_interface->update(input), StatusCode::ERROR_TIMING_VIOLATION);
    input.state.oldest_contributing_sample = {};
    input.timestamp = std::chrono::steady_clock::now() -
        SensorInterface::MAX_RATE_SAMPLE_AGE;
    EXPECT_EQ(sensor_interface->update(input), StatusCode::ERROR_TIMING_VIOLATION);
    const auto metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_EQ(metrics.rate_monitor.total_updates, 0);
    EXPECT_GE(metrics.latency_monitor.current_latency_ms, SensorInterface::MAX_PIPELINE_LATENCY_MS);
}

TEST_F(SensorInterfaceTest, ProcessingRateRequiresFreshUniqueCompleteSensorData) {
    RecordProperty("requirements", "PR-SIF-01");
    SensorData input = createExternalSensorData();
    input.timestamp = std::chrono::steady_clock::now() - std::chrono::milliseconds(10);
    ASSERT_EQ(sensor_interface->update(input), StatusCode::OK);
    auto metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_EQ(metrics.rate_monitor.total_updates, 1);
    EXPECT_FALSE(metrics.timing_compliance);

    input.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(sensor_interface->update(input), StatusCode::OK);
    metrics = sensor_interface->getPerformanceMetrics();
    ASSERT_EQ(metrics.rate_monitor.total_updates, 2);
    EXPECT_GE(metrics.current_update_rate_hz, SensorInterface::MIN_UPDATE_RATE_HZ);
    EXPECT_TRUE(metrics.timing_compliance);

    SensorInterface::InputValidationResult decision;
    ASSERT_EQ(sensor_interface->update(input, &decision), StatusCode::OK);
    EXPECT_EQ(sensor_interface->getPerformanceMetrics().rate_monitor.total_updates, 2);

    SensorData invalid_input = input;
    invalid_input.timestamp = std::chrono::steady_clock::now();
    invalid_input.state.airspeed = 600.0;
    ASSERT_EQ(sensor_interface->update(invalid_input, &decision), StatusCode::OK);
    EXPECT_FALSE(decision.current_airspeed_accepted);
    EXPECT_EQ(sensor_interface->getPerformanceMetrics().rate_monitor.total_updates, 2);

    input.aoa_valid = false;
    for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        input.timestamp = std::chrono::steady_clock::now();
        input.state.airspeed += 0.1;
        ASSERT_EQ(sensor_interface->update(input, &decision), StatusCode::OK);
        EXPECT_TRUE(decision.current_airspeed_accepted);
        EXPECT_FALSE(decision.current_control_inputs_accepted);
        EXPECT_TRUE(decision.data.airspeed_valid);
        EXPECT_DOUBLE_EQ(decision.data.state.airspeed, input.state.airspeed);
        EXPECT_EQ(sensor_interface->getPerformanceMetrics().rate_monitor.total_updates, 2);
    }
    metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_DOUBLE_EQ(metrics.current_update_rate_hz, 0.0);
    EXPECT_FALSE(metrics.timing_compliance);

    input.aoa_valid = true;
    input.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(sensor_interface->update(input, &decision), StatusCode::OK);
    EXPECT_TRUE(decision.current_control_inputs_accepted);
    EXPECT_EQ(sensor_interface->getPerformanceMetrics().rate_monitor.total_updates, 3);
    EXPECT_FALSE(sensor_interface->getPerformanceMetrics().timing_compliance);

    input.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(sensor_interface->update(input, &decision), StatusCode::OK);
    metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_TRUE(decision.current_control_inputs_accepted);
    EXPECT_GE(metrics.current_update_rate_hz, SensorInterface::MIN_UPDATE_RATE_HZ);
    EXPECT_TRUE(metrics.timing_compliance);
}

TEST_F(SensorInterfaceTest, ExternalUpdateUsesRecentFallbackForInvalidField) {
    RecordProperty("requirements", "FR-SIF-07 DR-SP-04 PR-SIF-04");
    SensorInterface::InputValidationResult decision;
    const SensorData valid_input = createExternalSensorData();
    ASSERT_EQ(sensor_interface->update(valid_input, &decision), StatusCode::OK);
    ASSERT_TRUE(decision.current_control_inputs_accepted);
    ASSERT_TRUE(decision.current_airspeed_accepted);

    SensorData invalid_input = valid_input;
    invalid_input.timestamp = std::chrono::steady_clock::now();
    invalid_input.state.airspeed = 600.0;
    invalid_input.state.attitude.pitch = 95.0;

    ASSERT_EQ(sensor_interface->update(invalid_input, &decision), StatusCode::OK);
    EXPECT_FALSE(decision.current_control_inputs_accepted);
    EXPECT_FALSE(decision.current_airspeed_accepted);
    EXPECT_DOUBLE_EQ(decision.data.state.airspeed, valid_input.state.airspeed);

    const SensorData output = sensor_interface->getSensorData();
    EXPECT_DOUBLE_EQ(output.state.airspeed, valid_input.state.airspeed);
    EXPECT_DOUBLE_EQ(output.state.attitude.pitch, valid_input.state.attitude.pitch);
    EXPECT_EQ(output.state.oldest_contributing_sample, valid_input.timestamp);
    EXPECT_GE(output.state.sensor_degradation, 0.5);
    EXPECT_TRUE(output.fusion_metadata.valid);
    EXPECT_TRUE(output.fusion_metadata.degraded);
    EXPECT_FALSE(output.fusion_metadata.source_quality.empty());
    EXPECT_LE(output.fusion_metadata.quality_factor, 0.5);
}

TEST_F(SensorInterfaceTest, ExpiredAttitudeCannotSubstituteForARejectedReading) {
    RecordProperty("requirements", "DR-SIF-01 FR-SIF-07");
    const auto previous = createExternalSensorData();
    ASSERT_EQ(sensor_interface->update(previous), StatusCode::OK);
    std::this_thread::sleep_until(previous.timestamp + SensorInterface::MAX_BUS_SOURCE_AGE +
                                  std::chrono::milliseconds(1));

    auto current = createExternalSensorData();
    current.state.attitude.pitch = 95.0;
    SensorInterface::InputValidationResult decision;
    EXPECT_EQ(sensor_interface->update(current, &decision), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_FALSE(decision.current_control_inputs_accepted);
    EXPECT_FALSE(decision.data.attitude_valid);
}

TEST_F(SensorInterfaceTest, ExternalUpdateRejectsInvalidDataWithoutFallback) {
    RecordProperty("requirements", "FR-SIF-07");
    SensorData invalid_input = createExternalSensorData();
    invalid_input.state.attitude.pitch = 95.0;

    SensorInterface::InputValidationResult decision;
    EXPECT_EQ(sensor_interface->update(invalid_input, &decision), StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(decision.current_control_inputs_accepted);
    EXPECT_FALSE(decision.current_airspeed_accepted);
    EXPECT_FALSE(sensor_interface->getSensorData().attitude_valid);
}

TEST_F(SensorInterfaceTest, UnresolvedDisagreementCannotRestorePreviousField) {
    RecordProperty("requirements", "FR-SIF-07 SR-SIF-06");
    SensorInterface::InputValidationResult decision;
    SensorData valid_input = createExternalSensorData();
    ASSERT_EQ(sensor_interface->update(valid_input, &decision), StatusCode::OK);
    ASSERT_TRUE(decision.current_control_inputs_accepted);
    ASSERT_TRUE(decision.data.aoa_valid);

    SensorData unresolved = createExternalSensorData();
    unresolved.timestamp = std::chrono::steady_clock::now();
    unresolved.aoa_valid = false;
    unresolved.fusion_metadata.unresolved_disagreement = true;
    unresolved.state.sensor_status.all_aoa_invalid = false;
    ASSERT_EQ(sensor_interface->update(unresolved, &decision), StatusCode::OK);

    EXPECT_FALSE(decision.current_control_inputs_accepted);
    EXPECT_FALSE(decision.data.aoa_valid);
    EXPECT_TRUE(decision.data.fusion_metadata.unresolved_disagreement);
    EXPECT_FALSE(sensor_interface->getSensorData().aoa_valid);
}

// Test sensor interface with one failed air data sensor
TEST_F(SensorInterfaceTest, UpdateWithOneFailedAirDataSensor) {
    // Make one air data sensor invalid
    air_data_sensor1_ptr->setValid(false);
    
    // Update should still succeed with one valid sensor
    EXPECT_EQ(sensor_interface->update(), StatusCode::OK);
    
    // Check that only one air data sensor is valid
    EXPECT_EQ(sensor_interface->getValidAirDataSensorCount(), 1);
    
    // Get sensor data
    SensorData data = sensor_interface->getSensorData();
    
    // Air data should still be valid from the other sensor
    EXPECT_TRUE(data.airspeed_valid);
    EXPECT_TRUE(data.altitude_valid);
    EXPECT_TRUE(data.aoa_valid);
    
    // Value should come from the second sensor
    EXPECT_DOUBLE_EQ(data.state.airspeed, 250.0);
    EXPECT_DOUBLE_EQ(data.state.altitude, 10000.0);
    EXPECT_DOUBLE_EQ(data.state.angle_of_attack, 2.0);
}

// Test sensor interface with all failed sensors of one type
TEST_F(SensorInterfaceTest, UpdateWithAllFailedSensorsOfOneType) {
    // Make both air data sensors invalid
    air_data_sensor1_ptr->setValid(false);
    air_data_sensor2_ptr->setValid(false);
    
    // Update should fail with no valid air data sensors
    EXPECT_EQ(sensor_interface->update(), StatusCode::ERROR_SENSOR_FAILURE);
    
    // Check that no air data sensors are valid
    EXPECT_EQ(sensor_interface->getValidAirDataSensorCount(), 0);
    
    // Built-in tests should fail
    EXPECT_FALSE(sensor_interface->runBuiltInTests());
}

// Test sensor interface validation logic
TEST_F(SensorInterfaceTest, SensorDataValidation) {
    // Set unreasonable values in one sensor
    air_data_sensor1_ptr->setAirspeed(600.0);  // Out of range (40-500 knots)
    
    // Update should fail due to validation
    EXPECT_EQ(sensor_interface->update(), StatusCode::ERROR_SENSOR_FAILURE);
    
    // Reset to valid value
    air_data_sensor1_ptr->setAirspeed(250.0);
    
    // Try another invalid value
    air_data_sensor1_ptr->setAngleOfAttack(35.0);  // Out of range (-20 to +30 degrees)
    
    // Update should fail due to validation
    EXPECT_EQ(sensor_interface->update(), StatusCode::ERROR_SENSOR_FAILURE);
}

TEST_F(SensorInterfaceTest, RejectedDirectValuesDoNotBecomeTheRateReference) {
    RecordProperty("requirements", "DR-SIF-01 FR-SIF-06");
    ASSERT_EQ(sensor_interface->update(), StatusCode::OK);
    air_data_sensor1_ptr->setAirspeed(350.0);
    air_data_sensor2_ptr->setAirspeed(350.0);
    EXPECT_EQ(sensor_interface->update(), StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_EQ(sensor_interface->update(), StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_DOUBLE_EQ(sensor_interface->getSensorData().state.airspeed, 250.0);

    air_data_sensor1_ptr->setAirspeed(250.0);
    air_data_sensor2_ptr->setAirspeed(250.0);
    EXPECT_EQ(sensor_interface->update(), StatusCode::OK);
}

TEST_F(SensorInterfaceTest, DirectProcessingRateUsesFreshDriverAcquisitions) {
    RecordProperty("requirements", "PR-SIF-01");

    ASSERT_EQ(sensor_interface->update(), StatusCode::OK);
    const auto initial = sensor_interface->getAllSensorsAsSharedPtrs();
    ASSERT_FALSE(initial.empty());
    EXPECT_DOUBLE_EQ(initial.front()->getSensorData().updateRate, 0.0);
    auto data = sensor_interface->getSensorData();
    ASSERT_NE(data.state.oldest_contributing_sample, TimePoint{});
    EXPECT_LE(data.state.oldest_contributing_sample, data.timestamp);
    EXPECT_EQ(data.state.timestamp, data.timestamp);
    EXPECT_EQ(sensor_interface->getPerformanceMetrics().rate_monitor.total_updates, 1);

    ASSERT_EQ(sensor_interface->update(), StatusCode::OK);
    const auto metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_EQ(metrics.rate_monitor.total_updates, 2);
    EXPECT_GE(metrics.current_update_rate_hz, SensorInterface::MIN_UPDATE_RATE_HZ);
    EXPECT_TRUE(metrics.timing_compliance);
    const auto active = sensor_interface->getAllSensorsAsSharedPtrs();
    ASSERT_FALSE(active.empty());
    EXPECT_GE(active.front()->getSensorData().updateRate, SensorInterface::MIN_UPDATE_RATE_HZ);
}

// Test that sensor interface processing can sustain the required 40Hz rate.
TEST_F(SensorInterfaceTest, Formal40HzRateValidation) {
    const int num_updates = 50;
    const auto measurement_start = std::chrono::steady_clock::now();
    
    for (int i = 0; i < num_updates; ++i) {
        auto start_time = std::chrono::steady_clock::now();
        EXPECT_EQ(sensor_interface->update(), StatusCode::OK);
        auto end_time = std::chrono::steady_clock::now();
        
        auto processing_time = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        EXPECT_LT(processing_time, 10.0) << "Single update took " << processing_time
                                         << "ms, may prevent 40Hz rate achievement";
    }

    const double measured_rate_hz = num_updates /
        std::chrono::duration<double>(std::chrono::steady_clock::now() - measurement_start).count();
    EXPECT_GE(measured_rate_hz, 40.0) << "Measured sensor processing rate below 40Hz";
    
    // Verify rate compliance metrics
    auto metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_GE(metrics.current_update_rate_hz, 40.0) << "Failed to maintain minimum 40Hz rate";
    EXPECT_TRUE(metrics.timing_compliance) << "Timing compliance check failed";
    
    // Generate and validate compliance report
    auto report = sensor_interface->generateTimingComplianceReport();
    EXPECT_TRUE(report.rate_compliant) << "Formal rate compliance validation failed";
    EXPECT_GE(report.min_achieved_rate_hz, 40.0) << "Minimum achieved rate below requirement";
    EXPECT_EQ(report.total_rate_violations, 0) << "Rate violations detected: " << report.total_rate_violations;
}

TEST_F(SensorInterfaceTest, RateValidationUsesUpdateCadence) {
    for (int i = 0; i < 4; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(35));
        const auto update_start = std::chrono::steady_clock::now();
        sensor_interface->update();
        const auto processing_time = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - update_start).count();
        EXPECT_LT(processing_time, 25.0);
    }

    const auto metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_LT(metrics.current_update_rate_hz, SensorInterface::MIN_UPDATE_RATE_HZ);
    EXPECT_GE(metrics.rate_monitor.rate_violations, 3);
    EXPECT_FALSE(metrics.timing_compliance);
}

TEST_F(SensorInterfaceTest, SingleLateUpdateDoesNotTripCadenceFault) {
    ASSERT_EQ(sensor_interface->update(), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(26));

    EXPECT_EQ(sensor_interface->update(), StatusCode::OK);

    const auto metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_EQ(metrics.rate_monitor.rate_violations, 1);
    EXPECT_TRUE(metrics.rate_monitor.rate_compliant);
    EXPECT_TRUE(metrics.timing_compliance);
}

TEST_F(SensorInterfaceTest, SensorTimingMonitorUsesReadStartCadence) {
    auto& validator = SensorTimingValidation::getInstance();
    const std::string sensor_id = "sensor_timing_cadence_test";
    ASSERT_EQ(validator.registerSensor(sensor_id, "test"), StatusCode::OK);

    const auto start = std::chrono::steady_clock::now();
    const auto record_sample = [&](std::chrono::steady_clock::time_point read_start) {
        SensorTimingValidation::SensorTimingMeasurement measurement{};
        measurement.sensor_id = sensor_id;
        measurement.read_start_time = read_start;
        measurement.validation_start_time = read_start + std::chrono::microseconds(200);
        measurement.processing_end_time = read_start + std::chrono::milliseconds(1);
        measurement.loop_end_time = read_start + std::chrono::milliseconds(2);
        measurement.sensor_read_time_ms = 0.2;
        measurement.validation_time_ms = 0.8;
        measurement.processing_time_ms = 1.0;
        measurement.total_pipeline_latency_ms = 1.0;
        measurement.loop_delay_ms = 2.0;
        return validator.recordMeasurement(measurement);
    };

    ASSERT_EQ(record_sample(start), StatusCode::OK);
    ASSERT_EQ(record_sample(start + std::chrono::milliseconds(30)), StatusCode::OK);

    const auto stats = validator.getSensorStatistics(sensor_id);
    ASSERT_FALSE(stats.recent_measurements.empty());
    EXPECT_LT(stats.recent_measurements.back().processing_time_ms, 25.0);
    EXPECT_NEAR(stats.recent_measurements.back().update_period_ms, 30.0, 0.001);
    EXPECT_LT(stats.current_rate_hz, SensorTimingValidation::MIN_SENSOR_UPDATE_RATE_HZ);
    EXPECT_EQ(stats.rate_violations, 1);
}

TEST_F(SensorInterfaceTest, DirectRateValidationAdvancesItsTimestamp) {
    auto& validator = SensorTimingValidation::getInstance();
    const std::string sensor_id = "sensor_direct_cadence_test";
    ASSERT_EQ(validator.registerSensor(sensor_id, "test"), StatusCode::OK);

    const auto start = std::chrono::steady_clock::now();
    EXPECT_TRUE(validator.validateUpdateRate(sensor_id, start));
    EXPECT_FALSE(validator.validateUpdateRate(
        sensor_id, start + std::chrono::milliseconds(30)));
    EXPECT_TRUE(validator.validateUpdateRate(
        sensor_id, start + std::chrono::milliseconds(50)));
    EXPECT_FALSE(validator.validateUpdateRate(
        sensor_id, start + std::chrono::milliseconds(50)));
    EXPECT_TRUE(validator.validateUpdateRate(
        sensor_id, start + std::chrono::milliseconds(70)));
}

// Test end-to-end pipeline latency verification per DO-178C Section 3.2  
TEST_F(SensorInterfaceTest, FormalPipelineLatencyVerification) {
    // DO-178C Section 3.2 requires end-to-end pipeline latency < 50ms
    
    const int num_measurements = 100;
    std::vector<double> latencies;
    
    for (int i = 0; i < num_measurements; ++i) {
        auto start_time = std::chrono::steady_clock::now();
        
        // Perform complete sensor update cycle
        EXPECT_EQ(sensor_interface->update(), StatusCode::OK);
        
        auto end_time = std::chrono::steady_clock::now();
        auto latency = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        latencies.push_back(latency);
        
        // Each individual measurement must meet requirement
        EXPECT_LT(latency, 50.0) << "Pipeline latency violation: " << latency 
                                 << "ms exceeds 50ms requirement (measurement " << i+1 << ")";
    }
    
    // Statistical analysis for certification evidence
    double max_latency = *std::max_element(latencies.begin(), latencies.end());
    double sum = std::accumulate(latencies.begin(), latencies.end(), 0.0);
    double avg_latency = sum / latencies.size();
    
    // Verify latency compliance metrics
    auto metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_LT(metrics.max_pipeline_latency_ms, 50.0) << "Maximum recorded latency exceeds requirement";
    EXPECT_LT(metrics.avg_pipeline_latency_ms, 40.0) << "Average latency should be well below limit";
    EXPECT_TRUE(metrics.timing_compliance) << "Timing compliance check failed";
    
    // Generate and validate compliance report
    auto report = sensor_interface->generateTimingComplianceReport();
    EXPECT_TRUE(report.latency_compliant) << "Formal latency compliance validation failed";
    EXPECT_LT(report.max_achieved_latency_ms, 50.0) << "Maximum achieved latency exceeds requirement";
    EXPECT_EQ(report.total_latency_violations, 0) << "Latency violations detected: " << report.total_latency_violations;
    
    std::cout << "Pipeline Latency Statistics (n=" << num_measurements << "):" << std::endl;
    std::cout << "  Max: " << max_latency << "ms, Avg: " << avg_latency << "ms" << std::endl;
    std::cout << "  Compliance: " << (report.overall_compliant ? "PASS" : "FAIL") << std::endl;
}

// Test sensor accuracy validation per DO-178C Section 3.2
TEST_F(SensorInterfaceTest, SensorAccuracyValidation) {
    // DO-178C Section 3.2 requires ±3 knots airspeed and ±10m GPS accuracy
    
    // Set reference values
    air_data_sensor1_ptr->setAirspeed(250.0);
    air_data_sensor2_ptr->setAirspeed(252.0); // Within ±3 knots tolerance
    
    EXPECT_EQ(sensor_interface->update(), StatusCode::OK);
    
    auto data = sensor_interface->getSensorData();
    
    // Test accuracy validation with reference data
    SensorData reference_data = data;
    reference_data.state.airspeed = 253.0;
    reference_data.fusion_metadata = SensorFusionMetadata{};
    reference_data.fusion_metadata.source_id = "DIRECT_REFERENCE";
    prepareSensorFusionMetadata(reference_data, "DIRECT_REFERENCE");
    
    bool accuracy_ok = sensor_interface->validateSensorAccuracy(data, &reference_data);
    EXPECT_TRUE(accuracy_ok) << "Sensor accuracy validation failed within tolerance";
    EXPECT_EQ(sensor_interface->getPerformanceMetrics().accuracy_reference_source_id,
              "DIRECT_REFERENCE");
    
    // Test with out-of-tolerance values
    reference_data.state.airspeed = 255.0;
    accuracy_ok = sensor_interface->validateSensorAccuracy(data, &reference_data);
    EXPECT_FALSE(accuracy_ok) << "Sensor accuracy validation should fail outside tolerance";
}

TEST_F(SensorInterfaceTest, AirspeedAccuracyRequiresIndependentFreshReference) {
    RecordProperty("requirements", "PR-SIF-02 VR-SIF-03");
    SensorData measured = createExternalSensorData();
    measured.state.airspeed = measured.airspeed_knots = 160.0;
    SensorData reference = measured;
    reference.state.airspeed = reference.airspeed_knots = 150.0;
    reference.fusion_metadata.source_id = "REFERENCE_TEST_INSTRUMENT";
    prepareSensorFusionMetadata(reference, "REFERENCE_TEST_INSTRUMENT");

    EXPECT_FALSE(sensor_interface->validateSensorAccuracy(measured, &reference));
    auto metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_TRUE(metrics.airspeed_accuracy_measurement_available);
    EXPECT_EQ(metrics.accuracy_reference_status,
              SensorAccuracyValidation::ReferenceStatus::VALID);
    EXPECT_DOUBLE_EQ(metrics.max_airspeed_error_knots, 10.0);

    EXPECT_TRUE(sensor_interface->validateSensorAccuracy(measured, nullptr));
    metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_FALSE(metrics.airspeed_accuracy_measurement_available);
    EXPECT_EQ(metrics.accuracy_reference_status,
              SensorAccuracyValidation::ReferenceStatus::UNAVAILABLE);
    EXPECT_FALSE(metrics.accuracy_compliance);
    EXPECT_FALSE(sensor_interface->enforceAirspeedAccuracyValidation(measured));

    reference.timestamp = std::chrono::steady_clock::now() -
                          std::chrono::milliseconds(60);
    EXPECT_TRUE(sensor_interface->validateSensorAccuracy(measured, &reference));
    metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_FALSE(metrics.airspeed_accuracy_measurement_available);
    EXPECT_EQ(metrics.accuracy_reference_status,
              SensorAccuracyValidation::ReferenceStatus::STALE);
    EXPECT_FALSE(metrics.accuracy_compliance);
}

TEST_F(SensorInterfaceTest, PreservesAttitudeValidationWithoutAirspeedReference) {
    RecordProperty("requirements", "PR-SIF-02 VR-SIF-03");
    SensorData measured = createExternalSensorData();
    SensorData reference = measured;
    reference.airspeed_valid = false;
    reference.fusion_metadata.source_id = "REFERENCE_TEST_INSTRUMENT";
    reference.state.attitude.roll = measured.state.attitude.roll + 1.0;
    prepareSensorFusionMetadata(reference, "REFERENCE_TEST_INSTRUMENT");

    EXPECT_FALSE(sensor_interface->validateSensorAccuracy(measured, &reference));
    const auto metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_EQ(metrics.accuracy_reference_status,
              SensorAccuracyValidation::ReferenceStatus::VALID);
    EXPECT_FALSE(metrics.airspeed_accuracy_measurement_available);
    EXPECT_FALSE(metrics.accuracy_compliance);
    EXPECT_TRUE(metrics.reference_accuracy_measurement_available);
    EXPECT_EQ(metrics.reference_accuracy_validation_count, 1U);
}

TEST_F(SensorInterfaceTest, ExternalInputEstablishesReferenceAccuracyCompliance) {
    const SensorData input = createExternalSensorData();
    SensorData reference = input;
    reference.fusion_metadata.source_id = "REFERENCE_TEST_INSTRUMENT";
    prepareSensorFusionMetadata(reference, "REFERENCE_TEST_INSTRUMENT");

    ASSERT_EQ(sensor_interface->update(input, reference), StatusCode::OK);

    const auto metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_TRUE(metrics.reference_accuracy_measurement_available);
    EXPECT_TRUE(metrics.reference_accuracy_compliance);
    EXPECT_TRUE(metrics.accuracy_compliance);
    EXPECT_EQ(metrics.reference_accuracy_validation_count, 1U);
    EXPECT_EQ(metrics.reference_accuracy_violation_count, 0U);
    EXPECT_EQ(metrics.accuracy_reference_source_id, "REFERENCE_TEST_INSTRUMENT");
}

TEST_F(SensorInterfaceTest, ExternalInputRejectsReferenceAccuracyViolation) {
    const SensorData input = createExternalSensorData();
    SensorData reference = input;
    reference.fusion_metadata.source_id = "REFERENCE_TEST_INSTRUMENT";
    reference.state.airspeed = input.state.airspeed + 4.0;
    prepareSensorFusionMetadata(reference, "REFERENCE_TEST_INSTRUMENT");

    EXPECT_EQ(sensor_interface->update(input, reference), StatusCode::ERROR_SENSOR_FAILURE);

    const auto metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_EQ(metrics.rate_monitor.total_updates, 0U);
    EXPECT_FALSE(metrics.airspeed_accuracy_compliance);
    EXPECT_TRUE(metrics.reference_accuracy_measurement_available);
    EXPECT_FALSE(metrics.reference_accuracy_compliance);
    EXPECT_FALSE(metrics.accuracy_compliance);
    EXPECT_EQ(metrics.reference_accuracy_validation_count, 1U);
    EXPECT_EQ(metrics.reference_accuracy_violation_count, 1U);
    EXPECT_EQ(metrics.accuracy_reference_source_id, "REFERENCE_TEST_INSTRUMENT");
}

TEST_F(SensorInterfaceTest, ConfiguredReferenceAppliesToExternalInput) {
    const SensorData input = createExternalSensorData();
    SensorData reference = input;
    reference.fusion_metadata.source_id = "CONFIGURED_REFERENCE";
    prepareSensorFusionMetadata(reference, "CONFIGURED_REFERENCE");

    ASSERT_EQ(sensor_interface->setAccuracyReferenceData(
                  reference, "CONFIGURED_REFERENCE"),
              StatusCode::OK);
    EXPECT_TRUE(sensor_interface->hasAccuracyReferenceData());
    ASSERT_EQ(sensor_interface->update(input), StatusCode::OK);

    const auto metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_TRUE(metrics.reference_accuracy_measurement_available);
    EXPECT_TRUE(metrics.reference_accuracy_compliance);
    EXPECT_EQ(metrics.accuracy_reference_source_id, "CONFIGURED_REFERENCE");

    sensor_interface->clearAccuracyReferenceData();
    EXPECT_FALSE(sensor_interface->hasAccuracyReferenceData());
}

TEST_F(SensorInterfaceTest, ConfiguredReferenceRejectsDirectInputViolation) {
    ASSERT_EQ(sensor_interface->update(), StatusCode::OK);
    const SensorData previous_data = sensor_interface->getSensorData();

    SensorData reference = previous_data;
    reference.state.airspeed += 4.0;
    reference.fusion_metadata = SensorFusionMetadata{};
    reference.fusion_metadata.source_id = "CONFIGURED_REFERENCE";
    prepareSensorFusionMetadata(reference, "CONFIGURED_REFERENCE");
    ASSERT_EQ(sensor_interface->setAccuracyReferenceData(
                  reference, "CONFIGURED_REFERENCE"),
              StatusCode::OK);

    EXPECT_EQ(sensor_interface->update(), StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_DOUBLE_EQ(sensor_interface->getSensorData().state.airspeed,
                     previous_data.state.airspeed);
    const auto metrics = sensor_interface->getPerformanceMetrics();
    EXPECT_EQ(metrics.rate_monitor.total_updates, 1U);
    EXPECT_FALSE(metrics.reference_accuracy_compliance);
    EXPECT_EQ(metrics.reference_accuracy_violation_count, 1U);
}

TEST_F(SensorInterfaceTest, AggregateAccuracyUsesAllActiveReferenceFields) {
    SensorData measured = createExternalSensorData();
    measured.gps_valid = true;
    measured.state.position.latitude = 40.0;
    measured.state.position.longitude = -73.0;

    SensorData reference = measured;
    prepareSensorFusionMetadata(measured, "PITOT");
    prepareSensorFusionMetadata(reference, "INSTRUMENT");
    SensorAccuracyValidation validator;
    EXPECT_FALSE(validator.meetsAccuracyRequirements());
    EXPECT_FALSE(validator.getAccuracyStatus().airspeed_accurate);
    EXPECT_FALSE(validator.validateAllAccuracy(SensorData{}, &reference).overall_accurate);
    const auto circular = validator.validateAllAccuracy(measured, &measured);
    EXPECT_FALSE(circular.airspeed_reference_available);
    EXPECT_FALSE(circular.reference_based_compliance);
    auto status = validator.validateAllAccuracy(measured, &reference);

    EXPECT_TRUE(status.reference_data_available);
    EXPECT_TRUE(status.reference_based_compliance);
    EXPECT_TRUE(status.gps_reference_available);
    EXPECT_TRUE(status.roll_reference_available);
    EXPECT_TRUE(status.pitch_reference_available);
    EXPECT_TRUE(status.heading_reference_available);
    EXPECT_TRUE(status.aoa_reference_available);
    EXPECT_TRUE(status.overall_accurate);

    reference.state.angle_of_attack += 1.0;
    status = validator.validateAllAccuracy(measured, &reference);
    EXPECT_FALSE(status.reference_based_compliance);
    EXPECT_FALSE(status.aoa_accurate);
    EXPECT_FALSE(status.overall_accurate);
}

// Test DAL A redundancy compliance
TEST_F(SensorInterfaceTest, DALARedundancyCompliance) {
    // DAL A requires at least 2 independent sensors of each critical type
    
    // Initially should be compliant (2 air data + 2 inertial sensors)
    EXPECT_TRUE(sensor_interface->checkDALARedundancyCompliance()) << "Initial redundancy check failed";
    
    // Fail one air data sensor
    air_data_sensor1_ptr->setValid(false);
    EXPECT_EQ(sensor_interface->update(), StatusCode::OK); // Should still work with 1 sensor
    
    // Still compliant with 1 valid air data sensor (but barely)
    EXPECT_FALSE(sensor_interface->checkDALARedundancyCompliance()) << "Should fail redundancy with only 1 sensor";
    
    // Restore sensor
    air_data_sensor1_ptr->setValid(true);
    EXPECT_EQ(sensor_interface->update(), StatusCode::OK);
    EXPECT_TRUE(sensor_interface->checkDALARedundancyCompliance()) << "Should pass redundancy with 2 sensors";
}

// Test data fusion manager initialization
TEST_F(DataFusionManagerTest, Initialization) {
    // Both filters should be valid
    EXPECT_EQ(data_fusion_manager->getValidFilterCount(), 2);
    
    // Manager should be valid
    EXPECT_TRUE(data_fusion_manager->isValid());
}

// Test data fusion update with valid sensor data
TEST_F(DataFusionManagerTest, UpdateWithValidData) {
    // Create valid sensor data
    SensorData data = createValidSensorData();
    
    // Update data fusion
    EXPECT_EQ(data_fusion_manager->update(data), StatusCode::OK);
    
    // Get fused state
    AircraftState fused_state = data_fusion_manager->getFusedState();
    
    // Values should match input (since mock filter just copies state)
    EXPECT_DOUBLE_EQ(fused_state.airspeed, data.state.airspeed);
    EXPECT_DOUBLE_EQ(fused_state.altitude, data.state.altitude);
    EXPECT_DOUBLE_EQ(fused_state.attitude.pitch, data.state.attitude.pitch);
    EXPECT_DOUBLE_EQ(fused_state.attitude.roll, data.state.attitude.roll);
    EXPECT_DOUBLE_EQ(fused_state.attitude.yaw, data.state.attitude.yaw);
    EXPECT_DOUBLE_EQ(fused_state.heading, data.state.heading);
    EXPECT_DOUBLE_EQ(fused_state.angle_of_attack, data.state.angle_of_attack);
}

TEST_F(DataFusionManagerTest, RejectsGPSWhenReportedHorizontalAccuracyExceedsTolerance) {
    SensorData data = createValidSensorData();
    data.gps_valid = true;
    data.gps_latitude_deg = 47.6062;
    data.gps_longitude_deg = -122.3321;
    data.gps_horizontal_accuracy_valid = true;
    data.gps_horizontal_accuracy_meters =
        SensorAccuracyValidation::GPS_POSITION_ACCURACY_TOLERANCE_METERS + 0.1;

    ASSERT_EQ(data_fusion_manager->update(data), StatusCode::OK);

    EXPECT_FALSE(filter1_ptr->getLastInput().gps_valid);
    EXPECT_FALSE(filter2_ptr->getLastInput().gps_valid);
    const auto accuracy = data_fusion_manager->getGPSAccuracyStatus();
    EXPECT_TRUE(accuracy.gps_accuracy_measurement_available);
    EXPECT_TRUE(accuracy.gps_accuracy_input_valid);
    EXPECT_FALSE(accuracy.gps_position_accurate);
    EXPECT_DOUBLE_EQ(accuracy.gps_position_error_meters,
                     data.gps_horizontal_accuracy_meters);

    const auto metadata = data_fusion_manager->getFusedStateMetadata();
    EXPECT_TRUE(metadata.degraded);
    EXPECT_NE(std::find(metadata.rejected_sources.begin(),
                        metadata.rejected_sources.end(),
                        "GPS_POSITION"),
              metadata.rejected_sources.end());
}

TEST_F(DataFusionManagerTest, AcceptsGPSWithinReportedHorizontalAccuracyTolerance) {
    SensorData data = createValidSensorData();
    data.gps_valid = true;
    data.gps_latitude_deg = 47.6062;
    data.gps_longitude_deg = -122.3321;
    data.gps_horizontal_accuracy_valid = true;
    data.gps_horizontal_accuracy_meters =
        SensorAccuracyValidation::GPS_POSITION_ACCURACY_TOLERANCE_METERS;

    ASSERT_EQ(data_fusion_manager->update(data), StatusCode::OK);

    EXPECT_TRUE(filter1_ptr->getLastInput().gps_valid);
    EXPECT_TRUE(filter2_ptr->getLastInput().gps_valid);
    const auto accuracy = data_fusion_manager->getGPSAccuracyStatus();
    EXPECT_TRUE(accuracy.gps_accuracy_measurement_available);
    EXPECT_TRUE(accuracy.gps_accuracy_input_valid);
    EXPECT_TRUE(accuracy.gps_position_accurate);
}

TEST_F(DataFusionManagerTest, RejectsInaccurateGPSFromSynchronizedFusionInput) {
    SynchronizedSensorData synchronized_data;
    synchronized_data.sync_quality_acceptable = true;
    synchronized_data.sync_timestamp = std::chrono::steady_clock::now();
    synchronized_data.fused_data = createValidSensorData();
    synchronized_data.fused_data.gps_valid = true;
    synchronized_data.fused_data.gps_latitude_deg = 47.6062;
    synchronized_data.fused_data.gps_longitude_deg = -122.3321;
    synchronized_data.fused_data.gps_horizontal_accuracy_valid = true;
    synchronized_data.fused_data.gps_horizontal_accuracy_meters = 11.0;

    ASSERT_EQ(data_fusion_manager->updateWithSynchronizedData(synchronized_data),
              StatusCode::OK);

    EXPECT_FALSE(filter1_ptr->getLastInput().gps_valid);
    EXPECT_FALSE(filter2_ptr->getLastInput().gps_valid);
    EXPECT_FALSE(data_fusion_manager->getGPSAccuracyStatus().gps_position_accurate);
}

TEST_F(DataFusionManagerTest, PreservesFusionMetadataWithFusedState) {
    SensorData data = createValidSensorData();
    data.fusion_metadata.source_id = "AIR_DATA_PRIMARY";
    data.fusion_metadata.contributing_sources = {
        "AIR_DATA_PRIMARY", "INERTIAL_PRIMARY"};
    data.fusion_metadata.source_quality = {
        SensorSourceQuality{"AIR_DATA_PRIMARY", 0.82, true},
        SensorSourceQuality{"INERTIAL_PRIMARY", 0.91, true}};
    data.fusion_metadata.quality_factor = 0.82;
    data.fusion_metadata.confidence = 0.88;
    data.fusion_metadata.uncertainty = 0.15;
    data.fusion_metadata.valid = true;
    data.fusion_metadata.fusion_time = data.timestamp;

    ASSERT_EQ(data_fusion_manager->update(data), StatusCode::OK);

    const FusedStateSnapshot snapshot =
        data_fusion_manager->getFusedStateSnapshot();
    EXPECT_EQ(snapshot.metadata.source_id, "AIR_DATA_PRIMARY");
    EXPECT_EQ(snapshot.metadata.contributing_sources,
              data.fusion_metadata.contributing_sources);
    EXPECT_DOUBLE_EQ(snapshot.metadata.quality_factor, 0.82);
    EXPECT_DOUBLE_EQ(snapshot.metadata.confidence, 0.88);
    EXPECT_DOUBLE_EQ(snapshot.metadata.uncertainty, 0.15);
    EXPECT_TRUE(snapshot.metadata.valid);
    EXPECT_DOUBLE_EQ(data_fusion_manager->getFusedStateMetadata().quality_factor,
                     0.82);
}

// Test data fusion with one failed filter
TEST_F(DataFusionManagerTest, UpdateWithOneFailedFilter) {
    // Make one filter invalid
    filter1_ptr->setValid(false);
    
    // Create valid sensor data
    SensorData data = createValidSensorData();
    
    // Update should still succeed with one valid filter
    EXPECT_EQ(data_fusion_manager->update(data), StatusCode::OK);
    
    // Check filter count
    EXPECT_EQ(data_fusion_manager->getValidFilterCount(), 1);
    
    // Manager should still be valid
    EXPECT_TRUE(data_fusion_manager->isValid());
}

// Test data fusion with all failed filters
TEST_F(DataFusionManagerTest, UpdateWithAllFailedFilters) {
    // Make both filters invalid
    filter1_ptr->setValid(false);
    filter2_ptr->setValid(false);
    
    // Create valid sensor data
    SensorData data = createValidSensorData();
    
    // Update should fail with no valid filters
    EXPECT_EQ(data_fusion_manager->update(data), StatusCode::ERROR_GENERAL);
    
    // Check filter count
    EXPECT_EQ(data_fusion_manager->getValidFilterCount(), 0);
    
    // Manager should not be valid
    EXPECT_FALSE(data_fusion_manager->isValid());
}

TEST_F(DataFusionManagerTest, LateFiltersBlockPublicationAndReportTheirMeasuredDuration) {
    RecordProperty("requirements", "PR-SIF-04 FR-SIF-08 CR-PT-02");
    class LateFilter final : public MockDataFusionFilter {
    public:
        StatusCode update(const SensorData& data) override {
            std::this_thread::sleep_for(std::chrono::milliseconds(55));
            return MockDataFusionFilter::update(data);
        }
    };

    auto data = createValidSensorData();
    data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(data_fusion_manager->update(data), StatusCode::OK);
    const auto prior = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(prior.has_value());
    ASSERT_EQ(data_fusion_manager->addFilter(std::make_unique<LateFilter>()), StatusCode::OK);

    for (bool independent : {false, true}) {
        data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
        data.state.altitude += 1.0;
        ::testing::internal::CaptureStderr();
        const auto status = independent
            ? data_fusion_manager->updateWithIndependentSources({
                  {"A", data, true}, {"B", data, true}, {"C", data, true}})
            : data_fusion_manager->update(data);
        const auto diagnostic = ::testing::internal::GetCapturedStderr();
        EXPECT_EQ(status, StatusCode::ERROR_TIMING_VIOLATION);
        const std::string marker = "Input and filters ";
        const auto offset = diagnostic.find(marker);
        ASSERT_NE(offset, std::string::npos) << diagnostic;
        EXPECT_GE(std::stod(diagnostic.substr(offset + marker.size())), 55.0);
        const auto current = data_fusion_manager->getLatestPublishedState();
        ASSERT_TRUE(current.has_value());
        EXPECT_EQ(current->sequence_number, prior->sequence_number);
        EXPECT_EQ(current->published_at, prior->published_at);
        EXPECT_EQ(current->state.altitude, prior->state.altitude);
    }
}

TEST_F(DataFusionManagerTest, DirectFusionPreservesAndEnforcesOldestInputTime) {
    RecordProperty("requirements", "PR-SIF-04 FR-SIF-08");
    auto data = createValidSensorData();
    const auto timestamp = std::chrono::steady_clock::now();
    data.timestamp = data.state.timestamp = timestamp;
    data.state.oldest_contributing_sample = timestamp - std::chrono::milliseconds(30);

    ASSERT_EQ(data_fusion_manager->update(data), StatusCode::OK);
    const auto publication = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(publication.has_value());
    EXPECT_EQ(publication->state.timestamp, timestamp);
    EXPECT_EQ(publication->state.oldest_contributing_sample,
              data.state.oldest_contributing_sample);
    EXPECT_LT(publication->published_at - publication->state.oldest_contributing_sample,
              AircraftStatePublisher::maximum_control_state_age);

    data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
    data.state.oldest_contributing_sample =
        data.timestamp - AircraftStatePublisher::maximum_control_state_age;
    EXPECT_EQ(data_fusion_manager->update(data), StatusCode::ERROR_TIMING_VIOLATION);
    const auto held = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(held.has_value());
    EXPECT_EQ(held->sequence_number, publication->sequence_number);
}

TEST_F(DataFusionManagerTest, OldestInputAgeIncludesFusionProcessingTime) {
    RecordProperty("requirements", "PR-SIF-04 FR-SIF-08");
    class DelayedFilter final : public MockDataFusionFilter {
    public:
        StatusCode update(const SensorData& data) override {
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
            return MockDataFusionFilter::update(data);
        }
    };

    ASSERT_EQ(data_fusion_manager->addFilter(std::make_unique<DelayedFilter>()),
              StatusCode::OK);
    for (bool independent : {false, true}) {
        const auto now = std::chrono::steady_clock::now();
        auto older = makeIndependentInput("A", 3.0, now - std::chrono::milliseconds(32));
        const auto status = independent
            ? data_fusion_manager->updateWithIndependentSources({
                  older, makeIndependentInput("B", 3.0, now), makeIndependentInput("C", 3.0, now)})
            : data_fusion_manager->update(older.sensor_data);
        EXPECT_EQ(status, StatusCode::ERROR_TIMING_VIOLATION);
        EXPECT_FALSE(data_fusion_manager->getLatestPublishedState().has_value());
    }
}

TEST(DataFusionManagerDefaultConfigurationTest,
     UsesOnlyFreshAcceptedInputsForOldestPublicationTime) {
    RecordProperty("requirements", "PR-SIF-04 FR-SIF-06");
    DataFusionManager manager;
    ASSERT_EQ(manager.addFilter(std::make_unique<MockDataFusionFilter>()), StatusCode::OK);
    ASSERT_EQ(manager.addFilter(std::make_unique<MockDataFusionFilter>()), StatusCode::OK);
    ASSERT_EQ(manager.initialize(), StatusCode::OK);

    const auto timestamp = std::chrono::steady_clock::now();
    auto stale = makeIndependentInput("STALE", 2.9, timestamp);
    auto fresh = makeIndependentInput("FRESH", 3.0, timestamp);
    stale.sensor_data.state.oldest_contributing_sample = timestamp -
        AircraftStatePublisher::maximum_control_state_age - std::chrono::milliseconds(1);
    fresh.sensor_data.state.oldest_contributing_sample =
        timestamp - std::chrono::milliseconds(12);

    ASSERT_EQ(manager.updateWithIndependentSources({stale, fresh}), StatusCode::OK);
    const auto publication = manager.getLatestPublishedState();
    ASSERT_TRUE(publication.has_value());
    EXPECT_EQ(publication->metadata.contributing_sources,
              std::vector<std::string>{"FRESH"});
    EXPECT_EQ(publication->state.timestamp, timestamp);
    EXPECT_EQ(publication->state.oldest_contributing_sample,
              fresh.sensor_data.state.oldest_contributing_sample);
}

TEST_F(DataFusionManagerTest, SynchronizedFusionRejectsAnOldContributor) {
    RecordProperty("requirements", "PR-SIF-04 FR-SIF-08");
    SynchronizedSensorData synchronized_data;
    synchronized_data.sync_quality_acceptable = true;
    synchronized_data.fused_data = createValidSensorData();
    synchronized_data.fused_data.timestamp =
        synchronized_data.fused_data.state.timestamp = std::chrono::steady_clock::now();
    synchronized_data.fused_data.state.oldest_contributing_sample =
        synchronized_data.fused_data.timestamp -
        AircraftStatePublisher::maximum_control_state_age;
    synchronized_data.sync_timestamp = synchronized_data.fused_data.timestamp;

    EXPECT_EQ(data_fusion_manager->updateWithSynchronizedData(synchronized_data),
              StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_FALSE(data_fusion_manager->getLatestPublishedState().has_value());
}

TEST_F(DataFusionManagerTest, RetainsSynchronizationBoundWhenRawTimesAreMissing) {
    RecordProperty("requirements", "PR-SIF-04");
    SynchronizedSensorData sample;
    sample.sync_quality_acceptable = true;
    sample.fused_data = createValidSensorData();
    sample.sync_timestamp = sample.fused_data.timestamp;
    sample.max_time_offset_ms = 4.0;
    ASSERT_EQ(data_fusion_manager->updateWithSynchronizedData(sample), StatusCode::OK);
    const auto publication = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(publication);
    EXPECT_EQ(publication->state.oldest_contributing_sample,
              sample.sync_timestamp - std::chrono::milliseconds(4));

    sample.sync_timestamp = std::chrono::steady_clock::now() - std::chrono::milliseconds(47);
    EXPECT_EQ(data_fusion_manager->updateWithSynchronizedData(sample),
              StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(data_fusion_manager->getLatestPublishedState()->sequence_number,
              publication->sequence_number);
}

// Test formal data fusion pipeline latency verification per DO-178C Section 3.2
TEST_F(DataFusionManagerTest, FormalPipelineLatencyVerification) {
    // DO-178C Section 3.2 requires end-to-end pipeline latency < 50ms
    
    const int num_tests = 100;
    std::vector<double> latencies;
    
    for (int i = 0; i < num_tests; ++i) {
        auto start_time = std::chrono::steady_clock::now();
        
        // Create valid sensor data
        SensorData data = createValidSensorData();
        
        // Update data fusion with timing measurement
        StatusCode result = data_fusion_manager->update(data);
        
        auto end_time = std::chrono::steady_clock::now();
        auto latency = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        latencies.push_back(latency);
        
        // Each update must meet timing requirement
        if (result == StatusCode::ERROR_TIMING_VIOLATION) {
            FAIL() << "Data fusion timing violation detected at iteration " << i+1;
        }
        
        EXPECT_EQ(result, StatusCode::OK) << "Data fusion update failed at iteration " << i+1;
        EXPECT_LT(latency, 50.0) << "Data fusion latency violation: " << latency 
                                 << "ms exceeds 50ms requirement (iteration " << i+1 << ")";
    }
    
    // Statistical analysis for certification evidence
    double max_latency = *std::max_element(latencies.begin(), latencies.end());
    double sum = std::accumulate(latencies.begin(), latencies.end(), 0.0);
    double avg_latency = sum / latencies.size();
    
    std::cout << "Data Fusion Latency Statistics (n=" << num_tests << "):" << std::endl;
    std::cout << "  Max: " << max_latency << "ms, Avg: " << avg_latency << "ms" << std::endl;
    std::cout << "  Requirement: <50ms" << std::endl;
    
    // Verify all measurements met requirement
    EXPECT_LT(max_latency, 50.0) << "Maximum data fusion latency exceeds requirement";
    EXPECT_LT(avg_latency, 30.0) << "Average latency should be well below limit for safety margin";
}

// Test cross-validation metrics for data fusion
TEST_F(DataFusionManagerTest, CrossValidationMetrics) {
    // Create sensor data
    SensorData data = createValidSensorData();
    
    // Set slightly different values in filters to test cross-validation
    AircraftState state1 = data.state;
    AircraftState state2 = data.state;
    state2.airspeed += 1.0; // Small difference within tolerance
    state2.attitude.pitch += 0.5; // Small attitude difference
    
    filter1_ptr->setFilteredState(state1);
    filter2_ptr->setFilteredState(state2);
    
    // Update data fusion
    EXPECT_EQ(data_fusion_manager->update(data), StatusCode::OK);
    
    // Get cross-validation metrics
    auto metrics = data_fusion_manager->getCrossValidationMetrics();
    
    EXPECT_EQ(metrics.num_valid_filters, 2);
    EXPECT_TRUE(metrics.filters_consistent) << "Filters should be consistent with small differences";
    EXPECT_DOUBLE_EQ(metrics.max_attitude_disagreement, 0.5);
    EXPECT_LE(metrics.max_velocity_disagreement, 10.0) << "Velocity disagreement exceeds tolerance";
    
    std::cout << "Cross-validation metrics:" << std::endl;
    std::cout << "  Max attitude disagreement: " << metrics.max_attitude_disagreement << " deg" << std::endl;
    std::cout << "  Max velocity disagreement: " << metrics.max_velocity_disagreement << " m/s" << std::endl;
    std::cout << "  Filters consistent: " << (metrics.filters_consistent ? "YES" : "NO") << std::endl;
}

TEST_F(DataFusionManagerTest, RejectsInconsistentFiltersAcrossUpdatePathsAndRecovers) {
    RecordProperty("requirements", "FR-SIF-05 FR-SIF-06");
    SensorData data = createValidSensorData();
    data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(data_fusion_manager->update(data), StatusCode::OK);
    const auto prior = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(prior.has_value());

    auto divergent = data.state;
    divergent.airspeed = 280.0;
    divergent.attitude.roll = 12.0;
    filter2_ptr->setFilteredState(divergent);
    data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
    EXPECT_EQ(data_fusion_manager->update(data), StatusCode::ERROR_SENSOR_FAILURE);
    auto metrics = data_fusion_manager->getCrossValidationMetrics();
    EXPECT_FALSE(metrics.filters_consistent);
    EXPECT_DOUBLE_EQ(metrics.max_attitude_disagreement, 12.0);

    auto current = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(current.has_value());
    EXPECT_EQ(current->sequence_number, prior->sequence_number);
    EXPECT_EQ(current->published_at, prior->published_at);
    EXPECT_EQ(current->state.airspeed, prior->state.airspeed);
    EXPECT_EQ(current->state.attitude.roll, prior->state.attitude.roll);

    data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
    EXPECT_EQ(data_fusion_manager->updateWithIndependentSources(
                  {{"primary", data, true}, {"secondary", data, true}}),
              StatusCode::ERROR_SENSOR_FAILURE);
    current = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(current);
    EXPECT_EQ(current->sequence_number, prior->sequence_number);
    EXPECT_EQ(current->published_at, prior->published_at);
    EXPECT_DOUBLE_EQ(data_fusion_manager->getCrossValidationMetrics().max_attitude_disagreement,
                     12.0);

    SynchronizedSensorData synchronized_data;
    synchronized_data.sync_quality_acceptable = true;
    data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
    synchronized_data.sync_timestamp = data.timestamp;
    synchronized_data.fused_data = data;
    EXPECT_EQ(data_fusion_manager->updateWithSynchronizedData(synchronized_data),
              StatusCode::ERROR_SENSOR_FAILURE);

    current = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(current.has_value());
    EXPECT_EQ(current->sequence_number, prior->sequence_number);
    EXPECT_EQ(current->published_at, prior->published_at);

    divergent.attitude.roll = 0.0;
    filter2_ptr->setFilteredState(divergent);
    EXPECT_EQ(data_fusion_manager->update(data), StatusCode::ERROR_SENSOR_FAILURE);
    current = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(current);
    EXPECT_EQ(current->sequence_number, prior->sequence_number);
    EXPECT_FALSE(data_fusion_manager->getCrossValidationMetrics().filters_consistent);

    filter2_ptr->setFilteredState(data.state);
    data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
    synchronized_data.sync_timestamp = data.timestamp;
    synchronized_data.fused_data = data;
    ASSERT_EQ(data_fusion_manager->updateWithSynchronizedData(synchronized_data),
              StatusCode::OK);
    current = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(current.has_value());
    EXPECT_GT(current->sequence_number, prior->sequence_number);
    EXPECT_TRUE(data_fusion_manager->getCrossValidationMetrics().filters_consistent);
}

TEST_F(DataFusionManagerTest, RejectsBadSynchronizationTimingBeforeUpdatingFilters) {
    RecordProperty("requirements", "FR-SIF-06 PR-SIF-04");
    SynchronizedSensorData sample;
    sample.sync_quality_acceptable = true;
    sample.fused_data = createValidSensorData();
    for (double offset : {-1.0, 50.0, std::numeric_limits<double>::quiet_NaN()}) {
        sample.max_time_offset_ms = offset;
        EXPECT_EQ(data_fusion_manager->updateWithSynchronizedData(sample),
                  StatusCode::ERROR_TIMING_VIOLATION);
        EXPECT_FALSE(filter1_ptr->getLastInput().airspeed_valid);
        EXPECT_FALSE(filter2_ptr->getLastInput().airspeed_valid);
        EXPECT_FALSE(data_fusion_manager->getLatestPublishedState());
    }
}

TEST_F(DataFusionManagerTest, CrossValidationHandlesWrappedAngles) {
    RecordProperty("requirements", "FR-SIF-05 FR-SIF-06");
    SensorData data = createValidSensorData();
    data.state.attitude.yaw = 359.0;
    data.state.heading = 359.0;
    data.state.attitude.roll = 179.75;
    auto opposite = data.state;
    opposite.attitude.yaw = opposite.heading = 1.0;
    opposite.attitude.roll = -179.75;
    filter2_ptr->setFilteredState(opposite);
    data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();

    ASSERT_EQ(data_fusion_manager->update(data), StatusCode::OK);
    const auto metrics = data_fusion_manager->getCrossValidationMetrics();
    EXPECT_TRUE(metrics.filters_consistent);
    EXPECT_DOUBLE_EQ(metrics.max_attitude_disagreement, 2.0);
    EXPECT_NEAR(data_fusion_manager->getFusedState().attitude.yaw, 0.0, 1.0e-9);
    EXPECT_NEAR(data_fusion_manager->getFusedState().heading, 0.0, 1.0e-9);
    EXPECT_NEAR(std::abs(data_fusion_manager->getFusedState().attitude.roll), 180.0, 1.0e-9);
}

TEST_F(DataFusionManagerTest, RejectsNonfiniteRatesAndAoaFromAnyFilter) {
    RecordProperty("requirements", "FR-SIF-05 FR-SIF-06");
    SensorData data = createValidSensorData();
    data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(data_fusion_manager->update(data), StatusCode::OK);
    const auto prior = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(prior.has_value());

    for (auto field : {&AircraftState::roll_rate, &AircraftState::angle_of_attack}) {
        auto invalid = data.state;
        invalid.*field = std::numeric_limits<double>::quiet_NaN();
        filter2_ptr->setFilteredState(invalid);
        data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
        EXPECT_EQ(data_fusion_manager->update(data), StatusCode::ERROR_SENSOR_FAILURE);
        const auto current = data_fusion_manager->getLatestPublishedState();
        ASSERT_TRUE(current.has_value());
        EXPECT_EQ(current->sequence_number, prior->sequence_number);
        EXPECT_FALSE(data_fusion_manager->getCrossValidationMetrics().filters_consistent);
    }
}

TEST_F(DataFusionManagerTest, RejectsDivergentFilteredCriticalMeasurements) {
    RecordProperty("requirements", "FR-SIF-05 FR-SIF-06 SR-SIF-06");
    SensorData data = createValidSensorData();
    data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(data_fusion_manager->update(data), StatusCode::OK);
    const auto prior = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(prior);

    const auto reject_divergence = [&](const auto& modify) {
        AircraftState divergent = data.state;
        modify(divergent);
        filter2_ptr->setFilteredState(divergent);
        data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
        EXPECT_EQ(data_fusion_manager->update(data), StatusCode::ERROR_SENSOR_FAILURE);
        EXPECT_FALSE(data_fusion_manager->getCrossValidationMetrics().filters_consistent);
        const auto current = data_fusion_manager->getLatestPublishedState();
        ASSERT_TRUE(current);
        EXPECT_EQ(current->sequence_number, prior->sequence_number);
        EXPECT_EQ(current->published_at, prior->published_at);
    };

    reject_divergence([](AircraftState& state) {
        state.airspeed += FaultDetector::SENSOR_TOLERANCE_AIRSPEED + 0.1;
    });
    reject_divergence([](AircraftState& state) {
        state.altitude += FaultDetector::SENSOR_TOLERANCE_ALTITUDE + 0.1;
    });
    reject_divergence([](AircraftState& state) {
        state.angle_of_attack +=
            RedundantMonitoringConfig{}.aoa_discrepancy_threshold_deg + 0.1;
    });
    reject_divergence([](AircraftState& state) {
        state.pitch_rate += 5.1;
    });

    filter2_ptr->setFilteredState(data.state);
    data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(data_fusion_manager->update(data), StatusCode::OK);
    const auto recovered = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(recovered);
    EXPECT_GT(recovered->sequence_number, prior->sequence_number);
    EXPECT_TRUE(data_fusion_manager->getCrossValidationMetrics().filters_consistent);
}

TEST_F(DataFusionManagerTest, RejectsUnresolvedAggregateBeforeUpdatingFilters) {
    RecordProperty("requirements", "FR-SIF-06 SR-SIF-06");
    auto data = createValidSensorData();
    data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(data_fusion_manager->update(data), StatusCode::OK);
    const auto previous = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(previous);
    const auto previous_primary_input = filter1_ptr->getLastInput().timestamp;
    const auto previous_secondary_input = filter2_ptr->getLastInput().timestamp;

    data.timestamp = data.state.timestamp = std::chrono::steady_clock::now();
    data.fusion_metadata.unresolved_disagreement = true;
    EXPECT_EQ(data_fusion_manager->update(data), StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_EQ(filter1_ptr->getLastInput().timestamp, previous_primary_input);
    EXPECT_EQ(filter2_ptr->getLastInput().timestamp, previous_secondary_input);

    SynchronizedSensorData synchronized;
    synchronized.sync_quality_acceptable = true;
    synchronized.sync_timestamp = data.timestamp;
    synchronized.fused_data = data;
    EXPECT_EQ(data_fusion_manager->updateWithSynchronizedData(synchronized),
              StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_EQ(filter1_ptr->getLastInput().timestamp, previous_primary_input);
    EXPECT_EQ(filter2_ptr->getLastInput().timestamp, previous_secondary_input);

    auto first = makeIndependentInput("PRIMARY", 3.0, std::chrono::steady_clock::now());
    auto second = makeIndependentInput("SECONDARY", 3.0, first.sensor_data.timestamp);
    first.sensor_data.fusion_metadata.unresolved_disagreement = true;
    EXPECT_EQ(data_fusion_manager->updateWithIndependentSources({first, second}),
              StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_EQ(filter1_ptr->getLastInput().timestamp, previous_primary_input);
    EXPECT_EQ(filter2_ptr->getLastInput().timestamp, previous_secondary_input);

    const auto current = data_fusion_manager->getLatestPublishedState();
    ASSERT_TRUE(current);
    EXPECT_EQ(current->sequence_number, previous->sequence_number);
}

} // namespace test
} // namespace ap

// Main function to run the tests
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
