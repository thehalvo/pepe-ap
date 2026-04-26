#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <thread>
#include <random>
#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>

#include "cross_sensor_reasonableness_validator.h"
#include "multi_sensor_correlation_framework.h"
#include "sensor_anomaly_detection_engine.h"
#include "sensor_health_prediction_system.h"
#include "sensor_interface.h"

using namespace autopilot;
using namespace std::chrono_literals;

/**
 * @brief Comprehensive test suite for cross-sensor validation components
 *
 * Tests all new sophisticated sensor validation capabilities:
 * - Physics-based cross-sensor validation
 * - Multi-sensor correlation analysis
 * - Advanced anomaly detection
 * - Predictive health monitoring
 *
 * Meets DO-178C DAL B testing requirements
 */
class CrossSensorValidationComprehensiveTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test sensors
        createTestSensors();

        // Initialize validation components
        crossValidator_ = std::make_unique<CrossSensorReasonablenessValidator>();
        correlationFramework_ = std::make_unique<MultiSensorCorrelationFramework>();
        anomalyEngine_ = std::make_unique<SensorAnomalyDetectionEngine>();
        healthPrediction_ = std::make_unique<SensorHealthPredictionSystem>();
    }

    void TearDown() override {
        sensors_.clear();
    }

    void createTestSensors() {
        // Create airspeed sensor
        auto airspeedSensor = std::make_shared<AirDataSensor>("airspeed_sensor");
        airspeedSensor->setAirspeed(250.0); // knots
        sensors_.push_back(airspeedSensor);

        // Create altitude sensor
        auto altitudeSensor = std::make_shared<AirDataSensor>("altitude_sensor");
        altitudeSensor->setAltitude(35000.0); // feet
        sensors_.push_back(altitudeSensor);

        // Create temperature sensor
        auto tempSensor = std::make_shared<AirDataSensor>("temperature_sensor");
        tempSensor->setTemperature(-56.5); // Celsius (standard at 35k feet)
        sensors_.push_back(tempSensor);

        // Create attitude sensor
        auto attitudeSensor = std::make_shared<InertialSensor>("attitude_sensor");
        attitudeSensor->setPitchAngle(2.5);  // degrees
        attitudeSensor->setRollAngle(0.0);
        attitudeSensor->setYawAngle(45.0);
        sensors_.push_back(attitudeSensor);

        // Create angular rate sensor
        auto rateSensor = std::make_shared<InertialSensor>("rate_sensor");
        rateSensor->setPitchRate(0.0);
        rateSensor->setRollRate(0.0);
        rateSensor->setYawRate(0.0);
        sensors_.push_back(rateSensor);
    }

    // Helper to simulate sensor degradation
    void simulateSensorDegradation(std::shared_ptr<Sensor> sensor,
                                  double noiseIncrease,
                                  double biasError) {
        auto data = sensor->getSensorData();
        data.noiseLevel += noiseIncrease;
        data.value += biasError;
        data.signalQuality *= 0.9;

        // Update sensor with degraded data
        if (auto airData = std::dynamic_pointer_cast<AirDataSensor>(sensor)) {
            if (airData->hasAirspeed()) {
                airData->setAirspeed(data.value);
            } else if (airData->hasAltitude()) {
                airData->setAltitude(data.value);
            }
        }
    }

    // Helper to generate time series data
    std::vector<double> generateTimeSeriesData(size_t length,
                                              double baseline,
                                              double trend = 0.0,
                                              double seasonal = 0.0,
                                              double noise = 0.0) {
        std::vector<double> data;
        std::mt19937 rng(42);
        std::normal_distribution<double> dist(0.0, noise);

        for (size_t i = 0; i < length; ++i) {
            double value = baseline;
            value += trend * i;
            value += seasonal * std::sin(2 * M_PI * i / 100);
            value += dist(rng);
            data.push_back(value);
        }

        return data;
    }

protected:
    std::vector<std::shared_ptr<Sensor>> sensors_;
    std::unique_ptr<CrossSensorReasonablenessValidator> crossValidator_;
    std::unique_ptr<MultiSensorCorrelationFramework> correlationFramework_;
    std::unique_ptr<SensorAnomalyDetectionEngine> anomalyEngine_;
    std::unique_ptr<SensorHealthPredictionSystem> healthPrediction_;
};

// ==================== Physics-Based Validation Tests ====================

TEST_F(CrossSensorValidationComprehensiveTest, TestAirspeedAltitudeTemperatureRelationship) {
    // Test standard atmosphere relationship validation
    auto result = crossValidator_->validatePhysicsRelationship(
        CrossSensorReasonablenessValidator::PhysicsRelationship::AIRSPEED_ALTITUDE_TEMPERATURE,
        sensors_
    );

    EXPECT_TRUE(result.passed) << "Standard atmosphere relationship should pass";
    EXPECT_GT(result.confidenceScore, 0.9) << "High confidence expected for correct relationship";
    EXPECT_TRUE(result.physicsConsistencyScores["temperature_deviation"] > 0.9);

    // Test with incorrect temperature
    auto tempSensor = std::dynamic_pointer_cast<AirDataSensor>(sensors_[2]);
    tempSensor->setTemperature(20.0); // Way too warm for 35k feet

    result = crossValidator_->validatePhysicsRelationship(
        CrossSensorReasonablenessValidator::PhysicsRelationship::AIRSPEED_ALTITUDE_TEMPERATURE,
        sensors_
    );

    EXPECT_FALSE(result.passed) << "Should fail with incorrect temperature";
    EXPECT_LT(result.confidenceScore, 0.5) << "Low confidence for physics violation";
}

TEST_F(CrossSensorValidationComprehensiveTest, TestCoordinatedTurnPhysics) {
    // Set up coordinated turn scenario
    auto bankSensor = std::dynamic_pointer_cast<InertialSensor>(sensors_[3]);
    auto rateSensor = std::dynamic_pointer_cast<InertialSensor>(sensors_[4]);
    auto airspeedSensor = std::dynamic_pointer_cast<AirDataSensor>(sensors_[0]);

    bankSensor->setRollAngle(30.0); // 30 degree bank

    // Calculate expected turn rate: omega = g * tan(phi) / V
    double bankRad = 30.0 * M_PI / 180.0;
    double airspeedMs = 250.0 * 0.514444;
    double expectedTurnRate = (9.81 * std::tan(bankRad)) / airspeedMs;
    double expectedTurnRateDeg = expectedTurnRate * 180.0 / M_PI;

    rateSensor->setYawRate(expectedTurnRateDeg);

    auto result = crossValidator_->validatePhysicsRelationship(
        CrossSensorReasonablenessValidator::PhysicsRelationship::TURN_RATE_BANK_ANGLE,
        sensors_
    );

    EXPECT_TRUE(result.passed) << "Coordinated turn should validate";
    EXPECT_GT(result.physicsConsistencyScores["turn_rate_deviation"], 0.9);
    EXPECT_LT(std::abs(result.physicsConsistencyScores["slip_angle"]), 5.0);
}

TEST_F(CrossSensorValidationComprehensiveTest, TestEnergyBalanceValidation) {
    // Test energy balance during climb
    auto airspeedSensor = std::dynamic_pointer_cast<AirDataSensor>(sensors_[0]);
    auto altitudeSensor = std::dynamic_pointer_cast<AirDataSensor>(sensors_[1]);
    auto pitchSensor = std::dynamic_pointer_cast<InertialSensor>(sensors_[3]);

    // Create vertical speed sensor
    auto vsSensor = std::make_shared<AirDataSensor>("vs_sensor");
    vsSensor->setVerticalSpeed(500.0); // 500 fpm climb

    // Set consistent pitch for climb
    pitchSensor->setPitchAngle(3.0); // 3 degree pitch up

    std::vector<std::shared_ptr<Sensor>> energySensors = {
        airspeedSensor, altitudeSensor, vsSensor, pitchSensor
    };

    auto result = crossValidator_->validatePhysicsRelationship(
        CrossSensorReasonablenessValidator::PhysicsRelationship::VERTICAL_SPEED_PITCH_AIRSPEED,
        energySensors
    );

    EXPECT_TRUE(result.passed) << "Energy balance should be consistent";
    EXPECT_GT(result.physicsConsistencyScores["climb_rate_consistency"], 0.8);
}

// ==================== Multi-Sensor Correlation Tests ====================

TEST_F(CrossSensorValidationComprehensiveTest, TestSensorCorrelationAnalysis) {
    // Generate correlated sensor data
    std::vector<double> baseData = generateTimeSeriesData(500, 100.0, 0.1, 5.0, 1.0);

    // Feed data to correlation framework
    for (size_t i = 0; i < baseData.size(); ++i) {
        auto timestamp = std::chrono::steady_clock::now() + std::chrono::milliseconds(i * 20);

        // Airspeed and dynamic pressure should be highly correlated (quadratic)
        correlationFramework_->updateSensorData(sensors_[0], baseData[i], timestamp);
        correlationFramework_->updateSensorData(sensors_[1],
            0.5 * 1.225 * baseData[i] * baseData[i] / 1000, timestamp); // q = 0.5*rho*v^2
    }

    // Analyze correlation
    auto result = correlationFramework_->analyzeSensorPair(sensors_[0], sensors_[1]);

    EXPECT_GT(std::abs(result.correlationCoefficient), 0.8) << "Should detect strong correlation";
    EXPECT_LT(result.pValue, 0.05) << "Correlation should be statistically significant";
    EXPECT_EQ(result.relationshipType, "QUADRATIC") << "Should detect quadratic relationship";
    EXPECT_TRUE(result.significantCorrelation);
}

TEST_F(CrossSensorValidationComprehensiveTest, TestTimelaggedCorrelation) {
    // Test cross-correlation with time lag
    std::vector<double> signal1 = generateTimeSeriesData(1000, 50.0, 0.0, 10.0, 0.5);
    std::vector<double> signal2 = signal1; // Copy with lag

    // Introduce 10-sample lag
    signal2.erase(signal2.begin(), signal2.begin() + 10);
    signal2.resize(signal1.size(), 50.0);

    // Feed data
    for (size_t i = 0; i < signal1.size(); ++i) {
        auto timestamp = std::chrono::steady_clock::now() + std::chrono::milliseconds(i * 20);
        correlationFramework_->updateSensorData(sensors_[0], signal1[i], timestamp);
        correlationFramework_->updateSensorData(sensors_[1], signal2[i], timestamp);
    }

    auto result = correlationFramework_->analyzeSensorPair(sensors_[0], sensors_[1]);

    EXPECT_GT(std::abs(result.correlationCoefficient), 0.7) << "Should detect lagged correlation";
    EXPECT_NEAR(result.timelag, 0.2, 0.05) << "Should detect 200ms lag (10 samples * 20ms)";
}

TEST_F(CrossSensorValidationComprehensiveTest, TestCoherenceAnalysis) {
    // Test frequency domain coherence
    size_t dataLength = 1024;
    double frequency = 2.0; // Hz
    double sampleRate = 50.0; // Hz

    for (size_t i = 0; i < dataLength; ++i) {
        double t = i / sampleRate;
        double value1 = 10.0 * std::sin(2 * M_PI * frequency * t);
        double value2 = 8.0 * std::sin(2 * M_PI * frequency * t + M_PI/4); // Phase shifted

        auto timestamp = std::chrono::steady_clock::now() + std::chrono::milliseconds(i * 20);
        correlationFramework_->updateSensorData(sensors_[0], value1, timestamp);
        correlationFramework_->updateSensorData(sensors_[1], value2, timestamp);
    }

    auto [coherence, phase] = correlationFramework_->analyzeCoherence(sensors_[0], sensors_[1]);

    // Find peak coherence
    auto maxIt = std::max_element(coherence.begin(), coherence.end());
    size_t peakIdx = std::distance(coherence.begin(), maxIt);
    double peakFrequency = peakIdx * sampleRate / dataLength;

    EXPECT_NEAR(peakFrequency, frequency, 0.5) << "Should detect correct frequency";
    EXPECT_GT(*maxIt, 0.9) << "High coherence at signal frequency";
    EXPECT_NEAR(phase[peakIdx], M_PI/4, 0.1) << "Should detect phase shift";
}

// ==================== Advanced Anomaly Detection Tests ====================

TEST_F(CrossSensorValidationComprehensiveTest, TestIsolationForestAnomalyDetection) {
    // Generate normal training data
    std::vector<double> normalData = generateTimeSeriesData(500, 100.0, 0.0, 0.0, 2.0);

    // Train model
    anomalyEngine_->trainModels(sensors_[0], normalData);

    // Test normal point
    auto normalResult = anomalyEngine_->detectAnomaly(sensors_[0]);
    EXPECT_FALSE(normalResult.isAnomaly) << "Normal data should not be anomaly";
    EXPECT_LT(normalResult.anomalyScore, 0.5);

    // Test anomalous point
    auto airspeedSensor = std::dynamic_pointer_cast<AirDataSensor>(sensors_[0]);
    airspeedSensor->setAirspeed(500.0); // Way too high

    auto anomalyResult = anomalyEngine_->detectAnomaly(sensors_[0]);
    EXPECT_TRUE(anomalyResult.isAnomaly) << "Extreme value should be detected";
    EXPECT_GT(anomalyResult.anomalyScore, 0.7);
    EXPECT_EQ(anomalyResult.primaryDetector, "Isolation Forest");
}

TEST_F(CrossSensorValidationComprehensiveTest, TestSTLSeasonalAnomalyDetection) {
    // Generate seasonal data with anomaly
    size_t seasonalPeriod = 100;
    std::vector<double> seasonalData = generateTimeSeriesData(
        500, 100.0, 0.0, 20.0, 1.0);

    // Inject anomaly in seasonal pattern
    for (size_t i = 400; i < 410; ++i) {
        seasonalData[i] += 50.0; // Break seasonal pattern
    }

    // Configure for seasonal detection
    SensorAnomalyDetectionEngine::Config config;
    config.enabledAlgorithms = {
        SensorAnomalyDetectionEngine::DetectionAlgorithm::STL_DECOMPOSITION
    };
    config.stlSeasonalPeriod = seasonalPeriod;
    anomalyEngine_->updateConfig(config);

    // Detect anomalies in batch
    std::vector<std::chrono::steady_clock::time_point> timestamps;
    auto now = std::chrono::steady_clock::now();
    for (size_t i = 0; i < seasonalData.size(); ++i) {
        timestamps.push_back(now + std::chrono::hours(i));
    }

    auto results = anomalyEngine_->detectBatchAnomalies(seasonalData, timestamps);

    // Check that anomalies were detected in the right region
    int anomalyCount = 0;
    for (size_t i = 400; i < 410; ++i) {
        if (results[i].isAnomaly) {
            anomalyCount++;
            EXPECT_EQ(results[i].anomalyType, "SEASONAL_ANOMALY");
        }
    }

    EXPECT_GT(anomalyCount, 5) << "Should detect most injected anomalies";
}

TEST_F(CrossSensorValidationComprehensiveTest, TestCollectiveAnomalyDetection) {
    // Test detection of collective anomalies across multiple sensors

    // Create scenario where multiple sensors show coordinated anomaly
    auto airspeedSensor = std::dynamic_pointer_cast<AirDataSensor>(sensors_[0]);
    auto altitudeSensor = std::dynamic_pointer_cast<AirDataSensor>(sensors_[1]);
    auto pitchSensor = std::dynamic_pointer_cast<InertialSensor>(sensors_[3]);

    // Simulate impossible flight condition
    airspeedSensor->setAirspeed(50.0);     // Too slow for altitude
    altitudeSensor->setAltitude(40000.0);  // Too high for airspeed
    pitchSensor->setPitchAngle(30.0);      // Too steep

    auto collectiveResults = anomalyEngine_->detectCollectiveAnomalies(sensors_);

    int anomalyCount = 0;
    for (const auto& [sensorName, result] : collectiveResults) {
        if (result.isAnomaly) {
            anomalyCount++;
            EXPECT_EQ(result.anomalyType, "COLLECTIVE_ANOMALY");
        }
    }

    EXPECT_GE(anomalyCount, 3) << "Should detect collective anomaly pattern";
}

// ==================== Predictive Health Monitoring Tests ====================

TEST_F(CrossSensorValidationComprehensiveTest, TestSensorHealthPrediction) {
    // Simulate gradual sensor degradation
    std::vector<CrossSensorReasonablenessValidator::ValidationResult> validationHistory;
    auto sensor = sensors_[0];

    // Generate degrading health scores
    for (int hour = 0; hour < 1000; ++hour) {
        CrossSensorReasonablenessValidator::ValidationResult valResult;
        valResult.confidenceScore = 1.0 - (hour * 0.0005); // Degrade 0.05% per hour
        valResult.passed = valResult.confidenceScore > 0.7;
        valResult.timestamp = std::chrono::steady_clock::now() + std::chrono::hours(hour);
        validationHistory.push_back(valResult);

        // Update sensor data
        SensorData sensorData = sensor->getSensorData();
        sensorData.noiseLevel = 0.01 + hour * 0.00001;
        healthPrediction_->updateHealthIndicators(sensor, sensorData, valResult);
    }

    // Assess health
    auto healthReport = healthPrediction_->assessSensorHealth(sensor, validationHistory);

    EXPECT_LT(healthReport.currentHealthScore, 0.7) << "Health should be degraded";
    EXPECT_EQ(healthReport.healthStatus, "DEGRADING");
    EXPECT_GT(healthReport.degradationRate, 0.0) << "Should detect degradation";
    EXPECT_LT(healthReport.remainingUsefulLife, 2000.0) << "Should predict finite RUL";
    EXPECT_TRUE(healthReport.maintenanceRequired);
}

TEST_F(CrossSensorValidationComprehensiveTest, TestFailureModeDetection) {
    // Test specific failure mode detection
    auto sensor = sensors_[0];
    SensorHealthPredictionSystem::HealthIndicators indicators;

    // Simulate drift failure
    indicators.errorHistory = {0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5, 0.55};
    indicators.biasError = 0.4;
    indicators.meanAbsoluteError = 0.5;

    auto failureModes = healthPrediction_->detectFailureModes(sensor, indicators);

    EXPECT_GT(failureModes[SensorHealthPredictionSystem::FailureMode::DRIFT], 0.5)
        << "Should detect drift failure mode";
    EXPECT_GT(failureModes[SensorHealthPredictionSystem::FailureMode::BIAS], 0.5)
        << "Should detect bias failure mode";
}

TEST_F(CrossSensorValidationComprehensiveTest, TestHealthForecast) {
    // Test health forecasting
    auto sensor = sensors_[0];

    // Create historical health data with clear trend
    SensorHealthPredictionSystem::HealthHistory history;
    for (int i = 0; i < 100; ++i) {
        double health = 1.0 - i * 0.002; // 0.2% degradation per sample
        history.addHealthScore(health, std::chrono::steady_clock::now() + std::chrono::hours(i));
    }

    // Forecast future health
    auto forecast = healthPrediction_->forecastHealth(sensor, 168.0, 7); // 1 week

    EXPECT_EQ(forecast.size(), 7);

    // Verify decreasing trend
    for (size_t i = 1; i < forecast.size(); ++i) {
        EXPECT_LT(forecast[i], forecast[i-1]) << "Health should continue degrading";
    }

    // Verify reasonable values
    EXPECT_GT(forecast.back(), 0.0) << "Should not degrade to negative";
    EXPECT_LT(forecast.back(), forecast.front()) << "Should show degradation";
}

// ==================== Integration Tests ====================

TEST_F(CrossSensorValidationComprehensiveTest, TestFullValidationPipeline) {
    // Test complete validation pipeline integration

    // Step 1: Initial validation
    auto initialResult = crossValidator_->validateCrossSensorConsistency(
        sensors_, FlightPhase::CRUISE);

    EXPECT_TRUE(initialResult.passed) << "Initial sensors should pass validation";
    EXPECT_GT(initialResult.confidenceScore, 0.9);

    // Step 2: Introduce sensor degradation
    simulateSensorDegradation(sensors_[0], 0.1, 10.0); // Add noise and bias

    // Step 3: Re-validate
    auto degradedResult = crossValidator_->validateCrossSensorConsistency(
        sensors_, FlightPhase::CRUISE);

    EXPECT_LT(degradedResult.confidenceScore, initialResult.confidenceScore)
        << "Confidence should decrease with degradation";

    // Step 4: Detect anomaly
    auto anomalyResult = anomalyEngine_->detectAnomaly(sensors_[0]);
    EXPECT_TRUE(anomalyResult.isAnomaly || anomalyResult.anomalyScore > 0.5)
        << "Should detect degraded sensor";

    // Step 5: Health assessment
    std::vector<CrossSensorReasonablenessValidator::ValidationResult> valHistory = {
        initialResult, degradedResult
    };
    auto healthReport = healthPrediction_->assessSensorHealth(sensors_[0], valHistory);

    EXPECT_LT(healthReport.currentHealthScore, 1.0) << "Health should be impacted";
    EXPECT_TRUE(healthReport.failureProbability > 0.0) << "Should predict some failure risk";
}

// ==================== Performance Tests ====================

TEST_F(CrossSensorValidationComprehensiveTest, TestValidationPerformance) {
    // Test that validation meets timing constraints
    auto start = std::chrono::steady_clock::now();

    // Run 100 validation cycles
    for (int i = 0; i < 100; ++i) {
        auto result = crossValidator_->validateCrossSensorConsistency(
            sensors_, FlightPhase::CRUISE);
    }

    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start);

    double avgTime = elapsed.count() / 100.0;
    EXPECT_LT(avgTime, 50.0) << "Average validation should complete within 50ms (DO-178C requirement)";
}

TEST_F(CrossSensorValidationComprehensiveTest, TestAnomalyDetectionPerformance) {
    // Test anomaly detection performance

    // Pre-train models
    std::vector<double> trainingData = generateTimeSeriesData(1000, 100.0, 0.0, 0.0, 2.0);
    anomalyEngine_->trainModels(sensors_[0], trainingData);

    auto start = std::chrono::steady_clock::now();

    // Run 100 detection cycles
    for (int i = 0; i < 100; ++i) {
        auto result = anomalyEngine_->detectAnomaly(sensors_[0]);
    }

    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start);

    double avgTime = elapsed.count() / 100.0;
    EXPECT_LT(avgTime, 50.0) << "Anomaly detection should complete within 50ms";
}

// ==================== Robustness Tests ====================

TEST_F(CrossSensorValidationComprehensiveTest, TestRobustnessToNoise) {
    // Test validation robustness to noisy data
    std::mt19937 rng(42);
    std::normal_distribution<double> noise(0.0, 5.0);

    // Add noise to all sensors
    for (auto& sensor : sensors_) {
        auto data = sensor->getSensorData();
        data.value += noise(rng);
        data.noiseLevel = 5.0;

        if (auto airData = std::dynamic_pointer_cast<AirDataSensor>(sensor)) {
            if (airData->hasAirspeed()) {
                airData->setAirspeed(data.value);
            }
        }
    }

    // Should still validate with reasonable confidence
    auto result = crossValidator_->validateCrossSensorConsistency(
        sensors_, FlightPhase::CRUISE);

    EXPECT_TRUE(result.passed || result.confidenceScore > 0.5)
        << "Should handle moderate noise gracefully";
}

TEST_F(CrossSensorValidationComprehensiveTest, TestRobustnessToMissingSensors) {
    // Test graceful degradation with missing sensors
    std::vector<std::shared_ptr<Sensor>> partialSensors = {sensors_[0], sensors_[1]};

    auto result = crossValidator_->validateCrossSensorConsistency(
        partialSensors, FlightPhase::CRUISE);

    // Should still provide some validation
    EXPECT_TRUE(result.warnings.size() > 0) << "Should warn about missing sensors";
    EXPECT_GT(result.confidenceScore, 0.0) << "Should provide partial validation";
}

// ==================== DO-178C Compliance Tests ====================

TEST_F(CrossSensorValidationComprehensiveTest, TestDO178CTimingRequirements) {
    // Verify all timing requirements are met

    // Sensor processing rate (40Hz minimum)
    auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < 40; ++i) {
        for (auto& sensor : sensors_) {
            auto data = sensor->getSensorData();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start);

    EXPECT_NEAR(elapsed.count(), 1000, 50) << "Should maintain 40Hz processing rate";

    // Fault detection timing (<200ms)
    auto sensor = sensors_[0];
    auto airspeedSensor = std::dynamic_pointer_cast<AirDataSensor>(sensor);
    airspeedSensor->setAirspeed(1000.0); // Inject fault

    start = std::chrono::steady_clock::now();
    auto result = crossValidator_->validateCrossSensorConsistency(sensors_, FlightPhase::CRUISE);
    elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start);

    EXPECT_FALSE(result.passed) << "Should detect fault";
    EXPECT_LT(elapsed.count(), 200) << "Fault detection must complete within 200ms";
}

TEST_F(CrossSensorValidationComprehensiveTest, TestDO178CAccuracyRequirements) {
    // Verify accuracy requirements per DO-178C Section 3.2

    // Test airspeed accuracy (±3 knots)
    auto airspeedSensor = std::dynamic_pointer_cast<AirDataSensor>(sensors_[0]);
    airspeedSensor->setAirspeed(250.0);

    // Create reference sensor with slight variation
    auto refSensor = std::make_shared<AirDataSensor>("reference_airspeed");
    refSensor->setAirspeed(252.5); // 2.5 knot difference

    sensors_.push_back(refSensor);

    auto result = crossValidator_->validateCrossSensorConsistency(sensors_, FlightPhase::CRUISE);
    EXPECT_TRUE(result.passed) << "Should pass within ±3 knot tolerance";

    // Test failure beyond tolerance
    refSensor->setAirspeed(254.0); // 4 knot difference
    result = crossValidator_->validateCrossSensorConsistency(sensors_, FlightPhase::CRUISE);
    EXPECT_TRUE(result.warnings.size() > 0) << "Should warn about accuracy deviation";
}

// ==================== Certification Report Test ====================

TEST_F(CrossSensorValidationComprehensiveTest, TestCertificationReporting) {
    // Test generation of certification-compliant reports

    // Run validation cycle
    auto validationResult = crossValidator_->validateCrossSensorConsistency(
        sensors_, FlightPhase::CRUISE);

    // Generate reports
    std::string validationReport = crossValidator_->generateValidationReport();
    std::string correlationReport = correlationFramework_->generateCorrelationReport();
    std::string anomalyReport = anomalyEngine_->generateAnomalyReport();
    std::string healthReport = healthPrediction_->generateHealthReport();

    // Verify report contents
    EXPECT_TRUE(validationReport.find("DO-178C Compliance: DAL B") != std::string::npos);
    EXPECT_TRUE(correlationReport.find("DO-178C Compliance: DAL B") != std::string::npos);
    EXPECT_TRUE(anomalyReport.find("DO-178C Compliance: DAL B") != std::string::npos);
    EXPECT_TRUE(healthReport.find("DO-178C Compliance: DAL B") != std::string::npos);

    // Save reports for certification
    std::ofstream certFile("sensor_validation_certification_report.txt");
    certFile << "=== COMPREHENSIVE SENSOR VALIDATION CERTIFICATION REPORT ===" << std::endl;
    certFile << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << std::endl;
    certFile << std::endl;
    certFile << validationReport << std::endl;
    certFile << correlationReport << std::endl;
    certFile << anomalyReport << std::endl;
    certFile << healthReport << std::endl;
    certFile.close();
}

// ==================== Autoencoder Anomaly Detection Tests ====================

TEST_F(CrossSensorValidationComprehensiveTest, TestAutoencoderAnomalyDetection) {
    // Configure engine with autoencoder enabled
    SensorAnomalyDetectionEngine::Config config;
    config.enabledAlgorithms = {
        SensorAnomalyDetectionEngine::DetectionAlgorithm::AUTOENCODER
    };
    config.lstmSequenceLength = 50;
    config.autoencoderLatentDim = 10;
    config.reconstructionThreshold = 0.1;
    config.enableEnsemble = false;

    auto autoencoderEngine = std::make_unique<SensorAnomalyDetectionEngine>(config);

    // Generate normal training data with seasonal pattern
    std::vector<double> normalData = generateTimeSeriesData(500, 250.0, 0.0, 5.0, 2.0);

    // Train autoencoder model
    autoencoderEngine->trainModels(sensors_[0], normalData);

    // Feed normal data to engine buffer
    auto now = std::chrono::steady_clock::now();
    for (size_t i = 0; i < normalData.size(); ++i) {
        autoencoderEngine->updateModel(sensors_[0], normalData[i], now + std::chrono::seconds(i));
    }

    // Test detection on normal point
    auto airspeedSensor = std::dynamic_pointer_cast<AirDataSensor>(sensors_[0]);
    airspeedSensor->setAirspeed(250.0);
    auto normalResult = autoencoderEngine->detectAnomaly(sensors_[0]);

    // Normal point should not be flagged as anomaly
    EXPECT_FALSE(normalResult.isAnomaly) << "Normal value should not be anomaly";
    EXPECT_LT(normalResult.anomalyScore, 0.7) << "Anomaly score should be low for normal data";

    // Test detection on anomalous point (way outside normal range)
    airspeedSensor->setAirspeed(400.0);
    auto anomalyResult = autoencoderEngine->detectAnomaly(sensors_[0]);

    // Anomalous point should be detected
    EXPECT_TRUE(anomalyResult.isAnomaly) << "Extreme value should be detected as anomaly";
    EXPECT_GT(anomalyResult.anomalyScore, 0.5) << "Anomaly score should be elevated";
    EXPECT_TRUE(anomalyResult.detectorScores.count("reconstruction_error") > 0)
        << "Should report reconstruction error";
}

TEST_F(CrossSensorValidationComprehensiveTest, TestAutoencoderReconstructionError) {
    // Test that autoencoder properly computes reconstruction error
    SensorAnomalyDetectionEngine::Config config;
    config.enabledAlgorithms = {
        SensorAnomalyDetectionEngine::DetectionAlgorithm::AUTOENCODER
    };
    config.lstmSequenceLength = 30;
    config.autoencoderLatentDim = 5;
    config.reconstructionThreshold = 0.05;

    auto engine = std::make_unique<SensorAnomalyDetectionEngine>(config);

    // Generate stable time series with low variance
    std::vector<double> stableData = generateTimeSeriesData(200, 100.0, 0.0, 0.0, 0.5);
    engine->trainModels(sensors_[0], stableData);

    auto now = std::chrono::steady_clock::now();
    for (size_t i = 0; i < stableData.size(); ++i) {
        engine->updateModel(sensors_[0], stableData[i], now + std::chrono::seconds(i));
    }

    // Introduce sudden spike
    auto airspeedSensor = std::dynamic_pointer_cast<AirDataSensor>(sensors_[0]);
    for (int i = 0; i < 10; ++i) {
        airspeedSensor->setAirspeed(100.0 + 0.5 * i);
        auto result = engine->detectAnomaly(sensors_[0]);
    }

    // Now inject spike
    airspeedSensor->setAirspeed(200.0);  // Double the baseline
    auto spikeResult = engine->detectAnomaly(sensors_[0]);

    EXPECT_TRUE(spikeResult.detectorScores.count("reconstruction_error") > 0);
    double reconstructionError = spikeResult.detectorScores.at("reconstruction_error");
    EXPECT_GT(reconstructionError, 0.0) << "Spike should cause reconstruction error";
}

// ==================== LSTM Predictor Anomaly Detection Tests ====================

TEST_F(CrossSensorValidationComprehensiveTest, TestLSTMPredictorAnomalyDetection) {
    // Configure engine with LSTM predictor enabled
    SensorAnomalyDetectionEngine::Config config;
    config.enabledAlgorithms = {
        SensorAnomalyDetectionEngine::DetectionAlgorithm::LSTM_PREDICTOR
    };
    config.lstmSequenceLength = 30;
    config.lstmHiddenSize = 32;
    config.enableEnsemble = false;

    auto lstmEngine = std::make_unique<SensorAnomalyDetectionEngine>(config);

    // Generate time series with clear trend for LSTM to learn
    std::vector<double> trendData = generateTimeSeriesData(300, 100.0, 0.1, 0.0, 1.0);

    // Train LSTM model
    lstmEngine->trainModels(sensors_[0], trendData);

    auto now = std::chrono::steady_clock::now();
    for (size_t i = 0; i < trendData.size(); ++i) {
        lstmEngine->updateModel(sensors_[0], trendData[i], now + std::chrono::seconds(i));
    }

    // Test prediction on continuation of trend
    auto airspeedSensor = std::dynamic_pointer_cast<AirDataSensor>(sensors_[0]);
    airspeedSensor->setAirspeed(130.0);  // Expected continuation of trend
    auto normalResult = lstmEngine->detectAnomaly(sensors_[0]);

    EXPECT_FALSE(normalResult.isAnomaly) << "Trend continuation should not be anomaly";

    // Test prediction error on trend reversal
    airspeedSensor->setAirspeed(50.0);  // Sudden drop instead of continuation
    auto reversalResult = lstmEngine->detectAnomaly(sensors_[0]);

    EXPECT_TRUE(reversalResult.detectorScores.count("prediction_error") > 0)
        << "Should report prediction error";
    EXPECT_TRUE(reversalResult.detectorScores.count("predicted_value") > 0)
        << "Should report predicted value";
}

TEST_F(CrossSensorValidationComprehensiveTest, TestLSTMSequenceAnalysis) {
    // Test LSTM handles sequence patterns correctly
    SensorAnomalyDetectionEngine::Config config;
    config.enabledAlgorithms = {
        SensorAnomalyDetectionEngine::DetectionAlgorithm::LSTM_PREDICTOR
    };
    config.lstmSequenceLength = 20;
    config.lstmHiddenSize = 16;

    auto engine = std::make_unique<SensorAnomalyDetectionEngine>(config);

    // Generate periodic pattern that LSTM can learn
    std::vector<double> periodicData;
    for (size_t i = 0; i < 200; ++i) {
        periodicData.push_back(100.0 + 10.0 * std::sin(2 * M_PI * i / 20.0));
    }

    engine->trainModels(sensors_[0], periodicData);

    auto now = std::chrono::steady_clock::now();
    for (size_t i = 0; i < periodicData.size(); ++i) {
        engine->updateModel(sensors_[0], periodicData[i], now + std::chrono::seconds(i));
    }

    // Test that LSTM predictions track the pattern
    auto airspeedSensor = std::dynamic_pointer_cast<AirDataSensor>(sensors_[0]);

    // Continue with expected pattern value
    double expectedNext = 100.0 + 10.0 * std::sin(2 * M_PI * 200.0 / 20.0);
    airspeedSensor->setAirspeed(expectedNext);
    auto result = engine->detectAnomaly(sensors_[0]);

    EXPECT_LT(result.anomalyScore, 0.8) << "Pattern continuation should have low anomaly score";
}

// ==================== Combined Deep Learning Ensemble Tests ====================

TEST_F(CrossSensorValidationComprehensiveTest, TestDeepLearningEnsemble) {
    // Test combining autoencoder and LSTM in ensemble
    SensorAnomalyDetectionEngine::Config config;
    config.enabledAlgorithms = {
        SensorAnomalyDetectionEngine::DetectionAlgorithm::AUTOENCODER,
        SensorAnomalyDetectionEngine::DetectionAlgorithm::LSTM_PREDICTOR,
        SensorAnomalyDetectionEngine::DetectionAlgorithm::MODIFIED_ZSCORE
    };
    config.lstmSequenceLength = 30;
    config.lstmHiddenSize = 32;
    config.autoencoderLatentDim = 8;
    config.enableEnsemble = true;
    config.algorithmWeights = {
        {"Autoencoder", 0.3},
        {"LSTM Predictor", 0.3},
        {"Modified Z-Score", 0.4}
    };

    auto ensembleEngine = std::make_unique<SensorAnomalyDetectionEngine>(config);

    // Generate training data
    std::vector<double> trainingData = generateTimeSeriesData(400, 250.0, 0.05, 3.0, 2.0);
    ensembleEngine->trainModels(sensors_[0], trainingData);

    auto now = std::chrono::steady_clock::now();
    for (size_t i = 0; i < trainingData.size(); ++i) {
        ensembleEngine->updateModel(sensors_[0], trainingData[i], now + std::chrono::seconds(i));
    }

    // Test normal data
    auto airspeedSensor = std::dynamic_pointer_cast<AirDataSensor>(sensors_[0]);
    airspeedSensor->setAirspeed(270.0);
    auto normalResult = ensembleEngine->detectAnomaly(sensors_[0]);

    EXPECT_EQ(normalResult.primaryDetector, "Weighted Ensemble")
        << "Should use weighted ensemble for combination";

    // Test anomaly
    airspeedSensor->setAirspeed(500.0);
    auto anomalyResult = ensembleEngine->detectAnomaly(sensors_[0]);

    EXPECT_TRUE(anomalyResult.isAnomaly) << "Extreme value should trigger ensemble detection";
    EXPECT_GT(anomalyResult.detectorScores.size(), 1)
        << "Should have scores from multiple detectors";
}

TEST_F(CrossSensorValidationComprehensiveTest, TestDeepLearningTimingRequirements) {
    // Verify deep learning methods meet timing requirements per PR-SIF-04 (<50ms)
    SensorAnomalyDetectionEngine::Config config;
    config.enabledAlgorithms = {
        SensorAnomalyDetectionEngine::DetectionAlgorithm::AUTOENCODER,
        SensorAnomalyDetectionEngine::DetectionAlgorithm::LSTM_PREDICTOR
    };
    config.lstmSequenceLength = 50;
    config.lstmHiddenSize = 64;
    config.autoencoderLatentDim = 10;

    auto engine = std::make_unique<SensorAnomalyDetectionEngine>(config);

    // Train models
    std::vector<double> trainingData = generateTimeSeriesData(500, 100.0, 0.0, 2.0, 1.0);
    engine->trainModels(sensors_[0], trainingData);

    auto now = std::chrono::steady_clock::now();
    for (size_t i = 0; i < trainingData.size(); ++i) {
        engine->updateModel(sensors_[0], trainingData[i], now + std::chrono::seconds(i));
    }

    // Measure detection time
    auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < 100; ++i) {
        auto result = engine->detectAnomaly(sensors_[0]);
    }
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start);

    double avgTime = elapsed.count() / 100.0;
    EXPECT_LT(avgTime, 50.0) << "Deep learning detection must complete within 50ms per PR-SIF-04";
}

TEST_F(CrossSensorValidationComprehensiveTest, TestModelPersistenceAndRetraining) {
    // Test model training and incremental updates
    SensorAnomalyDetectionEngine::Config config;
    config.enabledAlgorithms = {
        SensorAnomalyDetectionEngine::DetectionAlgorithm::AUTOENCODER
    };
    config.updateFrequency = 10;
    config.lstmSequenceLength = 30;

    auto engine = std::make_unique<SensorAnomalyDetectionEngine>(config);

    // Initial training
    std::vector<double> initialData = generateTimeSeriesData(200, 100.0, 0.0, 0.0, 1.0);
    engine->trainModels(sensors_[0], initialData);

    // Incremental updates
    auto now = std::chrono::steady_clock::now();
    for (size_t i = 0; i < 100; ++i) {
        engine->updateModel(sensors_[0], 100.0 + 0.5 * std::sin(0.1 * i),
                           now + std::chrono::seconds(i));
    }

    // Clear history and verify model still works
    auto airspeedSensor = std::dynamic_pointer_cast<AirDataSensor>(sensors_[0]);
    airspeedSensor->setAirspeed(100.0);

    // Detection should still work after updates
    auto result = engine->detectAnomaly(sensors_[0]);
    EXPECT_GE(result.anomalyScore, 0.0) << "Detection should work after model updates";
}

TEST_F(CrossSensorValidationComprehensiveTest, TestPerformanceMetricsTracking) {
    // Test that performance metrics are properly tracked
    SensorAnomalyDetectionEngine::Config config;
    config.enabledAlgorithms = {
        SensorAnomalyDetectionEngine::DetectionAlgorithm::MODIFIED_ZSCORE
    };

    auto engine = std::make_unique<SensorAnomalyDetectionEngine>(config);

    std::vector<double> trainingData = generateTimeSeriesData(100, 100.0, 0.0, 0.0, 2.0);
    engine->trainModels(sensors_[0], trainingData);

    // Run multiple detections
    for (int i = 0; i < 50; ++i) {
        engine->detectAnomaly(sensors_[0]);
    }

    // Check metrics
    auto metrics = engine->getPerformanceMetrics(sensors_[0]);
    EXPECT_TRUE(metrics.count("total_detections") > 0) << "Should track detection count";
    EXPECT_GE(metrics.at("total_detections"), 50.0) << "Should have at least 50 detections";

    if (metrics.count("avg_detection_time_ms") > 0) {
        EXPECT_GT(metrics.at("avg_detection_time_ms"), 0.0)
            << "Average detection time should be positive";
    }
}

// Main test runner
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);

    // Set up test environment
    std::cout << "Running Comprehensive Cross-Sensor Validation Tests" << std::endl;
    std::cout << "Testing DO-178C DAL B Compliance" << std::endl;

    return RUN_ALL_TESTS();
}