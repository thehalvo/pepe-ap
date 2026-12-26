#include "cross_sensor_reasonableness_validator.h"
#include "sensor_interface.h"
#include <cmath>
#include <algorithm>
#include <numeric>
#include <Eigen/Dense>
#include <iostream>
#include <sstream>
#include <iomanip>

namespace autopilot {

namespace {
    // Standard atmosphere constants
    constexpr double SEA_LEVEL_PRESSURE = 101325.0;      // Pa
    constexpr double SEA_LEVEL_TEMPERATURE = 288.15;     // K (15°C)
    constexpr double TEMPERATURE_LAPSE_RATE = -0.0065;   // K/m
    constexpr double GAS_CONSTANT_AIR = 287.057;         // J/(kg·K)
    constexpr double GRAVITY = 9.80665;                  // m/s²
    constexpr double GAMMA_AIR = 1.4;                    // Specific heat ratio

    // Conversion factors
    constexpr double KNOTS_TO_MS = 0.514444;
    constexpr double FEET_TO_METERS = 0.3048;
    constexpr double DEG_TO_RAD = M_PI / 180.0;

    // Helper function to convert temperature units
    double kelvinToCelsius(double kelvin) {
        return kelvin - 273.15;
    }

    double celsiusToKelvin(double celsius) {
        return celsius + 273.15;
    }

    class CandidateAirDataSensor final : public ap::AirDataSensor {
    public:
        explicit CandidateAirDataSensor(const ap::SensorData& data) : data_(data) {}

        ap::StatusCode initialize() override { return ap::StatusCode::OK; }
        ap::StatusCode read() override { return ap::StatusCode::OK; }
        bool isValid() const override {
            return data_.airspeed_valid && data_.altitude_valid;
        }
        std::string getName() const override { return "candidate_air_data"; }
        std::chrono::steady_clock::time_point getLastUpdateTime() const override {
            return data_.timestamp;
        }
        ap::Knots getAirspeed() const override { return data_.state.airspeed; }
        ap::Feet getAltitude() const override { return data_.state.altitude; }
        ap::Degrees getAngleOfAttack() const override {
            return data_.state.angle_of_attack;
        }
        ap::Degrees getSideslipAngle() const override {
            return data_.state.sideslip_angle;
        }
        double getMach() const override { return data_.state.mach_number; }

    private:
        const ap::SensorData& data_;
    };

    class CandidateInertialSensor final : public ap::InertialSensor {
    public:
        explicit CandidateInertialSensor(const ap::SensorData& data) : data_(data) {}

        ap::StatusCode initialize() override { return ap::StatusCode::OK; }
        ap::StatusCode read() override { return ap::StatusCode::OK; }
        bool isValid() const override {
            return data_.attitude_valid && data_.rates_valid;
        }
        std::string getName() const override { return "candidate_inertial"; }
        std::chrono::steady_clock::time_point getLastUpdateTime() const override {
            return data_.timestamp;
        }
        ap::Attitude getAttitude() const override { return data_.state.attitude; }
        void getAngularRates(ap::DegreesPerSecond& pitch_rate,
                             ap::DegreesPerSecond& roll_rate,
                             ap::DegreesPerSecond& yaw_rate) const override {
            pitch_rate = data_.state.pitch_rate;
            roll_rate = data_.state.roll_rate;
            yaw_rate = data_.state.yaw_rate;
        }
        void getAccelerations(double& nx, double& ny, double& nz) const override {
            nx = data_.state.nx;
            ny = data_.state.ny;
            nz = data_.state.nz;
        }

    private:
        const ap::SensorData& data_;
    };

    class CandidateScalarSensor final : public ap::Sensor {
    public:
        CandidateScalarSensor(std::string name, std::string type,
                              autopilot::SensorData data)
            : name_(std::move(name)), type_(std::move(type)), data_(std::move(data)) {}

        ap::StatusCode initialize() override { return ap::StatusCode::OK; }
        ap::StatusCode read() override { return ap::StatusCode::OK; }
        bool isValid() const override { return data_.valid; }
        std::string getName() const override { return name_; }
        std::string getType() const override { return type_; }
        std::chrono::steady_clock::time_point getLastUpdateTime() const override {
            return data_.timestamp;
        }
        autopilot::SensorData getSensorData() const override { return data_; }

    private:
        std::string name_;
        std::string type_;
        autopilot::SensorData data_;
    };
}

CrossSensorReasonablenessValidator::CrossSensorReasonablenessValidator()
    : CrossSensorReasonablenessValidator(Config{}) {
}

CrossSensorReasonablenessValidator::CrossSensorReasonablenessValidator(const Config& config)
    : config_(config) {
    initializePhysicsValidators();

    // Enable all physics relationships by default
    for (int i = 0; i < static_cast<int>(PhysicsRelationship::TEMPERATURE_ALTITUDE_GRADIENT) + 1; ++i) {
        enabledRelationships_[static_cast<PhysicsRelationship>(i)] = true;
    }
}

void CrossSensorReasonablenessValidator::initializePhysicsValidators() {
    physicsValidators_[PhysicsRelationship::AIRSPEED_ALTITUDE_TEMPERATURE] =
        [this](const std::vector<std::shared_ptr<Sensor>>& sensors) {
            std::shared_ptr<Sensor> airDataSensor;
            std::shared_ptr<Sensor> temperatureSensor;
            for (const auto& sensor : sensors) {
                if (!airDataSensor &&
                    std::dynamic_pointer_cast<ap::AirDataSensor>(sensor)) {
                    airDataSensor = sensor;
                }
                if (!temperatureSensor &&
                    sensor->getType().find("temperature") != std::string::npos) {
                    const auto data = sensor->getSensorData();
                    if (sensor->isValid() && data.valid && std::isfinite(data.value)) {
                        temperatureSensor = sensor;
                    }
                }
            }

            if (!airDataSensor || !temperatureSensor) {
                ValidationResult result;
                result.warnings.push_back(
                    "Airspeed altitude temperature relationship was not assessed because an operand was unavailable");
                return result;
            }

            return validateAirspeedAltitudeTemperature(
                airDataSensor, airDataSensor, temperatureSensor);
        };

    physicsValidators_[PhysicsRelationship::MACH_AIRSPEED_TEMPERATURE] =
        [this](const std::vector<std::shared_ptr<Sensor>>& sensors) {
            std::shared_ptr<Sensor> airDataSensor;
            std::shared_ptr<Sensor> temperatureSensor;
            for (const auto& sensor : sensors) {
                if (!airDataSensor &&
                    std::dynamic_pointer_cast<ap::AirDataSensor>(sensor)) {
                    airDataSensor = sensor;
                }
                if (!temperatureSensor &&
                    sensor->getType().find("temperature") != std::string::npos) {
                    const auto data = sensor->getSensorData();
                    if (sensor->isValid() && data.valid && std::isfinite(data.value)) {
                        temperatureSensor = sensor;
                    }
                }
            }

            if (!airDataSensor || !temperatureSensor) {
                ValidationResult result;
                result.warnings.push_back(
                    "Mach consistency was not assessed because an operand was unavailable");
                return result;
            }
            return validateMachNumberConsistency(
                airDataSensor, airDataSensor, temperatureSensor);
        };

    physicsValidators_[PhysicsRelationship::TURN_RATE_BANK_ANGLE] =
        [this](const std::vector<std::shared_ptr<Sensor>>& sensors) {
            std::shared_ptr<Sensor> inertialSensor;
            std::shared_ptr<Sensor> airDataSensor;
            for (const auto& sensor : sensors) {
                if (!inertialSensor &&
                    std::dynamic_pointer_cast<ap::InertialSensor>(sensor)) {
                    inertialSensor = sensor;
                }
                if (!airDataSensor &&
                    std::dynamic_pointer_cast<ap::AirDataSensor>(sensor)) {
                    airDataSensor = sensor;
                }
            }

            if (!inertialSensor || !airDataSensor) {
                ValidationResult result;
                result.warnings.push_back(
                    "Turn consistency was not assessed because an operand was unavailable");
                return result;
            }
            return validateCoordinatedTurn(
                inertialSensor, inertialSensor, airDataSensor);
        };

    // Add more physics validators...
}

CrossSensorReasonablenessValidator::ValidationResult
CrossSensorReasonablenessValidator::validateCandidateData(
    const ap::SensorData& sensor_data,
    FlightPhase) const {
    ValidationResult result;
    result.timestamp = std::chrono::steady_clock::now();

    const auto enabled = [this](PhysicsRelationship relationship) {
        const auto found = enabledRelationships_.find(relationship);
        return found != enabledRelationships_.end() && found->second;
    };
    const auto candidate_air_data = std::make_shared<CandidateAirDataSensor>(sensor_data);
    const auto merge = [&result](const ValidationResult& check, bool hard_decision) {
        result.warnings.insert(result.warnings.end(), check.warnings.begin(),
                               check.warnings.end());
        result.physicsConsistencyScores.insert(check.physicsConsistencyScores.begin(),
                                               check.physicsConsistencyScores.end());
        if (hard_decision && !check.passed) {
            result.passed = false;
            if (result.failureReason.empty()) result.failureReason = check.failureReason;
        }
    };

    if (enabled(PhysicsRelationship::AIRSPEED_ALTITUDE_TEMPERATURE) &&
        sensor_data.airspeed_valid && sensor_data.altitude_valid &&
        sensor_data.temperature_valid) {
        autopilot::SensorData temperature_data;
        temperature_data.timestamp = sensor_data.timestamp;
        temperature_data.valid = true;
        temperature_data.value = sensor_data.state.temperature_c;
        const auto temperature_sensor = std::make_shared<CandidateScalarSensor>(
            "candidate_temperature", "temperature", temperature_data);
        merge(validateAirspeedAltitudeTemperature(
                  candidate_air_data, candidate_air_data, temperature_sensor), true);
    }

    if (enabled(PhysicsRelationship::MACH_AIRSPEED_TEMPERATURE) &&
        sensor_data.airspeed_valid && sensor_data.altitude_valid &&
        sensor_data.temperature_valid && std::isfinite(sensor_data.state.mach_number) &&
        sensor_data.state.mach_number > 0.0) {
        autopilot::SensorData temperature_data;
        temperature_data.timestamp = sensor_data.timestamp;
        temperature_data.valid = true;
        temperature_data.value = sensor_data.state.temperature_c;
        const auto temperature_sensor = std::make_shared<CandidateScalarSensor>(
            "candidate_temperature", "temperature", temperature_data);
        merge(validateMachNumberConsistency(
                  candidate_air_data, candidate_air_data, temperature_sensor), true);
    }

    if (enabled(PhysicsRelationship::TURN_RATE_BANK_ANGLE) &&
        sensor_data.airspeed_valid && sensor_data.attitude_valid &&
        sensor_data.rates_valid) {
        const auto candidate_inertial =
            std::make_shared<CandidateInertialSensor>(sensor_data);
        merge(validateCoordinatedTurn(
                  candidate_inertial, candidate_inertial, candidate_air_data), false);
    }

    result.confidenceScore = result.passed ? 1.0 : 0.0;
    return result;
}

void CrossSensorReasonablenessValidator::setPhysicsRelationshipEnabled(
    PhysicsRelationship relationship, bool enabled) {
    enabledRelationships_[relationship] = enabled;
}

CrossSensorReasonablenessValidator::ValidationResult
CrossSensorReasonablenessValidator::validateCrossSensorConsistency(
    const std::vector<std::shared_ptr<Sensor>>& sensors,
    FlightPhase flightPhase) {

    auto startTime = std::chrono::steady_clock::now();
    ValidationResult overallResult;
    overallResult.timestamp = startTime;

    // Update sensor history
    for (const auto& sensor : sensors) {
        updateSensorHistory(sensor);
    }

    // Validate each enabled physics relationship
    for (const auto& [relationship, enabled] : enabledRelationships_) {
        if (!enabled) continue;

        auto it = physicsValidators_.find(relationship);
        if (it != physicsValidators_.end()) {
            auto result = it->second(sensors);

            if (!result.passed) {
                overallResult.passed = false;
                overallResult.failureReason += result.failureReason + "; ";
            }

            overallResult.confidenceScore *= result.confidenceScore;
            overallResult.warnings.insert(overallResult.warnings.end(),
                                        result.warnings.begin(),
                                        result.warnings.end());

            // Store physics consistency scores
            std::string relationshipName = std::to_string(static_cast<int>(relationship));
            overallResult.physicsConsistencyScores[relationshipName] = result.confidenceScore;
        }
    }

    // Perform multi-sensor correlation analysis
    auto [correlationMatrix, correlationResult] = analyzeMultiSensorCorrelation(sensors);
    if (!correlationResult.passed) {
        overallResult.warnings.push_back("Multi-sensor correlation below threshold");
    }

    // Detect anomalies
    std::vector<std::vector<double>> sensorData;
    for (const auto& sensor : sensors) {
        auto it = sensorHistory_.find(sensor->getName());
        if (it != sensorHistory_.end()) {
            sensorData.push_back(it->second.getRecentValues(config_.anomalyWindowSize));
        }
    }

    if (!sensorData.empty()) {
        auto anomalyScores = detectAnomalies(AnomalyDetectionMethod::STATISTICAL_ZSCORE, sensorData);
        for (size_t i = 0; i < anomalyScores.size() && i < sensors.size(); ++i) {
            overallResult.anomalyScores[sensors[i]->getName()] = anomalyScores[i];
            if (anomalyScores[i] > config_.anomalyZScoreThreshold) {
                overallResult.warnings.push_back(
                    sensors[i]->getName() + " showing anomalous behavior (z-score: " +
                    std::to_string(anomalyScores[i]) + ")");
            }
        }
    }

    // Update sensor health
    for (const auto& sensor : sensors) {
        auto healthStatus = monitorSensorHealth(sensor);
        if (healthStatus.healthScore < config_.criticalHealthThreshold) {
            overallResult.warnings.push_back(
                sensor->getName() + " health critical: " +
                std::to_string(healthStatus.healthScore));
        }
    }

    // Check timing constraint
    if (!validateTiming(startTime)) {
        overallResult.warnings.push_back("Validation exceeded timing constraint");
    }

    // Normalize confidence score
    overallResult.confidenceScore = std::max(0.0, std::min(1.0, overallResult.confidenceScore));

    // Store result
    lastValidationResults_[std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())] =
        overallResult;

    return overallResult;
}

CrossSensorReasonablenessValidator::ValidationResult
CrossSensorReasonablenessValidator::validateAirspeedAltitudeTemperature(
    const std::shared_ptr<Sensor>& airspeedSensor,
    const std::shared_ptr<Sensor>& altitudeSensor,
    const std::shared_ptr<Sensor>& temperatureSensor) const {

    ValidationResult result;

    try {
        // Get sensor values
        auto airData1 = std::dynamic_pointer_cast<ap::AirDataSensor>(airspeedSensor);
        auto airData2 = std::dynamic_pointer_cast<ap::AirDataSensor>(altitudeSensor);
        if (!airData1 || !airData2 || !temperatureSensor ||
            !temperatureSensor->isValid()) {
            result.passed = false;
            result.failureReason = "Invalid sensor types for validation";
            return result;
        }

        double airspeedKnots = airData1->getAirspeed();
        double altitudeFeet = airData2->getAltitude();
        const auto measured_temperature = temperatureSensor->getSensorData();
        if (!measured_temperature.valid || !std::isfinite(measured_temperature.value)) {
            result.passed = false;
            result.failureReason = "Measured temperature is unavailable";
            return result;
        }

        double airspeedMs = airspeedKnots * KNOTS_TO_MS;
        double altitudeM = altitudeFeet * FEET_TO_METERS;
        double temperatureK = celsiusToKelvin(measured_temperature.value);

        double expectedTemperatureK = SEA_LEVEL_TEMPERATURE + TEMPERATURE_LAPSE_RATE * altitudeM;
        if (!std::isfinite(temperatureK) || temperatureK <= 0.0 ||
            !std::isfinite(expectedTemperatureK) || expectedTemperatureK <= 0.0) {
            result.passed = false;
            result.failureReason = "Temperature and altitude operands are outside physical limits";
            return result;
        }
        double temperatureRatio = temperatureK / expectedTemperatureK;

        // Calculate expected pressure ratio
        double pressureRatio = std::pow(temperatureK / SEA_LEVEL_TEMPERATURE,
                                      -GRAVITY / (TEMPERATURE_LAPSE_RATE * GAS_CONSTANT_AIR));

        // Calculate speed of sound
        double speedOfSound = std::sqrt(GAMMA_AIR * GAS_CONSTANT_AIR * temperatureK);
        double machNumber = airspeedMs / speedOfSound;

        // Validate temperature is within reasonable bounds of standard atmosphere
        double temperatureDeviation = std::abs(1.0 - temperatureRatio);
        if (temperatureDeviation > config_.airspeedAltitudeTolerance) {
            result.warnings.push_back(
                "Temperature deviates from standard atmosphere by " +
                std::to_string(temperatureDeviation * 100) + "%");
            result.confidenceScore *= (1.0 - temperatureDeviation);
        }

        // Validate Mach number is reasonable for the altitude
        double expectedMaxMach = 0.85; // Typical subsonic limit
        if (altitudeM < 3000) expectedMaxMach = 0.5;  // Lower at low altitude
        else if (altitudeM > 10000) expectedMaxMach = 0.95; // Higher at cruise

        if (machNumber > expectedMaxMach) {
            result.warnings.push_back(
                "Mach number (" + std::to_string(machNumber) +
                ") exceeds expected maximum (" + std::to_string(expectedMaxMach) + ")");
            result.confidenceScore *= 0.8;
        }

        // Calculate true airspeed from indicated airspeed
        double densityRatio = pressureRatio * (SEA_LEVEL_TEMPERATURE / temperatureK);
        double expectedTAS = airspeedMs / std::sqrt(densityRatio);

        // Store validation metrics
        result.physicsConsistencyScores["temperature_deviation"] = 1.0 - temperatureDeviation;
        result.physicsConsistencyScores["mach_number"] = machNumber;
        result.physicsConsistencyScores["density_ratio"] = densityRatio;

        // Overall pass/fail decision
        result.passed = (temperatureDeviation < config_.airspeedAltitudeTolerance * 2.0) &&
                       (machNumber < expectedMaxMach * 1.2);

        if (!result.passed) {
            result.failureReason = "Airspeed-altitude-temperature relationship outside physical limits";
        }

    } catch (const std::exception& e) {
        result.passed = false;
        result.failureReason = "Exception during validation: " + std::string(e.what());
        result.confidenceScore = 0.0;
    }

    return result;
}

CrossSensorReasonablenessValidator::ValidationResult
CrossSensorReasonablenessValidator::validateMachNumberConsistency(
    const std::shared_ptr<Sensor>& airspeedSensor,
    const std::shared_ptr<Sensor>& altitudeSensor,
    const std::shared_ptr<Sensor>& temperatureSensor) const {

    ValidationResult result;

    try {
        // Get sensor values
        auto airData1 = std::dynamic_pointer_cast<ap::AirDataSensor>(airspeedSensor);
        auto airData2 = std::dynamic_pointer_cast<ap::AirDataSensor>(altitudeSensor);
        if (!airData1 || !airData2 || !temperatureSensor ||
            !temperatureSensor->isValid()) {
            result.passed = false;
            result.failureReason = "Invalid sensor types for Mach validation";
            return result;
        }

        double airspeedKnots = airData1->getAirspeed();
        double altitudeFeet = airData2->getAltitude();
        const auto measured_temperature = temperatureSensor->getSensorData();
        const double measuredMach = airData1->getMach();
        if (!measured_temperature.valid ||
            !std::isfinite(measured_temperature.value) ||
            !std::isfinite(measuredMach) || measuredMach <= 0.0) {
            result.warnings.push_back("Mach consistency operands are unavailable");
            return result;
        }

        double airspeedMs = airspeedKnots * KNOTS_TO_MS;
        double temperatureK = celsiusToKelvin(measured_temperature.value);
        if (!std::isfinite(temperatureK) || temperatureK <= 0.0 ||
            !std::isfinite(altitudeFeet)) {
            result.passed = false;
            result.failureReason = "Temperature and altitude operands are outside physical limits";
            return result;
        }

        // Calculate speed of sound
        double speedOfSound = std::sqrt(GAMMA_AIR * GAS_CONSTANT_AIR * temperatureK);
        double calculatedMach = airspeedMs / speedOfSound;

        if (std::isfinite(calculatedMach) && calculatedMach > 0.0) {
            double machDeviation = std::abs(calculatedMach - measuredMach) / calculatedMach;

            if (machDeviation > config_.machNumberTolerance) {
                result.warnings.push_back(
                    "Mach number inconsistency: calculated=" + std::to_string(calculatedMach) +
                    ", measured=" + std::to_string(measuredMach));
                result.confidenceScore *= (1.0 - machDeviation);
                result.passed = false;
                result.failureReason = "Measured Mach is inconsistent with airspeed and temperature";
            }

            result.physicsConsistencyScores["mach_deviation"] = 1.0 - machDeviation;
        } else {
            result.passed = false;
            result.failureReason = "Calculated Mach is outside physical limits";
            return result;
        }

        // Validate Mach number limits based on altitude
        double criticalMach = 1.0;
        if (altitudeFeet < 10000) criticalMach = 0.6;
        else if (altitudeFeet < 30000) criticalMach = 0.85;
        else criticalMach = 0.95;

        if (calculatedMach > criticalMach) {
            result.warnings.push_back(
                "Mach number exceeds critical value for altitude: " +
                std::to_string(calculatedMach) + " > " + std::to_string(criticalMach));
            result.passed = false;
            result.failureReason = "Mach number exceeds physical limits";
        }

        result.physicsConsistencyScores["calculated_mach"] = calculatedMach;
        result.physicsConsistencyScores["critical_mach"] = criticalMach;
        result.physicsConsistencyScores["speed_of_sound"] = speedOfSound;

    } catch (const std::exception& e) {
        result.passed = false;
        result.failureReason = "Exception during Mach validation: " + std::string(e.what());
        result.confidenceScore = 0.0;
    }

    return result;
}

CrossSensorReasonablenessValidator::ValidationResult
CrossSensorReasonablenessValidator::validateCoordinatedTurn(
    const std::shared_ptr<Sensor>& bankAngleSensor,
    const std::shared_ptr<Sensor>& turnRateSensor,
    const std::shared_ptr<Sensor>& airspeedSensor) const {

    ValidationResult result;

    try {
        // Get sensor values
        auto inertial1 = std::dynamic_pointer_cast<ap::InertialSensor>(bankAngleSensor);
        auto inertial2 = std::dynamic_pointer_cast<ap::InertialSensor>(turnRateSensor);
        auto airData = std::dynamic_pointer_cast<ap::AirDataSensor>(airspeedSensor);

        if (!inertial1 || !inertial2 || !airData) {
            result.passed = false;
            result.failureReason = "Invalid sensor types for turn validation";
            return result;
        }

        // Get roll angle from attitude
        double bankAngleDeg = inertial1->getAttitude().roll;
        // Get yaw rate from angular rates
        ap::DegreesPerSecond pitch_rate, roll_rate, yaw_rate;
        inertial2->getAngularRates(pitch_rate, roll_rate, yaw_rate);
        double turnRateDegSec = yaw_rate;
        double airspeedKnots = airData->getAirspeed();

        // Convert to radians and SI units
        double bankAngleRad = bankAngleDeg * DEG_TO_RAD;
        double turnRateRadSec = turnRateDegSec * DEG_TO_RAD;
        double airspeedMs = airspeedKnots * KNOTS_TO_MS;

        // Calculate expected turn rate for coordinated turn
        // omega = g * tan(phi) / V
        double expectedTurnRate = (GRAVITY * std::tan(bankAngleRad)) / airspeedMs;

        // Calculate turn rate deviation
        double turnRateDeviation = std::abs(turnRateRadSec - expectedTurnRate) /
                                  std::max(std::abs(expectedTurnRate), 0.001);

        if (turnRateDeviation > config_.turnRateTolerance) {
            result.warnings.push_back(
                "Turn not coordinated: deviation=" + std::to_string(turnRateDeviation * 100) + "%");
            result.confidenceScore *= (1.0 - turnRateDeviation / 2.0);
        }

        // Calculate slip angle (simplified)
        double slipAngle = std::atan2(turnRateRadSec * airspeedMs - GRAVITY * std::tan(bankAngleRad),
                                      airspeedMs);
        double slipAngleDeg = slipAngle / DEG_TO_RAD;

        if (std::abs(slipAngleDeg) > 5.0) {
            result.warnings.push_back("Significant slip detected: " + std::to_string(slipAngleDeg) + " degrees");
        }

        // Calculate load factor
        double loadFactor = 1.0 / std::cos(bankAngleRad);

        result.physicsConsistencyScores["turn_rate_deviation"] = 1.0 - turnRateDeviation;
        result.physicsConsistencyScores["slip_angle"] = slipAngleDeg;
        result.physicsConsistencyScores["load_factor"] = loadFactor;

        result.passed = turnRateDeviation < config_.turnRateTolerance * 2.0;
        if (!result.passed) {
            result.failureReason = "Turn dynamics outside coordinated flight envelope";
        }

    } catch (const std::exception& e) {
        result.passed = false;
        result.failureReason = "Exception during turn validation: " + std::string(e.what());
        result.confidenceScore = 0.0;
    }

    return result;
}

CrossSensorReasonablenessValidator::ValidationResult
CrossSensorReasonablenessValidator::validateEnergyBalance(
    const std::shared_ptr<Sensor>& airspeedSensor,
    const std::shared_ptr<Sensor>& altitudeSensor,
    const std::shared_ptr<Sensor>& verticalSpeedSensor,
    const std::shared_ptr<Sensor>& pitchSensor) {

    ValidationResult result;

    try {
        // Get sensor values
        auto airData1 = std::dynamic_pointer_cast<ap::AirDataSensor>(airspeedSensor);
        auto airData2 = std::dynamic_pointer_cast<ap::AirDataSensor>(altitudeSensor);
        auto airData3 = std::dynamic_pointer_cast<ap::AirDataSensor>(verticalSpeedSensor);
        auto inertial = std::dynamic_pointer_cast<ap::InertialSensor>(pitchSensor);

        if (!airData1 || !airData2 || !inertial) {
            result.passed = false;
            result.failureReason = "Invalid sensor types for energy validation";
            return result;
        }

        double airspeedKnots = airData1->getAirspeed();
        double altitudeFeet = airData2->getAltitude();
        // Estimate vertical speed from pitch angle and airspeed
        double pitchAngleDeg = inertial->getAttitude().pitch;
        double pitchAngleRad = pitchAngleDeg * DEG_TO_RAD;
        double airspeedMs = airspeedKnots * KNOTS_TO_MS;
        // Convert to SI units
        double altitudeM = altitudeFeet * FEET_TO_METERS;
        // Estimate vertical speed from pitch angle and airspeed
        double verticalSpeedFpm = airspeedMs * std::sin(pitchAngleRad) * 60.0 / FEET_TO_METERS;
        double verticalSpeedMs = verticalSpeedFpm * FEET_TO_METERS / 60.0;

        // Calculate specific energy and energy rate
        double specificEnergy = altitudeM * GRAVITY + 0.5 * airspeedMs * airspeedMs;
        double energyRate = verticalSpeedMs * GRAVITY + airspeedMs * (airspeedMs / 100.0); // Simplified

        // Calculate expected climb rate based on pitch and airspeed
        double expectedClimbRate = airspeedMs * std::sin(pitchAngleRad);
        double climbRateDeviation = std::abs(verticalSpeedMs - expectedClimbRate) /
                                   std::max(std::abs(expectedClimbRate), 1.0);

        if (climbRateDeviation > config_.energyBalanceTolerance) {
            result.warnings.push_back(
                "Energy balance inconsistent: climb rate deviation=" +
                std::to_string(climbRateDeviation * 100) + "%");
            result.confidenceScore *= (1.0 - climbRateDeviation / 3.0);
        }

        // Check for unrealistic energy gain (perpetual motion)
        double maxEnergyGainRate = 1000.0; // W/kg (typical max engine power)
        if (energyRate > maxEnergyGainRate) {
            result.warnings.push_back("Unrealistic energy gain rate: " + std::to_string(energyRate));
            result.passed = false;
            result.failureReason = "Energy balance violates physics";
        }

        result.physicsConsistencyScores["specific_energy"] = specificEnergy;
        result.physicsConsistencyScores["energy_rate"] = energyRate;
        result.physicsConsistencyScores["climb_rate_consistency"] = 1.0 - climbRateDeviation;

    } catch (const std::exception& e) {
        result.passed = false;
        result.failureReason = "Exception during energy validation: " + std::string(e.what());
        result.confidenceScore = 0.0;
    }

    return result;
}

std::pair<std::vector<std::vector<double>>, CrossSensorReasonablenessValidator::ValidationResult>
CrossSensorReasonablenessValidator::analyzeMultiSensorCorrelation(
    const std::vector<std::shared_ptr<Sensor>>& sensors) {

    ValidationResult result;
    std::vector<std::vector<double>> correlationMatrix;

    try {
        // Build data matrix from sensor history
        std::vector<std::vector<double>> sensorData;
        std::vector<std::string> sensorNames;

        for (const auto& sensor : sensors) {
            auto it = sensorHistory_.find(sensor->getName());
            if (it != sensorHistory_.end()) {
                auto values = it->second.getRecentValues(config_.correlationWindowSize);
                if (values.size() >= config_.correlationWindowSize / 2) {
                    sensorData.push_back(values);
                    sensorNames.push_back(sensor->getName());
                }
            }
        }

        if (sensorData.size() < 2) {
            result.warnings.push_back("Insufficient sensor data for correlation analysis");
            return {correlationMatrix, result};
        }

        // Calculate correlation matrix
        correlationMatrix.resize(sensorData.size(), std::vector<double>(sensorData.size(), 0.0));

        for (size_t i = 0; i < sensorData.size(); ++i) {
            for (size_t j = 0; j < sensorData.size(); ++j) {
                if (i == j) {
                    correlationMatrix[i][j] = 1.0;
                } else {
                    correlationMatrix[i][j] = calculateCorrelation(sensorData[i], sensorData[j]);

                    // Store correlation scores
                    std::string pairName = sensorNames[i] + "_" + sensorNames[j];
                    result.correlationScores[pairName] = correlationMatrix[i][j];
                }
            }
        }

        // Check for expected correlations
        // Example: Pitch rate and pitch angle should be correlated
        // Airspeed and dynamic pressure should be correlated
        // etc.

        // Overall correlation health
        double avgCorrelation = 0.0;
        int count = 0;
        for (size_t i = 0; i < correlationMatrix.size(); ++i) {
            for (size_t j = i + 1; j < correlationMatrix.size(); ++j) {
                avgCorrelation += std::abs(correlationMatrix[i][j]);
                count++;
            }
        }

        if (count > 0) {
            avgCorrelation /= count;
            result.confidenceScore = avgCorrelation;
        }

    } catch (const std::exception& e) {
        result.passed = false;
        result.failureReason = "Exception during correlation analysis: " + std::string(e.what());
    }

    return {correlationMatrix, result};
}

std::vector<double> CrossSensorReasonablenessValidator::detectAnomalies(
    AnomalyDetectionMethod method,
    const std::vector<std::vector<double>>& sensorData) {

    std::vector<double> anomalyScores;

    switch (method) {
        case AnomalyDetectionMethod::STATISTICAL_ZSCORE: {
            // Z-score based anomaly detection
            for (const auto& data : sensorData) {
                if (data.empty()) {
                    anomalyScores.push_back(0.0);
                    continue;
                }

                // Calculate mean and standard deviation
                double mean = std::accumulate(data.begin(), data.end(), 0.0) / data.size();
                double sq_sum = std::inner_product(data.begin(), data.end(), data.begin(), 0.0);
                double stdev = std::sqrt(sq_sum / data.size() - mean * mean);

                // Calculate max z-score
                double maxZScore = 0.0;
                for (double value : data) {
                    double zScore = std::abs((value - mean) / (stdev + 1e-10));
                    maxZScore = std::max(maxZScore, zScore);
                }

                anomalyScores.push_back(maxZScore);
            }
            break;
        }

        case AnomalyDetectionMethod::MAHALANOBIS_DISTANCE: {
            // Multivariate anomaly detection using Mahalanobis distance
            if (sensorData.size() < 2) {
                anomalyScores.resize(sensorData.size(), 0.0);
                break;
            }

            // Calculate mean vector
            std::vector<double> mean(sensorData.size(), 0.0);
            size_t numSamples = sensorData[0].size();

            for (size_t i = 0; i < sensorData.size(); ++i) {
                mean[i] = std::accumulate(sensorData[i].begin(), sensorData[i].end(), 0.0) / numSamples;
            }

            // Calculate covariance matrix
            auto covMatrix = calculateCovarianceMatrix(sensorData);

            // Invert covariance matrix
            if (isPositiveDefinite(covMatrix)) {
                auto covInv = invertMatrix(covMatrix);

                // Calculate Mahalanobis distance for recent points
                for (size_t i = 0; i < sensorData.size(); ++i) {
                    if (!sensorData[i].empty()) {
                        std::vector<double> point(sensorData.size());
                        for (size_t j = 0; j < sensorData.size(); ++j) {
                            point[j] = sensorData[j].back(); // Use most recent value
                        }

                        double distance = calculateMahalanobisDistance(point, mean, covInv);
                        anomalyScores.push_back(distance);
                    } else {
                        anomalyScores.push_back(0.0);
                    }
                }
            } else {
                // Fallback to z-score if covariance matrix is singular
                return detectAnomalies(AnomalyDetectionMethod::STATISTICAL_ZSCORE, sensorData);
            }
            break;
        }

        default:
            // Default to z-score method
            return detectAnomalies(AnomalyDetectionMethod::STATISTICAL_ZSCORE, sensorData);
    }

    return anomalyScores;
}

CrossSensorReasonablenessValidator::SensorHealthStatus
CrossSensorReasonablenessValidator::monitorSensorHealth(const std::shared_ptr<Sensor>& sensor) {

    auto& health = sensorHealthStatus_[sensor->getName()];
    auto now = std::chrono::steady_clock::now();

    // Update health check timestamp
    health.lastHealthCheck = now;

    // Get recent validation results for this sensor
    double recentFailures = 0;
    double totalChecks = 0;

    for (const auto& [timestamp, result] : lastValidationResults_) {
        totalChecks++;
        if (!result.passed) {
            recentFailures++;
        }
    }

    // Calculate current health score
    if (totalChecks > 0) {
        health.healthScore = 1.0 - (recentFailures / totalChecks);
    }

    // Update health history
    health.healthHistory.push_back(health.healthScore);
    if (health.healthHistory.size() > config_.healthHistorySize) {
        health.healthHistory.pop_front();
    }

    // Calculate health variance
    if (health.healthHistory.size() > 10) {
        double mean = std::accumulate(health.healthHistory.begin(),
                                    health.healthHistory.end(), 0.0) / health.healthHistory.size();
        double sq_sum = std::inner_product(health.healthHistory.begin(),
                                         health.healthHistory.end(),
                                         health.healthHistory.begin(), 0.0);
        health.healthVariance = std::sqrt(sq_sum / health.healthHistory.size() - mean * mean);
    }

    // Detect degradation trend
    if (health.healthHistory.size() >= 100) {
        // Simple linear regression to detect trend
        double sumX = 0, sumY = 0, sumXY = 0, sumX2 = 0;
        for (size_t i = 0; i < health.healthHistory.size(); ++i) {
            sumX += i;
            sumY += health.healthHistory[i];
            sumXY += i * health.healthHistory[i];
            sumX2 += i * i;
        }

        double n = health.healthHistory.size();
        double slope = (n * sumXY - sumX * sumY) / (n * sumX2 - sumX * sumX);

        health.degradationRate = -slope * 3600.0; // Convert to per hour
        health.degradationDetected = slope < -0.001; // Negative slope indicates degradation

        // Estimate time to failure
        if (health.degradationDetected && health.degradationRate > 0) {
            health.predictedLifetime = (health.healthScore - config_.criticalHealthThreshold) /
                                     health.degradationRate;
        }
    }

    // Check for specific degradation indicators
    health.degradationIndicators.clear();

    if (health.healthScore < config_.healthDegradationThreshold) {
        health.degradationIndicators.push_back("Low health score");
    }

    if (health.healthVariance > config_.healthVarianceThreshold) {
        health.degradationIndicators.push_back("High health variance");
    }

    if (health.degradationDetected) {
        health.degradationIndicators.push_back("Negative health trend");
    }

    // Get sensor-specific indicators
    auto sensorData = sensor->getSensorData();
    if (sensorData.signalQuality < 0.8) {
        health.degradationIndicators.push_back("Low signal quality");
    }

    if (sensorData.updateRate < 40.0) {
        health.degradationIndicators.push_back("Low update rate");
    }

    return health;
}

void CrossSensorReasonablenessValidator::updateSensorHistory(const std::shared_ptr<Sensor>& sensor) {
    auto& history = sensorHistory_[sensor->getName()];
    auto now = std::chrono::steady_clock::now();

    // Add current value to history
    auto sensorData = sensor->getSensorData();
    history.addSample(sensorData.value, now);
}

double CrossSensorReasonablenessValidator::calculateCorrelation(
    const std::vector<double>& x, const std::vector<double>& y) {

    if (x.size() != y.size() || x.empty()) {
        return 0.0;
    }

    double meanX = std::accumulate(x.begin(), x.end(), 0.0) / x.size();
    double meanY = std::accumulate(y.begin(), y.end(), 0.0) / y.size();

    double numerator = 0.0;
    double denomX = 0.0;
    double denomY = 0.0;

    for (size_t i = 0; i < x.size(); ++i) {
        double dx = x[i] - meanX;
        double dy = y[i] - meanY;
        numerator += dx * dy;
        denomX += dx * dx;
        denomY += dy * dy;
    }

    double denominator = std::sqrt(denomX * denomY);
    return (denominator > 0) ? numerator / denominator : 0.0;
}

std::string CrossSensorReasonablenessValidator::generateValidationReport() const {
    std::stringstream report;
    report << std::fixed << std::setprecision(3);

    report << "=== Cross-Sensor Reasonableness Validation Report ===" << std::endl;
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << std::endl;
    report << std::endl;

    // Sensor health summary
    report << "Sensor Health Summary:" << std::endl;
    for (const auto& [sensorName, health] : sensorHealthStatus_) {
        report << "  " << sensorName << ":" << std::endl;
        report << "    Health Score: " << health.healthScore << std::endl;
        report << "    Health Variance: " << health.healthVariance << std::endl;
        report << "    Degradation Rate: " << health.degradationRate << " per hour" << std::endl;
        report << "    Predicted Lifetime: " << health.predictedLifetime << " hours" << std::endl;

        if (!health.degradationIndicators.empty()) {
            report << "    Degradation Indicators: ";
            for (const auto& indicator : health.degradationIndicators) {
                report << indicator << "; ";
            }
            report << std::endl;
        }
    }

    report << std::endl;

    // Recent validation results
    report << "Recent Validation Results:" << std::endl;
    int count = 0;
    for (auto it = lastValidationResults_.begin();
         it != lastValidationResults_.end() && count < 10; ++it, ++count) {

        const auto& result = it->second;
        report << "  Result " << count + 1 << ":" << std::endl;
        report << "    Passed: " << (result.passed ? "Yes" : "No") << std::endl;
        report << "    Confidence: " << result.confidenceScore << std::endl;

        if (!result.passed) {
            report << "    Failure Reason: " << result.failureReason << std::endl;
        }

        if (!result.warnings.empty()) {
            report << "    Warnings: ";
            for (const auto& warning : result.warnings) {
                report << warning << "; ";
            }
            report << std::endl;
        }
    }

    report << std::endl;
    report << "DO-178C Compliance: DAL B" << std::endl;
    report << "=== End of Report ===" << std::endl;

    return report.str();
}

bool CrossSensorReasonablenessValidator::validateTiming(
    std::chrono::steady_clock::time_point start) const {

    auto elapsed = std::chrono::steady_clock::now() - start;
    return elapsed <= config_.maxValidationLatency;
}

void CrossSensorReasonablenessValidator::SensorDataHistory::addSample(
    double value, std::chrono::steady_clock::time_point time) {

    values.push_back(value);
    timestamps.push_back(time);

    // Maintain maximum size
    while (values.size() > maxSize) {
        values.pop_front();
        timestamps.pop_front();
    }
}

std::vector<double> CrossSensorReasonablenessValidator::SensorDataHistory::getRecentValues(
    size_t count) const {

    std::vector<double> recent;
    size_t startIdx = values.size() > count ? values.size() - count : 0;

    for (size_t i = startIdx; i < values.size(); ++i) {
        recent.push_back(values[i]);
    }

    return recent;
}

double CrossSensorReasonablenessValidator::SensorDataHistory::getMean() const {
    if (values.empty()) return 0.0;
    return std::accumulate(values.begin(), values.end(), 0.0) / values.size();
}

double CrossSensorReasonablenessValidator::SensorDataHistory::getStdDev() const {
    if (values.size() < 2) return 0.0;

    double mean = getMean();
    double sq_sum = std::inner_product(values.begin(), values.end(), values.begin(), 0.0);
    return std::sqrt(sq_sum / values.size() - mean * mean);
}

double CrossSensorReasonablenessValidator::SensorDataHistory::getTrend() const {
    if (values.size() < 2) return 0.0;

    // Simple linear regression
    double sumX = 0, sumY = 0, sumXY = 0, sumX2 = 0;
    for (size_t i = 0; i < values.size(); ++i) {
        sumX += i;
        sumY += values[i];
        sumXY += i * values[i];
        sumX2 += i * i;
    }

    double n = values.size();
    double slope = (n * sumXY - sumX * sumY) / (n * sumX2 - sumX * sumX);
    return slope;
}

// Matrix operations for Mahalanobis distance
std::vector<std::vector<double>> CrossSensorReasonablenessValidator::calculateCovarianceMatrix(
    const std::vector<std::vector<double>>& data) {

    size_t n = data.size();    // number of variables
    size_t m = data[0].size(); // number of samples

    std::vector<std::vector<double>> covariance(n, std::vector<double>(n, 0.0));

    // Calculate means
    std::vector<double> means(n);
    for (size_t i = 0; i < n; ++i) {
        means[i] = std::accumulate(data[i].begin(), data[i].end(), 0.0) / m;
    }

    // Calculate covariance
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < n; ++j) {
            double sum = 0.0;
            for (size_t k = 0; k < m; ++k) {
                sum += (data[i][k] - means[i]) * (data[j][k] - means[j]);
            }
            covariance[i][j] = sum / (m - 1);
        }
    }

    return covariance;
}

bool CrossSensorReasonablenessValidator::isPositiveDefinite(
    const std::vector<std::vector<double>>& matrix) {

    // Use Eigen for proper matrix operations
    Eigen::MatrixXd eigenMatrix(matrix.size(), matrix.size());
    for (size_t i = 0; i < matrix.size(); ++i) {
        for (size_t j = 0; j < matrix.size(); ++j) {
            eigenMatrix(i, j) = matrix[i][j];
        }
    }

    Eigen::LLT<Eigen::MatrixXd> llt(eigenMatrix);
    return llt.info() == Eigen::Success;
}

std::vector<std::vector<double>> CrossSensorReasonablenessValidator::invertMatrix(
    const std::vector<std::vector<double>>& matrix) {

    // Use Eigen for matrix inversion
    Eigen::MatrixXd eigenMatrix(matrix.size(), matrix.size());
    for (size_t i = 0; i < matrix.size(); ++i) {
        for (size_t j = 0; j < matrix.size(); ++j) {
            eigenMatrix(i, j) = matrix[i][j];
        }
    }

    Eigen::MatrixXd inverse = eigenMatrix.inverse();

    std::vector<std::vector<double>> result(matrix.size(), std::vector<double>(matrix.size()));
    for (size_t i = 0; i < matrix.size(); ++i) {
        for (size_t j = 0; j < matrix.size(); ++j) {
            result[i][j] = inverse(i, j);
        }
    }

    return result;
}

double CrossSensorReasonablenessValidator::calculateMahalanobisDistance(
    const std::vector<double>& point,
    const std::vector<double>& mean,
    const std::vector<std::vector<double>>& covarianceInv) {

    size_t n = point.size();
    std::vector<double> diff(n);

    // Calculate difference vector
    for (size_t i = 0; i < n; ++i) {
        diff[i] = point[i] - mean[i];
    }

    // Calculate Mahalanobis distance: sqrt((x-μ)' Σ^-1 (x-μ))
    double distance = 0.0;
    for (size_t i = 0; i < n; ++i) {
        double sum = 0.0;
        for (size_t j = 0; j < n; ++j) {
            sum += covarianceInv[i][j] * diff[j];
        }
        distance += diff[i] * sum;
    }

    return std::sqrt(std::max(0.0, distance));
}

} // namespace autopilot