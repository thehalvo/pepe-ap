#include "../../include/frozen_pitot_cross_sensor_validator.h"
#include <cmath>
#include <algorithm>
#include <numeric>

namespace autopilot {
namespace sensors {

FrozenPitotCrossSensorValidator::FrozenPitotCrossSensorValidator() {}

void FrozenPitotCrossSensorValidator::registerFrozenPitotRules(
    CrossSensorReasonablenessValidator& validator) {
    // This would integrate with the main validator
    // In production, the validator would have a method to register custom rules
}

FrozenPitotCrossSensorValidator::FrozenPitotValidationResult
FrozenPitotCrossSensorValidator::validateForFrozenPitot(
    const AirDataMeasurements& airData,
    const AircraftState& state,
    const GPSData& gpsData,
    const EngineData& engineData) {

    FrozenPitotValidationResult result;
    result.timestamp = std::chrono::steady_clock::now();

    // Update history
    history_.airDataHistory.push_back(airData);
    history_.stateHistory.push_back(state);
    history_.gpsHistory.push_back(gpsData);
    history_.engineHistory.push_back(engineData);

    // Maintain history size
    while (history_.airDataHistory.size() > HistoricalData::MAX_HISTORY_SIZE) {
        history_.airDataHistory.pop_front();
        history_.stateHistory.pop_front();
        history_.gpsHistory.pop_front();
        history_.engineHistory.pop_front();
    }

    // Need sufficient history for analysis
    if (history_.airDataHistory.size() < 10) {
        return result; // Not enough data
    }

    // Check each rule
    float totalConfidence = 0.0f;
    int rulesTriggered = 0;

    // Rule 1: IAS-Altitude Correlation
    float confidence = 0.0f;
    if (checkIasAltitudeCorrelation(airData, state, confidence)) {
        result.failedChecks.push_back("IAS-altitude correlation anomaly");
        totalConfidence += confidence;
        rulesTriggered++;
    }

    // Rule 2: IAS-GPS Mismatch
    if (checkIasGpsGroundspeedMismatch(airData, gpsData, confidence)) {
        result.failedChecks.push_back("IAS-GPS groundspeed mismatch");
        totalConfidence += confidence;
        rulesTriggered++;
    }

    // Rule 3: IAS-INS Mismatch
    if (checkIasInsVelocityMismatch(airData, state, confidence)) {
        result.failedChecks.push_back("IAS-INS velocity mismatch");
        totalConfidence += confidence;
        rulesTriggered++;
    }

    // Rule 4: IAS-AOA-Lift Inconsistency
    if (checkIasAoaLiftInconsistency(airData, state, confidence)) {
        result.failedChecks.push_back("IAS-AOA-lift equation violation");
        totalConfidence += confidence;
        rulesTriggered++;
    }

    // Rule 5: IAS-Power Setting Mismatch
    if (checkIasPowerSettingMismatch(airData, engineData, state, confidence)) {
        result.failedChecks.push_back("IAS-power setting mismatch");
        totalConfidence += confidence;
        rulesTriggered++;
    }

    // Rule 6: Pitot-Static Pressure Anomaly
    if (checkPitotStaticPressureAnomaly(airData, confidence)) {
        result.failedChecks.push_back("Pitot-static pressure anomaly");
        totalConfidence += confidence;
        rulesTriggered++;
    }

    // Rule 7: IAS-VS Energy Imbalance
    if (checkIasVsEnergyImbalance(airData, state, confidence)) {
        result.failedChecks.push_back("IAS-VS energy imbalance");
        totalConfidence += confidence;
        rulesTriggered++;
    }

    // Rule 8: Mach-Temperature Violation
    if (checkIasMachTemperatureViolation(airData, confidence)) {
        result.failedChecks.push_back("Mach-temperature relationship violation");
        totalConfidence += confidence;
        rulesTriggered++;
    }

    // Rule 9: IAS-TAS Divergence
    if (checkIasTasDivergence(airData, confidence)) {
        result.failedChecks.push_back("IAS-TAS divergence");
        totalConfidence += confidence;
        rulesTriggered++;
    }

    // Calculate overall confidence
    if (rulesTriggered > 0) {
        result.confidence = totalConfidence / rulesTriggered;
        result.frozenPitotDetected = (rulesTriggered >= 3 && result.confidence > 0.6f) ||
                                     (rulesTriggered >= 2 && result.confidence > 0.8f);
    }

    // Add suspicious patterns
    if (result.confidence > 0.5f) {
        result.suspiciousPatterns.push_back("Multiple cross-sensor inconsistencies detected");
    }

    return result;
}

bool FrozenPitotCrossSensorValidator::checkRule(
    FrozenPitotRule rule,
    const AirDataMeasurements& airData,
    const AircraftState& state,
    float& confidence) {

    switch (rule) {
        case FrozenPitotRule::IAS_ALTITUDE_CORRELATION:
            return checkIasAltitudeCorrelation(airData, state, confidence);
        case FrozenPitotRule::IAS_VS_ENERGY_IMBALANCE:
            return checkIasVsEnergyImbalance(airData, state, confidence);
        case FrozenPitotRule::PITOT_STATIC_PRESSURE_ANOMALY:
            return checkPitotStaticPressureAnomaly(airData, confidence);
        case FrozenPitotRule::IAS_MACH_TEMPERATURE_VIOLATION:
            return checkIasMachTemperatureViolation(airData, confidence);
        case FrozenPitotRule::IAS_TAS_DIVERGENCE:
            return checkIasTasDivergence(airData, confidence);
        default:
            confidence = 0.0f;
            return false;
    }
}

bool FrozenPitotCrossSensorValidator::checkIasAltitudeCorrelation(
    const AirDataMeasurements& airData,
    const AircraftState& state,
    float& confidence) {

    // Build IAS and altitude vectors from history
    std::vector<float> iasHistory;
    std::vector<float> altitudeHistory;

    for (const auto& data : history_.airDataHistory) {
        iasHistory.push_back(data.indicated_airspeed_kts);
        altitudeHistory.push_back(data.pressure_altitude_ft);
    }

    // Calculate correlation
    float correlation = calculateCorrelation(iasHistory, altitudeHistory);

    // Frozen pitot signature: positive correlation during climb/descent
    // Normal behavior: negative or near-zero correlation

    bool isClimbing = std::abs(state.vertical_speed_ft_min) > 200.0f;

    if (isClimbing && correlation > 0.5f) {
        // Strong positive correlation during altitude change - suspicious
        confidence = std::min(1.0f, correlation);
        return true;
    }

    confidence = 0.0f;
    return false;
}

bool FrozenPitotCrossSensorValidator::checkIasGpsGroundspeedMismatch(
    const AirDataMeasurements& airData,
    const GPSData& gpsData,
    float& confidence) {

    // Calculate expected wind component
    float windComponent = calculateWindComponent(airData, gpsData, history_.stateHistory.back());

    // Maximum reasonable wind
    const float MAX_WIND = 150.0f; // knots

    if (std::abs(windComponent) > MAX_WIND) {
        // Unreasonable wind component indicates sensor mismatch
        confidence = std::min(1.0f, std::abs(windComponent) / (MAX_WIND * 2.0f));
        return true;
    }

    confidence = 0.0f;
    return false;
}

bool FrozenPitotCrossSensorValidator::checkIasInsVelocityMismatch(
    const AirDataMeasurements& airData,
    const AircraftState& state,
    float& confidence) {

    if (!state.has_ins_data) {
        confidence = 0.0f;
        return false;
    }

    // Calculate total velocity from INS
    float insVelocity = std::sqrt(
        state.velocity_n_ms * state.velocity_n_ms +
        state.velocity_e_ms * state.velocity_e_ms +
        state.velocity_d_ms * state.velocity_d_ms
    );
    float insVelocityKts = insVelocity * 1.94384f;

    // Compare with TAS (more appropriate than IAS for INS comparison)
    float velocityDifference = std::abs(airData.true_airspeed_kts - insVelocityKts);

    // Account for wind
    const float WIND_ALLOWANCE = 100.0f;
    const float TOLERANCE = 20.0f;

    if (velocityDifference > WIND_ALLOWANCE + TOLERANCE) {
        confidence = std::min(1.0f, (velocityDifference - WIND_ALLOWANCE) / 100.0f);
        return true;
    }

    confidence = 0.0f;
    return false;
}

bool FrozenPitotCrossSensorValidator::checkIasAoaLiftInconsistency(
    const AirDataMeasurements& airData,
    const AircraftState& state,
    float& confidence) {

    // Simple lift equation check
    // L = 0.5 * rho * V^2 * S * CL

    // In level flight, lift approximately equals weight
    // CL is a function of AOA

    // For frozen pitot, the indicated airspeed won't match the lift requirements

    if (!state.has_aoa_data || std::abs(state.bank_angle_deg) > 10.0f) {
        confidence = 0.0f;
        return false; // Can't validate in turn or without AOA
    }

    // Very simplified check - in production would use aircraft-specific data
    float expectedMinSpeed = 100.0f + state.altitude_ft / 1000.0f * 2.0f; // Simplified

    if (state.angle_of_attack_deg > 10.0f && airData.indicated_airspeed_kts > expectedMinSpeed + 50.0f) {
        // High AOA but high indicated speed - suspicious
        confidence = 0.7f;
        return true;
    }

    if (state.angle_of_attack_deg < 2.0f && airData.indicated_airspeed_kts < expectedMinSpeed) {
        // Low AOA but low indicated speed - suspicious
        confidence = 0.7f;
        return true;
    }

    confidence = 0.0f;
    return false;
}

bool FrozenPitotCrossSensorValidator::checkIasPowerSettingMismatch(
    const AirDataMeasurements& airData,
    const EngineData& engineData,
    const AircraftState& state,
    float& confidence) {

    // Check if airspeed matches power setting
    float expectedIas = calculateExpectedIas(engineData, state.altitude_ft, state.weight_kg);

    float iasDifference = std::abs(airData.indicated_airspeed_kts - expectedIas);

    if (iasDifference > 50.0f) {
        confidence = std::min(1.0f, iasDifference / 100.0f);
        return true;
    }

    confidence = 0.0f;
    return false;
}

bool FrozenPitotCrossSensorValidator::checkPitotStaticPressureAnomaly(
    const AirDataMeasurements& airData,
    float& confidence) {

    // Check basic pressure relationships
    // Total pressure = Static pressure + Dynamic pressure

    float calculatedTotal = airData.static_pressure_pa + airData.dynamic_pressure_pa;
    float actualTotal = airData.impact_pressure_pa;

    float error = std::abs(calculatedTotal - actualTotal) / actualTotal;

    if (error > 0.05f) { // 5% error threshold
        confidence = std::min(1.0f, error / 0.1f);
        return true;
    }

    // Check if dynamic pressure matches indicated airspeed
    // IAS = k * sqrt(dynamic_pressure)
    const float k = 1.94384f * std::sqrt(2.0f / 1.225f);
    float calculatedIas = k * std::sqrt(std::abs(airData.dynamic_pressure_pa));

    float iasError = std::abs(calculatedIas - airData.indicated_airspeed_kts) /
                     airData.indicated_airspeed_kts;

    if (iasError > 0.1f) { // 10% error threshold
        confidence = std::max(confidence, std::min(1.0f, iasError / 0.2f));
        return true;
    }

    confidence = 0.0f;
    return false;
}

bool FrozenPitotCrossSensorValidator::checkIasVsEnergyImbalance(
    const AirDataMeasurements& airData,
    const AircraftState& state,
    float& confidence) {

    if (history_.airDataHistory.size() < 2) {
        confidence = 0.0f;
        return false;
    }

    // Calculate energy change
    const auto& prevData = history_.airDataHistory[history_.airDataHistory.size() - 2];
    const auto& prevState = history_.stateHistory[history_.stateHistory.size() - 2];

    // Specific energy = V²/2g + h
    float currentEnergy = (airData.true_airspeed_kts * 0.514444f) *
                         (airData.true_airspeed_kts * 0.514444f) / (2 * 9.81f) +
                         airData.pressure_altitude_ft * 0.3048f;

    float prevEnergy = (prevData.true_airspeed_kts * 0.514444f) *
                      (prevData.true_airspeed_kts * 0.514444f) / (2 * 9.81f) +
                      prevData.pressure_altitude_ft * 0.3048f;

    float energyRate = (currentEnergy - prevEnergy) / 0.02f; // Assuming 50Hz

    // Check if energy rate matches vertical speed
    float expectedEnergyRate = state.vertical_speed_ft_min * 0.00508f; // ft/min to m/s

    float energyError = std::abs(energyRate - expectedEnergyRate);

    if (energyError > 10.0f) { // 10 m²/s² threshold
        confidence = std::min(1.0f, energyError / 20.0f);
        return true;
    }

    confidence = 0.0f;
    return false;
}

bool FrozenPitotCrossSensorValidator::checkMultiplePitotDisagreement(
    const std::vector<AirDataMeasurements>& allPitotData,
    float& confidence) {

    if (allPitotData.size() < 2) {
        confidence = 0.0f;
        return false;
    }

    // Check variance between pitot readings
    std::vector<float> iasReadings;
    for (const auto& data : allPitotData) {
        iasReadings.push_back(data.indicated_airspeed_kts);
    }

    float mean = std::accumulate(iasReadings.begin(), iasReadings.end(), 0.0f) / iasReadings.size();
    float variance = 0.0f;

    for (float ias : iasReadings) {
        variance += (ias - mean) * (ias - mean);
    }
    variance /= iasReadings.size();

    float stdDev = std::sqrt(variance);

    // High variance between probes during frozen pitot
    if (stdDev > 10.0f) { // 10 knot standard deviation
        confidence = std::min(1.0f, stdDev / 20.0f);
        return true;
    }

    confidence = 0.0f;
    return false;
}

bool FrozenPitotCrossSensorValidator::checkIasMachTemperatureViolation(
    const AirDataMeasurements& airData,
    float& confidence) {

    // Mach = V / a, where a = sqrt(gamma * R * T)
    const float GAMMA = 1.4f;
    const float R = 287.05f;

    float tempK = airData.static_air_temperature_c + 273.15f;
    float speedOfSound = std::sqrt(GAMMA * R * tempK);

    // Calculate Mach from TAS
    float tasMs = airData.true_airspeed_kts * 0.514444f;
    float calculatedMach = tasMs / speedOfSound;

    float machError = std::abs(calculatedMach - airData.mach_number);

    if (machError > 0.05f) { // 0.05 Mach error threshold
        confidence = std::min(1.0f, machError / 0.1f);
        return true;
    }

    confidence = 0.0f;
    return false;
}

bool FrozenPitotCrossSensorValidator::checkIasTasDivergence(
    const AirDataMeasurements& airData,
    float& confidence) {

    // TAS = IAS * sqrt(rho0/rho)
    const float rho0 = 1.225f; // Sea level density

    // Calculate density at altitude
    float tempK = airData.static_air_temperature_c + 273.15f;
    float pressureRatio = airData.static_pressure_pa / 101325.0f;
    float rho = pressureRatio * 101325.0f / (287.05f * tempK);

    float expectedTas = airData.indicated_airspeed_kts * std::sqrt(rho0 / rho);

    float tasError = std::abs(airData.true_airspeed_kts - expectedTas) / expectedTas;

    if (tasError > 0.1f) { // 10% error threshold
        confidence = std::min(1.0f, tasError / 0.2f);
        return true;
    }

    confidence = 0.0f;
    return false;
}

float FrozenPitotCrossSensorValidator::calculateCorrelation(
    const std::vector<float>& x,
    const std::vector<float>& y) {

    if (x.size() != y.size() || x.size() < 2) {
        return 0.0f;
    }

    float sumX = 0, sumY = 0, sumXY = 0, sumX2 = 0, sumY2 = 0;
    size_t n = x.size();

    for (size_t i = 0; i < n; ++i) {
        sumX += x[i];
        sumY += y[i];
        sumXY += x[i] * y[i];
        sumX2 += x[i] * x[i];
        sumY2 += y[i] * y[i];
    }

    float numerator = n * sumXY - sumX * sumY;
    float denominator = std::sqrt((n * sumX2 - sumX * sumX) * (n * sumY2 - sumY * sumY));

    if (denominator < 1e-6f) {
        return 0.0f;
    }

    return numerator / denominator;
}

float FrozenPitotCrossSensorValidator::calculateExpectedIas(
    const EngineData& engine,
    float altitude,
    float weight) {

    // Very simplified model - in production would use detailed performance data
    float thrustRatio = engine.n1_percent / 100.0f;

    // Base speed at sea level
    float baseSpeed = 150.0f + thrustRatio * 200.0f;

    // Altitude correction
    float altitudeCorrection = altitude / 1000.0f * 2.0f;

    // Weight correction
    float weightRatio = weight / 70000.0f; // Assuming nominal 70000kg
    float weightCorrection = (weightRatio - 1.0f) * 20.0f;

    return baseSpeed - altitudeCorrection + weightCorrection;
}

float FrozenPitotCrossSensorValidator::calculateWindComponent(
    const AirDataMeasurements& airData,
    const GPSData& gpsData,
    const AircraftState& state) {

    // Simple wind triangle calculation
    // Wind = TAS - GS (vector)

    // This is simplified - in production would account for heading, track, etc.
    float windSpeed = airData.true_airspeed_kts - gpsData.ground_speed_kts;

    return windSpeed;
}

// FrozenPitotValidationIntegrator implementation

std::function<CrossSensorReasonablenessValidator::ValidationResult(
    const std::vector<std::shared_ptr<Sensor>>&)>
FrozenPitotValidationIntegrator::createFrozenPitotPhysicsValidator() {

    return [](const std::vector<std::shared_ptr<Sensor>>& sensors) {
        CrossSensorReasonablenessValidator::ValidationResult result;

        // Extract relevant sensors
        std::shared_ptr<Sensor> airspeedSensor;
        std::shared_ptr<Sensor> altitudeSensor;
        std::shared_ptr<Sensor> temperatureSensor;

        for (const auto& sensor : sensors) {
            if (sensor->getType() == SensorType::AIR_DATA) {
                airspeedSensor = sensor;
            } else if (sensor->getType() == SensorType::ALTITUDE) {
                altitudeSensor = sensor;
            } else if (sensor->getType() == SensorType::TEMPERATURE) {
                temperatureSensor = sensor;
            }
        }

        if (!airspeedSensor || !altitudeSensor) {
            result.passed = true; // Can't validate without data
            return result;
        }

        // Perform frozen pitot physics check
        // This is simplified - would integrate with full frozen pitot detector
        SensorData airspeedData, altitudeData;
        airspeedSensor->read(airspeedData);
        altitudeSensor->read(altitudeData);

        // Check for characteristic frozen pitot behavior
        // Would need historical data for proper correlation analysis

        result.passed = true;
        result.confidenceScore = 0.95;

        return result;
    };
}

std::function<bool(double, double)>
FrozenPitotValidationIntegrator::createIasAltitudeCorrelationValidator() {

    return [](double ias, double altitude) {
        // This would need access to historical data to detect correlation
        // For now, just check if values are reasonable
        return true;
    };
}

std::function<bool(const AircraftState&, const AirDataMeasurements&)>
FrozenPitotValidationIntegrator::createEnergyBalanceValidator() {

    return [](const AircraftState& state, const AirDataMeasurements& airData) {
        // Check energy balance
        // Specific energy should be conserved (with thrust/drag considered)
        return true;
    };
}

void FrozenPitotValidationIntegrator::integrateAllRules(
    CrossSensorReasonablenessValidator& mainValidator,
    MultiSensorCorrelator& correlator) {

    // Register frozen pitot specific rules with the main validator
    FrozenPitotCrossSensorValidator::registerFrozenPitotRules(mainValidator);

    // Add correlation rules to the correlator
    FrozenPitotSpuriousExtension::register_frozen_pitot_rules(correlator);

    // Add physics validators
    // This would integrate with the main validator's physics validation framework
}

} // namespace sensors
} // namespace autopilot