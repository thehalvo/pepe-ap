#include "hil_test_framework.h"
#include "hil_realtime_sensor_simulation.h"
#include "mock_hardware_interfaces.h"
#include "aircraft_dynamics_model.h"
#include <algorithm>
#include <random>
#include <cmath>
#include <filesystem>
#include <limits>

namespace ap {
namespace test {

/**
 * @brief Advanced sensor simulation utilities for HIL testing
 * 
 * This file implements sophisticated sensor simulation capabilities including
 * realistic sensor models, environmental effects, and comprehensive fault injection.
 */

/**
 * @brief Realistic sensor noise model
 */
class SensorNoiseModel {
public:
    struct NoiseParameters {
        double bias = 0.0;                    // Constant bias
        double scale_factor_error = 0.0;      // Scale factor error (%)
        double random_noise_std = 0.0;        // Random noise standard deviation
        double temperature_coefficient = 0.0; // Temperature sensitivity
        double drift_rate = 0.0;              // Long-term drift rate per hour
        double quantization_bits = 16;        // ADC quantization bits
    };
    
    SensorNoiseModel(const NoiseParameters& params) 
        : params_(params), rng_(std::random_device{}()), 
          noise_dist_(0.0, params.random_noise_std), drift_accumulator_(0.0) {
    }
    
    double applyNoise(double true_value, double temperature_c = 20.0, double elapsed_hours = 0.0) {
        // Apply scale factor error
        double scaled_value = true_value * (1.0 + params_.scale_factor_error / 100.0);
        
        // Apply bias
        scaled_value += params_.bias;
        
        // Apply temperature effects
        double temp_error = (temperature_c - 20.0) * params_.temperature_coefficient;
        scaled_value += temp_error;
        
        // Apply drift
        drift_accumulator_ += params_.drift_rate * elapsed_hours;
        scaled_value += drift_accumulator_;
        
        // Apply random noise
        if (params_.random_noise_std > 0.0) {
            scaled_value += noise_dist_(rng_);
        }
        
        // Apply quantization
        if (params_.quantization_bits > 0) {
            double max_range = std::abs(true_value) * 2.0; // Assume symmetric range
            double quantization_step = max_range / std::pow(2.0, params_.quantization_bits);
            scaled_value = std::round(scaled_value / quantization_step) * quantization_step;
        }
        
        return scaled_value;
    }
    
    void reset() {
        drift_accumulator_ = 0.0;
    }

private:
    NoiseParameters params_;
    std::mt19937 rng_;
    std::normal_distribution<double> noise_dist_;
    double drift_accumulator_;
};

/**
 * @brief Advanced mock air data sensor with realistic sensor characteristics
 */
class AdvancedMockAirDataSensor : public MockAirDataSensor {
public:
    AdvancedMockAirDataSensor() : MockAirDataSensor() {
        // Initialize realistic noise models for each parameter
        initializeNoiseModels();
        
        // Set environmental conditions
        ambient_temperature_c_ = 15.0;
        operating_hours_ = 0.0;
    }
    
    StatusCode read() override {
        StatusCode status = MockAirDataSensor::read();

        // Apply realistic sensor characteristics if enabled
        if (enable_realistic_simulation_) {
            AirData data;
            data.indicated_airspeed = getAirspeed();
            data.pressure_altitude = getAltitude();
            data.angle_of_attack = getAngleOfAttack();
            applyRealisticSensorCharacteristics(data);
            setAirspeed(data.indicated_airspeed);
            setAltitude(data.pressure_altitude);
            setAoA(data.angle_of_attack);
        }

        return status;
    }
    
    void enableRealisticSimulation(bool enable) {
        enable_realistic_simulation_ = enable;
    }
    
    void enableEnvironmentalEffects(bool enable) {
        enable_environmental_effects_ = enable;
    }
    
    void setAmbientTemperature(double temperature_c) {
        ambient_temperature_c_ = temperature_c;
    }
    
    void setOperatingHours(double hours) {
        operating_hours_ = hours;
    }
    
    void injectSpecificFault(const std::string& fault_type, const std::string& parameter, double magnitude) {
        if (fault_type == "bias") {
            if (parameter == "airspeed") {
                airspeed_noise_model_.reset();
                SensorNoiseModel::NoiseParameters params;
                params.bias = magnitude;
                airspeed_noise_model_ = SensorNoiseModel(params);
            }
            // Add other parameters as needed
        } else if (fault_type == "scale_factor") {
            if (parameter == "altitude") {
                altitude_noise_model_.reset();
                SensorNoiseModel::NoiseParameters params;
                params.scale_factor_error = magnitude;
                altitude_noise_model_ = SensorNoiseModel(params);
            }
        } else if (fault_type == "noise") {
            if (parameter == "aoa") {
                aoa_noise_model_.reset();
                SensorNoiseModel::NoiseParameters params;
                params.random_noise_std = magnitude;
                aoa_noise_model_ = SensorNoiseModel(params);
            }
        }
    }
    
    void simulateIcingConditions(bool enable, double severity = 0.5) {
        icing_conditions_ = enable;
        icing_severity_ = severity;
    }
    
    void simulatePitotBlockage(bool enable, double blockage_ratio = 1.0) {
        pitot_blocked_ = enable;
        blockage_ratio_ = blockage_ratio;
    }

private:
    bool enable_realistic_simulation_ = false;
    bool enable_environmental_effects_ = false;
    double ambient_temperature_c_ = 15.0;
    double operating_hours_ = 0.0;
    
    // Environmental fault conditions
    bool icing_conditions_ = false;
    double icing_severity_ = 0.0;
    bool pitot_blocked_ = false;
    double blockage_ratio_ = 0.0;
    
    // Noise models for each sensor parameter
    SensorNoiseModel airspeed_noise_model_{{}};
    SensorNoiseModel altitude_noise_model_{{}};
    SensorNoiseModel aoa_noise_model_{{}};
    SensorNoiseModel sideslip_noise_model_{{}};
    SensorNoiseModel static_pressure_noise_model_{{}};
    
    void initializeNoiseModels() {
        // Initialize with typical sensor characteristics
        
        // Airspeed sensor (pitot-static)
        SensorNoiseModel::NoiseParameters airspeed_params;
        airspeed_params.bias = 0.5; // 0.5 kts bias
        airspeed_params.scale_factor_error = 0.1; // 0.1% scale factor error
        airspeed_params.random_noise_std = 0.3; // 0.3 kts RMS noise
        airspeed_params.temperature_coefficient = 0.01; // 0.01 kts/°C
        airspeed_params.drift_rate = 0.1; // 0.1 kts drift per hour
        airspeed_noise_model_ = SensorNoiseModel(airspeed_params);
        
        // Altitude sensor (static pressure)
        SensorNoiseModel::NoiseParameters altitude_params;
        altitude_params.bias = 2.0; // 2 ft bias
        altitude_params.scale_factor_error = 0.05; // 0.05% scale factor error
        altitude_params.random_noise_std = 1.0; // 1 ft RMS noise
        altitude_params.temperature_coefficient = 0.02; // 0.02 ft/°C
        altitude_params.drift_rate = 0.5; // 0.5 ft drift per hour
        altitude_noise_model_ = SensorNoiseModel(altitude_params);
        
        // Angle of attack sensor
        SensorNoiseModel::NoiseParameters aoa_params;
        aoa_params.bias = 0.1; // 0.1° bias
        aoa_params.scale_factor_error = 0.2; // 0.2% scale factor error
        aoa_params.random_noise_std = 0.05; // 0.05° RMS noise
        aoa_params.temperature_coefficient = 0.001; // 0.001°/°C
        aoa_params.drift_rate = 0.02; // 0.02° drift per hour
        aoa_noise_model_ = SensorNoiseModel(aoa_params);
        
        // Similar initialization for other sensors...
    }
    
    void applyRealisticSensorCharacteristics(AirData& data) {
        // Apply noise models to each parameter
        data.indicated_airspeed = airspeed_noise_model_.applyNoise(
            data.indicated_airspeed, ambient_temperature_c_, operating_hours_);
        
        data.pressure_altitude = altitude_noise_model_.applyNoise(
            data.pressure_altitude, ambient_temperature_c_, operating_hours_);
        
        data.angle_of_attack = aoa_noise_model_.applyNoise(
            data.angle_of_attack, ambient_temperature_c_, operating_hours_);
        
        data.angle_of_sideslip = sideslip_noise_model_.applyNoise(
            data.angle_of_sideslip, ambient_temperature_c_, operating_hours_);
        
        // Calculate derived parameters
        data.calibrated_airspeed = data.indicated_airspeed; // Simplified
        data.true_airspeed = data.indicated_airspeed * std::sqrt(1.225 / getAirDensity(data.pressure_altitude));
        data.mach = data.true_airspeed / getSpeedOfSound(data.pressure_altitude);
    }
    
    void applyEnvironmentalEffects(AirData& data) {
        // Apply icing effects
        if (icing_conditions_) {
            // Icing affects pitot-static system
            double icing_factor = 1.0 - (icing_severity_ * 0.1); // Up to 10% reduction
            data.indicated_airspeed *= icing_factor;
            
            // AoA vane may also be affected
            data.angle_of_attack += icing_severity_ * 0.5; // Icing bias
        }
        
        // Apply pitot blockage
        if (pitot_blocked_) {
            // Blocked pitot tube affects airspeed reading
            data.indicated_airspeed *= (1.0 - blockage_ratio_);
            data.dynamic_pressure *= (1.0 - blockage_ratio_);
        }
        
        // Add other environmental effects as needed
    }
    
    double getAirDensity(double altitude_ft) const {
        // Simplified air density calculation
        double altitude_m = altitude_ft * 0.3048;
        return 1.225 * std::exp(-altitude_m / 8400.0);
    }
    
    double getSpeedOfSound(double altitude_ft) const {
        // Simplified speed of sound calculation
        double temperature_k = 288.15 - (altitude_ft * 0.3048 * 0.0065);
        return std::sqrt(1.4 * 287.0 * temperature_k);
    }
};

/**
 * @brief Comprehensive fault injection manager
 */
class HILFaultInjectionManager {
public:
    enum class FaultType {
        SENSOR_FAILURE,
        SENSOR_BIAS,
        SENSOR_SCALE_FACTOR,
        SENSOR_NOISE,
        SENSOR_INTERMITTENT,
        ACTUATOR_STUCK,
        ACTUATOR_RUNAWAY,
        ACTUATOR_SLOW,
        ACTUATOR_OSCILLATION,
        SYSTEM_DEGRADED,
        SYSTEM_FAILURE,
        COMMUNICATION_LOSS,
        POWER_DEGRADATION
    };
    
    struct FaultScenario {
        std::string name;
        FaultType type;
        std::string target_component;
        double magnitude;
        double start_time_sec;
        double duration_sec;
        std::function<void()> apply_fault;
        std::function<void()> clear_fault;
    };
    
    HILFaultInjectionManager() : rng_(std::random_device{}()) {}
    
    void addFaultScenario(const FaultScenario& scenario) {
        fault_scenarios_.push_back(scenario);
    }
    
    void executeFaultScenarios(double current_time_sec) {
        for (auto& scenario : fault_scenarios_) {
            if (!scenario.apply_fault) continue;
            
            // Check if fault should be applied
            if (current_time_sec >= scenario.start_time_sec && 
                current_time_sec <= (scenario.start_time_sec + scenario.duration_sec)) {
                
                if (active_faults_.find(scenario.name) == active_faults_.end()) {
                    // Apply fault
                    scenario.apply_fault();
                    active_faults_[scenario.name] = current_time_sec;
                }
            } else if (current_time_sec > (scenario.start_time_sec + scenario.duration_sec)) {
                // Clear fault if it was active
                auto it = active_faults_.find(scenario.name);
                if (it != active_faults_.end()) {
                    if (scenario.clear_fault) {
                        scenario.clear_fault();
                    }
                    active_faults_.erase(it);
                }
            }
        }
    }
    
    void injectRandomFault(const std::vector<std::string>& available_components, double probability) {
        std::uniform_real_distribution<> prob_dist(0.0, 1.0);
        
        if (prob_dist(rng_) < probability && !available_components.empty()) {
            // Select random component and fault type
            std::uniform_int_distribution<> comp_dist(0, available_components.size() - 1);
            std::uniform_int_distribution<> fault_dist(0, static_cast<int>(FaultType::POWER_DEGRADATION));
            
            std::string component = available_components[comp_dist(rng_)];
            FaultType fault_type = static_cast<FaultType>(fault_dist(rng_));
            
            // Generate random fault parameters
            std::uniform_real_distribution<> mag_dist(0.1, 2.0);
            std::uniform_real_distribution<> dur_dist(1.0, 10.0);
            
            FaultScenario random_fault;
            random_fault.name = "random_" + component + "_" + std::to_string(active_faults_.size());
            random_fault.type = fault_type;
            random_fault.target_component = component;
            random_fault.magnitude = mag_dist(rng_);
            random_fault.start_time_sec = 0.0; // Apply immediately
            random_fault.duration_sec = dur_dist(rng_);
            
            // Add implementation based on component and fault type
            // This would be expanded with actual fault application logic
            
            addFaultScenario(random_fault);
        }
    }
    
    void clearAllFaults() {
        for (auto& scenario : fault_scenarios_) {
            if (scenario.clear_fault) {
                scenario.clear_fault();
            }
        }
        active_faults_.clear();
    }
    
    std::vector<std::string> getActiveFaults() const {
        std::vector<std::string> active;
        for (const auto& fault : active_faults_) {
            active.push_back(fault.first);
        }
        return active;
    }

private:
    std::vector<FaultScenario> fault_scenarios_;
    std::map<std::string, double> active_faults_;
    std::mt19937 rng_;
};

/**
 * @brief Enhanced HIL test utilities with advanced sensor simulation
 */
class HILSensorSimulationUtils {
public:
    static std::shared_ptr<AdvancedMockAirDataSensor> createRealisticAirDataSensor(
        const std::string& sensor_model = "standard") {
        
        auto sensor = std::make_shared<AdvancedMockAirDataSensor>();
        sensor->enableRealisticSimulation(true);
        sensor->enableEnvironmentalEffects(true);
        
        if (sensor_model == "high_accuracy") {
            // Configure for high-accuracy sensor
            sensor->injectSpecificFault("noise", "airspeed", 0.1); // Reduced noise
            sensor->injectSpecificFault("bias", "airspeed", 0.1);  // Reduced bias
        } else if (sensor_model == "degraded") {
            // Configure for degraded sensor
            sensor->injectSpecificFault("noise", "airspeed", 1.0); // Increased noise
            sensor->injectSpecificFault("bias", "airspeed", 2.0);  // Increased bias
        }
        
        return sensor;
    }
    
    static HILFaultInjectionManager createComprehensiveFaultScenarios() {
        HILFaultInjectionManager fault_manager;
        
        // Sensor fault scenarios
        HILFaultInjectionManager::FaultScenario sensor_failure;
        sensor_failure.name = "air_data_sensor_failure";
        sensor_failure.type = HILFaultInjectionManager::FaultType::SENSOR_FAILURE;
        sensor_failure.target_component = "air_data_1";
        sensor_failure.start_time_sec = 30.0;
        sensor_failure.duration_sec = 10.0;
        
        // Actuator fault scenarios
        HILFaultInjectionManager::FaultScenario actuator_stuck;
        actuator_stuck.name = "elevator_stuck";
        actuator_stuck.type = HILFaultInjectionManager::FaultType::ACTUATOR_STUCK;
        actuator_stuck.target_component = "elevator";
        actuator_stuck.start_time_sec = 60.0;
        actuator_stuck.duration_sec = 15.0;
        
        // System fault scenarios
        HILFaultInjectionManager::FaultScenario system_degraded;
        system_degraded.name = "fcc_degraded";
        system_degraded.type = HILFaultInjectionManager::FaultType::SYSTEM_DEGRADED;
        system_degraded.target_component = "fcc";
        system_degraded.start_time_sec = 120.0;
        system_degraded.duration_sec = 20.0;
        
        fault_manager.addFaultScenario(sensor_failure);
        fault_manager.addFaultScenario(actuator_stuck);
        fault_manager.addFaultScenario(system_degraded);
        
        return fault_manager;
    }
    
    static void configureEnvironmentalConditions(
        std::shared_ptr<AdvancedMockAirDataSensor> sensor,
        const std::string& condition_type) {
        
        if (condition_type == "icing") {
            sensor->simulateIcingConditions(true, 0.7); // Moderate icing
        } else if (condition_type == "severe_icing") {
            sensor->simulateIcingConditions(true, 1.0); // Severe icing
        } else if (condition_type == "pitot_blockage") {
            sensor->simulatePitotBlockage(true, 0.8); // 80% blockage
        } else if (condition_type == "high_temperature") {
            sensor->setAmbientTemperature(50.0); // High temperature
        } else if (condition_type == "low_temperature") {
            sensor->setAmbientTemperature(-40.0); // Low temperature
        }
    }
};

namespace {

double getFaultParameter(const FaultInjectionConfig& fault,
                         const std::string& name,
                         double default_value) {
    const auto parameter = fault.parameters.find(name);
    return parameter == fault.parameters.end() ? default_value : parameter->second;
}

} // namespace

RealtimeSensorSimulator::SimulatedSensor::SimulatedSensor(
    const std::string& sensor_id, const std::string& sensor_type)
    : sensor_id_(sensor_id), sensor_type_(sensor_type),
      fault_rng_(std::random_device{}()) {}

void RealtimeSensorSimulator::SimulatedSensor::setUpdateRate(double rate_hz) {
    if (std::isfinite(rate_hz) && rate_hz > 0.0) {
        update_rate_hz_ = rate_hz;
    }
}

void RealtimeSensorSimulator::SimulatedSensor::setNoisePower(double noise_power) {
    if (std::isfinite(noise_power) && noise_power >= 0.0) {
        noise_power_ = noise_power;
    }
}

void RealtimeSensorSimulator::SimulatedSensor::setLatency(double latency_ms) {
    if (std::isfinite(latency_ms) && latency_ms >= 0.0) {
        latency_ms_ = latency_ms;
    }
}

void RealtimeSensorSimulator::SimulatedSensor::setQuantization(double step_size) {
    if (std::isfinite(step_size) && step_size >= 0.0) {
        quantization_step_ = step_size;
    }
}

void RealtimeSensorSimulator::SimulatedSensor::injectFault(
    const FaultInjectionConfig& fault_config) {
    std::lock_guard<std::mutex> lock(fault_mutex_);
    active_faults_.push_back(fault_config);
}

void RealtimeSensorSimulator::SimulatedSensor::clearFault() {
    clearAllFaults();
}

void RealtimeSensorSimulator::SimulatedSensor::clearAllFaults() {
    std::lock_guard<std::mutex> lock(fault_mutex_);
    active_faults_.clear();
    valid_ = true;
    while (!value_history_.empty()) {
        value_history_.pop();
    }
}

std::vector<SensorFaultType>
RealtimeSensorSimulator::SimulatedSensor::getActiveFaults() const {
    std::lock_guard<std::mutex> lock(fault_mutex_);
    std::vector<SensorFaultType> faults;
    faults.reserve(active_faults_.size());
    for (const auto& fault : active_faults_) {
        faults.push_back(fault.fault_type);
    }
    return faults;
}

double RealtimeSensorSimulator::SimulatedSensor::applyFaults(
    double true_value, double current_time) {
    std::lock_guard<std::mutex> lock(fault_mutex_);
    active_faults_.erase(
        std::remove_if(active_faults_.begin(), active_faults_.end(),
            [current_time](const FaultInjectionConfig& fault) {
                return fault.duration_sec >= 0.0 &&
                       current_time > fault.start_time_sec + fault.duration_sec;
            }),
        active_faults_.end());

    double value = true_value;
    std::uniform_real_distribution<double> probability(0.0, 1.0);
    std::normal_distribution<double> noise(0.0, 1.0);

    for (const auto& fault : active_faults_) {
        if (fault.fault_type == SensorFaultType::NONE ||
            current_time < fault.start_time_sec) {
            continue;
        }

        const double elapsed = current_time - fault.start_time_sec;
        switch (fault.fault_type) {
            case SensorFaultType::FAILURE:
                valid_ = false;
                break;
            case SensorFaultType::STUCK:
                if (!value_history_.empty()) {
                    value = value_history_.back();
                }
                break;
            case SensorFaultType::DRIFT:
                value += getFaultParameter(fault, "drift_rate_per_sec", 1.0) *
                         elapsed * fault.severity;
                break;
            case SensorFaultType::NOISE:
                value += noise(fault_rng_) *
                         getFaultParameter(fault, "noise_amplitude", noise_power_) *
                         fault.severity;
                break;
            case SensorFaultType::SPIKE:
                if (probability(fault_rng_) < fault.probability) {
                    value += getFaultParameter(fault, "spike_magnitude", 10.0) *
                             fault.severity;
                }
                break;
            case SensorFaultType::DROPOUT:
                if (probability(fault_rng_) < fault.probability) {
                    valid_ = false;
                }
                break;
            case SensorFaultType::BIAS:
                value += getFaultParameter(fault, "bias", fault.severity);
                break;
            case SensorFaultType::SATURATION:
                value = std::clamp(
                    value,
                    getFaultParameter(fault, "minimum", -std::numeric_limits<double>::max()),
                    getFaultParameter(fault, "maximum", std::numeric_limits<double>::max()));
                break;
            case SensorFaultType::LATENCY:
                break;
            case SensorFaultType::QUANTIZATION: {
                const double step = getFaultParameter(fault, "step_size", quantization_step_);
                if (step > 0.0) {
                    value = std::round(value / step) * step;
                }
                break;
            }
            case SensorFaultType::NONE:
                break;
        }
    }

    if (quantization_step_ > 0.0) {
        value = std::round(value / quantization_step_) * quantization_step_;
    }
    value_history_.push(value);
    if (value_history_.size() > MAX_HISTORY_SIZE) {
        value_history_.pop();
    }
    return value;
}

bool RealtimeSensorSimulator::SimulatedSensor::shouldTriggerIntermittentFault(
    const FaultInjectionConfig& fault, double dt) {
    if (fault.probability <= 0.0 || dt <= 0.0) {
        return false;
    }
    const double cycle_probability = std::clamp(fault.probability * dt * update_rate_hz_, 0.0, 1.0);
    std::uniform_real_distribution<double> probability(0.0, 1.0);
    return probability(fault_rng_) < cycle_probability;
}

void RealtimeSensorSimulator::SimulatedSensor::updateFaultStates(double current_time) {
    std::lock_guard<std::mutex> lock(fault_mutex_);
    active_faults_.erase(
        std::remove_if(active_faults_.begin(), active_faults_.end(),
            [current_time](const FaultInjectionConfig& fault) {
                return fault.duration_sec >= 0.0 &&
                       current_time > fault.start_time_sec + fault.duration_sec;
            }),
        active_faults_.end());
}

RealtimeSensorSimulator::SimulatedAirDataSensor::SimulatedAirDataSensor(
    const std::string& sensor_id)
    : SimulatedSensor(sensor_id, "air_data") {}

StatusCode RealtimeSensorSimulator::SimulatedAirDataSensor::initialize() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    valid_ = true;
    last_read_time_ = std::chrono::steady_clock::now();
    return StatusCode::SUCCESS;
}

StatusCode RealtimeSensorSimulator::SimulatedAirDataSensor::read() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    last_read_time_ = std::chrono::steady_clock::now();
    return valid_ ? StatusCode::SUCCESS : StatusCode::ERROR_SENSOR_FAILURE;
}

void RealtimeSensorSimulator::SimulatedAirDataSensor::updateFromTruthData(
    const AirData& truth_air_data, const InertialData&) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    truth_data_ = truth_air_data;
}

void RealtimeSensorSimulator::SimulatedAirDataSensor::processRealtimeUpdate() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    valid_ = true;
    const double current_time = last_update_time_.load();
    current_data_ = truth_data_;
    current_data_.indicated_airspeed = applyFaults(truth_data_.indicated_airspeed, current_time);
    current_data_.calibrated_airspeed = applyFaults(truth_data_.calibrated_airspeed, current_time);
    current_data_.true_airspeed = applyFaults(truth_data_.true_airspeed, current_time);
    current_data_.pressure_altitude = applyFaults(truth_data_.pressure_altitude, current_time);
    current_data_.barometric_altitude = applyFaults(truth_data_.barometric_altitude, current_time);
    current_data_.angle_of_attack = applyFaults(truth_data_.angle_of_attack, current_time);
    current_data_.angle_of_sideslip = applyFaults(truth_data_.angle_of_sideslip, current_time);
    current_data_.static_pressure = applyFaults(truth_data_.static_pressure, current_time);
    current_data_.dynamic_pressure = applyFaults(truth_data_.dynamic_pressure, current_time);
    current_data_.valid = valid_;
    current_data_.timestamp = std::chrono::system_clock::now();
    last_read_time_ = std::chrono::steady_clock::now();
}

std::chrono::steady_clock::time_point
RealtimeSensorSimulator::SimulatedAirDataSensor::getLastUpdateTime() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return last_read_time_;
}

Knots RealtimeSensorSimulator::SimulatedAirDataSensor::getAirspeed() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return current_data_.indicated_airspeed;
}

Feet RealtimeSensorSimulator::SimulatedAirDataSensor::getAltitude() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return current_data_.pressure_altitude;
}

Degrees RealtimeSensorSimulator::SimulatedAirDataSensor::getAngleOfAttack() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return current_data_.angle_of_attack;
}

Degrees RealtimeSensorSimulator::SimulatedAirDataSensor::getSideslipAngle() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return current_data_.angle_of_sideslip;
}

AirData RealtimeSensorSimulator::SimulatedAirDataSensor::getData() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return current_data_;
}

void RealtimeSensorSimulator::SimulatedAirDataSensor::setStaticPressureNoise(double noise_pa) {
    static_pressure_noise_ = std::max(0.0, noise_pa);
}

void RealtimeSensorSimulator::SimulatedAirDataSensor::setDynamicPressureNoise(double noise_pa) {
    dynamic_pressure_noise_ = std::max(0.0, noise_pa);
}

void RealtimeSensorSimulator::SimulatedAirDataSensor::setTemperatureNoise(double noise_k) {
    temperature_noise_ = std::max(0.0, noise_k);
}

RealtimeSensorSimulator::SimulatedInertialSensor::SimulatedInertialSensor(
    const std::string& sensor_id)
    : SimulatedSensor(sensor_id, "inertial") {}

StatusCode RealtimeSensorSimulator::SimulatedInertialSensor::initialize() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    valid_ = true;
    last_read_time_ = std::chrono::steady_clock::now();
    return StatusCode::SUCCESS;
}

StatusCode RealtimeSensorSimulator::SimulatedInertialSensor::read() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    last_read_time_ = std::chrono::steady_clock::now();
    return valid_ ? StatusCode::SUCCESS : StatusCode::ERROR_SENSOR_FAILURE;
}

void RealtimeSensorSimulator::SimulatedInertialSensor::updateFromTruthData(
    const AirData&, const InertialData& truth_inertial_data) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    truth_data_ = truth_inertial_data;
}

void RealtimeSensorSimulator::SimulatedInertialSensor::processRealtimeUpdate() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    valid_ = true;
    const double current_time = last_update_time_.load();
    current_data_ = truth_data_;
    current_data_.pitch = applyFaults(truth_data_.pitch, current_time);
    current_data_.roll = applyFaults(truth_data_.roll, current_time);
    current_data_.yaw = applyFaults(truth_data_.yaw, current_time);
    current_data_.pitch_rate = applyFaults(truth_data_.pitch_rate, current_time);
    current_data_.roll_rate = applyFaults(truth_data_.roll_rate, current_time);
    current_data_.yaw_rate = applyFaults(truth_data_.yaw_rate, current_time);
    current_data_.x_acceleration = applyFaults(truth_data_.x_acceleration, current_time);
    current_data_.y_acceleration = applyFaults(truth_data_.y_acceleration, current_time);
    current_data_.z_acceleration = applyFaults(truth_data_.z_acceleration, current_time);
    current_data_.valid = valid_;
    current_data_.timestamp = std::chrono::system_clock::now();
    last_read_time_ = std::chrono::steady_clock::now();
}

std::chrono::steady_clock::time_point
RealtimeSensorSimulator::SimulatedInertialSensor::getLastUpdateTime() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return last_read_time_;
}

Attitude RealtimeSensorSimulator::SimulatedInertialSensor::getAttitude() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return {current_data_.pitch, current_data_.roll, current_data_.yaw};
}

void RealtimeSensorSimulator::SimulatedInertialSensor::getAngularRates(
    DegreesPerSecond& pitch_rate, DegreesPerSecond& roll_rate,
    DegreesPerSecond& yaw_rate) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    pitch_rate = current_data_.pitch_rate;
    roll_rate = current_data_.roll_rate;
    yaw_rate = current_data_.yaw_rate;
}

void RealtimeSensorSimulator::SimulatedInertialSensor::getAccelerations(
    double& nx, double& ny, double& nz) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    nx = current_data_.x_acceleration;
    ny = current_data_.y_acceleration;
    nz = current_data_.z_acceleration;
}

InertialData RealtimeSensorSimulator::SimulatedInertialSensor::getData() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return current_data_;
}

void RealtimeSensorSimulator::SimulatedInertialSensor::setAccelerometerNoise(double noise_mps2) {
    accelerometer_noise_ = std::max(0.0, noise_mps2);
}

void RealtimeSensorSimulator::SimulatedInertialSensor::setGyroscopeNoise(double noise_rps) {
    gyroscope_noise_ = std::max(0.0, noise_rps);
}

void RealtimeSensorSimulator::SimulatedInertialSensor::setAttitudeNoise(double noise_rad) {
    attitude_noise_ = std::max(0.0, noise_rad);
}

RealtimeSensorSimulator::RealtimeSensorSimulator()
    : rng_(std::random_device{}()) {}

RealtimeSensorSimulator::~RealtimeSensorSimulator() {
    stop();
}

bool RealtimeSensorSimulator::initialize(
    std::shared_ptr<AircraftDynamicsModel> aircraft_model) {
    if (!aircraft_model || running_) {
        return false;
    }
    aircraft_model_ = std::move(aircraft_model);
    simulation_time_ = 0.0;
    return true;
}

void RealtimeSensorSimulator::setSimulationRate(double rate_hz) {
    if (std::isfinite(rate_hz) && rate_hz > 0.0) {
        simulation_rate_hz_ = rate_hz;
    }
}

void RealtimeSensorSimulator::setRealTimeFactor(double factor) {
    if (std::isfinite(factor) && factor > 0.0) {
        real_time_factor_ = factor;
    }
}

void RealtimeSensorSimulator::addAirDataSensor(const std::string& sensor_id) {
    if (sensor_id.empty()) {
        return;
    }
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    auto sensor = std::make_shared<SimulatedAirDataSensor>(sensor_id);
    sensor->initialize();
    air_data_sensors_[sensor_id] = sensor;
    sensor_statistics_[sensor_id].sensor_id = sensor_id;
}

void RealtimeSensorSimulator::addInertialSensor(const std::string& sensor_id) {
    if (sensor_id.empty()) {
        return;
    }
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    auto sensor = std::make_shared<SimulatedInertialSensor>(sensor_id);
    sensor->initialize();
    inertial_sensors_[sensor_id] = sensor;
    sensor_statistics_[sensor_id].sensor_id = sensor_id;
}

void RealtimeSensorSimulator::removeSensor(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    air_data_sensors_.erase(sensor_id);
    inertial_sensors_.erase(sensor_id);
    sensor_statistics_.erase(sensor_id);
}

std::shared_ptr<RealtimeSensorSimulator::SimulatedAirDataSensor>
RealtimeSensorSimulator::getAirDataSensor(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    const auto sensor = air_data_sensors_.find(sensor_id);
    return sensor == air_data_sensors_.end() ? nullptr : sensor->second;
}

std::shared_ptr<RealtimeSensorSimulator::SimulatedInertialSensor>
RealtimeSensorSimulator::getInertialSensor(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    const auto sensor = inertial_sensors_.find(sensor_id);
    return sensor == inertial_sensors_.end() ? nullptr : sensor->second;
}

std::vector<std::shared_ptr<RealtimeSensorSimulator::SimulatedSensor>>
RealtimeSensorSimulator::getAllSensors() {
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    std::vector<std::shared_ptr<SimulatedSensor>> sensors;
    sensors.reserve(air_data_sensors_.size() + inertial_sensors_.size());
    for (const auto& [id, sensor] : air_data_sensors_) {
        (void)id;
        sensors.push_back(sensor);
    }
    for (const auto& [id, sensor] : inertial_sensors_) {
        (void)id;
        sensors.push_back(sensor);
    }
    return sensors;
}

void RealtimeSensorSimulator::injectSensorFault(
    const std::string& sensor_id, const FaultInjectionConfig& fault_config) {
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    if (const auto sensor = air_data_sensors_.find(sensor_id);
        sensor != air_data_sensors_.end()) {
        sensor->second->injectFault(fault_config);
        sensor_statistics_[sensor_id].fault_count++;
        return;
    }
    if (const auto sensor = inertial_sensors_.find(sensor_id);
        sensor != inertial_sensors_.end()) {
        sensor->second->injectFault(fault_config);
        sensor_statistics_[sensor_id].fault_count++;
    }
}

void RealtimeSensorSimulator::clearSensorFault(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    if (const auto sensor = air_data_sensors_.find(sensor_id);
        sensor != air_data_sensors_.end()) {
        sensor->second->clearAllFaults();
    }
    if (const auto sensor = inertial_sensors_.find(sensor_id);
        sensor != inertial_sensors_.end()) {
        sensor->second->clearAllFaults();
    }
}

void RealtimeSensorSimulator::clearAllFaults() {
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    for (auto& [id, sensor] : air_data_sensors_) {
        (void)id;
        sensor->clearAllFaults();
    }
    for (auto& [id, sensor] : inertial_sensors_) {
        (void)id;
        sensor->clearAllFaults();
    }
}

void RealtimeSensorSimulator::simulateStaticPressureBlockage(
    const std::string& sensor_id, double severity) {
    injectSensorFault(sensor_id, createStaticPressureBlockageFault(severity));
}

void RealtimeSensorSimulator::simulatePitotTubeIcing(
    const std::string& sensor_id, double severity) {
    injectSensorFault(sensor_id, createPitotTubeIcingFault(severity));
}

void RealtimeSensorSimulator::simulateIMUDrift(
    const std::string& sensor_id, double drift_rate_deg_per_hour) {
    injectSensorFault(sensor_id, createIMUDriftFault(drift_rate_deg_per_hour));
}

void RealtimeSensorSimulator::simulateGPSJamming(
    const std::string& sensor_id, double severity) {
    injectSensorFault(sensor_id, createGPSJammingFault(severity));
}

void RealtimeSensorSimulator::simulateElectronicNoise(
    const std::string& sensor_id, double noise_level) {
    injectSensorFault(sensor_id, createElectronicNoiseFault(noise_level));
}

void RealtimeSensorSimulator::simulateTemperatureEffect(
    const std::string& sensor_id, double temperature_c) {
    injectSensorFault(sensor_id, createTemperatureFault(temperature_c));
}

void RealtimeSensorSimulator::simulateVibrationEffect(
    const std::string& sensor_id, double frequency_hz, double amplitude) {
    auto fault = createVibrationFault(frequency_hz, amplitude);
    injectSensorFault(sensor_id, fault);
}

void RealtimeSensorSimulator::setTurbulenceLevel(double intensity) {
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    environmental_conditions_.turbulence_intensity = std::max(0.0, intensity);
}

void RealtimeSensorSimulator::setWindConditions(
    double wind_speed_mps, double wind_direction_deg) {
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    environmental_conditions_.wind_speed_mps = wind_speed_mps;
    environmental_conditions_.wind_direction_deg = wind_direction_deg;
}

void RealtimeSensorSimulator::setTemperatureGradient(double gradient_k_per_m) {
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    environmental_conditions_.temperature_gradient_k_per_m = gradient_k_per_m;
}

void RealtimeSensorSimulator::setPressureAltitudeError(double error_ft) {
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    environmental_conditions_.pressure_altitude_error_ft = error_ft;
}

void RealtimeSensorSimulator::start() {
    if (!aircraft_model_ || running_.exchange(true)) {
        return;
    }
    paused_ = false;
    simulation_start_ = std::chrono::high_resolution_clock::now();
    last_update_ = simulation_start_;
    updateAllSensors();
    simulation_thread_ = std::thread(&RealtimeSensorSimulator::simulationLoop, this);
}

void RealtimeSensorSimulator::stop() {
    running_ = false;
    paused_ = false;
    if (simulation_thread_.joinable()) {
        simulation_thread_.join();
    }
}

void RealtimeSensorSimulator::pause() {
    paused_ = true;
}

void RealtimeSensorSimulator::resume() {
    paused_ = false;
    last_update_ = std::chrono::high_resolution_clock::now();
}

void RealtimeSensorSimulator::enableDataLogging(const std::string& log_directory) {
    std::lock_guard<std::mutex> lock(logging_mutex_);
    std::error_code error;
    std::filesystem::create_directories(log_directory, error);
    if (error) {
        logging_enabled_ = false;
        return;
    }
    log_directory_ = log_directory;
    logging_enabled_ = true;
}

void RealtimeSensorSimulator::disableDataLogging() {
    std::lock_guard<std::mutex> lock(logging_mutex_);
    logging_enabled_ = false;
    sensor_logs_.clear();
}

RealtimeSensorSimulator::SensorStatistics
RealtimeSensorSimulator::getSensorStatistics(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(statistics_mutex_);
    const auto statistics = sensor_statistics_.find(sensor_id);
    return statistics == sensor_statistics_.end() ? SensorStatistics{} : statistics->second;
}

std::vector<RealtimeSensorSimulator::SensorStatistics>
RealtimeSensorSimulator::getAllSensorStatistics() const {
    std::lock_guard<std::mutex> lock(statistics_mutex_);
    std::vector<SensorStatistics> statistics;
    statistics.reserve(sensor_statistics_.size());
    for (const auto& [id, sensor_statistics] : sensor_statistics_) {
        (void)id;
        statistics.push_back(sensor_statistics);
    }
    return statistics;
}

void RealtimeSensorSimulator::synchronizeWith(
    std::shared_ptr<RealtimeSensorSimulator> other_simulator) {
    if (other_simulator) {
        simulation_time_ = other_simulator->simulation_time_.load();
        simulation_start_ = other_simulator->simulation_start_;
    }
}

void RealtimeSensorSimulator::setTimeReference(
    std::chrono::high_resolution_clock::time_point reference) {
    simulation_start_ = reference;
    last_update_ = reference;
}

void RealtimeSensorSimulator::simulationLoop() {
    while (running_) {
        if (paused_) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }

        const auto cycle_start = std::chrono::high_resolution_clock::now();
        simulation_time_ = std::chrono::duration<double>(cycle_start - simulation_start_).count() *
                           real_time_factor_;
        updateAllSensors();
        updateStatistics();
        if (logging_enabled_) {
            logSensorData();
        }

        const auto cycle_period = std::chrono::duration<double>(
            1.0 / (simulation_rate_hz_ * real_time_factor_));
        std::this_thread::sleep_until(cycle_start +
            std::chrono::duration_cast<std::chrono::high_resolution_clock::duration>(cycle_period));
        last_update_ = cycle_start;
    }
}

void RealtimeSensorSimulator::updateAllSensors() {
    if (!aircraft_model_) {
        return;
    }
    const AirData air_data = applyEnvironmentalEffects(aircraft_model_->getAirData());
    const InertialData inertial_data = applyEnvironmentalEffects(aircraft_model_->getInertialData());

    std::lock_guard<std::mutex> lock(sensors_mutex_);
    for (auto& [id, sensor] : air_data_sensors_) {
        (void)id;
        sensor->setCurrentSimulationTime(simulation_time_.load());
        sensor->updateFromTruthData(air_data, inertial_data);
        sensor->processRealtimeUpdate();
    }
    for (auto& [id, sensor] : inertial_sensors_) {
        (void)id;
        sensor->setCurrentSimulationTime(simulation_time_.load());
        sensor->updateFromTruthData(air_data, inertial_data);
        sensor->processRealtimeUpdate();
    }
}

void RealtimeSensorSimulator::updateEnvironmentalEffects() {}

void RealtimeSensorSimulator::logSensorData() {
    std::lock_guard<std::mutex> lock(logging_mutex_);
    if (!logging_enabled_) {
        return;
    }
    for (const auto& [id, sensor] : air_data_sensors_) {
        auto& stream = sensor_logs_[id];
        if (!stream.is_open()) {
            stream.open(log_directory_ + "/" + id + ".csv", std::ios::app);
        }
        if (stream) {
            const auto data = sensor->getData();
            stream << simulation_time_.load() << ',' << data.indicated_airspeed << ','
                   << data.pressure_altitude << ',' << data.angle_of_attack << ','
                   << data.valid << '\n';
        }
    }
}

void RealtimeSensorSimulator::updateStatistics() {
    std::lock_guard<std::mutex> sensor_lock(sensors_mutex_);
    std::lock_guard<std::mutex> statistics_lock(statistics_mutex_);
    for (const auto& [id, sensor] : air_data_sensors_) {
        auto& statistics = sensor_statistics_[id];
        statistics.sensor_id = id;
        statistics.update_rate_hz = simulation_rate_hz_;
        statistics.data_availability_percent = sensor->isValid() ? 100.0 : 0.0;
        statistics.mean_latency_ms = sensor->getConfiguredLatencyMs();
        statistics.max_latency_ms = std::max(
            statistics.max_latency_ms, sensor->getConfiguredLatencyMs());
        statistics.noise_level = sensor->getConfiguredNoisePower();
    }
    for (const auto& [id, sensor] : inertial_sensors_) {
        auto& statistics = sensor_statistics_[id];
        statistics.sensor_id = id;
        statistics.update_rate_hz = simulation_rate_hz_;
        statistics.data_availability_percent = sensor->isValid() ? 100.0 : 0.0;
        statistics.mean_latency_ms = sensor->getConfiguredLatencyMs();
        statistics.max_latency_ms = std::max(
            statistics.max_latency_ms, sensor->getConfiguredLatencyMs());
        statistics.noise_level = sensor->getConfiguredNoisePower();
    }
}

AirData RealtimeSensorSimulator::applyEnvironmentalEffects(const AirData& truth_data) const {
    AirData data = truth_data;
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    data.indicated_airspeed = addTurbulence(
        data.indicated_airspeed, environmental_conditions_.turbulence_intensity);
    data.pressure_altitude += environmental_conditions_.pressure_altitude_error_ft;
    data.barometric_altitude += environmental_conditions_.pressure_altitude_error_ft;
    return data;
}

InertialData RealtimeSensorSimulator::applyEnvironmentalEffects(
    const InertialData& truth_data) const {
    InertialData data = truth_data;
    std::lock_guard<std::mutex> lock(sensors_mutex_);
    data.roll += addTurbulence(0.0, environmental_conditions_.turbulence_intensity * 0.05);
    data.pitch += addTurbulence(0.0, environmental_conditions_.turbulence_intensity * 0.03);
    return data;
}

double RealtimeSensorSimulator::addTurbulence(double base_value, double intensity) const {
    if (intensity <= 0.0) {
        return base_value;
    }
    std::normal_distribution<double> turbulence(0.0, intensity);
    return base_value + turbulence(rng_);
}

FaultInjectionConfig RealtimeSensorSimulator::createStaticPressureBlockageFault(double severity) {
    FaultInjectionConfig fault;
    fault.fault_type = SensorFaultType::STUCK;
    fault.severity = std::clamp(severity, 0.0, 1.0);
    return fault;
}

FaultInjectionConfig RealtimeSensorSimulator::createPitotTubeIcingFault(double severity) {
    FaultInjectionConfig fault;
    fault.fault_type = SensorFaultType::DRIFT;
    fault.severity = std::clamp(severity, 0.0, 1.0);
    fault.parameters["drift_rate_per_sec"] = -0.5;
    return fault;
}

FaultInjectionConfig RealtimeSensorSimulator::createIMUDriftFault(double drift_rate) {
    FaultInjectionConfig fault;
    fault.fault_type = SensorFaultType::DRIFT;
    fault.parameters["drift_rate_per_sec"] = drift_rate / 3600.0;
    return fault;
}

FaultInjectionConfig RealtimeSensorSimulator::createGPSJammingFault(double severity) {
    FaultInjectionConfig fault;
    fault.fault_type = SensorFaultType::DROPOUT;
    fault.severity = std::clamp(severity, 0.0, 1.0);
    fault.probability = fault.severity;
    return fault;
}

FaultInjectionConfig RealtimeSensorSimulator::createElectronicNoiseFault(double noise_level) {
    FaultInjectionConfig fault;
    fault.fault_type = SensorFaultType::NOISE;
    fault.severity = 1.0;
    fault.parameters["noise_amplitude"] = std::max(0.0, noise_level);
    return fault;
}

FaultInjectionConfig RealtimeSensorSimulator::createTemperatureFault(double temperature) {
    FaultInjectionConfig fault;
    fault.fault_type = SensorFaultType::BIAS;
    fault.parameters["bias"] = (temperature - 20.0) * 0.01;
    return fault;
}

FaultInjectionConfig RealtimeSensorSimulator::createVibrationFault(
    double frequency, double amplitude) {
    FaultInjectionConfig fault;
    fault.fault_type = SensorFaultType::NOISE;
    fault.parameters["frequency_hz"] = std::max(0.0, frequency);
    fault.parameters["noise_amplitude"] = std::max(0.0, amplitude);
    return fault;
}

std::shared_ptr<RealtimeSensorSimulator>
SensorSimulationFactory::createStandardConfiguration(
    std::shared_ptr<AircraftDynamicsModel> aircraft_model) {
    auto simulator = std::make_shared<RealtimeSensorSimulator>();
    if (!simulator->initialize(std::move(aircraft_model))) {
        return nullptr;
    }
    simulator->addAirDataSensor("air_data_1");
    simulator->addInertialSensor("inertial_1");
    return simulator;
}

std::shared_ptr<RealtimeSensorSimulator>
SensorSimulationFactory::createRedundantConfiguration(
    std::shared_ptr<AircraftDynamicsModel> aircraft_model) {
    auto simulator = std::make_shared<RealtimeSensorSimulator>();
    if (!simulator->initialize(std::move(aircraft_model))) {
        return nullptr;
    }
    for (int channel = 1; channel <= 3; ++channel) {
        simulator->addAirDataSensor("air_data_" + std::to_string(channel));
        simulator->addInertialSensor("inertial_" + std::to_string(channel));
    }
    return simulator;
}

std::shared_ptr<RealtimeSensorSimulator>
SensorSimulationFactory::createHighFidelityConfiguration(
    std::shared_ptr<AircraftDynamicsModel> aircraft_model) {
    auto simulator = createRedundantConfiguration(std::move(aircraft_model));
    if (simulator) {
        simulator->setSimulationRate(200.0);
    }
    return simulator;
}

std::shared_ptr<RealtimeSensorSimulator>
SensorSimulationFactory::createDO178CTestConfiguration(
    std::shared_ptr<AircraftDynamicsModel> aircraft_model) {
    return createHighFidelityConfiguration(std::move(aircraft_model));
}

std::shared_ptr<RealtimeSensorSimulator>
SensorSimulationFactory::createARP4754ATestConfiguration(
    std::shared_ptr<AircraftDynamicsModel> aircraft_model) {
    return createHighFidelityConfiguration(std::move(aircraft_model));
}

void SensorSimulationFactory::setupTurbulentWeatherScenario(
    std::shared_ptr<RealtimeSensorSimulator> simulator) {
    if (simulator) simulator->setTurbulenceLevel(4.0);
}

void SensorSimulationFactory::setupIcingConditionsScenario(
    std::shared_ptr<RealtimeSensorSimulator> simulator) {
    if (simulator) simulator->simulatePitotTubeIcing("air_data_1", 0.8);
}

void SensorSimulationFactory::setupHighAltitudeScenario(
    std::shared_ptr<RealtimeSensorSimulator> simulator) {
    if (simulator) simulator->setPressureAltitudeError(100.0);
}

void SensorSimulationFactory::setupElectromagneticInterferenceScenario(
    std::shared_ptr<RealtimeSensorSimulator> simulator) {
    if (simulator) simulator->simulateElectronicNoise("inertial_1", 0.5);
}

void SensorSimulationFactory::setupSensorFailureScenario(
    std::shared_ptr<RealtimeSensorSimulator> simulator) {
    if (simulator) {
        FaultInjectionConfig fault;
        fault.fault_type = SensorFaultType::FAILURE;
        simulator->injectSensorFault("air_data_1", fault);
    }
}

void SensorSimulationFactory::setupMultipleFaultScenario(
    std::shared_ptr<RealtimeSensorSimulator> simulator) {
    if (simulator) {
        setupSensorFailureScenario(simulator);
        simulator->simulateIMUDrift("inertial_1", 2.0);
    }
}

void SensorSimulationFactory::setupIntermittentFaultScenario(
    std::shared_ptr<RealtimeSensorSimulator> simulator) {
    if (simulator) {
        FaultInjectionConfig fault;
        fault.fault_type = SensorFaultType::DROPOUT;
        fault.probability = 0.2;
        simulator->injectSensorFault("air_data_1", fault);
    }
}

void SensorSimulationFactory::setupGradualDegradationScenario(
    std::shared_ptr<RealtimeSensorSimulator> simulator) {
    if (simulator) simulator->simulatePitotTubeIcing("air_data_1", 0.5);
}

} // namespace test
} // namespace ap
