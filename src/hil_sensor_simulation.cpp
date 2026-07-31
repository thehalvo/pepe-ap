#include "hil_test_framework.h"
#include "mock_hardware_interfaces.h"
#include "aircraft_dynamics_model.h"
#include <random>
#include <cmath>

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

} // namespace test
} // namespace ap