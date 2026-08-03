#ifndef HIL_REALTIME_SENSOR_SIMULATION_H
#define HIL_REALTIME_SENSOR_SIMULATION_H

#include <memory>
#include <vector>
#include <string>
#include <functional>
#include <chrono>
#include <thread>
#include <mutex>
#include <atomic>
#include <random>
#include <map>
#include <queue>
#include <fstream>

#include "ap_types.h"
#include "sensor_interface.h"
#include "aircraft_dynamics_model.h"

namespace ap {
namespace test {

/**
 * @brief Fault types that can be injected into sensors
 */
enum class SensorFaultType {
    NONE,
    FAILURE,           // Complete sensor failure (no data)
    STUCK,             // Sensor stuck at last value
    DRIFT,             // Gradual drift from true value
    NOISE,             // Added noise to measurements
    SPIKE,             // Intermittent spikes in data
    DROPOUT,           // Intermittent data dropouts
    BIAS,              // Constant offset from true value
    SATURATION,        // Sensor saturated at min/max values
    LATENCY,           // Increased sensor latency
    QUANTIZATION       // Reduced measurement precision
};

/**
 * @brief Fault injection configuration
 */
struct FaultInjectionConfig {
    SensorFaultType fault_type = SensorFaultType::NONE;
    double severity = 1.0;                    // Fault severity (0.0 to 1.0)
    double start_time_sec = 0.0;              // When to start fault
    double duration_sec = -1.0;               // Duration (-1 = indefinite)
    double probability = 0.0;                 // Probability per cycle (for intermittent faults)
    
    // Fault-specific parameters
    std::map<std::string, double> parameters;
    
    // Activation conditions
    std::function<bool(const AirData&, const InertialData&)> activation_condition;
};

/**
 * @brief Real-time sensor simulation with comprehensive fault injection
 */
class RealtimeSensorSimulator {
public:
    /**
     * @brief Simulated sensor with fault injection capabilities
     */
    class SimulatedSensor {
    public:
        SimulatedSensor(const std::string& sensor_id, const std::string& sensor_type);
        virtual ~SimulatedSensor() = default;
        
        // Configuration
        void setUpdateRate(double rate_hz);
        void setNoisePower(double noise_power);
        void setLatency(double latency_ms);
        void setQuantization(double step_size);
        
        // Fault injection
        void injectFault(const FaultInjectionConfig& fault_config);
        void clearFault();
        void clearAllFaults();
        
        // Real-time data generation
        virtual void updateFromTruthData(const AirData& truth_air_data, 
                                       const InertialData& truth_inertial_data) = 0;
        virtual void processRealtimeUpdate() = 0;
        
        // Data access
        bool isValid() const { return valid_; }
        double getLastUpdateTimeSeconds() const { return last_update_time_; }
        void setCurrentSimulationTime(double time_sec) { last_update_time_ = time_sec; }
        double getConfiguredLatencyMs() const { return latency_ms_; }
        double getConfiguredNoisePower() const { return noise_power_; }
        std::string getSensorId() const { return sensor_id_; }
        std::string getSensorType() const { return sensor_type_; }
        
        // Fault status
        bool hasFault() const { return !active_faults_.empty(); }
        std::vector<SensorFaultType> getActiveFaults() const;
        
    protected:
        std::string sensor_id_;
        std::string sensor_type_;
        double update_rate_hz_ = 50.0;
        double noise_power_ = 0.01;
        double latency_ms_ = 5.0;
        double quantization_step_ = 0.0;
        
        std::atomic<bool> valid_{true};
        std::atomic<double> last_update_time_{0.0};
        
        // Fault injection state
        mutable std::mutex fault_mutex_;
        std::vector<FaultInjectionConfig> active_faults_;
        std::mt19937 fault_rng_;
        
        // Historical data for some fault types
        std::queue<double> value_history_;
        static constexpr size_t MAX_HISTORY_SIZE = 100;
        
        // Apply faults to sensor value
        double applyFaults(double true_value, double current_time);
        bool shouldTriggerIntermittentFault(const FaultInjectionConfig& fault, double dt);
        void updateFaultStates(double current_time);
    };
    
    /**
     * @brief Simulated air data sensor (pitot-static)
     */
    class SimulatedAirDataSensor : public SimulatedSensor, public AirDataSensor {
    public:
        SimulatedAirDataSensor(const std::string& sensor_id);
        
        // SimulatedSensor interface
        void updateFromTruthData(const AirData& truth_air_data, 
                               const InertialData& truth_inertial_data) override;
        void processRealtimeUpdate() override;
        
        // AirDataSensor interface
        StatusCode initialize() override;
        StatusCode read() override;
        bool isValid() const override { return SimulatedSensor::isValid(); }
        std::chrono::steady_clock::time_point getLastUpdateTime() const override;
        Knots getAirspeed() const override;
        Feet getAltitude() const override;
        Degrees getAngleOfAttack() const override;
        Degrees getSideslipAngle() const override;
        AirData getData() const;
        
        // Configuration specific to air data
        void setStaticPressureNoise(double noise_pa);
        void setDynamicPressureNoise(double noise_pa);
        void setTemperatureNoise(double noise_k);
        
    private:
        AirData current_data_;
        AirData truth_data_;
        mutable std::mutex data_mutex_;
        std::chrono::steady_clock::time_point last_read_time_{};
        
        // Noise configuration
        double static_pressure_noise_ = 50.0;    // Pa
        double dynamic_pressure_noise_ = 20.0;   // Pa
        double temperature_noise_ = 0.5;         // K
    };
    
    /**
     * @brief Simulated inertial sensor (IMU)
     */
    class SimulatedInertialSensor : public SimulatedSensor, public InertialSensor {
    public:
        SimulatedInertialSensor(const std::string& sensor_id);
        
        // SimulatedSensor interface
        void updateFromTruthData(const AirData& truth_air_data, 
                               const InertialData& truth_inertial_data) override;
        void processRealtimeUpdate() override;
        
        // InertialSensor interface
        StatusCode initialize() override;
        StatusCode read() override;
        bool isValid() const override { return SimulatedSensor::isValid(); }
        std::chrono::steady_clock::time_point getLastUpdateTime() const override;
        Attitude getAttitude() const override;
        void getAngularRates(DegreesPerSecond& pitch_rate,
                             DegreesPerSecond& roll_rate,
                             DegreesPerSecond& yaw_rate) const override;
        void getAccelerations(double& nx, double& ny, double& nz) const override;
        InertialData getData() const;
        
        // Configuration specific to inertial sensors
        void setAccelerometerNoise(double noise_mps2);
        void setGyroscopeNoise(double noise_rps);
        void setAttitudeNoise(double noise_rad);
        
    private:
        InertialData current_data_;
        InertialData truth_data_;
        mutable std::mutex data_mutex_;
        std::chrono::steady_clock::time_point last_read_time_{};
        
        // Noise configuration
        double accelerometer_noise_ = 0.1;   // m/s²
        double gyroscope_noise_ = 0.01;      // rad/s
        double attitude_noise_ = 0.005;      // rad
    };

public:
    RealtimeSensorSimulator();
    ~RealtimeSensorSimulator();
    
    // Configuration
    bool initialize(std::shared_ptr<AircraftDynamicsModel> aircraft_model);
    void setSimulationRate(double rate_hz);
    void setRealTimeFactor(double factor);
    
    // Sensor management
    void addAirDataSensor(const std::string& sensor_id);
    void addInertialSensor(const std::string& sensor_id);
    void removeSensor(const std::string& sensor_id);
    
    // Get sensors
    std::shared_ptr<SimulatedAirDataSensor> getAirDataSensor(const std::string& sensor_id);
    std::shared_ptr<SimulatedInertialSensor> getInertialSensor(const std::string& sensor_id);
    std::vector<std::shared_ptr<SimulatedSensor>> getAllSensors();
    
    // Fault injection
    void injectSensorFault(const std::string& sensor_id, const FaultInjectionConfig& fault_config);
    void clearSensorFault(const std::string& sensor_id);
    void clearAllFaults();
    
    // Predefined fault scenarios
    void simulateStaticPressureBlockage(const std::string& sensor_id, double severity = 1.0);
    void simulatePitotTubeIcing(const std::string& sensor_id, double severity = 0.8);
    void simulateIMUDrift(const std::string& sensor_id, double drift_rate_deg_per_hour = 1.0);
    void simulateGPSJamming(const std::string& sensor_id, double severity = 1.0);
    void simulateElectronicNoise(const std::string& sensor_id, double noise_level = 0.2);
    void simulateTemperatureEffect(const std::string& sensor_id, double temperature_c);
    void simulateVibrationEffect(const std::string& sensor_id, double frequency_hz, double amplitude);
    
    // Environmental simulation
    void setTurbulenceLevel(double intensity);
    void setWindConditions(double wind_speed_mps, double wind_direction_deg);
    void setTemperatureGradient(double gradient_k_per_m);
    void setPressureAltitudeError(double error_ft);
    
    // Real-time simulation control
    void start();
    void stop();
    void pause();
    void resume();
    bool isRunning() const { return running_; }
    
    // Data logging and analysis
    void enableDataLogging(const std::string& log_directory);
    void disableDataLogging();
    
    // Statistics and monitoring
    struct SensorStatistics {
        std::string sensor_id;
        double update_rate_hz = 0.0;
        double data_availability_percent = 0.0;
        double mean_latency_ms = 0.0;
        double max_latency_ms = 0.0;
        int fault_count = 0;
        double noise_level = 0.0;
    };
    
    SensorStatistics getSensorStatistics(const std::string& sensor_id) const;
    std::vector<SensorStatistics> getAllSensorStatistics() const;
    
    // Time synchronization
    void synchronizeWith(std::shared_ptr<RealtimeSensorSimulator> other_simulator);
    void setTimeReference(std::chrono::high_resolution_clock::time_point reference);
    
private:
    // Aircraft model for truth data
    std::shared_ptr<AircraftDynamicsModel> aircraft_model_;
    
    // Sensor collections
    std::map<std::string, std::shared_ptr<SimulatedAirDataSensor>> air_data_sensors_;
    std::map<std::string, std::shared_ptr<SimulatedInertialSensor>> inertial_sensors_;
    mutable std::mutex sensors_mutex_;
    
    // Simulation control
    std::atomic<bool> running_{false};
    std::atomic<bool> paused_{false};
    std::thread simulation_thread_;
    double simulation_rate_hz_ = 100.0;
    double real_time_factor_ = 1.0;
    
    // Time management
    std::chrono::high_resolution_clock::time_point simulation_start_;
    std::chrono::high_resolution_clock::time_point last_update_;
    std::atomic<double> simulation_time_{0.0};
    
    // Environmental conditions
    struct EnvironmentalConditions {
        double turbulence_intensity = 0.0;
        double wind_speed_mps = 0.0;
        double wind_direction_deg = 0.0;
        double temperature_gradient_k_per_m = 0.0;
        double pressure_altitude_error_ft = 0.0;
    } environmental_conditions_;
    
    // Data logging
    bool logging_enabled_ = false;
    std::string log_directory_;
    std::map<std::string, std::ofstream> sensor_logs_;
    mutable std::mutex logging_mutex_;
    
    // Statistics tracking
    mutable std::mutex statistics_mutex_;
    std::map<std::string, SensorStatistics> sensor_statistics_;
    
    // Internal methods
    void simulationLoop();
    void updateAllSensors();
    void updateEnvironmentalEffects();
    void logSensorData();
    void updateStatistics();
    AirData applyEnvironmentalEffects(const AirData& truth_data) const;
    InertialData applyEnvironmentalEffects(const InertialData& truth_data) const;
    double addTurbulence(double base_value, double intensity) const;
    
    // Fault scenario implementations
    FaultInjectionConfig createStaticPressureBlockageFault(double severity);
    FaultInjectionConfig createPitotTubeIcingFault(double severity);
    FaultInjectionConfig createIMUDriftFault(double drift_rate);
    FaultInjectionConfig createGPSJammingFault(double severity);
    FaultInjectionConfig createElectronicNoiseFault(double noise_level);
    FaultInjectionConfig createTemperatureFault(double temperature);
    FaultInjectionConfig createVibrationFault(double frequency, double amplitude);
    
    // Random number generators
    mutable std::mt19937 rng_;
};

/**
 * @brief Sensor simulation factory for creating standardized test configurations
 */
class SensorSimulationFactory {
public:
    // Create standard sensor configurations
    static std::shared_ptr<RealtimeSensorSimulator> createStandardConfiguration(
        std::shared_ptr<AircraftDynamicsModel> aircraft_model);
    
    static std::shared_ptr<RealtimeSensorSimulator> createRedundantConfiguration(
        std::shared_ptr<AircraftDynamicsModel> aircraft_model);
    
    static std::shared_ptr<RealtimeSensorSimulator> createHighFidelityConfiguration(
        std::shared_ptr<AircraftDynamicsModel> aircraft_model);
    
    // Create certification test configurations
    static std::shared_ptr<RealtimeSensorSimulator> createDO178CTestConfiguration(
        std::shared_ptr<AircraftDynamicsModel> aircraft_model);
    
    static std::shared_ptr<RealtimeSensorSimulator> createARP4754ATestConfiguration(
        std::shared_ptr<AircraftDynamicsModel> aircraft_model);
    
    // Environmental test scenarios
    static void setupTurbulentWeatherScenario(std::shared_ptr<RealtimeSensorSimulator> simulator);
    static void setupIcingConditionsScenario(std::shared_ptr<RealtimeSensorSimulator> simulator);
    static void setupHighAltitudeScenario(std::shared_ptr<RealtimeSensorSimulator> simulator);
    static void setupElectromagneticInterferenceScenario(std::shared_ptr<RealtimeSensorSimulator> simulator);
    
    // Fault injection test scenarios
    static void setupSensorFailureScenario(std::shared_ptr<RealtimeSensorSimulator> simulator);
    static void setupMultipleFaultScenario(std::shared_ptr<RealtimeSensorSimulator> simulator);
    static void setupIntermittentFaultScenario(std::shared_ptr<RealtimeSensorSimulator> simulator);
    static void setupGradualDegradationScenario(std::shared_ptr<RealtimeSensorSimulator> simulator);
};

} // namespace test
} // namespace ap

#endif // HIL_REALTIME_SENSOR_SIMULATION_H
