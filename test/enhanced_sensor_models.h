#ifndef ENHANCED_SENSOR_MODELS_H
#define ENHANCED_SENSOR_MODELS_H

#include "mock_hardware_interfaces.h"
#include "aircraft_dynamics_model.h"
#include <random>
#include <map>
#include <deque>
#include <mutex>

namespace ap {
namespace test {

/**
 * @brief Enhanced Air Data Sensor with realistic error modeling
 * 
 * Extends the MockAirDataSensor with more realistic error models including
 * biases, scale factors, quantization, cross-coupling, latency variations,
 * and timing jitter.
 */
class EnhancedAirDataSensor : public MockAirDataSensor {
public:
    enum class ErrorType {
        BIAS,           // Constant offset
        SCALE_FACTOR,   // Multiplicative error
        QUANTIZATION,   // Discretization of values
        NOISE,          // Random noise
        CROSS_COUPLING, // Cross-coupling between parameters
        TEMPERATURE,    // Temperature-dependent errors
        DRIFT,          // Time-dependent drift
        LATENCY,        // Sensor response latency
        HYSTERESIS,     // Value-dependent hysteresis
        JITTER          // Timing jitter
    };

    EnhancedAirDataSensor();
    ~EnhancedAirDataSensor() override = default;
    
    /**
     * @brief Read sensor data with enhanced error models
     * @return StatusCode indicating success or failure
     */
    StatusCode read() override;

    /**
     * @brief Get air data with realistic errors applied
     * @return AirData structure with applied error models
     */
    AirData getAirData() const;
    
    /**
     * @brief Configure error models for a specific parameter
     * @param parameter Parameter name
     * @param error_type Type of error to apply
     * @param error_magnitude Magnitude of the error effect
     */
    void configureError(const std::string& parameter, ErrorType error_type, double error_magnitude);
    
    /**
     * @brief Configure sensor latency
     * @param latency_ms Mean latency in milliseconds
     * @param jitter_ms Jitter standard deviation in milliseconds
     */
    void configureLatency(double latency_ms, double jitter_ms = 0.0);
    
    /**
     * @brief Set environmental temperature for temperature-dependent errors
     * @param temperature_C Temperature in degrees Celsius
     */
    void setEnvironmentalTemperature(double temperature_C);
    
    /**
     * @brief Reset all error models
     */
    void resetErrorModels();

private:
    struct ErrorModel {
        ErrorType type;
        double magnitude;
        double reference_value;  // For temperature or other reference-based errors
        double accumulated_drift; // For time-dependent drift
        std::chrono::steady_clock::time_point last_update_time;
    };
    
    // Error models for each parameter
    std::map<std::string, std::vector<ErrorModel>> error_models_;
    
    // Environmental factors
    double environmental_temperature_C_ = 15.0;
    
    // Processed data storage
    AirData processed_air_data_;

    // Latency simulation
    double latency_ms_ = 0.0;
    double jitter_ms_ = 0.0;
    std::deque<std::pair<AirData, std::chrono::steady_clock::time_point>> data_queue_;
    mutable std::mutex queue_mutex_;
    
    // Random number generation
    std::random_device rd_;
    std::mt19937 gen_{rd_()};
    std::normal_distribution<> normal_dist_{0.0, 1.0};
    
    /**
     * @brief Apply error models to a parameter value
     * @param parameter Parameter name
     * @param value Current parameter value
     * @return Modified parameter value with errors applied
     */
    double applyErrorModels(const std::string& parameter, double value);
    
    /**
     * @brief Apply quantization error to a value
     * @param value Original value
     * @param quant_step Quantization step size
     * @return Quantized value
     */
    double applyQuantization(double value, double quant_step);
    
    /**
     * @brief Update time-dependent errors (drift)
     * @param parameter Parameter name
     */
    void updateTimeBasedErrors(const std::string& parameter);
};

/**
 * @brief Enhanced Inertial Sensor with realistic error modeling
 * 
 * Extends the MockInertialSensor with more realistic error models including
 * biases, scale factors, alignment errors, g-sensitivity, latency, and jitter.
 */
class EnhancedInertialSensor : public MockInertialSensor {
public:
    enum class ErrorType {
        BIAS,               // Constant offset
        SCALE_FACTOR,       // Multiplicative error
        ALIGNMENT,          // Misalignment between sensor axes
        G_SENSITIVITY,      // Acceleration sensitivity
        NOISE,              // Random noise
        TEMPERATURE,        // Temperature-dependent errors
        ANGULAR_RANDOM_WALK,// Integration drift
        LATENCY,            // Sensor response latency
        JITTER              // Timing jitter
    };

    EnhancedInertialSensor();
    ~EnhancedInertialSensor() override = default;
    
    /**
     * @brief Read sensor data with enhanced error models
     * @return StatusCode indicating success or failure
     */
    StatusCode read() override;

    /**
     * @brief Get inertial data with realistic errors applied
     * @return InertialData structure with applied error models
     */
    InertialData getInertialData() const;
    
    /**
     * @brief Configure error models for a specific parameter
     * @param parameter Parameter name
     * @param error_type Type of error to apply
     * @param error_magnitude Magnitude of the error effect
     */
    void configureError(const std::string& parameter, ErrorType error_type, double error_magnitude);
    
    /**
     * @brief Configure sensor latency
     * @param latency_ms Mean latency in milliseconds
     * @param jitter_ms Jitter standard deviation in milliseconds
     */
    void configureLatency(double latency_ms, double jitter_ms = 0.0);
    
    /**
     * @brief Set environmental temperature for temperature-dependent errors
     * @param temperature_C Temperature in degrees Celsius
     */
    void setEnvironmentalTemperature(double temperature_C);
    
    /**
     * @brief Reset all error models
     */
    void resetErrorModels();
    
    /**
     * @brief Configure g-sensitivity error model (gyro errors due to acceleration)
     * @param sensitivity_deg_per_sec_per_g Sensitivity in degrees per second per g
     */
    void configureGSensitivity(double sensitivity_deg_per_sec_per_g);
    
    /**
     * @brief Configure alignment error (axis misalignment)
     * @param misalignment_deg Misalignment angle in degrees
     */
    void configureAlignmentError(double misalignment_deg);

private:
    struct ErrorModel {
        ErrorType type;
        double magnitude;
        double reference_value;  // For temperature or other reference-based errors
        std::vector<double> vector_params; // For alignment errors (multiple components)
        std::chrono::steady_clock::time_point last_update_time;
    };
    
    // Error models for each parameter
    std::map<std::string, std::vector<ErrorModel>> error_models_;
    
    // Environmental factors
    double environmental_temperature_C_ = 15.0;
    
    // g-sensitivity parameters
    double g_sensitivity_deg_per_sec_per_g_ = 0.0;
    
    // Alignment errors
    Eigen::Matrix3d alignment_matrix_ = Eigen::Matrix3d::Identity();
    
    // Processed data storage
    InertialData processed_inertial_data_;

    // Latency simulation
    double latency_ms_ = 0.0;
    double jitter_ms_ = 0.0;
    std::deque<std::pair<InertialData, std::chrono::steady_clock::time_point>> data_queue_;
    mutable std::mutex queue_mutex_;
    
    // Random number generation
    std::random_device rd_;
    std::mt19937 gen_{rd_()};
    std::normal_distribution<> normal_dist_{0.0, 1.0};
    
    /**
     * @brief Apply error models to a parameter value
     * @param parameter Parameter name
     * @param value Current parameter value
     * @return Modified parameter value with errors applied
     */
    double applyErrorModels(const std::string& parameter, double value);
    
    /**
     * @brief Apply alignment errors to inertial data
     * @param data Inertial data to modify
     */
    void applyAlignmentErrors(InertialData& data);
    
    /**
     * @brief Apply g-sensitivity errors to gyro data
     * @param data Inertial data to modify
     */
    void applyGSensitivityErrors(InertialData& data);
    
    /**
     * @brief Update random walk errors
     * @param dt Time step in seconds
     * @param data Inertial data to modify
     */
    void applyRandomWalkErrors(double dt, InertialData& data);
};

} // namespace test
} // namespace ap

#endif // ENHANCED_SENSOR_MODELS_H