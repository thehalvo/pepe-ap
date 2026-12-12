#ifndef WIND_ESTIMATION_H
#define WIND_ESTIMATION_H

#include "ap_types.h"
#include <mutex>
#include <memory>
#include <vector>
#include <chrono>
#include <array>

namespace ap {

/**
 * @brief 3D wind vector in earth-fixed coordinates
 */
struct WindVector {
    double north_component = 0.0;     // North wind component in m/s
    double east_component = 0.0;      // East wind component in m/s
    double vertical_component = 0.0;  // Vertical wind component in m/s (positive up)
    double magnitude = 0.0;           // Wind magnitude in m/s
    Degrees direction = 0.0;          // Wind direction in degrees (meteorological convention)
    double confidence = 0.0;          // Confidence level (0.0-1.0)
    TimePoint timestamp = std::chrono::steady_clock::now();
};

/**
 * @brief Wind gradient information for windshear detection
 */
struct WindGradient {
    double horizontal_gradient = 0.0;  // Horizontal wind gradient in m/s per 100ft
    double vertical_gradient = 0.0;    // Vertical wind gradient in m/s per 100ft
    double temporal_gradient = 0.0;    // Temporal wind gradient in m/s per second
    bool shear_detected = false;       // Windshear condition detected
    int shear_severity = 0;           // Shear severity (0-3)
    TimePoint timestamp = std::chrono::steady_clock::now();
};

/**
 * @brief Atmospheric conditions affecting wind estimation
 */
struct AtmosphericConditions {
    double air_density = 1.225;       // Air density in kg/m³
    double temperature = 288.15;      // Temperature in Kelvin
    double pressure = 101325.0;       // Pressure in Pa
    double humidity = 0.5;            // Relative humidity (0.0-1.0)
    EnvironmentalCondition turbulence = EnvironmentalCondition::CALM;
    TimePoint timestamp = std::chrono::steady_clock::now();
};

/**
 * @brief Wind estimation configuration parameters
 */
struct WindEstimationConfig {
    double kalman_process_noise = 0.1;     // Kalman filter process noise
    double kalman_measurement_noise = 0.5;  // Kalman filter measurement noise
    double estimation_window_seconds = 30.0; // Estimation window in seconds
    double min_ground_speed = 10.0;        // Minimum ground speed for estimation (m/s)
    double max_wind_speed = 100.0;         // Maximum reasonable wind speed (m/s)
    double gradient_threshold = 5.0;       // Wind gradient threshold for shear detection
    bool enable_turbulence_detection = true;
    bool enable_windshear_detection = true;
};

/**
 * @brief Wind estimation and compensation system
 * 
 * This system provides real-time wind vector estimation using multiple sensors
 * and atmospheric data. It supports:
 * - Kalman filtering for robust wind estimation
 * - Windshear and turbulence detection
 * - Wind gradient calculation
 * - Atmospheric condition monitoring
 * 
 * DAL B allocation for wind estimation affecting flight control performance
 */
class WindEstimationSystem {
public:
    explicit WindEstimationSystem(const WindEstimationConfig& config);
    ~WindEstimationSystem();

    /**
     * @brief Initialize the wind estimation system
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Update wind estimation with new sensor data
     * @param aircraft_state Current aircraft state
     * @param weather_data Current weather sensor data
     * @param dt Time step in seconds
     * @return Status code indicating success or failure
     */
    StatusCode updateEstimation(const AircraftState& aircraft_state,
                               const WeatherData& weather_data,
                               double dt);

    /**
     * @brief Get current wind vector estimate
     * @return Current wind vector in earth-fixed coordinates
     */
    WindVector getCurrentWindVector() const;

    /**
     * @brief Get wind gradient information
     * @return Current wind gradient data
     */
    WindGradient getWindGradient() const;

    /**
     * @brief Get atmospheric conditions
     * @return Current atmospheric conditions
     */
    AtmosphericConditions getAtmosphericConditions() const;

    /**
     * @brief Get wind vector in aircraft body coordinates
     * @param aircraft_attitude Current aircraft attitude
     * @return Wind vector in body coordinates
     */
    WindVector getWindVectorBodyFrame(const Attitude& aircraft_attitude) const;

    /**
     * @brief Get crosswind and headwind components for runway
     * @param runway_heading Runway heading in degrees
     * @return Crosswind and headwind components in m/s
     */
    std::pair<double, double> getRunwayWindComponents(Degrees runway_heading) const;

    /**
     * @brief Check if wind estimation is valid
     * @return True if estimation is valid and reliable
     */
    bool isEstimationValid() const;

    /**
     * @brief Get wind estimation confidence
     * @return Confidence level (0.0-1.0)
     */
    double getEstimationConfidence() const;

    /**
     * @brief Reset wind estimation system
     */
    void reset();

    /**
     * @brief Set atmospheric conditions manually
     * @param conditions Atmospheric conditions
     */
    void setAtmosphericConditions(const AtmosphericConditions& conditions);

    /**
     * @brief Enable or disable turbulence detection
     * @param enable Enable turbulence detection
     */
    void enableTurbulenceDetection(bool enable);

    /**
     * @brief Enable or disable windshear detection
     * @param enable Enable windshear detection
     */
    void enableWindshearDetection(bool enable);

private:
    WindEstimationConfig config_;
    mutable std::mutex mutex_;
    
    // Current state
    WindVector current_wind_;
    WindGradient current_gradient_;
    AtmosphericConditions atmospheric_conditions_;
    
    // Estimation history
    std::vector<WindVector> wind_history_;
    std::vector<AircraftState> aircraft_history_;
    std::vector<WeatherData> weather_history_;
    
    // Kalman filter state
    std::array<double, 6> state_vector_;  // [vn, ve, vd, an, ae, ad]
    std::array<std::array<double, 6>, 6> covariance_matrix_;
    std::array<std::array<double, 6>, 6> process_noise_matrix_;
    std::array<std::array<double, 3>, 3> measurement_noise_matrix_;
    
    // Internal state
    bool initialized_;
    TimePoint last_update_time_;
    double estimation_confidence_;
    
    // Helper methods
    StatusCode updateKalmanFilter(const AircraftState& aircraft_state,
                                 const WeatherData& weather_data,
                                 double dt);
    
    void calculateWindGradient(const std::vector<WindVector>& wind_history,
                              const std::vector<AircraftState>& aircraft_history);
    
    void detectTurbulence(const std::vector<AircraftState>& aircraft_history);
    
    void detectWindshear(const WindGradient& gradient);
    
    void updateAtmosphericConditions(const WeatherData& weather_data);
    
    WindVector calculateWindFromGroundtrack(const AircraftState& aircraft_state) const;
    
    void trimHistory(double max_age_seconds);
    
    double calculateEstimationConfidence() const;
};

} // namespace ap

#endif // WIND_ESTIMATION_H