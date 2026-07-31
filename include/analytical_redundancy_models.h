#ifndef ANALYTICAL_REDUNDANCY_MODELS_H
#define ANALYTICAL_REDUNDANCY_MODELS_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "sensor_redundancy.h"
#include "certification.h"
#include <memory>
#include <vector>
#include <unordered_map>
#include <functional>

namespace ap {

/**
 * @brief Analytical redundancy models for sensor validation
 * 
 * Implements mathematical models that provide independent estimates
 * of sensor values based on aircraft physics and other available data.
 * Used for fault detection, isolation, and accommodation (FDIA).
 * 
 * Compliant with DO-178C DAL A/B requirements for model-based redundancy.
 * Reference: "Analytical Redundancy Relations for Fault Detection and 
 * Isolation in Algebraic Dynamic Systems" - Staroswiecki & Comtet-Varga
 * 
 * DAL: A (catastrophic failure condition)
 */
class AnalyticalRedundancyModels {
public:
    /**
     * @brief Analytical model types
     */
    enum class ModelType {
        AIRSPEED_FROM_PRESSURE,      // Compute airspeed from pitot-static
        ALTITUDE_FROM_PRESSURE,      // Compute altitude from static pressure
        ATTITUDE_FROM_ACCELEROMETER, // Compute attitude from accelerations
        ATTITUDE_FROM_RATE_INTEGRATION, // Integrate angular rates
        AOA_FROM_FLIGHT_PATH,       // Compute AoA from flight path angle
        SIDESLIP_FROM_LATERAL,      // Compute sideslip from lateral dynamics
        GROUNDSPEED_FROM_GPS,       // Compute groundspeed from GPS
        WIND_ESTIMATION,            // Estimate wind from ground/air speeds
        MASS_FROM_FUEL_FLOW,        // Estimate mass from fuel consumption
        CG_FROM_FUEL_DISTRIBUTION   // Estimate CG from fuel tank levels
    };
    
    /**
     * @brief Model estimation result
     */
    struct ModelEstimate {
        double value;                        // Estimated value
        double uncertainty;                  // Estimation uncertainty
        double confidence;                   // Confidence level (0.0-1.0)
        ModelType model_used;               // Which model generated estimate
        std::vector<std::string> inputs_used; // Sensor inputs used
        std::string validity_reason;         // Why estimate may be invalid
        bool is_valid;                      // Whether estimate is valid
        std::chrono::steady_clock::time_point estimation_time;
        double computation_time_us;          // Time to compute estimate
        
        ModelEstimate() : value(0.0), uncertainty(0.0), confidence(0.0),
                         is_valid(false), computation_time_us(0.0) {}
    };
    
    /**
     * @brief Model configuration parameters
     */
    struct ModelConfiguration {
        bool enable_adaptive_parameters;     // Adapt model parameters online
        bool enable_uncertainty_propagation; // Propagate input uncertainties
        double max_extrapolation_time_ms;   // Max time to extrapolate
        double confidence_threshold;         // Min confidence for valid estimate
        std::unordered_map<std::string, double> model_parameters;
        
        ModelConfiguration() : 
            enable_adaptive_parameters(true),
            enable_uncertainty_propagation(true),
            max_extrapolation_time_ms(100.0),
            confidence_threshold(0.7) {}
    };
    
    /**
     * @brief Residual for fault detection
     */
    struct ModelResidual {
        double residual;                    // Difference between sensor and model
        double normalized_residual;         // Residual normalized by uncertainty
        double threshold;                   // Detection threshold
        bool fault_detected;               // True if residual exceeds threshold
        std::string sensor_id;             // Sensor being checked
        ModelType model_type;              // Model used for comparison
    };
    
    AnalyticalRedundancyModels();
    ~AnalyticalRedundancyModels() = default;
    
    /**
     * @brief Initialize analytical models
     * @param aircraft_config Aircraft configuration data
     * @param model_config Model configuration
     * @return Status code
     */
    StatusCode initialize(std::shared_ptr<AircraftConfiguration> aircraft_config,
                         const ModelConfiguration& model_config);
    
    /**
     * @brief Estimate airspeed from pressure measurements
     * @param static_pressure_pa Static pressure in Pascals
     * @param total_pressure_pa Total (pitot) pressure in Pascals
     * @param temperature_k Temperature in Kelvin
     * @param altitude_m Altitude in meters (for air density)
     * @return Airspeed estimate in m/s
     */
    ModelEstimate estimateAirspeedFromPressure(double static_pressure_pa,
                                               double total_pressure_pa,
                                               double temperature_k,
                                               double altitude_m);
    
    /**
     * @brief Estimate altitude from pressure
     * @param static_pressure_pa Static pressure in Pascals
     * @param qnh_pa Sea level pressure in Pascals
     * @param temperature_k Temperature in Kelvin
     * @return Altitude estimate in meters
     */
    ModelEstimate estimateAltitudeFromPressure(double static_pressure_pa,
                                               double qnh_pa,
                                               double temperature_k);
    
    /**
     * @brief Estimate attitude from accelerometer data
     * @param ax_g Longitudinal acceleration in g
     * @param ay_g Lateral acceleration in g
     * @param az_g Vertical acceleration in g
     * @param coordinated_turn Assume coordinated turn if true
     * @return Attitude estimate (pitch and roll in degrees)
     */
    ModelEstimate estimateAttitudeFromAccelerometer(double ax_g, double ay_g, double az_g,
                                                    bool coordinated_turn = true);
    
    /**
     * @brief Estimate attitude by integrating angular rates
     * @param pitch_rate_deg_s Pitch rate in deg/s
     * @param roll_rate_deg_s Roll rate in deg/s
     * @param yaw_rate_deg_s Yaw rate in deg/s
     * @param dt_s Time step in seconds
     * @param previous_attitude Previous attitude estimate
     * @return Updated attitude estimate
     */
    ModelEstimate estimateAttitudeFromRateIntegration(double pitch_rate_deg_s,
                                                      double roll_rate_deg_s,
                                                      double yaw_rate_deg_s,
                                                      double dt_s,
                                                      const ap::Attitude& previous_attitude);
    
    /**
     * @brief Estimate angle of attack from flight dynamics
     * @param pitch_deg Aircraft pitch angle in degrees
     * @param flight_path_angle_deg Flight path angle in degrees
     * @param vertical_speed_mps Vertical speed in m/s
     * @param true_airspeed_mps True airspeed in m/s
     * @return AoA estimate in degrees
     */
    ModelEstimate estimateAoAFromFlightPath(double pitch_deg,
                                           double flight_path_angle_deg,
                                           double vertical_speed_mps,
                                           double true_airspeed_mps);
    
    /**
     * @brief Estimate sideslip angle from lateral dynamics
     * @param lateral_accel_g Lateral acceleration in g
     * @param yaw_rate_deg_s Yaw rate in deg/s
     * @param roll_angle_deg Roll angle in degrees
     * @param true_airspeed_mps True airspeed in m/s
     * @return Sideslip estimate in degrees
     */
    ModelEstimate estimateSideslipFromLateral(double lateral_accel_g,
                                             double yaw_rate_deg_s,
                                             double roll_angle_deg,
                                             double true_airspeed_mps);
    
    /**
     * @brief Estimate wind vector from ground and air speeds
     * @param ground_speed_mps Ground speed in m/s
     * @param ground_track_deg Ground track in degrees
     * @param true_airspeed_mps True airspeed in m/s
     * @param true_heading_deg True heading in degrees
     * @return Wind estimate (speed in m/s, direction in degrees)
     */
    ModelEstimate estimateWind(double ground_speed_mps,
                              double ground_track_deg,
                              double true_airspeed_mps,
                              double true_heading_deg);
    
    /**
     * @brief Estimate aircraft mass from fuel flow
     * @param initial_mass_kg Initial mass in kg
     * @param fuel_flow_kg_s Total fuel flow in kg/s
     * @param time_elapsed_s Time elapsed in seconds
     * @return Mass estimate in kg
     */
    ModelEstimate estimateMassFromFuelFlow(double initial_mass_kg,
                                          double fuel_flow_kg_s,
                                          double time_elapsed_s);
    
    /**
     * @brief Estimate CG position from fuel distribution
     * @param fuel_quantities_kg Fuel quantities in each tank
     * @param tank_positions_m Tank CG positions relative to datum
     * @param empty_cg_m Empty aircraft CG position
     * @param empty_mass_kg Empty aircraft mass
     * @return CG position estimate in meters from datum
     */
    ModelEstimate estimateCGFromFuelDistribution(const std::vector<double>& fuel_quantities_kg,
                                                const std::vector<double>& tank_positions_m,
                                                double empty_cg_m,
                                                double empty_mass_kg);
    
    /**
     * @brief Run all applicable models for current state
     * @param sensor_data Current sensor data
     * @param aircraft_state Current aircraft state
     * @return Map of sensor types to model estimates
     */
    std::unordered_map<std::string, ModelEstimate> 
    runAllModels(const SensorData& sensor_data, const AircraftState& aircraft_state);
    
    /**
     * @brief Calculate residuals for fault detection
     * @param sensor_data Sensor measurements
     * @param model_estimates Model estimates
     * @return Vector of residuals
     */
    std::vector<ModelResidual> calculateResiduals(const SensorData& sensor_data,
                                                  const std::unordered_map<std::string, ModelEstimate>& model_estimates);
    
    /**
     * @brief Detect sensor faults using analytical redundancy
     * @param residuals Model residuals
     * @return Vector of detected faults
     */
    std::vector<SensorFault> detectFaultsFromResiduals(const std::vector<ModelResidual>& residuals);
    
    /**
     * @brief Adapt model parameters based on flight data
     * @param sensor_data Recent sensor data
     * @param model_estimates Recent model estimates
     */
    void adaptModelParameters(const std::vector<SensorData>& sensor_data,
                            const std::vector<std::unordered_map<std::string, ModelEstimate>>& model_estimates);
    
    /**
     * @brief Get model performance metrics
     * @return Map of metric names to values
     */
    std::unordered_map<std::string, double> getModelPerformanceMetrics() const;
    
    /**
     * @brief Set custom analytical model
     * @param name Model name
     * @param model_function Function that computes estimate
     */
    void registerCustomModel(const std::string& name,
                           std::function<ModelEstimate(const SensorData&, const AircraftState&)> model_function);
    
private:
    /**
     * @brief Standard atmosphere model
     */
    struct AtmosphereModel {
        static double getPressureAtAltitude(double altitude_m, double sea_level_pressure_pa);
        static double getTemperatureAtAltitude(double altitude_m, double sea_level_temp_k);
        static double getDensityAtAltitude(double altitude_m, double sea_level_pressure_pa);
        static double getSpeedOfSound(double temperature_k);
    };
    
    /**
     * @brief Propagate uncertainty through model
     */
    double propagateUncertainty(const std::vector<double>& input_uncertainties,
                              const std::vector<double>& sensitivities) const;
    
    /**
     * @brief Check model validity conditions
     */
    bool checkModelValidity(ModelType model, const std::unordered_map<std::string, double>& inputs) const;
    
    /**
     * @brief Update confidence based on model performance
     */
    void updateModelConfidence(ModelType model, double residual);
    
    /**
     * @brief Quaternion operations for attitude
     */
    struct Quaternion {
        double w, x, y, z;
        
        Quaternion() : w(1.0), x(0.0), y(0.0), z(0.0) {}
        Quaternion(double w, double x, double y, double z) : w(w), x(x), y(y), z(z) {}
        
        static Quaternion fromEuler(double roll_rad, double pitch_rad, double yaw_rad);
        void toEuler(double& roll_rad, double& pitch_rad, double& yaw_rad) const;
        Quaternion integrate(double wx, double wy, double wz, double dt) const;
        void normalize();
    };
    
    // Aircraft configuration
    std::shared_ptr<AircraftConfiguration> aircraft_config_;
    
    // Model configuration
    ModelConfiguration model_config_;
    
    // Model confidence tracking
    std::unordered_map<ModelType, double> model_confidence_;
    
    // Custom models
    std::unordered_map<std::string, std::function<ModelEstimate(const SensorData&, const AircraftState&)>> custom_models_;
    
    // Performance metrics
    mutable std::unordered_map<std::string, double> performance_metrics_;
    
    // Adaptive parameters
    std::unordered_map<std::string, double> adaptive_parameters_;
    
    // Constants
    static constexpr double GRAVITY = 9.80665; // m/s^2
    static constexpr double GAS_CONSTANT_AIR = 287.058; // J/(kg·K)
    static constexpr double STANDARD_PRESSURE = 101325.0; // Pa
    static constexpr double STANDARD_TEMPERATURE = 288.15; // K
    static constexpr double LAPSE_RATE = 0.0065; // K/m
};

} // namespace ap

#endif // ANALYTICAL_REDUNDANCY_MODELS_H