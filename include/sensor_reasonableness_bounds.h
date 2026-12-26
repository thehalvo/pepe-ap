#ifndef SENSOR_REASONABLENESS_BOUNDS_H
#define SENSOR_REASONABLENESS_BOUNDS_H

#include "ap_types.h"
#include <string>
#include <map>
#include <mutex>
#include <optional>

namespace ap {

/**
 * @brief Sensor reasonableness bounds configuration per DO-178C requirements
 * 
 * Provides configurable bounds for sensor data validation to detect
 * out-of-range values, excessive rates of change, and physically
 * impossible conditions.
 * 
 * DAL: B (hazardous failure condition)
 */
class SensorReasonablenessBounds {
public:
    /**
     * @brief Bounds definition for a sensor parameter
     */
    struct ParameterBounds {
        double min_value;                  // Minimum reasonable value
        double max_value;                  // Maximum reasonable value
        double max_rate_of_change;         // Maximum rate of change per second
        double max_acceleration;           // Maximum acceleration (second derivative)
        bool rate_limiting_enabled;        // Enable rate of change checks
        bool acceleration_limiting_enabled; // Enable acceleration checks
        std::string units;                 // Units for documentation
        
        ParameterBounds() 
            : min_value(0.0), max_value(0.0), max_rate_of_change(0.0)
            , max_acceleration(0.0), rate_limiting_enabled(false)
            , acceleration_limiting_enabled(false) {}
    };
    
    /**
     * @brief Flight phase specific bounds
     */
    enum class FlightPhase {
        GROUND,
        TAKEOFF,
        CLIMB,
        CRUISE,
        DESCENT,
        APPROACH,
        LANDING,
        GO_AROUND
    };
    
    /**
     * @brief Reasonableness check result
     */
    struct ReasonablenessCheckResult {
        bool value_in_bounds;
        bool rate_in_bounds;
        bool acceleration_in_bounds;
        bool overall_reasonable;
        double actual_value;
        double actual_rate;
        double actual_acceleration;
        std::string failure_reason;
    };

    struct ValidationDecision {
        bool accepted{true};
        std::map<std::string, ReasonablenessCheckResult> checks;

        bool fieldAccepted(const std::string& parameter) const {
            const auto result = checks.find(parameter);
            return result != checks.end() && result->second.overall_reasonable;
        }

        bool attitudeAccepted() const {
            return fieldAccepted("pitch") && fieldAccepted("roll") && fieldAccepted("heading");
        }

        bool ratesAccepted() const {
            return fieldAccepted("pitch_rate") && fieldAccepted("roll_rate") &&
                   fieldAccepted("yaw_rate") && fieldAccepted("nx") &&
                   fieldAccepted("ny") && fieldAccepted("nz");
        }

        bool positionAccepted() const {
            return fieldAccepted("gps_latitude") && fieldAccepted("gps_longitude");
        }
    };
    
    SensorReasonablenessBounds();
    ~SensorReasonablenessBounds() = default;
    
    /**
     * @brief Initialize default bounds for all sensor parameters
     */
    void initializeDefaultBounds();
    
    /**
     * @brief Set bounds for a specific parameter
     * @param parameter_name Name of the parameter (e.g., "airspeed", "altitude")
     * @param bounds Bounds configuration
     */
    void setParameterBounds(const std::string& parameter_name, const ParameterBounds& bounds);
    
    /**
     * @brief Set flight phase specific bounds
     * @param parameter_name Name of the parameter
     * @param phase Flight phase
     * @param bounds Bounds configuration for this phase
     */
    void setPhaseSpecificBounds(const std::string& parameter_name, 
                               FlightPhase phase, 
                               const ParameterBounds& bounds);
    
    /**
     * @brief Get bounds for a parameter in current flight phase
     * @param parameter_name Name of the parameter
     * @param phase Current flight phase (optional)
     * @return Parameter bounds if defined
     */
    std::optional<ParameterBounds> getParameterBounds(const std::string& parameter_name,
                                                     FlightPhase phase = FlightPhase::CRUISE) const;
    
    /**
     * @brief Check if sensor value is reasonable
     * @param parameter_name Name of the parameter
     * @param current_value Current sensor value
     * @param previous_value Previous sensor value (for rate checks)
     * @param dt Time delta in seconds
     * @param phase Current flight phase
     * @return Reasonableness check result
     */
    ReasonablenessCheckResult checkReasonableness(const std::string& parameter_name,
                                                  double current_value,
                                                  double previous_value,
                                                  double dt,
                                                  FlightPhase phase = FlightPhase::CRUISE) const;
    
    /**
     * @brief Comprehensive sensor data reasonableness check
     * @param sensor_data Current sensor data
     * @param previous_data Previous sensor data
     * @param dt Time delta in seconds
     * @param phase Current flight phase
     * @return Map of parameter names to check results
     */
    std::map<std::string, ReasonablenessCheckResult> checkAllSensorData(
        const SensorData& sensor_data,
        const SensorData& previous_data,
        double dt,
        FlightPhase phase = FlightPhase::CRUISE) const;

    ValidationDecision evaluateSensorData(
        const SensorData& sensor_data,
        const SensorData& previous_data,
        double dt,
        const SensorData& flight_phase_context) const;
    
    /**
     * @brief Load bounds configuration from file
     * @param config_file Path to configuration file
     * @return true if loaded successfully
     */
    bool loadConfiguration(const std::string& config_file);
    
    /**
     * @brief Save current bounds configuration to file
     * @param config_file Path to configuration file
     * @return true if saved successfully
     */
    bool saveConfiguration(const std::string& config_file) const;
    
    /**
     * @brief Get current flight phase from sensor data
     * @param sensor_data Current sensor data
     * @return Estimated flight phase
     */
    static FlightPhase determineFlightPhase(const SensorData& sensor_data);
    
private:
    /**
     * @brief Initialize bounds for airspeed parameter
     */
    void initializeAirspeedBounds();
    
    /**
     * @brief Initialize bounds for altitude parameter
     */
    void initializeAltitudeBounds();
    
    /**
     * @brief Initialize bounds for attitude parameters
     */
    void initializeAttitudeBounds();
    
    /**
     * @brief Initialize bounds for angular rate parameters
     */
    void initializeAngularRateBounds();
    
    /**
     * @brief Initialize bounds for acceleration parameters
     */
    void initializeAccelerationBounds();
    
    /**
     * @brief Initialize bounds for angle of attack parameter
     */
    void initializeAoABounds();
    
    /**
     * @brief Initialize bounds for GPS parameters
     */
    void initializeGPSBounds();
    
    /**
     * @brief Check value against bounds
     * @param value Current value
     * @param bounds Parameter bounds
     * @return true if within bounds
     */
    bool isValueInBounds(double value, const ParameterBounds& bounds) const;
    
    // Storage for parameter bounds
    std::map<std::string, ParameterBounds> default_bounds_;
    std::map<FlightPhase, std::map<std::string, ParameterBounds>> phase_specific_bounds_;
    
    // Previous values for acceleration calculation
    mutable std::map<std::string, std::pair<double, double>> previous_values_; // value, timestamp
    
    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // SENSOR_REASONABLENESS_BOUNDS_H