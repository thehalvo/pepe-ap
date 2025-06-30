#include "sensor_interface.h"
#include <random>
#include <chrono>
#include <cmath>
#include <sstream>

namespace ap {

/**
 * @brief Sample windshear detection sensor implementation for testing and simulation
 * 
 * Provides simulated windshear detection with realistic patterns and alerting
 * for DO-178C compliance testing.
 * 
 * DAL: A (catastrophic failure condition - windshear can cause loss of control)
 */
class SampleWindshearDetectionSensor : public WindshearDetectionSensor {
public:
    SampleWindshearDetectionSensor(const std::string& name = "WindshearDetector-1") 
        : name_(name)
        , initialized_(false)
        , valid_(true)
        , current_windshear_data_()
        , generator_(std::chrono::steady_clock::now().time_since_epoch().count()) {
        last_update_time_ = std::chrono::steady_clock::now();
        
        // Initialize with no windshear detected
        current_windshear_data_.severity = WindshearSeverity::NO_WINDSHEAR;
        current_windshear_data_.intensity_knots = 0.0;
        current_windshear_data_.gradient_per_100ft = 0.0;
        current_windshear_data_.wind_direction_deg = 0.0;
        current_windshear_data_.distance_nm = 0.0;
        current_windshear_data_.altitude_agl_ft = 0.0;
        current_windshear_data_.microburst_detected = false;
        current_windshear_data_.wind_gusts_detected = false;
    }
    
    StatusCode initialize() override {
        initialized_ = true;
        valid_ = true;
        return StatusCode::OK;
    }
    
    StatusCode read() override {
        if (!initialized_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        
        // Update timestamp
        last_update_time_ = std::chrono::steady_clock::now();
        
        // Update windshear simulation
        updateWindshearSimulation();
        
        return StatusCode::OK;
    }
    
    bool isValid() const override {
        return valid_ && initialized_;
    }
    
    std::string getName() const override {
        return name_;
    }
    
    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_time_;
    }
    
    WindshearData getWindshearData() const override {
        return current_windshear_data_;
    }
    
    bool isWindshearWarningActive() const override {
        return current_windshear_data_.severity >= WindshearSeverity::WARNING;
    }
    
    bool isWindshearCautionActive() const override {
        return current_windshear_data_.severity >= WindshearSeverity::CAUTION;
    }
    
    std::string getWindshearEscapeGuidance(Knots current_airspeed, Feet current_altitude) const override {
        if (!isWindshearWarningActive()) {
            return "No windshear escape guidance required";
        }
        
        std::ostringstream guidance;
        
        switch (current_windshear_data_.severity) {
            case WindshearSeverity::WARNING:
                guidance << "WINDSHEAR WARNING: ";
                if (current_windshear_data_.microburst_detected) {
                    guidance << "MICROBURST DETECTED. ";
                }
                guidance << "Maintain target airspeed, monitor for performance degradation.";
                break;
                
            case WindshearSeverity::CRITICAL:
                guidance << "WINDSHEAR ESCAPE: ";
                guidance << "Maximum thrust, wings level, ";
                guidance << "target airspeed plus 15 knots. ";
                guidance << "Do not change configuration until clear of windshear.";
                break;
                
            default:
                guidance << "Monitor windshear conditions";
                break;
        }
        
        return guidance.str();
    }
    
    bool isInWindshearPronePhase(const std::string& flight_phase, Feet altitude_agl) const override {
        // Windshear is most dangerous during takeoff and approach/landing phases
        // and at low altitudes
        
        if (altitude_agl > 1500.0) {
            return false;  // Above typical windshear danger altitude
        }
        
        return (flight_phase == "TAKEOFF_ROLL" || 
                flight_phase == "INITIAL_CLIMB" ||
                flight_phase == "APPROACH" ||
                flight_phase == "LANDING");
    }
    
    WindshearData getPredictiveWindshearData(double lookahead_distance) const override {
        // Simulate predictive windshear based on current conditions
        WindshearData predictive_data = current_windshear_data_;
        
        if (current_windshear_data_.severity > WindshearSeverity::NO_WINDSHEAR) {
            // If windshear is currently detected, predict conditions ahead
            if (lookahead_distance <= 2.0) {  // Within 2 nm
                // Same conditions expected
                predictive_data.distance_nm = lookahead_distance;
            } else {
                // Conditions may change beyond 2 nm
                predictive_data.severity = static_cast<WindshearSeverity>(
                    std::max(0, static_cast<int>(current_windshear_data_.severity) - 1));
                predictive_data.intensity_knots *= 0.7;  // Reduced intensity at distance
                predictive_data.distance_nm = lookahead_distance;
            }
        }
        
        return predictive_data;
    }
    
    // Configuration methods for testing
    void simulateWindshearEvent(WindshearSeverity severity, double intensity_knots, 
                               double distance_nm, bool microburst = false) {
        current_windshear_data_.severity = severity;
        current_windshear_data_.intensity_knots = intensity_knots;
        current_windshear_data_.distance_nm = distance_nm;
        current_windshear_data_.microburst_detected = microburst;
        
        // Set derived values
        current_windshear_data_.gradient_per_100ft = intensity_knots / 5.0;  // Approximate conversion
        
        std::uniform_real_distribution<double> wind_dir_dist(0.0, 360.0);
        current_windshear_data_.wind_direction_deg = wind_dir_dist(generator_);
        
        std::uniform_real_distribution<double> altitude_dist(100.0, 1000.0);
        current_windshear_data_.altitude_agl_ft = altitude_dist(generator_);
        
        current_windshear_data_.wind_gusts_detected = (intensity_knots > 20.0);
    }
    
    void clearWindshear() {
        current_windshear_data_.severity = WindshearSeverity::NO_WINDSHEAR;
        current_windshear_data_.intensity_knots = 0.0;
        current_windshear_data_.gradient_per_100ft = 0.0;
        current_windshear_data_.microburst_detected = false;
        current_windshear_data_.wind_gusts_detected = false;
    }
    
    void setValid(bool valid) {
        valid_ = valid;
    }

private:
    void updateWindshearSimulation() {
        // Simulate dynamic windshear conditions
        static auto last_event_time = std::chrono::steady_clock::now();
        auto now = std::chrono::steady_clock::now();
        auto time_since_event = std::chrono::duration_cast<std::chrono::seconds>(now - last_event_time);
        
        // Random windshear events for simulation (very low probability in normal conditions)
        std::bernoulli_distribution event_dist(0.001);  // 0.1% chance per update
        
        if (time_since_event.count() > 30 && event_dist(generator_)) {
            // Generate random windshear event
            std::uniform_int_distribution<int> severity_dist(1, 3);
            std::uniform_real_distribution<double> intensity_dist(10.0, 50.0);
            std::uniform_real_distribution<double> distance_dist(0.5, 5.0);
            std::bernoulli_distribution microburst_dist(0.2);  // 20% chance of microburst
            
            WindshearSeverity severity = static_cast<WindshearSeverity>(severity_dist(generator_));
            simulateWindshearEvent(severity, intensity_dist(generator_), 
                                 distance_dist(generator_), microburst_dist(generator_));
            
            last_event_time = now;
        } else if (current_windshear_data_.severity > WindshearSeverity::NO_WINDSHEAR) {
            // Gradually reduce windshear intensity over time
            current_windshear_data_.intensity_knots *= 0.99;
            current_windshear_data_.gradient_per_100ft *= 0.99;
            
            if (current_windshear_data_.intensity_knots < 5.0) {
                clearWindshear();
            }
        }
    }
    
    std::string name_;
    bool initialized_;
    bool valid_;
    WindshearData current_windshear_data_;
    std::chrono::steady_clock::time_point last_update_time_;
    
    // Random number generation for simulation
    mutable std::default_random_engine generator_;
};

} // namespace ap