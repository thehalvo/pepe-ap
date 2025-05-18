#ifndef MOCK_HARDWARE_INTERFACES_H
#define MOCK_HARDWARE_INTERFACES_H

#include <chrono>
#include <functional>
#include <memory>
#include <random>
#include <vector>

#include "ap_types.h"
#include "sensor_interface.h"
#include "control_laws.h"
#include "flight_control_computer.h"

namespace ap {
namespace test {

/**
 * @brief Mock Air Data Sensor with configurable failure modes and noise
 * 
 * This class implements the AirDataSensor interface and provides:
 * - Configurable sensor values
 * - Ability to simulate sensor failures
 * - Addition of noise/errors to test fault detection
 * - Custom delays to test timing requirements
 */
class MockAirDataSensor : public AirDataSensor {
public:
    MockAirDataSensor() : initialized_(false), valid_(true), fail_next_(false) {
        // Initialize with reasonable defaults
        data_.indicated_airspeed = 250.0;
        data_.calibrated_airspeed = 250.0;
        data_.true_airspeed = 250.0;
        data_.mach = 0.5;
        data_.pressure_altitude = 10000.0;
        data_.barometric_altitude = 10000.0;
        data_.vertical_speed = 0.0;
        data_.angle_of_attack = 5.0;
        data_.angle_of_sideslip = 0.0;
        data_.static_pressure = 1013.25;
        data_.dynamic_pressure = 300.0;
        data_.total_temperature = 15.0;
        data_.static_temperature = 5.0;
        data_.timestamp = std::chrono::system_clock::now();
    }

    bool initialize() override {
        initialized_ = true;
        return initialized_;
    }

    bool self_test() override {
        return valid_ && initialized_;
    }

    AirData read() override {
        // Simulate time delay if configured
        if (read_delay_ms_ > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(read_delay_ms_));
        }

        // Apply configured noise to all values if enabled
        if (noise_enabled_) {
            applyNoise();
        }

        // Simulate sensor failure if configured
        if (fail_next_) {
            valid_ = false;
            fail_next_ = false; // Reset fail flag after failure
        }

        // Update timestamp
        data_.timestamp = std::chrono::system_clock::now();
        
        return data_;
    }

    bool is_valid() const override {
        return valid_ && initialized_;
    }

    // Mock-specific configuration methods
    void setAirData(const AirData& data) {
        data_ = data;
    }

    void setIndividualValue(const std::string& parameter, double value) {
        if (parameter == "indicated_airspeed") data_.indicated_airspeed = value;
        else if (parameter == "calibrated_airspeed") data_.calibrated_airspeed = value;
        else if (parameter == "true_airspeed") data_.true_airspeed = value;
        else if (parameter == "mach") data_.mach = value;
        else if (parameter == "pressure_altitude") data_.pressure_altitude = value;
        else if (parameter == "barometric_altitude") data_.barometric_altitude = value;
        else if (parameter == "vertical_speed") data_.vertical_speed = value;
        else if (parameter == "angle_of_attack") data_.angle_of_attack = value;
        else if (parameter == "angle_of_sideslip") data_.angle_of_sideslip = value;
        else if (parameter == "static_pressure") data_.static_pressure = value;
        else if (parameter == "dynamic_pressure") data_.dynamic_pressure = value;
        else if (parameter == "total_temperature") data_.total_temperature = value;
        else if (parameter == "static_temperature") data_.static_temperature = value;
    }

    void simulateFailure() {
        fail_next_ = true;
    }

    void setValid(bool valid) {
        valid_ = valid;
    }

    void setInitialized(bool initialized) {
        initialized_ = initialized;
    }

    void enableNoise(bool enable, double magnitude = 0.02) {
        noise_enabled_ = enable;
        noise_magnitude_ = magnitude; // Default 2% noise
    }

    void setReadDelay(int delay_ms) {
        read_delay_ms_ = delay_ms;
    }

    // Set time drift to test data synchronization issues
    void setTimeDrift(int drift_ms) {
        time_drift_ms_ = drift_ms;
    }

    // Function to programmatically change a value over time
    void setDynamicParameter(const std::string& parameter, 
                           std::function<double(double current, double elapsed_sec)> update_func) {
        dynamic_updates_[parameter] = update_func;
        last_update_ = std::chrono::system_clock::now();
    }

    // Update dynamic parameters (call before read() to apply changes)
    void updateDynamicParameters() {
        auto now = std::chrono::system_clock::now();
        double elapsed = std::chrono::duration<double>(now - last_update_).count();
        
        for (const auto& update : dynamic_updates_) {
            const std::string& param = update.first;
            auto update_func = update.second;
            
            // Get current value
            double current_value = 0.0;
            if (param == "indicated_airspeed") current_value = data_.indicated_airspeed;
            else if (param == "calibrated_airspeed") current_value = data_.calibrated_airspeed;
            else if (param == "true_airspeed") current_value = data_.true_airspeed;
            else if (param == "mach") current_value = data_.mach;
            else if (param == "pressure_altitude") current_value = data_.pressure_altitude;
            else if (param == "barometric_altitude") current_value = data_.barometric_altitude;
            else if (param == "vertical_speed") current_value = data_.vertical_speed;
            else if (param == "angle_of_attack") current_value = data_.angle_of_attack;
            else if (param == "angle_of_sideslip") current_value = data_.angle_of_sideslip;
            else if (param == "static_pressure") current_value = data_.static_pressure;
            else if (param == "dynamic_pressure") current_value = data_.dynamic_pressure;
            else if (param == "total_temperature") current_value = data_.total_temperature;
            else if (param == "static_temperature") current_value = data_.static_temperature;
            
            // Update value
            double new_value = update_func(current_value, elapsed);
            setIndividualValue(param, new_value);
        }
        
        last_update_ = now;
    }

private:
    AirData data_;
    bool initialized_;
    bool valid_;
    bool fail_next_ = false;
    bool noise_enabled_ = false;
    double noise_magnitude_ = 0.02; // 2% noise by default
    int read_delay_ms_ = 0;
    int time_drift_ms_ = 0;
    std::map<std::string, std::function<double(double, double)>> dynamic_updates_;
    std::chrono::system_clock::time_point last_update_;
    
    std::random_device rd_;
    std::mt19937 gen_{rd_()};
    std::normal_distribution<> noise_dist_{0.0, 1.0};
    
    void applyNoise() {
        data_.indicated_airspeed *= (1.0 + noise_magnitude_ * noise_dist_(gen_));
        data_.calibrated_airspeed *= (1.0 + noise_magnitude_ * noise_dist_(gen_));
        data_.true_airspeed *= (1.0 + noise_magnitude_ * noise_dist_(gen_));
        data_.mach *= (1.0 + noise_magnitude_ * noise_dist_(gen_));
        data_.pressure_altitude *= (1.0 + noise_magnitude_ * noise_dist_(gen_));
        data_.barometric_altitude *= (1.0 + noise_magnitude_ * noise_dist_(gen_));
        data_.vertical_speed *= (1.0 + noise_magnitude_ * noise_dist_(gen_));
        data_.angle_of_attack *= (1.0 + noise_magnitude_ * noise_dist_(gen_));
        data_.angle_of_sideslip *= (1.0 + noise_magnitude_ * noise_dist_(gen_));
        data_.static_pressure *= (1.0 + noise_magnitude_ * noise_dist_(gen_));
        data_.dynamic_pressure *= (1.0 + noise_magnitude_ * noise_dist_(gen_));
        data_.total_temperature *= (1.0 + noise_magnitude_ * noise_dist_(gen_));
        data_.static_temperature *= (1.0 + noise_magnitude_ * noise_dist_(gen_));
    }
};

/**
 * @brief Mock Inertial Sensor with configurable failure modes and noise
 * 
 * This class implements the InertialSensor interface and provides:
 * - Configurable inertial values
 * - Ability to simulate sensor failures
 * - Addition of noise/errors to test fault detection
 * - Custom delays to test timing requirements
 */
class MockInertialSensor : public InertialSensor {
public:
    MockInertialSensor() : initialized_(false), valid_(true), fail_next_(false) {
        // Initialize with reasonable defaults
        data_.pitch = 0.0;
        data_.roll = 0.0;
        data_.yaw = 0.0;
        data_.pitch_rate = 0.0;
        data_.roll_rate = 0.0;
        data_.yaw_rate = 0.0;
        data_.x_acceleration = 0.0;
        data_.y_acceleration = 0.0;
        data_.z_acceleration = -9.81; // Default to 1g downward
        data_.latitude = 0.0;
        data_.longitude = 0.0;
        data_.ground_speed = 0.0;
        data_.ground_track = 0.0;
        data_.timestamp = std::chrono::system_clock::now();
    }

    bool initialize() override {
        initialized_ = true;
        return initialized_;
    }

    bool self_test() override {
        return valid_ && initialized_;
    }

    InertialData read() override {
        // Simulate time delay if configured
        if (read_delay_ms_ > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(read_delay_ms_));
        }

        // Apply configured noise to all values if enabled
        if (noise_enabled_) {
            applyNoise();
        }

        // Simulate sensor failure if configured
        if (fail_next_) {
            valid_ = false;
            fail_next_ = false; // Reset fail flag after failure
        }

        // Update timestamp
        data_.timestamp = std::chrono::system_clock::now();
        
        return data_;
    }

    bool is_valid() const override {
        return valid_ && initialized_;
    }

    // Mock-specific configuration methods
    void setInertialData(const InertialData& data) {
        data_ = data;
    }

    void setIndividualValue(const std::string& parameter, double value) {
        if (parameter == "pitch") data_.pitch = value;
        else if (parameter == "roll") data_.roll = value;
        else if (parameter == "yaw") data_.yaw = value;
        else if (parameter == "pitch_rate") data_.pitch_rate = value;
        else if (parameter == "roll_rate") data_.roll_rate = value;
        else if (parameter == "yaw_rate") data_.yaw_rate = value;
        else if (parameter == "x_acceleration") data_.x_acceleration = value;
        else if (parameter == "y_acceleration") data_.y_acceleration = value;
        else if (parameter == "z_acceleration") data_.z_acceleration = value;
        else if (parameter == "latitude") data_.latitude = value;
        else if (parameter == "longitude") data_.longitude = value;
        else if (parameter == "ground_speed") data_.ground_speed = value;
        else if (parameter == "ground_track") data_.ground_track = value;
    }

    void simulateFailure() {
        fail_next_ = true;
    }

    void setValid(bool valid) {
        valid_ = valid;
    }

    void setInitialized(bool initialized) {
        initialized_ = initialized;
    }

    void enableNoise(bool enable, double magnitude = 0.02) {
        noise_enabled_ = enable;
        noise_magnitude_ = magnitude; // Default 2% noise
    }

    void setReadDelay(int delay_ms) {
        read_delay_ms_ = delay_ms;
    }

    // Set time drift to test data synchronization issues
    void setTimeDrift(int drift_ms) {
        time_drift_ms_ = drift_ms;
    }

    // Function to programmatically change a value over time
    void setDynamicParameter(const std::string& parameter, 
                           std::function<double(double current, double elapsed_sec)> update_func) {
        dynamic_updates_[parameter] = update_func;
        last_update_ = std::chrono::system_clock::now();
    }

    // Update dynamic parameters (call before read() to apply changes)
    void updateDynamicParameters() {
        auto now = std::chrono::system_clock::now();
        double elapsed = std::chrono::duration<double>(now - last_update_).count();
        
        for (const auto& update : dynamic_updates_) {
            const std::string& param = update.first;
            auto update_func = update.second;
            
            // Get current value
            double current_value = 0.0;
            if (param == "pitch") current_value = data_.pitch;
            else if (param == "roll") current_value = data_.roll;
            else if (param == "yaw") current_value = data_.yaw;
            else if (param == "pitch_rate") current_value = data_.pitch_rate;
            else if (param == "roll_rate") current_value = data_.roll_rate;
            else if (param == "yaw_rate") current_value = data_.yaw_rate;
            else if (param == "x_acceleration") current_value = data_.x_acceleration;
            else if (param == "y_acceleration") current_value = data_.y_acceleration;
            else if (param == "z_acceleration") current_value = data_.z_acceleration;
            else if (param == "latitude") current_value = data_.latitude;
            else if (param == "longitude") current_value = data_.longitude;
            else if (param == "ground_speed") current_value = data_.ground_speed;
            else if (param == "ground_track") current_value = data_.ground_track;
            
            // Update value
            double new_value = update_func(current_value, elapsed);
            setIndividualValue(param, new_value);
        }
        
        last_update_ = now;
    }

private:
    InertialData data_;
    bool initialized_;
    bool valid_;
    bool fail_next_ = false;
    bool noise_enabled_ = false;
    double noise_magnitude_ = 0.02; // 2% noise by default
    int read_delay_ms_ = 0;
    int time_drift_ms_ = 0;
    std::map<std::string, std::function<double(double, double)>> dynamic_updates_;
    std::chrono::system_clock::time_point last_update_;
    
    std::random_device rd_;
    std::mt19937 gen_{rd_()};
    std::normal_distribution<> noise_dist_{0.0, 1.0};
    
    void applyNoise() {
        data_.pitch += noise_magnitude_ * noise_dist_(gen_) * 5.0; // 5 degrees max noise
        data_.roll += noise_magnitude_ * noise_dist_(gen_) * 5.0;
        data_.yaw += noise_magnitude_ * noise_dist_(gen_) * 5.0;
        data_.pitch_rate += noise_magnitude_ * noise_dist_(gen_) * 2.0; // 2 deg/sec max noise
        data_.roll_rate += noise_magnitude_ * noise_dist_(gen_) * 2.0;
        data_.yaw_rate += noise_magnitude_ * noise_dist_(gen_) * 2.0;
        data_.x_acceleration += noise_magnitude_ * noise_dist_(gen_) * 0.5; // 0.5 m/s^2 max noise
        data_.y_acceleration += noise_magnitude_ * noise_dist_(gen_) * 0.5;
        data_.z_acceleration += noise_magnitude_ * noise_dist_(gen_) * 0.5;
        data_.latitude += noise_magnitude_ * noise_dist_(gen_) * 0.0001; // Small position noise
        data_.longitude += noise_magnitude_ * noise_dist_(gen_) * 0.0001;
        data_.ground_speed += noise_magnitude_ * noise_dist_(gen_) * 3.0; // 3 knots max noise
        data_.ground_track += noise_magnitude_ * noise_dist_(gen_) * 2.0; // 2 degrees max noise
    }
};

/**
 * @brief Mock Control Surface Actuator
 * 
 * This class simulates control surface actuators for testing:
 * - Simulated position feedback
 * - Configurable actuator dynamics (rate limits, delays)
 * - Failure modes (stuck, runaway, slow response)
 */
class MockControlSurfaceActuator {
public:
    enum class ActuatorType {
        ELEVATOR,
        AILERON,
        RUDDER,
        FLAP,
        SPOILER,
        STABILIZER
    };

    enum class FailureMode {
        NONE,
        STUCK,     // Actuator doesn't move
        RUNAWAY,   // Actuator moves to limit
        SLOW,      // Actuator moves slower than commanded
        NOISY,     // Position feedback has noise
        BIAS       // Position feedback has constant bias
    };

    MockControlSurfaceActuator(ActuatorType type) 
        : type_(type), 
          current_position_(0.0),
          commanded_position_(0.0),
          rate_limit_(30.0),  // 30 degrees per second default
          time_constant_(0.1), // 100ms time constant
          failure_mode_(FailureMode::NONE),
          position_limit_min_(-30.0),
          position_limit_max_(30.0),
          actuation_delay_ms_(0),
          is_valid_(true) {
        
        // Set appropriate limits based on actuator type
        switch (type) {
            case ActuatorType::ELEVATOR:
                position_limit_min_ = -25.0;
                position_limit_max_ = 25.0;
                break;
            case ActuatorType::AILERON:
                position_limit_min_ = -30.0;
                position_limit_max_ = 30.0;
                break;
            case ActuatorType::RUDDER:
                position_limit_min_ = -30.0;
                position_limit_max_ = 30.0;
                break;
            case ActuatorType::FLAP:
                position_limit_min_ = 0.0;
                position_limit_max_ = 40.0;
                break;
            case ActuatorType::SPOILER:
                position_limit_min_ = 0.0;
                position_limit_max_ = 60.0;
                break;
            case ActuatorType::STABILIZER:
                position_limit_min_ = -12.0;
                position_limit_max_ = 4.0;
                break;
        }
        
        last_update_ = std::chrono::system_clock::now();
    }

    // Command a new position
    void setCommandedPosition(double position) {
        if (actuation_delay_ms_ > 0) {
            // Store command for delayed processing
            delayed_commands_.push_back({
                std::chrono::system_clock::now() + std::chrono::milliseconds(actuation_delay_ms_),
                position
            });
        } else {
            commanded_position_ = position;
        }
    }

    // Process any delayed commands and update current position based on dynamics
    void update() {
        auto now = std::chrono::system_clock::now();
        
        // Process delayed commands that are now ready
        if (!delayed_commands_.empty()) {
            auto it = delayed_commands_.begin();
            while (it != delayed_commands_.end() && it->first <= now) {
                commanded_position_ = it->second;
                it = delayed_commands_.erase(it);
            }
        }
        
        // Calculate time delta since last update
        double dt = std::chrono::duration<double>(now - last_update_).count();
        if (dt <= 0.0) return;
        
        // Apply failure modes
        switch (failure_mode_) {
            case FailureMode::NONE:
                // Normal operation
                break;
            case FailureMode::STUCK:
                // Do nothing - position doesn't change
                return;
            case FailureMode::RUNAWAY:
                // Move toward max limit
                commanded_position_ = position_limit_max_;
                break;
            case FailureMode::SLOW:
                // Continue but will be slower due to reduced rate limit
                break;
            case FailureMode::NOISY:
            case FailureMode::BIAS:
                // These affect position feedback, not actual movement
                break;
        }
        
        // Determine direction and max change based on rate limit
        double error = commanded_position_ - current_position_;
        double max_change = rate_limit_ * dt;
        
        // Apply dynamics (simulate actuator response with simple time constant)
        double change;
        if (std::abs(error) <= max_change) {
            // Can reach commanded position within rate limit
            change = error * (1.0 - std::exp(-dt / time_constant_));
        } else {
            // Rate limited
            change = (error > 0 ? 1 : -1) * max_change;
        }
        
        current_position_ += change;
        
        // Enforce position limits
        current_position_ = std::max(position_limit_min_, std::min(position_limit_max_, current_position_));
        
        last_update_ = now;
    }

    // Get the current position (with any feedback errors applied)
    double getCurrentPosition() const {
        if (!is_valid_) return 0.0;
        
        double position = current_position_;
        
        // Apply feedback errors based on failure mode
        switch (failure_mode_) {
            case FailureMode::NOISY:
                position += noise_magnitude_ * noise_dist_(gen_);
                break;
            case FailureMode::BIAS:
                position += position_bias_;
                break;
            default:
                break;
        }
        
        return position;
    }

    // Configuration methods
    void setRateLimit(double degrees_per_second) {
        rate_limit_ = degrees_per_second;
    }
    
    void setTimeConstant(double seconds) {
        time_constant_ = seconds;
    }
    
    void setPositionLimits(double min_degrees, double max_degrees) {
        position_limit_min_ = min_degrees;
        position_limit_max_ = max_degrees;
    }
    
    void setActuationDelay(int delay_ms) {
        actuation_delay_ms_ = delay_ms;
    }
    
    void setFailureMode(FailureMode mode) {
        failure_mode_ = mode;
    }
    
    void setValid(bool valid) {
        is_valid_ = valid;
    }
    
    void setPositionBias(double bias) {
        position_bias_ = bias;
    }
    
    void setNoiseMagnitude(double magnitude) {
        noise_magnitude_ = magnitude;
    }

    // Reset to default state
    void reset() {
        current_position_ = 0.0;
        commanded_position_ = 0.0;
        failure_mode_ = FailureMode::NONE;
        is_valid_ = true;
        delayed_commands_.clear();
        last_update_ = std::chrono::system_clock::now();
    }

private:
    ActuatorType type_;
    double current_position_;
    double commanded_position_;
    double rate_limit_;
    double time_constant_;
    FailureMode failure_mode_;
    double position_limit_min_;
    double position_limit_max_;
    int actuation_delay_ms_;
    bool is_valid_;
    double position_bias_ = 0.0;
    double noise_magnitude_ = 1.0;
    
    std::vector<std::pair<std::chrono::system_clock::time_point, double>> delayed_commands_;
    std::chrono::system_clock::time_point last_update_;
    
    mutable std::random_device rd_;
    mutable std::mt19937 gen_{rd_()};
    mutable std::normal_distribution<> noise_dist_{0.0, 1.0};
};

/**
 * @brief Mock Flight Control Computer for testing
 * 
 * This class simulates a flight control computer interface for testing:
 * - Simulated control law outputs
 * - Configurable processing delays
 * - Fault injection capabilities
 */
class MockFlightControlComputer : public FlightControlComputer {
public:
    MockFlightControlComputer() 
        : initialized_(false), 
          valid_(true), 
          elevator_actuator_(MockControlSurfaceActuator::ActuatorType::ELEVATOR),
          aileron_actuator_(MockControlSurfaceActuator::ActuatorType::AILERON),
          rudder_actuator_(MockControlSurfaceActuator::ActuatorType::RUDDER) {
        
        // Set default processing delay
        processing_delay_ms_ = 0;
        
        // Initialize controls to neutral
        current_commands_.elevator_command = 0.0;
        current_commands_.aileron_command = 0.0;
        current_commands_.rudder_command = 0.0;
        current_commands_.throttle_command = 0.0;
        
        // Initialize operating mode
        current_mode_ = OperatingMode::NORMAL;
    }

    bool initialize() override {
        initialized_ = true;
        return initialized_;
    }

    bool self_test() override {
        return valid_ && initialized_;
    }

    ControlCommands compute_control_commands(
        const AirData& air_data, 
        const InertialData& inertial_data,
        const AutopilotCommands& autopilot_commands) override {
        
        // Simulate processing delay if configured
        if (processing_delay_ms_ > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(processing_delay_ms_));
        }
        
        // Apply the computation logic (based on active mode and autopilot commands)
        // In a real implementation, this would run control laws based on active modes
        if (!valid_) {
            // Return last commands if FCC is invalid
            return current_commands_;
        }
        
        // Process based on operating mode
        switch (current_mode_) {
            case OperatingMode::NORMAL:
                processNormalMode(air_data, inertial_data, autopilot_commands);
                break;
            case OperatingMode::DEGRADED:
                processDegradedMode(air_data, inertial_data, autopilot_commands);
                break;
            case OperatingMode::DIRECT:
                processDirectMode(air_data, inertial_data, autopilot_commands);
                break;
        }
        
        // Update actuator models to simulate mechanical responses
        elevator_actuator_.setCommandedPosition(current_commands_.elevator_command);
        aileron_actuator_.setCommandedPosition(current_commands_.aileron_command);
        rudder_actuator_.setCommandedPosition(current_commands_.rudder_command);
        
        elevator_actuator_.update();
        aileron_actuator_.update();
        rudder_actuator_.update();
        
        // Update timestamp
        current_commands_.timestamp = std::chrono::system_clock::now();
        
        return current_commands_;
    }

    bool is_valid() const override {
        return valid_ && initialized_;
    }

    OperatingMode get_current_mode() const override {
        return current_mode_;
    }

    // Mock-specific configuration methods
    void setOperatingMode(OperatingMode mode) {
        current_mode_ = mode;
    }
    
    void setValid(bool valid) {
        valid_ = valid;
    }
    
    void setInitialized(bool initialized) {
        initialized_ = initialized;
    }
    
    void setProcessingDelay(int delay_ms) {
        processing_delay_ms_ = delay_ms;
    }
    
    void setDirectCommands(double elevator, double aileron, double rudder, double throttle) {
        direct_commands_.elevator_command = elevator;
        direct_commands_.aileron_command = aileron;
        direct_commands_.rudder_command = rudder;
        direct_commands_.throttle_command = throttle;
    }
    
    // Access to simulated actuators
    MockControlSurfaceActuator& getElevatorActuator() { 
        return elevator_actuator_; 
    }
    
    MockControlSurfaceActuator& getAileronActuator() { 
        return aileron_actuator_; 
    }
    
    MockControlSurfaceActuator& getRudderActuator() { 
        return rudder_actuator_; 
    }
    
    // Inject faults for testing
    void injectFault(const std::string& component, const std::string& fault_type) {
        if (component == "elevator") {
            if (fault_type == "stuck") {
                elevator_actuator_.setFailureMode(MockControlSurfaceActuator::FailureMode::STUCK);
            } else if (fault_type == "runaway") {
                elevator_actuator_.setFailureMode(MockControlSurfaceActuator::FailureMode::RUNAWAY);
            } else if (fault_type == "slow") {
                elevator_actuator_.setFailureMode(MockControlSurfaceActuator::FailureMode::SLOW);
            }
        } else if (component == "aileron") {
            if (fault_type == "stuck") {
                aileron_actuator_.setFailureMode(MockControlSurfaceActuator::FailureMode::STUCK);
            } else if (fault_type == "runaway") {
                aileron_actuator_.setFailureMode(MockControlSurfaceActuator::FailureMode::RUNAWAY);
            } else if (fault_type == "slow") {
                aileron_actuator_.setFailureMode(MockControlSurfaceActuator::FailureMode::SLOW);
            }
        } else if (component == "rudder") {
            if (fault_type == "stuck") {
                rudder_actuator_.setFailureMode(MockControlSurfaceActuator::FailureMode::STUCK);
            } else if (fault_type == "runaway") {
                rudder_actuator_.setFailureMode(MockControlSurfaceActuator::FailureMode::RUNAWAY);
            } else if (fault_type == "slow") {
                rudder_actuator_.setFailureMode(MockControlSurfaceActuator::FailureMode::SLOW);
            }
        } else if (component == "fcc") {
            if (fault_type == "invalid") {
                valid_ = false;
            } else if (fault_type == "degraded") {
                current_mode_ = OperatingMode::DEGRADED;
            }
        }
    }
    
    // Clear all faults
    void clearFaults() {
        elevator_actuator_.setFailureMode(MockControlSurfaceActuator::FailureMode::NONE);
        aileron_actuator_.setFailureMode(MockControlSurfaceActuator::FailureMode::NONE);
        rudder_actuator_.setFailureMode(MockControlSurfaceActuator::FailureMode::NONE);
        valid_ = true;
        current_mode_ = OperatingMode::NORMAL;
    }

private:
    bool initialized_;
    bool valid_;
    OperatingMode current_mode_;
    ControlCommands current_commands_;
    ControlCommands direct_commands_;
    int processing_delay_ms_;
    
    // Actuator models
    MockControlSurfaceActuator elevator_actuator_;
    MockControlSurfaceActuator aileron_actuator_;
    MockControlSurfaceActuator rudder_actuator_;
    
    // Basic control modes for testing
    void processNormalMode(
        const AirData& air_data, 
        const InertialData& inertial_data,
        const AutopilotCommands& autopilot_commands) {
        
        // In normal mode, interpret autopilot commands according to active modes
        
        // Pitch control (based on altitude or pitch targets)
        if (autopilot_commands.altitude_mode_active) {
            // Simple proportional control for altitude hold
            double altitude_error = autopilot_commands.target_altitude - air_data.pressure_altitude;
            double vertical_speed_command = altitude_error * 0.1; // Simple proportional gain
            vertical_speed_command = std::max(-1000.0, std::min(1000.0, vertical_speed_command)); // Limit rate of climb/descent
            
            // Convert vertical speed command to pitch
            double pitch_command = vertical_speed_command * 0.01; // Simple proportional relationship
            pitch_command = std::max(-10.0, std::min(15.0, pitch_command)); // Limit pitch range
            
            // Compute elevator command based on pitch error
            double pitch_error = pitch_command - inertial_data.pitch;
            current_commands_.elevator_command = pitch_error * 0.5; // Simple proportional gain
        } else if (autopilot_commands.pitch_mode_active) {
            // Direct pitch control
            double pitch_error = autopilot_commands.target_pitch - inertial_data.pitch;
            current_commands_.elevator_command = pitch_error * 0.5; // Simple proportional gain
        }
        
        // Roll control (based on heading or roll targets)
        if (autopilot_commands.heading_mode_active) {
            // Compute heading error (accounting for 0/360 crossover)
            double heading_error = autopilot_commands.target_heading - inertial_data.yaw;
            if (heading_error > 180.0) heading_error -= 360.0;
            if (heading_error < -180.0) heading_error += 360.0;
            
            // Convert to roll command (standard rate turn ~3 deg/sec)
            double roll_command = heading_error * 0.1; // Simple proportional gain
            roll_command = std::max(-30.0, std::min(30.0, roll_command)); // Limit bank angle
            
            // Compute aileron command based on roll error
            double roll_error = roll_command - inertial_data.roll;
            current_commands_.aileron_command = roll_error * 0.5; // Simple proportional gain
        } else if (autopilot_commands.roll_mode_active) {
            // Direct roll control
            double roll_error = autopilot_commands.target_roll - inertial_data.roll;
            current_commands_.aileron_command = roll_error * 0.5; // Simple proportional gain
        }
        
        // Yaw damping (always active in normal mode)
        current_commands_.rudder_command = -inertial_data.yaw_rate * 2.0; // Simple yaw damping
        
        // Throttle control
        if (autopilot_commands.speed_mode_active) {
            double speed_error = autopilot_commands.target_speed - air_data.indicated_airspeed;
            current_commands_.throttle_command += speed_error * 0.01; // Slow integration
            current_commands_.throttle_command = std::max(0.0, std::min(1.0, current_commands_.throttle_command)); // Limit
        }
        
        // Apply command limits
        current_commands_.elevator_command = std::max(-25.0, std::min(25.0, current_commands_.elevator_command));
        current_commands_.aileron_command = std::max(-30.0, std::min(30.0, current_commands_.aileron_command));
        current_commands_.rudder_command = std::max(-30.0, std::min(30.0, current_commands_.rudder_command));
    }
    
    void processDegradedMode(
        const AirData& air_data, 
        const InertialData& inertial_data,
        const AutopilotCommands& autopilot_commands) {
        
        // Simplified control laws for degraded mode
        // Only basic stability augmentation
        
        // Simple pitch damping
        current_commands_.elevator_command = -inertial_data.pitch_rate * 1.0;
        
        // Simple roll damping
        current_commands_.aileron_command = -inertial_data.roll_rate * 1.0;
        
        // Simple yaw damping
        current_commands_.rudder_command = -inertial_data.yaw_rate * 1.0;
        
        // Maintain current throttle
    }
    
    void processDirectMode(
        const AirData& air_data, 
        const InertialData& inertial_data,
        const AutopilotCommands& autopilot_commands) {
        
        // In direct mode, just pass through the direct commands
        current_commands_ = direct_commands_;
    }
};

/**
 * @brief Mock hardware timing source for testing
 * 
 * Allows configuration of timing behaviors:
 * - Consistent timing
 * - Jitter simulation
 * - Clock drift simulation
 */
class MockTimingSource {
public:
    MockTimingSource(double nominal_hz = 50.0) 
        : nominal_interval_us_(1000000.0 / nominal_hz),
          jitter_enabled_(false),
          jitter_magnitude_us_(0),
          drift_enabled_(false),
          drift_rate_ppm_(0),
          cumulative_drift_us_(0),
          last_update_time_(std::chrono::steady_clock::now()) {
    }

    // Wait until next tick is due (accounts for processing time)
    void waitForNextTick() {
        auto now = std::chrono::steady_clock::now();
        auto elapsed = now - last_tick_time_;
        int64_t elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count();
        
        // Calculate next interval with optional jitter and drift
        int64_t next_interval_us = nominal_interval_us_;
        
        if (jitter_enabled_) {
            // Add random jitter
            std::uniform_int_distribution<int64_t> jitter_dist(-jitter_magnitude_us_, jitter_magnitude_us_);
            next_interval_us += jitter_dist(gen_);
        }
        
        if (drift_enabled_) {
            // Apply clock drift (ppm = parts per million)
            auto time_since_update = now - last_update_time_;
            int64_t update_elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(time_since_update).count();
            
            // Calculate drift for this period
            double drift_for_period = update_elapsed_us * (drift_rate_ppm_ / 1000000.0);
            
            // Accumulate drift
            cumulative_drift_us_ += drift_for_period;
            
            // Apply accumulated drift to interval
            next_interval_us += static_cast<int64_t>(cumulative_drift_us_);
            
            // Reset update time
            last_update_time_ = now;
        }
        
        // Ensure interval is at least 1000us (1ms) to prevent excessive CPU usage
        next_interval_us = std::max<int64_t>(next_interval_us, 1000);
        
        // Calculate how long to wait
        int64_t wait_time_us = next_interval_us - elapsed_us;
        
        // Only wait if we haven't already exceeded the interval
        if (wait_time_us > 0) {
            std::this_thread::sleep_for(std::chrono::microseconds(wait_time_us));
        }
        
        // Update last tick time
        last_tick_time_ = std::chrono::steady_clock::now();
    }

    // Reset the timing source
    void reset() {
        last_tick_time_ = std::chrono::steady_clock::now();
        last_update_time_ = last_tick_time_;
        cumulative_drift_us_ = 0;
    }

    // Configuration methods
    void setFrequency(double hz) {
        nominal_interval_us_ = 1000000.0 / hz;
    }
    
    void enableJitter(bool enable, int64_t magnitude_us = 500) {
        jitter_enabled_ = enable;
        jitter_magnitude_us_ = magnitude_us;
    }
    
    void enableDrift(bool enable, double drift_rate_ppm = 100.0) {
        drift_enabled_ = enable;
        drift_rate_ppm_ = drift_rate_ppm;
    }

private:
    double nominal_interval_us_;
    bool jitter_enabled_;
    int64_t jitter_magnitude_us_;
    bool drift_enabled_;
    double drift_rate_ppm_;
    double cumulative_drift_us_;
    
    std::chrono::steady_clock::time_point last_tick_time_{std::chrono::steady_clock::now()};
    std::chrono::steady_clock::time_point last_update_time_;
    
    std::random_device rd_;
    std::mt19937 gen_{rd_()};
};

/**
 * @brief Factory for creating mock hardware components
 * 
 * Provides a centralized way to create and configure mock hardware components
 */
class MockHardwareFactory {
public:
    // Create a mock air data sensor
    static std::shared_ptr<MockAirDataSensor> createMockAirDataSensor(const std::string& config = "normal") {
        auto sensor = std::make_shared<MockAirDataSensor>();
        
        if (config == "normal") {
            // Default configuration - already set
        } else if (config == "approaching_stall") {
            AirData data;
            data.indicated_airspeed = 120.0;   // Low airspeed
            data.calibrated_airspeed = 120.0;
            data.true_airspeed = 120.0;
            data.angle_of_attack = 14.0;       // High AOA
            data.pressure_altitude = 10000.0;
            sensor->setAirData(data);
        } else if (config == "overspeed") {
            AirData data;
            data.indicated_airspeed = 350.0;   // High airspeed
            data.calibrated_airspeed = 350.0;
            data.true_airspeed = 350.0;
            data.mach = 0.85;                  // High Mach
            data.angle_of_attack = 2.0;        // Low AOA
            data.pressure_altitude = 30000.0;
            sensor->setAirData(data);
        } else if (config == "invalid") {
            sensor->setValid(false);
        } else if (config == "noisy") {
            sensor->enableNoise(true, 0.05);   // 5% noise
        }
        
        return sensor;
    }
    
    // Create a mock inertial sensor
    static std::shared_ptr<MockInertialSensor> createMockInertialSensor(const std::string& config = "normal") {
        auto sensor = std::make_shared<MockInertialSensor>();
        
        if (config == "normal") {
            // Default configuration - already set
        } else if (config == "excessive_bank") {
            InertialData data;
            data.roll = 45.0;                 // High bank angle
            data.roll_rate = 5.0;             // Rolling rate
            data.pitch = 5.0;
            data.yaw = 180.0;
            sensor->setInertialData(data);
        } else if (config == "excessive_pitch") {
            InertialData data;
            data.pitch = 25.0;                // High pitch angle
            data.pitch_rate = 3.0;            // Pitching rate
            data.roll = 0.0;
            data.yaw = 180.0;
            sensor->setInertialData(data);
        } else if (config == "invalid") {
            sensor->setValid(false);
        } else if (config == "noisy") {
            sensor->enableNoise(true, 0.05);  // 5% noise
        }
        
        return sensor;
    }
    
    // Create a mock flight control computer
    static std::shared_ptr<MockFlightControlComputer> createMockFlightControlComputer(
            const std::string& config = "normal") {
        auto fcc = std::make_shared<MockFlightControlComputer>();
        
        if (config == "normal") {
            // Default configuration - already set
        } else if (config == "degraded") {
            fcc->setOperatingMode(FlightControlComputer::OperatingMode::DEGRADED);
        } else if (config == "direct") {
            fcc->setOperatingMode(FlightControlComputer::OperatingMode::DIRECT);
        } else if (config == "invalid") {
            fcc->setValid(false);
        } else if (config == "slow") {
            fcc->setProcessingDelay(30);  // 30ms processing delay (exceeds 20ms requirement)
        }
        
        return fcc;
    }
    
    // Create a mock timing source
    static std::shared_ptr<MockTimingSource> createMockTimingSource(double frequency = 50.0) {
        return std::make_shared<MockTimingSource>(frequency);
    }
    
    // Create preconfigured test scenarios
    static void configureForNormalFlight(
            std::shared_ptr<MockAirDataSensor> air_sensor,
            std::shared_ptr<MockInertialSensor> inertial_sensor,
            std::shared_ptr<MockFlightControlComputer> fcc) {
        
        // Set air data for normal cruise
        AirData air_data;
        air_data.indicated_airspeed = 250.0;
        air_data.calibrated_airspeed = 250.0;
        air_data.true_airspeed = 250.0;
        air_data.mach = 0.5;
        air_data.pressure_altitude = 20000.0;
        air_data.barometric_altitude = 20000.0;
        air_data.vertical_speed = 0.0;
        air_data.angle_of_attack = 5.0;
        air_data.angle_of_sideslip = 0.0;
        air_sensor->setAirData(air_data);
        
        // Set inertial data for normal cruise
        InertialData inertial_data;
        inertial_data.pitch = 5.0;
        inertial_data.roll = 0.0;
        inertial_data.yaw = 90.0;  // East heading
        inertial_data.pitch_rate = 0.0;
        inertial_data.roll_rate = 0.0;
        inertial_data.yaw_rate = 0.0;
        inertial_data.x_acceleration = 0.0;
        inertial_data.y_acceleration = 0.0;
        inertial_data.z_acceleration = -9.81;  // 1g downward
        inertial_data.ground_speed = 250.0;
        inertial_data.ground_track = 90.0;  // East
        inertial_sensor->setInertialData(inertial_data);
        
        // Configure FCC for normal operation
        fcc->setOperatingMode(FlightControlComputer::OperatingMode::NORMAL);
        fcc->setValid(true);
        fcc->getElevatorActuator().setFailureMode(MockControlSurfaceActuator::FailureMode::NONE);
        fcc->getAileronActuator().setFailureMode(MockControlSurfaceActuator::FailureMode::NONE);
        fcc->getRudderActuator().setFailureMode(MockControlSurfaceActuator::FailureMode::NONE);
    }
    
    static void configureForApproachToStall(
            std::shared_ptr<MockAirDataSensor> air_sensor,
            std::shared_ptr<MockInertialSensor> inertial_sensor,
            std::shared_ptr<MockFlightControlComputer> fcc) {
        
        // Set air data for approach to stall
        AirData air_data;
        air_data.indicated_airspeed = 120.0;   // Low airspeed
        air_data.calibrated_airspeed = 120.0;
        air_data.true_airspeed = 120.0;
        air_data.mach = 0.3;
        air_data.pressure_altitude = 15000.0;
        air_data.barometric_altitude = 15000.0;
        air_data.vertical_speed = -500.0;     // Descending
        air_data.angle_of_attack = 14.0;      // High AOA
        air_data.angle_of_sideslip = 2.0;     // Some sideslip
        air_sensor->setAirData(air_data);
        
        // Set inertial data for approach to stall
        InertialData inertial_data;
        inertial_data.pitch = 15.0;           // High pitch attitude
        inertial_data.roll = 5.0;             // Slight bank
        inertial_data.yaw = 180.0;            // South heading
        inertial_data.pitch_rate = 1.0;       // Pitch increasing
        inertial_data.roll_rate = 0.5;        // Slight roll
        inertial_data.yaw_rate = 0.5;         // Slight yaw
        inertial_data.x_acceleration = -0.5;  // Decelerating
        inertial_data.y_acceleration = 0.2;
        inertial_data.z_acceleration = -9.5;  // Less than 1g
        inertial_data.ground_speed = 120.0;
        inertial_data.ground_track = 180.0;   // South
        inertial_sensor->setInertialData(inertial_data);
        
        // FCC remains in normal mode to test stall protection
        fcc->setOperatingMode(FlightControlComputer::OperatingMode::NORMAL);
        fcc->setValid(true);
    }
    
    static void configureForSensorFailure(
            std::shared_ptr<MockAirDataSensor> air_sensor,
            std::shared_ptr<MockInertialSensor> inertial_sensor,
            std::shared_ptr<MockFlightControlComputer> fcc) {
        
        // Configure for normal flight first
        configureForNormalFlight(air_sensor, inertial_sensor, fcc);
        
        // Then invalidate the air data sensor
        air_sensor->setValid(false);
        
        // FCC should detect this and possibly degrade
    }
    
    static void configureForActuatorFailure(
            std::shared_ptr<MockAirDataSensor> air_sensor,
            std::shared_ptr<MockInertialSensor> inertial_sensor,
            std::shared_ptr<MockFlightControlComputer> fcc) {
        
        // Configure for normal flight first
        configureForNormalFlight(air_sensor, inertial_sensor, fcc);
        
        // Inject an actuator failure (elevator stuck)
        fcc->getElevatorActuator().setFailureMode(MockControlSurfaceActuator::FailureMode::STUCK);
        
        // FCC should detect this and possibly degrade or compensate
    }
};

}  // namespace test
}  // namespace ap

#endif // MOCK_HARDWARE_INTERFACES_H