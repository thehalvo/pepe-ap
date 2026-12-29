#ifndef ACTUATOR_INTERFACE_H
#define ACTUATOR_INTERFACE_H

#include "ap_types.h"
#include "certification.h"
#include "actuator_type.h"
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <functional>
#include <map>
#include <vector>

namespace autopilot {
namespace hal {
class StickPusherMotorHAL;
class StickShakerMotorHAL;
}
}

namespace ap {

/**
 * @brief Bus types for actuator communication
 */
enum class BusType {
    ARINC429,
    ARINC664,
    MIL_STD_1553,
    CAN_AEROSPACE,
    DISCRETE_IO,
    ANALOG,
    CUSTOM
};

/**
 * @brief Actuator health status
 */
enum class ActuatorHealth {
    HEALTHY,           // Actuator is functioning normally
    DEGRADED,          // Actuator has reduced performance
    FAILED,            // Actuator has failed
    UNKNOWN            // Health status unknown
};

/**
 * @brief Actuator command structure
 */
struct ActuatorCommand {
    double position;                  // Commanded position (-1.0 to 1.0 or degrees)
    double rate;                      // Commanded rate (units/second)
    std::optional<double> rate_limit;  // Aircraft limit in the same units as rate
    double force;                     // Normalized force command for actuators using normalized force control
    bool engage;                      // Engage/disengage command
    std::chrono::steady_clock::time_point timestamp;
    // Physical drivers must discard an expired command before bus transmission.
    TimePoint valid_until = TimePoint::max();
    
    ActuatorCommand() 
        : position(0.0), rate(0.0), force(0.0), engage(false),
          timestamp(std::chrono::steady_clock::now()) {}
};

/**
 * @brief Actuator feedback status
 */
struct ActuatorStatus {
    double actual_position;           // Actual position feedback
    double actual_rate;               // Actual rate feedback
    double actual_force;              // Actual force/torque feedback
    double temperature_celsius;       // Actuator temperature
    double current_amps;              // Current draw
    ActuatorHealth health;            // Health status
    bool position_valid;              // Position feedback valid
    bool rate_valid;                  // Rate feedback valid
    bool force_valid;                 // Force feedback valid
    uint32_t fault_code;              // Fault code if any
    std::chrono::steady_clock::time_point timestamp;
    
    ActuatorStatus()
        : actual_position(0.0), actual_rate(0.0), actual_force(0.0),
          temperature_celsius(20.0), current_amps(0.0),
          health(ActuatorHealth::HEALTHY),
          position_valid(true), rate_valid(true), force_valid(true),
          fault_code(0),
          timestamp(std::chrono::steady_clock::now()) {}
};

/**
 * @brief Actuator configuration parameters
 */
struct ActuatorConfig {
    std::string actuator_id;          // Unique actuator identifier
    std::string bus_device;           // Physical or simulated bus device
    ActuatorType type;                // Type of actuator
    BusType bus_type;                 // Communication bus type
    uint32_t channel_number;          // Channel or address number
    
    // Physical limits
    double min_position;              // Minimum position
    double max_position;              // Maximum position
    double max_rate;                  // Maximum rate (units/second)
    double max_force;                 // Maximum force/torque
    double deadband;                  // Command deadband
    
    // Control parameters
    double update_rate_hz;            // Update rate in Hz
    double feedback_rate_hz;          // Feedback rate in Hz
    bool redundant_channel;           // Has redundant channel
    uint32_t redundant_channel_num;   // Redundant channel number
    
    // Safety parameters
    double position_tolerance;        // Position error tolerance
    double rate_tolerance;            // Rate error tolerance
    double max_temperature_celsius;   // Maximum operating temperature
    double max_current_amps;          // Maximum current draw
    
    ActuatorConfig()
        : type(ActuatorType::CUSTOM),
          bus_type(BusType::CUSTOM),
          channel_number(0),
          min_position(-1.0),
          max_position(1.0),
          max_rate(1.0),
          max_force(1.0),
          deadband(0.01),
          update_rate_hz(50.0),
          feedback_rate_hz(50.0),
          redundant_channel(false),
          redundant_channel_num(0),
          position_tolerance(0.05),
          rate_tolerance(0.1),
          max_temperature_celsius(85.0),
          max_current_amps(10.0) {}
};

/**
 * @brief Runtime identity reported by a physical actuator driver
 *
 * These values must come from the initialized hardware interface. Configuration
 * labels alone do not establish independent physical actuator paths.
 */
struct ActuatorHardwareIdentity {
    bool verified = false;
    std::string actuator_serial_number;
    std::string controller_serial_number;
    std::string power_source_serial_number;
    std::string io_board_serial_number;
    std::string isolation_domain;
    bool enforces_command_deadline = false;

    bool sharesResourcesWith(const ActuatorHardwareIdentity& other) const {
        return actuator_serial_number == other.actuator_serial_number ||
               controller_serial_number == other.controller_serial_number ||
               power_source_serial_number == other.power_source_serial_number ||
               io_board_serial_number == other.io_board_serial_number ||
               isolation_domain == other.isolation_domain;
    }
};

/**
 * @brief Force feedback characteristics for control feel
 */
struct ForceGradient {
    // Force vs deflection curve points
    struct ForcePoint {
        double position;      // Control position (-1.0 to 1.0)
        double force;         // Force at this position (0.0 to 1.0)
    };
    
    std::vector<ForcePoint> gradient_curve;    // Force gradient curve
    double damping_coefficient;                 // Velocity damping
    double centering_force;                     // Centering spring force
    double breakout_force;                      // Initial breakout force
    
    // Stall-related force feedback
    double stall_warning_force_increase;        // Force increase factor during stall warning
    double stall_buffet_amplitude;              // Buffet amplitude (0.0 to 1.0)
    double stall_buffet_frequency_hz;           // Buffet frequency
    
    ForceGradient()
        : damping_coefficient(0.1),
          centering_force(0.2),
          breakout_force(0.05),
          stall_warning_force_increase(1.5),
          stall_buffet_amplitude(0.0),
          stall_buffet_frequency_hz(5.0) {
        // Default linear force gradient
        gradient_curve = {
            {-1.0, 1.0},
            {0.0, 0.0},
            {1.0, 1.0}
        };
    }
};

/**
 * @brief Base class for actuator hardware interface
 * 
 * Provides abstraction for different actuator types and communication protocols
 * 
 * DAL: A (for flight-critical actuators)
 */
class ActuatorInterface {
public:
    virtual ~ActuatorInterface() = default;

    /**
     * @brief Return hardware identity established by the active driver
     * @return Empty, unverified identity for simulation or unqualified drivers
     */
    virtual ActuatorHardwareIdentity getHardwareIdentity() const {
        return ActuatorHardwareIdentity{};
    }
    
    /**
     * @brief Initialize the actuator interface
     * @param config Actuator configuration
     * @return Status code
     */
    virtual StatusCode initialize(const ActuatorConfig& config) = 0;
    
    /**
     * @brief Send command to actuator
     * @param command Actuator command
     * @return Status code
     */
    virtual StatusCode sendCommand(const ActuatorCommand& command) = 0;
    
    /**
     * @brief Get actuator status/feedback
     * @param status Output status structure
     * @return Status code
     */
    virtual StatusCode getStatus(ActuatorStatus& status) = 0;
    
    /**
     * @brief Perform actuator self-test
     * @return Status code
     */
    virtual StatusCode performSelfTest() = 0;
    
    /**
     * @brief Enable/disable the actuator
     * @param enable True to enable, false to disable
     * @return Status code
     */
    virtual StatusCode setEnabled(bool enable) = 0;
    
    /**
     * @brief Check if actuator is enabled
     * @return True if enabled
     */
    virtual bool isEnabled() const = 0;
    
    /**
     * @brief Get actuator configuration
     * @return Actuator configuration
     */
    virtual const ActuatorConfig& getConfig() const = 0;
    
    /**
     * @brief Register status callback
     * @param callback Function to call on status updates
     */
    virtual void registerStatusCallback(
        std::function<void(const ActuatorStatus&)> callback) = 0;
    
    /**
     * @brief Get timing metrics for certification
     * @return Map of metric name to value
     */
    virtual std::map<std::string, double> getTimingMetrics() const = 0;
};

/**
 * @brief Stick pusher hardware interface
 *
 * Specialized interface for stick pusher actuator with force control
 *
 * @requirement [IR-SP-04] Interface with the stick pusher mechanism or equivalent elevator override
 * @requirement [FR-SP-05] Initiate corrective pitch down commands via autopilot or direct elevator override
 * @requirement [DR-SP-02] Implement stick pusher force limits to allow pilot override
 *
 * DAL: A (catastrophic failure condition)
 */
class StickPusherInterface : public ActuatorInterface {
public:
    /**
     * @brief Set the force gradient for stick feel
     * @param gradient Force gradient configuration
     * @return Status code
     */
    virtual StatusCode setForceGradient(const ForceGradient& gradient) = 0;
    
    /**
     * @brief Get current force gradient
     * @return Force gradient configuration
     */
    virtual const ForceGradient& getForceGradient() const = 0;
    
    /**
     * @brief Activate stick pusher with specified force profile
     * @param initial_force Initial normalized pusher force command (0.0 to 1.0)
     * @param ramp_rate Force ramp rate (units/second)
     * @param max_force Maximum normalized pusher force command (0.0 to 1.0)
     * @return Status code
     */
    virtual StatusCode activatePusher(double initial_force, 
                                     double ramp_rate,
                                     double max_force) = 0;
    
    /**
     * @brief Deactivate stick pusher with controlled release
     * @param release_rate Force release rate (units/second)
     * @return Status code
     */
    virtual StatusCode deactivatePusher(double release_rate) = 0;
    
    /**
     * @brief Apply force modulation (e.g., for buffet simulation)
     * @param amplitude Modulation amplitude (0.0 to 1.0)
     * @param frequency_hz Modulation frequency
     * @return Status code
     */
    virtual StatusCode applyForceModulation(double amplitude, 
                                          double frequency_hz) = 0;
    
    /**
     * @brief Get pilot force feedback
     * @return Pilot applied force (-1.0 to 1.0, negative is pull)
     */
    virtual double getPilotForce() const = 0;
    
    /**
     * @brief Check if pilot override is detected
     * @param threshold Force threshold for override detection
     * @return True if pilot is overriding
     */
    virtual bool isPilotOverriding(double threshold = 0.5) const = 0;
};

/**
 * @brief Stick shaker hardware interface
 *
 * Specialized interface for stick shaker actuator
 *
 * @requirement [IR-SP-03] Interface with the stick shaker mechanism
 * @requirement [FR-SP-04] Provide stick shaker alerts when approach to stall conditions are detected
 *
 * DAL: A (catastrophic failure condition)
 */
class StickShakerInterface : public ActuatorInterface {
public:
    /**
     * @brief Set vibration pattern
     * @param frequency_hz Primary vibration frequency
     * @param amplitude Vibration amplitude (0.0 to 1.0)
     * @param pattern_type Pattern type (0=sine, 1=random, 2=mixed)
     * @return Status code
     */
    virtual StatusCode setVibrationPattern(double frequency_hz,
                                         double amplitude,
                                         int pattern_type) = 0;
    
    /**
     * @brief Activate stick shaker
     * @param intensity Intensity (0.0 to 1.0)
     * @param ramp_time_ms Ramp-up time in milliseconds
     * @return Status code
     */
    virtual StatusCode activateShaker(double intensity,
                                    uint32_t ramp_time_ms = 100) = 0;
    
    /**
     * @brief Deactivate stick shaker
     * @param ramp_time_ms Ramp-down time in milliseconds
     * @return Status code
     */
    virtual StatusCode deactivateShaker(uint32_t ramp_time_ms = 100) = 0;
    
    /**
     * @brief Get vibration feedback sensor reading
     * @return Vibration amplitude (0.0 to 1.0)
     */
    virtual double getVibrationFeedback() const = 0;
};

/**
 * @brief Factory for creating actuator interfaces
 */
class ActuatorInterfaceFactory {
public:
    /**
     * @brief Create an actuator interface
     * @param config Actuator configuration
     * @return Unique pointer to actuator interface
     */
    static std::unique_ptr<ActuatorInterface> createActuator(
        const ActuatorConfig& config);
    
    /**
     * @brief Create a stick pusher interface
     * @param config Actuator configuration
     * @return Unique pointer to stick pusher interface
     */
    static std::unique_ptr<StickPusherInterface> createStickPusher(
        const ActuatorConfig& config);

    static std::unique_ptr<StickPusherInterface> createStickPusherProduction(
        const ActuatorConfig& config);

    static std::unique_ptr<StickPusherInterface> createStickPusherProduction(
        const ActuatorConfig& config,
        std::unique_ptr<autopilot::hal::StickPusherMotorHAL> motor_hal);
    
    /**
     * @brief Create a stick shaker interface
     * @param config Actuator configuration
     * @return Unique pointer to stick shaker interface
     */
    static std::unique_ptr<StickShakerInterface> createStickShaker(
        const ActuatorConfig& config);

    /**
     * @brief Create a production stick shaker interface with real hardware
     *
     * This factory method creates a stick shaker interface that uses
     * actual hardware drivers via the Motor HAL instead of simulation.
     * Includes direct register access to motor controllers, ADC based
     * vibration feedback, current and temperature monitoring, and
     * safety interlocks.
     *
     * @param config Actuator configuration
     * @return Unique pointer to production stick shaker interface
     *
     * @requirement [IR-SP-03] Interface with the stick shaker mechanism
     */
    static std::unique_ptr<StickShakerInterface> createStickShakerProduction(
        const ActuatorConfig& config);

    static std::unique_ptr<StickShakerInterface> createStickShakerProduction(
        const ActuatorConfig& config,
        std::unique_ptr<autopilot::hal::StickShakerMotorHAL> motor_hal);
};

} // namespace ap

#endif // ACTUATOR_INTERFACE_H
