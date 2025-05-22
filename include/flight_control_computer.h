#ifndef FLIGHT_CONTROL_COMPUTER_H
#define FLIGHT_CONTROL_COMPUTER_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include <atomic>
#include <memory>
#include <mutex>
#include <thread>

namespace ap {

// Forward declarations
class ControlLaw;
class RedundancyManager;
class FaultDetector;

/**
 * @brief Flight Control Computer (FCC) class
 * 
 * Implements the main real-time control loop for the autopilot system.
 * Meets requirements from section 1.1 to 1.4 of the specification.
 * 
 * DAL: A (catastrophic failure condition)
 */
class FlightControlComputer {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     * @param update_rate Control loop update rate in Hertz (nominally 50Hz)
     */
    explicit FlightControlComputer(
        const AircraftConfiguration& config,
        Hertz update_rate = 50.0);
    
    /**
     * @brief Destructor
     */
    ~FlightControlComputer();
    
    /**
     * @brief Initialize the FCC
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Start the FCC control loop
     * @return Status code indicating success or failure
     */
    StatusCode start();
    
    /**
     * @brief Stop the FCC control loop
     * @return Status code indicating success or failure
     */
    StatusCode stop();
    
    /**
     * @brief Set the active autopilot mode
     * @param mode The autopilot mode to set
     * @return Status code indicating success or failure
     */
    StatusCode setMode(AutopilotMode mode);
    
    /**
     * @brief Get the current autopilot mode
     * @return Current autopilot mode
     */
    AutopilotMode getMode() const;
    
    /**
     * @brief Update sensor data
     * @param data New sensor data
     * @return Status code indicating success or failure
     */
    StatusCode updateSensorData(const SensorData& data);
    
    /**
     * @brief Get the current control commands
     * @return Current control commands
     */
    ControlCommands getControlCommands() const;
    
    /**
     * @brief Get the FCC health status
     * @return true if FCC is healthy, false otherwise
     */
    bool isHealthy() const;
    
    /**
     * @brief Get the current CPU utilization
     * @return CPU utilization as a percentage (0-100)
     */
    double getCpuUtilization() const;
    
    /**
     * @brief Get the last cycle execution time
     * @return Last cycle execution time in milliseconds
     */
    Milliseconds getLastCycleTime() const;

private:
    /**
     * @brief Main control loop function
     */
    void controlLoop();
    
    /**
     * @brief Process sensor data and update internal state
     * @param sensor_data Sensor data to process
     * @return Status code indicating success or failure
     */
    StatusCode processSensorData(const SensorData& sensor_data);
    
    /**
     * @brief Generate control commands based on current mode and state
     * @return Generated control commands
     */
    ControlCommands generateControlCommands();
    
    /**
     * @brief Check for failures and update health status
     */
    void performHealthCheck();
    
    /**
     * @brief Perform comprehensive fault detection with cross-channel analysis
     * @param sensor_data Current sensor data
     * @param cycle_time_ms Current cycle execution time in milliseconds
     */
    void performComprehensiveFaultDetection(const SensorData& sensor_data, Milliseconds cycle_time_ms);

    // Control loop parameters
    Hertz update_rate_;
    Milliseconds cycle_time_ms_;
    
    // Current mode and state
    AutopilotMode current_mode_;
    AircraftState current_state_;
    
    // Aircraft configuration
    AircraftConfiguration aircraft_config_;
    
    // Control commands and sensor data
    ControlCommands control_commands_;
    SensorData current_sensor_data_;
    
    // Metrics and status
    std::atomic<bool> healthy_;
    std::atomic<bool> running_;
    std::atomic<double> cpu_utilization_;
    std::atomic<Milliseconds> last_cycle_time_;
    
    // Thread and synchronization
    std::unique_ptr<std::thread> control_thread_;
    mutable std::mutex data_mutex_;
    
    // Subcomponents
    std::unique_ptr<ControlLaw> control_law_;
    std::unique_ptr<RedundancyManager> redundancy_manager_;
    std::unique_ptr<FaultDetector> fault_detector_;
    
    // Last execution timestamp
    TimePoint last_execution_time_;
};

} // namespace ap

#endif // FLIGHT_CONTROL_COMPUTER_H