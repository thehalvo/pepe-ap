#ifndef FLIGHT_CONTROL_COMPUTER_H
#define FLIGHT_CONTROL_COMPUTER_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "control_laws.h"
#include <atomic>
#include <memory>
#include <mutex>
#include <thread>

namespace ap {

// Forward declarations
class ControlLawManager;
class RedundancyManager;
class FaultDetector;
class FlightEnvelopeProtection;
class StallProtectionSystem;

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
     * @param update_rate Control loop update rate in Hertz (nominally 50Hz)
     */
    explicit FlightControlComputer(Hertz update_rate = 50.0);
    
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
    
    /**
     * @brief Set aircraft configuration
     * @param config Aircraft configuration
     */
    void setAircraftConfiguration(const AircraftConfiguration& config);
    
    /**
     * @brief Set target values for control laws
     * @param altitude Target altitude in feet (for altitude hold)
     * @param heading Target heading in degrees (for heading hold)
     * @param vertical_speed Target vertical speed in ft/min (for climb/descent)
     */
    void setTargets(Feet altitude, Degrees heading, double vertical_speed = 0.0);
    
    /**
     * @brief Set flight envelope protection system
     * @param fep Flight envelope protection system
     */
    void setFEP(std::shared_ptr<FlightEnvelopeProtection> fep);
    
    /**
     * @brief Set stall protection system
     * @param sps Stall protection system
     */
    void setSPS(std::shared_ptr<StallProtectionSystem> sps);
    
    /**
     * @brief Get current flight phase
     * @return Current flight phase
     */
    FlightPhase getFlightPhase() const;
    
    /**
     * @brief Set flight phase manually
     * @param phase Flight phase to set
     */
    void setFlightPhase(FlightPhase phase);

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
    std::unique_ptr<ControlLawManager> control_law_;
    std::unique_ptr<RedundancyManager> redundancy_manager_;
    std::unique_ptr<FaultDetector> fault_detector_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    
    // Last execution timestamp
    TimePoint last_execution_time_;
};

} // namespace ap

#endif // FLIGHT_CONTROL_COMPUTER_H