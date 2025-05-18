#ifndef MOCK_AIRCRAFT_SIMULATION_H
#define MOCK_AIRCRAFT_SIMULATION_H

#include <memory>
#include <thread>
#include <atomic>
#include <mutex>
#include <condition_variable>
#include <functional>
#include <vector>
#include <queue>

#include "ap_types.h"
#include "aircraft_dynamics_model.h"
#include "mock_hardware_interfaces.h"

namespace ap {
namespace test {

/**
 * @brief Simulation event type enum
 */
enum class SimulationEventType {
    NONE,
    STALL_WARNING,
    STALL_PROTECTION_ACTIVE,
    OVERSPEED_WARNING,
    OVERSPEED_PROTECTION_ACTIVE,
    EXCESSIVE_BANK_ANGLE,
    EXCESSIVE_PITCH_ANGLE,
    EXCESSIVE_YAW_RATE,
    ENGINE_FAILURE,
    CONTROL_SURFACE_FAILURE,
    SENSOR_FAILURE
};

/**
 * @brief Simulation event structure
 */
struct SimulationEvent {
    SimulationEventType type = SimulationEventType::NONE;
    std::string description;
    TimePoint timestamp;
};

/**
 * @brief Aircraft simulation manager for testing autopilot systems
 * 
 * This class provides a realistic aircraft simulation environment for
 * testing autopilot systems. It manages the aircraft dynamics model,
 * sensor models, failure injection, and event detection.
 */
class MockAircraftSimulation {
public:
    MockAircraftSimulation();
    ~MockAircraftSimulation();
    
    // Initialize the simulation
    bool initialize();
    
    // Start the simulation
    bool start();
    
    // Stop the simulation
    void stop();
    
    // Configure the simulation
    void configureAircraft(const AircraftConfiguration& config);
    void configureAtmosphere(const AtmosphericConditions& atmos);
    
    // Set simulation rate (multiplier to real-time)
    void setSimulationRate(double rate);
    
    // Get sensor interfaces
    std::vector<std::shared_ptr<AirDataSensor>> getAirDataSensors();
    std::vector<std::shared_ptr<InertialSensor>> getInertialSensors();
    std::shared_ptr<MockFlightControlComputer> getFlightControlComputer();
    
    // Inject failures
    void injectAirDataSensorFailure(int sensor_index, const std::string& failure_type);
    void injectInertialSensorFailure(int sensor_index, const std::string& failure_type);
    void injectControlSurfaceFailure(const std::string& surface, const std::string& failure_type);
    void injectEngineFailure(int engine_index);
    
    // Get simulation events
    std::vector<SimulationEvent> getEvents();
    
    // Add event callback
    void addEventCallback(std::function<void(const SimulationEvent&)> callback);
    
    // Get aircraft state
    AircraftState getAircraftState() const;
    
    // Apply direct control inputs for testing
    void setControlInputs(const ControlCommands& controls);
    
    // Apply external forces or moments
    void applyExternalForce(const Eigen::Vector3d& force, const Eigen::Vector3d& application_point);
    void applyExternalMoment(const Eigen::Vector3d& moment);
    
    // Configure environmental conditions
    void setWind(const Eigen::Vector3d& wind_ned);
    void setTurbulence(double horizontal_intensity, double vertical_intensity);
    void setTemperature(double temperature_C);
    void setPressure(double pressure_hPa);

private:
    // Aircraft dynamics model
    std::unique_ptr<AircraftDynamicsModel> aircraft_model_;
    
    // Mock sensors
    std::vector<std::shared_ptr<MockAirDataSensor>> air_data_sensors_;
    std::vector<std::shared_ptr<MockInertialSensor>> inertial_sensors_;
    std::shared_ptr<MockFlightControlComputer> flight_control_computer_;
    
    // Simulation thread
    std::thread simulation_thread_;
    std::atomic<bool> running_;
    std::atomic<bool> paused_;
    
    // Simulation parameters
    double simulation_rate_ = 1.0;
    double simulation_frequency_hz_ = 100.0;
    TimePoint simulation_start_time_;
    TimePoint last_sensor_update_time_;
    
    // Event system
    std::mutex events_mutex_;
    std::vector<SimulationEvent> events_;
    std::vector<std::function<void(const SimulationEvent&)>> event_callbacks_;
    
    // Control inputs from FCC
    std::mutex controls_mutex_;
    ControlCommands control_inputs_;
    
    // The simulation loop
    void simulationLoop();
    
    // Update the sensor models from the aircraft model
    void updateSensorModels();
    
    // Check for and generate events
    void checkForEvents();
    
    // Log an event
    void logEvent(SimulationEventType type, const std::string& description);
};

} // namespace test
} // namespace ap

#endif // MOCK_AIRCRAFT_SIMULATION_H