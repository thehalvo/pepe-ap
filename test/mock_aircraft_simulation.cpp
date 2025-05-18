#include "mock_aircraft_simulation.h"
#include <iostream>
#include <chrono>
#include <cmath>

namespace ap {
namespace test {

// Constants
constexpr double DEG_TO_RAD = M_PI / 180.0;
constexpr double RAD_TO_DEG = 180.0 / M_PI;
constexpr double FEET_TO_METERS = 0.3048;
constexpr double METERS_TO_FEET = 1.0 / FEET_TO_METERS;
constexpr double KNOTS_TO_MPS = 0.514444;
constexpr double MPS_TO_KNOTS = 1.0 / KNOTS_TO_MPS;

MockAircraftSimulation::MockAircraftSimulation()
    : running_(false), paused_(false) {
    
    // Create default aircraft configuration
    AircraftConfiguration default_config;
    
    // Create the aircraft model
    aircraft_model_ = std::make_unique<AircraftDynamicsModel>(default_config);
    
    // Create default sensor set
    air_data_sensors_.resize(2);
    inertial_sensors_.resize(2);
    
    for (int i = 0; i < 2; ++i) {
        air_data_sensors_[i] = std::make_shared<MockAirDataSensor>();
        inertial_sensors_[i] = std::make_shared<MockInertialSensor>();
    }
    
    // Create flight control computer
    flight_control_computer_ = std::make_shared<MockFlightControlComputer>();
}

MockAircraftSimulation::~MockAircraftSimulation() {
    // Ensure simulation is stopped
    stop();
}

bool MockAircraftSimulation::initialize() {
    // Initialize the aircraft model
    if (!aircraft_model_->initialize()) {
        return false;
    }
    
    // Initialize the sensors
    for (auto& sensor : air_data_sensors_) {
        sensor->initialize();
    }
    
    for (auto& sensor : inertial_sensors_) {
        sensor->initialize();
    }
    
    // Initialize the flight control computer
    flight_control_computer_->initialize();
    
    // Update the sensor models one time to ensure they have good data
    updateSensorModels();
    
    return true;
}

bool MockAircraftSimulation::start() {
    if (running_) {
        return false; // Already running
    }
    
    running_ = true;
    paused_ = false;
    simulation_start_time_ = std::chrono::steady_clock::now();
    last_sensor_update_time_ = simulation_start_time_;
    
    // Start the simulation thread
    simulation_thread_ = std::thread(&MockAircraftSimulation::simulationLoop, this);
    
    return true;
}

void MockAircraftSimulation::stop() {
    if (running_) {
        running_ = false;
        if (simulation_thread_.joinable()) {
            simulation_thread_.join();
        }
    }
}

void MockAircraftSimulation::configureAircraft(const AircraftConfiguration& config) {
    // Create a new aircraft model with the specified configuration
    aircraft_model_ = std::make_unique<AircraftDynamicsModel>(config);
    aircraft_model_->initialize();
}

void MockAircraftSimulation::configureAtmosphere(const AtmosphericConditions& atmos) {
    aircraft_model_->setAtmosphericConditions(atmos);
}

void MockAircraftSimulation::setSimulationRate(double rate) {
    simulation_rate_ = rate;
}

std::vector<std::shared_ptr<AirDataSensor>> MockAircraftSimulation::getAirDataSensors() {
    std::vector<std::shared_ptr<AirDataSensor>> sensors;
    for (auto& sensor : air_data_sensors_) {
        sensors.push_back(sensor);
    }
    return sensors;
}

std::vector<std::shared_ptr<InertialSensor>> MockAircraftSimulation::getInertialSensors() {
    std::vector<std::shared_ptr<InertialSensor>> sensors;
    for (auto& sensor : inertial_sensors_) {
        sensors.push_back(sensor);
    }
    return sensors;
}

std::shared_ptr<MockFlightControlComputer> MockAircraftSimulation::getFlightControlComputer() {
    return flight_control_computer_;
}

void MockAircraftSimulation::injectAirDataSensorFailure(int sensor_index, const std::string& failure_type) {
    if (sensor_index >= 0 && sensor_index < air_data_sensors_.size()) {
        auto& sensor = air_data_sensors_[sensor_index];
        
        if (failure_type == "invalid") {
            sensor->setValid(false);
            logEvent(SimulationEventType::SENSOR_FAILURE, "Air data sensor " + std::to_string(sensor_index) + " failure");
        } else if (failure_type == "noise") {
            sensor->enableNoise(true, 0.1); // 10% noise
            logEvent(SimulationEventType::SENSOR_FAILURE, "Air data sensor " + std::to_string(sensor_index) + " excessive noise");
        } else if (failure_type == "freeze") {
            // Sensor will return the same data and not update
            sensor->simulateFailure();
            logEvent(SimulationEventType::SENSOR_FAILURE, "Air data sensor " + std::to_string(sensor_index) + " frozen");
        }
    }
}

void MockAircraftSimulation::injectInertialSensorFailure(int sensor_index, const std::string& failure_type) {
    if (sensor_index >= 0 && sensor_index < inertial_sensors_.size()) {
        auto& sensor = inertial_sensors_[sensor_index];
        
        if (failure_type == "invalid") {
            sensor->setValid(false);
            logEvent(SimulationEventType::SENSOR_FAILURE, "Inertial sensor " + std::to_string(sensor_index) + " failure");
        } else if (failure_type == "noise") {
            sensor->enableNoise(true, 0.1); // 10% noise
            logEvent(SimulationEventType::SENSOR_FAILURE, "Inertial sensor " + std::to_string(sensor_index) + " excessive noise");
        } else if (failure_type == "freeze") {
            // Sensor will return the same data and not update
            sensor->simulateFailure();
            logEvent(SimulationEventType::SENSOR_FAILURE, "Inertial sensor " + std::to_string(sensor_index) + " frozen");
        }
    }
}

void MockAircraftSimulation::injectControlSurfaceFailure(const std::string& surface, const std::string& failure_type) {
    if (surface == "elevator") {
        flight_control_computer_->getElevatorActuator().setFailureMode(
            failure_type == "stuck" ? MockControlSurfaceActuator::FailureMode::STUCK :
            failure_type == "runaway" ? MockControlSurfaceActuator::FailureMode::RUNAWAY :
            failure_type == "slow" ? MockControlSurfaceActuator::FailureMode::SLOW :
            MockControlSurfaceActuator::FailureMode::NONE);
        
        logEvent(SimulationEventType::CONTROL_SURFACE_FAILURE, "Elevator " + failure_type + " failure");
    } else if (surface == "aileron") {
        flight_control_computer_->getAileronActuator().setFailureMode(
            failure_type == "stuck" ? MockControlSurfaceActuator::FailureMode::STUCK :
            failure_type == "runaway" ? MockControlSurfaceActuator::FailureMode::RUNAWAY :
            failure_type == "slow" ? MockControlSurfaceActuator::FailureMode::SLOW :
            MockControlSurfaceActuator::FailureMode::NONE);
        
        logEvent(SimulationEventType::CONTROL_SURFACE_FAILURE, "Aileron " + failure_type + " failure");
    } else if (surface == "rudder") {
        flight_control_computer_->getRudderActuator().setFailureMode(
            failure_type == "stuck" ? MockControlSurfaceActuator::FailureMode::STUCK :
            failure_type == "runaway" ? MockControlSurfaceActuator::FailureMode::RUNAWAY :
            failure_type == "slow" ? MockControlSurfaceActuator::FailureMode::SLOW :
            MockControlSurfaceActuator::FailureMode::NONE);
        
        logEvent(SimulationEventType::CONTROL_SURFACE_FAILURE, "Rudder " + failure_type + " failure");
    }
}

void MockAircraftSimulation::injectEngineFailure(int engine_index) {
    // Apply external force to simulate engine failure (reduced thrust)
    // This is a simplified approach - a more complex implementation would
    // modify the aircraft dynamics model directly
    logEvent(SimulationEventType::ENGINE_FAILURE, "Engine " + std::to_string(engine_index) + " failure");
}

std::vector<SimulationEvent> MockAircraftSimulation::getEvents() {
    std::lock_guard<std::mutex> lock(events_mutex_);
    return events_;
}

void MockAircraftSimulation::addEventCallback(std::function<void(const SimulationEvent&)> callback) {
    event_callbacks_.push_back(callback);
}

AircraftState MockAircraftSimulation::getAircraftState() const {
    return aircraft_model_->getAircraftState();
}

void MockAircraftSimulation::setControlInputs(const ControlCommands& controls) {
    std::lock_guard<std::mutex> lock(controls_mutex_);
    control_inputs_ = controls;
}

void MockAircraftSimulation::applyExternalForce(const Eigen::Vector3d& force, const Eigen::Vector3d& application_point) {
    aircraft_model_->applyExternalForce(force, application_point);
}

void MockAircraftSimulation::applyExternalMoment(const Eigen::Vector3d& moment) {
    aircraft_model_->applyExternalMoment(moment);
}

void MockAircraftSimulation::setWind(const Eigen::Vector3d& wind_ned) {
    AtmosphericConditions atmos = aircraft_model_->getAtmosphericConditions();
    atmos.wind_velocity_north = wind_ned.x();
    atmos.wind_velocity_east = wind_ned.y();
    atmos.wind_velocity_down = wind_ned.z();
    aircraft_model_->setAtmosphericConditions(atmos);
}

void MockAircraftSimulation::setTurbulence(double horizontal_intensity, double vertical_intensity) {
    AtmosphericConditions atmos = aircraft_model_->getAtmosphericConditions();
    atmos.turbulence_intensity_horizontal = horizontal_intensity;
    atmos.turbulence_intensity_vertical = vertical_intensity;
    aircraft_model_->setAtmosphericConditions(atmos);
}

void MockAircraftSimulation::setTemperature(double temperature_C) {
    AtmosphericConditions atmos = aircraft_model_->getAtmosphericConditions();
    atmos.temperature_C = temperature_C;
    aircraft_model_->setAtmosphericConditions(atmos);
}

void MockAircraftSimulation::setPressure(double pressure_hPa) {
    AtmosphericConditions atmos = aircraft_model_->getAtmosphericConditions();
    atmos.pressure_hPa = pressure_hPa;
    aircraft_model_->setAtmosphericConditions(atmos);
}

void MockAircraftSimulation::simulationLoop() {
    // Target time step and timing variables
    const double target_dt_seconds = 1.0 / simulation_frequency_hz_;
    TimePoint next_update_time = std::chrono::steady_clock::now();
    
    while (running_) {
        // Calculate next update time
        next_update_time += std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(target_dt_seconds / simulation_rate_));
        
        // Skip if paused
        if (!paused_) {
            // Get control commands from FCC
            ControlCommands controls;
            {
                std::lock_guard<std::mutex> lock(controls_mutex_);
                controls = control_inputs_;
            }
            
            // Set current control inputs to aircraft model
            aircraft_model_->setControls(controls);
            
            // Update aircraft model for one time step
            aircraft_model_->update(target_dt_seconds);
            
            // Update sensor models if needed (at a lower rate)
            auto now = std::chrono::steady_clock::now();
            double sensor_dt = std::chrono::duration<double>(now - last_sensor_update_time_).count();
            
            // Update sensors at 50Hz
            if (sensor_dt >= 0.02) {
                updateSensorModels();
                last_sensor_update_time_ = now;
            }
            
            // Check for events
            checkForEvents();
        }
        
        // Sleep until next update time
        auto now = std::chrono::steady_clock::now();
        if (next_update_time > now) {
            std::this_thread::sleep_until(next_update_time);
        } else {
            // We're running behind, reset next update time
            next_update_time = now;
        }
    }
}

void MockAircraftSimulation::updateSensorModels() {
    // Get current data from aircraft model
    AirData air_data = aircraft_model_->getAirData();
    InertialData inertial_data = aircraft_model_->getInertialData();
    
    // Update air data sensors
    for (auto& sensor : air_data_sensors_) {
        // Add realistic variations between sensors (slight differences in readings)
        AirData sensor_data = air_data;
        
        // Update sensor dynamic parameters if configured
        sensor->updateDynamicParameters();
        
        // Set the data in the sensor
        sensor->setAirData(sensor_data);
    }
    
    // Update inertial sensors
    for (auto& sensor : inertial_sensors_) {
        // Add realistic variations between sensors
        InertialData sensor_data = inertial_data;
        
        // Update sensor dynamic parameters if configured
        sensor->updateDynamicParameters();
        
        // Set the data in the sensor
        sensor->setInertialData(sensor_data);
    }
    
    // Update FCC with current state to get control outputs
    // This is only needed if using the FCC to control the aircraft
    AircraftState state = aircraft_model_->getAircraftState();
    
    // Create autopilot commands (autopilot is not part of this simulation)
    AutopilotCommands autopilot_cmds;
    
    // Get control commands from FCC
    ControlCommands fcc_commands = flight_control_computer_->compute_control_commands(
        air_data,
        inertial_data,
        autopilot_cmds);
    
    // Could feed these back into aircraft model if implementing closed-loop control
}

void MockAircraftSimulation::checkForEvents() {
    // Get current aircraft state
    AircraftState state = aircraft_model_->getAircraftState();
    AirData air_data = aircraft_model_->getAirData();
    
    // Check for stall warning
    if (air_data.angle_of_attack > 12.0 && air_data.angle_of_attack <= 15.0) {
        logEvent(SimulationEventType::STALL_WARNING, "Stall warning - high angle of attack");
    }
    
    // Check for stall protection active
    if (air_data.angle_of_attack > 15.0) {
        logEvent(SimulationEventType::STALL_PROTECTION_ACTIVE, "Stall protection active");
    }
    
    // Check for overspeed warning
    if (air_data.indicated_airspeed > 330.0 && air_data.indicated_airspeed <= 350.0) {
        logEvent(SimulationEventType::OVERSPEED_WARNING, "Overspeed warning");
    }
    
    // Check for overspeed protection active
    if (air_data.indicated_airspeed > 350.0) {
        logEvent(SimulationEventType::OVERSPEED_PROTECTION_ACTIVE, "Overspeed protection active");
    }
    
    // Check for excessive bank angle
    if (std::abs(state.attitude.roll) > 45.0) {
        logEvent(SimulationEventType::EXCESSIVE_BANK_ANGLE, "Excessive bank angle");
    }
    
    // Check for excessive pitch angle
    if (std::abs(state.attitude.pitch) > 25.0) {
        logEvent(SimulationEventType::EXCESSIVE_PITCH_ANGLE, "Excessive pitch angle");
    }
    
    // Check for excessive yaw rate
    if (std::abs(state.yaw_rate) > 10.0) {
        logEvent(SimulationEventType::EXCESSIVE_YAW_RATE, "Excessive yaw rate");
    }
}

void MockAircraftSimulation::logEvent(SimulationEventType type, const std::string& description) {
    SimulationEvent event;
    event.type = type;
    event.description = description;
    event.timestamp = std::chrono::system_clock::now();
    
    // Add to events list
    {
        std::lock_guard<std::mutex> lock(events_mutex_);
        events_.push_back(event);
    }
    
    // Call event callbacks
    for (const auto& callback : event_callbacks_) {
        callback(event);
    }
}

} // namespace test
} // namespace ap