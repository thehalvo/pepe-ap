#include "visualization.h"
#include "logger.h"

#include <algorithm>
#include <chrono>
#include <thread>
#include <filesystem>

namespace ap {

// Singleton instance
VisualizationManager& VisualizationManager::getInstance() {
    static VisualizationManager instance;
    return instance;
}

VisualizationManager::VisualizationManager() 
    : enabled_(true) {
}

StatusCode VisualizationManager::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    try {
        // Create default visualization components
        auto flight_data_viz = std::make_unique<FlightDataVisualization>();
        auto system_state_viz = std::make_unique<SystemStateVisualization>();
        auto envelope_limits_viz = std::make_unique<EnvelopeLimitsVisualization>();
        
        // Initialize components
        StatusCode status = flight_data_viz->initialize();
        if (status != StatusCode::OK) {
            AP_ERROR(ErrorCode::INIT_FAILED, Subsystem::GENERAL, ErrorCategory::INITIALIZATION,
                    "Failed to initialize flight data visualization");
            return status;
        }
        
        status = system_state_viz->initialize();
        if (status != StatusCode::OK) {
            AP_ERROR(ErrorCode::INIT_FAILED, Subsystem::GENERAL, ErrorCategory::INITIALIZATION,
                    "Failed to initialize system state visualization");
            return status;
        }
        
        status = envelope_limits_viz->initialize();
        if (status != StatusCode::OK) {
            AP_ERROR(ErrorCode::INIT_FAILED, Subsystem::GENERAL, ErrorCategory::INITIALIZATION,
                    "Failed to initialize envelope limits visualization");
            return status;
        }
        
        // Add components to the manager
        components_.push_back(std::move(flight_data_viz));
        components_.push_back(std::move(system_state_viz));
        components_.push_back(std::move(envelope_limits_viz));
        
        AP_INFO(Subsystem::GENERAL, ErrorCategory::GENERAL, "Visualization manager initialized");
        
        return StatusCode::OK;
    } catch (const std::exception& e) {
        AP_ERROR(ErrorCode::INIT_FAILED, Subsystem::GENERAL, ErrorCategory::INITIALIZATION,
                std::string("Exception during visualization manager initialization: ") + e.what());
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode VisualizationManager::addComponent(std::unique_ptr<VisualizationComponent> component) {
    if (!component) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Initialize the component
    StatusCode status = component->initialize();
    if (status != StatusCode::OK) {
        AP_ERROR(ErrorCode::COMPONENT_INIT_FAILED, Subsystem::GENERAL, ErrorCategory::INITIALIZATION,
                "Failed to initialize visualization component: " + component->getName());
        return status;
    }
    
    // Add the component
    components_.push_back(std::move(component));
    
    return StatusCode::OK;
}

StatusCode VisualizationManager::update(
    const AircraftState& state, 
    const ControlCommands& commands,
    const FlightControlComputer* fcc,
    const FlightEnvelopeProtection* fep,
    const SensorInterface* sensor_interface) {
    
    if (!enabled_) {
        return StatusCode::OK;
    }
    
    // Create data points from the current state
    std::vector<VisualizationDataPoint> data_points = createDataPoints(state, commands);
    
    // Add FCC-specific data if available
    if (fcc) {
        VisualizationDataPoint mode_point;
        mode_point.timestamp = std::chrono::steady_clock::now();
        mode_point.name = "AutopilotMode";
        mode_point.value = static_cast<double>(static_cast<int>(fcc->getMode()));
        mode_point.unit = "";
        mode_point.type = VisualizationType::SYSTEM_STATE;
        data_points.push_back(mode_point);
        
        VisualizationDataPoint health_point;
        health_point.timestamp = std::chrono::steady_clock::now();
        health_point.name = "FCCHealth";
        health_point.value = fcc->isHealthy() ? 1.0 : 0.0;
        health_point.unit = "";
        health_point.type = VisualizationType::SYSTEM_STATE;
        data_points.push_back(health_point);
        
        VisualizationDataPoint cycle_time_point;
        cycle_time_point.timestamp = std::chrono::steady_clock::now();
        cycle_time_point.name = "CycleTime";
        cycle_time_point.value = fcc->getLastCycleTime();
        cycle_time_point.unit = "ms";
        cycle_time_point.type = VisualizationType::SYSTEM_STATE;
        data_points.push_back(cycle_time_point);
        
        VisualizationDataPoint cpu_point;
        cpu_point.timestamp = std::chrono::steady_clock::now();
        cpu_point.name = "CPUUtilization";
        cpu_point.value = fcc->getCpuUtilization();
        cpu_point.unit = "%";
        cpu_point.type = VisualizationType::SYSTEM_STATE;
        data_points.push_back(cpu_point);
    }
    
    // Add FEP-specific data if available
    if (fep) {
        auto limits = fep->getLimits();
        
        for (const auto& limit : limits) {
            VisualizationDataPoint limit_point;
            limit_point.timestamp = std::chrono::steady_clock::now();
            limit_point.name = limit.name;
            limit_point.value = limit.current_value;
            limit_point.type = VisualizationType::ENVELOPE_LIMITS;
            
            // Set unit based on limit type
            switch (limit.type) {
                case LimitType::MIN_SPEED:
                case LimitType::MAX_SPEED:
                    limit_point.unit = "kts";
                    break;
                case LimitType::MIN_AOA:
                case LimitType::MAX_AOA:
                case LimitType::MAX_BANK_ANGLE:
                case LimitType::MAX_PITCH_UP:
                case LimitType::MAX_PITCH_DOWN:
                    limit_point.unit = "deg";
                    break;
                case LimitType::MAX_LOAD_FACTOR:
                case LimitType::MIN_LOAD_FACTOR:
                    limit_point.unit = "g";
                    break;
                default:
                    limit_point.unit = "";
            }
            
            data_points.push_back(limit_point);
        }
        
        // Add a data point for FEP status
        VisualizationDataPoint fep_point;
        fep_point.timestamp = std::chrono::steady_clock::now();
        fep_point.name = "FEPActive";
        fep_point.value = fep->isProtectionActive() ? 1.0 : 0.0;
        fep_point.unit = "";
        fep_point.type = VisualizationType::SYSTEM_STATE;
        data_points.push_back(fep_point);
    }
    
    // Add sensor data if available
    if (sensor_interface) {
        VisualizationDataPoint sensor_point;
        sensor_point.timestamp = std::chrono::steady_clock::now();
        sensor_point.name = "ValidAirDataSensors";
        sensor_point.value = sensor_interface->getValidAirDataSensorCount();
        sensor_point.unit = "";
        sensor_point.type = VisualizationType::SYSTEM_STATE;
        data_points.push_back(sensor_point);
        
        VisualizationDataPoint inertial_point;
        inertial_point.timestamp = std::chrono::steady_clock::now();
        inertial_point.name = "ValidInertialSensors";
        inertial_point.value = sensor_interface->getValidInertialSensorCount();
        inertial_point.unit = "";
        inertial_point.type = VisualizationType::SYSTEM_STATE;
        data_points.push_back(inertial_point);
    }
    
    // Update all components with relevant data points
    for (const auto& data_point : data_points) {
        for (auto& component : components_) {
            if (component->getType() == data_point.type) {
                component->update(data_point);
            }
        }
    }
    
    return StatusCode::OK;
}

StatusCode VisualizationManager::generateOutputs(const std::string& output_path) {
    if (!enabled_) {
        return StatusCode::OK;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    try {
        // Create output directory if it doesn't exist
        if (!output_path.empty()) {
            std::filesystem::create_directories(output_path);
        }
        
        // Generate output for each component
        for (auto& component : components_) {
            StatusCode status = component->generateOutput(output_path);
            if (status != StatusCode::OK) {
                AP_WARNING(ErrorCode::GENERAL, Subsystem::GENERAL, ErrorCategory::GENERAL,
                        "Failed to generate output for component: " + component->getName());
            }
        }
        
        return StatusCode::OK;
    } catch (const std::exception& e) {
        AP_ERROR(ErrorCode::GENERAL, Subsystem::GENERAL, ErrorCategory::GENERAL,
                std::string("Exception during output generation: ") + e.what());
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode VisualizationManager::addDataPoint(const VisualizationDataPoint& data_point) {
    if (!enabled_) {
        return StatusCode::OK;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Update all components with this data point
    for (auto& component : components_) {
        if (component->getType() == data_point.type) {
            component->update(data_point);
        }
    }
    
    return StatusCode::OK;
}

VisualizationComponent* VisualizationManager::getComponent(VisualizationType type) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    for (auto& component : components_) {
        if (component->getType() == type) {
            return component.get();
        }
    }
    
    return nullptr;
}

bool VisualizationManager::isEnabled() const {
    return enabled_;
}

void VisualizationManager::setEnabled(bool enabled) {
    enabled_ = enabled;
}

std::vector<VisualizationDataPoint> VisualizationManager::createDataPoints(
    const AircraftState& state, 
    const ControlCommands& commands) {
    
    std::vector<VisualizationDataPoint> data_points;
    TimePoint now = std::chrono::steady_clock::now();
    
    // Flight data points
    VisualizationDataPoint altitude;
    altitude.timestamp = now;
    altitude.name = "Altitude";
    altitude.value = state.altitude;
    altitude.unit = "ft";
    altitude.type = VisualizationType::FLIGHT_DATA;
    data_points.push_back(altitude);
    
    VisualizationDataPoint airspeed;
    airspeed.timestamp = now;
    airspeed.name = "Airspeed";
    airspeed.value = state.airspeed;
    airspeed.unit = "kts";
    airspeed.type = VisualizationType::FLIGHT_DATA;
    data_points.push_back(airspeed);
    
    VisualizationDataPoint aoa;
    aoa.timestamp = now;
    aoa.name = "Angle of Attack";
    aoa.value = state.angle_of_attack;
    aoa.unit = "deg";
    aoa.type = VisualizationType::FLIGHT_DATA;
    data_points.push_back(aoa);
    
    VisualizationDataPoint pitch;
    pitch.timestamp = now;
    pitch.name = "Pitch";
    pitch.value = state.attitude.pitch;
    pitch.unit = "deg";
    pitch.type = VisualizationType::FLIGHT_DATA;
    data_points.push_back(pitch);
    
    VisualizationDataPoint roll;
    roll.timestamp = now;
    roll.name = "Roll";
    roll.value = state.attitude.roll;
    roll.unit = "deg";
    roll.type = VisualizationType::FLIGHT_DATA;
    data_points.push_back(roll);
    
    VisualizationDataPoint yaw;
    yaw.timestamp = now;
    yaw.name = "Yaw";
    yaw.value = state.attitude.yaw;
    yaw.unit = "deg";
    yaw.type = VisualizationType::FLIGHT_DATA;
    data_points.push_back(yaw);
    
    VisualizationDataPoint pitch_rate;
    pitch_rate.timestamp = now;
    pitch_rate.name = "Pitch Rate";
    pitch_rate.value = state.pitch_rate;
    pitch_rate.unit = "deg/s";
    pitch_rate.type = VisualizationType::FLIGHT_DATA;
    data_points.push_back(pitch_rate);
    
    VisualizationDataPoint roll_rate;
    roll_rate.timestamp = now;
    roll_rate.name = "Roll Rate";
    roll_rate.value = state.roll_rate;
    roll_rate.unit = "deg/s";
    roll_rate.type = VisualizationType::FLIGHT_DATA;
    data_points.push_back(roll_rate);
    
    VisualizationDataPoint yaw_rate;
    yaw_rate.timestamp = now;
    yaw_rate.name = "Yaw Rate";
    yaw_rate.value = state.yaw_rate;
    yaw_rate.unit = "deg/s";
    yaw_rate.type = VisualizationType::FLIGHT_DATA;
    data_points.push_back(yaw_rate);
    
    // Control command points
    VisualizationDataPoint elevator;
    elevator.timestamp = now;
    elevator.name = "Elevator";
    elevator.value = commands.elevator;
    elevator.unit = "";
    elevator.type = VisualizationType::CONTROL_COMMANDS;
    data_points.push_back(elevator);
    
    VisualizationDataPoint aileron;
    aileron.timestamp = now;
    aileron.name = "Aileron";
    aileron.value = commands.aileron;
    aileron.unit = "";
    aileron.type = VisualizationType::CONTROL_COMMANDS;
    data_points.push_back(aileron);
    
    VisualizationDataPoint rudder;
    rudder.timestamp = now;
    rudder.name = "Rudder";
    rudder.value = commands.rudder;
    rudder.unit = "";
    rudder.type = VisualizationType::CONTROL_COMMANDS;
    data_points.push_back(rudder);
    
    VisualizationDataPoint throttle;
    throttle.timestamp = now;
    throttle.name = "Throttle";
    throttle.value = commands.throttle;
    throttle.unit = "";
    throttle.type = VisualizationType::CONTROL_COMMANDS;
    data_points.push_back(throttle);
    
    return data_points;
}

} // namespace ap