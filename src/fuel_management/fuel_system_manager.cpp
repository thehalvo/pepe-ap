#include "fuel_management_interface.h"
#include "logger.h"
#include <algorithm>
#include <sstream>

namespace ap {

/**
 * @brief Extended FuelSystemManager implementation with additional functionality
 * 
 * This file provides extended implementation for the FuelSystemManager class
 * with additional methods and capabilities for comprehensive fuel system management.
 */

// Additional implementation methods for FuelManagementInterface

StatusCode FuelManagementInterface::validateFuelSystemData(const FuelSystemData& fuel_data) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Check if data is marked as valid
    if (!fuel_data.data_valid) {
        return StatusCode::INVALID_DATA;
    }
    
    // Check data age
    auto current_time = std::chrono::steady_clock::now();
    auto data_age = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - fuel_data.last_update_time);
    if (data_age > FuelValidationCriteria::MAX_DATA_AGE) {
        return StatusCode::TIMEOUT;
    }
    
    // Validate total fuel quantities
    if (fuel_data.total_fuel_quantity_lbs < 0.0 || fuel_data.total_fuel_quantity_gallons < 0.0) {
        return StatusCode::INVALID_DATA;
    }
    
    // Validate total fuel flows
    if (fuel_data.total_fuel_flow_gph < 0.0 || fuel_data.total_fuel_flow_lbs_per_hour < 0.0) {
        return StatusCode::INVALID_DATA;
    }
    
    // Validate individual tank data
    for (const auto& tank : fuel_data.tank_data) {
        if (!validateSensorData(tank.quantity_data) || !validateSensorData(tank.flow_data)) {
            return StatusCode::INVALID_DATA;
        }
        
        // Check tank capacity constraints
        if (tank.quantity_data.fuel_quantity_lbs > tank.max_capacity_lbs * 1.05) { // 5% tolerance
            return StatusCode::CONSTRAINT_VIOLATION;
        }
    }
    
    // Check fuel balance
    if (fuel_data.fuel_imbalance_warning) {
        // Verify imbalance calculation
        if (fuel_data.tank_data.size() >= 2) {
            double max_fuel = 0.0;
            double min_fuel = std::numeric_limits<double>::max();
            
            for (const auto& tank : fuel_data.tank_data) {
                if (tank.quantity_data.data_valid) {
                    max_fuel = std::max(max_fuel, tank.quantity_data.fuel_quantity_lbs);
                    min_fuel = std::min(min_fuel, tank.quantity_data.fuel_quantity_lbs);
                }
            }
            
            if ((max_fuel - min_fuel) < FUEL_IMBALANCE_THRESHOLD_LBS) {
                // Imbalance warning is false positive
                return StatusCode::INVALID_DATA;
            }
        }
    }
    
    return StatusCode::SUCCESS;
}

StatusCode FuelManagementInterface::setFuelSystemMode(FuelSystemMode mode) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    if (!system_operational_.load()) {
        return StatusCode::SYSTEM_NOT_OPERATIONAL;
    }
    
    // Validate mode transition
    StatusCode transition_status = validateModeTransition(current_operating_mode_, mode);
    if (transition_status != StatusCode::SUCCESS) {
        return transition_status;
    }
    
    // Perform mode-specific initialization
    StatusCode mode_init_status = initializeModeOperation(mode);
    if (mode_init_status != StatusCode::SUCCESS) {
        return mode_init_status;
    }
    
    // Update operating mode
    current_operating_mode_ = mode;
    current_fuel_data_.operating_mode = mode;
    
    logFuelSystemOperation("setFuelSystemMode", StatusCode::SUCCESS, 
        "Mode changed to: " + modeToString(mode));
    
    return StatusCode::SUCCESS;
}

FuelSystemMode FuelManagementInterface::getFuelSystemMode() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return current_operating_mode_;
}

StatusCode FuelManagementInterface::enableFuelSystemComponent(const std::string& component_name, bool enable) {
    std::lock_guard<std::mutex> lock(config_mutex_);
    
    if (!system_operational_.load()) {
        return StatusCode::SYSTEM_NOT_OPERATIONAL;
    }
    
    // Update component status
    component_status_[component_name] = enable;
    
    logFuelSystemOperation("enableFuelSystemComponent", StatusCode::SUCCESS,
        component_name + " " + (enable ? "enabled" : "disabled"));
    
    return StatusCode::SUCCESS;
}

bool FuelManagementInterface::getFuelSystemComponentStatus(const std::string& component_name) const {
    std::lock_guard<std::mutex> lock(config_mutex_);
    
    auto it = component_status_.find(component_name);
    return (it != component_status_.end()) ? it->second : false;
}

std::map<std::string, std::string> FuelManagementInterface::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    std::map<std::string, std::string> report;
    
    // System operational status
    report["system_operational"] = system_operational_.load() ? "PASS" : "FAIL";
    report["system_initialized"] = system_initialized_.load() ? "PASS" : "FAIL";
    
    // Performance metrics compliance
    report["update_rate_compliance"] = 
        (performance_metrics_.min_update_rate_hz >= MIN_UPDATE_RATE_HZ) ? "PASS" : "FAIL";
    report["latency_compliance"] = 
        (performance_metrics_.max_data_latency_ms <= MAX_DATA_LATENCY_MS) ? "PASS" : "FAIL";
    report["accuracy_compliance"] = 
        performance_metrics_.accuracy_compliance ? "PASS" : "FAIL";
    report["timing_compliance"] = 
        performance_metrics_.timing_compliance ? "PASS" : "FAIL";
    
    // Sensor redundancy compliance
    uint32_t qty_sensors = getOperationalQuantitySensorCount();
    uint32_t flow_sensors = getOperationalFlowSensorCount();
    report["quantity_sensor_redundancy"] = (qty_sensors >= 2) ? "PASS" : "FAIL";
    report["flow_sensor_redundancy"] = (flow_sensors >= 2) ? "PASS" : "FAIL";
    
    // Data validation compliance
    report["data_validation"] = current_fuel_data_.data_valid ? "PASS" : "FAIL";
    
    // Fault detection compliance
    report["fault_detection_time"] = 
        (performance_metrics_.sensor_faults == 0 || 
         consecutive_fault_checks_ * 100 <= MAX_FAULT_DETECTION_TIME_MS) ? "PASS" : "FAIL";
    
    // Add performance statistics
    report["avg_update_rate_hz"] = std::to_string(performance_metrics_.avg_update_rate_hz);
    report["max_latency_ms"] = std::to_string(performance_metrics_.max_data_latency_ms);
    report["total_updates"] = std::to_string(performance_metrics_.total_updates);
    report["sensor_faults"] = std::to_string(performance_metrics_.sensor_faults);
    report["timing_violations"] = std::to_string(performance_metrics_.timing_violations);
    
    return report;
}

StatusCode FuelManagementInterface::handleFuelSystemEmergency(const std::string& emergency_type) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    if (!system_operational_.load()) {
        return StatusCode::SYSTEM_NOT_OPERATIONAL;
    }
    
    emergency_procedures_active_ = true;
    active_emergency_type_ = emergency_type;
    
    // Handle specific emergency types
    if (emergency_type == "FUEL_LEAK") {
        return handleFuelLeakEmergency();
    } else if (emergency_type == "FUEL_CONTAMINATION") {
        return handleFuelContaminationEmergency();
    } else if (emergency_type == "FUEL_PUMP_FAILURE") {
        return handleFuelPumpFailureEmergency();
    } else if (emergency_type == "FUEL_SYSTEM_FIRE") {
        return handleFuelSystemFireEmergency();
    } else if (emergency_type == "CRITICAL_FUEL_LOW") {
        return handleCriticalFuelLowEmergency();
    } else {
        logFuelSystemOperation("handleFuelSystemEmergency", StatusCode::INVALID_PARAMETER,
            "Unknown emergency type: " + emergency_type);
        return StatusCode::INVALID_PARAMETER;
    }
}

StatusCode FuelManagementInterface::setFuelSystemConfig(const std::string& config_name, double config_value) {
    std::lock_guard<std::mutex> lock(config_mutex_);
    
    // Validate configuration parameter
    if (config_name == "low_fuel_threshold") {
        if (config_value < 0.0 || config_value > 0.5) {
            return StatusCode::INVALID_PARAMETER;
        }
    } else if (config_name == "critical_fuel_threshold") {
        if (config_value < 0.0 || config_value > 0.2) {
            return StatusCode::INVALID_PARAMETER;
        }
    } else if (config_name == "fuel_imbalance_threshold") {
        if (config_value < 0.0 || config_value > 1000.0) {
            return StatusCode::INVALID_PARAMETER;
        }
    } else {
        return StatusCode::INVALID_PARAMETER;
    }
    
    system_config_[config_name] = config_value;
    
    logFuelSystemOperation("setFuelSystemConfig", StatusCode::SUCCESS,
        config_name + " = " + std::to_string(config_value));
    
    return StatusCode::SUCCESS;
}

double FuelManagementInterface::getFuelSystemConfig(const std::string& config_name) const {
    std::lock_guard<std::mutex> lock(config_mutex_);
    
    auto it = system_config_.find(config_name);
    return (it != system_config_.end()) ? it->second : 0.0;
}

StatusCode FuelManagementInterface::processSystemIntegration(const AircraftState& aircraft_state) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    try {
        // Update fuel data based on aircraft state
        updateFuelConsumptionEstimates(aircraft_state);
        
        // Call integration callbacks if available
        if (fms_integration_callback_) {
            fms_integration_callback_(current_fuel_data_);
        }
        
        if (fcc_integration_callback_) {
            fcc_integration_callback_(current_fuel_data_);
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        logFuelSystemOperation("processSystemIntegration", StatusCode::INTERNAL_ERROR,
            "Exception: " + std::string(e.what()));
        return StatusCode::INTERNAL_ERROR;
    }
}

StatusCode FuelManagementInterface::crossValidateFuelData() {
    std::lock_guard<std::mutex> lock(sensor_mutex_);
    
    // Cross-validate fuel quantity sensors
    std::vector<double> quantity_readings;
    for (const auto& sensor : fuel_quantity_sensors_) {
        if (sensor->isValid()) {
            FuelQuantityData data = sensor->getFuelQuantityData();
            if (data.data_valid) {
                quantity_readings.push_back(data.fuel_quantity_lbs);
            }
        }
    }
    
    // Check for discrepancies in quantity readings
    if (quantity_readings.size() >= 2) {
        double max_quantity = *std::max_element(quantity_readings.begin(), quantity_readings.end());
        double min_quantity = *std::min_element(quantity_readings.begin(), quantity_readings.end());
        
        if ((max_quantity - min_quantity) > FuelValidationCriteria::FUEL_QUANTITY_TOLERANCE_LBS) {
            std::lock_guard<std::mutex> fault_lock(fault_mutex_);
            system_faults_.push_back("Fuel quantity sensor discrepancy detected");
            performance_metrics_.data_validation_failures++;
            return StatusCode::SENSOR_MISMATCH;
        }
    }
    
    // Cross-validate fuel flow sensors
    std::vector<double> flow_readings;
    for (const auto& sensor : fuel_flow_sensors_) {
        if (sensor->isValid()) {
            FuelFlowData data = sensor->getFuelFlowData();
            if (data.data_valid) {
                flow_readings.push_back(data.fuel_flow_gph);
            }
        }
    }
    
    // Check for discrepancies in flow readings
    if (flow_readings.size() >= 2) {
        double max_flow = *std::max_element(flow_readings.begin(), flow_readings.end());
        double min_flow = *std::min_element(flow_readings.begin(), flow_readings.end());
        
        if ((max_flow - min_flow) > FuelValidationCriteria::FUEL_FLOW_TOLERANCE_GPH) {
            std::lock_guard<std::mutex> fault_lock(fault_mutex_);
            system_faults_.push_back("Fuel flow sensor discrepancy detected");
            performance_metrics_.data_validation_failures++;
            return StatusCode::SENSOR_MISMATCH;
        }
    }
    
    return StatusCode::SUCCESS;
}

StatusCode FuelManagementInterface::handleSensorFailure(const std::string& failed_sensor_id) {
    std::lock_guard<std::mutex> lock(sensor_mutex_);
    
    logFuelSystemOperation("handleSensorFailure", StatusCode::SUCCESS,
        "Sensor failure detected: " + failed_sensor_id);
    
    // Implement sensor failure handling procedures
    // In a real system, this would:
    // 1. Isolate the failed sensor
    // 2. Reconfigure remaining sensors
    // 3. Update redundancy status
    // 4. Notify other systems
    
    return StatusCode::SUCCESS;
}

// Private helper methods

StatusCode FuelManagementInterface::validateModeTransition(FuelSystemMode from, FuelSystemMode to) const {
    // Define valid mode transitions
    if (from == FuelSystemMode::NORMAL) {
        // From normal, can transition to any mode
        return StatusCode::SUCCESS;
    } else if (from == FuelSystemMode::EMERGENCY) {
        // From emergency, can only transition to normal or maintenance
        if (to == FuelSystemMode::NORMAL || to == FuelSystemMode::MAINTENANCE) {
            return StatusCode::SUCCESS;
        }
    } else if (from == FuelSystemMode::MAINTENANCE) {
        // From maintenance, can transition to normal
        if (to == FuelSystemMode::NORMAL) {
            return StatusCode::SUCCESS;
        }
    }
    
    return StatusCode::INVALID_OPERATION;
}

StatusCode FuelManagementInterface::initializeModeOperation(FuelSystemMode mode) {
    // Mode-specific initialization
    switch (mode) {
        case FuelSystemMode::NORMAL:
            // Reset emergency flags
            emergency_procedures_active_ = false;
            active_emergency_type_.clear();
            break;
            
        case FuelSystemMode::EMERGENCY:
            // Set emergency procedures
            emergency_procedures_active_ = true;
            break;
            
        case FuelSystemMode::MAINTENANCE:
            // Disable automatic operations
            break;
            
        default:
            break;
    }
    
    return StatusCode::SUCCESS;
}

std::string FuelManagementInterface::modeToString(FuelSystemMode mode) const {
    switch (mode) {
        case FuelSystemMode::NORMAL: return "NORMAL";
        case FuelSystemMode::MANUAL_OVERRIDE: return "MANUAL_OVERRIDE";
        case FuelSystemMode::EMERGENCY: return "EMERGENCY";
        case FuelSystemMode::MAINTENANCE: return "MAINTENANCE";
        case FuelSystemMode::TRANSFER: return "TRANSFER";
        case FuelSystemMode::JETTISON: return "JETTISON";
        default: return "UNKNOWN";
    }
}

void FuelManagementInterface::updateFuelConsumptionEstimates(const AircraftState& aircraft_state) {
    // Update fuel consumption estimates based on aircraft state
    // This would use aircraft performance data in a real system
    
    // For demonstration, apply a simple consumption model
    if (current_fuel_data_.total_fuel_flow_gph > 0.0) {
        double consumption_factor = 1.0;
        
        // Adjust consumption based on aircraft state (simplified)
        if (aircraft_state.altitude > 30000.0) {
            consumption_factor *= 0.9; // More efficient at high altitude
        }
        if (aircraft_state.airspeed > 300.0) {
            consumption_factor *= 1.1; // Higher consumption at high speed
        }
        
        // Update fuel consumption estimates
        current_fuel_data_.fuel_used_lbs += current_fuel_data_.total_fuel_flow_lbs_per_hour * consumption_factor / 3600.0;
        current_fuel_data_.fuel_remaining_lbs = current_fuel_data_.total_fuel_quantity_lbs;
    }
}

StatusCode FuelManagementInterface::handleFuelLeakEmergency() {
    // Implement fuel leak emergency procedures
    active_warnings_.push_back("EMERGENCY: Fuel leak detected - Emergency procedures active");
    
    // In a real system, this would:
    // 1. Isolate affected fuel lines
    // 2. Reconfigure fuel system
    // 3. Calculate revised fuel estimates
    // 4. Notify flight crew and other systems
    
    return StatusCode::SUCCESS;
}

StatusCode FuelManagementInterface::handleFuelContaminationEmergency() {
    active_warnings_.push_back("EMERGENCY: Fuel contamination detected - Emergency procedures active");
    return StatusCode::SUCCESS;
}

StatusCode FuelManagementInterface::handleFuelPumpFailureEmergency() {
    active_warnings_.push_back("EMERGENCY: Fuel pump failure - Emergency procedures active");
    return StatusCode::SUCCESS;
}

StatusCode FuelManagementInterface::handleFuelSystemFireEmergency() {
    active_warnings_.push_back("EMERGENCY: Fuel system fire - Emergency procedures active");
    return StatusCode::SUCCESS;
}

StatusCode FuelManagementInterface::handleCriticalFuelLowEmergency() {
    active_warnings_.push_back("EMERGENCY: Critical fuel low - Emergency procedures active");
    return StatusCode::SUCCESS;
}

} // namespace ap