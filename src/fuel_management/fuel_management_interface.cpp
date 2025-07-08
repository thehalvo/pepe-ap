#include "fuel_management_interface.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {

FuelManagementInterface::FuelManagementInterface(const std::map<std::string, double>& config)
    : system_config_(config)
    , current_operating_mode_(FuelSystemMode::NORMAL)
    , system_initialized_(false)
    , system_operational_(false)
    , emergency_procedures_active_(false)
    , consecutive_fault_checks_(0)
{
    // Initialize system start time
    system_start_time_ = std::chrono::steady_clock::now();
    last_update_time_ = system_start_time_;
    last_fault_check_ = system_start_time_;
    
    // Initialize performance metrics
    performance_metrics_.monitoring_start_time = system_start_time_;
    performance_metrics_.last_update_time = system_start_time_;
    performance_metrics_.timing_compliance = true;
    performance_metrics_.accuracy_compliance = true;
    
    // Set default configuration values if not provided
    if (system_config_.find("low_fuel_threshold") == system_config_.end()) {
        system_config_["low_fuel_threshold"] = LOW_FUEL_WARNING_THRESHOLD;
    }
    if (system_config_.find("critical_fuel_threshold") == system_config_.end()) {
        system_config_["critical_fuel_threshold"] = CRITICAL_FUEL_WARNING_THRESHOLD;
    }
    if (system_config_.find("fuel_imbalance_threshold") == system_config_.end()) {
        system_config_["fuel_imbalance_threshold"] = FUEL_IMBALANCE_THRESHOLD_LBS;
    }
    
    // Initialize fuel system data
    current_fuel_data_.operating_mode = FuelSystemMode::NORMAL;
    current_fuel_data_.data_valid = false;
    current_fuel_data_.last_update_time = system_start_time_;
    
    logFuelSystemOperation("FuelManagementInterface", StatusCode::SUCCESS, "Constructor completed");
}

FuelManagementInterface::~FuelManagementInterface() {
    if (system_initialized_.load()) {
        shutdown();
    }
}

StatusCode FuelManagementInterface::initialize() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    try {
        // Check if already initialized
        if (system_initialized_.load()) {
            return StatusCode::ALREADY_INITIALIZED;
        }
        
        // Initialize all fuel quantity sensors
        for (auto& sensor : fuel_quantity_sensors_) {
            StatusCode sensor_status = sensor->initialize();
            if (sensor_status != StatusCode::SUCCESS) {
                logFuelSystemOperation("initialize", sensor_status, 
                    "Failed to initialize fuel quantity sensor: " + sensor->getSensorId());
                return sensor_status;
            }
        }
        
        // Initialize all fuel flow sensors
        for (auto& sensor : fuel_flow_sensors_) {
            StatusCode sensor_status = sensor->initialize();
            if (sensor_status != StatusCode::SUCCESS) {
                logFuelSystemOperation("initialize", sensor_status,
                    "Failed to initialize fuel flow sensor: " + sensor->getSensorId());
                return sensor_status;
            }
        }
        
        // Initialize performance monitoring
        performance_metrics_.monitoring_start_time = std::chrono::steady_clock::now();
        
        // Run initial built-in tests
        StatusCode bit_status = runBuiltInTests();
        if (bit_status != StatusCode::SUCCESS) {
            logFuelSystemOperation("initialize", bit_status, "Built-in tests failed");
            return bit_status;
        }
        
        // Mark system as initialized and operational
        system_initialized_.store(true);
        system_operational_.store(true);
        
        logFuelSystemOperation("initialize", StatusCode::SUCCESS, "System initialized successfully");
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        logFuelSystemOperation("initialize", StatusCode::INTERNAL_ERROR, 
            "Exception during initialization: " + std::string(e.what()));
        return StatusCode::INTERNAL_ERROR;
    }
}

StatusCode FuelManagementInterface::shutdown() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    try {
        // Mark system as not operational
        system_operational_.store(false);
        
        // Clear all warnings and faults
        active_warnings_.clear();
        system_faults_.clear();
        
        // Reset emergency procedures
        emergency_procedures_active_ = false;
        active_emergency_type_.clear();
        
        // Mark system as not initialized
        system_initialized_.store(false);
        
        logFuelSystemOperation("shutdown", StatusCode::SUCCESS, "System shutdown completed");
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        logFuelSystemOperation("shutdown", StatusCode::INTERNAL_ERROR,
            "Exception during shutdown: " + std::string(e.what()));
        return StatusCode::INTERNAL_ERROR;
    }
}

StatusCode FuelManagementInterface::addFuelQuantitySensor(std::unique_ptr<FuelQuantitySensor> sensor) {
    std::lock_guard<std::mutex> lock(sensor_mutex_);
    
    if (!sensor) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    // Check if we're at maximum sensor capacity
    if (fuel_quantity_sensors_.size() >= MAX_FUEL_TANKS) {
        logFuelSystemOperation("addFuelQuantitySensor", StatusCode::RESOURCE_LIMIT_EXCEEDED,
            "Maximum number of fuel quantity sensors reached");
        return StatusCode::RESOURCE_LIMIT_EXCEEDED;
    }
    
    // Add sensor to collection
    fuel_quantity_sensors_.push_back(std::move(sensor));
    
    logFuelSystemOperation("addFuelQuantitySensor", StatusCode::SUCCESS,
        "Fuel quantity sensor added successfully");
    return StatusCode::SUCCESS;
}

StatusCode FuelManagementInterface::addFuelFlowSensor(std::unique_ptr<FuelFlowSensor> sensor) {
    std::lock_guard<std::mutex> lock(sensor_mutex_);
    
    if (!sensor) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    // Check if we're at maximum sensor capacity
    if (fuel_flow_sensors_.size() >= MAX_FUEL_TANKS) {
        logFuelSystemOperation("addFuelFlowSensor", StatusCode::RESOURCE_LIMIT_EXCEEDED,
            "Maximum number of fuel flow sensors reached");
        return StatusCode::RESOURCE_LIMIT_EXCEEDED;
    }
    
    // Add sensor to collection
    fuel_flow_sensors_.push_back(std::move(sensor));
    
    logFuelSystemOperation("addFuelFlowSensor", StatusCode::SUCCESS,
        "Fuel flow sensor added successfully");
    return StatusCode::SUCCESS;
}

StatusCode FuelManagementInterface::updateFuelData() {
    auto start_time = std::chrono::steady_clock::now();
    
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    try {
        // Check if system is operational
        if (!system_operational_.load()) {
            return StatusCode::SYSTEM_NOT_OPERATIONAL;
        }
        
        // Clear previous tank data
        current_fuel_data_.tank_data.clear();
        
        // Update data from all fuel quantity sensors
        for (const auto& sensor : fuel_quantity_sensors_) {
            StatusCode read_status = sensor->read();
            if (read_status == StatusCode::SUCCESS && sensor->isValid()) {
                FuelQuantityData quantity_data = sensor->getFuelQuantityData();
                
                // Validate sensor data
                if (validateSensorData(quantity_data)) {
                    // Find or create tank data entry
                    FuelTankType tank_type = sensor->getTankType();
                    auto tank_it = std::find_if(current_fuel_data_.tank_data.begin(),
                                               current_fuel_data_.tank_data.end(),
                                               [tank_type](const FuelTankData& tank) {
                                                   return tank.tank_type == tank_type;
                                               });
                    
                    if (tank_it == current_fuel_data_.tank_data.end()) {
                        // Create new tank data entry
                        FuelTankData new_tank;
                        new_tank.tank_type = tank_type;
                        new_tank.tank_identifier = sensor->getSensorId();
                        new_tank.quantity_data = quantity_data;
                        new_tank.last_update_time = std::chrono::steady_clock::now();
                        current_fuel_data_.tank_data.push_back(new_tank);
                    } else {
                        // Update existing tank data
                        tank_it->quantity_data = quantity_data;
                        tank_it->last_update_time = std::chrono::steady_clock::now();
                    }
                }
            }
        }
        
        // Update data from all fuel flow sensors
        for (const auto& sensor : fuel_flow_sensors_) {
            StatusCode read_status = sensor->read();
            if (read_status == StatusCode::SUCCESS && sensor->isValid()) {
                FuelFlowData flow_data = sensor->getFuelFlowData();
                
                // Validate sensor data
                if (validateSensorData(flow_data)) {
                    // Find corresponding tank data entry
                    FuelTankType tank_type = sensor->getTankType();
                    auto tank_it = std::find_if(current_fuel_data_.tank_data.begin(),
                                               current_fuel_data_.tank_data.end(),
                                               [tank_type](const FuelTankData& tank) {
                                                   return tank.tank_type == tank_type;
                                               });
                    
                    if (tank_it != current_fuel_data_.tank_data.end()) {
                        // Update existing tank flow data
                        tank_it->flow_data = flow_data;
                        tank_it->last_update_time = std::chrono::steady_clock::now();
                    }
                }
            }
        }
        
        // Calculate total fuel quantities and flows
        current_fuel_data_.total_fuel_quantity_lbs = 0.0;
        current_fuel_data_.total_fuel_quantity_gallons = 0.0;
        current_fuel_data_.total_fuel_flow_lbs_per_hour = 0.0;
        current_fuel_data_.total_fuel_flow_gph = 0.0;
        
        for (const auto& tank : current_fuel_data_.tank_data) {
            current_fuel_data_.total_fuel_quantity_lbs += tank.quantity_data.fuel_quantity_lbs;
            current_fuel_data_.total_fuel_quantity_gallons += tank.quantity_data.fuel_quantity_gallons;
            current_fuel_data_.total_fuel_flow_lbs_per_hour += tank.flow_data.fuel_flow_lbs_per_hour;
            current_fuel_data_.total_fuel_flow_gph += tank.flow_data.fuel_flow_gph;
        }
        
        // Calculate fuel center of gravity
        double cg_x, cg_y, cg_z;
        StatusCode cg_status = calculateFuelCenterOfGravity(current_fuel_data_.tank_data, cg_x, cg_y, cg_z);
        if (cg_status == StatusCode::SUCCESS) {
            current_fuel_data_.fuel_center_of_gravity_x = cg_x;
            current_fuel_data_.fuel_center_of_gravity_y = cg_y;
            current_fuel_data_.fuel_center_of_gravity_z = cg_z;
        }
        
        // Calculate time to fuel exhaustion
        if (current_fuel_data_.total_fuel_flow_gph > 0.0) {
            double hours_remaining = current_fuel_data_.total_fuel_quantity_gallons / current_fuel_data_.total_fuel_flow_gph;
            current_fuel_data_.time_to_fuel_exhaustion = 
                std::chrono::milliseconds(static_cast<int64_t>(hours_remaining * 3600000));
        }
        
        // Check for warnings
        active_warnings_ = checkFuelSystemWarnings(current_fuel_data_);
        
        // Update system status
        current_fuel_data_.operating_mode = current_operating_mode_;
        current_fuel_data_.data_valid = true;
        current_fuel_data_.last_update_time = std::chrono::steady_clock::now();
        
        // Update performance metrics
        auto end_time = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
        double latency_ms = duration.count();
        
        auto time_since_last_update = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - last_update_time_);
        double update_rate_hz = 1000.0 / time_since_last_update.count();
        
        updatePerformanceMetrics(latency_ms, update_rate_hz);
        last_update_time_ = end_time;
        
        // Detect system faults
        detectFuelSystemFaults();
        
        logFuelSystemOperation("updateFuelData", StatusCode::SUCCESS, 
            "Fuel data updated successfully");
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        logFuelSystemOperation("updateFuelData", StatusCode::INTERNAL_ERROR,
            "Exception during fuel data update: " + std::string(e.what()));
        return StatusCode::INTERNAL_ERROR;
    }
}

FuelSystemData FuelManagementInterface::getFuelSystemData() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return current_fuel_data_;
}

FuelTankData FuelManagementInterface::getFuelTankData(FuelTankType tank_type) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    auto tank_it = std::find_if(current_fuel_data_.tank_data.begin(),
                               current_fuel_data_.tank_data.end(),
                               [tank_type](const FuelTankData& tank) {
                                   return tank.tank_type == tank_type;
                               });
    
    if (tank_it != current_fuel_data_.tank_data.end()) {
        return *tank_it;
    }
    
    // Return empty tank data if not found
    FuelTankData empty_tank;
    empty_tank.tank_type = tank_type;
    empty_tank.tank_identifier = "NOT_FOUND";
    return empty_tank;
}

double FuelManagementInterface::getTotalFuelQuantity() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return current_fuel_data_.total_fuel_quantity_lbs;
}

double FuelManagementInterface::getTotalFuelFlow() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return current_fuel_data_.total_fuel_flow_gph;
}

StatusCode FuelManagementInterface::getFuelCenterOfGravity(double& cg_x, double& cg_y, double& cg_z) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    if (!current_fuel_data_.data_valid) {
        return StatusCode::INVALID_DATA;
    }
    
    cg_x = current_fuel_data_.fuel_center_of_gravity_x;
    cg_y = current_fuel_data_.fuel_center_of_gravity_y;
    cg_z = current_fuel_data_.fuel_center_of_gravity_z;
    
    return StatusCode::SUCCESS;
}

std::chrono::milliseconds FuelManagementInterface::getTimeToFuelExhaustion(double current_fuel_flow_gph) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    if (current_fuel_flow_gph <= 0.0 || current_fuel_data_.total_fuel_quantity_gallons <= 0.0) {
        return std::chrono::milliseconds::max();
    }
    
    double hours_remaining = current_fuel_data_.total_fuel_quantity_gallons / current_fuel_flow_gph;
    return std::chrono::milliseconds(static_cast<int64_t>(hours_remaining * 3600000));
}

std::vector<std::string> FuelManagementInterface::getFuelSystemWarnings() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return active_warnings_;
}

StatusCode FuelManagementInterface::runBuiltInTests() {
    std::lock_guard<std::mutex> lock(sensor_mutex_);
    
    try {
        // Run built-in tests on all fuel quantity sensors
        for (const auto& sensor : fuel_quantity_sensors_) {
            StatusCode test_status = sensor->runBuiltInTest();
            if (test_status != StatusCode::SUCCESS) {
                logFuelSystemOperation("runBuiltInTests", test_status,
                    "Built-in test failed for fuel quantity sensor: " + sensor->getSensorId());
                return test_status;
            }
        }
        
        // Run built-in tests on all fuel flow sensors
        for (const auto& sensor : fuel_flow_sensors_) {
            StatusCode test_status = sensor->runBuiltInTest();
            if (test_status != StatusCode::SUCCESS) {
                logFuelSystemOperation("runBuiltInTests", test_status,
                    "Built-in test failed for fuel flow sensor: " + sensor->getSensorId());
                return test_status;
            }
        }
        
        logFuelSystemOperation("runBuiltInTests", StatusCode::SUCCESS,
            "All built-in tests passed successfully");
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        logFuelSystemOperation("runBuiltInTests", StatusCode::INTERNAL_ERROR,
            "Exception during built-in tests: " + std::string(e.what()));
        return StatusCode::INTERNAL_ERROR;
    }
}

FuelPerformanceMetrics FuelManagementInterface::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return performance_metrics_;
}

bool FuelManagementInterface::isFuelSystemOperational() const {
    return system_operational_.load();
}

uint32_t FuelManagementInterface::getOperationalQuantitySensorCount() const {
    std::lock_guard<std::mutex> lock(sensor_mutex_);
    
    uint32_t count = 0;
    for (const auto& sensor : fuel_quantity_sensors_) {
        if (sensor->isValid() && sensor->getSensorStatus() == FuelSensorStatus::OPERATIONAL) {
            count++;
        }
    }
    return count;
}

uint32_t FuelManagementInterface::getOperationalFlowSensorCount() const {
    std::lock_guard<std::mutex> lock(sensor_mutex_);
    
    uint32_t count = 0;
    for (const auto& sensor : fuel_flow_sensors_) {
        if (sensor->isValid() && sensor->getSensorStatus() == FuelSensorStatus::OPERATIONAL) {
            count++;
        }
    }
    return count;
}

bool FuelManagementInterface::validateSensorData(const FuelQuantityData& sensor_data) const {
    // Check if data is marked as valid
    if (!sensor_data.data_valid) {
        return false;
    }
    
    // Check data age
    auto current_time = std::chrono::steady_clock::now();
    auto data_age = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - sensor_data.last_update_time);
    if (data_age > FuelValidationCriteria::MAX_DATA_AGE) {
        return false;
    }
    
    // Check sensor status
    if (sensor_data.sensor_status != FuelSensorStatus::OPERATIONAL) {
        return false;
    }
    
    // Check for reasonable fuel quantity values
    if (sensor_data.fuel_quantity_lbs < 0.0 || sensor_data.fuel_quantity_lbs > 50000.0) {
        return false;
    }
    
    // Check fuel density
    if (sensor_data.fuel_density_lbs_per_gal < 5.0 || sensor_data.fuel_density_lbs_per_gal > 8.0) {
        return false;
    }
    
    // Check sensor accuracy
    if (sensor_data.sensor_accuracy_percent > MAX_SENSOR_ACCURACY_ERROR) {
        return false;
    }
    
    return true;
}

bool FuelManagementInterface::validateSensorData(const FuelFlowData& sensor_data) const {
    // Check if data is marked as valid
    if (!sensor_data.data_valid) {
        return false;
    }
    
    // Check data age
    auto current_time = std::chrono::steady_clock::now();
    auto data_age = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - sensor_data.last_update_time);
    if (data_age > FuelValidationCriteria::MAX_DATA_AGE) {
        return false;
    }
    
    // Check sensor status
    if (sensor_data.sensor_status != FuelSensorStatus::OPERATIONAL) {
        return false;
    }
    
    // Check for reasonable fuel flow values
    if (sensor_data.fuel_flow_gph < 0.0 || sensor_data.fuel_flow_gph > 1000.0) {
        return false;
    }
    
    if (sensor_data.fuel_flow_lbs_per_hour < 0.0 || sensor_data.fuel_flow_lbs_per_hour > 6000.0) {
        return false;
    }
    
    return true;
}

void FuelManagementInterface::updatePerformanceMetrics(double latency_ms, double update_rate_hz) {
    performance_metrics_.total_updates++;
    performance_metrics_.current_update_rate_hz = update_rate_hz;
    performance_metrics_.last_update_time = std::chrono::steady_clock::now();
    
    // Update average update rate
    if (performance_metrics_.total_updates == 1) {
        performance_metrics_.avg_update_rate_hz = update_rate_hz;
        performance_metrics_.min_update_rate_hz = update_rate_hz;
    } else {
        performance_metrics_.avg_update_rate_hz = 
            (performance_metrics_.avg_update_rate_hz * (performance_metrics_.total_updates - 1) + update_rate_hz) / 
            performance_metrics_.total_updates;
        performance_metrics_.min_update_rate_hz = std::min(performance_metrics_.min_update_rate_hz, update_rate_hz);
    }
    
    // Update latency metrics
    performance_metrics_.avg_data_latency_ms = 
        (performance_metrics_.avg_data_latency_ms * (performance_metrics_.total_updates - 1) + latency_ms) / 
        performance_metrics_.total_updates;
    performance_metrics_.max_data_latency_ms = std::max(performance_metrics_.max_data_latency_ms, latency_ms);
    
    // Check timing compliance
    if (update_rate_hz < MIN_UPDATE_RATE_HZ) {
        performance_metrics_.timing_violations++;
        performance_metrics_.timing_compliance = false;
    }
    
    if (latency_ms > MAX_DATA_LATENCY_MS) {
        performance_metrics_.timing_violations++;
        performance_metrics_.timing_compliance = false;
    }
}

StatusCode FuelManagementInterface::detectFuelSystemFaults() {
    auto current_time = std::chrono::steady_clock::now();
    
    // Check fault detection timing
    auto time_since_last_fault_check = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - last_fault_check_);
    if (time_since_last_fault_check.count() > MAX_FAULT_DETECTION_TIME_MS) {
        performance_metrics_.timing_violations++;
    }
    
    last_fault_check_ = current_time;
    consecutive_fault_checks_++;
    
    // Clear previous faults
    std::lock_guard<std::mutex> lock(fault_mutex_);
    system_faults_.clear();
    
    // Check sensor faults
    for (const auto& sensor : fuel_quantity_sensors_) {
        if (!sensor->isValid() || sensor->getSensorStatus() != FuelSensorStatus::OPERATIONAL) {
            system_faults_.push_back("Fuel quantity sensor fault: " + sensor->getSensorId());
            performance_metrics_.sensor_faults++;
        }
    }
    
    for (const auto& sensor : fuel_flow_sensors_) {
        if (!sensor->isValid() || sensor->getSensorStatus() != FuelSensorStatus::OPERATIONAL) {
            system_faults_.push_back("Fuel flow sensor fault: " + sensor->getSensorId());
            performance_metrics_.sensor_faults++;
        }
    }
    
    // Check data validation faults
    if (!current_fuel_data_.data_valid) {
        system_faults_.push_back("Invalid fuel system data");
        performance_metrics_.data_validation_failures++;
    }
    
    // Check timing faults
    if (performance_metrics_.current_update_rate_hz < MIN_UPDATE_RATE_HZ) {
        system_faults_.push_back("Fuel system update rate below minimum");
    }
    
    if (performance_metrics_.max_data_latency_ms > MAX_DATA_LATENCY_MS) {
        system_faults_.push_back("Fuel system data latency exceeded maximum");
    }
    
    return StatusCode::SUCCESS;
}

StatusCode FuelManagementInterface::calculateFuelCenterOfGravity(const std::vector<FuelTankData>& tank_data,
                                                                double& cg_x, double& cg_y, double& cg_z) const {
    double total_fuel_weight = 0.0;
    double weighted_cg_x = 0.0;
    double weighted_cg_y = 0.0;
    double weighted_cg_z = 0.0;
    
    for (const auto& tank : tank_data) {
        if (tank.quantity_data.data_valid && tank.quantity_data.fuel_quantity_lbs > 0.0) {
            total_fuel_weight += tank.quantity_data.fuel_quantity_lbs;
            weighted_cg_x += tank.quantity_data.fuel_quantity_lbs * tank.center_of_gravity_x;
            weighted_cg_y += tank.quantity_data.fuel_quantity_lbs * tank.center_of_gravity_y;
            weighted_cg_z += tank.quantity_data.fuel_quantity_lbs * tank.center_of_gravity_z;
        }
    }
    
    if (total_fuel_weight > 0.0) {
        cg_x = weighted_cg_x / total_fuel_weight;
        cg_y = weighted_cg_y / total_fuel_weight;
        cg_z = weighted_cg_z / total_fuel_weight;
        return StatusCode::SUCCESS;
    }
    
    // No fuel or invalid data
    cg_x = cg_y = cg_z = 0.0;
    return StatusCode::INVALID_DATA;
}

std::vector<std::string> FuelManagementInterface::checkFuelSystemWarnings(const FuelSystemData& fuel_data) const {
    std::vector<std::string> warnings;
    
    // Check for low fuel warning
    double total_capacity = 0.0;
    for (const auto& tank : fuel_data.tank_data) {
        total_capacity += tank.max_capacity_lbs;
    }
    
    if (total_capacity > 0.0) {
        double fuel_percentage = fuel_data.total_fuel_quantity_lbs / total_capacity;
        
        if (fuel_percentage <= system_config_.at("critical_fuel_threshold")) {
            warnings.push_back("CRITICAL FUEL - Fuel quantity critically low");
        } else if (fuel_percentage <= system_config_.at("low_fuel_threshold")) {
            warnings.push_back("LOW FUEL - Fuel quantity below normal levels");
        }
    }
    
    // Check for fuel imbalance
    if (fuel_data.tank_data.size() >= 2) {
        double max_fuel = 0.0;
        double min_fuel = std::numeric_limits<double>::max();
        
        for (const auto& tank : fuel_data.tank_data) {
            if (tank.quantity_data.data_valid) {
                max_fuel = std::max(max_fuel, tank.quantity_data.fuel_quantity_lbs);
                min_fuel = std::min(min_fuel, tank.quantity_data.fuel_quantity_lbs);
            }
        }
        
        if ((max_fuel - min_fuel) > system_config_.at("fuel_imbalance_threshold")) {
            warnings.push_back("FUEL IMBALANCE - Significant fuel imbalance detected");
        }
    }
    
    // Check for sensor faults
    for (const auto& tank : fuel_data.tank_data) {
        if (!tank.quantity_data.data_valid) {
            warnings.push_back("SENSOR FAULT - Fuel quantity sensor fault in tank " + tank.tank_identifier);
        }
        if (!tank.flow_data.data_valid) {
            warnings.push_back("SENSOR FAULT - Fuel flow sensor fault in tank " + tank.tank_identifier);
        }
    }
    
    return warnings;
}

void FuelManagementInterface::logFuelSystemOperation(const std::string& operation, 
                                                    StatusCode result, 
                                                    const std::string& additional_data) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    std::ostringstream log_entry;
    log_entry << "[" << std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - system_start_time_).count() << "ms] ";
    log_entry << operation << " - Result: " << static_cast<int>(result);
    
    if (!additional_data.empty()) {
        log_entry << " - " << additional_data;
    }
    
    certification_log_.push_back(log_entry.str());
    
    // Keep certification log size manageable
    if (certification_log_.size() > 1000) {
        certification_log_.erase(certification_log_.begin());
    }
}

// FuelSystemManager implementation
FuelSystemManager::FuelSystemManager(std::shared_ptr<FuelManagementInterface> primary_interface)
    : primary_interface_(primary_interface) {
}

StatusCode FuelSystemManager::initialize() {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    if (!primary_interface_) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    StatusCode status = primary_interface_->initialize();
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Initialize backup interfaces
    for (auto& backup : backup_interfaces_) {
        StatusCode backup_status = backup->initialize();
        if (backup_status != StatusCode::SUCCESS) {
            // Log backup interface failure but continue
            // In a real system, this would be logged appropriately
        }
    }
    
    return StatusCode::SUCCESS;
}

StatusCode FuelSystemManager::addBackupInterface(std::shared_ptr<FuelManagementInterface> backup_interface) {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    if (!backup_interface) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    backup_interfaces_.push_back(backup_interface);
    return StatusCode::SUCCESS;
}

StatusCode FuelSystemManager::processFuelSystemManagement(const AircraftState& aircraft_state) {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    // Process primary interface
    StatusCode primary_status = primary_interface_->updateFuelData();
    if (primary_status != StatusCode::SUCCESS) {
        // Try backup interfaces
        for (auto& backup : backup_interfaces_) {
            StatusCode backup_status = backup->updateFuelData();
            if (backup_status == StatusCode::SUCCESS) {
                // Backup interface succeeded
                break;
            }
        }
    }
    
    // Process system integration
    return primary_interface_->processSystemIntegration(aircraft_state);
}

FuelSystemData FuelSystemManager::getConsolidatedFuelData() const {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    // Return primary interface data
    // In a real system, this would consolidate data from all interfaces
    return primary_interface_->getFuelSystemData();
}

bool FuelSystemManager::checkFuelSystemRedundancy() const {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    // Check if primary interface is operational
    if (!primary_interface_->isFuelSystemOperational()) {
        return false;
    }
    
    // Check if at least one backup interface is operational
    for (const auto& backup : backup_interfaces_) {
        if (backup->isFuelSystemOperational()) {
            return true;
        }
    }
    
    // No backup interfaces operational
    return backup_interfaces_.empty(); // Single interface system
}

} // namespace ap