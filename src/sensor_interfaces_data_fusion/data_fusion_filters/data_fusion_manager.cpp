#include "data_fusion.h"
#include <algorithm>
#include <iostream>

namespace ap {

DataFusionManager::DataFusionManager()
    : initialized_(false) {
}

DataFusionManager::~DataFusionManager() {
    // Clean up resources
    filters_.clear();
}

StatusCode DataFusionManager::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Initialize all filters
    bool all_initialized = true;
    
    for (auto& filter : filters_) {
        if (filter->initialize() != StatusCode::OK) {
            all_initialized = false;
            std::cerr << "Failed to initialize data fusion filter" << std::endl;
        }
    }
    
    initialized_ = all_initialized;
    
    return all_initialized ? StatusCode::OK : StatusCode::ERROR_GENERAL;
}

StatusCode DataFusionManager::update(const SensorData& sensor_data) {
    // Update all filters
    std::vector<AircraftState> states;
    
    for (auto& filter : filters_) {
        if (filter->update(sensor_data) == StatusCode::OK && filter->isValid()) {
            states.push_back(filter->getFilteredState());
        }
    }
    
    // Check if we have any valid states
    if (states.empty()) {
        return StatusCode::ERROR_GENERAL;
    }
    
    // Combine states from all valid filters
    AircraftState combined_state = combineStates(states);
    
    // Update the fused state
    {
        std::lock_guard<std::mutex> lock(mutex_);
        fused_state_ = combined_state;
    }
    
    return StatusCode::OK;
}

AircraftState DataFusionManager::getFusedState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return fused_state_;
}

StatusCode DataFusionManager::addFilter(std::unique_ptr<DataFusionFilter> filter) {
    if (!filter) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    filters_.push_back(std::move(filter));
    
    return StatusCode::OK;
}

int DataFusionManager::getValidFilterCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return std::count_if(filters_.begin(), filters_.end(),
                        [](const auto& filter) { return filter->isValid(); });
}

bool DataFusionManager::isValid() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if we have at least one valid filter
    return initialized_ && std::any_of(filters_.begin(), filters_.end(),
                                     [](const auto& filter) { return filter->isValid(); });
}

AircraftState DataFusionManager::combineStates(const std::vector<AircraftState>& states) const {
    // If only one state, return it directly
    if (states.size() == 1) {
        return states[0];
    }
    
    // Otherwise, average the states
    AircraftState combined;
    
    // Initialize sums
    combined.attitude.pitch = 0.0;
    combined.attitude.roll = 0.0;
    combined.attitude.yaw = 0.0;
    combined.pitch_rate = 0.0;
    combined.roll_rate = 0.0;
    combined.yaw_rate = 0.0;
    combined.nx = 0.0;
    combined.ny = 0.0;
    combined.nz = 0.0;
    combined.airspeed = 0.0;
    combined.altitude = 0.0;
    combined.angle_of_attack = 0.0;
    combined.sideslip_angle = 0.0;
    
    // Sum all states
    for (const auto& state : states) {
        combined.attitude.pitch += state.attitude.pitch;
        combined.attitude.roll += state.attitude.roll;
        combined.attitude.yaw += state.attitude.yaw;
        combined.pitch_rate += state.pitch_rate;
        combined.roll_rate += state.roll_rate;
        combined.yaw_rate += state.yaw_rate;
        combined.nx += state.nx;
        combined.ny += state.ny;
        combined.nz += state.nz;
        combined.airspeed += state.airspeed;
        combined.altitude += state.altitude;
        combined.angle_of_attack += state.angle_of_attack;
        combined.sideslip_angle += state.sideslip_angle;
    }
    
    // Calculate averages
    int num_states = static_cast<int>(states.size());
    combined.attitude.pitch /= num_states;
    combined.attitude.roll /= num_states;
    combined.attitude.yaw /= num_states;
    combined.pitch_rate /= num_states;
    combined.roll_rate /= num_states;
    combined.yaw_rate /= num_states;
    combined.nx /= num_states;
    combined.ny /= num_states;
    combined.nz /= num_states;
    combined.airspeed /= num_states;
    combined.altitude /= num_states;
    combined.angle_of_attack /= num_states;
    combined.sideslip_angle /= num_states;
    
    // Normalize heading to [0, 360) range
    while (combined.attitude.yaw >= 360.0) {
        combined.attitude.yaw -= 360.0;
    }
    while (combined.attitude.yaw < 0.0) {
        combined.attitude.yaw += 360.0;
    }
    
    return combined;
}

} // namespace ap