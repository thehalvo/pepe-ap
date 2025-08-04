#include "control_surface_feedback_monitor.h"
#include <algorithm>
#include <cmath>

namespace ap {

ControlSurfaceFeedbackMonitor::ControlSurfaceFeedbackMonitor(
    const ControlSurfaceMonitorConfig& config)
    : config_(config),
      last_update_time_(std::chrono::steady_clock::now()),
      last_fault_check_time_(std::chrono::steady_clock::now()) {
    
    // Initialize surface states
    for (auto& state : surface_states_) {
        state.position.timestamp = std::chrono::steady_clock::now();
        state.position.sensor_valid = false;
        state.health.fault = ControlSurfaceFault::NONE;
        state.health.health_score = 1.0;
        state.health.fault_count = 0;
        state.health.degraded_mode = false;
        state.last_movement_time = std::chrono::steady_clock::now();
    }
}

void ControlSurfaceFeedbackMonitor::update(
    const ControlCommands& commands,
    const std::vector<ControlSurfacePosition>& feedback,
    double dt) {
    
    auto now = std::chrono::steady_clock::now();
    
    // Map commands to surface positions
    std::unordered_map<ControlSurfaceType, double> commanded_positions = {
        {ControlSurfaceType::ELEVATOR, commands.elevator},
        {ControlSurfaceType::AILERON_LEFT, commands.aileron},
        {ControlSurfaceType::AILERON_RIGHT, -commands.aileron},
        {ControlSurfaceType::RUDDER, commands.rudder}
    };
    
    // Update surface positions and check for faults
    for (const auto& fb : feedback) {
        auto surface_index = static_cast<size_t>(fb.type);
        if (surface_index >= surface_states_.size()) continue;
        
        auto& state = surface_states_[surface_index];
        state.position = fb;
        
        // Apply filtering
        double filtered_pos = filterPosition(state, fb.actual_position);
        
        // Get commanded position if available
        auto cmd_it = commanded_positions.find(fb.type);
        if (cmd_it != commanded_positions.end()) {
            double commanded = cmd_it->second;
            
            // Check for various fault conditions
            auto fault = checkPositionMismatch(state, commanded, filtered_pos);
            if (fault == ControlSurfaceFault::NONE) {
                fault = checkStuckSurface(state, filtered_pos, dt);
            }
            if (fault == ControlSurfaceFault::NONE) {
                fault = checkOscillation(state, filtered_pos);
            }
            if (fault == ControlSurfaceFault::NONE) {
                fault = checkRateLimit(state, fb.type, dt);
            }
            
            state.health.fault = fault;
            if (fault != ControlSurfaceFault::NONE) {
                state.health.fault_count++;
                state.health.last_fault_time = now;
                logFault(fb.type, fault, "Fault detected during monitoring");
            }
        }
        
        // Update health score
        updateHealthScore(state);
    }
    
    // Check for asymmetric deployments
    checkAsymmetry(ControlSurfaceType::AILERON_LEFT, ControlSurfaceType::AILERON_RIGHT);
    checkAsymmetry(ControlSurfaceType::FLAP_LEFT, ControlSurfaceType::FLAP_RIGHT);
    checkAsymmetry(ControlSurfaceType::SPOILER_LEFT, ControlSurfaceType::SPOILER_RIGHT);
    
    last_update_time_ = now;
}

std::optional<ControlSurfacePosition> ControlSurfaceFeedbackMonitor::getSurfacePosition(
    ControlSurfaceType type) const {
    
    auto index = static_cast<size_t>(type);
    if (index < surface_states_.size() && surface_states_[index].position.sensor_valid) {
        return surface_states_[index].position;
    }
    return std::nullopt;
}

ControlSurfaceHealth ControlSurfaceFeedbackMonitor::getSurfaceHealth(
    ControlSurfaceType type) const {
    
    auto index = static_cast<size_t>(type);
    if (index < surface_states_.size()) {
        return surface_states_[index].health;
    }
    
    ControlSurfaceHealth health;
    health.type = type;
    health.fault = ControlSurfaceFault::SENSOR_FAILURE;
    health.health_score = 0.0;
    return health;
}

std::vector<ControlSurfaceHealth> ControlSurfaceFeedbackMonitor::getAllSurfaceHealth() const {
    std::vector<ControlSurfaceHealth> health_list;
    
    for (size_t i = 0; i < surface_states_.size(); ++i) {
        if (surface_states_[i].monitoring_enabled) {
            health_list.push_back(surface_states_[i].health);
        }
    }
    
    return health_list;
}

bool ControlSurfaceFeedbackMonitor::hasCriticalFault() const {
    for (const auto& state : surface_states_) {
        if (state.monitoring_enabled && 
            (state.health.fault == ControlSurfaceFault::STUCK_SURFACE ||
             state.health.fault == ControlSurfaceFault::HYDRAULIC_PRESSURE_LOSS ||
             state.health.fault == ControlSurfaceFault::ACTUATOR_OVERLOAD)) {
            return true;
        }
    }
    return false;
}

std::vector<std::pair<ControlSurfaceType, ControlSurfaceFault>> 
ControlSurfaceFeedbackMonitor::getActiveFaults() const {
    
    std::vector<std::pair<ControlSurfaceType, ControlSurfaceFault>> faults;
    
    for (size_t i = 0; i < surface_states_.size(); ++i) {
        if (surface_states_[i].monitoring_enabled && 
            surface_states_[i].health.fault != ControlSurfaceFault::NONE) {
            faults.emplace_back(static_cast<ControlSurfaceType>(i), 
                               surface_states_[i].health.fault);
        }
    }
    
    return faults;
}

void ControlSurfaceFeedbackMonitor::resetFaults() {
    for (auto& state : surface_states_) {
        state.health.fault = ControlSurfaceFault::NONE;
        state.health.fault_count = 0;
        state.health.health_score = 1.0;
        state.health.degraded_mode = false;
    }
    total_fault_count_ = 0;
}

void ControlSurfaceFeedbackMonitor::setSurfaceMonitoringEnabled(
    ControlSurfaceType type, bool enabled) {
    
    auto index = static_cast<size_t>(type);
    if (index < surface_states_.size()) {
        surface_states_[index].monitoring_enabled = enabled;
    }
}

void ControlSurfaceFeedbackMonitor::setRedundancyManager(
    std::shared_ptr<RedundancyManager> redundancy_mgr) {
    redundancy_manager_ = redundancy_mgr;
}

bool ControlSurfaceFeedbackMonitor::performBuiltInTest() {
    // Perform built-in test
    bool test_passed = true;
    
    // Test each surface monitoring capability
    for (auto& state : surface_states_) {
        if (state.monitoring_enabled) {
            // Simulate test conditions
            // In real implementation, this would test sensor connectivity,
            // signal integrity, and processing algorithms
            
            // For now, assume test passes if no current faults
            if (state.health.fault != ControlSurfaceFault::NONE) {
                test_passed = false;
            }
        }
    }
    
    if (test_passed) {
        bit_pass_count_++;
    } else {
        bit_fail_count_++;
    }
    
    return test_passed;
}

ControlSurfaceFault ControlSurfaceFeedbackMonitor::checkPositionMismatch(
    SurfaceMonitorState& state, double commanded, double actual) {
    
    double error = std::abs(commanded - actual);
    state.position.position_error = error;
    
    // Convert normalized error to degrees for comparison
    double error_deg = error * 30.0; // Assume ±30° max deflection
    
    if (error_deg > config_.position_error_fault_deg) {
        return ControlSurfaceFault::POSITION_MISMATCH;
    }
    
    return ControlSurfaceFault::NONE;
}

ControlSurfaceFault ControlSurfaceFeedbackMonitor::checkStuckSurface(
    SurfaceMonitorState& state, double current_position, double dt) {
    
    double movement = std::abs(current_position - state.last_position);
    double movement_deg = movement * 30.0; // Convert to degrees
    
    if (movement_deg > config_.stuck_threshold_deg) {
        state.last_movement_time = std::chrono::steady_clock::now();
        state.last_position = current_position;
    } else {
        // Check if surface has been stuck too long
        auto stuck_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - state.last_movement_time).count();
        
        if (stuck_duration > config_.stuck_timeout_ms) {
            return ControlSurfaceFault::STUCK_SURFACE;
        }
    }
    
    return ControlSurfaceFault::NONE;
}

ControlSurfaceFault ControlSurfaceFeedbackMonitor::checkOscillation(
    SurfaceMonitorState& state, double current_position) {
    
    // Add to position history
    state.position_history[state.history_index] = current_position;
    state.history_index = (state.history_index + 1) % state.position_history.size();
    
    // Check for oscillations by counting zero crossings
    uint32_t zero_crossings = 0;
    double mean = 0.0;
    
    // Calculate mean
    for (const auto& pos : state.position_history) {
        mean += pos;
    }
    mean /= state.position_history.size();
    
    // Count zero crossings around mean
    double prev_deviation = state.position_history[0] - mean;
    for (size_t i = 1; i < state.position_history.size(); ++i) {
        double deviation = state.position_history[i] - mean;
        if ((prev_deviation > 0 && deviation < 0) || 
            (prev_deviation < 0 && deviation > 0)) {
            zero_crossings++;
        }
        prev_deviation = deviation;
    }
    
    if (zero_crossings > config_.oscillation_count_threshold) {
        state.oscillation_count++;
        if (state.oscillation_count > 3) {
            return ControlSurfaceFault::OSCILLATION;
        }
    } else {
        state.oscillation_count = 0;
    }
    
    return ControlSurfaceFault::NONE;
}

ControlSurfaceFault ControlSurfaceFeedbackMonitor::checkRateLimit(
    SurfaceMonitorState& state, ControlSurfaceType type, double dt) {
    
    if (dt <= 0) return ControlSurfaceFault::NONE;
    
    double rate = std::abs(state.filtered_position - state.previous_position) / dt;
    double rate_deg_per_sec = rate * 30.0 / dt; // Convert to deg/s
    
    state.position_rate = rate_deg_per_sec;
    state.previous_position = state.filtered_position;
    
    double max_rate = getMaxRate(type);
    if (rate_deg_per_sec > max_rate) {
        return ControlSurfaceFault::RATE_LIMIT_EXCEEDED;
    }
    
    return ControlSurfaceFault::NONE;
}

bool ControlSurfaceFeedbackMonitor::checkAsymmetry(
    ControlSurfaceType left_type, ControlSurfaceType right_type) {
    
    auto left_idx = static_cast<size_t>(left_type);
    auto right_idx = static_cast<size_t>(right_type);
    
    if (left_idx >= surface_states_.size() || right_idx >= surface_states_.size()) {
        return false;
    }
    
    const auto& left_state = surface_states_[left_idx];
    const auto& right_state = surface_states_[right_idx];
    
    if (!left_state.position.sensor_valid || !right_state.position.sensor_valid) {
        return false;
    }
    
    double asymmetry = std::abs(left_state.position.actual_position - 
                               right_state.position.actual_position);
    double asymmetry_deg = asymmetry * 30.0; // Convert to degrees
    
    double limit = 0.0;
    switch (left_type) {
        case ControlSurfaceType::AILERON_LEFT:
            limit = config_.aileron_asymmetry_limit_deg;
            break;
        case ControlSurfaceType::FLAP_LEFT:
            limit = config_.flap_asymmetry_limit_deg;
            break;
        case ControlSurfaceType::SPOILER_LEFT:
            limit = config_.spoiler_asymmetry_limit_deg;
            break;
        default:
            return false;
    }
    
    if (asymmetry_deg > limit) {
        surface_states_[left_idx].health.fault = ControlSurfaceFault::ASYMMETRIC_DEPLOYMENT;
        surface_states_[right_idx].health.fault = ControlSurfaceFault::ASYMMETRIC_DEPLOYMENT;
        return true;
    }
    
    return false;
}

void ControlSurfaceFeedbackMonitor::updateHealthScore(SurfaceMonitorState& state) {
    double score = 1.0;
    
    // Reduce score based on fault type
    switch (state.health.fault) {
        case ControlSurfaceFault::NONE:
            break;
        case ControlSurfaceFault::POSITION_MISMATCH:
            score -= 0.3;
            break;
        case ControlSurfaceFault::STUCK_SURFACE:
            score = 0.0; // Critical fault
            break;
        case ControlSurfaceFault::OSCILLATION:
            score -= 0.4;
            break;
        case ControlSurfaceFault::RATE_LIMIT_EXCEEDED:
            score -= 0.2;
            break;
        case ControlSurfaceFault::SENSOR_FAILURE:
            score = 0.1;
            break;
        case ControlSurfaceFault::ASYMMETRIC_DEPLOYMENT:
            score = 0.2;
            break;
        case ControlSurfaceFault::TRIM_RUNAWAY:
            score = 0.0; // Critical fault
            break;
        case ControlSurfaceFault::HYDRAULIC_PRESSURE_LOSS:
            score = 0.0; // Critical fault
            break;
        case ControlSurfaceFault::ACTUATOR_OVERLOAD:
            score = 0.1;
            break;
    }
    
    // Reduce score based on fault history
    score -= std::min(0.3, state.health.fault_count * 0.02);
    
    // Apply low-pass filter to health score
    state.health.health_score = 0.9 * state.health.health_score + 0.1 * score;
    state.health.health_score = std::max(0.0, std::min(1.0, state.health.health_score));
}

double ControlSurfaceFeedbackMonitor::filterPosition(
    SurfaceMonitorState& state, double raw_position) {
    
    // Simple low-pass filter
    const double alpha = 0.3;
    state.filtered_position = alpha * raw_position + (1.0 - alpha) * state.filtered_position;
    return state.filtered_position;
}

double ControlSurfaceFeedbackMonitor::getMaxRate(ControlSurfaceType type) const {
    switch (type) {
        case ControlSurfaceType::ELEVATOR:
        case ControlSurfaceType::ELEVATOR_TRIM:
            return config_.max_elevator_rate;
        case ControlSurfaceType::AILERON_LEFT:
        case ControlSurfaceType::AILERON_RIGHT:
            return config_.max_aileron_rate;
        case ControlSurfaceType::RUDDER:
        case ControlSurfaceType::RUDDER_TRIM:
            return config_.max_rudder_rate;
        default:
            return 100.0; // Default high limit
    }
}

void ControlSurfaceFeedbackMonitor::logFault(
    ControlSurfaceType type, ControlSurfaceFault fault, const std::string& details) {
    
    // In real implementation, this would log to flight data recorder
    // and maintenance systems
    total_fault_count_++;
}

} // namespace ap