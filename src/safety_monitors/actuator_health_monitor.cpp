#include "actuator_health_monitor.h"
#include <algorithm>
#include <cmath>

namespace ap {

ActuatorHealthMonitor::ActuatorHealthMonitor(const ActuatorMonitorConfig& config)
    : config_(config),
      last_update_time_(std::chrono::steady_clock::now()),
      system_start_time_(std::chrono::steady_clock::now()) {
    
    // Initialize actuator states
    for (auto& state : actuator_states_) {
        state.health_status.primary_fault = ActuatorFault::NONE;
        state.health_status.degradation_level = ActuatorDegradationLevel::NORMAL;
        state.health_status.health_score = 1.0;
        state.health_status.remaining_life_hours = 10000.0; // Initial estimate
        state.health_status.fault_count = 0;
        state.health_status.requires_maintenance = false;
    }
}

void ActuatorHealthMonitor::update(const std::vector<ActuatorHealthMetrics>& metrics, double dt) {
    auto now = std::chrono::steady_clock::now();
    
    for (const auto& metric : metrics) {
        auto index = static_cast<size_t>(metric.type);
        if (index >= actuator_states_.size()) continue;
        
        auto& state = actuator_states_[index];
        state.current_metrics = metric;
        
        // Add to history
        state.metrics_history.push_back(metric);
        if (state.metrics_history.size() > config_.trend_window_size) {
            state.metrics_history.pop_front();
        }
        
        // Apply filtering
        state.filtered_current = applyLowPassFilter(metric.current, state.filtered_current, CURRENT_FILTER_ALPHA);
        state.filtered_temperature = applyLowPassFilter(metric.temperature, state.filtered_temperature, TEMP_FILTER_ALPHA);
        state.filtered_vibration = applyLowPassFilter(metric.vibration_level, state.filtered_vibration, VIBRATION_FILTER_ALPHA);
        
        // Check various health aspects
        ActuatorFault fault = checkElectricalHealth(state, metric);
        if (fault == ActuatorFault::NONE) {
            fault = checkMechanicalHealth(state, metric);
        }
        if (fault == ActuatorFault::NONE) {
            fault = checkThermalHealth(state, metric);
        }
        if (fault == ActuatorFault::NONE) {
            fault = checkHydraulicHealth(state, metric);
        }
        
        state.health_status.primary_fault = fault;
        if (fault != ActuatorFault::NONE) {
            state.health_status.fault_count++;
            state.health_status.last_fault_time = now;
            total_fault_count_++;
        }
        
        // Update degradation analysis
        updateDegradationAnalysis(state, dt);
        
        // Update cycle counting
        updateCycleCount(state, metric.position_feedback);
        
        // Calculate health score
        state.health_status.health_score = calculateHealthScore(state);
        
        // Estimate remaining life
        state.health_status.remaining_life_hours = estimateRemainingLife(state);
        
        // Update health trend
        state.health_trend.emplace_back(now, state.health_status.health_score);
        if (state.health_trend.size() > 1000) {
            state.health_trend.pop_front();
        }
    }
    
    // Check actuator pairings
    checkActuatorPairing(ActuatorType::ELEVATOR_PRIMARY, ActuatorType::ELEVATOR_BACKUP);
    checkActuatorPairing(ActuatorType::AILERON_LEFT_PRIMARY, ActuatorType::AILERON_LEFT_BACKUP);
    checkActuatorPairing(ActuatorType::AILERON_RIGHT_PRIMARY, ActuatorType::AILERON_RIGHT_BACKUP);
    checkActuatorPairing(ActuatorType::RUDDER_PRIMARY, ActuatorType::RUDDER_BACKUP);
    
    last_update_time_ = now;
}

ActuatorHealthStatus ActuatorHealthMonitor::getActuatorHealth(ActuatorType type) const {
    auto index = static_cast<size_t>(type);
    if (index < actuator_states_.size()) {
        return actuator_states_[index].health_status;
    }
    
    ActuatorHealthStatus status;
    status.type = type;
    status.primary_fault = ActuatorFault::INTERNAL_FAULT;
    status.degradation_level = ActuatorDegradationLevel::FAILED;
    status.health_score = 0.0;
    return status;
}

std::vector<ActuatorHealthStatus> ActuatorHealthMonitor::getAllActuatorHealth() const {
    std::vector<ActuatorHealthStatus> health_list;
    
    for (const auto& state : actuator_states_) {
        health_list.push_back(state.health_status);
    }
    
    return health_list;
}

bool ActuatorHealthMonitor::hasCriticalFault() const {
    for (const auto& state : actuator_states_) {
        if (state.health_status.primary_fault == ActuatorFault::MECHANICAL_JAM ||
            state.health_status.primary_fault == ActuatorFault::HYDRAULIC_PRESSURE_LOSS ||
            state.health_status.primary_fault == ActuatorFault::COMMUNICATION_LOSS ||
            state.health_status.degradation_level == ActuatorDegradationLevel::FAILED) {
            return true;
        }
    }
    return false;
}

std::vector<ActuatorType> ActuatorHealthMonitor::getMaintenanceRequired() const {
    std::vector<ActuatorType> maintenance_list;
    
    for (size_t i = 0; i < actuator_states_.size(); ++i) {
        if (actuator_states_[i].health_status.requires_maintenance) {
            maintenance_list.push_back(static_cast<ActuatorType>(i));
        }
    }
    
    return maintenance_list;
}

double ActuatorHealthMonitor::getRemainingLife(ActuatorType type) const {
    auto index = static_cast<size_t>(type);
    if (index < actuator_states_.size()) {
        return actuator_states_[index].health_status.remaining_life_hours;
    }
    return 0.0;
}

void ActuatorHealthMonitor::resetFaults(ActuatorType type) {
    auto index = static_cast<size_t>(type);
    if (index < actuator_states_.size()) {
        auto& state = actuator_states_[index];
        state.health_status.primary_fault = ActuatorFault::NONE;
        state.health_status.fault_count = 0;
        state.response_degradation_count = 0;
    }
}

void ActuatorHealthMonitor::recordMaintenance(ActuatorType type, const std::string& maintenance_type) {
    auto index = static_cast<size_t>(type);
    if (index < actuator_states_.size()) {
        auto& state = actuator_states_[index];
        state.health_status.last_maintenance = std::chrono::steady_clock::now();
        state.health_status.requires_maintenance = false;
        state.health_status.maintenance_reason.clear();
        state.degradation_rate = 0.0;
        maintenance_count_++;
        
        logHealthEvent(type, "Maintenance performed: " + maintenance_type, "INFO");
    }
}

void ActuatorHealthMonitor::setSurfaceMonitor(
    std::shared_ptr<ControlSurfaceFeedbackMonitor> surface_monitor) {
    surface_monitor_ = surface_monitor;
}

std::vector<std::pair<TimePoint, double>> ActuatorHealthMonitor::getPerformanceTrend(
    ActuatorType type) const {
    
    auto index = static_cast<size_t>(type);
    if (index < actuator_states_.size()) {
        return std::vector<std::pair<TimePoint, double>>(
            actuator_states_[index].health_trend.begin(),
            actuator_states_[index].health_trend.end());
    }
    return {};
}

bool ActuatorHealthMonitor::performBuiltInTest() {
    bool test_passed = true;
    
    // Test each actuator monitoring capability
    for (const auto& state : actuator_states_) {
        // Check current health status
        if (state.health_status.primary_fault != ActuatorFault::NONE ||
            state.health_status.degradation_level == ActuatorDegradationLevel::FAILED) {
            test_passed = false;
        }
        
        // Check sensor validity
        if (!state.current_metrics.voltage_in_range || 
            !state.current_metrics.current_in_range) {
            test_passed = false;
        }
    }
    
    if (test_passed) {
        bit_pass_count_++;
    } else {
        bit_fail_count_++;
    }
    
    return test_passed;
}

ActuatorFault ActuatorHealthMonitor::checkElectricalHealth(
    ActuatorMonitorState& state, const ActuatorHealthMetrics& metrics) {
    
    // Check voltage
    if (!metrics.voltage_in_range) {
        if (metrics.voltage < config_.voltage_nominal * (1.0 - config_.voltage_tolerance)) {
            return ActuatorFault::ELECTRICAL_UNDERVOLTAGE;
        } else if (metrics.voltage > config_.voltage_nominal * (1.0 + config_.voltage_tolerance)) {
            return ActuatorFault::ELECTRICAL_OVERVOLTAGE;
        }
    }
    
    // Check current
    if (state.filtered_current > config_.current_limit) {
        auto duration = std::chrono::steady_clock::now() - state.overcurrent_start_time;
        if (duration > std::chrono::milliseconds(100)) {
            return ActuatorFault::ELECTRICAL_OVERCURRENT;
        }
    } else {
        state.overcurrent_start_time = std::chrono::steady_clock::now();
    }
    
    return ActuatorFault::NONE;
}

ActuatorFault ActuatorHealthMonitor::checkMechanicalHealth(
    ActuatorMonitorState& state, const ActuatorHealthMetrics& metrics) {
    
    // Check for mechanical jam (high force with low movement)
    if (metrics.force_feedback > config_.force_limit) {
        if (metrics.response_time_ms > config_.response_time_limit_ms) {
            return ActuatorFault::MECHANICAL_JAM;
        }
        return ActuatorFault::FORCE_OVERLOAD;
    }
    
    // Check response time degradation
    if (metrics.response_time_ms > config_.response_time_nominal_ms * 2.0) {
        state.response_degradation_count++;
        if (state.response_degradation_count > 5) {
            return ActuatorFault::RESPONSE_DEGRADATION;
        }
    } else {
        state.response_degradation_count = 0;
    }
    
    // Check vibration
    if (state.filtered_vibration > config_.vibration_limit) {
        return ActuatorFault::VIBRATION_EXCESSIVE;
    }
    
    return ActuatorFault::NONE;
}

ActuatorFault ActuatorHealthMonitor::checkThermalHealth(
    ActuatorMonitorState& state, const ActuatorHealthMetrics& metrics) {
    
    if (state.filtered_temperature > config_.temperature_limit) {
        auto duration = std::chrono::steady_clock::now() - state.overtemp_start_time;
        if (duration > std::chrono::seconds(10)) {
            return ActuatorFault::OVERTEMPERATURE;
        }
    } else {
        state.overtemp_start_time = std::chrono::steady_clock::now();
    }
    
    return ActuatorFault::NONE;
}

ActuatorFault ActuatorHealthMonitor::checkHydraulicHealth(
    ActuatorMonitorState& state, const ActuatorHealthMetrics& metrics) {
    
    // Check hydraulic pressure
    if (metrics.hydraulic_pressure < config_.hydraulic_pressure_min) {
        return ActuatorFault::HYDRAULIC_PRESSURE_LOSS;
    }
    
    // Check for hydraulic leak (pressure dropping over time)
    if (!state.metrics_history.empty()) {
        double pressure_drop_rate = 0.0;
        if (state.metrics_history.size() > 10) {
            double initial_pressure = state.metrics_history.front().hydraulic_pressure;
            double current_pressure = metrics.hydraulic_pressure;
            double time_span = state.metrics_history.size() * 0.01; // Assuming 100Hz update
            pressure_drop_rate = (initial_pressure - current_pressure) / time_span;
            
            if (pressure_drop_rate > 100.0) { // PSI/second
                return ActuatorFault::HYDRAULIC_LEAK;
            }
        }
    }
    
    return ActuatorFault::NONE;
}

void ActuatorHealthMonitor::updateDegradationAnalysis(
    ActuatorMonitorState& state, double dt) {
    
    if (state.metrics_history.size() < 100) return;
    
    // Calculate degradation indicators
    double avg_response_time = 0.0;
    double avg_current = 0.0;
    double avg_temp = 0.0;
    
    for (const auto& metric : state.metrics_history) {
        avg_response_time += metric.response_time_ms;
        avg_current += metric.current;
        avg_temp += metric.temperature;
    }
    
    avg_response_time /= state.metrics_history.size();
    avg_current /= state.metrics_history.size();
    avg_temp /= state.metrics_history.size();
    
    // Determine degradation level
    if (avg_response_time > config_.response_time_nominal_ms * 1.5 ||
        avg_current > config_.current_warning ||
        avg_temp > config_.temperature_warning) {
        
        if (state.health_status.degradation_level == ActuatorDegradationLevel::NORMAL) {
            state.health_status.degradation_level = ActuatorDegradationLevel::MINOR;
            state.degradation_start_time = std::chrono::steady_clock::now();
        } else if (state.health_status.degradation_level == ActuatorDegradationLevel::MINOR) {
            auto degradation_duration = std::chrono::steady_clock::now() - state.degradation_start_time;
            if (degradation_duration > std::chrono::hours(100)) {
                state.health_status.degradation_level = ActuatorDegradationLevel::MODERATE;
                state.health_status.requires_maintenance = true;
                state.health_status.maintenance_reason = "Performance degradation detected";
            }
        }
    }
    
    // Update degradation rate
    if (state.health_trend.size() > 100) {
        double initial_health = state.health_trend.front().second;
        double current_health = state.health_status.health_score;
        double time_hours = state.health_trend.size() * dt / 3600.0;
        state.degradation_rate = (initial_health - current_health) / time_hours;
    }
}

void ActuatorHealthMonitor::updateCycleCount(
    ActuatorMonitorState& state, double current_position) {
    
    const double movement_threshold = 0.1; // 10% movement
    
    if (!state.movement_in_progress) {
        if (std::abs(current_position - state.last_position) > movement_threshold) {
            state.movement_in_progress = true;
        }
    } else {
        if (std::abs(current_position - state.last_position) < movement_threshold * 0.5) {
            state.movement_in_progress = false;
            state.total_cycles++;
            state.current_metrics.cycle_count = state.total_cycles;
        }
    }
    
    state.last_position = current_position;
}

double ActuatorHealthMonitor::calculateHealthScore(const ActuatorMonitorState& state) const {
    double score = 1.0;
    
    // Reduce score based on fault type
    switch (state.health_status.primary_fault) {
        case ActuatorFault::NONE:
            break;
        case ActuatorFault::ELECTRICAL_OVERCURRENT:
        case ActuatorFault::ELECTRICAL_UNDERVOLTAGE:
        case ActuatorFault::ELECTRICAL_OVERVOLTAGE:
            score -= 0.3;
            break;
        case ActuatorFault::MECHANICAL_JAM:
            score = 0.0; // Critical fault
            break;
        case ActuatorFault::MECHANICAL_WEAR:
            score -= 0.4;
            break;
        case ActuatorFault::OVERTEMPERATURE:
            score -= 0.5;
            break;
        case ActuatorFault::RESPONSE_DEGRADATION:
            score -= 0.3;
            break;
        case ActuatorFault::HYDRAULIC_PRESSURE_LOSS:
            score = 0.1; // Critical fault
            break;
        default:
            score -= 0.2;
            break;
    }
    
    // Reduce score based on degradation level
    switch (state.health_status.degradation_level) {
        case ActuatorDegradationLevel::NORMAL:
            break;
        case ActuatorDegradationLevel::MINOR:
            score -= 0.1;
            break;
        case ActuatorDegradationLevel::MODERATE:
            score -= 0.3;
            break;
        case ActuatorDegradationLevel::SEVERE:
            score -= 0.5;
            break;
        case ActuatorDegradationLevel::FAILED:
            score = 0.0;
            break;
    }
    
    // Reduce score based on cycle count (wear)
    double cycle_factor = 1.0 - (state.total_cycles / 1000000.0); // 1M cycle life
    score *= std::max(0.5, cycle_factor);
    
    return std::max(0.0, std::min(1.0, score));
}

double ActuatorHealthMonitor::estimateRemainingLife(const ActuatorMonitorState& state) const {
    if (state.degradation_rate <= 0.0) {
        return 10000.0; // Default high value
    }
    
    // Estimate based on degradation rate
    double current_health = state.health_status.health_score;
    double failure_threshold = 0.2; // Consider failed at 20% health
    double health_margin = current_health - failure_threshold;
    
    if (health_margin <= 0.0) {
        return 0.0;
    }
    
    return health_margin / state.degradation_rate;
}

double ActuatorHealthMonitor::applyLowPassFilter(
    double current_value, double filtered_value, double alpha) {
    return alpha * current_value + (1.0 - alpha) * filtered_value;
}

void ActuatorHealthMonitor::logHealthEvent(
    ActuatorType type, const std::string& event, const std::string& severity) {
    // In real implementation, log to flight data recorder and maintenance systems
}

bool ActuatorHealthMonitor::checkActuatorPairing(
    ActuatorType primary, ActuatorType backup) {
    
    auto primary_idx = static_cast<size_t>(primary);
    auto backup_idx = static_cast<size_t>(backup);
    
    if (primary_idx >= actuator_states_.size() || backup_idx >= actuator_states_.size()) {
        return false;
    }
    
    const auto& primary_health = actuator_states_[primary_idx].health_status;
    const auto& backup_health = actuator_states_[backup_idx].health_status;
    
    // Check if both actuators in a pair have faults
    if (primary_health.primary_fault != ActuatorFault::NONE &&
        backup_health.primary_fault != ActuatorFault::NONE) {
        
        // This is a critical condition - both primary and backup have faults
        logHealthEvent(primary, "Both primary and backup actuators faulted", "CRITICAL");
        return true;
    }
    
    return false;
}

} // namespace ap