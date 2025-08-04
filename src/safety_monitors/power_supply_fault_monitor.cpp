#include "power_supply_fault_monitor.h"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace ap {

PowerSupplyFaultMonitor::PowerSupplyFaultMonitor(const PowerMonitorConfig& config)
    : config_(config),
      last_update_time_(std::chrono::steady_clock::now()),
      last_quality_check_time_(std::chrono::steady_clock::now()),
      system_start_time_(std::chrono::steady_clock::now()) {
    
    // Initialize power states
    for (auto& state : power_states_) {
        state.health.primary_fault = PowerFault::NONE;
        state.health.health_score = 1.0;
        state.health.requires_maintenance = false;
        state.health.estimated_time_to_failure_hours = std::numeric_limits<double>::infinity();
        state.last_maintenance = std::chrono::steady_clock::now();
        state.initial_efficiency = 0.95;
    }
}

void PowerSupplyFaultMonitor::update(const std::vector<PowerSupplyMetrics>& metrics, double dt) {
    auto now = std::chrono::steady_clock::now();
    
    for (const auto& metric : metrics) {
        auto index = static_cast<size_t>(metric.type);
        if (index >= power_states_.size()) continue;
        
        auto& state = power_states_[index];
        state.current_metrics = metric;
        
        // Add to history
        state.metrics_history.push_back(metric);
        if (state.metrics_history.size() > config_.trend_window_samples) {
            state.metrics_history.pop_front();
        }
        
        // Apply filtering
        state.filtered_voltage = state.filtered_voltage * (1.0 - VOLTAGE_FILTER_ALPHA) + 
                                metric.voltage * VOLTAGE_FILTER_ALPHA;
        state.filtered_current = state.filtered_current * (1.0 - CURRENT_FILTER_ALPHA) + 
                                metric.current * CURRENT_FILTER_ALPHA;
        state.filtered_temperature = state.filtered_temperature * (1.0 - TEMP_FILTER_ALPHA) + 
                                    metric.temperature * TEMP_FILTER_ALPHA;
        
        // Store voltage and current samples for quality analysis
        state.voltage_samples.push_back(metric.voltage);
        state.current_samples.push_back(metric.current);
        if (state.voltage_samples.size() > 1000) {
            state.voltage_samples.pop_front();
            state.current_samples.pop_front();
        }
        
        // Get voltage limits
        VoltageLimits limits = getVoltageLimits(metric.type);
        
        // Check various fault conditions
        PowerFault fault = checkVoltageHealth(state, metric, limits);
        if (fault == PowerFault::NONE) {
            fault = checkCurrentHealth(state, metric, metric.type);
        }
        if (fault == PowerFault::NONE && metric.temperature > config_.temperature_fault) {
            fault = PowerFault::THERMAL_OVERLOAD;
        }
        
        state.health.primary_fault = fault;
        if (fault != PowerFault::NONE) {
            state.health.fault_count++;
            state.health.last_fault_time = now;
            state.health.fault_history.emplace_back(now, fault);
            if (state.health.fault_history.size() > 100) {
                state.health.fault_history.pop_front();
            }
            total_fault_count_++;
        }
        
        // Update power trend
        state.power_trend.emplace_back(now, metric.power);
        if (state.power_trend.size() > 1000) {
            state.power_trend.pop_front();
        }
        
        // Detect transients
        if (detectTransient(state, metric.voltage)) {
            state.transient_count++;
            transient_count_++;
        }
    }
    
    // Perform quality analysis at lower rate
    auto quality_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_quality_check_time_).count();
    if (quality_elapsed > 1000.0 / config_.quality_check_frequency_hz) {
        for (auto& state : power_states_) {
            analyzePowerQuality(state, state.current_metrics);
            calculatePowerQuality(state);
            updateDegradationAnalysis(state, dt);
            state.health.health_score = calculateHealthScore(state);
            state.health.estimated_time_to_failure_hours = predictTimeToFailure(
                static_cast<PowerSupplyType>(&state - &power_states_[0]));
        }
        last_quality_check_time_ = now;
    }
    
    last_update_time_ = now;
}

PowerSupplyHealth PowerSupplyFaultMonitor::getPowerSupplyHealth(PowerSupplyType type) const {
    auto index = static_cast<size_t>(type);
    if (index < power_states_.size()) {
        return power_states_[index].health;
    }
    
    PowerSupplyHealth health;
    health.type = type;
    health.primary_fault = PowerFault::ISOLATION_FAULT;
    health.health_score = 0.0;
    return health;
}

std::vector<PowerSupplyHealth> PowerSupplyFaultMonitor::getAllPowerHealth() const {
    std::vector<PowerSupplyHealth> health_list;
    
    for (size_t i = 0; i < power_states_.size(); ++i) {
        auto health = power_states_[i].health;
        health.type = static_cast<PowerSupplyType>(i);
        health_list.push_back(health);
    }
    
    return health_list;
}

bool PowerSupplyFaultMonitor::hasCriticalFault() const {
    for (const auto& state : power_states_) {
        if (state.health.primary_fault == PowerFault::UNDERVOLTAGE ||
            state.health.primary_fault == PowerFault::OVERVOLTAGE ||
            state.health.primary_fault == PowerFault::GROUND_FAULT ||
            state.health.primary_fault == PowerFault::ISOLATION_FAULT ||
            state.health.primary_fault == PowerFault::REDUNDANCY_LOSS) {
            return true;
        }
    }
    return false;
}

PowerQualityMetrics PowerSupplyFaultMonitor::getPowerQuality(PowerSupplyType type) const {
    auto index = static_cast<size_t>(type);
    if (index < power_states_.size()) {
        return power_states_[index].quality_metrics;
    }
    return PowerQualityMetrics{};
}

bool PowerSupplyFaultMonitor::checkRedundancy(
    PowerSupplyType primary, PowerSupplyType backup) const {
    
    auto primary_idx = static_cast<size_t>(primary);
    auto backup_idx = static_cast<size_t>(backup);
    
    if (primary_idx >= power_states_.size() || backup_idx >= power_states_.size()) {
        return false;
    }
    
    const auto& primary_health = power_states_[primary_idx].health;
    const auto& backup_health = power_states_[backup_idx].health;
    
    // Check if at least one supply is healthy
    return (primary_health.primary_fault == PowerFault::NONE ||
            backup_health.primary_fault == PowerFault::NONE);
}

double PowerSupplyFaultMonitor::predictTimeToFailure(PowerSupplyType type) const {
    auto index = static_cast<size_t>(type);
    if (index >= power_states_.size()) {
        return 0.0;
    }
    
    const auto& state = power_states_[index];
    
    // Simple prediction based on degradation rate
    if (state.degradation_rate <= 0.0) {
        return std::numeric_limits<double>::infinity();
    }
    
    double current_health = state.health.health_score;
    double failure_threshold = 0.3;
    double health_margin = current_health - failure_threshold;
    
    if (health_margin <= 0.0) {
        return 0.0;
    }
    
    return health_margin / state.degradation_rate;
}

void PowerSupplyFaultMonitor::resetFaultHistory(PowerSupplyType type) {
    auto index = static_cast<size_t>(type);
    if (index < power_states_.size()) {
        auto& state = power_states_[index];
        state.health.fault_count = 0;
        state.health.fault_history.clear();
        state.health.primary_fault = PowerFault::NONE;
        state.transient_count = 0;
    }
}

void PowerSupplyFaultMonitor::setBoardSupportPackage(
    std::shared_ptr<hal::BoardSupportPackage> bsp) {
    bsp_ = bsp;
}

std::vector<std::pair<TimePoint, double>> PowerSupplyFaultMonitor::getPowerTrend(
    PowerSupplyType type) const {
    
    auto index = static_cast<size_t>(type);
    if (index < power_states_.size()) {
        return std::vector<std::pair<TimePoint, double>>(
            power_states_[index].power_trend.begin(),
            power_states_[index].power_trend.end());
    }
    return {};
}

bool PowerSupplyFaultMonitor::performBuiltInTest() {
    bool test_passed = true;
    
    // Test each power supply monitoring
    for (const auto& state : power_states_) {
        if (state.health.primary_fault != PowerFault::NONE) {
            test_passed = false;
        }
        
        // Check voltage ranges
        if (state.filtered_voltage <= 0.0) {
            test_passed = false;
        }
    }
    
    // Test redundancy switchover if BSP available
    if (bsp_) {
        // Simulate redundancy test
        bool switchover_ok = testRedundancySwitchover(
            PowerSupplyType::MAIN_28V_BUS_1,
            PowerSupplyType::MAIN_28V_BUS_2);
        if (!switchover_ok) {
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

bool PowerSupplyFaultMonitor::testRedundancySwitchover(
    PowerSupplyType primary, PowerSupplyType backup) {
    
    // In real implementation, this would coordinate with BSP to test switchover
    // For now, simulate successful switchover
    switchover_count_++;
    logPowerEvent(primary, "Redundancy switchover test", "INFO");
    return true;
}

PowerFault PowerSupplyFaultMonitor::checkVoltageHealth(
    PowerMonitorState& state, const PowerSupplyMetrics& metrics,
    const VoltageLimits& limits) {
    
    double voltage = state.filtered_voltage;
    
    if (voltage < limits.undervoltage_fault) {
        auto duration = std::chrono::steady_clock::now() - state.undervoltage_start;
        if (duration > std::chrono::milliseconds(100)) {
            return PowerFault::UNDERVOLTAGE;
        }
    } else {
        state.undervoltage_start = std::chrono::steady_clock::now();
    }
    
    if (voltage > limits.overvoltage_fault) {
        auto duration = std::chrono::steady_clock::now() - state.overvoltage_start;
        if (duration > std::chrono::milliseconds(50)) {
            return PowerFault::OVERVOLTAGE;
        }
    } else {
        state.overvoltage_start = std::chrono::steady_clock::now();
    }
    
    return PowerFault::NONE;
}

PowerFault PowerSupplyFaultMonitor::checkCurrentHealth(
    PowerMonitorState& state, const PowerSupplyMetrics& metrics,
    PowerSupplyType type) {
    
    auto it = config_.current_limits.find(type);
    if (it == config_.current_limits.end()) {
        return PowerFault::NONE;
    }
    
    double current_limit = it->second;
    
    if (state.filtered_current > current_limit) {
        auto duration = std::chrono::steady_clock::now() - state.overcurrent_start;
        if (duration > std::chrono::milliseconds(500)) {
            return PowerFault::OVERCURRENT;
        }
    } else {
        state.overcurrent_start = std::chrono::steady_clock::now();
    }
    
    // Check power
    double power_limit = current_limit * metrics.voltage;
    if (metrics.power > power_limit * 1.2) {
        return PowerFault::OVERPOWER;
    }
    
    return PowerFault::NONE;
}

PowerFault PowerSupplyFaultMonitor::analyzePowerQuality(
    PowerMonitorState& state, const PowerSupplyMetrics& metrics) {
    
    if (metrics.quality.ripple_voltage > config_.max_ripple_mv) {
        return PowerFault::RIPPLE_EXCESSIVE;
    }
    
    if (metrics.quality.noise_floor > config_.max_noise_mv) {
        return PowerFault::NOISE_EXCESSIVE;
    }
    
    if (metrics.quality.thd_voltage > config_.max_thd_percent ||
        metrics.quality.thd_current > config_.max_thd_percent) {
        return PowerFault::HARMONIC_DISTORTION;
    }
    
    if (metrics.quality.power_factor < config_.min_power_factor) {
        // Low power factor is a concern but not necessarily a fault
        logPowerEvent(static_cast<PowerSupplyType>(&state - &power_states_[0]),
                     "Low power factor detected", "WARNING");
    }
    
    return PowerFault::NONE;
}

void PowerSupplyFaultMonitor::updateDegradationAnalysis(
    PowerMonitorState& state, double dt) {
    
    if (state.metrics_history.size() < 100) return;
    
    // Calculate efficiency trend
    double total_efficiency = 0.0;
    for (const auto& metric : state.metrics_history) {
        if (metric.voltage > 0 && metric.current > 0) {
            double input_power = metric.voltage * metric.current;
            double efficiency = metric.power / input_power;
            total_efficiency += efficiency;
        }
    }
    double avg_efficiency = total_efficiency / state.metrics_history.size();
    
    // Calculate degradation based on efficiency drop
    double efficiency_drop = state.initial_efficiency - avg_efficiency;
    if (efficiency_drop > 0.05) { // 5% efficiency drop
        state.health.degradation.efficiency = avg_efficiency * 100.0;
        state.degradation_rate = efficiency_drop / 
            (std::chrono::duration<double, std::ratio<3600>>(
                std::chrono::steady_clock::now() - system_start_time_).count());
    }
    
    // Update degradation indicators
    state.health.degradation.power_cycle_count = state.metrics_history.size() / 1000;
    state.health.degradation.total_on_hours = 
        std::chrono::duration<double, std::ratio<3600>>(
            std::chrono::steady_clock::now() - system_start_time_).count();
}

double PowerSupplyFaultMonitor::calculateHealthScore(const PowerMonitorState& state) const {
    double score = 1.0;
    
    // Reduce score based on fault type
    switch (state.health.primary_fault) {
        case PowerFault::NONE:
            break;
        case PowerFault::UNDERVOLTAGE:
        case PowerFault::OVERVOLTAGE:
            score -= 0.5;
            break;
        case PowerFault::OVERCURRENT:
        case PowerFault::OVERPOWER:
            score -= 0.4;
            break;
        case PowerFault::THERMAL_OVERLOAD:
            score -= 0.6;
            break;
        case PowerFault::REDUNDANCY_LOSS:
            score -= 0.7;
            break;
        default:
            score -= 0.3;
            break;
    }
    
    // Reduce score based on quality issues
    if (state.quality_metrics.ripple_voltage > config_.max_ripple_mv * 0.8) {
        score -= 0.1;
    }
    if (state.quality_metrics.thd_voltage > config_.max_thd_percent * 0.8) {
        score -= 0.1;
    }
    
    // Reduce score based on temperature
    if (state.filtered_temperature > config_.temperature_warning) {
        score -= 0.2;
    }
    
    // Reduce score based on fault history
    score -= std::min(0.3, state.health.fault_count * 0.01);
    
    return std::max(0.0, std::min(1.0, score));
}

bool PowerSupplyFaultMonitor::detectTransient(PowerMonitorState& state, double voltage) {
    if (state.voltage_samples.size() < 2) return false;
    
    double prev_voltage = state.voltage_samples[state.voltage_samples.size() - 2];
    double voltage_change = std::abs(voltage - prev_voltage);
    double voltage_rate = voltage_change * config_.monitor_frequency_hz;
    
    // Detect rapid voltage change
    if (voltage_rate > 100.0) { // 100V/s threshold
        return true;
    }
    
    return false;
}

void PowerSupplyFaultMonitor::calculatePowerQuality(PowerMonitorState& state) {
    if (state.voltage_samples.empty()) return;
    
    // Calculate RMS values
    double sum_v_squared = 0.0;
    double sum_i_squared = 0.0;
    
    for (size_t i = 0; i < state.voltage_samples.size(); ++i) {
        sum_v_squared += state.voltage_samples[i] * state.voltage_samples[i];
        sum_i_squared += state.current_samples[i] * state.current_samples[i];
    }
    
    state.quality_metrics.voltage_rms = std::sqrt(sum_v_squared / state.voltage_samples.size());
    state.quality_metrics.current_rms = std::sqrt(sum_i_squared / state.current_samples.size());
    
    // Calculate ripple (simplified - peak to peak)
    auto [min_v, max_v] = std::minmax_element(
        state.voltage_samples.begin(), state.voltage_samples.end());
    state.quality_metrics.ripple_voltage = (*max_v - *min_v) * 1000.0; // Convert to mV
    
    // Power factor calculation (simplified)
    if (state.quality_metrics.voltage_rms > 0 && state.quality_metrics.current_rms > 0) {
        double apparent_power = state.quality_metrics.voltage_rms * state.quality_metrics.current_rms;
        state.quality_metrics.power_factor = state.current_metrics.power / apparent_power;
    }
    
    // Update transient count
    state.quality_metrics.transient_count = state.transient_count;
}

PowerMonitorConfig::VoltageLimits PowerSupplyFaultMonitor::getVoltageLimits(
    PowerSupplyType type) const {
    
    switch (type) {
        case PowerSupplyType::MAIN_28V_BUS_1:
        case PowerSupplyType::MAIN_28V_BUS_2:
        case PowerSupplyType::ESSENTIAL_28V_BUS:
        case PowerSupplyType::EMERGENCY_28V_BUS:
            return config_.limits_28v;
        case PowerSupplyType::AVIONICS_5V_RAIL:
        case PowerSupplyType::SENSOR_POWER_5V:
            return config_.limits_5v;
        case PowerSupplyType::AVIONICS_3V3_RAIL:
            return config_.limits_3v3;
        case PowerSupplyType::PROCESSOR_1V8_RAIL:
            return config_.limits_1v8;
        case PowerSupplyType::PROCESSOR_1V2_RAIL:
            return config_.limits_1v2;
        case PowerSupplyType::SENSOR_POWER_12V:
            return config_.limits_12v;
        default:
            return config_.limits_28v; // Default
    }
}

void PowerSupplyFaultMonitor::logPowerEvent(
    PowerSupplyType type, const std::string& event, const std::string& severity) {
    // In real implementation, log to flight data recorder and maintenance systems
}

} // namespace ap