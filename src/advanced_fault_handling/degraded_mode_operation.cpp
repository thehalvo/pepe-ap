#include "degraded_mode_operation.h"
#include "adaptive_reconfiguration_manager.h"
#include "logger.h"
#include <algorithm>
#include <numeric>

namespace ap {
namespace fault_handling {

DegradedModeOperationManager::DegradedModeOperationManager(const Configuration& config)
    : config_(config) {
    initialize_mode_definitions();
    mode_entry_time_ = std::chrono::steady_clock::now();
    last_mode_change_ = mode_entry_time_;
}

void DegradedModeOperationManager::initialize_mode_definitions() {
    // Normal operation - everything enabled
    mode_definitions_[DegradedMode::NORMAL_OPERATION] = {
        DegradedMode::NORMAL_OPERATION,
        "Full system functionality",
        {FunctionCategory::CRITICAL_FLIGHT_CONTROL,
         FunctionCategory::ENVELOPE_PROTECTION,
         FunctionCategory::NAVIGATION,
         FunctionCategory::PERFORMANCE_OPTIMIZATION,
         FunctionCategory::MONITORING_DIAGNOSTICS,
         FunctionCategory::CREW_ALERTING,
         FunctionCategory::PASSENGER_COMFORT},
        {},  // No performance scaling
        1.0f,  // 100% resource usage allowed
        std::chrono::milliseconds(20),  // Nominal cycle time
        true,  // Automation allowed
        false  // No notification required
    };
    
    // Reduced performance - non-critical functions scaled back
    mode_definitions_[DegradedMode::REDUCED_PERFORMANCE] = {
        DegradedMode::REDUCED_PERFORMANCE,
        "Reduced update rates and simplified algorithms",
        {FunctionCategory::CRITICAL_FLIGHT_CONTROL,
         FunctionCategory::ENVELOPE_PROTECTION,
         FunctionCategory::NAVIGATION,
         FunctionCategory::MONITORING_DIAGNOSTICS,
         FunctionCategory::CREW_ALERTING},
        {{"performance_optimization", 0.5f}, {"passenger_comfort", 0.3f}},
        0.8f,  // 80% resource usage
        std::chrono::milliseconds(30),  // Slower cycle time
        true,
        true  // Notify pilot
    };
    
    // Essential functions only
    mode_definitions_[DegradedMode::ESSENTIAL_FUNCTIONS_ONLY] = {
        DegradedMode::ESSENTIAL_FUNCTIONS_ONLY,
        "Critical flight control and safety functions only",
        {FunctionCategory::CRITICAL_FLIGHT_CONTROL,
         FunctionCategory::ENVELOPE_PROTECTION,
         FunctionCategory::CREW_ALERTING},
        {{"navigation", 0.5f}, {"monitoring", 0.3f}},
        0.6f,  // 60% resource usage
        std::chrono::milliseconds(40),
        true,
        true
    };
    
    // Emergency return mode
    mode_definitions_[DegradedMode::EMERGENCY_RETURN] = {
        DegradedMode::EMERGENCY_RETURN,
        "Emergency return to base mode",
        {FunctionCategory::CRITICAL_FLIGHT_CONTROL,
         FunctionCategory::ENVELOPE_PROTECTION,
         FunctionCategory::NAVIGATION,  // For RTB
         FunctionCategory::CREW_ALERTING},
        {{"all", 0.7f}},  // All functions at 70% performance
        0.7f,
        std::chrono::milliseconds(35),
        true,
        true
    };
    
    // Manual reversion
    mode_definitions_[DegradedMode::MANUAL_REVERSION] = {
        DegradedMode::MANUAL_REVERSION,
        "Autopilot disconnected - manual control required",
        {FunctionCategory::ENVELOPE_PROTECTION,  // FEP still active
         FunctionCategory::CREW_ALERTING},
        {{"autopilot", 0.0f}},  // Autopilot disabled
        0.3f,
        std::chrono::milliseconds(50),
        false,  // No automation
        true
    };
    
    // Hold pattern mode
    mode_definitions_[DegradedMode::HOLD_PATTERN] = {
        DegradedMode::HOLD_PATTERN,
        "Maintain current altitude and heading",
        {FunctionCategory::CRITICAL_FLIGHT_CONTROL,
         FunctionCategory::ENVELOPE_PROTECTION,
         FunctionCategory::CREW_ALERTING},
        {{"navigation", 0.0f}, {"optimization", 0.0f}},
        0.5f,
        std::chrono::milliseconds(25),
        true,
        true
    };
    
    // Safe descent mode
    mode_definitions_[DegradedMode::SAFE_DESCENT] = {
        DegradedMode::SAFE_DESCENT,
        "Controlled descent to safe altitude",
        {FunctionCategory::CRITICAL_FLIGHT_CONTROL,
         FunctionCategory::ENVELOPE_PROTECTION,
         FunctionCategory::CREW_ALERTING},
        {{"all", 0.8f}},
        0.6f,
        std::chrono::milliseconds(30),
        true,
        true
    };
}

bool DegradedModeOperationManager::transition_to_degraded_mode(
    DegradedMode target_mode, const std::string& reason) {
    
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    if (!validate_mode_transition(current_mode_, target_mode)) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                   "Invalid degraded mode transition from " + 
                   std::to_string(static_cast<int>(current_mode_)) + 
                   " to " + std::to_string(static_cast<int>(target_mode)));
        return false;
    }
    
    auto start_time = std::chrono::steady_clock::now();
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
               "Transitioning to degraded mode: " + 
               mode_definitions_[target_mode].description + 
               " - Reason: " + reason);
    
    // Generate pilot notification if required
    if (mode_definitions_[target_mode].requires_pilot_notification) {
        generate_pilot_notification(target_mode, reason);
    }
    
    // Apply new mode configuration
    apply_mode_configuration(target_mode);
    
    // Update metrics
    metrics_.total_degradations++;
    metrics_.mode_entry_counts[target_mode]++;
    
    if (current_mode_ != DegradedMode::NORMAL_OPERATION) {
        auto time_in_mode = std::chrono::steady_clock::now() - mode_entry_time_;
        metrics_.total_time_degraded += std::chrono::duration_cast<std::chrono::milliseconds>(time_in_mode);
    }
    
    // Update state
    current_mode_ = target_mode;
    mode_entry_time_ = std::chrono::steady_clock::now();
    last_mode_change_ = mode_entry_time_;
    
    auto transition_time = std::chrono::steady_clock::now() - start_time;
    if (transition_time > config_.mode_transition_timeout) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                   "Degraded mode transition took " + 
                   std::to_string(transition_time.count()) + "ms");
    }
    
    return true;
}

DegradedMode DegradedModeOperationManager::get_current_mode() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return current_mode_;
}

bool DegradedModeOperationManager::is_function_enabled(const std::string& function_name) const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    auto it = function_enabled_states_.find(function_name);
    if (it != function_enabled_states_.end()) {
        return it->second;
    }
    
    // Check if function's category is enabled in current mode
    auto func_it = registered_functions_.find(function_name);
    if (func_it != registered_functions_.end()) {
        const auto& mode_def = mode_definitions_.at(current_mode_);
        return mode_def.enabled_categories.count(func_it->second.category) > 0;
    }
    
    return false;  // Unknown function
}

void DegradedModeOperationManager::register_function(const FunctionDefinition& function) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    registered_functions_[function.name] = function;
    function_enabled_states_[function.name] = true;  // Enabled by default
    function_health_scores_[function.name] = 1.0f;   // Healthy by default
    function_resource_allocations_[function.name] = function.resource_usage;
    
    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, 
               "Registered function: " + function.name + 
               " (Priority: " + std::to_string(function.priority) + ")");
}

void DegradedModeOperationManager::update_function_health(
    const std::string& function_name, float health_score) {
    
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    function_health_scores_[function_name] = std::clamp(health_score, 0.0f, 1.0f);
    
    // Disable function if health is too low
    if (health_score < 0.3f && registered_functions_[function_name].can_be_disabled) {
        function_enabled_states_[function_name] = false;
        metrics_.function_disable_counts[function_name]++;
        
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                   "Disabled unhealthy function: " + function_name);
        
        // Check if we need to degrade further
        if (config_.enable_automatic_degradation) {
            float total_health = calculate_total_resource_usage();
            if (total_health < 0.6f) {
                transition_to_degraded_mode(DegradedMode::REDUCED_PERFORMANCE,
                                          "Function health degradation");
            }
        }
    }
}

std::vector<std::string> DegradedModeOperationManager::get_active_functions() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    std::vector<std::string> active_functions;
    for (const auto& [name, enabled] : function_enabled_states_) {
        if (enabled && is_function_enabled(name)) {
            active_functions.push_back(name);
        }
    }
    
    return active_functions;
}

std::vector<std::string> DegradedModeOperationManager::get_disabled_functions() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    std::vector<std::string> disabled_functions;
    for (const auto& [name, enabled] : function_enabled_states_) {
        if (!enabled || !is_function_enabled(name)) {
            disabled_functions.push_back(name);
        }
    }
    
    return disabled_functions;
}

float DegradedModeOperationManager::get_performance_scaling_factor(
    const std::string& function_name) const {
    
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    // Check specific scaling factor
    auto it = current_scaling_factors_.find(function_name);
    if (it != current_scaling_factors_.end()) {
        return it->second;
    }
    
    // Check mode-specific scaling
    const auto& mode_def = mode_definitions_.at(current_mode_);
    auto perf_it = mode_def.performance_factors.find(function_name);
    if (perf_it != mode_def.performance_factors.end()) {
        return perf_it->second;
    }
    
    // Check for "all" scaling
    perf_it = mode_def.performance_factors.find("all");
    if (perf_it != mode_def.performance_factors.end()) {
        return perf_it->second;
    }
    
    // Default: no scaling
    return 1.0f;
}

std::chrono::milliseconds DegradedModeOperationManager::get_adjusted_cycle_time(
    const std::string& function_name) const {
    
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    const auto& mode_def = mode_definitions_.at(current_mode_);
    float scaling = get_performance_scaling_factor(function_name);
    
    // Slower cycle time for degraded performance
    if (scaling < 1.0f) {
        auto adjusted_time = mode_def.max_cycle_time.count() / scaling;
        return std::chrono::milliseconds(static_cast<int>(adjusted_time));
    }
    
    return mode_def.max_cycle_time;
}

bool DegradedModeOperationManager::request_resource_allocation(
    const std::string& function_name, float requested_usage) {
    
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    float current_total = calculate_total_resource_usage();
    float available = mode_definitions_[current_mode_].max_resource_usage - current_total;
    
    if (requested_usage <= available) {
        function_resource_allocations_[function_name] = requested_usage;
        return true;
    }
    
    // Try to free up resources by disabling lower priority functions
    if (config_.enable_progressive_degradation) {
        disable_functions_by_priority(current_total + requested_usage - 
                                    mode_definitions_[current_mode_].max_resource_usage);
        
        // Check again
        current_total = calculate_total_resource_usage();
        available = mode_definitions_[current_mode_].max_resource_usage - current_total;
        
        if (requested_usage <= available) {
            function_resource_allocations_[function_name] = requested_usage;
            return true;
        }
    }
    
    return false;
}

float DegradedModeOperationManager::get_available_resources() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    float current_total = calculate_total_resource_usage();
    return mode_definitions_.at(current_mode_).max_resource_usage - current_total;
}

void DegradedModeOperationManager::release_resources(const std::string& function_name) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    function_resource_allocations_[function_name] = 0.0f;
}

DegradedMode DegradedModeOperationManager::recommend_degraded_mode(
    float system_health, float available_resources,
    const std::vector<std::string>& failed_functions) {
    
    // Count failed critical functions
    uint32_t critical_failures = 0;
    for (const auto& func_name : failed_functions) {
        auto it = registered_functions_.find(func_name);
        if (it != registered_functions_.end() && 
            it->second.category == FunctionCategory::CRITICAL_FLIGHT_CONTROL) {
            critical_failures++;
        }
    }
    
    // Decision tree for mode recommendation
    if (critical_failures > 1) {
        return DegradedMode::MANUAL_REVERSION;
    }
    
    if (system_health < 0.3f || available_resources < 0.2f) {
        return DegradedMode::EMERGENCY_RETURN;
    }
    
    if (system_health < 0.5f || available_resources < 0.4f) {
        return DegradedMode::ESSENTIAL_FUNCTIONS_ONLY;
    }
    
    if (system_health < 0.7f || available_resources < 0.6f) {
        return DegradedMode::REDUCED_PERFORMANCE;
    }
    
    // Check for specific function failures
    bool nav_failed = std::find_if(failed_functions.begin(), failed_functions.end(),
        [this](const std::string& name) {
            auto it = registered_functions_.find(name);
            return it != registered_functions_.end() && 
                   it->second.category == FunctionCategory::NAVIGATION;
        }) != failed_functions.end();
    
    if (nav_failed) {
        return DegradedMode::HOLD_PATTERN;
    }
    
    return DegradedMode::NORMAL_OPERATION;
}

std::optional<DegradedModeOperationManager::PilotNotification>
DegradedModeOperationManager::get_pending_notification() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return pending_notification_;
}

void DegradedModeOperationManager::acknowledge_notification() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    pending_notification_.reset();
}

bool DegradedModeOperationManager::can_exit_degraded_mode() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    if (current_mode_ == DegradedMode::NORMAL_OPERATION) {
        return false;  // Already in normal mode
    }
    
    // Check if enough time has passed
    auto time_in_mode = std::chrono::steady_clock::now() - mode_entry_time_;
    if (time_in_mode < std::chrono::seconds(30)) {
        return false;  // Stability period
    }
    
    // Check resource availability
    float available = get_available_resources();
    if (available < 0.3f) {
        return false;
    }
    
    // Check function health
    float avg_health = 0.0f;
    uint32_t critical_functions = 0;
    
    for (const auto& [name, def] : registered_functions_) {
        if (def.category == FunctionCategory::CRITICAL_FLIGHT_CONTROL) {
            avg_health += function_health_scores_.at(name);
            critical_functions++;
        }
    }
    
    if (critical_functions > 0) {
        avg_health /= critical_functions;
        return avg_health > 0.8f;
    }
    
    return false;
}

bool DegradedModeOperationManager::attempt_mode_improvement() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    if (!can_exit_degraded_mode()) {
        return false;
    }
    
    // Determine next better mode
    DegradedMode target_mode = current_mode_;
    
    switch (current_mode_) {
        case DegradedMode::SAFE_DESCENT:
        case DegradedMode::MANUAL_REVERSION:
            target_mode = DegradedMode::EMERGENCY_RETURN;
            break;
        case DegradedMode::EMERGENCY_RETURN:
        case DegradedMode::HOLD_PATTERN:
            target_mode = DegradedMode::ESSENTIAL_FUNCTIONS_ONLY;
            break;
        case DegradedMode::ESSENTIAL_FUNCTIONS_ONLY:
            target_mode = DegradedMode::REDUCED_PERFORMANCE;
            break;
        case DegradedMode::REDUCED_PERFORMANCE:
            target_mode = DegradedMode::NORMAL_OPERATION;
            break;
        default:
            return false;
    }
    
    bool success = transition_to_degraded_mode(target_mode, "System health improved");
    
    if (success) {
        metrics_.successful_recoveries++;
    }
    
    return success;
}

bool DegradedModeOperationManager::validate_mode_transition(
    DegradedMode from, DegradedMode to) const {
    
    // Always allow emergency transitions
    if (to == DegradedMode::MANUAL_REVERSION || 
        to == DegradedMode::EMERGENCY_RETURN) {
        return true;
    }
    
    // Prevent rapid mode changes
    auto time_since_change = std::chrono::steady_clock::now() - last_mode_change_;
    if (time_since_change < std::chrono::seconds(5)) {
        return false;
    }
    
    // Validate progressive degradation
    if (config_.enable_progressive_degradation) {
        // Define allowed transitions
        if (from == DegradedMode::NORMAL_OPERATION) {
            return to == DegradedMode::REDUCED_PERFORMANCE;
        }
        if (from == DegradedMode::REDUCED_PERFORMANCE) {
            return to == DegradedMode::ESSENTIAL_FUNCTIONS_ONLY ||
                   to == DegradedMode::NORMAL_OPERATION;
        }
        // Add more transition rules as needed
    }
    
    return true;
}

void DegradedModeOperationManager::apply_mode_configuration(DegradedMode mode) {
    const auto& mode_def = mode_definitions_[mode];
    
    // Disable functions not in enabled categories
    for (auto& [name, enabled] : function_enabled_states_) {
        auto func_it = registered_functions_.find(name);
        if (func_it != registered_functions_.end()) {
            enabled = mode_def.enabled_categories.count(func_it->second.category) > 0;
            
            if (!enabled) {
                // Give grace period before disabling
                std::this_thread::sleep_for(config_.function_disable_grace_period);
                release_resources(name);
            }
        }
    }
    
    // Update scaling factors
    update_scaling_factors();
    
    // Apply resource limits
    if (calculate_total_resource_usage() > mode_def.max_resource_usage) {
        disable_functions_by_priority(calculate_total_resource_usage() - 
                                    mode_def.max_resource_usage);
    }
}

void DegradedModeOperationManager::disable_functions_by_priority(
    float target_reduction) {
    
    // Sort functions by priority (higher number = lower priority)
    std::vector<std::pair<std::string, uint32_t>> sorted_functions;
    
    for (const auto& [name, def] : registered_functions_) {
        if (def.can_be_disabled && function_enabled_states_[name]) {
            sorted_functions.emplace_back(name, def.priority);
        }
    }
    
    std::sort(sorted_functions.begin(), sorted_functions.end(),
        [](const auto& a, const auto& b) { return a.second > b.second; });
    
    // Disable functions until target reduction is met
    float reduced = 0.0f;
    for (const auto& [name, priority] : sorted_functions) {
        if (reduced >= target_reduction) {
            break;
        }
        
        function_enabled_states_[name] = false;
        reduced += function_resource_allocations_[name];
        release_resources(name);
        
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
                   "Disabled function " + name + " to reduce resource usage");
    }
}

void DegradedModeOperationManager::update_scaling_factors() {
    const auto& mode_def = mode_definitions_[current_mode_];
    
    current_scaling_factors_.clear();
    
    // Apply mode-specific scaling
    for (const auto& [pattern, factor] : mode_def.performance_factors) {
        if (pattern == "all") {
            // Apply to all functions
            for (const auto& [name, def] : registered_functions_) {
                current_scaling_factors_[name] = factor;
            }
        } else {
            // Apply to specific function or category
            current_scaling_factors_[pattern] = factor;
        }
    }
    
    // Apply health-based scaling
    for (const auto& [name, health] : function_health_scores_) {
        if (health < 0.8f) {
            current_scaling_factors_[name] *= health;
        }
    }
    
    // Ensure minimum scaling
    for (auto& [name, factor] : current_scaling_factors_) {
        factor = std::max(factor, config_.min_algorithm_complexity);
    }
}

float DegradedModeOperationManager::calculate_total_resource_usage() const {
    float total = 0.0f;
    
    for (const auto& [name, enabled] : function_enabled_states_) {
        if (enabled && is_function_enabled(name)) {
            total += function_resource_allocations_.at(name);
        }
    }
    
    return total;
}

std::vector<std::string> DegradedModeOperationManager::get_functions_by_category(
    FunctionCategory category) const {
    
    std::vector<std::string> functions;
    
    for (const auto& [name, def] : registered_functions_) {
        if (def.category == category) {
            functions.push_back(name);
        }
    }
    
    return functions;
}

void DegradedModeOperationManager::generate_pilot_notification(
    DegradedMode new_mode, const std::string& reason) {
    
    PilotNotification notification;
    notification.mode = new_mode;
    notification.requires_acknowledgment = true;
    
    // Generate message based on mode
    switch (new_mode) {
        case DegradedMode::REDUCED_PERFORMANCE:
            notification.message = "AUTOPILOT DEGRADED - Reduced Performance Mode";
            notification.recommended_actions = {
                "Monitor flight parameters closely",
                "Prepare for possible manual takeover"
            };
            break;
            
        case DegradedMode::ESSENTIAL_FUNCTIONS_ONLY:
            notification.message = "AUTOPILOT DEGRADED - Essential Functions Only";
            notification.recommended_actions = {
                "Reduce workload if possible",
                "Consider alternate routing",
                "Prepare for manual control"
            };
            break;
            
        case DegradedMode::EMERGENCY_RETURN:
            notification.message = "AUTOPILOT EMERGENCY - Return to Base Mode";
            notification.recommended_actions = {
                "Select nearest suitable airport",
                "Declare emergency if necessary",
                "Configure aircraft for approach"
            };
            break;
            
        case DegradedMode::MANUAL_REVERSION:
            notification.message = "AUTOPILOT FAILURE - Manual Control Required";
            notification.recommended_actions = {
                "Take manual control immediately",
                "Check flight control response",
                "Follow manual reversion checklist"
            };
            notification.requires_acknowledgment = false;  // Immediate action required
            break;
            
        default:
            notification.message = "Autopilot mode changed: " + reason;
            notification.recommended_actions = {"Monitor system status"};
    }
    
    // Add disabled functions to notification
    notification.disabled_functions = get_disabled_functions();
    
    pending_notification_ = notification;
}

DegradedModeOperationManager::DegradedModeMetrics
DegradedModeOperationManager::get_metrics() const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    DegradedModeMetrics result = metrics_;

    // Calculate average performance factor
    if (!current_scaling_factors_.empty()) {
        float total_factor = 0.0f;
        for (const auto& [name, factor] : current_scaling_factors_) {
            total_factor += factor;
        }
        result.average_performance_factor = total_factor / current_scaling_factors_.size();
    }

    return result;
}

// AutopilotDegradedModeManager implementation
AutopilotDegradedModeManager::AutopilotDegradedModeManager(const Configuration& config)
    : DegradedModeOperationManager(config) {
    register_autopilot_functions();
    setup_autopilot_mode_definitions();
}

void AutopilotDegradedModeManager::register_autopilot_functions() {
    // Critical flight control
    register_function({
        "pitch_control", FunctionCategory::CRITICAL_FLIGHT_CONTROL,
        1, 0.15f, {}, false, std::nullopt
    });
    
    register_function({
        "roll_control", FunctionCategory::CRITICAL_FLIGHT_CONTROL,
        1, 0.15f, {}, false, std::nullopt
    });
    
    register_function({
        "yaw_control", FunctionCategory::CRITICAL_FLIGHT_CONTROL,
        2, 0.10f, {}, true, "yaw_damper_only"
    });
    
    register_function({
        "throttle_control", FunctionCategory::CRITICAL_FLIGHT_CONTROL,
        1, 0.10f, {}, false, std::nullopt
    });
    
    // Envelope protection
    register_function({
        "stall_protection", FunctionCategory::ENVELOPE_PROTECTION,
        1, 0.08f, {"aoa_sensor"}, false, std::nullopt
    });
    
    register_function({
        "overspeed_protection", FunctionCategory::ENVELOPE_PROTECTION,
        2, 0.05f, {"airspeed_sensor"}, false, std::nullopt
    });
    
    register_function({
        "bank_angle_protection", FunctionCategory::ENVELOPE_PROTECTION,
        3, 0.05f, {"attitude_sensor"}, true, "bank_limiter"
    });
    
    // Navigation
    register_function({
        "fms_coupling", FunctionCategory::NAVIGATION,
        4, 0.10f, {"fms_interface"}, true, "heading_hold"
    });
    
    register_function({
        "ils_coupling", FunctionCategory::NAVIGATION,
        3, 0.08f, {"ils_receiver"}, true, std::nullopt
    });
    
    // Performance optimization
    register_function({
        "wind_compensation", FunctionCategory::PERFORMANCE_OPTIMIZATION,
        5, 0.05f, {"wind_estimation"}, true, std::nullopt
    });
    
    register_function({
        "ride_quality", FunctionCategory::PASSENGER_COMFORT,
        6, 0.03f, {}, true, std::nullopt
    });
}

void AutopilotDegradedModeManager::configure_altitude_hold_degraded() {
    // Simplified altitude hold for degraded mode
    update_function_health("pitch_control", 0.7f);  // Reduce gains
    update_function_health("throttle_control", 0.8f);  // Simpler speed control
    
    // Disable optimizations
    update_function_health("wind_compensation", 0.0f);
    update_function_health("ride_quality", 0.0f);
}

void AutopilotDegradedModeManager::configure_heading_hold_degraded() {
    // Basic heading hold only
    update_function_health("roll_control", 0.8f);
    update_function_health("yaw_control", 0.5f);  // Reduced yaw damping
    
    // Disable FMS coupling
    update_function_health("fms_coupling", 0.0f);
}

void AutopilotDegradedModeManager::configure_approach_mode_degraded() {
    // Essential approach functions only
    if (get_current_mode() != DegradedMode::NORMAL_OPERATION) {
        // Disable autoland in degraded modes
        update_function_health("ils_coupling", 0.0f);
        
        // Maintain basic flight path control
        update_function_health("pitch_control", 0.9f);
        update_function_health("roll_control", 0.9f);
    }
}

bool AutopilotDegradedModeManager::handle_approach_degradation() {
    if (get_current_mode() == DegradedMode::NORMAL_OPERATION) {
        return true;  // No degradation needed
    }
    
    // Force manual approach in severely degraded modes
    if (get_current_mode() == DegradedMode::ESSENTIAL_FUNCTIONS_ONLY ||
        get_current_mode() == DegradedMode::EMERGENCY_RETURN) {
        
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                   "Approach mode unavailable in degraded state - manual approach required");
        
        // Maintain current altitude and heading only
        configure_altitude_hold_degraded();
        configure_heading_hold_degraded();
        
        return false;  // Approach mode not available
    }
    
    // Allow degraded approach in reduced performance mode
    configure_approach_mode_degraded();
    return true;
}

bool AutopilotDegradedModeManager::handle_autoland_degradation() {
    // Autoland only available in normal operation
    if (get_current_mode() != DegradedMode::NORMAL_OPERATION) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                   "Autoland unavailable in degraded mode - manual landing required");
        return false;
    }
    
    return true;
}

// DegradedModePerformanceAdapter implementation
template<typename T>
T DegradedModePerformanceAdapter::simplify_control_algorithm(
    T full_algorithm_output, float complexity_factor) {
    
    // Scale output by complexity factor
    return static_cast<T>(full_algorithm_output * complexity_factor);
}

std::chrono::milliseconds DegradedModePerformanceAdapter::adapt_update_rate(
    std::chrono::milliseconds nominal_rate, float scaling_factor) {
    
    // Increase period (slower rate) for degraded performance
    auto adapted_period = nominal_rate.count() / scaling_factor;
    return std::chrono::milliseconds(static_cast<int>(adapted_period));
}

void DegradedModePerformanceAdapter::reduce_sensor_fusion_complexity(
    uint32_t& active_sensors, float complexity_factor) {
    
    // Reduce number of sensors used in fusion
    uint32_t target_sensors = static_cast<uint32_t>(active_sensors * complexity_factor);
    active_sensors = std::max(target_sensors, 1u);  // At least one sensor
}

DegradedModePerformanceAdapter::SimplifiedControlLaw 
DegradedModePerformanceAdapter::degrade_control_law(
    float nominal_kp, float nominal_ki, float nominal_kd, 
    float degradation_factor) {
    
    SimplifiedControlLaw simplified;
    
    // Reduce gains proportionally
    simplified.proportional_gain = nominal_kp * degradation_factor;
    simplified.integral_gain = nominal_ki * degradation_factor;
    simplified.derivative_gain = nominal_kd * degradation_factor;
    
    // Disable complex terms in severe degradation
    if (degradation_factor < 0.5f) {
        simplified.disable_derivative = true;
        simplified.derivative_gain = 0.0f;
    }
    
    if (degradation_factor < 0.3f) {
        simplified.disable_integral = true;
        simplified.integral_gain = 0.0f;
    }
    
    // Apply output limiting for safety
    simplified.output_limit = 0.7f * degradation_factor;
    
    return simplified;
}

// DegradedModeCoordinator implementation
DegradedModeCoordinator::DegradedModeCoordinator(
    std::shared_ptr<DegradedModeOperationManager> degraded_mgr,
    std::shared_ptr<AdaptiveReconfigurationManager> reconfig_mgr)
    : degraded_mgr_(degraded_mgr), reconfig_mgr_(reconfig_mgr) {
}

bool DegradedModeCoordinator::coordinate_system_degradation(
    float system_health, const std::vector<std::string>& failed_components) {
    
    // First determine recommended degraded mode
    float available_resources = degraded_mgr_->get_available_resources();
    DegradedMode recommended_mode = degraded_mgr_->recommend_degraded_mode(
        system_health, available_resources, failed_components);
    
    // Map to system configuration
    SystemConfiguration target_config = map_mode_to_configuration(recommended_mode);
    
    // Request reconfiguration
    bool reconfig_success = reconfig_mgr_->request_reconfiguration(
        ReconfigurationTrigger::PERFORMANCE_DEGRADATION,
        "System degradation requires mode change");
    
    // Apply degraded mode
    bool degrade_success = degraded_mgr_->transition_to_degraded_mode(
        recommended_mode, "Coordinated system degradation");
    
    return reconfig_success && degrade_success;
}

bool DegradedModeCoordinator::coordinate_degraded_recovery() {
    // Check if recovery is possible
    if (!degraded_mgr_->can_exit_degraded_mode()) {
        return false;
    }
    
    // Attempt mode improvement
    bool mode_improved = degraded_mgr_->attempt_mode_improvement();
    
    if (mode_improved) {
        // Update system configuration to match
        DegradedMode new_mode = degraded_mgr_->get_current_mode();
        SystemConfiguration new_config = map_mode_to_configuration(new_mode);
        
        return reconfig_mgr_->request_reconfiguration(
            ReconfigurationTrigger::MANUAL_OVERRIDE,
            "Degraded mode recovery");
    }
    
    return false;
}

DegradedModeCoordinator::DegradedStatus 
DegradedModeCoordinator::get_degraded_status() const {
    DegradedStatus status;
    
    status.current_mode = degraded_mgr_->get_current_mode();
    status.current_config = reconfig_mgr_->get_current_configuration();
    
    // Get performance factor
    auto disabled_functions = degraded_mgr_->get_disabled_functions();
    auto active_functions = degraded_mgr_->get_active_functions();
    
    if (!active_functions.empty()) {
        float total_factor = 0.0f;
        for (const auto& func : active_functions) {
            total_factor += degraded_mgr_->get_performance_scaling_factor(func);
        }
        status.overall_performance_factor = total_factor / active_functions.size();
    } else {
        status.overall_performance_factor = 0.0f;
    }
    
    // List limitations
    for (const auto& func : disabled_functions) {
        status.active_limitations.push_back(func + " disabled");
    }
    
    // Generate pilot advisory
    switch (status.current_mode) {
        case DegradedMode::NORMAL_OPERATION:
            status.pilot_advisory = "System operating normally";
            break;
        case DegradedMode::REDUCED_PERFORMANCE:
            status.pilot_advisory = "Monitor system closely - performance reduced";
            break;
        case DegradedMode::ESSENTIAL_FUNCTIONS_ONLY:
            status.pilot_advisory = "Prepare for manual takeover if needed";
            break;
        case DegradedMode::EMERGENCY_RETURN:
            status.pilot_advisory = "Execute return to base procedures";
            break;
        case DegradedMode::MANUAL_REVERSION:
            status.pilot_advisory = "MANUAL CONTROL REQUIRED";
            break;
        default:
            status.pilot_advisory = "Monitor system status";
    }
    
    return status;
}

DegradedMode DegradedModeCoordinator::map_configuration_to_mode(
    SystemConfiguration config) const {
    
    switch (config) {
        case SystemConfiguration::FULL_REDUNDANCY:
            return DegradedMode::NORMAL_OPERATION;
        case SystemConfiguration::DUAL_REDUNDANCY:
            return DegradedMode::REDUCED_PERFORMANCE;
        case SystemConfiguration::SINGLE_CHANNEL:
            return DegradedMode::ESSENTIAL_FUNCTIONS_ONLY;
        case SystemConfiguration::MINIMAL_FUNCTION:
            return DegradedMode::EMERGENCY_RETURN;
        case SystemConfiguration::EMERGENCY_BACKUP:
            return DegradedMode::MANUAL_REVERSION;
        default:
            return DegradedMode::SAFE_DESCENT;
    }
}

SystemConfiguration DegradedModeCoordinator::map_mode_to_configuration(
    DegradedMode mode) const {
    
    switch (mode) {
        case DegradedMode::NORMAL_OPERATION:
            return SystemConfiguration::FULL_REDUNDANCY;
        case DegradedMode::REDUCED_PERFORMANCE:
            return SystemConfiguration::DUAL_REDUNDANCY;
        case DegradedMode::ESSENTIAL_FUNCTIONS_ONLY:
            return SystemConfiguration::SINGLE_CHANNEL;
        case DegradedMode::EMERGENCY_RETURN:
        case DegradedMode::HOLD_PATTERN:
            return SystemConfiguration::MINIMAL_FUNCTION;
        case DegradedMode::MANUAL_REVERSION:
        case DegradedMode::SAFE_DESCENT:
            return SystemConfiguration::EMERGENCY_BACKUP;
        default:
            return SystemConfiguration::SINGLE_CHANNEL;
    }
}

// Explicit template instantiations
template float DegradedModePerformanceAdapter::simplify_control_algorithm<float>(
    float full_algorithm_output, float complexity_factor);
template double DegradedModePerformanceAdapter::simplify_control_algorithm<double>(
    double full_algorithm_output, float complexity_factor);

}  // namespace fault_handling
}  // namespace ap