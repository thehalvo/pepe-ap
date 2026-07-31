#pragma once

#include <unordered_map>
#include <vector>
#include <memory>
#include <functional>
#include <chrono>
#include <string>
#include <optional>
#include <set>
#include <mutex>
#include <thread>
#include "adaptive_reconfiguration_manager.h"

namespace ap {
namespace fault_handling {

enum class DegradedMode {
    NORMAL_OPERATION,           // Full functionality
    REDUCED_PERFORMANCE,        // Lower update rates, simplified algorithms
    ESSENTIAL_FUNCTIONS_ONLY,   // Only critical flight functions
    EMERGENCY_RETURN,           // RTB/Safe landing mode
    MANUAL_REVERSION,          // Pilot takeover required
    HOLD_PATTERN,              // Maintain current state
    SAFE_DESCENT               // Controlled descent to safe altitude
};

enum class FunctionCategory {
    CRITICAL_FLIGHT_CONTROL,    // Pitch, roll, yaw, throttle
    ENVELOPE_PROTECTION,        // Stall, overspeed protection
    NAVIGATION,                 // FMS integration, waypoint following
    PERFORMANCE_OPTIMIZATION,   // Fuel optimization, ride quality
    MONITORING_DIAGNOSTICS,     // Health monitoring, logging
    CREW_ALERTING,             // Warnings, cautions
    PASSENGER_COMFORT          // Smooth control, turbulence mitigation
};

struct FunctionDefinition {
    std::string name;
    FunctionCategory category;
    uint32_t priority;  // 1 = highest priority
    float resource_usage;  // CPU/memory usage (0.0 to 1.0)
    std::vector<std::string> dependencies;
    bool can_be_disabled;
    std::optional<std::string> fallback_function;
};

struct DegradedModeDefinition {
    DegradedMode mode;
    std::string description;
    std::set<FunctionCategory> enabled_categories;
    std::unordered_map<std::string, float> performance_factors;  // function -> scaling factor
    float max_resource_usage;  // Total resource cap
    std::chrono::milliseconds max_cycle_time;
    bool allows_automation;
    bool requires_pilot_notification;
};

class DegradedModeOperationManager {
public:
    struct Configuration {
        // Mode transition policies
        bool enable_automatic_degradation{true};
        bool enable_progressive_degradation{true};
        bool require_pilot_confirmation{false};  // For non-emergency degradations
        
        // Performance scaling
        float min_update_rate_factor{0.5f};  // Minimum 50% of nominal rate
        float min_algorithm_complexity{0.3f};  // Simplify algorithms to 30% complexity
        
        // Resource management
        float degraded_cpu_limit{0.6f};  // CPU limit in degraded modes
        float degraded_memory_limit{0.7f};  // Memory limit in degraded modes
        
        // Timing constraints
        std::chrono::milliseconds mode_transition_timeout{2000};
        std::chrono::milliseconds function_disable_grace_period{500};
    };

    explicit DegradedModeOperationManager(const Configuration& config);
    ~DegradedModeOperationManager() = default;

    // Mode management
    bool transition_to_degraded_mode(DegradedMode target_mode, const std::string& reason);
    DegradedMode get_current_mode() const;
    bool is_function_enabled(const std::string& function_name) const;
    
    // Function registration and management
    void register_function(const FunctionDefinition& function);
    void update_function_health(const std::string& function_name, float health_score);
    std::vector<std::string> get_active_functions() const;
    std::vector<std::string> get_disabled_functions() const;
    
    // Performance adaptation
    float get_performance_scaling_factor(const std::string& function_name) const;
    std::chrono::milliseconds get_adjusted_cycle_time(const std::string& function_name) const;
    
    // Resource management
    bool request_resource_allocation(const std::string& function_name, float requested_usage);
    float get_available_resources() const;
    void release_resources(const std::string& function_name);
    
    // Mode selection assistance
    DegradedMode recommend_degraded_mode(float system_health, 
                                        float available_resources,
                                        const std::vector<std::string>& failed_functions);
    
    // Pilot interface
    struct PilotNotification {
        DegradedMode mode;
        std::string message;
        std::vector<std::string> disabled_functions;
        std::vector<std::string> recommended_actions;
        bool requires_acknowledgment;
    };
    
    std::optional<PilotNotification> get_pending_notification() const;
    void acknowledge_notification();
    
    // Recovery
    bool can_exit_degraded_mode() const;
    bool attempt_mode_improvement();
    
    // Metrics
    struct DegradedModeMetrics {
        uint64_t total_degradations{0};
        uint64_t successful_recoveries{0};
        std::chrono::milliseconds total_time_degraded{0};
        std::unordered_map<DegradedMode, uint64_t> mode_entry_counts;
        std::unordered_map<std::string, uint64_t> function_disable_counts;
        float average_performance_factor{1.0f};
    };
    
    DegradedModeMetrics get_metrics() const;

private:
    Configuration config_;
    mutable std::mutex state_mutex_;
    
    // Current state
    DegradedMode current_mode_{DegradedMode::NORMAL_OPERATION};
    std::chrono::steady_clock::time_point mode_entry_time_;
    std::chrono::steady_clock::time_point last_mode_change_;
    
    // Function management
    std::unordered_map<std::string, FunctionDefinition> registered_functions_;
    std::unordered_map<std::string, float> function_health_scores_;
    std::unordered_map<std::string, bool> function_enabled_states_;
    std::unordered_map<std::string, float> function_resource_allocations_;
    
    // Mode definitions
    std::unordered_map<DegradedMode, DegradedModeDefinition> mode_definitions_;
    
    // Performance scaling
    std::unordered_map<std::string, float> current_scaling_factors_;
    
    // Pilot notifications
    std::optional<PilotNotification> pending_notification_;
    
    // Metrics
    DegradedModeMetrics metrics_;
    
    // Helper functions
    void initialize_mode_definitions();
    bool validate_mode_transition(DegradedMode from, DegradedMode to) const;
    void apply_mode_configuration(DegradedMode mode);
    void disable_functions_by_priority(float target_resource_usage);
    void update_scaling_factors();
    float calculate_total_resource_usage() const;
    std::vector<std::string> get_functions_by_category(FunctionCategory category) const;
    void generate_pilot_notification(DegradedMode new_mode, const std::string& reason);
};

// Specialized degraded mode manager for autopilot systems
class AutopilotDegradedModeManager : public DegradedModeOperationManager {
public:
    explicit AutopilotDegradedModeManager(const Configuration& config);
    
    // Autopilot-specific functions
    void register_autopilot_functions();
    
    // Mode-specific behaviors
    void configure_altitude_hold_degraded();
    void configure_heading_hold_degraded();
    void configure_approach_mode_degraded();
    
    // Special handling for critical phases
    bool handle_approach_degradation();
    bool handle_autoland_degradation();
    
    // Integration with flight envelope protection
    void coordinate_with_fep(DegradedMode mode);
    
private:
    void setup_autopilot_mode_definitions();
    void define_autopilot_function_priorities();
};

// Performance adapter for degraded modes
class DegradedModePerformanceAdapter {
public:
    // Algorithm simplification
    template<typename T>
    static T simplify_control_algorithm(T full_algorithm_output, float complexity_factor);
    
    // Update rate adaptation
    static std::chrono::milliseconds adapt_update_rate(
        std::chrono::milliseconds nominal_rate, float scaling_factor);
    
    // Sensor fusion simplification
    static void reduce_sensor_fusion_complexity(
        uint32_t& active_sensors, float complexity_factor);
    
    // Control law degradation
    struct SimplifiedControlLaw {
        float proportional_gain;
        float integral_gain;
        float derivative_gain;
        bool disable_integral;
        bool disable_derivative;
        float output_limit;
    };
    
    static SimplifiedControlLaw degrade_control_law(
        float nominal_kp, float nominal_ki, float nominal_kd, 
        float degradation_factor);
};

// Integration coordinator for degraded modes
class DegradedModeCoordinator {
public:
    DegradedModeCoordinator(
        std::shared_ptr<DegradedModeOperationManager> degraded_mgr,
        std::shared_ptr<AdaptiveReconfigurationManager> reconfig_mgr);
    
    // Coordinated degradation based on system state
    bool coordinate_system_degradation(float system_health,
                                     const std::vector<std::string>& failed_components);
    
    // Recovery coordination
    bool coordinate_degraded_recovery();
    
    // Status reporting
    struct DegradedStatus {
        DegradedMode current_mode;
        SystemConfiguration current_config;
        float overall_performance_factor;
        std::vector<std::string> active_limitations;
        std::string pilot_advisory;
    };
    
    DegradedStatus get_degraded_status() const;
    
private:
    std::shared_ptr<DegradedModeOperationManager> degraded_mgr_;
    std::shared_ptr<AdaptiveReconfigurationManager> reconfig_mgr_;
    
    DegradedMode map_configuration_to_mode(SystemConfiguration config) const;
    SystemConfiguration map_mode_to_configuration(DegradedMode mode) const;
};

}  // namespace fault_handling
}  // namespace ap