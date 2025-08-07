#pragma once

#include <unordered_map>
#include <vector>
#include <memory>
#include <functional>
#include <chrono>
#include <optional>
#include <mutex>
#include <atomic>
#include "../flight_control_computers/redundancy_management/redundancy_manager.h"
#include "../sensor_interfaces_data_fusion/sensor_redundancy.h"
#include "byzantine_fault_tolerant_voter.h"

namespace ap {
namespace fault_handling {

enum class SystemConfiguration {
    FULL_REDUNDANCY,          // All channels active, full voting
    DUAL_REDUNDANCY,          // Two channels active, simple comparison
    SINGLE_CHANNEL,           // Single channel with enhanced monitoring
    MINIMAL_FUNCTION,         // Essential functions only
    EMERGENCY_BACKUP,         // Emergency backup mode
    SAFE_SHUTDOWN            // Controlled shutdown sequence
};

enum class ReconfigurationTrigger {
    CHANNEL_FAILURE,
    SENSOR_FAILURE,
    BYZANTINE_DETECTION,
    PERFORMANCE_DEGRADATION,
    RESOURCE_EXHAUSTION,
    ENVIRONMENTAL_STRESS,
    MANUAL_OVERRIDE,
    PREDICTIVE_MAINTENANCE
};

struct ReconfigurationEvent {
    ReconfigurationTrigger trigger;
    SystemConfiguration from_config;
    SystemConfiguration to_config;
    std::chrono::steady_clock::time_point timestamp;
    std::string reason;
    bool was_successful;
    std::chrono::milliseconds reconfiguration_time;
};

struct SystemResource {
    enum Type { CPU, MEMORY, BANDWIDTH, POWER };
    Type type;
    float current_usage;      // 0.0 to 1.0
    float peak_usage;        // 0.0 to 1.0
    float threshold_warning;  // 0.0 to 1.0
    float threshold_critical; // 0.0 to 1.0
};

struct ComponentHealth {
    std::string component_name;
    float health_score;       // 0.0 (failed) to 1.0 (perfect)
    uint32_t failure_count;
    std::chrono::steady_clock::time_point last_failure;
    bool is_critical;
    bool can_be_disabled;
};

class AdaptiveReconfigurationManager {
public:
    struct Configuration {
        // Reconfiguration policies
        bool enable_predictive_reconfiguration{true};
        bool enable_graceful_degradation{true};
        bool enable_automatic_recovery{true};
        
        // Timing constraints
        std::chrono::milliseconds max_reconfiguration_time{500};
        std::chrono::milliseconds stability_period{5000};  // Time before attempting recovery
        std::chrono::milliseconds health_check_interval{1000};
        
        // Resource thresholds
        float cpu_warning_threshold{0.7f};
        float cpu_critical_threshold{0.9f};
        float memory_warning_threshold{0.8f};
        float memory_critical_threshold{0.95f};
        
        // Failure thresholds
        uint32_t max_failures_before_degradation{3};
        uint32_t max_byzantine_channels{1};
        float min_health_score_for_recovery{0.8f};
    };

    explicit AdaptiveReconfigurationManager(const Configuration& config);
    ~AdaptiveReconfigurationManager() = default;

    // Main reconfiguration interface
    bool request_reconfiguration(ReconfigurationTrigger trigger, 
                               const std::string& reason);
    
    // System state management
    SystemConfiguration get_current_configuration() const;
    bool is_reconfiguration_in_progress() const;
    std::vector<ReconfigurationEvent> get_reconfiguration_history() const;
    
    // Health and resource monitoring
    void update_component_health(const std::string& component_name, 
                               float health_score, bool is_critical);
    void update_resource_usage(SystemResource::Type type, float usage);
    
    // Channel and sensor management
    void notify_channel_failure(uint32_t channel_id);
    void notify_sensor_failure(const std::string& sensor_id);
    void notify_byzantine_detection(const std::vector<uint32_t>& byzantine_channels);
    
    // Recovery and optimization
    bool attempt_automatic_recovery();
    void optimize_configuration_for_current_load();
    
    // Configuration constraints
    void set_minimum_configuration(SystemConfiguration min_config);
    void enable_configuration(SystemConfiguration config, bool enabled);
    
    // Performance metrics
    struct PerformanceMetrics {
        uint64_t total_reconfigurations{0};
        uint64_t successful_reconfigurations{0};
        uint64_t failed_reconfigurations{0};
        uint64_t automatic_recoveries{0};
        std::chrono::milliseconds average_reconfiguration_time{0};
        float system_availability{1.0f};  // Uptime percentage
        uint32_t current_active_channels{0};
        uint32_t current_active_sensors{0};
    };
    
    PerformanceMetrics get_performance_metrics() const;

private:
    Configuration config_;
    mutable std::mutex state_mutex_;
    
    // Current state
    std::atomic<SystemConfiguration> current_configuration_{SystemConfiguration::FULL_REDUNDANCY};
    std::atomic<bool> reconfiguration_in_progress_{false};
    std::chrono::steady_clock::time_point last_reconfiguration_time_;
    
    // Component tracking
    std::unordered_map<std::string, ComponentHealth> component_health_;
    std::unordered_map<SystemResource::Type, SystemResource> resource_usage_;
    std::vector<ReconfigurationEvent> reconfiguration_history_;
    
    // Channel and sensor state
    std::unordered_map<uint32_t, bool> channel_states_;  // true = active
    std::unordered_map<std::string, bool> sensor_states_; // true = active
    std::vector<uint32_t> byzantine_channels_;
    
    // Configuration management
    std::unordered_map<SystemConfiguration, bool> allowed_configurations_;
    SystemConfiguration minimum_configuration_{SystemConfiguration::EMERGENCY_BACKUP};
    
    // Performance tracking
    PerformanceMetrics metrics_;
    std::chrono::steady_clock::time_point system_start_time_;
    
    // Reconfiguration strategies
    struct ReconfigurationStrategy {
        std::function<bool(AdaptiveReconfigurationManager*)> can_apply;
        std::function<SystemConfiguration(AdaptiveReconfigurationManager*)> determine_target;
        std::function<bool(AdaptiveReconfigurationManager*, SystemConfiguration)> execute;
    };
    
    std::unordered_map<ReconfigurationTrigger, ReconfigurationStrategy> strategies_;
    
    // Helper functions
    void initialize_strategies();
    bool can_transition_to(SystemConfiguration target) const;
    bool execute_reconfiguration(SystemConfiguration target, const std::string& reason);
    void update_metrics(bool success, std::chrono::milliseconds duration);
    
    // Strategy implementations
    bool handle_channel_failure_reconfiguration();
    bool handle_sensor_failure_reconfiguration();
    bool handle_byzantine_reconfiguration();
    bool handle_performance_degradation();
    bool handle_resource_exhaustion();
    
    // Configuration transition logic
    void transition_to_dual_redundancy();
    void transition_to_single_channel();
    void transition_to_minimal_function();
    void transition_to_emergency_backup();
    
    // Recovery logic
    bool can_recover_to_higher_configuration() const;
    SystemConfiguration determine_optimal_configuration() const;
    
    // Monitoring
    void periodic_health_check();
    float calculate_system_health_score() const;
    bool are_resources_sufficient_for(SystemConfiguration config) const;
};

// Specialized reconfiguration for flight control systems
class FlightControlReconfigurationManager : public AdaptiveReconfigurationManager {
public:
    struct FlightPhase {
        enum Phase { GROUND, TAKEOFF, CLIMB, CRUISE, DESCENT, APPROACH, LANDING };
        Phase current_phase;
        bool is_critical;  // Takeoff, approach, landing are critical
    };
    
    explicit FlightControlReconfigurationManager(const Configuration& config);
    
    // Flight-specific reconfiguration
    void update_flight_phase(FlightPhase::Phase phase);
    bool request_flight_aware_reconfiguration(ReconfigurationTrigger trigger,
                                            const std::string& reason);
    
    // Safety constraints based on flight phase
    SystemConfiguration get_minimum_safe_configuration() const;
    bool is_reconfiguration_allowed_in_current_phase() const;
    
private:
    FlightPhase flight_phase_{FlightPhase::GROUND, false};
    
    // Flight phase specific constraints
    std::unordered_map<FlightPhase::Phase, SystemConfiguration> minimum_phase_configurations_{
        {FlightPhase::GROUND, SystemConfiguration::SINGLE_CHANNEL},
        {FlightPhase::TAKEOFF, SystemConfiguration::FULL_REDUNDANCY},
        {FlightPhase::CLIMB, SystemConfiguration::DUAL_REDUNDANCY},
        {FlightPhase::CRUISE, SystemConfiguration::DUAL_REDUNDANCY},
        {FlightPhase::DESCENT, SystemConfiguration::DUAL_REDUNDANCY},
        {FlightPhase::APPROACH, SystemConfiguration::FULL_REDUNDANCY},
        {FlightPhase::LANDING, SystemConfiguration::FULL_REDUNDANCY}
    };
};

// Integration with existing systems
class ReconfigurationCoordinator {
public:
    ReconfigurationCoordinator(
        std::shared_ptr<AdaptiveReconfigurationManager> reconfig_mgr,
        std::shared_ptr<RedundancyManager> redundancy_mgr,
        std::shared_ptr<sensor_interfaces::SensorRedundancyManager> sensor_mgr,
        std::shared_ptr<ByzantineFaultTolerantVoter<float>> bft_voter);
    
    // Coordinated reconfiguration
    bool coordinate_system_reconfiguration(ReconfigurationTrigger trigger,
                                         const std::string& reason);
    
    // Status reporting
    struct SystemStatus {
        SystemConfiguration current_config;
        uint32_t active_channels;
        uint32_t active_sensors;
        float overall_health;
        bool is_stable;
        std::string status_message;
    };
    
    SystemStatus get_system_status() const;
    
private:
    std::shared_ptr<AdaptiveReconfigurationManager> reconfig_mgr_;
    std::shared_ptr<RedundancyManager> redundancy_mgr_;
    std::shared_ptr<sensor_interfaces::SensorRedundancyManager> sensor_mgr_;
    std::shared_ptr<ByzantineFaultTolerantVoter<float>> bft_voter_;
    
    bool synchronize_configurations();
    bool validate_configuration_consistency();
};

}  // namespace fault_handling
}  // namespace ap