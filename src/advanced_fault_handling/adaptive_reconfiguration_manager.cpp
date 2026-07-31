#include "adaptive_reconfiguration_manager.h"
#include "logger.h"
#include <algorithm>
#include <numeric>

namespace ap {
namespace fault_handling {

AdaptiveReconfigurationManager::AdaptiveReconfigurationManager(const Configuration& config)
    : config_(config), system_start_time_(std::chrono::steady_clock::now()) {
    
    // Initialize allowed configurations
    allowed_configurations_ = {
        {SystemConfiguration::FULL_REDUNDANCY, true},
        {SystemConfiguration::DUAL_REDUNDANCY, true},
        {SystemConfiguration::SINGLE_CHANNEL, true},
        {SystemConfiguration::MINIMAL_FUNCTION, true},
        {SystemConfiguration::EMERGENCY_BACKUP, true},
        {SystemConfiguration::SAFE_SHUTDOWN, false}  // Only in extreme cases
    };
    
    // Initialize reconfiguration strategies
    initialize_strategies();
    
    // Start periodic health monitoring
    // In real implementation, this would spawn a thread
    last_reconfiguration_time_ = std::chrono::steady_clock::now();
}

void AdaptiveReconfigurationManager::initialize_strategies() {
    // Channel failure strategy
    strategies_[ReconfigurationTrigger::CHANNEL_FAILURE] = {
        // Can apply
        [](AdaptiveReconfigurationManager* mgr) {
            return mgr->current_configuration_ != SystemConfiguration::SAFE_SHUTDOWN;
        },
        // Determine target
        [](AdaptiveReconfigurationManager* mgr) {
            uint32_t active_channels = std::count_if(
                mgr->channel_states_.begin(), mgr->channel_states_.end(),
                [](const auto& pair) { return pair.second; });
            
            if (active_channels >= 3) return SystemConfiguration::FULL_REDUNDANCY;
            if (active_channels == 2) return SystemConfiguration::DUAL_REDUNDANCY;
            if (active_channels == 1) return SystemConfiguration::SINGLE_CHANNEL;
            return SystemConfiguration::EMERGENCY_BACKUP;
        },
        // Execute
        [](AdaptiveReconfigurationManager* mgr, SystemConfiguration target) {
            mgr->execute_reconfiguration(target, "Channel failure detected");
            return true;
        }
    };
    
    // Byzantine detection strategy
    strategies_[ReconfigurationTrigger::BYZANTINE_DETECTION] = {
        // Can apply
        [](AdaptiveReconfigurationManager* mgr) {
            return mgr->byzantine_channels_.size() <= mgr->config_.max_byzantine_channels;
        },
        // Determine target
        [](AdaptiveReconfigurationManager* mgr) {
            // Isolate Byzantine channels and reconfigure
            uint32_t healthy_channels = mgr->channel_states_.size() - mgr->byzantine_channels_.size();
            
            if (healthy_channels >= 3) return SystemConfiguration::FULL_REDUNDANCY;
            if (healthy_channels >= 2) return SystemConfiguration::DUAL_REDUNDANCY;
            return SystemConfiguration::MINIMAL_FUNCTION;  // Enhanced monitoring needed
        },
        // Execute
        [](AdaptiveReconfigurationManager* mgr, SystemConfiguration target) {
            // Isolate Byzantine channels first
            for (uint32_t channel_id : mgr->byzantine_channels_) {
                mgr->channel_states_[channel_id] = false;
            }
            return mgr->execute_reconfiguration(target, "Byzantine behavior detected");
        }
    };
    
    // Resource exhaustion strategy
    strategies_[ReconfigurationTrigger::RESOURCE_EXHAUSTION] = {
        // Can apply
        [](AdaptiveReconfigurationManager* mgr) {
            auto cpu_it = mgr->resource_usage_.find(SystemResource::CPU);
            auto mem_it = mgr->resource_usage_.find(SystemResource::MEMORY);
            
            return (cpu_it != mgr->resource_usage_.end() && 
                   cpu_it->second.current_usage > mgr->config_.cpu_critical_threshold) ||
                   (mem_it != mgr->resource_usage_.end() && 
                   mem_it->second.current_usage > mgr->config_.memory_critical_threshold);
        },
        // Determine target
        [](AdaptiveReconfigurationManager* mgr) {
            // Progressively reduce functionality to save resources
            switch (mgr->current_configuration_) {
                case SystemConfiguration::FULL_REDUNDANCY:
                    return SystemConfiguration::DUAL_REDUNDANCY;
                case SystemConfiguration::DUAL_REDUNDANCY:
                    return SystemConfiguration::SINGLE_CHANNEL;
                case SystemConfiguration::SINGLE_CHANNEL:
                    return SystemConfiguration::MINIMAL_FUNCTION;
                default:
                    return SystemConfiguration::EMERGENCY_BACKUP;
            }
        },
        // Execute
        [](AdaptiveReconfigurationManager* mgr, SystemConfiguration target) {
            return mgr->execute_reconfiguration(target, "Resource exhaustion mitigation");
        }
    };
    
    // Performance degradation strategy
    strategies_[ReconfigurationTrigger::PERFORMANCE_DEGRADATION] = {
        // Can apply
        [](AdaptiveReconfigurationManager* mgr) {
            float health_score = mgr->calculate_system_health_score();
            return health_score < 0.7f && health_score > 0.3f;  // Not too bad, not too good
        },
        // Determine target
        [](AdaptiveReconfigurationManager* mgr) {
            // Try to maintain current redundancy level but optimize
            return mgr->determine_optimal_configuration();
        },
        // Execute
        [](AdaptiveReconfigurationManager* mgr, SystemConfiguration target) {
            mgr->optimize_configuration_for_current_load();
            return mgr->execute_reconfiguration(target, "Performance optimization");
        }
    };
}

bool AdaptiveReconfigurationManager::request_reconfiguration(
    ReconfigurationTrigger trigger, const std::string& reason) {
    
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    if (reconfiguration_in_progress_) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Reconfiguration already in progress, request denied");
        return false;
    }
    
    // Check if strategy exists and can be applied
    auto strategy_it = strategies_.find(trigger);
    if (strategy_it == strategies_.end() || !strategy_it->second.can_apply(this)) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Reconfiguration strategy cannot be applied for trigger");
        return false;
    }
    
    // Check stability period
    auto time_since_last = std::chrono::steady_clock::now() - last_reconfiguration_time_;
    if (time_since_last < config_.stability_period && 
        trigger != ReconfigurationTrigger::BYZANTINE_DETECTION &&
        trigger != ReconfigurationTrigger::CHANNEL_FAILURE) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "System in stability period, deferring reconfiguration");
        return false;
    }
    
    reconfiguration_in_progress_ = true;
    auto start_time = std::chrono::steady_clock::now();
    
    // Determine target configuration
    SystemConfiguration target = strategy_it->second.determine_target(this);
    
    // Check if transition is allowed
    if (!can_transition_to(target)) {
        reconfiguration_in_progress_ = false;
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Cannot transition to target configuration");
        return false;
    }
    
    // Execute reconfiguration
    bool success = strategy_it->second.execute(this, target);
    
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start_time);
    
    // Record event
    ReconfigurationEvent event{
        trigger,
        current_configuration_.load(),
        target,
        std::chrono::steady_clock::now(),
        reason,
        success,
        duration
    };
    reconfiguration_history_.push_back(event);
    
    // Update metrics
    update_metrics(success, duration);
    
    if (success) {
        current_configuration_ = target;
        last_reconfiguration_time_ = std::chrono::steady_clock::now();
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Reconfiguration successful: " + reason);
    } else {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Reconfiguration failed: " + reason);
    }
    
    reconfiguration_in_progress_ = false;
    return success;
}

SystemConfiguration AdaptiveReconfigurationManager::get_current_configuration() const {
    return current_configuration_.load();
}

bool AdaptiveReconfigurationManager::is_reconfiguration_in_progress() const {
    return reconfiguration_in_progress_.load();
}

void AdaptiveReconfigurationManager::update_component_health(
    const std::string& component_name, float health_score, bool is_critical) {
    
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    auto& health = component_health_[component_name];
    health.component_name = component_name;
    health.health_score = std::clamp(health_score, 0.0f, 1.0f);
    health.is_critical = is_critical;
    
    if (health_score < 0.5f) {
        health.failure_count++;
        health.last_failure = std::chrono::steady_clock::now();
        
        // Check if component failures warrant reconfiguration
        if (health.failure_count >= config_.max_failures_before_degradation && is_critical) {
            request_reconfiguration(ReconfigurationTrigger::PERFORMANCE_DEGRADATION,
                                  "Critical component " + component_name + " degraded");
        }
    }
}

void AdaptiveReconfigurationManager::update_resource_usage(
    SystemResource::Type type, float usage) {
    
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    auto& resource = resource_usage_[type];
    resource.type = type;
    resource.current_usage = std::clamp(usage, 0.0f, 1.0f);
    resource.peak_usage = std::max(resource.peak_usage, resource.current_usage);
    
    // Set default thresholds if not already set
    if (resource.threshold_warning == 0.0f) {
        switch (type) {
            case SystemResource::CPU:
                resource.threshold_warning = config_.cpu_warning_threshold;
                resource.threshold_critical = config_.cpu_critical_threshold;
                break;
            case SystemResource::MEMORY:
                resource.threshold_warning = config_.memory_warning_threshold;
                resource.threshold_critical = config_.memory_critical_threshold;
                break;
            default:
                resource.threshold_warning = 0.8f;
                resource.threshold_critical = 0.95f;
        }
    }
    
    // Check for resource exhaustion
    if (resource.current_usage > resource.threshold_critical) {
        request_reconfiguration(ReconfigurationTrigger::RESOURCE_EXHAUSTION,
                              "Resource exhaustion detected");
    }
}

void AdaptiveReconfigurationManager::notify_channel_failure(uint32_t channel_id) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    channel_states_[channel_id] = false;
    
    // Count remaining active channels
    uint32_t active_channels = std::count_if(
        channel_states_.begin(), channel_states_.end(),
        [](const auto& pair) { return pair.second; });
    
    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
               "Channel " + std::to_string(channel_id) + " failed. " +
               std::to_string(active_channels) + " channels remaining");
    
    // Trigger reconfiguration if needed
    if (active_channels < 3 && current_configuration_ == SystemConfiguration::FULL_REDUNDANCY) {
        request_reconfiguration(ReconfigurationTrigger::CHANNEL_FAILURE,
                              "Channel failure reduced redundancy");
    }
}

void AdaptiveReconfigurationManager::notify_byzantine_detection(
    const std::vector<uint32_t>& byzantine_channels) {
    
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    byzantine_channels_ = byzantine_channels;
    
    if (!byzantine_channels.empty()) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                   "Byzantine behavior detected in " + 
                   std::to_string(byzantine_channels.size()) + " channels");
        
        request_reconfiguration(ReconfigurationTrigger::BYZANTINE_DETECTION,
                              "Byzantine fault tolerance required");
    }
}

bool AdaptiveReconfigurationManager::attempt_automatic_recovery() {
    if (!config_.enable_automatic_recovery) {
        return false;
    }
    
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    // Check if system health has improved
    float current_health = calculate_system_health_score();
    if (current_health < config_.min_health_score_for_recovery) {
        return false;
    }
    
    // Check if we can move to a higher configuration
    if (!can_recover_to_higher_configuration()) {
        return false;
    }
    
    SystemConfiguration target = determine_optimal_configuration();
    
    // Only recover to higher redundancy levels
    if (target <= current_configuration_) {
        return false;
    }
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Attempting automatic recovery to higher configuration");
    
    return request_reconfiguration(ReconfigurationTrigger::MANUAL_OVERRIDE,
                                 "Automatic recovery - system health improved");
}

void AdaptiveReconfigurationManager::optimize_configuration_for_current_load() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    // Disable non-critical components in degraded modes
    if (current_configuration_ == SystemConfiguration::MINIMAL_FUNCTION ||
        current_configuration_ == SystemConfiguration::EMERGENCY_BACKUP) {
        
        for (auto& [name, health] : component_health_) {
            if (!health.is_critical && health.can_be_disabled) {
                AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Disabling non-critical component: " + name);
                health.health_score = 0.0f;  // Mark as disabled
            }
        }
    }
    
    // Adjust resource allocations based on configuration
    // In real implementation, this would interface with the OS/RTOS
}

bool AdaptiveReconfigurationManager::can_transition_to(SystemConfiguration target) const {
    // Check if target configuration is allowed
    auto it = allowed_configurations_.find(target);
    if (it == allowed_configurations_.end() || !it->second) {
        return false;
    }
    
    // Check if target meets minimum requirements
    if (target < minimum_configuration_) {
        return false;
    }
    
    // Check resource availability for target configuration
    if (!are_resources_sufficient_for(target)) {
        return false;
    }
    
    return true;
}

bool AdaptiveReconfigurationManager::execute_reconfiguration(
    SystemConfiguration target, const std::string& reason) {
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
               "Executing reconfiguration from " + 
               std::to_string(static_cast<int>(current_configuration_.load())) +
               " to " + std::to_string(static_cast<int>(target)) +
               " - Reason: " + reason);
    
    // Execute configuration-specific transitions
    switch (target) {
        case SystemConfiguration::DUAL_REDUNDANCY:
            transition_to_dual_redundancy();
            break;
        case SystemConfiguration::SINGLE_CHANNEL:
            transition_to_single_channel();
            break;
        case SystemConfiguration::MINIMAL_FUNCTION:
            transition_to_minimal_function();
            break;
        case SystemConfiguration::EMERGENCY_BACKUP:
            transition_to_emergency_backup();
            break;
        default:
            // No specific transition needed
            break;
    }
    
    return true;
}

void AdaptiveReconfigurationManager::transition_to_dual_redundancy() {
    // Disable third channel if moving from full redundancy
    if (current_configuration_ == SystemConfiguration::FULL_REDUNDANCY) {
        // Find least healthy channel to disable
        uint32_t channel_to_disable = 2;  // Default to third channel
        float min_health = 1.0f;
        
        for (const auto& [channel_id, active] : channel_states_) {
            if (active && component_health_.count("channel_" + std::to_string(channel_id))) {
                float health = component_health_["channel_" + std::to_string(channel_id)].health_score;
                if (health < min_health) {
                    min_health = health;
                    channel_to_disable = channel_id;
                }
            }
        }
        
        channel_states_[channel_to_disable] = false;
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Disabled channel " + std::to_string(channel_to_disable) + 
                   " for dual redundancy mode");
    }
}

void AdaptiveReconfigurationManager::transition_to_single_channel() {
    // Keep only the healthiest channel active
    uint32_t healthiest_channel = 0;
    float max_health = 0.0f;
    
    for (const auto& [channel_id, active] : channel_states_) {
        if (active && component_health_.count("channel_" + std::to_string(channel_id))) {
            float health = component_health_["channel_" + std::to_string(channel_id)].health_score;
            if (health > max_health) {
                max_health = health;
                healthiest_channel = channel_id;
            }
        }
    }
    
    // Disable all channels except the healthiest
    for (auto& [channel_id, active] : channel_states_) {
        active = (channel_id == healthiest_channel);
    }
    
    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Single channel mode - using channel " + 
               std::to_string(healthiest_channel));
}

void AdaptiveReconfigurationManager::transition_to_minimal_function() {
    // Disable all non-essential functions
    optimize_configuration_for_current_load();
    
    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Minimal function mode - only essential systems active");
}

void AdaptiveReconfigurationManager::transition_to_emergency_backup() {
    // Activate emergency systems
    AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL, "Emergency backup mode activated - prepare for degraded operation");
}

bool AdaptiveReconfigurationManager::can_recover_to_higher_configuration() const {
    // Check if enough time has passed since last reconfiguration
    auto time_since_last = std::chrono::steady_clock::now() - last_reconfiguration_time_;
    if (time_since_last < config_.stability_period) {
        return false;
    }
    
    // Check if failed components have recovered
    uint32_t recovered_channels = 0;
    for (const auto& [channel_id, active] : channel_states_) {
        if (!active) {
            // Check if channel can be recovered
            std::string channel_name = "channel_" + std::to_string(channel_id);
            auto health_it = component_health_.find(channel_name);
            if (health_it != component_health_.end() && 
                health_it->second.health_score >= config_.min_health_score_for_recovery) {
                recovered_channels++;
            }
        }
    }
    
    return recovered_channels > 0;
}

SystemConfiguration AdaptiveReconfigurationManager::determine_optimal_configuration() const {
    // Count available resources
    uint32_t active_channels = std::count_if(
        channel_states_.begin(), channel_states_.end(),
        [](const auto& pair) { return pair.second; });
    
    uint32_t healthy_channels = 0;
    for (const auto& [channel_id, active] : channel_states_) {
        std::string channel_name = "channel_" + std::to_string(channel_id);
        auto health_it = component_health_.find(channel_name);
        if (health_it != component_health_.end() && 
            health_it->second.health_score >= config_.min_health_score_for_recovery) {
            healthy_channels++;
        }
    }
    
    // Determine configuration based on available resources
    if (healthy_channels >= 3 && are_resources_sufficient_for(SystemConfiguration::FULL_REDUNDANCY)) {
        return SystemConfiguration::FULL_REDUNDANCY;
    } else if (healthy_channels >= 2 && are_resources_sufficient_for(SystemConfiguration::DUAL_REDUNDANCY)) {
        return SystemConfiguration::DUAL_REDUNDANCY;
    } else if (healthy_channels >= 1) {
        return SystemConfiguration::SINGLE_CHANNEL;
    } else {
        return SystemConfiguration::EMERGENCY_BACKUP;
    }
}

float AdaptiveReconfigurationManager::calculate_system_health_score() const {
    if (component_health_.empty()) {
        return 1.0f;  // Assume healthy if no data
    }
    
    float total_score = 0.0f;
    float total_weight = 0.0f;
    
    for (const auto& [name, health] : component_health_) {
        float weight = health.is_critical ? 2.0f : 1.0f;
        total_score += health.health_score * weight;
        total_weight += weight;
    }
    
    return (total_weight > 0) ? (total_score / total_weight) : 0.0f;
}

bool AdaptiveReconfigurationManager::are_resources_sufficient_for(
    SystemConfiguration config) const {
    
    // Define resource requirements for each configuration
    const std::unordered_map<SystemConfiguration, float> cpu_requirements = {
        {SystemConfiguration::FULL_REDUNDANCY, 0.7f},
        {SystemConfiguration::DUAL_REDUNDANCY, 0.5f},
        {SystemConfiguration::SINGLE_CHANNEL, 0.3f},
        {SystemConfiguration::MINIMAL_FUNCTION, 0.2f},
        {SystemConfiguration::EMERGENCY_BACKUP, 0.1f}
    };
    
    const std::unordered_map<SystemConfiguration, float> memory_requirements = {
        {SystemConfiguration::FULL_REDUNDANCY, 0.8f},
        {SystemConfiguration::DUAL_REDUNDANCY, 0.6f},
        {SystemConfiguration::SINGLE_CHANNEL, 0.4f},
        {SystemConfiguration::MINIMAL_FUNCTION, 0.3f},
        {SystemConfiguration::EMERGENCY_BACKUP, 0.2f}
    };
    
    // Check CPU resources
    auto cpu_it = resource_usage_.find(SystemResource::CPU);
    if (cpu_it != resource_usage_.end()) {
        float available_cpu = 1.0f - cpu_it->second.current_usage;
        if (available_cpu < cpu_requirements.at(config)) {
            return false;
        }
    }
    
    // Check memory resources
    auto mem_it = resource_usage_.find(SystemResource::MEMORY);
    if (mem_it != resource_usage_.end()) {
        float available_memory = 1.0f - mem_it->second.current_usage;
        if (available_memory < memory_requirements.at(config)) {
            return false;
        }
    }
    
    return true;
}

void AdaptiveReconfigurationManager::set_minimum_configuration(SystemConfiguration min_config) {
    minimum_configuration_ = min_config;
}

SystemConfiguration AdaptiveReconfigurationManager::get_minimum_configuration() const {
    return minimum_configuration_;
}

void AdaptiveReconfigurationManager::update_metrics(bool success, std::chrono::milliseconds duration) {
    metrics_.total_reconfigurations++;
    
    if (success) {
        metrics_.successful_reconfigurations++;
    } else {
        metrics_.failed_reconfigurations++;
    }
    
    // Update average reconfiguration time
    uint64_t total_time = metrics_.average_reconfiguration_time.count() * 
                         (metrics_.total_reconfigurations - 1) + duration.count();
    metrics_.average_reconfiguration_time = std::chrono::milliseconds(
        total_time / metrics_.total_reconfigurations);
    
    // Update system availability
    auto uptime = std::chrono::steady_clock::now() - system_start_time_;
    auto downtime = std::chrono::milliseconds(metrics_.failed_reconfigurations * 1000);  // Assume 1s per failure
    metrics_.system_availability = 1.0f - (downtime.count() / static_cast<float>(uptime.count()));
    
    // Update active component counts
    metrics_.current_active_channels = std::count_if(
        channel_states_.begin(), channel_states_.end(),
        [](const auto& pair) { return pair.second; });
    
    metrics_.current_active_sensors = std::count_if(
        sensor_states_.begin(), sensor_states_.end(),
        [](const auto& pair) { return pair.second; });
}

AdaptiveReconfigurationManager::PerformanceMetrics 
AdaptiveReconfigurationManager::get_performance_metrics() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return metrics_;
}

// FlightControlReconfigurationManager implementation
FlightControlReconfigurationManager::FlightControlReconfigurationManager(
    const Configuration& config) : AdaptiveReconfigurationManager(config) {
    
    // Set initial minimum configuration based on ground phase
    set_minimum_configuration(minimum_phase_configurations_[FlightPhase::GROUND]);
}

void FlightControlReconfigurationManager::update_flight_phase(FlightPhase::Phase phase) {
    flight_phase_.current_phase = phase;
    flight_phase_.is_critical = (phase == FlightPhase::TAKEOFF ||
                                phase == FlightPhase::APPROACH ||
                                phase == FlightPhase::LANDING);
    
    // Update minimum configuration for new phase
    set_minimum_configuration(minimum_phase_configurations_[phase]);
    
    // Check if current configuration meets minimum requirements
    if (get_current_configuration() < get_minimum_safe_configuration()) {
        request_reconfiguration(ReconfigurationTrigger::MANUAL_OVERRIDE,
                              "Flight phase change requires higher redundancy");
    }
}

bool FlightControlReconfigurationManager::request_flight_aware_reconfiguration(
    ReconfigurationTrigger trigger, const std::string& reason) {
    
    // Check if reconfiguration is allowed in current flight phase
    if (!is_reconfiguration_allowed_in_current_phase()) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                   "Reconfiguration blocked during critical flight phase");
        return false;
    }
    
    // Ensure we don't go below minimum safe configuration
    SystemConfiguration min_safe = get_minimum_safe_configuration();
    
    // Temporarily update minimum configuration
    auto original_min = get_minimum_configuration();
    set_minimum_configuration(min_safe);
    
    bool result = request_reconfiguration(trigger, reason);
    
    // Restore original minimum
    set_minimum_configuration(original_min);
    
    return result;
}

SystemConfiguration FlightControlReconfigurationManager::get_minimum_safe_configuration() const {
    return minimum_phase_configurations_.at(flight_phase_.current_phase);
}

bool FlightControlReconfigurationManager::is_reconfiguration_allowed_in_current_phase() const {
    // During critical phases, only allow upgrades or emergency reconfigurations
    if (flight_phase_.is_critical) {
        SystemConfiguration current = get_current_configuration();
        SystemConfiguration minimum = get_minimum_safe_configuration();
        
        // Allow if we're below minimum (emergency) or upgrading
        return current < minimum;
    }
    
    return true;
}

// ReconfigurationCoordinator implementation
ReconfigurationCoordinator::ReconfigurationCoordinator(
    std::shared_ptr<AdaptiveReconfigurationManager> reconfig_mgr,
    std::shared_ptr<RedundancyManager> redundancy_mgr,
    std::shared_ptr<ap::SensorRedundancyManager> sensor_mgr,
    std::shared_ptr<ByzantineFaultTolerantVoter<float>> bft_voter)
    : reconfig_mgr_(reconfig_mgr),
      redundancy_mgr_(redundancy_mgr),
      sensor_mgr_(sensor_mgr),
      bft_voter_(bft_voter) {
}

bool ReconfigurationCoordinator::coordinate_system_reconfiguration(
    ReconfigurationTrigger trigger, const std::string& reason) {
    
    // First, ensure all subsystems are in sync
    if (!synchronize_configurations()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Failed to synchronize subsystem configurations");
        return false;
    }
    
    // Request reconfiguration through the adaptive manager
    bool success = reconfig_mgr_->request_reconfiguration(trigger, reason);
    
    if (success) {
        // Update subsystems based on new configuration
        SystemConfiguration new_config = reconfig_mgr_->get_current_configuration();
        
        // Update redundancy manager for single channel mode
        // Note: Single channel configuration is managed by disabling other channels
        // through the channel failover mechanism in RedundancyManager
        
        // Update BFT voter configuration
        ByzantineFaultTolerantVoter<float>::Configuration bft_config;
        switch (new_config) {
            case SystemConfiguration::FULL_REDUNDANCY:
                bft_config.algorithm = ByzantineAlgorithm::BYZANTINE_GENERALS;
                break;
            case SystemConfiguration::DUAL_REDUNDANCY:
                bft_config.algorithm = ByzantineAlgorithm::SIMPLE_MAJORITY;
                break;
            default:
                bft_config.algorithm = ByzantineAlgorithm::SIMPLE_MAJORITY;
        }
        bft_voter_->update_configuration(bft_config);
    }
    
    return success && validate_configuration_consistency();
}

ReconfigurationCoordinator::SystemStatus 
ReconfigurationCoordinator::get_system_status() const {
    SystemStatus status;
    
    status.current_config = reconfig_mgr_->get_current_configuration();
    
    auto metrics = reconfig_mgr_->get_performance_metrics();
    status.active_channels = metrics.current_active_channels;
    status.active_sensors = metrics.current_active_sensors;
    status.overall_health = metrics.system_availability;
    status.is_stable = !reconfig_mgr_->is_reconfiguration_in_progress();
    
    // Generate status message
    switch (status.current_config) {
        case SystemConfiguration::FULL_REDUNDANCY:
            status.status_message = "System operating with full redundancy";
            break;
        case SystemConfiguration::DUAL_REDUNDANCY:
            status.status_message = "System operating with dual redundancy";
            break;
        case SystemConfiguration::SINGLE_CHANNEL:
            status.status_message = "WARNING: Single channel operation";
            break;
        case SystemConfiguration::MINIMAL_FUNCTION:
            status.status_message = "CAUTION: Minimal function mode";
            break;
        case SystemConfiguration::EMERGENCY_BACKUP:
            status.status_message = "CRITICAL: Emergency backup mode";
            break;
        default:
            status.status_message = "Unknown configuration";
    }
    
    return status;
}

bool ReconfigurationCoordinator::synchronize_configurations() {
    // Ensure all subsystems agree on the number of active channels
    auto reconfig_metrics = reconfig_mgr_->get_performance_metrics();
    uint32_t expected_channels = reconfig_metrics.current_active_channels;
    
    // Get actual active channels from redundancy manager
    uint32_t actual_channels = redundancy_mgr_->getActiveChannelCount();
    
    if (expected_channels != actual_channels) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                   "Channel count mismatch: expected " + std::to_string(expected_channels) +
                   ", actual " + std::to_string(actual_channels));
        return false;
    }
    
    return true;
}

bool ReconfigurationCoordinator::validate_configuration_consistency() {
    // Verify that all subsystems are in compatible states
    SystemConfiguration config = reconfig_mgr_->get_current_configuration();
    
    // Check redundancy manager state
    if (config == SystemConfiguration::SINGLE_CHANNEL) {
        if (redundancy_mgr_->getActiveChannelCount() > 1) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Configuration inconsistency detected");
            return false;
        }
    }
    
    // Additional validation checks would go here
    
    return true;
}

}  // namespace fault_handling
}  // namespace ap