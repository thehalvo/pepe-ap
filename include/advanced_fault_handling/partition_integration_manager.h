#ifndef PARTITION_INTEGRATION_MANAGER_H
#define PARTITION_INTEGRATION_MANAGER_H

#include "arinc653_partition_manager.h"
#include "mpu_configuration.h"
#include "time_partition_scheduler.h"
#include "../autopilot_flight_director_mode_manager/logical_partition_manager.h"
#include <memory>
#include <map>
#include <mutex>

namespace autopilot {
namespace integration {

class PartitionIntegrationManager {
public:
    PartitionIntegrationManager();
    ~PartitionIntegrationManager();
    
    struct IntegrationConfig {
        bool enable_spatial_partitioning;
        bool enable_temporal_partitioning;
        bool enable_arinc653_mode;
        bool enable_mpu_protection;
        bool enable_adaptive_scheduling;
        scheduler::TimePartitionScheduler::SchedulingPolicy scheduling_policy;
        std::chrono::microseconds timer_resolution;
        std::chrono::microseconds major_frame_duration;
    };
    
    bool initialize(const IntegrationConfig& config);
    bool shutdown();
    
    // Bridge between logical and ARINC 653 partitions
    bool create_integrated_partition(
        ::flight_control::PartitionType logical_type,
        const arinc653::PartitionAttributes& arinc_attrs,
        const mpu::PartitionMemoryMap& memory_map
    );
    
    bool start_partition(::flight_control::PartitionType logical_type);
    bool stop_partition(::flight_control::PartitionType logical_type);
    
    // Runtime operations
    bool switch_partition_mode(
        ::flight_control::PartitionType logical_type,
        arinc653::PartitionOperatingMode mode
    );
    
    bool validate_memory_access(
        ::flight_control::PartitionType logical_type,
        uintptr_t address,
        size_t size,
        mpu::MemoryPermission permission
    );
    
    // Health monitoring integration
    void register_health_monitor(
        std::function<void(::flight_control::PartitionType, uint32_t)> callback
    );
    
    // Statistics and monitoring
    struct IntegratedStatistics {
        ::flight_control::Statistics logical_stats;
        scheduler::TimePartitionScheduler::PartitionStatistics timing_stats;
        mpu::MPUConfiguration::MPUStatistics mpu_stats;
        arinc653::PartitionMetrics partition_metrics;
    };
    
    IntegratedStatistics get_partition_statistics(
        ::flight_control::PartitionType logical_type
    ) const;
    
    // Configuration management
    bool load_partition_configuration(const std::string& config_file);
    bool save_partition_configuration(const std::string& config_file) const;
    
    // APEX interface access
    arinc653::APEX_Interface* get_apex_interface(
        ::flight_control::PartitionType logical_type
    );
    
    // Certification support
    struct CertificationData {
        bool spatial_partitioning_verified;
        bool temporal_partitioning_verified;
        bool memory_protection_verified;
        uint32_t partition_switches_count;
        uint32_t mpu_violations_count;
        uint32_t timing_violations_count;
        std::vector<std::string> verification_logs;
    };
    
    CertificationData get_certification_data() const;
    bool perform_certification_tests();
    
private:
    struct PartitionMapping {
        ::flight_control::PartitionType logical_type;
        arinc653::PartitionId arinc_id;
        std::unique_ptr<::flight_control::LogicalPartition> logical_partition;
        bool active;
    };
    
    IntegrationConfig config_;
    bool initialized_;
    
    std::unique_ptr<::flight_control::LogicalPartitionManager> logical_manager_;
    std::unique_ptr<arinc653::PartitionManager> arinc_manager_;
    std::unique_ptr<mpu::MPUConfiguration> mpu_config_;
    std::unique_ptr<scheduler::TimePartitionScheduler> scheduler_;
    std::unique_ptr<arinc653::HealthMonitor> health_monitor_;
    std::unique_ptr<arinc653::ConfigurationManager> config_manager_;
    
    std::map<::flight_control::PartitionType, PartitionMapping> partition_map_;
    mutable std::mutex mapping_mutex_;
    
    CertificationData certification_data_;
    
    // Internal methods
    bool setup_hardware_protection();
    bool configure_scheduling();
    bool create_default_partitions();
    
    arinc653::PartitionId map_logical_to_arinc(
        ::flight_control::PartitionType logical_type
    ) const;
    
    void handle_mpu_violation(const mpu::MPUViolationHandler::ViolationInfo& info);
    void handle_partition_fault(arinc653::PartitionId id, uint32_t error_code);
    
    bool verify_spatial_partitioning();
    bool verify_temporal_partitioning();
    bool verify_memory_protection();
    
    // Default memory layouts for each partition type
    mpu::PartitionMemoryMap create_default_memory_map(
        ::flight_control::PartitionType type
    ) const;
    
    // Schedule generation
    scheduler::TimePartitionScheduler::MajorFrame generate_schedule(
        const std::vector<::flight_control::PartitionType>& partition_types
    ) const;
};

class PartitionConfigurationBuilder {
public:
    PartitionConfigurationBuilder& with_partition(
        ::flight_control::PartitionType type,
        std::chrono::microseconds execution_time,
        size_t memory_size
    );
    
    PartitionConfigurationBuilder& with_shared_memory(
        uintptr_t address,
        size_t size,
        const std::vector<::flight_control::PartitionType>& allowed_partitions
    );
    
    PartitionConfigurationBuilder& with_scheduling_policy(
        scheduler::TimePartitionScheduler::SchedulingPolicy policy
    );
    
    PartitionConfigurationBuilder& with_major_frame(
        std::chrono::microseconds duration
    );
    
    PartitionConfigurationBuilder& enable_mpu_protection(bool enable);
    PartitionConfigurationBuilder& enable_adaptive_scheduling(bool enable);
    
    struct Configuration {
        std::vector<std::tuple<
            ::flight_control::PartitionType,
            std::chrono::microseconds,
            size_t
        >> partitions;
        
        std::vector<std::tuple<
            uintptr_t,
            size_t,
            std::vector<::flight_control::PartitionType>
        >> shared_regions;
        
        scheduler::TimePartitionScheduler::SchedulingPolicy policy;
        std::chrono::microseconds major_frame_duration;
        bool mpu_enabled;
        bool adaptive_enabled;
    };
    
    Configuration build() const;
    
private:
    Configuration config_;
};

class PartitionTransitionValidator {
public:
    struct TransitionRule {
        ::flight_control::PartitionType from_type;
        ::flight_control::PartitionType to_type;
        std::chrono::microseconds max_transition_time;
        bool requires_synchronization;
        std::vector<std::function<bool()>> preconditions;
    };
    
    void add_transition_rule(const TransitionRule& rule);
    
    bool validate_transition(
        ::flight_control::PartitionType from,
        ::flight_control::PartitionType to
    ) const;
    
    std::chrono::microseconds get_transition_time(
        ::flight_control::PartitionType from,
        ::flight_control::PartitionType to
    ) const;
    
private:
    std::vector<TransitionRule> rules_;
};

}  // namespace integration
}  // namespace autopilot

#endif  // PARTITION_INTEGRATION_MANAGER_H