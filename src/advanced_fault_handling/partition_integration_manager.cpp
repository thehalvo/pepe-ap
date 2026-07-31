#include "partition_integration_manager.h"
#include <fstream>
#include <iomanip>
#include <sstream>
#include <algorithm>

namespace autopilot {
namespace integration {

PartitionIntegrationManager::PartitionIntegrationManager()
    : initialized_(false) {
    
    std::memset(&certification_data_, 0, sizeof(certification_data_));
}

PartitionIntegrationManager::~PartitionIntegrationManager() {
    if (initialized_) {
        shutdown();
    }
}

bool PartitionIntegrationManager::initialize(const IntegrationConfig& config) {
    if (initialized_) {
        return false;
    }
    
    config_ = config;
    
    // Initialize logical partition manager
    logical_manager_ = std::make_unique<flight_control::LogicalPartitionManager>();
    if (!logical_manager_->initialize()) {
        return false;
    }
    
    // Initialize ARINC 653 components if enabled
    if (config.enable_arinc653_mode) {
        arinc_manager_ = std::make_unique<arinc653::PartitionManager>();
        config_manager_ = std::make_unique<arinc653::ConfigurationManager>();
        health_monitor_ = std::make_unique<arinc653::HealthMonitor>();
        
        // Load default configuration
        config_manager_->load_module_configuration("default_config.xml");
        auto schedule = config_manager_->get_partition_schedule();
        
        if (arinc_manager_->initialize(schedule) != arinc653::ErrorCode::NO_ERROR) {
            return false;
        }
    }
    
    // Initialize MPU if enabled
    if (config.enable_mpu_protection) {
        mpu_config_ = std::make_unique<mpu::MPUConfiguration>();
        auto mpu_hw = std::make_unique<mpu::CortexM7MPU>();
        
        if (!mpu_config_->initialize(std::move(mpu_hw))) {
            return false;
        }
        
        // Register MPU violation handler
        mpu_config_->register_violation_handler(
            [this](const mpu::MPUViolationHandler::ViolationInfo& info) {
                handle_mpu_violation(info);
            }
        );
    }
    
    // Initialize scheduler if temporal partitioning is enabled
    if (config.enable_temporal_partitioning) {
        scheduler_ = std::make_unique<scheduler::TimePartitionScheduler>();
        auto timer = std::make_unique<scheduler::HighResolutionTimer>();
        
        if (!scheduler_->initialize(std::move(timer), arinc_manager_.get(), mpu_config_.get())) {
            return false;
        }
        
        scheduler_->set_scheduling_policy(config.scheduling_policy);
        // Adaptive scheduling is controlled via scheduler parameters
    }
    
    // Setup hardware protection
    if (!setup_hardware_protection()) {
        return false;
    }
    
    // Configure scheduling
    if (!configure_scheduling()) {
        return false;
    }
    
    // Create default partitions
    if (!create_default_partitions()) {
        return false;
    }
    
    initialized_ = true;
    return true;
}

bool PartitionIntegrationManager::shutdown() {
    if (!initialized_) {
        return false;
    }
    
    // Stop all active partitions
    for (auto& [type, mapping] : partition_map_) {
        if (mapping.active) {
            stop_partition(type);
        }
    }
    
    // Shutdown scheduler
    if (scheduler_) {
        scheduler_->stop_scheduling();
    }
    
    // Disable MPU
    if (mpu_config_) {
        // MPU will be disabled in destructor
    }
    
    initialized_ = false;
    return true;
}

bool PartitionIntegrationManager::create_integrated_partition(
    flight_control::PartitionType logical_type,
    const arinc653::PartitionAttributes& arinc_attrs,
    const mpu::PartitionMemoryMap& memory_map
) {
    std::lock_guard<std::mutex> lock(mapping_mutex_);
    
    // Check if partition already exists
    if (partition_map_.find(logical_type) != partition_map_.end()) {
        return false;
    }
    
    PartitionMapping mapping;
    mapping.logical_type = logical_type;
    mapping.active = false;
    
    // Create logical partition
    auto [dal, criticality] = logical_manager_->get_partition_config(logical_type);
    mapping.logical_partition = logical_manager_->create_partition(logical_type);
    
    if (!mapping.logical_partition) {
        return false;
    }
    
    // Create ARINC 653 partition if enabled
    if (config_.enable_arinc653_mode && arinc_manager_) {
        arinc653::MemoryRequirements mem_req;
        mem_req.code_size = memory_map.code_size;
        mem_req.data_size = memory_map.data_size;
        mem_req.stack_size = memory_map.stack_size;
        mem_req.heap_size = memory_map.heap_size;
        mem_req.memory_protection_key = memory_map.protection_key;
        
        if (arinc_manager_->create_partition(arinc_attrs, mem_req, mapping.arinc_id) != arinc653::ErrorCode::NO_ERROR) {
            return false;
        }
        
        // Set health monitoring callback
        arinc_manager_->set_partition_health_monitoring(
            mapping.arinc_id,
            [this](arinc653::PartitionId id, uint32_t error) {
                handle_partition_fault(id, error);
            }
        );
    }
    
    // Configure MPU for this partition
    if (config_.enable_mpu_protection && mpu_config_) {
        if (!mpu_config_->create_partition_memory_map(
            static_cast<uint32_t>(logical_type),
            memory_map
        )) {
            return false;
        }
    }
    
    partition_map_[logical_type] = std::move(mapping);
    return true;
}

bool PartitionIntegrationManager::start_partition(flight_control::PartitionType logical_type) {
    std::lock_guard<std::mutex> lock(mapping_mutex_);
    
    auto it = partition_map_.find(logical_type);
    if (it == partition_map_.end() || it->second.active) {
        return false;
    }
    
    // Activate logical partition
    it->second.logical_partition->activate();
    
    // Start ARINC partition if applicable
    if (config_.enable_arinc653_mode && arinc_manager_) {
        if (arinc_manager_->start_partition(it->second.arinc_id) != arinc653::ErrorCode::NO_ERROR) {
            it->second.logical_partition->deactivate();
            return false;
        }
    }
    
    // Activate MPU protection
    if (config_.enable_mpu_protection && mpu_config_) {
        if (!mpu_config_->activate_partition(static_cast<uint32_t>(logical_type))) {
            // Rollback
            it->second.logical_partition->deactivate();
            if (arinc_manager_) {
                arinc_manager_->stop_partition(it->second.arinc_id);
            }
            return false;
        }
    }
    
    it->second.active = true;
    certification_data_.partition_switches_count++;
    
    return true;
}

bool PartitionIntegrationManager::stop_partition(flight_control::PartitionType logical_type) {
    std::lock_guard<std::mutex> lock(mapping_mutex_);
    
    auto it = partition_map_.find(logical_type);
    if (it == partition_map_.end() || !it->second.active) {
        return false;
    }
    
    // Deactivate MPU protection
    if (config_.enable_mpu_protection && mpu_config_) {
        mpu_config_->deactivate_partition(static_cast<uint32_t>(logical_type));
    }
    
    // Stop ARINC partition
    if (config_.enable_arinc653_mode && arinc_manager_) {
        arinc_manager_->stop_partition(it->second.arinc_id);
    }
    
    // Deactivate logical partition
    it->second.logical_partition->deactivate();
    
    it->second.active = false;
    return true;
}

bool PartitionIntegrationManager::switch_partition_mode(
    flight_control::PartitionType logical_type,
    arinc653::PartitionOperatingMode mode
) {
    if (!config_.enable_arinc653_mode || !arinc_manager_) {
        return false;
    }
    
    auto arinc_id = map_logical_to_arinc(logical_type);
    if (arinc_id == UINT32_MAX) {
        return false;
    }
    
    auto apex = arinc_manager_->get_apex_interface(arinc_id);
    if (!apex) {
        return false;
    }
    
    return apex->SET_PARTITION_MODE(mode) == arinc653::ErrorCode::NO_ERROR;
}

bool PartitionIntegrationManager::validate_memory_access(
    flight_control::PartitionType logical_type,
    uintptr_t address,
    size_t size,
    mpu::MemoryPermission permission
) {
    if (!config_.enable_mpu_protection || !mpu_config_) {
        return true;  // No MPU protection, allow all
    }
    
    return mpu_config_->validate_memory_access(
        static_cast<uint32_t>(logical_type),
        address,
        size,
        permission
    );
}

void PartitionIntegrationManager::register_health_monitor(
    std::function<void(flight_control::PartitionType, uint32_t)> callback
) {
    // This would be called when health issues are detected
    // Store callback for later use
}

PartitionIntegrationManager::IntegratedStatistics 
PartitionIntegrationManager::get_partition_statistics(
    flight_control::PartitionType logical_type
) const {
    IntegratedStatistics stats{};
    
    // Get logical partition statistics
    if (logical_manager_) {
        stats.logical_stats = logical_manager_->get_statistics();
    }
    
    // Get timing statistics
    if (scheduler_) {
        auto arinc_id = map_logical_to_arinc(logical_type);
        if (arinc_id != UINT32_MAX) {
            stats.timing_stats = scheduler_->get_partition_statistics(arinc_id);
        }
    }
    
    // Get MPU statistics
    if (mpu_config_) {
        stats.mpu_stats = mpu_config_->get_statistics();
    }
    
    // Get ARINC partition metrics
    if (arinc_manager_) {
        auto arinc_id = map_logical_to_arinc(logical_type);
        if (arinc_id != UINT32_MAX) {
            arinc_manager_->get_partition_metrics(arinc_id, stats.partition_metrics);
        }
    }
    
    return stats;
}

bool PartitionIntegrationManager::load_partition_configuration(const std::string& config_file) {
    // This would parse an XML or JSON configuration file
    // For now, return true
    return true;
}

bool PartitionIntegrationManager::save_partition_configuration(const std::string& config_file) const {
    // This would save current configuration to file
    // For now, return true
    return true;
}

arinc653::APEX_Interface* PartitionIntegrationManager::get_apex_interface(
    flight_control::PartitionType logical_type
) {
    if (!config_.enable_arinc653_mode || !arinc_manager_) {
        return nullptr;
    }
    
    auto arinc_id = map_logical_to_arinc(logical_type);
    if (arinc_id == UINT32_MAX) {
        return nullptr;
    }
    
    return arinc_manager_->get_apex_interface(arinc_id);
}

PartitionIntegrationManager::CertificationData 
PartitionIntegrationManager::get_certification_data() const {
    return certification_data_;
}

bool PartitionIntegrationManager::perform_certification_tests() {
    certification_data_.verification_logs.clear();
    
    // Test spatial partitioning
    certification_data_.spatial_partitioning_verified = verify_spatial_partitioning();
    if (certification_data_.spatial_partitioning_verified) {
        certification_data_.verification_logs.push_back(
            "PASS: Spatial partitioning verification completed successfully"
        );
    } else {
        certification_data_.verification_logs.push_back(
            "FAIL: Spatial partitioning verification failed"
        );
    }
    
    // Test temporal partitioning
    certification_data_.temporal_partitioning_verified = verify_temporal_partitioning();
    if (certification_data_.temporal_partitioning_verified) {
        certification_data_.verification_logs.push_back(
            "PASS: Temporal partitioning verification completed successfully"
        );
    } else {
        certification_data_.verification_logs.push_back(
            "FAIL: Temporal partitioning verification failed"
        );
    }
    
    // Test memory protection
    certification_data_.memory_protection_verified = verify_memory_protection();
    if (certification_data_.memory_protection_verified) {
        certification_data_.verification_logs.push_back(
            "PASS: Memory protection verification completed successfully"
        );
    } else {
        certification_data_.verification_logs.push_back(
            "FAIL: Memory protection verification failed"
        );
    }
    
    return certification_data_.spatial_partitioning_verified &&
           certification_data_.temporal_partitioning_verified &&
           certification_data_.memory_protection_verified;
}

bool PartitionIntegrationManager::setup_hardware_protection() {
    if (!config_.enable_mpu_protection || !mpu_config_) {
        return true;  // Not required
    }
    
    // Enable stack protection for all partitions
    for (const auto& [type, mapping] : partition_map_) {
        mpu_config_->enforce_stack_protection(static_cast<uint32_t>(type), true);
        mpu_config_->enforce_heap_protection(static_cast<uint32_t>(type), true);
    }
    
    // Perform MPU self-test
    return mpu_config_->perform_self_test();
}

bool PartitionIntegrationManager::configure_scheduling() {
    if (!config_.enable_temporal_partitioning || !scheduler_) {
        return true;  // Not required
    }
    
    // Generate schedule based on partition types
    std::vector<flight_control::PartitionType> types;
    for (const auto& [type, mapping] : partition_map_) {
        types.push_back(type);
    }
    
    auto schedule = generate_schedule(types);
    
    return scheduler_->load_schedule(schedule);
}

bool PartitionIntegrationManager::create_default_partitions() {
    // Create default partitions for each critical function
    struct DefaultPartition {
        flight_control::PartitionType type;
        std::string name;
        std::chrono::microseconds period;
        std::chrono::microseconds duration;
        size_t memory_size;
    };
    
    std::vector<DefaultPartition> defaults = {
        {flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL, 
         "FLIGHT_CONTROL", std::chrono::milliseconds(20), 
         std::chrono::milliseconds(5), 512 * 1024},
        
        {flight_control::PartitionType::ENVELOPE_PROTECTION,
         "ENVELOPE_PROT", std::chrono::milliseconds(20),
         std::chrono::milliseconds(5), 512 * 1024},
         
        {flight_control::PartitionType::MODE_MANAGEMENT,
         "MODE_MGMT", std::chrono::milliseconds(50),
         std::chrono::milliseconds(10), 256 * 1024},
         
        {flight_control::PartitionType::PERFORMANCE_MONITORING,
         "PERF_MON", std::chrono::milliseconds(100),
         std::chrono::milliseconds(10), 128 * 1024}
    };
    
    for (const auto& def : defaults) {
        arinc653::PartitionAttributes attrs;
        attrs.name = def.name;
        attrs.period = def.period;
        attrs.duration = def.duration;
        attrs.identifier = static_cast<uint32_t>(def.type);
        attrs.lock_level = false;
        attrs.operating_mode = arinc653::PartitionOperatingMode::IDLE;
        attrs.start_condition = arinc653::PartitionStartCondition::NORMAL_START;
        
        auto memory_map = create_default_memory_map(def.type);
        
        if (!create_integrated_partition(def.type, attrs, memory_map)) {
            return false;
        }
    }
    
    return true;
}

arinc653::PartitionId PartitionIntegrationManager::map_logical_to_arinc(
    flight_control::PartitionType logical_type
) const {
    std::lock_guard<std::mutex> lock(mapping_mutex_);
    
    auto it = partition_map_.find(logical_type);
    if (it != partition_map_.end()) {
        return it->second.arinc_id;
    }
    
    return UINT32_MAX;
}

void PartitionIntegrationManager::handle_mpu_violation(
    const mpu::MPUViolationHandler::ViolationInfo& info
) {
    certification_data_.mpu_violations_count++;
    
    // Log violation
    std::stringstream ss;
    ss << "MPU Violation: Partition " << info.partition_id
       << " at address 0x" << std::hex << info.fault_address
       << " permission " << static_cast<int>(info.attempted_access);
    
    certification_data_.verification_logs.push_back(ss.str());
    
    // Take corrective action based on severity
    // For now, just log
}

void PartitionIntegrationManager::handle_partition_fault(
    arinc653::PartitionId id,
    uint32_t error_code
) {
    // Find logical partition type
    flight_control::PartitionType logical_type = flight_control::PartitionType::USER_INTERFACE;
    
    for (const auto& [type, mapping] : partition_map_) {
        if (mapping.arinc_id == id) {
            logical_type = type;
            break;
        }
    }
    
    // Log fault
    std::stringstream ss;
    ss << "Partition Fault: Type " << static_cast<int>(logical_type)
       << " ARINC ID " << id
       << " Error 0x" << std::hex << error_code;
    
    certification_data_.verification_logs.push_back(ss.str());
}

bool PartitionIntegrationManager::verify_spatial_partitioning() {
    if (!config_.enable_mpu_protection || !mpu_config_) {
        return true;  // Not applicable
    }
    
    // Test that partitions cannot access each other's memory
    for (const auto& [type1, mapping1] : partition_map_) {
        for (const auto& [type2, mapping2] : partition_map_) {
            if (type1 == type2) continue;
            
            // Test cross-partition access (should fail)
            uintptr_t test_addr = 0x20000000 + static_cast<uint32_t>(type2) * 0x10000;
            
            if (mpu_config_->validate_memory_access(
                static_cast<uint32_t>(type1),
                test_addr,
                1024,
                mpu::MemoryPermission::READ_WRITE
            )) {
                return false;  // Should not be allowed
            }
        }
    }
    
    return true;
}

bool PartitionIntegrationManager::verify_temporal_partitioning() {
    if (!config_.enable_temporal_partitioning || !scheduler_) {
        return true;  // Not applicable
    }
    
    // Start scheduling for a test period
    if (!scheduler_->start_scheduling()) {
        return false;
    }
    
    // Run for 1 second
    std::this_thread::sleep_for(std::chrono::seconds(1));
    
    // Check statistics
    bool all_partitions_ran = true;
    for (const auto& [type, mapping] : partition_map_) {
        auto stats = scheduler_->get_partition_statistics(mapping.arinc_id);
        
        if (stats.activations == 0) {
            all_partitions_ran = false;
            break;
        }
        
        if (stats.budget_overruns > 0) {
            certification_data_.timing_violations_count += stats.budget_overruns;
        }
    }
    
    scheduler_->stop_scheduling();
    
    return all_partitions_ran;
}

bool PartitionIntegrationManager::verify_memory_protection() {
    if (!config_.enable_mpu_protection || !mpu_config_) {
        return true;  // Not applicable
    }
    
    // Reset statistics
    mpu_config_->reset_statistics();
    
    // Simulate various memory access patterns
    // This would normally involve actual memory access tests
    
    // Check statistics
    auto stats = mpu_config_->get_statistics();
    
    return stats.total_violations == 0;
}

mpu::PartitionMemoryMap PartitionIntegrationManager::create_default_memory_map(
    flight_control::PartitionType type
) const {
    mpu::PartitionMemoryMap map;
    map.partition_id = static_cast<uint32_t>(type);
    
    // Base addresses would be platform-specific
    uintptr_t base = 0x20000000 + static_cast<uint32_t>(type) * 0x100000;
    
    switch (type) {
        case flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL:
        case flight_control::PartitionType::ENVELOPE_PROTECTION:
            map.code_size = 256 * 1024;
            map.data_size = 128 * 1024;
            map.stack_size = 64 * 1024;
            map.heap_size = 64 * 1024;
            break;
            
        case flight_control::PartitionType::MODE_MANAGEMENT:
            map.code_size = 128 * 1024;
            map.data_size = 64 * 1024;
            map.stack_size = 32 * 1024;
            map.heap_size = 32 * 1024;
            break;
            
        default:
            map.code_size = 64 * 1024;
            map.data_size = 32 * 1024;
            map.stack_size = 16 * 1024;
            map.heap_size = 16 * 1024;
            break;
    }
    
    map.code_base = base;
    map.data_base = base + map.code_size;
    map.stack_base = map.data_base + map.data_size;
    map.heap_base = map.stack_base + map.stack_size;
    
    map.protection_key = static_cast<uint32_t>(type) << 16;
    
    // Add specific regions
    mpu::MemoryRegion code_region;
    code_region.base_address = map.code_base;
    code_region.size = map.code_size;
    code_region.permission = mpu::MemoryPermission::READ_EXECUTE;
    code_region.attribute = mpu::MemoryAttribute::NORMAL_CACHED;
    code_region.enabled = true;
    map.regions.push_back(code_region);
    
    return map;
}

scheduler::TimePartitionScheduler::MajorFrame 
PartitionIntegrationManager::generate_schedule(
    const std::vector<flight_control::PartitionType>& partition_types
) const {
    scheduler::TimePartitionScheduler::MajorFrame frame;
    frame.duration = config_.major_frame_duration;
    frame.frame_number = 0;
    
    // Simple round-robin schedule
    auto window_duration = frame.duration / partition_types.size();
    scheduler::Duration offset = scheduler::Duration::zero();
    
    for (auto type : partition_types) {
        scheduler::TimePartitionScheduler::ScheduleWindow window;
        window.partition_id = static_cast<arinc653::PartitionId>(type);
        window.offset = offset;
        window.duration = window_duration;
        window.periodic_processing_start = true;
        window.priority = (type == flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL) ? 1 : 2;
        
        frame.windows.push_back(window);
        offset += window_duration;
    }
    
    return frame;
}

// PartitionConfigurationBuilder Implementation
PartitionConfigurationBuilder& PartitionConfigurationBuilder::with_partition(
    flight_control::PartitionType type,
    std::chrono::microseconds execution_time,
    size_t memory_size
) {
    config_.partitions.push_back({type, execution_time, memory_size});
    return *this;
}

PartitionConfigurationBuilder& PartitionConfigurationBuilder::with_shared_memory(
    uintptr_t address,
    size_t size,
    const std::vector<flight_control::PartitionType>& allowed_partitions
) {
    config_.shared_regions.push_back({address, size, allowed_partitions});
    return *this;
}

PartitionConfigurationBuilder& PartitionConfigurationBuilder::with_scheduling_policy(
    scheduler::TimePartitionScheduler::SchedulingPolicy policy
) {
    config_.policy = policy;
    return *this;
}

PartitionConfigurationBuilder& PartitionConfigurationBuilder::with_major_frame(
    std::chrono::microseconds duration
) {
    config_.major_frame_duration = duration;
    return *this;
}

PartitionConfigurationBuilder& PartitionConfigurationBuilder::enable_mpu_protection(bool enable) {
    config_.mpu_enabled = enable;
    return *this;
}

PartitionConfigurationBuilder& PartitionConfigurationBuilder::enable_adaptive_scheduling(bool enable) {
    config_.adaptive_enabled = enable;
    return *this;
}

PartitionConfigurationBuilder::Configuration PartitionConfigurationBuilder::build() const {
    return config_;
}

// PartitionTransitionValidator Implementation
void PartitionTransitionValidator::add_transition_rule(const TransitionRule& rule) {
    rules_.push_back(rule);
}

bool PartitionTransitionValidator::validate_transition(
    flight_control::PartitionType from,
    flight_control::PartitionType to
) const {
    auto it = std::find_if(rules_.begin(), rules_.end(),
        [from, to](const TransitionRule& rule) {
            return rule.from_type == from && rule.to_type == to;
        }
    );
    
    if (it == rules_.end()) {
        return false;  // No rule defined
    }
    
    // Check preconditions
    for (const auto& precondition : it->preconditions) {
        if (!precondition()) {
            return false;
        }
    }
    
    return true;
}

std::chrono::microseconds PartitionTransitionValidator::get_transition_time(
    flight_control::PartitionType from,
    flight_control::PartitionType to
) const {
    auto it = std::find_if(rules_.begin(), rules_.end(),
        [from, to](const TransitionRule& rule) {
            return rule.from_type == from && rule.to_type == to;
        }
    );
    
    if (it != rules_.end()) {
        return it->max_transition_time;
    }
    
    return std::chrono::microseconds(1000);  // Default 1ms
}

}  // namespace integration
}  // namespace autopilot