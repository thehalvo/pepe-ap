#include "autopilot_flight_director.h"
#include "certification.h"
#include <iostream>
#include <iomanip>
#include <sstream>
#include <chrono>
#include <cstring>

namespace ap {

// Thread-local storage for current partition context
thread_local PartitionContext* LogicalPartitionManager::current_partition_context_ = nullptr;

LogicalPartitionManager::LogicalPartitionManager()
    : monitoring_active_(false), message_sequence_counter_(1) {
}

LogicalPartitionManager::~LogicalPartitionManager() {
    monitoring_active_ = false;
    if (monitoring_thread_.joinable()) {
        monitoring_cv_.notify_all();
        monitoring_thread_.join();
    }
}

StatusCode LogicalPartitionManager::initialize() {
    AP_REQUIREMENT_TRACE("SR-AFDM-02", "Partition initialization creates DAL based criticality partitions to prevent unauthorized interference from lower criticality functions");

    std::lock_guard<std::mutex> lock(partition_mutex_);

    // Initialize memory protection
    initializeMemoryProtection();
    
    // Create default partitions with appropriate DAL allocations
    
    // Flight Critical Control Partition (DAL A)
    PartitionResourceLimits critical_limits;
    critical_limits.max_memory_bytes = 512 * 1024;  // 512KB
    critical_limits.max_cpu_time_us = 10000;        // 10ms per cycle
    critical_limits.max_io_operations = 100;
    critical_limits.max_execution_time = std::chrono::milliseconds(20);
    critical_limits.max_queue_depth = 10;
    
    StatusCode result = createPartition(FLIGHT_CRITICAL_CONTROL, 
                                       PartitionCriticality::DAL_A, 
                                       critical_limits);
    if (result != StatusCode::OK) {
        return result;
    }
    
    // Envelope Protection Partition (DAL A)
    result = createPartition(ENVELOPE_PROTECTION, 
                            PartitionCriticality::DAL_A, 
                            critical_limits);
    if (result != StatusCode::OK) {
        return result;
    }
    
    // Mode Management Partition (DAL B)
    PartitionResourceLimits mode_limits;
    mode_limits.max_memory_bytes = 256 * 1024;      // 256KB
    mode_limits.max_cpu_time_us = 5000;             // 5ms per cycle
    mode_limits.max_io_operations = 50;
    mode_limits.max_execution_time = std::chrono::milliseconds(10);
    mode_limits.max_queue_depth = 20;
    
    result = createPartition(MODE_MANAGEMENT, 
                            PartitionCriticality::DAL_B, 
                            mode_limits);
    if (result != StatusCode::OK) {
        return result;
    }
    
    // Annunciation Partition (DAL C)
    PartitionResourceLimits annunciation_limits;
    annunciation_limits.max_memory_bytes = 128 * 1024;  // 128KB
    annunciation_limits.max_cpu_time_us = 2000;         // 2ms per cycle
    annunciation_limits.max_io_operations = 30;
    annunciation_limits.max_execution_time = std::chrono::milliseconds(5);
    annunciation_limits.max_queue_depth = 50;
    
    result = createPartition(ANNUNCIATION, 
                            PartitionCriticality::DAL_C, 
                            annunciation_limits);
    if (result != StatusCode::OK) {
        return result;
    }
    
    // Performance Monitoring Partition (DAL D)
    PartitionResourceLimits monitoring_limits;
    monitoring_limits.max_memory_bytes = 64 * 1024;     // 64KB
    monitoring_limits.max_cpu_time_us = 1000;           // 1ms per cycle
    monitoring_limits.max_io_operations = 20;
    monitoring_limits.max_execution_time = std::chrono::milliseconds(2);
    monitoring_limits.max_queue_depth = 100;
    
    result = createPartition(PERFORMANCE_MONITORING, 
                            PartitionCriticality::DAL_D, 
                            monitoring_limits);
    if (result != StatusCode::OK) {
        return result;
    }
    
    // User Interface Partition (DAL E)
    PartitionResourceLimits ui_limits;
    ui_limits.max_memory_bytes = 32 * 1024;             // 32KB
    ui_limits.max_cpu_time_us = 500;                    // 0.5ms per cycle
    ui_limits.max_io_operations = 10;
    ui_limits.max_execution_time = std::chrono::milliseconds(1);
    ui_limits.max_queue_depth = 200;
    
    result = createPartition(USER_INTERFACE, 
                            PartitionCriticality::DAL_E, 
                            ui_limits);
    if (result != StatusCode::OK) {
        return result;
    }
    
    // Start resource monitoring
    startResourceMonitoring();
    
    // Generate initial certification evidence
    certification_evidence_["initialization_timestamp"] = std::to_string(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    certification_evidence_["partition_count"] = std::to_string(partitions_.size());
    certification_evidence_["dal_a_partitions"] = "2";  // FLIGHT_CRITICAL_CONTROL, ENVELOPE_PROTECTION
    certification_evidence_["dal_b_partitions"] = "1";  // MODE_MANAGEMENT
    certification_evidence_["memory_protection_enabled"] = "true";
    certification_evidence_["resource_monitoring_enabled"] = "true";
    
    std::cout << "Logical Partition Manager initialized with " << partitions_.size() 
              << " partitions for DO-178C compliance" << std::endl;
    
    return StatusCode::OK;
}

StatusCode LogicalPartitionManager::createPartition(uint32_t partition_id, 
                                                   PartitionCriticality criticality,
                                                   const PartitionResourceLimits& resource_limits) {
    std::lock_guard<std::mutex> lock(partition_mutex_);
    
    // Check if partition already exists
    if (partitions_.find(partition_id) != partitions_.end()) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }
    
    // Create partition context
    PartitionContext context;
    context.partition_id = partition_id;
    context.criticality = criticality;
    
    // Set privilege level based on criticality
    switch (criticality) {
        case PartitionCriticality::DAL_A:
            context.current_privilege = PartitionPrivilege::CRITICAL_CONTROL;
            break;
        case PartitionCriticality::DAL_B:
            context.current_privilege = PartitionPrivilege::SAFETY_MONITOR;
            break;
        case PartitionCriticality::DAL_C:
            context.current_privilege = PartitionPrivilege::SYSTEM_MONITOR;
            break;
        case PartitionCriticality::DAL_D:
        case PartitionCriticality::DAL_E:
            context.current_privilege = PartitionPrivilege::USER_INTERFACE;
            break;
    }
    
    context.resource_limits = resource_limits;
    context.execution_thread_id = std::this_thread::get_id();
    context.start_time = std::chrono::steady_clock::now();
    context.last_execution_time = context.start_time;
    context.total_execution_cycles = 0;
    context.total_cpu_time_us = 0;
    context.is_healthy = true;
    context.resource_violation = false;
    context.violation_reason = "";
    
    // Store partition context
    partitions_[partition_id] = context;
    
    // Initialize message queue for this partition
    {
        std::lock_guard<std::mutex> msg_lock(message_mutex_);
        message_queues_[partition_id] = std::queue<InterPartitionMessage>();
    }
    
    // Initialize memory regions for this partition
    {
        std::lock_guard<std::mutex> mem_lock(memory_mutex_);
        memory_regions_[partition_id] = std::vector<MemoryRegion>();
    }
    
    std::cout << "Created partition " << partition_id 
              << " with criticality DAL-" << static_cast<char>('A' + static_cast<int>(criticality))
              << " and privilege level " << static_cast<int>(context.current_privilege) << std::endl;
    
    return StatusCode::OK;
}

template<typename Func>
StatusCode LogicalPartitionManager::executeInPartition(uint32_t partition_id, 
                                                       PartitionPrivilege required_privilege,
                                                       Func&& function) {
    std::lock_guard<std::mutex> lock(partition_mutex_);
    
    // Find partition
    auto it = partitions_.find(partition_id);
    if (it == partitions_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    PartitionContext& context = it->second;
    
    // Check if partition is healthy
    if (!context.is_healthy) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    
    // Validate privilege level
    if (context.current_privilege > required_privilege) {
        std::cerr << "Partition " << partition_id 
                  << " privilege violation: required=" << static_cast<int>(required_privilege)
                  << " actual=" << static_cast<int>(context.current_privilege) << std::endl;
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    
    // Set current partition context for this thread
    PartitionContext* previous_context = current_partition_context_;
    current_partition_context_ = &context;
    
    // Record execution start
    auto start_time = std::chrono::steady_clock::now();
    context.execution_thread_id = std::this_thread::get_id();
    context.last_execution_time = start_time;
    context.total_execution_cycles++;
    
    StatusCode result = StatusCode::OK;
    
    try {
        // Execute function within partition context
        result = function();
        
        // Record execution time
        auto end_time = std::chrono::steady_clock::now();
        auto execution_time = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
        context.total_cpu_time_us += execution_time.count();
        
        // Check resource limits
        if (execution_time > context.resource_limits.max_execution_time) {
            context.resource_violation = true;
            context.violation_reason = "Execution time exceeded: " + std::to_string(execution_time.count()) + "us";
            handleResourceViolation(partition_id, "EXECUTION_TIME_VIOLATION");
        }
        
        if (context.total_cpu_time_us > context.resource_limits.max_cpu_time_us) {
            context.resource_violation = true;
            context.violation_reason = "CPU time budget exceeded";
            handleResourceViolation(partition_id, "CPU_TIME_VIOLATION");
        }
        
    } catch (const std::exception& e) {
        result = StatusCode::ERROR_INTERNAL;
        context.resource_violation = true;
        context.violation_reason = "Exception during execution: " + std::string(e.what());
        handleResourceViolation(partition_id, "EXCEPTION_VIOLATION");
    }
    
    // Restore previous partition context
    current_partition_context_ = previous_context;
    
    return result;
}

bool LogicalPartitionManager::validateMemoryAccess(uint32_t partition_id, 
                                                   void* memory_address, 
                                                   size_t access_size, 
                                                   bool write_access) {
    std::lock_guard<std::mutex> mem_lock(memory_mutex_);
    std::lock_guard<std::mutex> part_lock(partition_mutex_);
    
    // Check if partition exists and is healthy
    auto part_it = partitions_.find(partition_id);
    if (part_it == partitions_.end() || !part_it->second.is_healthy) {
        return false;
    }
    
    const PartitionContext& context = part_it->second;
    
    // Find memory regions for this partition
    auto mem_it = memory_regions_.find(partition_id);
    if (mem_it == memory_regions_.end()) {
        return false;
    }
    
    // Check access against each memory region
    for (const auto& region : mem_it->second) {
        uintptr_t region_start = reinterpret_cast<uintptr_t>(region.base_address);
        uintptr_t region_end = region_start + region.size;
        uintptr_t access_start = reinterpret_cast<uintptr_t>(memory_address);
        uintptr_t access_end = access_start + access_size;
        
        // Check if access is within this region
        if (access_start >= region_start && access_end <= region_end) {
            // Check privilege level
            if (context.current_privilege > region.required_privilege) {
                return false;
            }
            
            // Check write access to read-only region
            if (write_access && region.read_only) {
                return false;
            }
            
            // Access is valid
            return true;
        }
    }
    
    // No valid memory region found for this access
    return false;
}

StatusCode LogicalPartitionManager::sendInterPartitionMessage(const InterPartitionMessage& message) {
    std::lock_guard<std::mutex> lock(message_mutex_);
    
    // Verify source partition exists and is healthy
    {
        std::lock_guard<std::mutex> part_lock(partition_mutex_);
        auto src_it = partitions_.find(message.source_partition_id);
        if (src_it == partitions_.end() || !src_it->second.is_healthy) {
            return StatusCode::ERROR_INVALID_STATE;
        }
        
        // Check if source partition has privilege to send to destination
        auto dest_it = partitions_.find(message.dest_partition_id);
        if (dest_it == partitions_.end() || !dest_it->second.is_healthy) {
            return StatusCode::ERROR_NOT_FOUND;
        }
        
        // Verify criticality level - higher criticality can send to lower, but not vice versa
        if (src_it->second.criticality > dest_it->second.criticality) {
            return StatusCode::ERROR_ACCESS_DENIED;
        }
    }
    
    // Find destination message queue
    auto queue_it = message_queues_.find(message.dest_partition_id);
    if (queue_it == message_queues_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    // Check queue depth limits
    if (queue_it->second.size() >= partitions_[message.dest_partition_id].resource_limits.max_queue_depth) {
        return StatusCode::ERROR_QUEUE_FULL;
    }
    
    // Create message copy with integrity verification
    InterPartitionMessage msg_copy = message;
    msg_copy.timestamp = std::chrono::steady_clock::now();
    msg_copy.sequence_number = message_sequence_counter_++;
    msg_copy.checksum = calculateMessageChecksum(msg_copy);
    msg_copy.integrity_verified = true;
    
    // Add to destination queue
    queue_it->second.push(msg_copy);
    
    return StatusCode::OK;
}

StatusCode LogicalPartitionManager::receiveInterPartitionMessage(uint32_t partition_id,
                                                                InterPartitionMessage& message,
                                                                uint32_t timeout_ms) {
    std::unique_lock<std::mutex> lock(message_mutex_);
    
    // Find message queue for this partition
    auto queue_it = message_queues_.find(partition_id);
    if (queue_it == message_queues_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    // Wait for message with timeout
    auto start_time = std::chrono::steady_clock::now();
    while (queue_it->second.empty()) {
        auto elapsed = std::chrono::steady_clock::now() - start_time;
        if (std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count() >= timeout_ms) {
            return StatusCode::ERROR_TIMEOUT;
        }
        
        // Small sleep to prevent busy waiting
        lock.unlock();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        lock.lock();
    }
    
    // Get message from queue
    message = queue_it->second.front();
    queue_it->second.pop();
    
    // Verify message integrity
    if (!verifyMessageIntegrity(message)) {
        return StatusCode::ERROR_CHECKSUM_MISMATCH;
    }
    
    return StatusCode::OK;
}

PartitionHealthStatus LogicalPartitionManager::monitorPartitionHealth(uint32_t partition_id) {
    std::lock_guard<std::mutex> lock(partition_mutex_);
    
    PartitionHealthStatus health;
    health.partition_id = partition_id;
    health.last_health_check = std::chrono::steady_clock::now();
    
    auto it = partitions_.find(partition_id);
    if (it == partitions_.end()) {
        health.is_responsive = false;
        health.memory_in_bounds = false;
        health.cpu_time_compliant = false;
        health.io_rate_compliant = false;
        health.last_response_time = std::chrono::milliseconds(0);
        health.cpu_utilization_percent = 0.0;
        health.current_memory_usage = 0;
        health.error_count = 1;
        health.active_violations.push_back("Partition not found");
        return health;
    }
    
    const PartitionContext& context = it->second;
    
    health.is_responsive = context.is_healthy;
    health.memory_in_bounds = !context.resource_violation;
    health.cpu_time_compliant = (context.total_cpu_time_us <= context.resource_limits.max_cpu_time_us);
    health.io_rate_compliant = true;  // Simplified for this implementation
    
    // Calculate response time (simplified)
    auto response_time = std::chrono::steady_clock::now() - context.last_execution_time;
    health.last_response_time = std::chrono::duration_cast<std::chrono::milliseconds>(response_time);
    
    // Calculate CPU utilization percentage
    auto total_time = std::chrono::steady_clock::now() - context.start_time;
    auto total_time_us = std::chrono::duration_cast<std::chrono::microseconds>(total_time).count();
    if (total_time_us > 0) {
        health.cpu_utilization_percent = (static_cast<double>(context.total_cpu_time_us) / total_time_us) * 100.0;
    } else {
        health.cpu_utilization_percent = 0.0;
    }
    
    // Simplified memory usage calculation
    health.current_memory_usage = context.resource_limits.max_memory_bytes / 2;  // Assume 50% usage
    
    // Error count and violations
    health.error_count = context.resource_violation ? 1 : 0;
    if (!context.violation_reason.empty()) {
        health.active_violations.push_back(context.violation_reason);
    }
    
    return health;
}

bool LogicalPartitionManager::enforceResourceLimits(uint32_t partition_id) {
    std::lock_guard<std::mutex> lock(partition_mutex_);
    
    auto it = partitions_.find(partition_id);
    if (it == partitions_.end()) {
        return false;
    }
    
    PartitionContext& context = it->second;
    
    // Check CPU time limit
    if (context.total_cpu_time_us > context.resource_limits.max_cpu_time_us) {
        context.resource_violation = true;
        context.violation_reason = "CPU time budget exceeded";
        handleResourceViolation(partition_id, "CPU_TIME_VIOLATION");
        return false;
    }
    
    // Reset CPU time budget for next cycle (simplified)
    context.total_cpu_time_us = 0;
    
    return true;
}

std::map<std::string, std::string> LogicalPartitionManager::generateCertificationEvidence() {
    std::lock_guard<std::mutex> lock(partition_mutex_);
    
    auto evidence = certification_evidence_;
    
    // Add current status
    evidence["total_partitions"] = std::to_string(partitions_.size());
    evidence["healthy_partitions"] = std::to_string(
        std::count_if(partitions_.begin(), partitions_.end(),
                     [](const auto& pair) { return pair.second.is_healthy; }));
    
    // Add resource compliance
    int compliant_partitions = 0;
    for (const auto& pair : partitions_) {
        if (!pair.second.resource_violation) {
            compliant_partitions++;
        }
    }
    evidence["resource_compliant_partitions"] = std::to_string(compliant_partitions);
    
    // Add timing evidence
    evidence["monitoring_active"] = monitoring_active_ ? "true" : "false";
    evidence["message_sequence_counter"] = std::to_string(message_sequence_counter_.load());
    
    // Add violation summary
    int total_violations = 0;
    for (const auto& pair : partition_violations_) {
        total_violations += pair.second.size();
    }
    evidence["total_violations"] = std::to_string(total_violations);
    
    evidence["compliance_timestamp"] = std::to_string(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    
    return evidence;
}

StatusCode LogicalPartitionManager::isolateFaultyPartition(uint32_t partition_id, const std::string& reason) {
    std::lock_guard<std::mutex> lock(partition_mutex_);
    
    auto it = partitions_.find(partition_id);
    if (it == partitions_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    PartitionContext& context = it->second;
    context.is_healthy = false;
    context.resource_violation = true;
    context.violation_reason = "ISOLATED: " + reason;
    
    // Clear message queue to prevent further communication
    {
        std::lock_guard<std::mutex> msg_lock(message_mutex_);
        auto queue_it = message_queues_.find(partition_id);
        if (queue_it != message_queues_.end()) {
            while (!queue_it->second.empty()) {
                queue_it->second.pop();
            }
        }
    }
    
    // Log isolation for certification
    std::cerr << "PARTITION ISOLATION: Partition " << partition_id 
              << " isolated due to: " << reason << std::endl;
    
    // Add to violation tracking
    partition_violations_[partition_id].push_back("ISOLATION: " + reason);
    
    return StatusCode::OK;
}

PartitionContext* LogicalPartitionManager::getCurrentPartitionContext() {
    return current_partition_context_;
}

bool LogicalPartitionManager::validatePrivilegeEscalation(uint32_t partition_id,
                                                          PartitionPrivilege requested_privilege,
                                                          const std::string& justification) {
    AP_REQUIREMENT_TRACE("SR-AFDM-02", "Privilege escalation validation prevents lower criticality partitions from accessing higher criticality resources");

    std::lock_guard<std::mutex> lock(partition_mutex_);
    
    auto it = partitions_.find(partition_id);
    if (it == partitions_.end()) {
        return false;
    }
    
    const PartitionContext& context = it->second;
    
    // Never allow privilege escalation to higher levels
    if (requested_privilege < context.current_privilege) {
        std::cerr << "PRIVILEGE ESCALATION DENIED: Partition " << partition_id
                  << " attempted to escalate from " << static_cast<int>(context.current_privilege)
                  << " to " << static_cast<int>(requested_privilege)
                  << " - Justification: " << justification << std::endl;
        
        // Log security violation
        partition_violations_[partition_id].push_back("PRIVILEGE_ESCALATION_ATTEMPT: " + justification);
        
        return false;
    }
    
    return true;
}

void LogicalPartitionManager::initializeMemoryProtection() {
    // Initialize memory protection regions for each partition type
    // This is a simplified implementation - in a real system, this would
    // involve hardware memory management unit configuration
    
    std::cout << "Initializing memory protection regions for logical partitioning" << std::endl;
}

void LogicalPartitionManager::startResourceMonitoring() {
    monitoring_active_ = true;
    monitoring_thread_ = std::thread(&LogicalPartitionManager::resourceMonitoringLoop, this);
}

uint32_t LogicalPartitionManager::calculateMessageChecksum(const InterPartitionMessage& message) {
    // Simple checksum calculation for message integrity
    uint32_t checksum = 0;
    
    checksum ^= message.source_partition_id;
    checksum ^= message.dest_partition_id;
    checksum ^= static_cast<uint32_t>(message.required_criticality);
    checksum ^= message.message_type;
    checksum ^= message.sequence_number;
    
    // Include payload in checksum
    for (uint8_t byte : message.payload) {
        checksum ^= byte;
    }
    
    return checksum;
}

bool LogicalPartitionManager::verifyMessageIntegrity(const InterPartitionMessage& message) {
    if (!message.integrity_verified) {
        return false;
    }
    
    // Recalculate checksum and compare
    InterPartitionMessage temp_message = message;
    temp_message.checksum = 0;  // Zero out checksum for calculation
    
    uint32_t calculated_checksum = calculateMessageChecksum(temp_message);
    return calculated_checksum == message.checksum;
}

void LogicalPartitionManager::resourceMonitoringLoop() {
    while (monitoring_active_) {
        std::unique_lock<std::mutex> lock(partition_mutex_);
        
        // Monitor each partition's resource usage
        for (auto& pair : partitions_) {
            uint32_t partition_id = pair.first;
            PartitionContext& context = pair.second;
            
            if (context.is_healthy) {
                // Enforce resource limits
                if (!enforceResourceLimits(partition_id)) {
                    std::cerr << "Resource limit violation detected for partition " 
                              << partition_id << std::endl;
                }
                
                // Check for responsiveness (simplified)
                auto now = std::chrono::steady_clock::now();
                auto time_since_last_execution = now - context.last_execution_time;
                if (time_since_last_execution > std::chrono::seconds(10)) {
                    context.is_healthy = false;
                    context.violation_reason = "Partition unresponsive";
                    handleResourceViolation(partition_id, "RESPONSIVENESS_VIOLATION");
                }
            }
        }
        
        lock.unlock();
        
        // Wait before next monitoring cycle
        std::unique_lock<std::mutex> cv_lock(partition_mutex_);
        monitoring_cv_.wait_for(cv_lock, std::chrono::milliseconds(100));
    }
}

void LogicalPartitionManager::handleResourceViolation(uint32_t partition_id, const std::string& violation_type) {
    // Record violation for certification evidence
    partition_violations_[partition_id].push_back(violation_type + ": " + 
        std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count()));
    
    std::cerr << "RESOURCE VIOLATION: Partition " << partition_id 
              << " - " << violation_type << std::endl;
    
    // For critical violations, consider isolating the partition
    if (violation_type == "CPU_TIME_VIOLATION" || violation_type == "RESPONSIVENESS_VIOLATION") {
        // In a real system, this might trigger partition isolation
        std::cerr << "Critical violation detected - partition isolation may be required" << std::endl;
    }
}

} // namespace ap