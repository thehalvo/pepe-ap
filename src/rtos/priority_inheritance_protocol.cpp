#include "deterministic_scheduler.h"
#include "logger.h"
#include "error_management.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <mutex>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <string>

namespace ap {

PriorityInheritanceProtocol::PriorityInheritanceProtocol(RTOSSystemInterface* rtos_interface)
    : rtos_(rtos_interface) {
    AP_LOG_INFO(Subsystem::RTOS, "Priority Inheritance Protocol created");
}

bool PriorityInheritanceProtocol::createMutex(const std::string& name) {
    if (!rtos_) {
        AP_LOG_ERROR(Subsystem::RTOS, "Cannot create mutex - RTOS not initialized");
        return false;
    }
    
    auto* mutex_interface = rtos_->getMutexInterface();
    if (!mutex_interface) {
        AP_LOG_ERROR(Subsystem::RTOS, "Mutex interface not available");
        return false;
    }
    
    // Create the mutex in the RTOS
    bool mutex_created = mutex_interface->createMutex(name);
    
    if (!mutex_created) {
        AP_LOG_ERROR(Subsystem::RTOS, "Failed to create mutex: " + name);
        return false;
    }
    
    // Initialize mutex ceiling to lowest priority
    mutex_ceilings_[name] = RTOSPriority::IDLE;
    
    AP_LOG_INFO(Subsystem::RTOS, "Created mutex with priority inheritance: " + name);
    
    return true;
}

bool PriorityInheritanceProtocol::takeMutex(const std::string& name, uint32_t timeout_ms) {
    if (!rtos_) {
        AP_LOG_ERROR(Subsystem::RTOS, "Cannot take mutex - RTOS not initialized");
        return false;
    }
    
    auto* mutex_interface = rtos_->getMutexInterface();
    if (!mutex_interface) {
        AP_LOG_ERROR(Subsystem::RTOS, "Mutex interface not available");
        return false;
    }
    
    auto* task_interface = rtos_->getTaskInterface();
    if (!task_interface) {
        AP_LOG_ERROR(Subsystem::RTOS, "Task interface not available");
        return false;
    }
    
    // Get current task name
    std::string current_task_name;
    
    // In a real implementation, we would get the current task name from the RTOS
    // For now, we'll use a placeholder
    current_task_name = "current_task";
    
    // Take the mutex
    bool mutex_taken = mutex_interface->takeMutex(name, timeout_ms);
    
    if (!mutex_taken) {
        AP_LOG_WARNING(Subsystem::RTOS, "Failed to take mutex: " + name);
        return false;
    }
    
    // Apply priority inheritance if necessary
    {
        std::lock_guard<std::mutex> lock(mutex_);
        
        if (mutex_owners_.find(name) != mutex_owners_.end()) {
            // Mutex already owned - this should not happen with a correctly implemented RTOS
            AP_LOG_ERROR(Subsystem::RTOS, "Mutex inconsistency detected: " + name + 
                         " was already owned by " + mutex_owners_[name] + 
                         " but was taken by " + current_task_name);
            return false;
        }
        
        // Record mutex owner
        mutex_owners_[name] = current_task_name;
        
        // Update mutex ceiling if necessary
        RTOSPriority task_priority = RTOSPriority::IDLE;
        
        // In a real implementation, we would get the task priority from the RTOS
        // For now, we'll assume the task priority is higher than the mutex ceiling
        task_priority = RTOSPriority::CONTROL_LAWS;
        
        if (static_cast<uint8_t>(task_priority) > static_cast<uint8_t>(mutex_ceilings_[name])) {
            mutex_ceilings_[name] = task_priority;
            
            AP_LOG_DEBUG(Subsystem::RTOS, "Updated mutex ceiling for " + name + 
                         " to priority " + std::to_string(static_cast<uint8_t>(task_priority)));
        }
    }
    
    AP_LOG_TRACE(Subsystem::RTOS, "Mutex taken with priority inheritance: " + name + 
                 " by task " + current_task_name);
    
    return true;
}

bool PriorityInheritanceProtocol::giveMutex(const std::string& name) {
    if (!rtos_) {
        AP_LOG_ERROR(Subsystem::RTOS, "Cannot give mutex - RTOS not initialized");
        return false;
    }
    
    auto* mutex_interface = rtos_->getMutexInterface();
    if (!mutex_interface) {
        AP_LOG_ERROR(Subsystem::RTOS, "Mutex interface not available");
        return false;
    }
    
    auto* task_interface = rtos_->getTaskInterface();
    if (!task_interface) {
        AP_LOG_ERROR(Subsystem::RTOS, "Task interface not available");
        return false;
    }
    
    // Get current task name
    std::string current_task_name;
    
    // In a real implementation, we would get the current task name from the RTOS
    // For now, we'll use a placeholder
    current_task_name = "current_task";
    
    // Check if the current task is the owner
    {
        std::lock_guard<std::mutex> lock(mutex_);
        
        if (mutex_owners_.find(name) == mutex_owners_.end()) {
            AP_LOG_WARNING(Subsystem::RTOS, "Mutex not owned: " + name);
            return false;
        }
        
        if (mutex_owners_[name] != current_task_name) {
            AP_LOG_ERROR(Subsystem::RTOS, "Mutex ownership violation: " + name + 
                         " is owned by " + mutex_owners_[name] + 
                         " but " + current_task_name + " attempted to give it");
            return false;
        }
        
        // Restore original priority if it was boosted
        if (original_priorities_.find(current_task_name) != original_priorities_.end()) {
            RTOSPriority original_priority = original_priorities_[current_task_name];
            
            // In a real implementation, we would restore the task priority in the RTOS
            // For now, we'll just log it
            AP_LOG_DEBUG(Subsystem::RTOS, "Restoring original priority for task " + current_task_name + 
                         " to " + std::to_string(static_cast<uint8_t>(original_priority)));
            
            original_priorities_.erase(current_task_name);
        }
        
        // Remove mutex owner
        mutex_owners_.erase(name);
    }
    
    // Give the mutex
    bool mutex_given = mutex_interface->giveMutex(name);
    
    if (!mutex_given) {
        AP_LOG_ERROR(Subsystem::RTOS, "Failed to give mutex: " + name);
        return false;
    }
    
    AP_LOG_TRACE(Subsystem::RTOS, "Mutex given with priority inheritance: " + name + 
                 " by task " + current_task_name);
    
    return true;
}

std::string PriorityInheritanceProtocol::getMutexOwner(const std::string& name) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (mutex_owners_.find(name) == mutex_owners_.end()) {
        return "";
    }
    
    return mutex_owners_.at(name);
}

RTOSPriority PriorityInheritanceProtocol::getPriorityCeiling(const std::string& name) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (mutex_ceilings_.find(name) == mutex_ceilings_.end()) {
        return RTOSPriority::IDLE;
    }
    
    return mutex_ceilings_.at(name);
}

/**
 * @brief Priority Ceiling Protocol
 * 
 * Implements Priority Ceiling Protocol (PCP) to prevent priority inversion
 */
class PriorityCeilingProtocol {
public:
    /**
     * @brief Constructor
     * @param rtos_interface RTOS system interface
     */
    explicit PriorityCeilingProtocol(RTOSSystemInterface* rtos_interface)
        : rtos_(rtos_interface) {
        AP_LOG_INFO(Subsystem::RTOS, "Priority Ceiling Protocol created");
    }
    
    /**
     * @brief Create a mutex with priority ceiling
     * @param name Mutex name
     * @param ceiling_priority Ceiling priority for the mutex
     * @return true if mutex was created successfully
     */
    bool createMutex(const std::string& name, RTOSPriority ceiling_priority) {
        if (!rtos_) {
            AP_LOG_ERROR(Subsystem::RTOS, "Cannot create mutex - RTOS not initialized");
            return false;
        }
        
        auto* mutex_interface = rtos_->getMutexInterface();
        if (!mutex_interface) {
            AP_LOG_ERROR(Subsystem::RTOS, "Mutex interface not available");
            return false;
        }
        
        // Create the mutex in the RTOS
        bool mutex_created = mutex_interface->createMutex(name);
        
        if (!mutex_created) {
            AP_LOG_ERROR(Subsystem::RTOS, "Failed to create mutex: " + name);
            return false;
        }
        
        // Set mutex ceiling
        {
            std::lock_guard<std::mutex> lock(mutex_);
            mutex_ceilings_[name] = ceiling_priority;
        }
        
        AP_LOG_INFO(Subsystem::RTOS, "Created mutex with priority ceiling: " + name + 
                   ", Ceiling: " + std::to_string(static_cast<uint8_t>(ceiling_priority)));
        
        return true;
    }
    
    /**
     * @brief Take a mutex with priority ceiling
     * @param name Mutex name
     * @param timeout_ms Timeout in milliseconds
     * @return true if mutex was taken successfully
     */
    bool takeMutex(const std::string& name, uint32_t timeout_ms) {
        if (!rtos_) {
            AP_LOG_ERROR(Subsystem::RTOS, "Cannot take mutex - RTOS not initialized");
            return false;
        }
        
        auto* mutex_interface = rtos_->getMutexInterface();
        if (!mutex_interface) {
            AP_LOG_ERROR(Subsystem::RTOS, "Mutex interface not available");
            return false;
        }
        
        auto* task_interface = rtos_->getTaskInterface();
        if (!task_interface) {
            AP_LOG_ERROR(Subsystem::RTOS, "Task interface not available");
            return false;
        }
        
        // Get current task name
        std::string current_task_name;
        
        // In a real implementation, we would get the current task name from the RTOS
        // For now, we'll use a placeholder
        current_task_name = "current_task";
        
        // Get ceiling priority
        RTOSPriority ceiling_priority;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            
            if (mutex_ceilings_.find(name) == mutex_ceilings_.end()) {
                AP_LOG_ERROR(Subsystem::RTOS, "Mutex ceiling not set: " + name);
                return false;
            }
            
            ceiling_priority = mutex_ceilings_[name];
        }
        
        // Get current task priority
        RTOSPriority current_priority = RTOSPriority::IDLE;
        
        // In a real implementation, we would get the task priority from the RTOS
        // For now, we'll use a placeholder
        current_priority = RTOSPriority::CONTROL_LAWS;
        
        // Save original priority
        {
            std::lock_guard<std::mutex> lock(mutex_);
            original_priorities_[current_task_name] = current_priority;
        }
        
        // Temporarily raise task priority to ceiling
        if (static_cast<uint8_t>(ceiling_priority) > static_cast<uint8_t>(current_priority)) {
            // In a real implementation, we would set the task priority in the RTOS
            // For now, we'll just log it
            AP_LOG_DEBUG(Subsystem::RTOS, "Raising task priority for " + current_task_name + 
                         " from " + std::to_string(static_cast<uint8_t>(current_priority)) + 
                         " to ceiling " + std::to_string(static_cast<uint8_t>(ceiling_priority)));
        }
        
        // Take the mutex
        bool mutex_taken = mutex_interface->takeMutex(name, timeout_ms);
        
        if (!mutex_taken) {
            // Restore original priority on failure
            {
                std::lock_guard<std::mutex> lock(mutex_);
                original_priorities_.erase(current_task_name);
            }
            
            AP_LOG_WARNING(Subsystem::RTOS, "Failed to take mutex: " + name);
            return false;
        }
        
        // Record mutex owner
        {
            std::lock_guard<std::mutex> lock(mutex_);
            mutex_owners_[name] = current_task_name;
        }
        
        AP_LOG_TRACE(Subsystem::RTOS, "Mutex taken with priority ceiling: " + name + 
                    " by task " + current_task_name);
        
        return true;
    }
    
    /**
     * @brief Give a mutex with priority ceiling
     * @param name Mutex name
     * @return true if mutex was given successfully
     */
    bool giveMutex(const std::string& name) {
        if (!rtos_) {
            AP_LOG_ERROR(Subsystem::RTOS, "Cannot give mutex - RTOS not initialized");
            return false;
        }
        
        auto* mutex_interface = rtos_->getMutexInterface();
        if (!mutex_interface) {
            AP_LOG_ERROR(Subsystem::RTOS, "Mutex interface not available");
            return false;
        }
        
        auto* task_interface = rtos_->getTaskInterface();
        if (!task_interface) {
            AP_LOG_ERROR(Subsystem::RTOS, "Task interface not available");
            return false;
        }
        
        // Get current task name
        std::string current_task_name;
        
        // In a real implementation, we would get the current task name from the RTOS
        // For now, we'll use a placeholder
        current_task_name = "current_task";
        
        // Check if the current task is the owner
        {
            std::lock_guard<std::mutex> lock(mutex_);
            
            if (mutex_owners_.find(name) == mutex_owners_.end()) {
                AP_LOG_WARNING(Subsystem::RTOS, "Mutex not owned: " + name);
                return false;
            }
            
            if (mutex_owners_[name] != current_task_name) {
                AP_LOG_ERROR(Subsystem::RTOS, "Mutex ownership violation: " + name + 
                            " is owned by " + mutex_owners_[name] + 
                            " but " + current_task_name + " attempted to give it");
                return false;
            }
        }
        
        // Give the mutex
        bool mutex_given = mutex_interface->giveMutex(name);
        
        if (!mutex_given) {
            AP_LOG_ERROR(Subsystem::RTOS, "Failed to give mutex: " + name);
            return false;
        }
        
        // Restore original priority
        {
            std::lock_guard<std::mutex> lock(mutex_);
            
            if (original_priorities_.find(current_task_name) != original_priorities_.end()) {
                RTOSPriority original_priority = original_priorities_[current_task_name];
                
                // In a real implementation, we would restore the task priority in the RTOS
                // For now, we'll just log it
                AP_LOG_DEBUG(Subsystem::RTOS, "Restoring original priority for task " + current_task_name + 
                            " to " + std::to_string(static_cast<uint8_t>(original_priority)));
                
                original_priorities_.erase(current_task_name);
            }
            
            // Remove mutex owner
            mutex_owners_.erase(name);
        }
        
        AP_LOG_TRACE(Subsystem::RTOS, "Mutex given with priority ceiling: " + name + 
                    " by task " + current_task_name);
        
        return true;
    }
    
    /**
     * @brief Get the current owner of a mutex
     * @param name Mutex name
     * @return Owner task name or empty string if not owned
     */
    std::string getMutexOwner(const std::string& name) const {
        std::lock_guard<std::mutex> lock(mutex_);
        
        if (mutex_owners_.find(name) == mutex_owners_.end()) {
            return "";
        }
        
        return mutex_owners_.at(name);
    }
    
    /**
     * @brief Get the priority ceiling of a mutex
     * @param name Mutex name
     * @return Priority ceiling
     */
    RTOSPriority getPriorityCeiling(const std::string& name) const {
        std::lock_guard<std::mutex> lock(mutex_);
        
        if (mutex_ceilings_.find(name) == mutex_ceilings_.end()) {
            return RTOSPriority::IDLE;
        }
        
        return mutex_ceilings_.at(name);
    }
    
private:
    RTOSSystemInterface* rtos_;                              // RTOS system interface
    mutable std::mutex mutex_;                               // Mutex for thread safety
    std::unordered_map<std::string, RTOSPriority> mutex_ceilings_; // Priority ceilings for mutexes
    std::unordered_map<std::string, std::string> mutex_owners_;    // Current owners of mutexes
    std::unordered_map<std::string, RTOSPriority> original_priorities_; // Original priorities of tasks
};

/**
 * @brief Implements a Resource Allocation Graph (RAG) to detect and prevent deadlocks
 */
class DeadlockDetector {
public:
    /**
     * @brief Constructor
     */
    DeadlockDetector() {
        AP_LOG_INFO(Subsystem::RTOS, "Deadlock Detector created");
    }
    
    /**
     * @brief Add a resource (mutex) to the resource allocation graph
     * @param resource_name Resource name
     * @return true if resource was added successfully
     */
    bool addResource(const std::string& resource_name) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        if (resource_nodes_.find(resource_name) != resource_nodes_.end()) {
            AP_LOG_WARNING(Subsystem::RTOS, "Resource already in graph: " + resource_name);
            return false;
        }
        
        resource_nodes_.insert(resource_name);
        
        AP_LOG_DEBUG(Subsystem::RTOS, "Added resource to RAG: " + resource_name);
        
        return true;
    }
    
    /**
     * @brief Add a task to the resource allocation graph
     * @param task_name Task name
     * @return true if task was added successfully
     */
    bool addTask(const std::string& task_name) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        if (task_nodes_.find(task_name) != task_nodes_.end()) {
            AP_LOG_WARNING(Subsystem::RTOS, "Task already in graph: " + task_name);
            return false;
        }
        
        task_nodes_.insert(task_name);
        
        AP_LOG_DEBUG(Subsystem::RTOS, "Added task to RAG: " + task_name);
        
        return true;
    }
    
    /**
     * @brief Record that a task is requesting a resource
     * @param task_name Task name
     * @param resource_name Resource name
     * @return true if request was recorded successfully, false if it would cause a deadlock
     */
    bool requestResource(const std::string& task_name, const std::string& resource_name) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        // Check if task and resource exist
        if (task_nodes_.find(task_name) == task_nodes_.end()) {
            AP_LOG_WARNING(Subsystem::RTOS, "Task not in graph: " + task_name);
            return false;
        }
        
        if (resource_nodes_.find(resource_name) == resource_nodes_.end()) {
            AP_LOG_WARNING(Subsystem::RTOS, "Resource not in graph: " + resource_name);
            return false;
        }
        
        // Check if the resource is already assigned
        if (resource_owners_.find(resource_name) != resource_owners_.end()) {
            // Resource is already owned
            std::string owner = resource_owners_[resource_name];
            
            // Add a waiting edge from task to resource
            waiting_edges_[task_name].insert(resource_name);
            
            // Check for deadlock
            if (wouldCauseDeadlock(task_name)) {
                // Remove the waiting edge
                waiting_edges_[task_name].erase(resource_name);
                
                AP_LOG_ERROR(Subsystem::RTOS, "Deadlock detected: Task " + task_name + 
                            " requesting resource " + resource_name + 
                            " owned by " + owner);
                
                return false;
            }
            
            AP_LOG_DEBUG(Subsystem::RTOS, "Task " + task_name + 
                        " waiting for resource " + resource_name + 
                        " owned by " + owner);
            
            return true;
        }
        
        // Resource is free, assign it
        resource_owners_[resource_name] = task_name;
        allocation_edges_[resource_name] = task_name;
        
        AP_LOG_DEBUG(Subsystem::RTOS, "Task " + task_name + 
                    " allocated resource " + resource_name);
        
        return true;
    }
    
    /**
     * @brief Record that a task is releasing a resource
     * @param task_name Task name
     * @param resource_name Resource name
     * @return true if release was recorded successfully
     */
    bool releaseResource(const std::string& task_name, const std::string& resource_name) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        // Check if task and resource exist
        if (task_nodes_.find(task_name) == task_nodes_.end()) {
            AP_LOG_WARNING(Subsystem::RTOS, "Task not in graph: " + task_name);
            return false;
        }
        
        if (resource_nodes_.find(resource_name) == resource_nodes_.end()) {
            AP_LOG_WARNING(Subsystem::RTOS, "Resource not in graph: " + resource_name);
            return false;
        }
        
        // Check if the task owns the resource
        if (resource_owners_.find(resource_name) == resource_owners_.end() ||
            resource_owners_[resource_name] != task_name) {
            AP_LOG_ERROR(Subsystem::RTOS, "Task " + task_name + 
                        " does not own resource " + resource_name);
            return false;
        }
        
        // Release the resource
        resource_owners_.erase(resource_name);
        allocation_edges_.erase(resource_name);
        
        // Find a waiting task and assign the resource if possible
        for (const auto& entry : waiting_edges_) {
            const auto& waiting_task = entry.first;
            const auto& waiting_resources = entry.second;
            
            if (waiting_resources.find(resource_name) != waiting_resources.end()) {
                // Remove the waiting edge
                waiting_edges_[waiting_task].erase(resource_name);
                
                // Assign the resource
                resource_owners_[resource_name] = waiting_task;
                allocation_edges_[resource_name] = waiting_task;
                
                AP_LOG_DEBUG(Subsystem::RTOS, "Task " + waiting_task + 
                            " allocated resource " + resource_name + 
                            " after release by " + task_name);
                
                break;
            }
        }
        
        AP_LOG_DEBUG(Subsystem::RTOS, "Task " + task_name + 
                    " released resource " + resource_name);
        
        return true;
    }
    
    /**
     * @brief Check if there is a deadlock in the resource allocation graph
     * @return true if a deadlock is detected
     */
    bool detectDeadlock() const {
        std::lock_guard<std::mutex> lock(mutex_);
        
        // Check each task
        for (const auto& task : task_nodes_) {
            if (wouldCauseDeadlock(task)) {
                return true;
            }
        }
        
        return false;
    }
    
    /**
     * @brief Get a description of the current resource allocation graph
     * @return Description of the RAG
     */
    std::string getGraphDescription() const {
        std::lock_guard<std::mutex> lock(mutex_);
        
        std::stringstream ss;
        
        ss << "Resource Allocation Graph:" << std::endl;
        ss << "Tasks: ";
        for (const auto& task : task_nodes_) {
            ss << task << " ";
        }
        ss << std::endl;
        
        ss << "Resources: ";
        for (const auto& resource : resource_nodes_) {
            ss << resource << " ";
        }
        ss << std::endl;
        
        ss << "Allocations:" << std::endl;
        for (const auto& entry : allocation_edges_) {
            ss << "  " << entry.first << " -> " << entry.second << std::endl;
        }
        
        ss << "Waiting:" << std::endl;
        for (const auto& entry : waiting_edges_) {
            const auto& task = entry.first;
            const auto& resources = entry.second;
            
            for (const auto& resource : resources) {
                ss << "  " << task << " -> " << resource << std::endl;
            }
        }
        
        return ss.str();
    }
    
private:
    /**
     * @brief Check if adding a waiting edge from the given task would cause a deadlock
     * @param task_name Task name
     * @return true if a deadlock would be caused
     */
    bool wouldCauseDeadlock(const std::string& task_name) const {
        // If the task is not waiting for any resources, there's no deadlock
        if (waiting_edges_.find(task_name) == waiting_edges_.end() ||
            waiting_edges_.at(task_name).empty()) {
            return false;
        }
        
        // Check for cycles in the graph using DFS
        std::unordered_set<std::string> visited;
        std::unordered_set<std::string> recursion_stack;
        
        return hasCycle(task_name, visited, recursion_stack);
    }
    
    /**
     * @brief Check if there is a cycle in the graph starting from the given node
     * @param node Current node (task or resource)
     * @param visited Set of visited nodes
     * @param recursion_stack Set of nodes in the current recursion stack
     * @return true if a cycle is detected
     */
    bool hasCycle(const std::string& node, 
                  std::unordered_set<std::string>& visited,
                  std::unordered_set<std::string>& recursion_stack) const {
        // Mark the current node as visited and add to recursion stack
        visited.insert(node);
        recursion_stack.insert(node);
        
        // Check if the node is a task
        if (task_nodes_.find(node) != task_nodes_.end()) {
            // Check resources the task is waiting for
            if (waiting_edges_.find(node) != waiting_edges_.end()) {
                for (const auto& resource : waiting_edges_.at(node)) {
                    // If the resource is not visited, visit it
                    if (visited.find(resource) == visited.end()) {
                        if (hasCycle(resource, visited, recursion_stack)) {
                            return true;
                        }
                    }
                    // If the resource is in the recursion stack, there's a cycle
                    else if (recursion_stack.find(resource) != recursion_stack.end()) {
                        return true;
                    }
                }
            }
        }
        // Check if the node is a resource
        else if (resource_nodes_.find(node) != resource_nodes_.end()) {
            // Check the task that owns the resource
            if (allocation_edges_.find(node) != allocation_edges_.end()) {
                std::string owner = allocation_edges_.at(node);
                
                // If the owner is not visited, visit it
                if (visited.find(owner) == visited.end()) {
                    if (hasCycle(owner, visited, recursion_stack)) {
                        return true;
                    }
                }
                // If the owner is in the recursion stack, there's a cycle
                else if (recursion_stack.find(owner) != recursion_stack.end()) {
                    return true;
                }
            }
        }
        
        // Remove the node from the recursion stack
        recursion_stack.erase(node);
        
        return false;
    }
    
    mutable std::mutex mutex_;                                // Mutex for thread safety
    std::unordered_set<std::string> task_nodes_;              // Task nodes
    std::unordered_set<std::string> resource_nodes_;          // Resource nodes
    std::unordered_map<std::string, std::string> resource_owners_; // Map from resource to owner task
    std::unordered_map<std::string, std::string> allocation_edges_; // Map from resource to owner task
    std::unordered_map<std::string, std::unordered_set<std::string>> waiting_edges_; // Map from task to resources it's waiting for
};

// Factory implementation for PriorityInheritanceProtocol

DeterministicSchedulerFactory& DeterministicSchedulerFactory::getInstance() {
    static DeterministicSchedulerFactory instance;
    return instance;
}

std::unique_ptr<DeterministicSchedulerInterface> DeterministicSchedulerFactory::createScheduler(
    SchedulingAlgorithm algorithm, RTOSSystemInterface* rtos_interface) {
    if (!rtos_interface) {
        AP_LOG_CRITICAL(Subsystem::RTOS, "Cannot create scheduler with null RTOS interface");
        return nullptr;
    }
    
    std::unique_ptr<DeterministicSchedulerInterface> scheduler;
    
    switch (algorithm) {
        case SchedulingAlgorithm::RATE_MONOTONIC:
            scheduler = std::make_unique<RateMonotonicScheduler>();
            break;
        
        case SchedulingAlgorithm::DEADLINE_MONOTONIC:
            // Not implemented yet
            AP_LOG_ERROR(Subsystem::RTOS, "Deadline Monotonic Scheduler not implemented yet");
            return nullptr;
        
        case SchedulingAlgorithm::EARLIEST_DEADLINE_FIRST:
            // Not implemented yet
            AP_LOG_ERROR(Subsystem::RTOS, "Earliest Deadline First Scheduler not implemented yet");
            return nullptr;
        
        case SchedulingAlgorithm::FIXED_PRIORITY:
            // Not implemented yet
            AP_LOG_ERROR(Subsystem::RTOS, "Fixed Priority Scheduler not implemented yet");
            return nullptr;
        
        case SchedulingAlgorithm::CYCLIC_EXECUTIVE:
            // Not implemented yet
            AP_LOG_ERROR(Subsystem::RTOS, "Cyclic Executive Scheduler not implemented yet");
            return nullptr;
        
        default:
            AP_LOG_ERROR(Subsystem::RTOS, "Unknown scheduling algorithm");
            return nullptr;
    }
    
    if (scheduler && !scheduler->initialize(rtos_interface)) {
        AP_LOG_ERROR(Subsystem::RTOS, "Failed to initialize scheduler");
        return nullptr;
    }
    
    return scheduler;
}

std::unique_ptr<PriorityInheritanceProtocol> DeterministicSchedulerFactory::createPriorityInheritanceProtocol(
    RTOSSystemInterface* rtos_interface) {
    if (!rtos_interface) {
        AP_LOG_CRITICAL(Subsystem::RTOS, "Cannot create priority inheritance protocol with null RTOS interface");
        return nullptr;
    }
    
    return std::make_unique<PriorityInheritanceProtocol>(rtos_interface);
}

} // namespace ap