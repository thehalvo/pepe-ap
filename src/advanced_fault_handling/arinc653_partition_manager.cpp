#include "arinc653_partition_manager.h"
#include <algorithm>
#include <stdexcept>
#include <cstring>
#include <map>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <thread>

namespace autopilot {
namespace arinc653 {

class PartitionManager::PartitionContext {
public:
    PartitionContext(const PartitionAttributes& attrs, const MemoryRequirements& mem_req)
        : attributes_(attrs)
        , memory_requirements_(mem_req)
        , apex_interface_(std::make_unique<PartitionAPEX>(this))
        , execution_time_used_(0)
        , context_switches_(0)
        , deadline_misses_(0)
        , budget_overruns_(0) {
        
        processes_.reserve(64);
        sampling_ports_.reserve(32);
        queuing_ports_.reserve(32);
    }
    
    class PartitionAPEX : public APEX_Interface {
    public:
        explicit PartitionAPEX(PartitionContext* context) : context_(context) {}
        
        ErrorCode GET_PARTITION_STATUS(PartitionAttributes& status) override {
            std::lock_guard<std::mutex> lock(context_->mutex_);
            status = context_->attributes_;
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode SET_PARTITION_MODE(PartitionOperatingMode mode) override {
            std::lock_guard<std::mutex> lock(context_->mutex_);
            
            if (context_->attributes_.operating_mode == PartitionOperatingMode::IDLE &&
                mode == PartitionOperatingMode::NORMAL) {
                return ErrorCode::INVALID_MODE;
            }
            
            context_->attributes_.operating_mode = mode;
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode CREATE_PROCESS(
            const ProcessAttributes& attributes,
            ProcessId& process_id
        ) override {
            std::lock_guard<std::mutex> lock(context_->mutex_);
            
            if (context_->processes_.size() >= 64) {
                return ErrorCode::INVALID_CONFIG;
            }
            
            process_id = static_cast<ProcessId>(context_->processes_.size());
            context_->processes_.push_back(std::make_unique<Process>(attributes));
            
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode START(ProcessId process_id) override {
            std::lock_guard<std::mutex> lock(context_->mutex_);
            
            if (process_id >= context_->processes_.size()) {
                return ErrorCode::INVALID_PARAM;
            }
            
            auto& process = context_->processes_[process_id];
            if (process->state != ProcessState::DORMANT) {
                return ErrorCode::INVALID_MODE;
            }
            
            process->state = ProcessState::READY;
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode STOP(ProcessId process_id) override {
            std::lock_guard<std::mutex> lock(context_->mutex_);
            
            if (process_id >= context_->processes_.size()) {
                return ErrorCode::INVALID_PARAM;
            }
            
            context_->processes_[process_id]->state = ProcessState::DORMANT;
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode SUSPEND(ProcessId process_id) override {
            std::lock_guard<std::mutex> lock(context_->mutex_);
            
            if (process_id >= context_->processes_.size()) {
                return ErrorCode::INVALID_PARAM;
            }
            
            auto& process = context_->processes_[process_id];
            if (process->state == ProcessState::RUNNING || 
                process->state == ProcessState::READY) {
                process->suspended = true;
                process->previous_state = process->state;
                process->state = ProcessState::WAITING;
                return ErrorCode::NO_ERROR;
            }
            
            return ErrorCode::INVALID_MODE;
        }
        
        ErrorCode RESUME(ProcessId process_id) override {
            std::lock_guard<std::mutex> lock(context_->mutex_);
            
            if (process_id >= context_->processes_.size()) {
                return ErrorCode::INVALID_PARAM;
            }
            
            auto& process = context_->processes_[process_id];
            if (process->suspended) {
                process->state = process->previous_state;
                process->suspended = false;
                return ErrorCode::NO_ERROR;
            }
            
            return ErrorCode::INVALID_MODE;
        }
        
        ErrorCode TIMED_WAIT(SystemTime delay_time) override {
            std::unique_lock<std::mutex> lock(context_->mutex_);
            context_->cv_.wait_for(lock, delay_time);
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode PERIODIC_WAIT() override {
            // Implementation depends on scheduler integration
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode CREATE_SAMPLING_PORT(
            const SamplingPortAttributes& attributes,
            uint32_t& port_id
        ) override {
            std::lock_guard<std::mutex> lock(context_->mutex_);
            
            if (context_->sampling_ports_.size() >= 32) {
                return ErrorCode::INVALID_CONFIG;
            }
            
            port_id = static_cast<uint32_t>(context_->sampling_ports_.size());
            context_->sampling_ports_.push_back(
                std::make_unique<SamplingPort>(attributes)
            );
            
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode CREATE_QUEUING_PORT(
            const QueuingPortAttributes& attributes,
            uint32_t& port_id
        ) override {
            std::lock_guard<std::mutex> lock(context_->mutex_);
            
            if (context_->queuing_ports_.size() >= 32) {
                return ErrorCode::INVALID_CONFIG;
            }
            
            port_id = static_cast<uint32_t>(context_->queuing_ports_.size());
            context_->queuing_ports_.push_back(
                std::make_unique<QueuingPort>(attributes)
            );
            
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode WRITE_SAMPLING_MESSAGE(
            uint32_t port_id,
            const void* message,
            size_t length
        ) override {
            std::lock_guard<std::mutex> lock(context_->mutex_);
            
            if (port_id >= context_->sampling_ports_.size()) {
                return ErrorCode::INVALID_PARAM;
            }
            
            auto& port = context_->sampling_ports_[port_id];
            if (length > port->attributes.max_message_size) {
                return ErrorCode::INVALID_PARAM;
            }
            
            port->current_message.resize(length);
            std::memcpy(port->current_message.data(), message, length);
            port->last_update = std::chrono::steady_clock::now();
            port->valid = true;
            
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode READ_SAMPLING_MESSAGE(
            uint32_t port_id,
            void* message,
            size_t& length,
            bool& validity
        ) override {
            std::lock_guard<std::mutex> lock(context_->mutex_);
            
            if (port_id >= context_->sampling_ports_.size()) {
                return ErrorCode::INVALID_PARAM;
            }
            
            auto& port = context_->sampling_ports_[port_id];
            auto now = std::chrono::steady_clock::now();
            auto age = std::chrono::duration_cast<SystemTime>(
                now - port->last_update
            );
            
            validity = port->valid && (age <= port->attributes.validity_duration);
            
            if (!port->current_message.empty()) {
                length = port->current_message.size();
                std::memcpy(message, port->current_message.data(), length);
            } else {
                length = 0;
                validity = false;
            }
            
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode SEND_QUEUING_MESSAGE(
            uint32_t port_id,
            const void* message,
            size_t length,
            SystemTime time_out
        ) override {
            std::unique_lock<std::mutex> lock(context_->mutex_);
            
            if (port_id >= context_->queuing_ports_.size()) {
                return ErrorCode::INVALID_PARAM;
            }
            
            auto& port = context_->queuing_ports_[port_id];
            if (length > port->attributes.max_message_size) {
                return ErrorCode::INVALID_PARAM;
            }
            
            auto timeout_point = std::chrono::steady_clock::now() + time_out;
            
            while (port->message_queue.size() >= port->attributes.max_nb_messages) {
                if (time_out == SystemTime::zero()) {
                    return ErrorCode::NOT_AVAILABLE;
                }
                
                if (context_->cv_.wait_until(lock, timeout_point) == 
                    std::cv_status::timeout) {
                    return ErrorCode::TIMED_OUT;
                }
            }
            
            std::vector<uint8_t> msg(length);
            std::memcpy(msg.data(), message, length);
            port->message_queue.push(std::move(msg));
            
            context_->cv_.notify_all();
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode RECEIVE_QUEUING_MESSAGE(
            uint32_t port_id,
            void* message,
            size_t& length,
            SystemTime time_out
        ) override {
            std::unique_lock<std::mutex> lock(context_->mutex_);
            
            if (port_id >= context_->queuing_ports_.size()) {
                return ErrorCode::INVALID_PARAM;
            }
            
            auto& port = context_->queuing_ports_[port_id];
            auto timeout_point = std::chrono::steady_clock::now() + time_out;
            
            while (port->message_queue.empty()) {
                if (time_out == SystemTime::zero()) {
                    return ErrorCode::NOT_AVAILABLE;
                }
                
                if (context_->cv_.wait_until(lock, timeout_point) == 
                    std::cv_status::timeout) {
                    return ErrorCode::TIMED_OUT;
                }
            }
            
            auto& msg = port->message_queue.front();
            length = msg.size();
            std::memcpy(message, msg.data(), length);
            port->message_queue.pop();
            
            context_->cv_.notify_all();
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode RAISE_APPLICATION_ERROR(
            uint32_t error_code,
            const void* message,
            size_t length
        ) override {
            if (context_->error_handler_) {
                context_->error_handler_(error_code, message, length);
            }
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode CREATE_ERROR_HANDLER(
            std::function<void(uint32_t, const void*, size_t)> handler
        ) override {
            context_->error_handler_ = handler;
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode GET_TIME(SystemTime& system_time) override {
            auto now = std::chrono::steady_clock::now();
            auto duration = now.time_since_epoch();
            system_time = std::chrono::duration_cast<SystemTime>(duration);
            return ErrorCode::NO_ERROR;
        }
        
        ErrorCode REPLENISH(SystemTime budget_time) override {
            // This would interface with the scheduler
            return ErrorCode::NO_ERROR;
        }
        
    private:
        PartitionContext* context_;
    };
    
    struct Process {
        ProcessAttributes attributes;
        ProcessState state;
        ProcessState previous_state;
        bool suspended;
        
        explicit Process(const ProcessAttributes& attrs)
            : attributes(attrs)
            , state(ProcessState::DORMANT)
            , previous_state(ProcessState::DORMANT)
            , suspended(false) {}
    };
    
    struct SamplingPort {
        SamplingPortAttributes attributes;
        std::vector<uint8_t> current_message;
        std::chrono::steady_clock::time_point last_update;
        bool valid;
        
        explicit SamplingPort(const SamplingPortAttributes& attrs)
            : attributes(attrs)
            , valid(false) {}
    };
    
    struct QueuingPort {
        QueuingPortAttributes attributes;
        std::queue<std::vector<uint8_t>> message_queue;
        
        explicit QueuingPort(const QueuingPortAttributes& attrs)
            : attributes(attrs) {}
    };
    
    PartitionAttributes attributes_;
    MemoryRequirements memory_requirements_;
    std::unique_ptr<APEX_Interface> apex_interface_;
    
    std::vector<std::unique_ptr<Process>> processes_;
    std::vector<std::unique_ptr<SamplingPort>> sampling_ports_;
    std::vector<std::unique_ptr<QueuingPort>> queuing_ports_;
    
    std::function<void(uint32_t, const void*, size_t)> error_handler_;
    std::function<void(PartitionId, uint32_t)> health_monitor_callback_;
    
    std::atomic<uint64_t> execution_time_used_;
    std::atomic<uint32_t> context_switches_;
    std::atomic<uint32_t> deadline_misses_;
    std::atomic<uint32_t> budget_overruns_;
    
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    
    friend class PartitionAPEX;
    
public:
    APEX_Interface* get_apex() { return apex_interface_.get(); }
    
    void update_metrics(const PartitionMetrics& delta) {
        execution_time_used_ += delta.execution_time_used;
        context_switches_ += delta.context_switches;
        deadline_misses_ += delta.deadline_misses;
        budget_overruns_ += delta.budget_overruns;
    }
    
    PartitionMetrics get_metrics() const {
        PartitionMetrics metrics;
        metrics.execution_time_used = execution_time_used_;
        metrics.execution_time_allocated = attributes_.duration.count();
        metrics.deadline_misses = deadline_misses_;
        metrics.budget_overruns = budget_overruns_;
        metrics.context_switches = context_switches_;
        metrics.memory_used = 0;  // Would be calculated from actual allocations
        metrics.memory_allocated = memory_requirements_.heap_size + 
                                  memory_requirements_.stack_size;
        return metrics;
    }
    
    const PartitionAttributes& get_attributes() const { return attributes_; }
    const MemoryRequirements& get_memory_requirements() const { 
        return memory_requirements_; 
    }
    
    void set_health_callback(std::function<void(PartitionId, uint32_t)> callback) {
        health_monitor_callback_ = callback;
    }
};

PartitionManager::PartitionManager() : initialized_(false) {
    partitions_.reserve(32);  // ARINC 653 typically supports up to 32 partitions
}

PartitionManager::~PartitionManager() = default;

ErrorCode PartitionManager::initialize(const PartitionSchedule& schedule) {
    if (initialized_) {
        return ErrorCode::INVALID_MODE;
    }
    
    ErrorCode result = validate_schedule(schedule);
    if (result != ErrorCode::NO_ERROR) {
        return result;
    }
    
    current_schedule_ = schedule;
    initialized_ = true;
    
    return ErrorCode::NO_ERROR;
}

ErrorCode PartitionManager::create_partition(
    const PartitionAttributes& attributes,
    const MemoryRequirements& memory_req,
    PartitionId& partition_id
) {
    if (!initialized_) {
        return ErrorCode::INVALID_MODE;
    }
    
    if (partitions_.size() >= 32) {
        return ErrorCode::INVALID_CONFIG;
    }
    
    partition_id = static_cast<PartitionId>(partitions_.size());
    
    auto partition = std::make_unique<PartitionContext>(attributes, memory_req);
    
    ErrorCode result = allocate_partition_memory(partition_id, memory_req);
    if (result != ErrorCode::NO_ERROR) {
        return result;
    }
    
    partitions_.push_back(std::move(partition));
    
    return ErrorCode::NO_ERROR;
}

ErrorCode PartitionManager::start_partition(PartitionId partition_id) {
    if (partition_id >= partitions_.size()) {
        return ErrorCode::INVALID_PARAM;
    }
    
    auto& partition = partitions_[partition_id];
    partition->attributes_.operating_mode = PartitionOperatingMode::NORMAL;
    
    return ErrorCode::NO_ERROR;
}

ErrorCode PartitionManager::stop_partition(PartitionId partition_id) {
    if (partition_id >= partitions_.size()) {
        return ErrorCode::INVALID_PARAM;
    }
    
    auto& partition = partitions_[partition_id];
    partition->attributes_.operating_mode = PartitionOperatingMode::IDLE;
    
    return ErrorCode::NO_ERROR;
}

ErrorCode PartitionManager::restart_partition(PartitionId partition_id) {
    if (partition_id >= partitions_.size()) {
        return ErrorCode::INVALID_PARAM;
    }
    
    auto& partition = partitions_[partition_id];
    partition->attributes_.operating_mode = PartitionOperatingMode::WARM_START;
    partition->attributes_.start_condition = PartitionStartCondition::PARTITION_RESTART;
    
    // Clear runtime state
    partition->execution_time_used_ = 0;
    partition->context_switches_ = 0;
    
    return ErrorCode::NO_ERROR;
}

APEX_Interface* PartitionManager::get_apex_interface(PartitionId partition_id) {
    if (partition_id >= partitions_.size()) {
        return nullptr;
    }
    
    return partitions_[partition_id]->get_apex();
}

ErrorCode PartitionManager::set_partition_health_monitoring(
    PartitionId partition_id,
    std::function<void(PartitionId, uint32_t)> callback
) {
    if (partition_id >= partitions_.size()) {
        return ErrorCode::INVALID_PARAM;
    }
    
    partitions_[partition_id]->set_health_callback(callback);
    return ErrorCode::NO_ERROR;
}

ErrorCode PartitionManager::get_partition_metrics(
    PartitionId partition_id,
    PartitionMetrics& metrics
) {
    if (partition_id >= partitions_.size()) {
        return ErrorCode::INVALID_PARAM;
    }
    
    metrics = partitions_[partition_id]->get_metrics();
    return ErrorCode::NO_ERROR;
}

void PartitionManager::set_scheduler(std::unique_ptr<SchedulerInterface> scheduler) {
    scheduler_ = std::move(scheduler);
}

ErrorCode PartitionManager::validate_schedule(const PartitionSchedule& schedule) {
    if (schedule.major_frame_duration <= SystemTime::zero()) {
        return ErrorCode::INVALID_CONFIG;
    }
    
    // Check for overlapping windows
    auto windows = schedule.schedule_windows;
    std::sort(windows.begin(), windows.end(),
        [](const auto& a, const auto& b) {
            return a.offset < b.offset;
        }
    );
    
    for (size_t i = 0; i < windows.size(); ++i) {
        if (windows[i].offset + windows[i].duration > schedule.major_frame_duration) {
            return ErrorCode::INVALID_CONFIG;
        }
        
        if (i + 1 < windows.size()) {
            if (windows[i].offset + windows[i].duration > windows[i + 1].offset) {
                return ErrorCode::INVALID_CONFIG;
            }
        }
    }
    
    return ErrorCode::NO_ERROR;
}

ErrorCode PartitionManager::allocate_partition_memory(
    PartitionId partition_id,
    const MemoryRequirements& requirements
) {
    // This would interface with the MPU configuration
    // For now, we just validate the requirements
    
    size_t total_size = requirements.code_size + requirements.data_size +
                       requirements.stack_size + requirements.heap_size;
    
    if (total_size > 16 * 1024 * 1024) {  // 16MB max per partition
        return ErrorCode::INVALID_CONFIG;
    }
    
    return ErrorCode::NO_ERROR;
}

HealthMonitor::HealthMonitor()
    : current_state_(SystemState::INIT_SELF_TEST)
    , last_error_{ErrorLevel::MODULE, 0, 0, 0} {
}

ErrorCode HealthMonitor::report_error(const ErrorStatus& status) {
    last_error_ = status;
    
    auto key = std::make_pair(status.failed_level, status.error_code);
    auto it = recovery_actions_.find(key);
    if (it != recovery_actions_.end()) {
        it->second();
    }
    
    return ErrorCode::NO_ERROR;
}

ErrorCode HealthMonitor::get_error_status(ErrorStatus& status) {
    status = last_error_;
    return ErrorCode::NO_ERROR;
}

HealthMonitor::SystemState HealthMonitor::get_system_state() const {
    return current_state_;
}

void HealthMonitor::set_recovery_action(
    ErrorLevel level,
    uint32_t error_code,
    std::function<void()> action
) {
    recovery_actions_[std::make_pair(level, error_code)] = action;
}

ErrorCode ConfigurationManager::load_module_configuration(const std::string& config_path) {
    // This would parse an XML configuration file
    // For now, return a default configuration
    
    module_schedule_.major_frame_duration = std::chrono::milliseconds(100);
    
    // Example schedule with 4 partitions
    module_schedule_.schedule_windows = {
        {0, std::chrono::milliseconds(0), std::chrono::milliseconds(20), true},
        {1, std::chrono::milliseconds(20), std::chrono::milliseconds(20), true},
        {2, std::chrono::milliseconds(40), std::chrono::milliseconds(30), true},
        {3, std::chrono::milliseconds(70), std::chrono::milliseconds(30), true}
    };
    
    partition_definitions_ = {
        {"FLIGHT_CONTROL", std::chrono::milliseconds(100), 
         std::chrono::milliseconds(20), 0, false,
         PartitionOperatingMode::IDLE, PartitionStartCondition::NORMAL_START},
        {"ENVELOPE_PROTECTION", std::chrono::milliseconds(100),
         std::chrono::milliseconds(20), 1, false,
         PartitionOperatingMode::IDLE, PartitionStartCondition::NORMAL_START},
        {"MODE_MANAGEMENT", std::chrono::milliseconds(100),
         std::chrono::milliseconds(30), 2, false,
         PartitionOperatingMode::IDLE, PartitionStartCondition::NORMAL_START},
        {"MONITORING", std::chrono::milliseconds(100),
         std::chrono::milliseconds(30), 3, false,
         PartitionOperatingMode::IDLE, PartitionStartCondition::NORMAL_START}
    };
    
    return ErrorCode::NO_ERROR;
}

ErrorCode ConfigurationManager::validate_configuration() {
    // Validate that partition definitions match schedule
    for (const auto& window : module_schedule_.schedule_windows) {
        bool found = false;
        for (const auto& partition : partition_definitions_) {
            if (partition.identifier == window.partition_id) {
                found = true;
                break;
            }
        }
        if (!found) {
            return ErrorCode::INVALID_CONFIG;
        }
    }
    
    return ErrorCode::NO_ERROR;
}

const PartitionSchedule& ConfigurationManager::get_partition_schedule() const {
    return module_schedule_;
}

std::vector<PartitionAttributes> ConfigurationManager::get_partition_definitions() const {
    return partition_definitions_;
}

}  // namespace arinc653
}  // namespace autopilot