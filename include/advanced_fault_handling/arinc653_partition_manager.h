#ifndef ARINC653_PARTITION_MANAGER_H
#define ARINC653_PARTITION_MANAGER_H

#include <cstdint>
#include <string>
#include <vector>
#include <memory>
#include <array>
#include <chrono>
#include <functional>
#include <atomic>
#include <thread>
#include <condition_variable>
#include <map>

namespace autopilot {
namespace arinc653 {

class ActiveHealthMonitor;
class PartitionRestartManager;
class WatchdogMonitor;

using SystemTime = std::chrono::microseconds;
using PartitionId = uint32_t;
using ProcessId = uint32_t;

enum class PartitionOperatingMode {
    IDLE,
    COLD_START,
    WARM_START,
    NORMAL
};

enum class PartitionStartCondition {
    NORMAL_START,
    PARTITION_RESTART,
    HM_MODULE_RESTART,
    HM_PARTITION_RESTART
};

enum class ProcessState {
    DORMANT,
    READY,
    RUNNING,
    WAITING,
    WAITING_RESOURCE
};

enum class ErrorCode {
    NO_ERROR = 0,
    NO_ACTION = 1,
    NOT_AVAILABLE = 2,
    INVALID_PARAM = 3,
    INVALID_CONFIG = 4,
    INVALID_MODE = 5,
    TIMED_OUT = 6
};

enum class PortDirection {
    SOURCE,
    DESTINATION
};

enum class QueuingDiscipline {
    FIFO,
    PRIORITY
};

struct PartitionAttributes {
    std::string name;
    SystemTime period;
    SystemTime duration;
    PartitionId identifier;
    bool lock_level;
    PartitionOperatingMode operating_mode;
    PartitionStartCondition start_condition;
};

struct ProcessAttributes {
    std::string name;
    ProcessId identifier;
    SystemTime period;
    SystemTime time_capacity;
    uint32_t stack_size;
    uint32_t base_priority;
    SystemTime deadline;
    ProcessState state;
};

struct PortAttributes {
    std::string name;
    uint32_t max_message_size;
    uint32_t max_nb_messages;
    PortDirection direction;
    SystemTime refresh_period;
};

struct QueuingPortAttributes : PortAttributes {
    QueuingDiscipline discipline;
};

struct SamplingPortAttributes : PortAttributes {
    SystemTime validity_duration;
};

class APEX_Interface {
public:
    virtual ~APEX_Interface() = default;

    virtual ErrorCode GET_PARTITION_STATUS(PartitionAttributes& status) = 0;
    virtual ErrorCode SET_PARTITION_MODE(PartitionOperatingMode mode) = 0;
    
    virtual ErrorCode CREATE_PROCESS(
        const ProcessAttributes& attributes,
        ProcessId& process_id
    ) = 0;
    
    virtual ErrorCode START(ProcessId process_id) = 0;
    virtual ErrorCode STOP(ProcessId process_id) = 0;
    virtual ErrorCode SUSPEND(ProcessId process_id) = 0;
    virtual ErrorCode RESUME(ProcessId process_id) = 0;
    
    virtual ErrorCode TIMED_WAIT(SystemTime delay_time) = 0;
    virtual ErrorCode PERIODIC_WAIT() = 0;
    
    virtual ErrorCode CREATE_SAMPLING_PORT(
        const SamplingPortAttributes& attributes,
        uint32_t& port_id
    ) = 0;
    
    virtual ErrorCode CREATE_QUEUING_PORT(
        const QueuingPortAttributes& attributes,
        uint32_t& port_id
    ) = 0;
    
    virtual ErrorCode WRITE_SAMPLING_MESSAGE(
        uint32_t port_id,
        const void* message,
        size_t length
    ) = 0;
    
    virtual ErrorCode READ_SAMPLING_MESSAGE(
        uint32_t port_id,
        void* message,
        size_t& length,
        bool& validity
    ) = 0;
    
    virtual ErrorCode SEND_QUEUING_MESSAGE(
        uint32_t port_id,
        const void* message,
        size_t length,
        SystemTime time_out
    ) = 0;
    
    virtual ErrorCode RECEIVE_QUEUING_MESSAGE(
        uint32_t port_id,
        void* message,
        size_t& length,
        SystemTime time_out
    ) = 0;
    
    virtual ErrorCode RAISE_APPLICATION_ERROR(
        uint32_t error_code,
        const void* message,
        size_t length
    ) = 0;
    
    virtual ErrorCode CREATE_ERROR_HANDLER(
        std::function<void(uint32_t, const void*, size_t)> handler
    ) = 0;
    
    virtual ErrorCode GET_TIME(SystemTime& system_time) = 0;
    virtual ErrorCode REPLENISH(SystemTime budget_time) = 0;
};

struct PartitionSchedule {
    struct WindowDefinition {
        PartitionId partition_id;
        SystemTime offset;
        SystemTime duration;
        bool periodic_processing_start;
    };
    
    SystemTime major_frame_duration;
    std::vector<WindowDefinition> schedule_windows;
};

struct MemoryRequirements {
    size_t code_size;
    size_t data_size;
    size_t stack_size;
    size_t heap_size;
    uint32_t memory_protection_key;
};

class PartitionManager {
public:
    PartitionManager();
    ~PartitionManager();
    
    ErrorCode initialize(const PartitionSchedule& schedule);
    
    ErrorCode create_partition(
        const PartitionAttributes& attributes,
        const MemoryRequirements& memory_req,
        PartitionId& partition_id
    );
    
    ErrorCode start_partition(PartitionId partition_id);
    ErrorCode stop_partition(PartitionId partition_id);
    virtual ErrorCode restart_partition(PartitionId partition_id);
    
    APEX_Interface* get_apex_interface(PartitionId partition_id);
    
    ErrorCode set_partition_health_monitoring(
        PartitionId partition_id,
        std::function<void(PartitionId, uint32_t)> callback
    );
    
    ErrorCode get_partition_metrics(
        PartitionId partition_id,
        struct PartitionMetrics& metrics
    );
    
    bool is_initialized() const { return initialized_; }
    
    class SchedulerInterface {
    public:
        virtual ~SchedulerInterface() = default;
        virtual void schedule_next_partition() = 0;
        virtual PartitionId get_current_partition() = 0;
        virtual SystemTime get_remaining_budget() = 0;
    };
    
    void set_scheduler(std::unique_ptr<SchedulerInterface> scheduler);

protected:
    class PartitionContext;
    std::vector<std::unique_ptr<PartitionContext>> partitions_;
    std::unique_ptr<SchedulerInterface> scheduler_;
    PartitionSchedule current_schedule_;
    bool initialized_;

    ErrorCode validate_schedule(const PartitionSchedule& schedule);
    ErrorCode allocate_partition_memory(
        PartitionId partition_id,
        const MemoryRequirements& requirements
    );
};

struct PartitionMetrics {
    uint64_t execution_time_used;
    uint64_t execution_time_allocated;
    uint32_t deadline_misses;
    uint32_t budget_overruns;
    uint32_t context_switches;
    uint32_t inter_partition_messages_sent;
    uint32_t inter_partition_messages_received;
    size_t memory_used;
    size_t memory_allocated;
};

class HealthMonitor {
public:
    enum class SystemState {
        INIT_SELF_TEST,
        MODULE_INIT,
        MODULE_OPERATIONAL,
        ERROR_STATE
    };

    enum class ErrorLevel {
        MODULE,
        PARTITION,
        PROCESS
    };

    struct ErrorStatus {
        ErrorLevel failed_level;
        uint32_t error_code;
        PartitionId failed_partition_id;
        ProcessId failed_process_id;
    };

    HealthMonitor();

    ErrorCode report_error(const ErrorStatus& status);
    ErrorCode get_error_status(ErrorStatus& status);
    SystemState get_system_state() const;

    void set_recovery_action(
        ErrorLevel level,
        uint32_t error_code,
        std::function<void()> action
    );

private:
    SystemState current_state_;
    ErrorStatus last_error_;
    std::map<std::pair<ErrorLevel, uint32_t>, std::function<void()>> recovery_actions_;
};

class ConfigurationManager {
public:
    ErrorCode load_module_configuration(const std::string& config_path);
    ErrorCode validate_configuration();

    const PartitionSchedule& get_partition_schedule() const;
    std::vector<PartitionAttributes> get_partition_definitions() const;

private:
    PartitionSchedule module_schedule_;
    std::vector<PartitionAttributes> partition_definitions_;
};

struct IntegratedHealthMonitorConfig {
    SystemTime monitoring_period{std::chrono::milliseconds(10)};
    SystemTime watchdog_timeout{std::chrono::milliseconds(100)};
    uint32_t max_consecutive_deadline_misses{3};
    uint32_t max_budget_overruns_per_period{5};
    bool enable_automatic_recovery{true};
    bool enable_watchdog{true};
    bool enable_health_logging{false};
};

class IntegratedPartitionManager : public PartitionManager {
public:
    using HealthCallback = std::function<void(PartitionId, uint32_t, const std::string&)>;
    using RecoveryCallback = std::function<bool(PartitionId, uint32_t)>;

    IntegratedPartitionManager();
    ~IntegratedPartitionManager();

    ErrorCode initialize_with_health_monitoring(
        const PartitionSchedule& schedule,
        const IntegratedHealthMonitorConfig& health_config);

    bool start_health_monitoring();
    bool stop_health_monitoring();
    bool is_health_monitoring_active() const;

    void register_partition_health_callback(PartitionId partition_id, HealthCallback callback);
    void register_recovery_callback(PartitionId partition_id, RecoveryCallback callback);

    ErrorCode restart_partition(PartitionId partition_id) override;
    ErrorCode warm_restart_partition(PartitionId partition_id);
    ErrorCode cold_restart_partition(PartitionId partition_id);

    void report_partition_heartbeat(PartitionId partition_id);
    void update_partition_execution_metrics(
        PartitionId partition_id,
        SystemTime execution_time,
        bool deadline_met,
        bool budget_exceeded);

    struct PartitionHealthSnapshot {
        PartitionId partition_id;
        bool is_healthy;
        uint32_t consecutive_deadline_misses;
        uint32_t total_deadline_misses;
        uint32_t budget_overruns;
        uint32_t watchdog_timeouts;
        std::chrono::steady_clock::time_point last_heartbeat;
    };

    PartitionHealthSnapshot get_partition_health(PartitionId partition_id) const;
    std::vector<PartitionHealthSnapshot> get_all_partition_health() const;

    void register_watchdog(PartitionId partition_id, SystemTime timeout);
    void kick_watchdog(PartitionId partition_id);

private:
    void health_monitoring_thread_function();
    void check_all_partition_health();
    void check_partition_watchdogs();
    void invoke_health_callbacks(PartitionId partition_id, uint32_t error_code,
                                const std::string& message);
    bool execute_partition_restart(PartitionId partition_id, bool cold_restart);
    bool stop_all_processes(PartitionId partition_id);
    bool clear_partition_ports(PartitionId partition_id);
    bool reset_partition_metrics(PartitionId partition_id);
    bool reinitialize_partition_state(PartitionId partition_id, bool cold);

    IntegratedHealthMonitorConfig health_config_;

    std::atomic<bool> health_monitoring_active_;
    std::atomic<bool> shutdown_requested_;
    std::thread health_monitoring_thread_;
    mutable std::mutex health_mutex_;
    std::condition_variable health_cv_;

    struct PartitionHealthState {
        bool is_healthy{true};
        uint32_t consecutive_deadline_misses{0};
        uint32_t total_deadline_misses{0};
        uint32_t budget_overruns{0};
        uint32_t watchdog_timeouts{0};
        std::chrono::steady_clock::time_point last_heartbeat;
        std::chrono::steady_clock::time_point last_check;
        bool watchdog_enabled{false};
        SystemTime watchdog_timeout{std::chrono::milliseconds(100)};
    };

    std::map<PartitionId, PartitionHealthState> partition_health_states_;
    std::map<PartitionId, HealthCallback> health_callbacks_;
    std::map<PartitionId, RecoveryCallback> recovery_callbacks_;
};

}  // namespace arinc653
}  // namespace autopilot

#endif  // ARINC653_PARTITION_MANAGER_H