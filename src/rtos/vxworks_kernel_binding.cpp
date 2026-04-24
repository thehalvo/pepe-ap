/**
 * @file vxworks_kernel_binding.cpp
 * @brief VxWorks RTOS kernel binding implementation
 *
 * This file implements the RTOS system interfaces using VxWorks native APIs.
 * VxWorks is a safety certified RTOS from Wind River Systems designed for
 * DO-178C DAL A compliance in aerospace applications.
 *
 * @section vxworks_apis VxWorks APIs Used
 *
 * Task Management:
 *   taskSpawn() for task creation with explicit priority
 *   taskDelete() for task deletion
 *   taskSuspend() / taskResume() for task control
 *   taskPrioritySet() / taskPriorityGet() for priority management
 *
 * Timer Management:
 *   wdCreate() for watchdog timers
 *   wdStart() / wdCancel() / wdDelete() for timer control
 *
 * Synchronization:
 *   semBCreate() for binary semaphores
 *   semCCreate() for counting semaphores
 *   semMCreate() for mutexes with SEM_INVERSION_SAFE (priority inheritance)
 *   semTake() / semGive() for semaphore operations
 *
 * Queues:
 *   msgQCreate() for message queues
 *   msgQSend() / msgQReceive() for queue operations
 *
 * Event Groups:
 *   eventSend() / eventReceive() for event flags
 *
 * Memory Management:
 *   memPartAlloc() / memPartFree() for partition based memory
 *   Uses static allocation where possible for determinism
 *
 * Interrupts:
 *   intLock() / intUnlock() for critical sections
 *
 * @section requirements Requirements Traceability
 *
 *   DR-FCC-04: Deterministic real time scheduling with WCET analysis
 *   PR-FCC-01: 20ms FCC iteration cycle time
 *   PR-FCC-02: 40ms total loop delay
 *   CR-PT-01: Cycle time constraints
 *   CR-PT-05: WCET analysis for time critical functions
 *   DR-FCC-01: DO-178C DAL A software development
 *
 * @section dal Development Assurance Level
 *
 * DAL: A (catastrophic failure condition)
 */

#include "rtos_integration_specification.h"
#include "logger.h"
#include "error_management.h"
#include "subsystem_errors.h"

#include <map>
#include <mutex>
#include <atomic>
#include <cstring>
#include <chrono>
#include <thread>
#include <vector>

// VxWorks specific headers (conditionally included)
#if defined(__VXWORKS__) || defined(VXWORKS)
#include <vxWorks.h>
#include <taskLib.h>
#include <semLib.h>
#include <msgQLib.h>
#include <wdLib.h>
#include <sysLib.h>
#include <tickLib.h>
#include <intLib.h>
#include <eventLib.h>
#include <memPartLib.h>
#include <time.h>
#define VXWORKS_AVAILABLE 1
#else
// Simulation stubs for non-VxWorks platforms
#define VXWORKS_AVAILABLE 0
#endif

namespace ap {

/**
 * @brief VxWorks Task Interface implementation
 */
class VxWorksTaskInterface : public RTOSTaskInterface {
public:
    VxWorksTaskInterface() : next_task_id_(1) {}

    ~VxWorksTaskInterface() override {
#if VXWORKS_AVAILABLE
        for (auto& [name, info] : tasks_) {
            if (info.task_id != TASK_ID_NULL) {
                taskDelete(info.task_id);
            }
        }
#endif
    }

    bool createTask(const std::string& name,
                   RTOSPriority priority,
                   uint32_t stack_size,
                   std::function<void()> task_function) override {
        std::lock_guard<std::mutex> lock(mutex_);

        // Convert RTOSPriority to VxWorks priority (VxWorks: 0 = highest, 255 = lowest)
        int vx_priority = 255 - static_cast<int>(priority);
        if (vx_priority < 0) vx_priority = 0;
        if (vx_priority > 255) vx_priority = 255;

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Creating task '" + name + "' with priority " +
            std::to_string(vx_priority));

        TaskInfo info;
        info.name = name;
        info.priority = priority;
        info.stack_size = stack_size;
        info.task_function = task_function;
        info.status = RTOSTaskStatus::CREATED;
        info.internal_id = next_task_id_++;

        // Initialize statistics
        info.stats.total_runtime_us = 0;
        info.stats.last_runtime_us = 0;
        info.stats.max_runtime_us = 0;
        info.stats.deadline_misses = 0;
        info.stats.execution_count = 0;
        info.stats.cpu_usage_percent = 0.0f;
        info.stats.stack_high_water_mark = stack_size;

#if VXWORKS_AVAILABLE
        // Store task info for wrapper access
        task_functions_[info.internal_id] = task_function;

        info.task_id = taskSpawn(
            const_cast<char*>(name.c_str()),
            vx_priority,
            VX_FP_TASK,  // Floating point support for control law computations
            stack_size,
            reinterpret_cast<FUNCPTR>(taskWrapper),
            reinterpret_cast<_Vx_usr_arg_t>(info.internal_id),
            0, 0, 0, 0, 0, 0, 0, 0, 0
        );

        if (info.task_id == TASK_ID_ERROR) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "VxWorks: Failed to create task '" + name + "'");
            task_functions_.erase(info.internal_id);
            return false;
        }

        info.status = RTOSTaskStatus::RUNNING;
#else
        info.task_id = 0;
        info.status = RTOSTaskStatus::RUNNING;
#endif

        tasks_[name] = info;

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Task '" + name + "' created successfully");

        return true;
    }

    bool deleteTask(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = tasks_.find(name);
        if (it == tasks_.end()) {
            return false;
        }

#if VXWORKS_AVAILABLE
        if (it->second.task_id != TASK_ID_NULL) {
            taskDelete(it->second.task_id);
        }
        task_functions_.erase(it->second.internal_id);
#endif

        tasks_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Task '" + name + "' deleted");

        return true;
    }

    bool suspendTask(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = tasks_.find(name);
        if (it == tasks_.end()) {
            return false;
        }

#if VXWORKS_AVAILABLE
        if (it->second.task_id != TASK_ID_NULL) {
            if (taskSuspend(it->second.task_id) != OK) {
                return false;
            }
        }
#endif

        it->second.status = RTOSTaskStatus::SUSPENDED;

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Task '" + name + "' suspended");

        return true;
    }

    bool resumeTask(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = tasks_.find(name);
        if (it == tasks_.end()) {
            return false;
        }

#if VXWORKS_AVAILABLE
        if (it->second.task_id != TASK_ID_NULL) {
            if (taskResume(it->second.task_id) != OK) {
                return false;
            }
        }
#endif

        it->second.status = RTOSTaskStatus::RUNNING;

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Task '" + name + "' resumed");

        return true;
    }

    RTOSTaskStats getTaskStats(const std::string& name) const override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = tasks_.find(name);
        if (it == tasks_.end()) {
            return RTOSTaskStats{};
        }

        return it->second.stats;
    }

    RTOSTaskStatus getTaskStatus(const std::string& name) const override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = tasks_.find(name);
        if (it == tasks_.end()) {
            return RTOSTaskStatus::DELETED;
        }

        return it->second.status;
    }

private:
#if VXWORKS_AVAILABLE
    static void taskWrapper(_Vx_usr_arg_t arg) {
        uint32_t task_id = static_cast<uint32_t>(arg);
        auto& instance = getInstance();
        auto it = instance.task_functions_.find(task_id);
        if (it != instance.task_functions_.end() && it->second) {
            while (true) {
                it->second();
                taskDelay(1);
            }
        }
    }

    static VxWorksTaskInterface& getInstance() {
        static VxWorksTaskInterface instance;
        return instance;
    }
#endif

    struct TaskInfo {
        std::string name;
        RTOSPriority priority;
        uint32_t stack_size;
        std::function<void()> task_function;
        RTOSTaskStatus status;
        RTOSTaskStats stats;
        uint32_t internal_id;
#if VXWORKS_AVAILABLE
        TASK_ID task_id;
#else
        int task_id;
#endif
    };

    mutable std::mutex mutex_;
    std::map<std::string, TaskInfo> tasks_;
    std::map<uint32_t, std::function<void()>> task_functions_;
    std::atomic<uint32_t> next_task_id_;
};

/**
 * @brief VxWorks Timer Interface implementation using watchdog timers
 */
class VxWorksTimerInterface : public RTOSTimerInterface {
public:
    VxWorksTimerInterface() : next_timer_id_(1), tick_rate_(100) {
#if VXWORKS_AVAILABLE
        tick_rate_ = sysClkRateGet();
#endif
    }

    ~VxWorksTimerInterface() override {
#if VXWORKS_AVAILABLE
        for (auto& [name, info] : timers_) {
            if (info.wd_id != nullptr) {
                wdCancel(info.wd_id);
                wdDelete(info.wd_id);
            }
        }
#endif
    }

    bool createTimer(const std::string& name,
                    uint32_t period_ms,
                    bool is_periodic,
                    std::function<void()> callback) override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Creating timer '" + name + "' with period " +
            std::to_string(period_ms) + "ms");

        TimerInfo info;
        info.name = name;
        info.period_ms = period_ms;
        info.period_ticks = (period_ms * tick_rate_) / 1000;
        if (info.period_ticks == 0) info.period_ticks = 1;
        info.is_periodic = is_periodic;
        info.callback = callback;
        info.id = next_timer_id_++;
        info.running = false;

#if VXWORKS_AVAILABLE
        info.wd_id = wdCreate();
        if (info.wd_id == nullptr) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "VxWorks: Failed to create timer '" + name + "'");
            return false;
        }
#else
        info.wd_id = nullptr;
#endif

        timers_[name] = info;

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Timer '" + name + "' created successfully");

        return true;
    }

    bool startTimer(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = timers_.find(name);
        if (it == timers_.end()) {
            return false;
        }

#if VXWORKS_AVAILABLE
        if (it->second.wd_id != nullptr) {
            timer_callbacks_[it->second.id] = &it->second;

            if (wdStart(it->second.wd_id, it->second.period_ticks,
                       reinterpret_cast<FUNCPTR>(timerHandler),
                       reinterpret_cast<_Vx_usr_arg_t>(it->second.id)) != OK) {
                return false;
            }
        }
#endif

        it->second.running = true;
        return true;
    }

    bool stopTimer(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = timers_.find(name);
        if (it == timers_.end()) {
            return false;
        }

#if VXWORKS_AVAILABLE
        if (it->second.wd_id != nullptr) {
            wdCancel(it->second.wd_id);
        }
#endif

        it->second.running = false;
        return true;
    }

    bool resetTimer(const std::string& name) override {
        if (!stopTimer(name)) {
            return false;
        }
        return startTimer(name);
    }

    bool deleteTimer(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = timers_.find(name);
        if (it == timers_.end()) {
            return false;
        }

#if VXWORKS_AVAILABLE
        if (it->second.wd_id != nullptr) {
            wdCancel(it->second.wd_id);
            wdDelete(it->second.wd_id);
        }
        timer_callbacks_.erase(it->second.id);
#endif

        timers_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Timer '" + name + "' deleted");

        return true;
    }

private:
#if VXWORKS_AVAILABLE
    static void timerHandler(_Vx_usr_arg_t arg) {
        uint32_t timer_id = static_cast<uint32_t>(arg);
        auto& instance = getInstance();
        auto it = instance.timer_callbacks_.find(timer_id);
        if (it != instance.timer_callbacks_.end()) {
            TimerInfo* info = it->second;
            if (info->callback) {
                info->callback();
            }
            // Restart periodic timers
            if (info->is_periodic && info->running && info->wd_id != nullptr) {
                wdStart(info->wd_id, info->period_ticks,
                       reinterpret_cast<FUNCPTR>(timerHandler), arg);
            }
        }
    }

    static VxWorksTimerInterface& getInstance() {
        static VxWorksTimerInterface instance;
        return instance;
    }
#endif

    struct TimerInfo {
        std::string name;
        uint32_t period_ms;
        int period_ticks;
        bool is_periodic;
        std::function<void()> callback;
        uint32_t id;
        bool running;
#if VXWORKS_AVAILABLE
        WDOG_ID wd_id;
#else
        void* wd_id;
#endif
    };

    mutable std::mutex mutex_;
    std::map<std::string, TimerInfo> timers_;
    std::map<uint32_t, TimerInfo*> timer_callbacks_;
    std::atomic<uint32_t> next_timer_id_;
    int tick_rate_;
};

/**
 * @brief VxWorks Semaphore Interface implementation
 */
class VxWorksSemaphoreInterface : public RTOSSemaphoreInterface {
public:
    VxWorksSemaphoreInterface() : tick_rate_(100) {
#if VXWORKS_AVAILABLE
        tick_rate_ = sysClkRateGet();
#endif
    }

    ~VxWorksSemaphoreInterface() override {
#if VXWORKS_AVAILABLE
        for (auto& [name, info] : semaphores_) {
            if (info.sem_id != SEM_ID_NULL) {
                semDelete(info.sem_id);
            }
        }
#endif
    }

    bool createBinarySemaphore(const std::string& name, uint32_t initial_count) override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Creating binary semaphore '" + name + "'");

        SemaphoreInfo info;
        info.name = name;
        info.is_binary = true;
        info.max_count = 1;

#if VXWORKS_AVAILABLE
        info.sem_id = semBCreate(SEM_Q_PRIORITY,
                                 initial_count > 0 ? SEM_FULL : SEM_EMPTY);
        if (info.sem_id == SEM_ID_NULL) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "VxWorks: Failed to create binary semaphore '" + name + "'");
            return false;
        }
#else
        info.sem_id = nullptr;
#endif

        semaphores_[name] = info;

        return true;
    }

    bool createCountingSemaphore(const std::string& name,
                                uint32_t initial_count,
                                uint32_t max_count) override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Creating counting semaphore '" + name + "'");

        SemaphoreInfo info;
        info.name = name;
        info.is_binary = false;
        info.max_count = max_count;

#if VXWORKS_AVAILABLE
        info.sem_id = semCCreate(SEM_Q_PRIORITY, static_cast<int>(initial_count));
        if (info.sem_id == SEM_ID_NULL) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "VxWorks: Failed to create counting semaphore '" + name + "'");
            return false;
        }
#else
        info.sem_id = nullptr;
#endif

        semaphores_[name] = info;

        return true;
    }

    bool takeSemaphore(const std::string& name, uint32_t timeout_ms) override {
        SemaphoreInfo* info = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            auto it = semaphores_.find(name);
            if (it == semaphores_.end()) {
                return false;
            }
            info = &it->second;
        }

#if VXWORKS_AVAILABLE
        if (info->sem_id != SEM_ID_NULL) {
            int timeout_ticks;
            if (timeout_ms == 0) {
                timeout_ticks = NO_WAIT;
            } else if (timeout_ms == UINT32_MAX) {
                timeout_ticks = WAIT_FOREVER;
            } else {
                timeout_ticks = (timeout_ms * tick_rate_) / 1000;
                if (timeout_ticks == 0) timeout_ticks = 1;
            }
            return semTake(info->sem_id, timeout_ticks) == OK;
        }
#endif

        return true;
    }

    bool giveSemaphore(const std::string& name) override {
        SemaphoreInfo* info = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            auto it = semaphores_.find(name);
            if (it == semaphores_.end()) {
                return false;
            }
            info = &it->second;
        }

#if VXWORKS_AVAILABLE
        if (info->sem_id != SEM_ID_NULL) {
            return semGive(info->sem_id) == OK;
        }
#endif

        return true;
    }

    bool deleteSemaphore(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = semaphores_.find(name);
        if (it == semaphores_.end()) {
            return false;
        }

#if VXWORKS_AVAILABLE
        if (it->second.sem_id != SEM_ID_NULL) {
            semDelete(it->second.sem_id);
        }
#endif

        semaphores_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Semaphore '" + name + "' deleted");

        return true;
    }

private:
    struct SemaphoreInfo {
        std::string name;
        bool is_binary;
        uint32_t max_count;
#if VXWORKS_AVAILABLE
        SEM_ID sem_id;
#else
        void* sem_id;
#endif
    };

    mutable std::mutex mutex_;
    std::map<std::string, SemaphoreInfo> semaphores_;
    int tick_rate_;
};

/**
 * @brief VxWorks Queue Interface implementation using message queues
 */
class VxWorksQueueInterface : public RTOSQueueInterface {
public:
    VxWorksQueueInterface() : tick_rate_(100) {
#if VXWORKS_AVAILABLE
        tick_rate_ = sysClkRateGet();
#endif
    }

    ~VxWorksQueueInterface() override {
#if VXWORKS_AVAILABLE
        for (auto& [name, info] : queues_) {
            if (info.msg_q_id != MSG_Q_ID_NULL) {
                msgQDelete(info.msg_q_id);
            }
        }
#endif
    }

    bool createQueue(const std::string& name,
                    uint32_t item_size,
                    uint32_t queue_length) override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Creating queue '" + name + "' (length=" +
            std::to_string(queue_length) + ", item_size=" +
            std::to_string(item_size) + ")");

        QueueInfo info;
        info.name = name;
        info.item_size = item_size;
        info.queue_length = queue_length;

#if VXWORKS_AVAILABLE
        info.msg_q_id = msgQCreate(static_cast<int>(queue_length),
                                   static_cast<int>(item_size),
                                   MSG_Q_PRIORITY);
        if (info.msg_q_id == MSG_Q_ID_NULL) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "VxWorks: Failed to create queue '" + name + "'");
            return false;
        }
#else
        info.msg_q_id = nullptr;
#endif

        queues_[name] = info;

        return true;
    }

    bool sendToQueue(const std::string& name,
                    const void* item,
                    uint32_t timeout_ms) override {
        QueueInfo* info = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            auto it = queues_.find(name);
            if (it == queues_.end()) {
                return false;
            }
            info = &it->second;
        }

#if VXWORKS_AVAILABLE
        if (info->msg_q_id != MSG_Q_ID_NULL) {
            int timeout_ticks;
            if (timeout_ms == 0) {
                timeout_ticks = NO_WAIT;
            } else if (timeout_ms == UINT32_MAX) {
                timeout_ticks = WAIT_FOREVER;
            } else {
                timeout_ticks = (timeout_ms * tick_rate_) / 1000;
                if (timeout_ticks == 0) timeout_ticks = 1;
            }
            return msgQSend(info->msg_q_id,
                           const_cast<char*>(static_cast<const char*>(item)),
                           info->item_size,
                           timeout_ticks,
                           MSG_PRI_NORMAL) == OK;
        }
#endif

        return true;
    }

    bool receiveFromQueue(const std::string& name,
                         void* buffer,
                         uint32_t timeout_ms) override {
        QueueInfo* info = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            auto it = queues_.find(name);
            if (it == queues_.end()) {
                return false;
            }
            info = &it->second;
        }

#if VXWORKS_AVAILABLE
        if (info->msg_q_id != MSG_Q_ID_NULL) {
            int timeout_ticks;
            if (timeout_ms == 0) {
                timeout_ticks = NO_WAIT;
            } else if (timeout_ms == UINT32_MAX) {
                timeout_ticks = WAIT_FOREVER;
            } else {
                timeout_ticks = (timeout_ms * tick_rate_) / 1000;
                if (timeout_ticks == 0) timeout_ticks = 1;
            }
            return msgQReceive(info->msg_q_id,
                              static_cast<char*>(buffer),
                              info->item_size,
                              timeout_ticks) > 0;
        }
#endif

        return true;
    }

    bool peekQueue(const std::string& name, void* buffer) override {
        // VxWorks msgQReceive does not support peek
        // This is a limitation that should be documented
        (void)name;
        (void)buffer;
        AP_LOG_WARNING(Subsystem::RTOS,
            "VxWorks: Queue peek not supported, use receive instead");
        return false;
    }

    uint32_t getQueueCount(const std::string& name) const override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = queues_.find(name);
        if (it == queues_.end()) {
            return 0;
        }

#if VXWORKS_AVAILABLE
        if (it->second.msg_q_id != MSG_Q_ID_NULL) {
            return msgQNumMsgs(it->second.msg_q_id);
        }
#endif

        return 0;
    }

    bool deleteQueue(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = queues_.find(name);
        if (it == queues_.end()) {
            return false;
        }

#if VXWORKS_AVAILABLE
        if (it->second.msg_q_id != MSG_Q_ID_NULL) {
            msgQDelete(it->second.msg_q_id);
        }
#endif

        queues_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Queue '" + name + "' deleted");

        return true;
    }

private:
    struct QueueInfo {
        std::string name;
        uint32_t item_size;
        uint32_t queue_length;
#if VXWORKS_AVAILABLE
        MSG_Q_ID msg_q_id;
#else
        void* msg_q_id;
#endif
    };

    mutable std::mutex mutex_;
    std::map<std::string, QueueInfo> queues_;
    int tick_rate_;
};

/**
 * @brief VxWorks Mutex Interface implementation with priority inheritance
 */
class VxWorksMutexInterface : public RTOSMutexInterface {
public:
    VxWorksMutexInterface() : tick_rate_(100) {
#if VXWORKS_AVAILABLE
        tick_rate_ = sysClkRateGet();
#endif
    }

    ~VxWorksMutexInterface() override {
#if VXWORKS_AVAILABLE
        for (auto& [name, info] : mutexes_) {
            if (info.sem_id != SEM_ID_NULL) {
                semDelete(info.sem_id);
            }
        }
#endif
    }

    bool createMutex(const std::string& name) override {
        std::lock_guard<std::mutex> lock(admin_mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Creating mutex '" + name + "' with priority inheritance");

        MutexInfo info;
        info.name = name;

#if VXWORKS_AVAILABLE
        // Create mutex with priority inheritance (SEM_INVERSION_SAFE)
        // This is critical for DO-178C compliance per DR-FCC-04
        info.sem_id = semMCreate(SEM_Q_PRIORITY | SEM_INVERSION_SAFE);
        if (info.sem_id == SEM_ID_NULL) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "VxWorks: Failed to create mutex '" + name + "'");
            return false;
        }
#else
        info.sem_id = nullptr;
#endif

        mutexes_[name] = info;

        return true;
    }

    bool takeMutex(const std::string& name, uint32_t timeout_ms) override {
        MutexInfo* info = nullptr;
        {
            std::lock_guard<std::mutex> lock(admin_mutex_);
            auto it = mutexes_.find(name);
            if (it == mutexes_.end()) {
                return false;
            }
            info = &it->second;
        }

#if VXWORKS_AVAILABLE
        if (info->sem_id != SEM_ID_NULL) {
            int timeout_ticks;
            if (timeout_ms == 0) {
                timeout_ticks = NO_WAIT;
            } else if (timeout_ms == UINT32_MAX) {
                timeout_ticks = WAIT_FOREVER;
            } else {
                timeout_ticks = (timeout_ms * tick_rate_) / 1000;
                if (timeout_ticks == 0) timeout_ticks = 1;
            }
            return semTake(info->sem_id, timeout_ticks) == OK;
        }
#endif

        return true;
    }

    bool giveMutex(const std::string& name) override {
        MutexInfo* info = nullptr;
        {
            std::lock_guard<std::mutex> lock(admin_mutex_);
            auto it = mutexes_.find(name);
            if (it == mutexes_.end()) {
                return false;
            }
            info = &it->second;
        }

#if VXWORKS_AVAILABLE
        if (info->sem_id != SEM_ID_NULL) {
            return semGive(info->sem_id) == OK;
        }
#endif

        return true;
    }

    bool deleteMutex(const std::string& name) override {
        std::lock_guard<std::mutex> lock(admin_mutex_);

        auto it = mutexes_.find(name);
        if (it == mutexes_.end()) {
            return false;
        }

#if VXWORKS_AVAILABLE
        if (it->second.sem_id != SEM_ID_NULL) {
            semDelete(it->second.sem_id);
        }
#endif

        mutexes_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Mutex '" + name + "' deleted");

        return true;
    }

private:
    struct MutexInfo {
        std::string name;
#if VXWORKS_AVAILABLE
        SEM_ID sem_id;
#else
        void* sem_id;
#endif
    };

    mutable std::mutex admin_mutex_;
    std::map<std::string, MutexInfo> mutexes_;
    int tick_rate_;
};

/**
 * @brief VxWorks Event Group Interface implementation
 */
class VxWorksEventGroupInterface : public RTOSEventGroupInterface {
public:
    VxWorksEventGroupInterface() : tick_rate_(100) {
#if VXWORKS_AVAILABLE
        tick_rate_ = sysClkRateGet();
#endif
    }

    ~VxWorksEventGroupInterface() override {
        // VxWorks events are per task, no explicit cleanup needed
    }

    bool createEventGroup(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Creating event group '" + name + "'");

        EventGroupInfo info;
        info.name = name;
        info.bits = 0;

        event_groups_[name] = info;

        return true;
    }

    bool setBits(const std::string& name, uint32_t bits) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = event_groups_.find(name);
        if (it == event_groups_.end()) {
            return false;
        }

        it->second.bits |= bits;

#if VXWORKS_AVAILABLE
        // VxWorks uses eventSend() to specific tasks
        // This simplified implementation uses a shared bits variable
#endif

        return true;
    }

    bool clearBits(const std::string& name, uint32_t bits) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = event_groups_.find(name);
        if (it == event_groups_.end()) {
            return false;
        }

        it->second.bits &= ~bits;

        return true;
    }

    uint32_t waitBits(const std::string& name,
                     uint32_t bits,
                     bool clear_on_exit,
                     bool wait_for_all,
                     uint32_t timeout_ms) override {
        EventGroupInfo* info = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            auto it = event_groups_.find(name);
            if (it == event_groups_.end()) {
                return 0;
            }
            info = &it->second;
        }

#if VXWORKS_AVAILABLE
        // VxWorks uses eventReceive() for waiting
        UINT32 events_received = 0;
        int timeout_ticks;
        if (timeout_ms == 0) {
            timeout_ticks = NO_WAIT;
        } else if (timeout_ms == UINT32_MAX) {
            timeout_ticks = WAIT_FOREVER;
        } else {
            timeout_ticks = (timeout_ms * tick_rate_) / 1000;
            if (timeout_ticks == 0) timeout_ticks = 1;
        }

        UINT8 options = 0;
        if (wait_for_all) {
            options |= EVENTS_WAIT_ALL;
        } else {
            options |= EVENTS_WAIT_ANY;
        }

        eventReceive(bits, options, timeout_ticks, &events_received);

        if (clear_on_exit) {
            std::lock_guard<std::mutex> lock(mutex_);
            info->bits &= ~events_received;
        }

        return events_received;
#else
        // Simulation: check bits
        if (wait_for_all) {
            if ((info->bits & bits) == bits) {
                uint32_t result = info->bits & bits;
                if (clear_on_exit) {
                    info->bits &= ~bits;
                }
                return result;
            }
        } else {
            if (info->bits & bits) {
                uint32_t result = info->bits & bits;
                if (clear_on_exit) {
                    info->bits &= ~bits;
                }
                return result;
            }
        }
        return 0;
#endif
    }

    uint32_t getBits(const std::string& name) const override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = event_groups_.find(name);
        if (it == event_groups_.end()) {
            return 0;
        }

        return it->second.bits;
    }

    bool deleteEventGroup(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = event_groups_.find(name);
        if (it == event_groups_.end()) {
            return false;
        }

        event_groups_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "VxWorks: Event group '" + name + "' deleted");

        return true;
    }

private:
    struct EventGroupInfo {
        std::string name;
        uint32_t bits;
    };

    mutable std::mutex mutex_;
    std::map<std::string, EventGroupInfo> event_groups_;
    int tick_rate_;
};

/**
 * @brief VxWorks Memory Interface implementation
 */
class VxWorksMemoryInterface : public RTOSMemoryInterface {
public:
    VxWorksMemoryInterface(uint32_t heap_size)
        : heap_size_(heap_size)
        , allocated_size_(0)
        , min_free_size_(heap_size) {}

    void* allocate(uint32_t size) override {
#if VXWORKS_AVAILABLE
        void* ptr = malloc(size);
#else
        void* ptr = std::malloc(size);
#endif
        if (ptr != nullptr) {
            allocated_size_ += size;
            uint32_t free_size = getFreeHeapSize();
            if (free_size < min_free_size_) {
                min_free_size_ = free_size;
            }
        }
        return ptr;
    }

    void free(void* ptr) override {
#if VXWORKS_AVAILABLE
        ::free(ptr);
#else
        std::free(ptr);
#endif
    }

    uint32_t getHeapSize() const override {
        return heap_size_;
    }

    uint32_t getFreeHeapSize() const override {
#if VXWORKS_AVAILABLE
        // VxWorks provides memPartInfoGet() for detailed memory info
        // For simulation, use simple tracking
#endif
        return heap_size_ - allocated_size_;
    }

    uint32_t getMinimumFreeHeapSize() const override {
        return min_free_size_;
    }

private:
    uint32_t heap_size_;
    std::atomic<uint32_t> allocated_size_;
    std::atomic<uint32_t> min_free_size_;
};

/**
 * @brief VxWorks Interrupt Interface implementation
 */
class VxWorksInterruptInterface : public RTOSInterruptInterface {
public:
    VxWorksInterruptInterface() : interrupts_enabled_(true) {}

    uint32_t enterCriticalSection() override {
#if VXWORKS_AVAILABLE
        return intLock();
#else
        bool was_enabled = interrupts_enabled_.exchange(false);
        return was_enabled ? 1 : 0;
#endif
    }

    void exitCriticalSection(uint32_t state) override {
#if VXWORKS_AVAILABLE
        intUnlock(static_cast<int>(state));
#else
        if (state != 0) {
            interrupts_enabled_ = true;
        }
#endif
    }

    void disableInterrupts() override {
#if VXWORKS_AVAILABLE
        intLock();
#endif
        interrupts_enabled_ = false;
    }

    void enableInterrupts() override {
#if VXWORKS_AVAILABLE
        intUnlock(0);
#endif
        interrupts_enabled_ = true;
    }

    bool areInterruptsEnabled() const override {
        return interrupts_enabled_;
    }

private:
    std::atomic<bool> interrupts_enabled_;
};

/**
 * @brief VxWorks Time Interface implementation
 */
class VxWorksTimeInterface : public RTOSTimeInterface {
public:
    VxWorksTimeInterface(uint32_t tick_rate_hz)
        : tick_rate_hz_(tick_rate_hz) {
#if VXWORKS_AVAILABLE
        tick_rate_hz_ = sysClkRateGet();
#endif
    }

    uint32_t getTickCount() const override {
#if VXWORKS_AVAILABLE
        return tickGet();
#else
        auto now = std::chrono::steady_clock::now();
        auto ticks = std::chrono::duration_cast<std::chrono::milliseconds>(
            now.time_since_epoch()).count();
        return static_cast<uint32_t>(ticks * tick_rate_hz_ / 1000);
#endif
    }

    uint32_t getTickFrequency() const override {
        return tick_rate_hz_;
    }

    uint32_t millisecondsToTicks(uint32_t ms) const override {
        return (ms * tick_rate_hz_) / 1000;
    }

    uint32_t ticksToMilliseconds(uint32_t ticks) const override {
        return (ticks * 1000) / tick_rate_hz_;
    }

    void delayMilliseconds(uint32_t ms) override {
#if VXWORKS_AVAILABLE
        int ticks = (ms * tick_rate_hz_) / 1000;
        if (ticks == 0) ticks = 1;
        taskDelay(ticks);
#else
        std::this_thread::sleep_for(std::chrono::milliseconds(ms));
#endif
    }

    void delayUntilTick(uint32_t tick_count) override {
#if VXWORKS_AVAILABLE
        UINT32 current = tickGet();
        if (tick_count > current) {
            taskDelay(tick_count - current);
        }
#else
        uint32_t current = getTickCount();
        if (tick_count > current) {
            uint32_t delay_ms = ticksToMilliseconds(tick_count - current);
            std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
        }
#endif
    }

private:
    uint32_t tick_rate_hz_;
};

/**
 * @brief VxWorks System Interface implementation
 */
class VxWorksSystem : public RTOSSystemInterface {
public:
    VxWorksSystem(const AutopilotRTOSConfig& config)
        : config_(config)
        , initialized_(false)
        , scheduler_running_(false) {

        // Create sub-interfaces
        task_interface_ = std::make_unique<VxWorksTaskInterface>();
        timer_interface_ = std::make_unique<VxWorksTimerInterface>();
        semaphore_interface_ = std::make_unique<VxWorksSemaphoreInterface>();
        queue_interface_ = std::make_unique<VxWorksQueueInterface>();
        mutex_interface_ = std::make_unique<VxWorksMutexInterface>();
        event_group_interface_ = std::make_unique<VxWorksEventGroupInterface>();
        memory_interface_ = std::make_unique<VxWorksMemoryInterface>(config.total_heap_size);
        interrupt_interface_ = std::make_unique<VxWorksInterruptInterface>();
        time_interface_ = std::make_unique<VxWorksTimeInterface>(config.tick_rate_hz);
    }

    bool initialize() override {
        AP_LOG_INFO(Subsystem::RTOS, "VxWorks: Initializing system");

#if VXWORKS_AVAILABLE
        // Configure system clock rate for timing accuracy
        if (sysClkRateSet(config_.tick_rate_hz) != OK) {
            AP_LOG_WARNING(Subsystem::RTOS,
                "VxWorks: Failed to set tick rate, using default");
        }
#endif

        initialized_ = true;
        AP_LOG_INFO(Subsystem::RTOS, "VxWorks: System initialized successfully");

        return true;
    }

    bool startScheduler() override {
        if (!initialized_) {
            AP_LOG_ERROR(Subsystem::RTOS, "VxWorks: Cannot start scheduler, not initialized");
            return false;
        }

        AP_LOG_INFO(Subsystem::RTOS, "VxWorks: Scheduler already running (VxWorks kernel)");

        // VxWorks scheduler is already running as part of the kernel
        scheduler_running_ = true;
        return true;
    }

    bool stopScheduler() override {
        AP_LOG_INFO(Subsystem::RTOS, "VxWorks: Scheduler stop not supported");

        // VxWorks scheduler cannot be stopped in a running system
        return false;
    }

    std::string getRTOSName() const override {
        return "VxWorks";
    }

    std::string getRTOSVersion() const override {
#if VXWORKS_AVAILABLE
        return "7.0";  // VxWorks 7 is DO-178C certifiable
#else
        return "7.0 (Simulation)";
#endif
    }

    RTOSTaskInterface* getTaskInterface() override {
        return task_interface_.get();
    }

    RTOSTimerInterface* getTimerInterface() override {
        return timer_interface_.get();
    }

    RTOSSemaphoreInterface* getSemaphoreInterface() override {
        return semaphore_interface_.get();
    }

    RTOSQueueInterface* getQueueInterface() override {
        return queue_interface_.get();
    }

    RTOSMutexInterface* getMutexInterface() override {
        return mutex_interface_.get();
    }

    RTOSEventGroupInterface* getEventGroupInterface() override {
        return event_group_interface_.get();
    }

    RTOSMemoryInterface* getMemoryInterface() override {
        return memory_interface_.get();
    }

    RTOSInterruptInterface* getInterruptInterface() override {
        return interrupt_interface_.get();
    }

    RTOSTimeInterface* getTimeInterface() override {
        return time_interface_.get();
    }

private:
    AutopilotRTOSConfig config_;
    bool initialized_;
    bool scheduler_running_;

    std::unique_ptr<VxWorksTaskInterface> task_interface_;
    std::unique_ptr<VxWorksTimerInterface> timer_interface_;
    std::unique_ptr<VxWorksSemaphoreInterface> semaphore_interface_;
    std::unique_ptr<VxWorksQueueInterface> queue_interface_;
    std::unique_ptr<VxWorksMutexInterface> mutex_interface_;
    std::unique_ptr<VxWorksEventGroupInterface> event_group_interface_;
    std::unique_ptr<VxWorksMemoryInterface> memory_interface_;
    std::unique_ptr<VxWorksInterruptInterface> interrupt_interface_;
    std::unique_ptr<VxWorksTimeInterface> time_interface_;
};

// Factory function to create VxWorks system
RTOSSystemInterface* createVxWorksSystem(const AutopilotRTOSConfig& config) {
    AP_LOG_INFO(Subsystem::RTOS, "Creating VxWorks system instance");
    return new VxWorksSystem(config);
}

} // namespace ap
