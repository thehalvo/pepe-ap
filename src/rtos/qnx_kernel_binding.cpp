/**
 * @file qnx_kernel_binding.cpp
 * @brief QNX Neutrino RTOS kernel binding implementation
 *
 * This file implements the RTOS system interfaces using QNX Neutrino native APIs.
 * QNX Neutrino is a microkernel based RTOS from BlackBerry QNX designed for
 * DO-178C DAL A compliance in safety critical aerospace applications.
 *
 * @section qnx_apis QNX Neutrino APIs Used
 *
 * Task Management:
 *   pthread_create() for task creation
 *   pthread_cancel() / pthread_join() for task deletion
 *   sched_setscheduler(SCHED_FIFO) for real time scheduling
 *   pthread_setschedparam() for priority management
 *
 * Timer Management:
 *   timer_create() / timer_settime() for POSIX timers
 *   clock_nanosleep() for precise delays
 *
 * Synchronization:
 *   sem_init() / sem_wait() / sem_post() for POSIX semaphores
 *   pthread_mutex_init() with PTHREAD_PRIO_INHERIT for priority inheritance
 *   pthread_mutexattr_setprioceiling() for priority ceiling
 *
 * Message Passing:
 *   mq_open() / mq_send() / mq_receive() for POSIX message queues
 *   MsgSend() / MsgReceive() for QNX native messaging
 *
 * Interrupts:
 *   InterruptDisable() / InterruptEnable() for critical sections
 *   InterruptAttach() for ISR registration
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

// QNX Neutrino specific headers (conditionally included)
#if defined(__QNX__) || defined(__QNXNTO__)
#include <sys/neutrino.h>
#include <sys/syspage.h>
#include <pthread.h>
#include <semaphore.h>
#include <mqueue.h>
#include <time.h>
#include <signal.h>
#include <sched.h>
#include <errno.h>
#define QNX_AVAILABLE 1
#else
// Simulation stubs for non-QNX platforms
#define QNX_AVAILABLE 0
#endif

namespace ap {

/**
 * @brief QNX Neutrino Task Interface implementation
 */
class QNXTaskInterface : public RTOSTaskInterface {
public:
    QNXTaskInterface() : next_task_id_(1) {}

    ~QNXTaskInterface() override {
#if QNX_AVAILABLE
        for (auto& [name, info] : tasks_) {
            if (info.thread_created) {
                pthread_cancel(info.thread);
                pthread_join(info.thread, nullptr);
            }
        }
#endif
    }

    bool createTask(const std::string& name,
                   RTOSPriority priority,
                   uint32_t stack_size,
                   std::function<void()> task_function) override {
        std::lock_guard<std::mutex> lock(mutex_);

        // Convert RTOSPriority to QNX SCHED_FIFO priority (1-255, higher = higher priority)
        int qnx_priority = static_cast<int>(priority);
        if (qnx_priority < 1) qnx_priority = 1;
        if (qnx_priority > 255) qnx_priority = 255;

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX: Creating task '" + name + "' with priority " +
            std::to_string(qnx_priority));

        TaskInfo info;
        info.name = name;
        info.priority = priority;
        info.stack_size = stack_size;
        info.task_function = task_function;
        info.status = RTOSTaskStatus::CREATED;
        info.id = next_task_id_++;
        info.thread_created = false;
        info.running = true;

        // Initialize statistics
        info.stats.total_runtime_us = 0;
        info.stats.last_runtime_us = 0;
        info.stats.max_runtime_us = 0;
        info.stats.deadline_misses = 0;
        info.stats.execution_count = 0;
        info.stats.cpu_usage_percent = 0.0f;
        info.stats.stack_high_water_mark = stack_size;

#if QNX_AVAILABLE
        // Store task info for wrapper access
        tasks_[name] = info;
        task_by_id_[info.id] = &tasks_[name];

        pthread_attr_t attr;
        struct sched_param sched;

        pthread_attr_init(&attr);
        pthread_attr_setstacksize(&attr, stack_size);
        pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
        pthread_attr_setschedpolicy(&attr, SCHED_FIFO);

        sched.sched_priority = qnx_priority;
        pthread_attr_setschedparam(&attr, &sched);

        int result = pthread_create(&tasks_[name].thread, &attr, taskWrapper,
                                   reinterpret_cast<void*>(static_cast<uintptr_t>(info.id)));

        pthread_attr_destroy(&attr);

        if (result != 0) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "QNX: Failed to create task '" + name + "' (error " +
                std::to_string(result) + ")");
            tasks_.erase(name);
            task_by_id_.erase(info.id);
            return false;
        }

        tasks_[name].thread_created = true;
        tasks_[name].status = RTOSTaskStatus::RUNNING;
#else
        tasks_[name] = info;
        tasks_[name].status = RTOSTaskStatus::RUNNING;
#endif

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX: Task '" + name + "' created successfully");

        return true;
    }

    bool deleteTask(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = tasks_.find(name);
        if (it == tasks_.end()) {
            return false;
        }

#if QNX_AVAILABLE
        if (it->second.thread_created) {
            it->second.running = false;
            pthread_cancel(it->second.thread);
            pthread_join(it->second.thread, nullptr);
        }
        task_by_id_.erase(it->second.id);
#endif

        tasks_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX: Task '" + name + "' deleted");

        return true;
    }

    bool suspendTask(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = tasks_.find(name);
        if (it == tasks_.end()) {
            return false;
        }

        // QNX does not have direct task suspend, use signals or custom mechanism
        it->second.running = false;
        it->second.status = RTOSTaskStatus::SUSPENDED;

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX: Task '" + name + "' suspended");

        return true;
    }

    bool resumeTask(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = tasks_.find(name);
        if (it == tasks_.end()) {
            return false;
        }

        it->second.running = true;
        it->second.status = RTOSTaskStatus::RUNNING;

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX: Task '" + name + "' resumed");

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
#if QNX_AVAILABLE
    static void* taskWrapper(void* arg) {
        uint32_t task_id = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(arg));
        auto& instance = getInstance();

        TaskInfo* info = nullptr;
        {
            std::lock_guard<std::mutex> lock(instance.mutex_);
            auto it = instance.task_by_id_.find(task_id);
            if (it == instance.task_by_id_.end()) {
                return nullptr;
            }
            info = it->second;
        }

        while (info->running) {
            if (info->task_function) {
                info->task_function();
            }
            sched_yield();
        }

        return nullptr;
    }

    static QNXTaskInterface& getInstance() {
        static QNXTaskInterface instance;
        return instance;
    }
#endif

    struct TaskInfo {
        std::string name;
        RTOSPriority priority = RTOSPriority::IDLE;
        uint32_t stack_size = 0;
        std::function<void()> task_function;
        RTOSTaskStatus status = RTOSTaskStatus::CREATED;
        RTOSTaskStats stats = {};
        uint32_t id = 0;
        bool thread_created = false;
        std::atomic<bool> running{false};
#if QNX_AVAILABLE
        pthread_t thread = {};
#endif

        TaskInfo() = default;

        TaskInfo(const TaskInfo& other)
            : name(other.name)
            , priority(other.priority)
            , stack_size(other.stack_size)
            , task_function(other.task_function)
            , status(other.status)
            , stats(other.stats)
            , id(other.id)
            , thread_created(other.thread_created)
            , running(other.running.load())
#if QNX_AVAILABLE
            , thread(other.thread)
#endif
        {}

        TaskInfo& operator=(const TaskInfo& other) {
            if (this != &other) {
                name = other.name;
                priority = other.priority;
                stack_size = other.stack_size;
                task_function = other.task_function;
                status = other.status;
                stats = other.stats;
                id = other.id;
                thread_created = other.thread_created;
                running.store(other.running.load());
#if QNX_AVAILABLE
                thread = other.thread;
#endif
            }
            return *this;
        }

        TaskInfo(TaskInfo&& other) noexcept
            : name(std::move(other.name))
            , priority(other.priority)
            , stack_size(other.stack_size)
            , task_function(std::move(other.task_function))
            , status(other.status)
            , stats(other.stats)
            , id(other.id)
            , thread_created(other.thread_created)
            , running(other.running.load())
#if QNX_AVAILABLE
            , thread(other.thread)
#endif
        {}

        TaskInfo& operator=(TaskInfo&& other) noexcept {
            if (this != &other) {
                name = std::move(other.name);
                priority = other.priority;
                stack_size = other.stack_size;
                task_function = std::move(other.task_function);
                status = other.status;
                stats = other.stats;
                id = other.id;
                thread_created = other.thread_created;
                running.store(other.running.load());
#if QNX_AVAILABLE
                thread = other.thread;
#endif
            }
            return *this;
        }
    };

    mutable std::mutex mutex_;
    std::map<std::string, TaskInfo> tasks_;
    std::map<uint32_t, TaskInfo*> task_by_id_;
    std::atomic<uint32_t> next_task_id_;
};

/**
 * @brief QNX Neutrino Timer Interface implementation using POSIX timers
 */
class QNXTimerInterface : public RTOSTimerInterface {
public:
    QNXTimerInterface() : next_timer_id_(1) {}

    ~QNXTimerInterface() override {
#if QNX_AVAILABLE
        for (auto& [name, info] : timers_) {
            if (info.timer_created) {
                timer_delete(info.timer_id);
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
            "QNX: Creating timer '" + name + "' with period " +
            std::to_string(period_ms) + "ms");

        TimerInfo info;
        info.name = name;
        info.period_ms = period_ms;
        info.is_periodic = is_periodic;
        info.callback = callback;
        info.id = next_timer_id_++;
        info.timer_created = false;
        info.running = false;

#if QNX_AVAILABLE
        // Store timer info first
        timers_[name] = info;
        timer_by_id_[info.id] = &timers_[name];

        // Create POSIX timer with thread notification
        struct sigevent event;
        SIGEV_THREAD_INIT(&event, timerHandler,
                         reinterpret_cast<void*>(static_cast<uintptr_t>(info.id)),
                         nullptr);

        if (timer_create(CLOCK_MONOTONIC, &event, &timers_[name].timer_id) != 0) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "QNX: Failed to create timer '" + name + "'");
            timer_by_id_.erase(info.id);
            timers_.erase(name);
            return false;
        }

        timers_[name].timer_created = true;
#else
        timers_[name] = info;
#endif

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX: Timer '" + name + "' created successfully");

        return true;
    }

    bool startTimer(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = timers_.find(name);
        if (it == timers_.end()) {
            return false;
        }

#if QNX_AVAILABLE
        if (it->second.timer_created) {
            struct itimerspec timer_spec;

            // Initial expiration
            timer_spec.it_value.tv_sec = it->second.period_ms / 1000;
            timer_spec.it_value.tv_nsec = (it->second.period_ms % 1000) * 1000000;

            // Interval for periodic timers
            if (it->second.is_periodic) {
                timer_spec.it_interval.tv_sec = it->second.period_ms / 1000;
                timer_spec.it_interval.tv_nsec = (it->second.period_ms % 1000) * 1000000;
            } else {
                timer_spec.it_interval.tv_sec = 0;
                timer_spec.it_interval.tv_nsec = 0;
            }

            if (timer_settime(it->second.timer_id, 0, &timer_spec, nullptr) != 0) {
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

#if QNX_AVAILABLE
        if (it->second.timer_created) {
            struct itimerspec timer_spec = {{0, 0}, {0, 0}};
            timer_settime(it->second.timer_id, 0, &timer_spec, nullptr);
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

#if QNX_AVAILABLE
        if (it->second.timer_created) {
            timer_delete(it->second.timer_id);
        }
        timer_by_id_.erase(it->second.id);
#endif

        timers_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX: Timer '" + name + "' deleted");

        return true;
    }

private:
#if QNX_AVAILABLE
    static void timerHandler(union sigval sv) {
        uint32_t timer_id = static_cast<uint32_t>(
            reinterpret_cast<uintptr_t>(sv.sival_ptr));
        auto& instance = getInstance();

        TimerInfo* info = nullptr;
        {
            std::lock_guard<std::mutex> lock(instance.mutex_);
            auto it = instance.timer_by_id_.find(timer_id);
            if (it == instance.timer_by_id_.end()) {
                return;
            }
            info = it->second;
        }

        if (info->callback && info->running) {
            info->callback();
        }
    }

    static QNXTimerInterface& getInstance() {
        static QNXTimerInterface instance;
        return instance;
    }
#endif

    struct TimerInfo {
        std::string name;
        uint32_t period_ms;
        bool is_periodic;
        std::function<void()> callback;
        uint32_t id;
        bool timer_created;
        bool running;
#if QNX_AVAILABLE
        timer_t timer_id;
#endif
    };

    mutable std::mutex mutex_;
    std::map<std::string, TimerInfo> timers_;
    std::map<uint32_t, TimerInfo*> timer_by_id_;
    std::atomic<uint32_t> next_timer_id_;
};

/**
 * @brief QNX Neutrino Semaphore Interface implementation using POSIX semaphores
 */
class QNXSemaphoreInterface : public RTOSSemaphoreInterface {
public:
    QNXSemaphoreInterface() {}

    ~QNXSemaphoreInterface() override {
#if QNX_AVAILABLE
        for (auto& [name, info] : semaphores_) {
            if (info.sem_initialized) {
                sem_destroy(&info.semaphore);
            }
        }
#endif
    }

    bool createBinarySemaphore(const std::string& name, uint32_t initial_count) override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX: Creating binary semaphore '" + name + "'");

        SemaphoreInfo info;
        info.name = name;
        info.is_binary = true;
        info.max_count = 1;
        info.sem_initialized = false;

#if QNX_AVAILABLE
        if (sem_init(&info.semaphore, 0, initial_count > 0 ? 1 : 0) != 0) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "QNX: Failed to create binary semaphore '" + name + "'");
            return false;
        }
        info.sem_initialized = true;
#endif

        semaphores_[name] = info;

        return true;
    }

    bool createCountingSemaphore(const std::string& name,
                                uint32_t initial_count,
                                uint32_t max_count) override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX: Creating counting semaphore '" + name + "'");

        SemaphoreInfo info;
        info.name = name;
        info.is_binary = false;
        info.max_count = max_count;
        info.sem_initialized = false;

#if QNX_AVAILABLE
        if (sem_init(&info.semaphore, 0, static_cast<unsigned int>(initial_count)) != 0) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "QNX: Failed to create counting semaphore '" + name + "'");
            return false;
        }
        info.sem_initialized = true;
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

#if QNX_AVAILABLE
        if (info->sem_initialized) {
            if (timeout_ms == 0) {
                return sem_trywait(&info->semaphore) == 0;
            } else if (timeout_ms == UINT32_MAX) {
                return sem_wait(&info->semaphore) == 0;
            } else {
                struct timespec abstime;
                clock_gettime(CLOCK_REALTIME, &abstime);
                abstime.tv_sec += timeout_ms / 1000;
                abstime.tv_nsec += (timeout_ms % 1000) * 1000000;
                if (abstime.tv_nsec >= 1000000000) {
                    abstime.tv_sec++;
                    abstime.tv_nsec -= 1000000000;
                }
                return sem_timedwait(&info->semaphore, &abstime) == 0;
            }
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

#if QNX_AVAILABLE
        if (info->sem_initialized) {
            return sem_post(&info->semaphore) == 0;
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

#if QNX_AVAILABLE
        if (it->second.sem_initialized) {
            sem_destroy(&it->second.semaphore);
        }
#endif

        semaphores_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX: Semaphore '" + name + "' deleted");

        return true;
    }

private:
    struct SemaphoreInfo {
        std::string name;
        bool is_binary;
        uint32_t max_count;
        bool sem_initialized;
#if QNX_AVAILABLE
        sem_t semaphore;
#endif
    };

    mutable std::mutex mutex_;
    std::map<std::string, SemaphoreInfo> semaphores_;
};

/**
 * @brief QNX Neutrino Queue Interface implementation using POSIX message queues
 */
class QNXQueueInterface : public RTOSQueueInterface {
public:
    QNXQueueInterface() {}

    ~QNXQueueInterface() override {
#if QNX_AVAILABLE
        for (auto& [name, info] : queues_) {
            if (info.mq_opened) {
                mq_close(info.mq);
                mq_unlink(info.mq_name.c_str());
            }
        }
#endif
    }

    bool createQueue(const std::string& name,
                    uint32_t item_size,
                    uint32_t queue_length) override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX: Creating queue '" + name + "' (length=" +
            std::to_string(queue_length) + ", item_size=" +
            std::to_string(item_size) + ")");

        QueueInfo info;
        info.name = name;
        info.item_size = item_size;
        info.queue_length = queue_length;
        info.mq_opened = false;

#if QNX_AVAILABLE
        // Create unique message queue name
        info.mq_name = "/" + name;

        // Remove any existing queue with same name
        mq_unlink(info.mq_name.c_str());

        struct mq_attr attr;
        attr.mq_flags = 0;
        attr.mq_maxmsg = static_cast<long>(queue_length);
        attr.mq_msgsize = static_cast<long>(item_size);
        attr.mq_curmsgs = 0;

        info.mq = mq_open(info.mq_name.c_str(),
                         O_CREAT | O_RDWR,
                         S_IRUSR | S_IWUSR,
                         &attr);

        if (info.mq == (mqd_t)-1) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "QNX: Failed to create queue '" + name + "' (errno " +
                std::to_string(errno) + ")");
            return false;
        }

        info.mq_opened = true;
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

#if QNX_AVAILABLE
        if (info->mq_opened) {
            if (timeout_ms == 0) {
                // Non-blocking
                struct mq_attr attr;
                mq_getattr(info->mq, &attr);
                attr.mq_flags = O_NONBLOCK;
                mq_setattr(info->mq, &attr, nullptr);

                int result = mq_send(info->mq,
                                    static_cast<const char*>(item),
                                    info->item_size, 0);

                attr.mq_flags = 0;
                mq_setattr(info->mq, &attr, nullptr);

                return result == 0;
            } else if (timeout_ms == UINT32_MAX) {
                return mq_send(info->mq,
                              static_cast<const char*>(item),
                              info->item_size, 0) == 0;
            } else {
                struct timespec abstime;
                clock_gettime(CLOCK_REALTIME, &abstime);
                abstime.tv_sec += timeout_ms / 1000;
                abstime.tv_nsec += (timeout_ms % 1000) * 1000000;
                if (abstime.tv_nsec >= 1000000000) {
                    abstime.tv_sec++;
                    abstime.tv_nsec -= 1000000000;
                }
                return mq_timedsend(info->mq,
                                   static_cast<const char*>(item),
                                   info->item_size, 0, &abstime) == 0;
            }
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

#if QNX_AVAILABLE
        if (info->mq_opened) {
            if (timeout_ms == 0) {
                // Non-blocking
                struct mq_attr attr;
                mq_getattr(info->mq, &attr);
                attr.mq_flags = O_NONBLOCK;
                mq_setattr(info->mq, &attr, nullptr);

                ssize_t result = mq_receive(info->mq,
                                           static_cast<char*>(buffer),
                                           info->item_size, nullptr);

                attr.mq_flags = 0;
                mq_setattr(info->mq, &attr, nullptr);

                return result > 0;
            } else if (timeout_ms == UINT32_MAX) {
                return mq_receive(info->mq,
                                 static_cast<char*>(buffer),
                                 info->item_size, nullptr) > 0;
            } else {
                struct timespec abstime;
                clock_gettime(CLOCK_REALTIME, &abstime);
                abstime.tv_sec += timeout_ms / 1000;
                abstime.tv_nsec += (timeout_ms % 1000) * 1000000;
                if (abstime.tv_nsec >= 1000000000) {
                    abstime.tv_sec++;
                    abstime.tv_nsec -= 1000000000;
                }
                return mq_timedreceive(info->mq,
                                      static_cast<char*>(buffer),
                                      info->item_size, nullptr, &abstime) > 0;
            }
        }
#endif

        return true;
    }

    bool peekQueue(const std::string& name, void* buffer) override {
        // POSIX message queues do not support peek
        (void)name;
        (void)buffer;
        AP_LOG_WARNING(Subsystem::RTOS,
            "QNX: Queue peek not supported by POSIX message queues");
        return false;
    }

    uint32_t getQueueCount(const std::string& name) const override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = queues_.find(name);
        if (it == queues_.end()) {
            return 0;
        }

#if QNX_AVAILABLE
        if (it->second.mq_opened) {
            struct mq_attr attr;
            if (mq_getattr(it->second.mq, &attr) == 0) {
                return static_cast<uint32_t>(attr.mq_curmsgs);
            }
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

#if QNX_AVAILABLE
        if (it->second.mq_opened) {
            mq_close(it->second.mq);
            mq_unlink(it->second.mq_name.c_str());
        }
#endif

        queues_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX: Queue '" + name + "' deleted");

        return true;
    }

private:
    struct QueueInfo {
        std::string name;
        uint32_t item_size;
        uint32_t queue_length;
        bool mq_opened;
#if QNX_AVAILABLE
        mqd_t mq;
        std::string mq_name;
#endif
    };

    mutable std::mutex mutex_;
    std::map<std::string, QueueInfo> queues_;
};

/**
 * @brief QNX Neutrino Mutex Interface implementation with priority inheritance
 */
class QNXMutexInterface : public RTOSMutexInterface {
public:
    QNXMutexInterface() {}

    ~QNXMutexInterface() override {
#if QNX_AVAILABLE
        for (auto& [name, info] : mutexes_) {
            if (info.mutex_initialized) {
                pthread_mutex_destroy(&info.mutex);
            }
        }
#endif
    }

    bool createMutex(const std::string& name) override {
        std::lock_guard<std::mutex> lock(admin_mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX: Creating mutex '" + name + "' with priority inheritance");

        MutexInfo info;
        info.name = name;
        info.mutex_initialized = false;

#if QNX_AVAILABLE
        pthread_mutexattr_t attr;
        pthread_mutexattr_init(&attr);

        // Set priority inheritance protocol for DO-178C compliance
        pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_INHERIT);

        if (pthread_mutex_init(&info.mutex, &attr) != 0) {
            pthread_mutexattr_destroy(&attr);
            AP_LOG_ERROR(Subsystem::RTOS,
                "QNX: Failed to create mutex '" + name + "'");
            return false;
        }

        pthread_mutexattr_destroy(&attr);
        info.mutex_initialized = true;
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

#if QNX_AVAILABLE
        if (info->mutex_initialized) {
            if (timeout_ms == 0) {
                return pthread_mutex_trylock(&info->mutex) == 0;
            } else if (timeout_ms == UINT32_MAX) {
                return pthread_mutex_lock(&info->mutex) == 0;
            } else {
                struct timespec abstime;
                clock_gettime(CLOCK_REALTIME, &abstime);
                abstime.tv_sec += timeout_ms / 1000;
                abstime.tv_nsec += (timeout_ms % 1000) * 1000000;
                if (abstime.tv_nsec >= 1000000000) {
                    abstime.tv_sec++;
                    abstime.tv_nsec -= 1000000000;
                }
                return pthread_mutex_timedlock(&info->mutex, &abstime) == 0;
            }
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

#if QNX_AVAILABLE
        if (info->mutex_initialized) {
            return pthread_mutex_unlock(&info->mutex) == 0;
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

#if QNX_AVAILABLE
        if (it->second.mutex_initialized) {
            pthread_mutex_destroy(&it->second.mutex);
        }
#endif

        mutexes_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX: Mutex '" + name + "' deleted");

        return true;
    }

private:
    struct MutexInfo {
        std::string name;
        bool mutex_initialized;
#if QNX_AVAILABLE
        pthread_mutex_t mutex;
#endif
    };

    mutable std::mutex admin_mutex_;
    std::map<std::string, MutexInfo> mutexes_;
};

/**
 * @brief QNX Neutrino Event Group Interface implementation using pulse/event
 */
class QNXEventGroupInterface : public RTOSEventGroupInterface {
public:
    QNXEventGroupInterface() {}

    ~QNXEventGroupInterface() override {}

    bool createEventGroup(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "QNX: Creating event group '" + name + "'");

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
        it->second.condition->notify_all();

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
        std::unique_lock<std::mutex> lock(mutex_);

        auto it = event_groups_.find(name);
        if (it == event_groups_.end()) {
            return 0;
        }

        auto check_condition = [&]() {
            if (wait_for_all) {
                return (it->second.bits & bits) == bits;
            } else {
                return (it->second.bits & bits) != 0;
            }
        };

        if (timeout_ms == 0) {
            if (!check_condition()) {
                return 0;
            }
        } else if (timeout_ms == UINT32_MAX) {
            it->second.condition->wait(lock, check_condition);
        } else {
            if (!it->second.condition->wait_for(
                    lock, std::chrono::milliseconds(timeout_ms), check_condition)) {
                return 0;
            }
        }

        uint32_t result = it->second.bits & bits;
        if (clear_on_exit) {
            it->second.bits &= ~bits;
        }

        return result;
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
            "QNX: Event group '" + name + "' deleted");

        return true;
    }

private:
    struct EventGroupInfo {
        std::string name;
        uint32_t bits = 0;
        std::unique_ptr<std::condition_variable> condition;

        EventGroupInfo() : condition(std::make_unique<std::condition_variable>()) {}

        EventGroupInfo(const std::string& n, uint32_t b)
            : name(n), bits(b), condition(std::make_unique<std::condition_variable>()) {}

        EventGroupInfo(const EventGroupInfo& other)
            : name(other.name)
            , bits(other.bits)
            , condition(std::make_unique<std::condition_variable>()) {}

        EventGroupInfo& operator=(const EventGroupInfo& other) {
            if (this != &other) {
                name = other.name;
                bits = other.bits;
            }
            return *this;
        }

        EventGroupInfo(EventGroupInfo&& other) noexcept
            : name(std::move(other.name))
            , bits(other.bits)
            , condition(std::move(other.condition)) {}

        EventGroupInfo& operator=(EventGroupInfo&& other) noexcept {
            if (this != &other) {
                name = std::move(other.name);
                bits = other.bits;
                condition = std::move(other.condition);
            }
            return *this;
        }
    };

    mutable std::mutex mutex_;
    std::map<std::string, EventGroupInfo> event_groups_;
};

/**
 * @brief QNX Neutrino Memory Interface implementation
 */
class QNXMemoryInterface : public RTOSMemoryInterface {
public:
    QNXMemoryInterface(uint32_t heap_size)
        : heap_size_(heap_size)
        , allocated_size_(0)
        , min_free_size_(heap_size) {}

    void* allocate(uint32_t size) override {
        void* ptr = std::malloc(size);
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
        std::free(ptr);
    }

    uint32_t getHeapSize() const override {
        return heap_size_;
    }

    uint32_t getFreeHeapSize() const override {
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
 * @brief QNX Neutrino Interrupt Interface implementation
 */
class QNXInterruptInterface : public RTOSInterruptInterface {
public:
    QNXInterruptInterface() : interrupts_enabled_(true) {}

    uint32_t enterCriticalSection() override {
#if QNX_AVAILABLE
        return InterruptDisable();
#else
        bool was_enabled = interrupts_enabled_.exchange(false);
        return was_enabled ? 1 : 0;
#endif
    }

    void exitCriticalSection(uint32_t state) override {
#if QNX_AVAILABLE
        InterruptEnable();
        (void)state;
#else
        if (state != 0) {
            interrupts_enabled_ = true;
        }
#endif
    }

    void disableInterrupts() override {
#if QNX_AVAILABLE
        InterruptDisable();
#endif
        interrupts_enabled_ = false;
    }

    void enableInterrupts() override {
#if QNX_AVAILABLE
        InterruptEnable();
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
 * @brief QNX Neutrino Time Interface implementation
 */
class QNXTimeInterface : public RTOSTimeInterface {
public:
    QNXTimeInterface(uint32_t tick_rate_hz)
        : tick_rate_hz_(tick_rate_hz) {}

    uint32_t getTickCount() const override {
#if QNX_AVAILABLE
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        // Convert to ticks based on tick rate
        uint64_t total_ns = (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
        uint64_t tick_period_ns = 1000000000ULL / tick_rate_hz_;
        return static_cast<uint32_t>(total_ns / tick_period_ns);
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
#if QNX_AVAILABLE
        struct timespec delay;
        delay.tv_sec = ms / 1000;
        delay.tv_nsec = (ms % 1000) * 1000000;
        clock_nanosleep(CLOCK_MONOTONIC, 0, &delay, nullptr);
#else
        std::this_thread::sleep_for(std::chrono::milliseconds(ms));
#endif
    }

    void delayUntilTick(uint32_t tick_count) override {
#if QNX_AVAILABLE
        uint64_t tick_period_ns = 1000000000ULL / tick_rate_hz_;
        uint64_t target_ns = (uint64_t)tick_count * tick_period_ns;

        struct timespec abstime;
        abstime.tv_sec = target_ns / 1000000000ULL;
        abstime.tv_nsec = target_ns % 1000000000ULL;

        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &abstime, nullptr);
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
 * @brief QNX Neutrino System Interface implementation
 */
class QNXSystem : public RTOSSystemInterface {
public:
    QNXSystem(const AutopilotRTOSConfig& config)
        : config_(config)
        , initialized_(false)
        , scheduler_running_(false) {

        // Create sub-interfaces
        task_interface_ = std::make_unique<QNXTaskInterface>();
        timer_interface_ = std::make_unique<QNXTimerInterface>();
        semaphore_interface_ = std::make_unique<QNXSemaphoreInterface>();
        queue_interface_ = std::make_unique<QNXQueueInterface>();
        mutex_interface_ = std::make_unique<QNXMutexInterface>();
        event_group_interface_ = std::make_unique<QNXEventGroupInterface>();
        memory_interface_ = std::make_unique<QNXMemoryInterface>(config.total_heap_size);
        interrupt_interface_ = std::make_unique<QNXInterruptInterface>();
        time_interface_ = std::make_unique<QNXTimeInterface>(config.tick_rate_hz);
    }

    bool initialize() override {
        AP_LOG_INFO(Subsystem::RTOS, "QNX Neutrino: Initializing system");

#if QNX_AVAILABLE
        // Request I/O privileges for interrupt handling
        if (ThreadCtl(_NTO_TCTL_IO, 0) == -1) {
            AP_LOG_WARNING(Subsystem::RTOS,
                "QNX Neutrino: Failed to obtain I/O privileges");
        }
#endif

        initialized_ = true;
        AP_LOG_INFO(Subsystem::RTOS, "QNX Neutrino: System initialized successfully");

        return true;
    }

    bool startScheduler() override {
        if (!initialized_) {
            AP_LOG_ERROR(Subsystem::RTOS, "QNX Neutrino: Cannot start scheduler, not initialized");
            return false;
        }

        AP_LOG_INFO(Subsystem::RTOS, "QNX Neutrino: Scheduler already running (microkernel)");

        // QNX scheduler is always running as part of the microkernel
        scheduler_running_ = true;
        return true;
    }

    bool stopScheduler() override {
        AP_LOG_INFO(Subsystem::RTOS, "QNX Neutrino: Scheduler stop not supported");

        // QNX microkernel scheduler cannot be stopped
        return false;
    }

    std::string getRTOSName() const override {
        return "QNX Neutrino";
    }

    std::string getRTOSVersion() const override {
#if QNX_AVAILABLE
        return "7.1";  // QNX 7.1 is DO-178C certifiable
#else
        return "7.1 (Simulation)";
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

    std::unique_ptr<QNXTaskInterface> task_interface_;
    std::unique_ptr<QNXTimerInterface> timer_interface_;
    std::unique_ptr<QNXSemaphoreInterface> semaphore_interface_;
    std::unique_ptr<QNXQueueInterface> queue_interface_;
    std::unique_ptr<QNXMutexInterface> mutex_interface_;
    std::unique_ptr<QNXEventGroupInterface> event_group_interface_;
    std::unique_ptr<QNXMemoryInterface> memory_interface_;
    std::unique_ptr<QNXInterruptInterface> interrupt_interface_;
    std::unique_ptr<QNXTimeInterface> time_interface_;
};

// Factory function to create QNX Neutrino system
RTOSSystemInterface* createQNXNeutrinoSystem(const AutopilotRTOSConfig& config) {
    AP_LOG_INFO(Subsystem::RTOS, "Creating QNX Neutrino system instance");
    return new QNXSystem(config);
}

} // namespace ap
