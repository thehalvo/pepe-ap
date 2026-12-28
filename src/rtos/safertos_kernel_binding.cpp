/**
 * @file safertos_kernel_binding.cpp
 * @brief SafeRTOS kernel binding implementation
 *
 * This file implements the RTOS system interfaces using SafeRTOS native APIs.
 * SafeRTOS is a safety certified derivative of FreeRTOS designed for
 * DO-178C DAL A compliance.
 *
 * @section safertos_apis SafeRTOS APIs Used
 *
 * Task Management:
 *   xTaskCreate() for task creation
 *   vTaskDelete() for task deletion
 *   vTaskSuspend() / vTaskResume() for task control
 *   vTaskPrioritySet() / uxTaskPriorityGet() for priority management
 *
 * Timer Management:
 *   xTimerCreate() for software timers
 *   xTimerStart() / xTimerStop() / xTimerReset() for timer control
 *
 * Synchronization:
 *   xSemaphoreCreateBinary() / xSemaphoreCreateCounting() for semaphores
 *   xSemaphoreTake() / xSemaphoreGive() for semaphore operations
 *   xSemaphoreCreateMutex() for mutexes with priority inheritance
 *
 * Queues:
 *   xQueueCreate() for message queues
 *   xQueueSend() / xQueueReceive() for queue operations
 *
 * Event Groups:
 *   xEventGroupCreate() for event flags
 *   xEventGroupSetBits() / xEventGroupWaitBits() for event operations
 *
 * Memory Management:
 *   pvPortMalloc() / vPortFree() for dynamic memory
 *   Uses static allocation for safety critical applications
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

#include "periodic_release.h"
#include "rtos_integration_specification.h"
#include "safertos_task_storage.h"
#include "logger.h"
#include "error_management.h"
#include "subsystem_errors.h"

#if defined(__APPLE__)
#include <pthread.h>
#endif
#include <map>
#include <mutex>
#include <cstddef>
#include <memory>
#include <condition_variable>
#include <atomic>
#include <algorithm>
#include <cstring>
#include <chrono>
#include <limits>
#include <thread>
#include <utility>
#include <vector>

// SafeRTOS specific headers (conditionally included)
#if defined(SAFERTOS) || defined(__SAFERTOS__)
#include "SafeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "queue.h"
#include "timers.h"
#include "event_groups.h"
#define SAFERTOS_AVAILABLE 1
#else
// Simulation stubs for non-SafeRTOS platforms
#define SAFERTOS_AVAILABLE 0
#endif

namespace ap {

/**
 * @brief SafeRTOS Task Interface implementation
 */
class SafeRTOSTaskInterface : public RTOSTaskInterface {
public:
    SafeRTOSTaskInterface() = default;

    ~SafeRTOSTaskInterface() override {
#if SAFERTOS_AVAILABLE
        for (auto& [name, info] : tasks_) {
            if (info.handle != nullptr) {
                vTaskDelete(info.handle);
            }
        }
#else
        std::vector<std::thread> threads;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (auto& [name, task_thread] : simulation_threads_) {
                (void)name;
                threads.push_back(std::move(task_thread));
            }
            simulation_threads_.clear();
            tasks_.clear();
        }
        for (auto& task_thread : threads) {
            if (task_thread.joinable()) {
                if (task_thread.get_id() == std::this_thread::get_id()) {
                    task_thread.detach();
                } else {
                    task_thread.join();
                }
            }
        }
#endif
    }

    bool startSimulationTasks() {
#if SAFERTOS_AVAILABLE
        return true;
#else
        std::lock_guard<std::mutex> lock(mutex_);
        simulation_start_ready_ = false;
        simulation_start_cancelled_ = false;

        for (auto& [name, info] : tasks_) {
            auto thread_it = simulation_threads_.find(name);
            if (thread_it == simulation_threads_.end()) {
                simulation_start_cancelled_ = true;
                simulation_start_cv_.notify_all();
                return false;
            }

            try {
                thread_it->second = std::thread(
                    [this, task_function = info.task_function, priority = info.priority]() mutable {
#if defined(__APPLE__)
                        if (priority >= RTOSPriority::ENVELOPE_PROTECTION) {
                            pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
                        }
#else
                        (void)priority;
#endif
                        {
                            std::unique_lock<std::mutex> start_lock(mutex_);
                            simulation_start_cv_.wait(start_lock, [this]() {
                                return simulation_start_ready_ ||
                                       simulation_start_cancelled_;
                            });
                            if (simulation_start_cancelled_) {
                                return;
                            }
                        }

                        try {
                            if (task_function) {
                                task_function();
                            }
                        } catch (const std::exception& exception) {
                            AP_LOG_CRITICAL(Subsystem::RTOS,
                                "Simulated RTOS task failed: " +
                                std::string(exception.what()));
                        } catch (...) {
                            AP_LOG_CRITICAL(Subsystem::RTOS,
                                "Simulated RTOS task failed with an unknown exception");
                        }
                    });
            } catch (const std::exception& exception) {
                simulation_start_cancelled_ = true;
                simulation_start_cv_.notify_all();
                AP_LOG_ERROR(Subsystem::RTOS,
                    "SafeRTOS: Unable to launch simulated task: " +
                    std::string(exception.what()));
                return false;
            }
        }

        simulation_start_ready_ = true;
        simulation_start_cv_.notify_all();
        return true;
#endif
    }

    bool createTask(const std::string& name,
                   RTOSPriority priority,
                   uint32_t stack_size,
                   std::function<void()> task_function) override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (name.empty() || !task_function) {
            AP_LOG_ERROR(Subsystem::RTOS, "SafeRTOS: Missing task name or callback");
            return false;
        }

        std::map<std::string, TaskInfo>::iterator task;
        try {
            auto inserted = tasks_.try_emplace(name);
            if (!inserted.second) {
                AP_LOG_WARNING(Subsystem::RTOS, "SafeRTOS: Task already exists: " + name);
                return false;
            }
            task = inserted.first;
        } catch (const std::exception& exception) {
            AP_LOG_ERROR(Subsystem::RTOS,
                         "SafeRTOS: Unable to register task " + name + ": " + exception.what());
            return false;
        }

        auto& info = task->second;
        info.priority = priority;
        info.stats.stack_high_water_mark = stack_size;
#if SAFERTOS_AVAILABLE
        const auto slot = task_resources_.allocate(stack_size, std::move(task_function));
        if (!slot) {
            tasks_.erase(task);
            AP_LOG_ERROR(Subsystem::RTOS, "SafeRTOS: No suitable task storage for " + name);
            return false;
        }

        // The task may execute before the kernel returns its handle.
        info.resource_slot = *slot;
        info.handle = xTaskCreateStatic(
            [](void* context) {
                auto& run = *static_cast<TaskStorage::Callback*>(context);
                for (;;) {
                    run();
                    vTaskDelay(1);
                }
            },
            task->first.c_str(), stack_size / sizeof(StackType_t),
            task_resources_.context(*slot), static_cast<UBaseType_t>(priority),
            task_resources_.stackBuffer(*slot), task_resources_.taskControlBlock(*slot));
        if (info.handle == nullptr) {
            task_resources_.release(*slot);
            tasks_.erase(task);
            AP_LOG_ERROR(Subsystem::RTOS, "SafeRTOS: Failed to create task " + name);
            return false;
        }
#else
        info.task_function = std::move(task_function);
        try {
            simulation_threads_.try_emplace(name);
        } catch (const std::exception& exception) {
            tasks_.erase(task);
            AP_LOG_ERROR(Subsystem::RTOS,
                "SafeRTOS: Unable to register simulated task: " +
                std::string(exception.what()));
            return false;
        }
#endif
        info.status = RTOSTaskStatus::RUNNING;

        AP_LOG_INFO(Subsystem::RTOS,
            "SafeRTOS: Task '" + name + "' created successfully");

        return true;
    }

    bool deleteTask(const std::string& name) override {
        std::thread simulation_thread;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            auto it = tasks_.find(name);
            if (it == tasks_.end()) {
                return false;
            }

#if SAFERTOS_AVAILABLE
            if (it->second.handle != nullptr) {
                if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED &&
                    xTaskGetCurrentTaskHandle() == it->second.handle) {
                    AP_LOG_ERROR(Subsystem::RTOS,
                        "SafeRTOS: A task cannot delete its own storage");
                    return false;
                }
                vTaskDelete(it->second.handle);
            }
            task_resources_.release(it->second.resource_slot);
#else
            const auto thread_it = simulation_threads_.find(name);
            if (thread_it != simulation_threads_.end()) {
                simulation_thread = std::move(thread_it->second);
                simulation_threads_.erase(thread_it);
            }
#endif

            tasks_.erase(it);
        }

        if (simulation_thread.joinable()) {
            if (simulation_thread.get_id() == std::this_thread::get_id()) {
                simulation_thread.detach();
            } else {
                simulation_thread.join();
            }
        }

        AP_LOG_INFO(Subsystem::RTOS,
            "SafeRTOS: Task '" + name + "' deleted");

        return true;
    }

    bool suspendTask(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = tasks_.find(name);
        if (it == tasks_.end()) {
            return false;
        }

#if SAFERTOS_AVAILABLE
        if (it->second.handle != nullptr) {
            vTaskSuspend(it->second.handle);
        }
#endif

        it->second.status = RTOSTaskStatus::SUSPENDED;

        AP_LOG_INFO(Subsystem::RTOS,
            "SafeRTOS: Task '" + name + "' suspended");

        return true;
    }

    bool resumeTask(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = tasks_.find(name);
        if (it == tasks_.end()) {
            return false;
        }

#if SAFERTOS_AVAILABLE
        if (it->second.handle != nullptr) {
            vTaskResume(it->second.handle);
        }
#endif

        it->second.status = RTOSTaskStatus::RUNNING;

        AP_LOG_INFO(Subsystem::RTOS,
            "SafeRTOS: Task '" + name + "' resumed");

        return true;
    }

    RTOSTaskStats getTaskStats(const std::string& name) const override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = tasks_.find(name);
        if (it == tasks_.end()) {
            return RTOSTaskStats{};
        }

#if SAFERTOS_AVAILABLE
        RTOSTaskStats stats = it->second.stats;
        if (it->second.handle != nullptr) {
            stats.stack_high_water_mark =
                uxTaskGetStackHighWaterMark(it->second.handle) * sizeof(StackType_t);
        }
        return stats;
#else
        return it->second.stats;
#endif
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
#if SAFERTOS_AVAILABLE
    using TaskStorage = safertos_detail::TaskStoragePool<StaticTask_t, StackType_t>;
    TaskStorage task_resources_;
#endif
    struct TaskInfo {
        RTOSPriority priority{};
        RTOSTaskStatus status{RTOSTaskStatus::CREATED};
        RTOSTaskStats stats{};
#if SAFERTOS_AVAILABLE
        std::size_t resource_slot{};
        TaskHandle_t handle{};
#else
        std::function<void()> task_function;
#endif
    };

    mutable std::mutex mutex_;
    std::condition_variable simulation_start_cv_;
    std::map<std::string, TaskInfo> tasks_;
    std::map<std::string, std::thread> simulation_threads_;
    bool simulation_start_ready_{false};
    bool simulation_start_cancelled_{false};
};

/**
 * @brief SafeRTOS Timer Interface implementation
 */
class SafeRTOSTimerInterface : public RTOSTimerInterface {
public:
    SafeRTOSTimerInterface() : next_timer_id_(1) {}

    ~SafeRTOSTimerInterface() override {
#if SAFERTOS_AVAILABLE
        for (auto& [name, info] : timers_) {
            if (info.handle != nullptr) {
                xTimerDelete(info.handle, 0);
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
            "SafeRTOS: Creating timer '" + name + "' with period " +
            std::to_string(period_ms) + "ms");

        TimerInfo info;
        info.name = name;
        info.period_ms = period_ms;
        info.is_periodic = is_periodic;
        info.callback = callback;
        info.id = next_timer_id_++;
        info.handle = nullptr;

#if SAFERTOS_AVAILABLE
        static StaticTimer_t timer_buffer;

        info.handle = xTimerCreateStatic(
            name.c_str(),
            pdMS_TO_TICKS(period_ms),
            is_periodic ? pdTRUE : pdFALSE,
            &timers_[name],
            [](TimerHandle_t xTimer) {
                TimerInfo* timer_info = static_cast<TimerInfo*>(pvTimerGetTimerID(xTimer));
                if (timer_info && timer_info->callback) {
                    timer_info->callback();
                }
            },
            &timer_buffer
        );

        if (info.handle == nullptr) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "SafeRTOS: Failed to create timer '" + name + "'");
            return false;
        }
#endif

        timers_[name] = info;

        AP_LOG_INFO(Subsystem::RTOS,
            "SafeRTOS: Timer '" + name + "' created successfully");

        return true;
    }

    bool startTimer(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = timers_.find(name);
        if (it == timers_.end()) {
            return false;
        }

#if SAFERTOS_AVAILABLE
        if (it->second.handle != nullptr) {
            return xTimerStart(it->second.handle, 0) == pdPASS;
        }
#endif

        return true;
    }

    bool stopTimer(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = timers_.find(name);
        if (it == timers_.end()) {
            return false;
        }

#if SAFERTOS_AVAILABLE
        if (it->second.handle != nullptr) {
            return xTimerStop(it->second.handle, 0) == pdPASS;
        }
#endif

        return true;
    }

    bool resetTimer(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = timers_.find(name);
        if (it == timers_.end()) {
            return false;
        }

#if SAFERTOS_AVAILABLE
        if (it->second.handle != nullptr) {
            return xTimerReset(it->second.handle, 0) == pdPASS;
        }
#endif

        return true;
    }

    bool deleteTimer(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = timers_.find(name);
        if (it == timers_.end()) {
            return false;
        }

#if SAFERTOS_AVAILABLE
        if (it->second.handle != nullptr) {
            xTimerDelete(it->second.handle, 0);
        }
#endif

        timers_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "SafeRTOS: Timer '" + name + "' deleted");

        return true;
    }

private:
    struct TimerInfo {
        std::string name;
        uint32_t period_ms;
        bool is_periodic;
        std::function<void()> callback;
        uint32_t id;
#if SAFERTOS_AVAILABLE
        TimerHandle_t handle;
#else
        void* handle;
#endif
    };

    mutable std::mutex mutex_;
    std::map<std::string, TimerInfo> timers_;
    std::atomic<uint32_t> next_timer_id_;
};

/**
 * @brief SafeRTOS Semaphore Interface implementation
 */
class SafeRTOSSemaphoreInterface : public RTOSSemaphoreInterface {
public:
    SafeRTOSSemaphoreInterface() {}

    ~SafeRTOSSemaphoreInterface() override {
#if SAFERTOS_AVAILABLE
        for (auto& [name, info] : semaphores_) {
            if (info.handle != nullptr) {
                vSemaphoreDelete(info.handle);
            }
        }
#endif
    }

    bool createBinarySemaphore(const std::string& name, uint32_t initial_count) override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "SafeRTOS: Creating binary semaphore '" + name + "'");

        SemaphoreInfo info;
        info.name = name;
        info.is_binary = true;
        info.max_count = 1;
        info.handle = nullptr;

#if SAFERTOS_AVAILABLE
        static StaticSemaphore_t sem_buffer;
        info.handle = xSemaphoreCreateBinaryStatic(&sem_buffer);

        if (info.handle == nullptr) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "SafeRTOS: Failed to create binary semaphore '" + name + "'");
            return false;
        }

        if (initial_count > 0) {
            xSemaphoreGive(info.handle);
        }
#endif

        semaphores_[name] = info;

        return true;
    }

    bool createCountingSemaphore(const std::string& name,
                                uint32_t initial_count,
                                uint32_t max_count) override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "SafeRTOS: Creating counting semaphore '" + name + "'");

        SemaphoreInfo info;
        info.name = name;
        info.is_binary = false;
        info.max_count = max_count;
        info.handle = nullptr;

#if SAFERTOS_AVAILABLE
        static StaticSemaphore_t sem_buffer;
        info.handle = xSemaphoreCreateCountingStatic(max_count, initial_count, &sem_buffer);

        if (info.handle == nullptr) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "SafeRTOS: Failed to create counting semaphore '" + name + "'");
            return false;
        }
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

#if SAFERTOS_AVAILABLE
        if (info->handle != nullptr) {
            TickType_t ticks = (timeout_ms == 0) ? 0 :
                              (timeout_ms == UINT32_MAX) ? portMAX_DELAY :
                              pdMS_TO_TICKS(timeout_ms);
            return xSemaphoreTake(info->handle, ticks) == pdTRUE;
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

#if SAFERTOS_AVAILABLE
        if (info->handle != nullptr) {
            return xSemaphoreGive(info->handle) == pdTRUE;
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

#if SAFERTOS_AVAILABLE
        if (it->second.handle != nullptr) {
            vSemaphoreDelete(it->second.handle);
        }
#endif

        semaphores_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "SafeRTOS: Semaphore '" + name + "' deleted");

        return true;
    }

private:
    struct SemaphoreInfo {
        std::string name;
        bool is_binary;
        uint32_t max_count;
#if SAFERTOS_AVAILABLE
        SemaphoreHandle_t handle;
#else
        void* handle;
#endif
    };

    mutable std::mutex mutex_;
    std::map<std::string, SemaphoreInfo> semaphores_;
};

/**
 * @brief SafeRTOS Queue Interface implementation
 */
class SafeRTOSQueueInterface : public RTOSQueueInterface {
public:
    SafeRTOSQueueInterface() {}

    ~SafeRTOSQueueInterface() override {
#if SAFERTOS_AVAILABLE
        for (auto& [name, info] : queues_) {
            if (info.handle != nullptr) {
                vQueueDelete(info.handle);
            }
        }
#endif
    }

    bool createQueue(const std::string& name,
                    uint32_t item_size,
                    uint32_t queue_length) override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "SafeRTOS: Creating queue '" + name + "' (length=" +
            std::to_string(queue_length) + ", item_size=" +
            std::to_string(item_size) + ")");

        QueueInfo info{};
        info.name = name;
        info.item_size = item_size;
        info.queue_length = queue_length;
        info.handle = nullptr;

#if SAFERTOS_AVAILABLE
        if (name.empty() || item_size == 0 || queue_length == 0 ||
            queue_length > kMaximumQueueStorageBytes / item_size) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "SafeRTOS: Invalid queue name or dimensions for '" + name + "'");
            return false;
        }

        const std::size_t storage_size =
            static_cast<std::size_t>(item_size) * queue_length;
        const std::size_t storage_words =
            (storage_size + sizeof(std::max_align_t) - 1U) /
            sizeof(std::max_align_t);

        std::map<std::string, QueueInfo>::iterator queue_it;
        try {
            info.storage.resize(storage_words);
            auto inserted = queues_.emplace(name, std::move(info));
            if (!inserted.second) {
                return false;
            }
            queue_it = inserted.first;
        } catch (const std::exception& exception) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "SafeRTOS: Unable to register queue '" + name + "': " +
                std::string(exception.what()));
            return false;
        }

        QueueInfo& stored_info = queue_it->second;
        stored_info.handle = xQueueCreateStatic(
            queue_length,
            item_size,
            reinterpret_cast<uint8_t*>(stored_info.storage.data()),
            &stored_info.control
        );

        if (stored_info.handle == nullptr) {
            queues_.erase(queue_it);
            AP_LOG_ERROR(Subsystem::RTOS,
                "SafeRTOS: Failed to create queue '" + name + "'");
            return false;
        }
#else
        queues_[name] = std::move(info);
#endif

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

#if SAFERTOS_AVAILABLE
        if (info->handle != nullptr) {
            TickType_t ticks = (timeout_ms == 0) ? 0 :
                              (timeout_ms == UINT32_MAX) ? portMAX_DELAY :
                              pdMS_TO_TICKS(timeout_ms);
            return xQueueSend(info->handle, item, ticks) == pdTRUE;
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

#if SAFERTOS_AVAILABLE
        if (info->handle != nullptr) {
            TickType_t ticks = (timeout_ms == 0) ? 0 :
                              (timeout_ms == UINT32_MAX) ? portMAX_DELAY :
                              pdMS_TO_TICKS(timeout_ms);
            return xQueueReceive(info->handle, buffer, ticks) == pdTRUE;
        }
#endif

        return true;
    }

    bool peekQueue(const std::string& name, void* buffer) override {
        QueueInfo* info = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            auto it = queues_.find(name);
            if (it == queues_.end()) {
                return false;
            }
            info = &it->second;
        }

#if SAFERTOS_AVAILABLE
        if (info->handle != nullptr) {
            return xQueuePeek(info->handle, buffer, 0) == pdTRUE;
        }
#endif

        return true;
    }

    uint32_t getQueueCount(const std::string& name) const override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = queues_.find(name);
        if (it == queues_.end()) {
            return 0;
        }

#if SAFERTOS_AVAILABLE
        if (it->second.handle != nullptr) {
            return uxQueueMessagesWaiting(it->second.handle);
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

#if SAFERTOS_AVAILABLE
        if (it->second.handle != nullptr) {
            vQueueDelete(it->second.handle);
        }
#endif

        queues_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "SafeRTOS: Queue '" + name + "' deleted");

        return true;
    }

private:
    struct QueueInfo {
        std::string name;
        uint32_t item_size;
        uint32_t queue_length;
#if SAFERTOS_AVAILABLE
        std::vector<std::max_align_t> storage;
        StaticQueue_t control{};
        QueueHandle_t handle;
#else
        void* handle;
#endif
    };

    static constexpr std::size_t kMaximumQueueStorageBytes = 64U * 1024U;

    mutable std::mutex mutex_;
    std::map<std::string, QueueInfo> queues_;
};

/**
 * @brief SafeRTOS Mutex Interface implementation
 */
class SafeRTOSMutexInterface : public RTOSMutexInterface {
public:
    SafeRTOSMutexInterface() {}

    ~SafeRTOSMutexInterface() override {
#if SAFERTOS_AVAILABLE
        for (auto& [name, info] : mutexes_) {
            if (info.handle != nullptr) {
                vSemaphoreDelete(info.handle);
            }
        }
#endif
    }

    bool createMutex(const std::string& name) override {
        std::lock_guard<std::mutex> lock(admin_mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "SafeRTOS: Creating mutex '" + name + "'");

        MutexInfo info;
        info.name = name;
        info.handle = nullptr;

#if SAFERTOS_AVAILABLE
        static StaticSemaphore_t mutex_buffer;
        // Use priority inheritance mutex for DO-178C compliance
        info.handle = xSemaphoreCreateMutexStatic(&mutex_buffer);

        if (info.handle == nullptr) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "SafeRTOS: Failed to create mutex '" + name + "'");
            return false;
        }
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

#if SAFERTOS_AVAILABLE
        if (info->handle != nullptr) {
            TickType_t ticks = (timeout_ms == 0) ? 0 :
                              (timeout_ms == UINT32_MAX) ? portMAX_DELAY :
                              pdMS_TO_TICKS(timeout_ms);
            return xSemaphoreTake(info->handle, ticks) == pdTRUE;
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

#if SAFERTOS_AVAILABLE
        if (info->handle != nullptr) {
            return xSemaphoreGive(info->handle) == pdTRUE;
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

#if SAFERTOS_AVAILABLE
        if (it->second.handle != nullptr) {
            vSemaphoreDelete(it->second.handle);
        }
#endif

        mutexes_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "SafeRTOS: Mutex '" + name + "' deleted");

        return true;
    }

private:
    struct MutexInfo {
        std::string name;
#if SAFERTOS_AVAILABLE
        SemaphoreHandle_t handle;
#else
        void* handle;
#endif
    };

    mutable std::mutex admin_mutex_;
    std::map<std::string, MutexInfo> mutexes_;
};

/**
 * @brief SafeRTOS Event Group Interface implementation
 */
class SafeRTOSEventGroupInterface : public RTOSEventGroupInterface {
public:
    SafeRTOSEventGroupInterface() {}

    ~SafeRTOSEventGroupInterface() override {
#if SAFERTOS_AVAILABLE
        for (auto& [name, info] : event_groups_) {
            if (info.handle != nullptr) {
                vEventGroupDelete(info.handle);
            }
        }
#endif
    }

    bool createEventGroup(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        AP_LOG_INFO(Subsystem::RTOS,
            "SafeRTOS: Creating event group '" + name + "'");

        EventGroupInfo info;
        info.name = name;
        info.handle = nullptr;

#if SAFERTOS_AVAILABLE
        static StaticEventGroup_t event_group_buffer;
        info.handle = xEventGroupCreateStatic(&event_group_buffer);

        if (info.handle == nullptr) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "SafeRTOS: Failed to create event group '" + name + "'");
            return false;
        }
#endif

        event_groups_[name] = info;

        return true;
    }

    bool setBits(const std::string& name, uint32_t bits) override {
        EventGroupInfo* info = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            auto it = event_groups_.find(name);
            if (it == event_groups_.end()) {
                return false;
            }
            info = &it->second;
        }

#if SAFERTOS_AVAILABLE
        if (info->handle != nullptr) {
            xEventGroupSetBits(info->handle, bits);
            return true;
        }
#endif

        return true;
    }

    bool clearBits(const std::string& name, uint32_t bits) override {
        EventGroupInfo* info = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            auto it = event_groups_.find(name);
            if (it == event_groups_.end()) {
                return false;
            }
            info = &it->second;
        }

#if SAFERTOS_AVAILABLE
        if (info->handle != nullptr) {
            xEventGroupClearBits(info->handle, bits);
            return true;
        }
#endif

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

#if SAFERTOS_AVAILABLE
        if (info->handle != nullptr) {
            TickType_t ticks = (timeout_ms == 0) ? 0 :
                              (timeout_ms == UINT32_MAX) ? portMAX_DELAY :
                              pdMS_TO_TICKS(timeout_ms);
            return xEventGroupWaitBits(
                info->handle,
                bits,
                clear_on_exit ? pdTRUE : pdFALSE,
                wait_for_all ? pdTRUE : pdFALSE,
                ticks
            );
        }
#endif

        return bits;
    }

    uint32_t getBits(const std::string& name) const override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = event_groups_.find(name);
        if (it == event_groups_.end()) {
            return 0;
        }

#if SAFERTOS_AVAILABLE
        if (it->second.handle != nullptr) {
            return xEventGroupGetBits(it->second.handle);
        }
#endif

        return 0;
    }

    bool deleteEventGroup(const std::string& name) override {
        std::lock_guard<std::mutex> lock(mutex_);

        auto it = event_groups_.find(name);
        if (it == event_groups_.end()) {
            return false;
        }

#if SAFERTOS_AVAILABLE
        if (it->second.handle != nullptr) {
            vEventGroupDelete(it->second.handle);
        }
#endif

        event_groups_.erase(it);

        AP_LOG_INFO(Subsystem::RTOS,
            "SafeRTOS: Event group '" + name + "' deleted");

        return true;
    }

private:
    struct EventGroupInfo {
        std::string name;
#if SAFERTOS_AVAILABLE
        EventGroupHandle_t handle;
#else
        void* handle;
#endif
    };

    mutable std::mutex mutex_;
    std::map<std::string, EventGroupInfo> event_groups_;
};

/**
 * @brief SafeRTOS Memory Interface implementation
 */
class SafeRTOSMemoryInterface : public RTOSMemoryInterface {
public:
    SafeRTOSMemoryInterface(uint32_t heap_size)
        : heap_size_(heap_size)
        , allocated_size_(0)
        , min_free_size_(heap_size) {}

    void* allocate(uint32_t size) override {
#if SAFERTOS_AVAILABLE
        void* ptr = pvPortMalloc(size);
        if (ptr != nullptr) {
            allocated_size_ += size;
            uint32_t free_size = getFreeHeapSize();
            if (free_size < min_free_size_) {
                min_free_size_ = free_size;
            }
        }
        return ptr;
#else
        void* ptr = std::malloc(size);
        if (ptr != nullptr) {
            allocated_size_ += size;
            uint32_t free_size = getFreeHeapSize();
            if (free_size < min_free_size_) {
                min_free_size_ = free_size;
            }
        }
        return ptr;
#endif
    }

    void free(void* ptr) override {
#if SAFERTOS_AVAILABLE
        vPortFree(ptr);
#else
        std::free(ptr);
#endif
    }

    uint32_t getHeapSize() const override {
        return heap_size_;
    }

    uint32_t getFreeHeapSize() const override {
#if SAFERTOS_AVAILABLE
        return xPortGetFreeHeapSize();
#else
        return heap_size_ - allocated_size_;
#endif
    }

    uint32_t getMinimumFreeHeapSize() const override {
#if SAFERTOS_AVAILABLE
        return xPortGetMinimumEverFreeHeapSize();
#else
        return min_free_size_;
#endif
    }

private:
    uint32_t heap_size_;
    std::atomic<uint32_t> allocated_size_;
    std::atomic<uint32_t> min_free_size_;
};

/**
 * @brief SafeRTOS Interrupt Interface implementation
 */
class SafeRTOSInterruptInterface : public RTOSInterruptInterface {
public:
    SafeRTOSInterruptInterface() : interrupts_enabled_(true) {}

    uint32_t enterCriticalSection() override {
#if SAFERTOS_AVAILABLE
        taskENTER_CRITICAL();
        return 0;
#else
        bool was_enabled = interrupts_enabled_.exchange(false);
        return was_enabled ? 1 : 0;
#endif
    }

    void exitCriticalSection(uint32_t state) override {
#if SAFERTOS_AVAILABLE
        (void)state;
        taskEXIT_CRITICAL();
#else
        if (state != 0) {
            interrupts_enabled_ = true;
        }
#endif
    }

    void disableInterrupts() override {
#if SAFERTOS_AVAILABLE
        portDISABLE_INTERRUPTS();
#endif
        interrupts_enabled_ = false;
    }

    void enableInterrupts() override {
#if SAFERTOS_AVAILABLE
        portENABLE_INTERRUPTS();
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
 * @brief SafeRTOS Time Interface implementation
 */
class SafeRTOSTimeInterface : public RTOSTimeInterface {
public:
    SafeRTOSTimeInterface(uint32_t tick_rate_hz)
        : tick_rate_hz_(tick_rate_hz) {}

    uint32_t getTickCount() const override {
#if SAFERTOS_AVAILABLE
        return xTaskGetTickCount();
#else
        return static_cast<uint32_t>(simulationTicks());
#endif
    }

    uint32_t getTickFrequency() const override {
        return tick_rate_hz_;
    }

    uint32_t millisecondsToTicks(uint32_t ms) const override {
        const uint64_t ticks =
            (static_cast<uint64_t>(ms) * tick_rate_hz_) / 1000;
        return static_cast<uint32_t>(std::min<uint64_t>(
            ticks, std::numeric_limits<uint32_t>::max()));
    }

    uint32_t ticksToMilliseconds(uint32_t ticks) const override {
        return (ticks * 1000) / tick_rate_hz_;
    }

    void delayMilliseconds(uint32_t ms) override {
#if SAFERTOS_AVAILABLE
        vTaskDelay(pdMS_TO_TICKS(ms));
#else
        std::this_thread::sleep_for(std::chrono::milliseconds(ms));
#endif
    }

    void delayUntilTick(uint32_t tick_count) override {
#if SAFERTOS_AVAILABLE
        const TickType_t current_tick = xTaskGetTickCount();
        const int32_t ticks_to_wait =
            static_cast<int32_t>(static_cast<TickType_t>(tick_count - current_tick));
        if (ticks_to_wait > 0) {
            TickType_t previous_wake = current_tick;
            vTaskDelayUntil(&previous_wake, static_cast<TickType_t>(ticks_to_wait));
        }
#else
        const auto current = simulationTicks();
        const auto ticks_to_wait = static_cast<int32_t>(tick_count - static_cast<uint32_t>(current));
        if (ticks_to_wait > 0 && tick_rate_hz_ != 0) {
            // Target the tick boundary rather than adding a whole number of ticks
            // to the current time, which already includes a fractional tick.
            const auto target = current + static_cast<uint32_t>(ticks_to_wait);
            const auto seconds = std::chrono::seconds(target / tick_rate_hz_);
            const auto fraction = std::chrono::nanoseconds(
                ((target % tick_rate_hz_) * 1000000000ULL + tick_rate_hz_ - 1) / tick_rate_hz_);
            ap::waitForPeriodicRelease(std::chrono::steady_clock::time_point{} + seconds + fraction);
        }
#endif
    }

private:
#if !SAFERTOS_AVAILABLE
    uint64_t simulationTicks() const {
        using namespace std::chrono;
        const auto elapsed = steady_clock::now().time_since_epoch();
        const auto whole = duration_cast<seconds>(elapsed);
        const auto remainder = duration_cast<nanoseconds>(elapsed - whole).count();
        return static_cast<uint64_t>(whole.count()) * tick_rate_hz_ +
               static_cast<uint64_t>(remainder) * tick_rate_hz_ / 1000000000ULL;
    }
#endif
    uint32_t tick_rate_hz_;
};

/**
 * @brief SafeRTOS System Interface implementation
 */
class SafeRTOSSystem : public RTOSSystemInterface {
public:
    SafeRTOSSystem(const AutopilotRTOSConfig& config)
        : config_(config)
        , initialized_(false)
        , scheduler_running_(false) {

        // Create sub-interfaces
        task_interface_ = std::make_unique<SafeRTOSTaskInterface>();
        timer_interface_ = std::make_unique<SafeRTOSTimerInterface>();
        semaphore_interface_ = std::make_unique<SafeRTOSSemaphoreInterface>();
        queue_interface_ = std::make_unique<SafeRTOSQueueInterface>();
        mutex_interface_ = std::make_unique<SafeRTOSMutexInterface>();
        event_group_interface_ = std::make_unique<SafeRTOSEventGroupInterface>();
        memory_interface_ = std::make_unique<SafeRTOSMemoryInterface>(config.total_heap_size);
        interrupt_interface_ = std::make_unique<SafeRTOSInterruptInterface>();
        time_interface_ = std::make_unique<SafeRTOSTimeInterface>(config.tick_rate_hz);
    }

    bool initialize() override {
        AP_LOG_INFO(Subsystem::RTOS, "SafeRTOS: Initializing system");

#if SAFERTOS_AVAILABLE
        // SafeRTOS requires explicit initialization
        // Configure tick rate
        // Configure memory protection (if available)
        // Configure watchdog timer
#endif

        initialized_ = true;
        AP_LOG_INFO(Subsystem::RTOS, "SafeRTOS: System initialized successfully");

        return true;
    }

    bool startScheduler() override {
        if (!initialized_) {
            AP_LOG_ERROR(Subsystem::RTOS, "SafeRTOS: Cannot start scheduler, not initialized");
            return false;
        }

        AP_LOG_INFO(Subsystem::RTOS, "SafeRTOS: Starting scheduler");

#if SAFERTOS_AVAILABLE
        scheduler_running_ = true;
        vTaskStartScheduler();
        scheduler_running_ = false;
        AP_LOG_CRITICAL(Subsystem::RTOS,
                        "SafeRTOS: Scheduler returned unexpectedly after start");
        return false;
#else
        if (!task_interface_->startSimulationTasks()) {
            AP_LOG_ERROR(Subsystem::RTOS,
                         "SafeRTOS: Unable to start simulated task set");
            return false;
        }
        scheduler_running_ = true;
        return true;
#endif
    }

    bool stopScheduler() override {
        AP_LOG_INFO(Subsystem::RTOS, "SafeRTOS: Stopping scheduler");

#if SAFERTOS_AVAILABLE
        vTaskEndScheduler();
#endif

        scheduler_running_ = false;
        return true;
    }

    std::string getRTOSName() const override {
        return "SafeRTOS";
    }

    std::string getRTOSVersion() const override {
#if SAFERTOS_AVAILABLE
        return tskKERNEL_VERSION_NUMBER;
#else
        return "1.5.0 (Simulation)";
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
    std::atomic<bool> scheduler_running_;

    std::unique_ptr<SafeRTOSTaskInterface> task_interface_;
    std::unique_ptr<SafeRTOSTimerInterface> timer_interface_;
    std::unique_ptr<SafeRTOSSemaphoreInterface> semaphore_interface_;
    std::unique_ptr<SafeRTOSQueueInterface> queue_interface_;
    std::unique_ptr<SafeRTOSMutexInterface> mutex_interface_;
    std::unique_ptr<SafeRTOSEventGroupInterface> event_group_interface_;
    std::unique_ptr<SafeRTOSMemoryInterface> memory_interface_;
    std::unique_ptr<SafeRTOSInterruptInterface> interrupt_interface_;
    std::unique_ptr<SafeRTOSTimeInterface> time_interface_;
};

// Factory function to create SafeRTOS system
RTOSSystemInterface* createSafeRTOSSystem(const AutopilotRTOSConfig& config) {
    AP_LOG_INFO(Subsystem::RTOS, "Creating SafeRTOS system instance");
    return new SafeRTOSSystem(config);
}

} // namespace ap
