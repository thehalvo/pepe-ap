#ifndef AP_RTOS_INTEGRATION_SPECIFICATION_H
#define AP_RTOS_INTEGRATION_SPECIFICATION_H

#include <vector>
#include <cstdint>
#include <functional>
#include <string>

namespace ap {

/**
 * @brief RTOS Priority Levels for different tasks in the autopilot system
 * 
 * The priorities are based on the timing requirements and criticality of each subsystem.
 * Higher values indicate higher priority tasks.
 */
enum class RTOSPriority : uint8_t {
    IDLE = 0,                   // Idle task priority
    LOGGING = 10,               // Logging and diagnostics
    MONITORING = 20,            // System monitoring
    DATA_RECORDING = 30,        // Data recording for post-flight analysis
    MODE_MANAGER = 40,          // Mode manager updates
    DISPLAY_UPDATES = 50,       // Cockpit display updates
    ENVELOPE_PROTECTION = 60,   // Flight envelope protection
    STALL_PROTECTION = 70,      // Stall protection system
    AUTOPILOT_MODES = 80,       // Autopilot mode logic
    DATA_FUSION = 90,           // Sensor data fusion
    CONTROL_LAWS = 100,         // Control law computation
    SENSOR_PROCESSING = 110,    // Sensor data acquisition and processing
    CRITICAL_ALARM = 120,       // Critical alarm handling
    SYSTEM_MONITOR = 127        // Highest priority system monitoring
};

/**
 * @brief RTOS Task Timing Categories for different subsystems
 * 
 * Defines the timing requirements for each task category.
 */
enum class RTOSTimingCategory {
    CRITICAL_CONTROL,   // 50Hz (20ms) - Flight control computers, control laws
    SENSOR_PROCESSING,  // 40Hz (25ms) - Sensor interfaces, data fusion
    PROTECTION_SYSTEMS, // Flight envelope and stall protection at 50 Hz
    MODE_MANAGEMENT,    // 10Hz (100ms) - Autopilot mode logic, flight director
    MONITORING,         // 5Hz (200ms) - System monitoring, health checks
    BACKGROUND          // Low priority background tasks
};

/**
 * @brief RTOS Task Status
 * 
 * Represents the current status of a task.
 */
enum class RTOSTaskStatus {
    CREATED,    // Task has been created but not started
    RUNNING,    // Task is currently running
    BLOCKED,    // Task is blocked waiting for resources
    SUSPENDED,  // Task has been suspended
    DELETED     // Task has been deleted
};

/**
 * @brief RTOS Task Statistics
 * 
 * Contains runtime statistics for a task.
 */
struct RTOSTaskStats {
    uint32_t total_runtime_us;       // Total runtime in microseconds
    uint32_t last_runtime_us;        // Last runtime in microseconds
    uint32_t max_runtime_us;         // Maximum runtime in microseconds
    uint32_t deadline_misses;        // Number of deadline misses
    uint32_t execution_count;        // Number of times the task has executed
    float cpu_usage_percent;         // CPU usage as a percentage
    uint32_t stack_high_water_mark;  // Stack high water mark in bytes
};

enum class RTOSPartition : uint8_t {
    UNASSIGNED, FLIGHT_CONTROL, SENSOR_PROCESSING, MODE_MANAGEMENT,
    ENVELOPE_PROTECTION, STALL_PROTECTION, MONITORING, DISPLAY, BACKGROUND
};

struct RTOSTaskConfig;

struct RTOSTaskPartitionStatus {
    RTOSPartition partition = RTOSPartition::UNASSIGNED;
    uint32_t memory_domain = 0;
    uint32_t fault_domain = 0;
    uint32_t period_ms = 0;
    uint32_t execution_budget_ms = 0;
};

/**
 * @brief RTOS Task Interface
 * 
 * Defines the interface for creating and managing RTOS tasks.
 */
class RTOSTaskInterface {
public:
    /**
     * @brief Virtual destructor
     */
    virtual ~RTOSTaskInterface() = default;

    /**
     * @brief Create a new task
     * 
     * @param name Task name
     * @param priority Task priority
     * @param stack_size Stack size in bytes
     * @param task_function Task function to execute
     * @param args Arguments to pass to the task function
     * @return bool True if task was created successfully
     */
    virtual bool createTask(const std::string& name, 
                          RTOSPriority priority,
                          uint32_t stack_size,
                          std::function<void()> task_function) = 0;

    // Create a dormant task with an enforced budget and protected memory.
    // Read the applied settings from the kernel before starting any tasks.
    // A zero domain denotes unavailable or unprotected resources.
    virtual bool createPartitionedTask(const RTOSTaskConfig&, std::function<void()>) {
        return false;
    }
    virtual bool getTaskPartition(const std::string&, RTOSTaskPartitionStatus&) const {
        return false;
    }

    /**
     * @brief Delete a task
     * 
     * @param name Task name
     * @return bool True if task was deleted successfully
     */
    virtual bool deleteTask(const std::string& name) = 0;

    /**
     * @brief Suspend a task
     * 
     * @param name Task name
     * @return bool True if task was suspended successfully
     */
    virtual bool suspendTask(const std::string& name) = 0;

    /**
     * @brief Resume a task
     * 
     * @param name Task name
     * @return bool True if task was resumed successfully
     */
    virtual bool resumeTask(const std::string& name) = 0;

    /**
     * @brief Get task statistics
     * 
     * @param name Task name
     * @return RTOSTaskStats Task statistics
     */
    virtual RTOSTaskStats getTaskStats(const std::string& name) const = 0;

    /**
     * @brief Get task status
     * 
     * @param name Task name
     * @return RTOSTaskStatus Task status
     */
    virtual RTOSTaskStatus getTaskStatus(const std::string& name) const = 0;
};

/**
 * @brief RTOS Timer Interface
 * 
 * Defines the interface for creating and managing RTOS timers.
 */
class RTOSTimerInterface {
public:
    /**
     * @brief Virtual destructor
     */
    virtual ~RTOSTimerInterface() = default;

    /**
     * @brief Create a timer
     * 
     * @param name Timer name
     * @param period_ms Timer period in milliseconds
     * @param is_periodic True if timer is periodic, false if one-shot
     * @param callback Function to call when timer expires
     * @return bool True if timer was created successfully
     */
    virtual bool createTimer(const std::string& name,
                           uint32_t period_ms,
                           bool is_periodic,
                           std::function<void()> callback) = 0;

    /**
     * @brief Start a timer
     * 
     * @param name Timer name
     * @return bool True if timer was started successfully
     */
    virtual bool startTimer(const std::string& name) = 0;

    /**
     * @brief Stop a timer
     * 
     * @param name Timer name
     * @return bool True if timer was stopped successfully
     */
    virtual bool stopTimer(const std::string& name) = 0;

    /**
     * @brief Reset a timer
     * 
     * @param name Timer name
     * @return bool True if timer was reset successfully
     */
    virtual bool resetTimer(const std::string& name) = 0;

    /**
     * @brief Delete a timer
     * 
     * @param name Timer name
     * @return bool True if timer was deleted successfully
     */
    virtual bool deleteTimer(const std::string& name) = 0;
};

/**
 * @brief RTOS Semaphore Interface
 * 
 * Defines the interface for creating and managing RTOS semaphores.
 */
class RTOSSemaphoreInterface {
public:
    /**
     * @brief Virtual destructor
     */
    virtual ~RTOSSemaphoreInterface() = default;

    /**
     * @brief Create a binary semaphore
     * 
     * @param name Semaphore name
     * @param initial_count Initial count (0 or 1)
     * @return bool True if semaphore was created successfully
     */
    virtual bool createBinarySemaphore(const std::string& name, uint32_t initial_count) = 0;

    /**
     * @brief Create a counting semaphore
     * 
     * @param name Semaphore name
     * @param initial_count Initial count
     * @param max_count Maximum count
     * @return bool True if semaphore was created successfully
     */
    virtual bool createCountingSemaphore(const std::string& name, 
                                      uint32_t initial_count, 
                                      uint32_t max_count) = 0;

    /**
     * @brief Take a semaphore
     * 
     * @param name Semaphore name
     * @param timeout_ms Timeout in milliseconds (0 for no timeout)
     * @return bool True if semaphore was taken successfully
     */
    virtual bool takeSemaphore(const std::string& name, uint32_t timeout_ms) = 0;

    /**
     * @brief Give a semaphore
     * 
     * @param name Semaphore name
     * @return bool True if semaphore was given successfully
     */
    virtual bool giveSemaphore(const std::string& name) = 0;

    /**
     * @brief Delete a semaphore
     * 
     * @param name Semaphore name
     * @return bool True if semaphore was deleted successfully
     */
    virtual bool deleteSemaphore(const std::string& name) = 0;
};

/**
 * @brief RTOS Queue Interface
 * 
 * Defines the interface for creating and managing RTOS queues.
 */
class RTOSQueueInterface {
public:
    /**
     * @brief Virtual destructor
     */
    virtual ~RTOSQueueInterface() = default;

    /**
     * @brief Create a queue
     * 
     * @param name Queue name
     * @param item_size Size of each item in bytes
     * @param queue_length Maximum number of items in the queue
     * @return bool True if queue was created successfully
     */
    virtual bool createQueue(const std::string& name,
                           uint32_t item_size,
                           uint32_t queue_length) = 0;

    /**
     * @brief Send an item to a queue
     * 
     * @param name Queue name
     * @param item Pointer to the item to send
     * @param timeout_ms Timeout in milliseconds (0 for no timeout)
     * @return bool True if item was sent successfully
     */
    virtual bool sendToQueue(const std::string& name,
                           const void* item,
                           uint32_t timeout_ms) = 0;

    /**
     * @brief Receive an item from a queue
     * 
     * @param name Queue name
     * @param buffer Buffer to store the received item
     * @param timeout_ms Timeout in milliseconds (0 for no timeout)
     * @return bool True if item was received successfully
     */
    virtual bool receiveFromQueue(const std::string& name,
                                void* buffer,
                                uint32_t timeout_ms) = 0;

    /**
     * @brief Peek at an item in a queue without removing it
     * 
     * @param name Queue name
     * @param buffer Buffer to store the peeked item
     * @return bool True if item was peeked successfully
     */
    virtual bool peekQueue(const std::string& name, void* buffer) = 0;

    /**
     * @brief Get the number of items in a queue
     * 
     * @param name Queue name
     * @return uint32_t Number of items in the queue
     */
    virtual uint32_t getQueueCount(const std::string& name) const = 0;

    /**
     * @brief Delete a queue
     * 
     * @param name Queue name
     * @return bool True if queue was deleted successfully
     */
    virtual bool deleteQueue(const std::string& name) = 0;
};

/**
 * @brief RTOS Mutex Interface
 * 
 * Defines the interface for creating and managing RTOS mutexes.
 */
class RTOSMutexInterface {
public:
    /**
     * @brief Virtual destructor
     */
    virtual ~RTOSMutexInterface() = default;

    /**
     * @brief Create a mutex
     * 
     * @param name Mutex name
     * @return bool True if mutex was created successfully
     */
    virtual bool createMutex(const std::string& name) = 0;

    /**
     * @brief Take a mutex
     * 
     * @param name Mutex name
     * @param timeout_ms Timeout in milliseconds (0 for no timeout)
     * @return bool True if mutex was taken successfully
     */
    virtual bool takeMutex(const std::string& name, uint32_t timeout_ms) = 0;

    /**
     * @brief Give a mutex
     * 
     * @param name Mutex name
     * @return bool True if mutex was given successfully
     */
    virtual bool giveMutex(const std::string& name) = 0;

    /**
     * @brief Delete a mutex
     * 
     * @param name Mutex name
     * @return bool True if mutex was deleted successfully
     */
    virtual bool deleteMutex(const std::string& name) = 0;
};

/**
 * @brief RTOS Event Group Interface
 * 
 * Defines the interface for creating and managing RTOS event groups.
 */
class RTOSEventGroupInterface {
public:
    /**
     * @brief Virtual destructor
     */
    virtual ~RTOSEventGroupInterface() = default;

    /**
     * @brief Create an event group
     * 
     * @param name Event group name
     * @return bool True if event group was created successfully
     */
    virtual bool createEventGroup(const std::string& name) = 0;

    /**
     * @brief Set bits in an event group
     * 
     * @param name Event group name
     * @param bits Bits to set
     * @return bool True if bits were set successfully
     */
    virtual bool setBits(const std::string& name, uint32_t bits) = 0;

    /**
     * @brief Clear bits in an event group
     * 
     * @param name Event group name
     * @param bits Bits to clear
     * @return bool True if bits were cleared successfully
     */
    virtual bool clearBits(const std::string& name, uint32_t bits) = 0;

    /**
     * @brief Wait for bits in an event group
     * 
     * @param name Event group name
     * @param bits Bits to wait for
     * @param clear_on_exit Clear bits when exiting the function
     * @param wait_for_all Wait for all bits to be set (true) or any bit (false)
     * @param timeout_ms Timeout in milliseconds (0 for no timeout)
     * @return uint32_t The bits that were set when the function returned
     */
    virtual uint32_t waitBits(const std::string& name,
                             uint32_t bits,
                             bool clear_on_exit,
                             bool wait_for_all,
                             uint32_t timeout_ms) = 0;

    /**
     * @brief Get the current bits in an event group
     * 
     * @param name Event group name
     * @return uint32_t The current bits in the event group
     */
    virtual uint32_t getBits(const std::string& name) const = 0;

    /**
     * @brief Delete an event group
     * 
     * @param name Event group name
     * @return bool True if event group was deleted successfully
     */
    virtual bool deleteEventGroup(const std::string& name) = 0;
};

/**
 * @brief RTOS Memory Management Interface
 * 
 * Defines the interface for RTOS memory management.
 */
class RTOSMemoryInterface {
public:
    /**
     * @brief Virtual destructor
     */
    virtual ~RTOSMemoryInterface() = default;

    /**
     * @brief Allocate memory from the RTOS heap
     * 
     * @param size Size of memory to allocate in bytes
     * @return void* Pointer to allocated memory or nullptr if allocation failed
     */
    virtual void* allocate(uint32_t size) = 0;

    /**
     * @brief Free memory allocated from the RTOS heap
     * 
     * @param ptr Pointer to memory to free
     */
    virtual void free(void* ptr) = 0;

    /**
     * @brief Get the size of the RTOS heap
     * 
     * @return uint32_t Size of the RTOS heap in bytes
     */
    virtual uint32_t getHeapSize() const = 0;

    /**
     * @brief Get the amount of free memory in the RTOS heap
     * 
     * @return uint32_t Amount of free memory in the RTOS heap in bytes
     */
    virtual uint32_t getFreeHeapSize() const = 0;

    /**
     * @brief Get the smallest amount of free memory that has ever existed in the RTOS heap
     * 
     * @return uint32_t Smallest amount of free memory in bytes
     */
    virtual uint32_t getMinimumFreeHeapSize() const = 0;
};

/**
 * @brief RTOS Interrupt Management Interface
 * 
 * Defines the interface for RTOS interrupt management.
 */
class RTOSInterruptInterface {
public:
    /**
     * @brief Virtual destructor
     */
    virtual ~RTOSInterruptInterface() = default;

    /**
     * @brief Enter a critical section (disable interrupts)
     * 
     * @return uint32_t Previous interrupt state (to be used with exitCriticalSection)
     */
    virtual uint32_t enterCriticalSection() = 0;

    /**
     * @brief Exit a critical section (restore interrupts)
     * 
     * @param state Previous interrupt state (from enterCriticalSection)
     */
    virtual void exitCriticalSection(uint32_t state) = 0;

    /**
     * @brief Globally disable interrupts
     */
    virtual void disableInterrupts() = 0;

    /**
     * @brief Globally enable interrupts
     */
    virtual void enableInterrupts() = 0;

    /**
     * @brief Check if interrupts are enabled
     * 
     * @return bool True if interrupts are enabled
     */
    virtual bool areInterruptsEnabled() const = 0;
};

/**
 * @brief RTOS Time Interface
 * 
 * Defines the interface for RTOS time management.
 */
class RTOSTimeInterface {
public:
    /**
     * @brief Virtual destructor
     */
    virtual ~RTOSTimeInterface() = default;

    /**
     * @brief Get the current tick count
     * 
     * @return uint32_t Current tick count
     */
    virtual uint32_t getTickCount() const = 0;

    /**
     * @brief Get the tick frequency in Hz
     * 
     * @return uint32_t Tick frequency in Hz
     */
    virtual uint32_t getTickFrequency() const = 0;

    /**
     * @brief Convert milliseconds to ticks
     * 
     * @param ms Time in milliseconds
     * @return uint32_t Equivalent time in ticks
     */
    virtual uint32_t millisecondsToTicks(uint32_t ms) const = 0;

    /**
     * @brief Convert ticks to milliseconds
     * 
     * @param ticks Time in ticks
     * @return uint32_t Equivalent time in milliseconds
     */
    virtual uint32_t ticksToMilliseconds(uint32_t ticks) const = 0;

    /**
     * @brief Delay the current task for a specified number of milliseconds
     * 
     * @param ms Time to delay in milliseconds
     */
    virtual void delayMilliseconds(uint32_t ms) = 0;

    /**
     * @brief Delay the current task until a specified tick count
     * 
     * @param tick_count Tick count to delay until
     */
    virtual void delayUntilTick(uint32_t tick_count) = 0;
};

/**
 * @brief RTOS System Interface
 * 
 * Defines the main interface for RTOS system management.
 */
class RTOSSystemInterface {
public:
    /**
     * @brief Virtual destructor
     */
    virtual ~RTOSSystemInterface() = default;

    /**
     * @brief Initialize the RTOS
     * 
     * @return bool True if RTOS was initialized successfully
     */
    virtual bool initialize() = 0;

    /**
     * @brief Start the RTOS scheduler
     * 
     * @return bool True if scheduler was started successfully
     */
    virtual bool startScheduler() = 0;

    /**
     * @brief Stop the RTOS scheduler
     * 
     * @return bool True if scheduler was stopped successfully
     */
    virtual bool stopScheduler() = 0;

    /**
     * @brief Get the name of the RTOS
     * 
     * @return std::string RTOS name
     */
    virtual std::string getRTOSName() const = 0;

    /**
     * @brief Get the version of the RTOS
     * 
     * @return std::string RTOS version
     */
    virtual std::string getRTOSVersion() const = 0;

    /**
     * @brief Get the task interface
     * 
     * @return RTOSTaskInterface* Task interface
     */
    virtual RTOSTaskInterface* getTaskInterface() = 0;

    /**
     * @brief Get the timer interface
     * 
     * @return RTOSTimerInterface* Timer interface
     */
    virtual RTOSTimerInterface* getTimerInterface() = 0;

    /**
     * @brief Get the semaphore interface
     * 
     * @return RTOSSemaphoreInterface* Semaphore interface
     */
    virtual RTOSSemaphoreInterface* getSemaphoreInterface() = 0;

    /**
     * @brief Get the queue interface
     * 
     * @return RTOSQueueInterface* Queue interface
     */
    virtual RTOSQueueInterface* getQueueInterface() = 0;

    /**
     * @brief Get the mutex interface
     * 
     * @return RTOSMutexInterface* Mutex interface
     */
    virtual RTOSMutexInterface* getMutexInterface() = 0;

    /**
     * @brief Get the event group interface
     * 
     * @return RTOSEventGroupInterface* Event group interface
     */
    virtual RTOSEventGroupInterface* getEventGroupInterface() = 0;

    /**
     * @brief Get the memory interface
     * 
     * @return RTOSMemoryInterface* Memory interface
     */
    virtual RTOSMemoryInterface* getMemoryInterface() = 0;

    /**
     * @brief Get the interrupt interface
     * 
     * @return RTOSInterruptInterface* Interrupt interface
     */
    virtual RTOSInterruptInterface* getInterruptInterface() = 0;

    /**
     * @brief Get the time interface
     * 
     * @return RTOSTimeInterface* Time interface
     */
    virtual RTOSTimeInterface* getTimeInterface() = 0;
};

/**
 * @brief RTOS Task Configuration
 * 
 * Configuration structure for RTOS tasks.
 */
struct RTOSTaskConfig {
    std::string name;                   // Task name
    RTOSPriority priority;              // Task priority
    uint32_t stack_size;                // Stack size in bytes
    RTOSTimingCategory timing_category; // Timing category
    uint32_t period_ms;                 // Period in milliseconds
    uint32_t max_execution_time_ms;     // Maximum execution time in milliseconds
    bool is_periodic;                   // True if task is periodic
    RTOSPartition partition = RTOSPartition::UNASSIGNED;
};

/**
 * @brief Autopilot RTOS Configuration
 * 
 * Configuration structure for the Autopilot RTOS.
 */
struct AutopilotRTOSConfig {
    uint32_t cpu_clock_hz;              // CPU clock frequency in Hz
    uint32_t tick_rate_hz;              // RTOS tick rate in Hz
    uint32_t total_heap_size;           // Total heap size in bytes
    uint32_t stack_overflow_protection; // Stack overflow protection margin in bytes
    uint32_t idle_task_stack_size;      // Idle task stack size in bytes
    uint32_t timer_task_stack_size;     // Timer task stack size in bytes
    uint32_t timer_queue_length;        // Timer queue length
    uint32_t system_stack_size;         // System stack size in bytes
    bool use_static_allocation;         // True if using static allocation
    bool use_preemption;                // True if using preemption
    bool use_time_slicing;              // True if using time slicing
    bool use_idle_hook;                 // True if using idle hook
    bool use_tick_hook;                 // True if using tick hook
    bool use_stats_formatting_functions;// True if using stats formatting functions
    bool use_trace_facility;            // True if using trace facility
    bool use_runtime_stats;             // True if using runtime stats
    bool require_partitioning = false;
};

/**
 * @brief RTOS Certification Level
 * 
 * Enumeration of the different certification levels for RTOSes.
 */
enum class RTOSCertificationLevel {
    NONE,                    // No certification
    DO_178B_LEVEL_E,         // DO-178B Level E (no safety impact)
    DO_178B_LEVEL_D,         // DO-178B Level D (minor)
    DO_178B_LEVEL_C,         // DO-178B Level C (major)
    DO_178B_LEVEL_B,         // DO-178B Level B (hazardous)
    DO_178B_LEVEL_A,         // DO-178B Level A (catastrophic)
    DO_178C_LEVEL_E,         // DO-178C Level E (no safety impact)
    DO_178C_LEVEL_D,         // DO-178C Level D (minor)
    DO_178C_LEVEL_C,         // DO-178C Level C (major)
    DO_178C_LEVEL_B,         // DO-178C Level B (hazardous)
    DO_178C_LEVEL_A,         // DO-178C Level A (catastrophic)
    IEC_61508_SIL1,          // IEC 61508 SIL 1
    IEC_61508_SIL2,          // IEC 61508 SIL 2
    IEC_61508_SIL3,          // IEC 61508 SIL 3
    IEC_61508_SIL4,          // IEC 61508 SIL 4
};

/**
 * @brief RTOS Information
 * 
 * Information about the RTOS.
 */
struct RTOSInfo {
    std::string name;                       // RTOS name
    std::string version;                    // RTOS version
    std::string vendor;                     // RTOS vendor
    RTOSCertificationLevel certification;   // RTOS certification level
    bool supports_smp;                      // True if RTOS supports symmetric multiprocessing
    bool supports_time_partitioning;        // True if RTOS supports time partitioning
    bool supports_space_partitioning;       // True if RTOS supports space partitioning
    bool supports_mode_changes;             // True if RTOS supports mode changes
    bool supports_resource_monitoring;      // True if RTOS supports resource monitoring
    bool supports_deadline_monitoring;      // True if RTOS supports deadline monitoring
    bool supports_mixed_criticality;        // True if RTOS supports mixed criticality
};

/**
 * @brief RTOS Factory Interface
 * 
 * Interface for creating RTOS instances.
 */
class RTOSFactoryInterface {
public:
    /**
     * @brief Virtual destructor
     */
    virtual ~RTOSFactoryInterface() = default;

    /**
     * @brief Create an RTOS instance
     * 
     * @param config RTOS configuration
     * @return RTOSSystemInterface* RTOS system interface
     */
    virtual RTOSSystemInterface* createRTOS(const AutopilotRTOSConfig& config) = 0;

    /**
     * @brief Get available RTOS information
     * 
     * @return std::vector<RTOSInfo> Available RTOS information
     */
    virtual std::vector<RTOSInfo> getAvailableRTOSInfo() const = 0;

    /**
     * @brief Check if an RTOS is available
     * 
     * @param name RTOS name
     * @return bool True if RTOS is available
     */
    virtual bool isRTOSAvailable(const std::string& name) const = 0;
};

} // namespace ap

#endif // AP_RTOS_INTEGRATION_SPECIFICATION_H
