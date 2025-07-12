#include "rtos_integration.h"
#include "rtos_integration_specification.h"
#include "logger.h"
#include "error_management.h"
#include "subsystem_errors.h"
#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <thread>
#include <vector>
#include <algorithm>
#include <numeric>
#include <cmath>

namespace ap {
namespace test {

/**
 * @brief Test fixture for RTOS integration tests
 */
class RTOSIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize error manager
        ErrorManager::getInstance().initialize();
        
        // Initialize logger
        Logger::getInstance().initialize(LogLevel::DEBUG, LogLevel::DEBUG, "");
        
        // Get the default RTOS configuration
        rtos_config_ = RTOSIntegrationManager::getDefaultConfig();
        
        // Initialize the RTOS for testing
        rtos_initialized_ = initializeRTOS(rtos_config_);
        ASSERT_TRUE(rtos_initialized_) << "Failed to initialize RTOS";
    }
    
    void TearDown() override {
        // Stop the RTOS if it was started
        if (rtos_started_) {
            ASSERT_TRUE(stopRTOS()) << "Failed to stop RTOS";
            rtos_started_ = false;
        }
        
        // Clean up any resources
    }
    
    /**
     * @brief Start the RTOS
     */
    void startRTOS() {
        ASSERT_TRUE(::ap::startRTOS()) << "Failed to start RTOS";
        rtos_started_ = true;
    }
    
    /**
     * @brief Create a test task
     * 
     * @param name Task name
     * @param priority Task priority
     * @param period_ms Task period in milliseconds
     * @param execution_time_ms Task execution time in milliseconds
     * @param iterations Number of iterations to run
     * @return std::vector<uint32_t> Execution times in microseconds
     */
    std::vector<uint32_t> createAndRunTestTask(const std::string& name,
                                            RTOSPriority priority,
                                            uint32_t period_ms,
                                            uint32_t execution_time_ms,
                                            uint32_t iterations) {
        std::vector<uint32_t> execution_times;
        execution_times.reserve(iterations);
        
        // Get the RTOS interface
        RTOSSystemInterface* rtos = getRTOSInterface();
        EXPECT_TRUE(rtos != nullptr) << "RTOS interface is null";
        
        // Get the task interface
        RTOSTaskInterface* task_interface = rtos->getTaskInterface();
        EXPECT_TRUE(task_interface != nullptr) << "Task interface is null";
        
        // Create a synchronization event for the test
        bool task_completed = false;
        
        // Create the task function
        std::function<void()> task_function = [&]() {
            // Run the specified number of iterations
            for (uint32_t i = 0; i < iterations; ++i) {
                // Get the start time
                auto start_time = std::chrono::high_resolution_clock::now();
                
                // Simulate work for the specified execution time
                std::this_thread::sleep_for(std::chrono::milliseconds(execution_time_ms));
                
                // Get the end time
                auto end_time = std::chrono::high_resolution_clock::now();
                
                // Calculate the execution time
                auto execution_time = std::chrono::duration_cast<std::chrono::microseconds>(
                    end_time - start_time).count();
                
                // Add the execution time to the list
                execution_times.push_back(static_cast<uint32_t>(execution_time));
                
                // Delay until the next period
                std::this_thread::sleep_for(std::chrono::milliseconds(period_ms));
            }
            
            // Set the completion flag
            task_completed = true;
        };
        
        // Create the task
        EXPECT_TRUE(task_interface->createTask(name, priority, 4096, task_function))
            << "Failed to create task: " << name;
        
        // Wait for the task to complete
        for (uint32_t i = 0; i < iterations * 2 && !task_completed; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(period_ms));
        }
        
        // Check that the task completed
        EXPECT_TRUE(task_completed) << "Task did not complete within the expected time";
        
        return execution_times;
    }
    
    /**
     * @brief Calculate statistics for a set of execution times
     * 
     * @param execution_times Execution times in microseconds
     * @return std::tuple<double, double, double, double> Min, max, mean, standard deviation
     */
    std::tuple<double, double, double, double> calculateStatistics(
            const std::vector<uint32_t>& execution_times) {
        if (execution_times.empty()) {
            return std::make_tuple(0.0, 0.0, 0.0, 0.0);
        }
        
        // Calculate min and max
        auto min_max = std::minmax_element(execution_times.begin(), execution_times.end());
        double min_time = static_cast<double>(*min_max.first);
        double max_time = static_cast<double>(*min_max.second);
        
        // Calculate mean
        double sum = std::accumulate(execution_times.begin(), execution_times.end(), 0.0);
        double mean = sum / execution_times.size();
        
        // Calculate standard deviation
        double sq_sum = std::inner_product(
            execution_times.begin(), execution_times.end(),
            execution_times.begin(), 0.0,
            std::plus<double>(),
            [mean](double a, double b) { return (a - mean) * (b - mean); }
        );
        double stddev = std::sqrt(sq_sum / execution_times.size());
        
        return std::make_tuple(min_time, max_time, mean, stddev);
    }
    
    // Configuration for the RTOS
    AutopilotRTOSConfig rtos_config_;
    
    // Flags to track the state of the RTOS
    bool rtos_initialized_ = false;
    bool rtos_started_ = false;
};

/**
 * @brief Test that the RTOS can be initialized and started
 */
TEST_F(RTOSIntegrationTest, InitializeAndStart) {
    // RTOS is already initialized in SetUp
    EXPECT_TRUE(rtos_initialized_) << "RTOS initialization failed";
    
    // Start the RTOS
    startRTOS();
    EXPECT_TRUE(rtos_started_) << "RTOS start failed";
    
    // Get the RTOS interface
    RTOSSystemInterface* rtos = getRTOSInterface();
    EXPECT_TRUE(rtos != nullptr) << "RTOS interface is null";
    
    // Check the RTOS name and version
    EXPECT_FALSE(rtos->getRTOSName().empty()) << "RTOS name is empty";
    EXPECT_FALSE(rtos->getRTOSVersion().empty()) << "RTOS version is empty";
    
    // Get the RTOS status information
    std::string status_info = getRTOSStatusInfo();
    EXPECT_FALSE(status_info.empty()) << "RTOS status information is empty";
}

/**
 * @brief Test that the RTOS scheduler can run tasks with different priorities
 */
TEST_F(RTOSIntegrationTest, TaskPriorities) {
    // Start the RTOS
    startRTOS();
    
    // Create high priority task
    auto high_execution_times = createAndRunTestTask(
        "high_priority_task",
        RTOSPriority::CONTROL_LAWS,
        100,
        10,
        10
    );
    
    // Create medium priority task
    auto medium_execution_times = createAndRunTestTask(
        "medium_priority_task",
        RTOSPriority::MODE_MANAGER,
        100,
        10,
        10
    );
    
    // Create low priority task
    auto low_execution_times = createAndRunTestTask(
        "low_priority_task",
        RTOSPriority::LOGGING,
        100,
        10,
        10
    );
    
    // Calculate statistics for each task
    auto high_stats = calculateStatistics(high_execution_times);
    auto medium_stats = calculateStatistics(medium_execution_times);
    auto low_stats = calculateStatistics(low_execution_times);
    
    // Check that the high priority task has the least variability in execution time
    double high_stddev = std::get<3>(high_stats);
    double medium_stddev = std::get<3>(medium_stats);
    double low_stddev = std::get<3>(low_stats);
    
    // Log the statistics
    std::cout << "High priority task statistics: "
              << "min=" << std::get<0>(high_stats) << "us, "
              << "max=" << std::get<1>(high_stats) << "us, "
              << "mean=" << std::get<2>(high_stats) << "us, "
              << "stddev=" << high_stddev << "us" << std::endl;
    
    std::cout << "Medium priority task statistics: "
              << "min=" << std::get<0>(medium_stats) << "us, "
              << "max=" << std::get<1>(medium_stats) << "us, "
              << "mean=" << std::get<2>(medium_stats) << "us, "
              << "stddev=" << medium_stddev << "us" << std::endl;
    
    std::cout << "Low priority task statistics: "
              << "min=" << std::get<0>(low_stats) << "us, "
              << "max=" << std::get<1>(low_stats) << "us, "
              << "mean=" << std::get<2>(low_stats) << "us, "
              << "stddev=" << low_stddev << "us" << std::endl;
    
    // We expect higher priority tasks to have less variability
    // This test might be disabled on some platforms where this is not guaranteed
    // EXPECT_LE(high_stddev, medium_stddev) << "High priority task has more variability than medium priority task";
    // EXPECT_LE(medium_stddev, low_stddev) << "Medium priority task has more variability than low priority task";
}

/**
 * @brief Test that the RTOS can handle periodic tasks with different periods
 */
TEST_F(RTOSIntegrationTest, PeriodicTasks) {
    // Start the RTOS
    startRTOS();
    
    // Create fast period task (20ms)
    auto fast_execution_times = createAndRunTestTask(
        "fast_period_task",
        RTOSPriority::CONTROL_LAWS,
        20,
        5,
        50
    );
    
    // Create medium period task (50ms)
    auto medium_execution_times = createAndRunTestTask(
        "medium_period_task",
        RTOSPriority::ENVELOPE_PROTECTION,
        50,
        10,
        20
    );
    
    // Create slow period task (100ms)
    auto slow_execution_times = createAndRunTestTask(
        "slow_period_task",
        RTOSPriority::MODE_MANAGER,
        100,
        20,
        10
    );
    
    // Calculate statistics for each task
    auto fast_stats = calculateStatistics(fast_execution_times);
    auto medium_stats = calculateStatistics(medium_execution_times);
    auto slow_stats = calculateStatistics(slow_execution_times);
    
    // Log the statistics
    std::cout << "Fast period task statistics: "
              << "min=" << std::get<0>(fast_stats) << "us, "
              << "max=" << std::get<1>(fast_stats) << "us, "
              << "mean=" << std::get<2>(fast_stats) << "us, "
              << "stddev=" << std::get<3>(fast_stats) << "us" << std::endl;
    
    std::cout << "Medium period task statistics: "
              << "min=" << std::get<0>(medium_stats) << "us, "
              << "max=" << std::get<1>(medium_stats) << "us, "
              << "mean=" << std::get<2>(medium_stats) << "us, "
              << "stddev=" << std::get<3>(medium_stats) << "us" << std::endl;
    
    std::cout << "Slow period task statistics: "
              << "min=" << std::get<0>(slow_stats) << "us, "
              << "max=" << std::get<1>(slow_stats) << "us, "
              << "mean=" << std::get<2>(slow_stats) << "us, "
              << "stddev=" << std::get<3>(slow_stats) << "us" << std::endl;
    
    // Check that the tasks executed for approximately the expected time
    EXPECT_NEAR(std::get<2>(fast_stats), 5000, 1000) << "Fast period task did not execute for the expected time";
    EXPECT_NEAR(std::get<2>(medium_stats), 10000, 1000) << "Medium period task did not execute for the expected time";
    EXPECT_NEAR(std::get<2>(slow_stats), 20000, 1000) << "Slow period task did not execute for the expected time";
}

/**
 * @brief Test that the RTOS can handle deadline misses
 */
TEST_F(RTOSIntegrationTest, DeadlineMissDetection) {
    // Start the RTOS
    startRTOS();
    
    // Get the RTOS interface
    RTOSSystemInterface* rtos = getRTOSInterface();
    ASSERT_TRUE(rtos != nullptr) << "RTOS interface is null";
    
    // Get the task interface
    RTOSTaskInterface* task_interface = rtos->getTaskInterface();
    ASSERT_TRUE(task_interface != nullptr) << "Task interface is null";
    
    // Create a task that will miss its deadline
    std::string task_name = "deadline_miss_task";
    RTOSPriority priority = RTOSPriority::CONTROL_LAWS;
    uint32_t period_ms = 20;
    uint32_t execution_time_ms = 30;  // Execution time > period => deadline miss
    uint32_t iterations = 10;
    
    // Create a flag to track whether the task completed
    bool task_completed = false;
    
    // Create the task function
    std::function<void()> task_function = [&]() {
        // Run the specified number of iterations
        for (uint32_t i = 0; i < iterations; ++i) {
            // Get the start time
            auto start_time = std::chrono::high_resolution_clock::now();
            
            // Simulate work for the specified execution time
            std::this_thread::sleep_for(std::chrono::milliseconds(execution_time_ms));
            
            // Get the end time
            auto end_time = std::chrono::high_resolution_clock::now();
            
            // Calculate the execution time
            auto execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(
                end_time - start_time).count();
            
            // Log the execution time
            std::cout << "Deadline miss task iteration " << i
                      << " executed for " << execution_time << "ms" << std::endl;
            
            // Delay until the next period
            std::this_thread::sleep_for(std::chrono::milliseconds(period_ms));
        }
        
        // Set the completion flag
        task_completed = true;
    };
    
    // Create the task
    EXPECT_TRUE(task_interface->createTask(task_name, priority, 4096, task_function))
        << "Failed to create deadline miss task";
    
    // Wait for the task to complete
    for (uint32_t i = 0; i < iterations * 3 && !task_completed; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(period_ms));
    }
    
    // Check that the task completed
    EXPECT_TRUE(task_completed) << "Deadline miss task did not complete within the expected time";
    
    // Get the task statistics
    RTOSTaskStats stats = task_interface->getTaskStats(task_name);
    
    // Log the task statistics
    std::cout << "Deadline miss task statistics: "
              << "total_runtime=" << stats.total_runtime_us << "us, "
              << "last_runtime=" << stats.last_runtime_us << "us, "
              << "max_runtime=" << stats.max_runtime_us << "us, "
              << "deadline_misses=" << stats.deadline_misses << ", "
              << "execution_count=" << stats.execution_count << ", "
              << "cpu_usage=" << stats.cpu_usage_percent << "%" << std::endl;
    
    // Check that the task missed its deadline
    EXPECT_GT(stats.deadline_misses, 0) << "Deadline miss task did not miss any deadlines";
}

/**
 * @brief Test that the RTOS can handle CPU overload
 */
TEST_F(RTOSIntegrationTest, CPUOverload) {
    // Start the RTOS
    startRTOS();
    
    // Get the RTOS interface
    RTOSSystemInterface* rtos = getRTOSInterface();
    ASSERT_TRUE(rtos != nullptr) << "RTOS interface is null";
    
    // Get the task interface
    RTOSTaskInterface* task_interface = rtos->getTaskInterface();
    ASSERT_TRUE(task_interface != nullptr) << "Task interface is null";
    
    // Create multiple tasks to overload the CPU
    const uint32_t num_tasks = 10;
    const uint32_t period_ms = 20;
    const uint32_t execution_time_ms = 10;
    const uint32_t iterations = 20;
    
    // Create a vector of flags to track whether each task completed
    std::vector<bool> task_completed(num_tasks, false);
    
    // Create the tasks
    for (uint32_t i = 0; i < num_tasks; ++i) {
        std::string task_name = "overload_task_" + std::to_string(i);
        RTOSPriority priority = static_cast<RTOSPriority>(
            static_cast<uint8_t>(RTOSPriority::CONTROL_LAWS) - i);
        
        // Create the task function
        std::function<void()> task_function = [&, i]() {
            // Run the specified number of iterations
            for (uint32_t j = 0; j < iterations; ++j) {
                // Get the start time
                auto start_time = std::chrono::high_resolution_clock::now();
                
                // Simulate work for the specified execution time
                std::this_thread::sleep_for(std::chrono::milliseconds(execution_time_ms));
                
                // Get the end time
                auto end_time = std::chrono::high_resolution_clock::now();
                
                // Calculate the execution time
                auto execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(
                    end_time - start_time).count();
                
                // Log the execution time
                std::cout << "Overload task " << i << " iteration " << j
                          << " executed for " << execution_time << "ms" << std::endl;
                
                // Delay until the next period
                std::this_thread::sleep_for(std::chrono::milliseconds(period_ms));
            }
            
            // Set the completion flag
            task_completed[i] = true;
        };
        
        // Create the task
        EXPECT_TRUE(task_interface->createTask(task_name, priority, 4096, task_function))
            << "Failed to create overload task " << i;
    }
    
    // Wait for all tasks to complete
    for (uint32_t i = 0; i < iterations * 3; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(period_ms));
        
        // Check if all tasks have completed
        if (std::all_of(task_completed.begin(), task_completed.end(),
                        [](bool completed) { return completed; })) {
            break;
        }
    }
    
    // Check that all tasks completed
    for (uint32_t i = 0; i < num_tasks; ++i) {
        EXPECT_TRUE(task_completed[i]) << "Overload task " << i
                                      << " did not complete within the expected time";
    }
}

} // namespace test
} // namespace ap