#include "bit_scheduler.h"
#include "logger.h"
#include "subsystem_errors.h"
#include "performance_metrics.h"
#include "certification.h"
#include <algorithm>
#include <iostream>

namespace ap {

BITScheduler::BITScheduler() 
    : running_(false)
    , initialized_(false)
    , last_periodic_test_(std::chrono::steady_clock::now())
    , last_post_execution_(std::chrono::steady_clock::now()) {
    
    // Initialize default schedule configurations
    schedule_configs_[BITScheduleType::POWER_ON_SELF_TEST] = BITScheduleConfig(
        BITScheduleType::POWER_ON_SELF_TEST,
        std::chrono::milliseconds(0), // No interval for POST
        true, // Enabled by default
        1,    // Highest priority
        "Power-On Self-Test"
    );
    
    schedule_configs_[BITScheduleType::PERIODIC_CONTINUOUS] = BITScheduleConfig(
        BITScheduleType::PERIODIC_CONTINUOUS,
        DEFAULT_PERIODIC_INTERVAL,
        true, // Enabled by default
        3,    // Medium priority
        "Periodic Continuous Test"
    );
    
    schedule_configs_[BITScheduleType::INITIATED_MAINTENANCE] = BITScheduleConfig(
        BITScheduleType::INITIATED_MAINTENANCE,
        std::chrono::milliseconds(0), // On-demand
        true, // Enabled by default
        2,    // High priority
        "Maintenance-Initiated Test"
    );
    
    schedule_configs_[BITScheduleType::FAULT_TRIGGERED] = BITScheduleConfig(
        BITScheduleType::FAULT_TRIGGERED,
        std::chrono::milliseconds(0), // Triggered by faults
        true, // Enabled by default
        1,    // Highest priority
        "Fault-Triggered Test"
    );
    
    // Initialize statistics
    for (auto& config : schedule_configs_) {
        bit_statistics_[config.first] = std::make_pair(0, 0); // pass_count, fail_count
    }
}

BITScheduler::~BITScheduler() {
    if (running_) {
        stop();
    }
}

StatusCode BITScheduler::initialize() {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Initialize BIT scheduler for formal sensor data validity and hardware status tests");
    
    std::lock_guard<std::mutex> lock(scheduler_mutex_);
    
    if (initialized_ && running_) {
        return StatusCode::OK; // Already initialized
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Initializing BIT scheduler");
    
    // Initialize execution history
    execution_history_.clear();
    execution_history_.reserve(MAX_HISTORY_RECORDS);

    for (auto& statistic : bit_statistics_) {
        statistic.second = {0, 0};
    }
    
    // Reset timing markers
    last_periodic_test_ = std::chrono::steady_clock::now();
    last_post_execution_ = std::chrono::steady_clock::now();
    
    initialized_ = true;
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "BIT scheduler initialized successfully");
    return StatusCode::OK;
}

StatusCode BITScheduler::start() {
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    if (running_) {
        return StatusCode::OK; // Already running
    }
    
    running_ = true;
    scheduler_thread_ = std::make_unique<std::thread>(&BITScheduler::schedulerThread, this);
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "BIT scheduler started");
    return StatusCode::OK;
}

StatusCode BITScheduler::stop() {
    if (!running_) {
        return StatusCode::OK; // Already stopped
    }
    
    running_ = false;
    
    if (scheduler_thread_ && scheduler_thread_->joinable()) {
        scheduler_thread_->join();
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "BIT scheduler stopped");
    return StatusCode::OK;
}

StatusCode BITScheduler::registerSensorInterface(std::shared_ptr<SensorInterface> sensor_interface) {
    if (!sensor_interface) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(scheduler_mutex_);
    sensor_interfaces_.push_back(sensor_interface);
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Sensor interface registered with BIT scheduler");
    return StatusCode::OK;
}

StatusCode BITScheduler::registerFlightControlComputer(std::shared_ptr<FlightControlComputer> fcc) {
    if (!fcc) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(scheduler_mutex_);
    const auto existing = std::find_if(
        flight_control_computers_.begin(), flight_control_computers_.end(),
        [&fcc](const auto& registered) {
            return registered.get() == fcc.get();
        });
    if (existing != flight_control_computers_.end()) {
        return StatusCode::OK;
    }
    flight_control_computers_.push_back(fcc);
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Flight Control Computer registered with BIT scheduler");
    return StatusCode::OK;
}

StatusCode BITScheduler::unregisterFlightControlComputer(FlightControlComputer* fcc) {
    if (!fcc) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(scheduler_mutex_);
    const auto previous_size = flight_control_computers_.size();
    flight_control_computers_.erase(
        std::remove_if(
            flight_control_computers_.begin(), flight_control_computers_.end(),
            [fcc](const auto& registered) {
                return registered.get() == fcc;
            }),
        flight_control_computers_.end());

    return flight_control_computers_.size() < previous_size
        ? StatusCode::OK
        : StatusCode::ERROR_NOT_FOUND;
}

BITResult BITScheduler::executePowerOnSelfTest() {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Execute power-on self-test for sensor data validity and hardware status");
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Executing Power-On Self-Test (POST)");
    
    auto post_start = std::chrono::steady_clock::now();
    bool all_tests_passed = true;
    
    std::vector<std::shared_ptr<SensorInterface>> sensor_interfaces;
    std::vector<std::shared_ptr<FlightControlComputer>> flight_control_computers;
    {
        std::lock_guard<std::mutex> lock(scheduler_mutex_);
        sensor_interfaces = sensor_interfaces_;
        flight_control_computers = flight_control_computers_;
    }
    for (const auto& sensor_interface : sensor_interfaces) {
        BITResult result = executeSensorBIT(sensor_interface, BITScheduleType::POWER_ON_SELF_TEST);
        if (result != BITResult::PASS) {
            all_tests_passed = false;
        }
    }
    for (const auto& fcc : flight_control_computers) {
        BITResult result = executeFCCBIT(fcc, BITScheduleType::POWER_ON_SELF_TEST);
        if (result != BITResult::PASS) {
            all_tests_passed = false;
        }
    }
    
    // Record execution
    BITExecutionRecord record;
    record.test_type = BITScheduleType::POWER_ON_SELF_TEST;
    record.start_time = post_start;
    record.end_time = std::chrono::steady_clock::now();
    record.result = all_tests_passed ? BITResult::PASS : BITResult::FAIL;
    record.component_name = "AllComponents";
    record.execution_duration_ms = std::chrono::duration<double, std::milli>(
        record.end_time - record.start_time).count();
    
    recordBITExecution(record);
    
    // Update statistics
    auto& stats = bit_statistics_[BITScheduleType::POWER_ON_SELF_TEST];
    if (all_tests_passed) {
        stats.first++; // pass_count
    } else {
        stats.second++; // fail_count
    }
    
    // Update last POST execution time
    last_post_execution_ = record.end_time;
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                "POST completed in " + std::to_string(record.execution_duration_ms) + 
                " ms. Result: " + (all_tests_passed ? "PASS" : "FAIL"));
    
    // Record performance metrics
    AP_RECORD_METRIC(MetricType::TEST_DURATION, record.execution_duration_ms, 
                     MetricUnit::MILLISECONDS, "BITScheduler", "powerOnSelfTest");
    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, all_tests_passed ? 1.0 : 0.0, 
                     MetricUnit::BOOLEAN, "BITScheduler", "postResult");
    
    return all_tests_passed ? BITResult::PASS : BITResult::FAIL;
}

BITResult BITScheduler::executePeriodicTests() {
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Executing periodic continuous tests");
    
    auto test_start = std::chrono::steady_clock::now();
    bool all_tests_passed = true;
    
    std::vector<std::shared_ptr<SensorInterface>> sensor_interfaces;
    std::vector<std::shared_ptr<FlightControlComputer>> flight_control_computers;
    {
        std::lock_guard<std::mutex> lock(scheduler_mutex_);
        sensor_interfaces = sensor_interfaces_;
        flight_control_computers = flight_control_computers_;
    }
    for (const auto& sensor_interface : sensor_interfaces) {
        BITResult result = executeSensorBIT(sensor_interface, BITScheduleType::PERIODIC_CONTINUOUS);
        if (result != BITResult::PASS) {
            all_tests_passed = false;
        }
    }
    for (const auto& fcc : flight_control_computers) {
        BITResult result = executeFCCBIT(fcc, BITScheduleType::PERIODIC_CONTINUOUS);
        if (result != BITResult::PASS) {
            all_tests_passed = false;
        }
    }
    
    // Record execution
    BITExecutionRecord record;
    record.test_type = BITScheduleType::PERIODIC_CONTINUOUS;
    record.start_time = test_start;
    record.end_time = std::chrono::steady_clock::now();
    record.result = all_tests_passed ? BITResult::PASS : BITResult::FAIL;
    record.component_name = "AllComponents";
    record.execution_duration_ms = std::chrono::duration<double, std::milli>(
        record.end_time - record.start_time).count();
    
    recordBITExecution(record);
    
    // Update statistics
    auto& stats = bit_statistics_[BITScheduleType::PERIODIC_CONTINUOUS];
    if (all_tests_passed) {
        stats.first++; // pass_count
    } else {
        stats.second++; // fail_count
    }
    
    // Update last periodic test time
    last_periodic_test_ = record.end_time;
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                "Periodic tests completed in " + std::to_string(record.execution_duration_ms) + 
                " ms. Result: " + (all_tests_passed ? "PASS" : "FAIL"));
    
    // Record performance metrics
    AP_RECORD_METRIC(MetricType::TEST_DURATION, record.execution_duration_ms, 
                     MetricUnit::MILLISECONDS, "BITScheduler", "periodicTest");
    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, all_tests_passed ? 1.0 : 0.0, 
                     MetricUnit::BOOLEAN, "BITScheduler", "periodicTestResult");
    
    return all_tests_passed ? BITResult::PASS : BITResult::FAIL;
}

BITResult BITScheduler::executeMaintenanceTests(const std::string& component_name) {
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                "Executing maintenance-initiated tests" + 
                (component_name.empty() ? "" : " for component: " + component_name));
    
    auto test_start = std::chrono::steady_clock::now();
    bool all_tests_passed = true;
    
    std::vector<std::shared_ptr<SensorInterface>> sensor_interfaces;
    std::vector<std::shared_ptr<FlightControlComputer>> flight_control_computers;
    {
        std::lock_guard<std::mutex> lock(scheduler_mutex_);
        sensor_interfaces = sensor_interfaces_;
        flight_control_computers = flight_control_computers_;
    }
    for (const auto& sensor_interface : sensor_interfaces) {
        if (component_name.empty() || component_name == "SensorInterface") {
            BITResult result = executeSensorBIT(sensor_interface, BITScheduleType::INITIATED_MAINTENANCE);
            if (result != BITResult::PASS) {
                all_tests_passed = false;
            }
        }
    }
    for (const auto& fcc : flight_control_computers) {
        if (component_name.empty() || component_name == "FlightControlComputer") {
            BITResult result = executeFCCBIT(fcc, BITScheduleType::INITIATED_MAINTENANCE);
            if (result != BITResult::PASS) {
                all_tests_passed = false;
            }
        }
    }
    
    // Record execution
    BITExecutionRecord record;
    record.test_type = BITScheduleType::INITIATED_MAINTENANCE;
    record.start_time = test_start;
    record.end_time = std::chrono::steady_clock::now();
    record.result = all_tests_passed ? BITResult::PASS : BITResult::FAIL;
    record.component_name = component_name.empty() ? "AllComponents" : component_name;
    record.execution_duration_ms = std::chrono::duration<double, std::milli>(
        record.end_time - record.start_time).count();
    
    recordBITExecution(record);
    
    // Update statistics
    auto& stats = bit_statistics_[BITScheduleType::INITIATED_MAINTENANCE];
    if (all_tests_passed) {
        stats.first++; // pass_count
    } else {
        stats.second++; // fail_count
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                "Maintenance tests completed in " + std::to_string(record.execution_duration_ms) + 
                " ms. Result: " + (all_tests_passed ? "PASS" : "FAIL"));
    
    return all_tests_passed ? BITResult::PASS : BITResult::FAIL;
}

BITResult BITScheduler::executeFaultTriggeredTests(const std::string& fault_component) {
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                "Executing fault-triggered tests for component: " + fault_component);
    
    auto test_start = std::chrono::steady_clock::now();
    bool all_tests_passed = true;
    
    std::vector<std::shared_ptr<SensorInterface>> sensor_interfaces;
    std::vector<std::shared_ptr<FlightControlComputer>> flight_control_computers;
    {
        std::lock_guard<std::mutex> lock(scheduler_mutex_);
        sensor_interfaces = sensor_interfaces_;
        flight_control_computers = flight_control_computers_;
    }
    if (fault_component == "SensorInterface" || fault_component.find("Sensor") != std::string::npos) {
        for (const auto& sensor_interface : sensor_interfaces) {
            BITResult result = executeSensorBIT(sensor_interface, BITScheduleType::FAULT_TRIGGERED);
            if (result != BITResult::PASS) {
                all_tests_passed = false;
            }
        }
    }
    if (fault_component == "FlightControlComputer" || fault_component.find("FCC") != std::string::npos) {
        for (const auto& fcc : flight_control_computers) {
            BITResult result = executeFCCBIT(fcc, BITScheduleType::FAULT_TRIGGERED);
            if (result != BITResult::PASS) {
                all_tests_passed = false;
            }
        }
    }
    
    // Record execution
    BITExecutionRecord record;
    record.test_type = BITScheduleType::FAULT_TRIGGERED;
    record.start_time = test_start;
    record.end_time = std::chrono::steady_clock::now();
    record.result = all_tests_passed ? BITResult::PASS : BITResult::FAIL;
    record.component_name = fault_component;
    record.execution_duration_ms = std::chrono::duration<double, std::milli>(
        record.end_time - record.start_time).count();
    
    recordBITExecution(record);
    
    // Update statistics
    auto& stats = bit_statistics_[BITScheduleType::FAULT_TRIGGERED];
    if (all_tests_passed) {
        stats.first++; // pass_count
    } else {
        stats.second++; // fail_count
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                "Fault-triggered tests completed in " + std::to_string(record.execution_duration_ms) + 
                " ms. Result: " + (all_tests_passed ? "PASS" : "FAIL"));
    
    return all_tests_passed ? BITResult::PASS : BITResult::FAIL;
}

StatusCode BITScheduler::configureBITSchedule(const BITScheduleConfig& config) {
    std::lock_guard<std::mutex> lock(scheduler_mutex_);
    
    schedule_configs_[config.type] = config;
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                "BIT schedule configured for " + bitScheduleTypeToString(config.type) + 
                ": enabled=" + (config.enabled ? "true" : "false") + 
                ", interval=" + std::to_string(config.interval.count()) + "ms");
    
    return StatusCode::OK;
}

StatusCode BITScheduler::enableBITTest(BITScheduleType type, bool enabled) {
    std::lock_guard<std::mutex> lock(scheduler_mutex_);
    
    auto it = schedule_configs_.find(type);
    if (it != schedule_configs_.end()) {
        it->second.enabled = enabled;
        
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                    "BIT test " + bitScheduleTypeToString(type) + 
                    (enabled ? " enabled" : " disabled"));
        
        return StatusCode::OK;
    }
    
    return StatusCode::ERROR_INVALID_PARAMETER;
}

std::vector<BITScheduler::BITExecutionRecord> BITScheduler::getBITHistory(size_t max_records) const {
    std::lock_guard<std::mutex> lock(scheduler_mutex_);
    
    if (max_records == 0 || max_records >= execution_history_.size()) {
        return execution_history_;
    }
    
    // Return the most recent records
    auto start_it = execution_history_.end() - max_records;
    return std::vector<BITExecutionRecord>(start_it, execution_history_.end());
}

bool BITScheduler::getBITStatus() const {
    std::lock_guard<std::mutex> lock(scheduler_mutex_);
    
    // Check recent BIT results (last 10 records)
    const size_t RECENT_RECORDS = 10;
    size_t check_count = std::min(RECENT_RECORDS, execution_history_.size());
    
    if (check_count == 0) {
        return false; // No BIT history
    }
    
    // Check last records for any failures
    auto start_it = execution_history_.end() - check_count;
    for (auto it = start_it; it != execution_history_.end(); ++it) {
        if (it->result == BITResult::FAIL) {
            return false; // Recent failure found
        }
    }
    
    return true; // All recent tests passed
}

std::map<BITScheduler::BITScheduleType, std::pair<int, int>> BITScheduler::getBITStatistics() const {
    std::lock_guard<std::mutex> lock(scheduler_mutex_);
    return bit_statistics_;
}

void BITScheduler::schedulerThread() {
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "BIT scheduler thread started");
    
    while (running_) {
        try {
            // Check if periodic tests should be executed
            if (shouldRunPeriodicTests()) {
                auto config = getScheduleConfig(BITScheduleType::PERIODIC_CONTINUOUS);
                if (config.enabled) {
                    executePeriodicTests();
                }
            }
            
            // Sleep for the scheduler cycle time
            std::this_thread::sleep_for(SCHEDULER_CYCLE_TIME);
            
        } catch (const std::exception& e) {
            AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, 
                         "Exception in BIT scheduler thread: " + std::string(e.what()));
            
            // Continue running even if there's an exception
            std::this_thread::sleep_for(SCHEDULER_CYCLE_TIME);
        }
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "BIT scheduler thread stopped");
}

bool BITScheduler::shouldRunPeriodicTests() const {
    auto config = getScheduleConfig(BITScheduleType::PERIODIC_CONTINUOUS);
    if (!config.enabled) {
        return false;
    }
    
    auto now = std::chrono::steady_clock::now();
    auto time_since_last = now - last_periodic_test_;
    
    return time_since_last >= config.interval;
}

BITResult BITScheduler::executeSensorBIT(std::shared_ptr<SensorInterface> sensor_interface, BITScheduleType test_type) {
    if (!sensor_interface) {
        return BITResult::FAIL;
    }
    
    // Execute appropriate BIT based on test type
    switch (test_type) {
        case BITScheduleType::POWER_ON_SELF_TEST:
        case BITScheduleType::INITIATED_MAINTENANCE:
            // Run comprehensive tests
            return sensor_interface->runBuiltInTests() ? BITResult::PASS : BITResult::FAIL;
            
        case BITScheduleType::PERIODIC_CONTINUOUS:
            // Run lighter continuous tests
            return sensor_interface->runBuiltInTests() ? BITResult::PASS : BITResult::FAIL;
            
        case BITScheduleType::FAULT_TRIGGERED:
            // Run focused fault analysis tests
            return sensor_interface->runBuiltInTests() ? BITResult::PASS : BITResult::FAIL;
            
        default:
            return BITResult::INCONCLUSIVE;
    }
}

BITResult BITScheduler::executeFCCBIT(std::shared_ptr<FlightControlComputer> fcc, BITScheduleType test_type) {
    if (!fcc) {
        return BITResult::FAIL;
    }
    
    // Execute appropriate BIT based on test type
    switch (test_type) {
        case BITScheduleType::POWER_ON_SELF_TEST:
        case BITScheduleType::INITIATED_MAINTENANCE:
            // Run comprehensive hardware and software tests
            return fcc->executeBuiltInTests();
            
        case BITScheduleType::PERIODIC_CONTINUOUS:
            // Run lighter health checks
            return fcc->isHealthy() ? BITResult::PASS : BITResult::FAIL;
            
        case BITScheduleType::FAULT_TRIGGERED:
            // Run focused fault analysis tests
            return fcc->executeBuiltInTests();
            
        default:
            return BITResult::INCONCLUSIVE;
    }
}

void BITScheduler::recordBITExecution(const BITExecutionRecord& record) {
    std::lock_guard<std::mutex> lock(scheduler_mutex_);
    
    // Add to execution history
    execution_history_.push_back(record);
    
    // Maintain maximum history size
    if (execution_history_.size() > MAX_HISTORY_RECORDS) {
        execution_history_.erase(execution_history_.begin());
    }
    
    // Record in performance metrics
    AP_RECORD_METRIC(MetricType::TEST_DURATION, record.execution_duration_ms, 
                     MetricUnit::MILLISECONDS, "BITScheduler", 
                     record.component_name + "_" + bitScheduleTypeToString(record.test_type));
    
    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, (record.result == BITResult::PASS) ? 1.0 : 0.0, 
                     MetricUnit::BOOLEAN, "BITScheduler", 
                     record.component_name + "_" + bitScheduleTypeToString(record.test_type) + "_result");
}

BITScheduler::BITScheduleConfig BITScheduler::getScheduleConfig(BITScheduleType type) const {
    auto it = schedule_configs_.find(type);
    if (it != schedule_configs_.end()) {
        return it->second;
    }
    
    // Return default config if not found
    return BITScheduleConfig(type, DEFAULT_PERIODIC_INTERVAL, false, 10, "Unknown");
}

std::string bitScheduleTypeToString(BITScheduler::BITScheduleType type) {
    switch (type) {
        case BITScheduler::BITScheduleType::POWER_ON_SELF_TEST:
            return "PowerOnSelfTest";
        case BITScheduler::BITScheduleType::PERIODIC_CONTINUOUS:
            return "PeriodicContinuous";
        case BITScheduler::BITScheduleType::INITIATED_MAINTENANCE:
            return "InitiatedMaintenance";
        case BITScheduler::BITScheduleType::FAULT_TRIGGERED:
            return "FaultTriggered";
        default:
            return "Unknown";
    }
}

} // namespace ap
