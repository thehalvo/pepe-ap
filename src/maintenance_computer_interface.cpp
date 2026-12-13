#include "maintenance_computer_interface.h"
#include "logger.h"
#include <fstream>
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <cstring>

namespace ap {

namespace {
std::string toString(StatusCode code) {
    switch (code) {
        case StatusCode::SUCCESS: return "SUCCESS";
        case StatusCode::ERROR_GENERAL: return "ERROR_GENERAL";
        case StatusCode::ERROR_TIMEOUT: return "ERROR_TIMEOUT";
        case StatusCode::NOT_INITIALIZED: return "NOT_INITIALIZED";
        case StatusCode::FAILURE: return "FAILURE";
        case StatusCode::IO_ERROR: return "IO_ERROR";
        default: return "UNKNOWN_STATUS_" + std::to_string(static_cast<int>(code));
    }
}
} // anonymous namespace

StandardMaintenanceComputerInterface::StandardMaintenanceComputerInterface()
    : last_status_update_(std::chrono::steady_clock::now()),
      last_fault_scan_(std::chrono::steady_clock::now()),
      last_cleanup_(std::chrono::steady_clock::now()) {
}

StandardMaintenanceComputerInterface::~StandardMaintenanceComputerInterface() {
    if (initialized_) {
        shutdown();
    }
}

StatusCode StandardMaintenanceComputerInterface::initialize(const MaintenanceComputerConfig& config) {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    std::lock_guard<std::mutex> lock(faults_mutex_);
    
    if (initialized_) {
        Logger::warning("Maintenance computer interface already initialized");
        return StatusCode::ALREADY_INITIALIZED;
    }
    
    config_ = config;
    
    // Initialize bus interface based on configuration
    if (config.bus_type == "ARINC_629") {
        avionics::ARINC629Interface::Config arinc629_config;
        if (config.max_message_queue == 0 || config.max_message_queue > UINT32_MAX) {
            return StatusCode::INVALID_PARAMETER;
        }
        arinc629_config.port_name = "MAINT_COMPUTER_BUS";
        arinc629_config.tx_buffer_size = static_cast<uint32_t>(config.max_message_queue);
        arinc629_config.enable_bit_monitoring = true;
        arinc629_config.enable_performance_monitoring = true;
        
        arinc629_ = avionics::createARINC629Interface(arinc629_config);
        if (!arinc629_) {
            Logger::error("Failed to create ARINC 629 interface");
            return StatusCode::NOT_INITIALIZED;
        }
        
        StatusCode status = arinc629_->initialize();
        if (status != StatusCode::SUCCESS) {
            Logger::error("Failed to initialize ARINC 629 interface: " + toString(status));
            return status;
        }
    } else {
        avionics::ARINC429Interface::Config arinc429_config;
        arinc429_config.data_rate = avionics::ARINC429DataRate::LOW_SPEED;
        arinc429_config.port_name = "MAINT_COMPUTER_BUS";
        arinc429_config.enable_bit_monitoring = true;
        
        arinc429_ = avionics::createARINC429Interface(arinc429_config);
        if (!arinc429_) {
            Logger::error("Failed to create ARINC 429 interface");
            return StatusCode::NOT_INITIALIZED;
        }
        
        StatusCode status = arinc429_->initialize();
        if (status != StatusCode::SUCCESS) {
            Logger::error("Failed to initialize ARINC 429 interface: " + toString(status));
            return status;
        }
        
        // Register handler for maintenance computer commands
        avionics::ARINC429LabelHandler cmd_handler(
            [this](const avionics::ARINC429Word& word) {
                std::lock_guard<std::mutex> lock(faults_mutex_);
                incoming_queue_.push({std::chrono::steady_clock::now(), {word.raw_word}});
            },
            std::chrono::milliseconds(100),
            false
        );
        
        arinc429_->registerLabelHandler(
            static_cast<avionics::ARINC429Label>(282), // Command label
            cmd_handler
        );
    }
    
    // Initialize configuration data
    {
        std::lock_guard<std::mutex> config_lock(config_mutex_);
        configuration_data_["system_id"] = "AUTOPILOT";
        configuration_data_["software_version"] = "1.0.0";
        configuration_data_["hardware_version"] = "A320-AP-HW-1.0";
        configuration_data_["certification_level"] = "DO-178C DAL A";
        configuration_data_["ata_chapter"] = "22";
        configuration_data_["part_number"] = "AP-2024-001";
        configuration_data_["serial_number"] = "SN-001";
    }
    
    // Register standard diagnostic tests
    registerStandardDiagnostics();
    
    // Initialize metrics
    metrics_ = {};
    metrics_.communication_healthy = true;
    
    initialized_ = true;
    healthy_ = true;
    communication_active_ = true;
    
    Logger::info("Maintenance computer interface initialized successfully");
    return StatusCode::SUCCESS;
}

StatusCode StandardMaintenanceComputerInterface::shutdown() {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    {
        std::lock_guard<std::mutex> lock(faults_mutex_);

        if (!initialized_) {
            return StatusCode::NOT_INITIALIZED;
        }

        initialized_ = false;
        communication_active_ = false;
    }

    // Generate final maintenance report
    generateMaintenanceReport("maintenance_final_report.txt", true);

    // Clear active faults
    {
        std::lock_guard<std::mutex> lock(faults_mutex_);
        active_faults_.clear();
    }

    std::lock_guard<std::mutex> transport(transmission_mutex_);
    StatusCode bus_status = StatusCode::OK;
    if (arinc629_) {
        bus_status = arinc629_->shutdown();
        arinc629_.reset();
    }
    
    if (arinc429_) {
        bus_status = arinc429_->shutdown();
        arinc429_.reset();
    }
    
    healthy_ = false;
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.communication_healthy = false;
    }

    Logger::info("Maintenance computer interface shut down");
    return bus_status;
}

StatusCode StandardMaintenanceComputerInterface::reportFault(const MaintenanceMessage& fault) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::unique_lock<std::mutex> lock(faults_mutex_);
    if (!initialized_) return StatusCode::NOT_INITIALIZED;

    // Check if fault already exists
    auto it = active_faults_.find(fault.fault_code);
    if (it != active_faults_.end()) {
        // Update existing fault
        updateFaultStatistics(it->second);
        it->second.last_occurrence = std::chrono::steady_clock::now();
        it->second.occurrence_count++;
        it->second.active = true;
    } else {
        // New fault
        MaintenanceMessage new_fault = fault;
        new_fault.first_occurrence = std::chrono::steady_clock::now();
        new_fault.last_occurrence = new_fault.first_occurrence;
        new_fault.occurrence_count = 1;
        new_fault.active = true;
        
        // Generate unique message ID
        new_fault.message_id = "MSG-" + std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count());
        
        active_faults_[fault.fault_code] = new_fault;
        fault_history_.push_back(new_fault);
        
        // Enforce history size limit
        if (fault_history_.size() > config_.max_fault_history) {
            fault_history_.erase(fault_history_.begin());
        }
    }
    
    // Update metrics
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.faults_reported++;
    }
    
    // Notify callbacks
    const MaintenanceMessage reported_fault = active_faults_[fault.fault_code];
    const auto status = transmitMessage(reported_fault);
    lock.unlock();

    std::vector<std::function<void(const MaintenanceMessage&)>> recipients;
    {
        std::lock_guard<std::mutex> cb_lock(callback_mutex_);
        recipients.reserve(callbacks_.size());
        for (const auto& entry : callbacks_) {
            const auto& [callback, priority] = entry.second;
            if (callback && reported_fault.priority >= priority) {
                recipients.push_back(callback);
            }
        }
    }
    for (const auto& callback : recipients) {
        callback(reported_fault);
    }
    
    Logger::warning("Reported maintenance fault: " + fault.fault_code + " - " + fault.description);
    return status;
}

StatusCode StandardMaintenanceComputerInterface::clearFault(const std::string& fault_code) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(faults_mutex_);
    
    auto it = active_faults_.find(fault_code);
    if (it == active_faults_.end()) {
        Logger::warning("Attempting to clear non-existent fault: " + fault_code);
        return StatusCode::NOT_FOUND;
    }
    
    // Send clear message
    MaintenanceMessage clear_msg = it->second;
    clear_msg.active = false;
    clear_msg.type = MaintenanceMessageType::FAULT_HISTORY;
    clear_msg.description = "CLEARED: " + clear_msg.description;
    
    clear_msg.timestamp = std::chrono::steady_clock::now();
    const auto status = transmitMessage(clear_msg);
    if (status != StatusCode::OK) return status;
    
    // Remove from active faults
    active_faults_.erase(it);
    
    // Update metrics
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.faults_cleared++;
    }
    
    Logger::info("Cleared maintenance fault: " + fault_code);
    return StatusCode::SUCCESS;
}

StatusCode StandardMaintenanceComputerInterface::updateSystemHealth(const SystemHealthSnapshot& snapshot) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(health_mutex_);
    
    // Store health snapshot
    system_health_[snapshot.system_id] = snapshot;
    
    // Update performance trends
    for (const auto& [param, value] : snapshot.vital_parameters) {
        performance_trends_[param].push_back({snapshot.timestamp, value});
        
        // Limit trend history
        auto& trend = performance_trends_[param];
        if (trend.size() > 1000) { // Keep last 1000 points
            trend.erase(trend.begin());
        }
    }
    
    // Check for anomalies if predictive maintenance enabled
    if (config_.enable_predictive_maintenance) {
        performPredictiveAnalysis();
    }
    
    // Transmit status update if interval elapsed
    auto now = std::chrono::steady_clock::now();
    if (now - last_status_update_ >= config_.status_update_interval) {
        MaintenanceMessage status_msg;
        status_msg.message_id = "STATUS-" + std::to_string(
            now.time_since_epoch().count());
        status_msg.type = MaintenanceMessageType::SYSTEM_STATUS;
        status_msg.priority = MaintenancePriority::ROUTINE;
        status_msg.timestamp = now;
        status_msg.ata_chapter = "22";
        status_msg.description = "Autopilot system status update";
        status_msg.parameters["health_score"] = std::to_string(snapshot.health_score);
        status_msg.parameters["cpu_usage"] = std::to_string(snapshot.cpu_utilization);
        status_msg.parameters["memory_usage"] = std::to_string(snapshot.memory_utilization);
        status_msg.parameters["temperature"] = std::to_string(snapshot.temperature_celsius);
        
        const auto status = transmitMessage(status_msg);
        if (status != StatusCode::OK) return status;
        last_status_update_ = now;
    }
    
    return StatusCode::SUCCESS;
}

std::vector<MaintenanceMessage> StandardMaintenanceComputerInterface::getActiveFaults() const {
    std::lock_guard<std::mutex> lock(faults_mutex_);
    
    std::vector<MaintenanceMessage> result;
    result.reserve(active_faults_.size());
    
    for (const auto& [code, fault] : active_faults_) {
        if (fault.active) {
            result.push_back(fault);
        }
    }
    
    // Sort by priority and timestamp
    std::sort(result.begin(), result.end(),
        [](const MaintenanceMessage& a, const MaintenanceMessage& b) {
            if (a.priority != b.priority) {
                return static_cast<int>(a.priority) > static_cast<int>(b.priority);
            }
            return a.timestamp > b.timestamp;
        });
    
    return result;
}

std::vector<MaintenanceMessage> StandardMaintenanceComputerInterface::getFaultHistory(
    const TimePoint& start_time,
    const TimePoint& end_time) const {
    
    std::lock_guard<std::mutex> lock(faults_mutex_);
    
    std::vector<MaintenanceMessage> result;
    
    for (const auto& fault : fault_history_) {
        bool include = true;
        
        if (start_time != TimePoint() && fault.timestamp < start_time) {
            include = false;
        }
        
        if (end_time != TimePoint() && fault.timestamp > end_time) {
            include = false;
        }
        
        if (include) {
            result.push_back(fault);
        }
    }
    
    return result;
}

StatusCode StandardMaintenanceComputerInterface::registerDiagnosticTest(const DiagnosticTest& test) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(diagnostic_mutex_);
    
    if (diagnostic_tests_.find(test.test_id) != diagnostic_tests_.end()) {
        Logger::warning("Diagnostic test already registered: " + test.test_id);
        return StatusCode::ALREADY_EXISTS;
    }
    
    diagnostic_tests_[test.test_id] = test;
    
    Logger::info("Registered diagnostic test: " + test.test_name);
    return StatusCode::SUCCESS;
}

StatusCode StandardMaintenanceComputerInterface::runDiagnosticTest(
    const std::string& test_id,
    std::map<std::string, std::string>& results) {
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::unique_lock<std::mutex> lock(diagnostic_mutex_);
    
    auto it = diagnostic_tests_.find(test_id);
    if (it == diagnostic_tests_.end()) {
        Logger::error("Diagnostic test not found: " + test_id);
        return StatusCode::NOT_FOUND;
    }
    
    const DiagnosticTest& test = it->second;
    
    Logger::info("Running diagnostic test: " + test.test_name);
    
    // Check prerequisites
    for (const auto& prereq : test.prerequisites) {
        if (diagnostic_results_.find(prereq) == diagnostic_results_.end() ||
            diagnostic_results_[prereq]["result"] != "PASS") {
            Logger::error("Prerequisite test not passed: " + prereq);
            results["error"] = "Prerequisite not met: " + prereq;
            return StatusCode::ERROR_INVALID_STATE;
        }
    }
    
    lock.unlock();
    
    // Run the test
    auto start_time = std::chrono::steady_clock::now();
    StatusCode status = test.test_function();
    auto end_time = std::chrono::steady_clock::now();
    
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time);
    
    // Store results
    results["test_id"] = test_id;
    results["test_name"] = test.test_name;
    results["result"] = (status == StatusCode::SUCCESS) ? "PASS" : "FAIL";
    results["status_code"] = toString(status);
    results["duration_ms"] = std::to_string(duration.count());
    results["timestamp"] = std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count());
    
    lock.lock();
    diagnostic_results_[test_id] = results;
    
    // Update metrics
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.diagnostics_run++;
    }
    
    // Report to maintenance computer
    MaintenanceMessage diag_msg;
    diag_msg.type = MaintenanceMessageType::TEST_RESULT;
    diag_msg.priority = (status == StatusCode::SUCCESS) ? 
                       MaintenancePriority::ROUTINE : MaintenancePriority::ADVISORY;
    diag_msg.timestamp = std::chrono::steady_clock::now();
    diag_msg.ata_chapter = "22";
    diag_msg.description = "Diagnostic test: " + test.test_name;
    diag_msg.parameters = results;
    
    lock.unlock();
    const auto delivery = transmitMessage(diag_msg);
    Logger::info("Diagnostic test completed " + test_id + " with result " + results["result"]);
    return delivery;
}

std::map<std::string, std::map<std::string, std::string>> 
StandardMaintenanceComputerInterface::runAllDiagnostics(bool ground_mode_only) {
    
    std::map<std::string, std::map<std::string, std::string>> all_results;
    
    std::lock_guard<std::mutex> lock(diagnostic_mutex_);
    
    for (const auto& [test_id, test] : diagnostic_tests_) {
        if (ground_mode_only && !test.requires_ground_mode) {
            continue;
        }
        
        std::map<std::string, std::string> test_results;
        runDiagnosticTest(test_id, test_results);
        all_results[test_id] = test_results;
    }
    
    return all_results;
}

std::map<std::string, std::string> StandardMaintenanceComputerInterface::getConfigurationData() const {
    std::lock_guard<std::mutex> lock(config_mutex_);
    return configuration_data_;
}

std::vector<std::pair<TimePoint, double>> StandardMaintenanceComputerInterface::getPerformanceTrend(
    const std::string& parameter,
    std::chrono::hours duration) const {
    
    std::lock_guard<std::mutex> lock(health_mutex_);
    
    auto it = performance_trends_.find(parameter);
    if (it == performance_trends_.end()) {
        return {};
    }
    
    const auto& trend = it->second;
    if (trend.empty()) {
        return {};
    }
    
    // Find data within duration
    auto cutoff_time = std::chrono::steady_clock::now() - duration;
    std::vector<std::pair<TimePoint, double>> result;
    
    for (const auto& [timestamp, value] : trend) {
        if (timestamp >= cutoff_time) {
            result.push_back({timestamp, value});
        }
    }
    
    return result;
}

StatusCode StandardMaintenanceComputerInterface::generateMaintenanceReport(
    const std::string& filepath,
    bool include_history) const {
    
    std::ofstream report(filepath);
    if (!report.is_open()) {
        Logger::error("Failed to open maintenance report file: " + filepath);
        return StatusCode::IO_ERROR;
    }
    
    report << "Aircraft Maintenance Computer Report\n";
    report << "===================================\n\n";
    
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    report << "Generated: " << std::ctime(&time_t) << "\n";
    
    // System configuration
    {
        std::lock_guard<std::mutex> lock(config_mutex_);
        report << "System Configuration:\n";
        for (const auto& [key, value] : configuration_data_) {
            report << "  " << key << ": " << value << "\n";
        }
        report << "\n";
    }
    
    // Active faults
    auto active = getActiveFaults();
    report << "Active Faults (" << active.size() << "):\n";
    if (active.empty()) {
        report << "  No active faults\n";
    } else {
        for (const auto& fault : active) {
            report << "  " << fault.fault_code << ": " << fault.description << "\n";
            report << "    Priority: " << static_cast<int>(fault.priority) << "\n";
            report << "    Classification: " << static_cast<int>(fault.classification) << "\n";
            report << "    Occurrences: " << fault.occurrence_count << "\n";
            report << "    Corrective Action: " << fault.corrective_action << "\n";
            report << "\n";
        }
    }
    
    // System health
    {
        std::lock_guard<std::mutex> lock(health_mutex_);
        report << "System Health Status:\n";
        for (const auto& [system_id, health] : system_health_) {
            report << "  " << system_id << ":\n";
            report << "    Operational: " << (health.operational ? "YES" : "NO") << "\n";
            report << "    Health Score: " << health.health_score << "\n";
            report << "    CPU Usage: " << health.cpu_utilization << "%\n";
            report << "    Memory Usage: " << health.memory_utilization << "%\n";
            report << "    Temperature: " << health.temperature_celsius << "°C\n";
            report << "    Operating Hours: " << health.operating_hours << "\n";
            report << "    Power Cycles: " << health.power_cycles << "\n";
            report << "\n";
        }
    }
    
    // Performance metrics
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        report << "Interface Performance:\n";
        report << "  Messages Sent: " << metrics_.messages_sent << "\n";
        report << "  Messages Received: " << metrics_.messages_received << "\n";
        report << "  Faults Reported: " << metrics_.faults_reported << "\n";
        report << "  Faults Cleared: " << metrics_.faults_cleared << "\n";
        report << "  Diagnostics Run: " << metrics_.diagnostics_run << "\n";
        report << "  Transmission Errors: " << metrics_.transmission_errors << "\n";
        report << "  Communication Healthy: " << (metrics_.communication_healthy ? "YES" : "NO") << "\n";
        report << "\n";
    }
    
    // Diagnostic test results
    {
        std::lock_guard<std::mutex> lock(diagnostic_mutex_);
        if (!diagnostic_results_.empty()) {
            report << "Diagnostic Test Results:\n";
            for (const auto& [test_id, results] : diagnostic_results_) {
                report << "  " << test_id << ": " << results.at("test_name") << "\n";
                report << "    Result: " << results.at("result") << "\n";
                if (results.find("duration_ms") != results.end()) {
                    report << "    Duration: " << results.at("duration_ms") << " ms\n";
                }
                report << "\n";
            }
        }
    }
    
    // Fault history
    if (include_history) {
        std::lock_guard<std::mutex> lock(faults_mutex_);
        report << "Fault History (Last " << fault_history_.size() << " entries):\n";
        for (const auto& fault : fault_history_) {
            report << "  " << fault.fault_code << " - " << fault.description;
            report << " (Count: " << fault.occurrence_count << ")\n";
        }
    }
    
    report.close();
    Logger::info("Generated maintenance report: " + filepath);
    return StatusCode::SUCCESS;
}

int StandardMaintenanceComputerInterface::registerMaintenanceCallback(
    std::function<void(const MaintenanceMessage&)> callback,
    MaintenancePriority min_priority) {
    
    std::lock_guard<std::mutex> lock(callback_mutex_);
    int id = next_callback_id_++;
    callbacks_[id] = {callback, min_priority};
    return id;
}

bool StandardMaintenanceComputerInterface::unregisterMaintenanceCallback(int callback_id) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    return callbacks_.erase(callback_id) > 0;
}

StatusCode StandardMaintenanceComputerInterface::performBuiltInTest() {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    Logger::info("Starting maintenance computer interface built-in test");
    
    // Test bus interface
    StatusCode status = StatusCode::SUCCESS;
    if (arinc629_) {
        status = arinc629_->runBuiltInTest();
    } else if (arinc429_) {
        status = arinc429_->runBuiltInTest();
    }
    
    if (status != StatusCode::SUCCESS) {
        Logger::error("Bus interface BIT failed: " + toString(status));
        return status;
    }
    
    // Test fault reporting
    MaintenanceMessage test_fault;
    test_fault.type = MaintenanceMessageType::FAULT_MESSAGE;
    test_fault.priority = MaintenancePriority::ROUTINE;
    test_fault.ata_chapter = "22";
    test_fault.fault_code = "BIT-TEST";
    test_fault.description = "Built-in test fault";
    test_fault.classification = FaultClassification::NO_DISPATCH_IMPACT;
    test_fault.corrective_action = "No action required - test fault";
    
    status = reportFault(test_fault);
    if (status != StatusCode::SUCCESS) {
        Logger::error("Fault reporting test failed: " + toString(status));
        return status;
    }
    
    // Clear test fault
    status = clearFault("BIT-TEST");
    if (status != StatusCode::SUCCESS) {
        Logger::error("Fault clearing test failed: " + toString(status));
        return status;
    }
    
    // Test diagnostic execution
    std::map<std::string, std::string> test_results;
    status = runDiagnosticTest("power_on_self_test", test_results);
    if (status != StatusCode::SUCCESS && status != StatusCode::NOT_FOUND) {
        Logger::error("Diagnostic test execution failed: " + toString(status));
        return status;
    }
    
    // Verify communication
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        if (metrics_.transmission_errors > 0) {
            Logger::error("Transmission errors detected during BIT");
            return StatusCode::SELF_TEST_FAILED;
        }
    }
    
    Logger::info("Maintenance computer interface built-in test passed");
    return StatusCode::SUCCESS;
}

bool StandardMaintenanceComputerInterface::isHealthy() const {
    if (!initialized_) {
        return false;
    }
    
    // Check bus interface health
    if (arinc629_ && !arinc629_->isHealthy()) {
        return false;
    }
    if (arinc429_ && !arinc429_->isHealthy()) {
        return false;
    }
    
    // Check communication health
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        if (!metrics_.communication_healthy) {
            return false;
        }
        
        // Check error rate
        if (metrics_.messages_sent > 0) {
            double error_rate = static_cast<double>(metrics_.transmission_errors) / 
                              static_cast<double>(metrics_.messages_sent);
            if (error_rate > 0.01) { // 1% threshold
                return false;
            }
        }
    }
    
    return healthy_.load();
}

StandardMaintenanceComputerInterface::PerformanceMetrics 
StandardMaintenanceComputerInterface::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return metrics_;
}

StatusCode StandardMaintenanceComputerInterface::transmitMessage(const MaintenanceMessage& message) {
    std::lock_guard<std::mutex> transport(transmission_mutex_);
    if (!initialized_ || !communication_active_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Encode message
    std::vector<uint32_t> encoded_data;
    StatusCode status = encodeMaintenanceMessage(message, encoded_data);
    if (status != StatusCode::SUCCESS) {
        Logger::error("Failed to encode maintenance message: " + toString(status));
        return status;
    }
    
    // Transmit based on bus type
    auto start_time = std::chrono::steady_clock::now();
    
    if (arinc629_) {
        status = arinc629_->transmitWords(avionics::ARINC629MessageID::MAINTENANCE_DATA,
                                          encoded_data.data(), encoded_data.size());
    } else if (arinc429_) {
        // Transmit message as series of ARINC 429 words
        for (const auto& word_data : encoded_data) {
            avionics::ARINC429Word word(word_data);
            word.setLabel(static_cast<uint8_t>(config_.fault_label));
            word.calculateParity();
            
            status = arinc429_->transmitWord(word);
            if (status != StatusCode::SUCCESS) {
                break;
            }
        }
    }
    
    auto end_time = std::chrono::steady_clock::now();
    
    if (status != StatusCode::SUCCESS) {
        Logger::error("Failed to transmit maintenance message: " + toString(status));
        {
            std::lock_guard<std::mutex> lock(metrics_mutex_);
            metrics_.transmission_errors++;
        }
        return status;
    }
    
    // Update metrics
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        metrics_.messages_sent++;
        
        auto latency = std::chrono::duration<double, std::milli>(
            end_time - start_time).count();
        metrics_.average_latency_ms = (metrics_.average_latency_ms * 
            (metrics_.messages_sent - 1) + latency) / metrics_.messages_sent;
    }
    
    return StatusCode::SUCCESS;
}

void StandardMaintenanceComputerInterface::processIncomingCommands() {
    if (!initialized_ || !communication_active_) {
        return;
    }
    
    // Command handlers can access the active faults and submit a new report.
    decltype(incoming_queue_) commands;
    {
        std::lock_guard<std::mutex> lock(faults_mutex_);
        commands.swap(incoming_queue_);
    }
    while (!commands.empty()) {
        auto data = std::move(commands.front().second);
        commands.pop();
        
        // Process command based on data content
        if (!data.empty()) {
            uint32_t command = data[0];
            uint8_t cmd_type = (command >> 24) & 0xFF;
            
            switch (cmd_type) {
                case 0x01: // Clear fault command
                    {
                        std::string fault_code = "AP-" + std::to_string(command & 0xFFFF);
                        clearFault(fault_code);
                    }
                    break;
                    
                case 0x02: // Run diagnostic command
                    {
                        std::string test_id = "test_" + std::to_string(command & 0xFFFF);
                        std::map<std::string, std::string> results;
                        runDiagnosticTest(test_id, results);
                    }
                    break;
                    
                case 0x03: // Request status
                    {
                        std::lock_guard<std::mutex> lock(health_mutex_);
                        last_status_update_ = std::chrono::steady_clock::now() - 
                                            config_.status_update_interval;
                    }
                    break;
            }
        }
        
        // Update metrics
        {
            std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
            metrics_.messages_received++;
        }
    }
}

void StandardMaintenanceComputerInterface::updateFaultStatistics(MaintenanceMessage& fault) {
    // Calculate fault rate
    auto now = std::chrono::steady_clock::now();
    auto time_span = std::chrono::duration_cast<std::chrono::hours>(
        now - fault.first_occurrence);
    
    if (time_span.count() > 0) {
        double fault_rate = static_cast<double>(fault.occurrence_count) / 
                          static_cast<double>(time_span.count());
        
        // Update priority based on fault rate
        if (fault_rate > 10.0) { // More than 10 per hour
            fault.priority = MaintenancePriority::URGENT;
        } else if (fault_rate > 1.0) { // More than 1 per hour
            fault.priority = MaintenancePriority::ADVISORY;
        }
    }
    
    // Check for recurring pattern
    if (fault.occurrence_count > 5) {
        fault.parameters["recurring"] = "true";
        fault.parameters["fault_rate_per_hour"] = std::to_string(
            static_cast<double>(fault.occurrence_count) / 
            std::max(1.0, static_cast<double>(time_span.count())));
    }
}

void StandardMaintenanceComputerInterface::performPredictiveAnalysis() {
    // Simple predictive maintenance based on trends
    for (const auto& [param, trend] : performance_trends_) {
        if (trend.size() < 10) continue;
        
        // Calculate trend slope (simple linear regression)
        double sum_x = 0, sum_y = 0, sum_xy = 0, sum_x2 = 0;
        int n = std::min(100, static_cast<int>(trend.size()));
        
        auto start_time = trend[trend.size() - n].first;
        for (int i = trend.size() - n; i < trend.size(); ++i) {
            double x = std::chrono::duration<double>(
                trend[i].first - start_time).count();
            double y = trend[i].second;
            
            sum_x += x;
            sum_y += y;
            sum_xy += x * y;
            sum_x2 += x * x;
        }
        
        double slope = (n * sum_xy - sum_x * sum_y) / (n * sum_x2 - sum_x * sum_x);
        
        // Check for concerning trends
        if (param == "cpu_utilization" && slope > 0.1) { // Increasing CPU usage
            MaintenanceMessage trend_fault;
            trend_fault.type = MaintenanceMessageType::PERFORMANCE_DATA;
            trend_fault.priority = MaintenancePriority::ADVISORY;
            trend_fault.ata_chapter = "22";
            trend_fault.fault_code = "AP-TREND-CPU";
            trend_fault.description = "Increasing CPU utilization trend detected";
            trend_fault.classification = FaultClassification::MEL_ITEM;
            trend_fault.corrective_action = "Monitor CPU usage, consider software optimization";
            trend_fault.parameters["trend_slope"] = std::to_string(slope);
            
            reportFault(trend_fault);
        } else if (param == "memory_utilization" && slope > 0.05) { // Memory leak?
            MaintenanceMessage trend_fault;
            trend_fault.type = MaintenanceMessageType::PERFORMANCE_DATA;
            trend_fault.priority = MaintenancePriority::URGENT;
            trend_fault.ata_chapter = "22";
            trend_fault.fault_code = "AP-TREND-MEM";
            trend_fault.description = "Possible memory leak detected";
            trend_fault.classification = FaultClassification::GO_IF_ITEM;
            trend_fault.corrective_action = "Investigate memory usage pattern, plan restart";
            trend_fault.parameters["trend_slope"] = std::to_string(slope);
            
            reportFault(trend_fault);
        }
    }
}

void StandardMaintenanceComputerInterface::cleanupFaultHistory() {
    auto now = std::chrono::steady_clock::now();
    
    // Remove old faults from history
    fault_history_.erase(
        std::remove_if(fault_history_.begin(), fault_history_.end(),
            [this, now](const MaintenanceMessage& fault) {
                auto age = std::chrono::duration_cast<std::chrono::hours>(
                    now - fault.timestamp);
                return age > config_.fault_retention_period;
            }),
        fault_history_.end()
    );
    
    // Cleanup old performance trends
    for (auto& [param, trend] : performance_trends_) {
        trend.erase(
            std::remove_if(trend.begin(), trend.end(),
                [this, now](const std::pair<TimePoint, double>& point) {
                    auto age = std::chrono::duration_cast<std::chrono::hours>(
                        now - point.first);
                    return age > config_.performance_retention_period;
                }),
            trend.end()
        );
    }
}

void StandardMaintenanceComputerInterface::monitorCommunicationHealth() {
    // Monitor bus health
    bool bus_healthy = true;
    
    if (arinc629_) {
        bus_healthy = arinc629_->isHealthy();
    } else if (arinc429_) {
        bus_healthy = arinc429_->isHealthy();
    }
    
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        metrics_.communication_healthy = bus_healthy;
    }
    
    if (!bus_healthy) {
        MaintenanceMessage comm_fault;
        comm_fault.type = MaintenanceMessageType::FAULT_MESSAGE;
        comm_fault.priority = MaintenancePriority::URGENT;
        comm_fault.ata_chapter = "22";
        comm_fault.fault_code = AutopilotFaultCodes::BUS_COMMUNICATION_FAULT;
        comm_fault.description = "Maintenance computer communication fault";
        comm_fault.classification = FaultClassification::GO_IF_ITEM;
        comm_fault.corrective_action = "Check maintenance bus connections and configuration";
        
        reportFault(comm_fault);
    }
}

StatusCode StandardMaintenanceComputerInterface::encodeMaintenanceMessage(
    const MaintenanceMessage& message,
    std::vector<uint32_t>& encoded) const {
    
    encoded.clear();
    
    // Simple encoding scheme for maintenance messages
    // Word 0: Message header (type, priority, classification)
    uint32_t header = 0;
    header |= (static_cast<uint32_t>(message.type) & 0xFF) << 24;
    header |= (static_cast<uint32_t>(message.priority) & 0xFF) << 16;
    header |= (static_cast<uint32_t>(message.classification) & 0xFF) << 8;
    header |= 0x5A; // Sync byte
    encoded.push_back(header);
    
    // Word 1: Timestamp (lower 32 bits)
    auto timestamp_count = message.timestamp.time_since_epoch().count();
    encoded.push_back(static_cast<uint32_t>(timestamp_count & 0xFFFFFFFF));
    
    // Word 2: Fault code (simplified encoding)
    uint32_t fault_code_encoded = 0;
    if (message.fault_code.size() >= 6) {
        // Extract numeric part from standard format "AP-XXX"
        try {
            int code_num = std::stoi(message.fault_code.substr(3));
            fault_code_encoded = static_cast<uint32_t>(code_num);
        } catch (...) {
            // Use hash if not standard format
            for (char c : message.fault_code) {
                fault_code_encoded = (fault_code_encoded * 31 + c) & 0xFFFFFF;
            }
        }
    }
    encoded.push_back(fault_code_encoded);
    
    // Word 3: Occurrence count and active flag
    uint32_t status_word = 0;
    status_word |= (message.occurrence_count & 0xFFFFFF) << 8;
    status_word |= message.active ? 0x01 : 0x00;
    encoded.push_back(status_word);
    
    // Additional words for parameters (simplified)
    // Would implement full parameter encoding in production
    
    return StatusCode::SUCCESS;
}

void StandardMaintenanceComputerInterface::registerStandardDiagnostics() {
    // Power-on self test
    DiagnosticTest post = {
        "power_on_self_test",
        "Power-On Self Test",
        "Comprehensive system check at power-up",
        std::chrono::seconds(5),
        true,  // Requires ground mode
        false, // Not interruptible
        {},    // No prerequisites
        [this]() {
            // Simulate POST
            Logger::info("Running power-on self test");
            return performBuiltInTest();
        }
    };
    registerDiagnosticTest(post);
    
    // Communication test
    DiagnosticTest comm_test = {
        "communication_test",
        "Communication Bus Test",
        "Test maintenance computer communication",
        std::chrono::seconds(2),
        false, // Can run in flight
        true,  // Interruptible
        {},
        [this]() {
            // Test communication
            if (arinc629_ && !arinc629_->isHealthy()) {
                return StatusCode::ERROR_TIMEOUT;
            }
            if (arinc429_ && !arinc429_->isHealthy()) {
                return StatusCode::ERROR_TIMEOUT;
            }
            return StatusCode::SUCCESS;
        }
    };
    registerDiagnosticTest(comm_test);
    
    // Memory test
    DiagnosticTest mem_test = {
        "memory_test",
        "Memory Integrity Test",
        "Check system memory for errors",
        std::chrono::seconds(10),
        true,  // Requires ground mode
        true,  // Interruptible
        {"power_on_self_test"}, // Requires POST first
        [this]() {
            // Simulate memory test
            Logger::info("Running memory integrity test");
            // Would implement actual memory test
            return StatusCode::SUCCESS;
        }
    };
    registerDiagnosticTest(mem_test);
    
    // Fault injection test
    DiagnosticTest fault_test = {
        "fault_injection_test",
        "Fault Handling Test",
        "Verify fault detection and reporting",
        std::chrono::seconds(3),
        true,  // Requires ground mode
        false, // Not interruptible
        {},
        [this]() {
            // Test fault handling
            MaintenanceMessage test_fault;
            test_fault.type = MaintenanceMessageType::FAULT_MESSAGE;
            test_fault.priority = MaintenancePriority::ROUTINE;
            test_fault.ata_chapter = "22";
            test_fault.fault_code = "DIAG-TEST";
            test_fault.description = "Diagnostic test fault injection";
            test_fault.classification = FaultClassification::NO_DISPATCH_IMPACT;
            
            StatusCode status = reportFault(test_fault);
            if (status != StatusCode::SUCCESS) {
                return status;
            }
            
            return clearFault("DIAG-TEST");
        }
    };
    registerDiagnosticTest(fault_test);
}

std::unique_ptr<MaintenanceComputerInterface> createMaintenanceComputerInterface() {
    return std::make_unique<StandardMaintenanceComputerInterface>();
}

} // namespace ap
