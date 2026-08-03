#include "ground_support_equipment_interface.h"
#include "logger.h"
#include <fstream>
#include <sstream>
#include <algorithm>
#include <random>
#include <iomanip>

namespace ap {

namespace {
std::string toString(StatusCode code) {
    switch (code) {
        case StatusCode::SUCCESS: return "SUCCESS";
        case StatusCode::ERROR_GENERAL: return "ERROR_GENERAL";
        case StatusCode::ERROR_TIMEOUT: return "ERROR_TIMEOUT";
        case StatusCode::NOT_INITIALIZED: return "NOT_INITIALIZED";
        case StatusCode::ERROR_INVALID_STATE: return "ERROR_INVALID_STATE";
        case StatusCode::ERROR_ACCESS_DENIED: return "ERROR_ACCESS_DENIED";
        case StatusCode::FAILURE: return "FAILURE";
        default: return "UNKNOWN_STATUS_" + std::to_string(static_cast<int>(code));
    }
}
} // anonymous namespace

StandardGroundSupportEquipmentInterface::StandardGroundSupportEquipmentInterface() {
}

StandardGroundSupportEquipmentInterface::~StandardGroundSupportEquipmentInterface() {
    if (initialized_) {
        shutdown();
    }
}

StatusCode StandardGroundSupportEquipmentInterface::initialize(const GSEInterfaceConfig& config) {
    std::lock_guard<std::mutex> lock(sessions_mutex_);
    
    if (initialized_) {
        Logger::warning("GSE interface already initialized");
        return StatusCode::ALREADY_INITIALIZED;
    }
    
    config_ = config;
    
    // Initialize communication interface if using ARINC 429
    if (config.default_connection_type == GSEConnectionType::ARINC_429) {
        avionics::ARINC429Interface::Config arinc_config;
        arinc_config.data_rate = avionics::ARINC429DataRate::LOW_SPEED;
        arinc_config.port_name = "GSE_TEST_BUS";
        arinc_config.enable_loopback = true; // GSE often uses loopback for testing
        arinc_config.enable_bit_monitoring = true;
        
        arinc429_ = avionics::createARINC429Interface(arinc_config);
        if (!arinc429_) {
            Logger::error("Failed to create ARINC 429 interface for GSE");
            return StatusCode::NOT_INITIALIZED;
        }
        
        StatusCode status = arinc429_->initialize();
        if (status != StatusCode::SUCCESS) {
            Logger::error("Failed to initialize ARINC 429 interface: " + toString(status));
            return status;
        }
    }
    
    // Initialize standard test sequences
    initializeStandardTests();
    
    // Initialize metrics
    metrics_ = {};
    metrics_.interface_healthy = true;
    
    // Start session monitoring thread
    monitoring_active_ = true;
    monitor_thread_ = std::thread(&StandardGroundSupportEquipmentInterface::monitorSessionTimeouts, this);
    
    initialized_ = true;
    healthy_ = true;
    
    Logger::info("GSE interface initialized successfully");
    return StatusCode::SUCCESS;
}

StatusCode StandardGroundSupportEquipmentInterface::shutdown() {
    {
        std::lock_guard<std::mutex> lock(sessions_mutex_);

        if (!initialized_) {
            return StatusCode::NOT_INITIALIZED;
        }

        initialized_ = false;
        monitoring_active_ = false;
    }

    monitoring_condition_.notify_all();
    if (monitor_thread_.joinable()) {
        monitor_thread_.join();
    }

    // End all active sessions
    {
        std::lock_guard<std::mutex> lock(sessions_mutex_);
        for (auto& [session_id, session] : active_sessions_) {
            if (session.session_active) {
                session.session_active = false;
                session.end_time = std::chrono::steady_clock::now();

                logActivity(session_id, "SESSION_TERMINATED",
                           {{"reason", "system_shutdown"}});
            }
        }
    }

    // Generate final activity report
    generateActivityReport("gse_final_activity_report.txt");
    
    // Shutdown communication interface
    if (arinc429_) {
        arinc429_->shutdown();
        arinc429_.reset();
    }
    
    healthy_ = false;
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.interface_healthy = false;
    }
    
    Logger::info("GSE interface shut down");
    return StatusCode::SUCCESS;
}

StatusCode StandardGroundSupportEquipmentInterface::startSession(
    const std::string& user_id,
    GSEAccessLevel access_level,
    const std::map<std::string, std::string>& credentials,
    GSESession& session) {
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(sessions_mutex_);
    
    // Check concurrent session limit
    size_t active_count = 0;
    for (const auto& [id, sess] : active_sessions_) {
        if (sess.session_active) {
            active_count++;
        }
    }
    
    if (active_count >= config_.max_concurrent_sessions) {
        Logger::warning("Maximum concurrent GSE sessions reached");
        return StatusCode::ERROR_GENERAL;
    }
    
    // Authenticate user
    if (config_.enable_authentication) {
        if (!authenticateUser(user_id, access_level, credentials)) {
            Logger::warning("GSE authentication failed for user: " + user_id);
            {
                std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
                metrics_.authentication_failures++;
            }
            return StatusCode::ERROR_ACCESS_DENIED;
        }
    }
    
    // Generate session ID
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<> dis(100000, 999999);
    std::string session_id = "GSE-" + std::to_string(dis(gen));
    
    // Create new session
    session.session_id = session_id;
    session.start_time = std::chrono::steady_clock::now();
    session.connection_type = config_.default_connection_type;
    session.operation_mode = GSEOperationMode::MONITOR_ONLY; // Start in safe mode
    session.access_level = access_level;
    session.user_id = user_id;
    session.gse_equipment_id = credentials.count("equipment_id") ? 
                              credentials.at("equipment_id") : "UNKNOWN";
    session.aircraft_tail_number = credentials.count("tail_number") ? 
                                  credentials.at("tail_number") : "UNKNOWN";
    session.session_active = true;
    
    // Store session
    active_sessions_[session_id] = session;
    session_last_activity_[session_id] = std::chrono::steady_clock::now();
    
    // Log session start
    logActivity(session_id, "SESSION_STARTED", 
               {{"user", user_id}, 
                {"access_level", std::to_string(static_cast<int>(access_level))},
                {"equipment", session.gse_equipment_id}});
    
    // Update metrics
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.sessions_started++;
    }
    
    // Notify callbacks
    notifyEventCallbacks("SESSION_STARTED", 
                        {{"session_id", session_id}, {"user_id", user_id}});
    
    Logger::info("GSE session started: " + session_id + " for user: " + user_id);
    return StatusCode::SUCCESS;
}

StatusCode StandardGroundSupportEquipmentInterface::endSession(const std::string& session_id) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(sessions_mutex_);
    
    auto it = active_sessions_.find(session_id);
    if (it == active_sessions_.end()) {
        Logger::warning("Attempting to end non-existent session: " + session_id);
        return StatusCode::NOT_FOUND;
    }
    
    if (!it->second.session_active) {
        Logger::warning("Session already ended: " + session_id);
        return StatusCode::ERROR_INVALID_STATE;
    }
    
    // End session
    it->second.session_active = false;
    it->second.end_time = std::chrono::steady_clock::now();
    
    // Log session end
    auto duration = std::chrono::duration_cast<std::chrono::minutes>(
        it->second.end_time - it->second.start_time);
    
    logActivity(session_id, "SESSION_ENDED", 
               {{"duration_minutes", std::to_string(duration.count())},
                {"activities_count", std::to_string(it->second.activities_performed.size())}});
    
    // Disable test mode if active
    if (test_mode_active_ && it->second.operation_mode == GSEOperationMode::INTERACTIVE) {
        test_mode_active_ = false;
        Logger::info("Test mode disabled due to session end");
    }
    
    // Notify callbacks
    notifyEventCallbacks("SESSION_ENDED", 
                        {{"session_id", session_id}, 
                         {"user_id", it->second.user_id}});
    
    Logger::info("GSE session ended: " + session_id);
    return StatusCode::SUCCESS;
}

StatusCode StandardGroundSupportEquipmentInterface::executeCommand(
    const std::string& session_id,
    const GSECommand& command,
    std::map<std::string, std::string>& response) {
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Validate session and access
    if (!validateSession(session_id, command.required_access_level)) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    
    // Update session activity
    {
        std::lock_guard<std::mutex> lock(sessions_mutex_);
        session_last_activity_[session_id] = std::chrono::steady_clock::now();
        active_sessions_[session_id].activities_performed.push_back(command.command_type);
    }
    
    // Check safety interlocks
    if (config_.enable_safety_interlocks && !checkSafetyInterlocks(command)) {
        Logger::warning("GSE command blocked by safety interlock: " + command.command_type);
        response["error"] = "Command blocked by safety interlock";
        return StatusCode::ERROR_GENERAL;
    }
    
    // Get confirmation if required
    if (command.requires_confirmation) {
        // In a real system, this would prompt the operator
        Logger::info("GSE command requires confirmation: " + command.command_type);
        response["confirmation_required"] = "true";
    }
    
    // Execute command with timeout
    auto start_time = std::chrono::steady_clock::now();
    StatusCode status = executeSystemCommand(command, response);
    auto end_time = std::chrono::steady_clock::now();
    
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time);
    
    // Check timeout
    if (duration > config_.command_timeout) {
        Logger::error("GSE command timeout: " + command.command_type);
        {
            std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
            metrics_.command_timeouts++;
        }
        status = StatusCode::ERROR_TIMEOUT;
    }
    
    // Log command execution
    logActivity(session_id, "COMMAND_EXECUTED", 
               {{"command", command.command_type},
                {"status", toString(status)},
                {"duration_ms", std::to_string(duration.count())}});
    
    // Update metrics
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.commands_executed++;
        metrics_.average_command_latency_ms = 
            (metrics_.average_command_latency_ms * (metrics_.commands_executed - 1) + 
             duration.count()) / metrics_.commands_executed;
    }
    
    response["execution_time_ms"] = std::to_string(duration.count());
    response["status"] = toString(status);
    
    return status;
}

StatusCode StandardGroundSupportEquipmentInterface::runTestSequence(
    const std::string& session_id,
    const GSETestSequence& sequence,
    std::map<std::string, std::string>& results) {
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Validate session and access
    if (!validateSession(session_id, sequence.required_access_level)) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    
    Logger::info("Running GSE test sequence: " + sequence.sequence_name);
    
    // Check prerequisites
    for (const auto& prereq : sequence.prerequisites) {
        if (results.find(prereq) == results.end() || results[prereq] != "PASS") {
            Logger::error("Test prerequisite not met: " + prereq);
            results["error"] = "Prerequisite not met: " + prereq;
            return StatusCode::ERROR_INVALID_STATE;
        }
    }
    
    // Execute test commands
    auto start_time = std::chrono::steady_clock::now();
    bool all_passed = true;
    
    for (size_t i = 0; i < sequence.commands.size(); ++i) {
        const auto& cmd = sequence.commands[i];
        std::map<std::string, std::string> cmd_response;
        
        StatusCode status = executeCommand(session_id, cmd, cmd_response);
        
        results["step_" + std::to_string(i)] = cmd.command_type;
        results["step_" + std::to_string(i) + "_result"] = toString(status);
        
        if (status != StatusCode::SUCCESS) {
            all_passed = false;
            if (sequence.safety_critical) {
                // Abort sequence on failure for safety-critical tests
                Logger::error("Safety-critical test step failed, aborting sequence");
                break;
            }
        }
    }
    
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::seconds>(
        end_time - start_time);
    
    // Compare with expected results
    bool results_match = true;
    for (const auto& [key, expected] : sequence.expected_results) {
        if (results.find(key) == results.end() || results[key] != expected) {
            results_match = false;
            results["expected_" + key] = expected;
            results["actual_" + key] = results[key];
        }
    }
    
    // Overall test result
    results["test_passed"] = (all_passed && results_match) ? "true" : "false";
    results["duration_seconds"] = std::to_string(duration.count());
    results["timestamp"] = std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count());
    
    // Log test execution
    logActivity(session_id, "TEST_SEQUENCE_RUN", 
               {{"sequence", sequence.sequence_name},
                {"passed", results["test_passed"]},
                {"duration_s", std::to_string(duration.count())}});
    
    // Update metrics
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.tests_run++;
    }
    
    return all_passed ? StatusCode::SUCCESS : StatusCode::ERROR_SELF_TEST_FAILURE;
}

StatusCode StandardGroundSupportEquipmentInterface::downloadData(
    const std::string& session_id,
    const GSEDataRequest& request,
    std::vector<uint8_t>& data) {
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Validate session - data download requires at least technician access
    if (!validateSession(session_id, GSEAccessLevel::TECHNICIAN)) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    
    Logger::info("GSE data download request: " + request.data_type);
    
    // Simulate data retrieval based on type
    data.clear();
    
    if (request.data_type == "fault_history") {
        // Simulate fault history data
        std::stringstream ss;
        ss << "Fault History Report\n";
        ss << "==================\n";
        ss << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n";
        ss << "No active faults\n";
        
        std::string content = ss.str();
        data.assign(content.begin(), content.end());
        
    } else if (request.data_type == "performance_data") {
        // Simulate performance data
        std::stringstream ss;
        ss << "Performance Data Export\n";
        ss << "=====================\n";
        ss << "CPU Usage: 45%\n";
        ss << "Memory Usage: 62%\n";
        ss << "Uptime: 1234 hours\n";
        
        std::string content = ss.str();
        data.assign(content.begin(), content.end());
        
    } else if (request.data_type == "configuration") {
        // Simulate configuration data
        std::stringstream ss;
        ss << "System Configuration\n";
        ss << "==================\n";
        ss << "Software Version: 1.0.0\n";
        ss << "Hardware Version: A320-AP-HW-1.0\n";
        
        std::string content = ss.str();
        data.assign(content.begin(), content.end());
        
    } else {
        Logger::error("Unknown data type requested: " + request.data_type);
        return StatusCode::INVALID_PARAMETER;
    }
    
    // Check size limit
    if (data.size() > request.max_size_bytes && request.max_size_bytes > 0) {
        Logger::warning("Data size exceeds limit, truncating");
        data.resize(request.max_size_bytes);
    }
    
    // Apply format conversion if needed
    if (request.format == "CSV") {
        // Would convert to CSV format
    } else if (request.format == "Binary") {
        // Already in binary format
    }
    
    // Log download
    logActivity(session_id, "DATA_DOWNLOADED", 
               {{"data_type", request.data_type},
                {"size_bytes", std::to_string(data.size())},
                {"format", request.format}});
    
    // Update metrics
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.data_bytes_downloaded += data.size();
    }
    
    return StatusCode::SUCCESS;
}

StatusCode StandardGroundSupportEquipmentInterface::uploadSoftware(
    const std::string& session_id,
    const std::string& software_id,
    const std::vector<uint8_t>& data,
    const std::vector<uint8_t>& verification_data) {
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Software upload requires manufacturer access
    if (!validateSession(session_id, GSEAccessLevel::MANUFACTURER)) {
        Logger::error("Insufficient access level for software upload");
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    
    Logger::info("GSE software upload request: " + software_id);
    
    // Verify software package
    // In a real system, this would verify signatures and checksums
    if (verification_data.empty()) {
        Logger::error("No verification data provided for software upload");
        return StatusCode::VALIDATION_FAILED;
    }
    
    // Simulate verification
    bool verified = true; // Would perform actual verification
    
    if (!verified) {
        Logger::error("Software verification failed");
        return StatusCode::VALIDATION_FAILED;
    }
    
    // Check if system is in correct state for upload
    if (test_mode_active_) {
        Logger::error("Cannot upload software while in test mode");
        return StatusCode::ERROR_INVALID_STATE;
    }
    
    // Simulate software upload process
    // In a real system, this would write to flash memory
    Logger::info("Uploading software package: " + software_id + 
             " (size: " + std::to_string(data.size()) + " bytes)");
    
    // Log upload
    logActivity(session_id, "SOFTWARE_UPLOADED", 
               {{"software_id", software_id},
                {"size_bytes", std::to_string(data.size())},
                {"verified", "true"}});
    
    // Update metrics
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.data_bytes_uploaded += data.size();
    }
    
    // Notify callbacks
    notifyEventCallbacks("SOFTWARE_UPLOADED", 
                        {{"session_id", session_id}, 
                         {"software_id", software_id}});
    
    return StatusCode::SUCCESS;
}

StatusCode StandardGroundSupportEquipmentInterface::performCalibration(
    const std::string& session_id,
    std::vector<GSECalibrationData>& calibration_data) {
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Calibration requires engineer access
    if (!validateSession(session_id, GSEAccessLevel::ENGINEER)) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    
    Logger::info("GSE calibration request for " + 
             std::to_string(calibration_data.size()) + " parameters");
    
    // Process each calibration parameter
    for (auto& cal : calibration_data) {
        Logger::info("Calibrating parameter: " + cal.parameter_name);
        
        // Simulate calibration process
        // In a real system, this would adjust system parameters
        double error = cal.measured_value - cal.reference_value;
        cal.correction_factor = 1.0 - (error / cal.reference_value);
        
        // Check if calibration is within acceptable range
        if (std::abs(cal.correction_factor - 1.0) > 0.1) { // 10% tolerance
            cal.calibration_passed = false;
            Logger::warning("Calibration failed for: " + cal.parameter_name + 
                       " (correction factor: " + std::to_string(cal.correction_factor) + ")");
        } else {
            cal.calibration_passed = true;
            Logger::info("Calibration passed for: " + cal.parameter_name);
        }
        
        cal.calibration_time = std::chrono::steady_clock::now();
        
        // Get technician ID from session
        std::lock_guard<std::mutex> lock(sessions_mutex_);
        cal.technician_id = active_sessions_[session_id].user_id;
    }
    
    // Generate calibration certificate number
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<> dis(100000, 999999);
    std::string cert_number = "CERT-" + std::to_string(dis(gen));
    
    for (auto& cal : calibration_data) {
        cal.certificate_number = cert_number;
    }
    
    // Log calibration
    int passed_count = std::count_if(calibration_data.begin(), calibration_data.end(),
        [](const GSECalibrationData& cal) { return cal.calibration_passed; });
    
    logActivity(session_id, "CALIBRATION_PERFORMED", 
               {{"parameters_count", std::to_string(calibration_data.size())},
                {"passed_count", std::to_string(passed_count)},
                {"certificate", cert_number}});
    
    // Update metrics
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.calibrations_performed++;
    }
    
    return (passed_count == calibration_data.size()) ? 
           StatusCode::SUCCESS : StatusCode::ERROR_GENERAL;
}

StatusCode StandardGroundSupportEquipmentInterface::getSystemStatus(
    const std::string& session_id,
    std::map<std::string, std::string>& status) {
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Basic monitoring requires only basic access
    if (!validateSession(session_id, GSEAccessLevel::BASIC)) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    
    // Gather system status
    status.clear();
    
    // Basic system information
    status["system_id"] = "AUTOPILOT";
    status["software_version"] = "1.0.0";
    status["hardware_version"] = "A320-AP-HW-1.0";
    status["system_state"] = test_mode_active_ ? "TEST_MODE" : "OPERATIONAL";
    
    // Health status
    status["system_healthy"] = healthy_ ? "true" : "false";
    status["uptime_hours"] = "1234"; // Would get actual uptime
    status["last_reset"] = "2024-01-01T00:00:00Z";
    
    // Performance metrics
    status["cpu_usage_percent"] = "45";
    status["memory_usage_percent"] = "62";
    status["temperature_celsius"] = "35.5";
    
    // Fault status
    status["active_faults"] = "0";
    status["pending_maintenance"] = "false";
    
    // Configuration status
    status["configuration_valid"] = "true";
    status["last_calibration"] = "2024-01-15T10:30:00Z";
    
    // Communication status
    if (arinc429_) {
        status["arinc429_healthy"] = arinc429_->isHealthy() ? "true" : "false";
    }
    
    // Log status query
    logActivity(session_id, "STATUS_QUERIED", {});
    
    return StatusCode::SUCCESS;
}

StatusCode StandardGroundSupportEquipmentInterface::setTestMode(
    const std::string& session_id,
    bool enable,
    const std::map<std::string, std::string>& test_config) {
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Test mode requires at least technician access
    if (!validateSession(session_id, GSEAccessLevel::TECHNICIAN)) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    
    // Update session mode
    {
        std::lock_guard<std::mutex> lock(sessions_mutex_);
        auto& session = active_sessions_[session_id];
        
        if (enable) {
            session.operation_mode = GSEOperationMode::INTERACTIVE;
            test_mode_active_ = true;
            
            Logger::warning("TEST MODE ENABLED - System may not respond normally");
            
            // Apply test configuration
            for (const auto& [key, value] : test_config) {
                Logger::info("Test config: " + key + " = " + value);
            }
        } else {
            session.operation_mode = GSEOperationMode::MONITOR_ONLY;
            test_mode_active_ = false;
            
            Logger::info("TEST MODE DISABLED - System returning to normal operation");
        }
    }
    
    // Log mode change
    logActivity(session_id, enable ? "TEST_MODE_ENABLED" : "TEST_MODE_DISABLED", 
               test_config);
    
    // Notify callbacks
    notifyEventCallbacks(enable ? "TEST_MODE_ENABLED" : "TEST_MODE_DISABLED",
                        {{"session_id", session_id}});
    
    return StatusCode::SUCCESS;
}

std::vector<GSETestSequence> StandardGroundSupportEquipmentInterface::getAvailableTests(
    const std::string& session_id) const {
    
    if (!initialized_) {
        return {};
    }
    
    // Get session access level
    GSEAccessLevel access_level = GSEAccessLevel::BASIC;
    {
        std::lock_guard<std::mutex> lock(sessions_mutex_);
        auto it = active_sessions_.find(session_id);
        if (it != active_sessions_.end()) {
            access_level = it->second.access_level;
        }
    }
    
    // Filter tests based on access level
    std::lock_guard<std::mutex> lock(tests_mutex_);
    std::vector<GSETestSequence> filtered_tests;
    
    for (const auto& test : available_tests_) {
        if (static_cast<int>(test.required_access_level) <= static_cast<int>(access_level)) {
            filtered_tests.push_back(test);
        }
    }
    
    return filtered_tests;
}

std::vector<GSESession> StandardGroundSupportEquipmentInterface::getActiveSessions() const {
    std::lock_guard<std::mutex> lock(sessions_mutex_);
    
    std::vector<GSESession> active;
    for (const auto& [id, session] : active_sessions_) {
        if (session.session_active) {
            active.push_back(session);
        }
    }
    
    return active;
}

int StandardGroundSupportEquipmentInterface::registerEventCallback(
    std::function<void(const std::string&, const std::map<std::string, std::string>&)> callback) {
    
    std::lock_guard<std::mutex> lock(callback_mutex_);
    int id = next_callback_id_++;
    callbacks_[id] = callback;
    return id;
}

bool StandardGroundSupportEquipmentInterface::unregisterEventCallback(int callback_id) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    return callbacks_.erase(callback_id) > 0;
}

StatusCode StandardGroundSupportEquipmentInterface::performBuiltInTest() {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    Logger::info("Starting GSE interface built-in test");
    
    // Test communication interface
    if (arinc429_) {
        StatusCode status = arinc429_->runBuiltInTest();
        if (status != StatusCode::SUCCESS) {
            Logger::error("ARINC 429 BIT failed: " + toString(status));
            return status;
        }
    }
    
    // Test authentication (if enabled)
    if (config_.enable_authentication) {
        std::map<std::string, std::string> test_creds = {
            {"username", "test_user"},
            {"password", "test_pass"},
            {"equipment_id", "GSE-TEST-001"}
        };
        
        if (!authenticateUser("test_user", GSEAccessLevel::BASIC, test_creds)) {
            Logger::error("Authentication test failed");
            return StatusCode::SELF_TEST_FAILED;
        }
    }
    
    // Test session management
    GSESession test_session;
    StatusCode status = startSession("bit_test_user", GSEAccessLevel::BASIC,
                                   {{"equipment_id", "BIT-TEST"}}, test_session);
    if (status != StatusCode::SUCCESS) {
        Logger::error("Session creation test failed: " + toString(status));
        return status;
    }
    
    // Test command execution
    GSECommand test_cmd;
    test_cmd.command_id = "BIT_TEST_CMD";
    test_cmd.command_type = GSECommands::RUN_SELF_TEST;
    test_cmd.required_access_level = GSEAccessLevel::BASIC;
    
    std::map<std::string, std::string> response;
    status = executeCommand(test_session.session_id, test_cmd, response);
    if (status != StatusCode::SUCCESS && status != StatusCode::ERROR_NOT_SUPPORTED) {
        Logger::error("Command execution test failed: " + toString(status));
        endSession(test_session.session_id);
        return status;
    }
    
    // End test session
    status = endSession(test_session.session_id);
    if (status != StatusCode::SUCCESS) {
        Logger::error("Session termination test failed: " + toString(status));
        return status;
    }
    
    Logger::info("GSE interface built-in test passed");
    return StatusCode::SUCCESS;
}

bool StandardGroundSupportEquipmentInterface::isHealthy() const {
    if (!initialized_) {
        return false;
    }
    
    // Check communication interface
    if (arinc429_ && !arinc429_->isHealthy()) {
        return false;
    }
    
    // Check metrics for issues
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        
        // Check authentication failure rate
        if (metrics_.sessions_started > 0) {
            double auth_failure_rate = static_cast<double>(metrics_.authentication_failures) /
                                     static_cast<double>(metrics_.sessions_started + 
                                                       metrics_.authentication_failures);
            if (auth_failure_rate > 0.5) { // 50% failure rate
                return false;
            }
        }
        
        // Check command timeout rate
        if (metrics_.commands_executed > 0) {
            double timeout_rate = static_cast<double>(metrics_.command_timeouts) /
                                static_cast<double>(metrics_.commands_executed);
            if (timeout_rate > 0.1) { // 10% timeout rate
                return false;
            }
        }
    }
    
    return healthy_.load();
}

StandardGroundSupportEquipmentInterface::PerformanceMetrics 
StandardGroundSupportEquipmentInterface::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return metrics_;
}

StatusCode StandardGroundSupportEquipmentInterface::generateActivityReport(
    const std::string& filepath,
    const TimePoint& start_time,
    const TimePoint& end_time) const {
    
    std::ofstream report(filepath);
    if (!report.is_open()) {
        Logger::error("Failed to open activity report file: " + filepath);
        return StatusCode::IO_ERROR;
    }
    
    report << "Ground Support Equipment Activity Report\n";
    report << "======================================\n\n";
    
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    report << "Generated: " << std::ctime(&time_t) << "\n";
    
    // Session summary
    {
        std::lock_guard<std::mutex> lock(sessions_mutex_);
        report << "Sessions Summary:\n";
        report << "  Total Sessions: " << active_sessions_.size() << "\n";
        
        int active_count = 0;
        for (const auto& [id, session] : active_sessions_) {
            if (session.session_active) active_count++;
        }
        report << "  Active Sessions: " << active_count << "\n\n";
        
        // Session details
        report << "Session Details:\n";
        for (const auto& [id, session] : active_sessions_) {
            if ((start_time == TimePoint() || session.start_time >= start_time) &&
                (end_time == TimePoint() || session.start_time <= end_time)) {
                
                report << "  Session: " << id << "\n";
                report << "    User: " << session.user_id << "\n";
                report << "    Equipment: " << session.gse_equipment_id << "\n";
                report << "    Aircraft: " << session.aircraft_tail_number << "\n";
                report << "    Status: " << (session.session_active ? "Active" : "Ended") << "\n";
                report << "    Activities: " << session.activities_performed.size() << "\n\n";
            }
        }
    }
    
    // Activity log
    {
        std::lock_guard<std::mutex> lock(activity_mutex_);
        report << "Activity Log (" << activity_history_.size() << " entries):\n";
        
        for (const auto& activity : activity_history_) {
            if ((start_time == TimePoint() || activity.timestamp >= start_time) &&
                (end_time == TimePoint() || activity.timestamp <= end_time)) {
                
                auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
                    activity.timestamp - std::chrono::steady_clock::now());
                auto activity_time_t = std::chrono::system_clock::to_time_t(
                    std::chrono::system_clock::now() + elapsed);
                
                report << "  " << std::ctime(&activity_time_t);
                report << "    Session: " << activity.session_id << "\n";
                report << "    Activity: " << activity.activity << "\n";
                
                if (!activity.details.empty()) {
                    report << "    Details: ";
                    for (const auto& [key, value] : activity.details) {
                        report << key << "=" << value << " ";
                    }
                    report << "\n";
                }
                report << "\n";
            }
        }
    }
    
    // Performance metrics
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        report << "Performance Metrics:\n";
        report << "  Sessions Started: " << metrics_.sessions_started << "\n";
        report << "  Commands Executed: " << metrics_.commands_executed << "\n";
        report << "  Tests Run: " << metrics_.tests_run << "\n";
        report << "  Data Downloaded: " << metrics_.data_bytes_downloaded << " bytes\n";
        report << "  Data Uploaded: " << metrics_.data_bytes_uploaded << " bytes\n";
        report << "  Calibrations: " << metrics_.calibrations_performed << "\n";
        report << "  Auth Failures: " << metrics_.authentication_failures << "\n";
        report << "  Command Timeouts: " << metrics_.command_timeouts << "\n";
        report << "  Avg Command Latency: " << metrics_.average_command_latency_ms << " ms\n";
    }
    
    report.close();
    Logger::info("Generated GSE activity report: " + filepath);
    return StatusCode::SUCCESS;
}

bool StandardGroundSupportEquipmentInterface::authenticateUser(
    const std::string& user_id,
    GSEAccessLevel access_level,
    const std::map<std::string, std::string>& credentials) {
    
    // Simple authentication simulation
    // In a real system, this would verify against a secure database
    
    if (credentials.find("username") == credentials.end() ||
        credentials.find("password") == credentials.end()) {
        return false;
    }
    
    // Check access level authorization
    // In a real system, this would check user permissions
    if (access_level == GSEAccessLevel::MANUFACTURER) {
        // Only specific users can have manufacturer access
        if (user_id != "manufacturer_admin") {
            Logger::warning("User not authorized for manufacturer access: " + user_id);
            return false;
        }
    }
    
    // Verify equipment ID for traceability
    if (credentials.find("equipment_id") == credentials.end()) {
        Logger::warning("No equipment ID provided for GSE authentication");
        return false;
    }
    
    Logger::info("GSE user authenticated: " + user_id);
    return true;
}

bool StandardGroundSupportEquipmentInterface::validateSession(
    const std::string& session_id,
    GSEAccessLevel required_access) {
    
    std::lock_guard<std::mutex> lock(sessions_mutex_);
    
    auto it = active_sessions_.find(session_id);
    if (it == active_sessions_.end()) {
        Logger::error("Invalid session ID: " + session_id);
        return false;
    }
    
    if (!it->second.session_active) {
        Logger::error("Session is not active: " + session_id);
        return false;
    }
    
    // Check session timeout
    auto now = std::chrono::steady_clock::now();
    auto last_activity = session_last_activity_[session_id];
    if (now - last_activity > config_.session_timeout) {
        Logger::warning("Session timed out: " + session_id);
        it->second.session_active = false;
        return false;
    }
    
    // Check access level
    if (static_cast<int>(it->second.access_level) < static_cast<int>(required_access)) {
        Logger::warning("Insufficient access level for session: " + session_id);
        return false;
    }
    
    return true;
}

bool StandardGroundSupportEquipmentInterface::checkSafetyInterlocks(const GSECommand& command) {
    // Check various safety conditions based on command type
    
    if (command.command_type == GSECommands::SYSTEM_RESET) {
        // Don't allow reset during critical operations
        if (test_mode_active_) {
            Logger::warning("Cannot reset system during test mode");
            return false;
        }
    }
    
    if (command.command_type == GSECommands::FORCE_FAILOVER) {
        // Require confirmation for failover
        if (!command.requires_confirmation) {
            Logger::warning("Failover command must require confirmation");
            return false;
        }
    }
    
    if (command.command_type == "DISABLE_ENVELOPE_PROTECTION") {
        // Never allow disabling safety features
        Logger::error("Attempted to disable critical safety feature");
        return false;
    }
    
    return true;
}

void StandardGroundSupportEquipmentInterface::logActivity(
    const std::string& session_id,
    const std::string& activity,
    const std::map<std::string, std::string>& details) {
    
    if (!config_.enable_audit_logging) {
        return;
    }
    
    std::lock_guard<std::mutex> lock(activity_mutex_);
    
    ActivityLog log_entry;
    log_entry.timestamp = std::chrono::steady_clock::now();
    log_entry.session_id = session_id;
    log_entry.activity = activity;
    log_entry.details = details;
    
    activity_history_.push_back(log_entry);
    
    // Limit history size
    if (activity_history_.size() > 10000) {
        activity_history_.erase(activity_history_.begin());
    }
}

StatusCode StandardGroundSupportEquipmentInterface::executeSystemCommand(
    const GSECommand& command,
    std::map<std::string, std::string>& response) {
    
    // Execute command based on type
    if (command.command_type == GSECommands::RUN_SELF_TEST) {
        // Trigger system self-test
        response["test_started"] = "true";
        response["estimated_duration"] = "30";
        return StatusCode::SUCCESS;
        
    } else if (command.command_type == GSECommands::CLEAR_FAULTS) {
        // Clear all faults
        response["faults_cleared"] = "0"; // No faults to clear
        return StatusCode::SUCCESS;
        
    } else if (command.command_type == GSECommands::GET_PARAMETER) {
        // Get system parameter
        if (command.parameters.find("parameter_name") != command.parameters.end()) {
            std::string param = command.parameters.at("parameter_name");
            response[param] = "value_placeholder";
            return StatusCode::SUCCESS;
        }
        return StatusCode::INVALID_PARAMETER;
        
    } else if (command.command_type == GSECommands::SET_PARAMETER) {
        // Set system parameter
        if (command.parameters.find("parameter_name") != command.parameters.end() &&
            command.parameters.find("parameter_value") != command.parameters.end()) {
            // Would set parameter in real system
            response["parameter_set"] = "true";
            return StatusCode::SUCCESS;
        }
        return StatusCode::INVALID_PARAMETER;
        
    } else if (command.command_type == GSECommands::VERIFY_CONFIGURATION) {
        // Verify system configuration
        response["configuration_valid"] = "true";
        response["checksum"] = "ABC123";
        return StatusCode::SUCCESS;
        
    } else {
        Logger::warning("Unknown GSE command: " + command.command_type);
        return StatusCode::ERROR_NOT_SUPPORTED;
    }
}

void StandardGroundSupportEquipmentInterface::monitorSessionTimeouts() {
    while (true) {
        std::unique_lock<std::mutex> monitoring_lock(monitoring_mutex_);
        const bool shutdown_requested = monitoring_condition_.wait_for(
            monitoring_lock,
            std::chrono::seconds(30),
            [this] { return !monitoring_active_.load(); });
        monitoring_lock.unlock();

        if (shutdown_requested || !monitoring_active_.load()) {
            return;
        }

        auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lock(sessions_mutex_);
        
        for (auto& [session_id, session] : active_sessions_) {
            if (session.session_active) {
                auto last_activity = session_last_activity_[session_id];
                if (now - last_activity > config_.session_timeout) {
                    // Session timed out
                    session.session_active = false;
                    session.end_time = now;
                    
                    Logger::warning("GSE session timed out: " + session_id);
                    logActivity(session_id, "SESSION_TIMEOUT", {});
                    
                    // Disable test mode if this session had it enabled
                    if (test_mode_active_ && session.operation_mode == GSEOperationMode::INTERACTIVE) {
                        test_mode_active_ = false;
                        Logger::info("Test mode disabled due to session timeout");
                    }
                }
            }
        }
    }
}

void StandardGroundSupportEquipmentInterface::initializeStandardTests() {
    std::lock_guard<std::mutex> lock(tests_mutex_);
    
    // Basic system test
    GSETestSequence basic_test;
    basic_test.sequence_id = "BASIC_SYSTEM_TEST";
    basic_test.sequence_name = "Basic System Test";
    basic_test.description = "Verify basic system functionality";
    basic_test.estimated_duration = std::chrono::seconds(60);
    basic_test.required_access_level = GSEAccessLevel::TECHNICIAN;
    basic_test.safety_critical = false;
    
    GSECommand self_test_cmd;
    self_test_cmd.command_type = GSECommands::RUN_SELF_TEST;
    self_test_cmd.required_access_level = GSEAccessLevel::BASIC;
    basic_test.commands.push_back(self_test_cmd);
    
    GSECommand verify_config_cmd;
    verify_config_cmd.command_type = GSECommands::VERIFY_CONFIGURATION;
    verify_config_cmd.required_access_level = GSEAccessLevel::BASIC;
    basic_test.commands.push_back(verify_config_cmd);
    
    basic_test.expected_results["test_passed"] = "true";
    basic_test.expected_results["configuration_valid"] = "true";
    
    available_tests_.push_back(basic_test);
    
    // Comprehensive system test
    GSETestSequence comprehensive_test;
    comprehensive_test.sequence_id = "COMPREHENSIVE_TEST";
    comprehensive_test.sequence_name = "Comprehensive System Test";
    comprehensive_test.description = "Full system validation including all subsystems";
    comprehensive_test.estimated_duration = std::chrono::seconds(300);
    comprehensive_test.required_access_level = GSEAccessLevel::ENGINEER;
    comprehensive_test.safety_critical = false;
    comprehensive_test.prerequisites = {"BASIC_SYSTEM_TEST"};
    
    // Would add more comprehensive test commands
    available_tests_.push_back(comprehensive_test);
    
    // Fault injection test
    GSETestSequence fault_test;
    fault_test.sequence_id = "FAULT_INJECTION_TEST";
    fault_test.sequence_name = "Fault Injection Test";
    fault_test.description = "Test system fault handling capabilities";
    fault_test.estimated_duration = std::chrono::seconds(120);
    fault_test.required_access_level = GSEAccessLevel::ENGINEER;
    fault_test.safety_critical = true;
    
    available_tests_.push_back(fault_test);
}

void StandardGroundSupportEquipmentInterface::notifyEventCallbacks(
    const std::string& event_type,
    const std::map<std::string, std::string>& event_data) {
    
    std::lock_guard<std::mutex> lock(callback_mutex_);
    
    for (const auto& [id, callback] : callbacks_) {
        try {
            callback(event_type, event_data);
        } catch (const std::exception& e) {
            Logger::error("GSE event callback exception: " + std::string(e.what()));
        }
    }
}

std::unique_ptr<GroundSupportEquipmentInterface> createGroundSupportEquipmentInterface() {
    return std::make_unique<StandardGroundSupportEquipmentInterface>();
}

} // namespace ap
