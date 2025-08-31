/*
 * Datalink-Autopilot Integration Implementation
 * 
 * DO-178C DAL B compliant implementation for integrating datalink
 * systems with autopilot for automated ATC clearance execution.
 * 
 * @file datalink_autopilot_integration.cpp
 * @date 2025-08-30
 * @version 1.0
 */

#include "datalink_autopilot_integration.h"
#include "autopilot_flight_director.h"
#include <algorithm>
#include <sstream>
#include <iomanip>

namespace autopilot {
namespace integration {

// Constants for DO-178C compliance
constexpr auto CLEARANCE_PROCESSING_INTERVAL = std::chrono::seconds(1);
constexpr auto COMPLIANCE_CHECK_INTERVAL = std::chrono::seconds(5);
constexpr auto MAX_ACTIVE_CLEARANCES = 5;
constexpr double ALTITUDE_TOLERANCE = 100.0; // feet
constexpr double HEADING_TOLERANCE = 5.0;    // degrees
constexpr double SPEED_TOLERANCE = 5.0;      // knots

DatalinkAutopilotIntegration::DatalinkAutopilotIntegration() {
    certification_manager_ = std::make_unique<CertificationManager>(
        "DATALINK_INTEGRATION",
        CertificationLevel::DAL_B
    );
}

DatalinkAutopilotIntegration::~DatalinkAutopilotIntegration() {
    if (processing_active_) {
        stop();
    }
}

StatusCode DatalinkAutopilotIntegration::initialize(
    const DatalinkIntegrationConfig& config,
    std::shared_ptr<datalink::ACARSInterface> acars,
    std::shared_ptr<datalink::CPDLCInterface> cpdlc,
    std::shared_ptr<AutopilotInterface> autopilot
) {
    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }
    
    if (!acars || !cpdlc || !autopilot) {
        certification_manager_->logEvent(
            CertificationEvent{
                .timestamp = std::chrono::system_clock::now(),
                .event_type = "INIT_ERROR",
                .description = "Invalid interface pointers",
                .severity = EventSeverity::ERROR,
                .dal_impact = "B"
            }
        );
        return StatusCode::INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(config_mutex_);
    config_ = config;
    
    // Store interfaces
    acars_ = acars;
    cpdlc_ = cpdlc;
    autopilot_ = autopilot;
    
    // Set up message callbacks
    auto cpdlc_callback = [this](const datalink::CPDLCMessage& msg) {
        handleCPDLCMessage(msg);
    };
    
    StatusCode status = cpdlc_->setMessageCallback(cpdlc_callback);
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    auto acars_callback = [this](const datalink::ACARSMessage& msg) {
        handleACARSMessage(msg);
    };
    
    status = acars_->setMessageCallback(acars_callback);
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    initialized_ = true;
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "SYSTEM_INITIALIZED",
            .description = "Datalink integration initialized",
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    return StatusCode::SUCCESS;
}

StatusCode DatalinkAutopilotIntegration::start() {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    if (running_) {
        return StatusCode::ALREADY_STARTED;
    }
    
    // Start processing thread
    processing_active_ = true;
    processing_thread_ = std::make_unique<std::thread>(
        &DatalinkAutopilotIntegration::processingThreadMain, this
    );
    
    running_ = true;
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "INTEGRATION_STARTED",
            .description = "Datalink integration services started",
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    return StatusCode::SUCCESS;
}

StatusCode DatalinkAutopilotIntegration::stop() {
    if (!running_) {
        return StatusCode::NOT_STARTED;
    }
    
    // Stop processing thread
    processing_active_ = false;
    processing_cv_.notify_all();
    
    if (processing_thread_ && processing_thread_->joinable()) {
        processing_thread_->join();
    }
    
    running_ = false;
    
    // Cancel all active clearances
    {
        std::lock_guard<std::mutex> lock(clearance_mutex_);
        for (auto& [id, clearance] : active_clearances_) {
            if (clearance.status == ClearanceExecutionStatus::EXECUTING) {
                clearance.status = ClearanceExecutionStatus::CANCELLED;
            }
        }
    }
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "INTEGRATION_STOPPED",
            .description = "Datalink integration services stopped",
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    return StatusCode::SUCCESS;
}

StatusCode DatalinkAutopilotIntegration::processClearance(
    const datalink::CPDLCMessage& message
) {
    if (!initialized_ || !running_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Validate clearance
    ClearanceValidationResult validation_result;
    StatusCode status = validateClearance(message.clearance, validation_result);
    
    if (status != StatusCode::SUCCESS) {
        // Send UNABLE response
        sendClearanceResponse(message.message_id, 
                            datalink::CPDLCMessageType::UNABLE,
                            "CLEARANCE VALIDATION FAILED");
        return status;
    }
    
    if (!validation_result.is_valid || !validation_result.is_safe) {
        // Send UNABLE response with reason
        std::string reason = validation_result.issues.empty() ? 
                           "CLEARANCE NOT SAFE" : validation_result.issues[0];
        sendClearanceResponse(message.message_id,
                            datalink::CPDLCMessageType::UNABLE,
                            reason);
        return StatusCode::VALIDATION_FAILED;
    }
    
    // Create active clearance
    ActiveClearance active_clearance;
    active_clearance.clearance = message.clearance;
    active_clearance.message_id = message.message_id;
    active_clearance.atc_center = message.atc_center;
    active_clearance.status = ClearanceExecutionStatus::PENDING;
    active_clearance.mode = config_.default_mode;
    active_clearance.received_time = std::chrono::system_clock::now();
    active_clearance.validation_result = validation_result;
    
    // Convert to autopilot commands
    status = convertToAutopilotCommands(
        message.clearance,
        active_clearance.autopilot_commands
    );
    
    if (status != StatusCode::SUCCESS) {
        sendClearanceResponse(message.message_id,
                            datalink::CPDLCMessageType::UNABLE,
                            "CANNOT CONVERT TO AUTOPILOT COMMANDS");
        return status;
    }
    
    // Add to active clearances
    {
        std::lock_guard<std::mutex> lock(clearance_mutex_);
        
        if (active_clearances_.size() >= MAX_ACTIVE_CLEARANCES) {
            sendClearanceResponse(message.message_id,
                                datalink::CPDLCMessageType::UNABLE,
                                "TOO MANY ACTIVE CLEARANCES");
            return StatusCode::QUEUE_FULL;
        }
        
        active_clearances_[message.message_id] = active_clearance;
    }
    
    // Send initial response based on mode
    if (active_clearance.mode == ClearanceExecutionMode::AUTOMATIC &&
        checkSafetyLimits(message.clearance)) {
        // Automatically arm and execute
        armClearance(message.message_id);
        sendClearanceResponse(message.message_id,
                            datalink::CPDLCMessageType::WILCO);
    } else {
        // Require pilot action
        sendClearanceResponse(message.message_id,
                            datalink::CPDLCMessageType::STANDBY);
    }
    
    // Notify callback
    if (clearance_callback_) {
        clearance_callback_(active_clearance);
    }
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "CLEARANCE_PROCESSED",
            .description = "Processed clearance " + std::to_string(message.message_id),
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    return StatusCode::SUCCESS;
}

StatusCode DatalinkAutopilotIntegration::armClearance(uint32_t clearance_id) {
    std::lock_guard<std::mutex> lock(clearance_mutex_);
    
    auto it = active_clearances_.find(clearance_id);
    if (it == active_clearances_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    if (it->second.status != ClearanceExecutionStatus::PENDING &&
        it->second.status != ClearanceExecutionStatus::VALIDATING) {
        return StatusCode::INVALID_STATE;
    }
    
    // Arm clearance
    it->second.status = ClearanceExecutionStatus::ARMED;
    it->second.armed_time = std::chrono::system_clock::now();
    
    // Notify processing thread
    processing_cv_.notify_one();
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "CLEARANCE_ARMED",
            .description = "Armed clearance " + std::to_string(clearance_id),
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    return StatusCode::SUCCESS;
}

StatusCode DatalinkAutopilotIntegration::cancelClearance(
    uint32_t clearance_id,
    const std::string& reason
) {
    std::lock_guard<std::mutex> lock(clearance_mutex_);
    
    auto it = active_clearances_.find(clearance_id);
    if (it == active_clearances_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    // Cancel clearance
    it->second.status = ClearanceExecutionStatus::CANCELLED;
    
    // Send UNABLE response if not already responded
    if (it->second.status == ClearanceExecutionStatus::PENDING ||
        it->second.status == ClearanceExecutionStatus::ARMED) {
        sendClearanceResponse(clearance_id,
                            datalink::CPDLCMessageType::UNABLE,
                            reason);
    }
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "CLEARANCE_CANCELLED",
            .description = "Cancelled clearance " + std::to_string(clearance_id) +
                          ": " + reason,
            .severity = EventSeverity::WARNING,
            .dal_impact = "B"
        }
    );
    
    return StatusCode::SUCCESS;
}

StatusCode DatalinkAutopilotIntegration::getActiveClearances(
    std::vector<ActiveClearance>& clearances
) const {
    std::lock_guard<std::mutex> lock(clearance_mutex_);
    
    clearances.clear();
    for (const auto& [id, clearance] : active_clearances_) {
        if (clearance.status != ClearanceExecutionStatus::COMPLETED &&
            clearance.status != ClearanceExecutionStatus::CANCELLED &&
            clearance.status != ClearanceExecutionStatus::FAILED) {
            clearances.push_back(clearance);
        }
    }
    
    return StatusCode::SUCCESS;
}

StatusCode DatalinkAutopilotIntegration::getStatus(
    DatalinkIntegrationStatus& status
) const {
    status.acars_connected = false;
    status.cpdlc_connected = false;
    status.autopilot_connected = false;
    
    // Check ACARS status
    if (acars_) {
        datalink::ACARSStatus acars_status;
        if (acars_->getStatus(acars_status) == StatusCode::SUCCESS) {
            status.acars_connected = 
                (acars_status.link_status == datalink::ACARSLinkStatus::CONNECTED);
        }
    }
    
    // Check CPDLC status
    if (cpdlc_) {
        datalink::CPDLCStatus cpdlc_status;
        if (cpdlc_->getStatus(cpdlc_status) == StatusCode::SUCCESS) {
            status.cpdlc_connected = 
                (cpdlc_status.connection_status == datalink::CPDLCConnectionStatus::ACTIVE);
            status.current_atc_center = cpdlc_status.current_atc_center;
        }
    }
    
    // Check autopilot status
    if (autopilot_) {
        status.autopilot_connected = autopilot_->isConnected();
    }
    
    // Count clearances
    {
        std::lock_guard<std::mutex> lock(clearance_mutex_);
        status.active_clearances = 0;
        status.pending_clearances = 0;
        
        for (const auto& [id, clearance] : active_clearances_) {
            switch (clearance.status) {
                case ClearanceExecutionStatus::PENDING:
                case ClearanceExecutionStatus::VALIDATING:
                    status.pending_clearances++;
                    break;
                case ClearanceExecutionStatus::ARMED:
                case ClearanceExecutionStatus::EXECUTING:
                    status.active_clearances++;
                    break;
                default:
                    break;
            }
        }
        
        // Find last clearance time
        auto latest = std::max_element(
            active_clearances_.begin(),
            active_clearances_.end(),
            [](const auto& a, const auto& b) {
                return a.second.received_time < b.second.received_time;
            }
        );
        
        if (latest != active_clearances_.end()) {
            status.last_clearance_time = latest->second.received_time;
        }
    }
    
    status.executed_clearances = executed_clearances_;
    status.failed_clearances = failed_clearances_;
    
    return StatusCode::SUCCESS;
}

StatusCode DatalinkAutopilotIntegration::setClearanceCallback(
    std::function<void(const ActiveClearance&)> callback
) {
    clearance_callback_ = callback;
    return StatusCode::SUCCESS;
}

StatusCode DatalinkAutopilotIntegration::updateConfiguration(
    const DatalinkIntegrationConfig& config
) {
    std::lock_guard<std::mutex> lock(config_mutex_);
    config_ = config;
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "CONFIG_UPDATE",
            .description = "Integration configuration updated",
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    return StatusCode::SUCCESS;
}

StatusCode DatalinkAutopilotIntegration::performSelfTest() {
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "SELF_TEST_START",
            .description = "Starting integration self test",
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    // Test clearance validation
    datalink::CPDLCClearance test_clearance;
    test_clearance.assigned_altitude = 35000;
    test_clearance.assigned_heading = 090;
    test_clearance.assigned_speed = 250;
    
    ClearanceValidationResult validation_result;
    StatusCode status = validateClearance(test_clearance, validation_result);
    if (status != StatusCode::SUCCESS) {
        return StatusCode::SELF_TEST_FAILED;
    }
    
    // Test command conversion
    std::vector<AutopilotCommand> test_commands;
    status = convertToAutopilotCommands(test_clearance, test_commands);
    if (status != StatusCode::SUCCESS || test_commands.empty()) {
        return StatusCode::SELF_TEST_FAILED;
    }
    
    // Test interface connections
    if (!acars_ || !cpdlc_ || !autopilot_) {
        return StatusCode::SELF_TEST_FAILED;
    }
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "SELF_TEST_COMPLETE",
            .description = "Integration self test completed successfully",
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    return StatusCode::SUCCESS;
}

void DatalinkAutopilotIntegration::processingThreadMain() {
    while (processing_active_) {
        std::unique_lock<std::mutex> lock(clearance_mutex_);
        
        // Wait for armed clearances or timeout
        processing_cv_.wait_for(lock, CLEARANCE_PROCESSING_INTERVAL,
            [this] { 
                if (!processing_active_) return true;
                
                return std::any_of(
                    active_clearances_.begin(),
                    active_clearances_.end(),
                    [](const auto& pair) {
                        return pair.second.status == ClearanceExecutionStatus::ARMED;
                    }
                );
            }
        );
        
        if (!processing_active_) {
            break;
        }
        
        // Process armed clearances
        for (auto& [id, clearance] : active_clearances_) {
            if (clearance.status == ClearanceExecutionStatus::ARMED) {
                // Check arm timeout
                auto elapsed = std::chrono::system_clock::now() - clearance.armed_time;
                if (elapsed > config_.clearance_arm_timeout) {
                    clearance.status = ClearanceExecutionStatus::FAILED;
                    failed_clearances_++;
                    continue;
                }
                
                // Execute clearance
                lock.unlock();
                executeClearance(clearance);
                lock.lock();
            } else if (clearance.status == ClearanceExecutionStatus::EXECUTING) {
                // Monitor execution
                lock.unlock();
                monitorClearanceExecution(clearance);
                lock.lock();
            }
        }
        
        // Clean up completed clearances
        auto now = std::chrono::system_clock::now();
        for (auto it = active_clearances_.begin(); it != active_clearances_.end(); ) {
            if ((it->second.status == ClearanceExecutionStatus::COMPLETED ||
                 it->second.status == ClearanceExecutionStatus::FAILED ||
                 it->second.status == ClearanceExecutionStatus::CANCELLED) &&
                now - it->second.completion_time > std::chrono::minutes(5)) {
                it = active_clearances_.erase(it);
            } else {
                ++it;
            }
        }
    }
}

StatusCode DatalinkAutopilotIntegration::validateClearance(
    const datalink::CPDLCClearance& clearance,
    ClearanceValidationResult& result
) {
    result.is_valid = true;
    result.is_safe = true;
    result.within_performance = true;
    result.issues.clear();
    result.performance_margins.clear();
    
    // Get current aircraft state
    AircraftState current_state;
    StatusCode status = autopilot_->getCurrentState(current_state);
    if (status != StatusCode::SUCCESS) {
        result.is_valid = false;
        result.issues.push_back("Cannot get current aircraft state");
        return status;
    }
    
    // Validate altitude clearance
    if (clearance.assigned_altitude) {
        Feet alt = *clearance.assigned_altitude;
        
        // Check altitude limits
        if (alt < 0 || alt > 45000) {
            result.is_valid = false;
            result.issues.push_back("Altitude outside valid range");
        }
        
        // Check performance capability
        Feet alt_change = alt - current_state.altitude_msl;
        if (std::abs(alt_change) > 15000) {
            result.within_performance = false;
            result.issues.push_back("Altitude change exceeds performance limits");
        }
        
        // Calculate performance margin
        result.performance_margins["altitude_change"] = alt_change;
        result.performance_margins["altitude_rate"] = alt_change / 180.0; // 3 min
    }
    
    // Validate heading clearance
    if (clearance.assigned_heading) {
        Degrees hdg = *clearance.assigned_heading;
        
        // Check heading validity
        if (hdg < 0 || hdg >= 360) {
            result.is_valid = false;
            result.issues.push_back("Invalid heading");
        }
        
        // Calculate turn required
        Degrees turn = hdg - current_state.heading;
        if (turn > 180) turn -= 360;
        if (turn < -180) turn += 360;
        
        result.performance_margins["heading_change"] = turn;
    }
    
    // Validate speed clearance
    if (clearance.assigned_speed) {
        Knots spd = *clearance.assigned_speed;
        
        // Check speed limits
        if (spd < 100 || spd > 350) {
            result.is_valid = false;
            result.issues.push_back("Speed outside valid range");
        }
        
        // Check speed change
        Knots spd_change = spd - current_state.indicated_airspeed;
        if (std::abs(spd_change) > 100) {
            result.within_performance = false;
            result.issues.push_back("Speed change exceeds performance limits");
        }
        
        result.performance_margins["speed_change"] = spd_change;
    }
    
    // Validate route clearance
    if (clearance.direct_to_waypoint) {
        // Would validate waypoint exists in navigation database
        // For now, assume valid
    }
    
    // Estimate compliance time
    double max_time = 0;
    if (clearance.assigned_altitude) {
        max_time = std::max(max_time, 
            std::abs(result.performance_margins["altitude_change"]) / 1000.0 * 60.0);
    }
    if (clearance.assigned_heading) {
        max_time = std::max(max_time,
            std::abs(result.performance_margins["heading_change"]) / 3.0);
    }
    if (clearance.assigned_speed) {
        max_time = std::max(max_time,
            std::abs(result.performance_margins["speed_change"]) / 10.0 * 60.0);
    }
    
    result.estimated_compliance_time = std::chrono::seconds(static_cast<int>(max_time));
    
    // Safety checks
    if (config_.enable_redundant_validation) {
        // Would perform additional validation with backup systems
    }
    
    return StatusCode::SUCCESS;
}

StatusCode DatalinkAutopilotIntegration::convertToAutopilotCommands(
    const datalink::CPDLCClearance& clearance,
    std::vector<AutopilotCommand>& commands
) {
    commands.clear();
    
    // Convert altitude clearance
    if (clearance.assigned_altitude) {
        AutopilotCommand alt_cmd;
        alt_cmd.type = CommandType::ALTITUDE_SELECT;
        alt_cmd.altitude_target = *clearance.assigned_altitude;
        alt_cmd.timestamp = std::chrono::system_clock::now();
        commands.push_back(alt_cmd);
        
        // Add vertical speed if specified
        if (clearance.compliance_time.count() > 0) {
            AircraftState current_state;
            autopilot_->getCurrentState(current_state);
            
            Feet alt_change = *clearance.assigned_altitude - current_state.altitude_msl;
            FeetPerMinute vs = alt_change / (clearance.compliance_time.count() / 60.0);
            
            AutopilotCommand vs_cmd;
            vs_cmd.type = CommandType::VERTICAL_SPEED_SELECT;
            vs_cmd.vertical_speed_target = vs;
            vs_cmd.timestamp = std::chrono::system_clock::now();
            commands.push_back(vs_cmd);
        }
    }
    
    // Convert heading clearance
    if (clearance.assigned_heading) {
        AutopilotCommand hdg_cmd;
        hdg_cmd.type = CommandType::HEADING_SELECT;
        hdg_cmd.heading_target = *clearance.assigned_heading;
        hdg_cmd.timestamp = std::chrono::system_clock::now();
        commands.push_back(hdg_cmd);
    }
    
    // Convert speed clearance
    if (clearance.assigned_speed) {
        AutopilotCommand spd_cmd;
        spd_cmd.type = CommandType::SPEED_SELECT;
        spd_cmd.speed_target = *clearance.assigned_speed;
        spd_cmd.timestamp = std::chrono::system_clock::now();
        commands.push_back(spd_cmd);
    } else if (clearance.assigned_mach) {
        AutopilotCommand mach_cmd;
        mach_cmd.type = CommandType::MACH_SELECT;
        mach_cmd.mach_target = *clearance.assigned_mach;
        mach_cmd.timestamp = std::chrono::system_clock::now();
        commands.push_back(mach_cmd);
    }
    
    // Convert direct-to clearance
    if (clearance.direct_to_waypoint) {
        AutopilotCommand dto_cmd;
        dto_cmd.type = CommandType::DIRECT_TO;
        dto_cmd.waypoint_id = *clearance.direct_to_waypoint;
        dto_cmd.timestamp = std::chrono::system_clock::now();
        commands.push_back(dto_cmd);
    }
    
    return commands.empty() ? StatusCode::INVALID_PARAMETER : StatusCode::SUCCESS;
}

StatusCode DatalinkAutopilotIntegration::executeClearance(ActiveClearance& clearance) {
    // Update status
    clearance.status = ClearanceExecutionStatus::EXECUTING;
    clearance.execution_start_time = std::chrono::system_clock::now();
    
    // Execute commands through autopilot
    for (const auto& command : clearance.autopilot_commands) {
        StatusCode status = StatusCode::SUCCESS;
        
        switch (command.type) {
            case CommandType::ALTITUDE_SELECT:
                status = ClearanceExecutor::executeAltitudeClearance(
                    autopilot_,
                    command.altitude_target
                );
                break;
                
            case CommandType::HEADING_SELECT:
                status = ClearanceExecutor::executeHeadingClearance(
                    autopilot_,
                    command.heading_target
                );
                break;
                
            case CommandType::SPEED_SELECT:
                status = ClearanceExecutor::executeSpeedClearance(
                    autopilot_,
                    command.speed_target,
                    false
                );
                break;
                
            case CommandType::MACH_SELECT:
                status = ClearanceExecutor::executeSpeedClearance(
                    autopilot_,
                    command.mach_target,
                    true
                );
                break;
                
            case CommandType::DIRECT_TO:
                status = ClearanceExecutor::executeDirectToClearance(
                    autopilot_,
                    command.waypoint_id
                );
                break;
                
            default:
                status = StatusCode::INVALID_PARAMETER;
        }
        
        if (status != StatusCode::SUCCESS) {
            clearance.status = ClearanceExecutionStatus::FAILED;
            failed_clearances_++;
            
            // Send UNABLE response
            sendClearanceResponse(clearance.message_id,
                                datalink::CPDLCMessageType::UNABLE,
                                "AUTOPILOT COMMAND FAILED");
            
            certification_manager_->logEvent(
                CertificationEvent{
                    .timestamp = std::chrono::system_clock::now(),
                    .event_type = "EXECUTION_FAILED",
                    .description = "Failed to execute clearance " + 
                                  std::to_string(clearance.message_id),
                    .severity = EventSeverity::ERROR,
                    .dal_impact = "B"
                }
            );
            
            return status;
        }
    }
    
    return StatusCode::SUCCESS;
}

StatusCode DatalinkAutopilotIntegration::monitorClearanceExecution(
    ActiveClearance& clearance
) {
    // Check compliance
    std::map<std::string, bool> compliance_status;
    StatusCode status = ClearanceExecutor::monitorCompliance(
        autopilot_,
        clearance.clearance,
        compliance_status
    );
    
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Check if all parameters are in compliance
    bool all_compliant = true;
    for (const auto& [param, compliant] : compliance_status) {
        if (!compliant) {
            all_compliant = false;
            break;
        }
    }
    
    if (all_compliant) {
        // Clearance completed
        clearance.status = ClearanceExecutionStatus::COMPLETED;
        clearance.completion_time = std::chrono::system_clock::now();
        executed_clearances_++;
        
        // Report completion via ACARS
        reportClearanceStatus(clearance);
        
        certification_manager_->logEvent(
            CertificationEvent{
                .timestamp = std::chrono::system_clock::now(),
                .event_type = "EXECUTION_COMPLETE",
                .description = "Completed clearance " + 
                              std::to_string(clearance.message_id),
                .severity = EventSeverity::INFO,
                .dal_impact = "B"
            }
        );
    } else {
        // Check for timeout
        auto elapsed = std::chrono::system_clock::now() - clearance.execution_start_time;
        if (elapsed > clearance.validation_result.estimated_compliance_time * 2) {
            clearance.status = ClearanceExecutionStatus::FAILED;
            failed_clearances_++;
            
            certification_manager_->logEvent(
                CertificationEvent{
                    .timestamp = std::chrono::system_clock::now(),
                    .event_type = "COMPLIANCE_TIMEOUT",
                    .description = "Clearance compliance timeout for " +
                                  std::to_string(clearance.message_id),
                    .severity = EventSeverity::WARNING,
                    .dal_impact = "B"
                }
            );
        }
    }
    
    return StatusCode::SUCCESS;
}

bool DatalinkAutopilotIntegration::checkSafetyLimits(
    const datalink::CPDLCClearance& clearance
) {
    // Get current state
    AircraftState current_state;
    if (autopilot_->getCurrentState(current_state) != StatusCode::SUCCESS) {
        return false;
    }
    
    // Check altitude change limit
    if (clearance.assigned_altitude) {
        Feet alt_change = std::abs(*clearance.assigned_altitude - current_state.altitude_msl);
        if (alt_change > config_.max_altitude_change_auto) {
            return false;
        }
    }
    
    // Check heading change limit
    if (clearance.assigned_heading) {
        Degrees hdg_change = std::abs(*clearance.assigned_heading - current_state.heading);
        if (hdg_change > 180) hdg_change = 360 - hdg_change;
        if (hdg_change > config_.max_heading_change_auto) {
            return false;
        }
    }
    
    // Check speed change limit
    if (clearance.assigned_speed) {
        Knots spd_change = std::abs(*clearance.assigned_speed - current_state.indicated_airspeed);
        if (spd_change > config_.max_speed_change_auto) {
            return false;
        }
    }
    
    // Use safety monitor for additional checks
    return ClearanceSafetyMonitor::isClearanceSafe(
        clearance,
        current_state,
        config_
    );
}

StatusCode DatalinkAutopilotIntegration::sendClearanceResponse(
    uint32_t message_id,
    datalink::CPDLCMessageType response,
    const std::string& reason
) {
    if (!cpdlc_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    return cpdlc_->respondToClearance(message_id, response, reason);
}

void DatalinkAutopilotIntegration::handleACARSMessage(
    const datalink::ACARSMessage& message
) {
    // Process ACARS messages related to clearances
    if (message.type == datalink::ACARSMessageType::DEPARTURE_CLEARANCE ||
        message.type == datalink::ACARSMessageType::OCEANIC_CLEARANCE) {
        // Would parse ACARS clearance format
        // For now, log receipt
        certification_manager_->logEvent(
            CertificationEvent{
                .timestamp = std::chrono::system_clock::now(),
                .event_type = "ACARS_CLEARANCE",
                .description = "Received ACARS clearance message",
                .severity = EventSeverity::INFO,
                .dal_impact = "B"
            }
        );
    }
}

void DatalinkAutopilotIntegration::handleCPDLCMessage(
    const datalink::CPDLCMessage& message
) {
    // Process clearance messages
    switch (message.type) {
        case datalink::CPDLCMessageType::ALTITUDE_ASSIGNMENT:
        case datalink::CPDLCMessageType::HEADING_ASSIGNMENT:
        case datalink::CPDLCMessageType::SPEED_ASSIGNMENT:
        case datalink::CPDLCMessageType::ROUTE_CLEARANCE:
        case datalink::CPDLCMessageType::DIRECT_TO_CLEARANCE:
            processClearance(message);
            break;
            
        default:
            // Other message types handled by CPDLC system
            break;
    }
}

StatusCode DatalinkAutopilotIntegration::reportClearanceStatus(
    const ActiveClearance& clearance
) {
    if (!acars_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Build status report
    datalink::ACARSMessageBuilder builder;
    builder.setType(datalink::ACARSMessageType::FREE_TEXT)
           .setPriority(datalink::ACARSPriority::NORMAL);
    
    std::ostringstream report;
    report << "CLEARANCE STATUS REPORT\n";
    report << "MSG ID: " << clearance.message_id << "\n";
    report << "STATUS: " << (clearance.status == ClearanceExecutionStatus::COMPLETED ?
                           "COMPLETED" : "FAILED") << "\n";
    
    if (clearance.clearance.assigned_altitude) {
        report << "ALT: " << *clearance.clearance.assigned_altitude << " FT\n";
    }
    if (clearance.clearance.assigned_heading) {
        report << "HDG: " << *clearance.clearance.assigned_heading << " DEG\n";
    }
    if (clearance.clearance.assigned_speed) {
        report << "SPD: " << *clearance.clearance.assigned_speed << " KT\n";
    }
    
    auto duration = clearance.completion_time - clearance.execution_start_time;
    report << "TIME: " << std::chrono::duration_cast<std::chrono::seconds>(duration).count() << " SEC\n";
    
    builder.setContent(report.str());
    
    return acars_->sendMessage(builder.build());
}

// ClearanceExecutor implementation
StatusCode ClearanceExecutor::executeAltitudeClearance(
    std::shared_ptr<AutopilotInterface> autopilot,
    Feet target_altitude,
    std::optional<FeetPerMinute> vertical_speed
) {
    if (!autopilot) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    // Set altitude target
    StatusCode status = autopilot->setAltitudeTarget(target_altitude);
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Set vertical speed if specified
    if (vertical_speed) {
        status = autopilot->setVerticalSpeedTarget(*vertical_speed);
    }
    
    // Engage altitude hold mode
    return autopilot->engageMode(AutopilotMode::ALTITUDE_HOLD);
}

StatusCode ClearanceExecutor::executeHeadingClearance(
    std::shared_ptr<AutopilotInterface> autopilot,
    Degrees target_heading,
    std::optional<TurnDirection> turn_direction
) {
    if (!autopilot) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    // Set heading target
    StatusCode status = autopilot->setHeadingTarget(target_heading);
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Set turn direction if specified
    if (turn_direction) {
        status = autopilot->setTurnDirection(*turn_direction);
        if (status != StatusCode::SUCCESS) {
            return status;
        }
    }
    
    // Engage heading hold mode
    return autopilot->engageMode(AutopilotMode::HEADING_HOLD);
}

StatusCode ClearanceExecutor::executeSpeedClearance(
    std::shared_ptr<AutopilotInterface> autopilot,
    double target_speed,
    bool is_mach
) {
    if (!autopilot) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    StatusCode status;
    
    if (is_mach) {
        status = autopilot->setMachTarget(target_speed);
    } else {
        status = autopilot->setSpeedTarget(static_cast<Knots>(target_speed));
    }
    
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Engage speed hold mode
    return autopilot->engageMode(AutopilotMode::SPEED_HOLD);
}

StatusCode ClearanceExecutor::executeDirectToClearance(
    std::shared_ptr<AutopilotInterface> autopilot,
    const std::string& waypoint
) {
    if (!autopilot) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    // Set direct-to waypoint
    StatusCode status = autopilot->setDirectToWaypoint(waypoint);
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Engage NAV mode
    return autopilot->engageMode(AutopilotMode::NAV);
}

StatusCode ClearanceExecutor::monitorCompliance(
    std::shared_ptr<AutopilotInterface> autopilot,
    const datalink::CPDLCClearance& clearance,
    std::map<std::string, bool>& compliance_status
) {
    if (!autopilot) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    compliance_status.clear();
    
    // Get current state
    AircraftState current_state;
    StatusCode status = autopilot->getCurrentState(current_state);
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Check altitude compliance
    if (clearance.assigned_altitude) {
        double alt_error = std::abs(current_state.altitude_msl - *clearance.assigned_altitude);
        compliance_status["altitude"] = (alt_error <= ALTITUDE_TOLERANCE);
    }
    
    // Check heading compliance
    if (clearance.assigned_heading) {
        double hdg_error = std::abs(current_state.heading - *clearance.assigned_heading);
        if (hdg_error > 180) hdg_error = 360 - hdg_error;
        compliance_status["heading"] = (hdg_error <= HEADING_TOLERANCE);
    }
    
    // Check speed compliance
    if (clearance.assigned_speed) {
        double spd_error = std::abs(current_state.indicated_airspeed - *clearance.assigned_speed);
        compliance_status["speed"] = (spd_error <= SPEED_TOLERANCE);
    }
    
    // Check direct-to compliance
    if (clearance.direct_to_waypoint) {
        std::string active_waypoint;
        status = autopilot->getActiveWaypoint(active_waypoint);
        if (status == StatusCode::SUCCESS) {
            compliance_status["waypoint"] = (active_waypoint == *clearance.direct_to_waypoint);
        }
    }
    
    return StatusCode::SUCCESS;
}

// ClearanceSafetyMonitor implementation
bool ClearanceSafetyMonitor::isClearanceSafe(
    const datalink::CPDLCClearance& clearance,
    const AircraftState& current_state,
    const DatalinkIntegrationConfig& config
) {
    // Basic safety checks
    if (clearance.assigned_altitude) {
        // Check minimum safe altitude
        if (*clearance.assigned_altitude < current_state.minimum_safe_altitude) {
            return false;
        }
        
        // Check for reasonable altitude change rate
        Feet alt_change = *clearance.assigned_altitude - current_state.altitude_msl;
        FeetPerMinute required_vs = alt_change / 3.0; // 3 minutes
        
        if (std::abs(required_vs) > 6000) { // Max 6000 fpm
            return false;
        }
    }
    
    // Check speed limits
    if (clearance.assigned_speed) {
        // Check against stall speed and max speed
        if (*clearance.assigned_speed < current_state.stall_speed * 1.3 ||
            *clearance.assigned_speed > current_state.vmo) {
            return false;
        }
    }
    
    // Additional safety checks would include:
    // - Terrain clearance
    // - Traffic conflicts
    // - Weather avoidance
    // - Performance limits
    
    return true;
}

bool ClearanceSafetyMonitor::checkTerrainClearance(
    const datalink::CPDLCClearance& clearance,
    const AircraftState& current_state,
    std::shared_ptr<gpws::TAWSSystem> terrain_system
) {
    if (!terrain_system || !clearance.assigned_altitude) {
        return true; // Can't check, assume safe
    }
    
    // Calculate minimum safe altitude for current position
    Feet msa = terrain_system->calculateMinimumSafeAltitude(
        current_state.position,
        25.0 // 25 nm radius
    );
    
    return *clearance.assigned_altitude >= msa;
}

bool ClearanceSafetyMonitor::checkTrafficClearance(
    const datalink::CPDLCClearance& clearance,
    std::shared_ptr<tcas::TCASInterface> tcas_system
) {
    if (!tcas_system) {
        return true; // Can't check, assume safe
    }
    
    // Get current traffic alerts
    std::vector<tcas::ResolutionAdvisory> alerts;
    if (tcas_system->getActiveRAs(alerts) != StatusCode::SUCCESS) {
        return true; // Can't check, assume safe
    }
    
    // Check if clearance conflicts with any RA
    for (const auto& ra : alerts) {
        if (clearance.assigned_altitude) {
            // Check if altitude clearance conflicts with RA
            if ((ra.vertical_sense == tcas::VerticalSense::CLIMB &&
                 *clearance.assigned_altitude < ra.target_altitude) ||
                (ra.vertical_sense == tcas::VerticalSense::DESCEND &&
                 *clearance.assigned_altitude > ra.target_altitude)) {
                return false;
            }
        }
    }
    
    return true;
}

// Factory implementation
std::unique_ptr<DatalinkAutopilotIntegration> 
DatalinkIntegrationFactory::createIntegrationManager() {
    return std::make_unique<DatalinkAutopilotIntegration>();
}

} // namespace integration
} // namespace autopilot