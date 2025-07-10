/**
 * @file tcas_interface.cpp
 * @brief Traffic Collision Avoidance System (TCAS) Interface Implementation
 * 
 * Implementation of TCAS interface for traffic collision avoidance integration
 * with autopilot systems, following DO-178C DAL B compliance requirements.
 * 
 * @author Autopilot System
 * @version 1.0
 * @date 2024
 */

#include "tcas_interface.h"
#include "tcas_transponder_sensor.h"
#include "tcas_threat_assessment.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <cstring>
#include <limits>

namespace ap {

TCASInterface::TCASInterface(std::shared_ptr<SensorInterface> sensor_interface,
                           std::shared_ptr<AvionicsBusManager> bus_manager,
                           std::shared_ptr<FlightControlComputer> fcc)
    : sensor_interface_(sensor_interface),
      bus_manager_(bus_manager),
      fcc_(fcc),
      status_(TCASStatus::STANDBY),
      transponder_mode_(0),
      monitoring_active_(false),
      shutdown_requested_(false) {
    
    // Initialize health metrics
    health_metrics_["system_status"] = static_cast<double>(TCASStatus::STANDBY);
    health_metrics_["transponder_mode"] = 0.0;
    health_metrics_["active_targets"] = 0.0;
    health_metrics_["resolution_advisories"] = 0.0;
    health_metrics_["processing_time_ms"] = 0.0;
    health_metrics_["fault_count"] = 0.0;
    health_metrics_["last_update_age_ms"] = 0.0;
    health_metrics_["processing_errors"] = 0.0;
    health_metrics_["processing_time_violations"] = 0.0;
}

TCASInterface::~TCASInterface() {
    if (monitoring_active_.load()) {
        stop();
    }
}

StatusCode TCASInterface::initialize() {
    try {
        // Verify system components are available
        if (!sensor_interface_ || !bus_manager_ || !fcc_) {
            status_ = TCASStatus::FAILED;
            return StatusCode::ERROR;
        }
        
        // Initialize sensor interface
        auto init_result = sensor_interface_->initialize();
        if (init_result != StatusCode::SUCCESS) {
            status_ = TCASStatus::FAILED;
            return init_result;
        }
        
        // Initialize avionics bus manager
        init_result = bus_manager_->initialize();
        if (init_result != StatusCode::SUCCESS) {
            status_ = TCASStatus::FAILED;
            return init_result;
        }
        
        // Set up ARINC 429 handlers for TCAS data
        auto tcas_handler = [this](ARINC429Label label, uint32_t data, ARINC429SSM ssm) {
            return this->handleTCASData(label, data, ssm);
        };
        
        // Register TCAS-specific ARINC 429 labels
        bus_manager_->registerARINC429Handler(ARINC429Label(0270), tcas_handler); // TCAS status
        bus_manager_->registerARINC429Handler(ARINC429Label(0271), tcas_handler); // Traffic data
        bus_manager_->registerARINC429Handler(ARINC429Label(0272), tcas_handler); // RA commands
        
        // Initialize threat assessment engine
        threat_assessment_ = std::make_shared<TCASThreadAssessment>(sensor_interface_);
        auto assessment_init = threat_assessment_->initialize();
        if (assessment_init != StatusCode::SUCCESS) {
            status_ = TCASStatus::FAILED;
            return assessment_init;
        }
        
        // Initialize transponder sensor
        transponder_sensor_ = std::make_shared<TCASTransponderSensor>(bus_manager_, 0x123456);
        auto sensor_init = transponder_sensor_->initialize();
        if (sensor_init != StatusCode::SUCCESS) {
            status_ = TCASStatus::FAILED;
            return sensor_init;
        }
        
        // Perform built-in test
        auto test_result = performBuiltInTest();
        if (test_result != StatusCode::SUCCESS) {
            status_ = TCASStatus::FAILED;
            return test_result;
        }
        
        // Initialize health metrics
        updateHealthMetrics();
        
        status_ = TCASStatus::ACTIVE;
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        status_ = TCASStatus::FAILED;
        return StatusCode::ERROR;
    }
}

StatusCode TCASInterface::start() {
    if (status_ != TCASStatus::ACTIVE) {
        return StatusCode::ERROR;
    }
    
    try {
        // Start monitoring
        monitoring_active_ = true;
        shutdown_requested_ = false;
        
        // Start processing thread
        processing_thread_ = std::thread(&TCASInterface::processingThreadFunction, this);
        
        // Set transponder to active mode
        setTransponderMode(2); // Mode 2 = Altitude reporting
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        monitoring_active_ = false;
        return StatusCode::ERROR;
    }
}

StatusCode TCASInterface::stop() {
    try {
        // Signal shutdown
        shutdown_requested_ = true;
        monitoring_active_ = false;
        
        // Wait for processing thread to finish
        if (processing_thread_.joinable()) {
            processing_thread_.join();
        }
        
        // Set transponder to standby
        setTransponderMode(0); // Mode 0 = Standby
        
        status_ = TCASStatus::STANDBY;
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR;
    }
}

TCASStatus TCASInterface::getStatus() const {
    return status_.load();
}

std::vector<TrafficTarget> TCASInterface::getTrafficTargets() const {
    std::lock_guard<std::mutex> lock(traffic_mutex_);
    
    std::vector<TrafficTarget> targets;
    targets.reserve(traffic_targets_.size());
    
    for (const auto& pair : traffic_targets_) {
        targets.push_back(pair.second);
    }
    
    return targets;
}

ResolutionAdvisory TCASInterface::getCurrentResolutionAdvisory() const {
    std::lock_guard<std::mutex> lock(traffic_mutex_);
    return current_ra_;
}

StatusCode TCASInterface::processTrafficData() {
    auto start_time = std::chrono::steady_clock::now();
    
    try {
        // Read transponder data
        auto transponder_result = transponder_sensor_->read();
        if (transponder_result != StatusCode::SUCCESS) {
            return transponder_result;
        }
        
        // Get recent Mode S replies
        auto replies = transponder_sensor_->getRecentReplies();
        
        // Process each reply
        for (const auto& reply : replies) {
            processTransponderReply(reply);
        }
        
        // Remove stale targets
        removeStaleTargets();
        
        // Assess traffic threats
        assessTrafficThreats();
        
        // Update health metrics
        updateHealthMetrics();
        
        // Check processing time constraint
        auto end_time = std::chrono::steady_clock::now();
        auto processing_time = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time);
        
        if (processing_time > MAX_PROCESSING_TIME) {
            // Log timing violation
            std::lock_guard<std::mutex> lock(metrics_mutex_);
            health_metrics_["processing_time_violations"]++;
            return StatusCode::WARNING;
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR;
    }
}

void TCASInterface::setTrafficAdvisoryCallback(
    std::function<void(const TrafficTarget&)> callback) {
    ta_callback_ = callback;
}

void TCASInterface::setResolutionAdvisoryCallback(
    std::function<void(const ResolutionAdvisory&)> callback) {
    ra_callback_ = callback;
}

StatusCode TCASInterface::performBuiltInTest() {
    try {
        // Test transponder sensor
        auto sensor_test = transponder_sensor_->performBuiltInTest();
        if (sensor_test != StatusCode::SUCCESS) {
            return sensor_test;
        }
        
        // Test threat assessment
        auto assessment_test = threat_assessment_->performSelfTest();
        if (assessment_test != StatusCode::SUCCESS) {
            return assessment_test;
        }
        
        // Test ARINC 429 interface
        auto bus_test = bus_manager_->performBuiltInTest();
        if (bus_test != StatusCode::SUCCESS) {
            return bus_test;
        }
        
        // Test sensor interface
        auto sensor_interface_test = sensor_interface_->performBuiltInTest();
        if (sensor_interface_test != StatusCode::SUCCESS) {
            return sensor_interface_test;
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR;
    }
}

std::map<std::string, double> TCASInterface::getHealthMetrics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return health_metrics_;
}

StatusCode TCASInterface::setTransponderMode(uint8_t mode) {
    if (mode > 3) {
        return StatusCode::ERROR;
    }
    
    transponder_mode_ = mode;
    
    // Send mode command to transponder
    return transponder_sensor_->setTransponderMode(static_cast<TransponderMode>(mode));
}

uint8_t TCASInterface::getTransponderMode() const {
    return transponder_mode_.load();
}

StatusCode TCASInterface::processModeS(const std::vector<uint8_t>& transponder_data) {
    try {
        // Process Mode S data through transponder sensor
        auto reply = transponder_sensor_->processModeS_Reply(transponder_data);
        
        if (reply.parity_valid) {
            return processTransponderReply(reply);
        }
        
        return StatusCode::WARNING;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR;
    }
}

StatusCode TCASInterface::assessTrafficThreats() {
    try {
        std::lock_guard<std::mutex> lock(traffic_mutex_);
        
        // Get current alert parameters
        auto alert_params = threat_assessment_->getAlertParameters();
        
        // Get own aircraft state from sensor interface
        auto sensor_data = sensor_interface_->getSensorData();
        alert_params.own_altitude_ft = sensor_data.state.altitude;
        alert_params.own_vertical_rate_fpm = sensor_data.state.vertical_rate;
        
        // Update sensitivity based on altitude
        alert_params.sensitivity_level = threat_assessment_->updateSensitivityLevel(
            sensor_data.state.altitude);
        
        // Assess each traffic target
        for (auto& pair : traffic_targets_) {
            auto& target = pair.second;
            
            // Perform threat assessment
            auto assessment = threat_assessment_->assessTrafficThreat(target, alert_params);
            
            // Update target advisory type
            target.advisory_type = assessment.advisory_type;
            
            // Handle traffic advisory
            if (assessment.threat_level >= ThreatLevel::TRAFFIC_ADVISORY) {
                if (ta_callback_) {
                    ta_callback_(target);
                }
            }
            
            // Handle resolution advisory
            if (assessment.requires_resolution_advisory) {
                auto ra_generator = threat_assessment_->getResolutionAdvisoryGenerator();
                auto new_ra = ra_generator->generateResolutionAdvisory(
                    target, assessment, alert_params);
                
                if (new_ra.command != ResolutionAdvisoryCommand::NONE) {
                    current_ra_ = new_ra;
                    sendResolutionAdvisoryToFCC(new_ra);
                    
                    if (ra_callback_) {
                        ra_callback_(new_ra);
                    }
                }
            }
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR;
    }
}

ResolutionAdvisory TCASInterface::generateResolutionAdvisory(
    const TrafficTarget& threat_target) {
    try {
        auto alert_params = threat_assessment_->getAlertParameters();
        auto assessment = threat_assessment_->assessTrafficThreat(threat_target, alert_params);
        
        auto ra_generator = threat_assessment_->getResolutionAdvisoryGenerator();
        return ra_generator->generateResolutionAdvisory(
            threat_target, assessment, alert_params);
        
    } catch (const std::exception& e) {
        return ResolutionAdvisory();
    }
}

StatusCode TCASInterface::sendResolutionAdvisoryToFCC(const ResolutionAdvisory& ra) {
    try {
        // Get current sensor data to determine current altitude
        auto sensor_data = sensor_interface_->getSensorData();
        
        // Convert RA to FCC target format
        double target_vertical_speed_fpm = ra.target_vertical_rate_fpm;
        
        // Calculate target altitude based on current state and RA command
        Feet current_altitude = sensor_data.state.altitude;
        Feet target_altitude = current_altitude;
        
        // Apply resolution advisory command
        switch (ra.command) {
            case ResolutionAdvisoryCommand::CLIMB:
                target_vertical_speed_fpm = std::max(1500.0, ra.target_vertical_rate_fpm);
                target_altitude = current_altitude + 500.0; // Climb 500 ft
                break;
            case ResolutionAdvisoryCommand::DESCEND:
                target_vertical_speed_fpm = std::min(-1500.0, ra.target_vertical_rate_fpm);
                target_altitude = current_altitude - 500.0; // Descend 500 ft
                break;
            case ResolutionAdvisoryCommand::MAINTAIN_VERTICAL_SPEED:
                target_vertical_speed_fpm = 0.0;
                target_altitude = current_altitude;
                break;
            case ResolutionAdvisoryCommand::LEVEL_OFF:
                target_vertical_speed_fpm = 0.0;
                target_altitude = current_altitude;
                break;
            default:
                return StatusCode::ERROR_INVALID_PARAMETER;
        }
        
        // Send targets to FCC using existing interface
        fcc_->setTargets(target_altitude, sensor_data.state.heading, target_vertical_speed_fpm);
        
        // Send ARINC 629 message for external systems coordination
        AutopilotCommands ap_commands;
        ap_commands.selected_altitude = target_altitude;
        ap_commands.selected_heading = sensor_data.state.heading;
        ap_commands.autopilot_mode = static_cast<uint32_t>(AutopilotMode::ALTITUDE_HOLD);
        ap_commands.autopilot_engaged = true;
        ap_commands.timestamp = std::chrono::steady_clock::now();
        
        // Convert to ARINC 629 message
        std::vector<uint8_t> message_data(sizeof(AutopilotCommands));
        std::memcpy(message_data.data(), &ap_commands, sizeof(AutopilotCommands));
        
        return bus_manager_->transmitMessageData(ARINC629MessageID::AUTOPILOT_TARGETS, message_data);
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASInterface::updateTrafficTarget(const TrafficTarget& target) {
    try {
        std::lock_guard<std::mutex> lock(traffic_mutex_);
        
        // Validate target data
        if (!validateTrafficData(target)) {
            return StatusCode::ERROR;
        }
        
        // Update or create target
        traffic_targets_[target.transponder_code] = target;
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR;
    }
}

StatusCode TCASInterface::removeStaleTargets() {
    try {
        std::lock_guard<std::mutex> lock(traffic_mutex_);
        
        auto now = std::chrono::steady_clock::now();
        
        for (auto it = traffic_targets_.begin(); it != traffic_targets_.end();) {
            auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - it->second.last_update);
            
            if (age > TARGET_TIMEOUT) {
                it = traffic_targets_.erase(it);
            } else {
                ++it;
            }
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR;
    }
}

bool TCASInterface::validateTrafficData(const TrafficTarget& target) const {
    try {
        // Check transponder code validity
        if (target.transponder_code == 0 || target.transponder_code > 0xFFFFFF) {
            return false;
        }
        
        // Check range validity
        if (target.range_nm < 0.0 || target.range_nm > MAX_THREAT_RANGE_NM) {
            return false;
        }
        
        // Check altitude validity
        if (std::abs(target.relative_altitude_ft) > 50000.0) {
            return false;
        }
        
        // Check bearing validity
        if (target.relative_bearing_deg < 0.0 || target.relative_bearing_deg >= 360.0) {
            return false;
        }
        
        // Check closure rate validity
        if (std::abs(target.closure_rate_kts) > 1000.0) {
            return false;
        }
        
        // Check vertical rate validity
        if (std::abs(target.vertical_rate_fpm) > 10000.0) {
            return false;
        }
        
        return true;
        
    } catch (const std::exception& e) {
        return false;
    }
}

void TCASInterface::processingThreadFunction() {
    while (!shutdown_requested_.load()) {
        try {
            auto start_time = std::chrono::steady_clock::now();
            
            // Process traffic data
            processTrafficData();
            
            // Calculate sleep time to maintain 40Hz processing rate
            auto end_time = std::chrono::steady_clock::now();
            auto processing_time = std::chrono::duration_cast<std::chrono::milliseconds>(
                end_time - start_time);
            
            auto sleep_time = PROCESSING_INTERVAL - processing_time;
            if (sleep_time > std::chrono::milliseconds(0)) {
                std::this_thread::sleep_for(sleep_time);
            }
            
        } catch (const std::exception& e) {
            // Log error and continue
            std::lock_guard<std::mutex> lock(metrics_mutex_);
            health_metrics_["processing_errors"]++;
            std::this_thread::sleep_for(PROCESSING_INTERVAL);
        }
    }
}

void TCASInterface::updateHealthMetrics() {
    try {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        
        // Update system status
        health_metrics_["system_status"] = static_cast<double>(status_.load());
        health_metrics_["transponder_mode"] = static_cast<double>(transponder_mode_.load());
        
        // Update target count
        {
            std::lock_guard<std::mutex> traffic_lock(traffic_mutex_);
            health_metrics_["active_targets"] = static_cast<double>(traffic_targets_.size());
        }
        
        // Update resolution advisory status
        health_metrics_["resolution_advisory_active"] = current_ra_.is_active ? 1.0 : 0.0;
        
        // Update transponder metrics
        auto transponder_metrics = transponder_sensor_->getHealthMetrics();
        for (const auto& pair : transponder_metrics) {
            health_metrics_["transponder_" + pair.first] = pair.second;
        }
        
        // Update timestamp
        health_metrics_["last_update_time"] = static_cast<double>(
            std::chrono::steady_clock::now().time_since_epoch().count());
        
    } catch (const std::exception& e) {
        // Error updating metrics
    }
}

StatusCode TCASInterface::processTransponderReply(const ModeS_Reply& reply) {
    try {
        // Convert Mode S reply to traffic target
        TrafficTarget target;
        target.transponder_code = reply.transponder_address;
        target.range_nm = reply.range_nm;
        target.relative_bearing_deg = reply.bearing_deg;
        target.relative_altitude_ft = reply.altitude_ft;
        target.last_update = reply.timestamp;
        target.is_valid = reply.parity_valid;
        
        // Calculate closure rate (simplified)
        auto it = traffic_targets_.find(target.transponder_code);
        if (it != traffic_targets_.end()) {
            auto time_diff = std::chrono::duration_cast<std::chrono::milliseconds>(
                target.last_update - it->second.last_update).count();
            
            if (time_diff > 0) {
                auto range_diff = target.range_nm - it->second.range_nm;
                target.closure_rate_kts = -(range_diff / (time_diff / 1000.0)) * 3600.0;
            }
        }
        
        // Update traffic target
        return updateTrafficTarget(target);
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR;
    }
}

StatusCode TCASInterface::handleTCASData(ARINC429Label label, uint32_t data, ARINC429SSM ssm) {
    try {
        switch (label.getValue()) {
            case 0270: // TCAS status
                return handleTCASStatus(data, ssm);
            case 0271: // Traffic data
                return handleTrafficData(data, ssm);
            case 0272: // Resolution advisory
                return handleResolutionAdvisoryData(data, ssm);
            default:
                return StatusCode::WARNING;
        }
    } catch (const std::exception& e) {
        return StatusCode::ERROR;
    }
}

double TCASInterface::calculateTimeToClosestApproach(const TrafficTarget& target) const {
    try {
        if (target.closure_rate_kts <= 0.0) {
            return std::numeric_limits<double>::max();
        }
        
        // Simple CPA calculation (assumes constant velocities)
        return (target.range_nm / target.closure_rate_kts) * 3600.0;
        
    } catch (const std::exception& e) {
        return std::numeric_limits<double>::max();
    }
}

uint8_t TCASInterface::calculateThreatLevel(const TrafficTarget& target) const {
    try {
        auto time_to_cpa = calculateTimeToClosestApproach(target);
        
        // Simplified threat level calculation
        if (time_to_cpa < RA_THRESHOLD_SEC && target.range_nm < MIN_THREAT_RANGE_NM) {
            return 2; // Resolution advisory
        } else if (time_to_cpa < TA_THRESHOLD_SEC && target.range_nm < MAX_THREAT_RANGE_NM) {
            return 1; // Traffic advisory
        }
        
        return 0; // No threat
        
    } catch (const std::exception& e) {
        return 0;
    }
}

StatusCode TCASInterface::handleTCASStatus(uint32_t data, ARINC429SSM ssm) {
    try {
        // Extract status information from ARINC 429 data
        uint8_t status_code = (data >> 8) & 0xFF;
        uint8_t mode = data & 0xFF;
        
        // Update system status based on received data
        if (ssm == ARINC429SSM::NORMAL_OPERATION) {
            status_ = static_cast<TCASStatus>(status_code);
            transponder_mode_ = mode;
            return StatusCode::SUCCESS;
        } else {
            return StatusCode::WARNING;
        }
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASInterface::handleTrafficData(uint32_t data, ARINC429SSM ssm) {
    try {
        // Extract traffic data from ARINC 429 message
        if (ssm == ARINC429SSM::NORMAL_OPERATION) {
            // Decode traffic data fields
            uint16_t transponder_code = (data >> 16) & 0xFFFF;
            uint16_t range_data = data & 0xFFFF;
            
            // Convert to traffic target format
            TrafficTarget target;
            target.transponder_code = transponder_code;
            target.range_nm = range_data / 100.0; // Convert to nautical miles
            target.last_update = std::chrono::steady_clock::now();
            target.is_valid = true;
            
            return updateTrafficTarget(target);
        } else {
            return StatusCode::WARNING;
        }
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASInterface::handleResolutionAdvisoryData(uint32_t data, ARINC429SSM ssm) {
    try {
        // Extract resolution advisory data from ARINC 429 message
        if (ssm == ARINC429SSM::NORMAL_OPERATION) {
            uint8_t ra_command = (data >> 24) & 0xFF;
            int16_t vertical_rate = (data >> 8) & 0xFFFF;
            
            // Update current resolution advisory
            current_ra_.command = static_cast<ResolutionAdvisoryCommand>(ra_command);
            current_ra_.target_vertical_rate_fpm = vertical_rate;
            current_ra_.is_active = (ra_command != 0);
            current_ra_.issue_time = std::chrono::steady_clock::now();
            
            return StatusCode::SUCCESS;
        } else {
            return StatusCode::WARNING;
        }
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

} // namespace ap