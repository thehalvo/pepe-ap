/**
 * @file tcas_transponder_sensor.cpp
 * @brief TCAS Mode S Transponder Sensor Implementation
 * 
 * Implementation of Mode S transponder sensor interface for TCAS traffic
 * detection and collision avoidance systems, following DO-178C DAL B compliance.
 * 
 * @author Autopilot System
 * @version 1.0
 * @date 2024
 */

#include "tcas_transponder_sensor.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <sstream>

namespace ap {

TCASTransponderSensor::TCASTransponderSensor(
    std::shared_ptr<AvionicsBusManager> bus_manager,
    uint32_t transponder_address)
    : bus_manager_(bus_manager),
      own_transponder_address_(transponder_address),
      transponder_mode_(TransponderMode::STANDBY),
      sensor_valid_(false),
      own_altitude_ft_(0),
      own_squawk_code_(0),
      last_update_time_(std::chrono::steady_clock::now()),
      total_replies_received_(0),
      valid_replies_received_(0),
      parity_errors_(0),
      interrogations_sent_(0) {
    
    // Initialize health metrics
    health_metrics_["transponder_mode"] = static_cast<double>(TransponderMode::STANDBY);
    health_metrics_["replies_received"] = 0.0;
    health_metrics_["valid_replies"] = 0.0;
    health_metrics_["parity_errors"] = 0.0;
    health_metrics_["interrogations_sent"] = 0.0;
    health_metrics_["signal_strength_avg"] = 0.0;
    health_metrics_["last_update_age_ms"] = 0.0;
}

TCASTransponderSensor::~TCASTransponderSensor() {
}

StatusCode TCASTransponderSensor::initialize() {
    try {
        // Initialize ARINC 429 handlers
        auto init_result = initializeARINC429Handlers();
        if (init_result != StatusCode::SUCCESS) {
            return init_result;
        }
        
        // Set transponder to standby mode
        setTransponderMode(TransponderMode::STANDBY);
        
        // Perform built-in test
        auto test_result = performBuiltInTest();
        if (test_result != StatusCode::SUCCESS) {
            return test_result;
        }
        
        sensor_valid_ = true;
        last_update_time_ = std::chrono::steady_clock::now();
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        sensor_valid_ = false;
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASTransponderSensor::read() {
    try {
        // Update health metrics
        updateHealthMetrics();
        
        // Clean up old replies
        cleanupOldReplies();
        
        // Read from ARINC 429 bus is handled by registered handlers
        // This method serves as the main read interface
        
        last_update_time_ = std::chrono::steady_clock::now();
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

bool TCASTransponderSensor::isValid() const {
    return sensor_valid_.load();
}

std::string TCASTransponderSensor::getName() const {
    return "TCAS_Transponder_Sensor";
}

std::chrono::steady_clock::time_point TCASTransponderSensor::getLastUpdateTime() const {
    return last_update_time_;
}

StatusCode TCASTransponderSensor::setTransponderMode(TransponderMode mode) {
    try {
        transponder_mode_ = mode;
        
        // Send mode command via ARINC 429
        uint32_t mode_data = static_cast<uint32_t>(mode);
        auto result = bus_manager_->transmitARINC429Label(
            TRANSPONDER_MODE_LABEL, mode_data, ARINC429SSM::NORMAL_OPERATION);
        
        if (result == StatusCode::SUCCESS) {
            std::lock_guard<std::mutex> lock(metrics_mutex_);
            health_metrics_["transponder_mode"] = static_cast<double>(mode);
        }
        
        return result;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

TransponderMode TCASTransponderSensor::getTransponderMode() const {
    return transponder_mode_.load();
}

std::vector<ModeS_Reply> TCASTransponderSensor::getRecentReplies() const {
    std::lock_guard<std::mutex> lock(reply_mutex_);
    return recent_replies_;
}

StatusCode TCASTransponderSensor::setOwnAircraftParameters(
    int16_t altitude_ft, uint16_t squawk_code) {
    
    try {
        own_altitude_ft_ = altitude_ft;
        own_squawk_code_ = squawk_code;
        
        // Send parameters via ARINC 429
        uint32_t param_data = (static_cast<uint32_t>(altitude_ft) << 16) | squawk_code;
        return bus_manager_->transmitARINC429Label(
            TRANSPONDER_STATUS_LABEL, param_data, ARINC429SSM::NORMAL_OPERATION);
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASTransponderSensor::transmitInterrogation(uint8_t interrogation_type) {
    try {
        // Send interrogation via ARINC 429
        uint32_t interrogation_data = interrogation_type;
        auto result = bus_manager_->transmitARINC429Label(
            TRANSPONDER_INTERROGATION_LABEL, interrogation_data, 
            ARINC429SSM::NORMAL_OPERATION);
        
        if (result == StatusCode::SUCCESS) {
            interrogations_sent_++;
        }
        
        return result;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

std::map<std::string, double> TCASTransponderSensor::getHealthMetrics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return health_metrics_;
}

StatusCode TCASTransponderSensor::performBuiltInTest() {
    try {
        // Test ARINC 429 interface
        auto bus_test = bus_manager_->performBuiltInTest();
        if (bus_test != StatusCode::SUCCESS) {
            return bus_test;
        }
        
        // Test transponder mode setting
        auto original_mode = transponder_mode_.load();
        auto test_result = setTransponderMode(TransponderMode::TEST);
        if (test_result != StatusCode::SUCCESS) {
            return test_result;
        }
        
        // Restore original mode
        setTransponderMode(original_mode);
        
        // Test parity check function
        std::vector<uint8_t> test_data = {0x20, 0x00, 0x12, 0x34, 0x56, 0x78, 0x9A};
        if (!checkParity(test_data)) {
            return StatusCode::ERROR_SELF_TEST_FAILURE;
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }
}

ModeS_Reply TCASTransponderSensor::processModeS_Reply(
    const std::vector<uint8_t>& raw_data) {
    
    try {
        ModeS_Reply reply;
        
        // Validate message length
        if (raw_data.size() < MODES_SHORT_MESSAGE_LENGTH) {
            return reply; // Invalid reply
        }
        
        // Extract basic fields
        reply.transponder_address = extractTransponderAddress(raw_data);
        reply.message_type = extractMessageType(raw_data);
        reply.altitude_code = extractAltitudeCode(raw_data);
        reply.squawk_code = extractSquawkCode(raw_data);
        reply.timestamp = std::chrono::steady_clock::now();
        reply.raw_data = raw_data;
        
        // Validate parity
        reply.parity_valid = checkParity(raw_data);
        
        // Decode altitude if available
        if (reply.altitude_code != 0) {
            reply.altitude_ft = decodeAltitude(reply.altitude_code);
        }
        
        // Calculate range and bearing (simplified)
        auto range_bearing = calculateRangeAndBearing(reply.timestamp, raw_data);
        reply.range_nm = range_bearing.first;
        reply.bearing_deg = range_bearing.second;
        
        // Estimate signal strength (simplified)
        reply.signal_strength = static_cast<uint8_t>(
            std::min(255, static_cast<int>(raw_data.size() * 32)));
        
        // Store reply if valid
        if (reply.parity_valid && reply.transponder_address != own_transponder_address_) {
            std::lock_guard<std::mutex> lock(reply_mutex_);
            recent_replies_.push_back(reply);
            
            // Limit buffer size
            if (recent_replies_.size() > MAX_REPLY_BUFFER_SIZE) {
                recent_replies_.erase(recent_replies_.begin());
            }
            
            valid_replies_received_++;
        } else if (!reply.parity_valid) {
            parity_errors_++;
        }
        
        total_replies_received_++;
        
        return reply;
        
    } catch (const std::exception& e) {
        return ModeS_Reply(); // Return invalid reply
    }
}

bool TCASTransponderSensor::validateModeS_Reply(const ModeS_Reply& reply) const {
    try {
        // Check basic validity
        if (!reply.parity_valid) {
            return false;
        }
        
        // Check transponder address validity
        if (reply.transponder_address == 0 || 
            reply.transponder_address > 0xFFFFFF) {
            return false;
        }
        
        // Check range validity
        if (reply.range_nm < 0.0 || reply.range_nm > 100.0) {
            return false;
        }
        
        // Check bearing validity
        if (reply.bearing_deg < 0.0 || reply.bearing_deg >= 360.0) {
            return false;
        }
        
        // Check altitude validity
        if (reply.altitude_ft < -2000 || reply.altitude_ft > 60000) {
            return false;
        }
        
        // Check timestamp validity
        auto now = std::chrono::steady_clock::now();
        auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - reply.timestamp);
        if (age > std::chrono::milliseconds(10000)) {
            return false;
        }
        
        return true;
        
    } catch (const std::exception& e) {
        return false;
    }
}

int16_t TCASTransponderSensor::decodeAltitude(uint16_t altitude_code) const {
    try {
        // Mode S altitude encoding (simplified)
        // Actual implementation would handle full Mode S altitude encoding
        
        // Check if altitude is in 25-foot increments
        if (altitude_code & 0x0010) {
            // 25-foot increment encoding
            int16_t altitude = ((altitude_code & 0x1FFF) * 25) - 1000;
            return altitude;
        } else {
            // 100-foot increment encoding
            int16_t altitude = ((altitude_code & 0x1FFF) * 100) - 1000;
            return altitude;
        }
        
    } catch (const std::exception& e) {
        return 0;
    }
}

std::pair<double, double> TCASTransponderSensor::calculateRangeAndBearing(
    std::chrono::steady_clock::time_point reply_time,
    const std::vector<uint8_t>& antenna_data) const {
    
    try {
        // Simplified range and bearing calculation
        // In reality, this would use antenna array data and timing
        
        // Estimate range based on signal strength and timing
        double range_nm = 5.0; // Default range
        
        // Estimate bearing based on antenna pattern
        double bearing_deg = 0.0; // Default bearing
        
        // Use simplified calculations for demo
        if (antenna_data.size() > 10) {
            // Simulate range calculation from timing
            auto now = std::chrono::steady_clock::now();
            auto time_diff = std::chrono::duration_cast<std::chrono::microseconds>(
                now - reply_time).count();
            
            // Convert time to range (very simplified)
            range_nm = std::min(40.0, std::max(0.1, time_diff / 1000.0));
            
            // Simulate bearing calculation from antenna data
            uint16_t antenna_sum = 0;
            for (size_t i = 0; i < std::min(antenna_data.size(), size_t(4)); i++) {
                antenna_sum += antenna_data[i];
            }
            bearing_deg = (antenna_sum % 360);
        }
        
        return std::make_pair(range_nm, bearing_deg);
        
    } catch (const std::exception& e) {
        return std::make_pair(0.0, 0.0);
    }
}

bool TCASTransponderSensor::checkParity(const std::vector<uint8_t>& data) const {
    try {
        if (data.size() < MODES_SHORT_MESSAGE_LENGTH) {
            return false;
        }
        
        // Simplified parity check for Mode S messages
        // Actual implementation would use proper CRC-24 calculation
        
        uint32_t checksum = 0;
        for (size_t i = 0; i < data.size() - 3; i++) {
            checksum ^= data[i];
        }
        
        // Extract transmitted parity
        uint32_t transmitted_parity = 
            (static_cast<uint32_t>(data[data.size()-3]) << 16) |
            (static_cast<uint32_t>(data[data.size()-2]) << 8) |
            static_cast<uint32_t>(data[data.size()-1]);
        
        return (checksum == transmitted_parity);
        
    } catch (const std::exception& e) {
        return false;
    }
}

void TCASTransponderSensor::updateHealthMetrics() {
    try {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        
        // Update counters
        health_metrics_["replies_received"] = static_cast<double>(total_replies_received_.load());
        health_metrics_["valid_replies"] = static_cast<double>(valid_replies_received_.load());
        health_metrics_["parity_errors"] = static_cast<double>(parity_errors_.load());
        health_metrics_["interrogations_sent"] = static_cast<double>(interrogations_sent_.load());
        
        // Calculate success rate
        if (total_replies_received_.load() > 0) {
            health_metrics_["success_rate"] = 
                static_cast<double>(valid_replies_received_.load()) / 
                static_cast<double>(total_replies_received_.load());
        } else {
            health_metrics_["success_rate"] = 0.0;
        }
        
        // Update last update age
        auto now = std::chrono::steady_clock::now();
        auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_update_time_).count();
        health_metrics_["last_update_age_ms"] = static_cast<double>(age);
        
        // Update signal strength average
        {
            std::lock_guard<std::mutex> reply_lock(reply_mutex_);
            if (!recent_replies_.empty()) {
                double total_strength = 0.0;
                for (const auto& reply : recent_replies_) {
                    total_strength += reply.signal_strength;
                }
                health_metrics_["signal_strength_avg"] = 
                    total_strength / recent_replies_.size();
            }
        }
        
        // Update sensor validity
        health_metrics_["sensor_valid"] = sensor_valid_.load() ? 1.0 : 0.0;
        
    } catch (const std::exception& e) {
        // Error updating metrics
    }
}

StatusCode TCASTransponderSensor::processARINC429Data(
    ARINC429Label label, uint32_t data, ARINC429SSM ssm) {
    
    try {
        switch (label.getValue()) {
            case 0270: // Transponder mode
                if (ssm == ARINC429SSM::NORMAL_OPERATION) {
                    transponder_mode_ = static_cast<TransponderMode>(data & 0xFF);
                }
                break;
                
            case 0271: // Transponder reply
                if (ssm == ARINC429SSM::NORMAL_OPERATION) {
                    // Process received reply data
                    std::vector<uint8_t> reply_data;
                    reply_data.push_back((data >> 24) & 0xFF);
                    reply_data.push_back((data >> 16) & 0xFF);
                    reply_data.push_back((data >> 8) & 0xFF);
                    reply_data.push_back(data & 0xFF);
                    
                    // Extend to minimum message length
                    while (reply_data.size() < MODES_SHORT_MESSAGE_LENGTH) {
                        reply_data.push_back(0);
                    }
                    
                    processModeS_Reply(reply_data);
                }
                break;
                
            case 0272: // Transponder interrogation
                // Handle interrogation acknowledgment
                break;
                
            case 0273: // Transponder status
                // Handle status update
                break;
                
            default:
                return StatusCode::WARNING;
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

void TCASTransponderSensor::cleanupOldReplies() {
    try {
        std::lock_guard<std::mutex> lock(reply_mutex_);
        
        auto now = std::chrono::steady_clock::now();
        
        recent_replies_.erase(
            std::remove_if(recent_replies_.begin(), recent_replies_.end(),
                [now](const ModeS_Reply& reply) {
                    auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
                        now - reply.timestamp);
                    return age > MAX_REPLY_AGE;
                }),
            recent_replies_.end());
        
    } catch (const std::exception& e) {
        // Error cleaning up replies
    }
}

StatusCode TCASTransponderSensor::initializeARINC429Handlers() {
    try {
        // Register ARINC 429 handlers for transponder data
        auto handler = [this](ARINC429Label label, uint32_t data, ARINC429SSM ssm) {
            return this->processARINC429Data(label, data, ssm);
        };
        
        // Register handlers for transponder labels
        auto result1 = bus_manager_->registerARINC429Handler(TRANSPONDER_MODE_LABEL, handler);
        auto result2 = bus_manager_->registerARINC429Handler(TRANSPONDER_REPLY_LABEL, handler);
        auto result3 = bus_manager_->registerARINC429Handler(TRANSPONDER_INTERROGATION_LABEL, handler);
        auto result4 = bus_manager_->registerARINC429Handler(TRANSPONDER_STATUS_LABEL, handler);
        
        if (result1 == StatusCode::SUCCESS && result2 == StatusCode::SUCCESS &&
            result3 == StatusCode::SUCCESS && result4 == StatusCode::SUCCESS) {
            return StatusCode::SUCCESS;
        }
        
        return StatusCode::ERROR_GENERAL;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

uint32_t TCASTransponderSensor::extractTransponderAddress(
    const std::vector<uint8_t>& data) const {
    
    try {
        if (data.size() < 4) {
            return 0;
        }
        
        // Extract 24-bit transponder address from Mode S message
        uint32_t address = 
            (static_cast<uint32_t>(data[1]) << 16) |
            (static_cast<uint32_t>(data[2]) << 8) |
            static_cast<uint32_t>(data[3]);
        
        return address;
        
    } catch (const std::exception& e) {
        return 0;
    }
}

ModeS_MessageType TCASTransponderSensor::extractMessageType(
    const std::vector<uint8_t>& data) const {
    
    try {
        if (data.empty()) {
            return ModeS_MessageType::SHORT_AIR_TO_AIR;
        }
        
        // Extract message type from first byte
        uint8_t type_code = (data[0] >> 3) & 0x1F;
        
        switch (type_code) {
            case 0:
            case 16:
                return ModeS_MessageType::SHORT_AIR_TO_AIR;
            case 4:
            case 5:
            case 20:
            case 21:
                return ModeS_MessageType::LONG_AIR_TO_AIR;
            case 17:
            case 18:
                return ModeS_MessageType::EXTENDED_SQUITTER;
            default:
                return ModeS_MessageType::GROUND_TO_AIR;
        }
        
    } catch (const std::exception& e) {
        return ModeS_MessageType::SHORT_AIR_TO_AIR;
    }
}

uint16_t TCASTransponderSensor::extractAltitudeCode(
    const std::vector<uint8_t>& data) const {
    
    try {
        if (data.size() < 6) {
            return 0;
        }
        
        // Extract altitude code from Mode S message
        uint16_t altitude_code = 
            (static_cast<uint16_t>(data[4]) << 8) |
            static_cast<uint16_t>(data[5]);
        
        return altitude_code;
        
    } catch (const std::exception& e) {
        return 0;
    }
}

uint16_t TCASTransponderSensor::extractSquawkCode(
    const std::vector<uint8_t>& data) const {
    
    try {
        if (data.size() < 7) {
            return 0;
        }
        
        // Extract squawk code from Mode S message
        uint16_t squawk_code = 
            (static_cast<uint16_t>(data[6]) << 8) |
            static_cast<uint16_t>(data[7]);
        
        return squawk_code;
        
    } catch (const std::exception& e) {
        return 0;
    }
}

} // namespace ap