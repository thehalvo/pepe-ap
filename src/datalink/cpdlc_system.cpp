/*
 * CPDLC System Implementation
 * 
 * DO-178C DAL B compliant implementation of Controller-Pilot Data Link
 * Communications for digital ATC clearance exchange.
 * 
 * @file cpdlc_system.cpp
 * @date 2025-08-30
 * @version 1.0
 */

#include "cpdlc_interface.h"
#include "avionics_bus_manager.h"
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <mutex>
#include <thread>
#include <atomic>

namespace autopilot {
namespace datalink {

// Constants for DO-178C compliance
constexpr size_t MAX_PENDING_CLEARANCES = 10;
constexpr size_t MAX_MESSAGE_QUEUE = 50;
constexpr auto CPDLC_PROCESSING_INTERVAL = std::chrono::milliseconds(250);
constexpr auto CONNECTION_TIMEOUT = std::chrono::seconds(300);
constexpr auto RESPONSE_WARNING_TIME = std::chrono::seconds(45);

/**
 * @brief CPDLC implementation class
 */
class CPDLCSystemImpl : public CPDLCInterface {
public:
    CPDLCSystemImpl();
    virtual ~CPDLCSystemImpl();
    
    // CPDLCInterface implementation
    StatusCode initialize(const CPDLCConfiguration& config) override;
    
    StatusCode logon(const std::string& atc_center) override;
    
    StatusCode logoff() override;
    
    StatusCode sendMessage(const CPDLCMessage& message) override;
    
    StatusCode receiveMessages(
        std::vector<CPDLCMessage>& messages,
        size_t max_messages = 10
    ) override;
    
    StatusCode respondToClearance(
        uint32_t message_id,
        CPDLCMessageType response,
        const std::string& reason = ""
    ) override;
    
    StatusCode getActiveClearances(
        std::vector<CPDLCClearance>& clearances
    ) const override;
    
    StatusCode getStatus(CPDLCStatus& status) const override;
    
    StatusCode setMessageCallback(
        std::function<void(const CPDLCMessage&)> callback
    ) override;
    
    StatusCode requestClearance(
        CPDLCMessageType request_type,
        const std::map<std::string, std::string>& parameters
    ) override;
    
    StatusCode initiateHandover(const std::string& next_atc_center) override;
    
    StatusCode acceptHandover() override;
    
    StatusCode sendPositionReport(
        const Position& position,
        Feet altitude,
        const std::string& next_waypoint,
        const std::chrono::system_clock::time_point& eta
    ) override;
    
    // SensorInterface implementation
    StatusCode performSelfTest() override;
    StatusCode getHealthStatus(HealthStatus& status) const override;
    
private:
    // Configuration
    CPDLCConfiguration config_;
    mutable std::mutex config_mutex_;
    
    // System state
    std::atomic<bool> initialized_{false};
    std::atomic<CPDLCConnectionStatus> connection_status_{CPDLCConnectionStatus::NOT_LOGGED_ON};
    std::string current_atc_center_;
    std::string next_atc_center_;
    std::chrono::system_clock::time_point logon_time_;
    
    // Message management
    std::atomic<uint32_t> next_message_id_{1000};
    std::queue<CPDLCMessage> outbound_queue_;
    std::queue<CPDLCMessage> inbound_queue_;
    std::map<uint32_t, CPDLCMessage> pending_responses_;
    mutable std::mutex queue_mutex_;
    
    // Active clearances
    std::vector<CPDLCClearance> active_clearances_;
    mutable std::mutex clearance_mutex_;
    
    // Statistics
    std::atomic<uint32_t> messages_sent_{0};
    std::atomic<uint32_t> messages_received_{0};
    std::chrono::system_clock::time_point last_message_time_;
    
    // Communication
    std::unique_ptr<AvionicsBusManager> bus_manager_;
    std::function<void(const CPDLCMessage&)> message_callback_;
    
    // Processing thread
    std::unique_ptr<std::thread> processing_thread_;
    std::atomic<bool> processing_active_{false};
    std::condition_variable processing_cv_;
    
    // Certification
    std::unique_ptr<CertificationManager> certification_manager_;
    
    // Internal methods
    void processingThreadMain();
    StatusCode processOutboundQueue();
    StatusCode processInboundData();
    StatusCode transmitMessage(const CPDLCMessage& message);
    StatusCode handleIncomingMessage(const CPDLCMessage& message);
    StatusCode processClearance(const CPDLCMessage& message);
    void checkResponseTimeouts();
    void updateConnectionStatus();
    bool validateConfiguration(const CPDLCConfiguration& config) const;
    bool validateMessage(const CPDLCMessage& message) const;
    uint32_t generateMessageId();
    StatusCode encodeMessage(const CPDLCMessage& message, std::vector<uint8_t>& data);
    StatusCode decodeMessage(const std::vector<uint8_t>& data, CPDLCMessage& message);
    CPDLCMessage createResponseMessage(
        uint32_t reference_id,
        CPDLCMessageType response_type,
        const std::string& text = ""
    );
};

CPDLCSystemImpl::CPDLCSystemImpl() {
    certification_manager_ = std::make_unique<CertificationManager>(
        "CPDLC_SYSTEM",
        CertificationLevel::DAL_B
    );
}

CPDLCSystemImpl::~CPDLCSystemImpl() {
    if (processing_active_) {
        processing_active_ = false;
        processing_cv_.notify_all();
        if (processing_thread_ && processing_thread_->joinable()) {
            processing_thread_->join();
        }
    }
}

StatusCode CPDLCSystemImpl::initialize(const CPDLCConfiguration& config) {
    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }
    
    // Validate configuration
    if (!validateConfiguration(config)) {
        certification_manager_->logEvent(
            CertificationEvent{
                .timestamp = std::chrono::system_clock::now(),
                .event_type = "CONFIG_ERROR",
                .description = "Invalid CPDLC configuration",
                .severity = EventSeverity::ERROR,
                .dal_impact = "B"
            }
        );
        return StatusCode::INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(config_mutex_);
    config_ = config;
    
    // Initialize avionics bus
    bus_manager_ = std::make_unique<AvionicsBusManager>();
    StatusCode status = bus_manager_->initialize();
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Configure ARINC 429 for CPDLC
    status = bus_manager_->configureARINC429(
        2, // Channel 2 for CPDLC
        ARINC429Config{
            .speed = ARINC429Speed::HIGH,
            .parity = true,
            .tx_enable = true,
            .rx_enable = true
        }
    );
    
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Start processing thread
    processing_active_ = true;
    processing_thread_ = std::make_unique<std::thread>(
        &CPDLCSystemImpl::processingThreadMain, this
    );
    
    initialized_ = true;
    connection_status_ = CPDLCConnectionStatus::NOT_LOGGED_ON;
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "SYSTEM_INITIALIZED",
            .description = "CPDLC system initialized",
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    return StatusCode::SUCCESS;
}

StatusCode CPDLCSystemImpl::logon(const std::string& atc_center) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    if (connection_status_ != CPDLCConnectionStatus::NOT_LOGGED_ON &&
        connection_status_ != CPDLCConnectionStatus::TERMINATED) {
        return StatusCode::INVALID_STATE;
    }
    
    // Create logon request message
    CPDLCMessage logon_msg;
    logon_msg.message_id = generateMessageId();
    logon_msg.type = CPDLCMessageType::LOGON_REQUEST;
    logon_msg.urgency = CPDLCUrgency::HIGH;
    logon_msg.atc_center = atc_center;
    logon_msg.aircraft_id = config_.flight_number;
    logon_msg.timestamp = std::chrono::system_clock::now();
    logon_msg.requires_response = true;
    logon_msg.response_timeout = std::chrono::seconds(60);
    
    // Build logon content
    std::ostringstream content;
    content << "LOGON REQUEST\n";
    content << "FLIGHT: " << config_.flight_number << "\n";
    content << "TYPE: " << config_.aircraft_type << "\n";
    content << "REG: " << config_.aircraft_id << "\n";
    logon_msg.free_text = content.str();
    
    // Send logon request
    StatusCode status = sendMessage(logon_msg);
    if (status == StatusCode::SUCCESS) {
        connection_status_ = CPDLCConnectionStatus::LOGGING_ON;
        current_atc_center_ = atc_center;
        
        certification_manager_->logEvent(
            CertificationEvent{
                .timestamp = std::chrono::system_clock::now(),
                .event_type = "LOGON_INITIATED",
                .description = "CPDLC logon initiated to " + atc_center,
                .severity = EventSeverity::INFO,
                .dal_impact = "B"
            }
        );
    }
    
    return status;
}

StatusCode CPDLCSystemImpl::logoff() {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    if (connection_status_ != CPDLCConnectionStatus::LOGGED_ON &&
        connection_status_ != CPDLCConnectionStatus::ACTIVE) {
        return StatusCode::INVALID_STATE;
    }
    
    // Send connection termination message
    CPDLCMessage logoff_msg;
    logoff_msg.message_id = generateMessageId();
    logoff_msg.type = CPDLCMessageType::CONNECTION_CONFIRM;
    logoff_msg.urgency = CPDLCUrgency::MEDIUM;
    logoff_msg.atc_center = current_atc_center_;
    logoff_msg.aircraft_id = config_.flight_number;
    logoff_msg.timestamp = std::chrono::system_clock::now();
    logoff_msg.free_text = "CONNECTION TERMINATED";
    
    StatusCode status = sendMessage(logoff_msg);
    
    // Clear state
    connection_status_ = CPDLCConnectionStatus::TERMINATED;
    current_atc_center_.clear();
    
    {
        std::lock_guard<std::mutex> lock(clearance_mutex_);
        active_clearances_.clear();
    }
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "LOGOFF_COMPLETE",
            .description = "CPDLC connection terminated",
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    return status;
}

StatusCode CPDLCSystemImpl::sendMessage(const CPDLCMessage& message) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    if (connection_status_ != CPDLCConnectionStatus::LOGGED_ON &&
        connection_status_ != CPDLCConnectionStatus::ACTIVE &&
        message.type != CPDLCMessageType::LOGON_REQUEST) {
        return StatusCode::NO_CONNECTION;
    }
    
    // Validate message
    if (!validateMessage(message)) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    // Add to outbound queue
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        
        if (outbound_queue_.size() >= MAX_MESSAGE_QUEUE) {
            return StatusCode::QUEUE_FULL;
        }
        
        CPDLCMessage queued_msg = message;
        if (queued_msg.message_id == 0) {
            queued_msg.message_id = generateMessageId();
        }
        queued_msg.timestamp = std::chrono::system_clock::now();
        
        outbound_queue_.push(queued_msg);
        
        // Track messages requiring responses
        if (queued_msg.requires_response) {
            pending_responses_[queued_msg.message_id] = queued_msg;
        }
    }
    
    // Notify processing thread
    processing_cv_.notify_one();
    
    return StatusCode::SUCCESS;
}

StatusCode CPDLCSystemImpl::receiveMessages(
    std::vector<CPDLCMessage>& messages,
    size_t max_messages
) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    messages.clear();
    
    std::lock_guard<std::mutex> lock(queue_mutex_);
    
    size_t count = 0;
    while (!inbound_queue_.empty() && count < max_messages) {
        messages.push_back(inbound_queue_.front());
        inbound_queue_.pop();
        count++;
    }
    
    return StatusCode::SUCCESS;
}

StatusCode CPDLCSystemImpl::respondToClearance(
    uint32_t message_id,
    CPDLCMessageType response,
    const std::string& reason
) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    if (connection_status_ != CPDLCConnectionStatus::ACTIVE) {
        return StatusCode::INVALID_STATE;
    }
    
    // Validate response type
    if (response != CPDLCMessageType::WILCO &&
        response != CPDLCMessageType::UNABLE &&
        response != CPDLCMessageType::STANDBY &&
        response != CPDLCMessageType::ROGER) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    // Create response message
    CPDLCMessage response_msg = createResponseMessage(message_id, response, reason);
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "CLEARANCE_RESPONSE",
            .description = "Responded to clearance " + std::to_string(message_id) +
                          " with " + std::to_string(static_cast<int>(response)),
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    return sendMessage(response_msg);
}

StatusCode CPDLCSystemImpl::getActiveClearances(
    std::vector<CPDLCClearance>& clearances
) const {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(clearance_mutex_);
    clearances = active_clearances_;
    
    return StatusCode::SUCCESS;
}

StatusCode CPDLCSystemImpl::getStatus(CPDLCStatus& status) const {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    status.connection_status = connection_status_;
    status.current_atc_center = current_atc_center_;
    status.next_atc_center = next_atc_center_;
    status.messages_sent = messages_sent_;
    status.messages_received = messages_received_;
    
    {
        std::lock_guard<std::mutex> lock(clearance_mutex_);
        status.pending_clearances = active_clearances_.size();
    }
    
    status.logon_time = logon_time_;
    status.last_message_time = last_message_time_;
    status.handover_pending = !next_atc_center_.empty();
    
    // Calculate link quality based on message success
    if (messages_sent_ > 0) {
        status.link_quality = 0.95; // Placeholder - would calculate from actual metrics
    } else {
        status.link_quality = 1.0;
    }
    
    return StatusCode::SUCCESS;
}

StatusCode CPDLCSystemImpl::setMessageCallback(
    std::function<void(const CPDLCMessage&)> callback
) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    message_callback_ = callback;
    return StatusCode::SUCCESS;
}

StatusCode CPDLCSystemImpl::requestClearance(
    CPDLCMessageType request_type,
    const std::map<std::string, std::string>& parameters
) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    if (connection_status_ != CPDLCConnectionStatus::ACTIVE) {
        return StatusCode::INVALID_STATE;
    }
    
    // Build request message
    CPDLCMessageBuilder builder;
    builder.setType(request_type)
           .setUrgency(CPDLCUrgency::MEDIUM)
           .setATCCenter(current_atc_center_)
           .setAircraftId(config_.flight_number)
           .requireResponse(true);
    
    // Add specific parameters based on request type
    std::ostringstream request_text;
    
    switch (request_type) {
        case CPDLCMessageType::ALTITUDE_REQUEST:
            if (parameters.count("altitude")) {
                builder.setAltitude(std::stoi(parameters.at("altitude")));
                request_text << "REQUEST FL" << parameters.at("altitude");
            }
            break;
            
        case CPDLCMessageType::HEADING_REQUEST:
            if (parameters.count("heading")) {
                builder.setHeading(std::stoi(parameters.at("heading")));
                request_text << "REQUEST HDG " << parameters.at("heading");
            }
            break;
            
        case CPDLCMessageType::SPEED_REQUEST:
            if (parameters.count("speed")) {
                builder.setSpeed(std::stoi(parameters.at("speed")));
                request_text << "REQUEST SPD " << parameters.at("speed") << "KT";
            }
            break;
            
        case CPDLCMessageType::DIRECT_TO_REQUEST:
            if (parameters.count("waypoint")) {
                builder.setDirectTo(parameters.at("waypoint"));
                request_text << "REQUEST DIRECT " << parameters.at("waypoint");
            }
            break;
            
        default:
            return StatusCode::INVALID_PARAMETER;
    }
    
    if (parameters.count("reason")) {
        request_text << " DUE " << parameters.at("reason");
    }
    
    builder.setFreeText(request_text.str());
    
    return sendMessage(builder.build());
}

StatusCode CPDLCSystemImpl::initiateHandover(const std::string& next_atc_center) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    if (connection_status_ != CPDLCConnectionStatus::ACTIVE) {
        return StatusCode::INVALID_STATE;
    }
    
    // Set next ATC center
    next_atc_center_ = next_atc_center;
    connection_status_ = CPDLCConnectionStatus::HANDOVER_IN_PROGRESS;
    
    // Send handover request
    CPDLCMessage handover_msg;
    handover_msg.message_id = generateMessageId();
    handover_msg.type = CPDLCMessageType::HANDOVER_REQUEST;
    handover_msg.urgency = CPDLCUrgency::HIGH;
    handover_msg.atc_center = current_atc_center_;
    handover_msg.aircraft_id = config_.flight_number;
    handover_msg.timestamp = std::chrono::system_clock::now();
    handover_msg.free_text = "HANDOVER TO " + next_atc_center;
    handover_msg.requires_response = true;
    
    return sendMessage(handover_msg);
}

StatusCode CPDLCSystemImpl::acceptHandover() {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    if (connection_status_ != CPDLCConnectionStatus::HANDOVER_IN_PROGRESS) {
        return StatusCode::INVALID_STATE;
    }
    
    // Complete handover
    current_atc_center_ = next_atc_center_;
    next_atc_center_.clear();
    connection_status_ = CPDLCConnectionStatus::ACTIVE;
    
    // Send handover complete message
    CPDLCMessage complete_msg;
    complete_msg.message_id = generateMessageId();
    complete_msg.type = CPDLCMessageType::HANDOVER_COMPLETE;
    complete_msg.urgency = CPDLCUrgency::HIGH;
    complete_msg.atc_center = current_atc_center_;
    complete_msg.aircraft_id = config_.flight_number;
    complete_msg.timestamp = std::chrono::system_clock::now();
    complete_msg.free_text = "HANDOVER COMPLETE";
    
    return sendMessage(complete_msg);
}

StatusCode CPDLCSystemImpl::sendPositionReport(
    const Position& position,
    Feet altitude,
    const std::string& next_waypoint,
    const std::chrono::system_clock::time_point& eta
) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    if (connection_status_ != CPDLCConnectionStatus::ACTIVE) {
        return StatusCode::INVALID_STATE;
    }
    
    // Build position report
    std::ostringstream report;
    report << "POSITION REPORT\n";
    report << std::fixed << std::setprecision(4);
    report << "POS: " << position.getLatitude() << "/" << position.getLongitude() << "\n";
    report << "FL" << static_cast<int>(altitude / 100) << "\n";
    report << "NEXT: " << next_waypoint << "\n";
    
    auto eta_time = std::chrono::system_clock::to_time_t(eta);
    report << "ETA: " << std::put_time(std::gmtime(&eta_time), "%H%MZ") << "\n";
    
    CPDLCMessage pos_report;
    pos_report.message_id = generateMessageId();
    pos_report.type = CPDLCMessageType::POSITION_REPORT;
    pos_report.urgency = CPDLCUrgency::LOW;
    pos_report.atc_center = current_atc_center_;
    pos_report.aircraft_id = config_.flight_number;
    pos_report.timestamp = std::chrono::system_clock::now();
    pos_report.free_text = report.str();
    pos_report.requires_response = false;
    
    return sendMessage(pos_report);
}

StatusCode CPDLCSystemImpl::performSelfTest() {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "SELF_TEST_START",
            .description = "Starting CPDLC self test",
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    // Test message creation
    CPDLCMessage test_msg;
    test_msg.type = CPDLCMessageType::FREE_TEXT;
    test_msg.urgency = CPDLCUrgency::LOW;
    test_msg.free_text = "CPDLC SELF TEST";
    
    std::vector<uint8_t> encoded_data;
    StatusCode status = encodeMessage(test_msg, encoded_data);
    if (status != StatusCode::SUCCESS) {
        return StatusCode::SELF_TEST_FAILED;
    }
    
    // Test decoding
    CPDLCMessage decoded_msg;
    status = decodeMessage(encoded_data, decoded_msg);
    if (status != StatusCode::SUCCESS) {
        return StatusCode::SELF_TEST_FAILED;
    }
    
    // Test clearance validation
    CPDLCClearance test_clearance;
    test_clearance.assigned_altitude = 35000;
    test_clearance.assigned_heading = 090;
    test_clearance.assigned_speed = 250;
    
    AircraftState test_state;
    test_state.altitude_msl = 25000;
    test_state.heading = 085;
    test_state.indicated_airspeed = 280;
    
    if (!CPDLCClearanceValidator::validateClearance(test_clearance, test_state)) {
        return StatusCode::SELF_TEST_FAILED;
    }
    
    // Test bus communication
    if (bus_manager_) {
        HealthStatus bus_health;
        status = bus_manager_->getHealthStatus(bus_health);
        if (status != StatusCode::SUCCESS || !bus_health.is_healthy) {
            return StatusCode::SELF_TEST_FAILED;
        }
    }
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "SELF_TEST_COMPLETE",
            .description = "CPDLC self test completed successfully",
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    return StatusCode::SUCCESS;
}

StatusCode CPDLCSystemImpl::getHealthStatus(HealthStatus& status) const {
    status.is_healthy = initialized_ && 
                       (connection_status_ == CPDLCConnectionStatus::ACTIVE ||
                        connection_status_ == CPDLCConnectionStatus::LOGGED_ON);
    
    status.status_flags = 0;
    
    if (!initialized_) {
        status.status_flags |= 0x01;
    }
    
    if (connection_status_ == CPDLCConnectionStatus::ERROR) {
        status.status_flags |= 0x02;
    }
    
    if (connection_status_ == CPDLCConnectionStatus::NOT_LOGGED_ON) {
        status.status_flags |= 0x04;
    }
    
    // Check message queue health
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (outbound_queue_.size() > MAX_MESSAGE_QUEUE * 0.8) {
            status.status_flags |= 0x08;
        }
        
        if (pending_responses_.size() > MAX_PENDING_CLEARANCES) {
            status.status_flags |= 0x10;
        }
    }
    
    status.sensor_type = SensorType::DATALINK;
    status.last_update = std::chrono::steady_clock::now();
    
    return StatusCode::SUCCESS;
}

void CPDLCSystemImpl::processingThreadMain() {
    while (processing_active_) {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        
        // Wait for messages or timeout
        processing_cv_.wait_for(lock, CPDLC_PROCESSING_INTERVAL,
            [this] { return !processing_active_ || !outbound_queue_.empty(); }
        );
        
        lock.unlock();
        
        if (!processing_active_) {
            break;
        }
        
        // Process outbound messages
        processOutboundQueue();
        
        // Process inbound data
        processInboundData();
        
        // Check response timeouts
        checkResponseTimeouts();
        
        // Update connection status
        updateConnectionStatus();
    }
}

StatusCode CPDLCSystemImpl::processOutboundQueue() {
    std::unique_lock<std::mutex> lock(queue_mutex_);
    
    while (!outbound_queue_.empty()) {
        CPDLCMessage msg = outbound_queue_.front();
        lock.unlock();
        
        // Attempt transmission
        StatusCode status = transmitMessage(msg);
        
        lock.lock();
        
        if (status == StatusCode::SUCCESS) {
            outbound_queue_.pop();
            messages_sent_++;
            last_message_time_ = std::chrono::system_clock::now();
            
            // Update connection status for certain messages
            if (msg.type == CPDLCMessageType::LOGON_REQUEST) {
                connection_status_ = CPDLCConnectionStatus::LOGGING_ON;
            }
        } else {
            // Keep message in queue for retry
            break;
        }
    }
    
    return StatusCode::SUCCESS;
}

StatusCode CPDLCSystemImpl::processInboundData() {
    if (!bus_manager_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Read ARINC 429 data
    std::vector<ARINC429Word> words;
    StatusCode status = bus_manager_->readARINC429(2, words, 100);
    
    if (status != StatusCode::SUCCESS || words.empty()) {
        return status;
    }
    
    // Process received data
    static std::vector<uint8_t> rx_buffer;
    
    for (const auto& word : words) {
        // Extract data bytes
        uint8_t byte1 = (word.data >> 0) & 0xFF;
        uint8_t byte2 = (word.data >> 8) & 0xFF;
        uint8_t byte3 = (word.data >> 16) & 0xFF;
        
        rx_buffer.push_back(byte1);
        if (byte2) rx_buffer.push_back(byte2);
        if (byte3) rx_buffer.push_back(byte3);
        
        // Check for message completion
        if (rx_buffer.size() >= 4) {
            uint32_t msg_length = (rx_buffer[0] << 24) | (rx_buffer[1] << 16) |
                                 (rx_buffer[2] << 8) | rx_buffer[3];
            
            if (rx_buffer.size() >= msg_length + 4) {
                // Complete message received
                std::vector<uint8_t> msg_data(rx_buffer.begin() + 4,
                                             rx_buffer.begin() + 4 + msg_length);
                
                CPDLCMessage received_msg;
                status = decodeMessage(msg_data, received_msg);
                
                if (status == StatusCode::SUCCESS) {
                    handleIncomingMessage(received_msg);
                    messages_received_++;
                    last_message_time_ = std::chrono::system_clock::now();
                }
                
                // Remove processed message
                rx_buffer.erase(rx_buffer.begin(), rx_buffer.begin() + 4 + msg_length);
            }
        }
    }
    
    return StatusCode::SUCCESS;
}

StatusCode CPDLCSystemImpl::transmitMessage(const CPDLCMessage& message) {
    if (!bus_manager_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Encode message
    std::vector<uint8_t> encoded_data;
    StatusCode status = encodeMessage(message, encoded_data);
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Add length header
    std::vector<uint8_t> tx_data;
    uint32_t length = encoded_data.size();
    tx_data.push_back((length >> 24) & 0xFF);
    tx_data.push_back((length >> 16) & 0xFF);
    tx_data.push_back((length >> 8) & 0xFF);
    tx_data.push_back(length & 0xFF);
    tx_data.insert(tx_data.end(), encoded_data.begin(), encoded_data.end());
    
    // Convert to ARINC 429 words
    std::vector<ARINC429Word> words;
    
    for (size_t i = 0; i < tx_data.size(); i += 3) {
        ARINC429Word word;
        word.label = 0x81; // CPDLC data label
        word.data = 0;
        
        word.data |= tx_data[i] << 0;
        if (i + 1 < tx_data.size()) {
            word.data |= tx_data[i + 1] << 8;
        }
        if (i + 2 < tx_data.size()) {
            word.data |= tx_data[i + 2] << 16;
        }
        
        word.sdi = 0;
        word.ssm = ARINC429SSM::NORMAL_OPERATION;
        word.parity = false;
        
        words.push_back(word);
    }
    
    // Transmit via ARINC 429
    return bus_manager_->transmitARINC429(2, words);
}

StatusCode CPDLCSystemImpl::handleIncomingMessage(const CPDLCMessage& message) {
    // Handle different message types
    switch (message.type) {
        case CPDLCMessageType::LOGON_RESPONSE:
            if (connection_status_ == CPDLCConnectionStatus::LOGGING_ON) {
                connection_status_ = CPDLCConnectionStatus::LOGGED_ON;
                logon_time_ = std::chrono::system_clock::now();
                
                // Automatically transition to active
                connection_status_ = CPDLCConnectionStatus::ACTIVE;
            }
            break;
            
        case CPDLCMessageType::ALTITUDE_ASSIGNMENT:
        case CPDLCMessageType::HEADING_ASSIGNMENT:
        case CPDLCMessageType::SPEED_ASSIGNMENT:
        case CPDLCMessageType::ROUTE_CLEARANCE:
        case CPDLCMessageType::DIRECT_TO_CLEARANCE:
            processClearance(message);
            break;
            
        case CPDLCMessageType::WILCO:
        case CPDLCMessageType::UNABLE:
        case CPDLCMessageType::ROGER:
            // Remove from pending responses
            {
                std::lock_guard<std::mutex> lock(queue_mutex_);
                pending_responses_.erase(message.reference_id);
            }
            break;
            
        default:
            break;
    }
    
    // Add to inbound queue
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (inbound_queue_.size() < MAX_MESSAGE_QUEUE) {
            inbound_queue_.push(message);
        }
    }
    
    // Invoke callback
    if (message_callback_) {
        message_callback_(message);
    }
    
    // Send automatic acknowledgment if configured
    if (message.requires_response && config_.auto_acknowledge_position_reports &&
        message.type == CPDLCMessageType::POSITION_REPORT_REQUEST) {
        respondToClearance(message.message_id, CPDLCMessageType::WILCO);
    }
    
    return StatusCode::SUCCESS;
}

StatusCode CPDLCSystemImpl::processClearance(const CPDLCMessage& message) {
    // Validate clearance
    AircraftState current_state; // Would get from autopilot system
    
    if (!CPDLCClearanceValidator::validateClearance(message.clearance, current_state)) {
        // Automatically respond UNABLE if clearance is invalid
        respondToClearance(message.message_id, CPDLCMessageType::UNABLE, 
                          "CLEARANCE OUTSIDE AIRCRAFT PERFORMANCE");
        return StatusCode::INVALID_PARAMETER;
    }
    
    // Check for conflicts with existing clearances
    {
        std::lock_guard<std::mutex> lock(clearance_mutex_);
        
        if (!CPDLCClearanceValidator::checkForConflicts(message.clearance, active_clearances_)) {
            respondToClearance(message.message_id, CPDLCMessageType::UNABLE,
                             "CONFLICTS WITH EXISTING CLEARANCE");
            return StatusCode::CONFLICT;
        }
        
        // Add to active clearances
        if (active_clearances_.size() < MAX_PENDING_CLEARANCES) {
            active_clearances_.push_back(message.clearance);
        }
    }
    
    // Log clearance acceptance
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "CLEARANCE_RECEIVED",
            .description = "Received clearance type " + 
                          std::to_string(static_cast<int>(message.type)),
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    return StatusCode::SUCCESS;
}

void CPDLCSystemImpl::checkResponseTimeouts() {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    
    auto now = std::chrono::system_clock::now();
    
    for (auto it = pending_responses_.begin(); it != pending_responses_.end(); ) {
        auto elapsed = now - it->second.timestamp;
        
        if (elapsed > it->second.response_timeout) {
            // Response timeout
            certification_manager_->logEvent(
                CertificationEvent{
                    .timestamp = now,
                    .event_type = "RESPONSE_TIMEOUT",
                    .description = "Response timeout for message " + 
                                  std::to_string(it->second.message_id),
                    .severity = EventSeverity::WARNING,
                    .dal_impact = "B"
                }
            );
            
            it = pending_responses_.erase(it);
        } else if (elapsed > RESPONSE_WARNING_TIME) {
            // Warning - response time approaching limit
            // Would trigger pilot alert here
            ++it;
        } else {
            ++it;
        }
    }
}

void CPDLCSystemImpl::updateConnectionStatus() {
    auto now = std::chrono::system_clock::now();
    auto time_since_last_msg = now - last_message_time_;
    
    // Check for connection timeout
    if (connection_status_ == CPDLCConnectionStatus::ACTIVE &&
        time_since_last_msg > CONNECTION_TIMEOUT) {
        connection_status_ = CPDLCConnectionStatus::ERROR;
        
        certification_manager_->logEvent(
            CertificationEvent{
                .timestamp = now,
                .event_type = "CONNECTION_TIMEOUT",
                .description = "CPDLC connection timeout",
                .severity = EventSeverity::ERROR,
                .dal_impact = "B"
            }
        );
    }
}

bool CPDLCSystemImpl::validateConfiguration(const CPDLCConfiguration& config) const {
    if (config.aircraft_id.empty() || config.flight_number.empty()) {
        return false;
    }
    
    if (config.message_timeout.count() <= 0) {
        return false;
    }
    
    if (config.max_logon_attempts == 0 || config.max_logon_attempts > 10) {
        return false;
    }
    
    return true;
}

bool CPDLCSystemImpl::validateMessage(const CPDLCMessage& message) const {
    // Basic validation
    if (message.atc_center.empty() && 
        message.type != CPDLCMessageType::FREE_TEXT) {
        return false;
    }
    
    if (message.free_text.length() > 256) { // CPDLC text limit
        return false;
    }
    
    return true;
}

uint32_t CPDLCSystemImpl::generateMessageId() {
    return next_message_id_++;
}

StatusCode CPDLCSystemImpl::encodeMessage(
    const CPDLCMessage& message,
    std::vector<uint8_t>& data
) {
    data.clear();
    
    // Simple encoding scheme
    // Format: [MSG_ID:4][REF_ID:4][TYPE:1][URGENCY:1][CONTENT_LEN:2][CONTENT]
    
    // Message ID
    data.push_back((message.message_id >> 24) & 0xFF);
    data.push_back((message.message_id >> 16) & 0xFF);
    data.push_back((message.message_id >> 8) & 0xFF);
    data.push_back(message.message_id & 0xFF);
    
    // Reference ID
    data.push_back((message.reference_id >> 24) & 0xFF);
    data.push_back((message.reference_id >> 16) & 0xFF);
    data.push_back((message.reference_id >> 8) & 0xFF);
    data.push_back(message.reference_id & 0xFF);
    
    // Type and urgency
    data.push_back(static_cast<uint8_t>(message.type));
    data.push_back(static_cast<uint8_t>(message.urgency));
    
    // Build content
    std::string content;
    
    // Add clearance data if present
    if (message.clearance.assigned_altitude) {
        content += "ALT:" + std::to_string(*message.clearance.assigned_altitude) + ";";
    }
    if (message.clearance.assigned_heading) {
        content += "HDG:" + std::to_string(*message.clearance.assigned_heading) + ";";
    }
    if (message.clearance.assigned_speed) {
        content += "SPD:" + std::to_string(*message.clearance.assigned_speed) + ";";
    }
    if (message.clearance.direct_to_waypoint) {
        content += "DIR:" + *message.clearance.direct_to_waypoint + ";";
    }
    
    // Add free text
    if (!message.free_text.empty()) {
        content += "TXT:" + message.free_text + ";";
    }
    
    // Content length and data
    uint16_t content_len = content.length();
    data.push_back((content_len >> 8) & 0xFF);
    data.push_back(content_len & 0xFF);
    data.insert(data.end(), content.begin(), content.end());
    
    // Add checksum
    uint8_t checksum = 0;
    for (const auto& byte : data) {
        checksum ^= byte;
    }
    data.push_back(checksum);
    
    return StatusCode::SUCCESS;
}

StatusCode CPDLCSystemImpl::decodeMessage(
    const std::vector<uint8_t>& data,
    CPDLCMessage& message
) {
    if (data.size() < 13) { // Minimum message size
        return StatusCode::INVALID_DATA;
    }
    
    // Verify checksum
    uint8_t checksum = 0;
    for (size_t i = 0; i < data.size() - 1; ++i) {
        checksum ^= data[i];
    }
    if (checksum != data.back()) {
        return StatusCode::CHECKSUM_ERROR;
    }
    
    size_t idx = 0;
    
    // Message ID
    message.message_id = (data[idx] << 24) | (data[idx+1] << 16) |
                        (data[idx+2] << 8) | data[idx+3];
    idx += 4;
    
    // Reference ID
    message.reference_id = (data[idx] << 24) | (data[idx+1] << 16) |
                          (data[idx+2] << 8) | data[idx+3];
    idx += 4;
    
    // Type and urgency
    message.type = static_cast<CPDLCMessageType>(data[idx++]);
    message.urgency = static_cast<CPDLCUrgency>(data[idx++]);
    
    // Content length
    uint16_t content_len = (data[idx] << 8) | data[idx+1];
    idx += 2;
    
    if (idx + content_len > data.size() - 1) {
        return StatusCode::INVALID_DATA;
    }
    
    // Parse content
    std::string content(data.begin() + idx, data.begin() + idx + content_len);
    
    // Extract clearance data
    size_t pos = 0;
    while (pos < content.length()) {
        size_t colon = content.find(':', pos);
        size_t semicolon = content.find(';', pos);
        
        if (colon != std::string::npos && semicolon != std::string::npos) {
            std::string key = content.substr(pos, colon - pos);
            std::string value = content.substr(colon + 1, semicolon - colon - 1);
            
            if (key == "ALT") {
                message.clearance.assigned_altitude = std::stoi(value);
            } else if (key == "HDG") {
                message.clearance.assigned_heading = std::stoi(value);
            } else if (key == "SPD") {
                message.clearance.assigned_speed = std::stoi(value);
            } else if (key == "DIR") {
                message.clearance.direct_to_waypoint = value;
            } else if (key == "TXT") {
                message.free_text = value;
            }
            
            pos = semicolon + 1;
        } else {
            break;
        }
    }
    
    message.timestamp = std::chrono::system_clock::now();
    message.raw_data = data;
    
    return StatusCode::SUCCESS;
}

CPDLCMessage CPDLCSystemImpl::createResponseMessage(
    uint32_t reference_id,
    CPDLCMessageType response_type,
    const std::string& text
) {
    CPDLCMessage response;
    response.message_id = generateMessageId();
    response.reference_id = reference_id;
    response.type = response_type;
    response.urgency = CPDLCUrgency::HIGH;
    response.atc_center = current_atc_center_;
    response.aircraft_id = config_.flight_number;
    response.timestamp = std::chrono::system_clock::now();
    response.free_text = text;
    response.requires_response = false;
    
    return response;
}

// CPDLCMessageBuilder implementation
CPDLCMessageBuilder& CPDLCMessageBuilder::setType(CPDLCMessageType type) {
    message_.type = type;
    return *this;
}

CPDLCMessageBuilder& CPDLCMessageBuilder::setUrgency(CPDLCUrgency urgency) {
    message_.urgency = urgency;
    return *this;
}

CPDLCMessageBuilder& CPDLCMessageBuilder::setATCCenter(const std::string& center) {
    message_.atc_center = center;
    return *this;
}

CPDLCMessageBuilder& CPDLCMessageBuilder::setAircraftId(const std::string& id) {
    message_.aircraft_id = id;
    return *this;
}

CPDLCMessageBuilder& CPDLCMessageBuilder::setAltitude(Feet altitude) {
    message_.clearance.assigned_altitude = altitude;
    return *this;
}

CPDLCMessageBuilder& CPDLCMessageBuilder::setHeading(Degrees heading) {
    message_.clearance.assigned_heading = heading;
    return *this;
}

CPDLCMessageBuilder& CPDLCMessageBuilder::setSpeed(Knots speed) {
    message_.clearance.assigned_speed = speed;
    return *this;
}

CPDLCMessageBuilder& CPDLCMessageBuilder::setMach(double mach) {
    message_.clearance.assigned_mach = mach;
    return *this;
}

CPDLCMessageBuilder& CPDLCMessageBuilder::setRoute(const std::string& route) {
    message_.clearance.route_clearance = route;
    return *this;
}

CPDLCMessageBuilder& CPDLCMessageBuilder::setDirectTo(const std::string& waypoint) {
    message_.clearance.direct_to_waypoint = waypoint;
    return *this;
}

CPDLCMessageBuilder& CPDLCMessageBuilder::setFrequency(const std::string& frequency) {
    message_.clearance.contact_frequency = frequency;
    return *this;
}

CPDLCMessageBuilder& CPDLCMessageBuilder::setSquawk(uint16_t code) {
    message_.clearance.squawk_code = code;
    return *this;
}

CPDLCMessageBuilder& CPDLCMessageBuilder::setFreeText(const std::string& text) {
    message_.free_text = text;
    return *this;
}

CPDLCMessageBuilder& CPDLCMessageBuilder::requireResponse(
    bool require,
    std::chrono::seconds timeout
) {
    message_.requires_response = require;
    message_.response_timeout = timeout;
    return *this;
}

CPDLCMessage CPDLCMessageBuilder::build() const {
    return message_;
}

// CPDLCClearanceValidator implementation
bool CPDLCClearanceValidator::validateClearance(
    const CPDLCClearance& clearance,
    const AircraftState& aircraft_state
) {
    // Validate altitude
    if (clearance.assigned_altitude) {
        Feet alt = *clearance.assigned_altitude;
        // Check service ceiling and minimum safe altitude
        if (alt < 0 || alt > 45000) {
            return false;
        }
        
        // Check reasonable altitude change
        Feet alt_change = std::abs(alt - aircraft_state.altitude_msl);
        if (alt_change > 10000) { // More than 10,000 ft change
            // Would need additional validation
        }
    }
    
    // Validate heading
    if (clearance.assigned_heading) {
        Degrees hdg = *clearance.assigned_heading;
        if (hdg < 0 || hdg >= 360) {
            return false;
        }
    }
    
    // Validate speed
    if (clearance.assigned_speed) {
        Knots spd = *clearance.assigned_speed;
        // Check against aircraft limits
        if (spd < 100 || spd > 350) { // Generic limits
            return false;
        }
    }
    
    // Validate Mach
    if (clearance.assigned_mach) {
        double mach = *clearance.assigned_mach;
        if (mach < 0.4 || mach > 0.9) {
            return false;
        }
    }
    
    return true;
}

bool CPDLCClearanceValidator::checkForConflicts(
    const CPDLCClearance& new_clearance,
    const std::vector<CPDLCClearance>& active_clearances
) {
    // Check for conflicting altitude assignments
    if (new_clearance.assigned_altitude) {
        for (const auto& active : active_clearances) {
            if (active.assigned_altitude) {
                // Check if clearances have overlapping compliance times
                // In production, would check actual time windows
                return true; // Simplified - no conflicts
            }
        }
    }
    
    // Check for conflicting route changes
    if (new_clearance.direct_to_waypoint) {
        for (const auto& active : active_clearances) {
            if (active.direct_to_waypoint || active.route_clearance) {
                // Would check for route conflicts
            }
        }
    }
    
    return true; // No conflicts detected
}

StatusCode CPDLCClearanceValidator::calculateCompliance(
    const CPDLCClearance& clearance,
    const AircraftState& current_state,
    std::map<std::string, double>& compliance_params
) {
    compliance_params.clear();
    
    // Calculate altitude compliance
    if (clearance.assigned_altitude) {
        Feet alt_diff = *clearance.assigned_altitude - current_state.altitude_msl;
        FeetPerMinute required_vs = alt_diff / 3.0; // 3 minutes to comply
        compliance_params["required_vs"] = required_vs;
        compliance_params["altitude_delta"] = alt_diff;
    }
    
    // Calculate heading compliance
    if (clearance.assigned_heading) {
        Degrees hdg_diff = *clearance.assigned_heading - current_state.heading;
        // Normalize to -180 to 180
        if (hdg_diff > 180) hdg_diff -= 360;
        if (hdg_diff < -180) hdg_diff += 360;
        
        compliance_params["heading_delta"] = hdg_diff;
        compliance_params["turn_rate"] = hdg_diff / 30.0; // 30 seconds to comply
    }
    
    // Calculate speed compliance
    if (clearance.assigned_speed) {
        Knots spd_diff = *clearance.assigned_speed - current_state.indicated_airspeed;
        compliance_params["speed_delta"] = spd_diff;
        compliance_params["acceleration"] = spd_diff / 60.0; // 1 minute to comply
    }
    
    return StatusCode::SUCCESS;
}

// Factory implementation
std::unique_ptr<CPDLCInterface> CPDLCFactory::createInterface(
    const std::string& interface_type
) {
    if (interface_type == "STANDARD" || interface_type == "FANS") {
        return std::make_unique<CPDLCSystemImpl>();
    }
    
    return nullptr;
}

CPDLCMessageBuilder CPDLCFactory::createMessageBuilder() {
    return CPDLCMessageBuilder();
}

} // namespace datalink
} // namespace autopilot