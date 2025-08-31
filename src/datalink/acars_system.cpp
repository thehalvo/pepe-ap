/*
 * ACARS System Implementation
 * 
 * DO-178C DAL B compliant implementation of Aircraft Communications
 * Addressing and Reporting System for automated datalink communications.
 * 
 * @file acars_system.cpp
 * @date 2025-08-30
 * @version 1.0
 */

#include "acars_interface.h"
#include "avionics_bus_manager.h"
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <cstring>
#include <mutex>
#include <thread>
#include <condition_variable>

namespace autopilot {
namespace datalink {

// Constants for DO-178C compliance
constexpr size_t MAX_MESSAGE_QUEUE_SIZE = 100;
constexpr size_t MAX_MESSAGE_LENGTH = 3200; // ACARS max
constexpr auto MESSAGE_PROCESSING_INTERVAL = std::chrono::milliseconds(100);
constexpr auto LINK_CHECK_INTERVAL = std::chrono::seconds(5);
constexpr uint8_t ACARS_STX = 0x02; // Start of text
constexpr uint8_t ACARS_ETX = 0x03; // End of text

/**
 * @brief ACARS implementation class
 */
class ACARSSystemImpl : public ACARSInterface {
public:
    ACARSSystemImpl();
    virtual ~ACARSSystemImpl();
    
    // ACARSInterface implementation
    StatusCode initialize(const ACARSConfiguration& config) override;
    
    StatusCode sendMessage(const ACARSMessage& message) override;
    
    StatusCode receiveMessages(
        std::vector<ACARSMessage>& messages,
        size_t max_messages = 10
    ) override;
    
    StatusCode updateDownlinkParams(const ACARSDownlinkParams& params) override;
    
    StatusCode getStatus(ACARSStatus& status) const override;
    
    StatusCode setMessageCallback(
        std::function<void(const ACARSMessage&)> callback
    ) override;
    
    StatusCode requestReport(ACARSMessageType type) override;
    
    StatusCode setMode(ACARSMode mode) override;
    
    StatusCode clearMessageQueue(
        ACARSPriority priority_threshold = ACARSPriority::LOW
    ) override;
    
    StatusCode setAutomaticReporting(bool enable) override;
    
    // SensorInterface implementation
    StatusCode performSelfTest() override;
    StatusCode getHealthStatus(HealthStatus& status) const override;
    
private:
    // Configuration
    ACARSConfiguration config_;
    mutable std::mutex config_mutex_;
    
    // System state
    std::atomic<bool> initialized_{false};
    std::atomic<bool> connected_{false};
    std::atomic<ACARSLinkStatus> link_status_{ACARSLinkStatus::DISCONNECTED};
    std::atomic<ACARSMode> active_mode_{ACARSMode::VHF};
    
    // Message queues
    std::queue<ACARSMessage> outbound_queue_;
    std::queue<ACARSMessage> inbound_queue_;
    mutable std::mutex queue_mutex_;
    
    // Downlink parameters
    ACARSDownlinkParams current_params_;
    mutable std::mutex params_mutex_;
    
    // Statistics
    std::atomic<uint32_t> messages_sent_{0};
    std::atomic<uint32_t> messages_received_{0};
    std::atomic<uint32_t> messages_failed_{0};
    std::chrono::system_clock::time_point last_tx_time_;
    std::chrono::system_clock::time_point last_rx_time_;
    
    // Communication
    std::unique_ptr<AvionicsBusManager> bus_manager_;
    std::function<void(const ACARSMessage&)> message_callback_;
    
    // Processing thread
    std::unique_ptr<std::thread> processing_thread_;
    std::atomic<bool> processing_active_{false};
    std::condition_variable processing_cv_;
    
    // Automatic reporting
    std::chrono::steady_clock::time_point last_position_report_;
    std::chrono::steady_clock::time_point last_engine_report_;
    
    // Certification
    std::unique_ptr<CertificationManager> certification_manager_;
    
    // Internal methods
    void processingThreadMain();
    StatusCode processOutboundQueue();
    StatusCode processInboundData();
    StatusCode transmitMessage(const ACARSMessage& message);
    StatusCode selectTransmissionMode();
    void generateAutomaticReports();
    bool validateConfiguration(const ACARSConfiguration& config) const;
    std::string generateMessageId() const;
    void updateLinkStatus();
    StatusCode encodeMessage(const ACARSMessage& message, std::vector<uint8_t>& data);
    StatusCode decodeMessage(const std::vector<uint8_t>& data, ACARSMessage& message);
};

ACARSSystemImpl::ACARSSystemImpl() {
    certification_manager_ = std::make_unique<CertificationManager>(
        "ACARS_SYSTEM",
        CertificationLevel::DAL_B
    );
}

ACARSSystemImpl::~ACARSSystemImpl() {
    if (processing_active_) {
        processing_active_ = false;
        processing_cv_.notify_all();
        if (processing_thread_ && processing_thread_->joinable()) {
            processing_thread_->join();
        }
    }
}

StatusCode ACARSSystemImpl::initialize(const ACARSConfiguration& config) {
    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }
    
    // Validate configuration
    if (!validateConfiguration(config)) {
        certification_manager_->logEvent(
            CertificationEvent{
                .timestamp = std::chrono::system_clock::now(),
                .event_type = "CONFIG_ERROR",
                .description = "Invalid ACARS configuration",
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
    
    // Configure ARINC 429 for ACARS
    status = bus_manager_->configureARINC429(
        1, // Channel 1 for ACARS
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
        &ACARSSystemImpl::processingThreadMain, this
    );
    
    // Initialize timing
    last_position_report_ = std::chrono::steady_clock::now();
    last_engine_report_ = std::chrono::steady_clock::now();
    last_tx_time_ = std::chrono::system_clock::now();
    last_rx_time_ = std::chrono::system_clock::now();
    
    initialized_ = true;
    link_status_ = ACARSLinkStatus::CONNECTING;
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "SYSTEM_INITIALIZED",
            .description = "ACARS system initialized",
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    return StatusCode::SUCCESS;
}

StatusCode ACARSSystemImpl::sendMessage(const ACARSMessage& message) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    if (link_status_ == ACARSLinkStatus::DISCONNECTED ||
        link_status_ == ACARSLinkStatus::ERROR) {
        return StatusCode::NO_CONNECTION;
    }
    
    // Validate message
    if (message.content.length() > MAX_MESSAGE_LENGTH) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    // Add to outbound queue
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        
        if (outbound_queue_.size() >= MAX_MESSAGE_QUEUE_SIZE) {
            // Remove lowest priority message
            std::vector<ACARSMessage> temp_messages;
            while (!outbound_queue_.empty()) {
                temp_messages.push_back(outbound_queue_.front());
                outbound_queue_.pop();
            }
            
            // Sort by priority
            std::sort(temp_messages.begin(), temp_messages.end(),
                [](const ACARSMessage& a, const ACARSMessage& b) {
                    return a.priority < b.priority;
                }
            );
            
            // Remove lowest priority
            temp_messages.pop_back();
            
            // Rebuild queue
            for (const auto& msg : temp_messages) {
                outbound_queue_.push(msg);
            }
        }
        
        // Add message with generated ID if needed
        ACARSMessage queued_message = message;
        if (queued_message.message_id.empty()) {
            queued_message.message_id = generateMessageId();
        }
        queued_message.timestamp = std::chrono::system_clock::now();
        
        outbound_queue_.push(queued_message);
    }
    
    // Notify processing thread
    processing_cv_.notify_one();
    
    return StatusCode::SUCCESS;
}

StatusCode ACARSSystemImpl::receiveMessages(
    std::vector<ACARSMessage>& messages,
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

StatusCode ACARSSystemImpl::updateDownlinkParams(const ACARSDownlinkParams& params) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(params_mutex_);
    current_params_ = params;
    
    return StatusCode::SUCCESS;
}

StatusCode ACARSSystemImpl::getStatus(ACARSStatus& status) const {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    status.link_status = link_status_;
    status.active_mode = active_mode_;
    status.messages_sent = messages_sent_;
    status.messages_received = messages_received_;
    status.messages_failed = messages_failed_;
    
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        status.messages_pending = outbound_queue_.size();
    }
    
    status.last_successful_transmission = last_tx_time_;
    status.last_successful_reception = last_rx_time_;
    
    // Calculate link quality based on success rate
    if (messages_sent_ > 0) {
        status.link_quality = 1.0 - (static_cast<double>(messages_failed_) / 
                                    (messages_sent_ + messages_failed_));
    } else {
        status.link_quality = 1.0;
    }
    
    // Set ground station based on mode
    switch (active_mode_.load()) {
        case ACARSMode::VHF:
            status.current_ground_station = "VHF-GND-001";
            break;
        case ACARSMode::HF:
            status.current_ground_station = "HF-RADIO-001";
            break;
        case ACARSMode::SATCOM:
            status.current_ground_station = "SATCOM-001";
            break;
        default:
            status.current_ground_station = "AUTO-SELECT";
    }
    
    return StatusCode::SUCCESS;
}

StatusCode ACARSSystemImpl::setMessageCallback(
    std::function<void(const ACARSMessage&)> callback
) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    message_callback_ = callback;
    return StatusCode::SUCCESS;
}

StatusCode ACARSSystemImpl::requestReport(ACARSMessageType type) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Generate requested report based on current parameters
    ACARSMessage report;
    
    {
        std::lock_guard<std::mutex> lock(params_mutex_);
        
        switch (type) {
            case ACARSMessageType::POSITION_REPORT:
                report = ACARSReportGenerator::generatePositionReport(
                    current_params_,
                    config_.flight_number
                );
                break;
                
            case ACARSMessageType::ENGINE_DATA:
                report = ACARSReportGenerator::generateEngineReport(
                    current_params_,
                    config_.flight_number
                );
                break;
                
            case ACARSMessageType::FUEL_REPORT:
                report = ACARSReportGenerator::generateFuelReport(
                    current_params_,
                    config_.flight_number
                );
                break;
                
            default:
                return StatusCode::INVALID_PARAMETER;
        }
    }
    
    // Set appropriate destination
    report.destination_address = config_.company_address;
    report.originator_address = config_.aircraft_registration;
    
    return sendMessage(report);
}

StatusCode ACARSSystemImpl::setMode(ACARSMode mode) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    active_mode_ = mode;
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "MODE_CHANGE",
            .description = "ACARS mode changed to " + std::to_string(static_cast<int>(mode)),
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    return StatusCode::SUCCESS;
}

StatusCode ACARSSystemImpl::clearMessageQueue(ACARSPriority priority_threshold) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(queue_mutex_);
    
    std::queue<ACARSMessage> filtered_queue;
    
    while (!outbound_queue_.empty()) {
        ACARSMessage msg = outbound_queue_.front();
        outbound_queue_.pop();
        
        // Keep high priority messages
        if (msg.priority < priority_threshold) {
            filtered_queue.push(msg);
        }
    }
    
    outbound_queue_ = filtered_queue;
    
    return StatusCode::SUCCESS;
}

StatusCode ACARSSystemImpl::setAutomaticReporting(bool enable) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(config_mutex_);
    config_.enable_automatic_reports = enable;
    
    return StatusCode::SUCCESS;
}

StatusCode ACARSSystemImpl::performSelfTest() {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    certification_manager_->logEvent(
        CertificationEvent{
            .timestamp = std::chrono::system_clock::now(),
            .event_type = "SELF_TEST_START",
            .description = "Starting ACARS self test",
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    // Test message creation and encoding
    ACARSMessage test_msg;
    test_msg.type = ACARSMessageType::TEST;
    test_msg.priority = ACARSPriority::LOW;
    test_msg.content = "ACARS SELF TEST";
    test_msg.destination_address = "TEST";
    test_msg.originator_address = config_.aircraft_registration;
    
    std::vector<uint8_t> encoded_data;
    StatusCode status = encodeMessage(test_msg, encoded_data);
    if (status != StatusCode::SUCCESS) {
        return StatusCode::SELF_TEST_FAILED;
    }
    
    // Test decoding
    ACARSMessage decoded_msg;
    status = decodeMessage(encoded_data, decoded_msg);
    if (status != StatusCode::SUCCESS) {
        return StatusCode::SELF_TEST_FAILED;
    }
    
    // Verify encoding/decoding
    if (decoded_msg.content != test_msg.content) {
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
            .description = "ACARS self test completed successfully",
            .severity = EventSeverity::INFO,
            .dal_impact = "B"
        }
    );
    
    return StatusCode::SUCCESS;
}

StatusCode ACARSSystemImpl::getHealthStatus(HealthStatus& status) const {
    status.is_healthy = initialized_ && (link_status_ != ACARSLinkStatus::ERROR);
    status.status_flags = 0;
    
    if (!initialized_) {
        status.status_flags |= 0x01;
    }
    
    if (link_status_ == ACARSLinkStatus::ERROR) {
        status.status_flags |= 0x02;
    }
    
    if (link_status_ == ACARSLinkStatus::DISCONNECTED) {
        status.status_flags |= 0x04;
    }
    
    // Check message queue health
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (outbound_queue_.size() > MAX_MESSAGE_QUEUE_SIZE * 0.8) {
            status.status_flags |= 0x08;
        }
    }
    
    status.sensor_type = SensorType::DATALINK;
    status.last_update = std::chrono::steady_clock::now();
    
    return StatusCode::SUCCESS;
}

void ACARSSystemImpl::processingThreadMain() {
    auto last_link_check = std::chrono::steady_clock::now();
    
    while (processing_active_) {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        
        // Wait for messages or timeout
        processing_cv_.wait_for(lock, MESSAGE_PROCESSING_INTERVAL,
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
        
        // Check link status periodically
        auto now = std::chrono::steady_clock::now();
        if (now - last_link_check > LINK_CHECK_INTERVAL) {
            updateLinkStatus();
            last_link_check = now;
        }
        
        // Generate automatic reports if enabled
        if (config_.enable_automatic_reports && 
            link_status_ == ACARSLinkStatus::CONNECTED) {
            generateAutomaticReports();
        }
    }
}

StatusCode ACARSSystemImpl::processOutboundQueue() {
    std::unique_lock<std::mutex> lock(queue_mutex_);
    
    while (!outbound_queue_.empty() && 
           link_status_ == ACARSLinkStatus::CONNECTED) {
        ACARSMessage msg = outbound_queue_.front();
        lock.unlock();
        
        // Attempt transmission
        StatusCode status = transmitMessage(msg);
        
        lock.lock();
        
        if (status == StatusCode::SUCCESS) {
            outbound_queue_.pop();
            messages_sent_++;
            last_tx_time_ = std::chrono::system_clock::now();
        } else {
            // Increment retry count
            msg.transmission_attempts++;
            
            if (msg.transmission_attempts >= config_.max_retransmissions) {
                // Remove failed message
                outbound_queue_.pop();
                messages_failed_++;
                
                certification_manager_->logEvent(
                    CertificationEvent{
                        .timestamp = std::chrono::system_clock::now(),
                        .event_type = "MESSAGE_FAILED",
                        .description = "Message transmission failed after max retries",
                        .severity = EventSeverity::WARNING,
                        .dal_impact = "B"
                    }
                );
            } else {
                // Update message in queue
                outbound_queue_.pop();
                outbound_queue_.push(msg);
            }
        }
    }
    
    return StatusCode::SUCCESS;
}

StatusCode ACARSSystemImpl::processInboundData() {
    if (!bus_manager_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Read ARINC 429 data
    std::vector<ARINC429Word> words;
    StatusCode status = bus_manager_->readARINC429(1, words, 100);
    
    if (status != StatusCode::SUCCESS || words.empty()) {
        return status;
    }
    
    // Accumulate data into messages
    static std::vector<uint8_t> rx_buffer;
    
    for (const auto& word : words) {
        // Extract data bytes from ARINC word
        uint8_t byte1 = (word.data >> 0) & 0xFF;
        uint8_t byte2 = (word.data >> 8) & 0xFF;
        uint8_t byte3 = (word.data >> 16) & 0xFF;
        
        rx_buffer.push_back(byte1);
        if (byte2) rx_buffer.push_back(byte2);
        if (byte3) rx_buffer.push_back(byte3);
        
        // Check for message delimiter
        if (byte1 == ACARS_ETX || byte2 == ACARS_ETX || byte3 == ACARS_ETX) {
            // Complete message received
            ACARSMessage received_msg;
            status = decodeMessage(rx_buffer, received_msg);
            
            if (status == StatusCode::SUCCESS) {
                // Add to inbound queue
                {
                    std::lock_guard<std::mutex> lock(queue_mutex_);
                    if (inbound_queue_.size() < MAX_MESSAGE_QUEUE_SIZE) {
                        inbound_queue_.push(received_msg);
                    }
                }
                
                messages_received_++;
                last_rx_time_ = std::chrono::system_clock::now();
                
                // Invoke callback if set
                if (message_callback_) {
                    message_callback_(received_msg);
                }
            }
            
            rx_buffer.clear();
        }
    }
    
    // Prevent buffer overflow
    if (rx_buffer.size() > MAX_MESSAGE_LENGTH) {
        rx_buffer.clear();
    }
    
    return StatusCode::SUCCESS;
}

StatusCode ACARSSystemImpl::transmitMessage(const ACARSMessage& message) {
    if (!bus_manager_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Select transmission mode if AUTO
    if (config_.preferred_mode == ACARSMode::AUTO) {
        selectTransmissionMode();
    }
    
    // Encode message
    std::vector<uint8_t> encoded_data;
    StatusCode status = encodeMessage(message, encoded_data);
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Convert to ARINC 429 words
    std::vector<ARINC429Word> words;
    
    for (size_t i = 0; i < encoded_data.size(); i += 3) {
        ARINC429Word word;
        word.label = 0x80; // ACARS data label
        word.data = 0;
        
        // Pack up to 3 bytes per word
        word.data |= encoded_data[i] << 0;
        if (i + 1 < encoded_data.size()) {
            word.data |= encoded_data[i + 1] << 8;
        }
        if (i + 2 < encoded_data.size()) {
            word.data |= encoded_data[i + 2] << 16;
        }
        
        word.sdi = 0;
        word.ssm = ARINC429SSM::NORMAL_OPERATION;
        word.parity = false; // Will be calculated
        
        words.push_back(word);
    }
    
    // Transmit via ARINC 429
    link_status_ = ACARSLinkStatus::TRANSMITTING;
    status = bus_manager_->transmitARINC429(1, words);
    link_status_ = ACARSLinkStatus::CONNECTED;
    
    return status;
}

StatusCode ACARSSystemImpl::selectTransmissionMode() {
    // Simple mode selection logic
    // In production, this would consider signal strength, availability, etc.
    
    std::lock_guard<std::mutex> lock(params_mutex_);
    
    if (current_params_.altitude > 10000) {
        // Prefer SATCOM at high altitude
        active_mode_ = ACARSMode::SATCOM;
    } else if (current_params_.altitude > 5000) {
        // VHF for medium altitude
        active_mode_ = ACARSMode::VHF;
    } else {
        // HF for low altitude or oceanic
        active_mode_ = ACARSMode::HF;
    }
    
    return StatusCode::SUCCESS;
}

void ACARSSystemImpl::generateAutomaticReports() {
    auto now = std::chrono::steady_clock::now();
    
    // Position reports
    if (config_.enable_position_reports &&
        now - last_position_report_ > config_.position_report_interval) {
        
        requestReport(ACARSMessageType::POSITION_REPORT);
        last_position_report_ = now;
    }
    
    // Engine reports
    if (config_.enable_engine_reports &&
        now - last_engine_report_ > config_.engine_report_interval) {
        
        requestReport(ACARSMessageType::ENGINE_DATA);
        last_engine_report_ = now;
    }
}

bool ACARSSystemImpl::validateConfiguration(const ACARSConfiguration& config) const {
    if (config.aircraft_registration.empty()) {
        return false;
    }
    
    if (config.message_timeout.count() <= 0) {
        return false;
    }
    
    if (config.max_retransmissions == 0 || config.max_retransmissions > 10) {
        return false;
    }
    
    return true;
}

std::string ACARSSystemImpl::generateMessageId() const {
    static std::atomic<uint32_t> counter{0};
    
    std::ostringstream oss;
    oss << config_.aircraft_registration << "-";
    oss << std::chrono::system_clock::now().time_since_epoch().count() << "-";
    oss << counter++;
    
    return oss.str();
}

void ACARSSystemImpl::updateLinkStatus() {
    // Check connection based on recent activity
    auto now = std::chrono::system_clock::now();
    auto time_since_rx = now - last_rx_time_;
    auto time_since_tx = now - last_tx_time_;
    
    if (time_since_rx > std::chrono::minutes(5) &&
        time_since_tx > std::chrono::minutes(5)) {
        link_status_ = ACARSLinkStatus::DISCONNECTED;
    } else if (link_status_ == ACARSLinkStatus::DISCONNECTED ||
               link_status_ == ACARSLinkStatus::CONNECTING) {
        link_status_ = ACARSLinkStatus::CONNECTED;
    }
}

StatusCode ACARSSystemImpl::encodeMessage(
    const ACARSMessage& message,
    std::vector<uint8_t>& data
) {
    data.clear();
    
    // Start of message
    data.push_back(ACARS_STX);
    
    // Mode character
    data.push_back('2'); // ACARS mode 2
    
    // Aircraft registration (7 chars)
    std::string reg = message.registration;
    reg.resize(7, ' ');
    data.insert(data.end(), reg.begin(), reg.end());
    
    // Technical acknowledgment
    data.push_back(message.requires_acknowledgment ? 'Y' : 'N');
    
    // Message label (2 chars)
    std::string label;
    switch (message.type) {
        case ACARSMessageType::POSITION_REPORT: label = "PR"; break;
        case ACARSMessageType::ENGINE_DATA: label = "ED"; break;
        case ACARSMessageType::FUEL_REPORT: label = "FR"; break;
        case ACARSMessageType::FREE_TEXT: label = "FT"; break;
        default: label = "XX";
    }
    data.insert(data.end(), label.begin(), label.end());
    
    // Block identifier
    data.push_back('A' + (messages_sent_ % 26));
    
    // Message content
    data.insert(data.end(), message.content.begin(), message.content.end());
    
    // End of message
    data.push_back(ACARS_ETX);
    
    // Add checksum
    uint8_t checksum = 0;
    for (size_t i = 1; i < data.size() - 1; ++i) {
        checksum ^= data[i];
    }
    data.push_back(checksum);
    
    return StatusCode::SUCCESS;
}

StatusCode ACARSSystemImpl::decodeMessage(
    const std::vector<uint8_t>& data,
    ACARSMessage& message
) {
    if (data.size() < 15) { // Minimum ACARS message size
        return StatusCode::INVALID_DATA;
    }
    
    size_t idx = 0;
    
    // Check start of message
    if (data[idx++] != ACARS_STX) {
        return StatusCode::INVALID_DATA;
    }
    
    // Skip mode character
    idx++;
    
    // Extract registration
    message.registration = std::string(data.begin() + idx, data.begin() + idx + 7);
    idx += 7;
    
    // Technical acknowledgment
    message.requires_acknowledgment = (data[idx++] == 'Y');
    
    // Message label
    std::string label(data.begin() + idx, data.begin() + idx + 2);
    idx += 2;
    
    // Determine message type from label
    if (label == "PR") message.type = ACARSMessageType::POSITION_REPORT;
    else if (label == "ED") message.type = ACARSMessageType::ENGINE_DATA;
    else if (label == "FR") message.type = ACARSMessageType::FUEL_REPORT;
    else if (label == "FT") message.type = ACARSMessageType::FREE_TEXT;
    else message.type = ACARSMessageType::FREE_TEXT;
    
    // Skip block identifier
    idx++;
    
    // Extract content until ETX
    auto etx_pos = std::find(data.begin() + idx, data.end(), ACARS_ETX);
    if (etx_pos == data.end()) {
        return StatusCode::INVALID_DATA;
    }
    
    message.content = std::string(data.begin() + idx, etx_pos);
    
    // Verify checksum
    uint8_t checksum = 0;
    for (size_t i = 1; i < etx_pos - data.begin(); ++i) {
        checksum ^= data[i];
    }
    
    if (*(etx_pos + 1) != checksum) {
        return StatusCode::CHECKSUM_ERROR;
    }
    
    // Set additional fields
    message.timestamp = std::chrono::system_clock::now();
    message.priority = ACARSPriority::NORMAL;
    message.raw_data = data;
    
    return StatusCode::SUCCESS;
}

// ACARSMessageBuilder implementation
ACARSMessageBuilder& ACARSMessageBuilder::setType(ACARSMessageType type) {
    message_.type = type;
    return *this;
}

ACARSMessageBuilder& ACARSMessageBuilder::setPriority(ACARSPriority priority) {
    message_.priority = priority;
    return *this;
}

ACARSMessageBuilder& ACARSMessageBuilder::setFlightId(const std::string& flight_id) {
    message_.flight_id = flight_id;
    return *this;
}

ACARSMessageBuilder& ACARSMessageBuilder::setRegistration(const std::string& registration) {
    message_.registration = registration;
    return *this;
}

ACARSMessageBuilder& ACARSMessageBuilder::setDestination(const std::string& address) {
    message_.destination_address = address;
    return *this;
}

ACARSMessageBuilder& ACARSMessageBuilder::setContent(const std::string& content) {
    message_.content = content;
    return *this;
}

ACARSMessageBuilder& ACARSMessageBuilder::addParameter(
    const std::string& key,
    const std::string& value
) {
    parameters_[key] = value;
    return *this;
}

ACARSMessageBuilder& ACARSMessageBuilder::requireAcknowledgment(bool require) {
    message_.requires_acknowledgment = require;
    return *this;
}

ACARSMessage ACARSMessageBuilder::build() const {
    ACARSMessage result = message_;
    
    // Build content from parameters if not set
    if (result.content.empty() && !parameters_.empty()) {
        std::ostringstream oss;
        for (const auto& [key, value] : parameters_) {
            oss << key << "=" << value << ";";
        }
        result.content = oss.str();
    }
    
    return result;
}

// ACARSReportGenerator implementation
ACARSMessage ACARSReportGenerator::generatePositionReport(
    const ACARSDownlinkParams& params,
    const std::string& flight_id
) {
    ACARSMessageBuilder builder;
    
    return builder
        .setType(ACARSMessageType::POSITION_REPORT)
        .setPriority(ACARSPriority::NORMAL)
        .setFlightId(flight_id)
        .addParameter("LAT", std::to_string(params.current_position.getLatitude()))
        .addParameter("LON", std::to_string(params.current_position.getLongitude()))
        .addParameter("ALT", std::to_string(static_cast<int>(params.altitude)))
        .addParameter("HDG", std::to_string(static_cast<int>(params.heading)))
        .addParameter("GS", std::to_string(static_cast<int>(params.groundspeed)))
        .addParameter("WIND", std::to_string(static_cast<int>(params.wind_speed)) + "/" +
                             std::to_string(static_cast<int>(params.wind_direction)))
        .addParameter("OAT", std::to_string(static_cast<int>(params.outside_air_temp)))
        .build();
}

ACARSMessage ACARSReportGenerator::generateEngineReport(
    const ACARSDownlinkParams& params,
    const std::string& flight_id
) {
    ACARSMessageBuilder builder;
    builder.setType(ACARSMessageType::ENGINE_DATA)
           .setPriority(ACARSPriority::NORMAL)
           .setFlightId(flight_id);
    
    // Add engine parameters
    for (size_t i = 0; i < params.engine_n1.size(); ++i) {
        builder.addParameter("N1_" + std::to_string(i + 1), 
                           std::to_string(static_cast<int>(params.engine_n1[i])))
               .addParameter("N2_" + std::to_string(i + 1),
                           std::to_string(static_cast<int>(params.engine_n2[i])))
               .addParameter("EGT_" + std::to_string(i + 1),
                           std::to_string(static_cast<int>(params.engine_egt[i])))
               .addParameter("FF_" + std::to_string(i + 1),
                           std::to_string(static_cast<int>(params.engine_fuel_flow[i])));
    }
    
    return builder.build();
}

ACARSMessage ACARSReportGenerator::generateFuelReport(
    const ACARSDownlinkParams& params,
    const std::string& flight_id
) {
    return ACARSMessageBuilder()
        .setType(ACARSMessageType::FUEL_REPORT)
        .setPriority(ACARSPriority::NORMAL)
        .setFlightId(flight_id)
        .addParameter("FOB", std::to_string(static_cast<int>(params.total_fuel_remaining)))
        .addParameter("USED", std::to_string(static_cast<int>(params.fuel_used)))
        .build();
}

ACARSMessage ACARSReportGenerator::generateOOOIReport(
    const std::string& event,
    const std::chrono::system_clock::time_point& time,
    const std::string& flight_id
) {
    auto time_t = std::chrono::system_clock::to_time_t(time);
    std::ostringstream time_str;
    time_str << std::put_time(std::gmtime(&time_t), "%H%M");
    
    return ACARSMessageBuilder()
        .setType(ACARSMessageType::OOOI)
        .setPriority(ACARSPriority::HIGH)
        .setFlightId(flight_id)
        .addParameter("EVENT", event)
        .addParameter("TIME", time_str.str())
        .build();
}

ACARSMessage ACARSReportGenerator::generateMaintenanceReport(
    const std::map<std::string, std::string>& fault_codes,
    const std::string& flight_id
) {
    ACARSMessageBuilder builder;
    builder.setType(ACARSMessageType::MAINTENANCE_DATA)
           .setPriority(ACARSPriority::NORMAL)
           .setFlightId(flight_id);
    
    for (const auto& [system, code] : fault_codes) {
        builder.addParameter(system, code);
    }
    
    return builder.build();
}

// Factory implementation
std::unique_ptr<ACARSInterface> ACARSFactory::createInterface(
    const std::string& interface_type
) {
    if (interface_type == "ARINC" || interface_type == "STANDARD") {
        return std::make_unique<ACARSSystemImpl>();
    }
    
    return nullptr;
}

ACARSMessageBuilder ACARSFactory::createMessageBuilder() {
    return ACARSMessageBuilder();
}

} // namespace datalink
} // namespace autopilot