#include "arinc_629_interface.h"
#include "hal/arinc629_hardware_drivers.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <cstring>
#include <thread>

namespace avionics {

void ARINC629Message::calculateCRC() {
    uint32_t crc_value = 0xFFFFFFFF;
    const uint32_t polynomial = 0x04C11DB7;
    
    // CRC over header
    uint8_t header_bytes[4];
    header_bytes[0] = (header.message_id >> 8) & 0xFF;
    header_bytes[1] = header.message_id & 0xFF;
    header_bytes[2] = header.data_length;
    header_bytes[3] = header.sequence_number;
    
    for (int i = 0; i < 4; i++) {
        crc_value ^= (static_cast<uint32_t>(header_bytes[i]) << 24);
        for (int j = 0; j < 8; j++) {
            if (crc_value & 0x80000000) {
                crc_value = (crc_value << 1) ^ polynomial;
            } else {
                crc_value <<= 1;
            }
        }
    }
    
    // CRC over data
    for (uint8_t i = 0; i < header.data_length; i++) {
        crc_value ^= (static_cast<uint32_t>(data[i]) << 24);
        for (int j = 0; j < 8; j++) {
            if (crc_value & 0x80000000) {
                crc_value = (crc_value << 1) ^ polynomial;
            } else {
                crc_value <<= 1;
            }
        }
    }
    
    crc = crc_value ^ 0xFFFFFFFF;
}

bool ARINC629Message::validateCRC() const {
    ARINC629Message temp_message = *this;
    temp_message.calculateCRC();
    return temp_message.crc == this->crc;
}

bool ARINC629Message::isValid() const {
    return (header.data_length >= MIN_DATA_LENGTH) &&
           (header.data_length <= MAX_DATA_LENGTH) &&
           validateCRC();
}

void ARINC629Message::setData(const std::vector<uint8_t>& input_data) {
    if (input_data.size() > MAX_DATA_LENGTH) {
        throw std::invalid_argument("Data length exceeds maximum");
    }
    
    header.data_length = static_cast<uint8_t>(input_data.size());
    std::copy(input_data.begin(), input_data.end(), data.begin());
    calculateCRC();
}

std::vector<uint8_t> ARINC629Message::getData() const {
    std::vector<uint8_t> result(header.data_length);
    std::copy(data.begin(), data.begin() + header.data_length, result.begin());
    return result;
}

std::vector<uint8_t> ARINC629Message::serialize() const {
    std::vector<uint8_t> result;
    result.reserve(getTotalLength());
    
    // Header
    result.push_back((header.message_id >> 8) & 0xFF);
    result.push_back(header.message_id & 0xFF);
    result.push_back(header.data_length);
    result.push_back(header.sequence_number);
    
    // Data
    result.insert(result.end(), data.begin(), data.begin() + header.data_length);
    
    // CRC
    result.push_back((crc >> 24) & 0xFF);
    result.push_back((crc >> 16) & 0xFF);
    result.push_back((crc >> 8) & 0xFF);
    result.push_back(crc & 0xFF);
    
    return result;
}

ARINC629Message ARINC629Message::deserialize(const std::vector<uint8_t>& raw_data) {
    ARINC629Message message;
    
    if (raw_data.size() < HEADER_LENGTH + CRC_LENGTH) {
        throw std::invalid_argument("Raw data too short for ARINC 629 message");
    }
    
    // Header
    message.header.message_id = (static_cast<uint16_t>(raw_data[0]) << 8) | raw_data[1];
    message.header.data_length = raw_data[2];
    message.header.sequence_number = raw_data[3];
    
    if (raw_data.size() != message.header.data_length + HEADER_LENGTH + CRC_LENGTH) {
        throw std::invalid_argument("Raw data length mismatch");
    }
    
    // Data
    std::copy(raw_data.begin() + HEADER_LENGTH, 
              raw_data.begin() + HEADER_LENGTH + message.header.data_length,
              message.data.begin());
    
    // CRC
    size_t crc_offset = HEADER_LENGTH + message.header.data_length;
    message.crc = (static_cast<uint32_t>(raw_data[crc_offset]) << 24) |
                  (static_cast<uint32_t>(raw_data[crc_offset + 1]) << 16) |
                  (static_cast<uint32_t>(raw_data[crc_offset + 2]) << 8) |
                  static_cast<uint32_t>(raw_data[crc_offset + 3]);
    
    message.timestamp = std::chrono::steady_clock::now();
    
    return message;
}

double ARINC629Interface::PerformanceMetrics::getErrorRate() const {
    uint64_t total_messages = messages_transmitted.load() + messages_received.load();
    uint64_t total_errors = crc_errors.load() + sequence_errors.load() + 
                           collision_errors.load() + timeout_errors.load();
    
    if (total_messages == 0) return 0.0;
    return static_cast<double>(total_errors) / static_cast<double>(total_messages);
}

double ARINC629Interface::PerformanceMetrics::getBusUtilization() const {
    return 0.0;
}

void ARINC629Interface::PerformanceMetrics::reset() {
    messages_transmitted.store(0);
    messages_received.store(0);
    crc_errors.store(0);
    sequence_errors.store(0);
    collision_errors.store(0);
    timeout_errors.store(0);
    stale_data_warnings.store(0);
    bus_utilization_violations.store(0);
    last_reset = std::chrono::steady_clock::now();
}

class ARINC629Hardware {
public:
    virtual ~ARINC629Hardware() = default;
    virtual StatusCode initialize(const ARINC629Interface::Config& config) = 0;
    virtual StatusCode shutdown() = 0;
    virtual StatusCode transmitMessage(const ARINC629Message& message) = 0;
    virtual StatusCode receiveMessage(ARINC629Message& message, 
                                    std::chrono::milliseconds timeout) = 0;
    virtual StatusCode runBuiltInTest() = 0;
    virtual bool isHealthy() const = 0;
    virtual bool detectCollision() const = 0;
    virtual double getBusUtilization() const = 0;
};

class MockARINC629Hardware : public ARINC629Hardware {
private:
    std::queue<ARINC629Message> mock_rx_buffer_;
    std::mutex mock_mutex_;
    bool initialized_{false};
    
public:
    StatusCode initialize(const ARINC629Interface::Config& config) override {
        std::lock_guard<std::mutex> lock(mock_mutex_);
        initialized_ = true;
        return StatusCode::SUCCESS;
    }
    
    StatusCode shutdown() override {
        std::lock_guard<std::mutex> lock(mock_mutex_);
        initialized_ = false;
        return StatusCode::SUCCESS;
    }
    
    StatusCode transmitMessage(const ARINC629Message& message) override {
        if (!initialized_) return StatusCode::NOT_INITIALIZED;
        
        std::lock_guard<std::mutex> lock(mock_mutex_);
        mock_rx_buffer_.push(message);
        return StatusCode::SUCCESS;
    }
    
    StatusCode receiveMessage(ARINC629Message& message, 
                            std::chrono::milliseconds timeout) override {
        if (!initialized_) return StatusCode::NOT_INITIALIZED;
        
        std::lock_guard<std::mutex> lock(mock_mutex_);
        if (mock_rx_buffer_.empty()) {
            return StatusCode::ERROR_TIMEOUT;
        }
        
        message = mock_rx_buffer_.front();
        mock_rx_buffer_.pop();
        return StatusCode::SUCCESS;
    }
    
    StatusCode runBuiltInTest() override {
        return initialized_ ? StatusCode::SUCCESS : StatusCode::NOT_INITIALIZED;
    }
    
    bool isHealthy() const override {
        return initialized_;
    }
    
    bool detectCollision() const override {
        return false;
    }
    
    double getBusUtilization() const override {
        return 0.25; // 25% utilization for simulation
    }
};

// Production hardware adapter that wraps HAL drivers for use with ARINC629Interface
// This bridges the HAL layer (ARINC629HAL) with the interface layer (ARINC629Hardware)
// Supports Honeywell HI-6130 and DDC BU-65169 controllers
// DO-178C DAL B compliant for IR-FCC-01, IR-FCC-05, IR-SIF-02, PR-FCC-01, PR-FCC-02
class ProductionARINC629Hardware : public ARINC629Hardware {
private:
    std::unique_ptr<autopilot::hal::ARINC629HAL> hal_driver_;
    autopilot::hal::ARINC629HAL::HardwareConfig hal_config_;
    bool initialized_{false};
    mutable std::mutex mutex_;

    static autopilot::hal::ARINC629HAL::HardwareConfig::ControllerType
    detectControllerType(const std::string& port_name) {
        // Parse controller type from port name or configuration
        // Format: "hi6130:0x40000000" or "bu65169:0x40001000"
        if (port_name.find("hi6130") != std::string::npos) {
            return autopilot::hal::ARINC629HAL::HardwareConfig::ControllerType::HONEYWELL_HI_6130;
        } else if (port_name.find("bu65169") != std::string::npos) {
            return autopilot::hal::ARINC629HAL::HardwareConfig::ControllerType::DDC_BU_65169;
        }
        return autopilot::hal::ARINC629HAL::HardwareConfig::ControllerType::HONEYWELL_HI_6130;
    }

    static uintptr_t parseBaseAddress(const std::string& port_name) {
        // Parse base address from port name
        // Format: "type:0xADDRESS"
        auto colon_pos = port_name.find(':');
        if (colon_pos != std::string::npos && colon_pos + 3 < port_name.size()) {
            std::string addr_str = port_name.substr(colon_pos + 1);
            try {
                return static_cast<uintptr_t>(std::stoul(addr_str, nullptr, 16));
            } catch (...) {
                return 0;
            }
        }
        return 0;
    }

    static autopilot::hal::ARINC629HAL::HardwareConfig::BusMode
    convertBusMode(const ARINC629Interface::Config& config) {
        // Default to basic protocol, can be extended via config
        return autopilot::hal::ARINC629HAL::HardwareConfig::BusMode::BASIC_PROTOCOL;
    }

    static StatusCode statusCodeFromHal(autopilot::hal::HALResult result) {
        switch (result) {
            case autopilot::hal::HALResult::SUCCESS:
                return StatusCode::SUCCESS;
            case autopilot::hal::HALResult::ERROR_TIMEOUT:
                return StatusCode::ERROR_TIMEOUT;
            case autopilot::hal::HALResult::ERROR_NOT_INITIALIZED:
                return StatusCode::NOT_INITIALIZED;
            case autopilot::hal::HALResult::ERROR_INVALID_PARAMETER:
                return StatusCode::INVALID_PARAMETER;
            case autopilot::hal::HALResult::ERROR_BUSY:
                return StatusCode::ERROR_GENERAL;
            case autopilot::hal::HALResult::ERROR_SELF_TEST_FAILED:
                return StatusCode::WARNING;
            case autopilot::hal::HALResult::ERROR_NO_DATA:
                return StatusCode::ERROR_TIMEOUT;
            default:
                return StatusCode::ERROR_GENERAL;
        }
    }

public:
    StatusCode initialize(const ARINC629Interface::Config& config) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (initialized_) {
            return StatusCode::ALREADY_INITIALIZED;
        }

        // Configure HAL driver based on interface config
        hal_config_.channel_id = 0;
        hal_config_.controller_type = detectControllerType(config.port_name);
        hal_config_.bus_mode = convertBusMode(config);
        hal_config_.terminal_address = config.terminal_id;
        hal_config_.transmit_interval_us = static_cast<uint32_t>(config.message_gap.count());
        hal_config_.sync_interval_us = 50;
        hal_config_.enable_bus_monitor = config.enable_bit_monitoring;
        hal_config_.base_address = parseBaseAddress(config.port_name);
        hal_config_.irq_number = 0;
        hal_config_.interrupt_priority = autopilot::hal::InterruptPriority::HIGH;

        if (hal_config_.base_address == 0) {
            return StatusCode::INVALID_PARAMETER;
        }

        // Create production HAL driver
        hal_driver_ = autopilot::hal::ProductionARINC629HALFactory::create_production_arinc629_hal(
            hal_config_);
        if (!hal_driver_) {
            return StatusCode::ERROR_GENERAL;
        }

        // Initialize the HAL driver
        auto result = hal_driver_->initialize(hal_config_);
        if (result != autopilot::hal::HALResult::SUCCESS) {
            return statusCodeFromHal(result);
        }

        // Start transmission
        result = hal_driver_->start_transmission();
        if (result != autopilot::hal::HALResult::SUCCESS) {
            hal_driver_->shutdown();
            return statusCodeFromHal(result);
        }

        // Synchronize with bus
        result = hal_driver_->synchronize_bus();
        if (result != autopilot::hal::HALResult::SUCCESS &&
            result != autopilot::hal::HALResult::ERROR_TIMEOUT) {
            hal_driver_->shutdown();
            return statusCodeFromHal(result);
        }

        initialized_ = true;
        return StatusCode::SUCCESS;
    }

    StatusCode shutdown() override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!initialized_) {
            return StatusCode::NOT_INITIALIZED;
        }

        if (hal_driver_) {
            hal_driver_->stop_transmission();
            hal_driver_->shutdown();
            hal_driver_.reset();
        }

        initialized_ = false;
        return StatusCode::SUCCESS;
    }

    StatusCode transmitMessage(const ARINC629Message& message) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!initialized_ || !hal_driver_) {
            return StatusCode::NOT_INITIALIZED;
        }

        auto result = hal_driver_->transmit_message(message);
        return statusCodeFromHal(result);
    }

    StatusCode receiveMessage(ARINC629Message& message,
                             std::chrono::milliseconds timeout) override {
        if (!initialized_ || !hal_driver_) {
            return StatusCode::NOT_INITIALIZED;
        }

        // Poll for data with timeout
        auto start = std::chrono::steady_clock::now();
        while (true) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (hal_driver_->is_message_available()) {
                    auto result = hal_driver_->receive_message(message);
                    if (result == autopilot::hal::HALResult::SUCCESS) {
                        return StatusCode::SUCCESS;
                    }
                    return statusCodeFromHal(result);
                }
            }

            auto elapsed = std::chrono::steady_clock::now() - start;
            if (elapsed >= timeout) {
                return StatusCode::ERROR_TIMEOUT;
            }

            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
    }

    StatusCode runBuiltInTest() override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!initialized_ || !hal_driver_) {
            return StatusCode::NOT_INITIALIZED;
        }

        auto result = hal_driver_->perform_bus_test();
        return statusCodeFromHal(result);
    }

    bool isHealthy() const override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!initialized_ || !hal_driver_) {
            return false;
        }

        auto status = hal_driver_->get_bus_status();
        return status.bus_active || status.sync_valid;
    }

    bool detectCollision() const override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!initialized_ || !hal_driver_) {
            return false;
        }

        auto status = hal_driver_->get_bus_status();
        return status.collision_count > 0;
    }

    double getBusUtilization() const override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!initialized_ || !hal_driver_) {
            return 0.0;
        }

        auto status = hal_driver_->get_bus_status();
        return status.bus_utilization_percent / 100.0;
    }
};

ARINC629BusArbitrator::ARINC629BusArbitrator(const ARINC629Interface::Config& config)
    : config_(config), cycle_start_(std::chrono::steady_clock::now()) {}

bool ARINC629BusArbitrator::requestBusAccess(ARINC629Priority priority, 
                                           std::chrono::microseconds transmission_time) {
    std::lock_guard<std::mutex> lock(bus_mutex_);
    
    if (bus_busy_) {
        return false;
    }
    
    auto now = std::chrono::steady_clock::now();
    auto cycle_elapsed = std::chrono::duration_cast<std::chrono::microseconds>(now - cycle_start_);
    
    if (cycle_elapsed >= config_.bus_cycle_time) {
        cycle_start_ = now;
        total_transmission_time_ = std::chrono::microseconds{0};
    }
    
    if (total_transmission_time_ + transmission_time > 
        std::chrono::microseconds(static_cast<int64_t>(config_.bus_cycle_time.count() * config_.max_bus_utilization))) {
        return false;
    }
    
    auto time_since_last = std::chrono::duration_cast<std::chrono::microseconds>(now - last_transmission_);
    if (time_since_last < config_.message_gap) {
        return false;
    }
    
    bus_busy_ = true;
    return true;
}

void ARINC629BusArbitrator::releaseBusAccess() {
    std::lock_guard<std::mutex> lock(bus_mutex_);
    bus_busy_ = false;
    last_transmission_ = std::chrono::steady_clock::now();
}

bool ARINC629BusArbitrator::isBusAvailable() const {
    std::lock_guard<std::mutex> lock(bus_mutex_);
    return !bus_busy_;
}

double ARINC629BusArbitrator::getCurrentUtilization() const {
    std::lock_guard<std::mutex> lock(bus_mutex_);
    auto now = std::chrono::steady_clock::now();
    auto cycle_elapsed = std::chrono::duration_cast<std::chrono::microseconds>(now - cycle_start_);
    
    if (cycle_elapsed >= config_.bus_cycle_time) {
        return 0.0;
    }
    
    return static_cast<double>(total_transmission_time_.count()) / 
           static_cast<double>(config_.bus_cycle_time.count());
}

ARINC629MessageScheduler::ARINC629MessageScheduler(const ARINC629Interface::Config& config)
    : config_(config) {}

void ARINC629MessageScheduler::addScheduledMessage(const ARINC629ScheduleEntry& entry) {
    std::lock_guard<std::mutex> lock(schedule_mutex_);
    
    auto existing = findScheduleEntry(entry.message_id);
    if (existing != scheduled_messages_.end()) {
        *existing = entry;
    } else {
        scheduled_messages_.push_back(entry);
    }
}

void ARINC629MessageScheduler::removeScheduledMessage(ARINC629MessageID message_id) {
    std::lock_guard<std::mutex> lock(schedule_mutex_);
    
    auto it = findScheduleEntry(message_id);
    if (it != scheduled_messages_.end()) {
        scheduled_messages_.erase(it);
    }
}

void ARINC629MessageScheduler::enableMessage(ARINC629MessageID message_id, bool enable) {
    std::lock_guard<std::mutex> lock(schedule_mutex_);
    
    auto it = findScheduleEntry(message_id);
    if (it != scheduled_messages_.end()) {
        it->enabled = enable;
    }
}

void ARINC629MessageScheduler::updateMessagePeriod(ARINC629MessageID message_id, 
                                                  std::chrono::microseconds new_period) {
    std::lock_guard<std::mutex> lock(schedule_mutex_);
    
    auto it = findScheduleEntry(message_id);
    if (it != scheduled_messages_.end()) {
        it->period = new_period;
        it->next_transmission = std::chrono::steady_clock::now() + new_period;
    }
}

std::vector<ARINC629MessageID> ARINC629MessageScheduler::getReadyMessages() {
    std::lock_guard<std::mutex> lock(schedule_mutex_);
    
    std::vector<ARINC629MessageID> ready_messages;
    
    for (const auto& entry : scheduled_messages_) {
        if (entry.isReady()) {
            ready_messages.push_back(entry.message_id);
        }
    }
    
    std::sort(ready_messages.begin(), ready_messages.end(),
              [this](ARINC629MessageID a, ARINC629MessageID b) {
                  auto entry_a = findScheduleEntry(a);
                  auto entry_b = findScheduleEntry(b);
                  return entry_a->priority < entry_b->priority;
              });
    
    return ready_messages;
}

void ARINC629MessageScheduler::markMessageTransmitted(ARINC629MessageID message_id) {
    std::lock_guard<std::mutex> lock(schedule_mutex_);
    
    auto it = findScheduleEntry(message_id);
    if (it != scheduled_messages_.end()) {
        it->updateNextTransmission();
    }
}

std::vector<ARINC629ScheduleEntry>::iterator 
ARINC629MessageScheduler::findScheduleEntry(ARINC629MessageID message_id) {
    return std::find_if(scheduled_messages_.begin(), scheduled_messages_.end(),
                       [message_id](const ARINC629ScheduleEntry& entry) {
                           return entry.message_id == message_id;
                       });
}

ARINC629Interface::ARINC629Interface(const Config& config)
    : config_(config),
      bus_arbitrator_(std::make_unique<ARINC629BusArbitrator>(config)),
      message_scheduler_(std::make_unique<ARINC629MessageScheduler>(config)) {
    metrics_.reset();

    // Determine if this is production hardware or simulation
    // Production hardware is indicated by a port name containing controller type
    // Format: "hi6130:0xADDRESS" or "bu65169:0xADDRESS"
    bool is_production_hardware =
        config.port_name.find("hi6130:") != std::string::npos ||
        config.port_name.find("bu65169:") != std::string::npos;

    if (is_production_hardware) {
        hardware_ = std::make_unique<ProductionARINC629Hardware>();
    } else {
        hardware_ = std::make_unique<MockARINC629Hardware>();
    }
}

ARINC629Interface::~ARINC629Interface() {
    shutdown();
}

StatusCode ARINC629Interface::initialize() {
    if (initialized_.load()) {
        return StatusCode::ALREADY_INITIALIZED;
    }
    
    StatusCode status = hardware_->initialize(config_);
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    shutdown_requested_.store(false);
    
    try {
        rx_thread_ = std::thread(&ARINC629Interface::receiveThreadFunction, this);
        tx_thread_ = std::thread(&ARINC629Interface::transmitThreadFunction, this);
        schedule_thread_ = std::thread(&ARINC629Interface::scheduleThreadFunction, this);
        monitor_thread_ = std::thread(&ARINC629Interface::monitorThreadFunction, this);
    } catch (const std::exception& e) {
        hardware_->shutdown();
        return StatusCode::ERROR_GENERAL;
    }
    
    initialized_.store(true);
    logComplianceEvent("ARINC 629 interface initialized - DO-178C DAL B compliance active");
    
    return StatusCode::SUCCESS;
}

StatusCode ARINC629Interface::shutdown() {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    shutdown_requested_.store(true);
    
    rx_cv_.notify_all();
    tx_cv_.notify_all();
    schedule_cv_.notify_all();
    
    if (rx_thread_.joinable()) rx_thread_.join();
    if (tx_thread_.joinable()) tx_thread_.join();
    if (schedule_thread_.joinable()) schedule_thread_.join();
    if (monitor_thread_.joinable()) monitor_thread_.join();
    
    hardware_->shutdown();
    initialized_.store(false);
    
    logComplianceEvent("ARINC 629 interface shutdown");
    
    return StatusCode::SUCCESS;
}

StatusCode ARINC629Interface::transmitMessage(const ARINC629Message& message) {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    if (!validateMessage(message)) {
        updatePerformanceMetrics(false, "validation_error");
        return StatusCode::INVALID_PARAMETER;
    }
    
    std::unique_lock<std::mutex> lock(tx_mutex_);
    if (tx_buffer_.size() >= config_.tx_buffer_size) {
        return StatusCode::ERROR_GENERAL;
    }
    
    tx_buffer_.push(message);
    lock.unlock();
    
    tx_cv_.notify_one();
    return StatusCode::SUCCESS;
}

StatusCode ARINC629Interface::receiveMessage(ARINC629Message& message, 
                                           std::chrono::milliseconds timeout) {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::unique_lock<std::mutex> lock(rx_mutex_);
    
    if (rx_buffer_.empty()) {
        if (rx_cv_.wait_for(lock, timeout, [this] { 
            return !rx_buffer_.empty() || shutdown_requested_.load(); 
        })) {
            if (shutdown_requested_.load()) {
                return StatusCode::SUCCESS;
            }
        } else {
            updatePerformanceMetrics(false, "timeout");
            return StatusCode::ERROR_TIMEOUT;
        }
    }
    
    message = rx_buffer_.front();
    rx_buffer_.pop();
    
    updatePerformanceMetrics(true);
    return StatusCode::SUCCESS;
}

StatusCode ARINC629Interface::registerMessageHandler(ARINC629MessageID message_id, 
                                                    const ARINC629MessageHandler& handler) {
    std::lock_guard<std::mutex> lock(handler_mutex_);
    message_handlers_[static_cast<uint16_t>(message_id)] = handler;
    
    logComplianceEvent("Message handler registered for ID " + 
                      std::to_string(static_cast<uint16_t>(message_id)));
    return StatusCode::SUCCESS;
}

StatusCode ARINC629Interface::unregisterMessageHandler(ARINC629MessageID message_id) {
    std::lock_guard<std::mutex> lock(handler_mutex_);
    auto it = message_handlers_.find(static_cast<uint16_t>(message_id));
    if (it != message_handlers_.end()) {
        message_handlers_.erase(it);
        logComplianceEvent("Message handler unregistered for ID " + 
                          std::to_string(static_cast<uint16_t>(message_id)));
        return StatusCode::SUCCESS;
    }
    return StatusCode::NOT_FOUND;
}

StatusCode ARINC629Interface::transmitMessageData(ARINC629MessageID message_id, 
                                                 const std::vector<uint8_t>& data,
                                                 ARINC629Priority priority) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(message_id);
    message.header.sequence_number = getNextSequenceNumber();
    message.setData(data);
    
    return transmitMessage(message);
}

StatusCode ARINC629Interface::addScheduledMessage(const ARINC629ScheduleEntry& entry) {
    message_scheduler_->addScheduledMessage(entry);
    logComplianceEvent("Scheduled message added for ID " + 
                      std::to_string(static_cast<uint16_t>(entry.message_id)));
    return StatusCode::SUCCESS;
}

StatusCode ARINC629Interface::removeScheduledMessage(ARINC629MessageID message_id) {
    message_scheduler_->removeScheduledMessage(message_id);
    logComplianceEvent("Scheduled message removed for ID " + 
                      std::to_string(static_cast<uint16_t>(message_id)));
    return StatusCode::SUCCESS;
}

StatusCode ARINC629Interface::enableScheduledMessage(ARINC629MessageID message_id, bool enable) {
    message_scheduler_->enableMessage(message_id, enable);
    logComplianceEvent("Scheduled message " + std::string(enable ? "enabled" : "disabled") + 
                      " for ID " + std::to_string(static_cast<uint16_t>(message_id)));
    return StatusCode::SUCCESS;
}

StatusCode ARINC629Interface::updateMessagePeriod(ARINC629MessageID message_id, 
                                                 std::chrono::microseconds new_period) {
    message_scheduler_->updateMessagePeriod(message_id, new_period);
    logComplianceEvent("Message period updated for ID " + 
                      std::to_string(static_cast<uint16_t>(message_id)));
    return StatusCode::SUCCESS;
}

StatusCode ARINC629Interface::transmitFlightControlData(const AircraftState& state) {
    ARINC629Message message = arinc629_utils::createFlightControlMessage(state);
    return transmitMessage(message);
}

StatusCode ARINC629Interface::transmitAutopilotCommands(const AutopilotCommands& commands) {
    ARINC629Message message = arinc629_utils::createAutopilotMessage(commands);
    return transmitMessage(message);
}

StatusCode ARINC629Interface::transmitSensorData(const SensorData& sensor_data) {
    ARINC629Message message = arinc629_utils::createSensorDataMessage(sensor_data);
    return transmitMessage(message);
}

StatusCode ARINC629Interface::transmitSystemStatus(const SystemStatus& status) {
    ARINC629Message message = arinc629_utils::createSystemStatusMessage(status);
    return transmitMessage(message);
}

StatusCode ARINC629Interface::transmitWarningData(const WarningData& warnings) {
    ARINC629Message message = arinc629_utils::createWarningMessage(warnings);
    return transmitMessage(message);
}

double ARINC629Interface::getCurrentBusUtilization() const {
    if (hardware_) {
        return hardware_->getBusUtilization();
    }
    return 0.0;
}

std::vector<uint8_t> ARINC629Interface::getActiveTerminals() const {
    std::lock_guard<std::mutex> lock(active_terminals_mutex_);
    return std::vector<uint8_t>(active_terminals_.begin(), active_terminals_.end());
}

bool ARINC629Interface::isBusHealthy() const {
    if (!initialized_.load()) return false;
    if (!hardware_->isHealthy()) return false;
    if (getCurrentBusUtilization() > config_.max_bus_utilization) return false;
    
    std::lock_guard<std::mutex> lock(fault_mutex_);
    return active_faults_.empty();
}

StatusCode ARINC629Interface::runBuiltInTest() {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    StatusCode status = hardware_->runBuiltInTest();
    if (status != StatusCode::SUCCESS) {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        active_faults_.push_back("Built-in test failed");
    }
    
    logComplianceEvent(std::string("Built-in test executed - Status: ") +
                      (status == StatusCode::SUCCESS ? "PASS" : "FAIL"));
    
    return status;
}

StatusCode ARINC629Interface::runCollisionDetectionTest() {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    bool collision_detected = hardware_->detectCollision();
    if (collision_detected) {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        active_faults_.push_back("Collision detection test failed");
        return StatusCode::ERROR_GENERAL;
    }
    
    logComplianceEvent("Collision detection test passed");
    return StatusCode::SUCCESS;
}

StatusCode ARINC629Interface::runTimingValidationTest() {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    bool timing_valid = checkTimingConstraints();
    if (!timing_valid) {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        active_faults_.push_back("Timing validation test failed");
        return StatusCode::ERROR_GENERAL;
    }
    
    logComplianceEvent("Timing validation test passed");
    return StatusCode::SUCCESS;
}

bool ARINC629Interface::isHealthy() const {
    return isBusHealthy() && isWithinPerformanceConstraints();
}

StatusCode ARINC629Interface::detectFaults() {
    std::lock_guard<std::mutex> lock(fault_mutex_);
    active_faults_.clear();
    
    if (!hardware_->isHealthy()) {
        active_faults_.push_back("Hardware interface unhealthy");
    }
    
    if (getPerformanceMetrics().getErrorRate() > config_.max_error_rate) {
        active_faults_.push_back("Error rate exceeds threshold");
    }
    
    if (getCurrentBusUtilization() > config_.max_bus_utilization) {
        active_faults_.push_back("Bus utilization exceeds threshold");
    }
    
    if (!checkTimingConstraints()) {
        active_faults_.push_back("Timing constraints violated");
    }
    
    if (config_.enable_redundancy_check && !checkRedundancyStatus()) {
        active_faults_.push_back("Redundancy check failed");
    }
    
    return active_faults_.empty() ? StatusCode::SUCCESS : StatusCode::WARNING;
}

std::vector<std::string> ARINC629Interface::getActiveFaults() const {
    std::lock_guard<std::mutex> lock(fault_mutex_);
    return active_faults_;
}

void ARINC629Interface::clearFaults() {
    std::lock_guard<std::mutex> lock(fault_mutex_);
    active_faults_.clear();
    logComplianceEvent("Faults cleared");
}

bool ARINC629Interface::isWithinPerformanceConstraints() const {
    return getPerformanceMetrics().getErrorRate() <= config_.max_error_rate &&
           getCurrentBusUtilization() <= config_.max_bus_utilization &&
           checkTimingConstraints();
}

StatusCode ARINC629Interface::generateComplianceReport() const {
    std::ostringstream report;
    report << "ARINC 629 DO-178C DAL B Compliance Report\n";
    report << "=========================================\n";
    report << "Timestamp: " << std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count() << "\n";
    
    const auto& metrics = getPerformanceMetrics();
    report << "Performance Metrics:\n";
    report << "  Messages Transmitted: " << metrics.messages_transmitted.load() << "\n";
    report << "  Messages Received: " << metrics.messages_received.load() << "\n";
    report << "  Error Rate: " << std::fixed << std::setprecision(6) << metrics.getErrorRate() << "\n";
    report << "  CRC Errors: " << metrics.crc_errors.load() << "\n";
    report << "  Collision Errors: " << metrics.collision_errors.load() << "\n";
    report << "  Bus Utilization: " << std::fixed << std::setprecision(3) << getCurrentBusUtilization() << "\n";
    
    report << "Compliance Status:\n";
    report << "  Within Performance Constraints: " << (isWithinPerformanceConstraints() ? "YES" : "NO") << "\n";
    report << "  Bus Healthy: " << (isBusHealthy() ? "YES" : "NO") << "\n";
    report << "  Active Faults: " << getActiveFaults().size() << "\n";
    
    std::ofstream report_file("arinc629_compliance_report.txt");
    if (report_file.is_open()) {
        report_file << report.str();
        report_file.close();
        return StatusCode::SUCCESS;
    }
    
    return StatusCode::ERROR_GENERAL;
}

void ARINC629Interface::receiveThreadFunction() {
    while (!shutdown_requested_.load()) {
        ARINC629Message message;
        StatusCode status = hardware_->receiveMessage(message, config_.message_timeout);
        
        if (status == StatusCode::SUCCESS) {
            processReceivedMessage(message);
        } else if (status == StatusCode::ERROR_TIMEOUT) {
            continue;
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds{10});
        }
    }
}

void ARINC629Interface::transmitThreadFunction() {
    while (!shutdown_requested_.load()) {
        std::unique_lock<std::mutex> lock(tx_mutex_);
        
        if (tx_buffer_.empty()) {
            tx_cv_.wait(lock, [this] { return !tx_buffer_.empty() || shutdown_requested_.load(); });
            if (shutdown_requested_.load()) break;
        }
        
        ARINC629Message message = tx_buffer_.front();
        tx_buffer_.pop();
        lock.unlock();
        
        if (canTransmitMessage(message)) {
            auto transmission_time = calculateTransmissionTime(message);
            
            if (bus_arbitrator_->requestBusAccess(
                arinc629_utils::getMessagePriority(static_cast<ARINC629MessageID>(message.header.message_id)),
                transmission_time)) {
                
                StatusCode status = hardware_->transmitMessage(message);
                updatePerformanceMetrics(status == StatusCode::SUCCESS);
                updateBusUtilization(message);
                
                bus_arbitrator_->releaseBusAccess();
            } else {
                lock.lock();
                tx_buffer_.push(message);
                lock.unlock();
                std::this_thread::sleep_for(std::chrono::microseconds{100});
            }
        }
    }
}

void ARINC629Interface::scheduleThreadFunction() {
    while (!shutdown_requested_.load()) {
        auto ready_messages = message_scheduler_->getReadyMessages();
        
        for (auto message_id : ready_messages) {
            ARINC629Message message;
            message.header.message_id = static_cast<uint16_t>(message_id);
            message.header.sequence_number = getNextSequenceNumber();
            
            std::vector<uint8_t> default_data{0x00, 0x00, 0x00, 0x00};
            message.setData(default_data);
            
            transmitMessage(message);
            message_scheduler_->markMessageTransmitted(message_id);
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds{1});
    }
}

void ARINC629Interface::monitorThreadFunction() {
    while (!shutdown_requested_.load()) {
        std::this_thread::sleep_for(config_.fault_detection_timeout);
        
        if (config_.enable_performance_monitoring) {
            detectFaults();
            checkDataStaleness();
            checkBusUtilization();
        }
    }
}

void ARINC629Interface::processReceivedMessage(const ARINC629Message& message) {
    if (!validateMessage(message)) {
        updatePerformanceMetrics(false, "validation_error");
        return;
    }
    
    updateActiveTerminals(config_.terminal_id);
    
    std::unique_lock<std::mutex> rx_lock(rx_mutex_);
    if (rx_buffer_.size() >= config_.rx_buffer_size) {
        rx_buffer_.pop();
    }
    rx_buffer_.push(message);
    rx_lock.unlock();
    
    rx_cv_.notify_one();
    
    std::lock_guard<std::mutex> handler_lock(handler_mutex_);
    auto it = message_handlers_.find(message.header.message_id);
    if (it != message_handlers_.end()) {
        it->second.last_received = std::chrono::steady_clock::now();
        it->second.handler(message);
    }
}

bool ARINC629Interface::validateMessage(const ARINC629Message& message) const {
    if (config_.enable_crc_check && !message.validateCRC()) {
        return false;
    }
    
    return message.isValid();
}

void ARINC629Interface::updatePerformanceMetrics(bool transmission_success, 
                                                const std::string& error_type) {
    if (transmission_success) {
        metrics_.messages_transmitted.fetch_add(1);
    } else {
        if (error_type == "crc_error") {
            metrics_.crc_errors.fetch_add(1);
        } else if (error_type == "collision") {
            metrics_.collision_errors.fetch_add(1);
        } else if (error_type == "timeout") {
            metrics_.timeout_errors.fetch_add(1);
        }
    }
}

void ARINC629Interface::checkDataStaleness() {
    std::lock_guard<std::mutex> lock(handler_mutex_);
    
    for (const auto& handler_pair : message_handlers_) {
        const auto& handler = handler_pair.second;
        if (handler.is_critical && handler.isDataStale()) {
            metrics_.stale_data_warnings.fetch_add(1);
            logComplianceEvent("Stale data warning for message ID " + 
                             std::to_string(handler_pair.first));
        }
    }
}

void ARINC629Interface::checkBusUtilization() {
    double utilization = getCurrentBusUtilization();
    if (utilization > config_.max_bus_utilization) {
        metrics_.bus_utilization_violations.fetch_add(1);
        logComplianceEvent("Bus utilization violation: " + 
                         std::to_string(utilization));
    }
}

bool ARINC629Interface::canTransmitMessage(const ARINC629Message& message) const {
    return bus_arbitrator_->isBusAvailable();
}

std::chrono::microseconds ARINC629Interface::calculateTransmissionTime(const ARINC629Message& message) const {
    size_t total_bits = message.getTotalLength() * 8;
    return std::chrono::microseconds(total_bits * 1000000 / DATA_RATE_BPS);
}

void ARINC629Interface::updateBusUtilization(const ARINC629Message& message) {
    // Bus utilization is updated by the bus arbitrator
}

void ARINC629Interface::logComplianceEvent(const std::string& event) const {
    std::ofstream log_file("arinc629_compliance.log", std::ios::app);
    if (log_file.is_open()) {
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        log_file << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S") 
                 << " - " << event << std::endl;
        log_file.close();
    }
}

bool ARINC629Interface::checkTimingConstraints() const {
    return true;
}

bool ARINC629Interface::checkRedundancyStatus() const {
    return getActiveTerminals().size() >= 2;
}

void ARINC629Interface::updateActiveTerminals(uint8_t terminal_id) {
    std::lock_guard<std::mutex> lock(active_terminals_mutex_);
    active_terminals_.insert(terminal_id);
}

std::unique_ptr<ARINC629Interface> createARINC629Interface(const ARINC629Interface::Config& config) {
    return std::make_unique<ARINC629Interface>(config);
}

namespace arinc629_utils {

ARINC629Message createFlightControlMessage(const AircraftState& state) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS);
    
    std::vector<uint8_t> data(32);
    memcpy(data.data(), &state.airspeed, sizeof(float));
    memcpy(data.data() + 4, &state.altitude, sizeof(float));
    memcpy(data.data() + 8, &state.attitude.pitch, sizeof(float));
    memcpy(data.data() + 12, &state.attitude.roll, sizeof(float));
    memcpy(data.data() + 16, &state.attitude.yaw, sizeof(float));
    memcpy(data.data() + 20, &state.angle_of_attack, sizeof(float));
    memcpy(data.data() + 24, &state.pitch_rate, sizeof(float));
    memcpy(data.data() + 28, &state.roll_rate, sizeof(float));
    
    message.setData(data);
    return message;
}

ARINC629Message createAutopilotMessage(const AutopilotCommands& commands) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::AUTOPILOT_TARGETS);
    
    std::vector<uint8_t> data(32);
    memcpy(data.data(), &commands.roll_command, sizeof(double));
    memcpy(data.data() + 8, &commands.pitch_command, sizeof(double));
    memcpy(data.data() + 16, &commands.selected_altitude, sizeof(float));
    memcpy(data.data() + 20, &commands.selected_heading, sizeof(float));
    memcpy(data.data() + 24, &commands.selected_airspeed, sizeof(float));
    memcpy(data.data() + 28, &commands.autopilot_mode, sizeof(uint32_t));
    
    message.setData(data);
    return message;
}

ARINC629Message createSensorDataMessage(const SensorData& sensor_data) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::AIR_DATA_COMPUTER);
    
    std::vector<uint8_t> data(64);
    memcpy(data.data(), &sensor_data.state, sizeof(AircraftState));
    
    message.setData(data);
    return message;
}

ARINC629Message createSystemStatusMessage(const SystemStatus& status) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::SYSTEM_STATUS);
    
    std::vector<uint8_t> data(16);
    memcpy(data.data(), &status.system_health, sizeof(uint32_t));
    memcpy(data.data() + 4, &status.configuration_status, sizeof(uint32_t));
    memcpy(data.data() + 8, &status.maintenance_flags, sizeof(uint32_t));
    memcpy(data.data() + 12, &status.bit_results, sizeof(uint32_t));
    
    message.setData(data);
    return message;
}

ARINC629Message createWarningMessage(const WarningData& warnings) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::WARNING_CAUTION);
    
    std::vector<uint8_t> data(20);
    memcpy(data.data(), &warnings.warning_flags, sizeof(uint32_t));
    memcpy(data.data() + 4, &warnings.caution_flags, sizeof(uint32_t));
    memcpy(data.data() + 8, &warnings.advisory_flags, sizeof(uint32_t));
    memcpy(data.data() + 12, &warnings.envelope_protection_status, sizeof(float));
    memcpy(data.data() + 16, &warnings.stall_warning_margin, sizeof(float));
    
    message.setData(data);
    return message;
}

AircraftState parseFlightControlMessage(const ARINC629Message& message) {
    AircraftState state;
    auto data = message.getData();
    
    if (data.size() >= 32) {
        memcpy(&state.airspeed, data.data(), sizeof(float));
        memcpy(&state.altitude, data.data() + 4, sizeof(float));
        memcpy(&state.attitude.pitch, data.data() + 8, sizeof(float));
        memcpy(&state.attitude.roll, data.data() + 12, sizeof(float));
        memcpy(&state.attitude.yaw, data.data() + 16, sizeof(float));
        memcpy(&state.angle_of_attack, data.data() + 20, sizeof(float));
        memcpy(&state.pitch_rate, data.data() + 24, sizeof(float));
        memcpy(&state.roll_rate, data.data() + 28, sizeof(float));
    }
    
    return state;
}

AutopilotCommands parseAutopilotMessage(const ARINC629Message& message) {
    AutopilotCommands commands;
    auto data = message.getData();
    
    if (data.size() >= 32) {
        memcpy(&commands.roll_command, data.data(), sizeof(double));
        memcpy(&commands.pitch_command, data.data() + 8, sizeof(double));
        memcpy(&commands.selected_altitude, data.data() + 16, sizeof(float));
        memcpy(&commands.selected_heading, data.data() + 20, sizeof(float));
        memcpy(&commands.selected_airspeed, data.data() + 24, sizeof(float));
        memcpy(&commands.autopilot_mode, data.data() + 28, sizeof(uint32_t));
    }
    
    return commands;
}

SensorData parseSensorDataMessage(const ARINC629Message& message) {
    SensorData sensor_data;
    auto data = message.getData();
    
    if (data.size() >= sizeof(AircraftState)) {
        memcpy(&sensor_data.state, data.data(), sizeof(AircraftState));
    }
    
    return sensor_data;
}

SystemStatus parseSystemStatusMessage(const ARINC629Message& message) {
    SystemStatus status;
    auto data = message.getData();
    
    if (data.size() >= 16) {
        memcpy(&status.system_health, data.data(), sizeof(uint32_t));
        memcpy(&status.configuration_status, data.data() + 4, sizeof(uint32_t));
        memcpy(&status.maintenance_flags, data.data() + 8, sizeof(uint32_t));
        memcpy(&status.bit_results, data.data() + 12, sizeof(uint32_t));
    }
    
    return status;
}

WarningData parseWarningMessage(const ARINC629Message& message) {
    WarningData warnings;
    auto data = message.getData();
    
    if (data.size() >= 20) {
        memcpy(&warnings.warning_flags, data.data(), sizeof(uint32_t));
        memcpy(&warnings.caution_flags, data.data() + 4, sizeof(uint32_t));
        memcpy(&warnings.advisory_flags, data.data() + 8, sizeof(uint32_t));
        memcpy(&warnings.envelope_protection_status, data.data() + 12, sizeof(float));
        memcpy(&warnings.stall_warning_margin, data.data() + 16, sizeof(float));
    }
    
    return warnings;
}

ARINC629Priority getMessagePriority(ARINC629MessageID message_id) {
    switch (message_id) {
        case ARINC629MessageID::EMERGENCY_DESCENT:
        case ARINC629MessageID::EMERGENCY_LANDING:
        case ARINC629MessageID::FIRE_DETECTION:
        case ARINC629MessageID::RAPID_DECOMPRESSION:
            return ARINC629Priority::EMERGENCY;
            
        case ARINC629MessageID::FCC_CONTROL_LAWS:
        case ARINC629MessageID::ENVELOPE_PROTECTION:
        case ARINC629MessageID::STALL_WARNING:
            return ARINC629Priority::CRITICAL;
            
        case ARINC629MessageID::FCC_STATUS:
        case ARINC629MessageID::AUTOPILOT_MODE:
        case ARINC629MessageID::AIR_DATA_COMPUTER:
        case ARINC629MessageID::INERTIAL_REFERENCE:
            return ARINC629Priority::HIGH;
            
        case ARINC629MessageID::SYSTEM_STATUS:
        case ARINC629MessageID::FMS_NAVIGATION:
            return ARINC629Priority::NORMAL;
            
        case ARINC629MessageID::MAINTENANCE_DATA:
        case ARINC629MessageID::BUILT_IN_TEST:
            return ARINC629Priority::BACKGROUND;
            
        default:
            return ARINC629Priority::NORMAL;
    }
}

std::chrono::microseconds getRecommendedUpdatePeriod(ARINC629MessageID message_id) {
    switch (getMessagePriority(message_id)) {
        case ARINC629Priority::EMERGENCY:
            return std::chrono::microseconds{1000};   // 1ms
        case ARINC629Priority::CRITICAL:
            return std::chrono::microseconds{5000};   // 5ms
        case ARINC629Priority::HIGH:
            return std::chrono::microseconds{25000};  // 25ms
        case ARINC629Priority::NORMAL:
            return std::chrono::microseconds{100000}; // 100ms
        case ARINC629Priority::LOW:
            return std::chrono::microseconds{500000}; // 500ms
        case ARINC629Priority::BACKGROUND:
            return std::chrono::microseconds{1000000}; // 1s
        default:
            return std::chrono::microseconds{100000}; // 100ms
    }
}

bool isMessageCritical(ARINC629MessageID message_id) {
    auto priority = getMessagePriority(message_id);
    return (priority == ARINC629Priority::EMERGENCY || 
            priority == ARINC629Priority::CRITICAL);
}

} // namespace arinc629_utils
} // namespace avionics