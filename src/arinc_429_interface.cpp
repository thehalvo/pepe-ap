#include "arinc_429_interface.h"
#include "hal/arinc429_hardware_drivers.h"
#include "arinc_429_receive_adapter_internal.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <condition_variable>
#if defined(__APPLE__)
#include <pthread.h>
#endif

using namespace autopilot;

namespace avionics {

void ARINC429Word::calculateParity() {
    uint32_t temp = raw_word & ~PARITY_MASK;
    uint8_t parity = 0;
    
    while (temp) {
        parity ^= (temp & 1);
        temp >>= 1;
    }
    
    if (parity & 1) {
        raw_word |= PARITY_MASK;
    } else {
        raw_word &= ~PARITY_MASK;
    }
}

bool ARINC429Word::validateParity() const {
    uint32_t temp = raw_word & ~PARITY_MASK;
    uint8_t computed_parity = 0;
    
    while (temp) {
        computed_parity ^= (temp & 1);
        temp >>= 1;
    }
    
    bool stored_parity = (raw_word & PARITY_MASK) != 0;
    return (computed_parity & 1) == stored_parity;
}

bool ARINC429Word::isValid() const {
    uint8_t ssm = getSSM();
    return (ssm == static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION) ||
            ssm == static_cast<uint8_t>(ARINC429SSM::FUNCTIONAL_TEST)) &&
           validateParity();
}

static bool isAirDataFailureStatus(const ARINC429Word& word) {
    const auto label = static_cast<ARINC429Label>(word.getLabel());
    const auto status = static_cast<ARINC429SSM>(word.getSSM());
    return (label == ARINC429Label::COMPUTED_AIRSPEED ||
            label == ARINC429Label::ANGLE_OF_ATTACK) &&
           (status == ARINC429SSM::FAILURE_WARNING ||
            status == ARINC429SSM::NO_COMPUTED_DATA) &&
           word.validateParity();
}

// Cleared status words can be transmitted without becoming valid measurements.
static bool isClearedStatus(const ARINC429Word& word) {
    return word.getSSM() == static_cast<uint8_t>(ARINC429SSM::NO_COMPUTED_DATA) &&
           word.getData() == 0U && word.validateParity();
}

double ARINC429Interface::PerformanceMetrics::getErrorRate() const {
    uint64_t total_words = words_transmitted.load() + words_received.load();
    uint64_t total_errors = parity_errors.load() + timeout_errors.load();
    
    if (total_words == 0) return 0.0;
    return static_cast<double>(total_errors) / static_cast<double>(total_words);
}

void ARINC429Interface::PerformanceMetrics::reset() {
    words_transmitted.store(0);
    words_received.store(0);
    parity_errors.store(0);
    timeout_errors.store(0);
    stale_data_warnings.store(0);
    timing_violations.store(0);
    max_transport_latency_us.store(0);
    last_reset = std::chrono::steady_clock::now();
}

class ARINC429Hardware {
public:
    virtual ~ARINC429Hardware() = default;
    virtual StatusCode initialize(const ARINC429Interface::Config& config) = 0;
    virtual StatusCode shutdown() = 0;
    virtual StatusCode transmitWord(const ARINC429Word& word) = 0;
    virtual StatusCode receiveWord(ARINC429Word& word, std::chrono::milliseconds timeout) = 0;
    virtual StatusCode runBuiltInTest() = 0;
    virtual bool isHealthy() const = 0;
    virtual bool isSimulationBackend() const = 0;
};

class MockARINC429Hardware : public ARINC429Hardware {
private:
    std::queue<ARINC429Word> mock_rx_buffer_;
    mutable std::mutex mock_mutex_;
    std::condition_variable mock_cv_;
    bool initialized_{false};

public:
    StatusCode initialize(const ARINC429Interface::Config& config) override {
        if (config.synchronized_rx_timestamps) return StatusCode::INVALID_PARAMETER;
        std::lock_guard<std::mutex> lock(mock_mutex_);
        initialized_ = true;
        return StatusCode::SUCCESS;
    }

    StatusCode shutdown() override {
        {
            std::lock_guard<std::mutex> lock(mock_mutex_);
            initialized_ = false;
            while (!mock_rx_buffer_.empty()) mock_rx_buffer_.pop();
        }
        mock_cv_.notify_all();
        return StatusCode::SUCCESS;
    }

    StatusCode transmitWord(const ARINC429Word& word) override {
        {
            std::lock_guard<std::mutex> lock(mock_mutex_);
            if (!initialized_) return StatusCode::NOT_INITIALIZED;
            mock_rx_buffer_.push(word);
        }
        mock_cv_.notify_one();
        return StatusCode::SUCCESS;
    }

    StatusCode receiveWord(ARINC429Word& word, std::chrono::milliseconds timeout) override {
        std::unique_lock<std::mutex> lock(mock_mutex_);
        if (!initialized_) return StatusCode::NOT_INITIALIZED;

        if (mock_rx_buffer_.empty()) {
            const bool received = mock_cv_.wait_for(
                lock, timeout, [this] {
                    return !mock_rx_buffer_.empty() || !initialized_;
                });
            if (!received) return StatusCode::ERROR_TIMEOUT;
            if (!initialized_) return StatusCode::NOT_INITIALIZED;
        }

        word = mock_rx_buffer_.front();
        mock_rx_buffer_.pop();
        return StatusCode::SUCCESS;
    }

    StatusCode runBuiltInTest() override {
        std::lock_guard<std::mutex> lock(mock_mutex_);
        return initialized_ ? StatusCode::SUCCESS : StatusCode::NOT_INITIALIZED;
    }

    bool isHealthy() const override {
        std::lock_guard<std::mutex> lock(mock_mutex_);
        return initialized_;
    }

    bool isSimulationBackend() const override {
        return true;
    }
};

// Production hardware adapter that wraps HAL drivers for use with ARINC429Interface
// This bridges the HAL layer (ARINC429HAL) with the interface layer (ARINC429Hardware)
// Supports HOLT HI-3593, HOLT HI-3598, and DDC BU-65170 transceivers
// DO-178C DAL B compliant for IR-FCC-01, IR-SIF-01, IR-SIF-02, IR-AFDM-04
class ProductionARINC429Hardware : public ARINC429Hardware {
private:
    std::unique_ptr<hal::ARINC429HAL> hal_driver_;
    hal::ARINC429HAL::HardwareConfig hal_config_;
    bool initialized_{false};
    mutable std::mutex mutex_;

    static hal::ARINC429HAL::HardwareConfig::TransceiverType
    detectTransceiverType(const std::string& port_name) {
        // Parse transceiver type from port name or configuration
        // Format: "hi3593:0x40000000" or "hi3598:0x40001000" or "bu65170:0x40002000"
        if (port_name.find("hi3593") != std::string::npos) {
            return hal::ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593;
        } else if (port_name.find("hi3598") != std::string::npos) {
            return hal::ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3598;
        } else if (port_name.find("bu65170") != std::string::npos) {
            return hal::ARINC429HAL::HardwareConfig::TransceiverType::DDC_BU_65170;
        }
        return hal::ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593;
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

    static hal::HALResult halResultToStatus(StatusCode code) {
        switch (code) {
            case StatusCode::SUCCESS: return hal::HALResult::SUCCESS;
            case StatusCode::ERROR_TIMEOUT: return hal::HALResult::ERROR_TIMEOUT;
            case StatusCode::NOT_INITIALIZED: return hal::HALResult::ERROR_NOT_INITIALIZED;
            case StatusCode::INVALID_PARAMETER: return hal::HALResult::ERROR_INVALID_PARAMETER;
            default: return hal::HALResult::ERROR_HARDWARE_FAULT;
        }
    }

    static StatusCode statusCodeFromHal(hal::HALResult result) {
        switch (result) {
            case hal::HALResult::SUCCESS: return StatusCode::SUCCESS;
            case hal::HALResult::ERROR_TIMEOUT: return StatusCode::ERROR_TIMEOUT;
            case hal::HALResult::ERROR_NOT_INITIALIZED: return StatusCode::NOT_INITIALIZED;
            case hal::HALResult::ERROR_INVALID_PARAMETER: return StatusCode::INVALID_PARAMETER;
            case hal::HALResult::TIMING_ERROR: return StatusCode::ERROR_TIMING_VIOLATION;
            case hal::HALResult::ERROR_BUSY: return StatusCode::ERROR_GENERAL;
            case hal::HALResult::ERROR_SELF_TEST_FAILED: return StatusCode::WARNING;
            default: return StatusCode::ERROR_GENERAL;
        }
    }

public:
    StatusCode initialize(const ARINC429Interface::Config& config) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (initialized_) {
            return StatusCode::ALREADY_INITIALIZED;
        }

        // Configure HAL driver based on interface config
        hal_config_.channel_id = 0;
        hal_config_.transceiver_type = detectTransceiverType(config.port_name);
        hal_config_.clock_source = hal::ARINC429HAL::HardwareConfig::ClockSource::INTERNAL;
        hal_config_.enable_parity_check = config.enable_parity_check;
        hal_config_.enable_hardware_filtering = true;
        hal_config_.rx_buffer_size = config.rx_buffer_size;
        hal_config_.tx_buffer_size = config.tx_buffer_size;
        hal_config_.synchronized_rx_timestamps = config.synchronized_rx_timestamps;
        hal_config_.base_address = parseBaseAddress(config.port_name);
        hal_config_.irq_number = 0;
        hal_config_.interrupt_priority = hal::InterruptPriority::HIGH;

        if (hal_config_.base_address == 0) {
            return StatusCode::INVALID_PARAMETER;
        }

        // Create production HAL driver
        hal_driver_ = hal::ProductionARINCHALFactory::create_production_arinc429_hal(hal_config_);
        if (!hal_driver_) {
            return StatusCode::ERROR_GENERAL;
        }

        // Enable transmitter and receiver
        auto result = hal_driver_->enable_transmitter();
        if (result != hal::HALResult::SUCCESS && result != hal::HALResult::ERROR_NOT_SUPPORTED) {
            return statusCodeFromHal(result);
        }

        result = hal_driver_->enable_receiver();
        if (result != hal::HALResult::SUCCESS) {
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
            hal_driver_->disable_transmitter();
            hal_driver_->disable_receiver();
            hal_driver_->shutdown();
            hal_driver_.reset();
        }

        initialized_ = false;
        return StatusCode::SUCCESS;
    }

    StatusCode transmitWord(const ARINC429Word& word) override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!initialized_ || !hal_driver_) {
            return StatusCode::NOT_INITIALIZED;
        }

        auto result = hal_driver_->write_word(word.raw_word);
        return statusCodeFromHal(result);
    }

    StatusCode receiveWord(ARINC429Word& word, std::chrono::milliseconds timeout) override {
        auto start = std::chrono::steady_clock::now();
        while (true) {
            hal::HALResult result;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!initialized_ || !hal_driver_) {
                    return StatusCode::NOT_INITIALIZED;
                }
                result = arinc429_detail::readTimestampedWord(
                    *hal_driver_, word, hal_config_.synchronized_rx_timestamps);
            }
            if (result == hal::HALResult::SUCCESS) return StatusCode::SUCCESS;
            if (result != hal::HALResult::ERROR_TIMEOUT) return statusCodeFromHal(result);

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

        auto result = hal_driver_->perform_bit_test();
        return statusCodeFromHal(result);
    }

    bool isHealthy() const override {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!initialized_ || !hal_driver_) {
            return false;
        }

        auto status = hal_driver_->get_transceiver_status();
        return !status.parity_error && !status.framing_error && !status.overflow_error;
    }

    bool isSimulationBackend() const override {
        return false;
    }
};

ARINC429Interface::ARINC429Interface(const Config& config)
    : config_(config) {
    metrics_.reset();

    // Determine if this is production hardware or simulation
    // Production hardware is indicated by a port name containing transceiver type
    // Format: "hi3593:0xADDRESS", "hi3598:0xADDRESS", "bu65170:0xADDRESS"
    bool is_production_hardware =
        config.port_name.find("hi3593:") != std::string::npos ||
        config.port_name.find("hi3598:") != std::string::npos ||
        config.port_name.find("bu65170:") != std::string::npos;

    if (is_production_hardware) {
        hardware_ = std::make_unique<ProductionARINC429Hardware>();
    } else {
        hardware_ = std::make_unique<MockARINC429Hardware>();
    }
}

ARINC429Interface::~ARINC429Interface() {
    shutdown();
}

bool ARINC429Interface::usesSimulationBackend() const {
    return hardware_ == nullptr || hardware_->isSimulationBackend();
}

StatusCode ARINC429Interface::initialize() {
    bool started = false;
    {
        // Workers acquire a queue lock before checking whether startup succeeded.
        std::scoped_lock queues(rx_mutex_, tx_mutex_);
        if (stopping_) return StatusCode::ERROR_INVALID_STATE;
        if (initialized_) return StatusCode::ALREADY_INITIALIZED;
        const auto data_rate = static_cast<uint32_t>(config_.data_rate);
        if (config_.rx_buffer_size == 0 || config_.tx_buffer_size == 0 ||
            (data_rate != static_cast<uint32_t>(ARINC429DataRate::LOW_SPEED) &&
             data_rate != static_cast<uint32_t>(ARINC429DataRate::HIGH_SPEED)) ||
            config_.tx_timeout.count() <= 0 || config_.rx_timeout.count() <= 0 ||
            config_.fault_detection_timeout.count() <= 0 ||
            config_.fault_detection_timeout > MAX_FAULT_DETECTION_TIMEOUT) {
            return StatusCode::INVALID_PARAMETER;
        }

        const StatusCode status = hardware_->initialize(config_);
        if (status != StatusCode::SUCCESS) return status;

        latest_tx_timing_compliant_.store(true);
        latest_rx_timing_compliant_.store(true);
        latest_rx_acquisition_valid_.store(true);
        critical_expiry_.store(std::chrono::steady_clock::time_point::max());
        {
            std::lock_guard<std::mutex> handler_lock(handler_mutex_);
            for (auto& handler_pair : label_handlers_) {
                handler_pair.second.last_received = {};
            }
        }

        try {
            rx_thread_ = std::thread(&ARINC429Interface::receiveThreadFunction, this);
            tx_thread_ = std::thread(&ARINC429Interface::transmitThreadFunction, this);
            monitor_thread_ = std::thread(&ARINC429Interface::monitorThreadFunction, this);
            initialized_ = true;
            started = true;
        } catch (const std::exception&) {
            stopping_ = true;
        }
    }
    if (!started) {
        finishShutdown();
        return StatusCode::ERROR_GENERAL;
    }

    logComplianceEvent("ARINC 429 interface initialized - DO-178C DAL B compliance active");
    
    return StatusCode::SUCCESS;
}

StatusCode ARINC429Interface::shutdown() {
    {
        // Change the shared wait predicate while holding both queue locks.
        std::scoped_lock queues(rx_mutex_, tx_mutex_);
        if (!initialized_) return StatusCode::NOT_INITIALIZED;
        const auto caller = std::this_thread::get_id();
        if (caller == rx_thread_.get_id() || caller == tx_thread_.get_id() ||
            caller == monitor_thread_.get_id()) {
            return StatusCode::ERROR_INVALID_STATE;
        }
        stopping_ = true;
        initialized_ = false;
        ++receive_session_;
    }
    return finishShutdown();
}

StatusCode ARINC429Interface::finishShutdown() {
    rx_cv_.notify_all();
    tx_cv_.notify_all();
    monitor_cv_.notify_all();

    if (tx_thread_.joinable()) tx_thread_.join();
    if (monitor_thread_.joinable()) monitor_thread_.join();

    // Interrupt the outstanding read before joining the receiver. Waiting for its
    // timeout during bus replacement can expire the healthy channel's input.
    const auto status = hardware_->shutdown();
    if (rx_thread_.joinable()) rx_thread_.join();
    {
        std::scoped_lock queues(rx_mutex_, tx_mutex_);
        while (!rx_buffer_.empty()) rx_buffer_.pop();
        while (!tx_buffer_.empty()) tx_buffer_.pop();
        stopping_ = false;
    }
    logComplianceEvent("ARINC 429 interface shutdown");
    return status;
}

StatusCode ARINC429Interface::transmitWord(const ARINC429Word& word) {
    const auto submitted_at = std::chrono::steady_clock::now();
    std::unique_lock<std::mutex> lock(tx_mutex_);
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    if (!validateWord(word) && !isClearedStatus(word)) {
        if (!hardware_->isSimulationBackend() || !isAirDataFailureStatus(word)) {
            updatePerformanceMetrics(false, true);
            return StatusCode::INVALID_PARAMETER;
        }
    }
    
    if (tx_buffer_.size() >= config_.tx_buffer_size) {
        return StatusCode::ERROR_GENERAL;
    }
    
    if (word.timestamp > submitted_at) {
        return StatusCode::INVALID_PARAMETER;
    }
    tx_buffer_.push(QueuedWord{word, submitted_at});
    if (tx_buffer_.back().word.timestamp == std::chrono::steady_clock::time_point{}) {
        tx_buffer_.back().word.timestamp = submitted_at;
    }
    lock.unlock();
    
    tx_cv_.notify_one();
    return StatusCode::SUCCESS;
}

StatusCode ARINC429Interface::receiveWord(ARINC429Word& word, std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(rx_mutex_);
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    // A reader from the previous session must not consume a word after restart.
    const uint64_t session = receive_session_;
    if (!rx_cv_.wait_for(lock, timeout, [this, session] {
            return !rx_buffer_.empty() || receive_session_ != session;
        })) {
        updatePerformanceMetrics(false);
        return StatusCode::ERROR_TIMEOUT;
    }
    if (receive_session_ != session) return StatusCode::NOT_INITIALIZED;
    
    word = rx_buffer_.front();
    rx_buffer_.pop();
    
    return StatusCode::SUCCESS;
}

StatusCode ARINC429Interface::registerLabelHandler(ARINC429Label label, const ARINC429LabelHandler& handler) {
    if (!handler.handler || (handler.is_critical && handler.max_age.count() <= 0)) {
        return StatusCode::INVALID_PARAMETER;
    }
    std::lock_guard<std::mutex> lock(handler_mutex_);
    label_handlers_[static_cast<uint8_t>(label)] = handler;
    critical_expiry_.store(transport_timing::firstExpiry(label_handlers_));
    
    logComplianceEvent("Label handler registered for label " + std::to_string(static_cast<uint8_t>(label)));
    return StatusCode::SUCCESS;
}

StatusCode ARINC429Interface::unregisterLabelHandler(ARINC429Label label) {
    std::lock_guard<std::mutex> lock(handler_mutex_);
    auto it = label_handlers_.find(static_cast<uint8_t>(label));
    if (it != label_handlers_.end()) {
        label_handlers_.erase(it);
        critical_expiry_.store(transport_timing::firstExpiry(label_handlers_));
        logComplianceEvent("Label handler unregistered for label " + std::to_string(static_cast<uint8_t>(label)));
        return StatusCode::SUCCESS;
    }
    return StatusCode::NOT_FOUND;
}

StatusCode ARINC429Interface::transmitLabel(ARINC429Label label, uint32_t data, ARINC429SSM ssm) {
    ARINC429Word word;
    word.setLabel(static_cast<uint8_t>(label));
    word.setData(data);
    word.setSSM(static_cast<uint8_t>(ssm));
    word.calculateParity();
    
    return transmitWord(word);
}

StatusCode ARINC429Interface::transmitAirspeed(Knots airspeed) {
    ARINC429Word word = arinc429_utils::encodeAirspeed(airspeed);
    return transmitWord(word);
}

StatusCode ARINC429Interface::transmitAltitude(Feet altitude) {
    ARINC429Word word = arinc429_utils::encodeAltitude(altitude);
    return transmitWord(word);
}

StatusCode ARINC429Interface::transmitAttitude(Degrees pitch, Degrees roll, Degrees heading) {
    StatusCode status = transmitWord(arinc429_utils::encodeAttitude(pitch, ARINC429Label::PITCH_ANGLE));
    if (status != StatusCode::SUCCESS) return status;
    
    status = transmitWord(arinc429_utils::encodeAttitude(roll, ARINC429Label::ROLL_ANGLE));
    if (status != StatusCode::SUCCESS) return status;
    
    return transmitWord(arinc429_utils::encodeAttitude(heading, ARINC429Label::MAGNETIC_HEADING));
}

StatusCode ARINC429Interface::transmitVerticalSpeed(FeetPerMinute vertical_speed) {
    ARINC429Word word = arinc429_utils::encodeVerticalSpeed(vertical_speed);
    return transmitWord(word);
}

StatusCode ARINC429Interface::transmitAngleOfAttack(Degrees aoa) {
    ARINC429Word word = arinc429_utils::encodeAngleOfAttack(aoa);
    return transmitWord(word);
}

StatusCode ARINC429Interface::transmitAutopilotCommand(ARINC429Label command_type, double value) {
    uint32_t encoded_value = encodeFloatToARINC429(static_cast<float>(value));
    return transmitLabel(command_type, encoded_value);
}

StatusCode ARINC429Interface::runBuiltInTest() {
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

StatusCode ARINC429Interface::runLoopbackTest() {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    ARINC429Word test_word;
    test_word.setLabel(static_cast<uint8_t>(ARINC429Label::SYSTEM_STATUS));
    test_word.setData(0x12345);
    test_word.setSSM(static_cast<uint8_t>(ARINC429SSM::FUNCTIONAL_TEST));
    test_word.calculateParity();
    
    StatusCode tx_status = transmitWord(test_word);
    if (tx_status != StatusCode::SUCCESS) {
        return tx_status;
    }
    
    ARINC429Word received_word;
    StatusCode rx_status = receiveWord(received_word, std::chrono::milliseconds{500});
    if (rx_status != StatusCode::SUCCESS) {
        return rx_status;
    }
    
    if (received_word.raw_word != test_word.raw_word) {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        active_faults_.push_back("Loopback test data mismatch");
        return StatusCode::ERROR_GENERAL;
    }
    
    logComplianceEvent("Loopback test passed");
    return StatusCode::SUCCESS;
}

bool ARINC429Interface::isHealthy() const {
    if (!initialized_.load()) return false;
    if (!hardware_->isHealthy()) return false;
    if (!latest_rx_acquisition_valid_.load()) return false;
    if (!isWithinPerformanceConstraints()) return false;
    
    std::lock_guard<std::mutex> lock(fault_mutex_);
    return active_faults_.empty();
}

StatusCode ARINC429Interface::detectFaults() {
    const bool timing_within_constraints = checkTimingConstraints();
    std::lock_guard<std::mutex> lock(fault_mutex_);
    active_faults_.clear();
    
    if (!hardware_->isHealthy()) {
        active_faults_.push_back("Hardware interface unhealthy");
    }

    if (!latest_rx_acquisition_valid_.load()) {
        active_faults_.push_back("Receive timestamp acquisition failed");
    }
    
    if (getPerformanceMetrics().getErrorRate() > config_.max_error_rate) {
        active_faults_.push_back("Error rate exceeds threshold");
    }
    
    if (!timing_within_constraints) {
        active_faults_.push_back("Timing constraints violated");
    }
    
    return active_faults_.empty() ? StatusCode::SUCCESS : StatusCode::WARNING;
}

std::vector<std::string> ARINC429Interface::getActiveFaults() const {
    std::lock_guard<std::mutex> lock(fault_mutex_);
    return active_faults_;
}

void ARINC429Interface::clearFaults() {
    std::lock_guard<std::mutex> lock(fault_mutex_);
    active_faults_.clear();
    logComplianceEvent("Faults cleared");
}

bool ARINC429Interface::isWithinPerformanceConstraints() const {
    return getPerformanceMetrics().getErrorRate() <= config_.max_error_rate &&
           checkTimingConstraints();
}

StatusCode ARINC429Interface::generateComplianceReport() const {
    std::ostringstream report;
    report << "ARINC 429 DO-178C DAL B Compliance Report\n";
    report << "=========================================\n";
    report << "Timestamp: " << std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count() << "\n";
    
    const auto& metrics = getPerformanceMetrics();
    report << "Performance Metrics:\n";
    report << "  Words Transmitted: " << metrics.words_transmitted.load() << "\n";
    report << "  Words Received: " << metrics.words_received.load() << "\n";
    report << "  Error Rate: " << std::fixed << std::setprecision(6) << metrics.getErrorRate() << "\n";
    report << "  Parity Errors: " << metrics.parity_errors.load() << "\n";
    report << "  Timeout Errors: " << metrics.timeout_errors.load() << "\n";
    report << "  Timing Violations: " << metrics.timing_violations.load() << "\n";
    report << "  Maximum Transport Latency (us): " << metrics.max_transport_latency_us.load() << "\n";
    
    report << "Compliance Status:\n";
    report << "  Within Performance Constraints: " << (isWithinPerformanceConstraints() ? "YES" : "NO") << "\n";
    report << "  Hardware Healthy: " << (hardware_->isHealthy() ? "YES" : "NO") << "\n";
    report << "  Active Faults: " << getActiveFaults().size() << "\n";
    
    std::ofstream report_file("arinc429_compliance_report.txt");
    if (report_file.is_open()) {
        report_file << report.str();
        report_file.close();
        return StatusCode::SUCCESS;
    }
    
    return StatusCode::ERROR_GENERAL;
}

void ARINC429Interface::receiveThreadFunction() {
#if defined(__APPLE__)
    // Match the sensor producer and fusion tasks while draining a sensor frame.
    if (config_.data_rate == ARINC429DataRate::HIGH_SPEED) {
        pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    }
#endif
    std::unique_lock<std::mutex> lock(rx_mutex_);
    while (initialized_) {
        lock.unlock();
        ARINC429Word word;
        StatusCode status = hardware_->receiveWord(word, config_.rx_timeout);
        if (!initialized_.load()) return;

        if (status == StatusCode::SUCCESS) {
            if (!hardware_->isSimulationBackend()) {
                latest_rx_acquisition_valid_.store(true);
                const auto receive_latency = std::chrono::steady_clock::now() - word.timestamp;
                latest_rx_timing_compliant_.store(transport_timing::recordLatency(
                    metrics_, receive_latency, config_.rx_timeout, true));
            }
            processReceivedWord(word);
        } else if (status != StatusCode::ERROR_TIMEOUT) {
            latest_rx_timing_compliant_.store(false);
            metrics_.timing_violations.fetch_add(1);
            if (status == StatusCode::ERROR_TIMING_VIOLATION) {
                // The driver discarded the word. Continue draining the receive FIFO.
                latest_rx_acquisition_valid_.store(false);
                metrics_.words_received.fetch_add(1);
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds{10});
            }
        }
        lock.lock();
    }
}

void ARINC429Interface::transmitThreadFunction() {
#if defined(__APPLE__)
    // In simulation the transmitter feeds the receive FIFO.
    if (hardware_->isSimulationBackend() && config_.data_rate == ARINC429DataRate::HIGH_SPEED) {
        pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    }
#endif
    std::unique_lock<std::mutex> lock(tx_mutex_);
    while (initialized_) {
        tx_cv_.wait(lock, [this] { return !tx_buffer_.empty() || !initialized_; });
        if (!initialized_) break;

        QueuedWord queued_word = tx_buffer_.front();
        tx_buffer_.pop();
        lock.unlock();

        const auto data_rate = static_cast<uint32_t>(config_.data_rate);
        const auto wire_latency = std::chrono::microseconds(
            (32000000ULL + data_rate - 1U) / data_rate);
        const auto queued_at = std::chrono::steady_clock::now();
        const auto wait_latency = queued_at - queued_word.enqueued_at;

        const auto call_started_at = std::chrono::steady_clock::now();
        StatusCode status = hardware_->transmitWord(queued_word.word);
        const auto call_latency = std::chrono::steady_clock::now() - call_started_at;
        const auto transport_latency = wait_latency + std::max(
            call_latency, std::chrono::duration_cast<std::chrono::steady_clock::duration>(wire_latency));
        latest_tx_timing_compliant_.store(transport_timing::recordLatency(
            metrics_, transport_latency, config_.tx_timeout, status == StatusCode::SUCCESS));
        updatePerformanceMetrics(status == StatusCode::SUCCESS);
        lock.lock();
    }
}

void ARINC429Interface::monitorThreadFunction() {
    std::unique_lock<std::mutex> lock(rx_mutex_);
    while (!monitor_cv_.wait_for(lock, config_.fault_detection_timeout,
                                 [this] { return !initialized_; })) {
        lock.unlock();
        if (config_.enable_performance_monitoring) {
            checkDataStaleness();
            detectFaults();
        }
        lock.lock();
    }
}

void ARINC429Interface::processReceivedWord(const ARINC429Word& word) {
    metrics_.words_received.fetch_add(1);
    if (!validateWord(word)) {
        // Notify monitoring clients without queuing a measurement or refreshing its age.
        if (isAirDataFailureStatus(word) || isClearedStatus(word)) {
            std::lock_guard<std::mutex> lock(handler_mutex_);
            const auto entry = label_handlers_.find(word.getLabel());
            if (initialized_ && entry != label_handlers_.end() &&
                entry->second.receive_failure_status) {
                entry->second.handler(word);
            }
            return;
        }
        updatePerformanceMetrics(false, true);
        return;
    }
    
    std::unique_lock<std::mutex> rx_lock(rx_mutex_);
    if (!initialized_) return;
    if (rx_buffer_.size() >= config_.rx_buffer_size) {
        rx_buffer_.pop();
    }
    rx_buffer_.push(word);
    rx_lock.unlock();
    
    rx_cv_.notify_one();
    
    std::lock_guard<std::mutex> handler_lock(handler_mutex_);
    auto it = label_handlers_.find(word.getLabel());
    if (it != label_handlers_.end()) {
        it->second.last_received = hardware_->isSimulationBackend()
            ? std::chrono::steady_clock::now()
            : word.timestamp;
        if (it->second.is_critical) {
            critical_expiry_.store(transport_timing::firstExpiry(label_handlers_));
        }
        it->second.handler(word);
    }
}

bool ARINC429Interface::validateWord(const ARINC429Word& word) const {
    if (config_.enable_parity_check && !word.validateParity()) {
        return false;
    }
    
    return word.isValid();
}

void ARINC429Interface::updatePerformanceMetrics(bool transmission_success, bool parity_error) {
    if (transmission_success) {
        metrics_.words_transmitted.fetch_add(1);
    } else {
        metrics_.timeout_errors.fetch_add(1);
    }
    
    if (parity_error) {
        metrics_.parity_errors.fetch_add(1);
    }
}

void ARINC429Interface::checkDataStaleness() {
    std::lock_guard<std::mutex> lock(handler_mutex_);
    for (const auto& handler_pair : label_handlers_) {
        const auto& handler = handler_pair.second;
        if (handler.is_critical && handler.isDataStale()) {
            metrics_.stale_data_warnings.fetch_add(1);
            logComplianceEvent("Stale data warning for label " + std::to_string(handler_pair.first));
        }
    }
}

void ARINC429Interface::logComplianceEvent(const std::string& event) const {
    std::ofstream log_file("arinc429_compliance.log", std::ios::app);
    if (log_file.is_open()) {
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        log_file << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S") 
                 << " - " << event << std::endl;
        log_file.close();
    }
}

bool ARINC429Interface::checkTimingConstraints() const {
    if (!initialized_.load() || !latest_tx_timing_compliant_.load() ||
        !latest_rx_timing_compliant_.load() ||
        std::chrono::steady_clock::now() > critical_expiry_.load()) {
        return false;
    }
    const auto data_rate = static_cast<uint32_t>(config_.data_rate);
    const auto wire_latency = std::chrono::microseconds(
        (32000000ULL + data_rate - 1U) / data_rate);
    return transport_timing::meetsTransportDeadline(wire_latency, config_.tx_timeout);
}

uint32_t ARINC429Interface::encodeFloatToARINC429(float value, float scale) {
    int32_t scaled_value = static_cast<int32_t>(value * scale);
    return static_cast<uint32_t>(scaled_value) & 0x7FFFF;
}

float ARINC429Interface::decodeARINC429ToFloat(uint32_t data, float scale) {
    int32_t signed_data = static_cast<int32_t>((data & 0x40000) ? (data | 0xFFF80000) : (data & 0x7FFFF));
    return static_cast<float>(signed_data) / scale;
}

uint32_t ARINC429Interface::encodeIntToARINC429(int32_t value) {
    return static_cast<uint32_t>(value) & 0x7FFFF;
}

int32_t ARINC429Interface::decodeARINC429ToInt(uint32_t data) {
    return static_cast<int32_t>((data & 0x40000) ? (data | 0xFFF80000) : (data & 0x7FFFF));
}

std::unique_ptr<ARINC429Interface> createARINC429Interface(const ARINC429Interface::Config& config) {
    return std::make_unique<ARINC429Interface>(config);
}

namespace arinc429_utils {

ARINC429Word encodeAirspeed(Knots airspeed) {
    ARINC429Word word;
    word.setLabel(static_cast<uint8_t>(ARINC429Label::COMPUTED_AIRSPEED));
    word.setData(ARINC429Interface::encodeFloatToARINC429(airspeed, AIRSPEED_COUNTS_PER_KNOT));
    word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    word.calculateParity();
    return word;
}

ARINC429Word encodeAltitude(Feet altitude) {
    ARINC429Word word;
    word.setLabel(static_cast<uint8_t>(ARINC429Label::BAROMETRIC_ALTITUDE));
    word.setData(ARINC429Interface::encodeFloatToARINC429(altitude, 4.0f));
    word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    word.calculateParity();
    return word;
}

ARINC429Word encodeAttitude(Degrees angle, ARINC429Label label) {
    ARINC429Word word;
    word.setLabel(static_cast<uint8_t>(label));
    word.setData(ARINC429Interface::encodeFloatToARINC429(angle, 512.0f));
    word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    word.calculateParity();
    return word;
}

ARINC429Word encodeVerticalSpeed(FeetPerMinute vs) {
    ARINC429Word word;
    word.setLabel(static_cast<uint8_t>(ARINC429Label::VERTICAL_SPEED));
    word.setData(ARINC429Interface::encodeFloatToARINC429(vs, 32.0f));
    word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    word.calculateParity();
    return word;
}

ARINC429Word encodeAngleOfAttack(Degrees aoa) {
    ARINC429Word word;
    word.setLabel(static_cast<uint8_t>(ARINC429Label::ANGLE_OF_ATTACK));
    word.setData(ARINC429Interface::encodeFloatToARINC429(aoa, 512.0f));
    word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    word.calculateParity();
    return word;
}

Knots decodeAirspeed(const ARINC429Word& word) {
    return ARINC429Interface::decodeARINC429ToFloat(word.getData(), AIRSPEED_COUNTS_PER_KNOT);
}

Feet decodeAltitude(const ARINC429Word& word) {
    return ARINC429Interface::decodeARINC429ToFloat(word.getData(), 4.0f);
}

Degrees decodeAttitude(const ARINC429Word& word) {
    return ARINC429Interface::decodeARINC429ToFloat(word.getData(), 512.0f);
}

FeetPerMinute decodeVerticalSpeed(const ARINC429Word& word) {
    return ARINC429Interface::decodeARINC429ToFloat(word.getData(), 32.0f);
}

Degrees decodeAngleOfAttack(const ARINC429Word& word) {
    return ARINC429Interface::decodeARINC429ToFloat(word.getData(), 512.0f);
}

bool isLabelCritical(ARINC429Label label) {
    switch (label) {
        case ARINC429Label::ANGLE_OF_ATTACK:
        case ARINC429Label::COMPUTED_AIRSPEED:
        case ARINC429Label::BAROMETRIC_ALTITUDE:
        case ARINC429Label::PITCH_ANGLE:
        case ARINC429Label::ROLL_ANGLE:
        case ARINC429Label::VERTICAL_SPEED:
            return true;
        default:
            return false;
    }
}

std::chrono::milliseconds getRecommendedUpdateRate(ARINC429Label label) {
    if (isLabelCritical(label)) {
        return std::chrono::milliseconds{25};
    }
    return std::chrono::milliseconds{100};
}

} // namespace arinc429_utils
} // namespace avionics
