#include "../../include/hal/arinc_hal_interface.h"
#include "../../include/hal/arinc429_hardware_drivers.h"
#include <cstring>
#include <thread>

namespace autopilot {
namespace hal {

class SimulationARINC429HAL : public ARINC429HAL {
public:
    SimulationARINC429HAL() = default;
    ~SimulationARINC429HAL() override = default;
    
    HALResult initialize(const HardwareConfig& config) override {
        config_ = config;
        initialized_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult shutdown() override {
        disable_transmitter();
        disable_receiver();
        initialized_ = false;
        return HALResult::SUCCESS;
    }
    
    HALResult reset() override {
        tx_message_count_ = 0;
        rx_message_count_ = 0;
        rx_buffer_.clear();
        tx_buffer_.clear();
        return HALResult::SUCCESS;
    }
    
    HALResult configure_transceiver(const HardwareConfig& config) override {
        config_ = config;
        return HALResult::SUCCESS;
    }
    
    TransceiverStatus get_transceiver_status() const override {
        TransceiverStatus status;
        status.tx_ready = tx_enabled_ && !tx_buffer_full();
        status.rx_ready = rx_enabled_ && !rx_buffer_.empty();
        status.tx_fifo_full = tx_buffer_full();
        status.rx_fifo_empty = rx_buffer_.empty();
        status.parity_error = false;
        status.framing_error = false;
        status.overflow_error = false;
        status.rx_message_count = rx_message_count_;
        status.tx_message_count = tx_message_count_;
        status.signal_strength_dbm = -30.0f;
        return status;
    }
    
    HALResult enable_transmitter() override {
        tx_enabled_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult disable_transmitter() override {
        tx_enabled_ = false;
        return HALResult::SUCCESS;
    }
    
    HALResult enable_receiver() override {
        rx_enabled_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult disable_receiver() override {
        rx_enabled_ = false;
        return HALResult::SUCCESS;
    }
    
    HALResult write_word(uint32_t word) override {
        if (!tx_enabled_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        
        if (tx_buffer_full()) {
            return HALResult::ERROR_BUSY;
        }
        
        tx_buffer_.push_back(word);
        tx_message_count_++;
        
        if (loopback_enabled_) {
            const auto timestamp = std::chrono::steady_clock::now();
            rx_buffer_.push_back(RxEntry{word, timestamp});
            rx_message_count_++;
            last_rx_timestamp_ = timestamp;
        }
        
        return HALResult::SUCCESS;
    }
    
    HALResult read_word(uint32_t& word) override {
        std::chrono::steady_clock::time_point timestamp;
        RxTimestampQuality quality;
        return read_timestamped_word(word, timestamp, quality);
    }

    HALResult read_timestamped_word(
        uint32_t& word,
        std::chrono::steady_clock::time_point& timestamp,
        RxTimestampQuality& quality) override {
        if (!rx_enabled_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        
        if (rx_buffer_.empty()) {
            return HALResult::ERROR_TIMEOUT;
        }
        
        const auto received = rx_buffer_.front();
        rx_buffer_.erase(rx_buffer_.begin());
        word = received.word;
        timestamp = received.timestamp;
        quality = RxTimestampQuality::HARDWARE_CAPTURE;
        last_rx_timestamp_ = received.timestamp;
        return HALResult::SUCCESS;
    }
    
    bool is_data_available() const override {
        return rx_enabled_ && !rx_buffer_.empty();
    }
    
    HALResult set_label_filter(uint8_t label, bool enable) override {
        if (enable) {
            label_filters_.insert(label);
        } else {
            label_filters_.erase(label);
        }
        return HALResult::SUCCESS;
    }
    
    HALResult clear_all_filters() override {
        label_filters_.clear();
        return HALResult::SUCCESS;
    }
    
    HALResult enable_loopback_mode() override {
        loopback_enabled_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult disable_loopback_mode() override {
        loopback_enabled_ = false;
        return HALResult::SUCCESS;
    }
    
    HALResult perform_bit_test() override {
        uint32_t test_pattern = 0x12345678;
        
        enable_loopback_mode();
        
        auto write_result = write_word(test_pattern);
        if (write_result != HALResult::SUCCESS) {
            disable_loopback_mode();
            return write_result;
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        
        uint32_t read_pattern;
        auto read_result = read_word(read_pattern);
        if (read_result != HALResult::SUCCESS) {
            disable_loopback_mode();
            return read_result;
        }
        
        disable_loopback_mode();
        
        return (test_pattern == read_pattern) ? HALResult::SUCCESS : HALResult::ERROR_HARDWARE_FAULT;
    }
    
    HALResult get_rx_timestamp(std::chrono::microseconds& timestamp) const override {
        timestamp = std::chrono::duration_cast<std::chrono::microseconds>(
            last_rx_timestamp_.time_since_epoch());
        return HALResult::SUCCESS;
    }
    
    HALResult get_signal_quality(float& quality_percent) const override {
        quality_percent = 95.0f;
        return HALResult::SUCCESS;
    }
    
private:
    struct RxEntry {
        uint32_t word;
        std::chrono::steady_clock::time_point timestamp;
    };

    bool tx_buffer_full() const {
        return tx_buffer_.size() >= config_.tx_buffer_size;
    }
    
    HardwareConfig config_;
    bool initialized_{false};
    bool tx_enabled_{false};
    bool rx_enabled_{false};
    bool loopback_enabled_{false};
    uint32_t tx_message_count_{0};
    uint32_t rx_message_count_{0};
    std::vector<uint32_t> tx_buffer_;
    std::vector<RxEntry> rx_buffer_;
    std::set<uint8_t> label_filters_;
    std::chrono::steady_clock::time_point last_rx_timestamp_;
};

class SimulationARINC629HAL : public ARINC629HAL {
public:
    SimulationARINC629HAL() = default;
    ~SimulationARINC629HAL() override = default;
    
    HALResult initialize(const HardwareConfig& config) override {
        config_ = config;
        initialized_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult shutdown() override {
        stop_transmission();
        initialized_ = false;
        return HALResult::SUCCESS;
    }
    
    HALResult reset() override {
        message_count_ = 0;
        collision_count_ = 0;
        rx_buffer_.clear();
        tx_buffer_.clear();
        return HALResult::SUCCESS;
    }
    
    HALResult configure_controller(const HardwareConfig& config) override {
        config_ = config;
        return HALResult::SUCCESS;
    }
    
    BusStatus get_bus_status() const override {
        BusStatus status;
        status.bus_active = transmission_enabled_;
        status.sync_valid = true;
        status.transmit_enabled = transmission_enabled_;
        status.active_terminals = 8;
        status.collision_count = collision_count_;
        status.message_count = message_count_;
        status.bus_idle_time = std::chrono::microseconds(100);
        status.bus_utilization_percent = 45.0f;
        return status;
    }
    
    HALResult start_transmission() override {
        transmission_enabled_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult stop_transmission() override {
        transmission_enabled_ = false;
        return HALResult::SUCCESS;
    }
    
    HALResult synchronize_bus() override {
        last_sync_time_ = std::chrono::steady_clock::now();
        return HALResult::SUCCESS;
    }
    
    HALResult transmit_message(const ARINC629Message& message) override {
        if (!transmission_enabled_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        
        tx_buffer_.push_back(message);
        message_count_++;
        
        std::this_thread::sleep_for(std::chrono::microseconds(config_.transmit_interval_us));
        
        return HALResult::SUCCESS;
    }
    
    HALResult receive_message(ARINC629Message& message) override {
        if (rx_buffer_.empty()) {
            return HALResult::ERROR_TIMEOUT;
        }
        
        message = rx_buffer_.front();
        rx_buffer_.erase(rx_buffer_.begin());
        
        return HALResult::SUCCESS;
    }
    
    bool is_message_available() const override {
        return !rx_buffer_.empty();
    }
    
    HALResult configure_schedule(const std::vector<ARINC629Schedule>& schedules) override {
        schedules_ = schedules;
        return HALResult::SUCCESS;
    }
    
    HALResult enable_periodic_transmission() override {
        periodic_enabled_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult disable_periodic_transmission() override {
        periodic_enabled_ = false;
        return HALResult::SUCCESS;
    }
    
    HALResult perform_bus_test() override {
        avionics::ARINC629Message test_msg;
        test_msg.header.message_id = 0x123;
        test_msg.setData({0x01, 0x02, 0x03, 0x04});

        auto tx_result = transmit_message(test_msg);
        if (tx_result != HALResult::SUCCESS) {
            return tx_result;
        }

        rx_buffer_.push_back(test_msg);

        avionics::ARINC629Message rx_msg;
        auto rx_result = receive_message(rx_msg);
        if (rx_result != HALResult::SUCCESS) {
            return rx_result;
        }

        return (test_msg.header.message_id == rx_msg.header.message_id) ? HALResult::SUCCESS : HALResult::ERROR_HARDWARE_FAULT;
    }
    
    HALResult measure_bus_loading() override {
        return HALResult::SUCCESS;
    }
    
    HALResult detect_bus_anomalies() override {
        return HALResult::SUCCESS;
    }
    
private:
    HardwareConfig config_;
    bool initialized_{false};
    bool transmission_enabled_{false};
    bool periodic_enabled_{false};
    uint32_t message_count_{0};
    uint32_t collision_count_{0};
    std::vector<avionics::ARINC629Message> tx_buffer_;
    std::vector<avionics::ARINC629Message> rx_buffer_;
    std::vector<ARINC629Schedule> schedules_;
    std::chrono::steady_clock::time_point last_sync_time_;
};

std::unique_ptr<ARINC429HAL> ARINCHALFactory::create_arinc429_hal(
    const ARINC429HAL::HardwareConfig& config) {

    // For production hardware, use the appropriate driver based on transceiver type
    // The base_address field indicates whether this is real hardware (non-zero) or simulation
    if (config.base_address != 0) {
        // Production hardware path: use ProductionARINCHALFactory
        return ProductionARINCHALFactory::create_production_arinc429_hal(config);
    }

    // Simulation path: use SimulationARINC429HAL for testing and development
    auto hal = std::make_unique<SimulationARINC429HAL>();
    hal->initialize(config);
    return hal;
}

std::unique_ptr<ARINC629HAL> ARINCHALFactory::create_arinc629_hal(
    const ARINC629HAL::HardwareConfig& config) {
    
    auto hal = std::make_unique<SimulationARINC629HAL>();
    hal->initialize(config);
    return hal;
}

bool ARINCHALFactory::is_transceiver_supported(ARINC429HAL::HardwareConfig::TransceiverType type) {
    switch (type) {
        case ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593:
        case ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3598:
        case ARINC429HAL::HardwareConfig::TransceiverType::DDC_BU_65170:
        case ARINC429HAL::HardwareConfig::TransceiverType::CUSTOM:
            return true;
        default:
            return false;
    }
}

bool ARINCHALFactory::is_controller_supported(ARINC629HAL::HardwareConfig::ControllerType type) {
    switch (type) {
        case ARINC629HAL::HardwareConfig::ControllerType::HONEYWELL_HI_6130:
        case ARINC629HAL::HardwareConfig::ControllerType::DDC_BU_65169:
        case ARINC629HAL::HardwareConfig::ControllerType::CUSTOM:
            return true;
        default:
            return false;
    }
}

std::vector<uint32_t> ARINCHALFactory::get_available_arinc429_channels() {
    return {0, 1, 2, 3, 4, 5, 6, 7};
}

std::vector<uint32_t> ARINCHALFactory::get_available_arinc629_channels() {
    return {0, 1, 2, 3};
}

} // namespace hal
} // namespace autopilot
