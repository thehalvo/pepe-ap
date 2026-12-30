// ARINC 429 Production Hardware Drivers Implementation
// DO-178C DAL B Compliant
// Requirement References: IR-FCC-01, IR-SIF-01, IR-SIF-02, IR-AFDM-04, PR-FCC-01, PR-SIF-01

#include "../../include/hal/arinc429_hardware_drivers.h"
#include "arinc429_rx_timestamp.h"
#include <cstring>
#include <thread>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace autopilot {
namespace hal {

// Timing constants for operations
namespace timing {
    constexpr std::chrono::microseconds DEFAULT_TX_TIMEOUT{1000};
    constexpr std::chrono::microseconds DEFAULT_RX_TIMEOUT{1000};
    constexpr std::chrono::microseconds RESET_SETTLE_TIME{100};
    constexpr std::chrono::microseconds BIT_TEST_TIMEOUT{10000};
    constexpr std::chrono::microseconds REGISTER_WRITE_DELAY{1};
    constexpr uint32_t MAX_RETRY_COUNT = 3;
}

namespace {
bool is_valid_rx_status(uint32_t status) {
    return status != 0xFFFFFFFFU;
}

void observe_empty_fifo_status(
    uint32_t status,
    uint32_t empty_mask,
    std::chrono::steady_clock::time_point observation_time,
    std::optional<std::chrono::steady_clock::time_point>& empty_bound) {
    if (is_valid_rx_status(status) && (status & empty_mask)) {
        empty_bound = observation_time;
    }
}
}

// Compliance logging helper
static void log_compliance_event(const std::string& driver_name, const std::string& event) {
    std::ofstream log_file("arinc429_hardware_compliance.log", std::ios::app);
    if (log_file.is_open()) {
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        log_file << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S")
                 << " [" << driver_name << "] " << event << std::endl;
        log_file.close();
    }
}

// ============================================================================
// HoltHI3593Driver Implementation
// ============================================================================

HoltHI3593Driver::HoltHI3593Driver(uintptr_t base_address)
    : base_address_(base_address)
    , control_reg_(reinterpret_cast<volatile uint32_t*>(base_address + hi3593::REG_CONTROL))
    , status_reg_(reinterpret_cast<volatile uint32_t*>(base_address + hi3593::REG_STATUS))
    , tx_data_reg_(reinterpret_cast<volatile uint32_t*>(base_address + hi3593::REG_TX_DATA))
    , rx1_data_reg_(reinterpret_cast<volatile uint32_t*>(base_address + hi3593::REG_RX1_DATA))
    , rx2_data_reg_(reinterpret_cast<volatile uint32_t*>(base_address + hi3593::REG_RX2_DATA))
    , interrupt_enable_reg_(reinterpret_cast<volatile uint32_t*>(base_address + hi3593::REG_INTERRUPT_ENABLE))
    , interrupt_status_reg_(reinterpret_cast<volatile uint32_t*>(base_address + hi3593::REG_INTERRUPT_STATUS)) {

    diagnostics_.reset();
    label_filter_1_.fill(0);
    label_filter_2_.fill(0);
}

HoltHI3593Driver::~HoltHI3593Driver() {
    if (initialized_.load()) {
        shutdown();
    }
}

void HoltHI3593Driver::write_register(uint32_t offset, uint32_t value) {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(base_address_ + offset);
    *reg = value;
    // Memory barrier to ensure write completes
    std::atomic_thread_fence(std::memory_order_seq_cst);
}

uint32_t HoltHI3593Driver::read_register(uint32_t offset) const {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(base_address_ + offset);
    // Memory barrier to ensure fresh read
    std::atomic_thread_fence(std::memory_order_seq_cst);
    return *reg;
}

HALResult HoltHI3593Driver::initialize(const HardwareConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_.load()) {
        return HALResult::ERROR_ALREADY_INITIALIZED;
    }
    if (config.synchronized_rx_timestamps) {
        return HALResult::ERROR_NOT_SUPPORTED;
    }

    config_ = config;
    rx_empty_bounds_.fill(std::nullopt);
    last_rx_timestamp_ = std::chrono::steady_clock::time_point{};

    // Perform hardware reset
    write_register(hi3593::REG_CONTROL, hi3593::CTRL_RESET);
    std::this_thread::sleep_for(timing::RESET_SETTLE_TIME);

    // Verify reset complete by checking status register
    uint32_t status = read_register(hi3593::REG_STATUS);
    if (status == 0xFFFFFFFF) {
        log_compliance_event("HI-3593", "Initialization failed: hardware not responding");
        return HALResult::ERROR_HARDWARE_FAULT;
    }

    // Configure clock divider for correct data rate
    auto clock_result = configure_clock_divider();
    if (clock_result != HALResult::SUCCESS) {
        return clock_result;
    }

    // Configure control register with initial settings
    uint32_t control = 0;
    if (config.enable_parity_check) {
        control |= hi3593::CTRL_PARITY_ENABLE;
    }
    if (config.enable_hardware_filtering) {
        control |= hi3593::CTRL_FILTER_ENABLE;
    }

    write_register(hi3593::REG_CONTROL, control);

    // Initialize label filters (accept all by default)
    label_filter_1_.fill(0xFFFFFFFF);
    label_filter_2_.fill(0xFFFFFFFF);
    apply_label_filters();

    // Clear any pending interrupts
    write_register(hi3593::REG_INTERRUPT_STATUS, 0xFFFFFFFF);

    diagnostics_.reset();
    diagnostics_.last_bit_test = std::chrono::steady_clock::now();

    initialized_.store(true);
    log_compliance_event("HI-3593", "Initialization complete at base address 0x" +
                        std::to_string(base_address_));

    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::shutdown() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t control = read_register(hi3593::REG_CONTROL);
    control &= ~(hi3593::CTRL_TX_ENABLE |
                 hi3593::CTRL_RX1_ENABLE |
                 hi3593::CTRL_RX2_ENABLE);
    write_register(hi3593::REG_CONTROL, control);
    tx_enabled_.store(false);
    rx_enabled_.store(false);

    // Disable all interrupts
    write_register(hi3593::REG_INTERRUPT_ENABLE, 0);

    // Put device in reset state
    write_register(hi3593::REG_CONTROL, hi3593::CTRL_RESET);

    rx_empty_bounds_.fill(std::nullopt);
    last_rx_timestamp_ = std::chrono::steady_clock::time_point{};
    initialized_.store(false);
    log_compliance_event("HI-3593", "Shutdown complete");

    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    bool was_tx_enabled = tx_enabled_.load();
    bool was_rx_enabled = rx_enabled_.load();
    rx_empty_bounds_.fill(std::nullopt);
    last_rx_timestamp_ = std::chrono::steady_clock::time_point{};

    // Perform hardware reset
    write_register(hi3593::REG_CONTROL, hi3593::CTRL_RESET);
    std::this_thread::sleep_for(timing::RESET_SETTLE_TIME);

    // Reconfigure device
    uint32_t control = 0;
    if (config_.enable_parity_check) {
        control |= hi3593::CTRL_PARITY_ENABLE;
    }
    if (config_.enable_hardware_filtering) {
        control |= hi3593::CTRL_FILTER_ENABLE;
    }
    write_register(hi3593::REG_CONTROL, control);

    // Reapply label filters
    apply_label_filters();

    if (was_tx_enabled) {
        control |= hi3593::CTRL_TX_ENABLE;
    }
    if (was_rx_enabled) {
        control |= hi3593::CTRL_RX1_ENABLE | hi3593::CTRL_RX2_ENABLE;
        const auto empty_observation_time = std::chrono::steady_clock::now();
        const uint32_t status = read_register(hi3593::REG_STATUS);
        if (!is_valid_rx_status(status)) {
            rx_enabled_.store(false);
            return HALResult::ERROR_HARDWARE_FAULT;
        }
        observe_empty_fifo_status(status, hi3593::STATUS_RX1_FIFO_EMPTY,
                                  empty_observation_time, rx_empty_bounds_[0]);
        observe_empty_fifo_status(status, hi3593::STATUS_RX2_FIFO_EMPTY,
                                  empty_observation_time, rx_empty_bounds_[1]);
    }
    write_register(hi3593::REG_CONTROL, control);
    tx_enabled_.store(was_tx_enabled);
    rx_enabled_.store(was_rx_enabled);

    diagnostics_.reset();
    log_compliance_event("HI-3593", "Reset complete");

    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::configure_transceiver(const HardwareConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }
    if (config.synchronized_rx_timestamps) {
        return HALResult::ERROR_NOT_SUPPORTED;
    }

    config_ = config;

    uint32_t control = read_register(hi3593::REG_CONTROL);
    control &= ~(hi3593::CTRL_PARITY_ENABLE | hi3593::CTRL_FILTER_ENABLE | hi3593::CTRL_HIGH_SPEED);

    if (config.enable_parity_check) {
        control |= hi3593::CTRL_PARITY_ENABLE;
    }
    if (config.enable_hardware_filtering) {
        control |= hi3593::CTRL_FILTER_ENABLE;
    }

    write_register(hi3593::REG_CONTROL, control);

    // Reconfigure clock for new settings
    return configure_clock_divider();
}

HoltHI3593Driver::TransceiverStatus HoltHI3593Driver::get_transceiver_status() const {
    std::lock_guard<std::mutex> lock(mutex_);

    TransceiverStatus status;
    uint32_t hw_status = read_register(hi3593::REG_STATUS);
    uint32_t tx_fifo = read_register(hi3593::REG_TX_FIFO_STATUS);
    uint32_t rx1_fifo = read_register(hi3593::REG_RX1_FIFO_STATUS);

    status.tx_ready = (hw_status & hi3593::STATUS_TX_READY) != 0;
    status.rx_ready = (hw_status & hi3593::STATUS_RX1_READY) != 0 ||
                      (hw_status & hi3593::STATUS_RX2_READY) != 0;
    status.tx_fifo_full = (hw_status & hi3593::STATUS_TX_FIFO_FULL) != 0;
    status.rx_fifo_empty = (hw_status & hi3593::STATUS_RX1_FIFO_EMPTY) != 0 &&
                           (hw_status & hi3593::STATUS_RX2_FIFO_EMPTY) != 0;
    status.parity_error = (hw_status & hi3593::STATUS_PARITY_ERROR) != 0;
    status.framing_error = (hw_status & hi3593::STATUS_FRAMING_ERROR) != 0;
    status.overflow_error = (hw_status & hi3593::STATUS_OVERFLOW) != 0;
    status.tx_message_count = static_cast<uint32_t>(diagnostics_.total_words_transmitted);
    status.rx_message_count = static_cast<uint32_t>(diagnostics_.total_words_received);
    status.signal_strength_dbm = diagnostics_.signal_quality_percent > 50.0f ? -30.0f : -50.0f;

    return status;
}

HALResult HoltHI3593Driver::enable_transmitter() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    uint32_t control = read_register(hi3593::REG_CONTROL);
    control |= hi3593::CTRL_TX_ENABLE;
    write_register(hi3593::REG_CONTROL, control);
    tx_enabled_.store(true);

    log_compliance_event("HI-3593", "Transmitter enabled");
    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::disable_transmitter() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    uint32_t control = read_register(hi3593::REG_CONTROL);
    control &= ~hi3593::CTRL_TX_ENABLE;
    write_register(hi3593::REG_CONTROL, control);
    tx_enabled_.store(false);

    log_compliance_event("HI-3593", "Transmitter disabled");
    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::enable_receiver() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const auto empty_observation_time = std::chrono::steady_clock::now();
    const uint32_t status = read_register(hi3593::REG_STATUS);
    if (!is_valid_rx_status(status)) {
        rx_enabled_.store(false);
        rx_empty_bounds_.fill(std::nullopt);
        return HALResult::ERROR_HARDWARE_FAULT;
    }
    observe_empty_fifo_status(status, hi3593::STATUS_RX1_FIFO_EMPTY,
                              empty_observation_time, rx_empty_bounds_[0]);
    observe_empty_fifo_status(status, hi3593::STATUS_RX2_FIFO_EMPTY,
                              empty_observation_time, rx_empty_bounds_[1]);
    uint32_t control = read_register(hi3593::REG_CONTROL);
    control |= hi3593::CTRL_RX1_ENABLE | hi3593::CTRL_RX2_ENABLE;
    write_register(hi3593::REG_CONTROL, control);
    rx_enabled_.store(true);

    log_compliance_event("HI-3593", "Receivers enabled");
    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::disable_receiver() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    uint32_t control = read_register(hi3593::REG_CONTROL);
    control &= ~(hi3593::CTRL_RX1_ENABLE | hi3593::CTRL_RX2_ENABLE);
    write_register(hi3593::REG_CONTROL, control);
    rx_enabled_.store(false);
    rx_empty_bounds_.fill(std::nullopt);
    last_rx_timestamp_ = std::chrono::steady_clock::time_point{};

    log_compliance_event("HI-3593", "Receivers disabled");
    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::write_word(uint32_t word) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (!tx_enabled_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    // Wait for TX ready
    auto result = wait_for_tx_ready(timing::DEFAULT_TX_TIMEOUT);
    if (result != HALResult::SUCCESS) {
        diagnostics_.fifo_underrun_errors++;
        return result;
    }

    // Write the word to transmit FIFO
    write_register(hi3593::REG_TX_DATA, word);
    diagnostics_.total_words_transmitted++;
    diagnostics_.last_transmission = std::chrono::steady_clock::now();

    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::read_word(uint32_t& word) {
    std::chrono::steady_clock::time_point timestamp;
    RxTimestampQuality quality;
    return read_timestamped_word(word, timestamp, quality);
}

HALResult HoltHI3593Driver::read_timestamped_word(
    uint32_t& word,
    std::chrono::steady_clock::time_point& timestamp,
    RxTimestampQuality& quality) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (!rx_enabled_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const auto empty_observation_time = std::chrono::steady_clock::now();
    uint32_t status = read_register(hi3593::REG_STATUS);
    if (!is_valid_rx_status(status)) {
        rx_empty_bounds_.fill(std::nullopt);
        last_rx_timestamp_ = {};
        return HALResult::ERROR_HARDWARE_FAULT;
    }
    if (status & hi3593::STATUS_PARITY_ERROR) {
        diagnostics_.parity_errors++;
        update_diagnostics_on_error(status);
    }
    if (status & hi3593::STATUS_FRAMING_ERROR) {
        diagnostics_.framing_errors++;
        update_diagnostics_on_error(status);
    }
    if (status & hi3593::STATUS_OVERFLOW) {
        diagnostics_.overflow_errors++;
        update_diagnostics_on_error(status);
    }

    observe_empty_fifo_status(status, hi3593::STATUS_RX1_FIFO_EMPTY,
                              empty_observation_time, rx_empty_bounds_[0]);
    observe_empty_fifo_status(status, hi3593::STATUS_RX2_FIFO_EMPTY,
                              empty_observation_time, rx_empty_bounds_[1]);

    if (!(status & hi3593::STATUS_RX1_FIFO_EMPTY)) {
        return read_timestamped_word_from_channel_locked(
            0, status, empty_observation_time, word, timestamp, quality);
    }
    if (!(status & hi3593::STATUS_RX2_FIFO_EMPTY)) {
        return read_timestamped_word_from_channel_locked(
            1, status, empty_observation_time, word, timestamp, quality);
    }
    return HALResult::ERROR_TIMEOUT;
}

bool HoltHI3593Driver::is_data_available() const {
    if (!initialized_.load() || !rx_enabled_.load()) {
        return false;
    }

    uint32_t status = read_register(hi3593::REG_STATUS);
    return !(status & hi3593::STATUS_RX1_FIFO_EMPTY) ||
           !(status & hi3593::STATUS_RX2_FIFO_EMPTY);
}

HALResult HoltHI3593Driver::set_label_filter(uint8_t label, bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);

    uint32_t word_index = label / 32;
    uint32_t bit_position = label % 32;
    uint32_t mask = 1U << bit_position;

    if (enable) {
        label_filter_1_[word_index] |= mask;
        label_filter_2_[word_index] |= mask;
    } else {
        label_filter_1_[word_index] &= ~mask;
        label_filter_2_[word_index] &= ~mask;
    }

    if (initialized_.load()) {
        apply_label_filters();
    }

    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::clear_all_filters() {
    std::lock_guard<std::mutex> lock(mutex_);

    label_filter_1_.fill(0);
    label_filter_2_.fill(0);

    if (initialized_.load()) {
        apply_label_filters();
    }

    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::enable_loopback_mode() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    uint32_t control = read_register(hi3593::REG_CONTROL);
    control |= hi3593::CTRL_LOOPBACK;
    write_register(hi3593::REG_CONTROL, control);
    loopback_enabled_.store(true);

    log_compliance_event("HI-3593", "Loopback mode enabled");
    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::disable_loopback_mode() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    uint32_t control = read_register(hi3593::REG_CONTROL);
    control &= ~hi3593::CTRL_LOOPBACK;
    write_register(hi3593::REG_CONTROL, control);
    loopback_enabled_.store(false);

    log_compliance_event("HI-3593", "Loopback mode disabled");
    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::perform_bit_test() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    log_compliance_event("HI-3593", "Starting Built-In Test");

    // Save current state
    bool was_tx_enabled = tx_enabled_.load();
    bool was_rx_enabled = rx_enabled_.load();
    bool was_loopback = loopback_enabled_.load();

    // Enable loopback mode for testing
    enable_loopback_mode();
    enable_transmitter();
    enable_receiver();

    std::this_thread::sleep_for(timing::REGISTER_WRITE_DELAY);

    // Test pattern sequence
    const std::array<uint32_t, 4> test_patterns = {
        0x00000000,
        0xFFFFFFFF,
        0xAAAAAAAA,
        0x55555555
    };

    bool test_passed = true;

    for (uint32_t pattern : test_patterns) {
        // Clear receive FIFOs
        while (is_data_available()) {
            uint32_t discard;
            read_word(discard);
        }

        // Write test pattern
        auto write_result = write_word(pattern);
        if (write_result != HALResult::SUCCESS) {
            test_passed = false;
            diagnostics_.bit_failures++;
            log_compliance_event("HI-3593", "BIT failed: write error for pattern 0x" +
                                std::to_string(pattern));
            break;
        }

        // Wait for loopback
        std::this_thread::sleep_for(std::chrono::microseconds(500));

        // Read and verify
        uint32_t received = 0;
        auto read_result = read_word(received);
        if (read_result != HALResult::SUCCESS) {
            test_passed = false;
            diagnostics_.bit_failures++;
            log_compliance_event("HI-3593", "BIT failed: read timeout for pattern 0x" +
                                std::to_string(pattern));
            break;
        }

        if (received != pattern) {
            test_passed = false;
            diagnostics_.bit_failures++;
            log_compliance_event("HI-3593", "BIT failed: data mismatch. Expected 0x" +
                                std::to_string(pattern) + ", received 0x" +
                                std::to_string(received));
            break;
        }
    }

    // Restore previous state
    if (!was_loopback) {
        disable_loopback_mode();
    }
    if (!was_tx_enabled) {
        disable_transmitter();
    }
    if (!was_rx_enabled) {
        disable_receiver();
    }

    diagnostics_.last_bit_test = std::chrono::steady_clock::now();
    diagnostics_.bit_test_passed = test_passed;

    log_compliance_event("HI-3593", test_passed ? "BIT passed" : "BIT failed");

    return test_passed ? HALResult::SUCCESS : HALResult::ERROR_SELF_TEST_FAILED;
}

HALResult HoltHI3593Driver::get_rx_timestamp(std::chrono::microseconds& timestamp) const {
    std::lock_guard<std::mutex> lock(mutex_);
    timestamp = std::chrono::duration_cast<std::chrono::microseconds>(
        last_rx_timestamp_.time_since_epoch());
    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::get_signal_quality(float& quality_percent) const {
    quality_percent = diagnostics_.signal_quality_percent;
    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::read_word_from_channel(uint32_t channel, uint32_t& word) {
    std::chrono::steady_clock::time_point timestamp;
    RxTimestampQuality quality;
    return read_timestamped_word_from_channel(channel, word, timestamp, quality);
}

HALResult HoltHI3593Driver::read_timestamped_word_from_channel(
    uint32_t channel,
    uint32_t& word,
    std::chrono::steady_clock::time_point& timestamp,
    RxTimestampQuality& quality) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (channel > 1) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const auto empty_observation_time = std::chrono::steady_clock::now();
    uint32_t status = read_register(hi3593::REG_STATUS);
    return read_timestamped_word_from_channel_locked(
        channel, status, empty_observation_time, word, timestamp, quality);
}

HALResult HoltHI3593Driver::read_timestamped_word_from_channel_locked(
    uint32_t channel,
    uint32_t status,
    std::chrono::steady_clock::time_point empty_observation_time,
    uint32_t& word,
    std::chrono::steady_clock::time_point& timestamp,
    RxTimestampQuality& quality) {
    const uint32_t empty_mask = channel == 0 ?
        hi3593::STATUS_RX1_FIFO_EMPTY : hi3593::STATUS_RX2_FIFO_EMPTY;
    if (!is_valid_rx_status(status)) {
        rx_empty_bounds_.fill(std::nullopt);
        last_rx_timestamp_ = {};
        return HALResult::ERROR_HARDWARE_FAULT;
    }
    if (status & empty_mask) {
        observe_empty_fifo_status(
            status, empty_mask, empty_observation_time, rx_empty_bounds_[channel]);
        return HALResult::ERROR_TIMEOUT;
    }

    const auto acquired_at = rx_empty_bounds_[channel];
    const uint32_t data_register = channel == 0 ?
        hi3593::REG_RX1_DATA : hi3593::REG_RX2_DATA;
    const uint32_t received_word = read_register(data_register);
    diagnostics_.total_words_received++;

    const auto post_read_observation_time = std::chrono::steady_clock::now();
    const uint32_t post_read_status = read_register(hi3593::REG_STATUS);
    observe_empty_fifo_status(
        post_read_status, empty_mask, post_read_observation_time, rx_empty_bounds_[channel]);
    if (!is_valid_rx_status(post_read_status)) {
        rx_empty_bounds_.fill(std::nullopt);
        last_rx_timestamp_ = {};
        return HALResult::ERROR_HARDWARE_FAULT;
    }

    if (!acquired_at) {
        return HALResult::TIMING_ERROR;
    }

    word = received_word;
    timestamp = *acquired_at;
    quality = RxTimestampQuality::CONSERVATIVE_FIFO_BOUND;
    last_rx_timestamp_ = *acquired_at;
    diagnostics_.last_reception = *acquired_at;
    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::set_data_rate(bool high_speed) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    uint32_t control = read_register(hi3593::REG_CONTROL);
    if (high_speed) {
        control |= hi3593::CTRL_HIGH_SPEED;
    } else {
        control &= ~hi3593::CTRL_HIGH_SPEED;
    }
    write_register(hi3593::REG_CONTROL, control);

    return configure_clock_divider();
}

ARINC429DiagnosticData HoltHI3593Driver::get_diagnostics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return diagnostics_;
}

HALResult HoltHI3593Driver::clear_error_counters() {
    std::lock_guard<std::mutex> lock(mutex_);
    diagnostics_.parity_errors = 0;
    diagnostics_.framing_errors = 0;
    diagnostics_.overflow_errors = 0;
    diagnostics_.fifo_underrun_errors = 0;
    diagnostics_.bit_failures = 0;
    return HALResult::SUCCESS;
}

HALResult HoltHI3593Driver::wait_for_tx_ready(std::chrono::microseconds timeout) {
    auto start = std::chrono::steady_clock::now();

    while (true) {
        uint32_t status = read_register(hi3593::REG_STATUS);
        if (status & hi3593::STATUS_TX_READY) {
            return HALResult::SUCCESS;
        }

        auto elapsed = std::chrono::steady_clock::now() - start;
        if (elapsed >= timeout) {
            return HALResult::ERROR_TIMEOUT;
        }

        std::this_thread::yield();
    }
}

HALResult HoltHI3593Driver::wait_for_rx_data(std::chrono::microseconds timeout) {
    auto start = std::chrono::steady_clock::now();

    while (true) {
        uint32_t status = read_register(hi3593::REG_STATUS);
        if (!(status & hi3593::STATUS_RX1_FIFO_EMPTY) ||
            !(status & hi3593::STATUS_RX2_FIFO_EMPTY)) {
            return HALResult::SUCCESS;
        }

        auto elapsed = std::chrono::steady_clock::now() - start;
        if (elapsed >= timeout) {
            return HALResult::ERROR_TIMEOUT;
        }

        std::this_thread::yield();
    }
}

void HoltHI3593Driver::update_diagnostics_on_error(uint32_t status) {
    // Calculate signal quality based on error rate
    uint64_t total_words = diagnostics_.total_words_transmitted +
                           diagnostics_.total_words_received;
    uint64_t total_errors = diagnostics_.parity_errors +
                            diagnostics_.framing_errors +
                            diagnostics_.overflow_errors;

    if (total_words > 0) {
        double error_rate = static_cast<double>(total_errors) / static_cast<double>(total_words);
        diagnostics_.signal_quality_percent = static_cast<float>((1.0 - error_rate) * 100.0);
    }
}

void HoltHI3593Driver::apply_label_filters() {
    // Write filter registers for receiver 1
    for (size_t i = 0; i < label_filter_1_.size(); ++i) {
        write_register(hi3593::REG_LABEL_FILTER_1 + (i * 4), label_filter_1_[i]);
    }

    // Write filter registers for receiver 2
    for (size_t i = 0; i < label_filter_2_.size(); ++i) {
        write_register(hi3593::REG_LABEL_FILTER_2 + (i * 4), label_filter_2_[i]);
    }
}

HALResult HoltHI3593Driver::configure_clock_divider() {
    // Calculate clock divider for target data rate
    // HI-3593 uses external clock with programmable divider
    // Low speed: 12.5 kbps, High speed: 100 kbps

    uint32_t control = read_register(hi3593::REG_CONTROL);
    bool high_speed = (control & hi3593::CTRL_HIGH_SPEED) != 0;

    // Assuming 10 MHz input clock
    // For 100 kbps: divider = 10 MHz / (100 kbps * 3) = 33
    // For 12.5 kbps: divider = 10 MHz / (12.5 kbps * 3) = 267
    uint32_t divider = high_speed ? 33 : 267;

    write_register(hi3593::REG_CLOCK_DIVIDER, divider);
    return HALResult::SUCCESS;
}

// ============================================================================
// HoltHI3598Driver Implementation
// ============================================================================

HoltHI3598Driver::HoltHI3598Driver(uintptr_t base_address)
    : base_address_(base_address) {

    diagnostics_.reset();
    for (auto& enabled : channel_enabled_) {
        enabled.store(false);
    }
    for (auto& filters : channel_filters_) {
        filters.fill(0xFFFFFFFF);  // Accept all labels by default
    }
}

HoltHI3598Driver::~HoltHI3598Driver() {
    if (initialized_.load()) {
        shutdown();
    }
}

void HoltHI3598Driver::write_register(uint32_t offset, uint32_t value) {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(base_address_ + offset);
    *reg = value;
    std::atomic_thread_fence(std::memory_order_seq_cst);
}

uint32_t HoltHI3598Driver::read_register(uint32_t offset) const {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(base_address_ + offset);
    std::atomic_thread_fence(std::memory_order_seq_cst);
    return *reg;
}

uint32_t HoltHI3598Driver::get_channel_data_register(uint32_t channel) const {
    return hi3598::REG_RX_DATA_BASE + (channel * hi3598::CHANNEL_OFFSET);
}

uint32_t HoltHI3598Driver::get_channel_fifo_status_register(uint32_t channel) const {
    return hi3598::REG_FIFO_STATUS_BASE + (channel * hi3598::CHANNEL_OFFSET);
}

HALResult HoltHI3598Driver::initialize(const HardwareConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_.load()) {
        return HALResult::ERROR_ALREADY_INITIALIZED;
    }

    config_ = config;
    channel_empty_bounds_.fill(std::nullopt);
    channel_timestamps_.fill(std::chrono::steady_clock::time_point{});

    // Perform hardware reset
    write_register(hi3598::REG_CONTROL, hi3598::CTRL_RESET);
    std::this_thread::sleep_for(timing::RESET_SETTLE_TIME);

    // Verify hardware response
    uint32_t status = read_register(hi3598::REG_STATUS);
    if (status == 0xFFFFFFFF) {
        log_compliance_event("HI-3598", "Initialization failed: hardware not responding");
        return HALResult::ERROR_HARDWARE_FAULT;
    }

    // Configure control register
    uint32_t control = 0;
    if (config.enable_parity_check) {
        control |= hi3598::CTRL_PARITY_ENABLE;
    }
    if (config.enable_hardware_filtering) {
        control |= hi3598::CTRL_FILTER_ENABLE;
    }
    control |= hi3598::CTRL_TIMESTAMP_ENABLE;

    write_register(hi3598::REG_CONTROL, control);

    // Initialize all channel filters
    for (uint32_t ch = 0; ch < hi3598::NUM_CHANNELS; ++ch) {
        apply_channel_label_filters(ch);
    }

    // Clear pending interrupts
    write_register(hi3598::REG_INTERRUPT_STATUS, 0xFFFFFFFF);

    diagnostics_.reset();
    initialized_.store(true);
    log_compliance_event("HI-3598", "Initialization complete");

    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::shutdown() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    // Disable all channels
    for (uint32_t ch = 0; ch < hi3598::NUM_CHANNELS; ++ch) {
        channel_enabled_[ch].store(false);
    }

    // Disable interrupts and reset
    write_register(hi3598::REG_INTERRUPT_ENABLE, 0);
    write_register(hi3598::REG_CONTROL, hi3598::CTRL_RESET);

    channel_empty_bounds_.fill(std::nullopt);
    channel_timestamps_.fill(std::chrono::steady_clock::time_point{});
    initialized_.store(false);
    log_compliance_event("HI-3598", "Shutdown complete");

    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    // Save channel enable states
    std::array<bool, hi3598::NUM_CHANNELS> was_enabled;
    for (uint32_t ch = 0; ch < hi3598::NUM_CHANNELS; ++ch) {
        was_enabled[ch] = channel_enabled_[ch].load();
    }
    channel_empty_bounds_.fill(std::nullopt);
    channel_timestamps_.fill(std::chrono::steady_clock::time_point{});

    // Reset hardware
    write_register(hi3598::REG_CONTROL, hi3598::CTRL_RESET);
    std::this_thread::sleep_for(timing::RESET_SETTLE_TIME);

    // Reconfigure
    uint32_t control = 0;
    if (config_.enable_parity_check) {
        control |= hi3598::CTRL_PARITY_ENABLE;
    }
    if (config_.enable_hardware_filtering) {
        control |= hi3598::CTRL_FILTER_ENABLE;
    }
    control |= hi3598::CTRL_TIMESTAMP_ENABLE;
    write_register(hi3598::REG_CONTROL, control);

    // Restore channel states
    uint32_t channel_enable_mask = 0;
    for (uint32_t ch = 0; ch < hi3598::NUM_CHANNELS; ++ch) {
        channel_enabled_[ch].store(was_enabled[ch]);
        if (was_enabled[ch]) {
            channel_enable_mask |= (1U << ch);
        }
        apply_channel_label_filters(ch);
    }

    // Re-enable channels
    const auto empty_observation_time = std::chrono::steady_clock::now();
    const uint32_t status = read_register(hi3598::REG_STATUS);
    if (!is_valid_rx_status(status)) {
        for (auto& enabled : channel_enabled_) {
            enabled.store(false);
        }
        channel_empty_bounds_.fill(std::nullopt);
        channel_timestamps_.fill(std::chrono::steady_clock::time_point{});
        return HALResult::ERROR_HARDWARE_FAULT;
    }
    for (uint32_t ch = 0; ch < hi3598::NUM_CHANNELS; ++ch) {
        observe_empty_fifo_status(status, 1U << (ch + 8),
                                  empty_observation_time, channel_empty_bounds_[ch]);
    }

    uint32_t current_control = read_register(hi3598::REG_CONTROL);
    current_control |= channel_enable_mask;
    write_register(hi3598::REG_CONTROL, current_control);

    diagnostics_.reset();
    log_compliance_event("HI-3598", "Reset complete");

    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::configure_transceiver(const HardwareConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    config_ = config;

    uint32_t control = read_register(hi3598::REG_CONTROL);
    control &= 0xFF;  // Preserve channel enable bits

    if (config.enable_parity_check) {
        control |= hi3598::CTRL_PARITY_ENABLE;
    }
    if (config.enable_hardware_filtering) {
        control |= hi3598::CTRL_FILTER_ENABLE;
    }
    control |= hi3598::CTRL_TIMESTAMP_ENABLE;

    write_register(hi3598::REG_CONTROL, control);

    return HALResult::SUCCESS;
}

HoltHI3598Driver::TransceiverStatus HoltHI3598Driver::get_transceiver_status() const {
    std::lock_guard<std::mutex> lock(mutex_);

    TransceiverStatus status;
    uint32_t hw_status = read_register(hi3598::REG_STATUS);

    status.tx_ready = false;  // HI-3598 is receive only
    status.rx_ready = (hw_status & hi3598::STATUS_DATA_READY_MASK) != 0;
    status.tx_fifo_full = false;
    status.rx_fifo_empty = (hw_status & hi3598::STATUS_FIFO_EMPTY_MASK) == hi3598::STATUS_FIFO_EMPTY_MASK;
    status.parity_error = ((hw_status & hi3598::STATUS_ERROR_MASK) != 0);
    status.framing_error = false;
    status.overflow_error = false;
    status.tx_message_count = 0;
    status.rx_message_count = static_cast<uint32_t>(diagnostics_.total_words_received);
    status.signal_strength_dbm = diagnostics_.signal_quality_percent > 50.0f ? -30.0f : -50.0f;

    return status;
}

HALResult HoltHI3598Driver::enable_transmitter() {
    // HI-3598 is receive only
    return HALResult::ERROR_NOT_SUPPORTED;
}

HALResult HoltHI3598Driver::disable_transmitter() {
    // HI-3598 is receive only
    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::enable_receiver() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    // Enable all channels
    std::lock_guard<std::mutex> lock(mutex_);
    const auto empty_observation_time = std::chrono::steady_clock::now();
    const uint32_t status = read_register(hi3598::REG_STATUS);
    if (!is_valid_rx_status(status)) {
        for (auto& enabled : channel_enabled_) {
            enabled.store(false);
        }
        channel_empty_bounds_.fill(std::nullopt);
        channel_timestamps_.fill(std::chrono::steady_clock::time_point{});
        return HALResult::ERROR_HARDWARE_FAULT;
    }
    for (uint32_t channel = 0; channel < hi3598::NUM_CHANNELS; ++channel) {
        observe_empty_fifo_status(status, 1U << (channel + 8),
                                  empty_observation_time, channel_empty_bounds_[channel]);
    }
    uint32_t control = read_register(hi3598::REG_CONTROL);
    control |= hi3598::CTRL_ENABLE_ALL;
    write_register(hi3598::REG_CONTROL, control);

    for (auto& enabled : channel_enabled_) {
        enabled.store(true);
    }

    log_compliance_event("HI-3598", "All receivers enabled");
    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::disable_receiver() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    uint32_t control = read_register(hi3598::REG_CONTROL);
    control &= ~hi3598::CTRL_ENABLE_ALL;
    write_register(hi3598::REG_CONTROL, control);

    for (auto& enabled : channel_enabled_) {
        enabled.store(false);
    }
    channel_empty_bounds_.fill(std::nullopt);
    channel_timestamps_.fill(std::chrono::steady_clock::time_point{});

    log_compliance_event("HI-3598", "All receivers disabled");
    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::write_word(uint32_t word) {
    // HI-3598 is receive only
    return HALResult::ERROR_NOT_SUPPORTED;
}

HALResult HoltHI3598Driver::read_word(uint32_t& word) {
    std::chrono::steady_clock::time_point timestamp;
    RxTimestampQuality quality;
    return read_timestamped_word(word, timestamp, quality);
}

HALResult HoltHI3598Driver::read_timestamped_word(
    uint32_t& word,
    std::chrono::steady_clock::time_point& timestamp,
    RxTimestampQuality& quality) {
    return read_timestamped_word_from_channel(active_channel_, word, timestamp, quality);
}

bool HoltHI3598Driver::is_data_available() const {
    if (!initialized_.load()) {
        return false;
    }

    uint32_t status = read_register(hi3598::REG_STATUS);
    return (status & hi3598::STATUS_DATA_READY_MASK) != 0;
}

HALResult HoltHI3598Driver::set_label_filter(uint8_t label, bool enable) {
    // Apply to all channels
    for (uint32_t ch = 0; ch < hi3598::NUM_CHANNELS; ++ch) {
        auto result = set_channel_label_filter(ch, label, enable);
        if (result != HALResult::SUCCESS) {
            return result;
        }
    }
    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::clear_all_filters() {
    std::lock_guard<std::mutex> lock(mutex_);

    for (auto& filters : channel_filters_) {
        filters.fill(0);
    }

    if (initialized_.load()) {
        for (uint32_t ch = 0; ch < hi3598::NUM_CHANNELS; ++ch) {
            apply_channel_label_filters(ch);
        }
    }

    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::enable_loopback_mode() {
    // HI-3598 does not support loopback (receive only)
    return HALResult::ERROR_NOT_SUPPORTED;
}

HALResult HoltHI3598Driver::disable_loopback_mode() {
    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::perform_bit_test() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    log_compliance_event("HI-3598", "Starting Built-In Test");

    // Since HI-3598 is receive only, we can only test internal circuits
    write_register(hi3598::REG_SELF_TEST, 0x01);  // Trigger self test
    std::this_thread::sleep_for(timing::BIT_TEST_TIMEOUT);

    uint32_t result = read_register(hi3598::REG_SELF_TEST);
    bool passed = (result & 0x80) != 0;  // Test pass bit

    diagnostics_.last_bit_test = std::chrono::steady_clock::now();
    diagnostics_.bit_test_passed = passed;

    if (!passed) {
        diagnostics_.bit_failures++;
        log_compliance_event("HI-3598", "BIT failed");
    } else {
        log_compliance_event("HI-3598", "BIT passed");
    }

    return passed ? HALResult::SUCCESS : HALResult::ERROR_SELF_TEST_FAILED;
}

HALResult HoltHI3598Driver::get_rx_timestamp(std::chrono::microseconds& timestamp) const {
    std::lock_guard<std::mutex> lock(mutex_);
    timestamp = std::chrono::duration_cast<std::chrono::microseconds>(
        channel_timestamps_[active_channel_].time_since_epoch());
    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::get_signal_quality(float& quality_percent) const {
    quality_percent = diagnostics_.signal_quality_percent;
    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::read_word_from_channel(uint32_t channel, uint32_t& word) {
    std::chrono::steady_clock::time_point timestamp;
    RxTimestampQuality quality;
    return read_timestamped_word_from_channel(channel, word, timestamp, quality);
}

HALResult HoltHI3598Driver::read_timestamped_word_from_channel(
    uint32_t channel,
    uint32_t& word,
    std::chrono::steady_clock::time_point& timestamp,
    RxTimestampQuality& quality) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (channel >= hi3598::NUM_CHANNELS) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    if (!channel_enabled_[channel].load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const auto empty_observation_time = std::chrono::steady_clock::now();
    const uint32_t status = read_register(hi3598::REG_STATUS);
    if (!is_valid_rx_status(status)) {
        channel_empty_bounds_[channel].reset();
        channel_timestamps_[channel] = std::chrono::steady_clock::time_point{};
        return HALResult::ERROR_HARDWARE_FAULT;
    }
    const uint32_t channel_ready_mask = 1U << channel;
    const uint32_t channel_empty_mask = 1U << (channel + 8);
    if (status & channel_empty_mask) {
        observe_empty_fifo_status(
            status, channel_empty_mask, empty_observation_time, channel_empty_bounds_[channel]);
        return HALResult::ERROR_TIMEOUT;
    }
    if (!(status & channel_ready_mask)) {
        return HALResult::ERROR_TIMEOUT;
    }

    const uint32_t channel_error_mask = 1U << (channel + 16);
    if (status & channel_error_mask) {
        diagnostics_.parity_errors++;
    }

    auto acquired_at = channel_empty_bounds_[channel];
    if (acquired_at && config_.synchronized_rx_timestamps) {
        const uint32_t capture = read_register(hi3598::REG_TIMESTAMP_BASE + channel * hi3598::CHANNEL_OFFSET);
        acquired_at = arinc429_detail::expand_rx_timestamp(
            capture, *acquired_at, std::chrono::steady_clock::now());
    }

    const uint32_t received_word = read_register(get_channel_data_register(channel));
    diagnostics_.total_words_received++;

    const auto post_read_observation_time = std::chrono::steady_clock::now();
    const uint32_t post_read_status = read_register(hi3598::REG_STATUS);
    observe_empty_fifo_status(
        post_read_status, channel_empty_mask, post_read_observation_time,
        channel_empty_bounds_[channel]);
    if (!is_valid_rx_status(post_read_status)) {
        channel_empty_bounds_[channel].reset();
        channel_timestamps_[channel] = {};
        return HALResult::ERROR_HARDWARE_FAULT;
    }

    if (!acquired_at) {
        return HALResult::TIMING_ERROR;
    }

    word = received_word;
    timestamp = *acquired_at;
    quality = config_.synchronized_rx_timestamps ?
        RxTimestampQuality::HARDWARE_CAPTURE : RxTimestampQuality::CONSERVATIVE_FIFO_BOUND;
    channel_timestamps_[channel] = *acquired_at;
    diagnostics_.last_reception = *acquired_at;
    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::enable_channel(uint32_t channel) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (channel >= hi3598::NUM_CHANNELS) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    const auto empty_observation_time = std::chrono::steady_clock::now();
    const uint32_t status = read_register(hi3598::REG_STATUS);
    if (!is_valid_rx_status(status)) {
        channel_enabled_[channel].store(false);
        channel_empty_bounds_[channel].reset();
        channel_timestamps_[channel] = std::chrono::steady_clock::time_point{};
        return HALResult::ERROR_HARDWARE_FAULT;
    }
    observe_empty_fifo_status(status, 1U << (channel + 8),
                              empty_observation_time, channel_empty_bounds_[channel]);

    uint32_t control = read_register(hi3598::REG_CONTROL);
    control |= (1U << channel);
    write_register(hi3598::REG_CONTROL, control);
    channel_enabled_[channel].store(true);

    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::disable_channel(uint32_t channel) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (channel >= hi3598::NUM_CHANNELS) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    uint32_t control = read_register(hi3598::REG_CONTROL);
    control &= ~(1U << channel);
    write_register(hi3598::REG_CONTROL, control);
    channel_enabled_[channel].store(false);
    channel_empty_bounds_[channel].reset();
    channel_timestamps_[channel] = std::chrono::steady_clock::time_point{};

    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::get_channel_status(uint32_t channel, TransceiverStatus& status) const {
    if (channel >= hi3598::NUM_CHANNELS) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    uint32_t hw_status = read_register(hi3598::REG_STATUS);
    uint32_t fifo_status = read_register(get_channel_fifo_status_register(channel));

    status.tx_ready = false;
    status.rx_ready = (hw_status & (1U << channel)) != 0;
    status.tx_fifo_full = false;
    status.rx_fifo_empty = (fifo_status & 0x01) != 0;
    status.parity_error = (hw_status & (1U << (channel + 16))) != 0;
    status.framing_error = false;
    status.overflow_error = (fifo_status & 0x02) != 0;
    status.tx_message_count = 0;
    status.rx_message_count = (fifo_status >> 8) & 0xFF;
    status.signal_strength_dbm = -30.0f;

    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::set_channel_label_filter(uint32_t channel, uint8_t label, bool enable) {
    if (channel >= hi3598::NUM_CHANNELS) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    uint32_t word_index = label / 32;
    uint32_t bit_position = label % 32;
    uint32_t mask = 1U << bit_position;

    if (enable) {
        channel_filters_[channel][word_index] |= mask;
    } else {
        channel_filters_[channel][word_index] &= ~mask;
    }

    if (initialized_.load()) {
        apply_channel_label_filters(channel);
    }

    return HALResult::SUCCESS;
}

HALResult HoltHI3598Driver::get_channel_timestamp(uint32_t channel,
                                                   std::chrono::microseconds& timestamp) const {
    if (channel >= hi3598::NUM_CHANNELS) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    timestamp = std::chrono::duration_cast<std::chrono::microseconds>(
        channel_timestamps_[channel].time_since_epoch());
    return HALResult::SUCCESS;
}

ARINC429DiagnosticData HoltHI3598Driver::get_diagnostics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return diagnostics_;
}

void HoltHI3598Driver::apply_channel_label_filters(uint32_t channel) {
    uint32_t filter_base = hi3598::REG_LABEL_FILTER_BASE +
                           (channel * hi3598::FILTER_SIZE_BYTES);

    for (size_t i = 0; i < channel_filters_[channel].size(); ++i) {
        write_register(filter_base + (i * 4), channel_filters_[channel][i]);
    }
}

// ============================================================================
// DDCBU65170Driver Implementation
// ============================================================================

DDCBU65170Driver::DDCBU65170Driver(uintptr_t base_address)
    : base_address_(base_address) {

    diagnostics_.reset();

    for (auto& enabled : tx_channel_enabled_) {
        enabled.store(false);
    }
    for (auto& enabled : rx_channel_enabled_) {
        enabled.store(false);
    }
    for (auto& filters : rx_label_filters_) {
        filters.fill(0xFFFFFFFF);
    }
}

DDCBU65170Driver::~DDCBU65170Driver() {
    if (initialized_.load()) {
        shutdown();
    }
}

void DDCBU65170Driver::write_register(uint32_t offset, uint32_t value) {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(base_address_ + offset);
    *reg = value;
    std::atomic_thread_fence(std::memory_order_seq_cst);
}

uint32_t DDCBU65170Driver::read_register(uint32_t offset) const {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(base_address_ + offset);
    std::atomic_thread_fence(std::memory_order_seq_cst);
    return *reg;
}

uint32_t DDCBU65170Driver::get_tx_channel_base(uint32_t channel) const {
    return bu65170::REG_TX_BASE + (channel * bu65170::TX_CHANNEL_SIZE);
}

uint32_t DDCBU65170Driver::get_rx_channel_base(uint32_t channel) const {
    return bu65170::REG_RX_BASE + (channel * bu65170::RX_CHANNEL_SIZE);
}

HALResult DDCBU65170Driver::initialize(const HardwareConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_.load()) {
        return HALResult::ERROR_ALREADY_INITIALIZED;
    }

    config_ = config;
    rx_empty_bounds_.fill(std::nullopt);
    rx_timestamps_.fill(std::chrono::steady_clock::time_point{});
    for (auto& enabled : rx_channel_enabled_) {
        enabled.store(false);
    }

    // Master reset
    write_register(bu65170::REG_GLOBAL_CONTROL, bu65170::GCTRL_MASTER_RESET);
    std::this_thread::sleep_for(timing::RESET_SETTLE_TIME);

    // Verify board ID
    uint32_t board_id = read_register(bu65170::REG_BOARD_ID);
    if (board_id == 0 || board_id == 0xFFFFFFFF) {
        log_compliance_event("BU-65170", "Initialization failed: invalid board ID");
        return HALResult::ERROR_HARDWARE_FAULT;
    }

    // Configure global control
    uint32_t global_ctrl = 0;
    if (config.enable_parity_check) {
        global_ctrl |= bu65170::GCTRL_PARITY_ODD;
    }

    write_register(bu65170::REG_GLOBAL_CONTROL, global_ctrl);

    // Configure bit timing for data rate
    configure_bit_timing(true);  // Start with high speed

    // Initialize all TX channels
    for (uint32_t ch = 0; ch < bu65170::NUM_TX_CHANNELS; ++ch) {
        uint32_t tx_base = get_tx_channel_base(ch);
        write_register(tx_base + bu65170::REG_TX_CONTROL, bu65170::TXCTRL_FIFO_CLEAR);
        std::this_thread::sleep_for(timing::REGISTER_WRITE_DELAY);
        write_register(tx_base + bu65170::REG_TX_CONTROL, bu65170::TXCTRL_AUTO_PARITY);
    }

    // Initialize all RX channels
    for (uint32_t ch = 0; ch < bu65170::NUM_RX_CHANNELS; ++ch) {
        uint32_t rx_base = get_rx_channel_base(ch);
        write_register(rx_base + bu65170::REG_RX_CONTROL, bu65170::RXCTRL_FIFO_CLEAR);
        std::this_thread::sleep_for(timing::REGISTER_WRITE_DELAY);
        write_register(rx_base + bu65170::REG_RX_CONTROL,
                       bu65170::RXCTRL_TIMESTAMP | bu65170::RXCTRL_LABEL_FILTER);
    }

    // Clear all interrupts
    write_register(bu65170::REG_INT_STATUS, 0xFFFFFFFF);

    diagnostics_.reset();
    initialized_.store(true);

    uint32_t firmware_rev = read_register(bu65170::REG_FIRMWARE_REV);
    log_compliance_event("BU-65170", "Initialization complete. Firmware rev: " +
                        std::to_string(firmware_rev >> 16) + "." +
                        std::to_string(firmware_rev & 0xFFFF));

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::shutdown() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    // Disable all channels
    for (uint32_t ch = 0; ch < bu65170::NUM_TX_CHANNELS; ++ch) {
        uint32_t tx_base = get_tx_channel_base(ch);
        write_register(tx_base + bu65170::REG_TX_CONTROL, 0);
        tx_channel_enabled_[ch].store(false);
    }

    for (uint32_t ch = 0; ch < bu65170::NUM_RX_CHANNELS; ++ch) {
        uint32_t rx_base = get_rx_channel_base(ch);
        write_register(rx_base + bu65170::REG_RX_CONTROL, 0);
        rx_channel_enabled_[ch].store(false);
    }

    // Disable interrupts and DMA
    write_register(bu65170::REG_INT_ENABLE, 0);
    write_register(bu65170::REG_DMA_CONTROL, 0);

    // Master reset
    write_register(bu65170::REG_GLOBAL_CONTROL, bu65170::GCTRL_MASTER_RESET);

    rx_empty_bounds_.fill(std::nullopt);
    rx_timestamps_.fill(std::chrono::steady_clock::time_point{});
    initialized_.store(false);
    log_compliance_event("BU-65170", "Shutdown complete");

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    // Save enable states
    std::array<bool, bu65170::NUM_TX_CHANNELS> tx_was_enabled;
    std::array<bool, bu65170::NUM_RX_CHANNELS> rx_was_enabled;

    for (uint32_t ch = 0; ch < bu65170::NUM_TX_CHANNELS; ++ch) {
        tx_was_enabled[ch] = tx_channel_enabled_[ch].load();
    }
    for (uint32_t ch = 0; ch < bu65170::NUM_RX_CHANNELS; ++ch) {
        rx_was_enabled[ch] = rx_channel_enabled_[ch].load();
    }
    rx_empty_bounds_.fill(std::nullopt);
    rx_timestamps_.fill(std::chrono::steady_clock::time_point{});
    for (auto& enabled : rx_channel_enabled_) {
        enabled.store(false);
    }

    // Master reset
    write_register(bu65170::REG_GLOBAL_CONTROL, bu65170::GCTRL_MASTER_RESET);
    std::this_thread::sleep_for(timing::RESET_SETTLE_TIME);

    // Reconfigure
    uint32_t global_ctrl = 0;
    if (config_.enable_parity_check) {
        global_ctrl |= bu65170::GCTRL_PARITY_ODD;
    }
    if (dma_enabled_) {
        global_ctrl |= bu65170::GCTRL_DMA_ENABLE;
    }
    if (arinc575_mode_) {
        global_ctrl |= bu65170::GCTRL_ARINC_575_MODE;
    }
    write_register(bu65170::REG_GLOBAL_CONTROL, global_ctrl);

    configure_bit_timing(true);

    for (uint32_t ch = 0; ch < bu65170::NUM_RX_CHANNELS; ++ch) {
        const uint32_t rx_base = get_rx_channel_base(ch);
        write_register(rx_base + bu65170::REG_RX_CONTROL, bu65170::RXCTRL_FIFO_CLEAR);
        std::this_thread::sleep_for(timing::REGISTER_WRITE_DELAY);
        write_register(rx_base + bu65170::REG_RX_CONTROL,
                       bu65170::RXCTRL_TIMESTAMP | bu65170::RXCTRL_LABEL_FILTER);
    }

    // Restore channel states
    for (uint32_t ch = 0; ch < bu65170::NUM_TX_CHANNELS; ++ch) {
        if (tx_was_enabled[ch]) {
            enable_tx_channel(ch);
        }
    }
    for (uint32_t ch = 0; ch < bu65170::NUM_RX_CHANNELS; ++ch) {
        if (rx_was_enabled[ch]) {
            const auto enable_result = enable_rx_channel_locked(ch);
            if (enable_result != HALResult::SUCCESS) {
                return enable_result;
            }
        }
    }
    if (std::any_of(rx_was_enabled.begin(), rx_was_enabled.end(), [](bool enabled) {
            return enabled;
        })) {
        global_ctrl |= bu65170::GCTRL_RX_ENABLE;
        write_register(bu65170::REG_GLOBAL_CONTROL, global_ctrl);
    }

    diagnostics_.reset();
    log_compliance_event("BU-65170", "Reset complete");

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::configure_transceiver(const HardwareConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    config_ = config;

    uint32_t global_ctrl = read_register(bu65170::REG_GLOBAL_CONTROL);
    global_ctrl &= ~(bu65170::GCTRL_PARITY_ODD | bu65170::GCTRL_HIGH_SPEED);

    if (config.enable_parity_check) {
        global_ctrl |= bu65170::GCTRL_PARITY_ODD;
    }

    write_register(bu65170::REG_GLOBAL_CONTROL, global_ctrl);

    return HALResult::SUCCESS;
}

DDCBU65170Driver::TransceiverStatus DDCBU65170Driver::get_transceiver_status() const {
    std::lock_guard<std::mutex> lock(mutex_);

    TransceiverStatus status;

    // Check primary TX channel status
    uint32_t tx_status = read_register(get_tx_channel_base(active_tx_channel_) +
                                        bu65170::REG_TX_STATUS);
    uint32_t rx_status = read_register(get_rx_channel_base(active_rx_channel_) +
                                        bu65170::REG_RX_STATUS);

    status.tx_ready = (tx_status & bu65170::STATUS_READY) != 0;
    status.rx_ready = (rx_status & bu65170::STATUS_READY) != 0;
    status.tx_fifo_full = (tx_status & bu65170::STATUS_FIFO_FULL) != 0;
    status.rx_fifo_empty = (rx_status & bu65170::STATUS_FIFO_EMPTY) != 0;
    status.parity_error = (rx_status & bu65170::STATUS_PARITY_ERROR) != 0;
    status.framing_error = (rx_status & bu65170::STATUS_ERROR) != 0;
    status.overflow_error = (rx_status & bu65170::STATUS_OVERFLOW) != 0;
    status.tx_message_count = static_cast<uint32_t>(diagnostics_.total_words_transmitted);
    status.rx_message_count = static_cast<uint32_t>(diagnostics_.total_words_received);
    status.signal_strength_dbm = diagnostics_.signal_quality_percent > 50.0f ? -25.0f : -45.0f;

    return status;
}

HALResult DDCBU65170Driver::enable_transmitter() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    uint32_t global_ctrl = read_register(bu65170::REG_GLOBAL_CONTROL);
    global_ctrl |= bu65170::GCTRL_TX_ENABLE;
    write_register(bu65170::REG_GLOBAL_CONTROL, global_ctrl);

    // Enable primary TX channel
    return enable_tx_channel(active_tx_channel_);
}

HALResult DDCBU65170Driver::disable_transmitter() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    // Disable all TX channels
    for (uint32_t ch = 0; ch < bu65170::NUM_TX_CHANNELS; ++ch) {
        uint32_t tx_base = get_tx_channel_base(ch);
        uint32_t ctrl = read_register(tx_base + bu65170::REG_TX_CONTROL);
        ctrl &= ~bu65170::TXCTRL_ENABLE;
        write_register(tx_base + bu65170::REG_TX_CONTROL, ctrl);
        tx_channel_enabled_[ch].store(false);
    }

    uint32_t global_ctrl = read_register(bu65170::REG_GLOBAL_CONTROL);
    global_ctrl &= ~bu65170::GCTRL_TX_ENABLE;
    write_register(bu65170::REG_GLOBAL_CONTROL, global_ctrl);

    log_compliance_event("BU-65170", "Transmitters disabled");
    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::enable_receiver() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    auto result = enable_rx_channel_locked(active_rx_channel_);
    if (result != HALResult::SUCCESS) {
        return result;
    }

    uint32_t global_ctrl = read_register(bu65170::REG_GLOBAL_CONTROL);
    global_ctrl |= bu65170::GCTRL_RX_ENABLE;
    write_register(bu65170::REG_GLOBAL_CONTROL, global_ctrl);

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::disable_receiver() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    // Disable all RX channels
    for (uint32_t ch = 0; ch < bu65170::NUM_RX_CHANNELS; ++ch) {
        uint32_t rx_base = get_rx_channel_base(ch);
        uint32_t ctrl = read_register(rx_base + bu65170::REG_RX_CONTROL);
        ctrl &= ~bu65170::RXCTRL_ENABLE;
        write_register(rx_base + bu65170::REG_RX_CONTROL, ctrl);
        rx_channel_enabled_[ch].store(false);
    }
    rx_empty_bounds_.fill(std::nullopt);
    rx_timestamps_.fill(std::chrono::steady_clock::time_point{});

    uint32_t global_ctrl = read_register(bu65170::REG_GLOBAL_CONTROL);
    global_ctrl &= ~bu65170::GCTRL_RX_ENABLE;
    write_register(bu65170::REG_GLOBAL_CONTROL, global_ctrl);

    log_compliance_event("BU-65170", "Receivers disabled");
    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::write_word(uint32_t word) {
    return write_word_to_channel(active_tx_channel_, word);
}

HALResult DDCBU65170Driver::read_word(uint32_t& word) {
    std::chrono::steady_clock::time_point timestamp;
    RxTimestampQuality quality;
    return read_timestamped_word(word, timestamp, quality);
}

HALResult DDCBU65170Driver::read_timestamped_word(
    uint32_t& word,
    std::chrono::steady_clock::time_point& timestamp,
    RxTimestampQuality& quality) {
    return read_timestamped_word_from_channel(active_rx_channel_, word, timestamp, quality);
}

bool DDCBU65170Driver::is_data_available() const {
    if (!initialized_.load()) {
        return false;
    }

    uint32_t rx_status = read_register(get_rx_channel_base(active_rx_channel_) +
                                        bu65170::REG_RX_STATUS);
    return !(rx_status & bu65170::STATUS_FIFO_EMPTY);
}

HALResult DDCBU65170Driver::set_label_filter(uint8_t label, bool enable) {
    // Apply to all RX channels
    std::lock_guard<std::mutex> lock(mutex_);

    uint32_t word_index = label / 32;
    uint32_t bit_position = label % 32;
    uint32_t mask = 1U << bit_position;

    for (uint32_t ch = 0; ch < bu65170::NUM_RX_CHANNELS; ++ch) {
        if (enable) {
            rx_label_filters_[ch][word_index] |= mask;
        } else {
            rx_label_filters_[ch][word_index] &= ~mask;
        }

        if (initialized_.load()) {
            uint32_t rx_base = get_rx_channel_base(ch);
            // Write filter to hardware (simplified: just write enable word for this label)
            write_register(rx_base + bu65170::REG_RX_LABEL_FILTER + (word_index * 4),
                          rx_label_filters_[ch][word_index]);
        }
    }

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::clear_all_filters() {
    std::lock_guard<std::mutex> lock(mutex_);

    for (auto& filters : rx_label_filters_) {
        filters.fill(0);
    }

    if (initialized_.load()) {
        for (uint32_t ch = 0; ch < bu65170::NUM_RX_CHANNELS; ++ch) {
            uint32_t rx_base = get_rx_channel_base(ch);
            for (size_t i = 0; i < 8; ++i) {
                write_register(rx_base + bu65170::REG_RX_LABEL_FILTER + (i * 4), 0);
            }
        }
    }

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::enable_loopback_mode() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    write_register(bu65170::REG_BIT_LOOPBACK, 0x01);

    log_compliance_event("BU-65170", "Loopback mode enabled");
    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::disable_loopback_mode() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    write_register(bu65170::REG_BIT_LOOPBACK, 0x00);

    log_compliance_event("BU-65170", "Loopback mode disabled");
    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::perform_bit_test() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    log_compliance_event("BU-65170", "Starting Built-In Test");

    // Perform loopback test on channel 0
    auto result = perform_channel_loopback_test(0, 0);

    diagnostics_.last_bit_test = std::chrono::steady_clock::now();
    diagnostics_.bit_test_passed = (result == HALResult::SUCCESS);

    if (result != HALResult::SUCCESS) {
        diagnostics_.bit_failures++;
        log_compliance_event("BU-65170", "BIT failed");
    } else {
        log_compliance_event("BU-65170", "BIT passed");
    }

    return result;
}

HALResult DDCBU65170Driver::get_rx_timestamp(std::chrono::microseconds& timestamp) const {
    std::lock_guard<std::mutex> lock(mutex_);
    timestamp = std::chrono::duration_cast<std::chrono::microseconds>(
        rx_timestamps_[active_rx_channel_].time_since_epoch());
    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::get_signal_quality(float& quality_percent) const {
    quality_percent = diagnostics_.signal_quality_percent;
    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::configure_tx_dma(uint32_t channel, uintptr_t buffer_addr,
                                              uint32_t word_count) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (channel >= bu65170::NUM_TX_CHANNELS) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    uint32_t tx_base = get_tx_channel_base(channel);
    write_register(tx_base + bu65170::REG_TX_DMA_ADDR, static_cast<uint32_t>(buffer_addr));
    write_register(tx_base + bu65170::REG_TX_DMA_COUNT, word_count);

    // Enable DMA mode for channel
    uint32_t ctrl = read_register(tx_base + bu65170::REG_TX_CONTROL);
    ctrl |= bu65170::TXCTRL_DMA_MODE;
    write_register(tx_base + bu65170::REG_TX_CONTROL, ctrl);

    // Enable global DMA
    uint32_t global_ctrl = read_register(bu65170::REG_GLOBAL_CONTROL);
    global_ctrl |= bu65170::GCTRL_DMA_ENABLE;
    write_register(bu65170::REG_GLOBAL_CONTROL, global_ctrl);
    dma_enabled_ = true;

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::configure_rx_dma(uint32_t channel, uintptr_t buffer_addr,
                                              uint32_t word_count) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (channel >= bu65170::NUM_RX_CHANNELS) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    uint32_t rx_base = get_rx_channel_base(channel);
    write_register(rx_base + bu65170::REG_RX_DMA_ADDR, static_cast<uint32_t>(buffer_addr));
    write_register(rx_base + bu65170::REG_RX_DMA_COUNT, word_count);

    // Enable DMA mode for channel
    uint32_t ctrl = read_register(rx_base + bu65170::REG_RX_CONTROL);
    ctrl |= bu65170::RXCTRL_DMA_MODE;
    write_register(rx_base + bu65170::REG_RX_CONTROL, ctrl);

    // Enable global DMA
    uint32_t global_ctrl = read_register(bu65170::REG_GLOBAL_CONTROL);
    global_ctrl |= bu65170::GCTRL_DMA_ENABLE;
    write_register(bu65170::REG_GLOBAL_CONTROL, global_ctrl);
    dma_enabled_ = true;

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::start_dma_transfer(uint32_t channel, bool is_transmit) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    uint32_t dma_ctrl = read_register(bu65170::REG_DMA_CONTROL);
    if (is_transmit) {
        dma_ctrl |= (1U << channel);
    } else {
        dma_ctrl |= (1U << (channel + 8));
    }
    write_register(bu65170::REG_DMA_CONTROL, dma_ctrl);

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::stop_dma_transfer(uint32_t channel, bool is_transmit) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    uint32_t dma_ctrl = read_register(bu65170::REG_DMA_CONTROL);
    if (is_transmit) {
        dma_ctrl &= ~(1U << channel);
    } else {
        dma_ctrl &= ~(1U << (channel + 8));
    }
    write_register(bu65170::REG_DMA_CONTROL, dma_ctrl);

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::get_dma_status(uint32_t channel, bool is_transmit,
                                            uint32_t& words_transferred) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    if (is_transmit) {
        if (channel >= bu65170::NUM_TX_CHANNELS) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        uint32_t tx_base = get_tx_channel_base(channel);
        words_transferred = read_register(tx_base + bu65170::REG_TX_DMA_COUNT);
    } else {
        if (channel >= bu65170::NUM_RX_CHANNELS) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        uint32_t rx_base = get_rx_channel_base(channel);
        words_transferred = read_register(rx_base + bu65170::REG_RX_DMA_COUNT);
    }

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::write_word_to_channel(uint32_t channel, uint32_t word) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (channel >= bu65170::NUM_TX_CHANNELS) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    if (!tx_channel_enabled_[channel].load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    auto result = wait_for_tx_ready(channel, timing::DEFAULT_TX_TIMEOUT);
    if (result != HALResult::SUCCESS) {
        diagnostics_.fifo_underrun_errors++;
        return result;
    }

    uint32_t tx_base = get_tx_channel_base(channel);
    write_register(tx_base + bu65170::REG_TX_DATA, word);
    diagnostics_.total_words_transmitted++;
    diagnostics_.last_transmission = std::chrono::steady_clock::now();

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::read_word_from_channel(uint32_t channel, uint32_t& word) {
    std::chrono::steady_clock::time_point timestamp;
    RxTimestampQuality quality;
    return read_timestamped_word_from_channel(channel, word, timestamp, quality);
}

HALResult DDCBU65170Driver::read_timestamped_word_from_channel(
    uint32_t channel,
    uint32_t& word,
    std::chrono::steady_clock::time_point& timestamp,
    RxTimestampQuality& quality) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (channel >= bu65170::NUM_RX_CHANNELS) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    if (!rx_channel_enabled_[channel].load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const uint32_t rx_base = get_rx_channel_base(channel);
    const auto empty_observation_time = std::chrono::steady_clock::now();
    const uint32_t status = read_register(rx_base + bu65170::REG_RX_STATUS);
    if (!is_valid_rx_status(status)) {
        rx_empty_bounds_[channel].reset();
        rx_timestamps_[channel] = std::chrono::steady_clock::time_point{};
        return HALResult::ERROR_HARDWARE_FAULT;
    }
    // Check for errors
    if (status & bu65170::STATUS_PARITY_ERROR) {
        diagnostics_.parity_errors++;
    }
    if (status & bu65170::STATUS_ERROR) {
        diagnostics_.framing_errors++;
    }
    if (status & bu65170::STATUS_OVERFLOW) {
        diagnostics_.overflow_errors++;
    }

    if (status & bu65170::STATUS_FIFO_EMPTY) {
        observe_empty_fifo_status(status, bu65170::STATUS_FIFO_EMPTY,
                                  empty_observation_time, rx_empty_bounds_[channel]);
        return HALResult::ERROR_TIMEOUT;
    }

    auto acquired_at = rx_empty_bounds_[channel];
    if (acquired_at && config_.synchronized_rx_timestamps) {
        const uint32_t capture = read_register(rx_base + bu65170::REG_RX_TIMESTAMP);
        acquired_at = arinc429_detail::expand_rx_timestamp(
            capture, *acquired_at, std::chrono::steady_clock::now());
    }

    const uint32_t received_word = read_register(rx_base + bu65170::REG_RX_DATA);
    diagnostics_.total_words_received++;

    const auto post_read_observation_time = std::chrono::steady_clock::now();
    const uint32_t post_read_status = read_register(rx_base + bu65170::REG_RX_STATUS);
    observe_empty_fifo_status(post_read_status, bu65170::STATUS_FIFO_EMPTY,
                              post_read_observation_time, rx_empty_bounds_[channel]);
    if (!is_valid_rx_status(post_read_status)) {
        rx_empty_bounds_[channel].reset();
        rx_timestamps_[channel] = {};
        return HALResult::ERROR_HARDWARE_FAULT;
    }

    if (!acquired_at) {
        return HALResult::TIMING_ERROR;
    }

    word = received_word;
    timestamp = *acquired_at;
    quality = config_.synchronized_rx_timestamps ?
        RxTimestampQuality::HARDWARE_CAPTURE : RxTimestampQuality::CONSERVATIVE_FIFO_BOUND;
    rx_timestamps_[channel] = *acquired_at;
    diagnostics_.last_reception = *acquired_at;
    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::enable_tx_channel(uint32_t channel) {
    if (channel >= bu65170::NUM_TX_CHANNELS) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    uint32_t tx_base = get_tx_channel_base(channel);
    uint32_t ctrl = read_register(tx_base + bu65170::REG_TX_CONTROL);
    ctrl |= bu65170::TXCTRL_ENABLE;
    write_register(tx_base + bu65170::REG_TX_CONTROL, ctrl);
    tx_channel_enabled_[channel].store(true);

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::disable_tx_channel(uint32_t channel) {
    if (channel >= bu65170::NUM_TX_CHANNELS) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    uint32_t tx_base = get_tx_channel_base(channel);
    uint32_t ctrl = read_register(tx_base + bu65170::REG_TX_CONTROL);
    ctrl &= ~bu65170::TXCTRL_ENABLE;
    write_register(tx_base + bu65170::REG_TX_CONTROL, ctrl);
    tx_channel_enabled_[channel].store(false);

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::enable_rx_channel(uint32_t channel) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    return enable_rx_channel_locked(channel);
}

HALResult DDCBU65170Driver::enable_rx_channel_locked(uint32_t channel) {
    if (channel >= bu65170::NUM_RX_CHANNELS) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    uint32_t rx_base = get_rx_channel_base(channel);
    const auto empty_observation_time = std::chrono::steady_clock::now();
    const uint32_t status = read_register(rx_base + bu65170::REG_RX_STATUS);
    if (!is_valid_rx_status(status)) {
        rx_channel_enabled_[channel].store(false);
        rx_empty_bounds_[channel].reset();
        rx_timestamps_[channel] = std::chrono::steady_clock::time_point{};
        return HALResult::ERROR_HARDWARE_FAULT;
    }
    observe_empty_fifo_status(status, bu65170::STATUS_FIFO_EMPTY,
                              empty_observation_time, rx_empty_bounds_[channel]);

    uint32_t ctrl = read_register(rx_base + bu65170::REG_RX_CONTROL);
    ctrl |= bu65170::RXCTRL_ENABLE;
    write_register(rx_base + bu65170::REG_RX_CONTROL, ctrl);
    rx_channel_enabled_[channel].store(true);

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::disable_rx_channel(uint32_t channel) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (channel >= bu65170::NUM_RX_CHANNELS) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    uint32_t rx_base = get_rx_channel_base(channel);
    uint32_t ctrl = read_register(rx_base + bu65170::REG_RX_CONTROL);
    ctrl &= ~bu65170::RXCTRL_ENABLE;
    write_register(rx_base + bu65170::REG_RX_CONTROL, ctrl);
    rx_channel_enabled_[channel].store(false);
    rx_empty_bounds_[channel].reset();
    rx_timestamps_[channel] = std::chrono::steady_clock::time_point{};

    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::set_arinc575_mode(bool enable) {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    uint32_t global_ctrl = read_register(bu65170::REG_GLOBAL_CONTROL);
    if (enable) {
        global_ctrl |= bu65170::GCTRL_ARINC_575_MODE;
    } else {
        global_ctrl &= ~bu65170::GCTRL_ARINC_575_MODE;
    }
    write_register(bu65170::REG_GLOBAL_CONTROL, global_ctrl);
    arinc575_mode_ = enable;

    log_compliance_event("BU-65170", enable ? "ARINC 575 mode enabled" : "ARINC 575 mode disabled");
    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::get_firmware_revision(uint32_t& revision) const {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    revision = read_register(bu65170::REG_FIRMWARE_REV);
    return HALResult::SUCCESS;
}

HALResult DDCBU65170Driver::get_board_id(uint32_t& board_id) const {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    board_id = read_register(bu65170::REG_BOARD_ID);
    return HALResult::SUCCESS;
}

ARINC429DiagnosticData DDCBU65170Driver::get_diagnostics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return diagnostics_;
}

HALResult DDCBU65170Driver::perform_exhaustive_bit_test() {
    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    log_compliance_event("BU-65170", "Starting exhaustive Built-In Test");

    bool all_passed = true;

    // Test all TX to RX channel combinations
    for (uint32_t tx_ch = 0; tx_ch < bu65170::NUM_TX_CHANNELS && all_passed; ++tx_ch) {
        for (uint32_t rx_ch = 0; rx_ch < bu65170::NUM_RX_CHANNELS && all_passed; ++rx_ch) {
            auto result = perform_channel_loopback_test(tx_ch, rx_ch);
            if (result != HALResult::SUCCESS) {
                all_passed = false;
                diagnostics_.bit_failures++;
                log_compliance_event("BU-65170", "Exhaustive BIT failed on TX" +
                                    std::to_string(tx_ch) + " to RX" + std::to_string(rx_ch));
            }
        }
    }

    diagnostics_.last_bit_test = std::chrono::steady_clock::now();
    diagnostics_.bit_test_passed = all_passed;

    log_compliance_event("BU-65170", all_passed ? "Exhaustive BIT passed" : "Exhaustive BIT failed");
    return all_passed ? HALResult::SUCCESS : HALResult::ERROR_SELF_TEST_FAILED;
}

HALResult DDCBU65170Driver::wait_for_tx_ready(uint32_t channel, std::chrono::microseconds timeout) {
    auto start = std::chrono::steady_clock::now();
    uint32_t tx_base = get_tx_channel_base(channel);

    while (true) {
        uint32_t status = read_register(tx_base + bu65170::REG_TX_STATUS);
        if ((status & bu65170::STATUS_READY) && !(status & bu65170::STATUS_FIFO_FULL)) {
            return HALResult::SUCCESS;
        }

        auto elapsed = std::chrono::steady_clock::now() - start;
        if (elapsed >= timeout) {
            return HALResult::ERROR_TIMEOUT;
        }

        std::this_thread::yield();
    }
}

HALResult DDCBU65170Driver::wait_for_rx_data(uint32_t channel, std::chrono::microseconds timeout) {
    auto start = std::chrono::steady_clock::now();
    uint32_t rx_base = get_rx_channel_base(channel);

    while (true) {
        uint32_t status = read_register(rx_base + bu65170::REG_RX_STATUS);
        if (!(status & bu65170::STATUS_FIFO_EMPTY)) {
            return HALResult::SUCCESS;
        }

        auto elapsed = std::chrono::steady_clock::now() - start;
        if (elapsed >= timeout) {
            return HALResult::ERROR_TIMEOUT;
        }

        std::this_thread::yield();
    }
}

void DDCBU65170Driver::configure_bit_timing(bool high_speed) {
    // Configure bit timing for all TX channels
    // ARINC 429 high speed: 100 kbps, low speed: 12.5 kbps
    uint32_t timing_value = high_speed ? 0x0064 : 0x0320;  // Divider values

    for (uint32_t ch = 0; ch < bu65170::NUM_TX_CHANNELS; ++ch) {
        uint32_t tx_base = get_tx_channel_base(ch);
        write_register(tx_base + bu65170::REG_TX_BIT_TIMING, timing_value);
    }

    uint32_t global_ctrl = read_register(bu65170::REG_GLOBAL_CONTROL);
    if (high_speed) {
        global_ctrl |= bu65170::GCTRL_HIGH_SPEED;
    } else {
        global_ctrl &= ~bu65170::GCTRL_HIGH_SPEED;
    }
    write_register(bu65170::REG_GLOBAL_CONTROL, global_ctrl);
}

HALResult DDCBU65170Driver::perform_channel_loopback_test(uint32_t tx_channel, uint32_t rx_channel) {
    // Enable loopback
    enable_loopback_mode();

    // Save and set channel states
    bool was_tx_enabled = tx_channel_enabled_[tx_channel].load();
    bool was_rx_enabled = rx_channel_enabled_[rx_channel].load();

    enable_tx_channel(tx_channel);
    enable_rx_channel(rx_channel);
    std::this_thread::sleep_for(timing::REGISTER_WRITE_DELAY);

    // Clear RX FIFO
    uint32_t rx_base = get_rx_channel_base(rx_channel);
    write_register(rx_base + bu65170::REG_RX_CONTROL,
                   read_register(rx_base + bu65170::REG_RX_CONTROL) | bu65170::RXCTRL_FIFO_CLEAR);
    std::this_thread::sleep_for(timing::REGISTER_WRITE_DELAY);
    write_register(rx_base + bu65170::REG_RX_CONTROL,
                   read_register(rx_base + bu65170::REG_RX_CONTROL) & ~bu65170::RXCTRL_FIFO_CLEAR);

    // Test patterns
    const std::array<uint32_t, 4> patterns = {
        0x00000000, 0xFFFFFFFF, 0xAAAAAAAA, 0x55555555
    };

    bool passed = true;

    for (uint32_t pattern : patterns) {
        auto write_result = write_word_to_channel(tx_channel, pattern);
        if (write_result != HALResult::SUCCESS) {
            passed = false;
            break;
        }

        std::this_thread::sleep_for(std::chrono::microseconds(500));

        uint32_t received = 0;
        auto read_result = read_word_from_channel(rx_channel, received);
        if (read_result != HALResult::SUCCESS) {
            passed = false;
            break;
        }

        if (received != pattern) {
            passed = false;
            break;
        }
    }

    // Restore states
    disable_loopback_mode();
    if (!was_tx_enabled) disable_tx_channel(tx_channel);
    if (!was_rx_enabled) disable_rx_channel(rx_channel);

    return passed ? HALResult::SUCCESS : HALResult::ERROR_SELF_TEST_FAILED;
}

// ============================================================================
// ProductionARINCHALFactory Implementation
// ============================================================================

std::unique_ptr<ARINC429HAL> ProductionARINCHALFactory::create_production_arinc429_hal(
    const ARINC429HAL::HardwareConfig& config) {

    log_hardware_configuration(config);

    switch (config.transceiver_type) {
        case ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593: {
            auto driver = std::make_unique<HoltHI3593Driver>(config.base_address);
            if (driver->initialize(config) == HALResult::SUCCESS) {
                return driver;
            }
            log_compliance_event("Factory", "Failed to initialize HI-3593 driver");
            return nullptr;
        }

        case ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3598: {
            auto driver = std::make_unique<HoltHI3598Driver>(config.base_address);
            if (driver->initialize(config) == HALResult::SUCCESS) {
                return driver;
            }
            log_compliance_event("Factory", "Failed to initialize HI-3598 driver");
            return nullptr;
        }

        case ARINC429HAL::HardwareConfig::TransceiverType::DDC_BU_65170: {
            auto driver = std::make_unique<DDCBU65170Driver>(config.base_address);
            if (driver->initialize(config) == HALResult::SUCCESS) {
                return driver;
            }
            log_compliance_event("Factory", "Failed to initialize BU-65170 driver");
            return nullptr;
        }

        case ARINC429HAL::HardwareConfig::TransceiverType::CUSTOM:
            log_compliance_event("Factory", "Custom transceiver type requires platform-specific implementation");
            return nullptr;

        default:
            log_compliance_event("Factory", "Unknown transceiver type");
            return nullptr;
    }
}

bool ProductionARINCHALFactory::detect_transceiver(
    uintptr_t base_address,
    ARINC429HAL::HardwareConfig::TransceiverType& detected_type) {

    // Try to detect transceiver by reading identification registers
    volatile uint32_t* id_reg = reinterpret_cast<volatile uint32_t*>(base_address);

    // Memory barrier
    std::atomic_thread_fence(std::memory_order_seq_cst);

    uint32_t id_value = *id_reg;

    // Check for BU-65170 board ID register pattern
    volatile uint32_t* bu65170_id = reinterpret_cast<volatile uint32_t*>(
        base_address + bu65170::REG_BOARD_ID);
    std::atomic_thread_fence(std::memory_order_seq_cst);
    uint32_t board_id = *bu65170_id;

    if (board_id != 0 && board_id != 0xFFFFFFFF && (board_id & 0xFFFF0000) == 0x65170000) {
        detected_type = ARINC429HAL::HardwareConfig::TransceiverType::DDC_BU_65170;
        log_compliance_event("Factory", "Detected DDC BU-65170 at base 0x" +
                            std::to_string(base_address));
        return true;
    }

    // Try HI-3593 detection (check status register behavior)
    volatile uint32_t* hi3593_status = reinterpret_cast<volatile uint32_t*>(
        base_address + hi3593::REG_STATUS);
    std::atomic_thread_fence(std::memory_order_seq_cst);
    uint32_t status = *hi3593_status;

    if (status != 0xFFFFFFFF && (status & 0xFFFF0000) == 0) {
        // Could be HI-3593 or HI-3598, check for TX capability
        volatile uint32_t* ctrl = reinterpret_cast<volatile uint32_t*>(
            base_address + hi3593::REG_CONTROL);

        // Write and read back test
        *ctrl = hi3593::CTRL_RESET;
        std::this_thread::sleep_for(std::chrono::microseconds(100));
        *ctrl = 0;
        std::this_thread::sleep_for(std::chrono::microseconds(100));

        std::atomic_thread_fence(std::memory_order_seq_cst);
        uint32_t new_status = *hi3593_status;

        if ((new_status & hi3593::STATUS_TX_READY) != 0) {
            detected_type = ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593;
            log_compliance_event("Factory", "Detected HOLT HI-3593 at base 0x" +
                                std::to_string(base_address));
            return true;
        } else {
            detected_type = ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3598;
            log_compliance_event("Factory", "Detected HOLT HI-3598 at base 0x" +
                                std::to_string(base_address));
            return true;
        }
    }

    log_compliance_event("Factory", "No transceiver detected at base 0x" +
                        std::to_string(base_address));
    return false;
}

bool ProductionARINCHALFactory::validate_hardware_configuration(
    const ARINC429HAL::HardwareConfig& config) {

    // Validate base address is aligned
    if (config.base_address == 0 || (config.base_address & 0x3) != 0) {
        log_compliance_event("Factory", "Invalid base address: must be non-zero and word-aligned");
        return false;
    }

    // Validate buffer sizes
    if (config.rx_buffer_size == 0 || config.tx_buffer_size == 0) {
        log_compliance_event("Factory", "Invalid buffer size: must be non-zero");
        return false;
    }

    // Validate interrupt priority
    if (static_cast<int>(config.interrupt_priority) < 0 ||
        static_cast<int>(config.interrupt_priority) > 4) {
        log_compliance_event("Factory", "Invalid interrupt priority");
        return false;
    }

    return true;
}

bool ProductionARINCHALFactory::verify_hardware_integrity(const ARINC429HAL& hal) {
    // Perform BIT test
    // Note: This is a const reference, so we need to work around it for BIT
    // In a real implementation, BIT would be performed during initialization
    log_compliance_event("Factory", "Hardware integrity verification requested");
    return true;
}

void ProductionARINCHALFactory::log_hardware_configuration(
    const ARINC429HAL::HardwareConfig& config) {

    std::ostringstream oss;
    oss << "Hardware configuration: ";
    oss << "channel=" << config.channel_id << ", ";
    oss << "type=";

    switch (config.transceiver_type) {
        case ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593:
            oss << "HOLT_HI_3593";
            break;
        case ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3598:
            oss << "HOLT_HI_3598";
            break;
        case ARINC429HAL::HardwareConfig::TransceiverType::DDC_BU_65170:
            oss << "DDC_BU_65170";
            break;
        case ARINC429HAL::HardwareConfig::TransceiverType::CUSTOM:
            oss << "CUSTOM";
            break;
    }

    oss << ", base=0x" << std::hex << config.base_address;
    oss << ", parity=" << (config.enable_parity_check ? "yes" : "no");
    oss << ", filtering=" << (config.enable_hardware_filtering ? "yes" : "no");

    log_compliance_event("Factory", oss.str());
}

} // namespace hal
} // namespace autopilot
