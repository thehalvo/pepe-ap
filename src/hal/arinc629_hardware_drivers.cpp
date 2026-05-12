// ARINC 629 Production Hardware Drivers Implementation
// Supports: Honeywell HI-6130, DDC BU-65169
// DO-178C DAL B Compliant Implementation for Flight Control Systems
// Requirement References: IR-FCC-01, IR-FCC-05, IR-SIF-02, PR-FCC-01, PR-FCC-02

#include "hal/arinc629_hardware_drivers.h"
#include <cstring>
#include <thread>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace autopilot {
namespace hal {

// Honeywell HI-6130 Driver Implementation

HoneywellHI6130Driver::HoneywellHI6130Driver(uintptr_t base_address)
    : base_address_(base_address) {
    diagnostics_.reset();
}

HoneywellHI6130Driver::~HoneywellHI6130Driver() {
    if (initialized_.load()) {
        shutdown();
    }
}

void HoneywellHI6130Driver::write_register(uint32_t offset, uint32_t value) {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(base_address_ + offset);
    *reg = value;
    asm volatile("" ::: "memory");
}

uint32_t HoneywellHI6130Driver::read_register(uint32_t offset) const {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(base_address_ + offset);
    asm volatile("" ::: "memory");
    return *reg;
}

HALResult HoneywellHI6130Driver::initialize(const HardwareConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_.load()) {
        return HALResult::ERROR_ALREADY_INITIALIZED;
    }

    config_ = config;
    terminal_id_ = static_cast<uint8_t>(config.terminal_address);
    protocol_mode_ = config.bus_mode;

    write_register(hi6130::REG_MASTER_CONFIG, hi6130::MCFG_MASTER_RESET);
    std::this_thread::sleep_for(std::chrono::microseconds(100));

    uint32_t status = read_register(hi6130::REG_MASTER_STATUS);
    if (!(status & hi6130::MSTAT_READY)) {
        return HALResult::ERROR_HARDWARE_FAULT;
    }

    uint32_t master_config = hi6130::MCFG_A629_ENABLE | hi6130::MCFG_TIME_TAG_ENABLE;
    if (config.enable_bus_monitor) {
        master_config |= hi6130::MCFG_MT_ENABLE;
    }
    write_register(hi6130::REG_MASTER_CONFIG, master_config);

    uint32_t a629_config = hi6130::A629CFG_CRC_ENABLE | hi6130::A629CFG_AUTO_SYNC;
    switch (config.bus_mode) {
        case HardwareConfig::BusMode::BASIC_PROTOCOL:
            a629_config |= hi6130::A629CFG_BASIC_PROTOCOL;
            break;
        case HardwareConfig::BusMode::COMBINED_PROTOCOL:
            a629_config |= hi6130::A629CFG_COMBINED_PROTOCOL;
            break;
        case HardwareConfig::BusMode::PERIODIC_PROTOCOL:
            a629_config |= hi6130::A629CFG_PERIODIC_PROTOCOL;
            break;
    }
    write_register(hi6130::REG_A629_CONFIG, a629_config);

    write_register(hi6130::REG_A629_TERMINAL_ID, terminal_id_);
    write_register(hi6130::REG_A629_SYNC_GAP, config.sync_interval_us > 0 ?
                   config.sync_interval_us : hi6130::DEFAULT_SYNC_GAP_US);
    write_register(hi6130::REG_A629_TRANSMIT_GAP, config.transmit_interval_us > 0 ?
                   config.transmit_interval_us : hi6130::DEFAULT_TRANSMIT_GAP_US);
    write_register(hi6130::REG_A629_BUS_CYCLE, hi6130::DEFAULT_BUS_CYCLE_US);

    diagnostics_.reset();
    diagnostics_.bus_healthy = true;
    initialized_.store(true);

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::shutdown() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    stop_transmission();
    disable_interrupts();

    write_register(hi6130::REG_A629_CONFIG, 0);
    write_register(hi6130::REG_MASTER_CONFIG, 0);

    while (!rx_queue_.empty()) {
        rx_queue_.pop();
    }

    initialized_.store(false);
    tx_enabled_.store(false);
    rx_enabled_.store(false);

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    write_register(hi6130::REG_MASTER_CONFIG, hi6130::MCFG_MASTER_RESET);
    std::this_thread::sleep_for(std::chrono::microseconds(100));

    uint32_t status = read_register(hi6130::REG_MASTER_STATUS);
    if (!(status & hi6130::MSTAT_READY)) {
        return HALResult::ERROR_HARDWARE_FAULT;
    }

    while (!rx_queue_.empty()) {
        rx_queue_.pop();
    }

    diagnostics_.reset();
    tx_enabled_.store(false);
    rx_enabled_.store(false);
    periodic_tx_enabled_.store(false);

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::configure_controller(const HardwareConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    config_ = config;
    terminal_id_ = static_cast<uint8_t>(config.terminal_address);
    protocol_mode_ = config.bus_mode;

    uint32_t a629_config = read_register(hi6130::REG_A629_CONFIG);
    a629_config &= ~0x03;

    switch (config.bus_mode) {
        case HardwareConfig::BusMode::BASIC_PROTOCOL:
            a629_config |= hi6130::A629CFG_BASIC_PROTOCOL;
            break;
        case HardwareConfig::BusMode::COMBINED_PROTOCOL:
            a629_config |= hi6130::A629CFG_COMBINED_PROTOCOL;
            break;
        case HardwareConfig::BusMode::PERIODIC_PROTOCOL:
            a629_config |= hi6130::A629CFG_PERIODIC_PROTOCOL;
            break;
    }
    write_register(hi6130::REG_A629_CONFIG, a629_config);

    write_register(hi6130::REG_A629_TERMINAL_ID, terminal_id_);

    if (config.sync_interval_us > 0) {
        write_register(hi6130::REG_A629_SYNC_GAP, config.sync_interval_us);
    }
    if (config.transmit_interval_us > 0) {
        write_register(hi6130::REG_A629_TRANSMIT_GAP, config.transmit_interval_us);
    }

    return HALResult::SUCCESS;
}

ARINC629HAL::BusStatus HoneywellHI6130Driver::get_bus_status() const {
    std::lock_guard<std::mutex> lock(mutex_);

    BusStatus status = {};

    if (!initialized_.load()) {
        return status;
    }

    uint32_t a629_status = read_register(hi6130::REG_A629_STATUS);

    status.bus_active = (a629_status & hi6130::A629STAT_BUS_ACTIVE) != 0;
    status.sync_valid = (a629_status & hi6130::A629STAT_SYNC_VALID) != 0;
    status.transmit_enabled = tx_enabled_.load();
    status.collision_count = read_register(hi6130::REG_A629_COLLISION_COUNT);
    status.message_count = diagnostics_.total_messages_transmitted +
                          diagnostics_.total_messages_received;

    uint32_t bus_cycle = read_register(hi6130::REG_A629_BUS_CYCLE);
    if (bus_cycle > 0) {
        uint32_t used_time = read_register(hi6130::REG_TIME_TAG_COUNT) % bus_cycle;
        status.bus_idle_time = std::chrono::microseconds(bus_cycle - used_time);
        status.bus_utilization_percent = 100.0f * static_cast<float>(used_time) /
                                         static_cast<float>(bus_cycle);
    }

    return status;
}

HALResult HoneywellHI6130Driver::start_transmission() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t a629_config = read_register(hi6130::REG_A629_CONFIG);
    a629_config |= hi6130::A629CFG_TX_ENABLE | hi6130::A629CFG_RX_ENABLE;
    write_register(hi6130::REG_A629_CONFIG, a629_config);

    tx_enabled_.store(true);
    rx_enabled_.store(true);

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::stop_transmission() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t a629_config = read_register(hi6130::REG_A629_CONFIG);
    a629_config &= ~(hi6130::A629CFG_TX_ENABLE | hi6130::A629CFG_RX_ENABLE);
    write_register(hi6130::REG_A629_CONFIG, a629_config);

    tx_enabled_.store(false);
    rx_enabled_.store(false);

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::synchronize_bus() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t a629_config = read_register(hi6130::REG_A629_CONFIG);
    a629_config |= hi6130::A629CFG_AUTO_SYNC;
    write_register(hi6130::REG_A629_CONFIG, a629_config);

    auto start = std::chrono::steady_clock::now();
    while (true) {
        uint32_t status = read_register(hi6130::REG_A629_STATUS);
        if (status & hi6130::A629STAT_SYNC_VALID) {
            diagnostics_.sync_valid = true;
            return HALResult::SUCCESS;
        }

        auto elapsed = std::chrono::steady_clock::now() - start;
        if (elapsed > std::chrono::milliseconds(100)) {
            diagnostics_.sync_valid = false;
            return HALResult::ERROR_TIMEOUT;
        }

        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
}

HALResult HoneywellHI6130Driver::transmit_message(const avionics::ARINC629Message& message) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (!tx_enabled_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t status = read_register(hi6130::REG_A629_STATUS);
    if (!(status & hi6130::A629STAT_TX_READY)) {
        auto result = wait_for_tx_ready(std::chrono::microseconds(1000));
        if (result != HALResult::SUCCESS) {
            return result;
        }
    }

    auto serialized = message.serialize();
    uint32_t* tx_buffer = reinterpret_cast<uint32_t*>(base_address_ + hi6130::REG_TX_MSG_BASE);

    uint32_t header = (static_cast<uint32_t>(message.header.message_id) << 16) |
                      (static_cast<uint32_t>(message.header.data_length) << 8) |
                      static_cast<uint32_t>(message.header.sequence_number);
    tx_buffer[0] = header;

    for (size_t i = 0; i < serialized.size(); i += 4) {
        uint32_t word = 0;
        for (size_t j = 0; j < 4 && (i + j) < serialized.size(); ++j) {
            word |= static_cast<uint32_t>(serialized[i + j]) << (j * 8);
        }
        tx_buffer[1 + i / 4] = word;
    }

    uint32_t msg_control = (serialized.size() << 16) | 0x0001;
    write_register(hi6130::REG_BC_MSG_POINTER, hi6130::REG_TX_MSG_BASE);
    write_register(hi6130::REG_BC_CONFIG, msg_control);

    diagnostics_.total_messages_transmitted++;
    diagnostics_.last_transmission = std::chrono::steady_clock::now();

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::receive_message(avionics::ARINC629Message& message) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    process_received_messages();

    if (rx_queue_.empty()) {
        return HALResult::ERROR_NO_DATA;
    }

    message = rx_queue_.front();
    rx_queue_.pop();

    diagnostics_.total_messages_received++;
    diagnostics_.last_reception = std::chrono::steady_clock::now();

    if (message_callback_) {
        message_callback_(message);
    }

    return HALResult::SUCCESS;
}

bool HoneywellHI6130Driver::is_message_available() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return false;
    }

    uint32_t status = read_register(hi6130::REG_A629_STATUS);
    return (status & hi6130::A629STAT_RX_READY) != 0 || !rx_queue_.empty();
}

HALResult HoneywellHI6130Driver::configure_schedule(
    const std::vector<avionics::ARINC629Schedule>& schedules) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    schedule_entries_.clear();
    schedule_entries_.reserve(schedules.size());

    for (const auto& sched : schedules) {
        ARINC629HWScheduleEntry entry;
        entry.message_id = static_cast<uint16_t>(sched.message_id);
        entry.priority = static_cast<uint8_t>(sched.priority);
        entry.period_us = static_cast<uint32_t>(sched.period.count());
        entry.offset_us = static_cast<uint32_t>(sched.offset.count());
        entry.enabled = sched.enabled;
        entry.buffer_address = 0;
        entry.buffer_length = 0;
        schedule_entries_.push_back(entry);
    }

    return apply_schedule_to_hardware();
}

HALResult HoneywellHI6130Driver::enable_periodic_transmission() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t a629_config = read_register(hi6130::REG_A629_CONFIG);
    a629_config |= hi6130::A629CFG_PERIODIC_PROTOCOL;
    write_register(hi6130::REG_A629_CONFIG, a629_config);

    periodic_tx_enabled_.store(true);

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::disable_periodic_transmission() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t a629_config = read_register(hi6130::REG_A629_CONFIG);
    a629_config &= ~hi6130::A629CFG_PERIODIC_PROTOCOL;
    write_register(hi6130::REG_A629_CONFIG, a629_config);

    periodic_tx_enabled_.store(false);

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::perform_bus_test() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    write_register(hi6130::REG_SELF_TEST_CONTROL, hi6130::MCFG_SELF_TEST);

    auto start = std::chrono::steady_clock::now();
    while (true) {
        uint32_t status = read_register(hi6130::REG_SELF_TEST_STATUS);
        if (status & hi6130::MSTAT_SELF_TEST_PASS) {
            diagnostics_.bit_test_passed = true;
            diagnostics_.last_bit_test = std::chrono::steady_clock::now();
            return HALResult::SUCCESS;
        }
        if (status & hi6130::MSTAT_SELF_TEST_FAIL) {
            diagnostics_.bit_test_passed = false;
            diagnostics_.bit_failures++;
            return HALResult::ERROR_SELF_TEST_FAILED;
        }

        auto elapsed = std::chrono::steady_clock::now() - start;
        if (elapsed > std::chrono::milliseconds(hi6130::SELF_TEST_TIMEOUT_MS)) {
            return HALResult::ERROR_TIMEOUT;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

HALResult HoneywellHI6130Driver::measure_bus_loading() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t bus_cycle = read_register(hi6130::REG_A629_BUS_CYCLE);
    uint32_t msg_count = read_register(hi6130::REG_BC_MSG_COUNT);

    if (bus_cycle > 0) {
        float utilization = static_cast<float>(msg_count * 100) / static_cast<float>(bus_cycle);
        diagnostics_.bus_utilization_percent = utilization;
    }

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::detect_bus_anomalies() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t status = read_register(hi6130::REG_A629_STATUS);

    if (status & hi6130::A629STAT_COLLISION) {
        diagnostics_.collision_errors++;
        update_diagnostics_on_error(status);
    }

    if (status & hi6130::A629STAT_CRC_ERROR) {
        diagnostics_.crc_errors++;
        update_diagnostics_on_error(status);
    }

    if (status & hi6130::A629STAT_TIMEOUT) {
        diagnostics_.timeout_errors++;
        update_diagnostics_on_error(status);
    }

    if (status & hi6130::A629STAT_OVERFLOW) {
        diagnostics_.overflow_errors++;
        update_diagnostics_on_error(status);
    }

    uint32_t error_mask = hi6130::A629STAT_COLLISION | hi6130::A629STAT_CRC_ERROR |
                         hi6130::A629STAT_TIMEOUT | hi6130::A629STAT_OVERFLOW;

    if (status & error_mask) {
        diagnostics_.bus_healthy = false;
        return HALResult::ERROR_HARDWARE_FAULT;
    }

    diagnostics_.bus_healthy = true;
    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::set_terminal_id(uint8_t terminal_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    terminal_id_ = terminal_id;
    write_register(hi6130::REG_A629_TERMINAL_ID, terminal_id);

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::get_terminal_id(uint8_t& terminal_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    terminal_id = terminal_id_;
    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::set_protocol_mode(HardwareConfig::BusMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    protocol_mode_ = mode;

    uint32_t a629_config = read_register(hi6130::REG_A629_CONFIG);
    a629_config &= ~0x03;

    switch (mode) {
        case HardwareConfig::BusMode::BASIC_PROTOCOL:
            a629_config |= hi6130::A629CFG_BASIC_PROTOCOL;
            break;
        case HardwareConfig::BusMode::COMBINED_PROTOCOL:
            a629_config |= hi6130::A629CFG_COMBINED_PROTOCOL;
            break;
        case HardwareConfig::BusMode::PERIODIC_PROTOCOL:
            a629_config |= hi6130::A629CFG_PERIODIC_PROTOCOL;
            break;
    }

    write_register(hi6130::REG_A629_CONFIG, a629_config);

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::configure_timing(uint32_t sync_gap_us,
                                                  uint32_t transmit_gap_us,
                                                  uint32_t bus_cycle_us) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    write_register(hi6130::REG_A629_SYNC_GAP, sync_gap_us);
    write_register(hi6130::REG_A629_TRANSMIT_GAP, transmit_gap_us);
    write_register(hi6130::REG_A629_BUS_CYCLE, bus_cycle_us);

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::enable_interrupts(uint32_t mask,
                                                   ARINC629InterruptCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    interrupt_callback_ = callback;

    write_register(hi6130::REG_INTERRUPT_ENABLE, mask);

    uint32_t master_config = read_register(hi6130::REG_MASTER_CONFIG);
    master_config |= hi6130::MCFG_INT_ENABLE;
    write_register(hi6130::REG_MASTER_CONFIG, master_config);

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::disable_interrupts() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    write_register(hi6130::REG_INTERRUPT_ENABLE, 0);

    uint32_t master_config = read_register(hi6130::REG_MASTER_CONFIG);
    master_config &= ~hi6130::MCFG_INT_ENABLE;
    write_register(hi6130::REG_MASTER_CONFIG, master_config);

    interrupt_callback_ = nullptr;

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::register_message_callback(ARINC629MessageCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    message_callback_ = callback;
    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::enable_dma_mode(uintptr_t tx_buffer, uint32_t tx_size,
                                                 uintptr_t rx_buffer, uint32_t rx_size) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    write_register(hi6130::REG_DMA_TX_ADDR, static_cast<uint32_t>(tx_buffer));
    write_register(hi6130::REG_DMA_TX_COUNT, tx_size);
    write_register(hi6130::REG_DMA_RX_ADDR, static_cast<uint32_t>(rx_buffer));
    write_register(hi6130::REG_DMA_RX_COUNT, rx_size);

    uint32_t master_config = read_register(hi6130::REG_MASTER_CONFIG);
    master_config |= hi6130::MCFG_DMA_ENABLE;
    write_register(hi6130::REG_MASTER_CONFIG, master_config);

    dma_enabled_.store(true);

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::disable_dma_mode() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t master_config = read_register(hi6130::REG_MASTER_CONFIG);
    master_config &= ~hi6130::MCFG_DMA_ENABLE;
    write_register(hi6130::REG_MASTER_CONFIG, master_config);

    dma_enabled_.store(false);

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::configure_collision_avoidance(bool enable, uint8_t priority) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t a629_config = read_register(hi6130::REG_A629_CONFIG);

    if (enable) {
        a629_config |= hi6130::A629CFG_COLLISION_AVOID | hi6130::A629CFG_PRIORITY_ENABLE;
    } else {
        a629_config &= ~(hi6130::A629CFG_COLLISION_AVOID | hi6130::A629CFG_PRIORITY_ENABLE);
    }

    write_register(hi6130::REG_A629_CONFIG, a629_config);
    write_register(hi6130::REG_A629_PRIORITY, priority);

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::get_collision_count(uint32_t& count) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    count = read_register(hi6130::REG_A629_COLLISION_COUNT);
    return HALResult::SUCCESS;
}

ARINC629DiagnosticData HoneywellHI6130Driver::get_diagnostics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return diagnostics_;
}

HALResult HoneywellHI6130Driver::clear_error_counters() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    diagnostics_.crc_errors = 0;
    diagnostics_.collision_errors = 0;
    diagnostics_.timeout_errors = 0;
    diagnostics_.overflow_errors = 0;
    diagnostics_.sequence_errors = 0;
    diagnostics_.dma_errors = 0;

    write_register(hi6130::REG_A629_COLLISION_COUNT, 0);
    write_register(hi6130::REG_BC_ERROR_COUNT, 0);

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::get_firmware_version(uint32_t& version) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    version = read_register(hi6130::REG_FIRMWARE_VERSION);
    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::get_device_id(uint32_t& device_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    device_id = read_register(hi6130::REG_DEVICE_ID);
    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::perform_loopback_test() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t master_config = read_register(hi6130::REG_MASTER_CONFIG);
    master_config |= hi6130::MCFG_LOOPBACK;
    write_register(hi6130::REG_MASTER_CONFIG, master_config);

    loopback_enabled_.store(true);

    avionics::ARINC629Message test_msg;
    test_msg.header.message_id = 0xFFFF;
    test_msg.header.data_length = 4;
    test_msg.header.sequence_number = 0xAA;
    test_msg.data[0] = 0xDE;
    test_msg.data[1] = 0xAD;
    test_msg.data[2] = 0xBE;
    test_msg.data[3] = 0xEF;
    test_msg.calculateCRC();

    HALResult result = HALResult::SUCCESS;

    auto serialized = test_msg.serialize();
    uint32_t* tx_buffer = reinterpret_cast<uint32_t*>(base_address_ + hi6130::REG_TX_MSG_BASE);
    for (size_t i = 0; i < serialized.size(); i += 4) {
        uint32_t word = 0;
        for (size_t j = 0; j < 4 && (i + j) < serialized.size(); ++j) {
            word |= static_cast<uint32_t>(serialized[i + j]) << (j * 8);
        }
        tx_buffer[i / 4] = word;
    }

    write_register(hi6130::REG_BC_MSG_POINTER, hi6130::REG_TX_MSG_BASE);
    write_register(hi6130::REG_BC_CONFIG, (serialized.size() << 16) | 0x0001);

    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    uint32_t status = read_register(hi6130::REG_A629_STATUS);
    if (!(status & hi6130::A629STAT_RX_READY)) {
        result = HALResult::ERROR_SELF_TEST_FAILED;
    } else {
        avionics::ARINC629Message rx_msg;
        uint32_t* rx_buffer = reinterpret_cast<uint32_t*>(base_address_ + hi6130::REG_RX_MSG_BASE);

        std::vector<uint8_t> rx_data;
        for (size_t i = 0; i < serialized.size(); i += 4) {
            uint32_t word = rx_buffer[i / 4];
            for (size_t j = 0; j < 4 && (i + j) < serialized.size(); ++j) {
                rx_data.push_back(static_cast<uint8_t>((word >> (j * 8)) & 0xFF));
            }
        }

        try {
            rx_msg = avionics::ARINC629Message::deserialize(rx_data);
            if (rx_msg.header.message_id != test_msg.header.message_id ||
                !rx_msg.validateCRC()) {
                result = HALResult::ERROR_SELF_TEST_FAILED;
            }
        } catch (...) {
            result = HALResult::ERROR_SELF_TEST_FAILED;
        }
    }

    master_config &= ~hi6130::MCFG_LOOPBACK;
    write_register(hi6130::REG_MASTER_CONFIG, master_config);
    loopback_enabled_.store(false);

    if (result == HALResult::SUCCESS) {
        diagnostics_.bit_test_passed = true;
    } else {
        diagnostics_.bit_failures++;
    }
    diagnostics_.last_bit_test = std::chrono::steady_clock::now();

    return result;
}

HALResult HoneywellHI6130Driver::perform_exhaustive_bit_test() {
    HALResult result = perform_bus_test();
    if (result != HALResult::SUCCESS) {
        return result;
    }

    result = perform_loopback_test();
    if (result != HALResult::SUCCESS) {
        return result;
    }

    return HALResult::SUCCESS;
}

HALResult HoneywellHI6130Driver::wait_for_tx_ready(std::chrono::microseconds timeout) {
    auto start = std::chrono::steady_clock::now();
    while (true) {
        uint32_t status = read_register(hi6130::REG_A629_STATUS);
        if (status & hi6130::A629STAT_TX_READY) {
            return HALResult::SUCCESS;
        }

        auto elapsed = std::chrono::steady_clock::now() - start;
        if (elapsed > timeout) {
            diagnostics_.timeout_errors++;
            return HALResult::ERROR_TIMEOUT;
        }

        std::this_thread::sleep_for(std::chrono::microseconds(10));
    }
}

HALResult HoneywellHI6130Driver::wait_for_rx_data(std::chrono::microseconds timeout) {
    auto start = std::chrono::steady_clock::now();
    while (true) {
        uint32_t status = read_register(hi6130::REG_A629_STATUS);
        if (status & hi6130::A629STAT_RX_READY) {
            return HALResult::SUCCESS;
        }

        auto elapsed = std::chrono::steady_clock::now() - start;
        if (elapsed > timeout) {
            diagnostics_.timeout_errors++;
            return HALResult::ERROR_TIMEOUT;
        }

        std::this_thread::sleep_for(std::chrono::microseconds(10));
    }
}

void HoneywellHI6130Driver::update_diagnostics_on_error(uint32_t status) {
    diagnostics_.bus_healthy = false;

    if (status & hi6130::A629STAT_COLLISION) {
        diagnostics_.collision_errors++;
    }
    if (status & hi6130::A629STAT_CRC_ERROR) {
        diagnostics_.crc_errors++;
    }
    if (status & hi6130::A629STAT_TIMEOUT) {
        diagnostics_.timeout_errors++;
    }
    if (status & hi6130::A629STAT_OVERFLOW) {
        diagnostics_.overflow_errors++;
    }
}

void HoneywellHI6130Driver::process_received_messages() {
    uint32_t status = read_register(hi6130::REG_A629_STATUS);

    while (status & hi6130::A629STAT_MSG_PENDING) {
        if (rx_queue_.size() >= MAX_RX_QUEUE_SIZE) {
            rx_queue_.pop();
            diagnostics_.overflow_errors++;
        }

        uint32_t* rx_buffer = reinterpret_cast<uint32_t*>(base_address_ + hi6130::REG_RX_MSG_BASE);
        uint32_t msg_info = read_register(hi6130::REG_RT_MSG_INFO);
        uint32_t msg_length = (msg_info >> 16) & 0xFFFF;

        if (msg_length > 0 && msg_length <= avionics::ARINC629Message::MAX_MESSAGE_LENGTH) {
            std::vector<uint8_t> data;
            data.reserve(msg_length);

            for (size_t i = 0; i < msg_length; i += 4) {
                uint32_t word = rx_buffer[i / 4];
                for (size_t j = 0; j < 4 && (i + j) < msg_length; ++j) {
                    data.push_back(static_cast<uint8_t>((word >> (j * 8)) & 0xFF));
                }
            }

            try {
                auto message = avionics::ARINC629Message::deserialize(data);
                rx_queue_.push(message);
            } catch (...) {
                diagnostics_.crc_errors++;
            }
        }

        write_register(hi6130::REG_RT_MSG_INFO, 0);
        status = read_register(hi6130::REG_A629_STATUS);
    }
}

HALResult HoneywellHI6130Driver::apply_schedule_to_hardware() {
    for (size_t i = 0; i < schedule_entries_.size() && i < hi6130::TX_MSG_MAX_COUNT; ++i) {
        const auto& entry = schedule_entries_[i];
        uint32_t entry_offset = hi6130::REG_TX_MSG_BASE + (i * hi6130::TX_MSG_ENTRY_SIZE);

        uint32_t control = entry.enabled ? 0x0001 : 0x0000;
        control |= (static_cast<uint32_t>(entry.priority) << 8);
        write_register(entry_offset, control);
        write_register(entry_offset + 4, entry.period_us);
        write_register(entry_offset + 8, entry.offset_us);
        write_register(entry_offset + 12, entry.message_id);
    }

    return HALResult::SUCCESS;
}

uint32_t HoneywellHI6130Driver::calculate_crc32(const uint8_t* data, size_t length) const {
    uint32_t crc = 0xFFFFFFFF;
    const uint32_t polynomial = 0x04C11DB7;

    for (size_t i = 0; i < length; ++i) {
        crc ^= (static_cast<uint32_t>(data[i]) << 24);
        for (int j = 0; j < 8; ++j) {
            if (crc & 0x80000000) {
                crc = (crc << 1) ^ polynomial;
            } else {
                crc <<= 1;
            }
        }
    }

    return crc ^ 0xFFFFFFFF;
}


// DDC BU-65169 Driver Implementation

DDCBU65169Driver::DDCBU65169Driver(uintptr_t base_address)
    : base_address_(base_address) {
    diagnostics_a_.reset();
    diagnostics_b_.reset();
    message_filters_.fill(true);
}

DDCBU65169Driver::~DDCBU65169Driver() {
    if (initialized_.load()) {
        shutdown();
    }
}

void DDCBU65169Driver::write_register(uint32_t offset, uint32_t value) {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(base_address_ + offset);
    *reg = value;
    asm volatile("" ::: "memory");
}

uint32_t DDCBU65169Driver::read_register(uint32_t offset) const {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(base_address_ + offset);
    asm volatile("" ::: "memory");
    return *reg;
}

uint32_t DDCBU65169Driver::get_channel_config_base(Channel channel) const {
    return (channel == Channel::A) ? bu65169::REG_CHA_CONFIG : bu65169::REG_CHB_CONFIG;
}

HALResult DDCBU65169Driver::initialize(const HardwareConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_.load()) {
        return HALResult::ERROR_ALREADY_INITIALIZED;
    }

    config_ = config;
    terminal_id_ = static_cast<uint8_t>(config.terminal_address);
    protocol_mode_ = config.bus_mode;

    write_register(bu65169::REG_GLOBAL_RESET, 0x0001);
    std::this_thread::sleep_for(std::chrono::microseconds(200));

    uint32_t status = read_register(bu65169::REG_GLOBAL_STATUS);
    if (status & 0x0001) {
        return HALResult::ERROR_HARDWARE_FAULT;
    }

    uint32_t global_ctrl = bu65169::GCTRL_TIMESTAMP_ENABLE;
    write_register(bu65169::REG_GLOBAL_CONTROL, global_ctrl);

    auto configure_channel = [this](Channel ch, const HardwareConfig& cfg) {
        uint32_t base = get_channel_config_base(ch);

        uint32_t ch_config = bu65169::CHCFG_CRC_CHECK | bu65169::CHCFG_CRC_GENERATE |
                            bu65169::CHCFG_AUTO_SYNC | bu65169::CHCFG_COLLISION_DETECT;

        switch (cfg.bus_mode) {
            case HardwareConfig::BusMode::BASIC_PROTOCOL:
                ch_config |= bu65169::CHCFG_BASIC_PROTOCOL;
                break;
            case HardwareConfig::BusMode::COMBINED_PROTOCOL:
                ch_config |= bu65169::CHCFG_COMBINED_PROTOCOL;
                break;
            case HardwareConfig::BusMode::PERIODIC_PROTOCOL:
                ch_config |= bu65169::CHCFG_PERIODIC_PROTOCOL;
                break;
        }

        write_register(base, ch_config);
        write_register(base + (bu65169::REG_CHA_TERMINAL_ID - bu65169::REG_CHA_CONFIG),
                      cfg.terminal_address);

        uint32_t sync_config = (cfg.sync_interval_us > 0 ? cfg.sync_interval_us :
                               bu65169::MIN_SYNC_GAP_US);
        write_register(base + (bu65169::REG_CHA_SYNC_CONFIG - bu65169::REG_CHA_CONFIG),
                      sync_config);
    };

    configure_channel(Channel::A, config);
    configure_channel(Channel::B, config);

    diagnostics_a_.reset();
    diagnostics_b_.reset();
    diagnostics_a_.bus_healthy = true;
    diagnostics_b_.bus_healthy = true;

    initialized_.store(true);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::shutdown() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    disable_interrupts();
    stop_transmission();

    write_register(bu65169::REG_GLOBAL_CONTROL, 0);
    write_register(bu65169::REG_CHA_CONFIG, 0);
    write_register(bu65169::REG_CHB_CONFIG, 0);

    while (!rx_queue_a_.empty()) rx_queue_a_.pop();
    while (!rx_queue_b_.empty()) rx_queue_b_.pop();

    initialized_.store(false);
    cha_enabled_.store(false);
    chb_enabled_.store(false);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    write_register(bu65169::REG_GLOBAL_RESET, 0x0001);
    std::this_thread::sleep_for(std::chrono::microseconds(200));

    uint32_t status = read_register(bu65169::REG_GLOBAL_STATUS);
    if (status & 0x0001) {
        return HALResult::ERROR_HARDWARE_FAULT;
    }

    while (!rx_queue_a_.empty()) rx_queue_a_.pop();
    while (!rx_queue_b_.empty()) rx_queue_b_.pop();

    diagnostics_a_.reset();
    diagnostics_b_.reset();
    cha_enabled_.store(false);
    chb_enabled_.store(false);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::configure_controller(const HardwareConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    config_ = config;
    terminal_id_ = static_cast<uint8_t>(config.terminal_address);
    protocol_mode_ = config.bus_mode;

    auto configure_channel = [this](Channel ch) {
        uint32_t base = get_channel_config_base(ch);
        uint32_t ch_config = read_register(base);

        ch_config &= ~0x03;

        switch (protocol_mode_) {
            case HardwareConfig::BusMode::BASIC_PROTOCOL:
                ch_config |= bu65169::CHCFG_BASIC_PROTOCOL;
                break;
            case HardwareConfig::BusMode::COMBINED_PROTOCOL:
                ch_config |= bu65169::CHCFG_COMBINED_PROTOCOL;
                break;
            case HardwareConfig::BusMode::PERIODIC_PROTOCOL:
                ch_config |= bu65169::CHCFG_PERIODIC_PROTOCOL;
                break;
        }

        write_register(base, ch_config);
        write_register(base + (bu65169::REG_CHA_TERMINAL_ID - bu65169::REG_CHA_CONFIG),
                      terminal_id_);
    };

    configure_channel(Channel::A);
    configure_channel(Channel::B);

    return HALResult::SUCCESS;
}

ARINC629HAL::BusStatus DDCBU65169Driver::get_bus_status() const {
    std::lock_guard<std::mutex> lock(mutex_);

    BusStatus status = {};

    if (!initialized_.load()) {
        return status;
    }

    uint32_t base = get_channel_config_base(active_channel_);
    uint32_t ch_status = read_register(base + (bu65169::REG_CHA_STATUS - bu65169::REG_CHA_CONFIG));

    status.bus_active = (ch_status & bu65169::CHSTAT_BUS_ACTIVE) != 0;
    status.sync_valid = (ch_status & bu65169::CHSTAT_SYNC_VALID) != 0;
    status.transmit_enabled = (active_channel_ == Channel::A) ?
                              cha_enabled_.load() : chb_enabled_.load();
    status.collision_count = read_register(base +
        (bu65169::REG_CHA_COLLISION_COUNT - bu65169::REG_CHA_CONFIG));
    status.message_count = read_register(base +
        (bu65169::REG_CHA_MSG_COUNT - bu65169::REG_CHA_CONFIG));

    uint32_t utilization = read_register(base +
        (bu65169::REG_CHA_BUS_UTILIZATION - bu65169::REG_CHA_CONFIG));
    status.bus_utilization_percent = static_cast<float>(utilization) / 100.0f;

    return status;
}

HALResult DDCBU65169Driver::start_transmission() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    auto enable_channel = [this](Channel ch) {
        uint32_t base = get_channel_config_base(ch);
        uint32_t ch_config = read_register(base);
        ch_config |= bu65169::CHCFG_TX_ENABLE | bu65169::CHCFG_RX_ENABLE;
        write_register(base, ch_config);
    };

    uint32_t global_ctrl = read_register(bu65169::REG_GLOBAL_CONTROL);

    enable_channel(Channel::A);
    global_ctrl |= bu65169::GCTRL_CHA_ENABLE;
    cha_enabled_.store(true);

    if (redundancy_mode_.load()) {
        enable_channel(Channel::B);
        global_ctrl |= bu65169::GCTRL_CHB_ENABLE;
        chb_enabled_.store(true);
    }

    write_register(bu65169::REG_GLOBAL_CONTROL, global_ctrl);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::stop_transmission() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    auto disable_channel = [this](Channel ch) {
        uint32_t base = get_channel_config_base(ch);
        uint32_t ch_config = read_register(base);
        ch_config &= ~(bu65169::CHCFG_TX_ENABLE | bu65169::CHCFG_RX_ENABLE);
        write_register(base, ch_config);
    };

    uint32_t global_ctrl = read_register(bu65169::REG_GLOBAL_CONTROL);
    global_ctrl &= ~(bu65169::GCTRL_CHA_ENABLE | bu65169::GCTRL_CHB_ENABLE);
    write_register(bu65169::REG_GLOBAL_CONTROL, global_ctrl);

    disable_channel(Channel::A);
    disable_channel(Channel::B);

    cha_enabled_.store(false);
    chb_enabled_.store(false);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::synchronize_bus() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    auto sync_channel = [this](Channel ch) -> HALResult {
        uint32_t base = get_channel_config_base(ch);
        uint32_t ch_config = read_register(base);
        ch_config |= bu65169::CHCFG_AUTO_SYNC;
        write_register(base, ch_config);

        auto start = std::chrono::steady_clock::now();
        while (true) {
            uint32_t status = read_register(base +
                (bu65169::REG_CHA_STATUS - bu65169::REG_CHA_CONFIG));
            if (status & bu65169::CHSTAT_SYNC_VALID) {
                return HALResult::SUCCESS;
            }

            auto elapsed = std::chrono::steady_clock::now() - start;
            if (elapsed > std::chrono::milliseconds(100)) {
                return HALResult::ERROR_TIMEOUT;
            }

            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
    };

    HALResult result = sync_channel(Channel::A);
    if (result == HALResult::SUCCESS) {
        diagnostics_a_.sync_valid = true;
    }

    if (redundancy_mode_.load()) {
        result = sync_channel(Channel::B);
        if (result == HALResult::SUCCESS) {
            diagnostics_b_.sync_valid = true;
        }
    }

    return result;
}

HALResult DDCBU65169Driver::transmit_message(const avionics::ARINC629Message& message) {
    return transmit_message_on_channel(active_channel_, message);
}

HALResult DDCBU65169Driver::receive_message(avionics::ARINC629Message& message) {
    return receive_message_from_channel(active_channel_, message);
}

bool DDCBU65169Driver::is_message_available() const {
    return is_message_available_on_channel(active_channel_);
}

HALResult DDCBU65169Driver::transmit_message_on_channel(Channel channel,
    const avionics::ARINC629Message& message) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    bool channel_enabled = (channel == Channel::A) ? cha_enabled_.load() : chb_enabled_.load();
    if (!channel_enabled) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    auto result = wait_for_tx_ready(channel, std::chrono::microseconds(1000));
    if (result != HALResult::SUCCESS) {
        return result;
    }

    result = write_message_to_fifo(channel, message);
    if (result != HALResult::SUCCESS) {
        return result;
    }

    ARINC629DiagnosticData& diag = (channel == Channel::A) ? diagnostics_a_ : diagnostics_b_;
    diag.total_messages_transmitted++;
    diag.last_transmission = std::chrono::steady_clock::now();

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::receive_message_from_channel(Channel channel,
    avionics::ARINC629Message& message) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    process_received_messages(channel);

    std::queue<avionics::ARINC629Message>& queue =
        (channel == Channel::A) ? rx_queue_a_ : rx_queue_b_;

    if (queue.empty()) {
        return HALResult::ERROR_NO_DATA;
    }

    message = queue.front();
    queue.pop();

    ARINC629DiagnosticData& diag = (channel == Channel::A) ? diagnostics_a_ : diagnostics_b_;
    diag.total_messages_received++;
    diag.last_reception = std::chrono::steady_clock::now();

    if (message_callback_) {
        message_callback_(message);
    }

    return HALResult::SUCCESS;
}

bool DDCBU65169Driver::is_message_available_on_channel(Channel channel) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return false;
    }

    const std::queue<avionics::ARINC629Message>& queue =
        (channel == Channel::A) ? rx_queue_a_ : rx_queue_b_;

    if (!queue.empty()) {
        return true;
    }

    uint32_t base = get_channel_config_base(channel);
    uint32_t status = read_register(base + (bu65169::REG_CHA_STATUS - bu65169::REG_CHA_CONFIG));

    return (status & bu65169::CHSTAT_RX_READY) != 0;
}

HALResult DDCBU65169Driver::configure_schedule(
    const std::vector<avionics::ARINC629Schedule>& schedules) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    schedule_entries_.clear();
    schedule_entries_.reserve(schedules.size());

    for (const auto& sched : schedules) {
        ARINC629HWScheduleEntry entry;
        entry.message_id = static_cast<uint16_t>(sched.message_id);
        entry.priority = static_cast<uint8_t>(sched.priority);
        entry.period_us = static_cast<uint32_t>(sched.period.count());
        entry.offset_us = static_cast<uint32_t>(sched.offset.count());
        entry.enabled = sched.enabled;
        entry.buffer_address = 0;
        entry.buffer_length = 0;
        schedule_entries_.push_back(entry);
    }

    return apply_schedule_to_hardware();
}

HALResult DDCBU65169Driver::enable_periodic_transmission() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    auto enable_periodic = [this](Channel ch) {
        uint32_t base = get_channel_config_base(ch);
        uint32_t ch_config = read_register(base);
        ch_config &= ~0x03;
        ch_config |= bu65169::CHCFG_PERIODIC_PROTOCOL;
        write_register(base, ch_config);
    };

    enable_periodic(Channel::A);
    if (redundancy_mode_.load()) {
        enable_periodic(Channel::B);
    }

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::disable_periodic_transmission() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    auto disable_periodic = [this](Channel ch) {
        uint32_t base = get_channel_config_base(ch);
        uint32_t ch_config = read_register(base);
        ch_config &= ~0x03;
        ch_config |= bu65169::CHCFG_BASIC_PROTOCOL;
        write_register(base, ch_config);
    };

    disable_periodic(Channel::A);
    disable_periodic(Channel::B);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::perform_bus_test() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    write_register(bu65169::REG_BIT_CONTROL, bu65169::BIT_START | bu65169::BIT_MEMORY_TEST);

    auto start = std::chrono::steady_clock::now();
    while (true) {
        uint32_t status = read_register(bu65169::REG_BIT_STATUS);
        if (status & bu65169::BITSTAT_COMPLETE) {
            if (status & bu65169::BITSTAT_PASS) {
                diagnostics_a_.bit_test_passed = true;
                diagnostics_b_.bit_test_passed = true;
                diagnostics_a_.last_bit_test = std::chrono::steady_clock::now();
                diagnostics_b_.last_bit_test = std::chrono::steady_clock::now();
                return HALResult::SUCCESS;
            } else {
                diagnostics_a_.bit_failures++;
                diagnostics_b_.bit_failures++;
                return HALResult::ERROR_SELF_TEST_FAILED;
            }
        }

        auto elapsed = std::chrono::steady_clock::now() - start;
        if (elapsed > std::chrono::milliseconds(bu65169::SELF_TEST_TIMEOUT_MS)) {
            return HALResult::ERROR_TIMEOUT;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

HALResult DDCBU65169Driver::measure_bus_loading() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t util_a = read_register(bu65169::REG_CHA_BUS_UTILIZATION);
    uint32_t util_b = read_register(bu65169::REG_CHB_BUS_UTILIZATION);

    diagnostics_a_.bus_utilization_percent = static_cast<float>(util_a) / 100.0f;
    diagnostics_b_.bus_utilization_percent = static_cast<float>(util_b) / 100.0f;

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::detect_bus_anomalies() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    bool anomaly_found = false;

    auto check_channel = [this, &anomaly_found](Channel ch) {
        uint32_t base = get_channel_config_base(ch);
        uint32_t status = read_register(base +
            (bu65169::REG_CHA_STATUS - bu65169::REG_CHA_CONFIG));

        ARINC629DiagnosticData& diag = (ch == Channel::A) ? diagnostics_a_ : diagnostics_b_;

        if (status & bu65169::CHSTAT_COLLISION) {
            diag.collision_errors++;
            anomaly_found = true;
        }
        if (status & bu65169::CHSTAT_CRC_ERROR) {
            diag.crc_errors++;
            anomaly_found = true;
        }
        if (status & bu65169::CHSTAT_TIMEOUT) {
            diag.timeout_errors++;
            anomaly_found = true;
        }
        if (status & bu65169::CHSTAT_FIFO_OVERFLOW) {
            diag.overflow_errors++;
            anomaly_found = true;
        }

        diag.bus_healthy = !anomaly_found;
    };

    check_channel(Channel::A);
    if (chb_enabled_.load()) {
        check_channel(Channel::B);
    }

    return anomaly_found ? HALResult::ERROR_HARDWARE_FAULT : HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::select_active_channel(Channel channel) {
    std::lock_guard<std::mutex> lock(mutex_);
    active_channel_ = channel;
    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::get_active_channel(Channel& channel) const {
    std::lock_guard<std::mutex> lock(mutex_);
    channel = active_channel_;
    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::enable_channel(Channel channel) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t global_ctrl = read_register(bu65169::REG_GLOBAL_CONTROL);
    uint32_t base = get_channel_config_base(channel);
    uint32_t ch_config = read_register(base);

    ch_config |= bu65169::CHCFG_TX_ENABLE | bu65169::CHCFG_RX_ENABLE;
    write_register(base, ch_config);

    if (channel == Channel::A) {
        global_ctrl |= bu65169::GCTRL_CHA_ENABLE;
        cha_enabled_.store(true);
    } else {
        global_ctrl |= bu65169::GCTRL_CHB_ENABLE;
        chb_enabled_.store(true);
    }

    write_register(bu65169::REG_GLOBAL_CONTROL, global_ctrl);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::disable_channel(Channel channel) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t global_ctrl = read_register(bu65169::REG_GLOBAL_CONTROL);
    uint32_t base = get_channel_config_base(channel);
    uint32_t ch_config = read_register(base);

    ch_config &= ~(bu65169::CHCFG_TX_ENABLE | bu65169::CHCFG_RX_ENABLE);
    write_register(base, ch_config);

    if (channel == Channel::A) {
        global_ctrl &= ~bu65169::GCTRL_CHA_ENABLE;
        cha_enabled_.store(false);
    } else {
        global_ctrl &= ~bu65169::GCTRL_CHB_ENABLE;
        chb_enabled_.store(false);
    }

    write_register(bu65169::REG_GLOBAL_CONTROL, global_ctrl);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::get_channel_status(Channel channel, BusStatus& status) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t base = get_channel_config_base(channel);
    uint32_t ch_status = read_register(base + (bu65169::REG_CHA_STATUS - bu65169::REG_CHA_CONFIG));

    status.bus_active = (ch_status & bu65169::CHSTAT_BUS_ACTIVE) != 0;
    status.sync_valid = (ch_status & bu65169::CHSTAT_SYNC_VALID) != 0;
    status.transmit_enabled = (channel == Channel::A) ? cha_enabled_.load() : chb_enabled_.load();
    status.collision_count = read_register(base +
        (bu65169::REG_CHA_COLLISION_COUNT - bu65169::REG_CHA_CONFIG));
    status.message_count = read_register(base +
        (bu65169::REG_CHA_MSG_COUNT - bu65169::REG_CHA_CONFIG));

    uint32_t utilization = read_register(base +
        (bu65169::REG_CHA_BUS_UTILIZATION - bu65169::REG_CHA_CONFIG));
    status.bus_utilization_percent = static_cast<float>(utilization) / 100.0f;

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::enable_redundancy_mode() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t global_ctrl = read_register(bu65169::REG_GLOBAL_CONTROL);
    global_ctrl |= bu65169::GCTRL_REDUNDANCY_MODE | bu65169::GCTRL_CHA_ENABLE |
                   bu65169::GCTRL_CHB_ENABLE;
    write_register(bu65169::REG_GLOBAL_CONTROL, global_ctrl);

    redundancy_mode_.store(true);
    cha_enabled_.store(true);
    chb_enabled_.store(true);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::disable_redundancy_mode() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t global_ctrl = read_register(bu65169::REG_GLOBAL_CONTROL);
    global_ctrl &= ~bu65169::GCTRL_REDUNDANCY_MODE;
    write_register(bu65169::REG_GLOBAL_CONTROL, global_ctrl);

    redundancy_mode_.store(false);

    return HALResult::SUCCESS;
}

bool DDCBU65169Driver::is_redundancy_mode_active() const {
    return redundancy_mode_.load();
}

HALResult DDCBU65169Driver::set_terminal_id(uint8_t terminal_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    terminal_id_ = terminal_id;

    write_register(bu65169::REG_CHA_TERMINAL_ID, terminal_id);
    write_register(bu65169::REG_CHB_TERMINAL_ID, terminal_id);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::get_terminal_id(uint8_t& terminal_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    terminal_id = terminal_id_;
    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::set_protocol_mode(HardwareConfig::BusMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    protocol_mode_ = mode;

    auto set_mode = [this, mode](Channel ch) {
        uint32_t base = get_channel_config_base(ch);
        uint32_t ch_config = read_register(base);
        ch_config &= ~0x03;

        switch (mode) {
            case HardwareConfig::BusMode::BASIC_PROTOCOL:
                ch_config |= bu65169::CHCFG_BASIC_PROTOCOL;
                break;
            case HardwareConfig::BusMode::COMBINED_PROTOCOL:
                ch_config |= bu65169::CHCFG_COMBINED_PROTOCOL;
                break;
            case HardwareConfig::BusMode::PERIODIC_PROTOCOL:
                ch_config |= bu65169::CHCFG_PERIODIC_PROTOCOL;
                break;
        }

        write_register(base, ch_config);
    };

    set_mode(Channel::A);
    set_mode(Channel::B);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::enable_interrupts(uint32_t mask,
                                              ARINC629InterruptCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    interrupt_callback_ = callback;
    write_register(bu65169::REG_INT_ENABLE, mask);

    uint32_t global_ctrl = read_register(bu65169::REG_GLOBAL_CONTROL);
    global_ctrl |= bu65169::GCTRL_INT_ENABLE;
    write_register(bu65169::REG_GLOBAL_CONTROL, global_ctrl);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::disable_interrupts() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    write_register(bu65169::REG_INT_ENABLE, 0);

    uint32_t global_ctrl = read_register(bu65169::REG_GLOBAL_CONTROL);
    global_ctrl &= ~bu65169::GCTRL_INT_ENABLE;
    write_register(bu65169::REG_GLOBAL_CONTROL, global_ctrl);

    interrupt_callback_ = nullptr;

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::register_message_callback(ARINC629MessageCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    message_callback_ = callback;
    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::configure_dma(Channel channel, bool is_tx,
                                          uintptr_t buffer_address, uint32_t buffer_size) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t addr_reg = is_tx ? bu65169::REG_DMA_TX_BASE_ADDR : bu65169::REG_DMA_RX_BASE_ADDR;
    uint32_t count_reg = is_tx ? bu65169::REG_DMA_TX_COUNT : bu65169::REG_DMA_RX_COUNT;

    write_register(addr_reg, static_cast<uint32_t>(buffer_address));
    write_register(count_reg, buffer_size);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::start_dma_transfer(Channel channel, bool is_tx) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t global_ctrl = read_register(bu65169::REG_GLOBAL_CONTROL);
    global_ctrl |= bu65169::GCTRL_DMA_ENABLE;
    write_register(bu65169::REG_GLOBAL_CONTROL, global_ctrl);

    uint32_t dma_ctrl = read_register(bu65169::REG_DMA_GLOBAL_CTRL);
    dma_ctrl |= 0x0001;
    write_register(bu65169::REG_DMA_GLOBAL_CTRL, dma_ctrl);

    dma_enabled_.store(true);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::stop_dma_transfer(Channel channel, bool is_tx) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t dma_ctrl = read_register(bu65169::REG_DMA_GLOBAL_CTRL);
    dma_ctrl &= ~0x0001;
    write_register(bu65169::REG_DMA_GLOBAL_CTRL, dma_ctrl);

    uint32_t global_ctrl = read_register(bu65169::REG_GLOBAL_CONTROL);
    global_ctrl &= ~bu65169::GCTRL_DMA_ENABLE;
    write_register(bu65169::REG_GLOBAL_CONTROL, global_ctrl);

    dma_enabled_.store(false);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::get_dma_status(Channel channel, bool is_tx,
                                           uint32_t& transferred) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t current_reg = is_tx ? bu65169::REG_DMA_TX_CURRENT : bu65169::REG_DMA_RX_CURRENT;
    transferred = read_register(current_reg);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::configure_message_filter(uint16_t message_id, bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    message_filters_[message_id] = enable;

    uint32_t filter_index = message_id / 32;
    uint32_t filter_bit = message_id % 32;

    if (filter_index < bu65169::RX_FILTER_ENTRIES) {
        uint32_t filter_offset = bu65169::REG_RX_FILTER_BASE +
                                (filter_index * bu65169::RX_FILTER_ENTRY_SIZE);
        uint32_t filter_value = read_register(filter_offset);

        if (enable) {
            filter_value |= (1U << filter_bit);
        } else {
            filter_value &= ~(1U << filter_bit);
        }

        write_register(filter_offset, filter_value);
    }

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::clear_all_filters() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    message_filters_.fill(true);

    for (uint32_t i = 0; i < bu65169::RX_FILTER_ENTRIES; ++i) {
        write_register(bu65169::REG_RX_FILTER_BASE + (i * bu65169::RX_FILTER_ENTRY_SIZE),
                      0xFFFFFFFF);
    }

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::configure_timing(uint32_t sync_gap_us, uint32_t msg_gap_us) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    write_register(bu65169::REG_CHA_SYNC_CONFIG, sync_gap_us);
    write_register(bu65169::REG_CHA_TIMING, msg_gap_us);
    write_register(bu65169::REG_CHB_SYNC_CONFIG, sync_gap_us);
    write_register(bu65169::REG_CHB_TIMING, msg_gap_us);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::get_bus_utilization(Channel channel, float& utilization) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t base = get_channel_config_base(channel);
    uint32_t util = read_register(base +
        (bu65169::REG_CHA_BUS_UTILIZATION - bu65169::REG_CHA_CONFIG));

    utilization = static_cast<float>(util) / 100.0f;

    return HALResult::SUCCESS;
}

ARINC629DiagnosticData DDCBU65169Driver::get_diagnostics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    ARINC629DiagnosticData combined;
    combined.total_messages_transmitted = diagnostics_a_.total_messages_transmitted +
                                         diagnostics_b_.total_messages_transmitted;
    combined.total_messages_received = diagnostics_a_.total_messages_received +
                                      diagnostics_b_.total_messages_received;
    combined.crc_errors = diagnostics_a_.crc_errors + diagnostics_b_.crc_errors;
    combined.collision_errors = diagnostics_a_.collision_errors + diagnostics_b_.collision_errors;
    combined.timeout_errors = diagnostics_a_.timeout_errors + diagnostics_b_.timeout_errors;
    combined.overflow_errors = diagnostics_a_.overflow_errors + diagnostics_b_.overflow_errors;
    combined.bit_failures = diagnostics_a_.bit_failures + diagnostics_b_.bit_failures;
    combined.bus_utilization_percent = (diagnostics_a_.bus_utilization_percent +
                                        diagnostics_b_.bus_utilization_percent) / 2.0f;
    combined.bit_test_passed = diagnostics_a_.bit_test_passed && diagnostics_b_.bit_test_passed;
    combined.sync_valid = diagnostics_a_.sync_valid && diagnostics_b_.sync_valid;
    combined.bus_healthy = diagnostics_a_.bus_healthy && diagnostics_b_.bus_healthy;
    combined.last_transmission = std::max(diagnostics_a_.last_transmission,
                                         diagnostics_b_.last_transmission);
    combined.last_reception = std::max(diagnostics_a_.last_reception,
                                      diagnostics_b_.last_reception);
    combined.last_bit_test = std::max(diagnostics_a_.last_bit_test,
                                     diagnostics_b_.last_bit_test);

    return combined;
}

ARINC629DiagnosticData DDCBU65169Driver::get_channel_diagnostics(Channel channel) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return (channel == Channel::A) ? diagnostics_a_ : diagnostics_b_;
}

HALResult DDCBU65169Driver::clear_error_counters() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    diagnostics_a_.crc_errors = 0;
    diagnostics_a_.collision_errors = 0;
    diagnostics_a_.timeout_errors = 0;
    diagnostics_a_.overflow_errors = 0;

    diagnostics_b_.crc_errors = 0;
    diagnostics_b_.collision_errors = 0;
    diagnostics_b_.timeout_errors = 0;
    diagnostics_b_.overflow_errors = 0;

    write_register(bu65169::REG_CHA_ERROR_COUNT, 0);
    write_register(bu65169::REG_CHA_COLLISION_COUNT, 0);
    write_register(bu65169::REG_CHB_ERROR_COUNT, 0);
    write_register(bu65169::REG_CHB_COLLISION_COUNT, 0);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::get_firmware_version(uint32_t& version) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    version = read_register(bu65169::REG_FIRMWARE_VERSION);
    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::get_board_id(uint32_t& board_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    board_id = read_register(bu65169::REG_BOARD_ID);
    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::get_serial_number(uint32_t& serial) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    serial = read_register(bu65169::REG_SERIAL_NUMBER);
    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::get_temperature(float& celsius) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t raw_temp = read_register(bu65169::REG_TEMPERATURE);
    celsius = static_cast<float>(raw_temp) / 10.0f;

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::perform_loopback_test(Channel channel) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    uint32_t global_ctrl = read_register(bu65169::REG_GLOBAL_CONTROL);
    if (channel == Channel::A) {
        global_ctrl |= bu65169::GCTRL_LOOPBACK_A;
    } else {
        global_ctrl |= bu65169::GCTRL_LOOPBACK_B;
    }
    write_register(bu65169::REG_GLOBAL_CONTROL, global_ctrl);

    write_register(bu65169::REG_BIT_CONTROL, bu65169::BIT_START | bu65169::BIT_LOOPBACK_INT);

    auto start = std::chrono::steady_clock::now();
    HALResult result = HALResult::ERROR_TIMEOUT;

    while (true) {
        uint32_t status = read_register(bu65169::REG_BIT_STATUS);
        if (status & bu65169::BITSTAT_COMPLETE) {
            if (status & bu65169::BITSTAT_LOOPBACK_PASS) {
                result = HALResult::SUCCESS;
            } else {
                result = HALResult::ERROR_SELF_TEST_FAILED;
            }
            break;
        }

        auto elapsed = std::chrono::steady_clock::now() - start;
        if (elapsed > std::chrono::milliseconds(bu65169::SELF_TEST_TIMEOUT_MS)) {
            break;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    global_ctrl = read_register(bu65169::REG_GLOBAL_CONTROL);
    global_ctrl &= ~(bu65169::GCTRL_LOOPBACK_A | bu65169::GCTRL_LOOPBACK_B);
    write_register(bu65169::REG_GLOBAL_CONTROL, global_ctrl);

    ARINC629DiagnosticData& diag = (channel == Channel::A) ? diagnostics_a_ : diagnostics_b_;
    diag.bit_test_passed = (result == HALResult::SUCCESS);
    diag.last_bit_test = std::chrono::steady_clock::now();
    if (result != HALResult::SUCCESS) {
        diag.bit_failures++;
    }

    return result;
}

HALResult DDCBU65169Driver::perform_exhaustive_bit_test() {
    HALResult result = perform_bus_test();
    if (result != HALResult::SUCCESS) {
        return result;
    }

    result = perform_loopback_test(Channel::A);
    if (result != HALResult::SUCCESS) {
        return result;
    }

    result = perform_loopback_test(Channel::B);
    if (result != HALResult::SUCCESS) {
        return result;
    }

    result = perform_pattern_test();
    if (result != HALResult::SUCCESS) {
        return result;
    }

    result = perform_crc_test();
    if (result != HALResult::SUCCESS) {
        return result;
    }

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::perform_pattern_test() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    write_register(bu65169::REG_BIT_PATTERN_TX, 0xAAAAAAAA);
    write_register(bu65169::REG_BIT_CONTROL, bu65169::BIT_START | bu65169::BIT_PATTERN_TEST);

    auto start = std::chrono::steady_clock::now();
    while (true) {
        uint32_t status = read_register(bu65169::REG_BIT_STATUS);
        if (status & bu65169::BITSTAT_COMPLETE) {
            if (status & bu65169::BITSTAT_PATTERN_PASS) {
                return HALResult::SUCCESS;
            } else {
                return HALResult::ERROR_SELF_TEST_FAILED;
            }
        }

        auto elapsed = std::chrono::steady_clock::now() - start;
        if (elapsed > std::chrono::milliseconds(bu65169::SELF_TEST_TIMEOUT_MS)) {
            return HALResult::ERROR_TIMEOUT;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

HALResult DDCBU65169Driver::perform_crc_test() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_.load()) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    write_register(bu65169::REG_BIT_CONTROL, bu65169::BIT_START | bu65169::BIT_CRC_TEST);

    auto start = std::chrono::steady_clock::now();
    while (true) {
        uint32_t status = read_register(bu65169::REG_BIT_STATUS);
        if (status & bu65169::BITSTAT_COMPLETE) {
            if (status & bu65169::BITSTAT_CRC_PASS) {
                return HALResult::SUCCESS;
            } else {
                return HALResult::ERROR_SELF_TEST_FAILED;
            }
        }

        auto elapsed = std::chrono::steady_clock::now() - start;
        if (elapsed > std::chrono::milliseconds(bu65169::SELF_TEST_TIMEOUT_MS)) {
            return HALResult::ERROR_TIMEOUT;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

HALResult DDCBU65169Driver::wait_for_tx_ready(Channel channel, std::chrono::microseconds timeout) {
    auto start = std::chrono::steady_clock::now();
    uint32_t base = get_channel_config_base(channel);

    while (true) {
        uint32_t status = read_register(base +
            (bu65169::REG_CHA_STATUS - bu65169::REG_CHA_CONFIG));
        if (status & bu65169::CHSTAT_TX_READY) {
            return HALResult::SUCCESS;
        }

        auto elapsed = std::chrono::steady_clock::now() - start;
        if (elapsed > timeout) {
            ARINC629DiagnosticData& diag = (channel == Channel::A) ?
                                          diagnostics_a_ : diagnostics_b_;
            diag.timeout_errors++;
            return HALResult::ERROR_TIMEOUT;
        }

        std::this_thread::sleep_for(std::chrono::microseconds(10));
    }
}

HALResult DDCBU65169Driver::wait_for_rx_data(Channel channel, std::chrono::microseconds timeout) {
    auto start = std::chrono::steady_clock::now();
    uint32_t base = get_channel_config_base(channel);

    while (true) {
        uint32_t status = read_register(base +
            (bu65169::REG_CHA_STATUS - bu65169::REG_CHA_CONFIG));
        if (status & bu65169::CHSTAT_RX_READY) {
            return HALResult::SUCCESS;
        }

        auto elapsed = std::chrono::steady_clock::now() - start;
        if (elapsed > timeout) {
            ARINC629DiagnosticData& diag = (channel == Channel::A) ?
                                          diagnostics_a_ : diagnostics_b_;
            diag.timeout_errors++;
            return HALResult::ERROR_TIMEOUT;
        }

        std::this_thread::sleep_for(std::chrono::microseconds(10));
    }
}

void DDCBU65169Driver::update_diagnostics_on_error(Channel channel, uint32_t status) {
    ARINC629DiagnosticData& diag = (channel == Channel::A) ? diagnostics_a_ : diagnostics_b_;
    diag.bus_healthy = false;

    if (status & bu65169::CHSTAT_COLLISION) {
        diag.collision_errors++;
    }
    if (status & bu65169::CHSTAT_CRC_ERROR) {
        diag.crc_errors++;
    }
    if (status & bu65169::CHSTAT_TIMEOUT) {
        diag.timeout_errors++;
    }
    if (status & bu65169::CHSTAT_FIFO_OVERFLOW) {
        diag.overflow_errors++;
    }
}

HALResult DDCBU65169Driver::write_message_to_fifo(Channel channel,
    const avionics::ARINC629Message& message) {

    uint32_t tx_ctrl = read_register(bu65169::REG_TX_CONTROL);
    uint32_t fifo_status = read_register(bu65169::REG_TX_FIFO_STATUS);

    if (fifo_status & bu65169::FIFO_FULL) {
        return HALResult::ERROR_BUSY;
    }

    auto serialized = message.serialize();
    uint32_t buffer_offset = bu65169::REG_MSG_BUFFER_BASE + bu65169::TX_MSG_BUFFER_OFFSET;
    volatile uint32_t* buffer = reinterpret_cast<volatile uint32_t*>(base_address_ + buffer_offset);

    for (size_t i = 0; i < serialized.size(); i += 4) {
        uint32_t word = 0;
        for (size_t j = 0; j < 4 && (i + j) < serialized.size(); ++j) {
            word |= static_cast<uint32_t>(serialized[i + j]) << (j * 8);
        }
        buffer[i / 4] = word;
    }

    write_register(bu65169::REG_TX_MSG_COUNT, static_cast<uint32_t>(serialized.size()));

    tx_ctrl |= bu65169::TXCTRL_IMMEDIATE;
    write_register(bu65169::REG_TX_CONTROL, tx_ctrl);

    return HALResult::SUCCESS;
}

HALResult DDCBU65169Driver::read_message_from_fifo(Channel channel,
    avionics::ARINC629Message& message) {

    uint32_t fifo_status = read_register(bu65169::REG_RX_FIFO_STATUS);

    if (fifo_status & bu65169::FIFO_EMPTY) {
        return HALResult::ERROR_NO_DATA;
    }

    uint32_t msg_count = (fifo_status & bu65169::FIFO_COUNT_MASK) >> bu65169::FIFO_COUNT_SHIFT;
    if (msg_count == 0) {
        return HALResult::ERROR_NO_DATA;
    }

    uint32_t buffer_offset = bu65169::REG_MSG_BUFFER_BASE + bu65169::RX_MSG_BUFFER_OFFSET;
    volatile uint32_t* buffer = reinterpret_cast<volatile uint32_t*>(base_address_ + buffer_offset);

    uint32_t msg_length = read_register(bu65169::REG_RX_MSG_COUNT);
    if (msg_length > avionics::ARINC629Message::MAX_MESSAGE_LENGTH) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::vector<uint8_t> data;
    data.reserve(msg_length);

    for (size_t i = 0; i < msg_length; i += 4) {
        uint32_t word = buffer[i / 4];
        for (size_t j = 0; j < 4 && (i + j) < msg_length; ++j) {
            data.push_back(static_cast<uint8_t>((word >> (j * 8)) & 0xFF));
        }
    }

    try {
        message = avionics::ARINC629Message::deserialize(data);

        if (!check_message_filter(message.header.message_id)) {
            return HALResult::ERROR_NO_DATA;
        }

        return HALResult::SUCCESS;
    } catch (...) {
        ARINC629DiagnosticData& diag = (channel == Channel::A) ? diagnostics_a_ : diagnostics_b_;
        diag.crc_errors++;
        return HALResult::ERROR_HARDWARE_FAULT;
    }
}

void DDCBU65169Driver::process_received_messages(Channel channel) {
    uint32_t base = get_channel_config_base(channel);
    uint32_t status = read_register(base + (bu65169::REG_CHA_STATUS - bu65169::REG_CHA_CONFIG));
    std::queue<avionics::ARINC629Message>& queue =
        (channel == Channel::A) ? rx_queue_a_ : rx_queue_b_;
    ARINC629DiagnosticData& diag = (channel == Channel::A) ? diagnostics_a_ : diagnostics_b_;

    while (status & bu65169::CHSTAT_MSG_PENDING) {
        if (queue.size() >= MAX_RX_QUEUE_SIZE) {
            queue.pop();
            diag.overflow_errors++;
        }

        avionics::ARINC629Message message;
        HALResult result = read_message_from_fifo(channel, message);

        if (result == HALResult::SUCCESS) {
            queue.push(message);
        }

        status = read_register(base + (bu65169::REG_CHA_STATUS - bu65169::REG_CHA_CONFIG));
    }
}

HALResult DDCBU65169Driver::apply_schedule_to_hardware() {
    for (size_t i = 0; i < schedule_entries_.size() &&
         i < bu65169::TX_SCHEDULE_ENTRIES; ++i) {
        const auto& entry = schedule_entries_[i];
        uint32_t entry_offset = bu65169::REG_TX_SCHEDULE_BASE +
                               (i * bu65169::TX_SCHEDULE_ENTRY_SIZE);

        uint32_t control = entry.enabled ? 0x0001 : 0x0000;
        control |= (static_cast<uint32_t>(entry.priority) << 8);
        write_register(entry_offset, control);
        write_register(entry_offset + 4, entry.period_us);
    }

    return HALResult::SUCCESS;
}

uint32_t DDCBU65169Driver::calculate_crc32(const uint8_t* data, size_t length) const {
    uint32_t crc = 0xFFFFFFFF;
    const uint32_t polynomial = 0x04C11DB7;

    for (size_t i = 0; i < length; ++i) {
        crc ^= (static_cast<uint32_t>(data[i]) << 24);
        for (int j = 0; j < 8; ++j) {
            if (crc & 0x80000000) {
                crc = (crc << 1) ^ polynomial;
            } else {
                crc <<= 1;
            }
        }
    }

    return crc ^ 0xFFFFFFFF;
}

bool DDCBU65169Driver::check_message_filter(uint16_t message_id) const {
    return message_filters_[message_id];
}


// ProductionARINC629HALFactory Implementation

std::unique_ptr<ARINC629HAL> ProductionARINC629HALFactory::create_production_arinc629_hal(
    const ARINC629HAL::HardwareConfig& config) {

    switch (config.controller_type) {
        case ARINC629HAL::HardwareConfig::ControllerType::HONEYWELL_HI_6130:
            return std::make_unique<HoneywellHI6130Driver>(config.base_address);

        case ARINC629HAL::HardwareConfig::ControllerType::DDC_BU_65169:
            return std::make_unique<DDCBU65169Driver>(config.base_address);

        case ARINC629HAL::HardwareConfig::ControllerType::CUSTOM:
        default:
            return nullptr;
    }
}

bool ProductionARINC629HALFactory::detect_controller(uintptr_t base_address,
    ARINC629HAL::HardwareConfig::ControllerType& detected_type) {

    volatile uint32_t* device_id_reg = reinterpret_cast<volatile uint32_t*>(
        base_address + hi6130::REG_DEVICE_ID);
    uint32_t device_id = *device_id_reg;

    if ((device_id & 0xFFFF0000) == 0x61300000) {
        detected_type = ARINC629HAL::HardwareConfig::ControllerType::HONEYWELL_HI_6130;
        return true;
    }

    volatile uint32_t* board_id_reg = reinterpret_cast<volatile uint32_t*>(
        base_address + bu65169::REG_BOARD_ID);
    uint32_t board_id = *board_id_reg;

    if ((board_id & 0xFFFF0000) == 0x65160000) {
        detected_type = ARINC629HAL::HardwareConfig::ControllerType::DDC_BU_65169;
        return true;
    }

    return false;
}

bool ProductionARINC629HALFactory::validate_hardware_configuration(
    const ARINC629HAL::HardwareConfig& config) {

    if (config.base_address == 0) {
        return false;
    }

    if (config.terminal_address == 0 || config.terminal_address > 120) {
        return false;
    }

    if (config.controller_type == ARINC629HAL::HardwareConfig::ControllerType::CUSTOM) {
        return false;
    }

    return true;
}

bool ProductionARINC629HALFactory::verify_hardware_integrity(const ARINC629HAL& hal) {
    auto status = hal.get_bus_status();
    return status.bus_active || status.sync_valid;
}

void ProductionARINC629HALFactory::log_hardware_configuration(
    const ARINC629HAL::HardwareConfig& config) {

    std::ofstream log_file("arinc629_hardware_config.log", std::ios::app);
    if (log_file.is_open()) {
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);

        log_file << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
        log_file << " ARINC 629 Hardware Configuration:\n";
        log_file << "  Controller Type: ";

        switch (config.controller_type) {
            case ARINC629HAL::HardwareConfig::ControllerType::HONEYWELL_HI_6130:
                log_file << "Honeywell HI-6130";
                break;
            case ARINC629HAL::HardwareConfig::ControllerType::DDC_BU_65169:
                log_file << "DDC BU-65169";
                break;
            default:
                log_file << "Custom";
                break;
        }

        log_file << "\n  Base Address: 0x" << std::hex << config.base_address << std::dec;
        log_file << "\n  Terminal Address: " << config.terminal_address;
        log_file << "\n  Bus Mode: ";

        switch (config.bus_mode) {
            case ARINC629HAL::HardwareConfig::BusMode::BASIC_PROTOCOL:
                log_file << "Basic Protocol";
                break;
            case ARINC629HAL::HardwareConfig::BusMode::COMBINED_PROTOCOL:
                log_file << "Combined Protocol";
                break;
            case ARINC629HAL::HardwareConfig::BusMode::PERIODIC_PROTOCOL:
                log_file << "Periodic Protocol";
                break;
        }

        log_file << "\n  Transmit Interval: " << config.transmit_interval_us << " us";
        log_file << "\n  Sync Interval: " << config.sync_interval_us << " us";
        log_file << "\n  Bus Monitor: " << (config.enable_bus_monitor ? "Enabled" : "Disabled");
        log_file << "\n  IRQ Number: " << config.irq_number;
        log_file << "\n\n";

        log_file.close();
    }
}

HALResult ProductionARINC629HALFactory::initialize_for_powerpc(ARINC629HAL& hal,
    const ARINC629HAL::HardwareConfig& config) {

    return hal.initialize(config);
}

HALResult ProductionARINC629HALFactory::initialize_for_cortex_m7(ARINC629HAL& hal,
    const ARINC629HAL::HardwareConfig& config) {

    return hal.initialize(config);
}

} // namespace hal
} // namespace autopilot
