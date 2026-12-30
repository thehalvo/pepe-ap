#pragma once

// ARINC 429 Production Hardware Drivers
// Supports: HOLT HI-3593, HOLT HI-3598, DDC BU-65170
// DO-178C DAL B Compliant Implementation for Flight Control Systems
// Requirement References: IR-FCC-01, IR-SIF-01, IR-SIF-02, IR-AFDM-04

#include "hal_types.h"
#include "hal_base.h"
#include "arinc_hal_interface.h"
#include <cstdint>
#include <atomic>
#include <chrono>
#include <array>
#include <mutex>
#include <functional>
#include <optional>

namespace autopilot {
namespace hal {

// Forward declarations
class DMAController;
class InterruptController;

// HOLT HI-3593 Register Definitions
// Dual receiver, single transmitter ARINC 429 transceiver
namespace hi3593 {
    // Control Register Offsets
    constexpr uint32_t REG_CONTROL           = 0x00;
    constexpr uint32_t REG_STATUS            = 0x04;
    constexpr uint32_t REG_TX_DATA           = 0x08;
    constexpr uint32_t REG_RX1_DATA          = 0x0C;
    constexpr uint32_t REG_RX2_DATA          = 0x10;
    constexpr uint32_t REG_TX_FIFO_STATUS    = 0x14;
    constexpr uint32_t REG_RX1_FIFO_STATUS   = 0x18;
    constexpr uint32_t REG_RX2_FIFO_STATUS   = 0x1C;
    constexpr uint32_t REG_LABEL_FILTER_1    = 0x20;
    constexpr uint32_t REG_LABEL_FILTER_2    = 0x40;
    constexpr uint32_t REG_INTERRUPT_ENABLE  = 0x60;
    constexpr uint32_t REG_INTERRUPT_STATUS  = 0x64;
    constexpr uint32_t REG_CLOCK_DIVIDER     = 0x68;
    constexpr uint32_t REG_SELF_TEST         = 0x6C;

    // Control Register Bit Definitions
    constexpr uint32_t CTRL_TX_ENABLE        = (1 << 0);
    constexpr uint32_t CTRL_RX1_ENABLE       = (1 << 1);
    constexpr uint32_t CTRL_RX2_ENABLE       = (1 << 2);
    constexpr uint32_t CTRL_PARITY_ENABLE    = (1 << 3);
    constexpr uint32_t CTRL_LOOPBACK         = (1 << 4);
    constexpr uint32_t CTRL_HIGH_SPEED       = (1 << 5);
    constexpr uint32_t CTRL_FILTER_ENABLE    = (1 << 6);
    constexpr uint32_t CTRL_RESET            = (1 << 7);

    // Status Register Bit Definitions
    constexpr uint32_t STATUS_TX_READY       = (1 << 0);
    constexpr uint32_t STATUS_TX_FIFO_FULL   = (1 << 1);
    constexpr uint32_t STATUS_RX1_READY      = (1 << 2);
    constexpr uint32_t STATUS_RX1_FIFO_EMPTY = (1 << 3);
    constexpr uint32_t STATUS_RX2_READY      = (1 << 4);
    constexpr uint32_t STATUS_RX2_FIFO_EMPTY = (1 << 5);
    constexpr uint32_t STATUS_PARITY_ERROR   = (1 << 6);
    constexpr uint32_t STATUS_FRAMING_ERROR  = (1 << 7);
    constexpr uint32_t STATUS_OVERFLOW       = (1 << 8);
    constexpr uint32_t STATUS_SELF_TEST_PASS = (1 << 9);

    // Interrupt Enable/Status Bit Definitions
    constexpr uint32_t INT_TX_COMPLETE       = (1 << 0);
    constexpr uint32_t INT_TX_FIFO_HALF      = (1 << 1);
    constexpr uint32_t INT_RX1_DATA_READY    = (1 << 2);
    constexpr uint32_t INT_RX1_FIFO_HALF     = (1 << 3);
    constexpr uint32_t INT_RX2_DATA_READY    = (1 << 4);
    constexpr uint32_t INT_RX2_FIFO_HALF     = (1 << 5);
    constexpr uint32_t INT_ERROR             = (1 << 6);

    // FIFO Sizes
    constexpr uint32_t TX_FIFO_DEPTH         = 32;
    constexpr uint32_t RX_FIFO_DEPTH         = 32;

    // Timing Constants (nanoseconds)
    constexpr uint32_t RESET_DELAY_NS        = 1000;
    constexpr uint32_t WORD_TRANSMIT_TIME_NS = 360000; // 36 bits at 100 kbps
}

// HOLT HI-3598 Register Definitions
// 8 channel receiver ARINC 429 transceiver
namespace hi3598 {
    // Control Register Offsets
    constexpr uint32_t REG_CONTROL           = 0x00;
    constexpr uint32_t REG_STATUS            = 0x04;
    constexpr uint32_t REG_RX_DATA_BASE      = 0x10;  // 0x10-0x2F for 8 channels
    constexpr uint32_t REG_FIFO_STATUS_BASE  = 0x30;  // 0x30-0x4F for 8 channels
    constexpr uint32_t REG_LABEL_FILTER_BASE = 0x50;  // 0x50-0x150 for 8 x 32 byte filters
    constexpr uint32_t REG_INTERRUPT_ENABLE  = 0x160;
    constexpr uint32_t REG_INTERRUPT_STATUS  = 0x164;
    constexpr uint32_t REG_CLOCK_CONFIG      = 0x168;
    constexpr uint32_t REG_SELF_TEST         = 0x16C;
    constexpr uint32_t REG_CHANNEL_SELECT    = 0x170;
    constexpr uint32_t REG_TIMESTAMP_BASE    = 0x180;

    // Control Register Bit Definitions
    constexpr uint32_t CTRL_ENABLE_ALL       = 0xFF;
    constexpr uint32_t CTRL_PARITY_ENABLE    = (1 << 8);
    constexpr uint32_t CTRL_TIMESTAMP_ENABLE = (1 << 9);
    constexpr uint32_t CTRL_FILTER_ENABLE    = (1 << 10);
    constexpr uint32_t CTRL_RESET            = (1 << 15);

    // Status Register Bit Definitions (per channel mask available)
    constexpr uint32_t STATUS_DATA_READY_MASK = 0xFF;
    constexpr uint32_t STATUS_FIFO_EMPTY_MASK = 0xFF00;
    constexpr uint32_t STATUS_ERROR_MASK      = 0xFF0000;

    // Channel configuration
    constexpr uint32_t NUM_CHANNELS          = 8;
    constexpr uint32_t CHANNEL_OFFSET        = 4;
    constexpr uint32_t RX_FIFO_DEPTH         = 64;
    constexpr uint32_t FILTER_SIZE_BYTES     = 32;
}

// DDC BU-65170 Register Definitions
// High performance ARINC 429/575 interface with DMA support
namespace bu65170 {
    // Register Block Offsets
    constexpr uint32_t REG_GLOBAL_CONTROL    = 0x000;
    constexpr uint32_t REG_GLOBAL_STATUS     = 0x004;
    constexpr uint32_t REG_FIRMWARE_REV      = 0x008;
    constexpr uint32_t REG_BOARD_ID          = 0x00C;

    // Transmitter Registers (4 channels)
    constexpr uint32_t REG_TX_BASE           = 0x100;
    constexpr uint32_t REG_TX_CONTROL        = 0x00;
    constexpr uint32_t REG_TX_STATUS         = 0x04;
    constexpr uint32_t REG_TX_DATA           = 0x08;
    constexpr uint32_t REG_TX_FIFO_COUNT     = 0x0C;
    constexpr uint32_t REG_TX_DMA_ADDR       = 0x10;
    constexpr uint32_t REG_TX_DMA_COUNT      = 0x14;
    constexpr uint32_t REG_TX_BIT_TIMING     = 0x18;
    constexpr uint32_t TX_CHANNEL_SIZE       = 0x20;
    constexpr uint32_t NUM_TX_CHANNELS       = 4;

    // Receiver Registers (8 channels)
    constexpr uint32_t REG_RX_BASE           = 0x200;
    constexpr uint32_t REG_RX_CONTROL        = 0x00;
    constexpr uint32_t REG_RX_STATUS         = 0x04;
    constexpr uint32_t REG_RX_DATA           = 0x08;
    constexpr uint32_t REG_RX_FIFO_COUNT     = 0x0C;
    constexpr uint32_t REG_RX_DMA_ADDR       = 0x10;
    constexpr uint32_t REG_RX_DMA_COUNT      = 0x14;
    constexpr uint32_t REG_RX_TIMESTAMP      = 0x18;
    constexpr uint32_t REG_RX_LABEL_FILTER   = 0x1C;
    constexpr uint32_t RX_CHANNEL_SIZE       = 0x40;
    constexpr uint32_t NUM_RX_CHANNELS       = 8;

    // Interrupt Registers
    constexpr uint32_t REG_INT_ENABLE        = 0x400;
    constexpr uint32_t REG_INT_STATUS        = 0x404;
    constexpr uint32_t REG_INT_PENDING       = 0x408;
    constexpr uint32_t REG_INT_EDGE_LEVEL    = 0x40C;

    // DMA Control Registers
    constexpr uint32_t REG_DMA_CONTROL       = 0x500;
    constexpr uint32_t REG_DMA_STATUS        = 0x504;
    constexpr uint32_t REG_DMA_ERROR         = 0x508;

    // Built-in Test Registers
    constexpr uint32_t REG_BIT_CONTROL       = 0x600;
    constexpr uint32_t REG_BIT_STATUS        = 0x604;
    constexpr uint32_t REG_BIT_ERROR_COUNT   = 0x608;
    constexpr uint32_t REG_BIT_LOOPBACK      = 0x60C;

    // Global Control Bit Definitions
    constexpr uint32_t GCTRL_MASTER_RESET    = (1 << 0);
    constexpr uint32_t GCTRL_TX_ENABLE       = (1 << 1);
    constexpr uint32_t GCTRL_RX_ENABLE       = (1 << 2);
    constexpr uint32_t GCTRL_INT_ENABLE      = (1 << 3);
    constexpr uint32_t GCTRL_DMA_ENABLE      = (1 << 4);
    constexpr uint32_t GCTRL_PARITY_ODD      = (1 << 5);
    constexpr uint32_t GCTRL_HIGH_SPEED      = (1 << 6);
    constexpr uint32_t GCTRL_ARINC_575_MODE  = (1 << 7);

    // TX Control Bit Definitions
    constexpr uint32_t TXCTRL_ENABLE         = (1 << 0);
    constexpr uint32_t TXCTRL_DMA_MODE       = (1 << 1);
    constexpr uint32_t TXCTRL_FIFO_CLEAR     = (1 << 2);
    constexpr uint32_t TXCTRL_AUTO_PARITY    = (1 << 3);

    // RX Control Bit Definitions
    constexpr uint32_t RXCTRL_ENABLE         = (1 << 0);
    constexpr uint32_t RXCTRL_DMA_MODE       = (1 << 1);
    constexpr uint32_t RXCTRL_FIFO_CLEAR     = (1 << 2);
    constexpr uint32_t RXCTRL_TIMESTAMP      = (1 << 3);
    constexpr uint32_t RXCTRL_LABEL_FILTER   = (1 << 4);

    // TX/RX Status Bit Definitions
    constexpr uint32_t STATUS_READY          = (1 << 0);
    constexpr uint32_t STATUS_FIFO_EMPTY     = (1 << 1);
    constexpr uint32_t STATUS_FIFO_FULL      = (1 << 2);
    constexpr uint32_t STATUS_FIFO_HALF      = (1 << 3);
    constexpr uint32_t STATUS_ERROR          = (1 << 4);
    constexpr uint32_t STATUS_PARITY_ERROR   = (1 << 5);
    constexpr uint32_t STATUS_OVERFLOW       = (1 << 6);
    constexpr uint32_t STATUS_DMA_COMPLETE   = (1 << 7);

    // FIFO Sizes
    constexpr uint32_t TX_FIFO_DEPTH         = 256;
    constexpr uint32_t RX_FIFO_DEPTH         = 256;
}

// Diagnostic and monitoring data structure for DO-178C compliance reporting
struct ARINC429DiagnosticData {
    uint64_t total_words_transmitted;
    uint64_t total_words_received;
    uint64_t parity_errors;
    uint64_t framing_errors;
    uint64_t overflow_errors;
    uint64_t fifo_underrun_errors;
    uint64_t dma_errors;
    uint64_t bit_failures;
    float signal_quality_percent;
    float bus_utilization_percent;
    std::chrono::steady_clock::time_point last_transmission;
    std::chrono::steady_clock::time_point last_reception;
    std::chrono::steady_clock::time_point last_bit_test;
    bool bit_test_passed;

    void reset() {
        total_words_transmitted = 0;
        total_words_received = 0;
        parity_errors = 0;
        framing_errors = 0;
        overflow_errors = 0;
        fifo_underrun_errors = 0;
        dma_errors = 0;
        bit_failures = 0;
        signal_quality_percent = 100.0f;
        bus_utilization_percent = 0.0f;
        bit_test_passed = false;
    }
};

// Interrupt callback type for asynchronous operation
using ARINC429InterruptCallback = std::function<void(uint32_t channel, uint32_t status)>;

// HOLT HI-3593 Hardware Driver
// Dual receiver/single transmitter configuration
// Suitable for FCC sensor input channels (IR-FCC-01, IR-SIF-01)
class HoltHI3593Driver : public ARINC429HAL {
public:
    explicit HoltHI3593Driver(uintptr_t base_address);
    ~HoltHI3593Driver() override;

    HoltHI3593Driver(const HoltHI3593Driver&) = delete;
    HoltHI3593Driver& operator=(const HoltHI3593Driver&) = delete;

    // ARINC429HAL interface implementation
    HALResult initialize(const HardwareConfig& config) override;
    HALResult shutdown() override;
    HALResult reset() override;

    HALResult configure_transceiver(const HardwareConfig& config) override;
    TransceiverStatus get_transceiver_status() const override;

    HALResult enable_transmitter() override;
    HALResult disable_transmitter() override;
    HALResult enable_receiver() override;
    HALResult disable_receiver() override;

    HALResult write_word(uint32_t word) override;
    HALResult read_word(uint32_t& word) override;
    HALResult read_timestamped_word(
        uint32_t& word,
        std::chrono::steady_clock::time_point& timestamp,
        RxTimestampQuality& quality) override;
    bool is_data_available() const override;

    HALResult set_label_filter(uint8_t label, bool enable) override;
    HALResult clear_all_filters() override;

    HALResult enable_loopback_mode() override;
    HALResult disable_loopback_mode() override;
    HALResult perform_bit_test() override;

    HALResult get_rx_timestamp(std::chrono::microseconds& timestamp) const override;
    HALResult get_signal_quality(float& quality_percent) const override;

    // Extended functionality for production use
    HALResult read_word_from_channel(uint32_t channel, uint32_t& word);
    HALResult read_timestamped_word_from_channel(
        uint32_t channel,
        uint32_t& word,
        std::chrono::steady_clock::time_point& timestamp,
        RxTimestampQuality& quality);
    HALResult set_data_rate(bool high_speed);
    HALResult enable_interrupts(uint32_t mask, ARINC429InterruptCallback callback);
    HALResult disable_interrupts();
    ARINC429DiagnosticData get_diagnostics() const;
    HALResult clear_error_counters();

private:
    uintptr_t base_address_;
    HardwareConfig config_;
    mutable std::mutex mutex_;
    std::atomic<bool> initialized_{false};
    std::atomic<bool> tx_enabled_{false};
    std::atomic<bool> rx_enabled_{false};
    std::atomic<bool> loopback_enabled_{false};

    // Register access helpers
    Register32 control_reg_;
    Register32 status_reg_;
    Register32 tx_data_reg_;
    Register32 rx1_data_reg_;
    Register32 rx2_data_reg_;
    Register32 interrupt_enable_reg_;
    Register32 interrupt_status_reg_;

    // Label filters (256 bits each for receivers 1 and 2)
    std::array<uint32_t, 8> label_filter_1_;
    std::array<uint32_t, 8> label_filter_2_;

    // Diagnostics tracking
    mutable ARINC429DiagnosticData diagnostics_;
    std::chrono::steady_clock::time_point last_rx_timestamp_;
    std::array<std::optional<std::chrono::steady_clock::time_point>, 2> rx_empty_bounds_{};

    // Interrupt handling
    ARINC429InterruptCallback interrupt_callback_;

    // Internal methods
    void write_register(uint32_t offset, uint32_t value);
    uint32_t read_register(uint32_t offset) const;
    HALResult wait_for_tx_ready(std::chrono::microseconds timeout);
    HALResult wait_for_rx_data(std::chrono::microseconds timeout);
    void update_diagnostics_on_error(uint32_t status);
    void apply_label_filters();
    HALResult configure_clock_divider();
    HALResult read_timestamped_word_from_channel_locked(
        uint32_t channel,
        uint32_t status,
        std::chrono::steady_clock::time_point empty_observation_time,
        uint32_t& word,
        std::chrono::steady_clock::time_point& timestamp,
        RxTimestampQuality& quality);
};

// HOLT HI-3598 Hardware Driver
// 8 channel receiver only configuration
// Suitable for high density sensor input applications (FR-SIF-04)
class HoltHI3598Driver : public ARINC429HAL {
public:
    explicit HoltHI3598Driver(uintptr_t base_address);
    ~HoltHI3598Driver() override;

    HoltHI3598Driver(const HoltHI3598Driver&) = delete;
    HoltHI3598Driver& operator=(const HoltHI3598Driver&) = delete;

    // ARINC429HAL interface implementation
    HALResult initialize(const HardwareConfig& config) override;
    HALResult shutdown() override;
    HALResult reset() override;

    HALResult configure_transceiver(const HardwareConfig& config) override;
    TransceiverStatus get_transceiver_status() const override;

    HALResult enable_transmitter() override;
    HALResult disable_transmitter() override;
    HALResult enable_receiver() override;
    HALResult disable_receiver() override;

    HALResult write_word(uint32_t word) override;
    HALResult read_word(uint32_t& word) override;
    HALResult read_timestamped_word(
        uint32_t& word,
        std::chrono::steady_clock::time_point& timestamp,
        RxTimestampQuality& quality) override;
    bool is_data_available() const override;

    HALResult set_label_filter(uint8_t label, bool enable) override;
    HALResult clear_all_filters() override;

    HALResult enable_loopback_mode() override;
    HALResult disable_loopback_mode() override;
    HALResult perform_bit_test() override;

    HALResult get_rx_timestamp(std::chrono::microseconds& timestamp) const override;
    HALResult get_signal_quality(float& quality_percent) const override;

    // Extended functionality for multi-channel reception
    HALResult read_word_from_channel(uint32_t channel, uint32_t& word);
    HALResult read_timestamped_word_from_channel(
        uint32_t channel,
        uint32_t& word,
        std::chrono::steady_clock::time_point& timestamp,
        RxTimestampQuality& quality);
    HALResult enable_channel(uint32_t channel);
    HALResult disable_channel(uint32_t channel);
    HALResult get_channel_status(uint32_t channel, TransceiverStatus& status) const;
    HALResult set_channel_label_filter(uint32_t channel, uint8_t label, bool enable);
    HALResult get_channel_timestamp(uint32_t channel, std::chrono::microseconds& timestamp) const;
    ARINC429DiagnosticData get_diagnostics() const;

private:
    uintptr_t base_address_;
    HardwareConfig config_;
    mutable std::mutex mutex_;
    std::atomic<bool> initialized_{false};
    std::array<std::atomic<bool>, hi3598::NUM_CHANNELS> channel_enabled_;
    uint32_t active_channel_{0};

    // Per-channel label filters
    std::array<std::array<uint32_t, 8>, hi3598::NUM_CHANNELS> channel_filters_;

    // Per-channel timestamps
    std::array<std::chrono::steady_clock::time_point, hi3598::NUM_CHANNELS> channel_timestamps_;
    std::array<std::optional<std::chrono::steady_clock::time_point>, hi3598::NUM_CHANNELS>
        channel_empty_bounds_{};

    // Diagnostics tracking
    mutable ARINC429DiagnosticData diagnostics_;

    // Internal methods
    void write_register(uint32_t offset, uint32_t value);
    uint32_t read_register(uint32_t offset) const;
    uint32_t get_channel_data_register(uint32_t channel) const;
    uint32_t get_channel_fifo_status_register(uint32_t channel) const;
    void apply_channel_label_filters(uint32_t channel);
};

// DDC BU-65170 Hardware Driver
// High performance interface with DMA support
// Suitable for high throughput applications (PR-SIF-01, PR-FCC-01)
class DDCBU65170Driver : public ARINC429HAL {
public:
    explicit DDCBU65170Driver(uintptr_t base_address);
    ~DDCBU65170Driver() override;

    DDCBU65170Driver(const DDCBU65170Driver&) = delete;
    DDCBU65170Driver& operator=(const DDCBU65170Driver&) = delete;

    // ARINC429HAL interface implementation
    HALResult initialize(const HardwareConfig& config) override;
    HALResult shutdown() override;
    HALResult reset() override;

    HALResult configure_transceiver(const HardwareConfig& config) override;
    TransceiverStatus get_transceiver_status() const override;

    HALResult enable_transmitter() override;
    HALResult disable_transmitter() override;
    HALResult enable_receiver() override;
    HALResult disable_receiver() override;

    HALResult write_word(uint32_t word) override;
    HALResult read_word(uint32_t& word) override;
    HALResult read_timestamped_word(
        uint32_t& word,
        std::chrono::steady_clock::time_point& timestamp,
        RxTimestampQuality& quality) override;
    bool is_data_available() const override;

    HALResult set_label_filter(uint8_t label, bool enable) override;
    HALResult clear_all_filters() override;

    HALResult enable_loopback_mode() override;
    HALResult disable_loopback_mode() override;
    HALResult perform_bit_test() override;

    HALResult get_rx_timestamp(std::chrono::microseconds& timestamp) const override;
    HALResult get_signal_quality(float& quality_percent) const override;

    // Extended DMA and multi-channel functionality
    HALResult configure_tx_dma(uint32_t channel, uintptr_t buffer_addr, uint32_t word_count);
    HALResult configure_rx_dma(uint32_t channel, uintptr_t buffer_addr, uint32_t word_count);
    HALResult start_dma_transfer(uint32_t channel, bool is_transmit);
    HALResult stop_dma_transfer(uint32_t channel, bool is_transmit);
    HALResult get_dma_status(uint32_t channel, bool is_transmit, uint32_t& words_transferred);

    HALResult write_word_to_channel(uint32_t channel, uint32_t word);
    HALResult read_word_from_channel(uint32_t channel, uint32_t& word);
    HALResult read_timestamped_word_from_channel(
        uint32_t channel,
        uint32_t& word,
        std::chrono::steady_clock::time_point& timestamp,
        RxTimestampQuality& quality);
    HALResult enable_tx_channel(uint32_t channel);
    HALResult disable_tx_channel(uint32_t channel);
    HALResult enable_rx_channel(uint32_t channel);
    HALResult disable_rx_channel(uint32_t channel);

    HALResult set_arinc575_mode(bool enable);
    HALResult get_firmware_revision(uint32_t& revision) const;
    HALResult get_board_id(uint32_t& board_id) const;

    ARINC429DiagnosticData get_diagnostics() const;
    HALResult perform_exhaustive_bit_test();

private:
    uintptr_t base_address_;
    HardwareConfig config_;
    mutable std::mutex mutex_;
    std::atomic<bool> initialized_{false};
    std::array<std::atomic<bool>, bu65170::NUM_TX_CHANNELS> tx_channel_enabled_;
    std::array<std::atomic<bool>, bu65170::NUM_RX_CHANNELS> rx_channel_enabled_;
    bool dma_enabled_{false};
    bool arinc575_mode_{false};

    // Active channel for single word operations
    uint32_t active_tx_channel_{0};
    uint32_t active_rx_channel_{0};

    // Label filters per RX channel
    std::array<std::array<uint32_t, 8>, bu65170::NUM_RX_CHANNELS> rx_label_filters_;

    // Per-channel timestamps
    std::array<std::chrono::steady_clock::time_point, bu65170::NUM_RX_CHANNELS> rx_timestamps_;
    std::array<std::optional<std::chrono::steady_clock::time_point>, bu65170::NUM_RX_CHANNELS>
        rx_empty_bounds_{};

    // Diagnostics tracking
    mutable ARINC429DiagnosticData diagnostics_;

    // Internal methods
    void write_register(uint32_t offset, uint32_t value);
    uint32_t read_register(uint32_t offset) const;
    uint32_t get_tx_channel_base(uint32_t channel) const;
    uint32_t get_rx_channel_base(uint32_t channel) const;
    HALResult wait_for_tx_ready(uint32_t channel, std::chrono::microseconds timeout);
    HALResult wait_for_rx_data(uint32_t channel, std::chrono::microseconds timeout);
    void configure_bit_timing(bool high_speed);
    HALResult perform_channel_loopback_test(uint32_t tx_channel, uint32_t rx_channel);
    HALResult enable_rx_channel_locked(uint32_t channel);
};

// Production HAL Factory extension for hardware driver selection
class ProductionARINCHALFactory {
public:
    // Create appropriate hardware driver based on configuration
    static std::unique_ptr<ARINC429HAL> create_production_arinc429_hal(
        const ARINC429HAL::HardwareConfig& config);

    // Hardware detection and validation
    static bool detect_transceiver(uintptr_t base_address,
                                   ARINC429HAL::HardwareConfig::TransceiverType& detected_type);
    static bool validate_hardware_configuration(const ARINC429HAL::HardwareConfig& config);

    // DO-178C compliance helpers
    static bool verify_hardware_integrity(const ARINC429HAL& hal);
    static void log_hardware_configuration(const ARINC429HAL::HardwareConfig& config);
};

} // namespace hal
} // namespace autopilot
