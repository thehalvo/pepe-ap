#pragma once

// AFDX Production Hardware Drivers
// Supports: Alta Data Technologies ANET Series, Techsat GmbH AFDX Adapters,
//           Condor Engineering CEI-x20 Series
// DO-178C DAL A/B Compliant Implementation for Flight Control Systems
// Requirement References: IR-FCC-02, CR-HW-01, SR-FCC-01

#include "hal_types.h"
#include "hal_base.h"
#include "afdx_hal_interface.h"
#include <queue>
#include <cstdint>
#include <atomic>
#include <chrono>
#include <array>
#include <mutex>
#include <functional>
#include <thread>
#include <condition_variable>

namespace autopilot {
namespace hal {

// Forward declarations
class DMAController;
class InterruptController;

// Alta Data Technologies ANET1553/ANET429 Series Register Definitions
// High performance AFDX End System with hardware redundancy management
namespace alta_anet {
    // Memory mapped register offsets
    constexpr uint32_t REG_GLOBAL_CONTROL       = 0x0000;
    constexpr uint32_t REG_GLOBAL_STATUS        = 0x0004;
    constexpr uint32_t REG_FIRMWARE_VERSION     = 0x0008;
    constexpr uint32_t REG_HARDWARE_ID          = 0x000C;
    constexpr uint32_t REG_INTERRUPT_ENABLE     = 0x0010;
    constexpr uint32_t REG_INTERRUPT_STATUS     = 0x0014;
    constexpr uint32_t REG_INTERRUPT_CLEAR      = 0x0018;
    constexpr uint32_t REG_DMA_CONTROL          = 0x0020;
    constexpr uint32_t REG_DMA_STATUS           = 0x0024;

    // End System Configuration Registers
    constexpr uint32_t REG_ES_CONFIG_BASE       = 0x0100;
    constexpr uint32_t REG_ES_MAC_ADDR_A_LOW    = 0x0100;
    constexpr uint32_t REG_ES_MAC_ADDR_A_HIGH   = 0x0104;
    constexpr uint32_t REG_ES_MAC_ADDR_B_LOW    = 0x0108;
    constexpr uint32_t REG_ES_MAC_ADDR_B_HIGH   = 0x010C;
    constexpr uint32_t REG_ES_IP_ADDRESS        = 0x0110;
    constexpr uint32_t REG_ES_SUBNET_MASK       = 0x0114;
    constexpr uint32_t REG_ES_MAX_SKEW          = 0x0118;
    constexpr uint32_t REG_ES_REDUNDANCY_CTRL   = 0x011C;

    // Virtual Link Table Base (supports up to 4096 VLs)
    constexpr uint32_t REG_VL_TABLE_BASE        = 0x1000;
    constexpr uint32_t VL_ENTRY_SIZE            = 32;
    constexpr uint32_t VL_REG_CONFIG            = 0x00;
    constexpr uint32_t VL_REG_BAG               = 0x04;
    constexpr uint32_t VL_REG_MAX_FRAME         = 0x08;
    constexpr uint32_t VL_REG_MULTICAST_IP      = 0x0C;
    constexpr uint32_t VL_REG_SEQUENCE_TX       = 0x10;
    constexpr uint32_t VL_REG_SEQUENCE_RX_A     = 0x14;
    constexpr uint32_t VL_REG_SEQUENCE_RX_B     = 0x18;
    constexpr uint32_t VL_REG_STATISTICS        = 0x1C;

    // Port Configuration Table Base (supports up to 1024 ports)
    constexpr uint32_t REG_PORT_TABLE_BASE      = 0x20000;
    constexpr uint32_t PORT_ENTRY_SIZE          = 64;
    constexpr uint32_t PORT_REG_CONFIG          = 0x00;
    constexpr uint32_t PORT_REG_VL_ASSOCIATION  = 0x04;
    constexpr uint32_t PORT_REG_MAX_MSG_SIZE    = 0x08;
    constexpr uint32_t PORT_REG_REFRESH_PERIOD  = 0x0C;
    constexpr uint32_t PORT_REG_QUEUE_DEPTH     = 0x10;
    constexpr uint32_t PORT_REG_DATA_BUFFER     = 0x20;

    // Network Interface Registers (dual network A/B)
    constexpr uint32_t REG_NET_A_BASE           = 0x40000;
    constexpr uint32_t REG_NET_B_BASE           = 0x50000;
    constexpr uint32_t NET_REG_CONTROL          = 0x00;
    constexpr uint32_t NET_REG_STATUS           = 0x04;
    constexpr uint32_t NET_REG_TX_FIFO          = 0x08;
    constexpr uint32_t NET_REG_RX_FIFO          = 0x0C;
    constexpr uint32_t NET_REG_TX_DMA_ADDR      = 0x10;
    constexpr uint32_t NET_REG_TX_DMA_COUNT     = 0x14;
    constexpr uint32_t NET_REG_RX_DMA_ADDR      = 0x18;
    constexpr uint32_t NET_REG_RX_DMA_COUNT     = 0x1C;
    constexpr uint32_t NET_REG_STATISTICS       = 0x20;

    // BIT (Built In Test) Registers
    constexpr uint32_t REG_BIT_CONTROL          = 0x60000;
    constexpr uint32_t REG_BIT_STATUS           = 0x60004;
    constexpr uint32_t REG_BIT_ERROR_COUNT      = 0x60008;
    constexpr uint32_t REG_BIT_LOOPBACK         = 0x6000C;
    constexpr uint32_t REG_BIT_PATTERN          = 0x60010;

    // Global Control Register Bits
    constexpr uint32_t GCTRL_MASTER_RESET       = (1 << 0);
    constexpr uint32_t GCTRL_ES_ENABLE          = (1 << 1);
    constexpr uint32_t GCTRL_NET_A_ENABLE       = (1 << 2);
    constexpr uint32_t GCTRL_NET_B_ENABLE       = (1 << 3);
    constexpr uint32_t GCTRL_INT_ENABLE         = (1 << 4);
    constexpr uint32_t GCTRL_DMA_ENABLE         = (1 << 5);
    constexpr uint32_t GCTRL_REDUNDANCY_ENABLE  = (1 << 6);
    constexpr uint32_t GCTRL_INTEGRITY_ENABLE   = (1 << 7);
    constexpr uint32_t GCTRL_LOOPBACK_MODE      = (1 << 8);

    // Global Status Register Bits
    constexpr uint32_t GSTAT_ES_READY           = (1 << 0);
    constexpr uint32_t GSTAT_NET_A_LINK         = (1 << 1);
    constexpr uint32_t GSTAT_NET_B_LINK         = (1 << 2);
    constexpr uint32_t GSTAT_NET_A_ACTIVE       = (1 << 3);
    constexpr uint32_t GSTAT_NET_B_ACTIVE       = (1 << 4);
    constexpr uint32_t GSTAT_DMA_ACTIVE         = (1 << 5);
    constexpr uint32_t GSTAT_INT_PENDING        = (1 << 6);
    constexpr uint32_t GSTAT_BIT_PASS           = (1 << 7);
    constexpr uint32_t GSTAT_BIT_FAIL           = (1 << 8);
    constexpr uint32_t GSTAT_OVERTEMP           = (1 << 9);

    // Interrupt Enable/Status Register Bits
    constexpr uint32_t INT_TX_COMPLETE          = (1 << 0);
    constexpr uint32_t INT_RX_READY             = (1 << 1);
    constexpr uint32_t INT_BAG_VIOLATION        = (1 << 2);
    constexpr uint32_t INT_SEQUENCE_ERROR       = (1 << 3);
    constexpr uint32_t INT_REDUNDANCY_ERROR     = (1 << 4);
    constexpr uint32_t INT_INTEGRITY_ERROR      = (1 << 5);
    constexpr uint32_t INT_FIFO_OVERFLOW        = (1 << 6);
    constexpr uint32_t INT_DMA_COMPLETE         = (1 << 7);
    constexpr uint32_t INT_DMA_ERROR            = (1 << 8);
    constexpr uint32_t INT_BIT_COMPLETE         = (1 << 9);
    constexpr uint32_t INT_LINK_CHANGE          = (1 << 10);

    // VL Configuration Register Bits
    constexpr uint32_t VL_CFG_ENABLE            = (1 << 0);
    constexpr uint32_t VL_CFG_TX_ENABLE         = (1 << 1);
    constexpr uint32_t VL_CFG_RX_ENABLE         = (1 << 2);
    constexpr uint32_t VL_CFG_REDUNDANCY        = (1 << 3);
    constexpr uint32_t VL_CFG_INTEGRITY         = (1 << 4);
    constexpr uint32_t VL_CFG_PRIORITY_SHIFT    = 8;
    constexpr uint32_t VL_CFG_PRIORITY_MASK     = 0x700;

    // Port Configuration Register Bits
    constexpr uint32_t PORT_CFG_ENABLE          = (1 << 0);
    constexpr uint32_t PORT_CFG_SAMPLING        = (1 << 1);
    constexpr uint32_t PORT_CFG_QUEUING         = (1 << 2);
    constexpr uint32_t PORT_CFG_TX_PORT         = (1 << 3);
    constexpr uint32_t PORT_CFG_RX_PORT         = (1 << 4);

    // Network Control Register Bits
    constexpr uint32_t NET_CTRL_ENABLE          = (1 << 0);
    constexpr uint32_t NET_CTRL_TX_ENABLE       = (1 << 1);
    constexpr uint32_t NET_CTRL_RX_ENABLE       = (1 << 2);
    constexpr uint32_t NET_CTRL_DMA_TX          = (1 << 3);
    constexpr uint32_t NET_CTRL_DMA_RX          = (1 << 4);
    constexpr uint32_t NET_CTRL_LOOPBACK        = (1 << 5);

    // Network Status Register Bits
    constexpr uint32_t NET_STAT_LINK_UP         = (1 << 0);
    constexpr uint32_t NET_STAT_TX_READY        = (1 << 1);
    constexpr uint32_t NET_STAT_RX_READY        = (1 << 2);
    constexpr uint32_t NET_STAT_TX_FIFO_EMPTY   = (1 << 3);
    constexpr uint32_t NET_STAT_TX_FIFO_FULL    = (1 << 4);
    constexpr uint32_t NET_STAT_RX_FIFO_EMPTY   = (1 << 5);
    constexpr uint32_t NET_STAT_RX_FIFO_FULL    = (1 << 6);
    constexpr uint32_t NET_STAT_ERROR           = (1 << 7);

    // FIFO Sizes
    constexpr uint32_t TX_FIFO_DEPTH            = 256;
    constexpr uint32_t RX_FIFO_DEPTH            = 256;
    constexpr uint32_t MAX_VIRTUAL_LINKS        = 4096;
    constexpr uint32_t MAX_PORTS                = 1024;

    // Timing Constants
    constexpr uint32_t RESET_DELAY_US           = 100;
    constexpr uint32_t LINK_TIMEOUT_MS          = 5000;
    constexpr uint32_t BIT_TIMEOUT_MS           = 10000;
}

// Techsat GmbH AFDX Adapter Register Definitions
// Compact form factor AFDX interface with FPGA implementation
namespace techsat {
    // Base Register Offsets
    constexpr uint32_t REG_CONTROL              = 0x0000;
    constexpr uint32_t REG_STATUS               = 0x0004;
    constexpr uint32_t REG_VERSION              = 0x0008;
    constexpr uint32_t REG_CONFIG               = 0x000C;

    // End System Registers
    constexpr uint32_t REG_ES_BASE              = 0x0100;
    constexpr uint32_t REG_ES_MAC_A             = 0x0100;
    constexpr uint32_t REG_ES_MAC_B             = 0x0108;
    constexpr uint32_t REG_ES_IP                = 0x0110;
    constexpr uint32_t REG_ES_SKEW              = 0x0114;

    // Virtual Link Registers
    constexpr uint32_t REG_VL_BASE              = 0x1000;
    constexpr uint32_t VL_STRIDE                = 16;
    constexpr uint32_t MAX_VL_COUNT             = 256;

    // Port Registers
    constexpr uint32_t REG_PORT_BASE            = 0x2000;
    constexpr uint32_t PORT_STRIDE              = 32;
    constexpr uint32_t MAX_PORT_COUNT           = 128;

    // TX/RX FIFO Registers
    constexpr uint32_t REG_TX_FIFO              = 0x4000;
    constexpr uint32_t REG_RX_FIFO_A            = 0x5000;
    constexpr uint32_t REG_RX_FIFO_B            = 0x6000;

    // Control Register Bits
    constexpr uint32_t CTRL_RESET               = (1 << 0);
    constexpr uint32_t CTRL_ENABLE              = (1 << 1);
    constexpr uint32_t CTRL_NET_A               = (1 << 2);
    constexpr uint32_t CTRL_NET_B               = (1 << 3);
    constexpr uint32_t CTRL_INT_EN              = (1 << 4);
    constexpr uint32_t CTRL_LOOPBACK            = (1 << 5);

    // Status Register Bits
    constexpr uint32_t STAT_READY               = (1 << 0);
    constexpr uint32_t STAT_LINK_A              = (1 << 1);
    constexpr uint32_t STAT_LINK_B              = (1 << 2);
    constexpr uint32_t STAT_TX_BUSY             = (1 << 3);
    constexpr uint32_t STAT_RX_AVAIL            = (1 << 4);
    constexpr uint32_t STAT_ERROR               = (1 << 5);
}

// Condor Engineering CEI-x20 Series Register Definitions
// Multi-protocol avionics interface with AFDX support
namespace condor_cei {
    // Global Registers
    constexpr uint32_t REG_GLOBAL_CTRL          = 0x0000;
    constexpr uint32_t REG_GLOBAL_STAT          = 0x0004;
    constexpr uint32_t REG_MODULE_ID            = 0x0008;
    constexpr uint32_t REG_INTERRUPT            = 0x000C;

    // AFDX Module Base
    constexpr uint32_t REG_AFDX_BASE            = 0x10000;
    constexpr uint32_t AFDX_CONTROL             = 0x00;
    constexpr uint32_t AFDX_STATUS              = 0x04;
    constexpr uint32_t AFDX_ES_CONFIG           = 0x10;
    constexpr uint32_t AFDX_VL_TABLE            = 0x100;
    constexpr uint32_t AFDX_PORT_TABLE          = 0x1000;
    constexpr uint32_t AFDX_TX_BUFFER           = 0x4000;
    constexpr uint32_t AFDX_RX_BUFFER_A         = 0x8000;
    constexpr uint32_t AFDX_RX_BUFFER_B         = 0xC000;

    // Control Register Bits
    constexpr uint32_t CTRL_MODULE_EN           = (1 << 0);
    constexpr uint32_t CTRL_AFDX_MODE           = (1 << 1);
    constexpr uint32_t CTRL_DUAL_NET            = (1 << 2);
    constexpr uint32_t CTRL_INT_EN              = (1 << 3);
    constexpr uint32_t CTRL_DMA_EN              = (1 << 4);

    // Limits
    constexpr uint32_t MAX_VIRTUAL_LINKS        = 512;
    constexpr uint32_t MAX_PORTS                = 256;
    constexpr uint32_t BUFFER_SIZE              = 0x4000;
}

// Diagnostic and monitoring data structure for DO-178C compliance reporting
struct AFDXDiagnosticData {
    uint64_t total_frames_transmitted;
    uint64_t total_frames_received;
    uint64_t frames_network_a;
    uint64_t frames_network_b;
    uint64_t sequence_errors;
    uint64_t redundancy_errors;
    uint64_t integrity_errors;
    uint64_t bag_violations;
    uint64_t fifo_overflow_errors;
    uint64_t dma_errors;
    uint64_t bit_failures;
    float link_a_quality_percent;
    float link_b_quality_percent;
    float bus_utilization_percent;
    std::chrono::steady_clock::time_point last_transmission;
    std::chrono::steady_clock::time_point last_reception;
    std::chrono::steady_clock::time_point last_bit_test;
    bool bit_test_passed;
    bool link_a_up;
    bool link_b_up;

    void reset() {
        total_frames_transmitted = 0;
        total_frames_received = 0;
        frames_network_a = 0;
        frames_network_b = 0;
        sequence_errors = 0;
        redundancy_errors = 0;
        integrity_errors = 0;
        bag_violations = 0;
        fifo_overflow_errors = 0;
        dma_errors = 0;
        bit_failures = 0;
        link_a_quality_percent = 100.0f;
        link_b_quality_percent = 100.0f;
        bus_utilization_percent = 0.0f;
        bit_test_passed = false;
        link_a_up = false;
        link_b_up = false;
    }
};

// Hardware driver configuration
struct AFDXHardwareConfig {
    uintptr_t base_address{0};
    uint32_t irq_number{0};
    uint32_t dma_channel_tx{0};
    uint32_t dma_channel_rx{0};
    bool use_dma{true};
    bool use_interrupts{true};
    uint32_t tx_buffer_size{65536};
    uint32_t rx_buffer_size{131072};
    std::string device_path{""};
};

// Interrupt callback type for asynchronous operation
using AFDXInterruptCallback = std::function<void(uint32_t status)>;
using AFDXFrameCallback = std::function<void(const AFDXFrame& frame)>;

// Alta Data Technologies ANET Series Hardware Driver
// Full featured AFDX End System with DMA and interrupt support
// Suitable for FCC actuator command transmission (IR-FCC-02)
class AltaANETDriver : public AFDXHAL {
public:
    explicit AltaANETDriver(const AFDXHardwareConfig& config);
    ~AltaANETDriver() override;

    AltaANETDriver(const AltaANETDriver&) = delete;
    AltaANETDriver& operator=(const AltaANETDriver&) = delete;

    // AFDXHAL interface implementation
    HALStatus initialize() override;
    HALStatus deinitialize() override;
    HALStatus run_self_test() override;

    HALStatus configure_end_system(const AFDXEndSystemConfig& config) override;
    AFDXEndSystemConfig get_end_system_config() const override;

    HALStatus create_virtual_link(const VirtualLinkConfig& config) override;
    HALStatus delete_virtual_link(uint16_t vl_id) override;
    std::optional<VirtualLinkConfig> get_virtual_link_config(uint16_t vl_id) const override;
    std::vector<uint16_t> get_virtual_link_ids() const override;

    HALStatus create_port(const AFDXPortConfig& config) override;
    HALStatus delete_port(uint16_t port_id) override;
    std::optional<AFDXPortConfig> get_port_config(uint16_t port_id) const override;
    std::vector<uint16_t> get_port_ids() const override;

    HALStatus send_sampling_message(uint16_t port_id, const std::vector<uint8_t>& data) override;
    HALStatus send_queuing_message(uint16_t port_id, const std::vector<uint8_t>& data) override;
    std::optional<std::vector<uint8_t>> receive_sampling_message(uint16_t port_id) override;
    std::optional<std::vector<uint8_t>> receive_queuing_message(
        uint16_t port_id, std::chrono::microseconds timeout) override;

    HALStatus send_frame(const AFDXFrame& frame) override;
    std::optional<AFDXFrame> receive_frame(uint16_t vl_id, std::chrono::microseconds timeout) override;

    HALStatus start_network() override;
    HALStatus stop_network() override;
    bool is_network_active() const override;

    HALStatus enable_network(bool network_a, bool enable) override;
    bool is_network_enabled(bool network_a) const override;
    HALStatus reset_redundancy_state(uint16_t vl_id) override;

    AFDXVLStatistics get_vl_statistics(uint16_t vl_id) const override;
    HALStatus reset_vl_statistics(uint16_t vl_id) override;
    std::unordered_map<uint16_t, AFDXVLStatistics> get_all_vl_statistics() const override;

    bool check_bag_compliance(uint16_t vl_id) const override;
    bool check_redundancy_health(uint16_t vl_id) const override;
    uint32_t get_memory_usage() const override;
    uint32_t get_cpu_usage() const override;

    HALStatus register_frame_callback(uint16_t vl_id, FrameCallback callback) override;
    HALStatus unregister_frame_callback(uint16_t vl_id) override;
    HALStatus register_error_callback(ErrorCallback callback) override;
    HALStatus unregister_error_callback() override;

    HALStatus run_loopback_test(uint16_t vl_id) override;
    HALStatus run_redundancy_test(uint16_t vl_id) override;
    HALStatus run_integrity_test() override;

    std::string export_configuration() const override;
    HALStatus import_configuration(const std::string& config) override;

    HALStatus inject_frame_loss(uint16_t vl_id, float loss_rate) override;
    HALStatus inject_sequence_error(uint16_t vl_id, bool enable) override;
    HALStatus inject_bag_violation(uint16_t vl_id, bool enable) override;
    HALStatus inject_integrity_error(uint16_t vl_id, bool enable) override;

    // Extended hardware specific functionality
    HALStatus configure_dma(uint32_t tx_channel, uint32_t rx_channel);
    HALStatus enable_interrupts(AFDXInterruptCallback callback);
    HALStatus disable_interrupts();
    HALStatus get_link_status(bool& link_a_up, bool& link_b_up) const;
    HALStatus get_firmware_version(uint32_t& version) const;
    AFDXDiagnosticData get_diagnostics() const;
    HALStatus perform_exhaustive_bit_test();
    HALStatus clear_error_counters();

private:
    AFDXHardwareConfig hw_config_;
    AFDXEndSystemConfig es_config_;
    mutable std::mutex mutex_;
    std::atomic<bool> initialized_{false};
    std::atomic<bool> network_active_{false};
    std::atomic<bool> network_a_enabled_{true};
    std::atomic<bool> network_b_enabled_{true};

    // Virtual Link and Port storage
    std::unordered_map<uint16_t, VirtualLinkConfig> virtual_links_;
    std::unordered_map<uint16_t, AFDXPortConfig> ports_;
    std::unordered_map<uint16_t, AFDXVLStatistics> vl_statistics_;
    std::unordered_map<uint16_t, uint16_t> sequence_numbers_;
    std::unordered_map<uint16_t, std::chrono::steady_clock::time_point> last_tx_time_;

    // Port data buffers
    struct PortBuffer {
        std::vector<uint8_t> sampling_data;
        std::queue<std::vector<uint8_t>> queuing_data;
        std::chrono::steady_clock::time_point last_refresh;
        std::mutex port_mutex;
    };
    std::unordered_map<uint16_t, std::unique_ptr<PortBuffer>> port_buffers_;

    // Frame receive queues per VL
    std::unordered_map<uint16_t, std::queue<AFDXFrame>> rx_frame_queues_;
    std::condition_variable rx_condition_;

    // Callbacks
    std::unordered_map<uint16_t, FrameCallback> frame_callbacks_;
    ErrorCallback error_callback_;
    AFDXInterruptCallback interrupt_callback_;

    // Diagnostics
    mutable AFDXDiagnosticData diagnostics_;

    // Interrupt handler thread
    std::thread interrupt_thread_;
    std::atomic<bool> interrupt_thread_running_{false};

    // DMA buffers (aligned for hardware DMA requirements)
    alignas(64) std::array<uint8_t, 65536> tx_dma_buffer_;
    alignas(64) std::array<uint8_t, 131072> rx_dma_buffer_a_;
    alignas(64) std::array<uint8_t, 131072> rx_dma_buffer_b_;

    // Register access methods
    void write_register(uint32_t offset, uint32_t value);
    uint32_t read_register(uint32_t offset) const;
    void write_register_64(uint32_t offset, uint64_t value);
    uint64_t read_register_64(uint32_t offset) const;

    // Internal helper methods
    HALStatus configure_virtual_link_hardware(const VirtualLinkConfig& config);
    HALStatus configure_port_hardware(const AFDXPortConfig& config);
    uint32_t get_vl_register_base(uint16_t vl_id) const;
    uint32_t get_port_register_base(uint16_t port_id) const;
    HALStatus wait_for_tx_ready(std::chrono::microseconds timeout);
    HALStatus check_bag_timing(uint16_t vl_id);
    uint32_t calculate_crc32(const std::vector<uint8_t>& data) const;
    void process_received_frame(const AFDXFrame& frame);
    void update_diagnostics_on_error(uint32_t status);
    void interrupt_handler_thread();
    HALStatus start_dma_tx(const std::vector<uint8_t>& data, uint16_t vl_id);
    HALStatus poll_dma_rx();
    HALStatus hardware_reset();
    void apply_end_system_config();
    std::string mac_to_string(const std::array<uint8_t, 6>& mac) const;
    uint32_t ip_to_uint32(const std::string& ip) const;
};

// Techsat GmbH AFDX Adapter Hardware Driver
// Compact AFDX interface suitable for retrofit applications
class TechsatAFDXDriver : public AFDXHAL {
public:
    explicit TechsatAFDXDriver(const AFDXHardwareConfig& config);
    ~TechsatAFDXDriver() override;

    TechsatAFDXDriver(const TechsatAFDXDriver&) = delete;
    TechsatAFDXDriver& operator=(const TechsatAFDXDriver&) = delete;

    // AFDXHAL interface implementation
    HALStatus initialize() override;
    HALStatus deinitialize() override;
    HALStatus run_self_test() override;

    HALStatus configure_end_system(const AFDXEndSystemConfig& config) override;
    AFDXEndSystemConfig get_end_system_config() const override;

    HALStatus create_virtual_link(const VirtualLinkConfig& config) override;
    HALStatus delete_virtual_link(uint16_t vl_id) override;
    std::optional<VirtualLinkConfig> get_virtual_link_config(uint16_t vl_id) const override;
    std::vector<uint16_t> get_virtual_link_ids() const override;

    HALStatus create_port(const AFDXPortConfig& config) override;
    HALStatus delete_port(uint16_t port_id) override;
    std::optional<AFDXPortConfig> get_port_config(uint16_t port_id) const override;
    std::vector<uint16_t> get_port_ids() const override;

    HALStatus send_sampling_message(uint16_t port_id, const std::vector<uint8_t>& data) override;
    HALStatus send_queuing_message(uint16_t port_id, const std::vector<uint8_t>& data) override;
    std::optional<std::vector<uint8_t>> receive_sampling_message(uint16_t port_id) override;
    std::optional<std::vector<uint8_t>> receive_queuing_message(
        uint16_t port_id, std::chrono::microseconds timeout) override;

    HALStatus send_frame(const AFDXFrame& frame) override;
    std::optional<AFDXFrame> receive_frame(uint16_t vl_id, std::chrono::microseconds timeout) override;

    HALStatus start_network() override;
    HALStatus stop_network() override;
    bool is_network_active() const override;

    HALStatus enable_network(bool network_a, bool enable) override;
    bool is_network_enabled(bool network_a) const override;
    HALStatus reset_redundancy_state(uint16_t vl_id) override;

    AFDXVLStatistics get_vl_statistics(uint16_t vl_id) const override;
    HALStatus reset_vl_statistics(uint16_t vl_id) override;
    std::unordered_map<uint16_t, AFDXVLStatistics> get_all_vl_statistics() const override;

    bool check_bag_compliance(uint16_t vl_id) const override;
    bool check_redundancy_health(uint16_t vl_id) const override;
    uint32_t get_memory_usage() const override;
    uint32_t get_cpu_usage() const override;

    HALStatus register_frame_callback(uint16_t vl_id, FrameCallback callback) override;
    HALStatus unregister_frame_callback(uint16_t vl_id) override;
    HALStatus register_error_callback(ErrorCallback callback) override;
    HALStatus unregister_error_callback() override;

    HALStatus run_loopback_test(uint16_t vl_id) override;
    HALStatus run_redundancy_test(uint16_t vl_id) override;
    HALStatus run_integrity_test() override;

    std::string export_configuration() const override;
    HALStatus import_configuration(const std::string& config) override;

    HALStatus inject_frame_loss(uint16_t vl_id, float loss_rate) override;
    HALStatus inject_sequence_error(uint16_t vl_id, bool enable) override;
    HALStatus inject_bag_violation(uint16_t vl_id, bool enable) override;
    HALStatus inject_integrity_error(uint16_t vl_id, bool enable) override;

    // Techsat specific functionality
    AFDXDiagnosticData get_diagnostics() const;
    HALStatus get_fpga_version(uint32_t& version) const;

private:
    AFDXHardwareConfig hw_config_;
    AFDXEndSystemConfig es_config_;
    mutable std::mutex mutex_;
    std::atomic<bool> initialized_{false};
    std::atomic<bool> network_active_{false};
    std::atomic<bool> network_a_enabled_{true};
    std::atomic<bool> network_b_enabled_{true};

    std::unordered_map<uint16_t, VirtualLinkConfig> virtual_links_;
    std::unordered_map<uint16_t, AFDXPortConfig> ports_;
    std::unordered_map<uint16_t, AFDXVLStatistics> vl_statistics_;
    std::unordered_map<uint16_t, uint16_t> sequence_numbers_;

    std::unordered_map<uint16_t, FrameCallback> frame_callbacks_;
    ErrorCallback error_callback_;
    mutable AFDXDiagnosticData diagnostics_;

    // Register access
    void write_register(uint32_t offset, uint32_t value);
    uint32_t read_register(uint32_t offset) const;

    // Internal helpers
    HALStatus hardware_reset();
    uint32_t calculate_crc32(const std::vector<uint8_t>& data) const;
};

// Condor Engineering CEI-x20 Hardware Driver
// Multi-protocol interface with AFDX module support
class CondorCEIDriver : public AFDXHAL {
public:
    explicit CondorCEIDriver(const AFDXHardwareConfig& config);
    ~CondorCEIDriver() override;

    CondorCEIDriver(const CondorCEIDriver&) = delete;
    CondorCEIDriver& operator=(const CondorCEIDriver&) = delete;

    // AFDXHAL interface implementation
    HALStatus initialize() override;
    HALStatus deinitialize() override;
    HALStatus run_self_test() override;

    HALStatus configure_end_system(const AFDXEndSystemConfig& config) override;
    AFDXEndSystemConfig get_end_system_config() const override;

    HALStatus create_virtual_link(const VirtualLinkConfig& config) override;
    HALStatus delete_virtual_link(uint16_t vl_id) override;
    std::optional<VirtualLinkConfig> get_virtual_link_config(uint16_t vl_id) const override;
    std::vector<uint16_t> get_virtual_link_ids() const override;

    HALStatus create_port(const AFDXPortConfig& config) override;
    HALStatus delete_port(uint16_t port_id) override;
    std::optional<AFDXPortConfig> get_port_config(uint16_t port_id) const override;
    std::vector<uint16_t> get_port_ids() const override;

    HALStatus send_sampling_message(uint16_t port_id, const std::vector<uint8_t>& data) override;
    HALStatus send_queuing_message(uint16_t port_id, const std::vector<uint8_t>& data) override;
    std::optional<std::vector<uint8_t>> receive_sampling_message(uint16_t port_id) override;
    std::optional<std::vector<uint8_t>> receive_queuing_message(
        uint16_t port_id, std::chrono::microseconds timeout) override;

    HALStatus send_frame(const AFDXFrame& frame) override;
    std::optional<AFDXFrame> receive_frame(uint16_t vl_id, std::chrono::microseconds timeout) override;

    HALStatus start_network() override;
    HALStatus stop_network() override;
    bool is_network_active() const override;

    HALStatus enable_network(bool network_a, bool enable) override;
    bool is_network_enabled(bool network_a) const override;
    HALStatus reset_redundancy_state(uint16_t vl_id) override;

    AFDXVLStatistics get_vl_statistics(uint16_t vl_id) const override;
    HALStatus reset_vl_statistics(uint16_t vl_id) override;
    std::unordered_map<uint16_t, AFDXVLStatistics> get_all_vl_statistics() const override;

    bool check_bag_compliance(uint16_t vl_id) const override;
    bool check_redundancy_health(uint16_t vl_id) const override;
    uint32_t get_memory_usage() const override;
    uint32_t get_cpu_usage() const override;

    HALStatus register_frame_callback(uint16_t vl_id, FrameCallback callback) override;
    HALStatus unregister_frame_callback(uint16_t vl_id) override;
    HALStatus register_error_callback(ErrorCallback callback) override;
    HALStatus unregister_error_callback() override;

    HALStatus run_loopback_test(uint16_t vl_id) override;
    HALStatus run_redundancy_test(uint16_t vl_id) override;
    HALStatus run_integrity_test() override;

    std::string export_configuration() const override;
    HALStatus import_configuration(const std::string& config) override;

    HALStatus inject_frame_loss(uint16_t vl_id, float loss_rate) override;
    HALStatus inject_sequence_error(uint16_t vl_id, bool enable) override;
    HALStatus inject_bag_violation(uint16_t vl_id, bool enable) override;
    HALStatus inject_integrity_error(uint16_t vl_id, bool enable) override;

    // Condor specific functionality
    AFDXDiagnosticData get_diagnostics() const;
    HALStatus get_module_info(uint32_t& module_id, uint32_t& version) const;
    HALStatus select_protocol_mode(bool afdx_mode);

private:
    AFDXHardwareConfig hw_config_;
    AFDXEndSystemConfig es_config_;
    mutable std::mutex mutex_;
    std::atomic<bool> initialized_{false};
    std::atomic<bool> network_active_{false};
    std::atomic<bool> network_a_enabled_{true};
    std::atomic<bool> network_b_enabled_{true};

    std::unordered_map<uint16_t, VirtualLinkConfig> virtual_links_;
    std::unordered_map<uint16_t, AFDXPortConfig> ports_;
    std::unordered_map<uint16_t, AFDXVLStatistics> vl_statistics_;

    std::unordered_map<uint16_t, FrameCallback> frame_callbacks_;
    ErrorCallback error_callback_;
    mutable AFDXDiagnosticData diagnostics_;

    // Register access
    void write_register(uint32_t offset, uint32_t value);
    uint32_t read_register(uint32_t offset) const;

    // Internal helpers
    HALStatus hardware_reset();
    HALStatus enable_afdx_module();
    uint32_t calculate_crc32(const std::vector<uint8_t>& data) const;
};

// Detected hardware type enumeration
enum class AFDXHardwareType {
    UNKNOWN,
    SIMULATION,
    ALTA_ANET,
    TECHSAT,
    CONDOR_CEI
};

// Production HAL Factory for AFDX hardware driver selection
class ProductionAFDXHALFactory {
public:
    // Create appropriate hardware driver based on device path and configuration
    static std::unique_ptr<AFDXHAL> create_production_afdx_hal(const std::string& device_path);
    static std::unique_ptr<AFDXHAL> create_production_afdx_hal(const AFDXHardwareConfig& config);

    // Hardware detection and validation
    static AFDXHardwareType detect_hardware(const std::string& device_path);
    static AFDXHardwareType detect_hardware(uintptr_t base_address);
    static bool validate_hardware_configuration(const AFDXHardwareConfig& config);

    // DO-178C compliance helpers
    static bool verify_hardware_integrity(const AFDXHAL& hal);
    static void log_hardware_configuration(const AFDXHardwareConfig& config);
    static std::string generate_compliance_report(const AFDXHAL& hal);
};

} // namespace hal
} // namespace autopilot
