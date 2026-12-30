#pragma once

#include "hal_types.h"
#include "board_support_package.h"
#include "../arinc_429_interface.h"
#include "../arinc_629_interface.h"
#include <memory>
#include <chrono>

namespace autopilot {
namespace hal {

using avionics::ARINC629Message;

enum class RxTimestampQuality {
    UNAVAILABLE,
    // The adapter supplied the capture for this FIFO head.
    HARDWARE_CAPTURE,
    // The time is an earliest possible value from a confirmed empty FIFO observation.
    CONSERVATIVE_FIFO_BOUND
};

class ARINC429HAL {
public:
    struct HardwareConfig {
        enum class TransceiverType {
            HOLT_HI_3593,
            HOLT_HI_3598,
            DDC_BU_65170,
            CUSTOM
        };
        
        enum class ClockSource {
            INTERNAL,
            EXTERNAL,
            CRYSTAL
        };
        
        uint32_t channel_id;
        TransceiverType transceiver_type;
        ClockSource clock_source;
        bool enable_parity_check;
        bool enable_hardware_filtering;
        uint32_t rx_buffer_size;
        uint32_t tx_buffer_size;
        uintptr_t base_address;
        uint32_t irq_number;
        InterruptPriority interrupt_priority;
        // True only when the adapter register contains low 32 bit steady clock microseconds
        // captured for the matching FIFO head.
        bool synchronized_rx_timestamps{false};
    };
    
    struct TransceiverStatus {
        bool tx_ready = false;
        bool rx_ready = false;
        bool tx_fifo_full = false;
        bool rx_fifo_empty = true;
        bool parity_error = false;
        bool framing_error = false;
        bool overflow_error = false;
        uint32_t rx_message_count = 0;
        uint32_t tx_message_count = 0;
        float signal_strength_dbm = 0.0f;
    };
    
    virtual ~ARINC429HAL() = default;
    
    virtual HALResult initialize(const HardwareConfig& config) = 0;
    virtual HALResult shutdown() = 0;
    virtual HALResult reset() = 0;
    
    virtual HALResult configure_transceiver(const HardwareConfig& config) = 0;
    virtual TransceiverStatus get_transceiver_status() const = 0;
    
    virtual HALResult enable_transmitter() = 0;
    virtual HALResult disable_transmitter() = 0;
    virtual HALResult enable_receiver() = 0;
    virtual HALResult disable_receiver() = 0;
    
    virtual HALResult write_word(uint32_t word) = 0;
    virtual HALResult read_word(uint32_t& word) = 0;
    // Successful reads pair one FIFO word with its time in the application steady clock.
    // A timing error consumes an invalid head and leaves the output values unchanged.
    virtual HALResult read_timestamped_word(
        uint32_t&, std::chrono::steady_clock::time_point&, RxTimestampQuality&) {
        return HALResult::ERROR_NOT_SUPPORTED;
    }
    virtual bool is_data_available() const = 0;
    
    virtual HALResult set_label_filter(uint8_t label, bool enable) = 0;
    virtual HALResult clear_all_filters() = 0;
    
    virtual HALResult enable_loopback_mode() = 0;
    virtual HALResult disable_loopback_mode() = 0;
    virtual HALResult perform_bit_test() = 0;
    
    virtual HALResult get_rx_timestamp(std::chrono::microseconds& timestamp) const = 0;
    virtual HALResult get_signal_quality(float& quality_percent) const = 0;
};

// ARINC 629 schedule entry for HAL layer message scheduling
struct ARINC629Schedule {
    avionics::ARINC629MessageID message_id;
    avionics::ARINC629Priority priority;
    std::chrono::microseconds period;
    std::chrono::microseconds offset;
    bool enabled{true};

    ARINC629Schedule() = default;
    ARINC629Schedule(avionics::ARINC629MessageID id, avionics::ARINC629Priority prio,
                    std::chrono::microseconds per, std::chrono::microseconds off = std::chrono::microseconds{0})
        : message_id(id), priority(prio), period(per), offset(off), enabled(true) {}
};

class ARINC629HAL {
public:
    struct HardwareConfig {
        enum class ControllerType {
            HONEYWELL_HI_6130,
            DDC_BU_65169,
            CUSTOM
        };
        
        enum class BusMode {
            BASIC_PROTOCOL,
            COMBINED_PROTOCOL,
            PERIODIC_PROTOCOL
        };
        
        uint32_t channel_id;
        ControllerType controller_type;
        BusMode bus_mode;
        uint32_t terminal_address;
        uint32_t transmit_interval_us;
        uint32_t sync_interval_us;
        bool enable_bus_monitor;
        uintptr_t base_address;
        uint32_t irq_number;
        InterruptPriority interrupt_priority;
    };
    
    struct BusStatus {
        bool bus_active;
        bool sync_valid;
        bool transmit_enabled;
        uint32_t active_terminals;
        uint32_t collision_count;
        uint32_t message_count;
        std::chrono::microseconds bus_idle_time;
        float bus_utilization_percent;
    };
    
    virtual ~ARINC629HAL() = default;
    
    virtual HALResult initialize(const HardwareConfig& config) = 0;
    virtual HALResult shutdown() = 0;
    virtual HALResult reset() = 0;
    
    virtual HALResult configure_controller(const HardwareConfig& config) = 0;
    virtual BusStatus get_bus_status() const = 0;
    
    virtual HALResult start_transmission() = 0;
    virtual HALResult stop_transmission() = 0;
    virtual HALResult synchronize_bus() = 0;
    
    virtual HALResult transmit_message(const ARINC629Message& message) = 0;
    virtual HALResult receive_message(ARINC629Message& message) = 0;
    virtual bool is_message_available() const = 0;
    
    virtual HALResult configure_schedule(const std::vector<ARINC629Schedule>& schedules) = 0;
    virtual HALResult enable_periodic_transmission() = 0;
    virtual HALResult disable_periodic_transmission() = 0;
    
    virtual HALResult perform_bus_test() = 0;
    virtual HALResult measure_bus_loading() = 0;
    virtual HALResult detect_bus_anomalies() = 0;
};

class ARINCHALFactory {
public:
    static std::unique_ptr<ARINC429HAL> create_arinc429_hal(
        const ARINC429HAL::HardwareConfig& config);
    
    static std::unique_ptr<ARINC629HAL> create_arinc629_hal(
        const ARINC629HAL::HardwareConfig& config);
    
    static bool is_transceiver_supported(ARINC429HAL::HardwareConfig::TransceiverType type);
    static bool is_controller_supported(ARINC629HAL::HardwareConfig::ControllerType type);
    
    static std::vector<uint32_t> get_available_arinc429_channels();
    static std::vector<uint32_t> get_available_arinc629_channels();
};

} // namespace hal
} // namespace autopilot
