#pragma once

#include "hal_types.h"
#include <cstddef>
#include <functional>

namespace autopilot {
namespace hal {

class DMAController {
public:
    enum class TransferMode {
        MEMORY_TO_MEMORY,
        MEMORY_TO_PERIPHERAL,
        PERIPHERAL_TO_MEMORY,
        PERIPHERAL_TO_PERIPHERAL
    };
    
    enum class DataWidth {
        BYTE = 1,
        HALF_WORD = 2,
        WORD = 4,
        DOUBLE_WORD = 8
    };
    
    enum class BurstSize {
        SINGLE = 1,
        BURST_4 = 4,
        BURST_8 = 8,
        BURST_16 = 16
    };
    
    enum class Priority {
        LOW,
        MEDIUM,
        HIGH,
        VERY_HIGH
    };
    
    struct TransferConfig {
        DMAChannel channel;
        TransferMode mode;
        DataWidth data_width;
        BurstSize burst_size;
        Priority priority;
        void* source_address;
        void* destination_address;
        size_t transfer_count;
        bool circular_mode;
        bool increment_source;
        bool increment_destination;
        bool enable_interrupt;
        DMACompleteCallback completion_callback;
    };
    
    struct TransferStatistics {
        uint64_t total_transfers;
        uint64_t successful_transfers;
        uint64_t failed_transfers;
        uint64_t total_bytes_transferred;
        std::chrono::microseconds total_transfer_time;
        std::chrono::microseconds average_transfer_time;
        float throughput_mbps;
    };
    
    enum class TransferStatus {
        IDLE,
        IN_PROGRESS,
        COMPLETED,
        ERROR,
        ABORTED
    };
    
    virtual ~DMAController() = default;
    
    virtual HALResult initialize() = 0;
    virtual HALResult shutdown() = 0;
    
    virtual HALResult configure_channel(const TransferConfig& config) = 0;
    virtual HALResult start_transfer(DMAChannel channel) = 0;
    virtual HALResult stop_transfer(DMAChannel channel) = 0;
    virtual HALResult abort_transfer(DMAChannel channel) = 0;
    
    virtual TransferStatus get_transfer_status(DMAChannel channel) const = 0;
    virtual size_t get_remaining_transfers(DMAChannel channel) const = 0;
    virtual bool is_channel_busy(DMAChannel channel) const = 0;
    
    virtual HALResult pause_channel(DMAChannel channel) = 0;
    virtual HALResult resume_channel(DMAChannel channel) = 0;
    
    virtual HALResult chain_transfers(DMAChannel primary, DMAChannel secondary) = 0;
    virtual HALResult unchain_transfers(DMAChannel channel) = 0;
    
    virtual HALResult enable_channel_interrupt(DMAChannel channel) = 0;
    virtual HALResult disable_channel_interrupt(DMAChannel channel) = 0;
    virtual bool is_interrupt_pending(DMAChannel channel) const = 0;
    virtual HALResult clear_interrupt_flag(DMAChannel channel) = 0;
    
    virtual TransferStatistics get_channel_statistics(DMAChannel channel) const = 0;
    virtual HALResult reset_channel_statistics(DMAChannel channel) = 0;
    
    virtual uint8_t get_available_channels() const = 0;
    virtual bool is_channel_available(DMAChannel channel) const = 0;
    
    virtual HALResult perform_memory_fill(void* destination, 
                                        uint32_t pattern, 
                                        size_t count,
                                        DataWidth width) = 0;
    
    virtual HALResult perform_memory_copy(void* destination,
                                        const void* source,
                                        size_t size) = 0;
};

class DMARequest {
public:
    enum class RequestType {
        UART_RX,
        UART_TX,
        SPI_RX,
        SPI_TX,
        I2C_RX,
        I2C_TX,
        ADC,
        DAC,
        TIMER,
        SOFTWARE
    };
    
    virtual ~DMARequest() = default;
    
    virtual RequestType get_type() const = 0;
    virtual uint32_t get_peripheral_address() const = 0;
    virtual DMAController::DataWidth get_data_width() const = 0;
    virtual bool is_valid() const = 0;
};

} // namespace hal
} // namespace autopilot