#pragma once

#include "hal_base.h"
#include <array>
#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

namespace autopilot {
namespace hal {

enum class MilStd1553Mode {
    BUS_CONTROLLER,
    REMOTE_TERMINAL,
    MONITOR
};

enum class MilStd1553CommandWord {
    TRANSMIT = 0x0000,
    RECEIVE = 0x0400,
    MODE_COMMAND = 0x0800,
    BROADCAST = 0x1F00
};

enum class MilStd1553StatusWord {
    MESSAGE_ERROR = 0x0200,
    INSTRUMENTATION = 0x0100,
    SERVICE_REQUEST = 0x0080,
    BROADCAST_RECEIVED = 0x0010,
    BUSY = 0x0008,
    SUBSYSTEM_FLAG = 0x0004,
    DYNAMIC_BUS_CONTROL = 0x0002,
    TERMINAL_FLAG = 0x0001
};

struct MilStd1553Message {
    uint16_t command_word{0};
    std::array<uint16_t, 32> data{};
    uint8_t word_count{0};
    uint16_t status_word{0};
    std::chrono::microseconds timestamp{0};
    bool is_broadcast{false};
    uint8_t remote_terminal_address{0};
    uint8_t subaddress{0};
    bool transmit_receive{false};  // true = transmit, false = receive
};

struct MilStd1553Config {
    MilStd1553Mode mode{MilStd1553Mode::REMOTE_TERMINAL};
    uint8_t terminal_address{1};  // 0-30, 31 reserved for broadcast
    bool parity_checking{true};
    bool loopback_test{false};
    uint32_t bus_speed_hz{1000000};  // 1 MHz standard
    std::chrono::microseconds response_timeout{14};  // Standard 14 μs
    std::chrono::microseconds intermessage_gap{4};   // Standard 4 μs
    bool enable_1553b_extensions{true};
};

struct MilStd1553Statistics {
    uint32_t messages_transmitted{0};
    uint32_t messages_received{0};
    uint32_t parity_errors{0};
    uint32_t manchester_errors{0};
    uint32_t sync_errors{0};
    uint32_t word_count_errors{0};
    uint32_t response_timeouts{0};
    uint32_t bus_busy_errors{0};
    std::chrono::microseconds last_message_time{0};
};

class MilStd1553HAL : public HALBase {
public:
    MilStd1553HAL() : HALBase(HardwareType::COMMUNICATION_INTERFACE) {}
    virtual ~MilStd1553HAL() = default;

    // Configuration
    virtual HALStatus configure(const MilStd1553Config& config) = 0;
    virtual MilStd1553Config get_configuration() const = 0;
    
    // Bus Controller operations
    virtual HALStatus send_command(uint8_t rt_address, uint8_t subaddress, 
                                  bool transmit_receive, uint8_t word_count) = 0;
    virtual HALStatus send_data_words(const std::vector<uint16_t>& data) = 0;
    virtual std::optional<uint16_t> receive_status_word(
        std::chrono::microseconds timeout) = 0;
    virtual std::optional<std::vector<uint16_t>> receive_data_words(
        uint8_t expected_count, std::chrono::microseconds timeout) = 0;
    
    // Remote Terminal operations
    virtual HALStatus set_rt_data(uint8_t subaddress, 
                                 const std::vector<uint16_t>& data) = 0;
    virtual std::optional<std::vector<uint16_t>> get_rt_data(
        uint8_t subaddress) const = 0;
    virtual HALStatus set_status_word(uint16_t status) = 0;
    virtual HALStatus set_vector_word(uint16_t vector) = 0;
    
    // Monitor operations
    virtual std::optional<MilStd1553Message> monitor_bus(
        std::chrono::microseconds timeout) = 0;
    
    // Common operations
    virtual HALStatus start_bus() = 0;
    virtual HALStatus stop_bus() = 0;
    virtual bool is_bus_active() const = 0;
    
    // Message handling
    virtual HALStatus send_message(const MilStd1553Message& message) = 0;
    virtual std::optional<MilStd1553Message> receive_message(
        std::chrono::microseconds timeout) = 0;
    
    // Mode commands
    virtual HALStatus send_mode_command(uint8_t rt_address, 
                                       uint8_t mode_code,
                                       bool transmit_receive) = 0;
    
    // Built-in test
    virtual HALStatus run_loopback_test() = 0;
    virtual HALStatus run_memory_test() = 0;
    
    // Statistics
    virtual MilStd1553Statistics get_statistics() const = 0;
    virtual HALStatus reset_statistics() = 0;
    
    // Interrupt handling
    using MessageCallback = std::function<void(const MilStd1553Message&)>;
    virtual HALStatus register_message_callback(MessageCallback callback) = 0;
    virtual HALStatus unregister_message_callback() = 0;
    
    // Error injection for testing
    virtual HALStatus inject_parity_error(bool enable) = 0;
    virtual HALStatus inject_manchester_error(bool enable) = 0;
    virtual HALStatus inject_sync_error(bool enable) = 0;
    
    // Bus health monitoring
    virtual bool is_bus_idle() const = 0;
    virtual std::chrono::microseconds get_bus_idle_time() const = 0;
    virtual uint32_t get_error_count() const = 0;
};

// Factory function
std::unique_ptr<MilStd1553HAL> create_milstd1553_hal(const std::string& device_path);

}  // namespace hal
}  // namespace autopilot