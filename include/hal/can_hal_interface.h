#pragma once

#include "hal_base.h"
#include <array>
#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace autopilot {
namespace hal {

// CAN frame types
enum class CANFrameType {
    STANDARD,      // 11-bit identifier
    EXTENDED,      // 29-bit identifier
    REMOTE,        // Remote transmission request
    ERROR_FRAME    // Error frame
};

// CAN bus speeds
enum class CANBusSpeed {
    CAN_10KBPS = 10000,
    CAN_20KBPS = 20000,
    CAN_50KBPS = 50000,
    CAN_100KBPS = 100000,
    CAN_125KBPS = 125000,
    CAN_250KBPS = 250000,
    CAN_500KBPS = 500000,
    CAN_1MBPS = 1000000
};

// CANopen specific definitions
enum class CANopenNMTCommand {
    START_REMOTE_NODE = 0x01,
    STOP_REMOTE_NODE = 0x02,
    ENTER_PRE_OPERATIONAL = 0x80,
    RESET_NODE = 0x81,
    RESET_COMMUNICATION = 0x82
};

enum class CANopenNodeState {
    INITIALIZING = 0x00,
    DISCONNECTED = 0x01,
    CONNECTING = 0x02,
    PREPARING = 0x02,
    STOPPED = 0x04,
    OPERATIONAL = 0x05,
    PRE_OPERATIONAL = 0x7F
};

// CAN frame structure
struct CANFrame {
    uint32_t id{0};                       // CAN identifier (11 or 29 bits)
    std::array<uint8_t, 8> data{};        // Data payload (0-8 bytes)
    uint8_t dlc{0};                       // Data length code (0-8)
    CANFrameType type{CANFrameType::STANDARD};
    bool is_extended{false};              // Extended frame format
    bool is_remote{false};                // Remote transmission request
    std::chrono::microseconds timestamp{0};
};

// CAN filter configuration
struct CANFilter {
    uint32_t id{0};                       // Filter ID
    uint32_t mask{0xFFFFFFFF};            // Filter mask
    bool accept_extended{true};           // Accept extended frames
    bool accept_standard{true};           // Accept standard frames
};

// CAN bus configuration
struct CANConfig {
    CANBusSpeed bus_speed{CANBusSpeed::CAN_250KBPS};
    bool silent_mode{false};              // Listen-only mode
    bool loopback_mode{false};            // Internal loopback
    bool auto_retransmit{true};           // Automatic retransmission
    bool auto_bus_off_recovery{true};     // Automatic recovery from bus-off
    uint8_t sample_point_percent{75};     // Sample point (50-90%)
    std::vector<CANFilter> filters{};     // Acceptance filters
};

// CAN bus statistics
struct CANStatistics {
    uint64_t frames_transmitted{0};
    uint64_t frames_received{0};
    uint64_t transmit_errors{0};
    uint64_t receive_errors{0};
    uint64_t bus_errors{0};
    uint64_t arbitration_lost{0};
    uint64_t overrun_errors{0};
    uint8_t transmit_error_counter{0};    // TEC
    uint8_t receive_error_counter{0};     // REC
    bool error_warning{false};            // Error counter > 96
    bool error_passive{false};            // Error counter > 127
    bool bus_off{false};                  // Error counter > 255
};

// CANopen SDO (Service Data Object) transfer
struct CANopenSDO {
    uint8_t node_id{0};
    uint16_t index{0};
    uint8_t subindex{0};
    std::vector<uint8_t> data{};
    bool expedited{false};                // Expedited transfer (<=4 bytes)
    bool segmented{false};                // Segmented transfer (>4 bytes)
};

// CANopen PDO (Process Data Object) configuration
struct CANopenPDO {
    uint16_t cob_id{0};                   // Communication Object ID
    uint8_t transmission_type{0};         // Synchronous/asynchronous
    uint16_t inhibit_time_100us{0};       // Minimum time between transmissions
    uint16_t event_timer_ms{0};           // Event timer period
    std::vector<uint32_t> mapped_objects{}; // Mapped object dictionary entries
};

// CANopen Object Dictionary entry
struct CANopenODEntry {
    uint16_t index{0};
    uint8_t subindex{0};
    std::string name{""};
    uint8_t data_type{0};                 // CANopen data type code
    uint8_t access_type{0};               // RO, WO, RW, etc.
    std::vector<uint8_t> default_value{};
    std::vector<uint8_t> current_value{};
};

class CANHAL : public HALBase {
public:
    CANHAL() : HALBase(HardwareType::COMMUNICATION_INTERFACE) {}
    virtual ~CANHAL() = default;

    // Basic CAN operations
    virtual HALStatus configure(const CANConfig& config) = 0;
    virtual CANConfig get_configuration() const = 0;
    
    // Bus control
    virtual HALStatus start_bus() = 0;
    virtual HALStatus stop_bus() = 0;
    virtual bool is_bus_active() const = 0;
    virtual HALStatus reset_bus() = 0;
    
    // Frame transmission/reception
    virtual HALStatus send_frame(const CANFrame& frame) = 0;
    virtual std::optional<CANFrame> receive_frame(
        std::chrono::microseconds timeout) = 0;
    virtual HALStatus send_remote_request(uint32_t id, bool extended) = 0;
    
    // Filter management
    virtual HALStatus add_filter(const CANFilter& filter) = 0;
    virtual HALStatus remove_filter(uint32_t filter_id) = 0;
    virtual HALStatus clear_filters() = 0;
    
    // CANopen operations
    virtual HALStatus canopen_init(uint8_t node_id) = 0;
    virtual HALStatus canopen_nmt_command(CANopenNMTCommand cmd, 
                                         uint8_t target_node = 0) = 0;
    virtual CANopenNodeState canopen_get_state() const = 0;
    
    // SDO transfers
    virtual HALStatus canopen_sdo_write(const CANopenSDO& sdo) = 0;
    virtual std::optional<std::vector<uint8_t>> canopen_sdo_read(
        uint8_t node_id, uint16_t index, uint8_t subindex,
        std::chrono::microseconds timeout) = 0;
    
    // PDO configuration
    virtual HALStatus canopen_configure_tpdo(uint8_t pdo_number,
                                            const CANopenPDO& config) = 0;
    virtual HALStatus canopen_configure_rpdo(uint8_t pdo_number,
                                            const CANopenPDO& config) = 0;
    virtual HALStatus canopen_send_pdo(uint8_t pdo_number,
                                      const std::vector<uint8_t>& data) = 0;
    
    // Object Dictionary
    virtual HALStatus canopen_od_write(uint16_t index, uint8_t subindex,
                                      const std::vector<uint8_t>& data) = 0;
    virtual std::optional<std::vector<uint8_t>> canopen_od_read(
        uint16_t index, uint8_t subindex) const = 0;
    virtual std::vector<CANopenODEntry> canopen_od_list() const = 0;
    
    // SYNC and heartbeat
    virtual HALStatus canopen_send_sync() = 0;
    virtual HALStatus canopen_start_heartbeat(uint16_t period_ms) = 0;
    virtual HALStatus canopen_stop_heartbeat() = 0;
    
    // Emergency messages
    virtual HALStatus canopen_send_emergency(uint16_t error_code,
                                            const std::array<uint8_t, 5>& data) = 0;
    
    // Statistics and diagnostics
    virtual CANStatistics get_statistics() const = 0;
    virtual HALStatus reset_statistics() = 0;
    virtual uint8_t get_bus_load_percent() const = 0;
    
    // Callbacks
    using FrameCallback = std::function<void(const CANFrame&)>;
    using ErrorCallback = std::function<void(const std::string&)>;
    using CANopenEventCallback = std::function<void(uint8_t node_id, 
                                                   CANopenNodeState state)>;
    
    virtual HALStatus register_frame_callback(FrameCallback callback) = 0;
    virtual HALStatus unregister_frame_callback() = 0;
    virtual HALStatus register_error_callback(ErrorCallback callback) = 0;
    virtual HALStatus unregister_error_callback() = 0;
    virtual HALStatus register_canopen_event_callback(
        CANopenEventCallback callback) = 0;
    virtual HALStatus unregister_canopen_event_callback() = 0;
    
    // Built-in tests
    virtual HALStatus run_loopback_test() = 0;
    virtual HALStatus run_bus_test() = 0;
    
    // Error injection for testing
    virtual HALStatus inject_bus_error(bool enable) = 0;
    virtual HALStatus inject_stuff_error(bool enable) = 0;
    virtual HALStatus inject_crc_error(bool enable) = 0;
    virtual HALStatus inject_ack_error(bool enable) = 0;
};

// Factory function
std::unique_ptr<CANHAL> create_can_hal(const std::string& device_path);

}  // namespace hal
}  // namespace autopilot