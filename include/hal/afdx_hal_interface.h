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

// AFDX HAL Status Codes for operation results
enum class HALStatusCode {
    SUCCESS = 0,
    NOT_INITIALIZED = 1,
    INVALID_PARAMETER = 2,
    NOT_FOUND = 3,
    INVALID_STATE = 4,
    NOT_READY = 5,
    RESOURCE_BUSY = 6,
    TIMEOUT = 7,
    VERIFICATION_FAILED = 8,
    SELF_TEST_FAILED = 9,
    HARDWARE_FAULT = 10,
    COMMUNICATION_ERROR = 11,
    DMA_ERROR = 12,
    INTERRUPT_ERROR = 13,
    MEMORY_ERROR = 14,
    CONFIGURATION_ERROR = 15,
    NETWORK_ERROR = 16,
    REDUNDANCY_ERROR = 17,
    INTEGRITY_ERROR = 18,
    BAG_VIOLATION = 19,
    SEQUENCE_ERROR = 20,
    BUFFER_OVERFLOW = 21,
    DEVICE_NOT_FOUND = 22,
    PERMISSION_DENIED = 23,
    NOT_SUPPORTED = 24
};

// AFDX HAL Status structure with code and descriptive message
// Named AFDXHALStatus to avoid conflict with HALStatus alias in hal_types.h
struct AFDXHALStatus {
    HALStatusCode code{HALStatusCode::SUCCESS};
    std::string message{""};

    AFDXHALStatus() = default;
    AFDXHALStatus(HALStatusCode c, const std::string& msg) : code(c), message(msg) {}

    bool operator==(HALStatusCode c) const { return code == c; }
    bool operator!=(HALStatusCode c) const { return code != c; }

    explicit operator bool() const { return code == HALStatusCode::SUCCESS; }

    static AFDXHALStatus success(const std::string& msg = "Success") {
        return AFDXHALStatus{HALStatusCode::SUCCESS, msg};
    }

    static AFDXHALStatus error(HALStatusCode c, const std::string& msg) {
        return AFDXHALStatus{c, msg};
    }
};

// AFDX Virtual Link parameters per ARINC 664 Part 7
struct VirtualLinkConfig {
    uint16_t vl_id{0};                    // Virtual Link ID (0-65535)
    uint32_t bag_usec{1000};              // Bandwidth Allocation Gap in microseconds
    uint16_t max_frame_size{1518};        // Maximum frame size in bytes
    uint16_t skew_max_usec{500};          // Maximum allowed jitter
    std::string multicast_address{""};     // Multicast IP address for this VL
    uint8_t priority{0};                   // QoS priority (0-7)
    bool redundancy_enabled{true};         // Enable A/B network redundancy
};

// AFDX port types
enum class AFDXPortType {
    SAP,        // Service Access Point (legacy compatibility)
    SAMPLING,   // Sampling port (latest value)
    QUEUING     // Queuing port (FIFO)
};

// AFDX port configuration
struct AFDXPortConfig {
    uint16_t port_id{0};
    std::string port_name{""};
    AFDXPortType port_type{AFDXPortType::SAMPLING};
    uint16_t max_message_size{1471};      // Max UDP payload
    uint32_t refresh_period_usec{10000};  // For sampling ports
    uint16_t queue_depth{1};              // For queuing ports
    std::vector<uint16_t> vl_ids{};       // Associated Virtual Links
    bool transmit_only{false};           // No local receive queue for this output
};

// AFDX frame structure
struct AFDXFrame {
    uint16_t vl_id{0};
    uint16_t sequence_number{0};
    std::vector<uint8_t> payload{};
    std::chrono::microseconds timestamp{0};
    bool network_a{true};                 // true = Network A, false = Network B
    uint32_t integrity_check{0};          // Frame Check Sequence
};

// AFDX statistics per Virtual Link
struct AFDXVLStatistics {
    uint64_t frames_transmitted{0};
    uint64_t frames_received{0};
    uint64_t frames_dropped{0};
    uint64_t sequence_errors{0};
    uint64_t redundancy_errors{0};
    uint64_t bag_violations{0};
    uint64_t integrity_errors{0};
    std::chrono::microseconds last_transmission{0};
    std::chrono::microseconds last_reception{0};
};

// AFDX End System configuration
struct AFDXEndSystemConfig {
    std::string es_name{"ES1"};
    std::array<uint8_t, 6> mac_address_a{};   // Network A MAC
    std::array<uint8_t, 6> mac_address_b{};   // Network B MAC
    std::string ip_address{"10.0.0.1"};
    std::string subnet_mask{"255.255.255.0"};
    bool integrity_checking{true};
    bool redundancy_management{true};
    uint16_t max_skew_usec{1000};             // Max skew for redundancy
    uint32_t max_memory_blocks{1024};          // Memory pool size
};

class AFDXHAL {
public:
    // Use AFDX specific status type
    using HALStatus = AFDXHALStatus;

    AFDXHAL() : hardware_type_(HardwareType::COMMUNICATION_INTERFACE) {}
    virtual ~AFDXHAL() = default;

    AFDXHAL(const AFDXHAL&) = delete;
    AFDXHAL& operator=(const AFDXHAL&) = delete;

    // Hardware type accessor
    HardwareType get_hardware_type() const { return hardware_type_; }

    // Lifecycle methods
    virtual HALStatus initialize() = 0;
    virtual HALStatus deinitialize() = 0;
    virtual HALStatus run_self_test() = 0;

    // Initialization state helpers
    bool is_initialized() const { return initialized_; }
    bool is_simulated() const { return simulated_; }

    // End System configuration
    virtual HALStatus configure_end_system(const AFDXEndSystemConfig& config) = 0;
    virtual AFDXEndSystemConfig get_end_system_config() const = 0;
    
    // Virtual Link management
    virtual HALStatus create_virtual_link(const VirtualLinkConfig& config) = 0;
    virtual HALStatus delete_virtual_link(uint16_t vl_id) = 0;
    virtual std::optional<VirtualLinkConfig> get_virtual_link_config(
        uint16_t vl_id) const = 0;
    virtual std::vector<uint16_t> get_virtual_link_ids() const = 0;
    
    // Port management
    virtual HALStatus create_port(const AFDXPortConfig& config) = 0;
    virtual HALStatus delete_port(uint16_t port_id) = 0;
    virtual std::optional<AFDXPortConfig> get_port_config(
        uint16_t port_id) const = 0;
    virtual std::vector<uint16_t> get_port_ids() const = 0;
    
    // Data transmission
    virtual HALStatus send_sampling_message(uint16_t port_id, 
                                           const std::vector<uint8_t>& data) = 0;
    virtual HALStatus send_queuing_message(uint16_t port_id,
                                          const std::vector<uint8_t>& data) = 0;
    
    // Data reception
    virtual std::optional<std::vector<uint8_t>> receive_sampling_message(
        uint16_t port_id) = 0;
    virtual std::optional<std::vector<uint8_t>> receive_queuing_message(
        uint16_t port_id, std::chrono::microseconds timeout) = 0;
    
    // Frame-level operations (for testing/monitoring)
    virtual HALStatus send_frame(const AFDXFrame& frame) = 0;
    virtual std::optional<AFDXFrame> receive_frame(
        uint16_t vl_id, std::chrono::microseconds timeout) = 0;
    
    // Network control
    virtual HALStatus start_network() = 0;
    virtual HALStatus stop_network() = 0;
    virtual bool is_network_active() const = 0;
    
    // Redundancy management
    virtual HALStatus enable_network(bool network_a, bool enable) = 0;
    virtual bool is_network_enabled(bool network_a) const = 0;
    virtual HALStatus reset_redundancy_state(uint16_t vl_id) = 0;
    
    // Statistics and monitoring
    virtual AFDXVLStatistics get_vl_statistics(uint16_t vl_id) const = 0;
    virtual HALStatus reset_vl_statistics(uint16_t vl_id) = 0;
    virtual std::unordered_map<uint16_t, AFDXVLStatistics> 
        get_all_vl_statistics() const = 0;
    
    // Health monitoring
    virtual bool check_bag_compliance(uint16_t vl_id) const = 0;
    virtual bool check_redundancy_health(uint16_t vl_id) const = 0;
    virtual uint32_t get_memory_usage() const = 0;
    virtual uint32_t get_cpu_usage() const = 0;
    
    // Callbacks
    using FrameCallback = std::function<void(const AFDXFrame&)>;
    using ErrorCallback = std::function<void(uint16_t vl_id, const std::string&)>;
    
    virtual HALStatus register_frame_callback(uint16_t vl_id, 
                                            FrameCallback callback) = 0;
    virtual HALStatus unregister_frame_callback(uint16_t vl_id) = 0;
    virtual HALStatus register_error_callback(ErrorCallback callback) = 0;
    virtual HALStatus unregister_error_callback() = 0;
    
    // Built-in tests
    virtual HALStatus run_loopback_test(uint16_t vl_id) = 0;
    virtual HALStatus run_redundancy_test(uint16_t vl_id) = 0;
    virtual HALStatus run_integrity_test() = 0;
    
    // Configuration export/import (for ICD compliance)
    virtual std::string export_configuration() const = 0;
    virtual HALStatus import_configuration(const std::string& config) = 0;
    
    // Error injection for testing
    virtual HALStatus inject_frame_loss(uint16_t vl_id, float loss_rate) = 0;
    virtual HALStatus inject_sequence_error(uint16_t vl_id, bool enable) = 0;
    virtual HALStatus inject_bag_violation(uint16_t vl_id, bool enable) = 0;
    virtual HALStatus inject_integrity_error(uint16_t vl_id, bool enable) = 0;

protected:
    void set_initialized(bool init) { initialized_ = init; }
    void set_simulated(bool sim) { simulated_ = sim; }

private:
    HardwareType hardware_type_;
    bool initialized_{false};
    bool simulated_{false};
};

// Factory function
std::unique_ptr<AFDXHAL> create_afdx_hal(const std::string& device_path);

}  // namespace hal
}  // namespace autopilot
