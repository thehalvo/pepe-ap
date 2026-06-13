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

// CAN FD frame format types per ISO 11898 and ISO 11898 Part 1:2015
enum class CANFDFrameFormat {
    CLASSIC_CAN,        // Classic CAN frame (up to 8 bytes, no BRS)
    CANFD,              // CAN FD frame without bit rate switching
    CANFD_BRS           // CAN FD frame with bit rate switching
};

// CAN FD frame types
enum class CANFDFrameType {
    DATA,               // Data frame
    REMOTE,             // Remote transmission request (Classic CAN only)
    ERROR_ACTIVE,       // Error frame (error active node)
    ERROR_PASSIVE,      // Error frame (error passive node)
    OVERLOAD            // Overload frame
};

// CAN FD nominal phase bit rates (arbitration phase)
enum class CANFDNominalBitRate {
    RATE_125KBPS = 125000,
    RATE_250KBPS = 250000,
    RATE_500KBPS = 500000,
    RATE_1MBPS = 1000000
};

// CAN FD data phase bit rates (with bit rate switching)
enum class CANFDDataBitRate {
    RATE_1MBPS = 1000000,
    RATE_2MBPS = 2000000,
    RATE_4MBPS = 4000000,
    RATE_5MBPS = 5000000
};

// CAN FD Data Length Code to actual byte count mapping
// DLC values 0 through 8 map directly; 9 through 15 map to 12, 16, 20, 24, 32, 48, 64
enum class CANFDDataLength {
    DLC_0 = 0,
    DLC_1 = 1,
    DLC_2 = 2,
    DLC_3 = 3,
    DLC_4 = 4,
    DLC_5 = 5,
    DLC_6 = 6,
    DLC_7 = 7,
    DLC_8 = 8,
    DLC_12 = 9,         // DLC code 9 = 12 bytes
    DLC_16 = 10,        // DLC code 10 = 16 bytes
    DLC_20 = 11,        // DLC code 11 = 20 bytes
    DLC_24 = 12,        // DLC code 12 = 24 bytes
    DLC_32 = 13,        // DLC code 13 = 32 bytes
    DLC_48 = 14,        // DLC code 14 = 48 bytes
    DLC_64 = 15         // DLC code 15 = 64 bytes
};

// CAN FD controller operating modes
enum class CANFDOperatingMode {
    NORMAL,             // Normal operation with transmit and receive
    LISTEN_ONLY,        // Listen only mode (no transmit, no ACK)
    LOOPBACK_INTERNAL,  // Internal loopback for testing
    LOOPBACK_EXTERNAL,  // External loopback for testing
    CONFIGURATION       // Configuration mode (bus offline)
};

// CAN FD error states per ISO 11898
enum class CANFDErrorState {
    ERROR_ACTIVE,       // TEC <= 127 and REC <= 127
    ERROR_PASSIVE,      // TEC > 127 or REC > 127
    BUS_OFF             // TEC > 255
};

// CAN FD transceiver delay compensation mode
enum class CANFDTDCMode {
    DISABLED,           // No delay compensation
    AUTO,               // Automatic delay measurement
    MANUAL              // Manual delay configuration
};

// Maximum payload size for CAN FD frames
constexpr size_t CANFD_MAX_PAYLOAD_SIZE = 64;

// CAN FD frame structure with 64 byte payload support
struct CANFDFrame {
    uint32_t id{0};                                     // CAN identifier (11 or 29 bits)
    std::array<uint8_t, CANFD_MAX_PAYLOAD_SIZE> data{}; // Data payload (0 to 64 bytes)
    uint8_t dlc{0};                                     // Data length code (0 to 15)
    CANFDFrameFormat format{CANFDFrameFormat::CANFD};   // Frame format
    CANFDFrameType type{CANFDFrameType::DATA};          // Frame type
    bool is_extended{false};                            // Extended frame format (29 bit ID)
    bool bit_rate_switch{false};                        // BRS flag (higher data rate)
    bool error_state_indicator{false};                  // ESI flag (transmitter error state)
    std::chrono::microseconds timestamp{0};             // Reception or transmission timestamp

    // Returns actual data length in bytes for the given DLC
    static constexpr uint8_t dlc_to_length(uint8_t dlc_code) {
        constexpr uint8_t dlc_map[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
        return dlc_code < 16 ? dlc_map[dlc_code] : 64;
    }

    // Returns DLC code for the given data length (rounds up)
    static constexpr uint8_t length_to_dlc(uint8_t length) {
        if (length <= 8) return length;
        if (length <= 12) return 9;
        if (length <= 16) return 10;
        if (length <= 20) return 11;
        if (length <= 24) return 12;
        if (length <= 32) return 13;
        if (length <= 48) return 14;
        return 15;
    }

    // Returns actual payload size in bytes
    uint8_t payload_size() const {
        return dlc_to_length(dlc);
    }
};

// CAN FD acceptance filter configuration
struct CANFDFilter {
    uint32_t id{0};                     // Filter ID
    uint32_t mask{0xFFFFFFFF};          // Filter mask (1 = must match, 0 = don't care)
    bool accept_extended{true};         // Accept extended (29 bit) frames
    bool accept_standard{true};         // Accept standard (11 bit) frames
    bool accept_classic{true};          // Accept classic CAN frames
    bool accept_fd{true};               // Accept CAN FD frames
    bool accept_fd_brs{true};           // Accept CAN FD with BRS frames
    uint8_t priority{0};                // Filter priority (lower = higher priority)
};

// CAN FD bit timing parameters for nominal phase (arbitration)
struct CANFDNominalBitTiming {
    uint16_t prescaler{1};              // Baud rate prescaler (1 to 1024)
    uint8_t time_seg1{13};              // Time segment 1 in time quanta (1 to 256)
    uint8_t time_seg2{2};               // Time segment 2 in time quanta (1 to 128)
    uint8_t sync_jump_width{1};         // Resynchronization jump width (1 to 128)
    uint8_t sample_point_percent{75};   // Sample point as percentage (50 to 90)
};

// CAN FD bit timing parameters for data phase (with BRS)
struct CANFDDataBitTiming {
    uint16_t prescaler{1};              // Baud rate prescaler (1 to 1024)
    uint8_t time_seg1{5};               // Time segment 1 in time quanta (1 to 32)
    uint8_t time_seg2{2};               // Time segment 2 in time quanta (1 to 16)
    uint8_t sync_jump_width{1};         // Resynchronization jump width (1 to 16)
    uint8_t sample_point_percent{75};   // Sample point as percentage (50 to 90)
};

// Transmitter Delay Compensation settings
struct CANFDDelayCompensation {
    CANFDTDCMode mode{CANFDTDCMode::AUTO};  // Delay compensation mode
    uint8_t offset{0};                       // TDC offset in time quanta (0 to 127)
    uint8_t filter_window{0};                // TDC filter window (0 to 127)
};

// CAN FD bus configuration
struct CANFDConfig {
    CANFDNominalBitRate nominal_rate{CANFDNominalBitRate::RATE_500KBPS};
    CANFDDataBitRate data_rate{CANFDDataBitRate::RATE_2MBPS};
    CANFDNominalBitTiming nominal_timing{};
    CANFDDataBitTiming data_timing{};
    CANFDDelayCompensation delay_compensation{};
    CANFDOperatingMode operating_mode{CANFDOperatingMode::NORMAL};
    bool auto_retransmit{true};                         // Automatic retransmission on error
    bool auto_bus_off_recovery{true};                   // Automatic bus off recovery
    bool restricted_operation_mode{false};              // Restricted operation mode
    bool protocol_exception_handling{true};             // Protocol exception event handling
    bool transmit_pause{false};                         // Pause between transmissions
    uint8_t transmit_fifo_size{32};                     // TX FIFO size (number of frames)
    uint8_t receive_fifo0_size{64};                     // RX FIFO 0 size
    uint8_t receive_fifo1_size{64};                     // RX FIFO 1 size
    std::vector<CANFDFilter> filters{};                 // Acceptance filters
};

// CAN FD bus statistics
struct CANFDStatistics {
    uint64_t classic_frames_transmitted{0};             // Classic CAN frames sent
    uint64_t classic_frames_received{0};                // Classic CAN frames received
    uint64_t fd_frames_transmitted{0};                  // CAN FD frames sent
    uint64_t fd_frames_received{0};                     // CAN FD frames received
    uint64_t fd_brs_frames_transmitted{0};              // CAN FD BRS frames sent
    uint64_t fd_brs_frames_received{0};                 // CAN FD BRS frames received
    uint64_t transmit_errors{0};                        // Transmission errors
    uint64_t receive_errors{0};                         // Reception errors
    uint64_t stuff_errors{0};                           // Bit stuffing errors
    uint64_t form_errors{0};                            // Form errors
    uint64_t ack_errors{0};                             // Acknowledgement errors
    uint64_t crc_errors{0};                             // CRC errors
    uint64_t bit_errors{0};                             // Bit errors (dominant/recessive)
    uint64_t protocol_exceptions{0};                    // Protocol exception events
    uint64_t arbitration_lost{0};                       // Arbitration lost events
    uint64_t overrun_errors{0};                         // Receive overrun errors
    uint64_t bus_off_events{0};                         // Bus off entry events
    uint8_t transmit_error_counter{0};                  // TEC (0 to 255)
    uint8_t receive_error_counter{0};                   // REC (0 to 255)
    CANFDErrorState error_state{CANFDErrorState::ERROR_ACTIVE};
    std::chrono::microseconds last_transmission{0};
    std::chrono::microseconds last_reception{0};
};

// CAN FD message buffer configuration (for hardware FIFO/mailbox setup)
struct CANFDMessageBuffer {
    uint8_t buffer_id{0};                               // Buffer identifier
    uint32_t filter_id{0};                              // Associated filter ID
    uint8_t priority{0};                                // Transmission priority
    bool enabled{true};                                 // Buffer enabled
    bool is_transmit{false};                            // true = TX buffer, false = RX buffer
    CANFDFrameFormat accepted_format{CANFDFrameFormat::CANFD_BRS};
};

// CAN FD hardware abstraction layer interface
class CANFDHAL : public HALBase {
public:
    CANFDHAL() : HALBase(HardwareType::COMMUNICATION_INTERFACE) {}
    virtual ~CANFDHAL() = default;

    // Configuration and initialization
    virtual HALStatus configure(const CANFDConfig& config) = 0;
    virtual CANFDConfig get_configuration() const = 0;
    virtual HALStatus set_operating_mode(CANFDOperatingMode mode) = 0;
    virtual CANFDOperatingMode get_operating_mode() const = 0;

    // Bit timing configuration
    virtual HALStatus configure_nominal_timing(const CANFDNominalBitTiming& timing) = 0;
    virtual HALStatus configure_data_timing(const CANFDDataBitTiming& timing) = 0;
    virtual CANFDNominalBitTiming get_nominal_timing() const = 0;
    virtual CANFDDataBitTiming get_data_timing() const = 0;

    // Delay compensation
    virtual HALStatus configure_delay_compensation(const CANFDDelayCompensation& tdc) = 0;
    virtual CANFDDelayCompensation get_delay_compensation() const = 0;
    virtual int8_t measure_transceiver_delay() = 0;

    // Bus control
    virtual HALStatus start_bus() = 0;
    virtual HALStatus stop_bus() = 0;
    virtual bool is_bus_active() const = 0;
    virtual HALStatus reset_bus() = 0;
    virtual CANFDErrorState get_error_state() const = 0;

    // Frame transmission
    virtual HALStatus send_frame(const CANFDFrame& frame) = 0;
    virtual HALStatus send_frame_with_priority(const CANFDFrame& frame, uint8_t priority) = 0;
    virtual HALStatus abort_transmission(uint8_t buffer_id) = 0;
    virtual uint8_t get_transmit_fifo_free_level() const = 0;

    // Frame reception
    virtual std::optional<CANFDFrame> receive_frame(std::chrono::microseconds timeout) = 0;
    virtual std::optional<CANFDFrame> receive_frame_from_fifo(uint8_t fifo_id,
                                                              std::chrono::microseconds timeout) = 0;
    virtual uint8_t get_receive_fifo_fill_level(uint8_t fifo_id) const = 0;

    // Classic CAN compatibility
    virtual HALStatus send_classic_frame(uint32_t id, const uint8_t* data, uint8_t length,
                                         bool extended = false) = 0;
    virtual std::optional<CANFDFrame> receive_classic_frame(std::chrono::microseconds timeout) = 0;

    // Filter management
    virtual HALStatus add_filter(const CANFDFilter& filter) = 0;
    virtual HALStatus remove_filter(uint32_t filter_id) = 0;
    virtual HALStatus configure_filter(uint8_t filter_index, const CANFDFilter& filter) = 0;
    virtual HALStatus clear_filters() = 0;
    virtual std::vector<CANFDFilter> get_filters() const = 0;

    // Message buffer management
    virtual HALStatus configure_message_buffer(const CANFDMessageBuffer& buffer) = 0;
    virtual std::optional<CANFDMessageBuffer> get_message_buffer_config(uint8_t buffer_id) const = 0;
    virtual uint8_t get_available_message_buffers() const = 0;

    // Statistics and diagnostics
    virtual CANFDStatistics get_statistics() const = 0;
    virtual HALStatus reset_statistics() = 0;
    virtual uint8_t get_bus_load_percent() const = 0;
    virtual uint8_t get_transmit_error_counter() const = 0;
    virtual uint8_t get_receive_error_counter() const = 0;

    // Callback registration
    using FrameCallback = std::function<void(const CANFDFrame&)>;
    using ErrorCallback = std::function<void(CANFDErrorState, const std::string&)>;
    using BusOffCallback = std::function<void(bool recovered)>;
    using ProtocolExceptionCallback = std::function<void(uint8_t error_code)>;

    virtual HALStatus register_frame_callback(FrameCallback callback) = 0;
    virtual HALStatus register_fd_frame_callback(FrameCallback callback) = 0;
    virtual HALStatus unregister_frame_callbacks() = 0;
    virtual HALStatus register_error_callback(ErrorCallback callback) = 0;
    virtual HALStatus unregister_error_callback() = 0;
    virtual HALStatus register_bus_off_callback(BusOffCallback callback) = 0;
    virtual HALStatus unregister_bus_off_callback() = 0;
    virtual HALStatus register_protocol_exception_callback(ProtocolExceptionCallback callback) = 0;
    virtual HALStatus unregister_protocol_exception_callback() = 0;

    // Built in tests per DO-178C requirements (SR-SIF-04)
    virtual HALStatus run_power_on_self_test() = 0;
    virtual HALStatus run_loopback_test() = 0;
    virtual HALStatus run_bus_integrity_test() = 0;
    virtual HALStatus run_brs_timing_test() = 0;
    virtual HALStatus run_protocol_conformance_test() = 0;

    // Error injection for verification testing per VR-SIF-01
    virtual HALStatus inject_stuff_error(bool enable) = 0;
    virtual HALStatus inject_form_error(bool enable) = 0;
    virtual HALStatus inject_ack_error(bool enable) = 0;
    virtual HALStatus inject_crc_error(bool enable) = 0;
    virtual HALStatus inject_bit_error(bool enable) = 0;
    virtual HALStatus inject_protocol_exception(bool enable) = 0;

    // Configuration persistence
    virtual std::string export_configuration() const = 0;
    virtual HALStatus import_configuration(const std::string& config) = 0;
};

// Factory functions for CAN FD HAL instances
std::unique_ptr<CANFDHAL> create_canfd_hal(const std::string& device_path);
std::unique_ptr<CANFDHAL> create_canfd_simulation_hal();

// Utility functions
inline constexpr const char* canfd_frame_format_to_string(CANFDFrameFormat format) {
    switch (format) {
        case CANFDFrameFormat::CLASSIC_CAN: return "CLASSIC_CAN";
        case CANFDFrameFormat::CANFD: return "CANFD";
        case CANFDFrameFormat::CANFD_BRS: return "CANFD_BRS";
        default: return "UNKNOWN";
    }
}

inline constexpr const char* canfd_error_state_to_string(CANFDErrorState state) {
    switch (state) {
        case CANFDErrorState::ERROR_ACTIVE: return "ERROR_ACTIVE";
        case CANFDErrorState::ERROR_PASSIVE: return "ERROR_PASSIVE";
        case CANFDErrorState::BUS_OFF: return "BUS_OFF";
        default: return "UNKNOWN";
    }
}

inline constexpr const char* canfd_operating_mode_to_string(CANFDOperatingMode mode) {
    switch (mode) {
        case CANFDOperatingMode::NORMAL: return "NORMAL";
        case CANFDOperatingMode::LISTEN_ONLY: return "LISTEN_ONLY";
        case CANFDOperatingMode::LOOPBACK_INTERNAL: return "LOOPBACK_INTERNAL";
        case CANFDOperatingMode::LOOPBACK_EXTERNAL: return "LOOPBACK_EXTERNAL";
        case CANFDOperatingMode::CONFIGURATION: return "CONFIGURATION";
        default: return "UNKNOWN";
    }
}

inline constexpr uint32_t canfd_nominal_rate_to_bps(CANFDNominalBitRate rate) {
    return static_cast<uint32_t>(rate);
}

inline constexpr uint32_t canfd_data_rate_to_bps(CANFDDataBitRate rate) {
    return static_cast<uint32_t>(rate);
}

}  // namespace hal
}  // namespace autopilot
