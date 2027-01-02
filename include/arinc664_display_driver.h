#ifndef ARINC664_DISPLAY_DRIVER_H
#define ARINC664_DISPLAY_DRIVER_H

#include "ap_types.h"
#include "cockpit_display_status_interface.h"
#include "hal/afdx_hal_interface.h"
#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace pilot_interfaces {
struct PFDData;
struct NDDisplayData;
}

namespace ap {

class AnnunciationDelivery;

/**
 * @brief ARINC 664 Virtual Link identifiers for display communication
 *
 * Per ARINC 664 Part 7, Virtual Links provide deterministic network paths
 * for display data transmission with guaranteed bandwidth allocation.
 */
struct DisplayVirtualLinkConfig {
    // Transmit Virtual Links (FCC to displays)
    uint16_t pfd_status_vl_id = 1001;        // PFD status data Virtual Link
    uint16_t pfd_graphics_vl_id = 1002;      // PFD graphics commands Virtual Link
    uint16_t nd_status_vl_id = 1003;         // ND status data Virtual Link
    uint16_t nd_graphics_vl_id = 1004;       // ND graphics commands Virtual Link
    uint16_t nd_mode_status_vl_id = 1008;    // ND autopilot modes Virtual Link
    uint16_t mode_annunciation_vl_id = 1005; // Mode annunciation Virtual Link
    uint16_t warning_vl_id = 1006;           // Warning/caution Virtual Link
    uint16_t fcc_health_vl_id = 1007;        // FCC health status Virtual Link

    // Receive Virtual Links (displays to FCC) per CR-HW-01
    uint16_t pfd_response_vl_id = 1101;      // PFD response/ack Virtual Link
    uint16_t nd_response_vl_id = 1102;       // ND response/ack Virtual Link
    uint16_t mcp_input_vl_id = 1103;         // Mode Control Panel input Virtual Link
    uint16_t display_status_vl_id = 1104;    // Display status report Virtual Link

    uint32_t bag_interval_us = 8000;         // Bandwidth Allocation Gap (8ms for 10Hz)
    uint16_t max_frame_size = 1471;          // Maximum UDP payload per ARINC 664
    uint16_t max_skew_us = 500;              // Maximum allowed jitter
    bool redundancy_enabled = true;           // Enable A/B network redundancy
};

/**
 * @brief ARINC 664 port identifiers for display communication
 */
struct DisplayPortConfig {
    // Transmit ports
    uint16_t pfd_tx_port = 5001;             // PFD transmit port
    uint16_t nd_tx_port = 5003;              // ND transmit port
    uint16_t nd_mode_status_tx_port = 5010;  // ND autopilot status transmit port
    uint16_t annunciation_tx_port = 5005;    // Mode annunciation transmit port
    uint16_t warning_tx_port = 5006;         // Warning transmit port
    uint16_t health_tx_port = 5007;          // Health status transmit port

    // Receive ports (CR-HW-01 deserialization support)
    uint16_t pfd_rx_port = 5002;             // PFD receive port (acknowledgments, status)
    uint16_t nd_rx_port = 5004;              // ND receive port (acknowledgments, status)
    uint16_t mcp_rx_port = 5008;             // MCP mode selection receive port
    uint16_t display_status_rx_port = 5009;  // Display health status receive port

    uint32_t refresh_period_us = 100000;     // 100ms (10Hz) refresh period
    uint16_t queue_depth = 4;                // Message queue depth for reliability
    uint16_t receive_queue_depth = 8;        // Receive queue depth for buffering
    std::chrono::microseconds receive_timeout{1000};  // Default receive timeout
};

/**
 * @brief Display message types transmitted via ARINC 664
 */
enum class DisplayMessageType : uint8_t {
    PFD_ATTITUDE_DATA = 0x01,          // Pitch, roll, heading, FPV
    PFD_AIRSPEED_DATA = 0x02,          // IAS, TAS, Mach, speed bugs
    PFD_ALTITUDE_DATA = 0x03,          // Pressure alt, radar alt, baro
    PFD_VERTICAL_SPEED = 0x04,         // Vertical speed, trend
    PFD_NAVIGATION_DATA = 0x05,        // ILS deviation, GS deviation
    PFD_AUTOPILOT_STATUS = 0x06,       // AP engaged, modes, armed modes
    PFD_WARNING_STATUS = 0x07,         // Stall, overspeed, bank warnings
    PFD_REFERENCE_SPEEDS = 0x08,       // V speeds, bugs
    PFD_FLIGHT_DIRECTOR_DATA = 0x09,
    ND_AIRCRAFT_POSITION = 0x10,       // Lat, lon, heading, track
    ND_FLIGHT_PLAN = 0x11,             // Active waypoints, route
    ND_TRAFFIC = 0x12,                 // TCAS traffic targets
    ND_WEATHER = 0x13,                 // Weather radar data
    ND_TERRAIN = 0x14,                 // Terrain display data
    ND_NAVIGATION_AIDS = 0x15,         // VORs, NDBs, airports
    ND_AUTOPILOT_STATUS = 0x16,        // Active and armed ND autopilot modes
    MODE_ANNUNCIATION = 0x20,          // Mode engagement/disengagement
    WARNING_ALERT = 0x30,              // Warning/caution alerts
    SYSTEM_HEALTH = 0x40,              // FCC health status
    DISPLAY_SYNC = 0xF0,               // Display synchronization
    HEARTBEAT = 0xFF,                  // Heartbeat for connection monitoring

    // Receive message types (from display units to FCC)
    DISPLAY_ACK = 0x80,                // Acknowledgment from display
    PILOT_INPUT = 0x81,                // Pilot control inputs via display
    MODE_SELECT_REQUEST = 0x82,        // Mode selection request from MCP
    WARNING_ACK = 0x83,                // Warning acknowledgment from crew
    DISPLAY_STATUS = 0x84,             // Display unit status report
    BRIGHTNESS_CONTROL = 0x85,         // Display brightness setting
    RANGE_SELECT = 0x86,               // ND range selection
    FORMAT_SELECT = 0x87               // ND format/mode selection
};

/**
 * @brief Display message header for ARINC 664 transmission
 *
 * Fixed 16 byte header for all display messages to ensure
 * deterministic parsing and timing compliance.
 */
struct DisplayMessageHeader {
    uint8_t message_type;              // DisplayMessageType
    uint8_t message_version;           // Protocol version (currently 1)
    uint16_t payload_length;           // Length of payload in bytes
    uint32_t sequence_number;          // Incrementing sequence for ordering
    uint32_t timestamp_ms;             // Timestamp in milliseconds
    uint16_t source_id;                // Source system identifier
    uint16_t crc16;                    // CRC-16 for integrity verification

    static constexpr size_t HEADER_SIZE = 16;
};

/**
 * @brief PFD attitude data payload
 */
struct PFDAttitudePayload {
    float pitch_deg;                   // Pitch angle in degrees
    float roll_deg;                    // Roll/bank angle in degrees
    float heading_mag_deg;             // Magnetic heading in degrees
    float track_true_deg;              // True track angle in degrees
    float flight_path_angle_deg;       // Flight path angle
    float drift_angle_deg;             // Drift angle
    uint8_t data_valid_flags;          // Bit flags for data validity
    uint8_t reserved[3];               // Padding for alignment
};

enum PFDFlightDirectorValidityFlags : uint8_t {
    PFD_FD_PITCH_VALID = 0x01,
    PFD_FD_ROLL_VALID = 0x02,
    PFD_FD_GUIDANCE_VALID = 0x04
};

struct PFDFlightDirectorPayload {
    float pitch_command_deg;
    float roll_command_deg;
    uint64_t mode_generation;
    uint32_t guidance_timestamp_ms;
    uint16_t guidance_age_ms;
    uint8_t active_mode;
    uint8_t validity_flags;
};

static_assert(sizeof(PFDFlightDirectorPayload) == 24U);

// The fifth airspeed field can expire independently of pitot data.
inline constexpr uint8_t PFD_AIRSPEED_AOA_VALID = 0x10;

/**
 * @brief PFD airspeed data payload
 */
struct PFDAirspeedPayload {
    float indicated_airspeed_kts;      // Indicated airspeed in knots
    float true_airspeed_kts;           // True airspeed in knots
    float mach_number;                 // Mach number
    float speed_trend_kts_per_min;     // Speed trend in knots per minute
    float angle_of_attack_deg;         // Angle of attack in degrees
    uint16_t selected_speed_kts;       // Selected/bug speed
    uint16_t v1_kts;                   // V1 speed
    uint16_t vr_kts;                   // Rotate speed
    uint16_t v2_kts;                   // V2 speed
    uint16_t vref_kts;                 // Reference speed
    uint16_t vmo_kts;                  // Maximum operating speed
    uint8_t data_valid_flags;
    uint8_t reserved;
};

/**
 * @brief PFD altitude data payload
 */
struct PFDAltitudePayload {
    float pressure_altitude_ft;        // Pressure altitude in feet
    float radar_altitude_ft;           // Radar altitude in feet AGL
    float vertical_speed_fpm;          // Vertical speed in feet per minute
    float altitude_trend_fpm;          // Altitude trend
    float baro_setting_inhg;           // Barometric setting in inHg
    uint32_t selected_altitude_ft;     // Selected/bug altitude
    int16_t selected_vs_fpm;           // Selected vertical speed
    uint8_t data_valid_flags;
    uint8_t reserved;
};

/**
 * @brief PFD autopilot status payload
 */
struct PFDAutopilotStatusPayload {
    uint8_t ap_engaged;                // Autopilot engaged flag
    uint8_t fd_active;                 // Flight director active flag
    uint8_t at_armed;                  // Autothrottle armed flag
    uint8_t at_engaged;                // Autothrottle engaged flag
    uint8_t lateral_mode;              // Active lateral mode (AutopilotMode)
    uint8_t vertical_mode;             // Active vertical mode
    uint8_t armed_lateral_mode;        // Armed lateral mode
    uint8_t armed_vertical_mode;       // Armed vertical mode
    uint8_t channel_status;            // Single/dual channel operation
    uint8_t envelope_protection;       // Envelope protection active
    uint8_t stall_warning;             // Stall warning active
    uint8_t overspeed_warning;         // Overspeed warning active
    uint16_t mode_integrity_code;      // CRC for mode status integrity (SR-AFDM-05)
    uint8_t mode_status_valid;         // A confirmed disengagement has valid empty modes
    uint8_t reserved;
};

/** ND uses the same status layout as PFD for mode and integrity consistency. */
using NDAutopilotStatusPayload = PFDAutopilotStatusPayload;
static_assert(sizeof(NDAutopilotStatusPayload) == 16U);

/**
 * @brief Mode annunciation payload for PR-AFDM-03 compliance
 */
struct ModeAnnunciationPayload {
    uint8_t mode;                      // AutopilotMode value
    uint8_t previous_mode;             // Previous mode for transition tracking
    uint8_t transition_type;           // 0=engage, 1=disengage, 2=arm, 3=disarm
    uint8_t priority;                  // Annunciation priority
    uint32_t request_timestamp_ms;     // When mode change was requested
    uint32_t display_timestamp_ms;     // Zero until presentation is known
    char display_text[16];             // Text to display (null terminated)
    uint8_t requires_acknowledgment;   // Requires pilot acknowledgment
    uint8_t sequence_number;           // For ordering multiple annunciations
    uint8_t reserved[2];
};

/**
 * @brief Display acknowledgment payload (received from display units)
 */
struct DisplayAckPayload {
    uint8_t ack_type;                  // Type of acknowledgment
    uint8_t acked_message_type;        // Type of message being acknowledged
    uint32_t acked_sequence_number;    // Sequence number being acknowledged
    uint32_t ack_timestamp_ms;         // When acknowledgment was generated
    uint8_t display_id;                // Which display sent the ack (0=PFD, 1=ND)
    uint8_t status;                    // 0=success, other=error code
    uint8_t reserved[2];
};

enum class DisplayAckType : uint8_t {
    MESSAGE_RECEIVED = 1,
    // The PFD emits this only after presentation, using the full frame sequence.
    PRESENTATION_COMPLETE = 2
};

/**
 * @brief Pilot input payload (received via display touch or controls)
 */
struct PilotInputPayload {
    uint8_t input_type;                // Type of input (touch, knob, button)
    uint8_t input_source;              // Which display or control panel
    uint16_t input_code;               // Input identifier
    int32_t input_value;               // Input value (knob position, selection, etc.)
    uint32_t timestamp_ms;             // When input occurred
    uint8_t modifier_flags;            // Shift/alt/etc modifier state
    uint8_t reserved[3];
};

/**
 * @brief Input types used by the display input protocol
 */
enum class PilotInputType : uint8_t {
    TOUCH = 1,
    KNOB = 2,
    CONTROL_AXIS = 3
};

/**
 * @brief Control axis identifiers carried in PilotInputPayload
 *
 * Control values use an integer scale of 1000 units per normalized command.
 * Elevator, aileron, and rudder use the range -1000 through 1000. Throttle
 * uses the range 0 through 1000.
 */
enum class PilotControlAxisCode : uint16_t {
    ELEVATOR = 0x0101,
    AILERON = 0x0102,
    RUDDER = 0x0103,
    THROTTLE = 0x0104
};

/**
 * @brief Mode selection request payload (from Mode Control Panel)
 */
struct ModeSelectRequestPayload {
    uint8_t requested_mode;            // Requested autopilot mode
    uint8_t target_type;               // 0=lateral, 1=vertical, 2=both
    uint8_t action;                    // 0=engage, 1=disengage, 2=arm, 3=disarm
    uint8_t priority;                  // Request priority
    uint32_t target_altitude_ft;       // For altitude modes
    uint16_t target_heading_deg;       // For heading modes
    int16_t target_vs_fpm;             // For vertical speed modes
    uint16_t target_speed_kts;         // For speed modes
    uint32_t timestamp_ms;             // Request timestamp
    uint8_t reserved[2];
};

/**
 * @brief Warning acknowledgment payload (from crew)
 */
struct WarningAckPayload {
    uint8_t warning_type;              // Type of warning being acknowledged
    uint8_t ack_action;                // 0=acknowledge, 1=inhibit, 2=cancel
    uint32_t warning_timestamp_ms;     // Original warning timestamp
    uint32_t ack_timestamp_ms;         // When acknowledgment occurred
    char warning_text[16];             // Warning text being acknowledged
    uint8_t pilot_id;                  // Which crew member acknowledged
    uint8_t reserved[3];
};

/**
 * @brief Display unit status payload (display health report)
 */
struct DisplayStatusPayload {
    uint8_t display_id;                // Display identifier (0=PFD, 1=ND, etc.)
    uint8_t hardware_status;           // Hardware health status
    uint8_t rendering_status;          // Rendering pipeline status
    uint8_t communication_status;      // Communication link status
    float temperature_c;               // Display temperature in Celsius
    uint8_t brightness_level;          // Current brightness (0 to 100)
    uint8_t active_format;             // Currently active display format
    uint32_t uptime_sec;               // Display uptime in seconds
    uint32_t error_count;              // Accumulated error count
    uint16_t last_error_code;          // Most recent error code
    uint8_t reserved[2];
};

/**
 * @brief Brightness control payload
 */
struct BrightnessControlPayload {
    uint8_t display_id;                // Target display
    uint8_t brightness_level;          // Requested brightness (0 to 100)
    uint8_t auto_adjust_enabled;       // Automatic brightness adjustment
    uint8_t reserved;
    uint32_t timestamp_ms;
};

/**
 * @brief ND range selection payload
 */
struct RangeSelectPayload {
    uint8_t display_id;                // Target display
    uint8_t range_setting;             // Range enum value
    uint16_t range_nm;                 // Range in nautical miles
    uint32_t timestamp_ms;
};

/**
 * @brief ND format selection payload
 */
struct FormatSelectPayload {
    uint8_t display_id;                // Target display
    uint8_t format;                    // Format enum (ARC, ROSE, MAP, PLAN)
    uint8_t overlay_flags;             // Weather, terrain, traffic overlays
    uint8_t reserved;
    uint32_t timestamp_ms;
};

/**
 * @brief Received message container with parsed data
 */
struct ReceivedDisplayMessage {
    DisplayMessageHeader header;
    DisplayMessageType type;
    TimePoint reception_time;
    bool crc_valid;
    bool sequence_valid;
    uint16_t source_display_id;
    uint16_t receive_port_id{0};

    union {
        DisplayAckPayload ack;
        PilotInputPayload pilot_input;
        ModeSelectRequestPayload mode_select;
        WarningAckPayload warning_ack;
        DisplayStatusPayload display_status;
        BrightnessControlPayload brightness;
        RangeSelectPayload range_select;
        FormatSelectPayload format_select;
    } payload;

    std::vector<uint8_t> raw_payload;
};

/**
 * @brief Display driver configuration
 */
struct ARINC664DisplayConfig {
    DisplayVirtualLinkConfig vl_config;
    DisplayPortConfig port_config;

    // Timing requirements per IR-FCC-04 and PR-AFDM-03
    std::chrono::milliseconds status_update_interval{100};     // 10 Hz minimum
    std::chrono::milliseconds annunciation_max_latency{500};   // 0.5s per PR-AFDM-03
    std::chrono::milliseconds graphics_update_interval{33};    // 30 Hz for graphics
    std::chrono::milliseconds heartbeat_interval{1000};        // 1 Hz heartbeat

    // Performance monitoring
    bool enable_performance_monitoring = true;
    double max_missed_update_rate = 0.001;                     // 0.1% maximum

    // End system configuration
    std::string end_system_name{"FCC_DISPLAY_ES"};
    std::array<uint8_t, 6> mac_address_a{0x02, 0x00, 0x00, 0x00, 0x01, 0x01};
    std::array<uint8_t, 6> mac_address_b{0x02, 0x00, 0x00, 0x00, 0x01, 0x02};
    std::string ip_address{"10.0.1.1"};

    // Integrity checking per DO-178C
    bool enable_crc_validation = true;
    bool enable_sequence_checking = true;
    uint16_t max_sequence_gap = 3;                             // Max allowed sequence gap
};

/**
 * @brief Performance metrics for ARINC 664 display communication
 */
struct ARINC664DisplayMetrics {
    ARINC664DisplayMetrics() = default;

    ARINC664DisplayMetrics(const ARINC664DisplayMetrics& other) {
        *this = other;
    }

    ARINC664DisplayMetrics& operator=(const ARINC664DisplayMetrics& other) {
        total_messages_sent.store(other.total_messages_sent.load());
        total_bytes_sent.store(other.total_bytes_sent.load());
        failed_transmissions.store(other.failed_transmissions.load());
        sequence_errors.store(other.sequence_errors.load());
        crc_errors.store(other.crc_errors.load());
        total_messages_received.store(other.total_messages_received.load());
        total_bytes_received.store(other.total_bytes_received.load());
        failed_receptions.store(other.failed_receptions.load());
        receive_crc_errors.store(other.receive_crc_errors.load());
        receive_sequence_errors.store(other.receive_sequence_errors.load());
        receive_parse_errors.store(other.receive_parse_errors.load());
        receive_timeout_count.store(other.receive_timeout_count.load());
        display_acks_received.store(other.display_acks_received.load());
        pilot_inputs_received.store(other.pilot_inputs_received.load());
        mode_select_requests_received.store(other.mode_select_requests_received.load());
        warning_acks_received.store(other.warning_acks_received.load());
        display_status_reports_received.store(other.display_status_reports_received.load());
        average_transmission_time_us.store(other.average_transmission_time_us.load());
        max_transmission_time_us.store(other.max_transmission_time_us.load());
        average_jitter_us.store(other.average_jitter_us.load());
        max_jitter_us.store(other.max_jitter_us.load());
        average_reception_time_us.store(other.average_reception_time_us.load());
        max_reception_time_us.store(other.max_reception_time_us.load());
        average_receive_latency_us.store(other.average_receive_latency_us.load());
        max_receive_latency_us.store(other.max_receive_latency_us.load());
        actual_update_rate_hz.store(other.actual_update_rate_hz.load());
        rate_compliant.store(other.rate_compliant.load());
        pending_presentations.store(other.pending_presentations.load());
        annunciations_within_limit.store(other.annunciations_within_limit.load());
        annunciations_exceeded_limit.store(other.annunciations_exceeded_limit.load());
        annunciation_timing_compliant.store(other.annunciation_timing_compliant.load());
        network_a_healthy.store(other.network_a_healthy.load());
        network_b_healthy.store(other.network_b_healthy.load());
        redundancy_switchovers.store(other.redundancy_switchovers.load());
        pfd_connected.store(other.pfd_connected.load());
        nd_connected.store(other.nd_connected.load());
        pfd_heartbeats_received.store(other.pfd_heartbeats_received.load());
        nd_heartbeats_received.store(other.nd_heartbeats_received.load());
        connection_timeouts.store(other.connection_timeouts.load());
        return *this;
    }

    // Transmission statistics
    std::atomic<uint64_t> total_messages_sent{0};
    std::atomic<uint64_t> total_bytes_sent{0};
    std::atomic<uint64_t> failed_transmissions{0};
    std::atomic<uint64_t> sequence_errors{0};
    std::atomic<uint64_t> crc_errors{0};

    // Reception statistics (CR-HW-01 deserialization metrics)
    std::atomic<uint64_t> total_messages_received{0};
    std::atomic<uint64_t> total_bytes_received{0};
    std::atomic<uint64_t> failed_receptions{0};
    std::atomic<uint64_t> receive_crc_errors{0};
    std::atomic<uint64_t> receive_sequence_errors{0};
    std::atomic<uint64_t> receive_parse_errors{0};
    std::atomic<uint64_t> receive_timeout_count{0};

    // Per message type receive counters
    std::atomic<uint64_t> display_acks_received{0};
    std::atomic<uint64_t> pilot_inputs_received{0};
    std::atomic<uint64_t> mode_select_requests_received{0};
    std::atomic<uint64_t> warning_acks_received{0};
    std::atomic<uint64_t> display_status_reports_received{0};

    // Timing statistics
    std::atomic<double> average_transmission_time_us{0.0};
    std::atomic<double> max_transmission_time_us{0.0};
    std::atomic<double> average_jitter_us{0.0};
    std::atomic<double> max_jitter_us{0.0};

    // Reception timing statistics
    std::atomic<double> average_reception_time_us{0.0};
    std::atomic<double> max_reception_time_us{0.0};
    std::atomic<double> average_receive_latency_us{0.0};
    std::atomic<double> max_receive_latency_us{0.0};

    // Rate compliance (IR-FCC-04)
    std::atomic<double> actual_update_rate_hz{0.0};
    std::atomic<bool> rate_compliant{true};

    // Annunciation timing compliance (PR-AFDM-03)
    std::atomic<uint64_t> pending_presentations{0};
    std::atomic<uint64_t> annunciations_within_limit{0};
    std::atomic<uint64_t> annunciations_exceeded_limit{0};
    std::atomic<bool> annunciation_timing_compliant{true};

    // Network health
    std::atomic<bool> network_a_healthy{true};
    std::atomic<bool> network_b_healthy{true};
    std::atomic<uint64_t> redundancy_switchovers{0};

    // Display connection status
    std::atomic<bool> pfd_connected{false};
    std::atomic<bool> nd_connected{false};
    std::atomic<uint64_t> pfd_heartbeats_received{0};
    std::atomic<uint64_t> nd_heartbeats_received{0};
    std::atomic<uint64_t> connection_timeouts{0};

    void reset();
    double getTransmissionSuccessRate() const;
    double getReceptionSuccessRate() const;
    double getAnnunciationComplianceRate() const;
};

/**
 * @brief ARINC 664 based display driver for cockpit PFD/ND communication
 *
 * Implements requirement IR-AFDM-03: The system shall provide mode status
 * information to the Primary Flight Display (PFD) and Navigation Display (ND).
 *
 * This driver provides actual ARINC 664 (AFDX) network communication for
 * transmitting display data to cockpit displays, replacing the simulation
 * stubs in CockpitDisplayStatusInterface and ModeAnnunciationManager.
 *
 * Key compliance:
 * - IR-AFDM-03: Mode status to PFD/ND via ARINC 664
 * - IR-FCC-04: Status/health info at 10 Hz minimum
 * - PR-AFDM-03: Mode annunciation within 0.5s
 * - SR-AFDM-04: Mode changes annunciated within 0.5s
 * - SR-AFDM-05: Mode integrity verification
 *
 * DAL: B (hazardous failure condition)
 */
class ARINC664DisplayDriver {
public:
    ARINC664DisplayDriver();
    virtual ~ARINC664DisplayDriver();

    // Prevent copy and assignment
    ARINC664DisplayDriver(const ARINC664DisplayDriver&) = delete;
    ARINC664DisplayDriver& operator=(const ARINC664DisplayDriver&) = delete;

    /**
     * @brief Initialize the display driver with AFDX HAL
     * @param config Driver configuration
     * @param afdx_hal AFDX hardware abstraction layer
     * @return Status code indicating success or failure
     */
    StatusCode initialize(const ARINC664DisplayConfig& config,
                          std::shared_ptr<autopilot::hal::AFDXHAL> afdx_hal);

    /**
     * @brief Shutdown the display driver
     * @return Status code indicating success or failure
     */
    StatusCode shutdown();

    /**
     * @brief Check if driver is initialized
     * @return true if initialized
     */
    bool isInitialized() const { return initialized_.load(); }

    /**
     * @brief Start the display transmission service
     * @return Status code indicating success or failure
     */
    StatusCode start();

    /**
     * @brief Stop the display transmission service
     * @return Status code indicating success or failure
     */
    StatusCode stop();

    /**
     * @brief Check if service is running
     * @return true if running
     */
    bool isRunning() const { return running_.load(); }

    /**
     * @brief Transmit PFD display data via ARINC 664
     * @param pfd_data PFD display data structure
     * @return Status code indicating success or failure
     *
     * Requirement traced: IR-AFDM-03
     */
    StatusCode transmitPFDData(const pilot_interfaces::PFDData& pfd_data);

    /**
     * @brief Transmit ND display data via ARINC 664
     * @param nd_data ND display data structure
     * @return Status code indicating success or failure
     *
     * Requirement traced: IR-AFDM-03
     */
    StatusCode transmitNDData(const pilot_interfaces::NDDisplayData& nd_data);

    /**
     * @brief Transmit FCC status to displays (IR-FCC-04)
     * @param status Display status data from FCC
     * @return Status code indicating success or failure
     */
    StatusCode transmitFCCStatus(const DisplayStatusData& status);

    /**
     * @brief Transmit mode annunciation (PR-AFDM-03, SR-AFDM-04)
     * @param mode New autopilot mode
     * @param previous_mode Previous autopilot mode
     * @param transition_type Engagement, disengagement, arm, or disarm
     * @param display_text Text to display for annunciation
     * @param requires_ack Whether pilot acknowledgment is required
     * @return Status code indicating success or failure
     */
    StatusCode transmitModeAnnunciation(AutopilotMode mode,
                                        AutopilotMode previous_mode,
                                        uint8_t transition_type,
                                        const std::string& display_text,
                                        bool requires_ack,
                                        std::shared_ptr<AnnunciationDelivery> delivery = {});

    /**
     * @brief Transmit warning or caution alert
     * @param alert_type Type of alert (stall, overspeed, etc.)
     * @param severity Alert severity
     * @param message Alert message text
     * @return Status code indicating success or failure
     */
    StatusCode transmitWarningAlert(uint8_t alert_type,
                                    uint8_t severity,
                                    const std::string& message,
                                    bool active = true);

    /**
     * @brief Send heartbeat to displays
     * @return Status code indicating success or failure
     */
    StatusCode sendHeartbeat();

    // =========================================================================
    // Receive/Deserialization Methods (CR-HW-01 Compliance)
    // =========================================================================

    /**
     * @brief Poll for incoming messages on all receive ports
     * @param timeout Maximum time to wait for messages
     * @return Vector of received and parsed messages
     *
     * Polls PFD and ND receive ports for incoming data. Validates CRC,
     * checks sequence numbers, and parses payloads into structured data.
     */
    std::vector<ReceivedDisplayMessage> receiveMessages(
        std::chrono::milliseconds timeout = std::chrono::milliseconds(0));

    /**
     * @brief Receive and parse a single message from a specific port
     * @param port_id Port to receive from
     * @param timeout Maximum time to wait
     * @return Parsed message if available, nullopt otherwise
     */
    std::optional<ReceivedDisplayMessage> receiveMessage(
        uint16_t port_id,
        std::chrono::milliseconds timeout = std::chrono::milliseconds(0));

    /**
     * @brief Process a raw message buffer and deserialize into structured data
     * @param buffer Raw message bytes
     * @return Parsed message structure with validity flags
     */
    ReceivedDisplayMessage deserializeMessage(const std::vector<uint8_t>& buffer);

    /**
     * @brief Check if PFD display connection is active
     * @return true if receiving heartbeats from PFD
     */
    bool isPFDConnected() const;

    /**
     * @brief Check if ND display connection is active
     * @return true if receiving heartbeats from ND
     */
    bool isNDConnected() const;

    /**
     * @brief Get the last received display status for a display
     * @param display_id Display identifier (0=PFD, 1=ND)
     * @return Last received status, nullopt if none received
     */
    std::optional<DisplayStatusPayload> getDisplayStatus(uint8_t display_id) const;

    /**
     * @brief Register callback for received messages
     * @param callback Function to call when message is received
     * @return Callback ID for later removal
     */
    int registerReceiveCallback(
        std::function<void(const ReceivedDisplayMessage&)> callback);

    /**
     * @brief Unregister a receive callback
     * @param callback_id Callback ID
     * @return true if removed
     */
    bool unregisterReceiveCallback(int callback_id);

    /**
     * @brief Register callback for mode select requests from MCP
     * @param callback Function to call when mode request is received
     * @return Callback ID for later removal
     */
    int registerModeSelectCallback(
        std::function<void(const ModeSelectRequestPayload&)> callback);

    /**
     * @brief Unregister a mode select callback
     * @param callback_id Callback ID
     * @return true if removed
     */
    bool unregisterModeSelectCallback(int callback_id);

    static std::optional<AutopilotMode> decodeModeCode(uint8_t mode_code);

    /**
     * @brief Register callback for warning acknowledgments
     * @param callback Function to call when warning ack is received
     * @return Callback ID for later removal
     */
    int registerWarningAckCallback(
        std::function<void(const WarningAckPayload&)> callback);

    /**
     * @brief Unregister a warning ack callback
     * @param callback_id Callback ID
     * @return true if removed
     */
    bool unregisterWarningAckCallback(int callback_id);

    /**
     * @brief Enable or disable receive processing
     * @param enable true to enable receiving, false to disable
     */
    void setReceiveEnabled(bool enable);

    /**
     * @brief Check if receive processing is enabled
     * @return true if receiving is enabled
     */
    bool isReceiveEnabled() const { return receive_enabled_.load(); }

    /**
     * @brief Get performance metrics
     * @return Current metrics structure
     */
    ARINC664DisplayMetrics getMetrics() const;

    /**
     * @brief Check if 10 Hz update rate is compliant (IR-FCC-04)
     * @return true if compliant
     */
    bool isRateCompliant() const;

    /**
     * @brief Check if annunciation timing is compliant (PR-AFDM-03)
     * @return true if all annunciations within 0.5s limit
     */
    bool isAnnunciationTimingCompliant() const;

    /**
     * @brief Check overall driver health
     * @return true if healthy
     */
    bool isHealthy() const;

    /**
     * @brief Perform built-in test per DR-FCC-06
     * @return Status code indicating test result
     */
    StatusCode performBuiltInTest();

    /**
     * @brief Generate compliance report for certification
     * @return Compliance report string
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Register callback for transmission events
     * @param callback Callback function
     * @return Callback ID for later removal
     */
    int registerTransmissionCallback(
        std::function<void(DisplayMessageType, bool success)> callback);

    /**
     * @brief Unregister a transmission callback
     * @param callback_id Callback ID
     * @return true if removed
     */
    bool unregisterTransmissionCallback(int callback_id);

    /**
     * @brief Set the cockpit display status interface for integration
     * @param interface Status interface to integrate with
     */
    void setCockpitDisplayStatusInterface(
        std::shared_ptr<CockpitDisplayStatusInterface> interface);

private:
    static void applyFCCChannelStatus(PFDAutopilotStatusPayload& payload,
                                      const DisplayStatusData& status,
                                      bool status_is_authoritative,
                                      bool mode_status_confirmed);

    /**
     * @brief Configure AFDX end system and virtual links
     * @return Status code
     */
    StatusCode configureAFDXEndSystem();

    /**
     * @brief Create virtual links for display communication
     * @return Status code
     */
    StatusCode createVirtualLinks();

    /**
     * @brief Create ports for display communication
     * @return Status code
     */
    StatusCode createPorts();

    /**
     * @brief Service loop for periodic transmissions
     */
    void serviceLoop();

    std::vector<ReceivedDisplayMessage> pollReceiveMessages(
        std::chrono::milliseconds timeout);

    /**
     * @brief Encode message with header and CRC
     * @param type Message type
     * @param payload Payload data
     * @param payload_size Payload size in bytes
     * @param buffer Output buffer
     * @return Total message size
     */
    size_t encodeMessage(DisplayMessageType type,
                         const void* payload,
                         size_t payload_size,
                         std::vector<uint8_t>& buffer);

    /**
     * @brief Transmit raw message via AFDX
     * @param port_id Port to transmit on
     * @param buffer Message buffer
     * @return Status code
     */
    StatusCode transmitMessage(uint16_t port_id,
                               const std::vector<uint8_t>& buffer);

    /**
     * @brief Receive raw message from AFDX port
     * @param port_id Port to receive from
     * @param timeout Timeout duration
     * @return Raw message bytes or nullopt if no message
     */
    std::optional<std::vector<uint8_t>> receiveRawMessage(
        uint16_t port_id,
        std::chrono::microseconds timeout);

    /**
     * @brief Calculate CRC-16 for message integrity
     * @param data Data buffer
     * @param length Data length
     * @return CRC-16 value
     */
    static uint16_t calculateCRC16(const uint8_t* data, size_t length);

    /**
     * @brief Verify CRC-16 of received message
     * @param buffer Complete message buffer including header
     * @return true if CRC is valid
     */
    static bool verifyCRC16(const std::vector<uint8_t>& buffer);

    /**
     * @brief Parse message header from buffer
     * @param buffer Raw message buffer
     * @param header Output header structure
     * @return true if header parsed successfully
     */
    static bool parseHeader(const std::vector<uint8_t>& buffer,
                           DisplayMessageHeader& header);

    /**
     * @brief Decode display acknowledgment payload
     * @param buffer Payload buffer (after header)
     * @param payload Output payload structure
     * @return true if parsed successfully
     */
    static bool decodeDisplayAck(const uint8_t* buffer, size_t length,
                                DisplayAckPayload& payload);

    /**
     * @brief Decode pilot input payload
     * @param buffer Payload buffer
     * @param payload Output payload structure
     * @return true if parsed successfully
     */
    static bool decodePilotInput(const uint8_t* buffer, size_t length,
                                PilotInputPayload& payload);

    /**
     * @brief Decode mode select request payload
     * @param buffer Payload buffer
     * @param payload Output payload structure
     * @return true if parsed successfully
     */
    static bool decodeModeSelectRequest(const uint8_t* buffer, size_t length,
                                       ModeSelectRequestPayload& payload);

    /**
     * @brief Decode warning acknowledgment payload
     * @param buffer Payload buffer
     * @param payload Output payload structure
     * @return true if parsed successfully
     */
    static bool decodeWarningAck(const uint8_t* buffer, size_t length,
                                WarningAckPayload& payload);

    /**
     * @brief Decode display status payload
     * @param buffer Payload buffer
     * @param payload Output payload structure
     * @return true if parsed successfully
     */
    static bool decodeDisplayStatus(const uint8_t* buffer, size_t length,
                                   DisplayStatusPayload& payload);

    /**
     * @brief Decode brightness control payload
     * @param buffer Payload buffer
     * @param payload Output payload structure
     * @return true if parsed successfully
     */
    static bool decodeBrightnessControl(const uint8_t* buffer, size_t length,
                                       BrightnessControlPayload& payload);

    /**
     * @brief Decode range select payload
     * @param buffer Payload buffer
     * @param payload Output payload structure
     * @return true if parsed successfully
     */
    static bool decodeRangeSelect(const uint8_t* buffer, size_t length,
                                 RangeSelectPayload& payload);

    /**
     * @brief Decode format select payload
     * @param buffer Payload buffer
     * @param payload Output payload structure
     * @return true if parsed successfully
     */
    static bool decodeFormatSelect(const uint8_t* buffer, size_t length,
                                  FormatSelectPayload& payload);

    /**
     * @brief Update receive metrics after message processing
     * @param processing_time Time to process message
     * @param success Whether reception and parsing succeeded
     * @param msg_type Type of message received
     */
    void updateReceiveMetrics(std::chrono::microseconds processing_time,
                             bool success);

    /**
     * @brief Check sequence number continuity
     * @param source_id Source identifier
     * @param sequence_number Received sequence number
     * @return true if sequence is valid
     */
    bool checkSequenceNumber(uint16_t source_id, uint32_t sequence_number);

    /**
     * @brief Update display connection status based on received messages
     * @param display_id Display that sent the message
     */
    void updateDisplayConnectionStatus(uint8_t display_id);

    /**
     * @brief Notify receive callbacks
     * @param message Received and parsed message
     */
    void notifyReceiveCallbacks(const ReceivedDisplayMessage& message);

    /**
     * @brief Process mode select request and notify callbacks
     * @param request Mode select request payload
     */
    void processModeSelectRequest(const ModeSelectRequestPayload& request);

    /**
     * @brief Process warning acknowledgment and notify callbacks
     * @param ack Warning acknowledgment payload
     */
    void processWarningAck(const WarningAckPayload& ack);
    void processPresentationAcknowledgment(
        const ReceivedDisplayMessage& message);
    void expirePendingAnnunciations(TimePoint now);

    /**
     * @brief Create receive ports for display communication
     * @return Status code
     */
    StatusCode createReceivePorts();

    /**
     * @brief Update performance metrics after transmission
     * @param transmission_time Time taken for transmission
     * @param success Whether transmission succeeded
     */
    void updateMetrics(std::chrono::microseconds transmission_time, bool success);

    /**
     * @brief Notify registered callbacks
     * @param type Message type transmitted
     * @param success Whether transmission succeeded
     */
    void notifyCallbacks(DisplayMessageType type, bool success);

    /**
     * @brief Get current time in milliseconds
     * @return Current time in milliseconds
     */
    static uint32_t getCurrentTimeMs();

    /**
     * @brief Encode autopilot mode to uint8_t
     * @param mode Autopilot mode
     * @return Encoded mode value
     */
    static uint8_t encodeMode(AutopilotMode mode);

    // Configuration
    ARINC664DisplayConfig config_;

    // State
    std::atomic<bool> initialized_{false};
    std::atomic<bool> running_{false};
    std::atomic<bool> shutdown_requested_{false};

    // AFDX HAL
    std::shared_ptr<autopilot::hal::AFDXHAL> afdx_hal_;

    // CockpitDisplayStatusInterface integration
    std::shared_ptr<CockpitDisplayStatusInterface> status_interface_;
    std::atomic<bool> status_interface_required_{false};

    // Threading
    std::unique_ptr<std::thread> service_thread_;
    mutable std::mutex transmit_mutex_;

    // Sequence tracking
    std::atomic<uint32_t> sequence_number_{0};

    // Performance metrics
    mutable ARINC664DisplayMetrics metrics_;
    TimePoint last_transmission_time_;
    TimePoint last_heartbeat_time_;

    // Transmit callbacks
    mutable std::mutex callback_mutex_;
    std::unordered_map<int, std::function<void(DisplayMessageType, bool)>> callbacks_;
    int next_callback_id_ = 1;

    // Receive callbacks
    mutable std::mutex receive_callback_mutex_;
    std::unordered_map<int, std::function<void(const ReceivedDisplayMessage&)>> receive_callbacks_;
    std::unordered_map<int, std::function<void(const ModeSelectRequestPayload&)>> mode_select_callbacks_;
    std::unordered_map<int, std::function<void(const WarningAckPayload&)>> warning_ack_callbacks_;
    int next_receive_callback_id_ = 1;

    // Receive state
    std::atomic<bool> receive_enabled_{true};
    mutable std::mutex receive_mutex_;
    mutable std::mutex receive_poll_mutex_;
    std::deque<ReceivedDisplayMessage> pending_received_messages_;

    // Sequence number tracking for receive
    std::unordered_map<uint16_t, uint32_t> last_sequence_numbers_;
    mutable std::mutex sequence_mutex_;

    // Display connection tracking
    TimePoint last_pfd_heartbeat_;
    TimePoint last_nd_heartbeat_;
    mutable std::mutex connection_mutex_;
    static constexpr std::chrono::milliseconds DISPLAY_CONNECTION_TIMEOUT{3000};

    // Last received display status
    std::optional<DisplayStatusPayload> last_pfd_status_;
    std::optional<DisplayStatusPayload> last_nd_status_;
    mutable std::mutex display_status_mutex_;

    // Annunciation timing tracking
    struct PendingAnnunciation {
        TimePoint sent_at;
        std::shared_ptr<AnnunciationDelivery> delivery;
    };
    std::unordered_map<uint32_t, PendingAnnunciation> pending_annunciations_;
    mutable std::mutex annunciation_mutex_;

    // Constants
    static constexpr double MIN_REQUIRED_RATE_HZ = 10.0;
    static constexpr std::chrono::milliseconds MAX_STATUS_UPDATE_INTERVAL{100};  // 10 Hz minimum per IR-FCC-04
    static constexpr size_t MAX_PENDING_ANNUNCIATIONS = 128;
    static constexpr uint16_t SOURCE_ID = 0x0001;  // FCC source identifier
    static constexpr uint8_t PROTOCOL_VERSION = 1;
};

/**
 * @brief Factory function to create ARINC 664 display driver
 * @return Unique pointer to driver instance
 */
std::unique_ptr<ARINC664DisplayDriver> createARINC664DisplayDriver();

} // namespace ap

#endif // ARINC664_DISPLAY_DRIVER_H
