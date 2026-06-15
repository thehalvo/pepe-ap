#ifndef ARINC664_DISPLAY_DRIVER_H
#define ARINC664_DISPLAY_DRIVER_H

#include "ap_types.h"
#include "cockpit_display_status_interface.h"
#include "hal/afdx_hal_interface.h"
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace ap {

/**
 * @brief ARINC 664 Virtual Link identifiers for display communication
 *
 * Per ARINC 664 Part 7, Virtual Links provide deterministic network paths
 * for display data transmission with guaranteed bandwidth allocation.
 */
struct DisplayVirtualLinkConfig {
    uint16_t pfd_status_vl_id = 1001;        // PFD status data Virtual Link
    uint16_t pfd_graphics_vl_id = 1002;      // PFD graphics commands Virtual Link
    uint16_t nd_status_vl_id = 1003;         // ND status data Virtual Link
    uint16_t nd_graphics_vl_id = 1004;       // ND graphics commands Virtual Link
    uint16_t mode_annunciation_vl_id = 1005; // Mode annunciation Virtual Link
    uint16_t warning_vl_id = 1006;           // Warning/caution Virtual Link
    uint16_t fcc_health_vl_id = 1007;        // FCC health status Virtual Link

    uint32_t bag_interval_us = 8000;         // Bandwidth Allocation Gap (8ms for 10Hz)
    uint16_t max_frame_size = 1471;          // Maximum UDP payload per ARINC 664
    uint16_t max_skew_us = 500;              // Maximum allowed jitter
    bool redundancy_enabled = true;           // Enable A/B network redundancy
};

/**
 * @brief ARINC 664 port identifiers for display communication
 */
struct DisplayPortConfig {
    uint16_t pfd_tx_port = 5001;             // PFD transmit port
    uint16_t pfd_rx_port = 5002;             // PFD receive port (acknowledgments)
    uint16_t nd_tx_port = 5003;              // ND transmit port
    uint16_t nd_rx_port = 5004;              // ND receive port (acknowledgments)
    uint16_t annunciation_tx_port = 5005;    // Mode annunciation transmit port
    uint16_t warning_tx_port = 5006;         // Warning transmit port
    uint16_t health_tx_port = 5007;          // Health status transmit port

    uint32_t refresh_period_us = 100000;     // 100ms (10Hz) refresh period
    uint16_t queue_depth = 4;                // Message queue depth for reliability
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
    ND_AIRCRAFT_POSITION = 0x10,       // Lat, lon, heading, track
    ND_FLIGHT_PLAN = 0x11,             // Active waypoints, route
    ND_TRAFFIC = 0x12,                 // TCAS traffic targets
    ND_WEATHER = 0x13,                 // Weather radar data
    ND_TERRAIN = 0x14,                 // Terrain display data
    ND_NAVIGATION_AIDS = 0x15,         // VORs, NDBs, airports
    MODE_ANNUNCIATION = 0x20,          // Mode engagement/disengagement
    WARNING_ALERT = 0x30,              // Warning/caution alerts
    SYSTEM_HEALTH = 0x40,              // FCC health status
    DISPLAY_SYNC = 0xF0,               // Display synchronization
    HEARTBEAT = 0xFF                   // Heartbeat for connection monitoring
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
    uint8_t reserved[2];
};

/**
 * @brief Mode annunciation payload for PR-AFDM-03 compliance
 */
struct ModeAnnunciationPayload {
    uint8_t mode;                      // AutopilotMode value
    uint8_t previous_mode;             // Previous mode for transition tracking
    uint8_t transition_type;           // 0=engage, 1=disengage, 2=arm, 3=disarm
    uint8_t priority;                  // Annunciation priority
    uint32_t request_timestamp_ms;     // When mode change was requested
    uint32_t display_timestamp_ms;     // When annunciation should appear
    char display_text[16];             // Text to display (null terminated)
    uint8_t requires_acknowledgment;   // Requires pilot acknowledgment
    uint8_t sequence_number;           // For ordering multiple annunciations
    uint8_t reserved[2];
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
    // Transmission statistics
    std::atomic<uint64_t> total_messages_sent{0};
    std::atomic<uint64_t> total_bytes_sent{0};
    std::atomic<uint64_t> failed_transmissions{0};
    std::atomic<uint64_t> sequence_errors{0};
    std::atomic<uint64_t> crc_errors{0};

    // Timing statistics
    std::atomic<double> average_transmission_time_us{0.0};
    std::atomic<double> max_transmission_time_us{0.0};
    std::atomic<double> average_jitter_us{0.0};
    std::atomic<double> max_jitter_us{0.0};

    // Rate compliance (IR-FCC-04)
    std::atomic<double> actual_update_rate_hz{0.0};
    std::atomic<bool> rate_compliant{true};

    // Annunciation timing compliance (PR-AFDM-03)
    std::atomic<uint64_t> annunciations_within_limit{0};
    std::atomic<uint64_t> annunciations_exceeded_limit{0};
    std::atomic<bool> annunciation_timing_compliant{true};

    // Network health
    std::atomic<bool> network_a_healthy{true};
    std::atomic<bool> network_b_healthy{true};
    std::atomic<uint64_t> redundancy_switchovers{0};

    void reset();
    double getTransmissionSuccessRate() const;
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
                                        bool requires_ack);

    /**
     * @brief Transmit warning or caution alert
     * @param alert_type Type of alert (stall, overspeed, etc.)
     * @param severity Alert severity
     * @param message Alert message text
     * @return Status code indicating success or failure
     */
    StatusCode transmitWarningAlert(uint8_t alert_type,
                                    uint8_t severity,
                                    const std::string& message);

    /**
     * @brief Send heartbeat to displays
     * @return Status code indicating success or failure
     */
    StatusCode sendHeartbeat();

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
     * @brief Calculate CRC-16 for message integrity
     * @param data Data buffer
     * @param length Data length
     * @return CRC-16 value
     */
    static uint16_t calculateCRC16(const uint8_t* data, size_t length);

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

    // Threading
    std::unique_ptr<std::thread> service_thread_;
    mutable std::mutex transmit_mutex_;

    // Sequence tracking
    std::atomic<uint32_t> sequence_number_{0};

    // Performance metrics
    mutable ARINC664DisplayMetrics metrics_;
    TimePoint last_transmission_time_;
    TimePoint last_heartbeat_time_;

    // Callbacks
    mutable std::mutex callback_mutex_;
    std::unordered_map<int, std::function<void(DisplayMessageType, bool)>> callbacks_;
    int next_callback_id_ = 1;

    // Annunciation timing tracking
    struct PendingAnnunciation {
        AutopilotMode mode;
        TimePoint request_time;
        bool transmitted;
    };
    std::vector<PendingAnnunciation> pending_annunciations_;
    mutable std::mutex annunciation_mutex_;

    // Constants
    static constexpr double MIN_REQUIRED_RATE_HZ = 10.0;
    static constexpr std::chrono::milliseconds MAX_STATUS_UPDATE_INTERVAL{100};  // 10 Hz minimum per IR-FCC-04
    static constexpr std::chrono::milliseconds MAX_ANNUNCIATION_LATENCY{500};
    static constexpr uint16_t SOURCE_ID = 0x0001;  // FCC source identifier
    static constexpr uint8_t PROTOCOL_VERSION = 1;
};

/**
 * @brief Factory function to create ARINC 664 display driver
 * @return Unique pointer to driver instance
 */
std::unique_ptr<ARINC664DisplayDriver> createARINC664DisplayDriver();

} // namespace ap

// Forward declarations for pilot_interfaces types
namespace pilot_interfaces {
struct PFDData;
struct NDDisplayData;
} // namespace pilot_interfaces

#endif // ARINC664_DISPLAY_DRIVER_H
