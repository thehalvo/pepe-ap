#ifndef COCKPIT_DISPLAY_STATUS_INTERFACE_H
#define COCKPIT_DISPLAY_STATUS_INTERFACE_H

#include "ap_types.h"
#include "arinc_429_interface.h"
#include "mode_status_integrity_validator.h"
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace ap {

/**
 * @brief ARINC 429 labels for cockpit display status transmission
 *
 * Labels 280-299 are reserved for FCC-to-display status communication
 * per IR-FCC-04 requirements.
 */
enum class DisplayStatusLabel : uint8_t {
    AP_ENGAGEMENT_STATUS = 280,   // Autopilot engagement and mode status
    ACTIVE_LATERAL_MODE = 281,    // Active lateral guidance mode
    ACTIVE_VERTICAL_MODE = 282,   // Active vertical guidance mode
    ARMED_MODES = 283,            // Armed autopilot modes
    TARGET_ALTITUDE = 284,        // Selected/target altitude
    TARGET_HEADING = 285,         // Selected/target heading
    TARGET_SPEED = 286,           // Selected/target airspeed
    FCC_HEALTH_STATUS = 287,      // FCC health and fault status
    SYSTEM_STATUS_WORD = 288,     // System status discrete word
    DISPLAY_SYNC_WORD = 289,      // Display synchronization timestamp
    MODE_INTEGRITY_CRC_HIGH = 290, // Mode status integrity CRC high byte (SR-AFDM-05)
    MODE_INTEGRITY_CRC_LOW = 291   // Mode status integrity CRC low byte (SR-AFDM-05)
};

/**
 * @brief Autopilot engagement status bits for ARINC 429 transmission
 */
struct APEngagementStatus {
    union {
        struct {
            uint32_t ap_engaged : 1;           // Bit 0: Autopilot engaged
            uint32_t fd_active : 1;            // Bit 1: Flight director active
            uint32_t at_armed : 1;             // Bit 2: Autothrottle armed
            uint32_t at_engaged : 1;           // Bit 3: Autothrottle engaged
            uint32_t ap_single_channel : 1;    // Bit 4: Single channel operation
            uint32_t ap_dual_channel : 1;      // Bit 5: Dual channel operation
            uint32_t ap_land_mode : 1;         // Bit 6: Autoland capability armed
            uint32_t ap_go_around : 1;         // Bit 7: Go-around mode active
            uint32_t lateral_mode_engaged : 1; // Bit 8: Lateral mode engaged
            uint32_t vertical_mode_engaged : 1;// Bit 9: Vertical mode engaged
            uint32_t mode_transition : 1;      // Bit 10: Mode transition in progress
            uint32_t fcc_fault : 1;            // Bit 11: FCC fault detected
            uint32_t channel_mismatch : 1;     // Bit 12: Channel mismatch
            uint32_t envelope_protection : 1;  // Bit 13: Envelope protection active
            uint32_t stall_warning : 1;        // Bit 14: Stall warning active
            uint32_t overspeed_warning : 1;    // Bit 15: Overspeed warning active
            uint32_t data_valid : 1;           // Bit 16: Data validity flag
            uint32_t spare : 15;               // Bits 17-31: Reserved
        } bits;
        uint32_t raw;
    } status;

    APEngagementStatus() { status.raw = 0; }
};

/**
 * @brief FCC health status bits for ARINC 429 transmission
 */
struct FCCHealthStatus {
    union {
        struct {
            uint32_t overall_healthy : 1;       // Bit 0: Overall system healthy
            uint32_t primary_channel_ok : 1;   // Bit 1: Primary channel operational
            uint32_t secondary_channel_ok : 1; // Bit 2: Secondary channel operational
            uint32_t sensor_interface_ok : 1;  // Bit 3: Sensor interface operational
            uint32_t actuator_interface_ok : 1;// Bit 4: Actuator interface operational
            uint32_t control_law_ok : 1;       // Bit 5: Control law execution normal
            uint32_t timing_compliant : 1;     // Bit 6: Timing requirements met
            uint32_t cpu_utilization_ok : 1;   // Bit 7: CPU utilization within limits
            uint32_t memory_ok : 1;            // Bit 8: Memory status normal
            uint32_t watchdog_ok : 1;          // Bit 9: Watchdog functioning
            uint32_t bit_passed : 1;           // Bit 10: Built-in test passed
            uint32_t arinc_tx_ok : 1;          // Bit 11: ARINC transmit functional
            uint32_t arinc_rx_ok : 1;          // Bit 12: ARINC receive functional
            uint32_t fep_active : 1;           // Bit 13: Flight envelope protection active
            uint32_t sps_active : 1;           // Bit 14: Stall protection active
            uint32_t degraded_mode : 1;        // Bit 15: Operating in degraded mode
            uint32_t data_valid : 1;           // Bit 16: Data validity flag
            uint32_t spare : 15;               // Bits 17-31: Reserved
        } bits;
        uint32_t raw;
    } status;

    FCCHealthStatus() { status.raw = 0; }
};

/**
 * @brief Display status data packet for transmission to cockpit displays
 *
 * This structure contains all status and health information that must be
 * transmitted to the cockpit display system at 10 Hz per IR-FCC-04.
 */
struct DisplayStatusData {
    // Autopilot status
    APEngagementStatus engagement_status;
    AutopilotMode active_lateral_mode = AutopilotMode::NONE;
    AutopilotMode active_vertical_mode = AutopilotMode::NONE;
    AutopilotMode armed_lateral_mode = AutopilotMode::NONE;
    AutopilotMode armed_vertical_mode = AutopilotMode::NONE;

    // Target values
    Feet target_altitude = 0.0;
    Degrees target_heading = 0.0;
    Knots target_speed = 0.0;
    double target_vertical_speed = 0.0;

    // Health status
    FCCHealthStatus health_status;
    double cpu_utilization = 0.0;        // 0-100%
    Milliseconds last_cycle_time = 0.0;  // Last control loop cycle time
    Milliseconds input_output_latency = 0.0;

    // Tracking accuracy
    Feet altitude_error = 0.0;
    Degrees heading_error = 0.0;

    // Protection status
    bool envelope_protection_active = false;
    bool stall_warning_active = false;
    bool overspeed_warning_active = false;

    // Timestamp
    TimePoint timestamp = std::chrono::steady_clock::now();
    uint32_t sequence_number = 0;

    // Data validity
    bool data_valid = false;

    // Mode status integrity (SR-AFDM-05)
    uint16_t mode_integrity_code = 0;         // CRC-16 for mode status fields
    bool mode_integrity_valid = false;        // True if integrity validated
    FlightPhase current_flight_phase = FlightPhase::TAXI;  // Current flight phase for context
};

/**
 * @brief Configuration for cockpit display status interface
 */
struct DisplayStatusConfig {
    // Update rate configuration - minimum 10 Hz per IR-FCC-04
    std::chrono::milliseconds update_interval{100};  // 10 Hz = 100ms interval

    // ARINC 429 configuration
    avionics::ARINC429DataRate data_rate = avionics::ARINC429DataRate::HIGH_SPEED;
    bool enable_redundant_transmission = true;

    // Timing requirements per DO-178C
    std::chrono::milliseconds max_transmission_latency{20};  // Max latency per word
    std::chrono::milliseconds max_update_jitter{10};         // Max jitter from nominal

    // Performance monitoring
    bool enable_performance_monitoring = true;
    double max_missed_update_rate = 0.001;  // 0.1% max missed updates

    // Label configuration
    DisplayStatusLabel engagement_label = DisplayStatusLabel::AP_ENGAGEMENT_STATUS;
    DisplayStatusLabel lateral_mode_label = DisplayStatusLabel::ACTIVE_LATERAL_MODE;
    DisplayStatusLabel vertical_mode_label = DisplayStatusLabel::ACTIVE_VERTICAL_MODE;
    DisplayStatusLabel armed_modes_label = DisplayStatusLabel::ARMED_MODES;
    DisplayStatusLabel target_altitude_label = DisplayStatusLabel::TARGET_ALTITUDE;
    DisplayStatusLabel target_heading_label = DisplayStatusLabel::TARGET_HEADING;
    DisplayStatusLabel target_speed_label = DisplayStatusLabel::TARGET_SPEED;
    DisplayStatusLabel health_status_label = DisplayStatusLabel::FCC_HEALTH_STATUS;
    DisplayStatusLabel system_status_label = DisplayStatusLabel::SYSTEM_STATUS_WORD;
    DisplayStatusLabel sync_word_label = DisplayStatusLabel::DISPLAY_SYNC_WORD;

    // Mode status integrity configuration (SR-AFDM-05)
    bool enable_mode_integrity_validation = true;  // Enable CRC for mode status
    DisplayStatusLabel mode_integrity_crc_high_label = DisplayStatusLabel::MODE_INTEGRITY_CRC_HIGH;
    DisplayStatusLabel mode_integrity_crc_low_label = DisplayStatusLabel::MODE_INTEGRITY_CRC_LOW;
};

/**
 * @brief Performance metrics for display status transmission
 */
struct DisplayStatusMetrics {
    // Update statistics
    std::atomic<uint64_t> total_updates{0};
    std::atomic<uint64_t> successful_transmissions{0};
    std::atomic<uint64_t> failed_transmissions{0};
    std::atomic<uint64_t> missed_updates{0};

    // Timing statistics
    std::atomic<double> average_update_interval_ms{0.0};
    std::atomic<double> max_update_interval_ms{0.0};
    std::atomic<double> min_update_interval_ms{1000.0};
    std::atomic<double> update_jitter_ms{0.0};

    // Transmission timing
    std::atomic<double> average_transmission_time_ms{0.0};
    std::atomic<double> max_transmission_time_ms{0.0};

    // Compliance metrics
    std::atomic<bool> rate_compliant{true};
    std::atomic<bool> timing_compliant{true};

    // Mode status integrity metrics (SR-AFDM-05)
    std::atomic<uint64_t> mode_integrity_validations{0};
    std::atomic<uint64_t> mode_integrity_failures{0};
    std::atomic<bool> mode_integrity_compliant{true};

    // Computed metrics
    double getUpdateRate() const;
    double getMissedUpdateRate() const;
    double getTransmissionSuccessRate() const;

    void reset();
};

/**
 * @brief Interface for transmitting FCC status and health information to cockpit displays
 *
 * Implements requirement IR-FCC-04: The system shall provide status and health
 * information to the cockpit display system at a minimum rate of 10 Hz.
 *
 * This interface ensures that all autopilot status elements including engagement
 * status, active modes, armed modes, target values, and health information are
 * transmitted at the required 10 Hz rate.
 *
 * DAL: B (hazardous failure condition - incorrect status display could lead to
 *         improper crew response)
 *
 * Requirements traced:
 * - IR-FCC-04: Status/health info to cockpit at 10 Hz minimum
 * - PR-AFDM-03: Mode annunciation update within 0.5s (met by 10 Hz)
 * - SR-AFDM-04: Mode changes annunciated within 0.5s (met by 10 Hz)
 * - SR-AFDM-05: Displayed mode matches active mode (integrity requirement)
 */
class CockpitDisplayStatusInterface {
public:
    CockpitDisplayStatusInterface();
    virtual ~CockpitDisplayStatusInterface();

    /**
     * @brief Initialize the display status interface
     * @param config Configuration parameters
     * @return Status code indicating success or failure
     */
    StatusCode initialize(const DisplayStatusConfig& config);

    /**
     * @brief Shutdown the interface
     * @return Status code indicating success or failure
     */
    StatusCode shutdown();

    /**
     * @brief Check if interface is initialized
     * @return true if initialized, false otherwise
     */
    bool isInitialized() const { return initialized_.load(); }

    /**
     * @brief Start the status transmission loop
     * @return Status code indicating success or failure
     */
    StatusCode start();

    /**
     * @brief Stop the status transmission loop
     * @return Status code indicating success or failure
     */
    StatusCode stop();

    /**
     * @brief Check if transmission loop is running
     * @return true if running, false otherwise
     */
    bool isRunning() const { return running_.load(); }

    /**
     * @brief Update status data for transmission
     * @param status_data New status data to transmit
     * @return Status code indicating success or failure
     *
     * This method should be called by the FCC at the control loop rate (50 Hz).
     * The interface will transmit the latest status at the configured rate (10 Hz).
     */
    StatusCode updateStatusData(const DisplayStatusData& status_data);

    /**
     * @brief Get the current status data
     * @return Current display status data
     */
    DisplayStatusData getCurrentStatus() const;

    /**
     * @brief Get performance metrics
     * @return Performance metrics structure
     */
    DisplayStatusMetrics getMetrics() const;

    /**
     * @brief Check if update rate is compliant with IR-FCC-04
     * @return true if achieving 10 Hz minimum rate
     */
    bool isRateCompliant() const;

    /**
     * @brief Check if overall timing is compliant
     * @return true if all timing requirements are met
     */
    bool isTimingCompliant() const;

    /**
     * @brief Check if interface is healthy
     * @return true if operating normally
     */
    bool isHealthy() const;

    /**
     * @brief Perform built-in test
     * @return Status code indicating test result
     */
    StatusCode performBuiltInTest();

    /**
     * @brief Generate certification compliance report
     * @return Certification report string
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Register callback for status transmission events
     * @param callback Function to call on each transmission
     * @return Callback ID for later removal
     */
    int registerTransmissionCallback(
        std::function<void(const DisplayStatusData&, bool success)> callback);

    /**
     * @brief Unregister a transmission callback
     * @param callback_id ID returned from registerTransmissionCallback
     * @return true if callback was removed
     */
    bool unregisterTransmissionCallback(int callback_id);

    /**
     * @brief Set ARINC 429 interface for transmission
     * @param arinc429 ARINC 429 interface to use
     */
    void setARINC429Interface(std::shared_ptr<avionics::ARINC429Interface> arinc429);

    /**
     * @brief Get the configured update interval
     * @return Update interval in milliseconds
     */
    std::chrono::milliseconds getUpdateInterval() const {
        return config_.update_interval;
    }

    /**
     * @brief Get measured actual update rate
     * @return Actual update rate in Hz
     */
    double getActualUpdateRate() const;

    /**
     * @brief Set mode status integrity validator for SR-AFDM-05 compliance
     * @param validator Integrity validator to use
     */
    void setModeStatusIntegrityValidator(std::shared_ptr<ModeStatusIntegrityValidator> validator);

    /**
     * @brief Get mode status integrity validator
     * @return Integrity validator instance
     */
    std::shared_ptr<ModeStatusIntegrityValidator> getModeStatusIntegrityValidator() const;

    /**
     * @brief Check if mode status integrity is compliant with SR-AFDM-05
     * @return true if mode integrity validation is healthy
     */
    bool isModeIntegrityCompliant() const;

    /**
     * @brief Get the last validated mode status message
     * @return Last mode status message with integrity
     */
    ModeStatusMessage getLastModeStatusMessage() const;

private:
    /**
     * @brief Transmission thread function
     */
    void transmissionLoop();

    /**
     * @brief Transmit all status words via ARINC 429
     * @param status Status data to transmit
     * @return Status code indicating success or failure
     */
    StatusCode transmitStatusWords(const DisplayStatusData& status);

    /**
     * @brief Encode autopilot engagement status to ARINC 429 word
     * @param status Engagement status to encode
     * @return ARINC 429 word
     */
    avionics::ARINC429Word encodeEngagementStatus(const APEngagementStatus& status);

    /**
     * @brief Encode autopilot mode to ARINC 429 word
     * @param mode Autopilot mode to encode
     * @param label ARINC 429 label
     * @return ARINC 429 word
     */
    avionics::ARINC429Word encodeMode(AutopilotMode mode, DisplayStatusLabel label);

    /**
     * @brief Encode armed modes to ARINC 429 word
     * @param lateral_armed Lateral armed mode
     * @param vertical_armed Vertical armed mode
     * @return ARINC 429 word
     */
    avionics::ARINC429Word encodeArmedModes(AutopilotMode lateral_armed,
                                             AutopilotMode vertical_armed);

    /**
     * @brief Encode target altitude to ARINC 429 word
     * @param altitude Target altitude in feet
     * @return ARINC 429 word
     */
    avionics::ARINC429Word encodeTargetAltitude(Feet altitude);

    /**
     * @brief Encode target heading to ARINC 429 word
     * @param heading Target heading in degrees
     * @return ARINC 429 word
     */
    avionics::ARINC429Word encodeTargetHeading(Degrees heading);

    /**
     * @brief Encode target speed to ARINC 429 word
     * @param speed Target speed in knots
     * @return ARINC 429 word
     */
    avionics::ARINC429Word encodeTargetSpeed(Knots speed);

    /**
     * @brief Encode health status to ARINC 429 word
     * @param status Health status to encode
     * @return ARINC 429 word
     */
    avionics::ARINC429Word encodeHealthStatus(const FCCHealthStatus& status);

    /**
     * @brief Encode sync word with timestamp
     * @param sequence_number Sequence number for sync
     * @return ARINC 429 word
     */
    avionics::ARINC429Word encodeSyncWord(uint32_t sequence_number);

    /**
     * @brief Encode mode integrity CRC high byte to ARINC 429 word (SR-AFDM-05)
     * @param integrity_code 16-bit CRC value
     * @return ARINC 429 word containing high byte
     */
    avionics::ARINC429Word encodeModeIntegrityCRCHigh(uint16_t integrity_code);

    /**
     * @brief Encode mode integrity CRC low byte to ARINC 429 word (SR-AFDM-05)
     * @param integrity_code 16-bit CRC value
     * @return ARINC 429 word containing low byte
     */
    avionics::ARINC429Word encodeModeIntegrityCRCLow(uint16_t integrity_code);

    /**
     * @brief Calculate mode status integrity code from display status
     * @param status Display status data
     * @return Calculated integrity code
     */
    uint16_t calculateModeIntegrityCode(const DisplayStatusData& status);

    /**
     * @brief Update performance metrics after transmission
     * @param transmission_time Time taken for transmission
     * @param success Whether transmission was successful
     */
    void updateMetrics(std::chrono::nanoseconds transmission_time, bool success);

    /**
     * @brief Notify registered callbacks
     * @param status Status that was transmitted
     * @param success Whether transmission was successful
     */
    void notifyCallbacks(const DisplayStatusData& status, bool success);

    /**
     * @brief Convert autopilot mode to numeric code for ARINC 429
     * @param mode Autopilot mode
     * @return Numeric code (0-15)
     */
    static uint8_t modeToCode(AutopilotMode mode);

    /**
     * @brief Get current time in milliseconds
     * @return Current time in milliseconds since epoch
     */
    static uint32_t getCurrentTimeMs();

    // Configuration
    DisplayStatusConfig config_;

    // State
    std::atomic<bool> initialized_{false};
    std::atomic<bool> running_{false};
    std::atomic<bool> shutdown_requested_{false};

    // Status data
    mutable std::mutex status_mutex_;
    DisplayStatusData current_status_;
    std::atomic<uint32_t> sequence_number_{0};

    // ARINC 429 interface
    std::shared_ptr<avionics::ARINC429Interface> arinc429_;

    // Mode status integrity validator (SR-AFDM-05)
    std::shared_ptr<ModeStatusIntegrityValidator> mode_integrity_validator_;
    mutable std::mutex mode_status_mutex_;
    ModeStatusMessage last_mode_status_message_;

    // Threading
    std::unique_ptr<std::thread> transmission_thread_;

    // Performance metrics
    mutable DisplayStatusMetrics metrics_;
    TimePoint last_transmission_time_;

    // Callbacks
    mutable std::mutex callback_mutex_;
    std::unordered_map<int, std::function<void(const DisplayStatusData&, bool)>> callbacks_;
    int next_callback_id_ = 1;

    // Constants
    static constexpr std::chrono::milliseconds MIN_UPDATE_INTERVAL{100};  // 10 Hz
    static constexpr std::chrono::milliseconds MAX_UPDATE_INTERVAL{200};  // 5 Hz minimum
    static constexpr double MIN_REQUIRED_RATE_HZ = 10.0;
    static constexpr size_t METRICS_WINDOW_SIZE = 100;
};

/**
 * @brief Factory function to create cockpit display status interface
 * @return Unique pointer to interface instance
 */
std::unique_ptr<CockpitDisplayStatusInterface> createCockpitDisplayStatusInterface();

} // namespace ap

#endif // COCKPIT_DISPLAY_STATUS_INTERFACE_H
