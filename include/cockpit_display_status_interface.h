#ifndef COCKPIT_DISPLAY_STATUS_INTERFACE_H
#define COCKPIT_DISPLAY_STATUS_INTERFACE_H

#include "ap_types.h"
#include "arinc_429_interface.h"
#include "mode_status_integrity_validator.h"
#include "fep_intervention_logic.h"
#include "fep_degraded_mode_controller.h"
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
 * per IR-FCC-04 requirements. Labels 292-299 added for FEP detailed status
 * per IR-FEP-03 to provide pilots visibility into envelope protection state.
 */
enum class DisplayStatusLabel : uint16_t {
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
    MODE_INTEGRITY_CRC_LOW = 291,  // Mode status integrity CRC low byte (SR-AFDM-05)

    // FEP detailed status labels (IR-FEP-03)
    FEP_SPEED_MARGINS = 292,       // Speed margin to VMO/minimum speed
    FEP_AOA_MARGINS = 293,         // AoA margin to max/stall limits
    FEP_ATTITUDE_MARGINS = 294,    // Bank and pitch margins to limits
    FEP_PROTECTION_AUTHORITY = 295, // Protection intervention authority percentages
    FEP_WARNING_INTENSITY = 296,   // Graduated warning intensity levels
    FEP_DEGRADED_STATUS = 297,     // Degradation mode and sensor status
    FEP_LOAD_FACTOR_MARGIN = 298   // Load factor margin to limits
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
 * @brief Envelope margin data for a single limit parameter
 *
 * Provides current value, limit values, and calculated margins for
 * cockpit display visualization per IR-FEP-03.
 */
struct EnvelopeMarginData {
    double current_value = 0.0;       // Current parameter value
    double soft_limit = 0.0;          // Warning threshold (soft limit)
    double hard_limit = 0.0;          // Override threshold (hard limit)
    double margin_to_soft = 0.0;      // Margin to soft limit (negative if exceeded)
    double margin_to_hard = 0.0;      // Margin to hard limit (negative if exceeded)
    double margin_percentage = 100.0; // Percentage of available margin remaining (0-100)
    bool approaching_limit = false;   // Currently approaching soft limit
    bool at_limit = false;            // At or beyond hard limit
    bool data_valid = true;           // Data validity flag
};

/**
 * @brief FEP speed margins for cockpit display
 *
 * Contains margins to both minimum and maximum speed limits per FR-FEP-01.
 * Transmitted via FEP_SPEED_MARGINS label at 10 Hz.
 */
struct FEPSpeedMargins {
    // Overspeed margins (VMO/MMO)
    EnvelopeMarginData overspeed_margin;
    double vmo_limit_kts = 0.0;       // Current VMO limit in knots
    double mmo_equivalent_kts = 0.0;  // MMO expressed as equivalent airspeed

    // Minimum speed margins (stall/minimum maneuvering)
    EnvelopeMarginData min_speed_margin;
    double stall_speed_kts = 0.0;     // Current stall speed for configuration
    double min_maneuver_speed_kts = 0.0; // Minimum maneuvering speed

    // Combined speed envelope display info
    double speed_tape_min = 0.0;      // Recommended speed tape minimum
    double speed_tape_max = 0.0;      // Recommended speed tape maximum
    double safe_speed_band_low = 0.0; // Low end of safe operating band
    double safe_speed_band_high = 0.0; // High end of safe operating band

    bool data_valid = true;
};

/**
 * @brief FEP angle of attack margins for cockpit display
 *
 * Contains AoA margin to stall limit per FR-FEP-02 for AoA indicator
 * or flight path display integration.
 */
struct FEPAoAMargins {
    EnvelopeMarginData aoa_margin;
    double stall_aoa_deg = 0.0;       // AoA at stall for current configuration
    double stick_shaker_aoa_deg = 0.0; // AoA threshold for stick shaker
    double alpha_prot_deg = 0.0;      // Alpha protection engagement threshold
    double alpha_floor_deg = 0.0;     // Alpha floor threshold (autothrust)

    // Stick shaker proximity (for graduated shaker intensity display)
    double stick_shaker_proximity = 0.0; // 0.0 = far from limit, 1.0 = at stick shaker

    bool data_valid = true;
};

/**
 * @brief FEP attitude margins for cockpit display
 *
 * Contains bank angle and pitch angle margins per FR-FEP-03 and FR-FEP-04.
 */
struct FEPAttitudeMargins {
    // Bank angle margins
    EnvelopeMarginData bank_margin;
    double max_bank_limit_deg = 0.0;  // Current maximum bank angle limit
    double current_bank_deg = 0.0;    // Current bank angle

    // Pitch up margins
    EnvelopeMarginData pitch_up_margin;
    double max_pitch_up_deg = 0.0;    // Maximum pitch up limit

    // Pitch down margins
    EnvelopeMarginData pitch_down_margin;
    double max_pitch_down_deg = 0.0;  // Maximum pitch down limit

    double current_pitch_deg = 0.0;   // Current pitch angle

    bool data_valid = true;
};

/**
 * @brief FEP load factor margins for cockpit display
 *
 * Contains load factor (G) margins per FR-FEP-05 equivalent protection.
 */
struct FEPLoadFactorMargins {
    EnvelopeMarginData positive_g_margin;
    EnvelopeMarginData negative_g_margin;
    double current_load_factor = 1.0;   // Current load factor (G)
    double max_positive_g = 0.0;        // Maximum positive G limit
    double max_negative_g = 0.0;        // Maximum negative G limit
    double buffet_onset_g = 0.0;        // G at buffet onset for current conditions

    bool data_valid = true;
};

/**
 * @brief FEP protection authority status for cockpit display
 *
 * Indicates the current level of FEP intervention and pilot authority
 * per FR-FEP-05 and FR-FEP-09 graduated response requirements.
 */
struct FEPProtectionAuthority {
    // Overall protection authority (0.0 = no FEP intervention, 1.0 = full override)
    double fep_authority_percentage = 0.0;
    double pilot_authority_percentage = 100.0;

    // Per-axis authority breakdown
    double pitch_protection_authority = 0.0;   // 0.0-1.0
    double roll_protection_authority = 0.0;    // 0.0-1.0
    double yaw_protection_authority = 0.0;     // 0.0-1.0

    // Current intervention level per axis
    InterventionLevel pitch_intervention_level = InterventionLevel::NONE;
    InterventionLevel roll_intervention_level = InterventionLevel::NONE;
    InterventionLevel yaw_intervention_level = InterventionLevel::NONE;

    // Overall intervention level (highest active)
    InterventionLevel overall_intervention_level = InterventionLevel::NONE;

    // Pilot override capability
    bool pilot_override_available = true;       // Pilot can override current protection
    double override_force_required = 0.0;       // Normalized force to override (0.0-1.0)

    bool data_valid = true;
};

/**
 * @brief FEP warning intensity levels for cockpit display
 *
 * Graduated warning intensity values per FR-FEP-07 through FR-FEP-09
 * for proportional alerting based on proximity to limits.
 */
struct FEPWarningIntensity {
    // Per-parameter warning intensity (0.0 = no warning, 1.0 = maximum intensity)
    double overspeed_intensity = 0.0;
    double stall_intensity = 0.0;
    double bank_angle_intensity = 0.0;
    double pitch_intensity = 0.0;
    double load_factor_intensity = 0.0;

    // Overall warning intensity (highest active)
    double overall_intensity = 0.0;

    // Stick shaker intensity (for haptic feedback display)
    double stick_shaker_intensity = 0.0;

    // Aural warning state
    bool aural_warning_active = false;
    uint8_t aural_warning_priority = 0;  // 0 = none, higher = more urgent

    // Visual warning state
    bool visual_caution_active = false;   // Amber caution
    bool visual_warning_active = false;   // Red warning

    // Recommended display color (encoded)
    // 0 = normal (green/white), 1 = caution (amber), 2 = warning (red)
    uint8_t recommended_display_color = 0;

    bool data_valid = true;
};

/**
 * @brief FEP degradation mode status for cockpit display
 *
 * Indicates sensor failures and protection degradation per SR-FEP-06
 * to give pilots awareness of FEP capability reduction.
 */
struct FEPDegradationStatus {
    // Overall degradation state
    DegradedModeSeverity severity = DegradedModeSeverity::NORMAL;
    bool is_degraded = false;
    bool protection_available = true;

    // Per-parameter degradation status
    bool airspeed_protection_degraded = false;
    bool aoa_protection_degraded = false;
    bool bank_protection_degraded = false;
    bool pitch_protection_degraded = false;
    bool load_factor_protection_degraded = false;

    // Sensor source status (for pilot awareness of backup sensor use)
    bool using_backup_airspeed = false;
    bool using_backup_aoa = false;
    bool using_backup_attitude = false;
    bool using_computed_aoa = false;   // Using computed vs direct AoA

    // Confidence levels for each parameter (0.0-1.0)
    double airspeed_confidence = 1.0;
    double aoa_confidence = 1.0;
    double attitude_confidence = 1.0;
    double load_factor_confidence = 1.0;

    // Active sensor count for redundancy indication
    uint8_t active_airspeed_sensors = 0;
    uint8_t active_aoa_sensors = 0;
    uint8_t active_attitude_sensors = 0;

    // Crew alert required
    bool crew_alert_required = false;
    std::string degradation_message;

    bool data_valid = true;
};

/**
 * @brief Complete FEP detailed display status
 *
 * Aggregates all FEP status information for cockpit display integration.
 * Transmitted at 10 Hz per IR-FCC-04 alongside basic status data.
 */
struct FEPDetailedDisplayStatus {
    // Envelope margins
    FEPSpeedMargins speed_margins;
    FEPAoAMargins aoa_margins;
    FEPAttitudeMargins attitude_margins;
    FEPLoadFactorMargins load_factor_margins;

    // Protection status
    FEPProtectionAuthority protection_authority;
    FEPWarningIntensity warning_intensity;
    FEPDegradationStatus degradation_status;

    // Summary flags for quick status assessment
    bool any_limit_approaching = false;
    bool any_limit_exceeded = false;
    bool any_protection_active = false;
    bool system_healthy = true;

    // Timestamp and validity
    TimePoint timestamp = std::chrono::steady_clock::now();
    uint32_t sequence_number = 0;
    bool data_valid = false;
};

/**
 * @brief Display status data packet for transmission to cockpit displays
 *
 * This structure contains all status and health information that must be
 * transmitted to the cockpit display system at 10 Hz per IR-FCC-04.
 */
struct DisplayStatusData {
    void clearModeStatus() noexcept;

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

    // Protection status (basic boolean flags for legacy compatibility)
    bool envelope_protection_active = false;
    bool stall_warning_active = false;
    bool overspeed_warning_active = false;

    // Detailed FEP status (IR-FEP-03: detailed envelope parameters)
    // Provides margins, intensity values, authority percentages, and degradation status
    FEPDetailedDisplayStatus fep_detailed_status;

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

    // FEP detailed status configuration (IR-FEP-03)
    bool enable_fep_detailed_status = true;        // Enable detailed FEP status transmission
    DisplayStatusLabel fep_speed_margins_label = DisplayStatusLabel::FEP_SPEED_MARGINS;
    DisplayStatusLabel fep_aoa_margins_label = DisplayStatusLabel::FEP_AOA_MARGINS;
    DisplayStatusLabel fep_attitude_margins_label = DisplayStatusLabel::FEP_ATTITUDE_MARGINS;
    DisplayStatusLabel fep_protection_authority_label = DisplayStatusLabel::FEP_PROTECTION_AUTHORITY;
    DisplayStatusLabel fep_warning_intensity_label = DisplayStatusLabel::FEP_WARNING_INTENSITY;
    DisplayStatusLabel fep_degraded_status_label = DisplayStatusLabel::FEP_DEGRADED_STATUS;
    DisplayStatusLabel fep_load_factor_margin_label = DisplayStatusLabel::FEP_LOAD_FACTOR_MARGIN;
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

    // FEP detailed status metrics (IR-FEP-03)
    std::atomic<uint64_t> fep_status_transmissions{0};
    std::atomic<uint64_t> fep_status_failures{0};
    std::atomic<bool> fep_status_compliant{true};

    DisplayStatusMetrics() = default;

    DisplayStatusMetrics(const DisplayStatusMetrics& other) {
        total_updates.store(other.total_updates.load());
        successful_transmissions.store(other.successful_transmissions.load());
        failed_transmissions.store(other.failed_transmissions.load());
        missed_updates.store(other.missed_updates.load());
        average_update_interval_ms.store(other.average_update_interval_ms.load());
        max_update_interval_ms.store(other.max_update_interval_ms.load());
        min_update_interval_ms.store(other.min_update_interval_ms.load());
        update_jitter_ms.store(other.update_jitter_ms.load());
        average_transmission_time_ms.store(other.average_transmission_time_ms.load());
        max_transmission_time_ms.store(other.max_transmission_time_ms.load());
        rate_compliant.store(other.rate_compliant.load());
        timing_compliant.store(other.timing_compliant.load());
        mode_integrity_validations.store(other.mode_integrity_validations.load());
        mode_integrity_failures.store(other.mode_integrity_failures.load());
        mode_integrity_compliant.store(other.mode_integrity_compliant.load());
        fep_status_transmissions.store(other.fep_status_transmissions.load());
        fep_status_failures.store(other.fep_status_failures.load());
        fep_status_compliant.store(other.fep_status_compliant.load());
    }

    DisplayStatusMetrics& operator=(const DisplayStatusMetrics& other) {
        if (this != &other) {
            total_updates.store(other.total_updates.load());
            successful_transmissions.store(other.successful_transmissions.load());
            failed_transmissions.store(other.failed_transmissions.load());
            missed_updates.store(other.missed_updates.load());
            average_update_interval_ms.store(other.average_update_interval_ms.load());
            max_update_interval_ms.store(other.max_update_interval_ms.load());
            min_update_interval_ms.store(other.min_update_interval_ms.load());
            update_jitter_ms.store(other.update_jitter_ms.load());
            average_transmission_time_ms.store(other.average_transmission_time_ms.load());
            max_transmission_time_ms.store(other.max_transmission_time_ms.load());
            rate_compliant.store(other.rate_compliant.load());
            timing_compliant.store(other.timing_compliant.load());
            mode_integrity_validations.store(other.mode_integrity_validations.load());
            mode_integrity_failures.store(other.mode_integrity_failures.load());
            mode_integrity_compliant.store(other.mode_integrity_compliant.load());
            fep_status_transmissions.store(other.fep_status_transmissions.load());
            fep_status_failures.store(other.fep_status_failures.load());
            fep_status_compliant.store(other.fep_status_compliant.load());
        }
        return *this;
    }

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
    // Friend declarations for unit testing per DO-178C test coverage requirements
    friend class FEPDisplayStatusIntegrationTest;
    friend class CockpitDisplayStatusInterfaceTest;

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
     * @brief Check whether a display status snapshot has a valid recent timestamp
     * @param status Status snapshot to validate
     * @return True when the snapshot is valid and no older than the status age limit
     */
    static bool isStatusFresh(const DisplayStatusData& status) noexcept;

    // A live transport alone does not establish mode authority.
    static bool hasUsableModeStatus(const DisplayStatusData& status) noexcept;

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

    bool isARINCTxHealthy() const;
    bool isARINCRxHealthy() const;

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

    /**
     * @brief Update FEP detailed status for transmission (IR-FEP-03)
     * @param fep_status Detailed FEP status data
     * @return Status code indicating success or failure
     *
     * Updates the FEP detailed status including margins, intensity values,
     * authority percentages, and degradation status. Should be called by
     * the FEP system at 50 Hz; transmission occurs at 10 Hz.
     */
    StatusCode updateFEPDetailedStatus(const FEPDetailedDisplayStatus& fep_status);

    /**
     * @brief Get current FEP detailed status
     * @return Current FEP detailed display status
     */
    FEPDetailedDisplayStatus getFEPDetailedStatus() const;

    /**
     * @brief Check if FEP detailed status transmission is enabled
     * @return true if detailed FEP status transmission is enabled
     */
    bool isFEPDetailedStatusEnabled() const { return config_.enable_fep_detailed_status; }

    /**
     * @brief Check if FEP detailed status is compliant with IR-FEP-03
     * @return true if FEP status transmission meets requirements
     */
    bool isFEPStatusCompliant() const;

    /**
     * @brief Generate FEP detailed status compliance report for certification
     * @return Formatted compliance report string
     */
    std::string generateFEPStatusComplianceReport() const;

private:
    std::shared_ptr<avionics::ARINC429Interface> getARINC429InterfaceSnapshot() const;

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
     * @brief Transmit FEP detailed status words via ARINC 429 (IR-FEP-03)
     * @param fep_status FEP detailed status to transmit
     * @return Status code indicating success or failure
     */
    StatusCode transmitFEPStatusWords(const FEPDetailedDisplayStatus& fep_status);

public:
    /**
     * @brief Encode FEP speed margins to ARINC 429 word
     * @param margins Speed margins data
     * @return ARINC 429 word
     *
     * Encoding: Bits 0-9: overspeed margin (0.1 kt resolution, max 102.3 kt)
     *           Bits 10-19: min speed margin (0.1 kt resolution, max 102.3 kt)
     */
    avionics::ARINC429Word encodeFEPSpeedMargins(const FEPSpeedMargins& margins);

    /**
     * @brief Encode FEP AoA margins to ARINC 429 word
     * @param margins AoA margins data
     * @return ARINC 429 word
     *
     * Encoding: Bits 0-9: margin to stall (0.1 deg resolution)
     *           Bits 10-17: stick shaker proximity (0-255 = 0.0-1.0)
     *           Bits 18-19: flags (approaching, at_limit)
     */
    avionics::ARINC429Word encodeFEPAoAMargins(const FEPAoAMargins& margins);

    /**
     * @brief Encode FEP attitude margins to ARINC 429 word
     * @param margins Attitude margins data
     * @return ARINC 429 word
     *
     * Encoding: Bits 0-7: bank margin percentage (0-100%)
     *           Bits 8-15: pitch up margin percentage (0-100%)
     *           Bits 16-19: flags (bank approaching/exceeded, pitch approaching/exceeded)
     */
    avionics::ARINC429Word encodeFEPAttitudeMargins(const FEPAttitudeMargins& margins);

    /**
     * @brief Encode FEP protection authority to ARINC 429 word
     * @param authority Protection authority data
     * @return ARINC 429 word
     *
     * Encoding: Bits 0-7: overall FEP authority (0-255 = 0-100%)
     *           Bits 8-10: pitch intervention level (0-4)
     *           Bits 11-13: roll intervention level (0-4)
     *           Bits 14-16: overall intervention level (0-4)
     *           Bit 17: pilot override available
     */
    avionics::ARINC429Word encodeFEPProtectionAuthority(const FEPProtectionAuthority& authority);

    /**
     * @brief Encode FEP warning intensity to ARINC 429 word
     * @param intensity Warning intensity data
     * @return ARINC 429 word
     *
     * Encoding: Bits 0-7: overall intensity (0-255 = 0.0-1.0)
     *           Bits 8-11: overspeed intensity (0-15)
     *           Bits 12-15: stall intensity (0-15)
     *           Bits 16-17: recommended color (0-2)
     *           Bit 18: aural warning active
     *           Bit 19: visual warning active
     */
    avionics::ARINC429Word encodeFEPWarningIntensity(const FEPWarningIntensity& intensity);

    /**
     * @brief Encode FEP degradation status to ARINC 429 word
     * @param status Degradation status data
     * @return ARINC 429 word
     *
     * Encoding: Bits 0-2: severity level (0-4)
     *           Bit 3: is_degraded
     *           Bit 4: protection_available
     *           Bit 5: airspeed degraded
     *           Bit 6: aoa degraded
     *           Bit 7: bank degraded
     *           Bit 8: pitch degraded
     *           Bit 9: load factor degraded
     *           Bit 10: using backup airspeed
     *           Bit 11: using backup aoa
     *           Bit 12: using computed aoa
     *           Bit 13: crew alert required
     *           Bits 14-17: active airspeed sensor count
     */
    avionics::ARINC429Word encodeFEPDegradedStatus(const FEPDegradationStatus& status);

    /**
     * @brief Encode FEP load factor margins to ARINC 429 word
     * @param margins Load factor margins data
     * @return ARINC 429 word
     *
     * Encoding: Bits 0-9: positive G margin (0.01 G resolution)
     *           Bits 10-17: current load factor (0.1 G resolution, signed offset)
     *           Bits 18-19: flags (approaching, exceeded)
     */
    avionics::ARINC429Word encodeFEPLoadFactorMargins(const FEPLoadFactorMargins& margins);

private:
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
    mutable std::atomic<uint32_t> sequence_number_{0};

    // ARINC 429 interface
    mutable std::mutex arinc429_mutex_;
    std::shared_ptr<avionics::ARINC429Interface> arinc429_;

    // Mode status integrity validator (SR-AFDM-05)
    std::shared_ptr<ModeStatusIntegrityValidator> mode_integrity_validator_;
    mutable std::mutex mode_status_mutex_;
    ModeStatusMessage last_mode_status_message_;

    // FEP detailed status (IR-FEP-03)
    mutable std::mutex fep_status_mutex_;
    FEPDetailedDisplayStatus fep_detailed_status_;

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
