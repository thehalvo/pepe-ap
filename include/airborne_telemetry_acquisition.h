#ifndef AIRBORNE_TELEMETRY_ACQUISITION_H
#define AIRBORNE_TELEMETRY_ACQUISITION_H

/**
 * @file airborne_telemetry_acquisition.h
 * @brief Airborne Telemetry Acquisition Interface for Flight Test Validation
 *
 * This module provides real time acquisition of telemetry data from actual
 * aircraft during flight test operations. It bridges the gap between HIL
 * simulation environments and actual flight test data for DO-178C certification.
 *
 * Requirements addressed:
 * - VR-FCC-01: Lab and HIL tests with actual flight test correlation
 * - VR-FCC-03: Latency tests with real aircraft timing validation
 * - VR-FCC-04: Fault injection verification with actual aircraft behavior
 * - CR-PT-03: Flight test results demonstrating timing compliance
 * - CR-PT-04: Flight test results under fault conditions
 *
 * DAL: A (flight critical data acquisition)
 */

#include "ap_types.h"
#include "flight_data_recorder_interface.h"
#include "arinc_429_interface.h"
#include "arinc_629_interface.h"
#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <array>
#include <atomic>
#include <mutex>
#include <functional>
#include <queue>
#include <map>

namespace ap {
namespace flight_test {

/**
 * @brief Telemetry channel types for airborne data acquisition
 */
enum class TelemetryChannelType {
    ARINC_429,              // Standard avionics data bus
    ARINC_629,              // High speed avionics data bus
    ARINC_664,              // AFDX network
    MIL_STD_1553,           // Military standard data bus
    IRIG_106,               // Standard telemetry format
    ETHERNET_UDP,           // UDP telemetry stream
    SERIAL_RS422,           // Serial telemetry link
    DISCRETE_ANALOG,        // Analog sensor inputs
    GPS_NMEA,               // GPS position data
    INERTIAL_RAW            // Raw inertial measurement data
};

/**
 * @brief Telemetry data quality indicators
 */
struct TelemetryQualityIndicators {
    double signal_strength_dbm = 0.0;           // RF signal strength
    double bit_error_rate = 0.0;                // Communication BER
    double packet_loss_rate = 0.0;              // Percentage of lost packets
    uint32_t sequence_errors = 0;               // Out of sequence packets
    uint32_t checksum_errors = 0;               // Failed checksum validations
    bool link_active = false;                   // Telemetry link status
    std::chrono::milliseconds latency{0};       // End to end latency

    bool isAcceptableForCertification() const {
        return bit_error_rate < 1e-6 &&
               packet_loss_rate < 0.001 &&
               checksum_errors == 0 &&
               link_active;
    }
};

/**
 * @brief Timestamp synchronization source
 */
enum class TimeSyncSource {
    GPS_PPS,                // GPS pulse per second
    IRIG_B,                 // IRIG B time code
    NTP_STRATUM1,           // Network time protocol stratum 1
    INTERNAL_CRYSTAL,       // Internal oscillator (less accurate)
    GROUND_STATION          // Ground station time reference
};

/**
 * @brief Time synchronization status
 */
struct TimeSyncStatus {
    TimeSyncSource primary_source = TimeSyncSource::GPS_PPS;
    TimeSyncSource backup_source = TimeSyncSource::INTERNAL_CRYSTAL;
    double clock_offset_us = 0.0;               // Offset from reference
    double clock_drift_ppm = 0.0;               // Clock drift rate
    bool synchronized = false;
    std::chrono::system_clock::time_point last_sync;
    uint32_t sync_loss_count = 0;

    bool meetsTestRequirements() const {
        return synchronized &&
               std::abs(clock_offset_us) < 100.0 &&  // 100us accuracy
               std::abs(clock_drift_ppm) < 1.0;
    }
};

/**
 * @brief Single telemetry parameter definition
 */
struct TelemetryParameter {
    uint32_t parameter_id;                      // Unique identifier
    std::string name;                           // Parameter name
    std::string description;                    // Description
    std::string units;                          // Engineering units
    TelemetryChannelType channel_type;          // Source channel type

    // Encoding information
    uint16_t word_offset;                       // Word offset in message
    uint8_t bit_offset;                         // Bit offset within word
    uint8_t bit_length;                         // Number of bits
    bool is_signed;                             // Signed or unsigned
    double scale_factor;                        // LSB value
    double offset;                              // Zero offset

    // Validity range
    double min_valid;                           // Minimum valid value
    double max_valid;                           // Maximum valid value
    double min_operational;                     // Minimum operational value
    double max_operational;                     // Maximum operational value

    // Sampling configuration
    double sample_rate_hz;                      // Required sample rate
    double max_latency_ms;                      // Maximum acceptable latency

    // Certification traceability
    std::string requirement_id;                 // Traced requirement
    bool safety_critical;                       // Safety critical flag
    std::string verification_method;            // Verification approach
};

/**
 * @brief Telemetry data sample with full provenance
 */
struct TelemetrySample {
    uint32_t parameter_id;
    double value;                               // Engineering units
    uint32_t raw_value;                         // Raw data word

    // Timestamps
    std::chrono::system_clock::time_point acquisition_time;
    std::chrono::system_clock::time_point source_time;
    double time_since_test_start_sec;

    // Quality
    bool is_valid;
    std::string validity_reason;
    TelemetryQualityIndicators quality;

    // Provenance
    std::string source_channel;
    uint32_t sequence_number;
    uint32_t frame_number;
};

/**
 * @brief Complete telemetry frame from aircraft
 */
struct TelemetryFrame {
    uint64_t frame_id;
    std::chrono::system_clock::time_point timestamp;
    double elapsed_time_sec;

    // Aircraft identification
    std::string aircraft_registration;
    std::string flight_number;
    std::string test_point_id;

    // Core flight data
    struct FlightData {
        double altitude_ft;
        double airspeed_kias;
        double airspeed_ktas;
        double mach_number;
        double angle_of_attack_deg;
        double angle_of_sideslip_deg;
        double vertical_speed_fpm;
        double ground_speed_kts;
    } flight_data{};

    // Attitude and rates
    struct AttitudeData {
        double pitch_deg;
        double roll_deg;
        double heading_deg;
        double pitch_rate_dps;
        double roll_rate_dps;
        double yaw_rate_dps;
    } attitude{};

    // Accelerations
    struct AccelerationData {
        double ax_g;                            // Longitudinal
        double ay_g;                            // Lateral
        double az_g;                            // Normal
        double load_factor;                     // Normal load factor
    } accelerations{};

    // Position
    struct PositionData {
        double latitude_deg;
        double longitude_deg;
        double gps_altitude_ft;
        double terrain_height_ft;
        double height_agl_ft;
    } position{};

    // Control surfaces (actual positions)
    struct ControlSurfaceData {
        double elevator_deg;
        double left_aileron_deg;
        double right_aileron_deg;
        double rudder_deg;
        double stabilizer_deg;
        double flap_position_deg;
        double slat_position_deg;
        double speedbrake_deg;
    } control_surfaces{};

    // Pilot inputs
    struct PilotInputData {
        double column_position;                 // Normalized
        double wheel_position;                  // Normalized
        double rudder_pedal;                    // Normalized
        double throttle_1;
        double throttle_2;
        bool autopilot_disconnect_pressed;
        bool stick_shaker_inhibit;
    } pilot_inputs{};

    // Autopilot state
    struct AutopilotData {
        bool engaged;
        std::string active_mode;
        double commanded_pitch_deg;
        double commanded_roll_deg;
        double commanded_altitude_ft;
        double commanded_heading_deg;
        double commanded_airspeed_kts;
        bool fcc_primary_active;
        bool fcc_secondary_active;
        uint32_t fcc_status_word;
    } autopilot{};

    // FEP and SPS status
    struct ProtectionData {
        bool fep_active;
        bool fep_intervening;
        uint32_t fep_status_word;
        double fep_pitch_limit_deg;
        double fep_roll_limit_deg;

        bool sps_active;
        bool stick_shaker_active;
        bool stick_pusher_active;
        double aoa_margin_deg;
        uint32_t sps_status_word;
    } protection{};

    // Timing metrics from actual aircraft
    struct TimingData {
        double fcc_cycle_time_ms;
        double sensor_pipeline_latency_ms;
        double fep_response_time_ms;
        double sps_response_time_ms;
        double bus_latency_ms;
        uint32_t timing_violation_count;
    } timing{};

    // Environmental
    struct EnvironmentalData {
        double outside_air_temp_c;
        double total_air_temp_c;
        double static_pressure_pa;
        double total_pressure_pa;
        double density_altitude_ft;
        double isa_deviation_c;
        double wind_speed_kts;
        double wind_direction_deg;
        double turbulence_index;
    } environmental{};

    // Frame quality
    TelemetryQualityIndicators quality;
    TimeSyncStatus time_sync;
    bool frame_valid = false;
    std::vector<std::string> validation_errors;

    // All individual samples (for detailed analysis)
    std::vector<TelemetrySample> samples;
};

/**
 * @brief Telemetry acquisition configuration
 */
struct TelemetryAcquisitionConfig {
    // Channel configuration
    std::vector<TelemetryChannelType> enabled_channels;
    std::map<TelemetryChannelType, std::string> channel_endpoints;

    // Timing
    double frame_rate_hz = 50.0;                // Telemetry frame rate
    double max_frame_latency_ms = 100.0;        // Maximum acceptable latency
    TimeSyncSource time_sync_source = TimeSyncSource::GPS_PPS;

    // Data quality
    double max_packet_loss_rate = 0.001;        // 0.1% max loss
    double max_bit_error_rate = 1e-7;           // BER threshold
    bool require_checksum_validation = true;

    // Recording
    bool enable_raw_recording = true;           // Record raw data
    bool enable_decoded_recording = true;       // Record decoded values
    std::string recording_directory = "flight_test_data";

    // Certification
    bool enable_do178c_compliance = true;
    bool enable_provenance_tracking = true;
    std::string test_campaign_id;
    std::string aircraft_registration;
};

/**
 * @brief Callback for real time telemetry processing
 */
using TelemetryFrameCallback = std::function<void(const TelemetryFrame&)>;
using TelemetrySampleCallback = std::function<void(const TelemetrySample&)>;
using TelemetryAlertCallback = std::function<void(const std::string& alert_type,
                                                   const std::string& message)>;

/**
 * @brief Airborne Telemetry Acquisition Interface
 *
 * Provides real time acquisition of telemetry data from actual aircraft
 * during flight test operations. Implements full provenance tracking
 * and data quality monitoring for DO-178C certification credit.
 *
 * DAL: A (flight critical)
 */
class AirborneTelemetryAcquisition {
public:
    AirborneTelemetryAcquisition();
    virtual ~AirborneTelemetryAcquisition();

    /**
     * @brief Initialize telemetry acquisition system
     * @param config Acquisition configuration
     * @return Status code
     */
    virtual StatusCode initialize(const TelemetryAcquisitionConfig& config);

    /**
     * @brief Shutdown acquisition system
     * @return Status code
     */
    virtual StatusCode shutdown();

    /**
     * @brief Start telemetry acquisition
     * @param test_id Test identifier
     * @param flight_number Flight number
     * @return Status code
     */
    virtual StatusCode startAcquisition(const std::string& test_id,
                                        const std::string& flight_number);

    /**
     * @brief Stop telemetry acquisition
     * @return Status code
     */
    virtual StatusCode stopAcquisition();

    /**
     * @brief Check if acquisition is active
     * @return true if acquiring data
     */
    virtual bool isAcquiring() const;

    /**
     * @brief Register telemetry parameter
     * @param param Parameter definition
     * @return Status code
     */
    virtual StatusCode registerParameter(const TelemetryParameter& param);

    /**
     * @brief Get latest telemetry frame
     * @param frame Output frame
     * @return Status code
     */
    virtual StatusCode getLatestFrame(TelemetryFrame& frame) const;

    /**
     * @brief Get buffered frames
     * @param start_time Start of time range
     * @param end_time End of time range
     * @return Vector of frames in range
     */
    virtual std::vector<TelemetryFrame> getFrameHistory(
        std::chrono::system_clock::time_point start_time,
        std::chrono::system_clock::time_point end_time) const;

    /**
     * @brief Get specific parameter history
     * @param parameter_id Parameter identifier
     * @param count Number of samples to retrieve
     * @return Vector of samples
     */
    virtual std::vector<TelemetrySample> getParameterHistory(
        uint32_t parameter_id,
        size_t count) const;

    /**
     * @brief Register frame callback for real time processing
     * @param callback Callback function
     */
    virtual void registerFrameCallback(TelemetryFrameCallback callback);

    /**
     * @brief Register alert callback
     * @param callback Alert callback function
     */
    virtual void registerAlertCallback(TelemetryAlertCallback callback);

    /**
     * @brief Get current data quality indicators
     * @return Quality indicators
     */
    virtual TelemetryQualityIndicators getQualityIndicators() const;

    /**
     * @brief Get time synchronization status
     * @return Time sync status
     */
    virtual TimeSyncStatus getTimeSyncStatus() const;

    /**
     * @brief Acquisition statistics
     */
    struct AcquisitionStatistics {
        uint64_t frames_acquired = 0;
        uint64_t frames_dropped = 0;
        uint64_t samples_acquired = 0;
        uint64_t samples_invalid = 0;
        double acquisition_rate_hz = 0.0;
        double avg_frame_latency_ms = 0.0;
        double max_frame_latency_ms = 0.0;
        std::chrono::milliseconds total_acquisition_time{0};
        double data_completeness_percent = 0.0;
        bool meets_certification_requirements = true;
        std::vector<std::string> quality_issues;
    };

    virtual AcquisitionStatistics getStatistics() const;

    /**
     * @brief Export acquired data to file
     * @param filepath Output file path
     * @param format Export format (csv, json, irig106)
     * @return Status code
     */
    virtual StatusCode exportData(const std::string& filepath,
                                  const std::string& format) const;

    /**
     * @brief Generate acquisition quality report
     * @param filepath Report output path
     * @return Status code
     */
    virtual StatusCode generateQualityReport(const std::string& filepath) const;

    /**
     * @brief Perform built in test
     * @return Status code
     */
    virtual StatusCode performBuiltInTest();

    /**
     * @brief Check system health
     * @return true if healthy
     */
    virtual bool isHealthy() const;

protected:
    /**
     * @brief Decode raw telemetry data
     * @param raw_data Raw data buffer
     * @param channel Source channel
     * @param frame Output frame
     * @return Status code
     */
    virtual StatusCode decodeRawData(const std::vector<uint8_t>& raw_data,
                                     TelemetryChannelType channel,
                                     TelemetryFrame& frame);

    /**
     * @brief Validate telemetry frame
     * @param frame Frame to validate
     * @return true if valid
     */
    virtual bool validateFrame(TelemetryFrame& frame);

    /**
     * @brief Apply time synchronization
     * @param frame Frame to synchronize
     */
    virtual void applyTimeSync(TelemetryFrame& frame);

    /**
     * @brief Process incoming raw data
     */
    virtual void processIncomingData();

private:
    TelemetryAcquisitionConfig config_;

    // Registered parameters
    mutable std::mutex params_mutex_;
    std::map<uint32_t, TelemetryParameter> parameters_;

    // Frame buffer
    mutable std::mutex frame_mutex_;
    std::deque<TelemetryFrame> frame_buffer_;
    TelemetryFrame latest_frame_;
    static constexpr size_t MAX_FRAME_BUFFER = 10000;

    // Parameter history
    mutable std::mutex history_mutex_;
    std::map<uint32_t, std::deque<TelemetrySample>> parameter_history_;
    static constexpr size_t MAX_PARAMETER_HISTORY = 50000;

    // Callbacks
    std::vector<TelemetryFrameCallback> frame_callbacks_;
    std::vector<TelemetryAlertCallback> alert_callbacks_;

    // State
    std::atomic<bool> initialized_{false};
    std::atomic<bool> acquiring_{false};
    std::atomic<bool> healthy_{true};
    std::string current_test_id_;
    std::string current_flight_number_;
    std::chrono::system_clock::time_point acquisition_start_time_;

    // Statistics
    mutable std::mutex stats_mutex_;
    AcquisitionStatistics stats_;

    // Quality tracking
    TelemetryQualityIndicators current_quality_;
    TimeSyncStatus time_sync_status_;

    // Acquisition thread
    std::thread acquisition_thread_;
    std::atomic<bool> thread_running_{false};

    // Raw data recording
    std::unique_ptr<std::ofstream> raw_recording_file_;
    std::unique_ptr<std::ofstream> decoded_recording_file_;

    // Internal methods
    void acquisitionLoop();
    void updateStatistics(const TelemetryFrame& frame);
    void recordFrame(const TelemetryFrame& frame);
    void notifyCallbacks(const TelemetryFrame& frame);
    void raiseAlert(const std::string& type, const std::string& message);
    double decodeParameter(const TelemetryParameter& param,
                          const std::vector<uint8_t>& raw_data);
};

/**
 * @brief Factory function to create telemetry acquisition instance
 * @return Unique pointer to instance
 */
std::unique_ptr<AirborneTelemetryAcquisition> createTelemetryAcquisition();

/**
 * @brief Standard telemetry parameter definitions
 */
namespace StandardTelemetryParameters {
    extern const TelemetryParameter ALTITUDE_BARO;
    extern const TelemetryParameter ALTITUDE_GPS;
    extern const TelemetryParameter AIRSPEED_INDICATED;
    extern const TelemetryParameter AIRSPEED_TRUE;
    extern const TelemetryParameter MACH_NUMBER;
    extern const TelemetryParameter ANGLE_OF_ATTACK;
    extern const TelemetryParameter ANGLE_OF_SIDESLIP;
    extern const TelemetryParameter PITCH_ATTITUDE;
    extern const TelemetryParameter ROLL_ATTITUDE;
    extern const TelemetryParameter HEADING_MAG;
    extern const TelemetryParameter HEADING_TRUE;
    extern const TelemetryParameter PITCH_RATE;
    extern const TelemetryParameter ROLL_RATE;
    extern const TelemetryParameter YAW_RATE;
    extern const TelemetryParameter VERTICAL_ACCELERATION;
    extern const TelemetryParameter LATERAL_ACCELERATION;
    extern const TelemetryParameter LONGITUDINAL_ACCELERATION;
    extern const TelemetryParameter LOAD_FACTOR;
    extern const TelemetryParameter LATITUDE;
    extern const TelemetryParameter LONGITUDE;
    extern const TelemetryParameter GROUND_SPEED;
    extern const TelemetryParameter ELEVATOR_POSITION;
    extern const TelemetryParameter AILERON_LEFT_POSITION;
    extern const TelemetryParameter AILERON_RIGHT_POSITION;
    extern const TelemetryParameter RUDDER_POSITION;
    extern const TelemetryParameter AUTOPILOT_ENGAGED;
    extern const TelemetryParameter AUTOPILOT_MODE;
    extern const TelemetryParameter FCC_STATUS;
    extern const TelemetryParameter FEP_STATUS;
    extern const TelemetryParameter SPS_STATUS;
    extern const TelemetryParameter STICK_SHAKER_ACTIVE;
    extern const TelemetryParameter STICK_PUSHER_ACTIVE;
    extern const TelemetryParameter FCC_CYCLE_TIME;
    extern const TelemetryParameter SENSOR_LATENCY;

    std::vector<TelemetryParameter> getAllStandardParameters();
    std::vector<TelemetryParameter> getTimingParameters();
    std::vector<TelemetryParameter> getProtectionParameters();
    std::vector<TelemetryParameter> getCertificationParameters();
}

} // namespace flight_test
} // namespace ap

#endif // AIRBORNE_TELEMETRY_ACQUISITION_H
