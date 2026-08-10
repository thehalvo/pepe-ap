#ifndef FLIGHT_DATA_RECORDER_ACQUISITION_H
#define FLIGHT_DATA_RECORDER_ACQUISITION_H

/**
 * @file flight_data_recorder_acquisition.h
 * @brief Flight Data Recorder Acquisition Interface
 *
 * This module provides interfaces for acquiring recorded flight data from
 * actual Flight Data Recorders (FDR) and Quick Access Recorders (QAR) for
 * post flight analysis and certification validation.
 *
 * Requirements addressed:
 * - VR-FCC-01: Flight test demonstration of timing and performance
 * - VR-FCC-03: Latency validation from actual flight data
 * - VR-FCC-05: Requirements traceability through flight test data
 * - CR-PT-03: Flight test timing compliance demonstration
 * - CR-DEL-01: Requirements Traceability Matrix with flight test evidence
 *
 * DAL: A (certification critical data source)
 */

#include "ap_types.h"
#include "flight_data_recorder_interface.h"
#include "airborne_telemetry_acquisition.h"
#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <map>
#include <functional>

namespace ap {
namespace flight_test {

/**
 * @brief FDR data format types
 */
enum class FDRDataFormat {
    ARINC_717,              // Standard FDR format (12 bit bipolar)
    ARINC_767,              // Extended FDR format
    EUROCAE_ED112A,         // European standard
    QAR_RAW,                // Quick Access Recorder raw format
    CSV_DECODED,            // Pre decoded CSV format
    IRIG_106,               // Standard recording format
    VENDOR_SPECIFIC         // Manufacturer specific format
};

/**
 * @brief FDR manufacturer identification
 */
enum class FDRManufacturer {
    HONEYWELL,
    L3_TECHNOLOGIES,
    SAFRAN,
    UNIVERSAL_AVIONICS,
    TELEDYNE,
    CURTISS_WRIGHT,
    GENERIC
};

/**
 * @brief FDR data source identification
 */
struct FDRDataSource {
    FDRManufacturer manufacturer;
    std::string model;
    std::string serial_number;
    std::string firmware_version;
    FDRDataFormat data_format;

    // Recorder capabilities
    size_t recording_duration_hours;
    size_t num_parameters;
    double base_sample_rate_hz;
    size_t bits_per_word;

    // Calibration status
    std::chrono::system_clock::time_point last_calibration;
    std::string calibration_certificate;
    bool calibration_current;
};

/**
 * @brief Single FDR parameter value
 */
struct FDRParameterValue {
    uint16_t parameter_id = 0;
    std::string parameter_name;
    double value = 0.0;                         // Engineering units
    uint32_t raw_value = 0;                     // Raw recorded value
    std::chrono::system_clock::time_point timestamp{};

    // Validity
    bool is_valid = false;
    std::string validity_status;
    uint8_t data_quality_flag = 0;              // Per ARINC 717

    // Frame information
    uint32_t frame_number = 0;
    uint8_t subframe_number = 0;
    uint16_t word_number = 0;
};

/**
 * @brief Complete FDR data frame
 */
struct FDRDataFrame {
    uint32_t frame_number = 0;
    std::chrono::system_clock::time_point timestamp{};
    double elapsed_time_sec = 0.0;

    // Frame synchronization
    uint16_t sync_word = 0;
    bool sync_valid = false;
    uint32_t subframe_counter = 0;

    // All parameter values in this frame
    std::vector<FDRParameterValue> parameters;

    // Frame quality
    bool frame_valid = false;
    uint32_t parity_errors = 0;
    uint32_t sync_errors = 0;
    std::vector<std::string> quality_notes;
};

/**
 * @brief FDR recording session metadata
 */
struct FDRRecordingSession {
    // Identification
    std::string session_id;
    std::string flight_number;
    std::string aircraft_registration;
    std::string aircraft_type;

    // Time range
    std::chrono::system_clock::time_point recording_start;
    std::chrono::system_clock::time_point recording_end;
    std::chrono::seconds duration;

    // Data source
    FDRDataSource data_source;

    // Flight information
    std::string departure_airport;
    std::string arrival_airport;
    std::string flight_phase_summary;

    // Data quality summary
    uint64_t total_frames;
    uint64_t valid_frames;
    double data_completeness_percent;
    std::vector<std::string> data_gaps;

    // Certification metadata
    std::string test_campaign_id;
    std::string test_engineer;
    std::chrono::system_clock::time_point extraction_date;
    std::string extraction_tool_version;
    std::string chain_of_custody_id;
};

/**
 * @brief FDR parameter definition (for decoding)
 */
struct FDRParameterDefinition {
    uint16_t parameter_id;
    std::string name;
    std::string description;
    std::string units;

    // Location in frame
    uint8_t subframe;                           // 1 to 4 (or 0 for all)
    uint16_t word_position;                     // Word in subframe
    uint8_t bit_position;                       // Start bit
    uint8_t bit_length;                         // Number of bits

    // Encoding
    bool is_signed;
    double scale_factor;                        // LSB value
    double offset;                              // Zero offset
    bool big_endian;

    // Sample rate
    double sample_rate_hz;                      // Actual sample rate

    // Validity
    double min_valid;
    double max_valid;
    bool uses_ssm;                              // Sign/Status Matrix

    // Certification traceability
    std::string requirement_id;
    bool is_mandatory;                          // EUROCAE ED112A mandatory
    bool is_certification_parameter;
};

/**
 * @brief FDR acquisition configuration
 */
struct FDRAcquisitionConfig {
    // Data source configuration
    FDRDataFormat expected_format;
    std::string parameter_definition_file;

    // Time alignment
    bool auto_detect_time_offset;
    std::chrono::milliseconds manual_time_offset{0};
    std::string time_reference_source;

    // Data validation
    bool validate_sync_words;
    bool validate_parity;
    bool validate_parameter_ranges;
    double max_gap_duration_sec = 1.0;

    // Processing options
    bool interpolate_missing_data;
    bool apply_calibration_corrections;
    bool convert_to_engineering_units;

    // Output options
    bool generate_quality_report;
    std::string output_directory;

    // Certification
    bool enable_chain_of_custody;
    bool enable_hash_verification;
    std::string operator_signature;
};

/**
 * @brief Acquisition progress callback
 */
using FDRAcquisitionProgressCallback = std::function<void(
    double percent_complete,
    uint64_t frames_processed,
    const std::string& status_message)>;

/**
 * @brief Flight Data Recorder Acquisition Interface
 *
 * Provides capabilities to read and decode recorded flight data from
 * actual FDR and QAR devices for post flight analysis and certification.
 *
 * DAL: A (certification critical)
 */
class FlightDataRecorderAcquisition {
public:
    FlightDataRecorderAcquisition();
    virtual ~FlightDataRecorderAcquisition();

    /**
     * @brief Initialize acquisition system
     * @param config Acquisition configuration
     * @return Status code
     */
    virtual StatusCode initialize(const FDRAcquisitionConfig& config);

    /**
     * @brief Shutdown acquisition system
     * @return Status code
     */
    virtual StatusCode shutdown();

    /**
     * @brief Load parameter definitions
     * @param definition_file Path to parameter definition file
     * @return Status code
     */
    virtual StatusCode loadParameterDefinitions(const std::string& definition_file);

    /**
     * @brief Add individual parameter definition
     * @param definition Parameter definition
     * @return Status code
     */
    virtual StatusCode addParameterDefinition(const FDRParameterDefinition& definition);

    /**
     * @brief Open FDR data file
     * @param filepath Path to FDR data file
     * @param session Output session metadata
     * @return Status code
     */
    virtual StatusCode openDataFile(const std::string& filepath,
                                    FDRRecordingSession& session);

    /**
     * @brief Open FDR data from memory buffer
     * @param data Raw data buffer
     * @param format Data format
     * @param session Output session metadata
     * @return Status code
     */
    virtual StatusCode openDataBuffer(const std::vector<uint8_t>& data,
                                      FDRDataFormat format,
                                      FDRRecordingSession& session);

    /**
     * @brief Close current data source
     * @return Status code
     */
    virtual StatusCode closeData();

    /**
     * @brief Get recording session metadata
     * @return Session metadata
     */
    virtual FDRRecordingSession getSessionMetadata() const;

    /**
     * @brief Read all frames from recording
     * @param frames Output vector of frames
     * @param progress_callback Optional progress callback
     * @return Status code
     */
    virtual StatusCode readAllFrames(
        std::vector<FDRDataFrame>& frames,
        FDRAcquisitionProgressCallback progress_callback = nullptr);

    /**
     * @brief Read frames in time range
     * @param start_time Start of range
     * @param end_time End of range
     * @param frames Output vector of frames
     * @return Status code
     */
    virtual StatusCode readFramesInRange(
        std::chrono::system_clock::time_point start_time,
        std::chrono::system_clock::time_point end_time,
        std::vector<FDRDataFrame>& frames);

    /**
     * @brief Read specific parameter time series
     * @param parameter_id Parameter identifier
     * @param values Output vector of parameter values
     * @return Status code
     */
    virtual StatusCode readParameterTimeSeries(
        uint16_t parameter_id,
        std::vector<FDRParameterValue>& values);

    /**
     * @brief Read multiple parameters as aligned time series
     * @param parameter_ids Vector of parameter identifiers
     * @param time_series Output map of parameter id to values
     * @return Status code
     */
    virtual StatusCode readAlignedTimeSeries(
        const std::vector<uint16_t>& parameter_ids,
        std::map<uint16_t, std::vector<FDRParameterValue>>& time_series);

    /**
     * @brief Get list of available parameters
     * @return Vector of parameter definitions
     */
    virtual std::vector<FDRParameterDefinition> getAvailableParameters() const;

    /**
     * @brief Convert FDR data to telemetry format
     * @param fdr_frames Input FDR frames
     * @param telemetry_frames Output telemetry frames
     * @return Status code
     */
    virtual StatusCode convertToTelemetryFormat(
        const std::vector<FDRDataFrame>& fdr_frames,
        std::vector<TelemetryFrame>& telemetry_frames);

    /**
     * @brief Validate data integrity
     * @return Validation result
     */
    struct DataIntegrityResult {
        bool integrity_valid = false;
        std::string computed_hash;
        std::string expected_hash;
        uint64_t sync_errors = 0;
        uint64_t parity_errors = 0;
        uint64_t range_violations = 0;
        double valid_data_percent = 0.0;
        std::vector<std::string> integrity_issues;
    };
    virtual DataIntegrityResult validateDataIntegrity();

    /**
     * @brief Generate data quality report
     * @param filepath Output report path
     * @return Status code
     */
    virtual StatusCode generateQualityReport(const std::string& filepath);

    /**
     * @brief Export to standard format
     * @param filepath Output file path
     * @param format Export format
     * @return Status code
     */
    virtual StatusCode exportData(const std::string& filepath,
                                  const std::string& format);

    /**
     * @brief Acquisition statistics
     */
    struct AcquisitionStatistics {
        uint64_t total_frames_read = 0;
        uint64_t valid_frames = 0;
        uint64_t invalid_frames = 0;
        uint64_t parameters_decoded = 0;
        uint64_t decode_errors = 0;
        double processing_time_sec = 0.0;
        size_t file_size_bytes = 0;
        double throughput_mbps = 0.0;
    };

    virtual AcquisitionStatistics getStatistics() const;

protected:
    /**
     * @brief Decode raw FDR frame
     * @param raw_data Raw frame data
     * @param frame Output decoded frame
     * @return Status code
     */
    virtual StatusCode decodeFrame(const std::vector<uint8_t>& raw_data,
                                   FDRDataFrame& frame);

    /**
     * @brief Decode single parameter from frame
     * @param definition Parameter definition
     * @param frame_data Frame data
     * @param value Output parameter value
     * @return Status code
     */
    virtual StatusCode decodeParameter(const FDRParameterDefinition& definition,
                                       const std::vector<uint8_t>& frame_data,
                                       FDRParameterValue& value);

    /**
     * @brief Validate frame sync word
     * @param frame_data Frame data
     * @return true if sync valid
     */
    virtual bool validateSyncWord(const std::vector<uint8_t>& frame_data);

    /**
     * @brief Calculate frame checksum
     * @param frame_data Frame data
     * @return Calculated checksum
     */
    virtual uint32_t calculateChecksum(const std::vector<uint8_t>& frame_data);

private:
    FDRAcquisitionConfig config_;

    // Parameter definitions
    mutable std::mutex params_mutex_;
    std::map<uint16_t, FDRParameterDefinition> parameter_definitions_;

    // Current session
    mutable std::mutex session_mutex_;
    FDRRecordingSession current_session_;
    bool session_active_ = false;

    // Data source
    std::unique_ptr<std::ifstream> data_file_;
    std::vector<uint8_t> data_buffer_;
    size_t data_position_ = 0;
    size_t data_size_ = 0;

    // Frame cache
    mutable std::mutex frame_mutex_;
    std::vector<FDRDataFrame> frame_cache_;
    bool frames_loaded_ = false;

    // Statistics
    mutable std::mutex stats_mutex_;
    AcquisitionStatistics stats_;

    // State
    std::atomic<bool> initialized_{false};

    // Internal methods
    StatusCode detectDataFormat(FDRDataFormat& format);
    StatusCode parseFileHeader();
    StatusCode buildFrameIndex();
    void resetState();
};

/**
 * @brief Factory function to create FDR acquisition instance
 * @return Unique pointer to instance
 */
std::unique_ptr<FlightDataRecorderAcquisition> createFDRAcquisition();

/**
 * @brief Standard FDR parameter definitions per ARINC 717
 */
namespace StandardFDRParameters {
    extern const FDRParameterDefinition ALTITUDE_BARO;
    extern const FDRParameterDefinition AIRSPEED;
    extern const FDRParameterDefinition HEADING;
    extern const FDRParameterDefinition PITCH;
    extern const FDRParameterDefinition ROLL;
    extern const FDRParameterDefinition VERTICAL_ACCELERATION;
    extern const FDRParameterDefinition LATERAL_ACCELERATION;
    extern const FDRParameterDefinition LONGITUDINAL_ACCELERATION;
    extern const FDRParameterDefinition ANGLE_OF_ATTACK;
    extern const FDRParameterDefinition ELEVATOR_POSITION;
    extern const FDRParameterDefinition AILERON_POSITION;
    extern const FDRParameterDefinition RUDDER_POSITION;
    extern const FDRParameterDefinition AUTOPILOT_ENGAGED;
    extern const FDRParameterDefinition STICK_SHAKER;
    extern const FDRParameterDefinition STICK_PUSHER;

    std::vector<FDRParameterDefinition> getMandatoryParameters();
    std::vector<FDRParameterDefinition> getSupplementalParameters();
    std::vector<FDRParameterDefinition> getCertificationParameters();
}

/**
 * @brief FDR data file parser for various formats
 */
class FDRDataFileParser {
public:
    /**
     * @brief Parse ARINC 717 format file
     * @param filepath Input file path
     * @param frames Output frames
     * @return Status code
     */
    static StatusCode parseARINC717(const std::string& filepath,
                                    std::vector<FDRDataFrame>& frames);

    /**
     * @brief Parse ARINC 767 format file
     * @param filepath Input file path
     * @param frames Output frames
     * @return Status code
     */
    static StatusCode parseARINC767(const std::string& filepath,
                                    std::vector<FDRDataFrame>& frames);

    /**
     * @brief Parse decoded CSV file
     * @param filepath Input file path
     * @param frames Output frames
     * @return Status code
     */
    static StatusCode parseCSV(const std::string& filepath,
                               std::vector<FDRDataFrame>& frames);

    /**
     * @brief Detect file format
     * @param filepath Input file path
     * @param format Detected format
     * @return Status code
     */
    static StatusCode detectFormat(const std::string& filepath,
                                   FDRDataFormat& format);
};

} // namespace flight_test
} // namespace ap

#endif // FLIGHT_DATA_RECORDER_ACQUISITION_H
