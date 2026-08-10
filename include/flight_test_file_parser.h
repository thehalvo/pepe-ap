#ifndef FLIGHT_TEST_FILE_PARSER_H
#define FLIGHT_TEST_FILE_PARSER_H

/**
 * @file flight_test_file_parser.h
 * @brief Flight Test Data File Parser for CSV and DAT Flight Recorder Formats
 *
 * This module provides parsers for actual flight test data files including
 * pre-decoded CSV files from ground stations and raw DAT files from flight
 * data recorders. Bridges real flight data to the correlation engine.
 *
 * Requirements addressed:
 * - VR-FCC-01: Lab and HIL tests with actual flight test correlation
 * - VR-FCC-03: Latency tests with real aircraft timing validation
 * - VR-FCC-05: Requirements traceability from actual flight test data
 * - VR-FEP-02: Flight test verification of envelope protection
 * - VR-SP-01: Flight test verification of stall protection
 * - CR-PT-03: Flight test timing compliance demonstration
 * - CR-DEL-01: Requirements Traceability Matrix with flight test evidence
 *
 * DAL: A (certification critical data source)
 */

#include "flight_test_data_correlation.h"
#include "flight_data_recorder_acquisition.h"
#include "airborne_telemetry_acquisition.h"
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <functional>
#include <chrono>
#include <optional>

namespace flight_test_correlation {

/**
 * @brief Supported flight data file formats
 */
enum class FlightDataFileFormat {
    CSV_STANDARD,           // Standard CSV with header row
    CSV_EUROCAE_ED112A,     // EUROCAE ED-112A compliant CSV
    CSV_ARINC_717_DECODED,  // Pre-decoded ARINC 717 data in CSV
    CSV_TELEMETRY_EXPORT,   // Telemetry ground station export
    DAT_RAW_FDR,            // Raw binary FDR data
    DAT_ARINC_717,          // ARINC 717 binary format
    DAT_ARINC_767,          // ARINC 767 binary format
    DAT_QAR_RAW,            // Quick Access Recorder raw format
    DAT_IRIG_106,           // IRIG 106 telemetry format
    AUTO_DETECT             // Automatically detect format
};

/**
 * @brief Column mapping configuration for CSV files
 */
struct CSVColumnMapping {
    // Time column
    std::string timestamp_column = "timestamp";
    bool timestamp_is_epoch_seconds = true;
    std::string timestamp_format = "";  // strptime format if not epoch

    // Flight state columns
    std::string airspeed_column = "airspeed_kias";
    std::string altitude_column = "altitude_ft";
    std::string aoa_column = "aoa_deg";
    std::string pitch_column = "pitch_deg";
    std::string roll_column = "roll_deg";
    std::string yaw_column = "yaw_deg";
    std::string pitch_rate_column = "pitch_rate_dps";
    std::string roll_rate_column = "roll_rate_dps";
    std::string yaw_rate_column = "yaw_rate_dps";
    std::string vertical_speed_column = "vertical_speed_fpm";
    std::string load_factor_column = "load_factor_g";

    // Control surface columns
    std::string elevator_column = "elevator_deg";
    std::string aileron_column = "aileron_deg";
    std::string rudder_column = "rudder_deg";

    // Pilot input columns
    std::string pilot_pitch_column = "pilot_pitch_input";
    std::string pilot_roll_column = "pilot_roll_input";
    std::string pilot_yaw_column = "pilot_yaw_input";

    // Reference instrumentation columns
    std::string reference_airspeed_column = "reference_airspeed_kias";
    std::string reference_altitude_column = "reference_altitude_ft";
    std::string reference_aoa_column = "reference_aoa_deg";
    std::string reference_pitch_column = "reference_pitch_deg";
    std::string reference_roll_column = "reference_roll_deg";
    std::string reference_yaw_column = "reference_yaw_deg";
    std::string reference_valid_column = "reference_instrument_valid";

    // Protection system state columns
    std::string fep_active_column = "fep_active";
    std::string sps_active_column = "sps_active";
    std::string stick_shaker_column = "stick_shaker_active";
    std::string stick_pusher_column = "stick_pusher_active";

    // Environmental columns
    std::string temperature_column = "oat_celsius";
    std::string pressure_altitude_column = "pressure_altitude_ft";
    std::string turbulence_column = "turbulence_level";

    // Timing metrics columns (if available)
    std::string fcc_cycle_time_column = "fcc_cycle_time_ms";
    std::string fep_response_time_column = "fep_response_time_ms";
    std::string sps_response_time_column = "sps_response_time_ms";

    // Flight phase column (optional)
    std::string flight_phase_column = "flight_phase";

    // Custom metric columns (key = metric name, value = column name)
    std::map<std::string, std::string> custom_metrics;

    // Create standard ARINC 717 decoded mapping
    static CSVColumnMapping createARINC717Mapping();

    // Create telemetry export mapping
    static CSVColumnMapping createTelemetryExportMapping();

    // Create test campaign mapping
    static CSVColumnMapping createTestCampaignMapping();
};

/**
 * @brief Parse result with validation status
 */
struct ParseResult {
    bool success = false;
    std::string error_message;

    // Parsed data
    TestDataTimeSeries data;

    // Parse statistics
    uint64_t total_rows_processed = 0;
    uint64_t valid_rows = 0;
    uint64_t invalid_rows = 0;
    uint64_t skipped_rows = 0;

    // Data quality metrics
    double data_completeness_percent = 0.0;
    uint64_t reference_rows = 0;
    uint64_t valid_reference_rows = 0;
    bool reference_data_complete = false;
    std::vector<std::string> missing_columns;
    std::vector<std::string> parse_warnings;

    // Time range
    double start_time_sec = 0.0;
    double end_time_sec = 0.0;
    double sample_rate_hz = 0.0;

    // Certification metadata
    std::string chain_of_custody_hash;
    std::chrono::system_clock::time_point parse_timestamp;
};

/**
 * @brief File parser configuration
 */
struct FileParserConfig {
    // Format detection
    FlightDataFileFormat format = FlightDataFileFormat::AUTO_DETECT;

    // CSV parsing options
    char csv_delimiter = ',';
    char csv_quote_char = '"';
    bool csv_has_header = true;
    int csv_skip_lines = 0;
    std::string csv_comment_prefix = "#";

    // Data validation
    bool validate_ranges = true;
    bool validate_rate_of_change = true;
    double max_airspeed_kias = 500.0;
    double max_altitude_ft = 60000.0;
    double max_aoa_deg = 30.0;
    double max_rate_of_change_per_sample = 2.0;  // Multiplier on nominal

    // Time handling
    bool normalize_timestamps = true;  // Start from 0
    double expected_sample_rate_hz = 50.0;
    double max_timestamp_gap_sec = 1.0;

    // Require reference values for sensor fusion acceptance records
    bool require_reference_instrumentation = false;

    // Error handling
    bool skip_invalid_rows = true;
    bool interpolate_missing_values = false;
    double interpolation_max_gap_sec = 0.1;

    // Metadata
    std::string test_id_prefix = "FLT";
    std::string source_identifier;
    std::string test_campaign_id;

    // Certification
    bool compute_chain_of_custody_hash = true;
    bool generate_parse_audit_log = false;
    std::string audit_log_path;
};

/**
 * @brief Progress callback for large file parsing
 */
using ParseProgressCallback = std::function<void(
    double percent_complete,
    uint64_t rows_processed,
    const std::string& status_message)>;

/**
 * @brief Flight test data file parser
 *
 * Parses actual CSV and DAT flight recorder data files and converts
 * them to TestDataTimeSeries format for correlation analysis.
 *
 * DAL: A (certification critical)
 */
class FlightTestFileParser {
public:
    FlightTestFileParser();
    explicit FlightTestFileParser(const FileParserConfig& config);
    virtual ~FlightTestFileParser() = default;

    /**
     * @brief Set parser configuration
     * @param config Parser configuration
     */
    void setConfig(const FileParserConfig& config);

    /**
     * @brief Get current configuration
     * @return Current configuration
     */
    FileParserConfig getConfig() const;

    /**
     * @brief Set column mapping for CSV files
     * @param mapping Column mapping configuration
     */
    void setColumnMapping(const CSVColumnMapping& mapping);

    /**
     * @brief Detect file format
     * @param filepath Path to data file
     * @return Detected format or AUTO_DETECT if unknown
     */
    FlightDataFileFormat detectFormat(const std::string& filepath);

    /**
     * @brief Parse flight test data file
     * @param filepath Path to data file
     * @param scenario_type Expected scenario type
     * @param progress_callback Optional progress callback
     * @return Parse result with data and status
     */
    ParseResult parseFile(
        const std::string& filepath,
        TestScenarioType scenario_type,
        ParseProgressCallback progress_callback = nullptr);

    /**
     * @brief Parse CSV flight test data
     * @param filepath Path to CSV file
     * @param scenario_type Expected scenario type
     * @param progress_callback Optional progress callback
     * @return Parse result
     */
    ParseResult parseCSV(
        const std::string& filepath,
        TestScenarioType scenario_type,
        ParseProgressCallback progress_callback = nullptr);

    /**
     * @brief Parse raw DAT flight recorder data
     * @param filepath Path to DAT file
     * @param scenario_type Expected scenario type
     * @param progress_callback Optional progress callback
     * @return Parse result
     */
    ParseResult parseDAT(
        const std::string& filepath,
        TestScenarioType scenario_type,
        ParseProgressCallback progress_callback = nullptr);

    /**
     * @brief Parse data from memory buffer
     * @param data Raw data buffer
     * @param format Data format
     * @param scenario_type Expected scenario type
     * @return Parse result
     */
    ParseResult parseBuffer(
        const std::vector<uint8_t>& data,
        FlightDataFileFormat format,
        TestScenarioType scenario_type);

    /**
     * @brief Parse data from string (for CSV)
     * @param csv_string CSV content as string
     * @param scenario_type Expected scenario type
     * @return Parse result
     */
    ParseResult parseCSVString(
        const std::string& csv_string,
        TestScenarioType scenario_type);

    /**
     * @brief Validate parsed data against requirements
     * @param data Parsed time series data
     * @return Validation result with details
     */
    struct ValidationResult {
        bool valid = false;
        bool timing_valid = false;
        bool range_valid = false;
        bool continuity_valid = false;
        std::vector<std::string> validation_errors;
        std::vector<std::string> validation_warnings;

        // Timing validation per PR-FCC-01
        double measured_sample_rate_hz = 0.0;
        double min_sample_interval_ms = 0.0;
        double max_sample_interval_ms = 0.0;
        double avg_sample_interval_ms = 0.0;
        bool meets_50hz_requirement = false;

        // Data quality
        double data_completeness_percent = 0.0;
        uint64_t reference_rows = 0;
        uint64_t valid_reference_rows = 0;
        bool reference_data_complete = false;
        int gap_count = 0;
        double max_gap_duration_sec = 0.0;
    };
    ValidationResult validateData(const TestDataTimeSeries& data);

    /**
     * @brief Extract test metadata from file
     * @param filepath Path to data file
     * @return Extracted metadata
     */
    struct FileMetadata {
        std::string filename;
        FlightDataFileFormat format = FlightDataFileFormat::AUTO_DETECT;
        size_t file_size_bytes = 0;
        std::chrono::system_clock::time_point file_modification_time;
        std::string sha256_hash;

        // Parsed header info (if available)
        std::string aircraft_registration;
        std::string aircraft_type;
        std::string flight_number;
        std::string test_pilot;
        std::string recorder_identifier;
        std::string reference_instrument_identifier;
        std::string test_campaign_id;
        std::chrono::system_clock::time_point recording_date;
        std::vector<std::string> available_columns;
        uint64_t estimated_row_count = 0;
    };
    FileMetadata extractMetadata(const std::string& filepath);

    /**
     * @brief Batch parse multiple files
     * @param filepaths Vector of file paths
     * @param scenario_types Corresponding scenario types
     * @param progress_callback Optional progress callback
     * @return Vector of parse results
     */
    std::vector<ParseResult> parseBatch(
        const std::vector<std::string>& filepaths,
        const std::vector<TestScenarioType>& scenario_types,
        ParseProgressCallback progress_callback = nullptr);

    /**
     * @brief Convert FDR frames to TestDataTimeSeries
     * @param frames FDR data frames
     * @param test_id Test identifier
     * @param scenario_type Scenario type
     * @return Converted time series
     */
    TestDataTimeSeries convertFDRFrames(
        const std::vector<ap::flight_test::FDRDataFrame>& frames,
        const std::string& test_id,
        TestScenarioType scenario_type);

    /**
     * @brief Convert telemetry frames to TestDataTimeSeries
     * @param frames Telemetry frames
     * @param test_id Test identifier
     * @param scenario_type Scenario type
     * @return Converted time series
     */
    TestDataTimeSeries convertTelemetryFrames(
        const std::vector<ap::flight_test::TelemetryFrame>& frames,
        const std::string& test_id,
        TestScenarioType scenario_type);

    /**
     * @brief Generate certification evidence from parse results
     * @param results Vector of parse results
     * @param output_path Output file path
     * @return Status code
     */
    ap::StatusCode generateCertificationEvidence(
        const std::vector<ParseResult>& results,
        const std::string& output_path);

protected:
    /**
     * @brief Parse CSV header row
     * @param header_line Header line string
     * @return Column name to index mapping
     */
    std::map<std::string, int> parseCSVHeader(const std::string& header_line);

    /**
     * @brief Parse CSV data row
     * @param row_line Row line string
     * @param column_indices Column mapping
     * @param point Output data point
     * @return true if row parsed successfully
     */
    bool parseCSVRow(
        const std::string& row_line,
        const std::map<std::string, int>& column_indices,
        GenericTestDataPoint& point);

    /**
     * @brief Split CSV line into fields
     * @param line Input line
     * @return Vector of field values
     */
    std::vector<std::string> splitCSVLine(const std::string& line);

    /**
     * @brief Validate data point ranges
     * @param point Data point to validate
     * @return true if within valid ranges
     */
    bool validatePointRanges(const GenericTestDataPoint& point);

    /**
     * @brief Detect flight phase from aircraft state
     * @param state Aircraft state snapshot
     * @return Detected flight phase
     */
    FlightPhase detectFlightPhase(const AircraftStateSnapshot& state);

    /**
     * @brief Compute SHA-256 hash of file
     * @param filepath File path
     * @return Hex encoded hash string
     */
    std::string computeFileHash(const std::string& filepath);

    /**
     * @brief Parse ARINC 717 binary frame
     * @param data Raw frame data
     * @param point Output data point
     * @return true if parsed successfully
     */
    bool parseARINC717Frame(
        const std::vector<uint8_t>& data,
        GenericTestDataPoint& point);

    void applyMetadataLine(TestDataTimeSeries& data, const std::string& line);

    /**
     * @brief Interpolate missing values
     * @param points Data points vector
     */
    void interpolateMissingValues(std::vector<GenericTestDataPoint>& points);

private:
    FileParserConfig config_;
    CSVColumnMapping column_mapping_;

    // Parsing state
    std::string current_file_path_;
    uint64_t current_row_number_ = 0;
    std::vector<std::string> parse_errors_;
    std::vector<std::string> parse_warnings_;
};

/**
 * @brief Factory function to create file parser
 * @return Unique pointer to parser instance
 */
std::unique_ptr<FlightTestFileParser> createFlightTestFileParser();

/**
 * @brief Standard CSV format presets
 */
namespace CSVFormatPresets {
    /**
     * @brief Get EUROCAE ED-112A compliant configuration
     */
    FileParserConfig getEUROCAEED112AConfig();

    /**
     * @brief Get ARINC 717 decoded CSV configuration
     */
    FileParserConfig getARINC717DecodedConfig();

    /**
     * @brief Get telemetry ground station export configuration
     */
    FileParserConfig getTelemetryExportConfig();

    /**
     * @brief Get test campaign data configuration
     */
    FileParserConfig getTestCampaignConfig();
}

/**
 * @brief Utility functions for flight test file handling
 */
namespace FlightTestFileUtils {
    /**
     * @brief Check if file exists and is readable
     * @param filepath File path
     * @return true if file is accessible
     */
    bool isFileAccessible(const std::string& filepath);

    /**
     * @brief Get file extension
     * @param filepath File path
     * @return Lowercase file extension without dot
     */
    std::string getFileExtension(const std::string& filepath);

    /**
     * @brief Determine if file is likely CSV
     * @param filepath File path
     * @return true if file appears to be CSV
     */
    bool isLikelyCSV(const std::string& filepath);

    /**
     * @brief Determine if file is likely DAT
     * @param filepath File path
     * @return true if file appears to be DAT
     */
    bool isLikelyDAT(const std::string& filepath);

    /**
     * @brief Count lines in file
     * @param filepath File path
     * @return Number of lines
     */
    uint64_t countFileLines(const std::string& filepath);

    /**
     * @brief Read file header lines
     * @param filepath File path
     * @param num_lines Number of lines to read
     * @return Vector of header lines
     */
    std::vector<std::string> readHeaderLines(
        const std::string& filepath,
        int num_lines = 10);

    /**
     * @brief Convert timestamp string to seconds
     * @param timestamp_str Timestamp string
     * @param format Timestamp format (strptime style)
     * @return Seconds since epoch, or nullopt if parse failed
     */
    std::optional<double> parseTimestamp(
        const std::string& timestamp_str,
        const std::string& format = "");

    /**
     * @brief Validate ARINC 717 sync word
     * @param data Frame data
     * @return true if sync word is valid
     */
    bool validateARINC717Sync(const std::vector<uint8_t>& data);
}

} // namespace flight_test_correlation

#endif // FLIGHT_TEST_FILE_PARSER_H
