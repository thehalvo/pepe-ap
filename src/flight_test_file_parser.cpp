#include "flight_test_file_parser.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <filesystem>
#include <regex>
#include <cctype>
#include <ctime>
#include <limits>
#include <set>
#include <utility>
#include <openssl/evp.h>

namespace flight_test_correlation {

namespace {

std::string trimText(std::string value) {
    const auto first = value.find_first_not_of(" \t\r\n\"");
    if (first == std::string::npos) {
        return {};
    }
    const auto last = value.find_last_not_of(" \t\r\n\"");
    return value.substr(first, last - first + 1);
}

std::string lowerText(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(),
        [](unsigned char character) {
            return static_cast<char>(std::tolower(character));
        });
    return value;
}

std::string normalizeMetadataKey(std::string value) {
    value = lowerText(trimText(std::move(value)));
    for (char& character : value) {
        if (character == ' ' || character == '\t' || character == '-') {
            character = '_';
        }
    }
    return value;
}

bool parseBooleanText(const std::string& value) {
    const std::string normalized = lowerText(trimText(value));
    return normalized == "true" || normalized == "1" ||
           normalized == "yes" || normalized == "on" ||
           normalized == "flight_test" || normalized == "actual";
}

bool hasFiniteValue(double value) {
    return std::isfinite(value);
}

}

// CSVColumnMapping static methods
CSVColumnMapping CSVColumnMapping::createARINC717Mapping() {
    CSVColumnMapping mapping;
    // ARINC 717 standard parameter names
    mapping.timestamp_column = "elapsed_time";
    mapping.timestamp_is_epoch_seconds = false;
    mapping.airspeed_column = "computed_airspeed";
    mapping.altitude_column = "baro_corrected_altitude";
    mapping.aoa_column = "angle_of_attack_1";
    mapping.pitch_column = "pitch_attitude";
    mapping.roll_column = "roll_attitude";
    mapping.yaw_column = "magnetic_heading";
    mapping.pitch_rate_column = "pitch_rate";
    mapping.roll_rate_column = "roll_rate";
    mapping.yaw_rate_column = "yaw_rate";
    mapping.vertical_speed_column = "vertical_speed";
    mapping.load_factor_column = "normal_acceleration";
    mapping.elevator_column = "elevator_position";
    mapping.aileron_column = "aileron_position_left";
    mapping.rudder_column = "rudder_position";
    mapping.pilot_pitch_column = "control_column_position";
    mapping.pilot_roll_column = "control_wheel_position";
    mapping.pilot_yaw_column = "rudder_pedal_position";
    mapping.fep_active_column = "fep_engaged";
    mapping.sps_active_column = "stall_warning_active";
    mapping.stick_shaker_column = "stick_shaker";
    mapping.stick_pusher_column = "stick_pusher";
    mapping.temperature_column = "total_air_temperature";
    mapping.pressure_altitude_column = "pressure_altitude";
    mapping.flight_phase_column = "flight_phase_discrete";
    mapping.reference_airspeed_column = "reference_computed_airspeed";
    mapping.reference_altitude_column = "reference_baro_corrected_altitude";
    mapping.reference_aoa_column = "reference_angle_of_attack";
    mapping.reference_pitch_column = "reference_pitch_attitude";
    mapping.reference_roll_column = "reference_roll_attitude";
    mapping.reference_yaw_column = "reference_magnetic_heading";
    mapping.reference_valid_column = "reference_instrument_valid";
    return mapping;
}

CSVColumnMapping CSVColumnMapping::createTelemetryExportMapping() {
    CSVColumnMapping mapping;
    mapping.timestamp_column = "time_sec";
    mapping.timestamp_is_epoch_seconds = true;
    mapping.airspeed_column = "ias_kts";
    mapping.altitude_column = "alt_ft_msl";
    mapping.aoa_column = "alpha_deg";
    mapping.pitch_column = "theta_deg";
    mapping.roll_column = "phi_deg";
    mapping.yaw_column = "psi_deg";
    mapping.pitch_rate_column = "q_dps";
    mapping.roll_rate_column = "p_dps";
    mapping.yaw_rate_column = "r_dps";
    mapping.vertical_speed_column = "hdot_fpm";
    mapping.load_factor_column = "nz_g";
    mapping.elevator_column = "delta_e_deg";
    mapping.aileron_column = "delta_a_deg";
    mapping.rudder_column = "delta_r_deg";
    mapping.fep_active_column = "fep_status";
    mapping.sps_active_column = "sps_status";
    mapping.stick_shaker_column = "shaker_on";
    mapping.stick_pusher_column = "pusher_on";
    mapping.fcc_cycle_time_column = "fcc_dt_ms";
    mapping.fep_response_time_column = "fep_latency_ms";
    mapping.sps_response_time_column = "sps_latency_ms";
    mapping.reference_airspeed_column = "reference_ias_kts";
    mapping.reference_altitude_column = "reference_alt_ft_msl";
    mapping.reference_aoa_column = "reference_alpha_deg";
    mapping.reference_pitch_column = "reference_theta_deg";
    mapping.reference_roll_column = "reference_phi_deg";
    mapping.reference_yaw_column = "reference_psi_deg";
    mapping.reference_valid_column = "reference_valid";
    return mapping;
}

CSVColumnMapping CSVColumnMapping::createTestCampaignMapping() {
    CSVColumnMapping mapping;
    mapping.timestamp_column = "timestamp_utc";
    mapping.timestamp_is_epoch_seconds = false;
    mapping.timestamp_format = "%Y-%m-%d %H:%M:%S";
    mapping.airspeed_column = "indicated_airspeed_kias";
    mapping.altitude_column = "altitude_msl_ft";
    mapping.aoa_column = "angle_of_attack_deg";
    mapping.pitch_column = "pitch_attitude_deg";
    mapping.roll_column = "roll_attitude_deg";
    mapping.yaw_column = "heading_deg";
    mapping.pitch_rate_column = "pitch_rate_deg_s";
    mapping.roll_rate_column = "roll_rate_deg_s";
    mapping.yaw_rate_column = "yaw_rate_deg_s";
    mapping.vertical_speed_column = "vertical_speed_fpm";
    mapping.load_factor_column = "normal_load_g";
    mapping.elevator_column = "elevator_position_deg";
    mapping.aileron_column = "aileron_position_deg";
    mapping.rudder_column = "rudder_position_deg";
    mapping.fep_active_column = "envelope_protection_active";
    mapping.sps_active_column = "stall_protection_active";
    mapping.stick_shaker_column = "stick_shaker_engaged";
    mapping.stick_pusher_column = "stick_pusher_engaged";
    mapping.temperature_column = "outside_air_temp_c";
    mapping.turbulence_column = "turbulence_index";
    mapping.flight_phase_column = "flight_phase";
    return mapping;
}

// FlightTestFileParser implementation
FlightTestFileParser::FlightTestFileParser()
    : config_()
    , column_mapping_() {
}

FlightTestFileParser::FlightTestFileParser(const FileParserConfig& config)
    : config_(config)
    , column_mapping_() {
}

void FlightTestFileParser::setConfig(const FileParserConfig& config) {
    config_ = config;
}

FileParserConfig FlightTestFileParser::getConfig() const {
    return config_;
}

void FlightTestFileParser::setColumnMapping(const CSVColumnMapping& mapping) {
    column_mapping_ = mapping;
}

FlightDataFileFormat FlightTestFileParser::detectFormat(const std::string& filepath) {
    if (!FlightTestFileUtils::isFileAccessible(filepath)) {
        return FlightDataFileFormat::AUTO_DETECT;
    }

    std::string extension = FlightTestFileUtils::getFileExtension(filepath);

    // Check by extension first
    if (extension == "csv") {
        // Read first few lines to determine CSV type
        auto header_lines = FlightTestFileUtils::readHeaderLines(filepath, 5);
        if (header_lines.empty()) {
            return FlightDataFileFormat::CSV_STANDARD;
        }

        // Check for EUROCAE ED-112A markers
        for (const auto& line : header_lines) {
            if (line.find("ED-112A") != std::string::npos ||
                line.find("EUROCAE") != std::string::npos) {
                return FlightDataFileFormat::CSV_EUROCAE_ED112A;
            }
            if (line.find("ARINC717") != std::string::npos ||
                line.find("computed_airspeed") != std::string::npos) {
                return FlightDataFileFormat::CSV_ARINC_717_DECODED;
            }
            if (line.find("telemetry") != std::string::npos ||
                line.find("ground_station") != std::string::npos) {
                return FlightDataFileFormat::CSV_TELEMETRY_EXPORT;
            }
        }
        return FlightDataFileFormat::CSV_STANDARD;
    } else if (extension == "dat" || extension == "raw" || extension == "bin") {
        // Read first bytes to detect binary format
        std::ifstream file(filepath, std::ios::binary);
        if (!file) {
            return FlightDataFileFormat::DAT_RAW_FDR;
        }

        std::vector<uint8_t> header(64);
        file.read(reinterpret_cast<char*>(header.data()), 64);

        // Check for ARINC 717 sync word (0x247)
        if (header.size() >= 2) {
            uint16_t sync_word = (static_cast<uint16_t>(header[0]) << 4) |
                                 ((header[1] >> 4) & 0x0F);
            if (sync_word == 0x247) {
                return FlightDataFileFormat::DAT_ARINC_717;
            }
        }

        // Check for IRIG 106 header
        if (header.size() >= 4 &&
            header[0] == 0x25 && header[1] == 0xEB) {
            return FlightDataFileFormat::DAT_IRIG_106;
        }

        return FlightDataFileFormat::DAT_RAW_FDR;
    }

    return FlightDataFileFormat::AUTO_DETECT;
}

ParseResult FlightTestFileParser::parseFile(
    const std::string& filepath,
    TestScenarioType scenario_type,
    ParseProgressCallback progress_callback) {

    ParseResult result;
    result.parse_timestamp = std::chrono::system_clock::now();

    if (!FlightTestFileUtils::isFileAccessible(filepath)) {
        result.success = false;
        result.error_message = "File not accessible: " + filepath;
        return result;
    }

    // Detect format if auto detect
    FlightDataFileFormat format = config_.format;
    if (format == FlightDataFileFormat::AUTO_DETECT) {
        format = detectFormat(filepath);
    }

    const CSVColumnMapping previous_mapping = column_mapping_;
    if (format == FlightDataFileFormat::CSV_ARINC_717_DECODED) {
        column_mapping_ = CSVColumnMapping::createARINC717Mapping();
    } else if (format == FlightDataFileFormat::CSV_TELEMETRY_EXPORT) {
        column_mapping_ = CSVColumnMapping::createTelemetryExportMapping();
    } else if (format == FlightDataFileFormat::CSV_EUROCAE_ED112A) {
        column_mapping_ = CSVColumnMapping::createTestCampaignMapping();
    }

    // Route to appropriate parser
    ParseResult parsed_result;
    switch (format) {
        case FlightDataFileFormat::CSV_STANDARD:
        case FlightDataFileFormat::CSV_EUROCAE_ED112A:
        case FlightDataFileFormat::CSV_ARINC_717_DECODED:
        case FlightDataFileFormat::CSV_TELEMETRY_EXPORT:
            parsed_result = parseCSV(filepath, scenario_type, progress_callback);
            break;

        case FlightDataFileFormat::DAT_RAW_FDR:
        case FlightDataFileFormat::DAT_ARINC_717:
        case FlightDataFileFormat::DAT_ARINC_767:
        case FlightDataFileFormat::DAT_QAR_RAW:
        case FlightDataFileFormat::DAT_IRIG_106:
            parsed_result = parseDAT(filepath, scenario_type, progress_callback);
            break;

        default:
            result.success = false;
            result.error_message = "Unsupported file format";
            column_mapping_ = previous_mapping;
            return result;
    }
    column_mapping_ = previous_mapping;
    return parsed_result;
}

ParseResult FlightTestFileParser::parseCSV(
    const std::string& filepath,
    TestScenarioType scenario_type,
    ParseProgressCallback progress_callback) {

    ParseResult result;
    result.parse_timestamp = std::chrono::system_clock::now();
    current_file_path_ = filepath;
    current_row_number_ = 0;
    parse_errors_.clear();
    parse_warnings_.clear();

    std::ifstream file(filepath);
    if (!file) {
        result.success = false;
        result.error_message = "Failed to open file: " + filepath;
        return result;
    }

    file.seekg(0, std::ios::end);
    const std::streamoff file_size_stream = file.tellg();
    const size_t file_size = file_size_stream > 0 ?
        static_cast<size_t>(file_size_stream) : 1U;
    file.seekg(0, std::ios::beg);

    // Initialize result data structure
    result.data.test_id = config_.test_id_prefix + "_" +
                          std::filesystem::path(filepath).stem().string();
    result.data.scenario_type = scenario_type;
    result.data.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;
    result.data.source_identifier = config_.source_identifier.empty() ?
        filepath : config_.source_identifier;
    result.data.test_campaign_id = config_.test_campaign_id;
    if (config_.compute_chain_of_custody_hash) {
        result.chain_of_custody_hash = computeFileHash(filepath);
        result.data.source_file_hash = result.chain_of_custody_hash;
    }

    std::string line;

    for (int i = 0; i < config_.csv_skip_lines && std::getline(file, line); ++i) {
        current_row_number_++;
        if (!config_.csv_comment_prefix.empty() &&
            line.find(config_.csv_comment_prefix) == 0) {
            applyMetadataLine(result.data, line);
        }
    }

    std::map<std::string, int> column_indices;
    bool header_found = !config_.csv_has_header;
    if (config_.csv_has_header) {
        while (std::getline(file, line)) {
            current_row_number_++;
            if (!config_.csv_comment_prefix.empty() &&
                line.find(config_.csv_comment_prefix) == 0) {
                applyMetadataLine(result.data, line);
                result.skipped_rows++;
                continue;
            }
            if (line.empty() || std::all_of(line.begin(), line.end(),
                                            [](unsigned char character) {
                                                return std::isspace(character) != 0;
                                            })) {
                result.skipped_rows++;
                continue;
            }
            column_indices = parseCSVHeader(line);
            header_found = true;
            break;
        }
    }

    if (!header_found) {
        result.error_message = "CSV header not found: " + filepath;
        return result;
    }

    auto requireColumn = [&](const std::string& column) {
        if (column.empty()) {
            return;
        }
        if (column_indices.find(column) == column_indices.end()) {
            std::string lower = lowerText(column);
            if (column_indices.find(lower) == column_indices.end()) {
                result.missing_columns.push_back(column);
            }
        }
    };
    requireColumn(column_mapping_.timestamp_column);
    requireColumn(column_mapping_.airspeed_column);
    requireColumn(column_mapping_.altitude_column);

    double first_timestamp = std::numeric_limits<double>::quiet_NaN();
    double last_timestamp = std::numeric_limits<double>::quiet_NaN();
    size_t bytes_read = 0;

    while (std::getline(file, line)) {
        current_row_number_++;
        bytes_read += line.size() + 1;
        result.total_rows_processed++;

        if (!config_.csv_comment_prefix.empty() &&
            line.find(config_.csv_comment_prefix) == 0) {
            applyMetadataLine(result.data, line);
            result.skipped_rows++;
            continue;
        }

        if (line.empty() || std::all_of(line.begin(), line.end(),
                                        [](unsigned char character) {
                                            return std::isspace(character) != 0;
                                        })) {
            result.skipped_rows++;
            continue;
        }

        // Parse row
        GenericTestDataPoint point;
        point.test_id = result.data.test_id;
        point.scenario_type = scenario_type;
        point.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;

        if (parseCSVRow(line, column_indices, point)) {
            if (config_.validate_ranges && !validatePointRanges(point)) {
                result.invalid_rows++;
                if (config_.skip_invalid_rows) {
                    continue;
                }
            }

            if (!hasFiniteValue(first_timestamp)) {
                first_timestamp = point.timestamp_sec;
            }
            last_timestamp = point.timestamp_sec;

            result.data.data_points.push_back(point);
            result.valid_rows++;
            if (point.has_reference_state) {
                result.valid_reference_rows++;
            }
        } else {
            result.invalid_rows++;
            if (!config_.skip_invalid_rows) {
                result.parse_warnings.push_back(
                    "Parse error at row " + std::to_string(current_row_number_));
            }
        }

        if (progress_callback && result.total_rows_processed % 1000 == 0) {
            double percent = 100.0 * bytes_read / file_size;
            progress_callback(percent, result.total_rows_processed, "Parsing CSV data");
        }
    }

    if (config_.normalize_timestamps && hasFiniteValue(first_timestamp)) {
        for (auto& point : result.data.data_points) {
            point.timestamp_sec -= first_timestamp;
            point.state.timestamp_sec -= first_timestamp;
            if (point.has_reference_state) {
                point.reference_state.timestamp_sec -= first_timestamp;
            }
        }
        last_timestamp -= first_timestamp;
        first_timestamp = 0.0;
    }

    if (result.data.data_points.size() > 1 &&
        hasFiniteValue(first_timestamp) && hasFiniteValue(last_timestamp) &&
        last_timestamp > first_timestamp) {
        double duration = last_timestamp - first_timestamp;
        result.sample_rate_hz = (result.data.data_points.size() - 1) / duration;
    }

    if (config_.interpolate_missing_values) {
        interpolateMissingValues(result.data.data_points);
    }

    result.start_time_sec = first_timestamp;
    result.end_time_sec = last_timestamp;
    if (hasFiniteValue(first_timestamp) && hasFiniteValue(last_timestamp) &&
        last_timestamp >= first_timestamp) {
        result.data.test_duration_sec = last_timestamp - first_timestamp;
    }

    if (!result.data.data_points.empty()) {
        double sum_temp = 0.0;
        double sum_alt = 0.0;
        double sum_turb = 0.0;
        size_t count_temp = 0;
        size_t count_alt = 0;
        size_t count_turb = 0;
        for (const auto& point : result.data.data_points) {
            if (hasFiniteValue(point.state.environment.temperature_celsius)) {
                sum_temp += point.state.environment.temperature_celsius;
                count_temp++;
            }
            if (hasFiniteValue(point.state.environment.pressure_altitude_ft)) {
                sum_alt += point.state.environment.pressure_altitude_ft;
                count_alt++;
            }
            if (hasFiniteValue(point.state.environment.turbulence_level)) {
                sum_turb += point.state.environment.turbulence_level;
                count_turb++;
            }
        }
        if (count_temp > 0) {
            result.data.avg_environment.temperature_celsius = sum_temp / count_temp;
        }
        if (count_alt > 0) {
            result.data.avg_environment.pressure_altitude_ft = sum_alt / count_alt;
        }
        if (count_turb > 0) {
            result.data.avg_environment.turbulence_level = sum_turb / count_turb;
        }
    }

    std::map<FlightPhase, int> phase_counts;
    for (const auto& point : result.data.data_points) {
        phase_counts[point.state.phase]++;
    }
    if (!phase_counts.empty()) {
        result.data.primary_phase = std::max_element(
            phase_counts.begin(), phase_counts.end(),
            [](const auto& a, const auto& b) { return a.second < b.second; }
        )->first;
    }

    const uint64_t csv_data_rows = result.valid_rows + result.invalid_rows;
    if (csv_data_rows > 0) {
        result.data_completeness_percent = std::min(
            100.0, 100.0 * result.valid_rows / csv_data_rows);
    }
    result.reference_rows = result.data.data_points.size();
    result.reference_data_complete = result.reference_rows > 0 &&
        result.valid_reference_rows == result.reference_rows;

    if (!result.data.actual_flight_recording &&
        !result.data.aircraft_registration.empty() &&
        !result.data.flight_number.empty()) {
        result.data.actual_flight_recording = true;
    }
    result.data.provenance_complete =
        result.data.actual_flight_recording &&
        !result.data.aircraft_registration.empty() &&
        !result.data.flight_number.empty() &&
        !result.chain_of_custody_hash.empty();
    if (result.data.actual_flight_recording && !result.data.provenance_complete) {
        result.parse_warnings.push_back(
            "Flight recording provenance is incomplete for certification use");
    }
    if (config_.require_reference_instrumentation &&
        !result.reference_data_complete) {
        result.parse_warnings.push_back(
            "Reference instrumentation data is required but incomplete");
    }

    result.success = result.valid_rows > 0 && result.missing_columns.empty() &&
        (!config_.require_reference_instrumentation || result.reference_data_complete);
    if (!result.success) {
        if (result.error_message.empty()) {
            result.error_message = result.valid_rows == 0 ?
                "No valid data rows parsed" :
                "CSV data does not satisfy the configured import requirements";
        }
    }

    // Copy warnings
    result.parse_warnings.insert(result.parse_warnings.end(),
                                  parse_warnings_.begin(), parse_warnings_.end());

    // Final progress callback
    if (progress_callback) {
        progress_callback(100.0, result.total_rows_processed, "Parse complete");
    }

    return result;
}

ParseResult FlightTestFileParser::parseDAT(
    const std::string& filepath,
    TestScenarioType scenario_type,
    ParseProgressCallback progress_callback) {

    ParseResult result;
    result.parse_timestamp = std::chrono::system_clock::now();

    std::ifstream file(filepath, std::ios::binary);
    if (!file) {
        result.success = false;
        result.error_message = "Failed to open DAT file: " + filepath;
        return result;
    }

    file.seekg(0, std::ios::end);
    const std::streamoff file_size_stream = file.tellg();
    const size_t file_size = file_size_stream > 0 ?
        static_cast<size_t>(file_size_stream) : 0U;
    file.seekg(0, std::ios::beg);

    if (file_size == 0) {
        result.error_message = "DAT file is empty: " + filepath;
        return result;
    }

    // Read entire file into buffer
    std::vector<uint8_t> buffer(file_size);
    file.read(reinterpret_cast<char*>(buffer.data()), file_size);

    // Initialize result
    result.data.test_id = config_.test_id_prefix + "_" +
                          std::filesystem::path(filepath).stem().string();
    result.data.scenario_type = scenario_type;
    result.data.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;
    result.data.source_identifier = config_.source_identifier.empty() ?
        filepath : config_.source_identifier;
    if (config_.compute_chain_of_custody_hash) {
        result.chain_of_custody_hash = computeFileHash(filepath);
        result.data.source_file_hash = result.chain_of_custody_hash;
    }

    const size_t FRAME_SIZE = 64;
    size_t num_frames = file_size / FRAME_SIZE;

    double timestamp = 0.0;
    const double time_increment = config_.expected_sample_rate_hz > 0.0 ?
        1.0 / config_.expected_sample_rate_hz : 0.0;

    for (size_t i = 0; i < num_frames; ++i) {
        std::vector<uint8_t> frame_data(
            buffer.begin() + i * FRAME_SIZE,
            buffer.begin() + (i + 1) * FRAME_SIZE
        );

        GenericTestDataPoint point;
        point.test_id = result.data.test_id;
        point.scenario_type = scenario_type;
        point.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;
        point.timestamp_sec = timestamp;
        point.state.timestamp_sec = timestamp;

        if (parseARINC717Frame(frame_data, point)) {
            point.state.phase = detectFlightPhase(point.state);
            result.data.data_points.push_back(point);
            result.valid_rows++;
            result.valid_reference_rows += point.has_reference_state ? 1U : 0U;
        } else {
            result.invalid_rows++;
        }

        result.total_rows_processed++;
        timestamp += time_increment;

        // Report progress
        if (progress_callback && i % 1000 == 0) {
            double percent = 100.0 * i / num_frames;
            progress_callback(percent, i, "Parsing DAT frames");
        }
    }

    // Set time range
    if (!result.data.data_points.empty()) {
        result.start_time_sec = result.data.data_points.front().timestamp_sec;
        result.end_time_sec = result.data.data_points.back().timestamp_sec;
        result.data.test_duration_sec = result.end_time_sec - result.start_time_sec;
        result.sample_rate_hz = config_.expected_sample_rate_hz;
    }

    // Compute data completeness
    if (result.total_rows_processed > 0) {
        result.data_completeness_percent =
            100.0 * result.valid_rows / result.total_rows_processed;
    }

    result.reference_rows = result.data.data_points.size();
    result.reference_data_complete = result.reference_rows > 0 &&
        result.valid_reference_rows == result.reference_rows;

    if (result.data.actual_flight_recording &&
        result.data.provenance_complete == false) {
        result.parse_warnings.push_back(
            "Flight recording provenance is incomplete for certification use");
    }
    if (config_.require_reference_instrumentation &&
        !result.reference_data_complete) {
        result.parse_warnings.push_back(
            "Reference instrumentation data is required but incomplete");
    }

    result.success = result.valid_rows > 0 &&
        (!config_.require_reference_instrumentation || result.reference_data_complete);
    if (!result.success) {
        result.error_message = "No valid DAT frames parsed";
    }

    if (progress_callback) {
        progress_callback(100.0, result.total_rows_processed, "Parse complete");
    }

    return result;
}

ParseResult FlightTestFileParser::parseBuffer(
    const std::vector<uint8_t>& data,
    FlightDataFileFormat format,
    TestScenarioType scenario_type) {

    ParseResult result;
    result.parse_timestamp = std::chrono::system_clock::now();

    if (data.empty()) {
        result.success = false;
        result.error_message = "Empty data buffer";
        return result;
    }

    // For CSV formats, convert to string and use parseCSVString
    if (format == FlightDataFileFormat::CSV_STANDARD ||
        format == FlightDataFileFormat::CSV_EUROCAE_ED112A ||
        format == FlightDataFileFormat::CSV_ARINC_717_DECODED ||
        format == FlightDataFileFormat::CSV_TELEMETRY_EXPORT) {

        std::string csv_string(data.begin(), data.end());
        const CSVColumnMapping previous_mapping = column_mapping_;
        if (format == FlightDataFileFormat::CSV_ARINC_717_DECODED) {
            column_mapping_ = CSVColumnMapping::createARINC717Mapping();
        } else if (format == FlightDataFileFormat::CSV_TELEMETRY_EXPORT) {
            column_mapping_ = CSVColumnMapping::createTelemetryExportMapping();
        } else if (format == FlightDataFileFormat::CSV_EUROCAE_ED112A) {
            column_mapping_ = CSVColumnMapping::createTestCampaignMapping();
        }
        ParseResult parsed_result = parseCSVString(csv_string, scenario_type);
        column_mapping_ = previous_mapping;
        return parsed_result;
    }

    // For binary formats, process directly
    result.data.test_id = config_.test_id_prefix + "_buffer";
    result.data.scenario_type = scenario_type;
    result.data.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;
    result.data.source_identifier = "memory";

    const size_t FRAME_SIZE = 64;
    size_t num_frames = data.size() / FRAME_SIZE;
    double timestamp = 0.0;
    const double time_increment = config_.expected_sample_rate_hz > 0.0 ?
        1.0 / config_.expected_sample_rate_hz : 0.0;

    for (size_t i = 0; i < num_frames; ++i) {
        std::vector<uint8_t> frame_data(
            data.begin() + i * FRAME_SIZE,
            data.begin() + (i + 1) * FRAME_SIZE
        );

        GenericTestDataPoint point;
        point.test_id = result.data.test_id;
        point.scenario_type = scenario_type;
        point.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;
        point.timestamp_sec = timestamp;
        point.state.timestamp_sec = timestamp;

        if (parseARINC717Frame(frame_data, point)) {
            point.state.phase = detectFlightPhase(point.state);
            result.data.data_points.push_back(point);
            result.valid_rows++;
        } else {
            result.invalid_rows++;
        }

        result.total_rows_processed++;
        timestamp += time_increment;
    }

    if (!result.data.data_points.empty()) {
        result.start_time_sec = result.data.data_points.front().timestamp_sec;
        result.end_time_sec = result.data.data_points.back().timestamp_sec;
        result.data.test_duration_sec = result.end_time_sec - result.start_time_sec;
        result.sample_rate_hz = config_.expected_sample_rate_hz;
    }
    result.data_completeness_percent = result.total_rows_processed > 0 ?
        100.0 * result.valid_rows / result.total_rows_processed : 0.0;
    result.success = result.valid_rows > 0;
    if (!result.success) {
        result.error_message = "No valid frames parsed from memory data";
    }
    return result;
}

ParseResult FlightTestFileParser::parseCSVString(
    const std::string& csv_string,
    TestScenarioType scenario_type) {

    ParseResult result;
    result.parse_timestamp = std::chrono::system_clock::now();

    std::istringstream stream(csv_string);
    std::string line;

    result.data.test_id = config_.test_id_prefix + "_string";
    result.data.scenario_type = scenario_type;
    result.data.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;
    result.data.source_identifier = "memory";

    for (int i = 0; i < config_.csv_skip_lines && std::getline(stream, line); ++i) {
        if (!config_.csv_comment_prefix.empty() &&
            line.find(config_.csv_comment_prefix) == 0) {
            applyMetadataLine(result.data, line);
        }
    }

    std::map<std::string, int> column_indices;
    bool header_found = !config_.csv_has_header;
    if (config_.csv_has_header) {
        while (std::getline(stream, line)) {
            if (!config_.csv_comment_prefix.empty() &&
                line.find(config_.csv_comment_prefix) == 0) {
                applyMetadataLine(result.data, line);
                result.skipped_rows++;
                continue;
            }
            if (line.empty() || std::all_of(line.begin(), line.end(),
                                            [](unsigned char character) {
                                                return std::isspace(character) != 0;
                                            })) {
                result.skipped_rows++;
                continue;
            }
            column_indices = parseCSVHeader(line);
            header_found = true;
            break;
        }
    }

    if (!header_found) {
        result.error_message = "CSV header not found in memory data";
        return result;
    }

    auto requireColumn = [&](const std::string& column) {
        if (column.empty()) {
            return;
        }
        if (column_indices.find(column) == column_indices.end() &&
            column_indices.find(lowerText(column)) == column_indices.end()) {
            result.missing_columns.push_back(column);
        }
    };
    requireColumn(column_mapping_.timestamp_column);
    requireColumn(column_mapping_.airspeed_column);
    requireColumn(column_mapping_.altitude_column);

    double first_timestamp = std::numeric_limits<double>::quiet_NaN();
    double last_timestamp = std::numeric_limits<double>::quiet_NaN();

    while (std::getline(stream, line)) {
        result.total_rows_processed++;

        if (!config_.csv_comment_prefix.empty() &&
            line.find(config_.csv_comment_prefix) == 0) {
            applyMetadataLine(result.data, line);
            result.skipped_rows++;
            continue;
        }
        if (line.empty() || std::all_of(line.begin(), line.end(),
                                        [](unsigned char character) {
                                            return std::isspace(character) != 0;
                                        })) {
            result.skipped_rows++;
            continue;
        }

        GenericTestDataPoint point;
        point.test_id = result.data.test_id;
        point.scenario_type = scenario_type;
        point.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;

        if (parseCSVRow(line, column_indices, point)) {
            if (config_.validate_ranges && !validatePointRanges(point)) {
                result.invalid_rows++;
                if (config_.skip_invalid_rows) {
                    continue;
                }
            }
            if (!hasFiniteValue(first_timestamp)) {
                first_timestamp = point.timestamp_sec;
            }
            last_timestamp = point.timestamp_sec;
            result.data.data_points.push_back(point);
            result.valid_rows++;
            if (point.has_reference_state) {
                result.valid_reference_rows++;
            }
        } else {
            result.invalid_rows++;
        }
    }

    if (config_.normalize_timestamps && hasFiniteValue(first_timestamp)) {
        for (auto& point : result.data.data_points) {
            point.timestamp_sec -= first_timestamp;
            point.state.timestamp_sec -= first_timestamp;
            if (point.has_reference_state) {
                point.reference_state.timestamp_sec -= first_timestamp;
            }
        }
        last_timestamp -= first_timestamp;
        first_timestamp = 0.0;
    }

    result.start_time_sec = hasFiniteValue(first_timestamp) ? first_timestamp : 0.0;
    result.end_time_sec = hasFiniteValue(last_timestamp) ? last_timestamp : 0.0;
    result.data.test_duration_sec = result.end_time_sec - result.start_time_sec;

    if (result.data.data_points.size() > 1 && result.data.test_duration_sec > 0.0) {
        result.sample_rate_hz = (result.data.data_points.size() - 1) /
                                result.data.test_duration_sec;
    }

    result.reference_rows = result.data.data_points.size();
    result.reference_data_complete = result.reference_rows > 0 &&
        result.reference_rows == result.valid_reference_rows;
    std::map<FlightPhase, int> phase_counts;
    double temperature_sum = 0.0;
    double altitude_sum = 0.0;
    double turbulence_sum = 0.0;
    size_t temperature_count = 0;
    size_t altitude_count = 0;
    size_t turbulence_count = 0;
    for (const auto& point : result.data.data_points) {
        phase_counts[point.state.phase]++;
        if (hasFiniteValue(point.state.environment.temperature_celsius)) {
            temperature_sum += point.state.environment.temperature_celsius;
            temperature_count++;
        }
        if (hasFiniteValue(point.state.environment.pressure_altitude_ft)) {
            altitude_sum += point.state.environment.pressure_altitude_ft;
            altitude_count++;
        }
        if (hasFiniteValue(point.state.environment.turbulence_level)) {
            turbulence_sum += point.state.environment.turbulence_level;
            turbulence_count++;
        }
    }
    if (!phase_counts.empty()) {
        result.data.primary_phase = std::max_element(
            phase_counts.begin(), phase_counts.end(),
            [](const auto& first, const auto& second) {
                return first.second < second.second;
            })->first;
    }
    if (temperature_count > 0) {
        result.data.avg_environment.temperature_celsius =
            temperature_sum / temperature_count;
    }
    if (altitude_count > 0) {
        result.data.avg_environment.pressure_altitude_ft =
            altitude_sum / altitude_count;
    }
    if (turbulence_count > 0) {
        result.data.avg_environment.turbulence_level =
            turbulence_sum / turbulence_count;
    }
    const uint64_t csv_data_rows = result.valid_rows + result.invalid_rows;
    result.data_completeness_percent = csv_data_rows > 0 ?
        std::min(100.0, 100.0 * result.valid_rows / csv_data_rows) : 0.0;
    if (config_.require_reference_instrumentation &&
        !result.reference_data_complete) {
        result.parse_warnings.push_back(
            "Reference instrumentation data is required but incomplete");
    }
    result.success = result.valid_rows > 0 &&
        result.missing_columns.empty() &&
        (!config_.require_reference_instrumentation || result.reference_data_complete);
    if (!result.success && result.error_message.empty()) {
        result.error_message = "No valid CSV rows satisfy the configured requirements";
    }
    return result;
}

FlightTestFileParser::ValidationResult FlightTestFileParser::validateData(
    const TestDataTimeSeries& data) {

    ValidationResult result;
    result.valid = true;

    if (data.data_points.empty()) {
        result.valid = false;
        result.validation_errors.push_back("No data points in time series");
        return result;
    }

    std::vector<double> intervals;
    result.continuity_valid = true;
    for (size_t i = 1; i < data.data_points.size(); ++i) {
        double interval = data.data_points[i].timestamp_sec -
                         data.data_points[i-1].timestamp_sec;
        if (!hasFiniteValue(interval) || interval <= 0.0) {
            result.continuity_valid = false;
            result.validation_errors.push_back(
                "Timestamps are not strictly increasing at sample " +
                std::to_string(i));
            continue;
        }
        intervals.push_back(interval * 1000.0);  // Convert to ms
    }

    if (data.data_points.size() < 2 || intervals.empty()) {
        result.timing_valid = false;
        result.validation_errors.push_back(
            "At least two time ordered samples are required for timing validation");
    } else {
        result.min_sample_interval_ms = *std::min_element(
            intervals.begin(), intervals.end());
        result.max_sample_interval_ms = *std::max_element(
            intervals.begin(), intervals.end());
        result.avg_sample_interval_ms = std::accumulate(
            intervals.begin(), intervals.end(), 0.0) / intervals.size();
        result.measured_sample_rate_hz = 1000.0 / result.avg_sample_interval_ms;

        result.meets_50hz_requirement = result.max_sample_interval_ms <= 20.000001;

        if (!result.meets_50hz_requirement) {
            result.timing_valid = false;
            result.validation_warnings.push_back(
                "Sample rate does not meet 50 Hz requirement (PR-FCC-01). "
                "Max interval: " + std::to_string(result.max_sample_interval_ms) + " ms");
        } else {
            result.timing_valid = result.continuity_valid;
        }
    }

    result.gap_count = 0;
    result.max_gap_duration_sec = 0.0;
    for (const auto& interval : intervals) {
        if (interval > config_.max_timestamp_gap_sec * 1000.0) {
            result.gap_count++;
            result.max_gap_duration_sec = std::max(
                result.max_gap_duration_sec, interval / 1000.0);
        }
    }

    if (result.gap_count > 0) {
        result.continuity_valid = false;
        result.validation_warnings.push_back(
            "Found " + std::to_string(result.gap_count) + " data gaps. "
            "Max gap: " + std::to_string(result.max_gap_duration_sec) + " sec");
    }

    result.range_valid = true;
    for (size_t i = 0; i < data.data_points.size(); ++i) {
        const auto& point = data.data_points[i];
        if (!hasFiniteValue(point.timestamp_sec)) {
            result.range_valid = false;
            result.validation_errors.push_back("Timestamp is not finite at sample " +
                std::to_string(i));
            break;
        }
        if (!hasFiniteValue(point.state.airspeed_kias) ||
            point.state.airspeed_kias < 0 ||
            point.state.airspeed_kias > config_.max_airspeed_kias) {
            result.range_valid = false;
            result.validation_errors.push_back(
                "Airspeed out of range at t=" +
                std::to_string(point.timestamp_sec));
            break;
        }
        if (!hasFiniteValue(point.state.altitude_ft) ||
            point.state.altitude_ft < -1000 ||
            point.state.altitude_ft > config_.max_altitude_ft) {
            result.range_valid = false;
            result.validation_errors.push_back(
                "Altitude out of range at t=" +
                std::to_string(point.timestamp_sec));
            break;
        }
        if (hasFiniteValue(point.state.aoa_deg) &&
            std::abs(point.state.aoa_deg) > config_.max_aoa_deg) {
            result.range_valid = false;
            result.validation_errors.push_back(
                "AoA out of range at t=" +
                std::to_string(point.timestamp_sec));
            break;
        }
    }

    result.reference_rows = data.data_points.size();
    result.valid_reference_rows = 0;
    for (const auto& point : data.data_points) {
        if (point.has_reference_state &&
            hasFiniteValue(point.reference_state.airspeed_kias) &&
            hasFiniteValue(point.reference_state.altitude_ft)) {
            result.valid_reference_rows++;
        }
    }
    result.reference_data_complete = result.reference_rows > 0 &&
        result.reference_rows == result.valid_reference_rows;
    if (config_.require_reference_instrumentation &&
        !result.reference_data_complete) {
        result.validation_errors.push_back(
            "Reference instrumentation data is incomplete");
    }

    double expected_points = data.test_duration_sec * config_.expected_sample_rate_hz + 1.0;
    if (expected_points > 0) {
        result.data_completeness_percent =
            std::min(100.0, 100.0 * data.data_points.size() / expected_points);
    }

    result.valid = result.timing_valid && result.range_valid &&
        result.continuity_valid &&
        (!config_.require_reference_instrumentation || result.reference_data_complete);
    return result;
}

FlightTestFileParser::FileMetadata FlightTestFileParser::extractMetadata(
    const std::string& filepath) {

    FileMetadata metadata;
    metadata.filename = std::filesystem::path(filepath).filename().string();

    if (!FlightTestFileUtils::isFileAccessible(filepath)) {
        return metadata;
    }

    // Get file info
    metadata.file_size_bytes = std::filesystem::file_size(filepath);
    // Convert file time to system clock time (C++17 compatible approach)
    auto file_time = std::filesystem::last_write_time(filepath);
    auto sctp = std::chrono::time_point_cast<std::chrono::system_clock::duration>(
        file_time - decltype(file_time)::clock::now() + std::chrono::system_clock::now());
    metadata.file_modification_time = sctp;

    // Compute hash
    metadata.sha256_hash = computeFileHash(filepath);

    // Detect format
    metadata.format = detectFormat(filepath);

    // For CSV files, read header to get column names
    if (metadata.format == FlightDataFileFormat::CSV_STANDARD ||
        metadata.format == FlightDataFileFormat::CSV_EUROCAE_ED112A ||
        metadata.format == FlightDataFileFormat::CSV_ARINC_717_DECODED ||
        metadata.format == FlightDataFileFormat::CSV_TELEMETRY_EXPORT) {

        auto header_lines = FlightTestFileUtils::readHeaderLines(filepath, 20);

        for (const auto& line : header_lines) {
            std::string metadata_line = line;
            if (!config_.csv_comment_prefix.empty() &&
                metadata_line.find(config_.csv_comment_prefix) == 0) {
                metadata_line = metadata_line.substr(config_.csv_comment_prefix.size());
            }
            const size_t separator = metadata_line.find_first_of(":=");
            if (separator == std::string::npos) {
                continue;
            }
            const std::string key = normalizeMetadataKey(
                metadata_line.substr(0, separator));
            const std::string value = trimText(metadata_line.substr(separator + 1));
            if (key == "aircraft" || key == "aircraft_registration" ||
                key == "registration") {
                metadata.aircraft_registration = value;
            } else if (key == "aircraft_type" || key == "type") {
                metadata.aircraft_type = value;
            } else if (key == "flight" || key == "flight_number" ||
                       key == "flight_id") {
                metadata.flight_number = value;
            } else if (key == "pilot" || key == "test_pilot") {
                metadata.test_pilot = value;
            } else if (key == "recorder" || key == "recorder_id" ||
                       key == "recorder_identifier") {
                metadata.recorder_identifier = value;
            } else if (key == "reference_instrument" ||
                       key == "reference_instrument_id") {
                metadata.reference_instrument_identifier = value;
            } else if (key == "campaign" || key == "campaign_id" ||
                       key == "test_campaign") {
                metadata.test_campaign_id = value;
            } else if (key == "date" || key == "test_date" ||
                       key == "recording_date") {
                const auto parsed = FlightTestFileUtils::parseTimestamp(value, "");
                if (parsed.has_value()) {
                    metadata.recording_date = std::chrono::system_clock::from_time_t(
                        static_cast<std::time_t>(parsed.value()));
                }
            }
        }

        // Parse header row for column names
        for (const auto& line : header_lines) {
            if (!line.empty() && line[0] != '#') {
                auto columns = splitCSVLine(line);
                for (const auto& col : columns) {
                    metadata.available_columns.push_back(col);
                }
                break;
            }
        }

        // Estimate row count
        metadata.estimated_row_count = FlightTestFileUtils::countFileLines(filepath);
    }

    return metadata;
}

std::vector<ParseResult> FlightTestFileParser::parseBatch(
    const std::vector<std::string>& filepaths,
    const std::vector<TestScenarioType>& scenario_types,
    ParseProgressCallback progress_callback) {

    std::vector<ParseResult> results;
    results.reserve(filepaths.size());

    size_t total_files = filepaths.size();
    for (size_t i = 0; i < total_files; ++i) {
        TestScenarioType scenario = (i < scenario_types.size()) ?
            scenario_types[i] : TestScenarioType::FCC_LATENCY;

        // Create per-file progress callback
        ParseProgressCallback file_callback = nullptr;
        if (progress_callback) {
            file_callback = [&, i, total_files](
                double file_percent, uint64_t rows, const std::string& msg) {
                double overall_percent = (100.0 * i + file_percent) / total_files;
                progress_callback(overall_percent, rows,
                    "File " + std::to_string(i + 1) + "/" +
                    std::to_string(total_files) + ": " + msg);
            };
        }

        results.push_back(parseFile(filepaths[i], scenario, file_callback));
    }

    return results;
}

TestDataTimeSeries FlightTestFileParser::convertFDRFrames(
    const std::vector<ap::flight_test::FDRDataFrame>& frames,
    const std::string& test_id,
    TestScenarioType scenario_type) {

    TestDataTimeSeries series;
    series.test_id = test_id;
    series.scenario_type = scenario_type;
    series.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;
    series.source_identifier = test_id;

    for (const auto& frame : frames) {
        if (!frame.frame_valid) {
            continue;
        }

        GenericTestDataPoint point;
        point.test_id = test_id;
        point.scenario_type = scenario_type;
        point.timestamp_sec = frame.elapsed_time_sec;
        point.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;
        point.state.timestamp_sec = point.timestamp_sec;

        // Extract parameters from FDR frame
        for (const auto& param : frame.parameters) {
            if (!param.is_valid) {
                continue;
            }

            // Map FDR parameter names to our standard names
            if (param.parameter_name == "computed_airspeed" ||
                param.parameter_name == "AIRSPEED") {
                point.state.airspeed_kias = param.value;
            } else if (param.parameter_name == "baro_corrected_altitude" ||
                       param.parameter_name == "ALTITUDE") {
                point.state.altitude_ft = param.value;
            } else if (param.parameter_name == "angle_of_attack_1" ||
                       param.parameter_name == "AOA") {
                point.state.aoa_deg = param.value;
            } else if (param.parameter_name == "pitch_attitude" ||
                       param.parameter_name == "PITCH") {
                point.state.pitch_deg = param.value;
            } else if (param.parameter_name == "roll_attitude" ||
                       param.parameter_name == "ROLL") {
                point.state.roll_deg = param.value;
            } else if (param.parameter_name == "magnetic_heading" ||
                       param.parameter_name == "HEADING") {
                point.state.yaw_deg = param.value;
            } else if (param.parameter_name == "pitch_rate") {
                point.state.pitch_rate_dps = param.value;
            } else if (param.parameter_name == "roll_rate") {
                point.state.roll_rate_dps = param.value;
            } else if (param.parameter_name == "yaw_rate") {
                point.state.yaw_rate_dps = param.value;
            } else if (param.parameter_name == "vertical_speed") {
                point.state.vertical_speed_fpm = param.value;
            } else if (param.parameter_name == "normal_acceleration") {
                point.state.load_factor_g = param.value;
            } else if (param.parameter_name == "elevator_position") {
                point.state.elevator_deg = param.value;
            } else if (param.parameter_name == "aileron_position_left") {
                point.state.aileron_deg = param.value;
            } else if (param.parameter_name == "rudder_position") {
                point.state.rudder_deg = param.value;
            } else if (param.parameter_name == "stick_shaker") {
                point.state.stick_shaker_active = param.value > 0.5;
            } else if (param.parameter_name == "stick_pusher") {
                point.state.stick_pusher_active = param.value > 0.5;
            } else if (param.parameter_name == "fep_active" ||
                       param.parameter_name == "fep_intervening") {
                point.state.fep_active = param.value > 0.5;
            } else if (param.parameter_name == "sps_active" ||
                       param.parameter_name == "stall_warning_active") {
                point.state.sps_active = param.value > 0.5;
            } else if (param.parameter_name == "fep_response_time_ms" ||
                       param.parameter_name == "fep_latency_ms") {
                point.metrics["fep_response_time_ms"] = param.value;
            } else if (param.parameter_name == "sps_response_time_ms" ||
                       param.parameter_name == "sps_latency_ms") {
                point.metrics["sps_response_time_ms"] = param.value;
            } else if (param.parameter_name == "aoa_margin_deg") {
                point.metrics["aoa_margin_deg"] = param.value;
            } else if (param.parameter_name == "speed_margin_knots") {
                point.metrics["speed_margin_knots"] = param.value;
            } else if (param.parameter_name == "total_air_temperature") {
                point.state.environment.temperature_celsius = param.value;
            }
        }

        point.state.timestamp_sec = point.timestamp_sec;
        point.state.phase = detectFlightPhase(point.state);
        series.data_points.push_back(point);
    }

    // Set series metadata
    if (!series.data_points.empty()) {
        series.test_duration_sec = series.data_points.back().timestamp_sec -
                                   series.data_points.front().timestamp_sec;
        std::map<FlightPhase, int> phase_counts;
        for (const auto& point : series.data_points) {
            phase_counts[point.state.phase]++;
        }
        series.primary_phase = std::max_element(
            phase_counts.begin(), phase_counts.end(),
            [](const auto& first, const auto& second) {
                return first.second < second.second;
            })->first;
    }

    return series;
}

TestDataTimeSeries FlightTestFileParser::convertTelemetryFrames(
    const std::vector<ap::flight_test::TelemetryFrame>& frames,
    const std::string& test_id,
    TestScenarioType scenario_type) {

    TestDataTimeSeries series;
    series.test_id = test_id;
    series.scenario_type = scenario_type;
    series.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;
    series.source_identifier = test_id;

    for (const auto& frame : frames) {
        if (!frame.frame_valid) {
            continue;
        }

        GenericTestDataPoint point;
        point.test_id = test_id;
        point.scenario_type = scenario_type;
        point.timestamp_sec = frame.elapsed_time_sec;
        point.source = GenericTestDataPoint::DataSource::FLIGHT_TEST;
        point.state.timestamp_sec = point.timestamp_sec;

        if (series.aircraft_registration.empty()) {
            series.aircraft_registration = frame.aircraft_registration;
            series.flight_number = frame.flight_number;
        }

        // Map telemetry frame fields directly
        point.state.airspeed_kias = frame.flight_data.airspeed_kias;
        point.state.altitude_ft = frame.flight_data.altitude_ft;
        point.state.aoa_deg = frame.flight_data.angle_of_attack_deg;
        point.state.pitch_deg = frame.attitude.pitch_deg;
        point.state.roll_deg = frame.attitude.roll_deg;
        point.state.yaw_deg = frame.attitude.heading_deg;
        point.state.pitch_rate_dps = frame.attitude.pitch_rate_dps;
        point.state.roll_rate_dps = frame.attitude.roll_rate_dps;
        point.state.yaw_rate_dps = frame.attitude.yaw_rate_dps;
        point.state.vertical_speed_fpm = frame.flight_data.vertical_speed_fpm;
        point.state.load_factor_g = frame.accelerations.load_factor;

        point.state.elevator_deg = frame.control_surfaces.elevator_deg;
        point.state.aileron_deg = frame.control_surfaces.left_aileron_deg;
        point.state.rudder_deg = frame.control_surfaces.rudder_deg;

        point.state.pilot_pitch_input = frame.pilot_inputs.column_position;
        point.state.pilot_roll_input = frame.pilot_inputs.wheel_position;
        point.state.pilot_yaw_input = frame.pilot_inputs.rudder_pedal;

        point.state.fep_active = frame.protection.fep_active;
        point.state.sps_active = frame.protection.sps_active;
        point.state.stick_shaker_active = frame.protection.stick_shaker_active;
        point.state.stick_pusher_active = frame.protection.stick_pusher_active;

        point.state.environment.temperature_celsius =
            frame.environmental.outside_air_temp_c;
        point.state.environment.pressure_altitude_ft =
            frame.flight_data.altitude_ft;
        point.state.environment.density_altitude_ft =
            frame.environmental.density_altitude_ft;
        point.state.environment.turbulence_level =
            frame.environmental.turbulence_index;

        // Store timing metrics
        point.metrics["fcc_cycle_time_ms"] = frame.timing.fcc_cycle_time_ms;
        point.metrics["fep_response_time_ms"] = frame.timing.fep_response_time_ms;
        point.metrics["sps_response_time_ms"] = frame.timing.sps_response_time_ms;
        point.metrics["sensor_latency_ms"] = frame.timing.sensor_pipeline_latency_ms;
        point.metrics["fep_intervening"] = frame.protection.fep_intervening ? 1.0 : 0.0;
        point.metrics["aoa_margin_deg"] = frame.protection.aoa_margin_deg;

        point.state.timestamp_sec = point.timestamp_sec;
        point.state.phase = detectFlightPhase(point.state);
        series.data_points.push_back(point);
    }

    // Set series metadata
    if (!series.data_points.empty()) {
        series.test_duration_sec = series.data_points.back().timestamp_sec -
                                   series.data_points.front().timestamp_sec;

        double sum_temp = 0.0;
        double sum_turb = 0.0;
        double sum_alt = 0.0;
        size_t temp_count = 0;
        size_t turb_count = 0;
        size_t alt_count = 0;
        for (const auto& p : series.data_points) {
            if (hasFiniteValue(p.state.environment.temperature_celsius)) {
                sum_temp += p.state.environment.temperature_celsius;
                temp_count++;
            }
            if (hasFiniteValue(p.state.environment.turbulence_level)) {
                sum_turb += p.state.environment.turbulence_level;
                turb_count++;
            }
            if (hasFiniteValue(p.state.environment.pressure_altitude_ft)) {
                sum_alt += p.state.environment.pressure_altitude_ft;
                alt_count++;
            }
        }
        if (temp_count > 0) {
            series.avg_environment.temperature_celsius = sum_temp / temp_count;
        }
        if (turb_count > 0) {
            series.avg_environment.turbulence_level = sum_turb / turb_count;
        }
        if (alt_count > 0) {
            series.avg_environment.pressure_altitude_ft = sum_alt / alt_count;
        }
        std::map<FlightPhase, int> phase_counts;
        for (const auto& point : series.data_points) {
            phase_counts[point.state.phase]++;
        }
        series.primary_phase = std::max_element(
            phase_counts.begin(), phase_counts.end(),
            [](const auto& first, const auto& second) {
                return first.second < second.second;
            })->first;
        series.actual_flight_recording = !series.aircraft_registration.empty() &&
            !series.flight_number.empty();
    }

    return series;
}

ap::StatusCode FlightTestFileParser::generateCertificationEvidence(
    const std::vector<ParseResult>& results,
    const std::string& output_path) {

    std::ofstream file(output_path);
    if (!file) {
        return ap::StatusCode::ERROR_GENERAL;
    }

    file << "# Flight Test Data Certification Evidence\n\n";
    file << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n\n";

    file << "## Summary\n\n";
    file << "| Metric | Value |\n";
    file << "|--------|-------|\n";
    file << "| Files Processed | " << results.size() << " |\n";

    int successful = 0;
    uint64_t total_rows = 0;
    uint64_t valid_rows = 0;
    for (const auto& r : results) {
        if (r.success) successful++;
        total_rows += r.total_rows_processed;
        valid_rows += r.valid_rows;
    }
    file << "| Successful Parses | " << successful << " |\n";
    file << "| Total Rows | " << total_rows << " |\n";
    file << "| Valid Rows | " << valid_rows << " |\n";
    if (total_rows > 0) {
        file << "| Data Validity | " << std::fixed << std::setprecision(2)
             << (100.0 * valid_rows / total_rows) << "% |\n";
    }

    file << "\n## File Details\n\n";
    for (size_t i = 0; i < results.size(); ++i) {
        const auto& r = results[i];
        file << "### File " << (i + 1) << "\n\n";
        file << "* Test ID: " << r.data.test_id << "\n";
        file << "* Status: " << (r.success ? "SUCCESS" : "FAILED") << "\n";
        file << "* Rows Processed: " << r.total_rows_processed << "\n";
        file << "* Valid Rows: " << r.valid_rows << "\n";
        file << "* Sample Rate: " << std::fixed << std::setprecision(2)
             << r.sample_rate_hz << " Hz\n";
        file << "* Duration: " << r.end_time_sec - r.start_time_sec << " sec\n";
        file << "* Chain of Custody Hash: " << r.chain_of_custody_hash << "\n";
        file << "* Aircraft Registration: " << r.data.aircraft_registration << "\n";
        file << "* Flight Number: " << r.data.flight_number << "\n";
        file << "* Recorder Identifier: " << r.data.recorder_identifier << "\n";
        file << "* Reference Instrument: "
             << r.data.reference_instrument_identifier << "\n";
        file << "* Actual Flight Recording: "
             << (r.data.actual_flight_recording ? "YES" : "NO") << "\n";
        file << "* Provenance Complete: "
             << (r.data.provenance_complete ? "YES" : "NO") << "\n";
        file << "* Reference Rows: " << r.reference_rows << "\n";
        file << "* Valid Reference Rows: " << r.valid_reference_rows << "\n";

        if (!r.parse_warnings.empty()) {
            file << "* Warnings:\n";
            for (const auto& w : r.parse_warnings) {
                file << "  * " << w << "\n";
            }
        }
        file << "\n";
    }

    file << "## Requirement Traceability\n\n";
    file << "| Requirement | Status | Evidence |\n";
    file << "|-------------|--------|----------|\n";
    FlightTestDataCorrelationEngine correlation_engine;
    for (const auto& result : results) {
        if (result.success) {
            correlation_engine.loadFlightTestData(result.data);
        }
    }

    auto requirementStatus = [&](const std::string& requirement_id) {
        bool evaluated = false;
        bool passed = false;
        bool failed = false;
        for (const auto& result : results) {
            if (!result.success) {
                continue;
            }
            for (const auto& verification :
                 correlation_engine.verifyFlightTestRequirements(result.data.test_id)) {
                if (verification.requirement_id != requirement_id) {
                    continue;
                }
                evaluated = evaluated || verification.evaluated;
                passed = passed || (verification.evaluated && verification.passed);
                failed = failed || (verification.evaluated && !verification.passed);
            }
        }
        if (failed) {
            return std::string("FAIL");
        }
        if (passed && evaluated) {
            return std::string("PASS");
        }
        return std::string("NOT EVALUATED");
    };

    std::string timing_status = "NOT EVALUATED";
    bool timing_evaluated = false;
    bool timing_passed = true;
    for (const auto& result : results) {
        if (!result.success) {
            continue;
        }
        const auto validation = validateData(result.data);
        timing_evaluated = true;
        timing_passed = timing_passed && validation.timing_valid;
    }
    if (timing_evaluated) {
        timing_status = timing_passed ? "PASS" : "FAIL";
    }

    file << "| VR-FCC-01 | " << (successful > 0 ? "DATA AVAILABLE" : "NOT EVALUATED")
         << " | Parsed flight records are available for lab and HIL correlation |\n";
    file << "| VR-FCC-03 | " << timing_status
         << " | Timing validation was run on imported records |\n";
    file << "| VR-FCC-05 | " << (successful > 0 ? "DATA AVAILABLE" : "NOT EVALUATED")
         << " | Requirement identifiers and custody hashes are retained |\n";
    file << "| VR-SIF-03 | " << requirementStatus("VR-SIF-03")
         << " | Fused state was compared with reference instrumentation when present |\n";
    file << "| VR-SP-01 | " << requirementStatus("VR-SP-01")
         << " | Stall warning lead time and margin channels were evaluated when present |\n";
    file << "| VR-FEP-02 | " << requirementStatus("VR-FEP-02")
         << " | Envelope activation timing was evaluated against recorded limits when present |\n";
    file << "| CR-PT-03 | " << timing_status
         << " | Flight record timing validation result |\n";
    file << "| CR-DEL-01 | " << (successful > 0 ? "DATA AVAILABLE" : "NOT EVALUATED")
         << " | Evidence references are retained with each imported file |\n";

    return ap::StatusCode::OK;
}

// Protected helper methods

std::map<std::string, int> FlightTestFileParser::parseCSVHeader(
    const std::string& header_line) {

    std::map<std::string, int> indices;
    auto fields = splitCSVLine(header_line);

    for (int i = 0; i < static_cast<int>(fields.size()); ++i) {
        std::string name = trimText(fields[i]);
        if (name.empty()) {
            continue;
        }
        name = lowerText(name);
        indices[name] = i;

        indices[trimText(fields[i])] = i;
    }

    return indices;
}

void FlightTestFileParser::applyMetadataLine(
    TestDataTimeSeries& data,
    const std::string& line) {

    std::string metadata = line;
    if (!config_.csv_comment_prefix.empty() &&
        metadata.find(config_.csv_comment_prefix) == 0) {
        metadata = metadata.substr(config_.csv_comment_prefix.size());
    }
    metadata = trimText(metadata);
    const size_t separator = metadata.find_first_of(":=");
    if (separator == std::string::npos) {
        return;
    }

    const std::string key = normalizeMetadataKey(
        metadata.substr(0, separator));
    const std::string value = trimText(metadata.substr(separator + 1));
    if (key == "aircraft" || key == "aircraft_registration" ||
        key == "registration") {
        data.aircraft_registration = value;
    } else if (key == "aircraft_type" || key == "type") {
        data.aircraft_type = value;
    } else if (key == "flight" || key == "flight_number" ||
               key == "flight_id") {
        data.flight_number = value;
    } else if (key == "pilot" || key == "test_pilot") {
        data.test_pilot = value;
    } else if (key == "recorder" || key == "recorder_id" ||
               key == "recorder_identifier") {
        data.recorder_identifier = value;
    } else if (key == "reference_instrument" ||
               key == "reference_instrument_id") {
        data.reference_instrument_identifier = value;
    } else if (key == "campaign" || key == "campaign_id" ||
               key == "test_campaign") {
        data.test_campaign_id = value;
    } else if (key == "objective" || key == "objectives" ||
               key == "test_objectives") {
        data.test_objectives = value;
    } else if (key == "source" || key == "data_source" ||
               key == "recording_type") {
        const std::string source = lowerText(value);
        if (source.find("flight") != std::string::npos ||
            source.find("aircraft") != std::string::npos ||
            source.find("actual") != std::string::npos) {
            data.actual_flight_recording = true;
        }
    } else if (key == "actual_flight_recording" ||
               key == "recorded_on_aircraft") {
        data.actual_flight_recording = parseBooleanText(value);
    } else if (key == "source_identifier") {
        data.source_identifier = value;
    } else if (key == "date" || key == "test_date" ||
               key == "recording_date") {
        const auto parsed = FlightTestFileUtils::parseTimestamp(value, "");
        if (parsed.has_value()) {
            data.test_date = std::chrono::system_clock::from_time_t(
                static_cast<std::time_t>(parsed.value()));
        }
    }
}

bool FlightTestFileParser::parseCSVRow(
    const std::string& row_line,
    const std::map<std::string, int>& column_indices,
    GenericTestDataPoint& point) {

    auto fields = splitCSVLine(row_line);
    if (fields.empty()) {
        return false;
    }

    auto findColumn = [&](const std::string& column_name) {
        auto it = column_indices.find(column_name);
        if (it == column_indices.end()) {
            it = column_indices.find(lowerText(column_name));
        }
        return it;
    };

    auto getText = [&](const std::string& column_name) -> std::string {
        if (column_name.empty()) {
            return {};
        }
        auto it = findColumn(column_name);
        if (it != column_indices.end() && it->second < static_cast<int>(fields.size())) {
            return trimText(fields[it->second]);
        }
        return {};
    };

    auto getValue = [&](const std::string& column_name) -> double {
        const std::string value = getText(column_name);
        if (value.empty() || lowerText(value) == "nan" ||
            lowerText(value) == "null") {
            return std::numeric_limits<double>::quiet_NaN();
        }
        try {
            size_t consumed = 0;
            const double parsed = std::stod(value, &consumed);
            if (consumed != value.size() || !hasFiniteValue(parsed)) {
                return std::numeric_limits<double>::quiet_NaN();
            }
            return parsed;
        } catch (...) {
            return std::numeric_limits<double>::quiet_NaN();
        }
    };

    auto getBool = [&](const std::string& column_name) -> bool {
        double val = getValue(column_name);
        if (hasFiniteValue(val)) {
            return val > 0.5;
        }
        return parseBooleanText(getText(column_name));
    };

    double timestamp = getValue(column_mapping_.timestamp_column);
    if (!hasFiniteValue(timestamp)) {
        const std::string timestamp_text = getText(column_mapping_.timestamp_column);
        if (!timestamp_text.empty()) {
            auto parsed = FlightTestFileUtils::parseTimestamp(
                timestamp_text, column_mapping_.timestamp_format);
            if (parsed.has_value()) {
                timestamp = parsed.value();
            } else {
                return false;
            }
        }
    }

    if (!hasFiniteValue(timestamp)) {
        return false;
    }

    point.timestamp_sec = timestamp;
    point.state.timestamp_sec = timestamp;

    point.state.airspeed_kias = getValue(column_mapping_.airspeed_column);
    point.state.altitude_ft = getValue(column_mapping_.altitude_column);
    if (!hasFiniteValue(point.state.airspeed_kias) ||
        !hasFiniteValue(point.state.altitude_ft)) {
        return false;
    }
    point.state.aoa_deg = getValue(column_mapping_.aoa_column);
    point.state.pitch_deg = getValue(column_mapping_.pitch_column);
    point.state.roll_deg = getValue(column_mapping_.roll_column);
    point.state.yaw_deg = getValue(column_mapping_.yaw_column);
    point.state.pitch_rate_dps = getValue(column_mapping_.pitch_rate_column);
    point.state.roll_rate_dps = getValue(column_mapping_.roll_rate_column);
    point.state.yaw_rate_dps = getValue(column_mapping_.yaw_rate_column);
    point.state.vertical_speed_fpm = getValue(column_mapping_.vertical_speed_column);
    point.state.load_factor_g = getValue(column_mapping_.load_factor_column);

    point.state.elevator_deg = getValue(column_mapping_.elevator_column);
    point.state.aileron_deg = getValue(column_mapping_.aileron_column);
    point.state.rudder_deg = getValue(column_mapping_.rudder_column);

    point.state.pilot_pitch_input = getValue(column_mapping_.pilot_pitch_column);
    point.state.pilot_roll_input = getValue(column_mapping_.pilot_roll_column);
    point.state.pilot_yaw_input = getValue(column_mapping_.pilot_yaw_column);

    point.state.fep_active = getBool(column_mapping_.fep_active_column);
    point.state.sps_active = getBool(column_mapping_.sps_active_column);
    point.state.stick_shaker_active = getBool(column_mapping_.stick_shaker_column);
    point.state.stick_pusher_active = getBool(column_mapping_.stick_pusher_column);

    point.state.environment.temperature_celsius =
        getValue(column_mapping_.temperature_column);
    point.state.environment.pressure_altitude_ft =
        getValue(column_mapping_.pressure_altitude_column);
    point.state.environment.turbulence_level =
        getValue(column_mapping_.turbulence_column);

    double fcc_time = getValue(column_mapping_.fcc_cycle_time_column);
    if (!std::isnan(fcc_time)) {
        point.metrics["fcc_cycle_time_ms"] = fcc_time;
    }
    double fep_time = getValue(column_mapping_.fep_response_time_column);
    if (!std::isnan(fep_time)) {
        point.metrics["fep_response_time_ms"] = fep_time;
    }
    double sps_time = getValue(column_mapping_.sps_response_time_column);
    if (!std::isnan(sps_time)) {
        point.metrics["sps_response_time_ms"] = sps_time;
    }

    for (const auto& [metric_name, column_name] : column_mapping_.custom_metrics) {
        double val = getValue(column_name);
        if (hasFiniteValue(val)) {
            point.metrics[metric_name] = val;
        }
    }

    point.reference_state.timestamp_sec = timestamp;
    point.reference_state.airspeed_kias =
        getValue(column_mapping_.reference_airspeed_column);
    point.reference_state.altitude_ft =
        getValue(column_mapping_.reference_altitude_column);
    point.reference_state.aoa_deg = getValue(column_mapping_.reference_aoa_column);
    point.reference_state.pitch_deg = getValue(column_mapping_.reference_pitch_column);
    point.reference_state.roll_deg = getValue(column_mapping_.reference_roll_column);
    point.reference_state.yaw_deg = getValue(column_mapping_.reference_yaw_column);
    const bool reference_columns_present =
        hasFiniteValue(point.reference_state.airspeed_kias) ||
        hasFiniteValue(point.reference_state.altitude_ft) ||
        hasFiniteValue(point.reference_state.aoa_deg) ||
        hasFiniteValue(point.reference_state.pitch_deg) ||
        hasFiniteValue(point.reference_state.roll_deg) ||
        hasFiniteValue(point.reference_state.yaw_deg);
    const bool reference_marked_valid =
        column_indices.find(column_mapping_.reference_valid_column) == column_indices.end() ||
        getBool(column_mapping_.reference_valid_column);
    point.has_reference_state = reference_columns_present && reference_marked_valid &&
        hasFiniteValue(point.reference_state.airspeed_kias) &&
        hasFiniteValue(point.reference_state.altitude_ft) &&
        hasFiniteValue(point.reference_state.pitch_deg) &&
        hasFiniteValue(point.reference_state.roll_deg);
    if (point.has_reference_state) {
        point.reference_state.phase = point.state.phase;
    }

    const std::string phase_text = lowerText(getText(column_mapping_.flight_phase_column));
    if (!phase_text.empty()) {
        if (phase_text == "ground") point.state.phase = FlightPhase::GROUND;
        else if (phase_text == "takeoff") point.state.phase = FlightPhase::TAKEOFF;
        else if (phase_text == "climb") point.state.phase = FlightPhase::CLIMB;
        else if (phase_text == "cruise") point.state.phase = FlightPhase::CRUISE;
        else if (phase_text == "descent") point.state.phase = FlightPhase::DESCENT;
        else if (phase_text == "approach") point.state.phase = FlightPhase::APPROACH;
        else if (phase_text == "landing") point.state.phase = FlightPhase::LANDING;
        else if (phase_text == "go_around" || phase_text == "go around") {
            point.state.phase = FlightPhase::GO_AROUND;
        }
    } else {
        point.state.phase = detectFlightPhase(point.state);
    }
    if (point.has_reference_state) {
        point.reference_state.phase = point.state.phase;
    }

    std::set<std::string> known_columns;
    const std::vector<std::string> state_columns = {
        column_mapping_.timestamp_column,
        column_mapping_.airspeed_column,
        column_mapping_.altitude_column,
        column_mapping_.aoa_column,
        column_mapping_.pitch_column,
        column_mapping_.roll_column,
        column_mapping_.yaw_column,
        column_mapping_.pitch_rate_column,
        column_mapping_.roll_rate_column,
        column_mapping_.yaw_rate_column,
        column_mapping_.vertical_speed_column,
        column_mapping_.load_factor_column,
        column_mapping_.elevator_column,
        column_mapping_.aileron_column,
        column_mapping_.rudder_column,
        column_mapping_.pilot_pitch_column,
        column_mapping_.pilot_roll_column,
        column_mapping_.pilot_yaw_column,
        column_mapping_.reference_airspeed_column,
        column_mapping_.reference_altitude_column,
        column_mapping_.reference_aoa_column,
        column_mapping_.reference_pitch_column,
        column_mapping_.reference_roll_column,
        column_mapping_.reference_yaw_column,
        column_mapping_.reference_valid_column,
        column_mapping_.fep_active_column,
        column_mapping_.sps_active_column,
        column_mapping_.stick_shaker_column,
        column_mapping_.stick_pusher_column,
        column_mapping_.temperature_column,
        column_mapping_.pressure_altitude_column,
        column_mapping_.turbulence_column,
        column_mapping_.fcc_cycle_time_column,
        column_mapping_.fep_response_time_column,
        column_mapping_.sps_response_time_column,
        column_mapping_.flight_phase_column
    };
    for (const auto& column : state_columns) {
        if (!column.empty()) {
            known_columns.insert(lowerText(column));
        }
    }
    for (const auto& [metric_name, column_name] : column_mapping_.custom_metrics) {
        (void)metric_name;
        if (!column_name.empty()) {
            known_columns.insert(lowerText(column_name));
        }
    }
    std::set<std::string> metric_names;
    for (const auto& [column_name, column_index] : column_indices) {
        const std::string normalized_name = lowerText(trimText(column_name));
        if (normalized_name.empty() || known_columns.count(normalized_name) > 0 ||
            metric_names.count(normalized_name) > 0) {
            continue;
        }
        if (column_index >= 0 && column_index < static_cast<int>(fields.size())) {
            const double value = getValue(column_name);
            if (hasFiniteValue(value)) {
                point.metrics[normalized_name] = value;
                metric_names.insert(normalized_name);
            }
        }
    }

    return true;
}

std::vector<std::string> FlightTestFileParser::splitCSVLine(const std::string& line) {
    std::vector<std::string> fields;
    std::string field;
    bool in_quotes = false;

    for (size_t i = 0; i < line.size(); ++i) {
        char c = line[i];

        if (c == config_.csv_quote_char) {
            in_quotes = !in_quotes;
        } else if (c == config_.csv_delimiter && !in_quotes) {
            fields.push_back(field);
            field.clear();
        } else {
            field += c;
        }
    }
    fields.push_back(field);

    return fields;
}

bool FlightTestFileParser::validatePointRanges(const GenericTestDataPoint& point) {
    if (!hasFiniteValue(point.timestamp_sec) ||
        !hasFiniteValue(point.state.airspeed_kias) ||
        point.state.airspeed_kias < 0 ||
        point.state.airspeed_kias > config_.max_airspeed_kias) {
        return false;
    }
    if (!hasFiniteValue(point.state.altitude_ft) ||
        point.state.altitude_ft < -1000 ||
        point.state.altitude_ft > config_.max_altitude_ft) {
        return false;
    }
    if (hasFiniteValue(point.state.aoa_deg) &&
        std::abs(point.state.aoa_deg) > config_.max_aoa_deg) {
        return false;
    }
    return true;
}

FlightPhase FlightTestFileParser::detectFlightPhase(const AircraftStateSnapshot& state) {
    // Simple heuristics for flight phase detection
    double airspeed = state.airspeed_kias;
    double altitude = state.altitude_ft;
    double vertical_speed = state.vertical_speed_fpm;
    double pitch = state.pitch_deg;

    // Ground phase
    if (airspeed < 50 && altitude < 500) {
        return FlightPhase::GROUND;
    }

    // Takeoff
    if (airspeed > 80 && airspeed < 200 && vertical_speed > 500 && pitch > 5) {
        return FlightPhase::TAKEOFF;
    }

    // Climb
    if (vertical_speed > 300 && altitude > 1000) {
        return FlightPhase::CLIMB;
    }

    // Descent
    if (vertical_speed < -300 && altitude > 1000) {
        return FlightPhase::DESCENT;
    }

    // Approach
    if (vertical_speed < -200 && altitude < 3000 && altitude > 200) {
        return FlightPhase::APPROACH;
    }

    // Landing
    if (airspeed < 150 && altitude < 500 && vertical_speed < -100) {
        return FlightPhase::LANDING;
    }

    // Go-around
    if (altitude < 3000 && vertical_speed > 1000 && pitch > 10) {
        return FlightPhase::GO_AROUND;
    }

    // Default to cruise
    return FlightPhase::CRUISE;
}

std::string FlightTestFileParser::computeFileHash(const std::string& filepath) {
    std::ifstream file(filepath, std::ios::binary);
    if (!file) {
        return "";
    }

    EVP_MD_CTX* digest_context = EVP_MD_CTX_new();
    if (digest_context == nullptr ||
        EVP_DigestInit_ex(digest_context, EVP_sha256(), nullptr) != 1) {
        EVP_MD_CTX_free(digest_context);
        return "";
    }

    char buffer[8192];
    while (file) {
        file.read(buffer, sizeof(buffer));
        const std::streamsize bytes_read = file.gcount();
        if (bytes_read > 0 &&
            EVP_DigestUpdate(digest_context, buffer,
                             static_cast<size_t>(bytes_read)) != 1) {
            EVP_MD_CTX_free(digest_context);
            return "";
        }
    }

    unsigned char hash[EVP_MAX_MD_SIZE];
    unsigned int hash_length = 0;
    if (EVP_DigestFinal_ex(digest_context, hash, &hash_length) != 1) {
        EVP_MD_CTX_free(digest_context);
        return "";
    }
    EVP_MD_CTX_free(digest_context);

    std::ostringstream hex_stream;
    hex_stream << std::hex << std::setfill('0');
    for (unsigned int i = 0; i < hash_length; ++i) {
        hex_stream << std::setw(2) << static_cast<int>(hash[i]);
    }

    return hex_stream.str();
}

bool FlightTestFileParser::parseARINC717Frame(
    const std::vector<uint8_t>& data,
    GenericTestDataPoint& point) {

    if (data.size() < 64) {
        return false;
    }

    // ARINC 717 sync word validation
    uint16_t sync = (static_cast<uint16_t>(data[0]) << 4) |
                    ((data[1] >> 4) & 0x0F);
    if (sync != 0x247 && sync != 0x5B8 && sync != 0xA47 && sync != 0xDB8) {
        return false;
    }

    // Extract 12-bit words and convert to engineering units
    // This is a simplified implementation; actual ARINC 717 decoding
    // requires manufacturer-specific parameter maps

    auto extract12Bit = [&](size_t word_index) -> int16_t {
        size_t byte_offset = (word_index * 12) / 8;
        size_t bit_offset = (word_index * 12) % 8;

        if (byte_offset + 2 > data.size()) {
            return 0;
        }

        uint32_t raw = (static_cast<uint32_t>(data[byte_offset]) << 16) |
                       (static_cast<uint32_t>(data[byte_offset + 1]) << 8) |
                       (byte_offset + 2 < data.size() ? data[byte_offset + 2] : 0);

        raw >>= (12 - bit_offset);
        int16_t value = raw & 0x0FFF;

        // Sign extend if MSB is set
        if (value & 0x800) {
            value |= 0xF000;
        }

        return value;
    };

    // Map typical ARINC 717 word positions to parameters
    // These positions are illustrative; actual positions depend on aircraft type
    point.state.airspeed_kias = extract12Bit(10) * 0.5;  // 0.5 kt resolution
    point.state.altitude_ft = extract12Bit(12) * 4.0;    // 4 ft resolution
    point.state.pitch_deg = extract12Bit(14) * 0.088;    // ~0.088 deg resolution
    point.state.roll_deg = extract12Bit(16) * 0.088;
    point.state.yaw_deg = extract12Bit(18) * 0.088;
    point.state.aoa_deg = extract12Bit(20) * 0.088;
    point.state.load_factor_g = extract12Bit(22) * 0.002 + 1.0;

    // Status words
    uint16_t status1 = extract12Bit(30);
    point.state.stick_shaker_active = (status1 & 0x001) != 0;
    point.state.stick_pusher_active = (status1 & 0x002) != 0;
    point.state.fep_active = (status1 & 0x004) != 0;
    point.state.sps_active = (status1 & 0x008) != 0;

    return true;
}

void FlightTestFileParser::interpolateMissingValues(
    std::vector<GenericTestDataPoint>& points) {

    if (points.size() < 2) {
        return;
    }

    // Identify fields with NaN values and interpolate
    for (size_t i = 1; i < points.size() - 1; ++i) {
        auto& point = points[i];
        const auto& prev = points[i - 1];
        const auto& next = points[i + 1];

        double t_ratio = (point.timestamp_sec - prev.timestamp_sec) /
                        (next.timestamp_sec - prev.timestamp_sec);

        auto interpolate = [&](double& val, double prev_val, double next_val) {
            if (std::isnan(val) && !std::isnan(prev_val) && !std::isnan(next_val)) {
                val = prev_val + t_ratio * (next_val - prev_val);
            }
        };

        interpolate(point.state.airspeed_kias,
                   prev.state.airspeed_kias, next.state.airspeed_kias);
        interpolate(point.state.altitude_ft,
                   prev.state.altitude_ft, next.state.altitude_ft);
        interpolate(point.state.aoa_deg,
                   prev.state.aoa_deg, next.state.aoa_deg);
        interpolate(point.state.pitch_deg,
                   prev.state.pitch_deg, next.state.pitch_deg);
        interpolate(point.state.roll_deg,
                   prev.state.roll_deg, next.state.roll_deg);
    }
}

// Factory function
std::unique_ptr<FlightTestFileParser> createFlightTestFileParser() {
    return std::make_unique<FlightTestFileParser>();
}

// CSVFormatPresets implementation
namespace CSVFormatPresets {

FileParserConfig getEUROCAEED112AConfig() {
    FileParserConfig config;
    config.format = FlightDataFileFormat::CSV_EUROCAE_ED112A;
    config.csv_has_header = true;
    config.csv_skip_lines = 5;  // Skip metadata header
    config.csv_comment_prefix = "#";
    config.expected_sample_rate_hz = 8.0;  // ED-112A minimum
    config.test_id_prefix = "ED112A";
    return config;
}

FileParserConfig getARINC717DecodedConfig() {
    FileParserConfig config;
    config.format = FlightDataFileFormat::CSV_ARINC_717_DECODED;
    config.csv_has_header = true;
    config.expected_sample_rate_hz = 64.0;  // ARINC 717 base rate
    config.test_id_prefix = "A717";
    return config;
}

FileParserConfig getTelemetryExportConfig() {
    FileParserConfig config;
    config.format = FlightDataFileFormat::CSV_TELEMETRY_EXPORT;
    config.csv_has_header = true;
    config.expected_sample_rate_hz = 50.0;
    config.test_id_prefix = "TLM";
    return config;
}

FileParserConfig getTestCampaignConfig() {
    FileParserConfig config;
    config.format = FlightDataFileFormat::CSV_STANDARD;
    config.csv_has_header = true;
    config.expected_sample_rate_hz = 50.0;
    config.test_id_prefix = "CAMP";
    config.compute_chain_of_custody_hash = true;
    config.generate_parse_audit_log = true;
    return config;
}

} // namespace CSVFormatPresets

// FlightTestFileUtils implementation
namespace FlightTestFileUtils {

bool isFileAccessible(const std::string& filepath) {
    return std::filesystem::exists(filepath) &&
           std::filesystem::is_regular_file(filepath);
}

std::string getFileExtension(const std::string& filepath) {
    std::string ext = std::filesystem::path(filepath).extension().string();
    if (!ext.empty() && ext[0] == '.') {
        ext = ext.substr(1);
    }
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char character) {
                       return static_cast<char>(std::tolower(character));
                   });
    return ext;
}

bool isLikelyCSV(const std::string& filepath) {
    std::string ext = getFileExtension(filepath);
    if (ext == "csv" || ext == "txt" || ext == "tsv") {
        return true;
    }

    // Check first line for comma or tab delimiters
    std::ifstream file(filepath);
    if (!file) {
        return false;
    }

    std::string line;
    if (std::getline(file, line)) {
        return line.find(',') != std::string::npos ||
               line.find('\t') != std::string::npos;
    }

    return false;
}

bool isLikelyDAT(const std::string& filepath) {
    std::string ext = getFileExtension(filepath);
    if (ext == "dat" || ext == "raw" || ext == "bin") {
        return true;
    }

    // Check for binary content
    std::ifstream file(filepath, std::ios::binary);
    if (!file) {
        return false;
    }

    char buffer[256];
    file.read(buffer, sizeof(buffer));
    size_t bytes_read = file.gcount();

    // Count non-printable characters
    int non_printable = 0;
    for (size_t i = 0; i < bytes_read; ++i) {
        unsigned char c = static_cast<unsigned char>(buffer[i]);
        if (c < 32 && c != '\n' && c != '\r' && c != '\t') {
            non_printable++;
        }
    }

    // If more than 10% non-printable, likely binary
    return (non_printable * 10 > static_cast<int>(bytes_read));
}

uint64_t countFileLines(const std::string& filepath) {
    std::ifstream file(filepath);
    if (!file) {
        return 0;
    }

    uint64_t count = 0;
    std::string line;
    while (std::getline(file, line)) {
        count++;
    }

    return count;
}

std::vector<std::string> readHeaderLines(const std::string& filepath, int num_lines) {
    std::vector<std::string> lines;
    std::ifstream file(filepath);
    if (!file) {
        return lines;
    }

    std::string line;
    while (num_lines-- > 0 && std::getline(file, line)) {
        lines.push_back(line);
    }

    return lines;
}

std::optional<double> parseTimestamp(const std::string& timestamp_str,
                                     const std::string& format) {
    if (timestamp_str.empty()) {
        return std::nullopt;
    }

    // Try parsing as double first
    try {
        return std::stod(timestamp_str);
    } catch (...) {}

    // Try parsing with format string
    if (!format.empty()) {
        std::tm tm = {};
        std::istringstream ss(timestamp_str);
        ss >> std::get_time(&tm, format.c_str());
        if (!ss.fail()) {
            return static_cast<double>(std::mktime(&tm));
        }
    }

    // Try common ISO 8601 format
    std::tm tm = {};
    std::istringstream ss(timestamp_str);
    ss >> std::get_time(&tm, "%Y-%m-%dT%H:%M:%S");
    if (!ss.fail()) {
        return static_cast<double>(std::mktime(&tm));
    }

    // Try date time with space
    ss.clear();
    ss.str(timestamp_str);
    ss >> std::get_time(&tm, "%Y-%m-%d %H:%M:%S");
    if (!ss.fail()) {
        return static_cast<double>(std::mktime(&tm));
    }

    return std::nullopt;
}

bool validateARINC717Sync(const std::vector<uint8_t>& data) {
    if (data.size() < 2) {
        return false;
    }

    uint16_t sync = (static_cast<uint16_t>(data[0]) << 4) |
                    ((data[1] >> 4) & 0x0F);

    // Valid ARINC 717 sync words
    return sync == 0x247 || sync == 0x5B8 || sync == 0xA47 || sync == 0xDB8;
}

} // namespace FlightTestFileUtils

} // namespace flight_test_correlation
