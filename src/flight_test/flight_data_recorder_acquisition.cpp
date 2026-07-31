/**
 * @file flight_data_recorder_acquisition.cpp
 * @brief Implementation of Flight Data Recorder Acquisition Interface
 *
 * DAL: A (certification critical data source)
 */

#include "flight_data_recorder_acquisition.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <cmath>
#include <openssl/sha.h>

namespace ap {
namespace flight_test {

// Standard FDR parameter definitions per ARINC 717
namespace StandardFDRParameters {

const FDRParameterDefinition ALTITUDE_BARO = {
    .parameter_id = 0x0001,
    .name = "ALTITUDE_BARO",
    .description = "Barometric altitude",
    .units = "ft",
    .subframe = 0,
    .word_position = 1,
    .bit_position = 0,
    .bit_length = 16,
    .is_signed = true,
    .scale_factor = 1.0,
    .offset = 0.0,
    .big_endian = false,
    .sample_rate_hz = 4.0,
    .min_valid = -2000.0,
    .max_valid = 60000.0,
    .uses_ssm = false,
    .requirement_id = "FR-SIF-01",
    .is_mandatory = true,
    .is_certification_parameter = true
};

const FDRParameterDefinition AIRSPEED = {
    .parameter_id = 0x0002,
    .name = "AIRSPEED",
    .description = "Indicated airspeed",
    .units = "kts",
    .subframe = 0,
    .word_position = 2,
    .bit_position = 0,
    .bit_length = 12,
    .is_signed = false,
    .scale_factor = 0.5,
    .offset = 0.0,
    .big_endian = false,
    .sample_rate_hz = 4.0,
    .min_valid = 0.0,
    .max_valid = 500.0,
    .uses_ssm = false,
    .requirement_id = "FR-SIF-01",
    .is_mandatory = true,
    .is_certification_parameter = true
};

const FDRParameterDefinition HEADING = {
    .parameter_id = 0x0003,
    .name = "HEADING",
    .description = "Magnetic heading",
    .units = "deg",
    .subframe = 0,
    .word_position = 3,
    .bit_position = 0,
    .bit_length = 12,
    .is_signed = false,
    .scale_factor = 360.0 / 4096.0,
    .offset = 0.0,
    .big_endian = false,
    .sample_rate_hz = 4.0,
    .min_valid = 0.0,
    .max_valid = 360.0,
    .uses_ssm = false,
    .requirement_id = "FR-SIF-02",
    .is_mandatory = true,
    .is_certification_parameter = true
};

const FDRParameterDefinition PITCH = {
    .parameter_id = 0x0004,
    .name = "PITCH",
    .description = "Pitch attitude",
    .units = "deg",
    .subframe = 0,
    .word_position = 4,
    .bit_position = 0,
    .bit_length = 12,
    .is_signed = true,
    .scale_factor = 90.0 / 2048.0,
    .offset = 0.0,
    .big_endian = false,
    .sample_rate_hz = 16.0,
    .min_valid = -90.0,
    .max_valid = 90.0,
    .uses_ssm = false,
    .requirement_id = "FR-SIF-02",
    .is_mandatory = true,
    .is_certification_parameter = true
};

const FDRParameterDefinition ROLL = {
    .parameter_id = 0x0005,
    .name = "ROLL",
    .description = "Roll attitude",
    .units = "deg",
    .subframe = 0,
    .word_position = 5,
    .bit_position = 0,
    .bit_length = 12,
    .is_signed = true,
    .scale_factor = 180.0 / 2048.0,
    .offset = 0.0,
    .big_endian = false,
    .sample_rate_hz = 16.0,
    .min_valid = -180.0,
    .max_valid = 180.0,
    .uses_ssm = false,
    .requirement_id = "FR-SIF-02",
    .is_mandatory = true,
    .is_certification_parameter = true
};

const FDRParameterDefinition ANGLE_OF_ATTACK = {
    .parameter_id = 0x0010,
    .name = "AOA",
    .description = "Angle of attack",
    .units = "deg",
    .subframe = 0,
    .word_position = 10,
    .bit_position = 0,
    .bit_length = 12,
    .is_signed = true,
    .scale_factor = 45.0 / 2048.0,
    .offset = 0.0,
    .big_endian = false,
    .sample_rate_hz = 16.0,
    .min_valid = -20.0,
    .max_valid = 40.0,
    .uses_ssm = false,
    .requirement_id = "FR-SIF-03",
    .is_mandatory = true,
    .is_certification_parameter = true
};

const FDRParameterDefinition AUTOPILOT_ENGAGED = {
    .parameter_id = 0x0020,
    .name = "AP_ENGAGED",
    .description = "Autopilot engagement status",
    .units = "bool",
    .subframe = 1,
    .word_position = 20,
    .bit_position = 0,
    .bit_length = 1,
    .is_signed = false,
    .scale_factor = 1.0,
    .offset = 0.0,
    .big_endian = false,
    .sample_rate_hz = 1.0,
    .min_valid = 0.0,
    .max_valid = 1.0,
    .uses_ssm = false,
    .requirement_id = "FR-FCC-04",
    .is_mandatory = true,
    .is_certification_parameter = true
};

const FDRParameterDefinition STICK_SHAKER = {
    .parameter_id = 0x0030,
    .name = "STICK_SHAKER",
    .description = "Stick shaker activation",
    .units = "bool",
    .subframe = 1,
    .word_position = 30,
    .bit_position = 0,
    .bit_length = 1,
    .is_signed = false,
    .scale_factor = 1.0,
    .offset = 0.0,
    .big_endian = false,
    .sample_rate_hz = 16.0,
    .min_valid = 0.0,
    .max_valid = 1.0,
    .uses_ssm = false,
    .requirement_id = "FR-SP-04",
    .is_mandatory = true,
    .is_certification_parameter = true
};

const FDRParameterDefinition STICK_PUSHER = {
    .parameter_id = 0x0031,
    .name = "STICK_PUSHER",
    .description = "Stick pusher activation",
    .units = "bool",
    .subframe = 1,
    .word_position = 31,
    .bit_position = 0,
    .bit_length = 1,
    .is_signed = false,
    .scale_factor = 1.0,
    .offset = 0.0,
    .big_endian = false,
    .sample_rate_hz = 16.0,
    .min_valid = 0.0,
    .max_valid = 1.0,
    .uses_ssm = false,
    .requirement_id = "FR-SP-05",
    .is_mandatory = true,
    .is_certification_parameter = true
};

std::vector<FDRParameterDefinition> getMandatoryParameters() {
    return {
        ALTITUDE_BARO,
        AIRSPEED,
        HEADING,
        PITCH,
        ROLL,
        ANGLE_OF_ATTACK,
        AUTOPILOT_ENGAGED,
        STICK_SHAKER,
        STICK_PUSHER
    };
}

std::vector<FDRParameterDefinition> getCertificationParameters() {
    std::vector<FDRParameterDefinition> params;
    for (const auto& p : getMandatoryParameters()) {
        if (p.is_certification_parameter) {
            params.push_back(p);
        }
    }
    return params;
}

} // namespace StandardFDRParameters

FlightDataRecorderAcquisition::FlightDataRecorderAcquisition() = default;

FlightDataRecorderAcquisition::~FlightDataRecorderAcquisition() {
    if (initialized_.load()) {
        shutdown();
    }
}

StatusCode FlightDataRecorderAcquisition::initialize(const FDRAcquisitionConfig& config) {
    if (initialized_.load()) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    config_ = config;

    // Load parameter definitions if specified
    if (!config_.parameter_definition_file.empty()) {
        auto status = loadParameterDefinitions(config_.parameter_definition_file);
        if (status != StatusCode::SUCCESS) {
            return status;
        }
    }

    // Register standard parameters
    for (const auto& param : StandardFDRParameters::getMandatoryParameters()) {
        addParameterDefinition(param);
    }

    // Initialize statistics
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_ = AcquisitionStatistics();
    }

    initialized_.store(true);
    return StatusCode::SUCCESS;
}

StatusCode FlightDataRecorderAcquisition::shutdown() {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    closeData();
    resetState();
    initialized_.store(false);
    return StatusCode::SUCCESS;
}

StatusCode FlightDataRecorderAcquisition::loadParameterDefinitions(const std::string& definition_file) {
    std::ifstream file(definition_file);
    if (!file.is_open()) {
        return StatusCode::FILE_NOT_FOUND;
    }

    std::string line;
    // Skip header
    std::getline(file, line);

    while (std::getline(file, line)) {
        if (line.empty() || line[0] == '#') continue;

        std::istringstream ss(line);
        FDRParameterDefinition param;

        // Parse CSV format: id,name,description,units,subframe,word,bit_pos,bit_len,...
        std::string field;
        std::getline(ss, field, ',');
        param.parameter_id = static_cast<uint16_t>(std::stoi(field));

        std::getline(ss, param.name, ',');
        std::getline(ss, param.description, ',');
        std::getline(ss, param.units, ',');

        std::getline(ss, field, ',');
        param.subframe = static_cast<uint8_t>(std::stoi(field));

        std::getline(ss, field, ',');
        param.word_position = static_cast<uint16_t>(std::stoi(field));

        std::getline(ss, field, ',');
        param.bit_position = static_cast<uint8_t>(std::stoi(field));

        std::getline(ss, field, ',');
        param.bit_length = static_cast<uint8_t>(std::stoi(field));

        std::getline(ss, field, ',');
        param.is_signed = (field == "1" || field == "true");

        std::getline(ss, field, ',');
        param.scale_factor = std::stod(field);

        std::getline(ss, field, ',');
        param.offset = std::stod(field);

        addParameterDefinition(param);
    }

    file.close();
    return StatusCode::SUCCESS;
}

StatusCode FlightDataRecorderAcquisition::addParameterDefinition(const FDRParameterDefinition& definition) {
    std::lock_guard<std::mutex> lock(params_mutex_);
    parameter_definitions_[definition.parameter_id] = definition;
    return StatusCode::SUCCESS;
}

StatusCode FlightDataRecorderAcquisition::openDataFile(const std::string& filepath,
                                                         FDRRecordingSession& session) {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (session_active_) {
        closeData();
    }

    data_file_ = std::make_unique<std::ifstream>(filepath, std::ios::binary);
    if (!data_file_->is_open()) {
        return StatusCode::FILE_NOT_FOUND;
    }

    // Get file size
    data_file_->seekg(0, std::ios::end);
    data_size_ = data_file_->tellg();
    data_file_->seekg(0, std::ios::beg);

    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_.file_size_bytes = data_size_;
    }

    // Detect format
    FDRDataFormat detected_format;
    auto status = detectDataFormat(detected_format);
    if (status != StatusCode::SUCCESS) {
        data_file_->close();
        return status;
    }

    // Parse file header and build session metadata
    status = parseFileHeader();
    if (status != StatusCode::SUCCESS) {
        data_file_->close();
        return status;
    }

    {
        std::lock_guard<std::mutex> lock(session_mutex_);
        current_session_.session_id = filepath;
        current_session_.data_source.data_format = detected_format;
        current_session_.extraction_date = std::chrono::system_clock::now();
        session = current_session_;
    }

    session_active_ = true;
    return StatusCode::SUCCESS;
}

StatusCode FlightDataRecorderAcquisition::openDataBuffer(const std::vector<uint8_t>& data,
                                                          FDRDataFormat format,
                                                          FDRRecordingSession& session) {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (session_active_) {
        closeData();
    }

    data_buffer_ = data;
    data_position_ = 0;
    data_size_ = data.size();

    {
        std::lock_guard<std::mutex> lock(session_mutex_);
        current_session_.session_id = "buffer_" +
            std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
        current_session_.data_source.data_format = format;
        current_session_.extraction_date = std::chrono::system_clock::now();
        session = current_session_;
    }

    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_.file_size_bytes = data_size_;
    }

    session_active_ = true;
    return StatusCode::SUCCESS;
}

StatusCode FlightDataRecorderAcquisition::closeData() {
    if (data_file_ && data_file_->is_open()) {
        data_file_->close();
    }

    data_buffer_.clear();
    data_position_ = 0;
    data_size_ = 0;
    session_active_ = false;

    {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        frame_cache_.clear();
        frames_loaded_ = false;
    }

    return StatusCode::SUCCESS;
}

FDRRecordingSession FlightDataRecorderAcquisition::getSessionMetadata() const {
    std::lock_guard<std::mutex> lock(session_mutex_);
    return current_session_;
}

StatusCode FlightDataRecorderAcquisition::readAllFrames(
    std::vector<FDRDataFrame>& frames,
    FDRAcquisitionProgressCallback progress_callback) {

    if (!session_active_) {
        return StatusCode::NOT_ACTIVE;
    }

    auto start_time = std::chrono::steady_clock::now();

    // Check if already loaded
    {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        if (frames_loaded_) {
            frames = frame_cache_;
            return StatusCode::SUCCESS;
        }
    }

    frames.clear();

    // Calculate expected frame count
    constexpr size_t ARINC717_FRAME_SIZE = 768;  // 64 words * 12 bits = 768 bits = 96 bytes
    size_t expected_frames = data_size_ / ARINC717_FRAME_SIZE;

    std::vector<uint8_t> frame_buffer(ARINC717_FRAME_SIZE);
    uint32_t frame_number = 0;
    uint64_t valid_frames = 0;
    uint64_t invalid_frames = 0;

    // Reset to beginning
    if (data_file_ && data_file_->is_open()) {
        data_file_->seekg(0, std::ios::beg);
    } else {
        data_position_ = 0;
    }

    while (true) {
        // Read frame data
        size_t bytes_read = 0;
        if (data_file_ && data_file_->is_open()) {
            data_file_->read(reinterpret_cast<char*>(frame_buffer.data()), ARINC717_FRAME_SIZE);
            bytes_read = data_file_->gcount();
        } else if (data_position_ + ARINC717_FRAME_SIZE <= data_buffer_.size()) {
            std::copy(data_buffer_.begin() + data_position_,
                     data_buffer_.begin() + data_position_ + ARINC717_FRAME_SIZE,
                     frame_buffer.begin());
            bytes_read = ARINC717_FRAME_SIZE;
            data_position_ += ARINC717_FRAME_SIZE;
        }

        if (bytes_read < ARINC717_FRAME_SIZE) {
            break;
        }

        // Decode frame
        FDRDataFrame frame;
        auto status = decodeFrame(frame_buffer, frame);

        frame.frame_number = frame_number++;

        if (status == StatusCode::SUCCESS && frame.frame_valid) {
            frames.push_back(frame);
            valid_frames++;
        } else {
            invalid_frames++;
        }

        // Progress callback
        if (progress_callback && frame_number % 100 == 0) {
            double percent = 100.0 * static_cast<double>(frame_number) /
                           static_cast<double>(expected_frames);
            progress_callback(percent, frame_number, "Processing frames...");
        }
    }

    auto end_time = std::chrono::steady_clock::now();

    // Update statistics
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_.total_frames_read = frame_number;
        stats_.valid_frames = valid_frames;
        stats_.invalid_frames = invalid_frames;
        stats_.processing_time_sec = std::chrono::duration<double>(
            end_time - start_time).count();
        if (stats_.processing_time_sec > 0) {
            stats_.throughput_mbps = (static_cast<double>(data_size_) / 1e6) /
                                    stats_.processing_time_sec;
        }
    }

    // Cache frames
    {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        frame_cache_ = frames;
        frames_loaded_ = true;
    }

    // Update session metadata
    {
        std::lock_guard<std::mutex> lock(session_mutex_);
        current_session_.total_frames = frame_number;
        current_session_.valid_frames = valid_frames;
        current_session_.data_completeness_percent =
            100.0 * static_cast<double>(valid_frames) / static_cast<double>(frame_number);
    }

    if (progress_callback) {
        progress_callback(100.0, frame_number, "Complete");
    }

    return StatusCode::SUCCESS;
}

StatusCode FlightDataRecorderAcquisition::readFramesInRange(
    std::chrono::system_clock::time_point start_time,
    std::chrono::system_clock::time_point end_time,
    std::vector<FDRDataFrame>& frames) {

    // Ensure frames are loaded
    std::vector<FDRDataFrame> all_frames;
    auto status = readAllFrames(all_frames, nullptr);
    if (status != StatusCode::SUCCESS) {
        return status;
    }

    frames.clear();
    for (const auto& frame : all_frames) {
        if (frame.timestamp >= start_time && frame.timestamp <= end_time) {
            frames.push_back(frame);
        }
    }

    return StatusCode::SUCCESS;
}

StatusCode FlightDataRecorderAcquisition::readParameterTimeSeries(
    uint16_t parameter_id,
    std::vector<FDRParameterValue>& values) {

    std::vector<FDRDataFrame> all_frames;
    auto status = readAllFrames(all_frames, nullptr);
    if (status != StatusCode::SUCCESS) {
        return status;
    }

    values.clear();
    for (const auto& frame : all_frames) {
        for (const auto& param : frame.parameters) {
            if (param.parameter_id == parameter_id) {
                values.push_back(param);
            }
        }
    }

    return StatusCode::SUCCESS;
}

StatusCode FlightDataRecorderAcquisition::readAlignedTimeSeries(
    const std::vector<uint16_t>& parameter_ids,
    std::map<uint16_t, std::vector<FDRParameterValue>>& time_series) {

    for (uint16_t id : parameter_ids) {
        std::vector<FDRParameterValue> values;
        auto status = readParameterTimeSeries(id, values);
        if (status != StatusCode::SUCCESS) {
            return status;
        }
        time_series[id] = values;
    }

    return StatusCode::SUCCESS;
}

std::vector<FDRParameterDefinition> FlightDataRecorderAcquisition::getAvailableParameters() const {
    std::lock_guard<std::mutex> lock(params_mutex_);
    std::vector<FDRParameterDefinition> params;
    for (const auto& [id, def] : parameter_definitions_) {
        params.push_back(def);
    }
    return params;
}

StatusCode FlightDataRecorderAcquisition::convertToTelemetryFormat(
    const std::vector<FDRDataFrame>& fdr_frames,
    std::vector<TelemetryFrame>& telemetry_frames) {

    telemetry_frames.clear();
    telemetry_frames.reserve(fdr_frames.size());

    for (const auto& fdr : fdr_frames) {
        TelemetryFrame telem;
        telem.frame_id = fdr.frame_number;
        telem.timestamp = fdr.timestamp;
        telem.elapsed_time_sec = fdr.elapsed_time_sec;
        telem.frame_valid = fdr.frame_valid;

        // Map FDR parameters to telemetry fields
        for (const auto& param : fdr.parameters) {
            switch (param.parameter_id) {
                case 0x0001:  // ALTITUDE_BARO
                    telem.flight_data.altitude_ft = param.value;
                    break;
                case 0x0002:  // AIRSPEED
                    telem.flight_data.airspeed_kias = param.value;
                    break;
                case 0x0003:  // HEADING
                    telem.attitude.heading_deg = param.value;
                    break;
                case 0x0004:  // PITCH
                    telem.attitude.pitch_deg = param.value;
                    break;
                case 0x0005:  // ROLL
                    telem.attitude.roll_deg = param.value;
                    break;
                case 0x0010:  // AOA
                    telem.flight_data.angle_of_attack_deg = param.value;
                    break;
                case 0x0020:  // AP_ENGAGED
                    telem.autopilot.engaged = (param.value > 0.5);
                    break;
                case 0x0030:  // STICK_SHAKER
                    telem.protection.stick_shaker_active = (param.value > 0.5);
                    break;
                case 0x0031:  // STICK_PUSHER
                    telem.protection.stick_pusher_active = (param.value > 0.5);
                    break;
            }

            // Also store as raw sample
            TelemetrySample sample;
            sample.parameter_id = param.parameter_id;
            sample.value = param.value;
            sample.raw_value = param.raw_value;
            sample.acquisition_time = param.timestamp;
            sample.is_valid = param.is_valid;
            sample.sequence_number = fdr.frame_number;
            telem.samples.push_back(sample);
        }

        telemetry_frames.push_back(telem);
    }

    return StatusCode::SUCCESS;
}

FlightDataRecorderAcquisition::DataIntegrityResult
FlightDataRecorderAcquisition::validateDataIntegrity() {
    DataIntegrityResult result;

    std::vector<FDRDataFrame> frames;
    auto status = readAllFrames(frames, nullptr);
    if (status != StatusCode::SUCCESS) {
        result.integrity_issues.push_back("Failed to read frames for validation");
        return result;
    }

    // Count errors
    for (const auto& frame : frames) {
        result.sync_errors += frame.sync_errors;
        result.parity_errors += frame.parity_errors;

        for (const auto& param : frame.parameters) {
            if (!param.is_valid) {
                result.range_violations++;
            }
        }
    }

    // Calculate valid data percentage
    if (!frames.empty()) {
        uint64_t valid_params = 0;
        uint64_t total_params = 0;
        for (const auto& frame : frames) {
            for (const auto& param : frame.parameters) {
                total_params++;
                if (param.is_valid) {
                    valid_params++;
                }
            }
        }
        result.valid_data_percent = 100.0 * static_cast<double>(valid_params) /
                                   static_cast<double>(total_params);
    }

    // Compute data hash for chain of custody
    if (config_.enable_hash_verification) {
        unsigned char hash[SHA256_DIGEST_LENGTH];
        SHA256_CTX sha256;
        SHA256_Init(&sha256);

        if (data_file_ && data_file_->is_open()) {
            data_file_->seekg(0, std::ios::beg);
            std::vector<char> buffer(8192);
            while (data_file_->good()) {
                data_file_->read(buffer.data(), buffer.size());
                SHA256_Update(&sha256, buffer.data(), data_file_->gcount());
            }
        } else {
            SHA256_Update(&sha256, data_buffer_.data(), data_buffer_.size());
        }

        SHA256_Final(hash, &sha256);

        std::stringstream ss;
        for (int i = 0; i < SHA256_DIGEST_LENGTH; ++i) {
            ss << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(hash[i]);
        }
        result.computed_hash = ss.str();
    }

    // Assess integrity
    result.integrity_valid = (result.sync_errors == 0 &&
                             result.parity_errors == 0 &&
                             result.valid_data_percent >= 99.0);

    if (result.sync_errors > 0) {
        result.integrity_issues.push_back("Sync errors detected: " +
                                          std::to_string(result.sync_errors));
    }
    if (result.parity_errors > 0) {
        result.integrity_issues.push_back("Parity errors detected: " +
                                          std::to_string(result.parity_errors));
    }
    if (result.range_violations > 0) {
        result.integrity_issues.push_back("Range violations detected: " +
                                          std::to_string(result.range_violations));
    }

    return result;
}

StatusCode FlightDataRecorderAcquisition::generateQualityReport(const std::string& filepath) {
    std::ofstream file(filepath);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    auto session = getSessionMetadata();
    auto stats = getStatistics();
    auto integrity = validateDataIntegrity();

    file << "FLIGHT DATA RECORDER ACQUISITION QUALITY REPORT\n";
    file << "===============================================\n\n";

    file << "SESSION INFORMATION\n";
    file << "-------------------\n";
    file << "Session ID: " << session.session_id << "\n";
    file << "Flight Number: " << session.flight_number << "\n";
    file << "Aircraft: " << session.aircraft_registration << "\n";
    file << "Aircraft Type: " << session.aircraft_type << "\n\n";

    file << "DATA SOURCE\n";
    file << "-----------\n";
    file << "Manufacturer: " << static_cast<int>(session.data_source.manufacturer) << "\n";
    file << "Model: " << session.data_source.model << "\n";
    file << "Serial: " << session.data_source.serial_number << "\n";
    file << "Calibration Current: " << (session.data_source.calibration_current ? "YES" : "NO") << "\n\n";

    file << "ACQUISITION STATISTICS\n";
    file << "---------------------\n";
    file << "Total Frames Read: " << stats.total_frames_read << "\n";
    file << "Valid Frames: " << stats.valid_frames << "\n";
    file << "Invalid Frames: " << stats.invalid_frames << "\n";
    file << "Parameters Decoded: " << stats.parameters_decoded << "\n";
    file << "Decode Errors: " << stats.decode_errors << "\n";
    file << "File Size: " << stats.file_size_bytes << " bytes\n";
    file << "Processing Time: " << std::fixed << std::setprecision(2)
         << stats.processing_time_sec << " sec\n";
    file << "Throughput: " << stats.throughput_mbps << " MB/s\n\n";

    file << "DATA INTEGRITY\n";
    file << "--------------\n";
    file << "Integrity Valid: " << (integrity.integrity_valid ? "YES" : "NO") << "\n";
    file << "Sync Errors: " << integrity.sync_errors << "\n";
    file << "Parity Errors: " << integrity.parity_errors << "\n";
    file << "Range Violations: " << integrity.range_violations << "\n";
    file << "Valid Data: " << std::fixed << std::setprecision(2)
         << integrity.valid_data_percent << "%\n";

    if (!integrity.computed_hash.empty()) {
        file << "Data Hash (SHA256): " << integrity.computed_hash << "\n";
    }

    if (!integrity.integrity_issues.empty()) {
        file << "\nIntegrity Issues:\n";
        for (const auto& issue : integrity.integrity_issues) {
            file << "  - " << issue << "\n";
        }
    }

    file << "\nCERTIFICATION ASSESSMENT\n";
    file << "-----------------------\n";
    bool cert_ready = integrity.integrity_valid &&
                     session.data_completeness_percent >= 99.0 &&
                     session.data_source.calibration_current;
    file << "Ready for Certification Credit: " << (cert_ready ? "YES" : "NO") << "\n";

    file.close();
    return StatusCode::SUCCESS;
}

StatusCode FlightDataRecorderAcquisition::exportData(const std::string& filepath,
                                                      const std::string& format) {
    std::vector<FDRDataFrame> frames;
    auto status = readAllFrames(frames, nullptr);
    if (status != StatusCode::SUCCESS) {
        return status;
    }

    std::ofstream file(filepath);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    if (format == "csv") {
        // Write header
        file << "frame_number,timestamp_sec,";
        {
            std::lock_guard<std::mutex> lock(params_mutex_);
            for (const auto& [id, def] : parameter_definitions_) {
                file << def.name << ",";
            }
        }
        file << "valid\n";

        // Write data
        for (const auto& frame : frames) {
            file << frame.frame_number << ","
                 << std::fixed << std::setprecision(6) << frame.elapsed_time_sec << ",";

            // Write each parameter value
            std::lock_guard<std::mutex> lock(params_mutex_);
            for (const auto& [id, def] : parameter_definitions_) {
                bool found = false;
                for (const auto& param : frame.parameters) {
                    if (param.parameter_id == id) {
                        file << param.value;
                        found = true;
                        break;
                    }
                }
                if (!found) file << "NaN";
                file << ",";
            }
            file << (frame.frame_valid ? 1 : 0) << "\n";
        }
    }

    file.close();
    return StatusCode::SUCCESS;
}

FlightDataRecorderAcquisition::AcquisitionStatistics
FlightDataRecorderAcquisition::getStatistics() const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    return stats_;
}

StatusCode FlightDataRecorderAcquisition::decodeFrame(const std::vector<uint8_t>& raw_data,
                                                       FDRDataFrame& frame) {
    frame.frame_valid = true;
    frame.parity_errors = 0;
    frame.sync_errors = 0;

    // Validate sync word
    if (!validateSyncWord(raw_data)) {
        frame.sync_errors++;
        frame.frame_valid = false;
        frame.quality_notes.push_back("Invalid sync word");
    }

    // Decode all registered parameters
    std::lock_guard<std::mutex> lock(params_mutex_);
    for (const auto& [id, def] : parameter_definitions_) {
        FDRParameterValue value;
        auto status = decodeParameter(def, raw_data, value);

        if (status == StatusCode::SUCCESS) {
            frame.parameters.push_back(value);

            std::lock_guard<std::mutex> stat_lock(stats_mutex_);
            stats_.parameters_decoded++;
        } else {
            std::lock_guard<std::mutex> stat_lock(stats_mutex_);
            stats_.decode_errors++;
        }
    }

    return frame.frame_valid ? StatusCode::SUCCESS : StatusCode::INVALID_DATA;
}

StatusCode FlightDataRecorderAcquisition::decodeParameter(const FDRParameterDefinition& definition,
                                                           const std::vector<uint8_t>& frame_data,
                                                           FDRParameterValue& value) {
    value.parameter_id = definition.parameter_id;
    value.parameter_name = definition.name;

    // Calculate byte offset
    size_t bit_offset = definition.word_position * 12 + definition.bit_position;
    size_t byte_offset = bit_offset / 8;
    size_t bit_in_byte = bit_offset % 8;

    if (byte_offset >= frame_data.size()) {
        value.is_valid = false;
        value.validity_status = "Parameter outside frame bounds";
        return StatusCode::INVALID_PARAMETER;
    }

    // Extract raw value
    uint32_t raw_value = 0;
    size_t bits_remaining = definition.bit_length;
    size_t current_byte = byte_offset;
    size_t current_bit = bit_in_byte;
    size_t bit_index = 0;

    while (bits_remaining > 0 && current_byte < frame_data.size()) {
        size_t bits_in_this_byte = std::min(bits_remaining, 8 - current_bit);
        uint8_t mask = ((1 << bits_in_this_byte) - 1) << current_bit;
        uint8_t extracted = (frame_data[current_byte] & mask) >> current_bit;
        raw_value |= static_cast<uint32_t>(extracted) << bit_index;

        bits_remaining -= bits_in_this_byte;
        bit_index += bits_in_this_byte;
        current_byte++;
        current_bit = 0;
    }

    value.raw_value = raw_value;

    // Convert to engineering units
    double eng_value;
    if (definition.is_signed) {
        // Sign extend if necessary
        if (raw_value & (1 << (definition.bit_length - 1))) {
            uint32_t sign_mask = ~((1 << definition.bit_length) - 1);
            raw_value |= sign_mask;
        }
        eng_value = static_cast<double>(static_cast<int32_t>(raw_value));
    } else {
        eng_value = static_cast<double>(raw_value);
    }

    eng_value = eng_value * definition.scale_factor + definition.offset;
    value.value = eng_value;

    // Validate range
    value.is_valid = (eng_value >= definition.min_valid && eng_value <= definition.max_valid);
    if (!value.is_valid) {
        value.validity_status = "Value out of range";
    } else {
        value.validity_status = "Valid";
    }

    return StatusCode::SUCCESS;
}

bool FlightDataRecorderAcquisition::validateSyncWord(const std::vector<uint8_t>& frame_data) {
    if (frame_data.size() < 2) {
        return false;
    }

    // ARINC 717 sync pattern: 0x247 (first subframe) or variations
    uint16_t sync = static_cast<uint16_t>(frame_data[0]) |
                   (static_cast<uint16_t>(frame_data[1] & 0x0F) << 8);

    // Check for valid sync patterns
    return (sync == 0x247 || sync == 0x5B8 || sync == 0xA47 || sync == 0xDB8);
}

uint32_t FlightDataRecorderAcquisition::calculateChecksum(const std::vector<uint8_t>& frame_data) {
    uint32_t checksum = 0;
    for (size_t i = 0; i < frame_data.size(); ++i) {
        checksum ^= frame_data[i];
    }
    return checksum;
}

StatusCode FlightDataRecorderAcquisition::detectDataFormat(FDRDataFormat& format) {
    std::vector<uint8_t> header(256);

    if (data_file_ && data_file_->is_open()) {
        data_file_->seekg(0, std::ios::beg);
        data_file_->read(reinterpret_cast<char*>(header.data()), header.size());
        data_file_->seekg(0, std::ios::beg);
    } else if (!data_buffer_.empty()) {
        size_t copy_size = std::min(header.size(), data_buffer_.size());
        std::copy(data_buffer_.begin(), data_buffer_.begin() + copy_size, header.begin());
    } else {
        return StatusCode::ERROR_NOT_FOUND;
    }

    // Check for ARINC 717 sync patterns
    if (validateSyncWord(header)) {
        format = FDRDataFormat::ARINC_717;
        return StatusCode::SUCCESS;
    }

    // Check for CSV header
    std::string header_str(header.begin(), header.end());
    if (header_str.find(',') != std::string::npos &&
        (header_str.find("timestamp") != std::string::npos ||
         header_str.find("frame") != std::string::npos)) {
        format = FDRDataFormat::CSV_DECODED;
        return StatusCode::SUCCESS;
    }

    // Default to raw format
    format = FDRDataFormat::ARINC_717;
    return StatusCode::SUCCESS;
}

StatusCode FlightDataRecorderAcquisition::parseFileHeader() {
    // Parse any file header information
    // Implementation depends on specific file format
    return StatusCode::SUCCESS;
}

void FlightDataRecorderAcquisition::resetState() {
    std::lock_guard<std::mutex> lock(params_mutex_);
    parameter_definitions_.clear();

    {
        std::lock_guard<std::mutex> frame_lock(frame_mutex_);
        frame_cache_.clear();
        frames_loaded_ = false;
    }

    {
        std::lock_guard<std::mutex> session_lock(session_mutex_);
        current_session_ = FDRRecordingSession();
    }

    {
        std::lock_guard<std::mutex> stats_lock(stats_mutex_);
        stats_ = AcquisitionStatistics();
    }
}

std::unique_ptr<FlightDataRecorderAcquisition> createFDRAcquisition() {
    return std::make_unique<FlightDataRecorderAcquisition>();
}

// FDRDataFileParser implementations

StatusCode FDRDataFileParser::parseARINC717(const std::string& filepath,
                                             std::vector<FDRDataFrame>& frames) {
    auto acquisition = createFDRAcquisition();

    FDRAcquisitionConfig config;
    config.expected_format = FDRDataFormat::ARINC_717;
    acquisition->initialize(config);

    FDRRecordingSession session;
    auto status = acquisition->openDataFile(filepath, session);
    if (status != StatusCode::SUCCESS) {
        return status;
    }

    return acquisition->readAllFrames(frames, nullptr);
}

StatusCode FDRDataFileParser::detectFormat(const std::string& filepath,
                                            FDRDataFormat& format) {
    std::ifstream file(filepath, std::ios::binary);
    if (!file.is_open()) {
        return StatusCode::FILE_NOT_FOUND;
    }

    std::vector<uint8_t> header(256);
    file.read(reinterpret_cast<char*>(header.data()), header.size());
    file.close();

    // Check for ARINC 717 sync patterns
    uint16_t sync = static_cast<uint16_t>(header[0]) |
                   (static_cast<uint16_t>(header[1] & 0x0F) << 8);

    if (sync == 0x247 || sync == 0x5B8 || sync == 0xA47 || sync == 0xDB8) {
        format = FDRDataFormat::ARINC_717;
        return StatusCode::SUCCESS;
    }

    // Check for CSV
    std::string header_str(header.begin(), header.end());
    if (header_str.find(',') != std::string::npos) {
        format = FDRDataFormat::CSV_DECODED;
        return StatusCode::SUCCESS;
    }

    format = FDRDataFormat::VENDOR_SPECIFIC;
    return StatusCode::SUCCESS;
}

} // namespace flight_test
} // namespace ap
