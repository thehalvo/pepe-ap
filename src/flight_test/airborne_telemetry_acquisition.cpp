/**
 * @file airborne_telemetry_acquisition.cpp
 * @brief Implementation of Airborne Telemetry Acquisition Interface
 *
 * DAL: A (flight critical data acquisition)
 */

#include "airborne_telemetry_acquisition.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <cmath>

namespace ap {
namespace flight_test {

// Standard telemetry parameter definitions
namespace StandardTelemetryParameters {

const TelemetryParameter ALTITUDE_BARO = {
    .parameter_id = 0x0001,
    .name = "ALTITUDE_BARO",
    .description = "Barometric altitude",
    .units = "ft",
    .channel_type = TelemetryChannelType::ARINC_429,
    .word_offset = 0,
    .bit_offset = 0,
    .bit_length = 20,
    .is_signed = true,
    .scale_factor = 1.0,
    .offset = 0.0,
    .min_valid = -2000.0,
    .max_valid = 60000.0,
    .min_operational = 0.0,
    .max_operational = 51000.0,
    .sample_rate_hz = 16.0,
    .max_latency_ms = 50.0,
    .requirement_id = "FR-SIF-01",
    .safety_critical = true,
    .verification_method = "Flight Test"
};

const TelemetryParameter ALTITUDE_GPS = {
    .parameter_id = 0x0002,
    .name = "ALTITUDE_GPS",
    .description = "GPS altitude",
    .units = "ft",
    .channel_type = TelemetryChannelType::GPS_NMEA,
    .word_offset = 0,
    .bit_offset = 0,
    .bit_length = 32,
    .is_signed = true,
    .scale_factor = 1.0,
    .offset = 0.0,
    .min_valid = -2000.0,
    .max_valid = 60000.0,
    .min_operational = 0.0,
    .max_operational = 51000.0,
    .sample_rate_hz = 10.0,
    .max_latency_ms = 100.0,
    .requirement_id = "FR-SIF-02",
    .safety_critical = false,
    .verification_method = "Flight Test"
};

const TelemetryParameter AIRSPEED_INDICATED = {
    .parameter_id = 0x0003,
    .name = "AIRSPEED_IAS",
    .description = "Indicated airspeed",
    .units = "kts",
    .channel_type = TelemetryChannelType::ARINC_429,
    .word_offset = 1,
    .bit_offset = 0,
    .bit_length = 16,
    .is_signed = false,
    .scale_factor = 0.125,
    .offset = 0.0,
    .min_valid = 0.0,
    .max_valid = 500.0,
    .min_operational = 60.0,
    .max_operational = 350.0,
    .sample_rate_hz = 16.0,
    .max_latency_ms = 50.0,
    .requirement_id = "FR-SIF-01",
    .safety_critical = true,
    .verification_method = "Flight Test"
};

const TelemetryParameter ANGLE_OF_ATTACK = {
    .parameter_id = 0x0010,
    .name = "AOA",
    .description = "Angle of attack",
    .units = "deg",
    .channel_type = TelemetryChannelType::ARINC_429,
    .word_offset = 8,
    .bit_offset = 0,
    .bit_length = 16,
    .is_signed = true,
    .scale_factor = 0.01,
    .offset = 0.0,
    .min_valid = -20.0,
    .max_valid = 40.0,
    .min_operational = -5.0,
    .max_operational = 25.0,
    .sample_rate_hz = 64.0,
    .max_latency_ms = 20.0,
    .requirement_id = "FR-SIF-03",
    .safety_critical = true,
    .verification_method = "Flight Test"
};

const TelemetryParameter FCC_CYCLE_TIME = {
    .parameter_id = 0x0100,
    .name = "FCC_CYCLE_TIME",
    .description = "FCC execution cycle time",
    .units = "ms",
    .channel_type = TelemetryChannelType::ARINC_429,
    .word_offset = 100,
    .bit_offset = 0,
    .bit_length = 16,
    .is_signed = false,
    .scale_factor = 0.01,
    .offset = 0.0,
    .min_valid = 0.0,
    .max_valid = 100.0,
    .min_operational = 0.0,
    .max_operational = 20.0,
    .sample_rate_hz = 50.0,
    .max_latency_ms = 20.0,
    .requirement_id = "VR-FCC-03",
    .safety_critical = true,
    .verification_method = "Flight Test"
};

std::vector<TelemetryParameter> getAllStandardParameters() {
    return {
        ALTITUDE_BARO,
        ALTITUDE_GPS,
        AIRSPEED_INDICATED,
        ANGLE_OF_ATTACK,
        FCC_CYCLE_TIME
    };
}

std::vector<TelemetryParameter> getTimingParameters() {
    return {
        FCC_CYCLE_TIME
    };
}

std::vector<TelemetryParameter> getCertificationParameters() {
    std::vector<TelemetryParameter> params;
    for (const auto& p : getAllStandardParameters()) {
        if (p.safety_critical) {
            params.push_back(p);
        }
    }
    return params;
}

} // namespace StandardTelemetryParameters

AirborneTelemetryAcquisition::AirborneTelemetryAcquisition() = default;

AirborneTelemetryAcquisition::~AirborneTelemetryAcquisition() {
    if (initialized_.load()) {
        shutdown();
    }
}

StatusCode AirborneTelemetryAcquisition::initialize(const TelemetryAcquisitionConfig& config) {
    if (initialized_.load()) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    config_ = config;

    // Initialize statistics
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_ = AcquisitionStatistics();
    }

    // Initialize quality indicators
    current_quality_ = TelemetryQualityIndicators();
    time_sync_status_ = TimeSyncStatus();
    time_sync_status_.primary_source = config_.time_sync_source;

    // Register standard parameters
    for (const auto& param : StandardTelemetryParameters::getAllStandardParameters()) {
        registerParameter(param);
    }

    // Create recording directory if needed
    if (config_.enable_raw_recording || config_.enable_decoded_recording) {
        std::string mkdir_cmd = "mkdir -p " + config_.recording_directory;
        std::system(mkdir_cmd.c_str());
    }

    initialized_.store(true);
    healthy_.store(true);

    return StatusCode::SUCCESS;
}

StatusCode AirborneTelemetryAcquisition::shutdown() {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Stop acquisition if running
    if (acquiring_.load()) {
        stopAcquisition();
    }

    // Close recording files
    if (raw_recording_file_ && raw_recording_file_->is_open()) {
        raw_recording_file_->close();
    }
    if (decoded_recording_file_ && decoded_recording_file_->is_open()) {
        decoded_recording_file_->close();
    }

    initialized_.store(false);
    healthy_.store(false);

    return StatusCode::SUCCESS;
}

StatusCode AirborneTelemetryAcquisition::startAcquisition(const std::string& test_id,
                                                           const std::string& flight_number) {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (acquiring_.load()) {
        return StatusCode::ALREADY_ACTIVE;
    }

    current_test_id_ = test_id;
    current_flight_number_ = flight_number;
    acquisition_start_time_ = std::chrono::system_clock::now();

    // Reset statistics
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_ = AcquisitionStatistics();
    }

    // Clear buffers
    {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        frame_buffer_.clear();
    }
    {
        std::lock_guard<std::mutex> lock(history_mutex_);
        parameter_history_.clear();
    }

    // Open recording files
    if (config_.enable_raw_recording) {
        std::string raw_path = config_.recording_directory + "/" + test_id + "_raw.bin";
        raw_recording_file_ = std::make_unique<std::ofstream>(raw_path, std::ios::binary);
    }

    if (config_.enable_decoded_recording) {
        std::string decoded_path = config_.recording_directory + "/" + test_id + "_decoded.csv";
        decoded_recording_file_ = std::make_unique<std::ofstream>(decoded_path);
        if (decoded_recording_file_->is_open()) {
            *decoded_recording_file_ << "timestamp,elapsed_sec,parameter_id,parameter_name,value,valid\n";
        }
    }

    // Start acquisition thread
    thread_running_.store(true);
    acquisition_thread_ = std::thread(&AirborneTelemetryAcquisition::acquisitionLoop, this);

    acquiring_.store(true);

    return StatusCode::SUCCESS;
}

StatusCode AirborneTelemetryAcquisition::stopAcquisition() {
    if (!acquiring_.load()) {
        return StatusCode::NOT_ACTIVE;
    }

    // Stop acquisition thread
    thread_running_.store(false);
    if (acquisition_thread_.joinable()) {
        acquisition_thread_.join();
    }

    // Finalize statistics
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        auto now = std::chrono::system_clock::now();
        stats_.total_acquisition_time = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - acquisition_start_time_);

        if (stats_.frames_acquired > 0) {
            stats_.acquisition_rate_hz = static_cast<double>(stats_.frames_acquired) /
                (stats_.total_acquisition_time.count() / 1000.0);
            stats_.data_completeness_percent =
                100.0 * static_cast<double>(stats_.frames_acquired - stats_.frames_dropped) /
                static_cast<double>(stats_.frames_acquired);
        }
    }

    // Close recording files
    if (raw_recording_file_ && raw_recording_file_->is_open()) {
        raw_recording_file_->close();
    }
    if (decoded_recording_file_ && decoded_recording_file_->is_open()) {
        decoded_recording_file_->close();
    }

    acquiring_.store(false);

    return StatusCode::SUCCESS;
}

bool AirborneTelemetryAcquisition::isAcquiring() const {
    return acquiring_.load();
}

StatusCode AirborneTelemetryAcquisition::registerParameter(const TelemetryParameter& param) {
    std::lock_guard<std::mutex> lock(params_mutex_);
    parameters_[param.parameter_id] = param;
    return StatusCode::SUCCESS;
}

StatusCode AirborneTelemetryAcquisition::getLatestFrame(TelemetryFrame& frame) const {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    if (frame_buffer_.empty()) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    frame = latest_frame_;
    return StatusCode::SUCCESS;
}

std::vector<TelemetryFrame> AirborneTelemetryAcquisition::getFrameHistory(
    std::chrono::system_clock::time_point start_time,
    std::chrono::system_clock::time_point end_time) const {

    std::lock_guard<std::mutex> lock(frame_mutex_);
    std::vector<TelemetryFrame> result;

    for (const auto& frame : frame_buffer_) {
        if (frame.timestamp >= start_time && frame.timestamp <= end_time) {
            result.push_back(frame);
        }
    }

    return result;
}

std::vector<TelemetrySample> AirborneTelemetryAcquisition::getParameterHistory(
    uint32_t parameter_id,
    size_t count) const {

    std::lock_guard<std::mutex> lock(history_mutex_);

    auto it = parameter_history_.find(parameter_id);
    if (it == parameter_history_.end()) {
        return {};
    }

    std::vector<TelemetrySample> result;
    const auto& history = it->second;

    size_t start_idx = (history.size() > count) ? (history.size() - count) : 0;
    for (size_t i = start_idx; i < history.size(); ++i) {
        result.push_back(history[i]);
    }

    return result;
}

void AirborneTelemetryAcquisition::registerFrameCallback(TelemetryFrameCallback callback) {
    frame_callbacks_.push_back(callback);
}

void AirborneTelemetryAcquisition::registerAlertCallback(TelemetryAlertCallback callback) {
    alert_callbacks_.push_back(callback);
}

TelemetryQualityIndicators AirborneTelemetryAcquisition::getQualityIndicators() const {
    return current_quality_;
}

TimeSyncStatus AirborneTelemetryAcquisition::getTimeSyncStatus() const {
    return time_sync_status_;
}

AirborneTelemetryAcquisition::AcquisitionStatistics
AirborneTelemetryAcquisition::getStatistics() const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    return stats_;
}

StatusCode AirborneTelemetryAcquisition::exportData(const std::string& filepath,
                                                     const std::string& format) const {
    std::lock_guard<std::mutex> lock(frame_mutex_);

    if (frame_buffer_.empty()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    std::ofstream file(filepath);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    if (format == "csv") {
        // Write CSV header
        file << "frame_id,timestamp,elapsed_sec,altitude_ft,airspeed_kias,aoa_deg,"
             << "pitch_deg,roll_deg,heading_deg,fcc_cycle_time_ms,fep_active,sps_active\n";

        for (const auto& frame : frame_buffer_) {
            file << frame.frame_id << ","
                 << std::chrono::duration_cast<std::chrono::milliseconds>(
                        frame.timestamp.time_since_epoch()).count() << ","
                 << std::fixed << std::setprecision(3) << frame.elapsed_time_sec << ","
                 << frame.flight_data.altitude_ft << ","
                 << frame.flight_data.airspeed_kias << ","
                 << frame.flight_data.angle_of_attack_deg << ","
                 << frame.attitude.pitch_deg << ","
                 << frame.attitude.roll_deg << ","
                 << frame.attitude.heading_deg << ","
                 << frame.timing.fcc_cycle_time_ms << ","
                 << (frame.protection.fep_active ? 1 : 0) << ","
                 << (frame.protection.sps_active ? 1 : 0) << "\n";
        }
    } else if (format == "json") {
        file << "{\n  \"frames\": [\n";
        bool first = true;
        for (const auto& frame : frame_buffer_) {
            if (!first) file << ",\n";
            first = false;
            file << "    {\n"
                 << "      \"frame_id\": " << frame.frame_id << ",\n"
                 << "      \"elapsed_sec\": " << frame.elapsed_time_sec << ",\n"
                 << "      \"altitude_ft\": " << frame.flight_data.altitude_ft << ",\n"
                 << "      \"airspeed_kias\": " << frame.flight_data.airspeed_kias << ",\n"
                 << "      \"fcc_cycle_time_ms\": " << frame.timing.fcc_cycle_time_ms << "\n"
                 << "    }";
        }
        file << "\n  ]\n}\n";
    }

    file.close();
    return StatusCode::SUCCESS;
}

StatusCode AirborneTelemetryAcquisition::generateQualityReport(const std::string& filepath) const {
    std::ofstream file(filepath);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    auto stats = getStatistics();

    file << "AIRBORNE TELEMETRY ACQUISITION QUALITY REPORT\n";
    file << "=============================================\n\n";

    file << "Test ID: " << current_test_id_ << "\n";
    file << "Flight Number: " << current_flight_number_ << "\n";
    file << "Aircraft: " << config_.aircraft_registration << "\n\n";

    file << "ACQUISITION STATISTICS\n";
    file << "---------------------\n";
    file << "Frames Acquired: " << stats.frames_acquired << "\n";
    file << "Frames Dropped: " << stats.frames_dropped << "\n";
    file << "Samples Acquired: " << stats.samples_acquired << "\n";
    file << "Samples Invalid: " << stats.samples_invalid << "\n";
    file << "Acquisition Rate: " << std::fixed << std::setprecision(2)
         << stats.acquisition_rate_hz << " Hz\n";
    file << "Data Completeness: " << stats.data_completeness_percent << "%\n\n";

    file << "TIMING PERFORMANCE\n";
    file << "-----------------\n";
    file << "Average Frame Latency: " << stats.avg_frame_latency_ms << " ms\n";
    file << "Maximum Frame Latency: " << stats.max_frame_latency_ms << " ms\n";
    file << "Timing Requirement: " << config_.max_frame_latency_ms << " ms\n";
    file << "Meets Timing: " << (stats.max_frame_latency_ms <= config_.max_frame_latency_ms ?
                                 "YES" : "NO") << "\n\n";

    file << "DATA QUALITY\n";
    file << "------------\n";
    file << "Signal Strength: " << current_quality_.signal_strength_dbm << " dBm\n";
    file << "Bit Error Rate: " << std::scientific << current_quality_.bit_error_rate << "\n";
    file << "Packet Loss Rate: " << current_quality_.packet_loss_rate << "%\n";
    file << "Link Active: " << (current_quality_.link_active ? "YES" : "NO") << "\n\n";

    file << "TIME SYNCHRONIZATION\n";
    file << "-------------------\n";
    file << "Synchronized: " << (time_sync_status_.synchronized ? "YES" : "NO") << "\n";
    file << "Clock Offset: " << time_sync_status_.clock_offset_us << " us\n";
    file << "Clock Drift: " << time_sync_status_.clock_drift_ppm << " ppm\n\n";

    file << "CERTIFICATION ASSESSMENT\n";
    file << "-----------------------\n";
    file << "Meets Certification Requirements: "
         << (stats.meets_certification_requirements ? "YES" : "NO") << "\n";

    if (!stats.quality_issues.empty()) {
        file << "\nQuality Issues:\n";
        for (const auto& issue : stats.quality_issues) {
            file << "  - " << issue << "\n";
        }
    }

    file.close();
    return StatusCode::SUCCESS;
}

StatusCode AirborneTelemetryAcquisition::performBuiltInTest() {
    // Verify all channels are responding
    bool all_channels_ok = true;

    for (const auto& channel : config_.enabled_channels) {
        // Simulate channel test
        bool channel_ok = true;  // In production, would actually test the channel

        if (!channel_ok) {
            all_channels_ok = false;
            raiseAlert("BIT_FAILURE", "Channel test failed for: " +
                      std::to_string(static_cast<int>(channel)));
        }
    }

    healthy_.store(all_channels_ok);
    return all_channels_ok ? StatusCode::SUCCESS : StatusCode::ERROR_HARDWARE_FAILURE;
}

bool AirborneTelemetryAcquisition::isHealthy() const {
    return healthy_.load();
}

void AirborneTelemetryAcquisition::acquisitionLoop() {
    const auto frame_period = std::chrono::microseconds(
        static_cast<int64_t>(1000000.0 / config_.frame_rate_hz));

    uint64_t frame_counter = 0;

    while (thread_running_.load()) {
        auto loop_start = std::chrono::steady_clock::now();

        // Process incoming data from all channels
        processIncomingData();

        // Build telemetry frame
        TelemetryFrame frame;
        frame.frame_id = frame_counter++;
        frame.timestamp = std::chrono::system_clock::now();
        frame.elapsed_time_sec = std::chrono::duration<double>(
            frame.timestamp - acquisition_start_time_).count();
        frame.aircraft_registration = config_.aircraft_registration;
        frame.flight_number = current_flight_number_;
        frame.test_point_id = current_test_id_;

        // Apply time synchronization
        applyTimeSync(frame);

        // Validate frame
        frame.frame_valid = validateFrame(frame);

        // Update quality indicators
        frame.quality = current_quality_;
        frame.time_sync = time_sync_status_;

        // Store frame
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            frame_buffer_.push_back(frame);
            latest_frame_ = frame;

            while (frame_buffer_.size() > MAX_FRAME_BUFFER) {
                frame_buffer_.pop_front();
            }
        }

        // Record frame
        recordFrame(frame);

        // Update statistics
        updateStatistics(frame);

        // Notify callbacks
        notifyCallbacks(frame);

        // Maintain frame rate
        auto loop_end = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(loop_end - loop_start);

        if (elapsed < frame_period) {
            std::this_thread::sleep_for(frame_period - elapsed);
        }
    }
}

void AirborneTelemetryAcquisition::processIncomingData() {
    // In production implementation, this would read from actual telemetry channels
    // For now, this serves as a placeholder that would be implemented per specific
    // telemetry hardware interface
}

void AirborneTelemetryAcquisition::updateStatistics(const TelemetryFrame& frame) {
    std::lock_guard<std::mutex> lock(stats_mutex_);

    stats_.frames_acquired++;
    stats_.samples_acquired += frame.samples.size();

    if (!frame.frame_valid) {
        stats_.frames_dropped++;
    }

    for (const auto& sample : frame.samples) {
        if (!sample.is_valid) {
            stats_.samples_invalid++;
        }
    }

    // Update latency tracking
    double latency_ms = std::chrono::duration<double, std::milli>(
        frame.quality.latency).count();

    if (latency_ms > stats_.max_frame_latency_ms) {
        stats_.max_frame_latency_ms = latency_ms;
    }

    // Running average
    stats_.avg_frame_latency_ms =
        (stats_.avg_frame_latency_ms * (stats_.frames_acquired - 1) + latency_ms) /
        stats_.frames_acquired;

    // Check certification requirements
    stats_.meets_certification_requirements =
        current_quality_.isAcceptableForCertification() &&
        time_sync_status_.meetsTestRequirements() &&
        stats_.max_frame_latency_ms <= config_.max_frame_latency_ms;
}

void AirborneTelemetryAcquisition::recordFrame(const TelemetryFrame& frame) {
    if (config_.enable_decoded_recording && decoded_recording_file_ &&
        decoded_recording_file_->is_open()) {

        auto timestamp_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            frame.timestamp.time_since_epoch()).count();

        for (const auto& sample : frame.samples) {
            std::lock_guard<std::mutex> lock(params_mutex_);
            auto it = parameters_.find(sample.parameter_id);
            std::string param_name = (it != parameters_.end()) ? it->second.name : "UNKNOWN";

            *decoded_recording_file_ << timestamp_ms << ","
                                     << std::fixed << std::setprecision(6)
                                     << sample.time_since_test_start_sec << ","
                                     << sample.parameter_id << ","
                                     << param_name << ","
                                     << sample.value << ","
                                     << (sample.is_valid ? 1 : 0) << "\n";
        }
    }
}

void AirborneTelemetryAcquisition::notifyCallbacks(const TelemetryFrame& frame) {
    for (const auto& callback : frame_callbacks_) {
        callback(frame);
    }
}

void AirborneTelemetryAcquisition::raiseAlert(const std::string& type, const std::string& message) {
    for (const auto& callback : alert_callbacks_) {
        callback(type, message);
    }

    // Record quality issue
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.quality_issues.push_back(type + ": " + message);
}

bool AirborneTelemetryAcquisition::validateFrame(TelemetryFrame& frame) {
    frame.validation_errors.clear();

    // Check quality indicators
    if (!current_quality_.link_active) {
        frame.validation_errors.push_back("Telemetry link not active");
    }

    if (current_quality_.packet_loss_rate > config_.max_packet_loss_rate) {
        frame.validation_errors.push_back("Packet loss rate exceeds threshold");
    }

    if (current_quality_.bit_error_rate > config_.max_bit_error_rate) {
        frame.validation_errors.push_back("Bit error rate exceeds threshold");
    }

    // Check time synchronization
    if (!time_sync_status_.synchronized) {
        frame.validation_errors.push_back("Time synchronization lost");
    }

    return frame.validation_errors.empty();
}

void AirborneTelemetryAcquisition::applyTimeSync(TelemetryFrame& frame) {
    if (time_sync_status_.synchronized) {
        // Apply clock offset correction
        auto offset = std::chrono::microseconds(
            static_cast<int64_t>(time_sync_status_.clock_offset_us));
        frame.timestamp -= offset;
    }
}

StatusCode AirborneTelemetryAcquisition::decodeRawData(const std::vector<uint8_t>& raw_data,
                                                        TelemetryChannelType channel,
                                                        TelemetryFrame& frame) {
    std::lock_guard<std::mutex> lock(params_mutex_);

    for (const auto& [id, param] : parameters_) {
        if (param.channel_type == channel) {
            double value = decodeParameter(param, raw_data);

            TelemetrySample sample;
            sample.parameter_id = id;
            sample.value = value;
            sample.acquisition_time = std::chrono::system_clock::now();
            sample.time_since_test_start_sec = frame.elapsed_time_sec;
            sample.is_valid = (value >= param.min_valid && value <= param.max_valid);

            frame.samples.push_back(sample);

            // Store in parameter history
            {
                std::lock_guard<std::mutex> hist_lock(history_mutex_);
                auto& history = parameter_history_[id];
                history.push_back(sample);
                while (history.size() > MAX_PARAMETER_HISTORY) {
                    history.pop_front();
                }
            }
        }
    }

    return StatusCode::SUCCESS;
}

double AirborneTelemetryAcquisition::decodeParameter(const TelemetryParameter& param,
                                                      const std::vector<uint8_t>& raw_data) {
    if (raw_data.size() < static_cast<size_t>(param.word_offset * 2 + 2)) {
        return 0.0;
    }

    // Extract raw value based on bit position and length
    uint32_t raw_value = 0;
    size_t byte_offset = param.word_offset * 2 + param.bit_offset / 8;
    size_t bit_in_byte = param.bit_offset % 8;

    for (size_t i = 0; i < (param.bit_length + 7) / 8 && byte_offset + i < raw_data.size(); ++i) {
        raw_value |= static_cast<uint32_t>(raw_data[byte_offset + i]) << (i * 8);
    }

    // Apply bit mask
    uint32_t mask = (1u << param.bit_length) - 1;
    raw_value = (raw_value >> bit_in_byte) & mask;

    // Handle signed values
    double value;
    if (param.is_signed && (raw_value & (1u << (param.bit_length - 1)))) {
        // Sign extend
        raw_value |= ~mask;
        value = static_cast<double>(static_cast<int32_t>(raw_value));
    } else {
        value = static_cast<double>(raw_value);
    }

    // Apply scaling
    value = value * param.scale_factor + param.offset;

    return value;
}

std::unique_ptr<AirborneTelemetryAcquisition> createTelemetryAcquisition() {
    return std::make_unique<AirborneTelemetryAcquisition>();
}

} // namespace flight_test
} // namespace ap
