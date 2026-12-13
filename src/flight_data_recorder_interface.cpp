#include "flight_data_recorder_interface.h"
#include "logger.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <cstring>

namespace ap {

namespace {
std::string toString(StatusCode code) {
    switch (code) {
        case StatusCode::SUCCESS: return "SUCCESS";
        case StatusCode::ERROR_GENERAL: return "ERROR_GENERAL";
        case StatusCode::ERROR_TIMEOUT: return "ERROR_TIMEOUT";
        case StatusCode::NOT_INITIALIZED: return "NOT_INITIALIZED";
        case StatusCode::FAILURE: return "FAILURE";
        case StatusCode::FILE_WRITE_ERROR: return "FILE_WRITE_ERROR";
        case StatusCode::FILE_READ_ERROR: return "FILE_READ_ERROR";
        default: return "UNKNOWN_STATUS_" + std::to_string(static_cast<int>(code));
    }
}
} // anonymous namespace

// Standard FDR parameter definitions
namespace FDRStandardParameters {
    const FDRParameter ALTITUDE = {
        1, "Altitude", "feet", FDRParameterType::MANDATORY,
        FDRRecordingRate::RATE_4HZ, -2000.0f, 60000.0f, 1.0f, 20, true,
        "REQ-FDR-001", "Direct measurement", true
    };
    
    const FDRParameter AIRSPEED = {
        2, "Indicated Airspeed", "knots", FDRParameterType::MANDATORY,
        FDRRecordingRate::RATE_4HZ, 0.0f, 500.0f, 0.5f, 16, false,
        "REQ-FDR-002", "Direct measurement", true
    };
    
    const FDRParameter HEADING = {
        3, "Magnetic Heading", "degrees", FDRParameterType::MANDATORY,
        FDRRecordingRate::RATE_4HZ, 0.0f, 360.0f, 0.5f, 16, false,
        "REQ-FDR-003", "Direct measurement", true
    };
    
    const FDRParameter PITCH_ATTITUDE = {
        4, "Pitch Attitude", "degrees", FDRParameterType::MANDATORY,
        FDRRecordingRate::RATE_16HZ, -90.0f, 90.0f, 0.1f, 16, true,
        "REQ-FDR-004", "Direct measurement", true
    };
    
    const FDRParameter ROLL_ATTITUDE = {
        5, "Roll Attitude", "degrees", FDRParameterType::MANDATORY,
        FDRRecordingRate::RATE_16HZ, -180.0f, 180.0f, 0.1f, 16, true,
        "REQ-FDR-005", "Direct measurement", true
    };
    
    const FDRParameter VERTICAL_ACCELERATION = {
        6, "Vertical Acceleration", "g", FDRParameterType::MANDATORY,
        FDRRecordingRate::RATE_16HZ, -3.0f, 6.0f, 0.01f, 12, true,
        "REQ-FDR-006", "Direct measurement", true
    };
    
    const FDRParameter AUTOPILOT_ENGAGED = {
        20, "Autopilot Engaged", "discrete", FDRParameterType::MANDATORY,
        FDRRecordingRate::RATE_1HZ, 0.0f, 1.0f, 1.0f, 1, false,
        "REQ-FDR-020", "Discrete signal", true
    };
    
    const FDRParameter AP_MODE = {
        21, "Autopilot Mode", "enum", FDRParameterType::SUPPLEMENTAL,
        FDRRecordingRate::RATE_1HZ, 0.0f, 31.0f, 1.0f, 5, false,
        "REQ-AP-101", "Mode encoding", true
    };
    
    const FDRParameter AP_COMMAND_PITCH = {
        22, "AP Command Pitch", "degrees", FDRParameterType::SUPPLEMENTAL,
        FDRRecordingRate::RATE_4HZ, -30.0f, 30.0f, 0.1f, 12, true,
        "REQ-AP-102", "Computed value", true
    };
    
    const FDRParameter ENVELOPE_PROTECTION_ACTIVE = {
        30, "Envelope Protection", "discrete", FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_4HZ, 0.0f, 1.0f, 1.0f, 1, false,
        "REQ-FEP-001", "Discrete signal", true
    };
    
    const FDRParameter TIMING_MARGIN = {
        40, "Timing Margin", "percent", FDRParameterType::CERTIFICATION,
        FDRRecordingRate::RATE_1HZ, 0.0f, 100.0f, 0.1f, 10, false,
        "REQ-CERT-001", "Computed value", false
    };
}

StandardFlightDataRecorderInterface::StandardFlightDataRecorderInterface()
    : frame_counter_(0),
      current_subframe_(0),
      current_word_(0),
      last_performance_check_(std::chrono::steady_clock::now()) {
}

StandardFlightDataRecorderInterface::~StandardFlightDataRecorderInterface() {
    if (initialized_) {
        shutdown();
    }
}

StatusCode StandardFlightDataRecorderInterface::initialize(const FDRInterfaceConfig& config) {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    
    if (initialized_) {
        Logger::warning("FDR interface already initialized");
        return StatusCode::ALREADY_INITIALIZED;
    }
    
    config_ = config;
    initialization_time_ = std::chrono::steady_clock::now();
    
    // Initialize appropriate bus interface
    if (config.fdr_bus_type == "ARINC_629") {
        // Initialize ARINC 629 for high-speed FDR communication
        avionics::ARINC629Interface::Config arinc629_config;
        arinc629_config.port_name = "FDR_BUS";
        arinc629_config.enable_bit_monitoring = true;
        arinc629_config.enable_performance_monitoring = config.enable_performance_monitoring;
        arinc629_config.max_error_rate = config.max_data_loss_rate;
        
        arinc629_ = avionics::createARINC629Interface(arinc629_config);
        if (!arinc629_) {
            Logger::error("Failed to create ARINC 629 interface");
            return StatusCode::NOT_INITIALIZED;
        }
        
        StatusCode status = arinc629_->initialize();
        if (status != StatusCode::SUCCESS) {
            Logger::error("Failed to initialize ARINC 629 interface: " + toString(status));
            return status;
        }
    } else {
        // Initialize ARINC 429 for standard FDR communication
        avionics::ARINC429Interface::Config arinc429_config;
        arinc429_config.data_rate = avionics::ARINC429DataRate::HIGH_SPEED;
        arinc429_config.port_name = "FDR_BUS";
        arinc429_config.enable_bit_monitoring = true;
        arinc429_config.enable_performance_monitoring = config.enable_performance_monitoring;
        
        arinc429_ = avionics::createARINC429Interface(arinc429_config);
        if (!arinc429_) {
            Logger::error("Failed to create ARINC 429 interface");
            return StatusCode::NOT_INITIALIZED;
        }
        
        StatusCode status = arinc429_->initialize();
        if (status != StatusCode::SUCCESS) {
            Logger::error("Failed to initialize ARINC 429 interface: " + toString(status));
            return status;
        }
    }
    
    {
        std::lock_guard<std::mutex> params_lock(params_mutex_);
        registered_params_.clear();
        current_values_.clear();
    }

    initialized_ = true;
    recording_ = false;
    healthy_ = true;

    bool parameter_registration_succeeded = true;
    const auto register_standard_parameter =
        [this, &parameter_registration_succeeded](const FDRParameter& parameter) {
            if (registerParameter(parameter) != StatusCode::SUCCESS) {
                parameter_registration_succeeded = false;
            }
        };

    // Register standard autopilot parameters
    if (config.enable_mandatory_params) {
        register_standard_parameter(FDRStandardParameters::ALTITUDE);
        register_standard_parameter(FDRStandardParameters::AIRSPEED);
        register_standard_parameter(FDRStandardParameters::HEADING);
        register_standard_parameter(FDRStandardParameters::PITCH_ATTITUDE);
        register_standard_parameter(FDRStandardParameters::ROLL_ATTITUDE);
        register_standard_parameter(FDRStandardParameters::VERTICAL_ACCELERATION);
        register_standard_parameter(FDRStandardParameters::AUTOPILOT_ENGAGED);
    }
    
    if (config.enable_supplemental_params) {
        register_standard_parameter(FDRStandardParameters::AP_MODE);
        register_standard_parameter(FDRStandardParameters::AP_COMMAND_PITCH);
        register_standard_parameter(FDRStandardParameters::ENVELOPE_PROTECTION_ACTIVE);
    }
    
    if (config.enable_certification_data) {
        register_standard_parameter(FDRStandardParameters::TIMING_MARGIN);
    }

    if (!parameter_registration_succeeded) {
        initialized_ = false;
        if (arinc629_) {
            arinc629_->shutdown();
            arinc629_.reset();
        }
        if (arinc429_) {
            arinc429_->shutdown();
            arinc429_.reset();
        }
        return StatusCode::FAILURE;
    }
    
    // Initialize performance metrics
    metrics_ = {};
    metrics_.timing_compliant = true;
    metrics_.do178c_compliant = true;
    
    // Initialize current frame
    frame_counter_ = 0;
    current_subframe_ = 0;
    current_frame_ = FDRFrame();
    current_frame_.sync_word_valid = true;
    current_word_ = 2;
    last_frame_time_ = std::chrono::steady_clock::now();
    
    // Set sync word pattern (ARINC 767 standard)
    current_frame_.data[0] = 0x5A5A5A5A; // Sync pattern
    current_frame_.data[1] = frame_counter_;
    
    recording_ = true;
    
    Logger::info("FDR interface initialized successfully with " + config.fdr_bus_type);
    return StatusCode::SUCCESS;
}

StatusCode StandardFlightDataRecorderInterface::shutdown() {
    StatusCode status = StatusCode::OK;
    {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        if (!initialized_ || !recording_.exchange(false)) {
            return StatusCode::NOT_INITIALIZED;
        }
        if (current_word_ > 2) {
            status = transmitFrameLocked();
        }
    }

    // Generate final compliance report if required
    if (config_.enable_do178c_compliance) {
        generateComplianceReport("fdr_final_report.txt");
    }
    
    // Shutdown bus interfaces
    if (arinc629_) {
        const auto bus_status = arinc629_->shutdown();
        if (status == StatusCode::OK) status = bus_status;
        arinc629_.reset();
    }
    
    if (arinc429_) {
        const auto bus_status = arinc429_->shutdown();
        if (status == StatusCode::OK) status = bus_status;
        arinc429_.reset();
    }
    
    initialized_ = false;
    
    Logger::info("FDR interface shut down");
    return status;
}

StatusCode StandardFlightDataRecorderInterface::registerParameter(const FDRParameter& parameter) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(params_mutex_);
    
    // Validate parameter
    if (parameter.parameter_id == 0) {
        Logger::error("Invalid parameter ID: 0");
        return StatusCode::INVALID_PARAMETER;
    }
    
    if (parameter.bits > 32) {
        Logger::error("Parameter bits exceeds 32: " + parameter.name);
        return StatusCode::INVALID_PARAMETER;
    }
    
    // Check for duplicate
    if (registered_params_.find(parameter.parameter_id) != registered_params_.end()) {
        Logger::warning("Parameter already registered: " + std::to_string(parameter.parameter_id));
        return StatusCode::ALREADY_EXISTS;
    }
    
    registered_params_[parameter.parameter_id] = parameter;
    
    Logger::info("Registered FDR parameter: " + parameter.name + 
             " (ID: " + std::to_string(parameter.parameter_id) + ")");
    
    return StatusCode::SUCCESS;
}

StatusCode StandardFlightDataRecorderInterface::recordParameter(
    uint16_t parameter_id, 
    double value,
    const TimePoint& timestamp) {
    
    if (!initialized_ || !recording_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    auto record_time = (timestamp == TimePoint()) ? 
                       std::chrono::steady_clock::now() : timestamp;
    
    std::unique_lock<std::mutex> params_lock(params_mutex_);
    
    // Find parameter definition
    auto param_it = registered_params_.find(parameter_id);
    if (param_it == registered_params_.end()) {
        Logger::error("Unregistered parameter ID: " + std::to_string(parameter_id));
        return StatusCode::INVALID_PARAMETER;
    }
    
    const FDRParameter& param = param_it->second;
    
    if (!std::isfinite(value)) {
        return StatusCode::INVALID_DATA;
    }
    // Validate value range
    if (value < param.min_value || value > param.max_value) {
        Logger::warning("Parameter value out of range: " + param.name + 
                   " = " + std::to_string(value));
        // Clamp to valid range
        value = std::clamp(value, static_cast<double>(param.min_value), 
                          static_cast<double>(param.max_value));
    }
    
    // Store current value
    current_values_[parameter_id] = {value, record_time};
    
    // Frame ownership also protects the recording interval and the flush decision.
    std::unique_lock<std::mutex> frame_lock(frame_mutex_);
    if (!recording_) return StatusCode::NOT_INITIALIZED;
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_frame_time_);
    
    // Check if parameter should be recorded based on rate
    bool should_record = false;
    switch (param.recording_rate) {
        case FDRRecordingRate::RATE_64HZ:
            should_record = elapsed.count() >= 15; // ~64Hz
            break;
        case FDRRecordingRate::RATE_16HZ:
            should_record = elapsed.count() >= 62; // ~16Hz
            break;
        case FDRRecordingRate::RATE_4HZ:
            should_record = elapsed.count() >= 250; // 4Hz
            break;
        case FDRRecordingRate::RATE_1HZ:
            should_record = elapsed.count() >= 1000; // 1Hz
            break;
        case FDRRecordingRate::RATE_0_5HZ:
            should_record = elapsed.count() >= 2000; // 0.5Hz
            break;
    }
    
    if (should_record) {
        
        // Encode parameter
        uint32_t encoded_value;
        StatusCode status = encodeParameter(param, value, encoded_value);
        if (status != StatusCode::SUCCESS) {
            Logger::error("Failed to encode parameter: " + param.name);
            return status;
        }
        
        if (current_word_ >= FDRFrame::FRAME_SIZE - 1) {
            status = transmitFrameLocked();
            if (status != StatusCode::SUCCESS) return status;
        }
        current_frame_.data[current_word_++] = encoded_value;
    }
    frame_lock.unlock();
    params_lock.unlock();

    // Measure recording latency
    auto end_time = std::chrono::steady_clock::now();
    const double latency_us = std::chrono::duration<double, std::micro>(
        end_time - record_time).count();

    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        ++metrics_.parameters_recorded;
        metrics_.average_latency_us = (metrics_.average_latency_us * 
            (metrics_.parameters_recorded - 1) + latency_us) /
            metrics_.parameters_recorded;
        metrics_.max_latency_us = std::max(metrics_.max_latency_us, 
                                         latency_us);
        
        if (latency_us > static_cast<double>(config_.max_latency.count())) {
            metrics_.timing_compliant = false;
            Logger::warning("FDR recording latency exceeded maximum: " + 
                       std::to_string(latency_us) + "us");
        }
    }
    
    return StatusCode::SUCCESS;
}

StatusCode StandardFlightDataRecorderInterface::recordParameters(
    const std::map<uint16_t, double>& values,
    const TimePoint& timestamp) {
    
    if (!initialized_ || !recording_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    size_t recorded_parameter_count = 0;

    // Record all parameters atomically
    std::lock_guard<std::mutex> lock(params_mutex_);
    
    auto record_time = (timestamp == TimePoint()) ? 
                       std::chrono::steady_clock::now() : timestamp;
    
    auto& words = parameter_words_;
    for (const auto& [param_id, value] : values) {
        const auto param_it = registered_params_.find(param_id);
        if (param_it == registered_params_.end()) {
            Logger::warning("Skipping unregistered parameter: " + std::to_string(param_id));
            continue;
        }
        if (recorded_parameter_count == words.size()) return StatusCode::ERROR_QUEUE_FULL;
        if (!std::isfinite(value)) return StatusCode::INVALID_DATA;
        const auto& parameter = param_it->second;
        const double bounded = std::clamp(value, static_cast<double>(parameter.min_value),
                                          static_cast<double>(parameter.max_value));
        const auto status = encodeParameter(parameter, bounded, words[recorded_parameter_count]);
        if (status != StatusCode::OK) return status;
        ++recorded_parameter_count;
    }

    // Keep a single sensor snapshot together, including at the end of a frame.
    std::lock_guard<std::mutex> frame_lock(frame_mutex_);
    if (!recording_) return StatusCode::NOT_INITIALIZED;
    if (current_word_ + recorded_parameter_count > FDRFrame::FRAME_SIZE - 1) {
        const auto status = transmitFrameLocked();
        if (status != StatusCode::OK) return status;
    }
    std::copy_n(words.begin(), recorded_parameter_count, current_frame_.data.begin() + current_word_);
    current_word_ += recorded_parameter_count;
    for (const auto& [id, value] : values) {
        auto it = registered_params_.find(id);
        if (it != registered_params_.end()) {
            current_values_[id] = {std::clamp(value, static_cast<double>(it->second.min_value),
                                              static_cast<double>(it->second.max_value)), record_time};
        }
    }

    const auto end_time = std::chrono::steady_clock::now();
    if (recorded_parameter_count > 0) {
        const auto latency = std::chrono::duration<double, std::micro>(end_time - record_time).count();
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        const uint64_t previous_count = metrics_.parameters_recorded;
        metrics_.parameters_recorded += recorded_parameter_count;
        metrics_.average_latency_us =
            (metrics_.average_latency_us * static_cast<double>(previous_count) +
             latency * static_cast<double>(recorded_parameter_count)) /
            static_cast<double>(metrics_.parameters_recorded);
        metrics_.max_latency_us = std::max(metrics_.max_latency_us, latency);
        if (std::chrono::duration_cast<std::chrono::microseconds>(end_time - record_time) > config_.max_latency) {
            metrics_.timing_compliant = false;
            Logger::warning("FDR recording latency exceeded maximum: " +
                       std::to_string(static_cast<long long>(latency)) + "us");
        }
    }
    
    return StatusCode::SUCCESS;
}

StatusCode StandardFlightDataRecorderInterface::recordCertificationData(
    const FDRCertificationData& cert_data) {
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> cert_lock(cert_mutex_);
    certification_data_.push_back(cert_data);
    
    // Record certification event
    std::stringstream event_msg;
    event_msg << "CERT_TEST: " << cert_data.test_id 
              << " Phase: " << cert_data.test_phase
              << " Passed: " << (cert_data.test_passed ? "YES" : "NO");
    
    const auto status = recordEvent("CERTIFICATION", event_msg.str(),
                                    cert_data.test_passed ? 1 : 5,
                                    {{"test_id", cert_data.test_id},
                                     {"dal_level", cert_data.certification_level}});
    if (status != StatusCode::OK) {
        certification_data_.pop_back();
        return status;
    }
    Logger::info("Recorded certification data: " + cert_data.test_id);
    return StatusCode::SUCCESS;
}

StatusCode StandardFlightDataRecorderInterface::recordEvent(
    const std::string& event_type,
    const std::string& description,
    uint8_t severity,
    const std::map<std::string, std::string>& metadata) {
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Format event message
    std::stringstream event_msg;
    event_msg << "EVENT[" << static_cast<int>(severity) << "] "
              << event_type << ": " << description;
    
    if (!metadata.empty()) {
        event_msg << " {";
        bool first = true;
        for (const auto& [key, value] : metadata) {
            if (!first) event_msg << ", ";
            event_msg << key << "=" << value;
            first = false;
        }
        event_msg << "}";
    }
    
    const std::string formatted_event = event_msg.str();
    constexpr size_t maximum_event_bytes = (FDRFrame::FRAME_SIZE - 4) * sizeof(uint32_t);
    if (formatted_event.size() > maximum_event_bytes) return StatusCode::INVALID_PARAMETER;
    const size_t words = (formatted_event.size() + 3) / 4;
    {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        if (!recording_) return StatusCode::NOT_INITIALIZED;
        if (current_word_ + words + 1 > FDRFrame::FRAME_SIZE - 1) {
            const auto status = transmitFrameLocked();
            if (status != StatusCode::OK) return status;
        }
        current_frame_.data[current_word_++] = 0xEE000000U | static_cast<uint32_t>(formatted_event.size());
        for (size_t i = 0; i < formatted_event.size(); i += 4) {
            uint32_t word = 0;
            for (size_t j = 0; j < 4 && i + j < formatted_event.size(); ++j) {
                word |= static_cast<uint32_t>(static_cast<uint8_t>(formatted_event[i + j])) << (j * 8);
            }
            current_frame_.data[current_word_++] = word;
        }
        if (severity >= 4) {
            const auto status = transmitFrameLocked();
            if (status != StatusCode::OK) return status;
        }
    }
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.events_recorded++;
    }

    Logger::info("Recorded FDR event: " + formatted_event);
    return StatusCode::SUCCESS;
}

StatusCode StandardFlightDataRecorderInterface::transmitFrame() {
    std::lock_guard<std::mutex> frame_lock(frame_mutex_);
    if (!recording_) return StatusCode::NOT_INITIALIZED;
    return transmitFrameLocked();
}

StatusCode StandardFlightDataRecorderInterface::transmitFrameLocked() {
    current_frame_.frame_counter = frame_counter_;
    current_frame_.timestamp = std::chrono::steady_clock::now();
    
    // Calculate and set checksum
    current_frame_.checksum = calculateChecksum(current_frame_);
    current_frame_.data[FDRFrame::FRAME_SIZE - 1] = current_frame_.checksum;
    
    // Validate frame before transmission
    if (!validateFrame(current_frame_)) {
        Logger::error("Frame validation failed before transmission");
        {
            std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
            metrics_.transmission_errors++;
        }
        return StatusCode::VALIDATION_FAILED;
    }
    
    // Transmit frame based on bus type
    StatusCode status = StatusCode::SUCCESS;
    auto start_time = std::chrono::steady_clock::now();
    
    if (arinc629_) {
        // Transmit via ARINC 629 using message interface
        // Preserve the recorder sync, counter and final checksum across the entire transfer.
        status = arinc629_->transmitWords(avionics::ARINC629MessageID::FCC_STATUS,
                                          current_frame_.data.data(), current_frame_.data.size());
    } else if (arinc429_) {
        // Transmit via ARINC 429 (word by word)
        for (size_t i = 0; i < current_word_; ++i) {
            avionics::ARINC429Word word(current_frame_.data[i]);
            word.setLabel(static_cast<uint8_t>(250)); // FDR data label
            word.calculateParity();
            
            status = arinc429_->transmitWord(word);
            if (status != StatusCode::SUCCESS) {
                break;
            }
        }
    }
    
    auto end_time = std::chrono::steady_clock::now();
    
    if (status != StatusCode::SUCCESS) {
        Logger::error("Failed to transmit FDR frame: " + toString(status));
        {
            std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
            metrics_.transmission_errors++;
        }
        healthy_ = false;
        return status;
    }
    
    // Update metrics
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.frames_transmitted++;
        
        auto transmission_time = std::chrono::duration_cast<std::chrono::microseconds>(
            end_time - start_time);
        if (transmission_time > config_.max_latency) {
            metrics_.timing_compliant = false;
        }
    }
    
    // A failed transmission retains the original counter so the frame can be retried.
    ++frame_counter_;
    current_frame_ = FDRFrame();
    current_frame_.sync_word_valid = true;
    current_frame_.data[0] = 0x5A5A5A5A; // Sync pattern
    current_frame_.data[1] = frame_counter_;
    current_word_ = 2; // After sync words
    current_subframe_ = 0;
    
    last_frame_time_ = std::chrono::steady_clock::now();
    
    return StatusCode::SUCCESS;
}

double StandardFlightDataRecorderInterface::getFrameFillStatus() const {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    return static_cast<double>(current_word_) / static_cast<double>(FDRFrame::FRAME_SIZE);
}

StatusCode StandardFlightDataRecorderInterface::performBuiltInTest() {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    Logger::info("Starting FDR interface built-in test");
    
    // Test bus interface
    StatusCode status = StatusCode::SUCCESS;
    if (arinc629_) {
        status = arinc629_->runBuiltInTest();
    } else if (arinc429_) {
        status = arinc429_->runBuiltInTest();
    }
    
    if (status != StatusCode::SUCCESS) {
        Logger::error("Bus interface BIT failed: " + toString(status));
        return status;
    }
    
    // Test parameter recording
    status = recordParameter(FDRStandardParameters::ALTITUDE.parameter_id, 5000.0);
    if (status != StatusCode::SUCCESS) {
        Logger::error("Parameter recording test failed: " + toString(status));
        return status;
    }
    
    // Test event recording
    status = recordEvent("BIT_TEST", "Built-in test event", 1);
    if (status != StatusCode::SUCCESS) {
        Logger::error("Event recording test failed: " + toString(status));
        return status;
    }
    
    // Test frame transmission
    status = transmitFrame();
    if (status != StatusCode::SUCCESS) {
        Logger::error("Frame transmission test failed: " + toString(status));
        return status;
    }
    
    // Verify metrics
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        if (metrics_.transmission_errors > 0) {
            Logger::error("Transmission errors detected during BIT");
            return StatusCode::SELF_TEST_FAILED;
        }
    }
    
    Logger::info("FDR interface built-in test passed");
    return StatusCode::SUCCESS;
}

bool StandardFlightDataRecorderInterface::isHealthy() const {
    if (!initialized_) {
        return false;
    }
    
    // Check bus interface health
    if (arinc629_ && !arinc629_->isHealthy()) {
        return false;
    }
    if (arinc429_ && !arinc429_->isHealthy()) {
        return false;
    }
    
    // Check performance metrics
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        
        // Check data loss rate
        if (metrics_.frames_transmitted > 0) {
            double loss_rate = static_cast<double>(metrics_.transmission_errors) / 
                             static_cast<double>(metrics_.frames_transmitted);
            if (loss_rate > config_.max_data_loss_rate) {
                return false;
            }
        }
        
        // Check timing compliance
        if (!metrics_.timing_compliant) {
            return false;
        }
        
        // Check for data overruns
        if (metrics_.data_overruns > 10) { // Threshold for concern
            return false;
        }
    }
    
    return healthy_.load();
}

StandardFlightDataRecorderInterface::PerformanceMetrics
StandardFlightDataRecorderInterface::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);

    PerformanceMetrics result = metrics_;

    // Calculate data loss rate
    if (result.frames_transmitted > 0) {
        result.data_loss_rate = static_cast<double>(result.transmission_errors) /
                                static_cast<double>(result.frames_transmitted);
    }

    return result;
}

StatusCode StandardFlightDataRecorderInterface::generateComplianceReport(
    const std::string& filepath) const {
    
    std::ofstream report(filepath);
    if (!report.is_open()) {
        Logger::error("Failed to open compliance report file: " + filepath);
        return StatusCode::IO_ERROR;
    }
    
    report << "Flight Data Recorder DO-178C Compliance Report\n";
    report << "============================================\n\n";
    
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    report << "Generated: " << std::ctime(&time_t) << "\n";
    
    // System information
    report << "System Information:\n";
    report << "  Bus Type: " << config_.fdr_bus_type << "\n";
    report << "  DO-178C Compliance: " << (config_.enable_do178c_compliance ? "ENABLED" : "DISABLED") << "\n";
    report << "  Max Latency Requirement: " << config_.max_latency.count() << " us\n";
    report << "  Max Data Loss Rate: " << (config_.max_data_loss_rate * 100) << "%\n\n";
    
    // Performance metrics
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        report << "Performance Metrics:\n";
        report << "  Frames Transmitted: " << metrics_.frames_transmitted << "\n";
        report << "  Parameters Recorded: " << metrics_.parameters_recorded << "\n";
        report << "  Events Recorded: " << metrics_.events_recorded << "\n";
        report << "  Transmission Errors: " << metrics_.transmission_errors << "\n";
        report << "  Data Overruns: " << metrics_.data_overruns << "\n";
        report << "  Average Latency: " << metrics_.average_latency_us << " us\n";
        report << "  Maximum Latency: " << metrics_.max_latency_us << " us\n";
        report << "  Data Loss Rate: " << (metrics_.data_loss_rate * 100) << "%\n";
        report << "  Timing Compliant: " << (metrics_.timing_compliant ? "YES" : "NO") << "\n";
        report << "  DO-178C Compliant: " << (metrics_.do178c_compliant ? "YES" : "NO") << "\n\n";
    }
    
    // Registered parameters
    {
        std::lock_guard<std::mutex> lock(params_mutex_);
        report << "Registered Parameters (" << registered_params_.size() << "):\n";
        for (const auto& [id, param] : registered_params_) {
            report << "  " << std::setw(3) << id << ": " << param.name 
                   << " (" << param.units << ")"
                   << " - " << param.requirement_id;
            if (param.safety_critical) {
                report << " [SAFETY-CRITICAL]";
            }
            report << "\n";
        }
        report << "\n";
    }
    
    // Certification test results
    {
        std::lock_guard<std::mutex> lock(cert_mutex_);
        if (!certification_data_.empty()) {
            report << "Certification Test Results:\n";
            for (const auto& cert : certification_data_) {
                report << "  Test: " << cert.test_id << "\n";
                report << "    Phase: " << cert.test_phase << "\n";
                report << "    DAL Level: " << cert.certification_level << "\n";
                report << "    Result: " << (cert.test_passed ? "PASSED" : "FAILED") << "\n";
                report << "    Approver: " << cert.approver << "\n";
                
                if (!cert.pass_criteria.empty()) {
                    report << "    Criteria:\n";
                    for (const auto& criterion : cert.pass_criteria) {
                        report << "      - " << criterion << "\n";
                    }
                }
                report << "\n";
            }
        }
    }
    
    // Compliance summary
    report << "Compliance Summary:\n";
    bool compliant = checkDO178CCompliance();
    report << "  Overall DO-178C Compliance: " << (compliant ? "PASS" : "FAIL") << "\n";
    
    if (!compliant) {
        report << "  Non-compliance Issues:\n";
        {
            std::lock_guard<std::mutex> lock(metrics_mutex_);
            if (!metrics_.timing_compliant) {
                report << "    - Timing requirements not met\n";
            }
            if (metrics_.data_loss_rate > config_.max_data_loss_rate) {
                report << "    - Data loss rate exceeds maximum\n";
            }
        }
    }
    
    report.close();
    Logger::info("Generated FDR compliance report: " + filepath);
    return StatusCode::SUCCESS;
}

StatusCode StandardFlightDataRecorderInterface::encodeParameter(
    const FDRParameter& parameter, 
    double value, 
    uint32_t& encoded) const {
    
    if (parameter.bits == 0 || parameter.bits > 32 || !std::isfinite(value) ||
        !std::isfinite(parameter.resolution) || parameter.resolution <= 0.0 ||
        !std::isfinite(parameter.min_value) || !std::isfinite(parameter.max_value) ||
        parameter.max_value <= parameter.min_value) {
        return StatusCode::INVALID_DATA;
    }
    const double quantized = std::round(value / parameter.resolution) * parameter.resolution;
    const double range = static_cast<double>(parameter.max_value) - parameter.min_value;
    const double normalized = std::clamp((quantized - parameter.min_value) / range, 0.0, 1.0);
    const auto magnitude_bits = parameter.bits - (parameter.signed_value ? 1 : 0);
    const auto maximum = (uint64_t{1} << magnitude_bits) - 1;
    const auto identifier = static_cast<uint64_t>(parameter.parameter_id) << parameter.bits;
    encoded = static_cast<uint32_t>(identifier) | static_cast<uint32_t>(normalized * maximum);
    return StatusCode::SUCCESS;
}

uint32_t StandardFlightDataRecorderInterface::calculateChecksum(const FDRFrame& frame) const {
    uint32_t checksum = 0;
    
    // Simple XOR checksum for all words except the last (checksum itself)
    for (size_t i = 0; i < FDRFrame::FRAME_SIZE - 1; ++i) {
        checksum ^= frame.data[i];
    }
    
    // Add frame counter for additional integrity
    checksum ^= frame.frame_counter;
    
    return checksum;
}

bool StandardFlightDataRecorderInterface::validateFrame(const FDRFrame& frame) const {
    // Check sync word
    if (frame.data[0] != 0x5A5A5A5A) {
        Logger::error("Invalid sync word in FDR frame");
        return false;
    }
    
    // Verify frame counter matches
    if (frame.data[1] != frame.frame_counter) {
        Logger::error("Frame counter mismatch");
        return false;
    }
    
    // Validate checksum
    uint32_t calculated_checksum = calculateChecksum(frame);
    if (calculated_checksum != frame.checksum) {
        Logger::error("Frame checksum validation failed");
        return false;
    }
    
    return true;
}

void StandardFlightDataRecorderInterface::monitorPerformance() {
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
        now - last_performance_check_);
    
    if (elapsed.count() >= 60) { // Check every minute
        // Get bus performance metrics
        if (arinc629_) {
            const auto& bus_metrics = arinc629_->getPerformanceMetrics();
            if (bus_metrics.getErrorRate() > config_.max_data_loss_rate) {
                Logger::warning("ARINC 629 error rate exceeds threshold");
                healthy_ = false;
            }
        }

        if (arinc429_) {
            const auto& bus_metrics = arinc429_->getPerformanceMetrics();
            if (bus_metrics.getErrorRate() > config_.max_data_loss_rate) {
                Logger::warning("ARINC 429 error rate exceeds threshold");
                healthy_ = false;
            }
        }
        
        // Check frame transmission rate
        {
            std::lock_guard<std::mutex> lock(metrics_mutex_);
            auto runtime = std::chrono::duration_cast<std::chrono::seconds>(
                now - initialization_time_).count();
            
            if (runtime > 0) {
                double expected_frames = runtime / config_.frame_period.count();
                double actual_frames = static_cast<double>(metrics_.frames_transmitted);
                
                if (actual_frames < expected_frames * 0.95) { // 5% tolerance
                    Logger::warning("FDR frame rate below expected");
                    metrics_.do178c_compliant = false;
                }
            }
        }
        
        last_performance_check_ = now;
    }
}

bool StandardFlightDataRecorderInterface::checkDO178CCompliance() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    // Check all DO-178C compliance criteria
    bool compliant = true;
    
    // Timing compliance
    if (!metrics_.timing_compliant) {
        compliant = false;
    }
    
    // Data integrity
    if (metrics_.data_loss_rate > config_.max_data_loss_rate) {
        compliant = false;
    }
    
    // Maximum latency
    if (metrics_.max_latency_us > config_.max_latency.count()) {
        compliant = false;
    }
    
    // Frame transmission reliability
    if (metrics_.frames_transmitted > 0) {
        double error_rate = static_cast<double>(metrics_.transmission_errors) / 
                          static_cast<double>(metrics_.frames_transmitted);
        if (error_rate > 0.001) { // 0.1% threshold
            compliant = false;
        }
    }
    
    return compliant;
}

void StandardFlightDataRecorderInterface::recordAutopilotParameters() {
    // This would be called periodically to record standard autopilot parameters
    // Implementation would interface with actual autopilot system to get values
    
    // Example parameter recording (would get actual values from system)
    recordParameter(FDRStandardParameters::AUTOPILOT_ENGAGED.parameter_id, 1.0);
    recordParameter(FDRStandardParameters::AP_MODE.parameter_id, 3.0); // e.g., ALT HOLD
    recordParameter(FDRStandardParameters::TIMING_MARGIN.parameter_id, 75.0); // 75% margin
}

std::unique_ptr<FlightDataRecorderInterface> createFlightDataRecorderInterface() {
    return std::make_unique<StandardFlightDataRecorderInterface>();
}

} // namespace ap
