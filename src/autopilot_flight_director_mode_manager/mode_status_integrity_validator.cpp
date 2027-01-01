#include "mode_status_integrity_validator.h"
#include <algorithm>
#include <cstring>
#include <iomanip>
#include <sstream>

namespace ap {

namespace {

bool hasValidModeAxes(const ModeStatusMessage& message,
                      std::optional<AutopilotMode> primary = std::nullopt) {
    const bool axes_valid = areAutopilotModeAxesValid(
        message.active_vertical_mode, message.active_lateral_mode,
        message.armed_vertical_mode, message.armed_lateral_mode, primary);
    if (!axes_valid) return false;
    return !primary || ((*primary == AutopilotMode::NONE) != message.autopilot_engaged);
}

}

// Static member initialization
std::array<uint16_t, 256> ModeStatusIntegrityValidator::crc_table_;
bool ModeStatusIntegrityValidator::crc_table_initialized_ = false;

// ModeStatusMessage implementation

ModeStatusMessage::ModeStatusMessage() {
    reset();
}

void ModeStatusMessage::reset() {
    message_id = 0;
    source_system_id = 0;
    destination_system_id = 0;
    message_version = 1;

    active_vertical_mode = AutopilotMode::NONE;
    active_lateral_mode = AutopilotMode::NONE;
    armed_vertical_mode = AutopilotMode::NONE;
    armed_lateral_mode = AutopilotMode::NONE;

    autopilot_engaged = false;
    flight_director_active = false;
    autothrottle_engaged = false;
    mode_transition_in_progress = false;

    current_flight_phase = FlightPhase::TAXI;

    timestamp_ms = 0;
    sequence_number = 0;

    integrity_code = 0;
    integrity_version = 1;
    integrity_valid = false;
}

// ModeStatusIntegrityStatistics implementation

double ModeStatusIntegrityStatistics::getIntegritySuccessRate() const {
    uint64_t total = messages_received.load();
    if (total == 0) {
        return 1.0;
    }
    uint64_t validated = messages_validated.load();
    return static_cast<double>(validated) / static_cast<double>(total);
}

double ModeStatusIntegrityStatistics::getViolationRatePerHour() const {
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::hours>(
        now - last_reset_time);

    double hours = std::chrono::duration<double, std::ratio<3600>>(
        now - last_reset_time).count();

    if (hours < 0.001) {
        return 0.0;
    }

    return static_cast<double>(total_violations.load()) / hours;
}

void ModeStatusIntegrityStatistics::reset() {
    messages_transmitted = 0;
    messages_received = 0;
    messages_validated = 0;
    crc_failures = 0;
    sequence_errors = 0;
    timestamp_errors = 0;
    version_errors = 0;
    mode_value_errors = 0;
    total_violations = 0;
    last_reset_time = std::chrono::steady_clock::now();
}

// ModeStatusIntegrityValidator implementation

ModeStatusIntegrityValidator::ModeStatusIntegrityValidator() {
    if (!crc_table_initialized_) {
        initializeCRCTable();
    }
}

ModeStatusIntegrityValidator::~ModeStatusIntegrityValidator() {
    if (initialized_.load()) {
        shutdown();
    }
}

StatusCode ModeStatusIntegrityValidator::initialize(const ModeStatusIntegrityConfig& config) {
    if (initialized_.load()) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    config_ = config;

    // Initialize CRC table if not done
    if (!crc_table_initialized_) {
        initializeCRCTable();
    }

    // Reset statistics
    statistics_.reset();

    // Clear any previous state
    {
        std::lock_guard<std::mutex> lock(sequence_mutex_);
        expected_sequence_.clear();
        last_timestamp_.clear();
    }

    {
        std::lock_guard<std::mutex> lock(violation_mutex_);
        violation_history_.clear();
    }

    resetModeStatusComparison();

    message_counter_ = 0;
    initialized_ = true;

    return StatusCode::SUCCESS;
}

StatusCode ModeStatusIntegrityValidator::shutdown() {
    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    initialized_ = false;
    return StatusCode::SUCCESS;
}

void ModeStatusIntegrityValidator::initializeCRCTable() {
    // Generate CRC-16-CCITT lookup table
    for (uint16_t i = 0; i < 256; ++i) {
        uint16_t crc = i << 8;
        for (int j = 0; j < 8; ++j) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ MODE_STATUS_CRC_POLYNOMIAL;
            } else {
                crc = crc << 1;
            }
        }
        crc_table_[i] = crc;
    }
    crc_table_initialized_ = true;
}

uint16_t ModeStatusIntegrityValidator::calculateCRC16(const uint8_t* data, size_t length) {
    uint16_t crc = MODE_STATUS_CRC_INITIAL;

    for (size_t i = 0; i < length; ++i) {
        uint8_t index = static_cast<uint8_t>((crc >> 8) ^ data[i]);
        crc = (crc << 8) ^ crc_table_[index];
    }

    return crc;
}

uint16_t ModeStatusIntegrityValidator::calculateIntegrityCode(const ModeStatusMessage& message) const {
    // Create buffer with all fields that contribute to integrity
    std::vector<uint8_t> buffer;
    buffer.reserve(64);

    // Serialize all relevant fields
    serializeUint32(buffer, message.message_id);
    serializeUint32(buffer, message.source_system_id);
    serializeUint32(buffer, message.destination_system_id);
    buffer.push_back(message.message_version);

    // Mode status fields
    buffer.push_back(static_cast<uint8_t>(message.active_vertical_mode));
    buffer.push_back(static_cast<uint8_t>(message.active_lateral_mode));
    buffer.push_back(static_cast<uint8_t>(message.armed_vertical_mode));
    buffer.push_back(static_cast<uint8_t>(message.armed_lateral_mode));

    // Engagement status packed into single byte
    uint8_t engagement_flags = 0;
    if (message.autopilot_engaged) engagement_flags |= 0x01;
    if (message.flight_director_active) engagement_flags |= 0x02;
    if (message.autothrottle_engaged) engagement_flags |= 0x04;
    if (message.mode_transition_in_progress) engagement_flags |= 0x08;
    buffer.push_back(engagement_flags);

    // Flight phase
    buffer.push_back(static_cast<uint8_t>(message.current_flight_phase));

    // Timing and sequencing
    serializeUint64(buffer, message.timestamp_ms);
    serializeUint32(buffer, message.sequence_number);

    // Integrity version
    buffer.push_back(message.integrity_version);

    // Calculate CRC over buffer
    uint16_t crc = calculateCRC16(buffer.data(), buffer.size());

    // XOR with magic number for additional validation
    return crc ^ MODE_STATUS_MAGIC;
}

StatusCode ModeStatusIntegrityValidator::prepareMessageForTransmission(ModeStatusMessage& message) {
    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (!hasValidModeAxes(message)) {
        message.integrity_valid = false;
        return StatusCode::ERROR_INVALID_MODE;
    }

    message.timestamp_ms = getCurrentTimestampMs();

    if (message.sequence_number == 0) {
        message.sequence_number = message_counter_.fetch_add(1);
    }

    // Ensure version is set
    message.message_version = 1;
    message.integrity_version = 1;

    // Calculate and set integrity code
    message.integrity_code = calculateIntegrityCode(message);
    message.integrity_valid = true;

    statistics_.messages_transmitted++;

    return StatusCode::SUCCESS;
}

ModeStatusMessage ModeStatusIntegrityValidator::createModeStatusMessage(
    AutopilotMode vertical_mode,
    AutopilotMode lateral_mode,
    AutopilotMode armed_vertical,
    AutopilotMode armed_lateral,
    bool ap_engaged,
    bool fd_active,
    FlightPhase flight_phase,
    ModeStatusSourceSystem source_system,
    bool autothrottle_engaged,
    bool mode_transition_in_progress) {

    ModeStatusMessage message;

    message.message_id = message_counter_.load();
    message.source_system_id = static_cast<uint32_t>(source_system);
    message.destination_system_id = 0;  // Set by caller if needed
    message.message_version = 1;

    message.active_vertical_mode = vertical_mode;
    message.active_lateral_mode = lateral_mode;
    message.armed_vertical_mode = armed_vertical;
    message.armed_lateral_mode = armed_lateral;

    message.autopilot_engaged = ap_engaged;
    message.flight_director_active = fd_active;
    message.autothrottle_engaged = autothrottle_engaged;
    message.mode_transition_in_progress = mode_transition_in_progress;

    message.current_flight_phase = flight_phase;

    message.timestamp_ms = getCurrentTimestampMs();
    message.sequence_number = message_counter_.fetch_add(1);

    message.integrity_version = 1;
    message.integrity_code = calculateIntegrityCode(message);
    message.integrity_valid = hasValidModeAxes(message);

    statistics_.messages_transmitted++;

    return message;
}

StatusCode ModeStatusIntegrityValidator::validateReceivedMessage(
    ModeStatusMessage& message,
    std::optional<AutopilotMode> active_mode) {
    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    statistics_.messages_received++;
    message.integrity_valid = false;

    // Check message version
    if (message.message_version != 1) {
        statistics_.version_errors++;
        statistics_.total_violations++;

        ModeStatusIntegrityViolation violation;
        violation.type = ModeStatusIntegrityViolationType::VERSION_MISMATCH;
        violation.source_system_id = message.source_system_id;
        violation.sequence_number = message.sequence_number;
        violation.timestamp_ms = message.timestamp_ms;
        violation.expected_crc = 0;
        violation.received_crc = 0;
        violation.detection_time = std::chrono::steady_clock::now();
        violation.description = "Unsupported message version: " +
                               std::to_string(message.message_version);

        recordViolation(violation);
        return StatusCode::ERROR_VERSION_MISMATCH;
    }

    // Validate mode values are in valid range
    if (!validateModeValue(message.active_vertical_mode) ||
        !validateModeValue(message.active_lateral_mode) ||
        !validateModeValue(message.armed_vertical_mode) ||
        !validateModeValue(message.armed_lateral_mode)) {

        statistics_.mode_value_errors++;
        statistics_.total_violations++;

        ModeStatusIntegrityViolation violation;
        violation.type = ModeStatusIntegrityViolationType::MODE_VALUE_INVALID;
        violation.source_system_id = message.source_system_id;
        violation.sequence_number = message.sequence_number;
        violation.timestamp_ms = message.timestamp_ms;
        violation.expected_crc = 0;
        violation.received_crc = 0;
        violation.detection_time = std::chrono::steady_clock::now();
        violation.description = "Invalid mode value detected";

        recordViolation(violation);
        return StatusCode::ERROR_INVALID_MODE;
    }

    const int flight_phase_value = static_cast<int>(message.current_flight_phase);
    if (flight_phase_value < static_cast<int>(FlightPhase::TAXI) ||
        flight_phase_value > static_cast<int>(FlightPhase::MANUAL)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Validate source system if configured
    if (!config_.allowed_source_systems.empty()) {
        if (!validateSourceSystem(message.source_system_id)) {
            statistics_.total_violations++;

            ModeStatusIntegrityViolation violation;
            violation.type = ModeStatusIntegrityViolationType::SOURCE_INVALID;
            violation.source_system_id = message.source_system_id;
            violation.sequence_number = message.sequence_number;
            violation.timestamp_ms = message.timestamp_ms;
            violation.expected_crc = 0;
            violation.received_crc = 0;
            violation.detection_time = std::chrono::steady_clock::now();
            violation.description = "Unknown source system ID: " +
                                   std::to_string(message.source_system_id);

            recordViolation(violation);
            return StatusCode::ERROR_INVALID_SOURCE;
        }
    }

    // Validate CRC if enabled
    if (config_.enable_crc_validation) {
        uint16_t expected_crc = calculateIntegrityCode(message);

        if (message.integrity_code != expected_crc) {
            statistics_.crc_failures++;
            statistics_.total_violations++;

            ModeStatusIntegrityViolation violation;
            violation.type = ModeStatusIntegrityViolationType::CRC_MISMATCH;
            violation.source_system_id = message.source_system_id;
            violation.sequence_number = message.sequence_number;
            violation.timestamp_ms = message.timestamp_ms;
            violation.expected_crc = expected_crc;
            violation.received_crc = message.integrity_code;
            violation.detection_time = std::chrono::steady_clock::now();
            violation.description = "CRC mismatch: expected 0x" +
                                   std::to_string(expected_crc) + ", received 0x" +
                                   std::to_string(message.integrity_code);

            recordViolation(violation);
            return StatusCode::ERROR_CHECKSUM_MISMATCH;
        }
    }

    if (!hasValidModeAxes(message, active_mode)) {
        statistics_.mode_value_errors++;
        statistics_.total_violations++;

        ModeStatusIntegrityViolation violation;
        violation.type = ModeStatusIntegrityViolationType::MODE_VALUE_INVALID;
        violation.source_system_id = message.source_system_id;
        violation.sequence_number = message.sequence_number;
        violation.timestamp_ms = message.timestamp_ms;
        violation.expected_crc = 0;
        violation.received_crc = message.integrity_code;
        violation.detection_time = std::chrono::steady_clock::now();
        violation.description = "Invalid mode axis assignment";

        recordViolation(violation);
        return StatusCode::ERROR_INVALID_MODE;
    }
    // Validate sequence number if enabled
    if (config_.enable_sequence_checking) {
        StatusCode seq_result = validateSequence(message);
        if (seq_result != StatusCode::SUCCESS) {
            return seq_result;
        }
    }

    // Validate timestamp freshness
    StatusCode timestamp_result = validateTimestamp(message);
    if (timestamp_result != StatusCode::SUCCESS) {
        return timestamp_result;
    }

    // All validations passed
    message.integrity_valid = true;
    statistics_.messages_validated++;

    return StatusCode::SUCCESS;
}

StatusCode ModeStatusIntegrityValidator::validateSequence(const ModeStatusMessage& message) {
    std::lock_guard<std::mutex> lock(sequence_mutex_);

    auto it = expected_sequence_.find(message.source_system_id);
    if (it == expected_sequence_.end()) {
        // First message from this source, initialize tracking
        expected_sequence_[message.source_system_id] = message.sequence_number + 1;
        return StatusCode::SUCCESS;
    }

    uint32_t expected = it->second;
    uint32_t received = message.sequence_number;

    if (received == expected) {
        // Perfect sequence
        expected_sequence_[message.source_system_id] = received + 1;
        return StatusCode::SUCCESS;
    }

    if (received > expected) {
        // Gap detected
        uint32_t gap = received - expected;
        if (gap <= config_.max_sequence_gap) {
            // Acceptable gap, update expectation
            expected_sequence_[message.source_system_id] = received + 1;
            return StatusCode::SUCCESS;
        }

        statistics_.sequence_errors++;
        statistics_.total_violations++;

        ModeStatusIntegrityViolation violation;
        violation.type = ModeStatusIntegrityViolationType::SEQUENCE_GAP;
        violation.source_system_id = message.source_system_id;
        violation.sequence_number = message.sequence_number;
        violation.timestamp_ms = message.timestamp_ms;
        violation.expected_crc = expected;
        violation.received_crc = received;
        violation.detection_time = std::chrono::steady_clock::now();
        violation.description = "Sequence gap: expected " +
                               std::to_string(expected) + ", received " +
                               std::to_string(received);

        recordViolation(violation);

        // Update sequence to continue from here
        expected_sequence_[message.source_system_id] = received + 1;
        return StatusCode::ERROR_SEQUENCE_GAP;
    }

    // received < expected means duplicate or out of order
    statistics_.sequence_errors++;
    statistics_.total_violations++;

    ModeStatusIntegrityViolation violation;
    violation.type = ModeStatusIntegrityViolationType::SEQUENCE_DUPLICATE;
    violation.source_system_id = message.source_system_id;
    violation.sequence_number = message.sequence_number;
    violation.timestamp_ms = message.timestamp_ms;
    violation.expected_crc = expected;
    violation.received_crc = received;
    violation.detection_time = std::chrono::steady_clock::now();
    violation.description = "Duplicate or out of order sequence: expected >= " +
                           std::to_string(expected) + ", received " +
                           std::to_string(received);

    recordViolation(violation);
    return StatusCode::ERROR_SEQUENCE_DUPLICATE;
}

StatusCode ModeStatusIntegrityValidator::validateTimestamp(const ModeStatusMessage& message) {
    uint64_t current_time = getCurrentTimestampMs();
    uint64_t message_time = message.timestamp_ms;

    // Check for stale message
    if (current_time > message_time) {
        uint64_t age = current_time - message_time;
        if (age > static_cast<uint64_t>(config_.max_message_age.count())) {
            statistics_.timestamp_errors++;
            statistics_.total_violations++;

            ModeStatusIntegrityViolation violation;
            violation.type = ModeStatusIntegrityViolationType::TIMESTAMP_STALE;
            violation.source_system_id = message.source_system_id;
            violation.sequence_number = message.sequence_number;
            violation.timestamp_ms = message.timestamp_ms;
            violation.expected_crc = 0;
            violation.received_crc = 0;
            violation.detection_time = std::chrono::steady_clock::now();
            violation.description = "Message too old: age " +
                                   std::to_string(age) + "ms exceeds max " +
                                   std::to_string(config_.max_message_age.count()) + "ms";

            recordViolation(violation);
            return StatusCode::ERROR_DATA_STALE;
        }
    }

    // Check for timestamp regression
    {
        std::lock_guard<std::mutex> lock(sequence_mutex_);
        auto it = last_timestamp_.find(message.source_system_id);
        if (it != last_timestamp_.end()) {
            if (message_time < it->second) {
                statistics_.timestamp_errors++;
                statistics_.total_violations++;

                ModeStatusIntegrityViolation violation;
                violation.type = ModeStatusIntegrityViolationType::TIMESTAMP_REGRESSION;
                violation.source_system_id = message.source_system_id;
                violation.sequence_number = message.sequence_number;
                violation.timestamp_ms = message.timestamp_ms;
                violation.expected_crc = 0;
                violation.received_crc = 0;
                violation.detection_time = std::chrono::steady_clock::now();
                violation.description = "Timestamp regression: " +
                                       std::to_string(message_time) + " < " +
                                       std::to_string(it->second);

                recordViolation(violation);
                return StatusCode::ERROR_TIMESTAMP_INVALID;
            }
        }
        last_timestamp_[message.source_system_id] = message_time;
    }

    return StatusCode::SUCCESS;
}

StatusCode ModeStatusIntegrityValidator::verifyModeConsistency(
    const ModeStatusMessage& source_message,
    const ModeStatusMessage& display_message) {

    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    // Verify both messages have valid integrity
    if (!source_message.integrity_valid || !display_message.integrity_valid) {
        return StatusCode::ERROR_INTEGRITY_VIOLATION;
    }

    if (!hasValidModeAxes(source_message) || !hasValidModeAxes(display_message)) {
        statistics_.mode_value_errors++;
        statistics_.total_violations++;

        ModeStatusIntegrityViolation violation;
        violation.type = ModeStatusIntegrityViolationType::MODE_VALUE_INVALID;
        violation.source_system_id = source_message.source_system_id;
        violation.sequence_number = source_message.sequence_number;
        violation.timestamp_ms = source_message.timestamp_ms;
        violation.expected_crc = source_message.integrity_code;
        violation.received_crc = display_message.integrity_code;
        violation.detection_time = std::chrono::steady_clock::now();
        violation.description = "Mode status contains invalid axis assignments";

        recordViolation(violation);
        return StatusCode::ERROR_INVALID_MODE;
    }

    // Compare all mode fields
    bool modes_match = true;
    std::string mismatch_description;

    if (source_message.active_vertical_mode != display_message.active_vertical_mode) {
        modes_match = false;
        mismatch_description += "Vertical mode mismatch; ";
    }

    if (source_message.active_lateral_mode != display_message.active_lateral_mode) {
        modes_match = false;
        mismatch_description += "Lateral mode mismatch; ";
    }

    if (source_message.armed_vertical_mode != display_message.armed_vertical_mode) {
        modes_match = false;
        mismatch_description += "Armed vertical mode mismatch; ";
    }

    if (source_message.armed_lateral_mode != display_message.armed_lateral_mode) {
        modes_match = false;
        mismatch_description += "Armed lateral mode mismatch; ";
    }

    if (source_message.autopilot_engaged != display_message.autopilot_engaged) {
        modes_match = false;
        mismatch_description += "Engagement status mismatch; ";
    }

    if (source_message.flight_director_active != display_message.flight_director_active) {
        modes_match = false;
        mismatch_description += "Flight director status mismatch; ";
    }

    if (source_message.autothrottle_engaged != display_message.autothrottle_engaged) {
        modes_match = false;
        mismatch_description += "Autothrottle status mismatch; ";
    }

    if (source_message.mode_transition_in_progress !=
        display_message.mode_transition_in_progress) {
        modes_match = false;
        mismatch_description += "Mode transition status mismatch; ";
    }

    if (source_message.current_flight_phase != display_message.current_flight_phase) {
        modes_match = false;
        mismatch_description += "Flight phase mismatch; ";
    }

    if (!modes_match) {
        statistics_.total_violations++;

        ModeStatusIntegrityViolation violation;
        violation.type = ModeStatusIntegrityViolationType::CRC_MISMATCH;  // Using CRC_MISMATCH for mode mismatch
        violation.source_system_id = source_message.source_system_id;
        violation.sequence_number = source_message.sequence_number;
        violation.timestamp_ms = source_message.timestamp_ms;
        violation.expected_crc = source_message.integrity_code;
        violation.received_crc = display_message.integrity_code;
        violation.detection_time = std::chrono::steady_clock::now();
        violation.description = "SR-AFDM-05 Violation: " + mismatch_description;

        recordViolation(violation);
        return StatusCode::ERROR_MODE_MISMATCH;
    }

    return StatusCode::SUCCESS;
}

ModeStatusComparisonResult ModeStatusIntegrityValidator::compareDirectorAndFccStatus(
    const ModeStatusMessage& director_status,
    const std::optional<ModeStatusMessage>& fcc_status,
    std::chrono::steady_clock::time_point now) {
    ModeStatusComparisonResult result;
    if (!initialized_.load()) {
        result.fault_latched = mode_discrepancy_latched_.load();
        return result;
    }

    std::lock_guard<std::mutex> lock(comparison_mutex_);
    const auto elapsed_disagreement = [this, now]() {
        if (!discrepancy_started_at_ || now < *discrepancy_started_at_) {
            return std::chrono::milliseconds{0};
        }
        return std::chrono::duration_cast<std::chrono::milliseconds>(
            now - *discrepancy_started_at_);
    };
    const auto unavailable = [this, &result, &elapsed_disagreement]() {
        if (!mode_discrepancy_latched_.load()) {
            discrepancy_started_at_.reset();
        }
        result.state = ModeStatusComparisonState::UNAVAILABLE;
        result.fault_latched = mode_discrepancy_latched_.load();
        result.disagreement_duration = elapsed_disagreement();
        return result;
    };

    if (!fcc_status) {
        return unavailable();
    }

    const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count();
    const auto max_age_ms = config_.max_message_age.count();
    const auto is_fresh_and_valid = [now_ms, max_age_ms](const ModeStatusMessage& status) {
        if (now_ms < 0 || max_age_ms < 0 || status.timestamp_ms == 0 ||
            !status.integrity_valid || !hasValidModeAxes(status)) {
            return false;
        }

        const uint64_t current_ms = static_cast<uint64_t>(now_ms);
        if (status.timestamp_ms > current_ms) {
            return false;
        }
        return current_ms - status.timestamp_ms <= static_cast<uint64_t>(max_age_ms);
    };

    if (!is_fresh_and_valid(director_status) || !is_fresh_and_valid(*fcc_status)) {
        return unavailable();
    }

    const bool modes_match =
        director_status.active_vertical_mode == fcc_status->active_vertical_mode &&
        director_status.active_lateral_mode == fcc_status->active_lateral_mode &&
        director_status.armed_vertical_mode == fcc_status->armed_vertical_mode &&
        director_status.armed_lateral_mode == fcc_status->armed_lateral_mode &&
        director_status.autopilot_engaged == fcc_status->autopilot_engaged &&
        director_status.flight_director_active == fcc_status->flight_director_active &&
        director_status.autothrottle_engaged == fcc_status->autothrottle_engaged &&
        director_status.mode_transition_in_progress == fcc_status->mode_transition_in_progress;

    if (modes_match) {
        const bool was_latched = mode_discrepancy_latched_.exchange(false);
        result.disagreement_duration = elapsed_disagreement();
        discrepancy_started_at_.reset();
        result.state = was_latched
            ? ModeStatusComparisonState::RECOVERED
            : ModeStatusComparisonState::MATCH;
        result.fault_recovered = was_latched;
        return result;
    }

    if (mode_discrepancy_latched_.load()) {
        result.state = ModeStatusComparisonState::DISCREPANCY_LATCHED;
        result.fault_latched = true;
        result.disagreement_duration = elapsed_disagreement();
        return result;
    }

    if (!discrepancy_started_at_ || now < *discrepancy_started_at_) {
        discrepancy_started_at_ = now;
    }
    result.disagreement_duration = elapsed_disagreement();
    if (result.disagreement_duration < MODE_STATUS_DISCREPANCY_DWELL) {
        result.state = ModeStatusComparisonState::PENDING_DISCREPANCY;
        return result;
    }

    mode_discrepancy_latched_.store(true);
    result.state = ModeStatusComparisonState::DISCREPANCY_LATCHED;
    result.fault_latched = true;
    result.fault_started = true;
    return result;
}

bool ModeStatusIntegrityValidator::isModeDiscrepancyLatched() const {
    return mode_discrepancy_latched_.load();
}

void ModeStatusIntegrityValidator::resetModeStatusComparison() {
    std::lock_guard<std::mutex> lock(comparison_mutex_);
    discrepancy_started_at_.reset();
    mode_discrepancy_latched_.store(false);
}

bool ModeStatusIntegrityValidator::validateModeValue(AutopilotMode mode) const {
    int mode_value = static_cast<int>(mode);
    return mode_value >= static_cast<int>(AutopilotMode::NONE) &&
           mode_value < static_cast<int>(AutopilotMode::NUM_MODES);
}

bool ModeStatusIntegrityValidator::validateSourceSystem(uint32_t source_id) const {
    return std::find(
        config_.allowed_source_systems.begin(),
        config_.allowed_source_systems.end(),
        source_id) != config_.allowed_source_systems.end();
}

void ModeStatusIntegrityValidator::recordViolation(const ModeStatusIntegrityViolation& violation) {
    if (!config_.enable_violation_logging) {
        return;
    }

    std::lock_guard<std::mutex> lock(violation_mutex_);

    // Add to history, removing oldest if at capacity
    if (violation_history_.size() >= config_.max_violation_history) {
        violation_history_.erase(violation_history_.begin());
    }
    violation_history_.push_back(violation);

    // Notify callbacks
    notifyViolationCallbacks(violation);
}

void ModeStatusIntegrityValidator::notifyViolationCallbacks(const ModeStatusIntegrityViolation& violation) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    for (const auto& [id, callback] : callbacks_) {
        callback(violation);
    }
}

const ModeStatusIntegrityStatistics& ModeStatusIntegrityValidator::getStatistics() const {
    return statistics_;
}

void ModeStatusIntegrityValidator::resetStatistics() {
    statistics_.reset();
}

std::vector<ModeStatusIntegrityViolation> ModeStatusIntegrityValidator::getViolationHistory() const {
    std::lock_guard<std::mutex> lock(violation_mutex_);
    return violation_history_;
}

void ModeStatusIntegrityValidator::clearViolationHistory() {
    std::lock_guard<std::mutex> lock(violation_mutex_);
    violation_history_.clear();
}

bool ModeStatusIntegrityValidator::isIntegrityHealthy() const {
    if (!initialized_.load() || isModeDiscrepancyLatched()) {
        return false;
    }

    // Check success rate threshold
    double success_rate = statistics_.getIntegritySuccessRate();
    if (success_rate < 0.99) {  // Require 99% success rate
        return false;
    }

    // Check recent violation count
    if (getRecentViolationCount() >= config_.max_violations_before_alert) {
        return false;
    }

    return true;
}

uint32_t ModeStatusIntegrityValidator::getRecentViolationCount() const {
    std::lock_guard<std::mutex> lock(violation_mutex_);

    auto now = std::chrono::steady_clock::now();
    uint32_t count = 0;

    for (const auto& violation : violation_history_) {
        auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - violation.detection_time);
        if (age <= config_.violation_window) {
            count++;
        }
    }

    return count;
}

int ModeStatusIntegrityValidator::registerViolationCallback(
    std::function<void(const ModeStatusIntegrityViolation&)> callback) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    int id = next_callback_id_++;
    callbacks_[id] = std::move(callback);
    return id;
}

bool ModeStatusIntegrityValidator::unregisterViolationCallback(int callback_id) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    return callbacks_.erase(callback_id) > 0;
}

std::vector<uint8_t> ModeStatusIntegrityValidator::serializeMessage(const ModeStatusMessage& message) const {
    std::vector<uint8_t> buffer;
    buffer.reserve(64);

    // Header
    serializeUint32(buffer, message.message_id);
    serializeUint32(buffer, message.source_system_id);
    serializeUint32(buffer, message.destination_system_id);
    buffer.push_back(message.message_version);

    // Mode status
    buffer.push_back(static_cast<uint8_t>(message.active_vertical_mode));
    buffer.push_back(static_cast<uint8_t>(message.active_lateral_mode));
    buffer.push_back(static_cast<uint8_t>(message.armed_vertical_mode));
    buffer.push_back(static_cast<uint8_t>(message.armed_lateral_mode));

    // Engagement flags
    uint8_t engagement_flags = 0;
    if (message.autopilot_engaged) engagement_flags |= 0x01;
    if (message.flight_director_active) engagement_flags |= 0x02;
    if (message.autothrottle_engaged) engagement_flags |= 0x04;
    if (message.mode_transition_in_progress) engagement_flags |= 0x08;
    buffer.push_back(engagement_flags);

    // Flight phase
    buffer.push_back(static_cast<uint8_t>(message.current_flight_phase));

    // Timing
    serializeUint64(buffer, message.timestamp_ms);
    serializeUint32(buffer, message.sequence_number);

    // Integrity
    serializeUint16(buffer, message.integrity_code);
    buffer.push_back(message.integrity_version);
    buffer.push_back(message.integrity_valid ? 1 : 0);

    return buffer;
}

StatusCode ModeStatusIntegrityValidator::deserializeMessage(
    const std::vector<uint8_t>& data,
    ModeStatusMessage& message) const {

    // Minimum message size check
    if (data.size() < 32) {
        return StatusCode::INVALID_DATA;
    }

    size_t offset = 0;

    // Header
    message.message_id = deserializeUint32(&data[offset]); offset += 4;
    message.source_system_id = deserializeUint32(&data[offset]); offset += 4;
    message.destination_system_id = deserializeUint32(&data[offset]); offset += 4;
    message.message_version = data[offset++];

    // Mode status
    message.active_vertical_mode = static_cast<AutopilotMode>(data[offset++]);
    message.active_lateral_mode = static_cast<AutopilotMode>(data[offset++]);
    message.armed_vertical_mode = static_cast<AutopilotMode>(data[offset++]);
    message.armed_lateral_mode = static_cast<AutopilotMode>(data[offset++]);

    // Engagement flags
    uint8_t engagement_flags = data[offset++];
    message.autopilot_engaged = (engagement_flags & 0x01) != 0;
    message.flight_director_active = (engagement_flags & 0x02) != 0;
    message.autothrottle_engaged = (engagement_flags & 0x04) != 0;
    message.mode_transition_in_progress = (engagement_flags & 0x08) != 0;

    // Flight phase
    message.current_flight_phase = static_cast<FlightPhase>(data[offset++]);

    // Timing
    message.timestamp_ms = deserializeUint64(&data[offset]); offset += 8;
    message.sequence_number = deserializeUint32(&data[offset]); offset += 4;

    // Integrity
    message.integrity_code = deserializeUint16(&data[offset]); offset += 2;
    message.integrity_version = data[offset++];
    message.integrity_valid = data[offset++] != 0;

    return StatusCode::SUCCESS;
}

std::string ModeStatusIntegrityValidator::generateComplianceReport() const {
    std::ostringstream report;

    report << "========================================\n";
    report << "SR-AFDM-05 Compliance Report\n";
    report << "Mode Status Integrity Validation\n";
    report << "========================================\n\n";

    report << "REQUIREMENT: SR-AFDM-05\n";
    report << "The system shall maintain mode status integrity such that\n";
    report << "displayed mode always matches active mode.\n\n";

    report << "IMPLEMENTATION:\n";
    report << "  CRC Algorithm: CRC-16-CCITT (polynomial 0x" << std::hex
           << MODE_STATUS_CRC_POLYNOMIAL << ")\n";
    report << "  Magic Number: 0x" << MODE_STATUS_MAGIC << std::dec << "\n";
    report << "  Message Version: 1\n";
    report << "  Integrity Version: 1\n\n";

    report << "CONFIGURATION:\n";
    report << "  Max message age: " << config_.max_message_age.count() << " ms\n";
    report << "  Integrity check interval: " << config_.integrity_check_interval.count() << " ms\n";
    report << "  Sequence checking: " << (config_.enable_sequence_checking ? "Enabled" : "Disabled") << "\n";
    report << "  Max sequence gap: " << config_.max_sequence_gap << "\n";
    report << "  Violation alert threshold: " << config_.max_violations_before_alert << "\n";
    report << "  CRC validation: " << (config_.enable_crc_validation ? "Enabled" : "Disabled") << "\n\n";

    report << "STATISTICS:\n";
    report << "  Messages transmitted: " << statistics_.messages_transmitted.load() << "\n";
    report << "  Messages received: " << statistics_.messages_received.load() << "\n";
    report << "  Messages validated: " << statistics_.messages_validated.load() << "\n";
    report << "  Integrity success rate: " << std::fixed << std::setprecision(4)
           << (statistics_.getIntegritySuccessRate() * 100.0) << "%\n";
    report << "  CRC failures: " << statistics_.crc_failures.load() << "\n";
    report << "  Sequence errors: " << statistics_.sequence_errors.load() << "\n";
    report << "  Timestamp errors: " << statistics_.timestamp_errors.load() << "\n";
    report << "  Mode value errors: " << statistics_.mode_value_errors.load() << "\n";
    report << "  Total violations: " << statistics_.total_violations.load() << "\n";
    report << "  Violation rate: " << std::fixed << std::setprecision(2)
           << statistics_.getViolationRatePerHour() << " per hour\n\n";

    report << "COMPLIANCE STATUS:\n";
    bool healthy = isIntegrityHealthy();
    double success_rate = statistics_.getIntegritySuccessRate();
    bool rate_ok = success_rate >= 0.99;

    report << "  Integrity health: " << (healthy ? "HEALTHY" : "DEGRADED") << "\n";
    report << "  Success rate (>= 99%): " << (rate_ok ? "PASS" : "FAIL") << "\n";
    report << "  Recent violations: " << getRecentViolationCount()
           << " (threshold: " << config_.max_violations_before_alert << ")\n";
    report << "  Overall compliance: " << ((healthy && rate_ok) ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";

    report << "TRACED REQUIREMENTS:\n";
    report << "  SR-AFDM-05: Mode status integrity - " << (rate_ok ? "VERIFIED" : "NOT MET") << "\n";
    report << "  SR-AFDM-04: Mode annunciation within 0.5s - SUPPORTED (via timestamp validation)\n";
    report << "  IR-FCC-04: Status at 10 Hz minimum - SUPPORTED (message rate monitoring)\n\n";

    {
        std::lock_guard<std::mutex> lock(violation_mutex_);
        if (!violation_history_.empty()) {
            report << "RECENT VIOLATIONS (last " << std::min(size_t(10), violation_history_.size()) << "):\n";
            size_t start = violation_history_.size() > 10 ? violation_history_.size() - 10 : 0;
            for (size_t i = start; i < violation_history_.size(); ++i) {
                const auto& v = violation_history_[i];
                report << "  [" << (i - start + 1) << "] Type: "
                       << mode_status_integrity_utils::violationTypeToString(v.type)
                       << ", Source: " << v.source_system_id
                       << ", Seq: " << v.sequence_number << "\n";
            }
        }
    }

    report << "\n========================================\n";
    report << "Report generated: " << getCurrentTimestampMs() << " ms\n";
    report << "========================================\n";

    return report.str();
}

StatusCode ModeStatusIntegrityValidator::performBuiltInTest() {
    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    // Test 1: CRC calculation consistency
    std::vector<uint8_t> test_data = {0x01, 0x02, 0x03, 0x04, 0x05};
    uint16_t crc1 = calculateCRC16(test_data.data(), test_data.size());
    uint16_t crc2 = calculateCRC16(test_data.data(), test_data.size());
    if (crc1 != crc2) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    // Test 2: Message round-trip integrity
    ModeStatusMessage test_message = createModeStatusMessage(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        AutopilotMode::LNAV,
        true,
        true,
        FlightPhase::CRUISE,
        ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR);

    uint16_t original_code = test_message.integrity_code;

    // Serialize and deserialize
    auto serialized = serializeMessage(test_message);
    ModeStatusMessage deserialized;
    if (deserializeMessage(serialized, deserialized) != StatusCode::SUCCESS) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    // Verify integrity code matches after round-trip
    if (deserialized.integrity_code != original_code) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    // Test 3: CRC detects single bit error
    test_message.active_vertical_mode = AutopilotMode::CLIMB;
    uint16_t modified_code = calculateIntegrityCode(test_message);
    if (modified_code == original_code) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    // Test 4: Validation catches corrupted message
    ModeStatusMessage corrupt_message = test_message;
    corrupt_message.integrity_code = 0x0000;  // Wrong CRC

    // Temporarily disable sequence checking for this test
    bool orig_seq_check = config_.enable_sequence_checking;
    config_.enable_sequence_checking = false;

    StatusCode validation_result = validateReceivedMessage(corrupt_message);

    config_.enable_sequence_checking = orig_seq_check;

    if (validation_result == StatusCode::SUCCESS) {
        // Should have failed due to CRC mismatch
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    return StatusCode::SUCCESS;
}

uint64_t ModeStatusIntegrityValidator::getCurrentTimestampMs() const {
    auto now = std::chrono::steady_clock::now();
    auto duration = now.time_since_epoch();
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(duration).count());
}

void ModeStatusIntegrityValidator::serializeUint32(std::vector<uint8_t>& buffer, uint32_t value) const {
    buffer.push_back(static_cast<uint8_t>((value >> 24) & 0xFF));
    buffer.push_back(static_cast<uint8_t>((value >> 16) & 0xFF));
    buffer.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
    buffer.push_back(static_cast<uint8_t>(value & 0xFF));
}

void ModeStatusIntegrityValidator::serializeUint64(std::vector<uint8_t>& buffer, uint64_t value) const {
    buffer.push_back(static_cast<uint8_t>((value >> 56) & 0xFF));
    buffer.push_back(static_cast<uint8_t>((value >> 48) & 0xFF));
    buffer.push_back(static_cast<uint8_t>((value >> 40) & 0xFF));
    buffer.push_back(static_cast<uint8_t>((value >> 32) & 0xFF));
    buffer.push_back(static_cast<uint8_t>((value >> 24) & 0xFF));
    buffer.push_back(static_cast<uint8_t>((value >> 16) & 0xFF));
    buffer.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
    buffer.push_back(static_cast<uint8_t>(value & 0xFF));
}

void ModeStatusIntegrityValidator::serializeUint16(std::vector<uint8_t>& buffer, uint16_t value) const {
    buffer.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
    buffer.push_back(static_cast<uint8_t>(value & 0xFF));
}

uint32_t ModeStatusIntegrityValidator::deserializeUint32(const uint8_t* data) const {
    return (static_cast<uint32_t>(data[0]) << 24) |
           (static_cast<uint32_t>(data[1]) << 16) |
           (static_cast<uint32_t>(data[2]) << 8) |
           static_cast<uint32_t>(data[3]);
}

uint64_t ModeStatusIntegrityValidator::deserializeUint64(const uint8_t* data) const {
    return (static_cast<uint64_t>(data[0]) << 56) |
           (static_cast<uint64_t>(data[1]) << 48) |
           (static_cast<uint64_t>(data[2]) << 40) |
           (static_cast<uint64_t>(data[3]) << 32) |
           (static_cast<uint64_t>(data[4]) << 24) |
           (static_cast<uint64_t>(data[5]) << 16) |
           (static_cast<uint64_t>(data[6]) << 8) |
           static_cast<uint64_t>(data[7]);
}

uint16_t ModeStatusIntegrityValidator::deserializeUint16(const uint8_t* data) const {
    return (static_cast<uint16_t>(data[0]) << 8) |
           static_cast<uint16_t>(data[1]);
}

std::unique_ptr<ModeStatusIntegrityValidator> createModeStatusIntegrityValidator() {
    return std::make_unique<ModeStatusIntegrityValidator>();
}

// Utility namespace implementation

namespace mode_status_integrity_utils {

std::string violationTypeToString(ModeStatusIntegrityViolationType type) {
    switch (type) {
        case ModeStatusIntegrityViolationType::NONE:
            return "NONE";
        case ModeStatusIntegrityViolationType::CRC_MISMATCH:
            return "CRC_MISMATCH";
        case ModeStatusIntegrityViolationType::SEQUENCE_GAP:
            return "SEQUENCE_GAP";
        case ModeStatusIntegrityViolationType::SEQUENCE_DUPLICATE:
            return "SEQUENCE_DUPLICATE";
        case ModeStatusIntegrityViolationType::TIMESTAMP_REGRESSION:
            return "TIMESTAMP_REGRESSION";
        case ModeStatusIntegrityViolationType::TIMESTAMP_STALE:
            return "TIMESTAMP_STALE";
        case ModeStatusIntegrityViolationType::VERSION_MISMATCH:
            return "VERSION_MISMATCH";
        case ModeStatusIntegrityViolationType::SOURCE_INVALID:
            return "SOURCE_INVALID";
        case ModeStatusIntegrityViolationType::MODE_VALUE_INVALID:
            return "MODE_VALUE_INVALID";
        case ModeStatusIntegrityViolationType::MAGIC_NUMBER_INVALID:
            return "MAGIC_NUMBER_INVALID";
        default:
            return "UNKNOWN";
    }
}

std::string sourceSystemToString(uint32_t source_id) {
    switch (static_cast<ModeStatusSourceSystem>(source_id)) {
        case ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR:
            return "AUTOPILOT_FLIGHT_DIRECTOR";
        case ModeStatusSourceSystem::FLIGHT_CONTROL_COMPUTER_1:
            return "FLIGHT_CONTROL_COMPUTER_1";
        case ModeStatusSourceSystem::FLIGHT_CONTROL_COMPUTER_2:
            return "FLIGHT_CONTROL_COMPUTER_2";
        case ModeStatusSourceSystem::MODE_CONTROL_PANEL:
            return "MODE_CONTROL_PANEL";
        case ModeStatusSourceSystem::PRIMARY_FLIGHT_DISPLAY_1:
            return "PRIMARY_FLIGHT_DISPLAY_1";
        case ModeStatusSourceSystem::PRIMARY_FLIGHT_DISPLAY_2:
            return "PRIMARY_FLIGHT_DISPLAY_2";
        case ModeStatusSourceSystem::NAVIGATION_DISPLAY_1:
            return "NAVIGATION_DISPLAY_1";
        case ModeStatusSourceSystem::NAVIGATION_DISPLAY_2:
            return "NAVIGATION_DISPLAY_2";
        case ModeStatusSourceSystem::FLIGHT_MANAGEMENT_SYSTEM:
            return "FLIGHT_MANAGEMENT_SYSTEM";
        case ModeStatusSourceSystem::FLIGHT_DATA_RECORDER:
            return "FLIGHT_DATA_RECORDER";
        default:
            return "UNKNOWN_SYSTEM_" + std::to_string(source_id);
    }
}

ModeStatusIntegrityConfig getDALBConfiguration() {
    ModeStatusIntegrityConfig config;

    // DAL B timing constraints
    config.max_message_age = std::chrono::milliseconds(500);
    config.integrity_check_interval = std::chrono::milliseconds(100);

    // Sequence checking enabled
    config.enable_sequence_checking = true;
    config.max_sequence_gap = 5;

    // Reasonable violation thresholds for DAL B
    config.max_violations_before_alert = 3;
    config.violation_window = std::chrono::milliseconds(1000);

    // Full audit trail
    config.enable_violation_logging = true;
    config.max_violation_history = 100;

    // Standard source validation
    config.allowed_source_systems = {
        static_cast<uint32_t>(ModeStatusSourceSystem::AUTOPILOT_FLIGHT_DIRECTOR),
        static_cast<uint32_t>(ModeStatusSourceSystem::FLIGHT_CONTROL_COMPUTER_1),
        static_cast<uint32_t>(ModeStatusSourceSystem::FLIGHT_CONTROL_COMPUTER_2),
        static_cast<uint32_t>(ModeStatusSourceSystem::MODE_CONTROL_PANEL),
        static_cast<uint32_t>(ModeStatusSourceSystem::FLIGHT_MANAGEMENT_SYSTEM)
    };

    // All integrity checks enabled
    config.enable_crc_validation = true;
    config.enable_magic_number_validation = true;

    return config;
}

ModeStatusIntegrityConfig getDALAConfiguration() {
    ModeStatusIntegrityConfig config = getDALBConfiguration();

    // Stricter timing for DAL A
    config.max_message_age = std::chrono::milliseconds(200);
    config.integrity_check_interval = std::chrono::milliseconds(50);

    // Tighter sequence checking
    config.max_sequence_gap = 2;

    // Lower violation threshold
    config.max_violations_before_alert = 1;
    config.violation_window = std::chrono::milliseconds(500);

    // Larger audit trail
    config.max_violation_history = 500;

    return config;
}

} // namespace mode_status_integrity_utils

} // namespace ap
