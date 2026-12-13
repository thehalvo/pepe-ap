#include "afdm_fcc_command_interface.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace ap {

namespace {

constexpr uint32_t CHECKSUM_OFFSET = 2166136261U;
constexpr uint32_t CHECKSUM_PRIME = 16777619U;

void mixByte(uint32_t& checksum, uint8_t value) {
    checksum ^= static_cast<uint32_t>(value);
    checksum *= CHECKSUM_PRIME;
}

void mixUint32(uint32_t& checksum, uint32_t value) {
    for (unsigned int index = 0U; index < 4U; ++index) {
        mixByte(checksum, static_cast<uint8_t>(value >> (index * 8U)));
    }
}

void mixUint64(uint32_t& checksum, uint64_t value) {
    for (unsigned int index = 0U; index < 8U; ++index) {
        mixByte(checksum, static_cast<uint8_t>(value >> (index * 8U)));
    }
}

void mixDouble(uint32_t& checksum, double value) {
    uint64_t bits = 0U;
    static_assert(sizeof(bits) == sizeof(value), "Unexpected double size");
    std::memcpy(&bits, &value, sizeof(bits));
    mixUint64(checksum, bits);
}

void mixControlCommands(uint32_t& checksum, const ControlCommands& commands) {
    mixDouble(checksum, commands.elevator);
    mixDouble(checksum, commands.aileron);
    mixDouble(checksum, commands.rudder);
    mixDouble(checksum, commands.throttle);
    mixDouble(checksum, commands.pitch);
    mixDouble(checksum, commands.roll);
    mixDouble(checksum, commands.yaw);
    mixDouble(checksum, commands.pitch_trim);
    mixDouble(checksum, commands.yaw_trim);
    mixDouble(checksum, commands.elevator_trim);
    mixDouble(checksum, commands.aileron_trim);
    mixDouble(checksum, commands.rudder_trim);
    mixDouble(checksum, commands.flaps);
    mixDouble(checksum, commands.gear);
    mixDouble(checksum, commands.speedbrake);
    mixDouble(checksum, commands.spoilers);
    mixDouble(checksum, commands.pitch_rate_command);
    mixDouble(checksum, commands.roll_rate_command);
    mixDouble(checksum, commands.yaw_rate_command);
    mixDouble(checksum, commands.speed_change_command);
    mixDouble(checksum, commands.pitch_angle_command);
    mixDouble(checksum, commands.bank_angle_command);
    mixByte(checksum, commands.valid ? 1U : 0U);
}

bool isFiniteControlCommands(const ControlCommands& commands) {
    const double values[] = {
        commands.elevator,
        commands.aileron,
        commands.rudder,
        commands.throttle,
        commands.pitch,
        commands.roll,
        commands.yaw,
        commands.pitch_trim,
        commands.yaw_trim,
        commands.elevator_trim,
        commands.aileron_trim,
        commands.rudder_trim,
        commands.flaps,
        commands.gear,
        commands.speedbrake,
        commands.spoilers,
        commands.pitch_rate_command,
        commands.roll_rate_command,
        commands.yaw_rate_command,
        commands.speed_change_command,
        commands.pitch_angle_command,
        commands.bank_angle_command
    };

    for (const double value : values) {
        if (!std::isfinite(value)) {
            return false;
        }
    }

    return true;
}

bool isInRange(double value, double minimum, double maximum) {
    return value >= minimum && value <= maximum;
}

} // namespace

AFDMFCCCommandInterface::AFDMFCCCommandInterface() = default;

AFDMFCCCommandInterface::AFDMFCCCommandInterface(const Config& config)
    : config_(config) {
}

AFDMFCCCommandInterface::~AFDMFCCCommandInterface() {
    shutdown();
}

StatusCode AFDMFCCCommandInterface::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (config_.queue_capacity == 0U || config_.queue_capacity > 64U ||
        config_.max_command_age.count() <= 0 ||
        config_.max_receive_silence.count() <= 0 ||
        config_.max_future_skew.count() < 0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (initialized_) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }

    queue_head_ = 0U;
    queue_size_ = 0U;
    next_sequence_number_ = 1U;
    last_published_sequence_ = 0U;
    last_received_sequence_ = 0U;
    last_received_at_ = TimePoint{};
    emergency_bank_ = 0.0;
    statistics_ = Statistics{};
    if (mode_authority_owner_) {
        ++authority_generation_;
    }
    initialized_ = true;
    statistics_.active = true;
    active_authority_.store(mode_authority_owner_ ? authority_generation_ : 0U,
                            std::memory_order_release);
    return StatusCode::OK;
}

StatusCode AFDMFCCCommandInterface::shutdown() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!initialized_) {
            return StatusCode::OK;
        }

        active_authority_.store(0U, std::memory_order_release);
        initialized_ = false;
        emergency_bank_ = 0.0;
        emergency_bank_selected_at_ = TimePoint{};
        first_emergency_bank_sequence_ = 0U;
        queue_head_ = 0U;
        queue_size_ = 0U;
        last_received_at_ = TimePoint{};
        statistics_.active = false;
        statistics_.queue_depth = 0U;
    }

    condition_.notify_all();
    return StatusCode::OK;
}

bool AFDMFCCCommandInterface::isActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return initialized_;
}

bool AFDMFCCCommandInterface::isModeAuthorityClaimed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return mode_authority_owner_ != nullptr;
}

StatusCode AFDMFCCCommandInterface::claimModeAuthority(
    const AutopilotFlightDirector* owner) {
    if (owner == nullptr) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_authority_owner_ != nullptr && mode_authority_owner_ != owner) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }

    if (mode_authority_owner_ == nullptr) {
        discardQueuedMessages();
        ++authority_generation_;
        last_received_at_ = TimePoint{};
        mode_authority_owner_ = owner;
        if (initialized_) active_authority_.store(authority_generation_, std::memory_order_release);
    }
    return StatusCode::OK;
}

StatusCode AFDMFCCCommandInterface::releaseModeAuthority(
    const AutopilotFlightDirector* owner) {
    if (owner == nullptr) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_authority_owner_ != owner) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }

    active_authority_.store(0U, std::memory_order_release);
    discardQueuedMessages();
    emergency_bank_ = 0.0;
    mode_authority_owner_ = nullptr;
    return StatusCode::OK;
}

StatusCode AFDMFCCCommandInterface::selectEmergencyBank(
    const AutopilotFlightDirector* owner, Degrees bank) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (!owner || mode_authority_owner_ != owner) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    const auto now = std::chrono::steady_clock::now();
    if (bank != emergency_bank_ || now - emergency_bank_selected_at_ >= config_.max_command_age) {
        first_emergency_bank_sequence_ = next_sequence_number_;
    }
    emergency_bank_ = bank;
    emergency_bank_selected_at_ = now;
    return StatusCode::OK;
}

bool AFDMFCCCommandInterface::permitsEmergencyBank(
    uint64_t authority, uint64_t sequence, Degrees bank) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return initialized_ && mode_authority_owner_ && authority_generation_ == authority &&
           sequence >= first_emergency_bank_sequence_ && emergency_bank_ == bank &&
           std::chrono::steady_clock::now() - emergency_bank_selected_at_ < config_.max_command_age;
}

StatusCode AFDMFCCCommandInterface::publish(
    const ControlCommands& commands,
    AutopilotMode active_mode,
    const AFDMFCCCommandContext& context) {
    return publishInternal(nullptr, commands, active_mode, context);
}

StatusCode AFDMFCCCommandInterface::publishFromModeAuthority(
    const AutopilotFlightDirector* owner,
    const ControlCommands& commands,
    AutopilotMode active_mode,
    const AFDMFCCCommandContext& context) {
    if (owner == nullptr) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    return publishInternal(owner, commands, active_mode, context);
}

StatusCode AFDMFCCCommandInterface::publishInternal(
    const AutopilotFlightDirector* owner,
    const ControlCommands& commands,
    AutopilotMode active_mode,
    const AFDMFCCCommandContext& context) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if ((mode_authority_owner_ == nullptr && owner != nullptr) ||
        (mode_authority_owner_ != nullptr &&
         mode_authority_owner_ != owner)) {
        ++statistics_.rejected_messages;
        return StatusCode::ERROR_ACCESS_DENIED;
    }

    if (next_sequence_number_ == std::numeric_limits<uint64_t>::max()) {
        return StatusCode::ERROR_SEQUENCE_GAP;
    }

    ControlCommands guidance = commands;
    if (owner) {
        // A scheduled publication cannot renew the emergency selection.
        if (active_mode != AutopilotMode::DESCENT ||
            context.active_lateral_mode != AutopilotMode::NONE ||
            std::chrono::steady_clock::now() - emergency_bank_selected_at_ >= config_.max_command_age) {
            emergency_bank_ = 0.0;
        }
        if (active_mode == AutopilotMode::DESCENT) {
            guidance.bank_angle_command = emergency_bank_;
            guidance.roll = emergency_bank_;
        }
    }
    const auto message = createMessage(
        guidance, active_mode, context, next_sequence_number_);
    const StatusCode validation_status = validateMessage(
        message, timePointToMicroseconds(std::chrono::steady_clock::now()), true);
    if (validation_status != StatusCode::OK) {
        ++statistics_.rejected_messages;
        recordValidationFailure(validation_status);
        return validation_status;
    }

    if (queue_size_ >= config_.queue_capacity) {
        ++statistics_.queue_full_events;
        ++statistics_.rejected_messages;
        return StatusCode::ERROR_QUEUE_FULL;
    }

    messages_[(queue_head_ + queue_size_) % messages_.size()] = message;
    ++queue_size_;
    last_published_sequence_ = message.sequence_number;
    ++next_sequence_number_;
    ++statistics_.published_messages;
    statistics_.last_published_sequence = message.sequence_number;
    statistics_.queue_depth = queue_size_;
    condition_.notify_one();
    return StatusCode::OK;
}

StatusCode AFDMFCCCommandInterface::publishFrame(
    const AFDMFCCCommandMessage& message) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (mode_authority_owner_ != nullptr) {
        ++statistics_.rejected_messages;
        return StatusCode::ERROR_ACCESS_DENIED;
    }

    const StatusCode validation_status = validateMessage(
        message, timePointToMicroseconds(std::chrono::steady_clock::now()), true);
    if (validation_status != StatusCode::OK) {
        ++statistics_.rejected_messages;
        recordValidationFailure(validation_status);
        return validation_status;
    }

    if (message.sequence_number == 0U ||
        (last_published_sequence_ != 0U &&
         message.sequence_number <= last_published_sequence_)) {
        ++statistics_.rejected_messages;
        ++statistics_.sequence_duplicate_events;
        return StatusCode::ERROR_SEQUENCE_DUPLICATE;
    }

    if (queue_size_ >= config_.queue_capacity) {
        ++statistics_.queue_full_events;
        ++statistics_.rejected_messages;
        return StatusCode::ERROR_QUEUE_FULL;
    }

    messages_[(queue_head_ + queue_size_) % messages_.size()] = message;
    ++queue_size_;
    last_published_sequence_ = message.sequence_number;
    if (message.sequence_number == std::numeric_limits<uint64_t>::max()) {
        next_sequence_number_ = message.sequence_number;
    } else {
        next_sequence_number_ = message.sequence_number + 1U;
    }
    ++statistics_.published_messages;
    statistics_.last_published_sequence = message.sequence_number;
    statistics_.queue_depth = queue_size_;
    condition_.notify_one();
    return StatusCode::OK;
}

StatusCode AFDMFCCCommandInterface::receive(
    AFDMFCCCommandMessage& message,
    std::chrono::milliseconds timeout) {
    return receiveOne(message, timeout, false);
}

StatusCode AFDMFCCCommandInterface::receiveLatest(
    AFDMFCCCommandMessage& message,
    std::chrono::milliseconds timeout) {
    return receiveOne(message, timeout, true);
}

StatusCode AFDMFCCCommandInterface::receiveLatestForFCC(
    AFDMFCCCommandMessage& message,
    uint64_t& authority) {
    return receiveOne(message, std::chrono::milliseconds(0), true, &authority);
}

uint64_t AFDMFCCCommandInterface::currentAuthority() const {
    return active_authority_.load(std::memory_order_acquire);
}

StatusCode AFDMFCCCommandInterface::peek(AFDMFCCCommandMessage& message) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (queue_size_ == 0U) {
        return StatusCode::ERROR_TIMEOUT;
    }

    const AFDMFCCCommandMessage& candidate =
        messages_[(queue_head_ + queue_size_ - 1U) % messages_.size()];
    const StatusCode validation_status = validateMessage(
        candidate, timePointToMicroseconds(std::chrono::steady_clock::now()), true);
    if (validation_status != StatusCode::OK) {
        return validation_status;
    }

    message = candidate;
    return StatusCode::OK;
}

AFDMFCCCommandInterface::Statistics AFDMFCCCommandInterface::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    Statistics result = statistics_;
    result.active = initialized_;
    result.queue_depth = queue_size_;
    result.last_published_sequence = last_published_sequence_;
    result.last_received_sequence = last_received_sequence_;
    result.has_received_message = statistics_.received_messages != 0U;
    result.max_receive_silence_ms = static_cast<uint64_t>(
        config_.max_receive_silence.count());
    if (initialized_ && result.has_received_message &&
        last_received_at_ != TimePoint{}) {
        const auto silence_duration = std::chrono::duration_cast<
            std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - last_received_at_);
        result.receive_silence_duration_ms = static_cast<uint64_t>(
            std::max<int64_t>(0, silence_duration.count()));
        result.receive_stream_silent = silence_duration >=
            config_.max_receive_silence;
    }
    return result;
}

AFDMFCCCommandMessage AFDMFCCCommandInterface::createMessage(
    const ControlCommands& commands,
    AutopilotMode active_mode,
    const AFDMFCCCommandContext& context,
    uint64_t sequence_number) {
    AFDMFCCCommandMessage message;
    message.protocol_version = PROTOCOL_VERSION;
    message.message_type = MESSAGE_TYPE_CONTROL;
    message.source_id = SOURCE_AFDM;
    message.destination_id = DESTINATION_FCC;
    message.sequence_number = sequence_number;
    message.timestamp_us = timePointToMicroseconds(
        context.timestamp == TimePoint{}
            ? std::chrono::steady_clock::now()
            : context.timestamp);
    message.active_mode = static_cast<uint32_t>(active_mode);
    message.active_vertical_mode = static_cast<uint32_t>(
        context.active_vertical_mode);
    message.active_lateral_mode = static_cast<uint32_t>(
        context.active_lateral_mode);
    message.armed_vertical_mode = static_cast<uint32_t>(
        context.armed_vertical_mode);
    message.armed_lateral_mode = static_cast<uint32_t>(
        context.armed_lateral_mode);
    message.current_flight_phase = static_cast<uint32_t>(
        context.current_flight_phase);
    message.autothrottle_engaged = context.autothrottle_engaged;
    message.mode_transition_in_progress = context.mode_transition_in_progress;
    message.flags = context.flags;
    if (context.autopilot_engaged) {
        message.flags |= FLAG_AUTOPILOT_ENGAGED;
    }
    if (context.flight_director_active) {
        message.flags |= FLAG_FLIGHT_DIRECTOR_ACTIVE;
    }
    if (context.mode_status_valid) {
        message.flags |= FLAG_MODE_STATUS_VALID;
    }
    if (std::isfinite(context.target_altitude_ft) &&
        context.target_altitude_ft != 0.0) {
        message.flags |= FLAG_TARGET_ALTITUDE_VALID;
    }
    if (std::isfinite(context.target_heading_deg) &&
        context.target_heading_deg != 0.0) {
        message.flags |= FLAG_TARGET_HEADING_VALID;
    }
    if (std::isfinite(context.target_vertical_speed_fpm) &&
        context.target_vertical_speed_fpm != 0.0) {
        message.flags |= FLAG_TARGET_VERTICAL_SPEED_VALID;
    }
    if (std::isfinite(context.target_airspeed_kts) &&
        context.target_airspeed_kts != 0.0) {
        message.flags |= FLAG_TARGET_AIRSPEED_VALID;
    }
    message.target_altitude_ft = context.target_altitude_ft;
    message.target_heading_deg = context.target_heading_deg;
    message.target_vertical_speed_fpm = context.target_vertical_speed_fpm;
    message.target_airspeed_kts = context.target_airspeed_kts;
    message.control_commands = commands;
    message.checksum = calculateChecksum(message);
    return message;
}

uint64_t AFDMFCCCommandInterface::timePointToMicroseconds(
    const TimePoint& timestamp) {
    const auto count = std::chrono::duration_cast<std::chrono::microseconds>(
        timestamp.time_since_epoch()).count();
    if (count <= 0) {
        return 0U;
    }
    return static_cast<uint64_t>(count);
}

uint32_t AFDMFCCCommandInterface::calculateChecksum(
    const AFDMFCCCommandMessage& message) {
    uint32_t checksum = CHECKSUM_OFFSET;
    mixUint32(checksum, message.protocol_version);
    mixUint32(checksum, message.message_type);
    mixUint32(checksum, message.source_id);
    mixUint32(checksum, message.destination_id);
    mixUint64(checksum, message.sequence_number);
    mixUint64(checksum, message.timestamp_us);
    mixUint32(checksum, message.active_mode);
    mixUint32(checksum, message.active_vertical_mode);
    mixUint32(checksum, message.active_lateral_mode);
    mixUint32(checksum, message.armed_vertical_mode);
    mixUint32(checksum, message.armed_lateral_mode);
    mixUint32(checksum, message.current_flight_phase);
    mixByte(checksum, message.autothrottle_engaged ? 1U : 0U);
    mixByte(checksum, message.mode_transition_in_progress ? 1U : 0U);
    mixUint32(checksum, message.flags);
    mixDouble(checksum, message.target_altitude_ft);
    mixDouble(checksum, message.target_heading_deg);
    mixDouble(checksum, message.target_vertical_speed_fpm);
    mixDouble(checksum, message.target_airspeed_kts);
    mixControlCommands(checksum, message.control_commands);
    return checksum;
}

bool AFDMFCCCommandInterface::isModeValid(uint32_t mode) {
    return mode < static_cast<uint32_t>(AutopilotMode::NUM_MODES);
}

StatusCode AFDMFCCCommandInterface::validateMessage(
    const AFDMFCCCommandMessage& message,
    uint64_t now_us,
    bool enforce_age) const {
    if (message.protocol_version != PROTOCOL_VERSION) {
        return StatusCode::ERROR_VERSION_MISMATCH;
    }
    if (message.message_type != MESSAGE_TYPE_CONTROL) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (message.source_id != SOURCE_AFDM) {
        return StatusCode::ERROR_INVALID_SOURCE;
    }
    if (message.destination_id != DESTINATION_FCC) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (message.sequence_number == 0U) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (!isModeValid(message.active_mode)) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    if (!isModeValid(message.active_vertical_mode) ||
        !isModeValid(message.active_lateral_mode) ||
        !isModeValid(message.armed_vertical_mode) ||
        !isModeValid(message.armed_lateral_mode)) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    if (message.current_flight_phase >=
        static_cast<uint32_t>(FlightPhase::MANUAL) + 1U) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (message.timestamp_us == 0U) {
        return StatusCode::ERROR_TIMESTAMP_INVALID;
    }
    if (!std::isfinite(message.target_altitude_ft) ||
        !std::isfinite(message.target_heading_deg) ||
        !std::isfinite(message.target_vertical_speed_fpm) ||
        !std::isfinite(message.target_airspeed_kts)) {
        return StatusCode::ERROR_DATA_INVALID;
    }
    if (!isFiniteControlCommands(message.control_commands)) {
        return StatusCode::ERROR_DATA_INVALID;
    }
    if (!isInRange(message.control_commands.elevator, -1.0, 1.0) ||
        !isInRange(message.control_commands.aileron, -1.0, 1.0) ||
        !isInRange(message.control_commands.rudder, -1.0, 1.0) ||
        !isInRange(message.control_commands.throttle, 0.0, 1.0) ||
        !isInRange(message.control_commands.pitch_trim, -1.0, 1.0) ||
        !isInRange(message.control_commands.yaw_trim, -1.0, 1.0) ||
        !isInRange(message.control_commands.elevator_trim, -1.0, 1.0) ||
        !isInRange(message.control_commands.aileron_trim, -1.0, 1.0) ||
        !isInRange(message.control_commands.rudder_trim, -1.0, 1.0) ||
        !isInRange(message.control_commands.flaps, 0.0, 1.0) ||
        !isInRange(message.control_commands.gear, 0.0, 1.0) ||
        !isInRange(message.control_commands.speedbrake, 0.0, 1.0) ||
        !isInRange(message.control_commands.spoilers, 0.0, 1.0)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (message.checksum != calculateChecksum(message)) {
        return StatusCode::ERROR_CHECKSUM_MISMATCH;
    }

    if (enforce_age) {
        const uint64_t future_skew_us = static_cast<uint64_t>(
            config_.max_future_skew.count()) * 1000U;
        const uint64_t max_age_us = static_cast<uint64_t>(
            config_.max_command_age.count()) * 1000U;
        if (message.timestamp_us > now_us &&
            message.timestamp_us - now_us > future_skew_us) {
            return StatusCode::ERROR_TIMESTAMP_INVALID;
        }
        if (now_us >= message.timestamp_us &&
            now_us - message.timestamp_us > max_age_us) {
            return StatusCode::ERROR_DATA_STALE;
        }
    }

    return StatusCode::OK;
}

void AFDMFCCCommandInterface::recordValidationFailure(StatusCode status) {
    ++statistics_.invalid_messages;
    switch (status) {
        case StatusCode::ERROR_CHECKSUM_MISMATCH:
            ++statistics_.checksum_failures;
            break;
        case StatusCode::ERROR_DATA_STALE:
            ++statistics_.stale_messages;
            break;
        default:
            break;
    }
}

StatusCode AFDMFCCCommandInterface::receiveOne(
    AFDMFCCCommandMessage& message,
    std::chrono::milliseconds timeout,
    bool use_latest,
    uint64_t* authority) {
    if (timeout.count() < 0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::unique_lock<std::mutex> lock(mutex_);
    // Bind each FCC read to the owner that supplied its queue.
    if (authority) {
        *authority = initialized_ && mode_authority_owner_ ? authority_generation_ : 0U;
    }
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (authority && mode_authority_owner_ == nullptr) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }

    const auto has_message = [this]() {
        return queue_size_ != 0U || !initialized_;
    };
    if (queue_size_ == 0U && timeout.count() > 0) {
        condition_.wait_for(lock, timeout, has_message);
    }
    if (queue_size_ == 0U) {
        return initialized_ ? StatusCode::ERROR_TIMEOUT : StatusCode::ERROR_NOT_INITIALIZED;
    }

    AFDMFCCCommandMessage candidate;
    if (use_latest) {
        candidate = messages_[(queue_head_ + queue_size_ - 1U) % messages_.size()];
        if (queue_size_ > 1U) {
            statistics_.discarded_messages += queue_size_ - 1U;
        }
        queue_head_ = 0U;
        queue_size_ = 0U;
    } else {
        candidate = messages_[queue_head_];
        queue_head_ = (queue_head_ + 1U) % messages_.size();
        --queue_size_;
    }
    statistics_.queue_depth = queue_size_;

    const StatusCode validation_status = validateMessage(
        candidate, timePointToMicroseconds(std::chrono::steady_clock::now()), true);
    if (validation_status != StatusCode::OK) {
        recordValidationFailure(validation_status);
        return validation_status;
    }

    const StatusCode sequence_status = acceptSequence(candidate, use_latest);
    if (sequence_status != StatusCode::OK) {
        return sequence_status;
    }

    message = candidate;
    ++statistics_.received_messages;
    statistics_.last_received_sequence = last_received_sequence_;
    last_received_at_ = std::chrono::steady_clock::now();
    return StatusCode::OK;
}

void AFDMFCCCommandInterface::discardQueuedMessages() {
    statistics_.discarded_messages += queue_size_;
    queue_head_ = 0U;
    queue_size_ = 0U;
    statistics_.queue_depth = 0U;
}

StatusCode AFDMFCCCommandInterface::acceptSequence(
    const AFDMFCCCommandMessage& message,
    bool allow_gap) {
    if (last_received_sequence_ == 0U) {
        last_received_sequence_ = message.sequence_number;
        return StatusCode::OK;
    }
    if (message.sequence_number <= last_received_sequence_) {
        ++statistics_.sequence_duplicate_events;
        return StatusCode::ERROR_SEQUENCE_DUPLICATE;
    }
    if (!allow_gap && message.sequence_number != last_received_sequence_ + 1U) {
        ++statistics_.sequence_gap_events;
        last_received_sequence_ = message.sequence_number;
        statistics_.last_received_sequence = last_received_sequence_;
        return StatusCode::ERROR_SEQUENCE_GAP;
    }

    last_received_sequence_ = message.sequence_number;
    return StatusCode::OK;
}

} // namespace ap
