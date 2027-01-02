#include "afdm_fcc_command_interface.h"
#include "afdm_wire.h"
#include "control_path_lock.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <limits>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/uio.h>
#include <unistd.h>

namespace ap {

namespace {

constexpr uint32_t CHECKSUM_OFFSET = 2166136261U;
constexpr uint32_t CHECKSUM_PRIME = 16777619U;
constexpr uint32_t WIRE_MAGIC = 0x31434641U;
constexpr uint32_t WIRE_VERSION = 3U;
constexpr uint32_t WIRE_CLAIM = 1U;
constexpr uint32_t WIRE_REVOKE = 2U;
constexpr uint32_t WIRE_COMMAND = 3U;
constexpr uint32_t WIRE_APPLIED_MODE_STATUS = 4U;
constexpr uint32_t WIRE_APPLIED_MODE_INVALIDATION = 5U;
constexpr std::size_t WIRE_FRAME_SIZE =
    AFDMFCCCommandInterface::TRANSPORT_FRAME_SIZE;
constexpr std::size_t MAX_WIRE_POLL_BUDGET = 132U;

bool isValidConfig(const AFDMFCCCommandInterface::Config& config) {
    constexpr int64_t maximum_safe_milliseconds =
        std::numeric_limits<int64_t>::max() / 1000;
    return config.queue_capacity > 0U && config.queue_capacity <= 64U &&
           config.max_command_age.count() > 0 &&
           config.max_command_age.count() <= maximum_safe_milliseconds &&
           config.max_receive_silence.count() > 0 &&
           config.max_future_skew.count() >= 0 &&
           config.max_future_skew.count() <= maximum_safe_milliseconds;
}

struct WireFrame {
    uint32_t type = 0U;
    uint64_t authority = 0U;
    uint64_t bank_first_sequence = 0U;
    uint64_t bank_expiration_us = 0U;
    Degrees bank = 0.0;
    AFDMFCCCommandMessage message{};
};

using afdm_wire::WireReader;
using afdm_wire::WireWriter;
using afdm_wire::calculateWireCrc;
using afdm_wire::configureDescriptor;
using afdm_wire::isPrivateUnixDatagramEndpoint;

void writeGuidanceCommands(WireWriter& writer, const AFDMGuidanceCommands& commands) {
    writer.real(commands.pitch);
    writer.real(commands.roll);
    writer.real(commands.yaw);
    writer.real(commands.pitch_rate_command);
    writer.real(commands.roll_rate_command);
    writer.real(commands.yaw_rate_command);
    writer.real(commands.speed_change_command);
    writer.real(commands.pitch_angle_command);
    writer.real(commands.bank_angle_command);
    writer.byte(commands.valid ? 1U : 0U);
}

bool readGuidanceCommands(WireReader& reader, AFDMGuidanceCommands& commands) {
    commands.pitch = reader.real();
    commands.roll = reader.real();
    commands.yaw = reader.real();
    commands.pitch_rate_command = reader.real();
    commands.roll_rate_command = reader.real();
    commands.yaw_rate_command = reader.real();
    commands.speed_change_command = reader.real();
    commands.pitch_angle_command = reader.real();
    commands.bank_angle_command = reader.real();
    const uint8_t valid = reader.byte();
    if (valid > 1U) return false;
    commands.valid = valid != 0U;
    return true;
}

bool encodeWireFrame(uint32_t type,
                     uint64_t authority,
                     uint64_t bank_first_sequence,
                     uint64_t bank_expiration_us,
                     Degrees bank,
                     const AFDMFCCCommandMessage* message,
                     std::array<uint8_t, WIRE_FRAME_SIZE>& bytes) {
    bytes.fill(0U);
    WireWriter writer(bytes);
    writer.uint32(WIRE_MAGIC);
    writer.uint32(WIRE_VERSION);
    writer.uint32(type);
    writer.uint64(authority);
    writer.uint64(bank_first_sequence);
    writer.uint64(bank_expiration_us);
    writer.real(bank);
    const AFDMFCCCommandMessage empty{};
    const AFDMFCCCommandMessage& value = message ? *message : empty;
    writer.uint32(value.protocol_version);
    writer.uint32(value.message_type);
    writer.uint32(value.source_id);
    writer.uint32(value.destination_id);
    writer.uint64(value.sequence_number);
    writer.uint64(value.timestamp_us);
    writer.uint32(value.active_mode);
    writer.uint32(value.active_vertical_mode);
    writer.uint32(value.active_lateral_mode);
    writer.uint32(value.armed_vertical_mode);
    writer.uint32(value.armed_lateral_mode);
    writer.uint32(value.current_flight_phase);
    writer.byte(value.autothrottle_engaged ? 1U : 0U);
    writer.byte(value.mode_transition_in_progress ? 1U : 0U);
    writer.uint32(value.flags);
    writer.real(value.target_altitude_ft);
    writer.real(value.target_heading_deg);
    writer.real(value.target_vertical_speed_fpm);
    writer.real(value.target_airspeed_kts);
    writeGuidanceCommands(writer, value.guidance_commands);
    writer.uint32(value.approach_plan.revision);
    writer.uint32(value.approach_plan.active_waypoint_index);
    writer.uint64(value.approach_plan.generation);
    writer.uint32(value.checksum);
    if (writer.offset() != WIRE_FRAME_SIZE - sizeof(uint32_t)) return false;
    writer.uint32(calculateWireCrc(bytes.data(), writer.offset()));
    return writer.offset() == WIRE_FRAME_SIZE;
}

bool decodeWireFrame(const std::array<uint8_t, WIRE_FRAME_SIZE>& bytes,
                     WireFrame& frame) {
    WireReader reader(bytes);
    if (reader.uint32() != WIRE_MAGIC || reader.uint32() != WIRE_VERSION) return false;
    frame.type = reader.uint32();
    frame.authority = reader.uint64();
    frame.bank_first_sequence = reader.uint64();
    frame.bank_expiration_us = reader.uint64();
    frame.bank = reader.real();
    AFDMFCCCommandMessage& message = frame.message;
    message.protocol_version = reader.uint32();
    message.message_type = reader.uint32();
    message.source_id = reader.uint32();
    message.destination_id = reader.uint32();
    message.sequence_number = reader.uint64();
    message.timestamp_us = reader.uint64();
    message.active_mode = reader.uint32();
    message.active_vertical_mode = reader.uint32();
    message.active_lateral_mode = reader.uint32();
    message.armed_vertical_mode = reader.uint32();
    message.armed_lateral_mode = reader.uint32();
    message.current_flight_phase = reader.uint32();
    const uint8_t autothrottle = reader.byte();
    const uint8_t transition = reader.byte();
    if (autothrottle > 1U || transition > 1U) return false;
    message.autothrottle_engaged = autothrottle != 0U;
    message.mode_transition_in_progress = transition != 0U;
    message.flags = reader.uint32();
    message.target_altitude_ft = reader.real();
    message.target_heading_deg = reader.real();
    message.target_vertical_speed_fpm = reader.real();
    message.target_airspeed_kts = reader.real();
    if (!readGuidanceCommands(reader, message.guidance_commands)) return false;
    const auto revision = reader.uint32();
    if (revision > std::numeric_limits<uint16_t>::max()) return false;
    message.approach_plan.revision = static_cast<uint16_t>(revision);
    message.approach_plan.active_waypoint_index = reader.uint32();
    message.approach_plan.generation = reader.uint64();
    message.checksum = reader.uint32();
    const uint32_t received_crc = reader.uint32();
    if (reader.offset() != WIRE_FRAME_SIZE ||
        received_crc != calculateWireCrc(bytes.data(), WIRE_FRAME_SIZE - sizeof(uint32_t))) {
        return false;
    }
    return frame.type == WIRE_CLAIM || frame.type == WIRE_REVOKE ||
           frame.type == WIRE_COMMAND || frame.type == WIRE_APPLIED_MODE_STATUS ||
           frame.type == WIRE_APPLIED_MODE_INVALIDATION;
}

enum class FrameRead { RECEIVED, EMPTY, DISCONNECTED, REJECTED };

FrameRead receiveWireFrame(int descriptor, WireFrame& frame,
                           AFDMFCCCommandInterface::Statistics& statistics) {
    std::array<uint8_t, WIRE_FRAME_SIZE> bytes{};
    iovec vector{};
    vector.iov_base = bytes.data();
    vector.iov_len = bytes.size();
    msghdr header{};
    header.msg_iov = &vector;
    header.msg_iovlen = 1U;
    const ssize_t received = recvmsg(descriptor, &header, MSG_DONTWAIT);
    if (received < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
        return FrameRead::EMPTY;
    }
    if (received <= 0) return FrameRead::DISCONNECTED;
    if (static_cast<std::size_t>(received) == bytes.size() &&
        (header.msg_flags & MSG_TRUNC) == 0) {
        if (decodeWireFrame(bytes, frame)) return FrameRead::RECEIVED;
        ++statistics.checksum_failures;
    }
    ++statistics.malformed_transport_frames;
    ++statistics.rejected_messages;
    return FrameRead::REJECTED;
}

bool setSocketBufferSize(int descriptor, int option, std::size_t capacity) {
    const std::size_t requested = std::max<std::size_t>(
        WIRE_FRAME_SIZE, capacity * WIRE_FRAME_SIZE);
    const int size = static_cast<int>(std::min<std::size_t>(
        requested, static_cast<std::size_t>(std::numeric_limits<int>::max())));
    return setsockopt(descriptor, SOL_SOCKET, option, &size, sizeof(size)) == 0;
}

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

void mixGuidanceCommands(uint32_t& checksum, const AFDMGuidanceCommands& commands) {
    mixDouble(checksum, commands.pitch);
    mixDouble(checksum, commands.roll);
    mixDouble(checksum, commands.yaw);
    mixDouble(checksum, commands.pitch_rate_command);
    mixDouble(checksum, commands.roll_rate_command);
    mixDouble(checksum, commands.yaw_rate_command);
    mixDouble(checksum, commands.speed_change_command);
    mixDouble(checksum, commands.pitch_angle_command);
    mixDouble(checksum, commands.bank_angle_command);
    mixByte(checksum, commands.valid ? 1U : 0U);
}

bool isFiniteGuidanceCommands(const AFDMGuidanceCommands& commands) {
    const double values[] = {
        commands.pitch,
        commands.roll,
        commands.yaw,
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

} // namespace

AFDMFCCCommandInterface::AFDMFCCCommandInterface() = default;

AFDMFCCCommandInterface::AFDMFCCCommandInterface(const Config& config)
    : config_(config) {
}

AFDMFCCCommandInterface::~AFDMFCCCommandInterface() {
    shutdown();
}

StatusCode AFDMFCCCommandInterface::createConnectedEndpoints(
    std::shared_ptr<AFDMFCCCommandInterface>& publisher,
    std::shared_ptr<AFDMFCCCommandInterface>& receiver,
    const Config& config) {
    if (&publisher == &receiver || !isValidConfig(config)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    int descriptors[2] = {-1, -1};
    if (socketpair(AF_UNIX, SOCK_DGRAM, 0, descriptors) != 0) {
        return StatusCode::ERROR_NOT_SUPPORTED;
    }

    bool configured = true;
    for (const int descriptor : descriptors) {
        configured = configured && configureDescriptor(descriptor) &&
            setSocketBufferSize(descriptor, SO_SNDBUF, config.queue_capacity) &&
            setSocketBufferSize(descriptor, SO_RCVBUF, config.queue_capacity);
    }
    if (!configured) {
        close(descriptors[0]);
        close(descriptors[1]);
        return StatusCode::ERROR_GENERAL;
    }

    try {
        auto publisher_endpoint = std::make_shared<AFDMFCCCommandInterface>(config);
        auto receiver_endpoint = std::make_shared<AFDMFCCCommandInterface>(config);
        publisher_endpoint->endpoint_role_ = EndpointRole::DIRECTOR_PUBLISHER;
        publisher_endpoint->transport_descriptor_ = descriptors[0];
        receiver_endpoint->endpoint_role_ = EndpointRole::FCC_RECEIVER;
        receiver_endpoint->transport_descriptor_ = descriptors[1];
        publisher_endpoint->paired_receiver_ = receiver_endpoint;
        publisher = std::move(publisher_endpoint);
        receiver = std::move(receiver_endpoint);
    } catch (...) {
        close(descriptors[0]);
        close(descriptors[1]);
        return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
    }
    return StatusCode::OK;
}

StatusCode AFDMFCCCommandInterface::createConnectedEndpoints(
    std::shared_ptr<AFDMFCCCommandInterface>& publisher,
    std::shared_ptr<AFDMFCCCommandInterface>& receiver) {
    return createConnectedEndpoints(publisher, receiver, Config{});
}

StatusCode AFDMFCCCommandInterface::adoptInheritedEndpoint(
    int descriptor,
    EndpointRole role,
    std::shared_ptr<AFDMFCCCommandInterface>& endpoint,
    const Config& config) {
    if (descriptor < 0 || !isPrivateUnixDatagramEndpoint(descriptor) ||
        (role != EndpointRole::DIRECTOR_PUBLISHER && role != EndpointRole::FCC_RECEIVER) ||
        !isValidConfig(config)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

#ifdef F_DUPFD_CLOEXEC
    const int owned_descriptor = fcntl(descriptor, F_DUPFD_CLOEXEC, 0);
#else
    const int owned_descriptor = dup(descriptor);
#endif
    if (owned_descriptor < 0 || !configureDescriptor(owned_descriptor)) {
        if (owned_descriptor >= 0) close(owned_descriptor);
        return StatusCode::ERROR_GENERAL;
    }

    try {
        auto adopted_endpoint = std::make_shared<AFDMFCCCommandInterface>(config);
        adopted_endpoint->endpoint_role_ = role;
        adopted_endpoint->transport_descriptor_ = owned_descriptor;
        endpoint = std::move(adopted_endpoint);
    } catch (...) {
        close(owned_descriptor);
        return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
    }
    return StatusCode::OK;
}

StatusCode AFDMFCCCommandInterface::duplicateTransportDescriptor(
    bool inheritable, int& descriptor) const {
    std::lock_guard<std::mutex> lock(mutex_);
    descriptor = -1;
    if (!isTransportEndpoint() || transport_descriptor_ < 0 || transport_disconnected_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    const int duplicate = dup(transport_descriptor_);
    if (duplicate < 0) return StatusCode::ERROR_GENERAL;
    const int descriptor_flags = fcntl(duplicate, F_GETFD, 0);
    if (descriptor_flags < 0 ||
        fcntl(duplicate, F_SETFD,
              inheritable ? (descriptor_flags & ~FD_CLOEXEC)
                          : (descriptor_flags | FD_CLOEXEC)) < 0) {
        close(duplicate);
        return StatusCode::ERROR_GENERAL;
    }
    descriptor = duplicate;
    return StatusCode::OK;
}

StatusCode AFDMFCCCommandInterface::closeTransportDescriptor() {
    if (endpoint_role_ == EndpointRole::FCC_RECEIVER) {
        invalidateAppliedModeStatus();
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (endpoint_role_ == EndpointRole::DIRECTOR_PUBLISHER &&
        mode_authority_owner_ && initialized_ && !transport_disconnected_) {
        sendTransportFrame(WIRE_REVOKE, nullptr, authority_generation_, 0U, 0U, 0.0);
    }
    if (transport_descriptor_ >= 0) {
        close(transport_descriptor_);
        transport_descriptor_ = -1;
    }
    if (!transport_disconnected_) ++statistics_.transport_disconnects;
    transport_disconnected_ = true;
    active_authority_.store(0U, std::memory_order_release);
    clearAppliedModeStatusLocked();
    remote_authority_generation_ = 0U;
    remote_emergency_bank_ = 0.0;
    remote_bank_expiry_ = TimePoint{};
    latest_transport_arrival_at_ = TimePoint{};
    discardQueuedMessages();
    return StatusCode::OK;
}

AFDMFCCCommandInterface::EndpointRole
AFDMFCCCommandInterface::getEndpointRole() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return endpoint_role_;
}

bool AFDMFCCCommandInterface::endpointsMatch(
    const std::shared_ptr<AFDMFCCCommandInterface>& publisher,
    const std::shared_ptr<AFDMFCCCommandInterface>& receiver) {
    if (!publisher || !receiver) return !publisher && !receiver;
    if (publisher->endpoint_role_ == EndpointRole::LOCAL_QUEUE) return publisher == receiver;
    return publisher->endpoint_role_ == EndpointRole::DIRECTOR_PUBLISHER &&
           receiver->endpoint_role_ == EndpointRole::FCC_RECEIVER &&
           publisher->paired_receiver_.lock() == receiver &&
           publisher->isActive() && receiver->isActive();
}

bool AFDMFCCCommandInterface::isTransportEndpoint() const {
    return endpoint_role_ != EndpointRole::LOCAL_QUEUE;
}

StatusCode AFDMFCCCommandInterface::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!isValidConfig(config_)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (initialized_) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }

    if (isTransportEndpoint() &&
        (transport_descriptor_ < 0 || !configureDescriptor(transport_descriptor_))) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    queue_head_ = 0U;
    queue_size_ = 0U;
    next_sequence_number_ = 1U;
    last_published_sequence_ = 0U;
    last_received_sequence_ = 0U;
    last_received_at_ = TimePoint{};
    emergency_bank_ = 0.0;
    emergency_bank_selected_at_ = TimePoint{};
    first_emergency_bank_sequence_ = 0U;
    remote_authority_generation_ = 0U;
    highest_remote_authority_generation_ = 0U;
    remote_emergency_bank_ = 0.0;
    remote_bank_first_sequence_ = 0U;
    remote_bank_expiry_ = TimePoint{};
    latest_transport_arrival_at_ = TimePoint{};
    remote_silence_expired_ = false;
    clearAppliedModeStatusLocked();
    applied_mode_changes_ = {};
    applied_status_sequence_floor_ = 0U;
    transport_disconnected_ = false;
    statistics_ = Statistics{};
    if (mode_authority_owner_) {
        ++authority_generation_;
    }
    initialized_ = true;
    statistics_.active = true;
    active_authority_.store(mode_authority_owner_ ? authority_generation_ : 0U,
                            std::memory_order_release);
    if (endpoint_role_ == EndpointRole::DIRECTOR_PUBLISHER && mode_authority_owner_) {
        const StatusCode claim_status = sendTransportFrame(
            WIRE_CLAIM, nullptr, authority_generation_, 0U, 0U, 0.0);
        if (claim_status != StatusCode::OK) {
            markTransportDisconnectedLocked();
            initialized_ = false;
            statistics_.active = false;
            return claim_status;
        }
    }
    return StatusCode::OK;
}

StatusCode AFDMFCCCommandInterface::shutdown() {
    if (endpoint_role_ == EndpointRole::FCC_RECEIVER) {
        invalidateAppliedModeStatus();
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!initialized_) {
            if (transport_descriptor_ >= 0) {
                if (endpoint_role_ == EndpointRole::DIRECTOR_PUBLISHER &&
                    mode_authority_owner_ && !transport_disconnected_) {
                    sendTransportFrame(WIRE_REVOKE, nullptr, authority_generation_, 0U, 0U, 0.0);
                }
                ::shutdown(transport_descriptor_, SHUT_RDWR);
                close(transport_descriptor_);
                transport_descriptor_ = -1;
            }
            return StatusCode::OK;
        }

        if (endpoint_role_ == EndpointRole::DIRECTOR_PUBLISHER &&
            mode_authority_owner_ && !transport_disconnected_) {
            sendTransportFrame(WIRE_REVOKE, nullptr, authority_generation_, 0U, 0U, 0.0);
        }
        active_authority_.store(0U, std::memory_order_release);
        initialized_ = false;
        clearAppliedModeStatusLocked();
        emergency_bank_ = 0.0;
        emergency_bank_selected_at_ = TimePoint{};
        first_emergency_bank_sequence_ = 0U;
        queue_head_ = 0U;
        queue_size_ = 0U;
        last_received_at_ = TimePoint{};
        statistics_.active = false;
        statistics_.queue_depth = 0U;
        remote_authority_generation_ = 0U;
        remote_emergency_bank_ = 0.0;
        remote_bank_expiry_ = TimePoint{};
        if (transport_descriptor_ >= 0) {
            ::shutdown(transport_descriptor_, SHUT_RDWR);
            close(transport_descriptor_);
            transport_descriptor_ = -1;
        }
        transport_disconnected_ = true;
    }

    condition_.notify_all();
    return StatusCode::OK;
}

bool AFDMFCCCommandInterface::isActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return initialized_ && !transport_disconnected_;
}

bool AFDMFCCCommandInterface::isModeAuthorityClaimed() const {
    if (endpoint_role_ == EndpointRole::FCC_RECEIVER) {
        return currentAuthority() != 0U;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    return mode_authority_owner_ != nullptr;
}

StatusCode AFDMFCCCommandInterface::claimModeAuthority(
    const AutopilotFlightDirector* owner) {
    if (owner == nullptr) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (endpoint_role_ == EndpointRole::FCC_RECEIVER) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    if (mode_authority_owner_ != nullptr && mode_authority_owner_ != owner) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }

    if (mode_authority_owner_ == nullptr) {
        if (authority_generation_ == std::numeric_limits<uint64_t>::max()) {
            return StatusCode::ERROR_SEQUENCE_GAP;
        }
        const uint64_t next_generation = authority_generation_ + 1U;
        if (initialized_ && endpoint_role_ == EndpointRole::DIRECTOR_PUBLISHER) {
            const StatusCode status = sendTransportFrame(
                WIRE_CLAIM, nullptr, next_generation, 0U, 0U, 0.0);
            if (status != StatusCode::OK) {
                markTransportDisconnectedLocked();
                return status;
            }
        }
        discardQueuedMessages();
        clearAppliedModeStatusLocked();
        applied_mode_changes_ = {};
        applied_status_sequence_floor_ = 0U;
        authority_generation_ = next_generation;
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
    if (initialized_ && endpoint_role_ == EndpointRole::DIRECTOR_PUBLISHER &&
        !transport_disconnected_) {
        const StatusCode status = sendTransportFrame(
            WIRE_REVOKE, nullptr, authority_generation_, 0U, 0U, 0.0);
        if (status != StatusCode::OK) markTransportDisconnectedLocked();
    }
    discardQueuedMessages();
    clearAppliedModeStatusLocked();
    emergency_bank_ = 0.0;
    emergency_bank_selected_at_ = TimePoint{};
    first_emergency_bank_sequence_ = 0U;
    mode_authority_owner_ = nullptr;
    return StatusCode::OK;
}

StatusCode AFDMFCCCommandInterface::selectEmergencyBank(
    const AutopilotFlightDirector* owner, Degrees bank) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (endpoint_role_ == EndpointRole::FCC_RECEIVER) {
        return StatusCode::ERROR_ACCESS_DENIED;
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
    auto* self = const_cast<AFDMFCCCommandInterface*>(this);
    if (endpoint_role_ == EndpointRole::FCC_RECEIVER) {
        auto lock = lockForControl(mutex_, TimePoint::max());
        if (!lock.owns_lock()) return false;
        self->pollTransportLocked();
        const TimePoint now = std::chrono::steady_clock::now();
        self->expireRemoteAuthorityLocked(now);
        return initialized_ && remote_authority_generation_ == authority &&
               active_authority_.load(std::memory_order_acquire) == authority &&
               sequence >= remote_bank_first_sequence_ &&
               remote_emergency_bank_ == bank && now < remote_bank_expiry_;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    return initialized_ && mode_authority_owner_ && authority_generation_ == authority &&
           sequence >= first_emergency_bank_sequence_ && emergency_bank_ == bank &&
           std::chrono::steady_clock::now() - emergency_bank_selected_at_ < config_.max_command_age;
}

StatusCode AFDMFCCCommandInterface::publish(
    const AFDMGuidanceCommands& commands,
    AutopilotMode active_mode,
    const AFDMFCCCommandContext& context) {
    return publishInternal(nullptr, commands, active_mode, context);
}

StatusCode AFDMFCCCommandInterface::publishFromModeAuthority(
    const AutopilotFlightDirector* owner,
    const AFDMGuidanceCommands& commands,
    AutopilotMode active_mode,
    const AFDMFCCCommandContext& context) {
    if (owner == nullptr) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    return publishInternal(owner, commands, active_mode, context);
}

StatusCode AFDMFCCCommandInterface::publishInternal(
    const AutopilotFlightDirector* owner,
    const AFDMGuidanceCommands& commands,
    AutopilotMode active_mode,
    const AFDMFCCCommandContext& context) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (endpoint_role_ == EndpointRole::FCC_RECEIVER ||
        (endpoint_role_ == EndpointRole::DIRECTOR_PUBLISHER && owner == nullptr)) {
        ++statistics_.rejected_messages;
        return StatusCode::ERROR_ACCESS_DENIED;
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

    AFDMGuidanceCommands guidance = commands;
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
    // A validity bit cannot supply a missing selection.
    const bool missing_target = (context.flags & TARGET_VALIDITY_FLAGS & ~message.flags) != 0U;
    const StatusCode validation_status = missing_target
        ? StatusCode::ERROR_DATA_INVALID
        : validateMessage(message, timePointToMicroseconds(std::chrono::steady_clock::now()), true);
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

    if (endpoint_role_ == EndpointRole::DIRECTOR_PUBLISHER) {
        const uint64_t bank_expiration_us = emergency_bank_selected_at_ != TimePoint{}
            ? timePointToMicroseconds(emergency_bank_selected_at_) +
                  static_cast<uint64_t>(config_.max_command_age.count()) * 1000U
            : 0U;
        const StatusCode send_status = sendTransportFrame(
            WIRE_COMMAND, &message, authority_generation_,
            first_emergency_bank_sequence_, bank_expiration_us, emergency_bank_);
        if (send_status != StatusCode::OK) {
            ++statistics_.queue_full_events;
            ++statistics_.rejected_messages;
            markTransportDisconnectedLocked();
            return send_status;
        }
        last_published_sequence_ = message.sequence_number;
        ++next_sequence_number_;
        ++statistics_.published_messages;
        statistics_.last_published_sequence = message.sequence_number;
        statistics_.queue_depth = 0U;
        return StatusCode::OK;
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

    if (isTransportEndpoint()) {
        ++statistics_.rejected_messages;
        return StatusCode::ERROR_ACCESS_DENIED;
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
    uint64_t& authority,
    Statistics& before_receive) {
    return receiveOne(message, std::chrono::milliseconds(0), true, &authority, &before_receive);
}

uint64_t AFDMFCCCommandInterface::currentAuthority(TimePoint deadline) const {
    if (endpoint_role_ == EndpointRole::FCC_RECEIVER) {
        // Both actuator workers and the status reader poll this endpoint.
        // Allow a short read to finish, then check the wire for revocations.
        auto lock = lockForControl(mutex_, deadline);
        if (!lock.owns_lock()) return 0U;
        if (!initialized_) return 0U;
        auto* self = const_cast<AFDMFCCCommandInterface*>(this);
        self->pollTransportLocked();
        self->expireRemoteAuthorityLocked(std::chrono::steady_clock::now());
    }
    return active_authority_.load(std::memory_order_acquire);
}

StatusCode AFDMFCCCommandInterface::peek(AFDMFCCCommandMessage& message) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (endpoint_role_ == EndpointRole::DIRECTOR_PUBLISHER) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    if (endpoint_role_ == EndpointRole::FCC_RECEIVER) {
        auto* self = const_cast<AFDMFCCCommandInterface*>(this);
        self->pollTransportLocked();
        self->expireRemoteAuthorityLocked(std::chrono::steady_clock::now());
    }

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
    return statisticsLocked();
}

std::optional<AFDMFCCAppliedModeStatus>
AFDMFCCCommandInterface::getLatestAppliedModeStatus() {
    return readAppliedModeStatus(nullptr);
}

void AFDMFCCCommandInterface::clearAppliedModeStatusLocked() {
    latest_applied_mode_status_.reset();
    // Never replay indications across a revocation or a loss of valid feedback.
    auto& changes = applied_mode_changes_;
    if (changes.count != 0) changes.invalidated = true;
    changes.count = 0;
}

void AFDMFCCCommandInterface::acceptAppliedModeStatusLocked(
    const AFDMFCCAppliedModeStatus& status) {
    const auto& previous = latest_applied_mode_status_;
    if (endpoint_role_ != EndpointRole::FCC_RECEIVER &&
        (!previous || status.active_mode != previous->active_mode ||
         status.active_lateral_mode != previous->active_lateral_mode ||
         status.active_vertical_mode != previous->active_vertical_mode ||
         status.armed_lateral_mode != previous->armed_lateral_mode ||
         status.armed_vertical_mode != previous->armed_vertical_mode)) {
        auto& changes = applied_mode_changes_;
        if (changes.count < changes.entries.size()) {
            changes.entries[changes.count++] = status;
        } else {
            changes.overflow = true;
            ++statistics_.queue_full_events;
        }
    }
    latest_applied_mode_status_ = status;
    applied_status_sequence_floor_ = status.command_sequence;
}

std::optional<AFDMFCCAppliedModeStatus>
AFDMFCCCommandInterface::readAppliedModeStatus(AppliedModeChanges* changes) {
    auto lock = lockForControl(mutex_, std::chrono::steady_clock::now() +
        std::chrono::microseconds(100));
    if (!lock.owns_lock()) return std::nullopt;
    if (endpoint_role_ == EndpointRole::DIRECTOR_PUBLISHER) {
        pollAppliedModeStatusLocked();
    }
    if (changes) {
        auto& pending = applied_mode_changes_;
        changes->count = pending.count;
        changes->overflow = pending.overflow;
        changes->invalidated = pending.invalidated;
        std::copy_n(pending.entries.begin(), pending.count, changes->entries.begin());
        pending.count = 0;
        pending.overflow = false;
        pending.invalidated = false;
    }
    if (!initialized_ || transport_disconnected_ || !latest_applied_mode_status_) {
        return std::nullopt;
    }
    const uint64_t current_authority = active_authority_.load(std::memory_order_acquire);
    if (current_authority == 0U ||
        latest_applied_mode_status_->authority_generation != current_authority) {
        return std::nullopt;
    }
    const uint64_t now_us = timePointToMicroseconds(std::chrono::steady_clock::now());
    const auto& status = *latest_applied_mode_status_;
    if (appliedModeTimestampStatus(status.timestamp_us, now_us) != StatusCode::OK) {
        return std::nullopt;
    }
    return status;
}

AFDMFCCAppliedModeStatus AFDMFCCCommandInterface::appliedModeStatusFromMessage(
    const AFDMFCCCommandMessage& message, uint64_t authority) {
    AFDMFCCAppliedModeStatus status;
    status.authority_generation = authority;
    status.command_sequence = message.sequence_number;
    status.timestamp_us = message.timestamp_us;
    status.active_mode = static_cast<AutopilotMode>(message.active_mode);
    status.active_vertical_mode = static_cast<AutopilotMode>(message.active_vertical_mode);
    status.active_lateral_mode = static_cast<AutopilotMode>(message.active_lateral_mode);
    status.armed_vertical_mode = static_cast<AutopilotMode>(message.armed_vertical_mode);
    status.armed_lateral_mode = static_cast<AutopilotMode>(message.armed_lateral_mode);
    status.autopilot_engaged = (message.flags & FLAG_AUTOPILOT_ENGAGED) != 0U;
    status.flight_director_active = (message.flags & FLAG_FLIGHT_DIRECTOR_ACTIVE) != 0U;
    status.autothrottle_engaged = message.autothrottle_engaged;
    status.mode_transition_in_progress = message.mode_transition_in_progress;
    return status;
}

AFDMFCCCommandMessage AFDMFCCCommandInterface::appliedModeStatusMessage(
    const AFDMFCCAppliedModeStatus& status) {
    AFDMFCCCommandMessage message;
    message.protocol_version = PROTOCOL_VERSION;
    message.message_type = MESSAGE_TYPE_APPLIED_MODE_STATUS;
    message.source_id = SOURCE_FCC;
    message.destination_id = DESTINATION_AFDM;
    message.sequence_number = status.command_sequence;
    message.timestamp_us = status.timestamp_us;
    message.active_mode = static_cast<uint32_t>(status.active_mode);
    message.active_vertical_mode = static_cast<uint32_t>(status.active_vertical_mode);
    message.active_lateral_mode = static_cast<uint32_t>(status.active_lateral_mode);
    message.armed_vertical_mode = static_cast<uint32_t>(status.armed_vertical_mode);
    message.armed_lateral_mode = static_cast<uint32_t>(status.armed_lateral_mode);
    message.autothrottle_engaged = status.autothrottle_engaged;
    message.mode_transition_in_progress = status.mode_transition_in_progress;
    message.flags = FLAG_MODE_STATUS_VALID;
    if (status.autopilot_engaged) message.flags |= FLAG_AUTOPILOT_ENGAGED;
    if (status.flight_director_active) message.flags |= FLAG_FLIGHT_DIRECTOR_ACTIVE;
    message.checksum = calculateChecksum(message);
    return message;
}

StatusCode AFDMFCCCommandInterface::validateAppliedModeStatusMessage(
    const AFDMFCCCommandMessage& message, uint64_t authority,
    uint64_t now_us) const {
    if (authority == 0U || message.protocol_version != PROTOCOL_VERSION ||
        message.message_type != MESSAGE_TYPE_APPLIED_MODE_STATUS ||
        message.source_id != SOURCE_FCC || message.destination_id != DESTINATION_AFDM ||
        message.sequence_number == 0U || message.timestamp_us == 0U ||
        (message.flags & ~KNOWN_FLAGS) != 0U ||
        (message.flags & TARGET_VALIDITY_FLAGS) != 0U ||
        (message.flags & FLAG_MODE_STATUS_VALID) == 0U ||
        !hasValidModeAxes(message) || !isFiniteGuidanceCommands(message.guidance_commands) ||
        message.guidance_commands.valid || message.target_altitude_ft != 0.0 ||
        message.target_heading_deg != 0.0 || message.target_vertical_speed_fpm != 0.0 ||
        message.target_airspeed_kts != 0.0 || message.approach_plan != FMSPlanVersion{} ||
        message.checksum != calculateChecksum(message)) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    return appliedModeTimestampStatus(message.timestamp_us, now_us);
}

StatusCode AFDMFCCCommandInterface::appliedModeTimestampStatus(
    uint64_t timestamp_us, uint64_t now_us) const {
    if (timestamp_us > now_us) return StatusCode::ERROR_TIMESTAMP_INVALID;
    const auto max_age = std::min(config_.max_receive_silence, AFDMFCCAppliedModeStatus::MAX_AGE);
    const auto max_age_us = static_cast<uint64_t>(max_age.count()) * 1000U;
    return now_us - timestamp_us >= max_age_us
        ? StatusCode::ERROR_DATA_STALE : StatusCode::OK;
}

StatusCode AFDMFCCCommandInterface::reportAppliedModeStatus(
    const AFDMFCCAppliedModeStatus& status) {
    const TimePoint deadline = std::chrono::steady_clock::now() +
        std::chrono::microseconds(100);
    auto lock = lockForControl(mutex_, deadline);
    if (!lock.owns_lock()) return StatusCode::ERROR_TIMEOUT;
    if (!initialized_ || transport_disconnected_) return StatusCode::ERROR_NOT_INITIALIZED;
    if (endpoint_role_ == EndpointRole::DIRECTOR_PUBLISHER) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    const uint64_t current_authority = active_authority_.load(std::memory_order_acquire);
    if (status.authority_generation == 0U ||
        status.authority_generation != current_authority ||
        (endpoint_role_ == EndpointRole::LOCAL_QUEUE &&
         status.command_sequence > last_published_sequence_) ||
        (endpoint_role_ == EndpointRole::FCC_RECEIVER &&
         (remote_authority_generation_ != status.authority_generation || remote_silence_expired_)) ||
        (endpoint_role_ == EndpointRole::LOCAL_QUEUE && mode_authority_owner_ == nullptr)) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    const AFDMFCCCommandMessage message = appliedModeStatusMessage(status);
    const StatusCode validation_status = validateAppliedModeStatusMessage(
        message, status.authority_generation, timePointToMicroseconds(std::chrono::steady_clock::now()));
    if (validation_status != StatusCode::OK) return validation_status;
    if (status.command_sequence <= applied_status_sequence_floor_) {
        return StatusCode::ERROR_SEQUENCE_DUPLICATE;
    }
    if (endpoint_role_ == EndpointRole::FCC_RECEIVER) {
        const StatusCode send_status = sendTransportFrame(
            WIRE_APPLIED_MODE_STATUS, &message, status.authority_generation, 0U, 0U, 0.0);
        if (send_status != StatusCode::OK) return send_status;
    }
    acceptAppliedModeStatusLocked(status);
    return StatusCode::OK;
}

StatusCode AFDMFCCCommandInterface::invalidateAppliedModeStatus() {
    const TimePoint deadline = std::chrono::steady_clock::now() +
        std::chrono::microseconds(100);
    auto lock = lockForControl(mutex_, deadline);
    if (!lock.owns_lock()) return StatusCode::ERROR_TIMEOUT;
    return invalidateAppliedModeStatusLocked();
}

StatusCode AFDMFCCCommandInterface::invalidateAppliedModeStatusLocked() {
    if (!latest_applied_mode_status_) return StatusCode::OK;
    const auto prior = *latest_applied_mode_status_;
    if (endpoint_role_ == EndpointRole::DIRECTOR_PUBLISHER) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    clearAppliedModeStatusLocked();
    if (!initialized_ || transport_disconnected_) return StatusCode::ERROR_NOT_INITIALIZED;
    if (endpoint_role_ == EndpointRole::LOCAL_QUEUE) return StatusCode::OK;

    AFDMFCCCommandMessage message;
    message.protocol_version = PROTOCOL_VERSION;
    message.message_type = MESSAGE_TYPE_APPLIED_MODE_STATUS;
    message.source_id = SOURCE_FCC;
    message.destination_id = DESTINATION_AFDM;
    message.sequence_number = prior.command_sequence;
    message.timestamp_us = timePointToMicroseconds(std::chrono::steady_clock::now());
    message.checksum = calculateChecksum(message);
    return sendTransportFrame(WIRE_APPLIED_MODE_INVALIDATION, &message,
                              prior.authority_generation, 0U, 0U, 0.0);
}

AFDMFCCCommandInterface::Statistics AFDMFCCCommandInterface::statisticsLocked() const {
    Statistics result = statistics_;
    result.active = initialized_ && !transport_disconnected_;
    result.queue_depth = queue_size_;
    result.last_published_sequence = last_published_sequence_;
    result.last_received_sequence = last_received_sequence_;
    result.authority_generation = endpoint_role_ == EndpointRole::FCC_RECEIVER
        ? remote_authority_generation_
        : (mode_authority_owner_ ? authority_generation_ : 0U);
    result.has_received_message = statistics_.received_messages != 0U;
    result.max_receive_silence_ms = static_cast<uint64_t>(
        config_.max_receive_silence.count());
    if ((result.has_received_message && transport_disconnected_) ||
        (remote_silence_expired_ && last_received_at_ == TimePoint{})) {
        result.receive_stream_silent = true;
    } else if (initialized_ && result.has_received_message &&
        last_received_at_ != TimePoint{}) {
        const auto silence_duration = std::chrono::duration_cast<
            std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - last_received_at_);
        result.receive_silence_duration_ms = static_cast<uint64_t>(
            std::max<int64_t>(0, silence_duration.count()));
        result.receive_stream_silent = transport_disconnected_ ||
            silence_duration >= config_.max_receive_silence;
    }
    return result;
}

AFDMFCCCommandMessage AFDMFCCCommandInterface::createMessage(
    const AFDMGuidanceCommands& commands,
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
    message.flags = context.flags & ~KNOWN_FLAGS;
    if (context.autopilot_engaged) {
        message.flags |= FLAG_AUTOPILOT_ENGAGED;
    }
    if (context.flight_director_active) {
        message.flags |= FLAG_FLIGHT_DIRECTOR_ACTIVE;
    }
    if (context.mode_status_valid) {
        message.flags |= FLAG_MODE_STATUS_VALID;
    }
    if (context.target_altitude_ft &&
        std::isfinite(*context.target_altitude_ft)) {
        message.flags |= FLAG_TARGET_ALTITUDE_VALID;
    }
    if (context.target_heading_deg &&
        std::isfinite(*context.target_heading_deg)) {
        message.flags |= FLAG_TARGET_HEADING_VALID;
    }
    if (context.target_vertical_speed_fpm &&
        std::isfinite(*context.target_vertical_speed_fpm)) {
        message.flags |= FLAG_TARGET_VERTICAL_SPEED_VALID;
    }
    if (std::isfinite(context.target_airspeed_kts) &&
        context.target_airspeed_kts != 0.0) {
        message.flags |= FLAG_TARGET_AIRSPEED_VALID;
    }
    message.target_altitude_ft = context.target_altitude_ft.value_or(0.0);
    message.target_heading_deg = context.target_heading_deg.value_or(0.0);
    message.target_vertical_speed_fpm =
        context.target_vertical_speed_fpm.value_or(0.0);
    message.target_airspeed_kts = context.target_airspeed_kts;
    message.guidance_commands = commands;
    message.approach_plan = context.approach_plan;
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
    mixGuidanceCommands(checksum, message.guidance_commands);
    mixUint32(checksum, message.approach_plan.revision);
    mixUint32(checksum, message.approach_plan.active_waypoint_index);
    mixUint64(checksum, message.approach_plan.generation);
    return checksum;
}

bool AFDMFCCCommandInterface::isModeValid(uint32_t mode) {
    return mode < static_cast<uint32_t>(AutopilotMode::NUM_MODES);
}

bool AFDMFCCCommandInterface::hasValidModeAxes(const AFDMFCCCommandMessage& message) {
    if (!isModeValid(message.active_mode) || !isModeValid(message.active_vertical_mode) ||
        !isModeValid(message.active_lateral_mode) || !isModeValid(message.armed_vertical_mode) ||
        !isModeValid(message.armed_lateral_mode)) {
        return false;
    }
    const bool mode_status_valid = (message.flags & FLAG_MODE_STATUS_VALID) != 0U;
    if (mode_status_valid) {
        const bool autopilot_engaged = (message.flags & FLAG_AUTOPILOT_ENGAGED) != 0U;
        if ((message.active_mode == static_cast<uint32_t>(AutopilotMode::NONE)) ==
            autopilot_engaged) {
            return false;
        }
    }
    std::optional<AutopilotMode> primary;
    if (mode_status_valid) {
        primary = static_cast<AutopilotMode>(message.active_mode);
    }
    return areAutopilotModeAxesValid(
        static_cast<AutopilotMode>(message.active_vertical_mode),
        static_cast<AutopilotMode>(message.active_lateral_mode),
        static_cast<AutopilotMode>(message.armed_vertical_mode),
        static_cast<AutopilotMode>(message.armed_lateral_mode), primary);
}

StatusCode AFDMFCCCommandInterface::validateMessage(
    const AFDMFCCCommandMessage& message,
    uint64_t now_us,
    bool enforce_age) const {
    if (message.protocol_version != PROTOCOL_VERSION) {
        return StatusCode::ERROR_VERSION_MISMATCH;
    }
    if (message.message_type != MESSAGE_TYPE_CONTROL || (message.flags & ~KNOWN_FLAGS) != 0U) {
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
    if (!hasValidModeAxes(message)) {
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
        !std::isfinite(message.target_airspeed_kts) ||
        ((message.flags & FLAG_TARGET_HEADING_VALID) != 0U &&
         (message.target_heading_deg < 0.0 || message.target_heading_deg >= 360.0)) ||
        ((message.flags & FLAG_TARGET_AIRSPEED_VALID) != 0U &&
         message.target_airspeed_kts <= 0.0)) {
        return StatusCode::ERROR_DATA_INVALID;
    }
    if (!isFiniteGuidanceCommands(message.guidance_commands)) {
        return StatusCode::ERROR_DATA_INVALID;
    }
    if (message.approach_plan != FMSPlanVersion{}) {
        const auto approach = static_cast<uint32_t>(AutopilotMode::APPROACH);
        const auto& cue = message.guidance_commands;
        if (message.active_mode != approach || message.active_vertical_mode != approach ||
            message.active_lateral_mode != approach || message.approach_plan.revision == 0 ||
            message.approach_plan.generation == 0 ||
            message.approach_plan.active_waypoint_index >= FMSValidationCriteria::MAX_WAYPOINTS_PER_PLAN ||
            (message.flags & TARGET_VALIDITY_FLAGS) != TARGET_VALIDITY_FLAGS || !cue.valid ||
            cue.pitch != cue.pitch_angle_command || cue.roll != cue.bank_angle_command) {
            return StatusCode::ERROR_DATA_INVALID;
        }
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
    uint64_t* authority,
    Statistics* before_receive) {
    if (timeout.count() < 0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::unique_lock<std::mutex> lock(mutex_, std::defer_lock);
    if (endpoint_role_ == EndpointRole::FCC_RECEIVER) {
        lock = lockForControl(mutex_, TimePoint::max());
        if (!lock.owns_lock()) {
            if (authority) *authority = 0U;
            return StatusCode::ERROR_TIMEOUT;
        }
    } else {
        lock.lock();
    }
    if (endpoint_role_ == EndpointRole::DIRECTOR_PUBLISHER) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    if (endpoint_role_ == EndpointRole::FCC_RECEIVER) {
        pollTransportLocked();
        expireRemoteAuthorityLocked(std::chrono::steady_clock::now());
    }
    // Sample silence for the current owner before a queued frame resets the clock.
    if (before_receive) *before_receive = statisticsLocked();
    // Bind each FCC read to the owner that supplied its queue.
    if (authority) {
        *authority = endpoint_role_ == EndpointRole::FCC_RECEIVER
            ? active_authority_.load(std::memory_order_acquire)
            : (initialized_ && mode_authority_owner_ ? authority_generation_ : 0U);
    }
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (endpoint_role_ == EndpointRole::FCC_RECEIVER &&
        remote_authority_generation_ == 0U) {
        return transport_disconnected_ ? StatusCode::ERROR_NOT_INITIALIZED
                                       : StatusCode::ERROR_ACCESS_DENIED;
    }
    if (authority && endpoint_role_ != EndpointRole::FCC_RECEIVER &&
        mode_authority_owner_ == nullptr) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }

    const auto has_message = [this]() {
        return queue_size_ != 0U || !initialized_;
    };
    if (endpoint_role_ == EndpointRole::LOCAL_QUEUE &&
        queue_size_ == 0U && timeout.count() > 0) {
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
    if (authority && (candidate.flags & FLAG_MODE_STATUS_VALID) == 0U) {
        recordValidationFailure(StatusCode::ERROR_INVALID_STATE);
        return StatusCode::ERROR_INVALID_STATE;
    }

    const StatusCode sequence_status = acceptSequence(candidate, use_latest);
    if (sequence_status != StatusCode::OK) {
        return sequence_status;
    }

    message = candidate;
    ++statistics_.received_messages;
    statistics_.last_received_sequence = last_received_sequence_;
    last_received_at_ = std::chrono::steady_clock::now();
    remote_silence_expired_ = false;
    if (endpoint_role_ == EndpointRole::FCC_RECEIVER) {
        active_authority_.store(remote_authority_generation_, std::memory_order_release);
        if (authority) *authority = remote_authority_generation_;
    }
    return StatusCode::OK;
}

StatusCode AFDMFCCCommandInterface::sendTransportFrame(
    uint32_t frame_type,
    const AFDMFCCCommandMessage* message,
    uint64_t authority,
    uint64_t bank_first_sequence,
    uint64_t bank_expiration_us,
    Degrees bank) {
    const bool director_frame = frame_type == WIRE_CLAIM || frame_type == WIRE_REVOKE ||
                                frame_type == WIRE_COMMAND;
    const bool fcc_frame = frame_type == WIRE_APPLIED_MODE_STATUS ||
                           frame_type == WIRE_APPLIED_MODE_INVALIDATION;
    if ((director_frame && endpoint_role_ != EndpointRole::DIRECTOR_PUBLISHER) ||
        (fcc_frame && endpoint_role_ != EndpointRole::FCC_RECEIVER) ||
        (!director_frame && !fcc_frame) || transport_descriptor_ < 0 ||
        transport_disconnected_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::array<uint8_t, WIRE_FRAME_SIZE> frame{};
    if (!encodeWireFrame(frame_type, authority, bank_first_sequence,
                         bank_expiration_us, bank, message, frame)) {
        return StatusCode::ERROR_DATA_INVALID;
    }

    int send_flags = MSG_DONTWAIT;
#ifdef MSG_NOSIGNAL
    send_flags |= MSG_NOSIGNAL;
#endif
    const ssize_t sent = send(transport_descriptor_, frame.data(), frame.size(), send_flags);
    if (sent == static_cast<ssize_t>(frame.size())) return StatusCode::OK;
    if (sent < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        return StatusCode::ERROR_QUEUE_FULL;
    }
    return StatusCode::ERROR_GENERAL;
}

void AFDMFCCCommandInterface::pollTransportLocked() {
    if (endpoint_role_ != EndpointRole::FCC_RECEIVER ||
        transport_descriptor_ < 0 || transport_disconnected_) {
        return;
    }

    for (std::size_t poll_index = 0U; poll_index < MAX_WIRE_POLL_BUDGET; ++poll_index) {
        WireFrame frame;
        const auto result = receiveWireFrame(transport_descriptor_, frame, statistics_);
        if (result == FrameRead::DISCONNECTED) markTransportDisconnectedLocked();
        if (result == FrameRead::REJECTED) continue;
        if (result != FrameRead::RECEIVED) return;

        if (frame.type == WIRE_CLAIM) {
            if (frame.authority == 0U ||
                frame.authority <= highest_remote_authority_generation_) {
                ++statistics_.unauthorized_transport_frames;
                ++statistics_.rejected_messages;
                ++statistics_.sequence_duplicate_events;
                continue;
            }
            highest_remote_authority_generation_ = frame.authority;
            remote_authority_generation_ = frame.authority;
            statistics_.revoked_authority_generation = 0U;
            active_authority_.store(frame.authority, std::memory_order_release);
            last_received_at_ = TimePoint{};
            remote_silence_expired_ = false;
            remote_emergency_bank_ = 0.0;
            remote_bank_first_sequence_ = 0U;
            remote_bank_expiry_ = TimePoint{};
            latest_transport_arrival_at_ = std::chrono::steady_clock::now();
            clearAppliedModeStatusLocked();
            applied_status_sequence_floor_ = 0U;
            discardQueuedMessages();
            continue;
        }

        if (frame.type == WIRE_REVOKE) {
            if (frame.authority == 0U ||
                frame.authority != remote_authority_generation_) {
                ++statistics_.unauthorized_transport_frames;
                ++statistics_.rejected_messages;
                continue;
            }
            statistics_.revoked_authority_generation = frame.authority;
            remote_authority_generation_ = 0U;
            active_authority_.store(0U, std::memory_order_release);
            remote_emergency_bank_ = 0.0;
            remote_bank_first_sequence_ = 0U;
            remote_bank_expiry_ = TimePoint{};
            latest_transport_arrival_at_ = TimePoint{};
            last_received_at_ = TimePoint{};
            remote_silence_expired_ = false;
            clearAppliedModeStatusLocked();
            applied_status_sequence_floor_ = 0U;
            discardQueuedMessages();
            continue;
        }

        if (frame.type != WIRE_COMMAND) {
            ++statistics_.unauthorized_transport_frames;
            ++statistics_.rejected_messages;
            continue;
        }

        if (frame.authority == 0U ||
            frame.authority != remote_authority_generation_ ||
            !std::isfinite(frame.bank) ||
            (frame.bank != 0.0 &&
             (frame.bank_first_sequence == 0U || frame.bank_expiration_us == 0U))) {
            ++statistics_.unauthorized_transport_frames;
            ++statistics_.rejected_messages;
            continue;
        }

        if ((frame.message.flags & FLAG_MODE_STATUS_VALID) == 0U) {
            ++statistics_.rejected_messages;
            recordValidationFailure(StatusCode::ERROR_INVALID_STATE);
            continue;
        }

        const StatusCode validation_status = validateMessage(
            frame.message, timePointToMicroseconds(std::chrono::steady_clock::now()), true);
        if (validation_status != StatusCode::OK) {
            ++statistics_.rejected_messages;
            recordValidationFailure(validation_status);
            continue;
        }

        const uint64_t now_us = timePointToMicroseconds(std::chrono::steady_clock::now());
        const uint64_t max_bank_age_us = static_cast<uint64_t>(
            config_.max_command_age.count()) * 1000U;
        if (frame.bank != 0.0 &&
            (frame.bank_expiration_us <= now_us ||
             frame.bank_expiration_us - now_us > max_bank_age_us)) {
            ++statistics_.stale_messages;
            ++statistics_.rejected_messages;
            continue;
        }

        uint64_t newest_queued_sequence = last_received_sequence_;
        if (queue_size_ != 0U) {
            newest_queued_sequence = messages_[
                (queue_head_ + queue_size_ - 1U) % messages_.size()].sequence_number;
        }
        if (frame.message.sequence_number <= newest_queued_sequence) {
            ++statistics_.sequence_duplicate_events;
            ++statistics_.rejected_messages;
            continue;
        }

        if (queue_size_ >= config_.queue_capacity) {
            ++statistics_.queue_full_events;
            ++statistics_.rejected_messages;
            markTransportDisconnectedLocked();
            return;
        }

        const TimePoint now = std::chrono::steady_clock::now();
        if (frame.bank_first_sequence != remote_bank_first_sequence_ ||
            frame.bank != remote_emergency_bank_) {
            remote_bank_first_sequence_ = frame.bank_first_sequence;
            remote_emergency_bank_ = frame.bank;
            remote_bank_expiry_ = frame.bank_expiration_us == 0U
                ? TimePoint{}
                : TimePoint(std::chrono::microseconds(frame.bank_expiration_us));
        } else if (frame.bank_expiration_us != 0U) {
            const TimePoint candidate_expiry = TimePoint(
                std::chrono::microseconds(frame.bank_expiration_us));
            if (remote_bank_expiry_ == TimePoint{} ||
                candidate_expiry < remote_bank_expiry_) {
                remote_bank_expiry_ = candidate_expiry;
            }
        }

        messages_[(queue_head_ + queue_size_) % messages_.size()] = frame.message;
        ++queue_size_;
        statistics_.queue_depth = queue_size_;
        latest_transport_arrival_at_ = now;
    }
}

void AFDMFCCCommandInterface::pollAppliedModeStatusLocked() {
    if (endpoint_role_ != EndpointRole::DIRECTOR_PUBLISHER ||
        transport_descriptor_ < 0 || transport_disconnected_) {
        return;
    }

    for (std::size_t poll_index = 0U; poll_index < MAX_WIRE_POLL_BUDGET; ++poll_index) {
        WireFrame frame;
        const auto result = receiveWireFrame(transport_descriptor_, frame, statistics_);
        if (result == FrameRead::DISCONNECTED) markTransportDisconnectedLocked();
        if (result == FrameRead::REJECTED) {
            clearAppliedModeStatusLocked();
            continue;
        }
        if (result != FrameRead::RECEIVED) return;
        if (frame.type != WIRE_APPLIED_MODE_STATUS &&
            frame.type != WIRE_APPLIED_MODE_INVALIDATION) {
            ++statistics_.unauthorized_transport_frames;
            ++statistics_.rejected_messages;
            continue;
        }
        if (frame.authority == 0U || frame.bank != 0.0 ||
            frame.bank_first_sequence != 0U || frame.bank_expiration_us != 0U ||
            !mode_authority_owner_ ||
            frame.authority != authority_generation_ ||
            active_authority_.load(std::memory_order_acquire) != frame.authority) {
            ++statistics_.unauthorized_transport_frames;
            ++statistics_.rejected_messages;
            continue;
        }

        if (frame.type == WIRE_APPLIED_MODE_STATUS) {
            const uint64_t now_us = timePointToMicroseconds(std::chrono::steady_clock::now());
            const StatusCode validation_status = validateAppliedModeStatusMessage(
                frame.message, frame.authority, now_us);
            if (validation_status != StatusCode::OK) {
                ++statistics_.rejected_messages;
                recordValidationFailure(validation_status);
                clearAppliedModeStatusLocked();
                continue;
            }
            if (frame.message.sequence_number > last_published_sequence_ ||
                frame.message.sequence_number <= applied_status_sequence_floor_ ||
                (latest_applied_mode_status_ &&
                 frame.message.timestamp_us < latest_applied_mode_status_->timestamp_us)) {
                ++statistics_.sequence_duplicate_events;
                ++statistics_.rejected_messages;
                continue;
            }
            acceptAppliedModeStatusLocked(appliedModeStatusFromMessage(
                frame.message, frame.authority));
            continue;
        }

        const AFDMFCCCommandMessage& message = frame.message;
        const uint64_t now_us = timePointToMicroseconds(std::chrono::steady_clock::now());
        const bool valid_invalidation =
            message.protocol_version == PROTOCOL_VERSION &&
            message.message_type == MESSAGE_TYPE_APPLIED_MODE_STATUS &&
            message.source_id == SOURCE_FCC && message.destination_id == DESTINATION_AFDM &&
            message.sequence_number != 0U && message.timestamp_us != 0U &&
            message.active_mode == static_cast<uint32_t>(AutopilotMode::NONE) &&
            message.active_vertical_mode == static_cast<uint32_t>(AutopilotMode::NONE) &&
            message.active_lateral_mode == static_cast<uint32_t>(AutopilotMode::NONE) &&
            message.armed_vertical_mode == static_cast<uint32_t>(AutopilotMode::NONE) &&
            message.armed_lateral_mode == static_cast<uint32_t>(AutopilotMode::NONE) &&
            !message.autothrottle_engaged && !message.mode_transition_in_progress &&
            message.flags == 0U && message.checksum == calculateChecksum(message) &&
            message.timestamp_us <= now_us &&
            message.sequence_number <= last_published_sequence_;
        if (!valid_invalidation) {
            clearAppliedModeStatusLocked();
            ++statistics_.rejected_messages;
            ++statistics_.invalid_messages;
            continue;
        }
        if (message.sequence_number < applied_status_sequence_floor_ ||
            (latest_applied_mode_status_ &&
             message.timestamp_us < latest_applied_mode_status_->timestamp_us)) {
            ++statistics_.sequence_duplicate_events;
            ++statistics_.rejected_messages;
            continue;
        }
        applied_status_sequence_floor_ = message.sequence_number;
        clearAppliedModeStatusLocked();
    }
}

void AFDMFCCCommandInterface::markTransportDisconnectedLocked() {
    if (!transport_disconnected_) {
        ++statistics_.transport_disconnects;
    }
    transport_disconnected_ = true;
    active_authority_.store(0U, std::memory_order_release);
    remote_authority_generation_ = 0U;
    remote_emergency_bank_ = 0.0;
    remote_bank_first_sequence_ = 0U;
    remote_bank_expiry_ = TimePoint{};
    latest_transport_arrival_at_ = TimePoint{};
    clearAppliedModeStatusLocked();
    discardQueuedMessages();
    if (transport_descriptor_ >= 0) {
        ::shutdown(transport_descriptor_, SHUT_RDWR);
        close(transport_descriptor_);
        transport_descriptor_ = -1;
    }
}

void AFDMFCCCommandInterface::expireRemoteAuthorityLocked(TimePoint now) {
    if (endpoint_role_ != EndpointRole::FCC_RECEIVER ||
        remote_authority_generation_ == 0U || remote_silence_expired_ ||
        (latest_transport_arrival_at_ == TimePoint{} && last_received_at_ == TimePoint{})) {
        return;
    }
    const TimePoint last_activity = latest_transport_arrival_at_ != TimePoint{}
        ? latest_transport_arrival_at_ : last_received_at_;
    if (now - last_activity < config_.max_receive_silence) return;

    const StatusCode invalidation_status = invalidateAppliedModeStatusLocked();
    if (invalidation_status != StatusCode::OK) ++statistics_.rejected_messages;
    active_authority_.store(0U, std::memory_order_release);
    remote_silence_expired_ = true;
    clearAppliedModeStatusLocked();
    remote_emergency_bank_ = 0.0;
    remote_bank_first_sequence_ = 0U;
    remote_bank_expiry_ = TimePoint{};
    discardQueuedMessages();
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
