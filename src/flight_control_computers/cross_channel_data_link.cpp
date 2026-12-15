#include "cross_channel_data_link.h"
#include "protection_command_arbiter.h"
#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <limits>
#include <poll.h>
#include <set>
#include <thread>
#include <utility>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>

namespace ap {

namespace {

constexpr uint32_t FRAME_MAGIC = 0x46434358U;
constexpr uint16_t FRAME_VERSION = 1U;
constexpr uint16_t FRAME_HEADER_SIZE = 32U;
constexpr size_t MAX_FRAME_PAYLOAD = 1200U;
constexpr size_t MAX_FRAME_SIZE = FRAME_HEADER_SIZE + MAX_FRAME_PAYLOAD;
constexpr size_t MAX_MESSAGES_PER_POLL = 32U;
constexpr size_t MAX_PEERS = 64U;
constexpr Milliseconds MAX_RECEIVE_TIMEOUT_MS = 1000.0;
std::atomic<uint32_t> next_message_id{1};

bool isIntegrityProbe(const CrossChannelMessage& message, uint8_t kind) {
    return message.header.message_type == CrossChannelMessageType::TEST_MESSAGE &&
        message.payload.size() == 5U && message.payload[0] == 0x46 &&
        message.payload[1] == 0x43 && message.payload[2] == 0x43 &&
        message.payload[3] == 0x54 && message.payload[4] == kind;
}

void appendU8(std::vector<uint8_t>& output, uint8_t value) {
    output.push_back(value);
}

void appendU16(std::vector<uint8_t>& output, uint16_t value) {
    output.push_back(static_cast<uint8_t>((value >> 8) & 0xffU));
    output.push_back(static_cast<uint8_t>(value & 0xffU));
}

void appendU32(std::vector<uint8_t>& output, uint32_t value) {
    for (int shift = 24; shift >= 0; shift -= 8) {
        output.push_back(static_cast<uint8_t>((value >> shift) & 0xffU));
    }
}

void appendU64(std::vector<uint8_t>& output, uint64_t value) {
    for (int shift = 56; shift >= 0; shift -= 8) {
        output.push_back(static_cast<uint8_t>((value >> shift) & 0xffU));
    }
}

void appendDouble(std::vector<uint8_t>& output, double value) {
    uint64_t bits = 0;
    static_assert(sizeof(bits) == sizeof(value), "Unsupported double representation");
    static_assert(std::numeric_limits<double>::is_iec559,
                  "Unsupported floating point representation");
    std::memcpy(&bits, &value, sizeof(bits));
    appendU64(output, bits);
}

class FrameReader {
public:
    FrameReader(const uint8_t* data, size_t size) : data_(data), size_(size) {}

    bool readU8(uint8_t& value) {
        if (offset_ + 1U > size_) return false;
        value = data_[offset_++];
        return true;
    }

    bool readU16(uint16_t& value) {
        if (offset_ + 2U > size_) return false;
        value = static_cast<uint16_t>(data_[offset_]) << 8;
        value |= static_cast<uint16_t>(data_[offset_ + 1U]);
        offset_ += 2U;
        return true;
    }

    bool readU32(uint32_t& value) {
        if (offset_ + 4U > size_) return false;
        value = 0;
        for (size_t index = 0; index < 4U; ++index) {
            value = (value << 8) | data_[offset_ + index];
        }
        offset_ += 4U;
        return true;
    }

    bool readU64(uint64_t& value) {
        if (offset_ + 8U > size_) return false;
        value = 0;
        for (size_t index = 0; index < 8U; ++index) {
            value = (value << 8) | data_[offset_ + index];
        }
        offset_ += 8U;
        return true;
    }

    bool readDouble(double& value) {
        uint64_t bits = 0;
        if (!readU64(bits)) return false;
        std::memcpy(&value, &bits, sizeof(value));
        return std::isfinite(value);
    }

    bool readBool(bool& value) {
        uint8_t encoded = 0;
        if (!readU8(encoded) || encoded > 1U) return false;
        value = encoded != 0;
        return true;
    }

    size_t offset() const { return offset_; }
    size_t remaining() const { return size_ - offset_; }

private:
    const uint8_t* data_;
    size_t size_;
    size_t offset_ = 0;
};

uint32_t crc32Bytes(const uint8_t* data, size_t size) {
    uint32_t crc = 0xffffffffU;
    for (size_t index = 0; index < size; ++index) {
        crc ^= data[index];
        for (int bit = 0; bit < 8; ++bit) {
            const uint32_t mask = 0U - (crc & 1U);
            crc = (crc >> 1) ^ (0xedb88320U & mask);
        }
    }
    return ~crc;
}

uint32_t nextMessageId() {
    uint32_t value = 0;
    while (value == 0U) {
        value = next_message_id.fetch_add(1, std::memory_order_relaxed);
    }
    return value;
}

uint32_t calculateMessageCrc(const CrossChannelMessage& message) {
    std::vector<uint8_t> bytes;
    bytes.reserve(24U + message.payload.size());
    appendU32(bytes, message.header.message_id);
    appendU32(bytes, message.header.source_channel);
    appendU32(bytes, message.header.destination_channel);
    appendU32(bytes, static_cast<uint32_t>(message.header.message_type));
    appendU32(bytes, static_cast<uint32_t>(message.header.priority));
    appendU32(bytes, message.header.payload_size);
    appendU32(bytes, message.header.sequence_number);
    bytes.insert(bytes.end(), message.payload.begin(), message.payload.end());
    return crc32Bytes(bytes.data(), bytes.size());
}

bool validMessageHeader(const CrossChannelMessage& message) {
    return message.header.message_id != 0U &&
        message.header.source_channel != message.header.destination_channel &&
        static_cast<uint32_t>(message.header.message_type) <=
            static_cast<uint32_t>(CrossChannelMessageType::TEST_MESSAGE) &&
        static_cast<uint32_t>(message.header.priority) <=
            static_cast<uint32_t>(MessagePriority::LOW) &&
        message.header.sequence_number != 0U &&
        message.payload.size() <= MAX_FRAME_PAYLOAD &&
        message.header.payload_size == message.payload.size();
}

bool encodeMessage(const CrossChannelMessage& message,
                   std::vector<uint8_t>& frame) {
    if (!validMessageHeader(message)) return false;
    frame.clear();
    frame.reserve(FRAME_HEADER_SIZE + message.payload.size());
    appendU32(frame, FRAME_MAGIC);
    appendU16(frame, FRAME_VERSION);
    appendU16(frame, FRAME_HEADER_SIZE);
    appendU32(frame, message.header.message_id);
    appendU32(frame, message.header.source_channel);
    appendU32(frame, message.header.destination_channel);
    appendU8(frame, static_cast<uint8_t>(message.header.message_type));
    appendU8(frame, static_cast<uint8_t>(message.header.priority));
    appendU16(frame, static_cast<uint16_t>(message.payload.size()));
    appendU32(frame, message.header.sequence_number);
    appendU32(frame, message.header.crc32);
    frame.insert(frame.end(), message.payload.begin(), message.payload.end());
    return frame.size() <= MAX_FRAME_SIZE;
}

bool decodeMessage(const uint8_t* frame, size_t frame_size,
                   CrossChannelMessage& message) {
    if (frame == nullptr || frame_size < FRAME_HEADER_SIZE ||
        frame_size > MAX_FRAME_SIZE) return false;

    FrameReader reader(frame, frame_size);
    uint32_t magic = 0;
    uint16_t version = 0;
    uint16_t header_size = 0;
    uint32_t message_id = 0;
    uint32_t source = 0;
    uint32_t destination = 0;
    uint8_t type = 0;
    uint8_t priority = 0;
    uint16_t payload_size = 0;
    uint32_t sequence = 0;
    uint32_t crc = 0;
    if (!reader.readU32(magic) || !reader.readU16(version) ||
        !reader.readU16(header_size) || !reader.readU32(message_id) ||
        !reader.readU32(source) || !reader.readU32(destination) ||
        !reader.readU8(type) || !reader.readU8(priority) ||
        !reader.readU16(payload_size) || !reader.readU32(sequence) ||
        !reader.readU32(crc)) return false;

    if (magic != FRAME_MAGIC || version != FRAME_VERSION ||
        header_size != FRAME_HEADER_SIZE || payload_size > MAX_FRAME_PAYLOAD ||
        reader.offset() != FRAME_HEADER_SIZE ||
        frame_size != FRAME_HEADER_SIZE + payload_size ||
        type > static_cast<uint8_t>(CrossChannelMessageType::TEST_MESSAGE) ||
        priority > static_cast<uint8_t>(MessagePriority::LOW)) return false;

    message = CrossChannelMessage{};
    message.header.message_id = message_id;
    message.header.source_channel = source;
    message.header.destination_channel = destination;
    message.header.message_type = static_cast<CrossChannelMessageType>(type);
    message.header.priority = static_cast<MessagePriority>(priority);
    message.header.payload_size = payload_size;
    message.header.sequence_number = sequence;
    message.header.crc32 = crc;
    message.header.timestamp = std::chrono::steady_clock::now();
    message.payload.assign(frame + FRAME_HEADER_SIZE, frame + frame_size);
    return validMessageHeader(message) && calculateMessageCrc(message) == crc;
}

bool parseIPv4(const std::string& address, uint16_t port, sockaddr_in& endpoint) {
    if (address.empty() || port == 0) return false;
    endpoint = sockaddr_in{};
    endpoint.sin_family = AF_INET;
    endpoint.sin_port = htons(port);
    return inet_pton(AF_INET, address.c_str(), &endpoint.sin_addr) == 1;
}

bool sameEndpoint(const sockaddr_in& first, const sockaddr_in& second) {
    return first.sin_family == second.sin_family &&
        first.sin_port == second.sin_port &&
        first.sin_addr.s_addr == second.sin_addr.s_addr;
}

bool setNoSignal(int descriptor) {
#ifdef SO_NOSIGPIPE
    int enabled = 1;
    return setsockopt(descriptor, SOL_SOCKET, SO_NOSIGPIPE,
                      &enabled, sizeof(enabled)) == 0;
#else
    (void)descriptor;
    return true;
#endif
}

ssize_t sendWithoutSignal(int descriptor, const void* data, size_t size) {
#ifdef MSG_NOSIGNAL
    return send(descriptor, data, size, MSG_DONTWAIT | MSG_NOSIGNAL);
#else
    return send(descriptor, data, size, MSG_DONTWAIT);
#endif
}

bool sequenceIsNewer(uint32_t candidate, uint32_t previous) {
    return static_cast<int32_t>(candidate - previous) > 0;
}

void recordPeerError(std::map<int, LinkQualityMetrics>& metrics, int source) {
    if (source >= 0) ++metrics[source].errors_detected;
}

}

struct CrossChannelDataLink::TransportState {
    struct Peer {
        CrossChannelPeerEndpoint endpoint;
        sockaddr_in udp_endpoint{};
        int descriptor = -1;
        bool owns_descriptor = false;
        bool has_received_sequence = false;
        uint32_t last_received_sequence = 0;
        bool has_received_input_sequence = false;
        uint64_t last_received_input_sequence = 0;
        std::chrono::steady_clock::time_point last_valid_receive{};
        bool faulted = false;
    };

    int udp_descriptor = -1;
    std::map<int, Peer> peers;
};

CrossChannelDataLink::CrossChannelDataLink(
    int channel_id, const CrossChannelLinkConfig& config)
    : channel_id_(channel_id)
    , config_(config)
    , transport_state_(std::make_unique<TransportState>())
    , sequence_number_(1)
    , running_(false)
    , encryption_enabled_(config.enable_encryption) {
}

CrossChannelDataLink::~CrossChannelDataLink() {
    running_.store(false, std::memory_order_release);
    std::lock_guard<std::mutex> receive_lock(transport_receive_mutex_);
    std::lock_guard<std::mutex> send_lock(transport_send_mutex_);
    std::lock_guard<std::mutex> topology_lock(topology_mutex_);
    if (transport_state_) {
        for (auto& item : transport_state_->peers) {
            if (item.second.owns_descriptor && item.second.descriptor >= 0) {
                close(item.second.descriptor);
            }
        }
        if (transport_state_->udp_descriptor >= 0) {
            close(transport_state_->udp_descriptor);
        }
    }
}

StatusCode CrossChannelDataLink::initialize() {
    if (channel_id_ < 0 || config_.incoming_queue_capacity == 0 ||
        config_.incoming_queue_capacity > 1024 ||
        !std::isfinite(config_.timeout_ms) || config_.timeout_ms < 0.0 ||
        !std::isfinite(config_.peer_health_timeout_ms) ||
        config_.peer_health_timeout_ms <= 0.0 ||
        config_.peer_health_timeout_ms > MAX_RECEIVE_TIMEOUT_MS ||
        config_.peer_endpoints.size() > MAX_PEERS) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (running_) return StatusCode::ALREADY_INITIALIZED;

    std::set<int> endpoint_ids;
    if (config_.transport != CrossChannelTransport::SIMULATION_SOCKETPAIR) {
        if (config_.peer_endpoints.empty()) return StatusCode::ERROR_INVALID_PARAMETER;
        std::set<int> connected_descriptors;
        for (const auto& endpoint : config_.peer_endpoints) {
            if (endpoint.channel_id < 0 || endpoint.channel_id == channel_id_ ||
                !endpoint_ids.insert(endpoint.channel_id).second) {
                return StatusCode::ERROR_INVALID_PARAMETER;
            }
            if (config_.transport == CrossChannelTransport::UDP_DATAGRAM) {
                sockaddr_in parsed{};
                if (!parseIPv4(endpoint.address, endpoint.port, parsed) ||
                    endpoint.connected_datagram_fd >= 0) {
                    return StatusCode::ERROR_INVALID_PARAMETER;
                }
            } else if (config_.transport == CrossChannelTransport::CONNECTED_DATAGRAM) {
                if (endpoint.connected_datagram_fd < 0 ||
                    !connected_descriptors.insert(
                        endpoint.connected_datagram_fd).second) {
                    return StatusCode::ERROR_INVALID_PARAMETER;
                }
            } else {
                return StatusCode::ERROR_INVALID_PARAMETER;
            }
        }
    } else if (!config_.peer_endpoints.empty() || config_.bind_port != 0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (config_.transport == CrossChannelTransport::UDP_DATAGRAM) {
        sockaddr_in local_endpoint{};
        if (!parseIPv4(config_.bind_address, config_.bind_port, local_endpoint)) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
        const int descriptor = socket(AF_INET, SOCK_DGRAM, 0);
        if (descriptor < 0) return StatusCode::ERROR_HARDWARE_FAILURE;
        if (bind(descriptor, reinterpret_cast<const sockaddr*>(&local_endpoint),
                 sizeof(local_endpoint)) != 0) {
            close(descriptor);
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        transport_state_->udp_descriptor = descriptor;
    }

    running_.store(true, std::memory_order_release);
    return StatusCode::SUCCESS;
}

StatusCode CrossChannelDataLink::connect(int remote_channel_id) {
    if (!running_) return StatusCode::ERROR_NOT_INITIALIZED;
    if (remote_channel_id < 0 || remote_channel_id == channel_id_) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (config_.transport == CrossChannelTransport::SIMULATION_SOCKETPAIR) {
        return StatusCode::ERROR_NOT_SUPPORTED;
    }

    std::lock_guard<std::mutex> send_lock(transport_send_mutex_);
    std::lock_guard<std::mutex> topology_lock(topology_mutex_);
    if (transport_state_->peers.find(remote_channel_id) != transport_state_->peers.end()) {
        return std::find(connected_channels_.begin(), connected_channels_.end(),
                         remote_channel_id) != connected_channels_.end()
            ? StatusCode::SUCCESS : StatusCode::ERROR_INVALID_STATE;
    }
    if (transport_state_->peers.size() >= MAX_PEERS) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    auto endpoint = std::find_if(config_.peer_endpoints.begin(), config_.peer_endpoints.end(),
        [remote_channel_id](const CrossChannelPeerEndpoint& candidate) {
            return candidate.channel_id == remote_channel_id;
        });
    if (endpoint == config_.peer_endpoints.end()) return StatusCode::ERROR_NOT_FOUND;

    TransportState::Peer peer;
    peer.endpoint = *endpoint;
    if (config_.transport == CrossChannelTransport::UDP_DATAGRAM &&
        !parseIPv4(endpoint->address, endpoint->port, peer.udp_endpoint)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (config_.transport == CrossChannelTransport::CONNECTED_DATAGRAM) {
        int socket_type = 0;
        socklen_t option_size = sizeof(socket_type);
        sockaddr_storage peer_address{};
        socklen_t peer_address_size = sizeof(peer_address);
        if (getsockopt(endpoint->connected_datagram_fd, SOL_SOCKET, SO_TYPE,
                       &socket_type, &option_size) != 0 ||
            socket_type != SOCK_DGRAM ||
            getpeername(endpoint->connected_datagram_fd,
                        reinterpret_cast<sockaddr*>(&peer_address),
                        &peer_address_size) != 0) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
        const int duplicate = dup(endpoint->connected_datagram_fd);
        if (duplicate < 0 || !setNoSignal(duplicate)) {
            if (duplicate >= 0) close(duplicate);
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        peer.descriptor = duplicate;
        peer.owns_descriptor = true;
    }

    transport_state_->peers.emplace(remote_channel_id, std::move(peer));
    connected_channels_.push_back(remote_channel_id);
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        link_metrics_.try_emplace(remote_channel_id, LinkQualityMetrics{});
    }
    return StatusCode::SUCCESS;
}

StatusCode CrossChannelDataLink::connectSimulationPeer(
    CrossChannelDataLink& remote_link) {
    if (&remote_link == this || channel_id_ == remote_link.channel_id_ ||
        !running_ || !remote_link.running_) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (config_.transport != CrossChannelTransport::SIMULATION_SOCKETPAIR ||
        remote_link.config_.transport != CrossChannelTransport::SIMULATION_SOCKETPAIR) {
        return StatusCode::ERROR_NOT_SUPPORTED;
    }

    std::scoped_lock send_lock(transport_send_mutex_, remote_link.transport_send_mutex_);
    std::scoped_lock topology_lock(topology_mutex_, remote_link.topology_mutex_);
    if (transport_state_->peers.count(remote_link.channel_id_) != 0U ||
        remote_link.transport_state_->peers.count(channel_id_) != 0U) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }
    if (transport_state_->peers.size() >= MAX_PEERS ||
        remote_link.transport_state_->peers.size() >= MAX_PEERS) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    int descriptors[2] = {-1, -1};
    if (socketpair(AF_UNIX, SOCK_DGRAM, 0, descriptors) != 0) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    if (!setNoSignal(descriptors[0]) || !setNoSignal(descriptors[1])) {
        close(descriptors[0]);
        close(descriptors[1]);
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    TransportState::Peer local_peer;
    local_peer.endpoint.channel_id = remote_link.channel_id_;
    local_peer.descriptor = descriptors[0];
    local_peer.owns_descriptor = true;
    TransportState::Peer remote_peer;
    remote_peer.endpoint.channel_id = channel_id_;
    remote_peer.descriptor = descriptors[1];
    remote_peer.owns_descriptor = true;
    transport_state_->peers.emplace(remote_link.channel_id_, std::move(local_peer));
    remote_link.transport_state_->peers.emplace(channel_id_, std::move(remote_peer));
    connected_channels_.push_back(remote_link.channel_id_);
    remote_link.connected_channels_.push_back(channel_id_);
    {
        std::scoped_lock metrics_lock(metrics_mutex_, remote_link.metrics_mutex_);
        link_metrics_.try_emplace(remote_link.channel_id_, LinkQualityMetrics{});
        remote_link.link_metrics_.try_emplace(channel_id_, LinkQualityMetrics{});
    }
    return StatusCode::SUCCESS;
}

StatusCode CrossChannelDataLink::disconnect(int remote_channel_id) {
    std::lock_guard<std::mutex> receive_lock(transport_receive_mutex_);
    std::lock_guard<std::mutex> send_lock(transport_send_mutex_);
    {
        std::lock_guard<std::mutex> topology_lock(topology_mutex_);
        auto peer = transport_state_->peers.find(remote_channel_id);
        if (peer == transport_state_->peers.end()) return StatusCode::ERROR_NOT_FOUND;
        if (peer->second.owns_descriptor && peer->second.descriptor >= 0) {
            close(peer->second.descriptor);
        }
        transport_state_->peers.erase(peer);
        connected_channels_.erase(
            std::remove(connected_channels_.begin(), connected_channels_.end(), remote_channel_id),
            connected_channels_.end());
    }
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        link_metrics_.erase(remote_channel_id);
    }
    {
        std::lock_guard<std::mutex> queue_lock(queue_mutex_);
        std::queue<CrossChannelMessage> retained;
        while (!incoming_queue_.empty()) {
            CrossChannelMessage queued = std::move(incoming_queue_.front());
            incoming_queue_.pop();
            if (static_cast<int>(queued.header.source_channel) != remote_channel_id) {
                retained.push(std::move(queued));
            }
        }
        incoming_queue_ = std::move(retained);
    }
    return StatusCode::SUCCESS;
}

StatusCode CrossChannelDataLink::sendCrossChannelData(
    const CrossChannelData& data, int destination_channel, MessagePriority priority) {
    if (destination_channel < 0 || destination_channel == channel_id_) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (!peerIsConfigured(destination_channel)) return StatusCode::ERROR_NOT_FOUND;

    CrossChannelMessage message;
    message.header.message_id = nextMessageId();
    message.header.source_channel = static_cast<uint32_t>(channel_id_);
    message.header.destination_channel = static_cast<uint32_t>(destination_channel);
    message.header.message_type = CrossChannelMessageType::CONTROL_COMMANDS;
    message.header.priority = priority;
    message.header.sequence_number = sequence_number_.fetch_add(1, std::memory_order_relaxed);
    message.header.timestamp = std::chrono::steady_clock::now();
    message.payload = serializeCrossChannelData(data);
    if (encryption_enabled_) {
        message.payload = encryptPayload(message.payload);
    }
    message.header.payload_size = static_cast<uint32_t>(message.payload.size());
    message.header.crc32 = calculateCRC32(message);
    return sendMessage(message);
}

StatusCode CrossChannelDataLink::receiveCrossChannelData(
    int source_channel, CrossChannelData& data, Milliseconds timeout_ms) {
    if (!running_) return StatusCode::ERROR_NOT_INITIALIZED;
    if (source_channel < -1 || source_channel == channel_id_ ||
        !std::isfinite(timeout_ms)) return StatusCode::ERROR_INVALID_PARAMETER;

    const Milliseconds bounded_timeout = std::clamp(
        timeout_ms, 0.0, MAX_RECEIVE_TIMEOUT_MS);
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double, std::milli>(bounded_timeout));
    do {
        receiveTransportMessages(MAX_MESSAGES_PER_POLL);
        CrossChannelMessage selected;
        bool found = false;
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            std::queue<CrossChannelMessage> remaining;
            while (!incoming_queue_.empty()) {
                CrossChannelMessage message = std::move(incoming_queue_.front());
                incoming_queue_.pop();
                const bool source_matches = source_channel < 0 ||
                    static_cast<int>(message.header.source_channel) == source_channel;
                if (!found && source_matches &&
                    message.header.message_type == CrossChannelMessageType::CONTROL_COMMANDS) {
                    selected = std::move(message);
                    found = true;
                } else if (found && source_matches &&
                           message.header.message_type ==
                               CrossChannelMessageType::CONTROL_COMMANDS) {
                    const bool newer = source_channel >= 0
                        ? sequenceIsNewer(message.header.sequence_number,
                                          selected.header.sequence_number)
                        : message.header.timestamp > selected.header.timestamp;
                    if (newer) selected = std::move(message);
                } else {
                    remaining.push(std::move(message));
                }
            }
            incoming_queue_ = std::move(remaining);
        }
        if (found) {
            if (encryption_enabled_) selected.payload = decryptPayload(selected.payload);
            if (!deserializeCrossChannelData(selected.payload, data)) {
                std::lock_guard<std::mutex> lock(metrics_mutex_);
                recordPeerError(link_metrics_, static_cast<int>(selected.header.source_channel));
                return StatusCode::ERROR_INVALID_STATE;
            }
            return StatusCode::SUCCESS;
        }
        if (bounded_timeout == 0.0 || std::chrono::steady_clock::now() >= deadline) {
            return StatusCode::ERROR_TIMEOUT;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } while (std::chrono::steady_clock::now() < deadline);

    return StatusCode::ERROR_TIMEOUT;
}

StatusCode CrossChannelDataLink::receiveForVote(
    int source_channel, uint64_t input_sequence, TimePoint deadline, CrossChannelData& data) {
    if (source_channel < 0 || input_sequence == 0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    deadline = std::min(deadline, std::chrono::steady_clock::now() +
        std::chrono::milliseconds(static_cast<int>(MAX_RECEIVE_TIMEOUT_MS)));
    while (std::chrono::steady_clock::now() < deadline) {
        CrossChannelData candidate;
        const auto result = receiveCrossChannelData(source_channel, candidate, 0.0);
        if (result == StatusCode::SUCCESS) {
            if (candidate.input_sequence == input_sequence) {
                if (std::chrono::steady_clock::now() >= deadline) {
                    return StatusCode::ERROR_TIMEOUT;
                }
                data = candidate;
                return StatusCode::SUCCESS;
            }
            if (candidate.input_sequence > input_sequence) {
                return StatusCode::ERROR_INVALID_STATE;
            }
        } else if (result != StatusCode::ERROR_TIMEOUT) {
            return result;
        }

        // A late frame from the previous cycle cannot satisfy this vote.
        // Keep the descriptor alive while waiting for the current frame.
        std::lock_guard<std::mutex> receive_lock(transport_receive_mutex_);
        pollfd descriptor{-1, POLLIN, 0};
        {
            std::lock_guard<std::mutex> topology_lock(topology_mutex_);
            const auto peer = transport_state_->peers.find(source_channel);
            if (peer == transport_state_->peers.end() || peer->second.faulted) {
                return StatusCode::ERROR_NOT_FOUND;
            }
            descriptor.fd = config_.transport == CrossChannelTransport::UDP_DATAGRAM
                ? transport_state_->udp_descriptor : peer->second.descriptor;
        }
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now());
        if (remaining.count() <= 0) return StatusCode::ERROR_TIMEOUT;
        const int ready = ::poll(&descriptor, 1, 1);
        if (ready < 0 && errno == EINTR) continue;
        if (ready < 0 || (ready > 0 && !(descriptor.revents & POLLIN))) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
    }
    return StatusCode::ERROR_TIMEOUT;
}

StatusCode CrossChannelDataLink::sendMessage(const CrossChannelMessage& message) {
    if (!running_) return StatusCode::ERROR_NOT_INITIALIZED;
    const int destination = static_cast<int>(message.header.destination_channel);
    if (destination < 0 || destination == channel_id_ || !peerIsConfigured(destination)) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    CrossChannelMessage outbound = message;
    outbound.header.source_channel = static_cast<uint32_t>(channel_id_);
    outbound.header.payload_size = static_cast<uint32_t>(outbound.payload.size());
    if (outbound.header.message_id == 0) {
        outbound.header.message_id = nextMessageId();
    }
    if (outbound.header.sequence_number == 0) {
        outbound.header.sequence_number = sequence_number_.fetch_add(1, std::memory_order_relaxed);
    }
    if (outbound.header.timestamp == std::chrono::steady_clock::time_point{}) {
        outbound.header.timestamp = std::chrono::steady_clock::now();
    }
    if (outbound.payload.size() > MAX_FRAME_PAYLOAD ||
        static_cast<uint32_t>(outbound.header.message_type) >
            static_cast<uint32_t>(CrossChannelMessageType::TEST_MESSAGE) ||
        static_cast<uint32_t>(outbound.header.priority) >
            static_cast<uint32_t>(MessagePriority::LOW)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    outbound.header.crc32 = calculateCRC32(outbound);
    std::vector<uint8_t> frame;
    if (!encodeMessage(outbound, frame)) return StatusCode::ERROR_INVALID_PARAMETER;

    std::lock_guard<std::mutex> send_lock(transport_send_mutex_);
    ssize_t sent = -1;
    int saved_errno = 0;
    {
        std::lock_guard<std::mutex> topology_lock(topology_mutex_);
        auto peer = transport_state_->peers.find(destination);
        if (peer == transport_state_->peers.end()) return StatusCode::ERROR_NOT_FOUND;
        if (peer->second.faulted) return StatusCode::ERROR_HARDWARE_FAILURE;
        if (config_.transport == CrossChannelTransport::UDP_DATAGRAM) {
            sent = sendto(transport_state_->udp_descriptor, frame.data(), frame.size(),
                          MSG_DONTWAIT,
                          reinterpret_cast<const sockaddr*>(&peer->second.udp_endpoint),
                          sizeof(peer->second.udp_endpoint));
        } else {
            sent = sendWithoutSignal(peer->second.descriptor, frame.data(), frame.size());
        }
        saved_errno = errno;
        if (sent < 0 || static_cast<size_t>(sent) != frame.size()) {
            peer->second.faulted = saved_errno != EAGAIN && saved_errno != EWOULDBLOCK &&
                saved_errno != EINTR;
        }
    }
    if (sent < 0 || static_cast<size_t>(sent) != frame.size()) {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        recordPeerError(link_metrics_, destination);
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
    ++link_metrics_[destination].messages_sent;
    return StatusCode::SUCCESS;
}

StatusCode CrossChannelDataLink::receiveMessage(
    CrossChannelMessage& message, Milliseconds timeout_ms) {
    if (!running_) return StatusCode::ERROR_NOT_INITIALIZED;
    if (!std::isfinite(timeout_ms)) return StatusCode::ERROR_INVALID_PARAMETER;
    const Milliseconds bounded_timeout = std::clamp(
        timeout_ms, 0.0, MAX_RECEIVE_TIMEOUT_MS);
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double, std::milli>(bounded_timeout));
    do {
        receiveTransportMessages(MAX_MESSAGES_PER_POLL);
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            if (!incoming_queue_.empty()) {
                message = std::move(incoming_queue_.front());
                incoming_queue_.pop();
                return StatusCode::SUCCESS;
            }
        }
        if (bounded_timeout == 0.0 || std::chrono::steady_clock::now() >= deadline) {
            return StatusCode::ERROR_TIMEOUT;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } while (std::chrono::steady_clock::now() < deadline);
    return StatusCode::ERROR_TIMEOUT;
}

StatusCode CrossChannelDataLink::broadcast(const CrossChannelMessage& message) {
    const auto connected = getConnectedChannels();
    if (connected.empty()) return StatusCode::ERROR_NOT_FOUND;
    StatusCode aggregate_status = StatusCode::SUCCESS;
    for (const int remote_channel_id : connected) {
        CrossChannelMessage copy = message;
        copy.header.destination_channel = static_cast<uint32_t>(remote_channel_id);
        const StatusCode status = sendMessage(copy);
        if (status != StatusCode::SUCCESS) aggregate_status = status;
    }
    return aggregate_status;
}

LinkQualityMetrics CrossChannelDataLink::getLinkQuality(int remote_channel_id) const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    auto it = link_metrics_.find(remote_channel_id);
    return it == link_metrics_.end() ? LinkQualityMetrics{} : it->second;
}

bool CrossChannelDataLink::isLinkHealthy(int remote_channel_id) const {
    if (!running_) return false;
    std::lock_guard<std::mutex> lock(topology_mutex_);
    auto peer = transport_state_->peers.find(remote_channel_id);
    if (peer == transport_state_->peers.end() || peer->second.faulted ||
        peer->second.last_valid_receive == std::chrono::steady_clock::time_point{}) {
        return false;
    }
    const auto age = std::chrono::steady_clock::now() - peer->second.last_valid_receive;
    return age <= std::chrono::duration<double, std::milli>(config_.peer_health_timeout_ms);
}

std::vector<int> CrossChannelDataLink::getConnectedChannels() const {
    std::lock_guard<std::mutex> lock(topology_mutex_);
    return connected_channels_;
}

void CrossChannelDataLink::enableRedundancy(bool enable) {
    config_.enable_redundant_paths = enable;
}

StatusCode CrossChannelDataLink::setEncryptionKey(const std::vector<uint8_t>& key) {
    std::lock_guard<std::mutex> lock(encryption_mutex_);
    if (key.empty()) {
        encryption_key_.clear();
        return StatusCode::SUCCESS;
    }
    encryption_key_ = key;
    return StatusCode::SUCCESS;
}

bool CrossChannelDataLink::runIntegrityTest(int remote_channel_id) {
    return probePeer(remote_channel_id, [] {});
}

bool CrossChannelDataLink::runIntegrityTest(CrossChannelDataLink& peer) {
    // Before the scheduler starts, the test must service both socket endpoints.
    return probePeer(peer.channel_id_, [&peer] {
        peer.receiveTransportMessages(MAX_MESSAGES_PER_POLL);
    });
}

template<class ServicePeer>
bool CrossChannelDataLink::probePeer(int remote_channel_id, const ServicePeer& service_peer) {
    if (!peerIsConfigured(remote_channel_id)) return false;
    const uint32_t challenge_id = nextMessageId();
    CrossChannelMessage message;
    message.header.message_id = challenge_id;
    message.header.source_channel = static_cast<uint32_t>(channel_id_);
    message.header.destination_channel = static_cast<uint32_t>(remote_channel_id);
    message.header.message_type = CrossChannelMessageType::TEST_MESSAGE;
    message.header.priority = MessagePriority::CRITICAL;
    message.header.sequence_number = sequence_number_.fetch_add(1, std::memory_order_relaxed);
    message.header.timestamp = std::chrono::steady_clock::now();
    message.payload = {0x46, 0x43, 0x43, 0x54, 0x01};
    if (sendMessage(message) != StatusCode::SUCCESS) return false;

    const Milliseconds timeout = config_.timeout_ms > 0.0
        ? std::min(config_.timeout_ms, MAX_RECEIVE_TIMEOUT_MS)
        : 50.0;
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double, std::milli>(timeout));
    do {
        service_peer();
        receiveTransportMessages(MAX_MESSAGES_PER_POLL);
        bool acknowledged = false;
        {
            std::lock_guard<std::mutex> queue_lock(queue_mutex_);
            std::queue<CrossChannelMessage> retained;
            while (!incoming_queue_.empty()) {
                CrossChannelMessage queued = std::move(incoming_queue_.front());
                incoming_queue_.pop();
                const bool match =
                    isIntegrityProbe(queued, 0x02) &&
                    queued.header.source_channel == static_cast<uint32_t>(remote_channel_id) &&
                    queued.header.message_id == challenge_id;
                if (match) {
                    acknowledged = true;
                } else {
                    retained.push(std::move(queued));
                }
            }
            incoming_queue_ = std::move(retained);
        }
        if (acknowledged) return true;
        if (std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
}

size_t CrossChannelDataLink::getMessageQueueSize() const {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    return incoming_queue_.size();
}

void CrossChannelDataLink::clearMessageQueue() {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    incoming_queue_ = std::queue<CrossChannelMessage>{};
}

bool CrossChannelDataLink::enqueueIncomingMessage(
    const CrossChannelMessage& message, int transport_source_channel) {
    if (!running_ || transport_source_channel < 0 ||
        message.header.source_channel != static_cast<uint32_t>(transport_source_channel) ||
        message.header.destination_channel != static_cast<uint32_t>(channel_id_) ||
        !validMessageHeader(message) ||
        calculateCRC32(message) != message.header.crc32) {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        recordPeerError(link_metrics_, transport_source_channel);
        return false;
    }

    bool payload_valid = true;
    bool carries_control_data = false;
    uint64_t input_sequence = 0;
    if (message.header.message_type == CrossChannelMessageType::CONTROL_COMMANDS) {
        std::vector<uint8_t> payload = message.payload;
        if (encryption_enabled_) payload = decryptPayload(payload);
        CrossChannelData decoded;
        payload_valid = deserializeCrossChannelData(payload, decoded);
        if (payload_valid) {
            carries_control_data = true;
            input_sequence = decoded.input_sequence;
        }
    }
    if (!payload_valid) {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        recordPeerError(link_metrics_, transport_source_channel);
        return false;
    }

    {
        std::lock_guard<std::mutex> topology_lock(topology_mutex_);
        auto peer = transport_state_->peers.find(transport_source_channel);
        if (peer == transport_state_->peers.end() || peer->second.faulted) {
            std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
            recordPeerError(link_metrics_, transport_source_channel);
            return false;
        }
        if (peer->second.has_received_sequence &&
            !sequenceIsNewer(message.header.sequence_number,
                             peer->second.last_received_sequence)) {
            std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
            recordPeerError(link_metrics_, transport_source_channel);
            return false;
        }
        if (carries_control_data && peer->second.has_received_input_sequence &&
            input_sequence <= peer->second.last_received_input_sequence) {
            std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
            recordPeerError(link_metrics_, transport_source_channel);
            return false;
        }
        peer->second.has_received_sequence = true;
        peer->second.last_received_sequence = message.header.sequence_number;
        if (carries_control_data) {
            peer->second.has_received_input_sequence = true;
            peer->second.last_received_input_sequence = input_sequence;
        }
        peer->second.last_valid_receive = std::chrono::steady_clock::now();
    }

    if (!isIntegrityProbe(message, 0x01)) {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (incoming_queue_.size() >= config_.incoming_queue_capacity) {
            incoming_queue_.pop();
            std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
            recordPeerError(link_metrics_, transport_source_channel);
        }
        incoming_queue_.push(message);
    }
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        ++link_metrics_[transport_source_channel].messages_received;
    }
    return true;
}

size_t CrossChannelDataLink::receiveTransportMessages(size_t maximum_messages) {
    if (!running_ || maximum_messages == 0) return 0;
    maximum_messages = std::min(maximum_messages, MAX_MESSAGES_PER_POLL);
    std::lock_guard<std::mutex> receive_lock(transport_receive_mutex_);
    std::array<uint8_t, MAX_FRAME_SIZE + 1U> frame{};
    size_t received_count = 0;

    const auto process_packet = [this, &received_count](const uint8_t* bytes,
            size_t byte_count, int source_channel) {
        ++received_count;
        CrossChannelMessage message;
        if (!decodeMessage(bytes, byte_count, message) ||
            message.header.source_channel != static_cast<uint32_t>(source_channel) ||
            message.header.destination_channel != static_cast<uint32_t>(channel_id_)) {
            std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
            recordPeerError(link_metrics_, source_channel);
            return;
        }
        if (enqueueIncomingMessage(message, source_channel) && isIntegrityProbe(message, 0x01)) {
            CrossChannelMessage response;
            response.header.message_id = message.header.message_id;
            response.header.source_channel = static_cast<uint32_t>(channel_id_);
            response.header.destination_channel = message.header.source_channel;
            response.header.message_type = CrossChannelMessageType::TEST_MESSAGE;
            response.header.priority = MessagePriority::CRITICAL;
            response.header.sequence_number =
                sequence_number_.fetch_add(1, std::memory_order_relaxed);
            response.header.timestamp = std::chrono::steady_clock::now();
            response.payload = message.payload;
            response.payload[4] = 0x02;
            sendMessage(response);
        }
    };

    if (transport_state_->udp_descriptor >= 0) {
        for (size_t index = 0; index < maximum_messages; ++index) {
            sockaddr_in source{};
            socklen_t source_size = sizeof(source);
            const ssize_t byte_count = recvfrom(
                transport_state_->udp_descriptor, frame.data(), frame.size(),
                MSG_DONTWAIT | MSG_TRUNC,
                reinterpret_cast<sockaddr*>(&source), &source_size);
            if (byte_count < 0) {
                if (errno == EINTR) {
                    continue;
                }
                break;
            }
            int source_id = -1;
            {
                std::lock_guard<std::mutex> topology_lock(topology_mutex_);
                for (const auto& item : transport_state_->peers) {
                    if (sameEndpoint(source, item.second.udp_endpoint)) {
                        source_id = item.first;
                        break;
                    }
                }
            }
            process_packet(frame.data(), static_cast<size_t>(byte_count), source_id);
        }
    }

    if (config_.transport != CrossChannelTransport::UDP_DATAGRAM) {
        std::vector<std::pair<int, int>> descriptors;
        {
            std::lock_guard<std::mutex> topology_lock(topology_mutex_);
            descriptors.reserve(transport_state_->peers.size());
            for (const auto& item : transport_state_->peers) {
                descriptors.emplace_back(item.first, item.second.descriptor);
            }
        }
        bool made_progress = true;
        while (received_count < maximum_messages && made_progress) {
            made_progress = false;
            for (const auto& item : descriptors) {
                if (received_count >= maximum_messages) break;
                const ssize_t byte_count = recv(item.second, frame.data(), frame.size(),
                                                MSG_DONTWAIT | MSG_TRUNC);
                if (byte_count < 0) {
                    continue;
                }
                made_progress = true;
                process_packet(frame.data(), static_cast<size_t>(byte_count), item.first);
            }
        }
    }

    return received_count;
}

bool CrossChannelDataLink::peerIsConfigured(int remote_channel_id) const {
    if (!running_) return false;
    std::lock_guard<std::mutex> lock(topology_mutex_);
    return transport_state_->peers.find(remote_channel_id) !=
        transport_state_->peers.end();
}

bool CrossChannelDataLink::validateMessageIntegrity(const CrossChannelMessage& message) {
    return validMessageHeader(message) &&
           calculateCRC32(message) == message.header.crc32;
}

uint32_t CrossChannelDataLink::calculateCRC32(const CrossChannelMessage& message) {
    return calculateMessageCrc(message);
}

std::vector<uint8_t> CrossChannelDataLink::encryptPayload(
    const std::vector<uint8_t>& payload) {
    std::lock_guard<std::mutex> lock(encryption_mutex_);
    if (encryption_key_.empty()) return payload;
    std::vector<uint8_t> encrypted = payload;
    for (size_t index = 0; index < encrypted.size(); ++index) {
        encrypted[index] ^= encryption_key_[index % encryption_key_.size()];
    }
    return encrypted;
}

std::vector<uint8_t> CrossChannelDataLink::decryptPayload(
    const std::vector<uint8_t>& payload) {
    return encryptPayload(payload);
}

void CrossChannelDataLink::monitorLinkQuality(int remote_channel_id) {
    (void)remote_channel_id;
}

void CrossChannelDataLink::handleLinkFailure(int remote_channel_id) {
    disconnect(remote_channel_id);
}

void CrossChannelDataLink::sendHeartbeat(int remote_channel_id) {
    CrossChannelMessage message;
    message.header.message_id = nextMessageId();
    message.header.source_channel = static_cast<uint32_t>(channel_id_);
    message.header.destination_channel = static_cast<uint32_t>(remote_channel_id);
    message.header.message_type = CrossChannelMessageType::HEARTBEAT;
    message.header.priority = MessagePriority::LOW;
    message.header.sequence_number = sequence_number_.fetch_add(1, std::memory_order_relaxed);
    message.header.timestamp = std::chrono::steady_clock::now();
    sendMessage(message);
}

std::vector<uint8_t> CrossChannelDataLink::serializeCrossChannelData(
    const CrossChannelData& data) {
    std::vector<uint8_t> payload;
    payload.reserve(384U);
    const auto add = [&payload](double value) { appendDouble(payload, value); };
    const auto add_flag = [&payload](bool value) {
        appendU8(payload, static_cast<uint8_t>(value ? 1 : 0));
    };

    add(data.commands.elevator);
    add(data.commands.aileron);
    add(data.commands.rudder);
    add(data.commands.throttle);
    add(data.commands.pitch);
    add(data.commands.roll);
    add(data.commands.yaw);
    add(data.commands.pitch_trim);
    add(data.commands.yaw_trim);
    add(data.commands.elevator_trim);
    add(data.commands.aileron_trim);
    add(data.commands.rudder_trim);
    add(data.commands.flaps);
    add(data.commands.gear);
    add(data.commands.speedbrake);
    add(data.commands.spoilers);
    add(data.commands.pitch_rate_command);
    add(data.commands.roll_rate_command);
    add(data.commands.yaw_rate_command);
    add(data.commands.speed_change_command);
    add(data.commands.pitch_angle_command);
    add(data.commands.bank_angle_command);
    add_flag(data.commands.valid);
    appendU64(payload, data.input_sequence);
    add(data.pitch_error);
    add(data.roll_error);
    add(data.yaw_error);
    add(data.altitude_error);
    add(data.airspeed_error);
    add(data.integrator_pitch);
    add(data.integrator_roll);
    add(data.integrator_altitude);
    appendU32(payload, static_cast<uint32_t>(data.mode_commands.active_mode));
    add(data.mode_commands.target_heading_deg);
    add(data.mode_commands.target_track_deg);
    add(data.mode_commands.target_bank_angle_deg);
    add(data.mode_commands.target_altitude_ft);
    add(data.mode_commands.target_vertical_speed_fpm);
    add(data.mode_commands.target_flight_path_angle_deg);
    add(data.mode_commands.target_airspeed_kts);
    add(data.mode_commands.target_mach_number);
    add_flag(data.mode_commands.altitude_capture_armed);
    add_flag(data.mode_commands.approach_armed);
    add_flag(data.mode_commands.glideslope_armed);
    add_flag(data.mode_commands.localizer_armed);
    add_flag(data.mode_commands.vnav_armed);
    add_flag(data.mode_commands.lnav_armed);
    add_flag(data.mode_commands.mode_transition_in_progress);
    appendU32(payload, static_cast<uint32_t>(data.mode_commands.previous_mode));
    appendU32(payload, data.mode_commands.mode_command_sequence);
    add_flag(data.mode_commands.mode_data_valid);
    add(data.computation_time);
    add(data.cpu_load);
    add_flag(data.valid);
    return payload;
}

bool CrossChannelDataLink::deserializeCrossChannelData(
    const std::vector<uint8_t>& payload, CrossChannelData& data) {
    if (payload.size() > MAX_FRAME_PAYLOAD) return false;
    FrameReader reader(payload.data(), payload.size());
    CrossChannelData decoded;
    const auto read = [&reader](double& value) { return reader.readDouble(value); };
    const auto read_flag = [&reader](bool& value) { return reader.readBool(value); };

    if (!read(decoded.commands.elevator) || !read(decoded.commands.aileron) ||
        !read(decoded.commands.rudder) || !read(decoded.commands.throttle) ||
        !read(decoded.commands.pitch) || !read(decoded.commands.roll) ||
        !read(decoded.commands.yaw) || !read(decoded.commands.pitch_trim) ||
        !read(decoded.commands.yaw_trim) || !read(decoded.commands.elevator_trim) ||
        !read(decoded.commands.aileron_trim) || !read(decoded.commands.rudder_trim) ||
        !read(decoded.commands.flaps) || !read(decoded.commands.gear) ||
        !read(decoded.commands.speedbrake) || !read(decoded.commands.spoilers) ||
        !read(decoded.commands.pitch_rate_command) ||
        !read(decoded.commands.roll_rate_command) ||
        !read(decoded.commands.yaw_rate_command) ||
        !read(decoded.commands.speed_change_command) ||
        !read(decoded.commands.pitch_angle_command) ||
        !read(decoded.commands.bank_angle_command) ||
        !read_flag(decoded.commands.valid)) return false;

    if (!reader.readU64(decoded.input_sequence) || decoded.input_sequence == 0 ||
        !read(decoded.pitch_error) || !read(decoded.roll_error) ||
        !read(decoded.yaw_error) || !read(decoded.altitude_error) ||
        !read(decoded.airspeed_error) || !read(decoded.integrator_pitch) ||
        !read(decoded.integrator_roll) || !read(decoded.integrator_altitude)) return false;

    uint32_t active_mode = 0;
    uint32_t previous_mode = 0;
    if (!reader.readU32(active_mode) ||
        active_mode >= static_cast<uint32_t>(AutopilotMode::NUM_MODES) ||
        !read(decoded.mode_commands.target_heading_deg) ||
        !read(decoded.mode_commands.target_track_deg) ||
        !read(decoded.mode_commands.target_bank_angle_deg) ||
        !read(decoded.mode_commands.target_altitude_ft) ||
        !read(decoded.mode_commands.target_vertical_speed_fpm) ||
        !read(decoded.mode_commands.target_flight_path_angle_deg) ||
        !read(decoded.mode_commands.target_airspeed_kts) ||
        !read(decoded.mode_commands.target_mach_number) ||
        !read_flag(decoded.mode_commands.altitude_capture_armed) ||
        !read_flag(decoded.mode_commands.approach_armed) ||
        !read_flag(decoded.mode_commands.glideslope_armed) ||
        !read_flag(decoded.mode_commands.localizer_armed) ||
        !read_flag(decoded.mode_commands.vnav_armed) ||
        !read_flag(decoded.mode_commands.lnav_armed) ||
        !read_flag(decoded.mode_commands.mode_transition_in_progress) ||
        !reader.readU32(previous_mode) ||
        previous_mode >= static_cast<uint32_t>(AutopilotMode::NUM_MODES) ||
        !reader.readU32(decoded.mode_commands.mode_command_sequence) ||
        !read_flag(decoded.mode_commands.mode_data_valid) ||
        !read(decoded.computation_time) || !read(decoded.cpu_load) ||
        !read_flag(decoded.valid) || reader.remaining() != 0U) return false;

    decoded.mode_commands.active_mode = static_cast<AutopilotMode>(active_mode);
    decoded.mode_commands.previous_mode = static_cast<AutopilotMode>(previous_mode);
    decoded.timestamp = std::chrono::steady_clock::now();
    if (!decoded.valid || !ProtectionCommandArbiter::validChannelCommand(decoded.commands) ||
        decoded.computation_time < 0.0 || decoded.cpu_load < 0.0 ||
        decoded.cpu_load > 100.0) {
        return false;
    }
    data = decoded;
    return true;
}

CrossChannelDataLinkManager::CrossChannelDataLinkManager(int num_channels)
    : num_channels_(num_channels)
    , system_initialized_(false) {
}

StatusCode CrossChannelDataLinkManager::initialize(
    const std::vector<CrossChannelLinkConfig>& configs) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (num_channels_ < 2 || configs.size() != static_cast<size_t>(num_channels_)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    data_links_.clear();
    for (int channel_id = 0; channel_id < num_channels_; ++channel_id) {
        auto link = std::make_shared<CrossChannelDataLink>(
            channel_id, configs[static_cast<size_t>(channel_id)]);
        const StatusCode status = link->initialize();
        if (status != StatusCode::SUCCESS) {
            data_links_.clear();
            return status;
        }
        data_links_[channel_id] = std::move(link);
    }

    system_initialized_ = true;
    return StatusCode::SUCCESS;
}

StatusCode CrossChannelDataLinkManager::establishFullMesh() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!system_initialized_) return StatusCode::ERROR_NOT_INITIALIZED;

    for (int first = 0; first < num_channels_; ++first) {
        for (int second = first + 1; second < num_channels_; ++second) {
            auto& first_link = *data_links_.at(first);
            auto& second_link = *data_links_.at(second);
            if (first_link.config_.transport ==
                    CrossChannelTransport::SIMULATION_SOCKETPAIR &&
                second_link.config_.transport ==
                    CrossChannelTransport::SIMULATION_SOCKETPAIR) {
                const StatusCode status = first_link.connectSimulationPeer(second_link);
                if (status != StatusCode::SUCCESS) return status;
            } else {
                const StatusCode first_status = first_link.connect(second);
                const StatusCode second_status = second_link.connect(first);
                if (first_status != StatusCode::SUCCESS ||
                    second_status != StatusCode::SUCCESS) {
                    return first_status != StatusCode::SUCCESS ? first_status : second_status;
                }
            }
        }
    }
    return StatusCode::SUCCESS;
}

std::shared_ptr<CrossChannelDataLink> CrossChannelDataLinkManager::getDataLink(
    int channel_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = data_links_.find(channel_id);
    return it == data_links_.end() ? nullptr : it->second;
}

StatusCode CrossChannelDataLinkManager::broadcastData(
    int source_channel, const CrossChannelData& data) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!system_initialized_) return StatusCode::ERROR_NOT_INITIALIZED;
    auto it = data_links_.find(source_channel);
    if (it == data_links_.end()) return StatusCode::ERROR_NOT_FOUND;

    StatusCode aggregate_status = StatusCode::SUCCESS;
    for (const int destination : it->second->getConnectedChannels()) {
        const StatusCode status = it->second->sendCrossChannelData(data, destination);
        if (status != StatusCode::SUCCESS) aggregate_status = status;
    }
    return aggregate_status;
}

bool CrossChannelDataLinkManager::areAllLinksHealthy() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!system_initialized_) return false;
    for (const auto& entry : data_links_) {
        for (const int remote : entry.second->getConnectedChannels()) {
            if (!entry.second->isLinkHealthy(remote)) return false;
        }
    }
    return true;
}

LinkQualityMetrics CrossChannelDataLinkManager::getSystemLinkMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    LinkQualityMetrics result;
    size_t links = 0;
    for (const auto& entry : data_links_) {
        for (const int remote : entry.second->getConnectedChannels()) {
            const auto metrics = entry.second->getLinkQuality(remote);
            result.bit_error_rate += metrics.bit_error_rate;
            result.packet_loss_rate += metrics.packet_loss_rate;
            result.average_latency += metrics.average_latency;
            result.max_latency = std::max(result.max_latency, metrics.max_latency);
            result.throughput_mbps += metrics.throughput_mbps;
            result.messages_sent += metrics.messages_sent;
            result.messages_received += metrics.messages_received;
            result.errors_detected += metrics.errors_detected;
            result.errors_corrected += metrics.errors_corrected;
            ++links;
        }
    }
    if (links > 0) {
        const double divisor = static_cast<double>(links);
        result.bit_error_rate /= divisor;
        result.packet_loss_rate /= divisor;
        result.average_latency /= divisor;
    }
    return result;
}

bool CrossChannelDataLinkManager::runSystemLinkTest() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!system_initialized_ || data_links_.size() != static_cast<size_t>(num_channels_)) {
        return false;
    }
    for (int first = 0; first < num_channels_; ++first) {
        for (int second = first + 1; second < num_channels_; ++second) {
            if (!data_links_.at(first)->runIntegrityTest(*data_links_.at(second))) return false;
        }
    }
    return true;
}

} // namespace ap
