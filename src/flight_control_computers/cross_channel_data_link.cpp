#include "cross_channel_data_link.h"
#include <algorithm>
#include <chrono>
#include <cstring>
#include <utility>

namespace ap {

namespace {

std::mutex registry_mutex;
std::map<int, CrossChannelDataLink*> link_registry;
std::atomic<uint32_t> next_message_id{1};

struct WireCrossChannelData {
    double elevator;
    double aileron;
    double rudder;
    double throttle;
    double pitch_error;
    double roll_error;
    double yaw_error;
    double altitude_error;
    double airspeed_error;
    double integrator_pitch;
    double integrator_roll;
    double integrator_altitude;
    double computation_time;
    double cpu_load;
    uint64_t input_sequence;
    int32_t active_mode;
    double target_heading_deg;
    double target_track_deg;
    double target_bank_angle_deg;
    double target_altitude_ft;
    double target_vertical_speed_fpm;
    double target_flight_path_angle_deg;
    double target_airspeed_kts;
    double target_mach_number;
    uint8_t altitude_capture_armed;
    uint8_t approach_armed;
    uint8_t glideslope_armed;
    uint8_t localizer_armed;
    uint8_t vnav_armed;
    uint8_t lnav_armed;
    uint8_t mode_transition_in_progress;
    int32_t previous_mode;
    uint32_t mode_command_sequence;
    uint8_t mode_data_valid;
    uint8_t commands_valid;
    uint8_t valid;
};

}

CrossChannelDataLink::CrossChannelDataLink(
    int channel_id, const CrossChannelLinkConfig& config)
    : channel_id_(channel_id)
    , config_(config)
    , sequence_number_(1)
    , running_(false)
    , encryption_enabled_(config.enable_encryption) {
    std::lock_guard<std::mutex> lock(registry_mutex);
    link_registry[channel_id_] = this;
}

CrossChannelDataLink::~CrossChannelDataLink() {
    running_ = false;
    queue_cv_.notify_all();

    std::lock_guard<std::mutex> lock(registry_mutex);
    auto entry = link_registry.find(channel_id_);
    if (entry != link_registry.end() && entry->second == this) {
        link_registry.erase(entry);
    }
}

StatusCode CrossChannelDataLink::initialize() {
    if (channel_id_ < 0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    running_ = true;
    return StatusCode::SUCCESS;
}

StatusCode CrossChannelDataLink::connect(int remote_channel_id) {
    if (!running_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (remote_channel_id < 0 || remote_channel_id == channel_id_) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    {
        std::lock_guard<std::mutex> registry_lock(registry_mutex);
        auto remote = link_registry.find(remote_channel_id);
        if (remote == link_registry.end() || remote->second == nullptr ||
            !remote->second->running_) {
            return StatusCode::ERROR_NOT_FOUND;
        }
    }

    std::scoped_lock lock(topology_mutex_, metrics_mutex_);
    if (std::find(connected_channels_.begin(), connected_channels_.end(),
                  remote_channel_id) == connected_channels_.end()) {
        connected_channels_.push_back(remote_channel_id);
        link_metrics_.emplace(remote_channel_id, LinkQualityMetrics{});
    }

    return StatusCode::SUCCESS;
}

StatusCode CrossChannelDataLink::disconnect(int remote_channel_id) {
    std::scoped_lock lock(topology_mutex_, metrics_mutex_);
    auto it = std::find(connected_channels_.begin(), connected_channels_.end(),
                        remote_channel_id);
    if (it == connected_channels_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    connected_channels_.erase(it);
    link_metrics_.erase(remote_channel_id);
    return StatusCode::SUCCESS;
}

StatusCode CrossChannelDataLink::sendCrossChannelData(
    const CrossChannelData& data, int destination_channel, MessagePriority priority) {
    if (destination_channel < 0 || destination_channel == channel_id_) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (!isLinkHealthy(destination_channel)) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    CrossChannelMessage message;
    message.header.message_id = next_message_id.fetch_add(1);
    message.header.source_channel = static_cast<uint32_t>(channel_id_);
    message.header.destination_channel = static_cast<uint32_t>(destination_channel);
    message.header.message_type = CrossChannelMessageType::CONTROL_COMMANDS;
    message.header.priority = priority;
    message.header.sequence_number = sequence_number_.fetch_add(1);
    message.header.timestamp = std::chrono::steady_clock::now();
    message.payload = serializeCrossChannelData(data);
    if (encryption_enabled_ && !encryption_key_.empty()) {
        message.payload = encryptPayload(message.payload);
    }
    message.header.payload_size = static_cast<uint32_t>(message.payload.size());
    message.header.crc32 = calculateCRC32(message);

    return sendMessage(message);
}

StatusCode CrossChannelDataLink::receiveCrossChannelData(
    int source_channel, CrossChannelData& data, Milliseconds timeout_ms) {
    if (!running_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    const bool poll_only = timeout_ms <= 0.0;
    std::unique_lock<std::mutex> lock(queue_mutex_, std::defer_lock);
    if (poll_only) {
        if (!lock.try_lock()) {
            return running_ ? StatusCode::ERROR_TIMEOUT
                            : StatusCode::ERROR_NOT_INITIALIZED;
        }
    } else {
        lock.lock();
    }
    const auto timeout = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double, std::milli>(std::max(0.0, timeout_ms)));
    const auto deadline = std::chrono::steady_clock::now() + timeout;

    while (true) {
        if (incoming_queue_.empty()) {
            if (poll_only) {
                return running_ ? StatusCode::ERROR_TIMEOUT
                                : StatusCode::ERROR_NOT_INITIALIZED;
            }
            if (queue_cv_.wait_until(lock, deadline, [this] {
                    return !incoming_queue_.empty() || !running_.load();
                }) == false) {
                return StatusCode::ERROR_TIMEOUT;
            }
            if (incoming_queue_.empty() && !running_) {
                return StatusCode::ERROR_NOT_INITIALIZED;
            }
        }

        std::queue<CrossChannelMessage> remaining;
        CrossChannelMessage selected;
        bool found = false;

        while (!incoming_queue_.empty()) {
            CrossChannelMessage message = incoming_queue_.front();
            incoming_queue_.pop();
            const bool source_matches = source_channel < 0 ||
                static_cast<int>(message.header.source_channel) == source_channel;
            if (!found && source_matches &&
                message.header.message_type == CrossChannelMessageType::CONTROL_COMMANDS) {
                selected = std::move(message);
                found = true;
            } else {
                remaining.push(std::move(message));
            }
        }

        incoming_queue_ = std::move(remaining);
        if (found) {
            lock.unlock();
            std::vector<uint8_t> payload = std::move(selected.payload);
            if (encryption_enabled_ && !encryption_key_.empty()) {
                payload = decryptPayload(payload);
            }
            const bool decoded = deserializeCrossChannelData(payload, data);
            return decoded ? StatusCode::SUCCESS : StatusCode::ERROR_INVALID_STATE;
        }

        if (poll_only || std::chrono::steady_clock::now() >= deadline) {
            return StatusCode::ERROR_TIMEOUT;
        }

        if (queue_cv_.wait_until(lock, deadline, [this] {
                return !incoming_queue_.empty() || !running_.load();
            }) == false) {
            return StatusCode::ERROR_TIMEOUT;
        }
        if (!running_ && incoming_queue_.empty()) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
    }
}

StatusCode CrossChannelDataLink::sendMessage(const CrossChannelMessage& message) {
    if (!running_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    const int destination_channel = static_cast<int>(message.header.destination_channel);
    if (destination_channel < 0 || destination_channel == channel_id_ ||
        !isLinkHealthy(destination_channel)) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    CrossChannelMessage outbound = message;
    outbound.header.source_channel = static_cast<uint32_t>(channel_id_);
    outbound.header.payload_size = static_cast<uint32_t>(outbound.payload.size());
    if (outbound.header.message_id == 0) {
        outbound.header.message_id = next_message_id.fetch_add(1);
    }
    if (outbound.header.timestamp == std::chrono::steady_clock::time_point{}) {
        outbound.header.timestamp = std::chrono::steady_clock::now();
    }
    outbound.header.crc32 = 0;
    outbound.header.crc32 = calculateCRC32(outbound);

    CrossChannelDataLink* remote_link = nullptr;
    {
        std::lock_guard<std::mutex> registry_lock(registry_mutex);
        auto remote = link_registry.find(destination_channel);
        if (remote == link_registry.end()) {
            return StatusCode::ERROR_NOT_FOUND;
        }
        remote_link = remote->second;
    }

    if (remote_link == nullptr || !remote_link->enqueueIncomingMessage(outbound)) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    std::lock_guard<std::mutex> lock(metrics_mutex_);
    auto& metrics = link_metrics_[destination_channel];
    metrics.messages_sent++;
    metrics.average_latency =
        (metrics.average_latency * static_cast<double>(metrics.messages_sent - 1) +
         outbound.getLatency()) / static_cast<double>(metrics.messages_sent);
    metrics.max_latency = std::max(metrics.max_latency, outbound.getLatency());
    return StatusCode::SUCCESS;
}

StatusCode CrossChannelDataLink::receiveMessage(
    CrossChannelMessage& message, Milliseconds timeout_ms) {
    if (!running_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::unique_lock<std::mutex> lock(queue_mutex_);
    const auto timeout = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double, std::milli>(std::max(0.0, timeout_ms)));
    if (!queue_cv_.wait_for(lock, timeout, [this] {
            return !incoming_queue_.empty() || !running_.load();
        })) {
        return StatusCode::ERROR_TIMEOUT;
    }
    if (incoming_queue_.empty()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    message = std::move(incoming_queue_.front());
    incoming_queue_.pop();
    return StatusCode::SUCCESS;
}

StatusCode CrossChannelDataLink::broadcast(const CrossChannelMessage& message) {
    const auto connected = getConnectedChannels();
    if (connected.empty()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    for (int remote_channel_id : connected) {
        CrossChannelMessage copy = message;
        copy.header.destination_channel = static_cast<uint32_t>(remote_channel_id);
        const StatusCode status = sendMessage(copy);
        if (status != StatusCode::SUCCESS) {
            return status;
        }
    }
    return StatusCode::SUCCESS;
}

LinkQualityMetrics CrossChannelDataLink::getLinkQuality(int remote_channel_id) const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    auto it = link_metrics_.find(remote_channel_id);
    return it == link_metrics_.end() ? LinkQualityMetrics{} : it->second;
}

bool CrossChannelDataLink::isLinkHealthy(int remote_channel_id) const {
    if (!running_) {
        return false;
    }
    std::lock_guard<std::mutex> lock(topology_mutex_);
    return std::find(connected_channels_.begin(), connected_channels_.end(),
                     remote_channel_id) != connected_channels_.end();
}

std::vector<int> CrossChannelDataLink::getConnectedChannels() const {
    std::lock_guard<std::mutex> lock(topology_mutex_);
    return connected_channels_;
}

void CrossChannelDataLink::enableRedundancy(bool enable) {
    config_.enable_redundant_paths = enable;
}

StatusCode CrossChannelDataLink::setEncryptionKey(const std::vector<uint8_t>& key) {
    if (key.empty()) {
        encryption_key_.clear();
        return StatusCode::SUCCESS;
    }
    encryption_key_ = key;
    return StatusCode::SUCCESS;
}

bool CrossChannelDataLink::runIntegrityTest(int remote_channel_id) {
    if (!isLinkHealthy(remote_channel_id)) {
        return false;
    }

    CrossChannelMessage message;
    message.header.message_id = next_message_id.fetch_add(1);
    message.header.source_channel = static_cast<uint32_t>(channel_id_);
    message.header.destination_channel = static_cast<uint32_t>(remote_channel_id);
    message.header.message_type = CrossChannelMessageType::TEST_MESSAGE;
    message.header.priority = MessagePriority::CRITICAL;
    message.header.timestamp = std::chrono::steady_clock::now();
    message.payload = {0x46, 0x43, 0x43, 0x54};
    return sendMessage(message) == StatusCode::SUCCESS;
}

size_t CrossChannelDataLink::getMessageQueueSize() const {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    return incoming_queue_.size();
}

void CrossChannelDataLink::clearMessageQueue() {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    incoming_queue_ = std::queue<CrossChannelMessage>{};
}

bool CrossChannelDataLink::enqueueIncomingMessage(const CrossChannelMessage& message) {
    if (!running_) {
        return false;
    }
    if (message.header.destination_channel != static_cast<uint32_t>(channel_id_)) {
        return false;
    }
    if (message.header.payload_size != message.payload.size() ||
        calculateCRC32(message) != message.header.crc32) {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        ++link_metrics_[static_cast<int>(message.header.source_channel)].errors_detected;
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        incoming_queue_.push(message);
    }
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        const int source_channel = static_cast<int>(message.header.source_channel);
        if (message.header.message_type == CrossChannelMessageType::CONTROL_COMMANDS &&
            message.header.sequence_number != 0) {
            auto expected = expected_sequence_numbers_.find(source_channel);
            if (expected == expected_sequence_numbers_.end()) {
                expected_sequence_numbers_[source_channel] =
                    message.header.sequence_number + 1U;
            } else {
                if (expected->second != message.header.sequence_number) {
                    ++link_metrics_[source_channel].errors_detected;
                }
                expected->second = message.header.sequence_number + 1U;
            }
        }
        ++link_metrics_[source_channel].messages_received;
    }
    queue_cv_.notify_one();
    return true;
}

void CrossChannelDataLink::processIncomingMessages() {
}

void CrossChannelDataLink::processOutgoingMessages() {
}

bool CrossChannelDataLink::validateMessageIntegrity(const CrossChannelMessage& message) {
    return message.header.payload_size == message.payload.size() &&
           calculateCRC32(message) == message.header.crc32;
}

uint32_t CrossChannelDataLink::calculateCRC32(const CrossChannelMessage& message) {
    uint32_t hash = 2166136261u;
    const auto mix = [&hash](uint32_t value) {
        for (size_t index = 0; index < sizeof(value); ++index) {
            hash ^= static_cast<uint8_t>((value >> (index * 8)) & 0xffu);
            hash *= 16777619u;
        }
    };

    mix(message.header.message_id);
    mix(message.header.source_channel);
    mix(message.header.destination_channel);
    mix(static_cast<uint32_t>(message.header.message_type));
    mix(static_cast<uint32_t>(message.header.priority));
    mix(message.header.payload_size);
    mix(message.header.sequence_number);
    for (uint8_t byte : message.payload) {
        hash ^= byte;
        hash *= 16777619u;
    }
    return hash;
}

std::vector<uint8_t> CrossChannelDataLink::encryptPayload(
    const std::vector<uint8_t>& payload) {
    if (encryption_key_.empty()) {
        return payload;
    }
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
    message.header.message_id = next_message_id.fetch_add(1);
    message.header.source_channel = static_cast<uint32_t>(channel_id_);
    message.header.destination_channel = static_cast<uint32_t>(remote_channel_id);
    message.header.message_type = CrossChannelMessageType::HEARTBEAT;
    message.header.priority = MessagePriority::LOW;
    message.header.timestamp = std::chrono::steady_clock::now();
    sendMessage(message);
}

std::vector<uint8_t> CrossChannelDataLink::serializeCrossChannelData(
    const CrossChannelData& data) {
    WireCrossChannelData wire{
        data.commands.elevator,
        data.commands.aileron,
        data.commands.rudder,
        data.commands.throttle,
        data.pitch_error,
        data.roll_error,
        data.yaw_error,
        data.altitude_error,
        data.airspeed_error,
        data.integrator_pitch,
        data.integrator_roll,
        data.integrator_altitude,
        data.computation_time,
        data.cpu_load,
        data.input_sequence,
        static_cast<int32_t>(data.mode_commands.active_mode),
        data.mode_commands.target_heading_deg,
        data.mode_commands.target_track_deg,
        data.mode_commands.target_bank_angle_deg,
        data.mode_commands.target_altitude_ft,
        data.mode_commands.target_vertical_speed_fpm,
        data.mode_commands.target_flight_path_angle_deg,
        data.mode_commands.target_airspeed_kts,
        data.mode_commands.target_mach_number,
        static_cast<uint8_t>(data.mode_commands.altitude_capture_armed ? 1 : 0),
        static_cast<uint8_t>(data.mode_commands.approach_armed ? 1 : 0),
        static_cast<uint8_t>(data.mode_commands.glideslope_armed ? 1 : 0),
        static_cast<uint8_t>(data.mode_commands.localizer_armed ? 1 : 0),
        static_cast<uint8_t>(data.mode_commands.vnav_armed ? 1 : 0),
        static_cast<uint8_t>(data.mode_commands.lnav_armed ? 1 : 0),
        static_cast<uint8_t>(data.mode_commands.mode_transition_in_progress ? 1 : 0),
        static_cast<int32_t>(data.mode_commands.previous_mode),
        data.mode_commands.mode_command_sequence,
        static_cast<uint8_t>(data.mode_commands.mode_data_valid ? 1 : 0),
        static_cast<uint8_t>(data.commands.valid ? 1 : 0),
        static_cast<uint8_t>(data.valid ? 1 : 0)
    };
    std::vector<uint8_t> payload(sizeof(wire));
    std::memcpy(payload.data(), &wire, sizeof(wire));
    return payload;
}

bool CrossChannelDataLink::deserializeCrossChannelData(
    const std::vector<uint8_t>& payload, CrossChannelData& data) {
    if (payload.size() != sizeof(WireCrossChannelData)) {
        return false;
    }

    WireCrossChannelData wire{};
    std::memcpy(&wire, payload.data(), sizeof(wire));
    if (wire.active_mode < 0 ||
        wire.active_mode >= static_cast<int32_t>(AutopilotMode::NUM_MODES) ||
        wire.previous_mode < 0 ||
        wire.previous_mode >= static_cast<int32_t>(AutopilotMode::NUM_MODES)) {
        return false;
    }
    data.commands.elevator = wire.elevator;
    data.commands.aileron = wire.aileron;
    data.commands.rudder = wire.rudder;
    data.commands.throttle = wire.throttle;
    data.pitch_error = wire.pitch_error;
    data.roll_error = wire.roll_error;
    data.yaw_error = wire.yaw_error;
    data.altitude_error = wire.altitude_error;
    data.airspeed_error = wire.airspeed_error;
    data.integrator_pitch = wire.integrator_pitch;
    data.integrator_roll = wire.integrator_roll;
    data.integrator_altitude = wire.integrator_altitude;
    data.computation_time = wire.computation_time;
    data.cpu_load = wire.cpu_load;
    data.input_sequence = wire.input_sequence;
    data.mode_commands.active_mode = static_cast<AutopilotMode>(wire.active_mode);
    data.mode_commands.target_heading_deg = wire.target_heading_deg;
    data.mode_commands.target_track_deg = wire.target_track_deg;
    data.mode_commands.target_bank_angle_deg = wire.target_bank_angle_deg;
    data.mode_commands.target_altitude_ft = wire.target_altitude_ft;
    data.mode_commands.target_vertical_speed_fpm = wire.target_vertical_speed_fpm;
    data.mode_commands.target_flight_path_angle_deg = wire.target_flight_path_angle_deg;
    data.mode_commands.target_airspeed_kts = wire.target_airspeed_kts;
    data.mode_commands.target_mach_number = wire.target_mach_number;
    data.mode_commands.altitude_capture_armed = wire.altitude_capture_armed != 0;
    data.mode_commands.approach_armed = wire.approach_armed != 0;
    data.mode_commands.glideslope_armed = wire.glideslope_armed != 0;
    data.mode_commands.localizer_armed = wire.localizer_armed != 0;
    data.mode_commands.vnav_armed = wire.vnav_armed != 0;
    data.mode_commands.lnav_armed = wire.lnav_armed != 0;
    data.mode_commands.mode_transition_in_progress =
        wire.mode_transition_in_progress != 0;
    data.mode_commands.previous_mode = static_cast<AutopilotMode>(wire.previous_mode);
    data.mode_commands.mode_command_sequence = wire.mode_command_sequence;
    data.mode_commands.mode_data_valid = wire.mode_data_valid != 0;
    data.commands.valid = wire.commands_valid != 0;
    data.valid = wire.valid != 0;
    data.timestamp = std::chrono::steady_clock::now();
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
    if (!system_initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    for (int source = 0; source < num_channels_; ++source) {
        for (int destination = 0; destination < num_channels_; ++destination) {
            if (source == destination) {
                continue;
            }
            const StatusCode status = data_links_[source]->connect(destination);
            if (status != StatusCode::SUCCESS) {
                return status;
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
    if (!system_initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    auto it = data_links_.find(source_channel);
    if (it == data_links_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    for (int destination : it->second->getConnectedChannels()) {
        const StatusCode status = it->second->sendCrossChannelData(data, destination);
        if (status != StatusCode::SUCCESS) {
            return status;
        }
    }
    return StatusCode::SUCCESS;
}

bool CrossChannelDataLinkManager::areAllLinksHealthy() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!system_initialized_) {
        return false;
    }
    for (const auto& entry : data_links_) {
        for (int remote : entry.second->getConnectedChannels()) {
            if (!entry.second->isLinkHealthy(remote)) {
                return false;
            }
        }
    }
    return true;
}

LinkQualityMetrics CrossChannelDataLinkManager::getSystemLinkMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    LinkQualityMetrics result;
    size_t links = 0;
    for (const auto& entry : data_links_) {
        for (int remote : entry.second->getConnectedChannels()) {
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
    if (!system_initialized_) {
        return false;
    }
    for (const auto& entry : data_links_) {
        for (int remote : entry.second->getConnectedChannels()) {
            if (!entry.second->runIntegrityTest(remote)) {
                return false;
            }
        }
    }
    return true;
}

} // namespace ap
