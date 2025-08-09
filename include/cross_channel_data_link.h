#ifndef CROSS_CHANNEL_DATA_LINK_H
#define CROSS_CHANNEL_DATA_LINK_H

#include "ap_types.h"
#include "redundancy_manager.h"
#include "certification.h"
#include <memory>
#include <vector>
#include <queue>
#include <chrono>
#include <atomic>

namespace ap {

/**
 * @brief Cross-channel message types
 */
enum class CrossChannelMessageType {
    CONTROL_COMMANDS,
    SENSOR_DATA,
    HEALTH_STATUS,
    SYNC_REQUEST,
    SYNC_RESPONSE,
    HEARTBEAT,
    FAULT_NOTIFICATION,
    CONFIGURATION_UPDATE,
    TEST_MESSAGE
};

/**
 * @brief Cross-channel message priority
 */
enum class MessagePriority {
    CRITICAL = 0,   // Highest priority
    HIGH = 1,
    MEDIUM = 2,
    LOW = 3         // Lowest priority
};

/**
 * @brief Cross-channel message header
 */
struct CrossChannelMessageHeader {
    uint32_t message_id;
    uint32_t source_channel;
    uint32_t destination_channel;
    CrossChannelMessageType message_type;
    MessagePriority priority;
    uint32_t payload_size;
    uint32_t sequence_number;
    std::chrono::steady_clock::time_point timestamp;
    uint32_t crc32;
};

/**
 * @brief Cross-channel message
 */
struct CrossChannelMessage {
    CrossChannelMessageHeader header;
    std::vector<uint8_t> payload;
    
    /**
     * @brief Calculate message latency
     * @return Latency in milliseconds
     */
    Milliseconds getLatency() const {
        auto now = std::chrono::steady_clock::now();
        auto duration = now - header.timestamp;
        return std::chrono::duration<double, std::milli>(duration).count();
    }
};

/**
 * @brief Link quality metrics
 */
struct LinkQualityMetrics {
    double bit_error_rate;
    double packet_loss_rate;
    Milliseconds average_latency;
    Milliseconds max_latency;
    double throughput_mbps;
    uint64_t messages_sent;
    uint64_t messages_received;
    uint64_t errors_detected;
    uint64_t errors_corrected;
};

/**
 * @brief Cross-channel data link configuration
 */
struct CrossChannelLinkConfig {
    std::string link_type;  // "AFDX", "MIL-STD-1553", "Custom"
    double bandwidth_mbps;
    Milliseconds max_latency_ms;
    double target_ber;  // Target bit error rate
    bool enable_encryption;
    bool enable_redundant_paths;
    int retry_count;
    Milliseconds timeout_ms;
};

/**
 * @brief Cross-Channel Data Link
 * 
 * Implements high-integrity data links between FCC channels
 * for cross-checking and synchronization.
 * 
 * DAL: A (catastrophic failure condition)
 */
class CrossChannelDataLink {
public:
    /**
     * @brief Constructor
     * @param channel_id Local channel ID
     * @param config Link configuration
     */
    CrossChannelDataLink(int channel_id, const CrossChannelLinkConfig& config);
    
    ~CrossChannelDataLink();
    
    /**
     * @brief Initialize the data link
     * @return Status code
     */
    StatusCode initialize();
    
    /**
     * @brief Connect to a remote channel
     * @param remote_channel_id Remote channel ID
     * @return Status code
     */
    StatusCode connect(int remote_channel_id);
    
    /**
     * @brief Disconnect from a remote channel
     * @param remote_channel_id Remote channel ID
     * @return Status code
     */
    StatusCode disconnect(int remote_channel_id);
    
    /**
     * @brief Send cross-channel data
     * @param data Cross-channel data to send
     * @param destination_channel Destination channel ID
     * @param priority Message priority
     * @return Status code
     */
    StatusCode sendCrossChannelData(const CrossChannelData& data, 
                                  int destination_channel,
                                  MessagePriority priority = MessagePriority::HIGH);
    
    /**
     * @brief Receive cross-channel data
     * @param source_channel Expected source channel ID (-1 for any)
     * @param data Received cross-channel data
     * @param timeout_ms Timeout in milliseconds
     * @return Status code
     */
    StatusCode receiveCrossChannelData(int source_channel, 
                                     CrossChannelData& data,
                                     Milliseconds timeout_ms = 100.0);
    
    /**
     * @brief Send generic message
     * @param message Message to send
     * @return Status code
     */
    StatusCode sendMessage(const CrossChannelMessage& message);
    
    /**
     * @brief Receive generic message
     * @param message Received message
     * @param timeout_ms Timeout in milliseconds
     * @return Status code
     */
    StatusCode receiveMessage(CrossChannelMessage& message, 
                            Milliseconds timeout_ms = 100.0);
    
    /**
     * @brief Broadcast message to all connected channels
     * @param message Message to broadcast
     * @return Status code
     */
    StatusCode broadcast(const CrossChannelMessage& message);
    
    /**
     * @brief Get link quality metrics
     * @param remote_channel_id Remote channel ID
     * @return Link quality metrics
     */
    LinkQualityMetrics getLinkQuality(int remote_channel_id) const;
    
    /**
     * @brief Check if link is healthy
     * @param remote_channel_id Remote channel ID
     * @return true if link is healthy
     */
    bool isLinkHealthy(int remote_channel_id) const;
    
    /**
     * @brief Get connected channels
     * @return Vector of connected channel IDs
     */
    std::vector<int> getConnectedChannels() const;
    
    /**
     * @brief Enable link redundancy
     * @param enable Enable/disable redundant paths
     */
    void enableRedundancy(bool enable);
    
    /**
     * @brief Set encryption key
     * @param key Encryption key
     * @return Status code
     */
    StatusCode setEncryptionKey(const std::vector<uint8_t>& key);
    
    /**
     * @brief Run link integrity test
     * @param remote_channel_id Remote channel ID to test
     * @return true if test passes
     */
    bool runIntegrityTest(int remote_channel_id);
    
    /**
     * @brief Get message queue size
     * @return Number of messages in receive queue
     */
    size_t getMessageQueueSize() const;
    
    /**
     * @brief Clear message queue
     */
    void clearMessageQueue();

private:
    /**
     * @brief Process incoming messages
     */
    void processIncomingMessages();
    
    /**
     * @brief Process outgoing messages
     */
    void processOutgoingMessages();
    
    /**
     * @brief Validate message integrity
     * @param message Message to validate
     * @return true if message is valid
     */
    bool validateMessageIntegrity(const CrossChannelMessage& message);
    
    /**
     * @brief Calculate CRC32 for message
     * @param message Message to calculate CRC for
     * @return CRC32 value
     */
    uint32_t calculateCRC32(const CrossChannelMessage& message);
    
    /**
     * @brief Encrypt message payload
     * @param payload Payload to encrypt
     * @return Encrypted payload
     */
    std::vector<uint8_t> encryptPayload(const std::vector<uint8_t>& payload);
    
    /**
     * @brief Decrypt message payload
     * @param payload Encrypted payload
     * @return Decrypted payload
     */
    std::vector<uint8_t> decryptPayload(const std::vector<uint8_t>& payload);
    
    /**
     * @brief Monitor link quality
     * @param remote_channel_id Remote channel ID
     */
    void monitorLinkQuality(int remote_channel_id);
    
    /**
     * @brief Handle link failure
     * @param remote_channel_id Remote channel ID
     */
    void handleLinkFailure(int remote_channel_id);
    
    /**
     * @brief Send heartbeat message
     * @param remote_channel_id Remote channel ID
     */
    void sendHeartbeat(int remote_channel_id);
    
    /**
     * @brief Serialize cross-channel data
     * @param data Cross-channel data
     * @return Serialized payload
     */
    std::vector<uint8_t> serializeCrossChannelData(const CrossChannelData& data);
    
    /**
     * @brief Deserialize cross-channel data
     * @param payload Serialized payload
     * @param data Cross-channel data output
     * @return true if successful
     */
    bool deserializeCrossChannelData(const std::vector<uint8_t>& payload,
                                   CrossChannelData& data);

    // Local channel ID
    int channel_id_;
    
    // Link configuration
    CrossChannelLinkConfig config_;
    
    // Message queues
    std::priority_queue<CrossChannelMessage> outgoing_queue_;
    std::queue<CrossChannelMessage> incoming_queue_;
    
    // Connected channels
    std::vector<int> connected_channels_;
    std::map<int, LinkQualityMetrics> link_metrics_;
    
    // Message sequencing
    std::atomic<uint32_t> sequence_number_;
    std::map<int, uint32_t> expected_sequence_numbers_;
    
    // Processing threads
    std::unique_ptr<std::thread> rx_thread_;
    std::unique_ptr<std::thread> tx_thread_;
    std::atomic<bool> running_;
    
    // Encryption
    bool encryption_enabled_;
    std::vector<uint8_t> encryption_key_;
    
    // Synchronization
    mutable std::mutex queue_mutex_;
    mutable std::mutex metrics_mutex_;
    std::condition_variable queue_cv_;
};

/**
 * @brief Cross-Channel Data Link Manager
 * 
 * Manages multiple cross-channel data links for a multi-FCC system.
 * 
 * DAL: A (catastrophic failure condition)
 */
class CrossChannelDataLinkManager {
public:
    /**
     * @brief Constructor
     * @param num_channels Number of channels in the system
     */
    explicit CrossChannelDataLinkManager(int num_channels);
    
    ~CrossChannelDataLinkManager() = default;
    
    /**
     * @brief Initialize all data links
     * @param configs Link configurations for each channel
     * @return Status code
     */
    StatusCode initialize(const std::vector<CrossChannelLinkConfig>& configs);
    
    /**
     * @brief Establish full mesh connectivity
     * @return Status code
     */
    StatusCode establishFullMesh();
    
    /**
     * @brief Get data link for a specific channel
     * @param channel_id Channel ID
     * @return Pointer to data link
     */
    std::shared_ptr<CrossChannelDataLink> getDataLink(int channel_id);
    
    /**
     * @brief Broadcast data to all channels
     * @param source_channel Source channel ID
     * @param data Data to broadcast
     * @return Status code
     */
    StatusCode broadcastData(int source_channel, const CrossChannelData& data);
    
    /**
     * @brief Check overall link health
     * @return true if all links are healthy
     */
    bool areAllLinksHealthy() const;
    
    /**
     * @brief Get system-wide link statistics
     * @return Aggregated link quality metrics
     */
    LinkQualityMetrics getSystemLinkMetrics() const;
    
    /**
     * @brief Run system-wide link test
     * @return true if all tests pass
     */
    bool runSystemLinkTest();

private:
    // Number of channels
    int num_channels_;
    
    // Data links for each channel
    std::map<int, std::shared_ptr<CrossChannelDataLink>> data_links_;
    
    // System status
    std::atomic<bool> system_initialized_;
    
    // Synchronization
    mutable std::mutex mutex_;
};

} // namespace ap

// Requirement traceability for DO-178C compliance
AP_REQUIREMENT_TRACE("FCC-1.3.16", "Cross-Channel Data Links");
AP_REQUIREMENT_TRACE("FCC-1.3.17", "High-Integrity Communication");
AP_REQUIREMENT_TRACE("FCC-1.3.18", "Message Priority Handling");
AP_REQUIREMENT_TRACE("FCC-1.3.19", "Link Quality Monitoring");
AP_REQUIREMENT_TRACE("FCC-1.3.20", "Encrypted Communication");

#endif // CROSS_CHANNEL_DATA_LINK_H