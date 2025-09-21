#pragma once

#include <cstdint>
#include <vector>
#include <string>
#include <memory>
#include <chrono>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <optional>
#include <openssl/evp.h>
#include <openssl/rsa.h>

namespace avionics {

// ARINC 834 compliant EFB protocol implementation
namespace efb_protocol {

constexpr uint32_t PROTOCOL_VERSION = 0x0100;  // Version 1.0
constexpr uint32_t MAX_PACKET_SIZE = 65536;
constexpr uint32_t HEADER_SIZE = 32;

enum class MessageType : uint16_t {
    // Control messages
    HANDSHAKE_REQUEST = 0x0001,
    HANDSHAKE_RESPONSE = 0x0002,
    HEARTBEAT = 0x0003,
    DISCONNECT = 0x0004,
    ERROR_REPORT = 0x0005,
    ACK = 0x0006,
    NACK = 0x0007,

    // Data messages
    DATA_REQUEST = 0x0100,
    DATA_RESPONSE = 0x0101,
    DATA_PUSH = 0x0102,
    DATA_SYNC = 0x0103,

    // Specific data types
    FLIGHT_PLAN_SYNC = 0x0200,
    CHART_REQUEST = 0x0201,
    CHART_DATA = 0x0202,
    WEIGHT_BALANCE_UPDATE = 0x0203,
    PERFORMANCE_DATA_UPDATE = 0x0204,
    WEATHER_SYNC = 0x0205,
    NOTAM_UPDATE = 0x0206,
    CHECKLIST_SYNC = 0x0207,

    // Security
    AUTH_CHALLENGE = 0x0300,
    AUTH_RESPONSE = 0x0301,
    KEY_EXCHANGE = 0x0302
};

enum class EncryptionType : uint8_t {
    NONE = 0x00,
    AES_256_GCM = 0x01,
    AES_256_CBC = 0x02,
    CHACHA20_POLY1305 = 0x03
};

enum class CompressionType : uint8_t {
    NONE = 0x00,
    GZIP = 0x01,
    ZSTD = 0x02,
    LZ4 = 0x03
};

enum class ErrorCode : uint16_t {
    NO_ERROR = 0x0000,
    PROTOCOL_VERSION_MISMATCH = 0x0001,
    AUTHENTICATION_FAILED = 0x0002,
    DECRYPTION_FAILED = 0x0003,
    CHECKSUM_MISMATCH = 0x0004,
    PACKET_TOO_LARGE = 0x0005,
    TIMEOUT = 0x0006,
    INVALID_MESSAGE_TYPE = 0x0007,
    SEQUENCE_ERROR = 0x0008,
    DATA_CORRUPTION = 0x0009,
    RESOURCE_UNAVAILABLE = 0x000A,
    PERMISSION_DENIED = 0x000B
};

#pragma pack(push, 1)
struct PacketHeader {
    uint32_t sync_word = 0x45464232;  // "EFB2"
    uint16_t protocol_version = PROTOCOL_VERSION;
    uint16_t message_type;
    uint32_t sequence_number;
    uint32_t timestamp_ms;  // milliseconds since epoch
    uint16_t flags;
    uint8_t encryption_type;
    uint8_t compression_type;
    uint32_t payload_size;
    uint32_t payload_checksum;
};
#pragma pack(pop)

struct Packet {
    PacketHeader header;
    std::vector<uint8_t> payload;
    std::vector<uint8_t> auth_tag;  // For authenticated encryption
};

class ProtocolHandler {
public:
    struct Config {
        bool enable_encryption = true;
        EncryptionType encryption_type = EncryptionType::AES_256_GCM;
        bool enable_compression = true;
        CompressionType compression_type = CompressionType::ZSTD;
        std::chrono::milliseconds timeout{5000};
        size_t max_retry_count = 3;
        std::chrono::milliseconds heartbeat_interval{1000};
        bool require_authentication = true;
        std::string shared_secret;
        std::vector<uint8_t> encryption_key;
        std::vector<uint8_t> auth_key;
    };

    ProtocolHandler(const Config& config);
    ~ProtocolHandler();

    // Packet creation and parsing
    std::optional<std::vector<uint8_t>> create_packet(MessageType type,
                                                     const std::vector<uint8_t>& data);
    std::optional<Packet> parse_packet(const std::vector<uint8_t>& raw_data);

    // Message handling
    bool send_handshake();
    bool process_handshake_response(const Packet& packet);
    bool send_heartbeat();
    bool send_data(MessageType type, const std::vector<uint8_t>& data);

    // Security
    bool authenticate(const std::string& credentials);
    bool setup_encryption();
    bool rotate_keys();

    // Packet processing
    std::vector<uint8_t> encrypt_payload(const std::vector<uint8_t>& data);
    std::optional<std::vector<uint8_t>> decrypt_payload(const std::vector<uint8_t>& encrypted,
                                                       const std::vector<uint8_t>& auth_tag);
    std::vector<uint8_t> compress_data(const std::vector<uint8_t>& data);
    std::optional<std::vector<uint8_t>> decompress_data(const std::vector<uint8_t>& compressed);

    // Sequence management
    uint32_t get_next_sequence_number();
    bool validate_sequence_number(uint32_t seq_num);

    // Error handling
    ErrorCode get_last_error() const { return last_error_; }
    std::string get_error_description(ErrorCode code) const;

    // Configuration
    Config get_config() const { return config_; }
    void update_config(const Config& config);

private:
    Config config_;
    std::atomic<uint32_t> sequence_number_{0};
    std::atomic<ErrorCode> last_error_{ErrorCode::NO_ERROR};

    // Encryption context
    std::unique_ptr<EVP_CIPHER_CTX, decltype(&EVP_CIPHER_CTX_free)> encrypt_ctx_;
    std::unique_ptr<EVP_CIPHER_CTX, decltype(&EVP_CIPHER_CTX_free)> decrypt_ctx_;

    // Sequence number tracking
    std::mutex sequence_mutex_;
    uint32_t last_received_sequence_ = 0;
    std::set<uint32_t> received_sequences_;

    // Helper methods
    uint32_t calculate_checksum(const std::vector<uint8_t>& data) const;
    bool verify_checksum(const std::vector<uint8_t>& data, uint32_t checksum) const;
};

class MessageQueue {
public:
    struct QueuedMessage {
        MessageType type;
        std::vector<uint8_t> data;
        std::chrono::system_clock::time_point queued_time;
        int retry_count = 0;
        bool requires_ack = true;
    };

    void enqueue(const QueuedMessage& message);
    std::optional<QueuedMessage> dequeue();
    void acknowledge(uint32_t sequence_number);
    void negative_acknowledge(uint32_t sequence_number);
    std::vector<QueuedMessage> get_pending_retransmissions();
    size_t size() const;
    void clear();

private:
    mutable std::mutex queue_mutex_;
    std::queue<QueuedMessage> message_queue_;
    std::map<uint32_t, QueuedMessage> pending_acks_;
};

class DataSerializer {
public:
    // Serialization methods
    static std::vector<uint8_t> serialize_flight_plan(const FlightPlan& plan);
    static std::optional<FlightPlan> deserialize_flight_plan(const std::vector<uint8_t>& data);

    static std::vector<uint8_t> serialize_chart_request(const std::string& icao, ChartType type);
    static std::optional<std::pair<std::string, ChartType>>
        deserialize_chart_request(const std::vector<uint8_t>& data);

    static std::vector<uint8_t> serialize_weight_balance(const WeightBalanceData& wb);
    static std::optional<WeightBalanceData> deserialize_weight_balance(const std::vector<uint8_t>& data);

    static std::vector<uint8_t> serialize_performance_data(const PerformanceData& perf);
    static std::optional<PerformanceData> deserialize_performance_data(const std::vector<uint8_t>& data);

    // Generic serialization helpers
    template<typename T>
    static void write_value(std::vector<uint8_t>& buffer, T value);

    template<typename T>
    static std::optional<T> read_value(const std::vector<uint8_t>& buffer, size_t& offset);

    static void write_string(std::vector<uint8_t>& buffer, const std::string& str);
    static std::optional<std::string> read_string(const std::vector<uint8_t>& buffer, size_t& offset);
};

}  // namespace efb_protocol
}  // namespace avionics