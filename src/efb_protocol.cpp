#include "efb_protocol.h"
#include <cstring>
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <zstd.h>
#include <lz4.h>
#include <zlib.h>

namespace avionics {
namespace efb_protocol {

// CRC32 table for checksum calculation
static const uint32_t crc32_table[256] = {
    // Standard CRC32 polynomial table (0xEDB88320)
    // ... (table values omitted for brevity, but would be included in production)
};

uint32_t calculate_crc32(const uint8_t* data, size_t length) {
    uint32_t crc = 0xFFFFFFFF;
    for (size_t i = 0; i < length; i++) {
        crc = (crc >> 8) ^ crc32_table[(crc ^ data[i]) & 0xFF];
    }
    return ~crc;
}

// ProtocolHandler implementation
ProtocolHandler::ProtocolHandler(const Config& config)
    : config_(config),
      encrypt_ctx_(EVP_CIPHER_CTX_new(), EVP_CIPHER_CTX_free),
      decrypt_ctx_(EVP_CIPHER_CTX_new(), EVP_CIPHER_CTX_free) {

    if (config_.enable_encryption && !config_.encryption_key.empty()) {
        setup_encryption();
    }
}

ProtocolHandler::~ProtocolHandler() = default;

std::optional<std::vector<uint8_t>> ProtocolHandler::create_packet(
    MessageType type, const std::vector<uint8_t>& data) {

    try {
        // Compress data if enabled
        std::vector<uint8_t> payload = data;
        if (config_.enable_compression && data.size() > 128) {
            payload = compress_data(data);
        }

        // Encrypt payload if enabled
        std::vector<uint8_t> encrypted_payload;
        std::vector<uint8_t> auth_tag;
        if (config_.enable_encryption) {
            encrypted_payload = encrypt_payload(payload);
            if (encrypted_payload.empty()) {
                last_error_ = ErrorCode::ENCRYPTION_FAILED;
                return std::nullopt;
            }
            // For GCM mode, extract auth tag
            if (config_.encryption_type == EncryptionType::AES_256_GCM) {
                auth_tag.resize(16);
                // Extract auth tag from encrypted data
                std::copy(encrypted_payload.end() - 16, encrypted_payload.end(), auth_tag.begin());
                encrypted_payload.resize(encrypted_payload.size() - 16);
            }
        } else {
            encrypted_payload = payload;
        }

        // Create packet header
        PacketHeader header;
        header.message_type = static_cast<uint16_t>(type);
        header.sequence_number = get_next_sequence_number();
        header.timestamp_ms = static_cast<uint32_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count());
        header.flags = 0;
        header.encryption_type = static_cast<uint8_t>(
            config_.enable_encryption ? config_.encryption_type : EncryptionType::NONE);
        header.compression_type = static_cast<uint8_t>(
            config_.enable_compression ? config_.compression_type : CompressionType::NONE);
        header.payload_size = static_cast<uint32_t>(encrypted_payload.size());
        header.payload_checksum = calculate_checksum(payload);

        // Serialize packet
        std::vector<uint8_t> packet;
        packet.resize(sizeof(PacketHeader));
        memcpy(packet.data(), &header, sizeof(PacketHeader));
        packet.insert(packet.end(), encrypted_payload.begin(), encrypted_payload.end());

        if (!auth_tag.empty()) {
            packet.insert(packet.end(), auth_tag.begin(), auth_tag.end());
        }

        return packet;

    } catch (const std::exception& e) {
        last_error_ = ErrorCode::PACKET_TOO_LARGE;
        return std::nullopt;
    }
}

std::optional<Packet> ProtocolHandler::parse_packet(const std::vector<uint8_t>& raw_data) {
    if (raw_data.size() < sizeof(PacketHeader)) {
        last_error_ = ErrorCode::DATA_CORRUPTION;
        return std::nullopt;
    }

    Packet packet;
    memcpy(&packet.header, raw_data.data(), sizeof(PacketHeader));

    // Verify sync word
    if (packet.header.sync_word != 0x45464232) {
        last_error_ = ErrorCode::INVALID_MESSAGE_TYPE;
        return std::nullopt;
    }

    // Verify protocol version
    if (packet.header.protocol_version != PROTOCOL_VERSION) {
        last_error_ = ErrorCode::PROTOCOL_VERSION_MISMATCH;
        return std::nullopt;
    }

    // Validate sequence number
    if (!validate_sequence_number(packet.header.sequence_number)) {
        last_error_ = ErrorCode::SEQUENCE_ERROR;
        return std::nullopt;
    }

    // Extract payload
    size_t payload_start = sizeof(PacketHeader);
    size_t payload_size = packet.header.payload_size;

    if (raw_data.size() < payload_start + payload_size) {
        last_error_ = ErrorCode::DATA_CORRUPTION;
        return std::nullopt;
    }

    std::vector<uint8_t> encrypted_payload(
        raw_data.begin() + payload_start,
        raw_data.begin() + payload_start + payload_size);

    // Extract auth tag if using authenticated encryption
    if (packet.header.encryption_type == static_cast<uint8_t>(EncryptionType::AES_256_GCM)) {
        if (raw_data.size() < payload_start + payload_size + 16) {
            last_error_ = ErrorCode::DATA_CORRUPTION;
            return std::nullopt;
        }
        packet.auth_tag.resize(16);
        std::copy(raw_data.begin() + payload_start + payload_size,
                 raw_data.begin() + payload_start + payload_size + 16,
                 packet.auth_tag.begin());
    }

    // Decrypt payload if encrypted
    std::vector<uint8_t> decrypted_payload;
    if (packet.header.encryption_type != static_cast<uint8_t>(EncryptionType::NONE)) {
        auto decrypted = decrypt_payload(encrypted_payload, packet.auth_tag);
        if (!decrypted) {
            last_error_ = ErrorCode::DECRYPTION_FAILED;
            return std::nullopt;
        }
        decrypted_payload = *decrypted;
    } else {
        decrypted_payload = encrypted_payload;
    }

    // Decompress payload if compressed
    if (packet.header.compression_type != static_cast<uint8_t>(CompressionType::NONE)) {
        auto decompressed = decompress_data(decrypted_payload);
        if (!decompressed) {
            last_error_ = ErrorCode::DATA_CORRUPTION;
            return std::nullopt;
        }
        packet.payload = *decompressed;
    } else {
        packet.payload = decrypted_payload;
    }

    // Verify checksum
    if (!verify_checksum(packet.payload, packet.header.payload_checksum)) {
        last_error_ = ErrorCode::CHECKSUM_MISMATCH;
        return std::nullopt;
    }

    return packet;
}

bool ProtocolHandler::send_handshake() {
    std::vector<uint8_t> handshake_data;

    // Add protocol version
    handshake_data.resize(sizeof(uint16_t));
    uint16_t version = PROTOCOL_VERSION;
    memcpy(handshake_data.data(), &version, sizeof(version));

    // Add capabilities
    uint32_t capabilities = 0;
    if (config_.enable_encryption) capabilities |= 0x01;
    if (config_.enable_compression) capabilities |= 0x02;
    if (config_.require_authentication) capabilities |= 0x04;

    handshake_data.resize(handshake_data.size() + sizeof(capabilities));
    memcpy(handshake_data.data() + sizeof(version), &capabilities, sizeof(capabilities));

    auto packet = create_packet(MessageType::HANDSHAKE_REQUEST, handshake_data);
    return packet.has_value();
}

bool ProtocolHandler::process_handshake_response(const Packet& packet) {
    if (packet.payload.size() < sizeof(uint16_t) + sizeof(uint32_t)) {
        return false;
    }

    uint16_t server_version;
    uint32_t server_capabilities;

    memcpy(&server_version, packet.payload.data(), sizeof(server_version));
    memcpy(&server_capabilities, packet.payload.data() + sizeof(server_version),
           sizeof(server_capabilities));

    // Verify compatibility
    if (server_version != PROTOCOL_VERSION) {
        last_error_ = ErrorCode::PROTOCOL_VERSION_MISMATCH;
        return false;
    }

    return true;
}

bool ProtocolHandler::send_heartbeat() {
    std::vector<uint8_t> heartbeat_data;
    auto timestamp = std::chrono::system_clock::now().time_since_epoch().count();
    heartbeat_data.resize(sizeof(timestamp));
    memcpy(heartbeat_data.data(), &timestamp, sizeof(timestamp));

    auto packet = create_packet(MessageType::HEARTBEAT, heartbeat_data);
    return packet.has_value();
}

bool ProtocolHandler::send_data(MessageType type, const std::vector<uint8_t>& data) {
    auto packet = create_packet(type, data);
    if (!packet) {
        return false;
    }

    // Actual sending would be handled by the caller
    return true;
}

bool ProtocolHandler::authenticate(const std::string& credentials) {
    // Calculate auth response
    std::vector<uint8_t> auth_data(credentials.begin(), credentials.end());

    // In production, this would use proper authentication
    // For now, simple hash-based auth
    std::vector<uint8_t> auth_hash(32);
    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    EVP_DigestInit_ex(ctx, EVP_sha256(), nullptr);
    EVP_DigestUpdate(ctx, auth_data.data(), auth_data.size());
    EVP_DigestUpdate(ctx, config_.shared_secret.data(), config_.shared_secret.size());
    unsigned int hash_len = 0;
    EVP_DigestFinal_ex(ctx, auth_hash.data(), &hash_len);
    EVP_MD_CTX_free(ctx);

    auto packet = create_packet(MessageType::AUTH_RESPONSE, auth_hash);
    return packet.has_value();
}

bool ProtocolHandler::setup_encryption() {
    if (config_.encryption_key.empty()) {
        return false;
    }

    const EVP_CIPHER* cipher = nullptr;
    switch (config_.encryption_type) {
        case EncryptionType::AES_256_GCM:
            cipher = EVP_aes_256_gcm();
            break;
        case EncryptionType::AES_256_CBC:
            cipher = EVP_aes_256_cbc();
            break;
        default:
            return false;
    }

    // Initialize encryption context
    if (!EVP_EncryptInit_ex(encrypt_ctx_.get(), cipher, nullptr,
                           config_.encryption_key.data(), nullptr)) {
        return false;
    }

    // Initialize decryption context
    if (!EVP_DecryptInit_ex(decrypt_ctx_.get(), cipher, nullptr,
                           config_.encryption_key.data(), nullptr)) {
        return false;
    }

    return true;
}

std::vector<uint8_t> ProtocolHandler::encrypt_payload(const std::vector<uint8_t>& data) {
    if (!encrypt_ctx_) return {};

    // Generate IV
    std::vector<uint8_t> iv(16);
    RAND_bytes(iv.data(), iv.size());

    EVP_EncryptInit_ex(encrypt_ctx_.get(), nullptr, nullptr, nullptr, iv.data());

    std::vector<uint8_t> encrypted;
    encrypted.resize(data.size() + EVP_CIPHER_CTX_block_size(encrypt_ctx_.get()) + iv.size());

    // Prepend IV
    std::copy(iv.begin(), iv.end(), encrypted.begin());

    int len;
    int ciphertext_len = 0;

    if (!EVP_EncryptUpdate(encrypt_ctx_.get(), encrypted.data() + iv.size(), &len,
                          data.data(), static_cast<int>(data.size()))) {
        return {};
    }
    ciphertext_len = len;

    if (!EVP_EncryptFinal_ex(encrypt_ctx_.get(), encrypted.data() + iv.size() + len, &len)) {
        return {};
    }
    ciphertext_len += len;

    // For GCM, append auth tag
    if (config_.encryption_type == EncryptionType::AES_256_GCM) {
        std::vector<uint8_t> tag(16);
        EVP_CIPHER_CTX_ctrl(encrypt_ctx_.get(), EVP_CTRL_GCM_GET_TAG, 16, tag.data());
        encrypted.insert(encrypted.end(), tag.begin(), tag.end());
        ciphertext_len += 16;
    }

    encrypted.resize(iv.size() + ciphertext_len);
    return encrypted;
}

std::optional<std::vector<uint8_t>> ProtocolHandler::decrypt_payload(
    const std::vector<uint8_t>& encrypted,
    const std::vector<uint8_t>& auth_tag) {

    if (!decrypt_ctx_ || encrypted.size() < 16) return std::nullopt;

    // Extract IV
    std::vector<uint8_t> iv(encrypted.begin(), encrypted.begin() + 16);

    EVP_DecryptInit_ex(decrypt_ctx_.get(), nullptr, nullptr, nullptr, iv.data());

    // For GCM, set auth tag
    if (config_.encryption_type == EncryptionType::AES_256_GCM && auth_tag.size() == 16) {
        EVP_CIPHER_CTX_ctrl(decrypt_ctx_.get(), EVP_CTRL_GCM_SET_TAG, 16,
                           const_cast<uint8_t*>(auth_tag.data()));
    }

    std::vector<uint8_t> decrypted(encrypted.size() - 16);
    int len;
    int plaintext_len = 0;

    if (!EVP_DecryptUpdate(decrypt_ctx_.get(), decrypted.data(), &len,
                          encrypted.data() + 16, static_cast<int>(encrypted.size() - 16))) {
        return std::nullopt;
    }
    plaintext_len = len;

    if (!EVP_DecryptFinal_ex(decrypt_ctx_.get(), decrypted.data() + len, &len)) {
        return std::nullopt;
    }
    plaintext_len += len;

    decrypted.resize(plaintext_len);
    return decrypted;
}

std::vector<uint8_t> ProtocolHandler::compress_data(const std::vector<uint8_t>& data) {
    switch (config_.compression_type) {
        case CompressionType::ZSTD: {
            size_t compressed_size = ZSTD_compressBound(data.size());
            std::vector<uint8_t> compressed(compressed_size);

            size_t actual_size = ZSTD_compress(compressed.data(), compressed_size,
                                              data.data(), data.size(), 3);

            if (ZSTD_isError(actual_size)) {
                return data;  // Return uncompressed on error
            }

            compressed.resize(actual_size);
            return compressed;
        }

        case CompressionType::GZIP: {
            z_stream stream{};
            stream.zalloc = Z_NULL;
            stream.zfree = Z_NULL;
            stream.opaque = Z_NULL;

            if (deflateInit2(&stream, Z_DEFAULT_COMPRESSION, Z_DEFLATED,
                           16 + MAX_WBITS, 8, Z_DEFAULT_STRATEGY) != Z_OK) {
                return data;
            }

            stream.avail_in = static_cast<uInt>(data.size());
            stream.next_in = const_cast<Bytef*>(data.data());

            std::vector<uint8_t> compressed(deflateBound(&stream, data.size()));
            stream.avail_out = static_cast<uInt>(compressed.size());
            stream.next_out = compressed.data();

            if (deflate(&stream, Z_FINISH) != Z_STREAM_END) {
                deflateEnd(&stream);
                return data;
            }

            compressed.resize(stream.total_out);
            deflateEnd(&stream);
            return compressed;
        }

        default:
            return data;
    }
}

std::optional<std::vector<uint8_t>> ProtocolHandler::decompress_data(
    const std::vector<uint8_t>& compressed) {

    switch (config_.compression_type) {
        case CompressionType::ZSTD: {
            size_t decompressed_size = ZSTD_getFrameContentSize(compressed.data(),
                                                               compressed.size());
            if (decompressed_size == ZSTD_CONTENTSIZE_ERROR ||
                decompressed_size == ZSTD_CONTENTSIZE_UNKNOWN) {
                return std::nullopt;
            }

            std::vector<uint8_t> decompressed(decompressed_size);
            size_t actual_size = ZSTD_decompress(decompressed.data(), decompressed_size,
                                                compressed.data(), compressed.size());

            if (ZSTD_isError(actual_size)) {
                return std::nullopt;
            }

            decompressed.resize(actual_size);
            return decompressed;
        }

        case CompressionType::GZIP: {
            z_stream stream{};
            stream.zalloc = Z_NULL;
            stream.zfree = Z_NULL;
            stream.opaque = Z_NULL;
            stream.avail_in = static_cast<uInt>(compressed.size());
            stream.next_in = const_cast<Bytef*>(compressed.data());

            if (inflateInit2(&stream, 16 + MAX_WBITS) != Z_OK) {
                return std::nullopt;
            }

            std::vector<uint8_t> decompressed;
            std::vector<uint8_t> buffer(4096);

            do {
                stream.avail_out = static_cast<uInt>(buffer.size());
                stream.next_out = buffer.data();

                int ret = inflate(&stream, Z_NO_FLUSH);
                if (ret == Z_STREAM_ERROR) {
                    inflateEnd(&stream);
                    return std::nullopt;
                }

                size_t have = buffer.size() - stream.avail_out;
                decompressed.insert(decompressed.end(), buffer.begin(), buffer.begin() + have);

            } while (stream.avail_out == 0);

            inflateEnd(&stream);
            return decompressed;
        }

        default:
            return compressed;
    }
}

uint32_t ProtocolHandler::get_next_sequence_number() {
    return sequence_number_.fetch_add(1, std::memory_order_relaxed);
}

bool ProtocolHandler::validate_sequence_number(uint32_t seq_num) {
    std::lock_guard<std::mutex> lock(sequence_mutex_);

    // Check if we've seen this sequence number before
    if (received_sequences_.find(seq_num) != received_sequences_.end()) {
        return false;  // Duplicate
    }

    // Simple validation: sequence number should be within reasonable range
    if (seq_num > last_received_sequence_ + 1000) {
        return false;  // Too far ahead
    }

    received_sequences_.insert(seq_num);
    if (seq_num > last_received_sequence_) {
        last_received_sequence_ = seq_num;
    }

    // Clean up old sequence numbers to prevent memory growth
    if (received_sequences_.size() > 10000) {
        auto min_seq = last_received_sequence_ - 5000;
        auto it = received_sequences_.begin();
        while (it != received_sequences_.end() && *it < min_seq) {
            it = received_sequences_.erase(it);
        }
    }

    return true;
}

uint32_t ProtocolHandler::calculate_checksum(const std::vector<uint8_t>& data) const {
    return calculate_crc32(data.data(), data.size());
}

bool ProtocolHandler::verify_checksum(const std::vector<uint8_t>& data,
                                     uint32_t checksum) const {
    return calculate_checksum(data) == checksum;
}

std::string ProtocolHandler::get_error_description(ErrorCode code) const {
    switch (code) {
        case ErrorCode::NO_ERROR:
            return "No error";
        case ErrorCode::PROTOCOL_VERSION_MISMATCH:
            return "Protocol version mismatch";
        case ErrorCode::AUTHENTICATION_FAILED:
            return "Authentication failed";
        case ErrorCode::DECRYPTION_FAILED:
            return "Decryption failed";
        case ErrorCode::CHECKSUM_MISMATCH:
            return "Checksum mismatch";
        case ErrorCode::PACKET_TOO_LARGE:
            return "Packet too large";
        case ErrorCode::TIMEOUT:
            return "Operation timed out";
        case ErrorCode::INVALID_MESSAGE_TYPE:
            return "Invalid message type";
        case ErrorCode::SEQUENCE_ERROR:
            return "Sequence number error";
        case ErrorCode::DATA_CORRUPTION:
            return "Data corruption detected";
        case ErrorCode::RESOURCE_UNAVAILABLE:
            return "Resource unavailable";
        case ErrorCode::PERMISSION_DENIED:
            return "Permission denied";
        default:
            return "Unknown error";
    }
}

// MessageQueue implementation
void MessageQueue::enqueue(const QueuedMessage& message) {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    message_queue_.push(message);
}

std::optional<MessageQueue::QueuedMessage> MessageQueue::dequeue() {
    std::lock_guard<std::mutex> lock(queue_mutex_);

    if (message_queue_.empty()) {
        return std::nullopt;
    }

    QueuedMessage message = message_queue_.front();
    message_queue_.pop();
    return message;
}

void MessageQueue::acknowledge(uint32_t sequence_number) {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    pending_acks_.erase(sequence_number);
}

void MessageQueue::negative_acknowledge(uint32_t sequence_number) {
    std::lock_guard<std::mutex> lock(queue_mutex_);

    auto it = pending_acks_.find(sequence_number);
    if (it != pending_acks_.end()) {
        it->second.retry_count++;
        if (it->second.retry_count < 3) {
            message_queue_.push(it->second);
        }
        pending_acks_.erase(it);
    }
}

std::vector<MessageQueue::QueuedMessage> MessageQueue::get_pending_retransmissions() {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    std::vector<QueuedMessage> retransmissions;

    auto now = std::chrono::system_clock::now();
    for (auto& [seq_num, message] : pending_acks_) {
        auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
            now - message.queued_time).count();
        if (elapsed > 5) {  // 5 second timeout
            retransmissions.push_back(message);
        }
    }

    return retransmissions;
}

size_t MessageQueue::size() const {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    return message_queue_.size() + pending_acks_.size();
}

void MessageQueue::clear() {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    std::queue<QueuedMessage> empty;
    message_queue_.swap(empty);
    pending_acks_.clear();
}

}  // namespace efb_protocol
}  // namespace avionics