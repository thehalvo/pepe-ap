#include "efb_interface.h"
#include "efb_protocol.h"
#include <thread>
#include <atomic>
#include <unordered_map>
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <cstring>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <openssl/ssl.h>
#include <openssl/err.h>

namespace avionics {

using namespace efb_protocol;

class EFBInterface::Impl {
public:
    explicit Impl(const Config& config)
        : config_(config),
          protocol_handler_({
              .enable_encryption = config.use_encryption,
              .encryption_type = EncryptionType::AES_256_GCM,
              .enable_compression = config.enable_compression,
              .compression_type = CompressionType::ZSTD,
              .timeout = config.timeout,
              .heartbeat_interval = std::chrono::milliseconds(1000),
              .require_authentication = true
          }) {

        SSL_library_init();
        SSL_load_error_strings();
        OpenSSL_add_all_algorithms();
    }

    ~Impl() {
        disconnect();
    }

    bool connect() {
        std::lock_guard<std::mutex> lock(connection_mutex_);

        if (connected_) return true;

        // Create socket
        socket_fd_ = socket(AF_INET, SOCK_STREAM, 0);
        if (socket_fd_ < 0) {
            log_error("Failed to create socket");
            return false;
        }

        // Configure socket
        int opt = 1;
        if (setsockopt(socket_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt)) < 0) {
            log_error("Failed to set socket options");
            close(socket_fd_);
            return false;
        }

        // Set timeout
        struct timeval tv;
        tv.tv_sec = config_.timeout.count() / 1000;
        tv.tv_usec = (config_.timeout.count() % 1000) * 1000;
        setsockopt(socket_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        setsockopt(socket_fd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        // Connect
        struct sockaddr_in server_addr{};
        server_addr.sin_family = AF_INET;
        server_addr.sin_port = htons(config_.efb_port);
        if (inet_pton(AF_INET, config_.efb_address.c_str(), &server_addr.sin_addr) <= 0) {
            log_error("Invalid EFB address");
            close(socket_fd_);
            return false;
        }

        if (::connect(socket_fd_, (struct sockaddr*)&server_addr, sizeof(server_addr)) < 0) {
            log_error("Failed to connect to EFB");
            close(socket_fd_);
            return false;
        }

        // Setup SSL if encryption is enabled
        if (config_.use_encryption) {
            if (!setup_ssl()) {
                close(socket_fd_);
                return false;
            }
        }

        // Perform handshake
        if (!protocol_handler_.send_handshake()) {
            log_error("Handshake failed");
            disconnect();
            return false;
        }

        connected_ = true;
        sync_status_ = EFBSyncStatus::SYNCHRONIZED;

        // Start worker threads
        receive_thread_ = std::thread(&Impl::receive_loop, this);
        heartbeat_thread_ = std::thread(&Impl::heartbeat_loop, this);
        sync_thread_ = std::thread(&Impl::sync_loop, this);

        log_info("Connected to EFB");
        return true;
    }

    void disconnect() {
        std::lock_guard<std::mutex> lock(connection_mutex_);

        if (!connected_) return;

        connected_ = false;
        sync_status_ = EFBSyncStatus::DISCONNECTED;

        // Send disconnect message
        protocol_handler_.send_data(MessageType::DISCONNECT, {});

        // Stop threads
        if (receive_thread_.joinable()) receive_thread_.join();
        if (heartbeat_thread_.joinable()) heartbeat_thread_.join();
        if (sync_thread_.joinable()) sync_thread_.join();

        // Cleanup SSL
        if (ssl_) {
            SSL_shutdown(ssl_);
            SSL_free(ssl_);
            ssl_ = nullptr;
        }
        if (ssl_ctx_) {
            SSL_CTX_free(ssl_ctx_);
            ssl_ctx_ = nullptr;
        }

        // Close socket
        if (socket_fd_ >= 0) {
            close(socket_fd_);
            socket_fd_ = -1;
        }

        log_info("Disconnected from EFB");
    }

    bool is_connected() const {
        return connected_ && socket_fd_ >= 0;
    }

    EFBSyncStatus get_sync_status() const {
        return sync_status_;
    }

    bool send_data(EFBDataType type, const std::vector<uint8_t>& data) {
        if (!connected_) return false;

        // Create message
        std::vector<uint8_t> message;
        message.resize(sizeof(EFBDataType));
        memcpy(message.data(), &type, sizeof(EFBDataType));
        message.insert(message.end(), data.begin(), data.end());

        // Send via protocol
        bool result = protocol_handler_.send_data(MessageType::DATA_PUSH, message);
        if (result) {
            statistics_.messages_sent++;
            statistics_.bytes_sent += message.size();
        }

        return result;
    }

    bool request_data(EFBDataType type, const std::string& query) {
        if (!connected_) return false;

        // Create request
        std::vector<uint8_t> request;
        request.resize(sizeof(EFBDataType));
        memcpy(request.data(), &type, sizeof(EFBDataType));

        if (!query.empty()) {
            request.insert(request.end(), query.begin(), query.end());
        }

        return protocol_handler_.send_data(MessageType::DATA_REQUEST, request);
    }

    bool sync_flight_plan(const FlightPlan& plan) {
        if (!connected_) return false;

        auto serialized = DataSerializer::serialize_flight_plan(plan);
        bool result = protocol_handler_.send_data(MessageType::FLIGHT_PLAN_SYNC, serialized);

        if (result) {
            std::lock_guard<std::mutex> lock(data_mutex_);
            cached_flight_plan_ = plan;
            last_sync_time_ = std::chrono::system_clock::now();
        }

        return result;
    }

    std::optional<FlightPlan> get_efb_flight_plan() {
        std::lock_guard<std::mutex> lock(data_mutex_);
        return efb_flight_plan_;
    }

    bool request_chart(const std::string& airport_icao, ChartType type) {
        if (!connected_) return false;

        auto request = DataSerializer::serialize_chart_request(airport_icao, type);
        return protocol_handler_.send_data(MessageType::CHART_REQUEST, request);
    }

    std::vector<ChartData> get_available_charts(const std::string& airport_icao) {
        std::lock_guard<std::mutex> lock(data_mutex_);

        std::vector<ChartData> results;
        for (const auto& [id, chart] : chart_cache_) {
            if (chart.airport_icao == airport_icao) {
                results.push_back(chart);
            }
        }

        return results;
    }

    std::optional<ChartData> get_chart(const std::string& chart_id) {
        std::lock_guard<std::mutex> lock(data_mutex_);

        auto it = chart_cache_.find(chart_id);
        if (it != chart_cache_.end()) {
            return it->second;
        }

        return std::nullopt;
    }

    bool update_weight_balance(const WeightBalanceData& data) {
        if (!connected_) return false;

        auto serialized = DataSerializer::serialize_weight_balance(data);
        bool result = protocol_handler_.send_data(MessageType::WEIGHT_BALANCE_UPDATE, serialized);

        if (result) {
            std::lock_guard<std::mutex> lock(data_mutex_);
            current_weight_balance_ = data;
        }

        return result;
    }

    std::optional<WeightBalanceData> get_weight_balance() {
        std::lock_guard<std::mutex> lock(data_mutex_);
        return current_weight_balance_;
    }

    bool update_performance_data(const PerformanceData& data) {
        if (!connected_) return false;

        auto serialized = DataSerializer::serialize_performance_data(data);
        bool result = protocol_handler_.send_data(MessageType::PERFORMANCE_DATA_UPDATE, serialized);

        if (result) {
            std::lock_guard<std::mutex> lock(data_mutex_);
            current_performance_ = data;
        }

        return result;
    }

    std::optional<PerformanceData> get_performance_data() {
        std::lock_guard<std::mutex> lock(data_mutex_);
        return current_performance_;
    }

    bool sync_weather_data(const WeatherData& data) {
        if (!connected_) return false;

        // Serialize weather data (implementation would depend on WeatherData structure)
        std::vector<uint8_t> serialized;
        // ... serialization code ...

        return protocol_handler_.send_data(MessageType::WEATHER_SYNC, serialized);
    }

    std::vector<NOTAMData> get_relevant_notams(const FlightPlan& plan) {
        std::lock_guard<std::mutex> lock(data_mutex_);

        std::vector<NOTAMData> relevant;
        auto now = std::chrono::system_clock::now();

        // Filter NOTAMs by flight plan route
        for (const auto& notam : notam_cache_) {
            if (notam.effective_time <= now && notam.expiration_time >= now) {
                // Check if NOTAM affects any airport in the flight plan
                bool affects_route = false;

                if (notam.location_icao == plan.departure_airport ||
                    notam.location_icao == plan.destination_airport) {
                    affects_route = true;
                }

                for (const auto& alternate : plan.alternates) {
                    if (notam.location_icao == alternate) {
                        affects_route = true;
                        break;
                    }
                }

                if (affects_route) {
                    relevant.push_back(notam);
                }
            }
        }

        return relevant;
    }

    void register_data_callback(DataCallback callback) {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        data_callbacks_.push_back(callback);
    }

    void register_status_callback(StatusCallback callback) {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        status_callbacks_.push_back(callback);
    }

    Statistics get_statistics() const {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        return statistics_;
    }

    void reset_statistics() {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        statistics_ = Statistics{};
    }

    Config get_config() const {
        return config_;
    }

    void update_config(const Config& config) {
        config_ = config;
        // Update protocol handler config as needed
    }

private:
    Config config_;
    ProtocolHandler protocol_handler_;
    MessageQueue message_queue_;

    // Connection state
    std::atomic<bool> connected_{false};
    std::atomic<EFBSyncStatus> sync_status_{EFBSyncStatus::DISCONNECTED};
    int socket_fd_ = -1;
    SSL_CTX* ssl_ctx_ = nullptr;
    SSL* ssl_ = nullptr;

    // Threading
    std::thread receive_thread_;
    std::thread heartbeat_thread_;
    std::thread sync_thread_;
    mutable std::mutex connection_mutex_;
    mutable std::mutex data_mutex_;
    mutable std::mutex callback_mutex_;
    mutable std::mutex stats_mutex_;

    // Data cache
    std::optional<FlightPlan> cached_flight_plan_;
    std::optional<FlightPlan> efb_flight_plan_;
    std::unordered_map<std::string, ChartData> chart_cache_;
    std::vector<NOTAMData> notam_cache_;
    std::optional<WeightBalanceData> current_weight_balance_;
    std::optional<PerformanceData> current_performance_;
    std::chrono::system_clock::time_point last_sync_time_;

    // Callbacks
    std::vector<DataCallback> data_callbacks_;
    std::vector<StatusCallback> status_callbacks_;

    // Statistics
    mutable Statistics statistics_;

    bool setup_ssl() {
        ssl_ctx_ = SSL_CTX_new(TLS_client_method());
        if (!ssl_ctx_) {
            log_error("Failed to create SSL context");
            return false;
        }

        // Configure SSL options
        SSL_CTX_set_options(ssl_ctx_, SSL_OP_NO_SSLv2 | SSL_OP_NO_SSLv3);
        SSL_CTX_set_verify(ssl_ctx_, SSL_VERIFY_PEER, nullptr);

        ssl_ = SSL_new(ssl_ctx_);
        if (!ssl_) {
            log_error("Failed to create SSL object");
            return false;
        }

        SSL_set_fd(ssl_, socket_fd_);

        if (SSL_connect(ssl_) != 1) {
            log_error("SSL handshake failed");
            return false;
        }

        return true;
    }

    void receive_loop() {
        std::vector<uint8_t> buffer(MAX_PACKET_SIZE);

        while (connected_) {
            ssize_t bytes_received = 0;

            if (ssl_) {
                bytes_received = SSL_read(ssl_, buffer.data(), buffer.size());
            } else {
                bytes_received = recv(socket_fd_, buffer.data(), buffer.size(), 0);
            }

            if (bytes_received > 0) {
                process_received_data(buffer.data(), bytes_received);

                std::lock_guard<std::mutex> lock(stats_mutex_);
                statistics_.messages_received++;
                statistics_.bytes_received += bytes_received;
            } else if (bytes_received == 0) {
                // Connection closed
                log_info("EFB connection closed by remote");
                connected_ = false;
                break;
            } else {
                // Error
                if (errno != EAGAIN && errno != EWOULDBLOCK) {
                    log_error("Receive error: " + std::string(strerror(errno)));
                    connected_ = false;
                    break;
                }
            }
        }
    }

    void heartbeat_loop() {
        while (connected_) {
            std::this_thread::sleep_for(std::chrono::seconds(1));

            if (!protocol_handler_.send_heartbeat()) {
                log_error("Heartbeat failed");
                statistics_.sync_failures++;
            }
        }
    }

    void sync_loop() {
        while (connected_) {
            std::this_thread::sleep_for(config_.sync_interval);

            // Sync data with EFB
            sync_status_ = EFBSyncStatus::SYNCING;
            notify_status_change(EFBSyncStatus::SYNCING);

            bool sync_success = true;

            // Sync flight plan if we have one
            if (cached_flight_plan_) {
                sync_success &= sync_flight_plan(*cached_flight_plan_);
            }

            // Request updated data
            sync_success &= request_data(EFBDataType::WEIGHT_BALANCE, "");
            sync_success &= request_data(EFBDataType::PERFORMANCE_DATA, "");
            sync_success &= request_data(EFBDataType::NOTAMS, "");

            if (sync_success) {
                sync_status_ = EFBSyncStatus::SYNCHRONIZED;
                notify_status_change(EFBSyncStatus::SYNCHRONIZED);

                std::lock_guard<std::mutex> lock(stats_mutex_);
                statistics_.last_sync_time = std::chrono::system_clock::now();
            } else {
                sync_status_ = EFBSyncStatus::ERROR;
                notify_status_change(EFBSyncStatus::ERROR);
                statistics_.sync_failures++;
            }

            // Update sync success rate
            std::lock_guard<std::mutex> lock(stats_mutex_);
            double total_syncs = statistics_.messages_sent - statistics_.sync_failures;
            if (total_syncs > 0) {
                statistics_.sync_success_rate = 1.0 - (statistics_.sync_failures / total_syncs);
            }
        }
    }

    void process_received_data(const uint8_t* data, size_t size) {
        auto packet = protocol_handler_.parse_packet({data, data + size});
        if (!packet) return;

        switch (static_cast<MessageType>(packet->header.message_type)) {
            case MessageType::DATA_RESPONSE:
                handle_data_response(packet->payload);
                break;
            case MessageType::CHART_DATA:
                handle_chart_data(packet->payload);
                break;
            case MessageType::FLIGHT_PLAN_SYNC:
                handle_flight_plan_sync(packet->payload);
                break;
            case MessageType::NOTAM_UPDATE:
                handle_notam_update(packet->payload);
                break;
            // ... handle other message types ...
        }
    }

    void handle_data_response(const std::vector<uint8_t>& payload) {
        if (payload.size() < sizeof(EFBDataType)) return;

        EFBDataType type;
        memcpy(&type, payload.data(), sizeof(EFBDataType));

        std::vector<uint8_t> data(payload.begin() + sizeof(EFBDataType), payload.end());

        // Notify callbacks
        std::lock_guard<std::mutex> lock(callback_mutex_);
        for (const auto& callback : data_callbacks_) {
            callback(type, data);
        }
    }

    void handle_chart_data(const std::vector<uint8_t>& payload) {
        // Deserialize chart data and add to cache
        // ... implementation ...
    }

    void handle_flight_plan_sync(const std::vector<uint8_t>& payload) {
        auto plan = DataSerializer::deserialize_flight_plan(payload);
        if (plan) {
            std::lock_guard<std::mutex> lock(data_mutex_);
            efb_flight_plan_ = plan;
        }
    }

    void handle_notam_update(const std::vector<uint8_t>& payload) {
        // Deserialize NOTAM data and update cache
        // ... implementation ...
    }

    void notify_status_change(EFBSyncStatus status) {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        for (const auto& callback : status_callbacks_) {
            callback(status);
        }
    }

    void log_info(const std::string& message) {
        // Log implementation
    }

    void log_error(const std::string& message) {
        // Log implementation
    }
};

// EFBInterface implementation
EFBInterface::EFBInterface(const Config& config)
    : CertificationBase("EFB Interface", DAL::B),
      pImpl(std::make_unique<Impl>(config)) {
}

EFBInterface::~EFBInterface() = default;

bool EFBInterface::connect() {
    return pImpl->connect();
}

void EFBInterface::disconnect() {
    pImpl->disconnect();
}

bool EFBInterface::is_connected() const {
    return pImpl->is_connected();
}

EFBSyncStatus EFBInterface::get_sync_status() const {
    return pImpl->get_sync_status();
}

bool EFBInterface::send_data(EFBDataType type, const std::vector<uint8_t>& data) {
    return pImpl->send_data(type, data);
}

bool EFBInterface::request_data(EFBDataType type, const std::string& query) {
    return pImpl->request_data(type, query);
}

bool EFBInterface::sync_flight_plan(const FlightPlan& plan) {
    return pImpl->sync_flight_plan(plan);
}

std::optional<FlightPlan> EFBInterface::get_efb_flight_plan() {
    return pImpl->get_efb_flight_plan();
}

bool EFBInterface::request_chart(const std::string& airport_icao, ChartType type) {
    return pImpl->request_chart(airport_icao, type);
}

std::vector<ChartData> EFBInterface::get_available_charts(const std::string& airport_icao) {
    return pImpl->get_available_charts(airport_icao);
}

std::optional<ChartData> EFBInterface::get_chart(const std::string& chart_id) {
    return pImpl->get_chart(chart_id);
}

bool EFBInterface::update_weight_balance(const WeightBalanceData& data) {
    return pImpl->update_weight_balance(data);
}

std::optional<WeightBalanceData> EFBInterface::get_weight_balance() {
    return pImpl->get_weight_balance();
}

bool EFBInterface::update_performance_data(const PerformanceData& data) {
    return pImpl->update_performance_data(data);
}

std::optional<PerformanceData> EFBInterface::get_performance_data() {
    return pImpl->get_performance_data();
}

bool EFBInterface::sync_weather_data(const WeatherData& data) {
    return pImpl->sync_weather_data(data);
}

std::vector<NOTAMData> EFBInterface::get_relevant_notams(const FlightPlan& plan) {
    return pImpl->get_relevant_notams(plan);
}

void EFBInterface::register_data_callback(DataCallback callback) {
    pImpl->register_data_callback(callback);
}

void EFBInterface::register_status_callback(StatusCallback callback) {
    pImpl->register_status_callback(callback);
}

EFBInterface::Statistics EFBInterface::get_statistics() const {
    return pImpl->get_statistics();
}

void EFBInterface::reset_statistics() {
    pImpl->reset_statistics();
}

EFBInterface::Config EFBInterface::get_config() const {
    return pImpl->get_config();
}

void EFBInterface::update_config(const Config& config) {
    pImpl->update_config(config);
}

void EFBInterface::generate_certification_evidence() const {
    // Generate DO-178C compliance evidence
    std::stringstream evidence;
    evidence << "EFB Interface Certification Evidence\n";
    evidence << "=====================================\n";
    evidence << "Component: Electronic Flight Bag Interface\n";
    evidence << "DAL: B\n";
    evidence << "Standards: DO-178C, ARINC 834\n\n";

    auto stats = get_statistics();
    evidence << "Operational Statistics:\n";
    evidence << "- Messages sent: " << stats.messages_sent << "\n";
    evidence << "- Messages received: " << stats.messages_received << "\n";
    evidence << "- Sync success rate: " << std::fixed << std::setprecision(2)
             << (stats.sync_success_rate * 100) << "%\n";
    evidence << "- Average latency: " << stats.average_latency.count() << "ms\n";

    // Store certification evidence
    store_evidence(evidence.str());
}

bool EFBInterface::meets_dal_requirements(DAL level) const {
    // Verify DAL B requirements
    if (level > DAL::B) return false;

    // Check configuration
    auto config = get_config();
    if (!config.use_encryption) return false;

    // Check operational metrics
    auto stats = get_statistics();
    if (stats.sync_success_rate < 0.95) return false;

    return true;
}

}  // namespace avionics