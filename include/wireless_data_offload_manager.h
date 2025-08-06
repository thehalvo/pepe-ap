/**
 * @file wireless_data_offload_manager.h
 * @brief Wireless Data Offload Manager for automated post-flight data transfer
 * 
 * This component provides automated wireless data offload capabilities for
 * efficient transfer of flight data, maintenance logs, and system reports
 * to ground systems via WiFi, cellular, or satellite connections.
 * 
 * DO-178C Level: DAL C (Important maintenance function)
 * ARP4754A: Network security and data integrity requirements
 * 
 * Features:
 * - Automatic network detection and connection
 * - Multiple wireless protocols (WiFi, LTE, satellite)
 * - Secure encrypted data transfer
 * - Bandwidth management and QoS
 * - Resume capability for interrupted transfers
 * - Priority-based data queuing
 */

#ifndef WIRELESS_DATA_OFFLOAD_MANAGER_H
#define WIRELESS_DATA_OFFLOAD_MANAGER_H

#include <memory>
#include <vector>
#include <string>
#include <functional>
#include <chrono>
#include <queue>
#include <map>
#include <atomic>

namespace avionics {

// Forward declarations
namespace interfaces {
    class QuickAccessRecorderInterface;
    class MaintenanceComputerInterface;
}

namespace maintenance {
    class MaintenanceDataDownloadManager;
}

namespace wireless {

/**
 * @brief Wireless network types
 */
enum class NetworkType : uint8_t {
    WIFI_80211AC = 0x00,      // High-speed gate WiFi
    WIFI_80211AX = 0x01,      // WiFi 6 for enhanced performance
    CELLULAR_4G_LTE = 0x02,   // LTE for remote locations
    CELLULAR_5G = 0x03,       // 5G for high-speed transfers
    SATELLITE_KU = 0x04,      // Ku-band satellite
    SATELLITE_KA = 0x05       // Ka-band high-throughput satellite
};

/**
 * @brief Data priority levels
 */
enum class DataPriority : uint8_t {
    CRITICAL = 0x00,     // Safety events, critical faults
    HIGH = 0x01,         // Maintenance alerts, exceedances
    NORMAL = 0x02,       // Routine flight data
    LOW = 0x03          // Historical data, trends
};

/**
 * @brief Offload status
 */
enum class OffloadStatus : uint8_t {
    IDLE = 0x00,
    SCANNING = 0x01,
    CONNECTING = 0x02,
    AUTHENTICATING = 0x03,
    TRANSFERRING = 0x04,
    VERIFYING = 0x05,
    COMPLETE = 0x06,
    FAILED = 0xFF
};

/**
 * @brief Network configuration
 */
struct NetworkConfig {
    NetworkType type;
    std::string ssid;           // For WiFi
    std::string password;       // Encrypted
    std::string apn;           // For cellular
    std::string satellite_id;   // For satellite
    bool auto_connect;
    uint32_t max_bandwidth_kbps;
    std::chrono::seconds timeout;
    uint8_t max_retries;
};

/**
 * @brief Transfer queue item
 */
struct TransferItem {
    std::string item_id;
    std::string source_path;
    std::string destination_url;
    DataPriority priority;
    uint64_t size_bytes;
    std::chrono::system_clock::time_point created_time;
    std::chrono::system_clock::time_point deadline;
    std::map<std::string, std::string> metadata;
    bool compress;
    bool encrypt;
};

/**
 * @brief Transfer session information
 */
struct TransferSession {
    std::string session_id;
    NetworkType network_type;
    std::string network_name;
    OffloadStatus status;
    std::chrono::system_clock::time_point start_time;
    std::chrono::system_clock::time_point end_time;
    uint64_t total_bytes;
    uint64_t transferred_bytes;
    float average_speed_mbps;
    uint32_t items_completed;
    uint32_t items_failed;
    std::vector<std::string> completed_items;
    std::string error_message;
};

/**
 * @brief Network status information
 */
struct NetworkStatus {
    NetworkType type;
    bool connected;
    float signal_strength_dbm;
    float link_quality_percent;
    float bandwidth_mbps;
    std::chrono::milliseconds latency;
    std::string network_name;
    std::string ip_address;
};

/**
 * @brief Security configuration
 */
struct SecurityConfig {
    bool enable_encryption;
    std::string encryption_algorithm;  // AES-256, ChaCha20
    std::string key_management_system;
    bool enable_authentication;
    std::string auth_method;          // Certificate, PSK
    std::string certificate_path;
    bool verify_destination;
    std::vector<std::string> trusted_servers;
};

/**
 * @brief Transfer policy
 */
struct TransferPolicy {
    bool auto_offload_enabled;
    std::vector<NetworkType> preferred_networks;
    std::chrono::seconds scan_interval;
    uint32_t min_signal_strength_dbm;
    uint64_t max_transfer_size_mb;
    std::chrono::hours retention_period;
    bool delete_after_transfer;
    std::map<DataPriority, uint32_t> bandwidth_allocation; // Percentage
};

/**
 * @brief Wireless Data Offload Manager
 */
class WirelessDataOffloadManager {
public:
    WirelessDataOffloadManager();
    ~WirelessDataOffloadManager();

    // Initialization
    bool initialize(const std::map<std::string, std::string>& config);
    void shutdown();
    bool isOperational() const;

    // Network configuration
    bool addNetworkConfig(const NetworkConfig& config);
    bool removeNetworkConfig(NetworkType type, const std::string& network_id);
    std::vector<NetworkConfig> getConfiguredNetworks() const;
    bool setPreferredNetwork(NetworkType type);

    // Security configuration
    bool setSecurityConfig(const SecurityConfig& config);
    SecurityConfig getSecurityConfig() const;
    bool updateCredentials(NetworkType type, const std::string& network_id,
                          const std::string& credentials);

    // Transfer policy
    bool setTransferPolicy(const TransferPolicy& policy);
    TransferPolicy getTransferPolicy() const;

    // Data queuing
    std::string queueDataForTransfer(const TransferItem& item);
    bool cancelTransfer(const std::string& item_id);
    std::vector<TransferItem> getQueuedItems() const;
    uint64_t getQueueSize() const; // Total bytes queued

    // Network operations
    bool startNetworkScan();
    std::vector<NetworkStatus> getAvailableNetworks() const;
    bool connectToNetwork(NetworkType type, const std::string& network_id);
    bool disconnectFromNetwork();
    NetworkStatus getCurrentNetworkStatus() const;

    // Transfer operations
    bool startOffload();
    bool pauseOffload();
    bool resumeOffload();
    bool stopOffload();
    OffloadStatus getOffloadStatus() const;
    TransferSession getCurrentSession() const;
    std::vector<TransferSession> getSessionHistory(size_t limit = 50) const;

    // Integration with data sources
    bool linkToQAR(std::shared_ptr<interfaces::QuickAccessRecorderInterface> qar);
    bool linkToMaintenanceComputer(std::shared_ptr<interfaces::MaintenanceComputerInterface> mc);
    bool linkToDownloadManager(std::shared_ptr<maintenance::MaintenanceDataDownloadManager> dm);

    // Automated operations
    bool enableAutoOffload(bool enable);
    bool scheduleOffload(std::chrono::system_clock::time_point when);
    std::vector<std::chrono::system_clock::time_point> getScheduledOffloads() const;

    // Bandwidth management
    bool setBandwidthLimit(uint32_t limit_kbps);
    uint32_t getBandwidthLimit() const;
    float getCurrentBandwidthUsage() const; // Mbps
    bool setPriorityBandwidthAllocation(const std::map<DataPriority, uint32_t>& allocation);

    // Progress and statistics
    float getTransferProgress() const; // Overall percentage
    std::map<std::string, float> getItemProgress() const; // Per-item progress
    uint64_t getTotalDataTransferred() const; // All-time bytes
    float getAverageTransferSpeed() const; // All-time Mbps
    std::chrono::duration<float> getEstimatedTimeRemaining() const;

    // Error handling and recovery
    std::vector<std::string> getFailedTransfers() const;
    bool retryFailedTransfers();
    bool clearFailedTransfers();
    std::string getLastError() const;

    // Notifications
    using TransferCallback = std::function<void(const std::string& item_id, 
                                               OffloadStatus status, 
                                               float progress)>;
    void setTransferCallback(TransferCallback callback);
    
    using NetworkCallback = std::function<void(NetworkType type, 
                                              bool connected, 
                                              const NetworkStatus& status)>;
    void setNetworkCallback(NetworkCallback callback);

    // DO-178C compliance
    std::string getVersionInfo() const;
    bool performSelfTest();
    std::vector<std::string> getActiveAlerts() const;
    bool validateDataIntegrity(const std::string& item_id) const;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

/**
 * @brief Factory function for creating offload manager
 */
std::unique_ptr<WirelessDataOffloadManager> createWirelessDataOffloadManager();

} // namespace wireless
} // namespace avionics

#endif // WIRELESS_DATA_OFFLOAD_MANAGER_H