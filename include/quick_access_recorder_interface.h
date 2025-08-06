/**
 * @file quick_access_recorder_interface.h
 * @brief Quick Access Recorder (QAR) interface for efficient flight data retrieval
 * 
 * This interface implements ARINC 767A QAR functionality for post-flight data access,
 * maintenance troubleshooting, and Flight Operations Quality Assurance (FOQA) programs.
 * Supports high-speed data download and wireless offload capabilities.
 * 
 * DO-178C Level: DAL B (Non-flight-critical maintenance function)
 * ARP4754A: System integration with FDR and maintenance systems
 * 
 * Performance Requirements:
 * - Download rate: >= 1 MB/s (wired), >= 100 KB/s (wireless)
 * - Data compression: 4:1 typical for flight parameters
 * - Storage capacity: Minimum 25 flight hours at full parameter set
 * - Access time: < 5 seconds to begin data transfer
 */

#ifndef QUICK_ACCESS_RECORDER_INTERFACE_H
#define QUICK_ACCESS_RECORDER_INTERFACE_H

#include <cstdint>
#include <vector>
#include <memory>
#include <functional>
#include <chrono>
#include <string>
#include <map>

namespace avionics {
namespace interfaces {

// Forward declarations
class FlightDataRecorderInterface;
class MaintenanceComputerInterface;

/**
 * @brief QAR data format types
 */
enum class QARDataFormat : uint8_t {
    RAW_BINARY = 0x00,      // Uncompressed binary format
    COMPRESSED = 0x01,      // LZ4 compressed format
    ARINC_717 = 0x02,       // Standard ARINC 717 format
    CSV_EXPORT = 0x03,      // Human-readable CSV format
    JSON_EXPORT = 0x04,     // Structured JSON format
    PARQUET = 0x05          // Apache Parquet for data analytics
};

/**
 * @brief QAR download protocol types
 */
enum class QARProtocol : uint8_t {
    ETHERNET = 0x00,        // High-speed Ethernet download
    USB_3_0 = 0x01,         // USB 3.0 direct connection
    WIFI_802_11AC = 0x02,   // Wireless AC for gate download
    CELLULAR_LTE = 0x03,    // LTE for remote download
    SATELLITE = 0x04        // Satellite link for remote ops
};

/**
 * @brief QAR operational status
 */
enum class QARStatus : uint8_t {
    IDLE = 0x00,
    RECORDING = 0x01,
    DOWNLOADING = 0x02,
    COMPRESSING = 0x03,
    TRANSMITTING = 0x04,
    ERROR = 0xFF
};

/**
 * @brief Flight segment markers for data organization
 */
enum class FlightSegment : uint8_t {
    PRE_FLIGHT = 0x00,
    ENGINE_START = 0x01,
    TAXI_OUT = 0x02,
    TAKEOFF = 0x03,
    CLIMB = 0x04,
    CRUISE = 0x05,
    DESCENT = 0x06,
    APPROACH = 0x07,
    LANDING = 0x08,
    TAXI_IN = 0x09,
    ENGINE_SHUTDOWN = 0x0A,
    POST_FLIGHT = 0x0B
};

/**
 * @brief QAR download session information
 */
struct QARDownloadSession {
    std::string session_id;
    std::chrono::system_clock::time_point start_time;
    std::chrono::system_clock::time_point end_time;
    QARProtocol protocol;
    QARDataFormat format;
    uint64_t bytes_transferred;
    uint32_t flights_included;
    bool compressed;
    double compression_ratio;
    std::string destination;
    std::map<std::string, std::string> metadata;
};

/**
 * @brief Flight data query parameters
 */
struct QARQueryParams {
    std::chrono::system_clock::time_point start_time;
    std::chrono::system_clock::time_point end_time;
    std::vector<std::string> flight_numbers;
    std::vector<std::string> parameter_groups;
    std::vector<FlightSegment> segments;
    uint32_t sampling_rate_hz;  // Downsampling rate if needed
    bool include_events;
    bool include_faults;
    bool include_exceedances;
};

/**
 * @brief Wireless offload configuration
 */
struct WirelessOffloadConfig {
    bool auto_offload_enabled;
    QARProtocol preferred_protocol;
    std::string ssid;  // For WiFi
    std::string apn;   // For cellular
    uint32_t max_bandwidth_kbps;
    std::chrono::seconds retry_interval;
    uint8_t max_retries;
    bool encrypt_transmission;
    std::string encryption_key_id;
};

/**
 * @brief Parameter recording configuration
 */
struct QARParameterConfig {
    std::string parameter_id;
    std::string source_bus;  // ARINC 429/629, etc.
    uint16_t label;          // ARINC label if applicable
    float sample_rate_hz;
    bool compression_enabled;
    std::string engineering_units;
    float min_value;
    float max_value;
    float resolution;
};

/**
 * @brief Quick Access Recorder Interface
 */
class QuickAccessRecorderInterface {
public:
    QuickAccessRecorderInterface() = default;
    virtual ~QuickAccessRecorderInterface() = default;

    // Initialization and configuration
    virtual bool initialize(const std::map<std::string, std::string>& config) = 0;
    virtual void shutdown() = 0;
    virtual bool isOperational() const = 0;
    virtual QARStatus getStatus() const = 0;

    // Recording control
    virtual bool startRecording(const std::string& flight_number) = 0;
    virtual bool stopRecording() = 0;
    virtual bool markFlightSegment(FlightSegment segment) = 0;
    virtual bool markEvent(const std::string& event_id, const std::map<std::string, std::string>& data) = 0;

    // Parameter configuration
    virtual bool configureParameter(const QARParameterConfig& config) = 0;
    virtual bool removeParameter(const std::string& parameter_id) = 0;
    virtual std::vector<QARParameterConfig> getParameterList() const = 0;

    // Data query and retrieval
    virtual std::vector<std::string> getAvailableFlights() const = 0;
    virtual bool queryData(const QARQueryParams& params, 
                          std::function<void(const uint8_t*, size_t)> data_callback) = 0;
    virtual uint64_t getEstimatedDataSize(const QARQueryParams& params) const = 0;

    // Download operations
    virtual bool startDownload(const QARQueryParams& params,
                             QARProtocol protocol,
                             QARDataFormat format,
                             const std::string& destination) = 0;
    virtual bool cancelDownload() = 0;
    virtual float getDownloadProgress() const = 0;
    virtual QARDownloadSession getCurrentDownloadSession() const = 0;
    virtual std::vector<QARDownloadSession> getDownloadHistory(size_t limit = 10) const = 0;

    // Wireless offload operations
    virtual bool configureWirelessOffload(const WirelessOffloadConfig& config) = 0;
    virtual bool startWirelessOffload() = 0;
    virtual bool stopWirelessOffload() = 0;
    virtual bool isWirelessOffloadActive() const = 0;
    virtual std::chrono::system_clock::time_point getLastOffloadTime() const = 0;

    // Maintenance data export
    virtual bool exportMaintenanceReport(const std::string& flight_number,
                                       QARDataFormat format,
                                       std::function<void(const uint8_t*, size_t)> data_callback) = 0;
    virtual bool exportExceedanceReport(const QARQueryParams& params,
                                      std::function<void(const uint8_t*, size_t)> data_callback) = 0;
    virtual bool exportEventLog(const QARQueryParams& params,
                              std::function<void(const uint8_t*, size_t)> data_callback) = 0;

    // Storage management
    virtual uint64_t getTotalStorageCapacity() const = 0;
    virtual uint64_t getUsedStorage() const = 0;
    virtual bool purgeOldData(std::chrono::system_clock::time_point before_date) = 0;
    virtual bool backupToExternalStorage(const std::string& backup_path) = 0;

    // Performance monitoring
    virtual float getRecordingDataRate() const = 0;  // MB/s
    virtual float getCompressionRatio() const = 0;
    virtual uint32_t getDroppedFrameCount() const = 0;
    virtual std::chrono::milliseconds getAverageAccessTime() const = 0;

    // Integration with other systems
    virtual bool linkToFDR(std::shared_ptr<FlightDataRecorderInterface> fdr) = 0;
    virtual bool linkToMaintenanceComputer(std::shared_ptr<MaintenanceComputerInterface> mc) = 0;

    // DO-178C compliance
    virtual std::string getVersionInfo() const = 0;
    virtual bool performBuiltInTest() = 0;
    virtual std::vector<std::string> getActiveAlerts() const = 0;
};

/**
 * @brief Factory function for creating QAR interface instances
 */
std::unique_ptr<QuickAccessRecorderInterface> createQuickAccessRecorder(
    const std::string& implementation_type = "standard");

} // namespace interfaces
} // namespace avionics

#endif // QUICK_ACCESS_RECORDER_INTERFACE_H