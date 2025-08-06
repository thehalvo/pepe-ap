/**
 * @file maintenance_data_download_manager.h
 * @brief Maintenance Data Download Manager for structured export of aircraft data
 * 
 * This component provides comprehensive maintenance data download capabilities,
 * integrating with QAR, FDR, and maintenance computer systems to export
 * structured data for maintenance analysis, troubleshooting, and reporting.
 * 
 * DO-178C Level: DAL C (Important maintenance function)
 * ARP4754A: Integration with multiple data sources
 * 
 * Features:
 * - Multiple export formats (CSV, JSON, XML, Parquet)
 * - Filtered data queries by date, flight, system, or fault type
 * - Automated report generation
 * - Data integrity verification
 * - Batch export capabilities
 */

#ifndef MAINTENANCE_DATA_DOWNLOAD_MANAGER_H
#define MAINTENANCE_DATA_DOWNLOAD_MANAGER_H

#include <memory>
#include <vector>
#include <string>
#include <functional>
#include <chrono>
#include <map>
#include <set>

namespace avionics {

// Forward declarations
namespace interfaces {
    class QuickAccessRecorderInterface;
    class FlightDataRecorderInterface;
    class MaintenanceComputerInterface;
}

namespace maintenance {

/**
 * @brief Maintenance data categories
 */
enum class DataCategory : uint8_t {
    FLIGHT_DATA = 0x01,
    ENGINE_DATA = 0x02,
    SYSTEM_FAULTS = 0x04,
    PERFORMANCE_TRENDS = 0x08,
    CONFIGURATION_DATA = 0x10,
    CALIBRATION_DATA = 0x20,
    EXCEEDANCE_DATA = 0x40,
    ALL_CATEGORIES = 0xFF
};

/**
 * @brief Export format options
 */
enum class ExportFormat : uint8_t {
    CSV = 0x00,          // Comma-separated values
    JSON = 0x01,         // JavaScript Object Notation
    XML = 0x02,          // Extensible Markup Language
    PARQUET = 0x03,      // Apache Parquet for big data
    ARINC_624 = 0x04,    // Standard maintenance format
    CUSTOM_BINARY = 0x05 // Proprietary binary format
};

/**
 * @brief Download status
 */
enum class DownloadStatus : uint8_t {
    IDLE = 0x00,
    PREPARING = 0x01,
    DOWNLOADING = 0x02,
    VERIFYING = 0x03,
    COMPLETE = 0x04,
    ERROR = 0xFF
};

/**
 * @brief Data filter criteria
 */
struct DataFilter {
    std::chrono::system_clock::time_point start_date;
    std::chrono::system_clock::time_point end_date;
    std::vector<std::string> flight_numbers;
    std::vector<std::string> aircraft_systems;
    std::set<DataCategory> categories;
    std::vector<std::string> fault_codes;
    bool include_normal_data;
    bool include_fault_data;
    bool include_exceedances;
    uint32_t max_records;
};

/**
 * @brief Download job information
 */
struct DownloadJob {
    std::string job_id;
    DataFilter filter;
    ExportFormat format;
    std::string destination;
    DownloadStatus status;
    float progress_percent;
    uint64_t total_bytes;
    uint64_t transferred_bytes;
    std::chrono::system_clock::time_point start_time;
    std::chrono::system_clock::time_point end_time;
    std::string error_message;
    std::map<std::string, std::string> metadata;
};

/**
 * @brief Maintenance report template
 */
struct ReportTemplate {
    std::string template_id;
    std::string name;
    std::string description;
    std::vector<DataCategory> required_categories;
    ExportFormat default_format;
    std::map<std::string, std::string> parameters;
    std::function<bool(const DataFilter&, std::ostream&)> generator;
};

/**
 * @brief Data export options
 */
struct ExportOptions {
    bool compress_output;
    bool encrypt_output;
    std::string encryption_key_id;
    bool include_metadata;
    bool verify_integrity;
    bool split_large_files;
    uint64_t max_file_size_mb;
    std::string file_naming_pattern;
};

/**
 * @brief Maintenance Data Download Manager
 */
class MaintenanceDataDownloadManager {
public:
    MaintenanceDataDownloadManager();
    ~MaintenanceDataDownloadManager();

    // Initialization
    bool initialize(const std::map<std::string, std::string>& config);
    void shutdown();
    bool isOperational() const;

    // Data source integration
    bool connectToQAR(std::shared_ptr<interfaces::QuickAccessRecorderInterface> qar);
    bool connectToFDR(std::shared_ptr<interfaces::FlightDataRecorderInterface> fdr);
    bool connectToMaintenanceComputer(std::shared_ptr<interfaces::MaintenanceComputerInterface> mc);

    // Download operations
    std::string startDownload(const DataFilter& filter, 
                             ExportFormat format,
                             const std::string& destination,
                             const ExportOptions& options = {});
    bool cancelDownload(const std::string& job_id);
    DownloadJob getDownloadStatus(const std::string& job_id) const;
    std::vector<DownloadJob> getActiveDownloads() const;
    std::vector<DownloadJob> getDownloadHistory(size_t limit = 50) const;

    // Batch operations
    std::vector<std::string> startBatchDownload(const std::vector<DataFilter>& filters,
                                               ExportFormat format,
                                               const std::string& destination_dir,
                                               const ExportOptions& options = {});

    // Quick export functions
    bool exportFlightData(const std::string& flight_number,
                         ExportFormat format,
                         std::function<void(const uint8_t*, size_t)> data_callback);
    bool exportSystemFaults(const std::string& system_name,
                           const DataFilter& filter,
                           std::function<void(const uint8_t*, size_t)> data_callback);
    bool exportPerformanceTrends(const DataFilter& filter,
                                std::function<void(const uint8_t*, size_t)> data_callback);
    bool exportExceedanceReport(const DataFilter& filter,
                               std::function<void(const uint8_t*, size_t)> data_callback);

    // Report generation
    bool registerReportTemplate(const ReportTemplate& template_info);
    std::vector<std::string> getAvailableReports() const;
    bool generateReport(const std::string& template_id,
                       const DataFilter& filter,
                       const std::string& output_file);

    // Data query and preview
    uint64_t estimateDownloadSize(const DataFilter& filter) const;
    std::vector<std::string> previewData(const DataFilter& filter, size_t limit = 100) const;
    std::map<std::string, uint32_t> getDataStatistics(const DataFilter& filter) const;

    // Format conversion
    bool convertFormat(const std::string& input_file,
                      ExportFormat from_format,
                      ExportFormat to_format,
                      const std::string& output_file);

    // Data validation
    bool validateExportedFile(const std::string& file_path, ExportFormat format) const;
    std::string calculateChecksum(const std::string& file_path) const;

    // Configuration
    void setDefaultExportOptions(const ExportOptions& options);
    ExportOptions getDefaultExportOptions() const;
    std::vector<ExportFormat> getSupportedFormats() const;

    // Maintenance shortcuts
    bool downloadLastFlightData(ExportFormat format, const std::string& destination);
    bool downloadTodaysData(ExportFormat format, const std::string& destination);
    bool downloadActiveeFaults(ExportFormat format, const std::string& destination);

    // Performance monitoring
    float getAverageDownloadSpeed() const; // MB/s
    uint64_t getTotalDataExported() const; // Bytes
    std::chrono::milliseconds getAverageProcessingTime() const;

    // DO-178C compliance
    std::string getVersionInfo() const;
    bool performSelfTest();
    std::vector<std::string> getActiveAlerts() const;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

/**
 * @brief Factory function for creating download manager
 */
std::unique_ptr<MaintenanceDataDownloadManager> createMaintenanceDataDownloadManager();

} // namespace maintenance
} // namespace avionics

// Bitwise operations for DataCategory
inline avionics::maintenance::DataCategory operator|(
    avionics::maintenance::DataCategory lhs,
    avionics::maintenance::DataCategory rhs) {
    return static_cast<avionics::maintenance::DataCategory>(
        static_cast<uint8_t>(lhs) | static_cast<uint8_t>(rhs));
}

inline avionics::maintenance::DataCategory operator&(
    avionics::maintenance::DataCategory lhs,
    avionics::maintenance::DataCategory rhs) {
    return static_cast<avionics::maintenance::DataCategory>(
        static_cast<uint8_t>(lhs) & static_cast<uint8_t>(rhs));
}

#endif // MAINTENANCE_DATA_DOWNLOAD_MANAGER_H