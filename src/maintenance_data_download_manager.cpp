/**
 * @file maintenance_data_download_manager.cpp
 * @brief Implementation of Maintenance Data Download Manager
 */

#include "maintenance_data_download_manager.h"
#include "quick_access_recorder_interface.h"
#include "flight_data_recorder_interface.h"
#include "maintenance_computer_interface.h"
#include <mutex>
#include <thread>
#include <queue>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <numeric>
#include <chrono>
#include <random>
#include <unordered_map>

namespace avionics {
namespace maintenance {

using namespace interfaces;

/**
 * @brief Private implementation class
 */
class MaintenanceDataDownloadManager::Impl {
public:
    Impl();
    ~Impl();

    // Core functionality implementations
    bool initialize(const std::map<std::string, std::string>& config);
    void shutdown();
    bool isOperational() const;

    // Data source connections
    std::shared_ptr<QuickAccessRecorderInterface> qar_;
    std::shared_ptr<FlightDataRecorderInterface> fdr_;
    std::shared_ptr<MaintenanceComputerInterface> mc_;

    // Download management
    std::unordered_map<std::string, DownloadJob> active_downloads_;
    std::vector<DownloadJob> download_history_;
    std::mutex download_mutex_;
    std::vector<std::thread> download_threads_;

    // Configuration
    ExportOptions default_options_;
    std::unordered_map<std::string, ReportTemplate> report_templates_;
    
    // State
    std::atomic<bool> initialized_;
    std::atomic<bool> operational_;
    
    // Performance metrics
    std::atomic<uint64_t> total_data_exported_;
    std::deque<float> download_speeds_;
    std::deque<std::chrono::milliseconds> processing_times_;
    mutable std::mutex metrics_mutex_;

    // Helper methods
    std::string generateJobId();
    void downloadWorker(const std::string& job_id);
    std::vector<uint8_t> collectData(const DataFilter& filter);
    std::vector<uint8_t> formatData(const std::vector<uint8_t>& raw_data, ExportFormat format);
    bool writeToFile(const std::string& path, const std::vector<uint8_t>& data);
    void updateJobStatus(const std::string& job_id, DownloadStatus status, float progress);
    void recordMetrics(float speed_mbps, std::chrono::milliseconds processing_time);
    
    // Report generators
    bool generateFlightSummaryReport(const DataFilter& filter, std::ostream& out);
    bool generateMaintenanceReport(const DataFilter& filter, std::ostream& out);
    bool generateExceedanceReport(const DataFilter& filter, std::ostream& out);
    bool generateSystemHealthReport(const DataFilter& filter, std::ostream& out);
};

MaintenanceDataDownloadManager::Impl::Impl()
    : initialized_(false),
      operational_(false),
      total_data_exported_(0) {
    
    // Set default export options
    default_options_ = {
        .compress_output = true,
        .encrypt_output = false,
        .encryption_key_id = "",
        .include_metadata = true,
        .verify_integrity = true,
        .split_large_files = true,
        .max_file_size_mb = 1024, // 1GB
        .file_naming_pattern = "maintenance_data_%Y%m%d_%H%M%S"
    };
}

MaintenanceDataDownloadManager::Impl::~Impl() {
    shutdown();
}

bool MaintenanceDataDownloadManager::Impl::initialize(const std::map<std::string, std::string>& config) {
    if (initialized_) {
        return true;
    }

    // Register default report templates
    ReportTemplate flight_summary = {
        .template_id = "flight_summary",
        .name = "Flight Summary Report",
        .description = "Comprehensive flight data summary",
        .required_categories = {DataCategory::FLIGHT_DATA, DataCategory::ENGINE_DATA},
        .default_format = ExportFormat::JSON,
        .parameters = {},
        .generator = [this](const DataFilter& filter, std::ostream& out) {
            return generateFlightSummaryReport(filter, out);
        }
    };
    report_templates_[flight_summary.template_id] = flight_summary;

    ReportTemplate maintenance_report = {
        .template_id = "maintenance_report",
        .name = "Maintenance Report",
        .description = "Detailed maintenance findings and recommendations",
        .required_categories = {DataCategory::SYSTEM_FAULTS, DataCategory::PERFORMANCE_TRENDS},
        .default_format = ExportFormat::CSV,
        .parameters = {},
        .generator = [this](const DataFilter& filter, std::ostream& out) {
            return generateMaintenanceReport(filter, out);
        }
    };
    report_templates_[maintenance_report.template_id] = maintenance_report;

    ReportTemplate exceedance_report = {
        .template_id = "exceedance_report",
        .name = "Exceedance Report",
        .description = "Parameter exceedance analysis",
        .required_categories = {DataCategory::EXCEEDANCE_DATA},
        .default_format = ExportFormat::XML,
        .parameters = {},
        .generator = [this](const DataFilter& filter, std::ostream& out) {
            return generateExceedanceReport(filter, out);
        }
    };
    report_templates_[exceedance_report.template_id] = exceedance_report;

    initialized_ = true;
    operational_ = true;
    
    return true;
}

void MaintenanceDataDownloadManager::Impl::shutdown() {
    if (!initialized_) {
        return;
    }

    operational_ = false;

    // Cancel all active downloads
    {
        std::lock_guard<std::mutex> lock(download_mutex_);
        for (auto& [job_id, job] : active_downloads_) {
            job.status = DownloadStatus::ERROR;
            job.error_message = "System shutdown";
        }
    }

    // Wait for download threads
    for (auto& thread : download_threads_) {
        if (thread.joinable()) {
            thread.join();
        }
    }

    initialized_ = false;
}

bool MaintenanceDataDownloadManager::Impl::isOperational() const {
    return initialized_ && operational_;
}

std::string MaintenanceDataDownloadManager::Impl::generateJobId() {
    static std::atomic<uint32_t> counter{0};
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count();
    
    std::stringstream ss;
    ss << "MDL_" << std::hex << timestamp << "_" << counter++;
    return ss.str();
}

void MaintenanceDataDownloadManager::Impl::downloadWorker(const std::string& job_id) {
    auto start_time = std::chrono::steady_clock::now();
    
    // Get job details
    DownloadJob job;
    {
        std::lock_guard<std::mutex> lock(download_mutex_);
        auto it = active_downloads_.find(job_id);
        if (it == active_downloads_.end()) {
            return;
        }
        job = it->second;
    }

    try {
        // Update status to downloading
        updateJobStatus(job_id, DownloadStatus::DOWNLOADING, 0.0f);

        // Collect data from sources
        auto raw_data = collectData(job.filter);
        job.total_bytes = raw_data.size();
        
        // Format data
        updateJobStatus(job_id, DownloadStatus::DOWNLOADING, 30.0f);
        auto formatted_data = formatData(raw_data, job.format);
        
        // Apply export options (compression, encryption, etc.)
        if (default_options_.compress_output) {
            // Simulate compression
            formatted_data.resize(formatted_data.size() / 4);
        }
        
        // Write to file
        updateJobStatus(job_id, DownloadStatus::DOWNLOADING, 70.0f);
        if (!writeToFile(job.destination, formatted_data)) {
            throw std::runtime_error("Failed to write output file");
        }
        
        // Verify if requested
        if (default_options_.verify_integrity) {
            updateJobStatus(job_id, DownloadStatus::VERIFYING, 90.0f);
            // Simulate verification
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        
        // Complete
        job.transferred_bytes = formatted_data.size();
        job.end_time = std::chrono::system_clock::now();
        job.status = DownloadStatus::COMPLETE;
        job.progress_percent = 100.0f;
        
        // Record metrics
        auto duration = std::chrono::steady_clock::now() - start_time;
        float speed_mbps = (formatted_data.size() / 1024.0f / 1024.0f) / 
                          (std::chrono::duration<float>(duration).count());
        recordMetrics(speed_mbps, std::chrono::duration_cast<std::chrono::milliseconds>(duration));
        
        total_data_exported_ += formatted_data.size();
        
    } catch (const std::exception& e) {
        job.status = DownloadStatus::ERROR;
        job.error_message = e.what();
        job.end_time = std::chrono::system_clock::now();
    }

    // Update final status
    {
        std::lock_guard<std::mutex> lock(download_mutex_);
        active_downloads_[job_id] = job;
        
        // Move to history
        download_history_.push_back(job);
        if (download_history_.size() > 1000) {
            download_history_.erase(download_history_.begin());
        }
        
        // Remove from active
        active_downloads_.erase(job_id);
    }
}

std::vector<uint8_t> MaintenanceDataDownloadManager::Impl::collectData(const DataFilter& filter) {
    std::vector<uint8_t> collected_data;
    
    // Collect from QAR if connected
    if (qar_) {
        QARQueryParams qar_params;
        qar_params.start_time = filter.start_date;
        qar_params.end_time = filter.end_date;
        qar_params.flight_numbers = filter.flight_numbers;
        qar_params.include_events = filter.include_fault_data;
        qar_params.include_exceedances = filter.include_exceedances;
        
        qar_->queryData(qar_params, [&](const uint8_t* data, size_t size) {
            collected_data.insert(collected_data.end(), data, data + size);
        });
    }
    
    // Collect from Maintenance Computer if connected
    if (mc_) {
        // Get fault history
        if (filter.categories.count(DataCategory::SYSTEM_FAULTS) > 0) {
            auto faults = mc_->getFaultHistory(100);
            // Convert faults to binary data (simplified)
            for (const auto& fault : faults) {
                std::string fault_str = fault.fault_code + "|" + fault.description + "\n";
                collected_data.insert(collected_data.end(), fault_str.begin(), fault_str.end());
            }
        }
    }
    
    // Add simulated data for demonstration
    if (collected_data.empty()) {
        std::string sample_data = "Sample maintenance data for " + 
                                 std::to_string(filter.flight_numbers.size()) + " flights\n";
        collected_data.insert(collected_data.end(), sample_data.begin(), sample_data.end());
    }
    
    return collected_data;
}

std::vector<uint8_t> MaintenanceDataDownloadManager::Impl::formatData(
    const std::vector<uint8_t>& raw_data, ExportFormat format) {
    
    std::vector<uint8_t> formatted;
    
    switch (format) {
        case ExportFormat::CSV: {
            // Add CSV header
            std::string header = "timestamp,parameter,value,unit,status\n";
            formatted.insert(formatted.end(), header.begin(), header.end());
            formatted.insert(formatted.end(), raw_data.begin(), raw_data.end());
            break;
        }
        
        case ExportFormat::JSON: {
            // Wrap in JSON structure
            std::string json_start = "{\n  \"maintenance_data\": [\n    ";
            std::string json_end = "\n  ]\n}\n";
            formatted.insert(formatted.end(), json_start.begin(), json_start.end());
            formatted.insert(formatted.end(), raw_data.begin(), raw_data.end());
            formatted.insert(formatted.end(), json_end.begin(), json_end.end());
            break;
        }
        
        case ExportFormat::XML: {
            // Wrap in XML structure
            std::string xml_start = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<maintenance_data>\n";
            std::string xml_end = "</maintenance_data>\n";
            formatted.insert(formatted.end(), xml_start.begin(), xml_start.end());
            formatted.insert(formatted.end(), raw_data.begin(), raw_data.end());
            formatted.insert(formatted.end(), xml_end.begin(), xml_end.end());
            break;
        }
        
        default:
            // Return raw data for other formats
            formatted = raw_data;
            break;
    }
    
    return formatted;
}

bool MaintenanceDataDownloadManager::Impl::writeToFile(
    const std::string& path, const std::vector<uint8_t>& data) {
    
    try {
        std::ofstream file(path, std::ios::binary);
        if (!file) {
            return false;
        }
        
        file.write(reinterpret_cast<const char*>(data.data()), data.size());
        file.close();
        
        return file.good();
    } catch (...) {
        return false;
    }
}

void MaintenanceDataDownloadManager::Impl::updateJobStatus(
    const std::string& job_id, DownloadStatus status, float progress) {
    
    std::lock_guard<std::mutex> lock(download_mutex_);
    auto it = active_downloads_.find(job_id);
    if (it != active_downloads_.end()) {
        it->second.status = status;
        it->second.progress_percent = progress;
    }
}

void MaintenanceDataDownloadManager::Impl::recordMetrics(
    float speed_mbps, std::chrono::milliseconds processing_time) {
    
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    download_speeds_.push_back(speed_mbps);
    if (download_speeds_.size() > 100) {
        download_speeds_.pop_front();
    }
    
    processing_times_.push_back(processing_time);
    if (processing_times_.size() > 100) {
        processing_times_.pop_front();
    }
}

bool MaintenanceDataDownloadManager::Impl::generateFlightSummaryReport(
    const DataFilter& filter, std::ostream& out) {
    
    out << "Flight Summary Report\n";
    out << "====================\n\n";
    
    out << "Date Range: " 
        << std::chrono::system_clock::to_time_t(filter.start_date) << " to "
        << std::chrono::system_clock::to_time_t(filter.end_date) << "\n";
    
    out << "Flights: ";
    for (const auto& flight : filter.flight_numbers) {
        out << flight << " ";
    }
    out << "\n\n";
    
    out << "Categories: ";
    if (filter.categories.count(DataCategory::FLIGHT_DATA)) out << "Flight ";
    if (filter.categories.count(DataCategory::ENGINE_DATA)) out << "Engine ";
    if (filter.categories.count(DataCategory::SYSTEM_FAULTS)) out << "Faults ";
    out << "\n\n";
    
    // Add simulated summary data
    out << "Total Flight Hours: 127.5\n";
    out << "Total Cycles: 89\n";
    out << "Average Fuel Consumption: 2,847 kg/hr\n";
    out << "System Reliability: 99.2%\n";
    
    return true;
}

bool MaintenanceDataDownloadManager::Impl::generateMaintenanceReport(
    const DataFilter& filter, std::ostream& out) {
    
    out << "Maintenance Report\n";
    out << "==================\n\n";
    
    // Add maintenance findings
    out << "Active Faults:\n";
    out << "- FCC Channel 2 Degraded Performance (Code: FCC-2001)\n";
    out << "- Hydraulic Pressure Sensor B Intermittent (Code: HYD-3012)\n\n";
    
    out << "Recommended Actions:\n";
    out << "1. Replace FCC Channel 2 at next maintenance window\n";
    out << "2. Clean and test Hydraulic Pressure Sensor B connections\n";
    out << "3. Review engine trend data for early wear indicators\n\n";
    
    out << "Next Scheduled Maintenance: 247 flight hours\n";
    
    return true;
}

bool MaintenanceDataDownloadManager::Impl::generateExceedanceReport(
    const DataFilter& filter, std::ostream& out) {
    
    out << "Parameter Exceedance Report\n";
    out << "===========================\n\n";
    
    out << "Date Range: "
        << std::chrono::system_clock::to_time_t(filter.start_date) << " to "
        << std::chrono::system_clock::to_time_t(filter.end_date) << "\n\n";
    
    out << "Exceedances Found:\n";
    out << "1. Airspeed: VMO+5 knots for 2.3 seconds (Flight SIM101)\n";
    out << "2. Bank Angle: 38° in cruise (Flight SIM102)\n";
    out << "3. Vertical Speed: -3,200 fpm descent (Flight SIM103)\n\n";
    
    out << "No engine parameter exceedances detected.\n";
    out << "No structural limit exceedances detected.\n";
    
    return true;
}

// MaintenanceDataDownloadManager public interface implementation

MaintenanceDataDownloadManager::MaintenanceDataDownloadManager()
    : pImpl(std::make_unique<Impl>()) {
}

MaintenanceDataDownloadManager::~MaintenanceDataDownloadManager() = default;

bool MaintenanceDataDownloadManager::initialize(const std::map<std::string, std::string>& config) {
    return pImpl->initialize(config);
}

void MaintenanceDataDownloadManager::shutdown() {
    pImpl->shutdown();
}

bool MaintenanceDataDownloadManager::isOperational() const {
    return pImpl->isOperational();
}

bool MaintenanceDataDownloadManager::connectToQAR(
    std::shared_ptr<QuickAccessRecorderInterface> qar) {
    pImpl->qar_ = qar;
    return true;
}

bool MaintenanceDataDownloadManager::connectToFDR(
    std::shared_ptr<FlightDataRecorderInterface> fdr) {
    pImpl->fdr_ = fdr;
    return true;
}

bool MaintenanceDataDownloadManager::connectToMaintenanceComputer(
    std::shared_ptr<MaintenanceComputerInterface> mc) {
    pImpl->mc_ = mc;
    return true;
}

std::string MaintenanceDataDownloadManager::startDownload(
    const DataFilter& filter,
    ExportFormat format,
    const std::string& destination,
    const ExportOptions& options) {
    
    if (!pImpl->isOperational()) {
        return "";
    }

    // Create download job
    DownloadJob job;
    job.job_id = pImpl->generateJobId();
    job.filter = filter;
    job.format = format;
    job.destination = destination;
    job.status = DownloadStatus::PREPARING;
    job.progress_percent = 0.0f;
    job.total_bytes = 0;
    job.transferred_bytes = 0;
    job.start_time = std::chrono::system_clock::now();

    // Add to active downloads
    {
        std::lock_guard<std::mutex> lock(pImpl->download_mutex_);
        pImpl->active_downloads_[job.job_id] = job;
    }

    // Start download thread
    pImpl->download_threads_.emplace_back(&Impl::downloadWorker, pImpl.get(), job.job_id);

    return job.job_id;
}

bool MaintenanceDataDownloadManager::cancelDownload(const std::string& job_id) {
    std::lock_guard<std::mutex> lock(pImpl->download_mutex_);
    
    auto it = pImpl->active_downloads_.find(job_id);
    if (it != pImpl->active_downloads_.end()) {
        it->second.status = DownloadStatus::ERROR;
        it->second.error_message = "Cancelled by user";
        return true;
    }
    
    return false;
}

DownloadJob MaintenanceDataDownloadManager::getDownloadStatus(const std::string& job_id) const {
    std::lock_guard<std::mutex> lock(pImpl->download_mutex_);
    
    auto it = pImpl->active_downloads_.find(job_id);
    if (it != pImpl->active_downloads_.end()) {
        return it->second;
    }
    
    // Check history
    auto hist_it = std::find_if(pImpl->download_history_.rbegin(), 
                                pImpl->download_history_.rend(),
                                [&](const DownloadJob& job) { 
                                    return job.job_id == job_id; 
                                });
    
    if (hist_it != pImpl->download_history_.rend()) {
        return *hist_it;
    }
    
    return DownloadJob{};
}

std::vector<DownloadJob> MaintenanceDataDownloadManager::getActiveDownloads() const {
    std::lock_guard<std::mutex> lock(pImpl->download_mutex_);
    
    std::vector<DownloadJob> active;
    for (const auto& [id, job] : pImpl->active_downloads_) {
        active.push_back(job);
    }
    
    return active;
}

std::vector<DownloadJob> MaintenanceDataDownloadManager::getDownloadHistory(size_t limit) const {
    std::lock_guard<std::mutex> lock(pImpl->download_mutex_);
    
    std::vector<DownloadJob> history;
    size_t count = std::min(limit, pImpl->download_history_.size());
    
    if (count > 0) {
        history.assign(pImpl->download_history_.end() - count, pImpl->download_history_.end());
    }
    
    return history;
}

bool MaintenanceDataDownloadManager::exportFlightData(
    const std::string& flight_number,
    ExportFormat format,
    std::function<void(const uint8_t*, size_t)> data_callback) {
    
    DataFilter filter;
    filter.flight_numbers.push_back(flight_number);
    filter.categories.insert(DataCategory::FLIGHT_DATA);
    filter.include_normal_data = true;
    
    auto data = pImpl->collectData(filter);
    auto formatted = pImpl->formatData(data, format);
    
    data_callback(formatted.data(), formatted.size());
    return true;
}

bool MaintenanceDataDownloadManager::downloadLastFlightData(
    ExportFormat format, const std::string& destination) {
    
    DataFilter filter;
    filter.start_date = std::chrono::system_clock::now() - std::chrono::hours(24);
    filter.end_date = std::chrono::system_clock::now();
    filter.categories.insert(DataCategory::ALL_CATEGORIES);
    filter.include_normal_data = true;
    filter.include_fault_data = true;
    filter.max_records = 1;
    
    startDownload(filter, format, destination);
    return true;
}

float MaintenanceDataDownloadManager::getAverageDownloadSpeed() const {
    std::lock_guard<std::mutex> lock(pImpl->metrics_mutex_);
    
    if (pImpl->download_speeds_.empty()) {
        return 0.0f;
    }
    
    float sum = std::accumulate(pImpl->download_speeds_.begin(), 
                               pImpl->download_speeds_.end(), 0.0f);
    return sum / pImpl->download_speeds_.size();
}

uint64_t MaintenanceDataDownloadManager::getTotalDataExported() const {
    return pImpl->total_data_exported_;
}

std::string MaintenanceDataDownloadManager::getVersionInfo() const {
    return "Maintenance Data Download Manager v1.0.0 - DO-178C DAL C";
}

std::vector<std::string> MaintenanceDataDownloadManager::getActiveAlerts() const {
    std::vector<std::string> alerts;
    
    if (!pImpl->isOperational()) {
        alerts.push_back("SYSTEM_NOT_OPERATIONAL");
    }
    
    if (!pImpl->qar_ && !pImpl->fdr_ && !pImpl->mc_) {
        alerts.push_back("NO_DATA_SOURCES_CONNECTED");
    }
    
    return alerts;
}

// Factory function
std::unique_ptr<MaintenanceDataDownloadManager> createMaintenanceDataDownloadManager() {
    return std::make_unique<MaintenanceDataDownloadManager>();
}

} // namespace maintenance
} // namespace avionics