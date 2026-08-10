/**
 * @file quick_access_recorder_sim_driver.cpp
 * @brief Implementation of QAR simulation driver
 */

#include "quick_access_recorder_sim_driver.h"
#include <algorithm>
#include <cstring>
#include <sstream>
#include <iomanip>
#include <chrono>

namespace avionics {
namespace drivers {

using namespace interfaces;

QuickAccessRecorderSimDriver::QuickAccessRecorderSimDriver()
    : initialized_(false),
      status_(QARStatus::IDLE),
      recording_(false),
      downloading_(false),
      wireless_offload_active_(false),
      storage_capacity_bytes_(32ULL * 1024 * 1024 * 1024), // 32 GB default
      download_progress_(0.0f),
      recording_rate_mbps_(0.0f),
      compression_ratio_(4.0f),
      dropped_frames_(0),
      storage_failed_(false),
      corruption_rate_(0.0f),
      sim_speed_(1.0f),
      rng_(std::chrono::steady_clock::now().time_since_epoch().count()) {
    
    // Default network conditions
    network_conditions_ = {
        .connected = false,
        .signal_strength_dbm = -70.0f,
        .bandwidth_mbps = 10.0f,
        .packet_loss_rate = 0.01f,
        .latency = std::chrono::milliseconds(50)
    };

    // Generate some historical flight data
    auto now = std::chrono::system_clock::now();
    for (int i = 1; i <= 5; ++i) {
        auto flight_time = now - std::chrono::hours(24 * i);
        std::stringstream ss;
        ss << "SIM" << std::setfill('0') << std::setw(3) << (100 + i);
        stored_flights_.push_back(generateHistoricalFlight(ss.str(), flight_time));
    }
}

QuickAccessRecorderSimDriver::~QuickAccessRecorderSimDriver() {
    shutdown();
}

bool QuickAccessRecorderSimDriver::initialize(const std::map<std::string, std::string>& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (initialized_) {
        return true;
    }

    // Parse configuration
    auto it = config.find("storage_capacity_gb");
    if (it != config.end()) {
        storage_capacity_bytes_ = std::stoull(it->second) * 1024ULL * 1024ULL * 1024ULL;
    }

    // Configure default parameters for recording
    QARParameterConfig default_params[] = {
        {"altitude", "ARINC429", 203, 4.0f, true, "feet", -2000.0f, 50000.0f, 1.0f},
        {"airspeed", "ARINC429", 206, 4.0f, true, "knots", 0.0f, 500.0f, 0.5f},
        {"heading", "ARINC429", 314, 4.0f, true, "degrees", 0.0f, 360.0f, 0.1f},
        {"pitch", "ARINC429", 324, 10.0f, true, "degrees", -90.0f, 90.0f, 0.01f},
        {"roll", "ARINC429", 325, 10.0f, true, "degrees", -180.0f, 180.0f, 0.01f},
        {"engine_n1_left", "ARINC429", 342, 2.0f, true, "percent", 0.0f, 110.0f, 0.1f},
        {"engine_n1_right", "ARINC429", 343, 2.0f, true, "percent", 0.0f, 110.0f, 0.1f},
        {"flap_position", "ARINC429", 271, 1.0f, true, "degrees", 0.0f, 40.0f, 1.0f},
        {"gear_position", "ARINC429", 273, 1.0f, false, "enum", 0.0f, 2.0f, 1.0f},
        {"autopilot_mode", "ARINC629", 801, 1.0f, false, "enum", 0.0f, 15.0f, 1.0f}
    };

    for (const auto& param : default_params) {
        parameters_[param.parameter_id] = param;
    }

    initialized_ = true;
    status_ = QARStatus::IDLE;

    return true;
}

void QuickAccessRecorderSimDriver::shutdown() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!initialized_) {
            return;
        }
        recording_ = false;
        downloading_ = false;
        wireless_offload_active_ = false;
    }

    if (download_thread_.joinable()) {
        download_thread_.join();
    }
    if (offload_thread_.joinable()) {
        offload_thread_.join();
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        initialized_ = false;
        status_ = QARStatus::IDLE;
    }
}

bool QuickAccessRecorderSimDriver::isOperational() const {
    return initialized_ && !storage_failed_;
}

QARStatus QuickAccessRecorderSimDriver::getStatus() const {
    return status_;
}

bool QuickAccessRecorderSimDriver::startRecording(const std::string& flight_number) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_ || recording_ || storage_failed_) {
        return false;
    }

    current_flight_ = std::make_unique<SimulatedFlight>();
    current_flight_->flight_number = flight_number;
    current_flight_->start_time = std::chrono::system_clock::now();
    current_flight_->data_size = 0;

    recording_ = true;
    status_ = QARStatus::RECORDING;
    recording_rate_mbps_ = 0.5f; // Typical recording rate

    return true;
}

bool QuickAccessRecorderSimDriver::stopRecording() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!recording_ || !current_flight_) {
        return false;
    }

    current_flight_->end_time = std::chrono::system_clock::now();
    
    // Generate simulated parameter data
    auto duration = std::chrono::duration_cast<std::chrono::seconds>(
        current_flight_->end_time - current_flight_->start_time).count();
    duration = std::max<int64_t>(duration, 1);
    
    for (const auto& [param_id, config] : parameters_) {
        size_t sample_count = static_cast<size_t>(duration * config.sample_rate_hz);
        std::vector<float> data;
        data.reserve(sample_count);
        
        // Generate realistic looking data
        std::uniform_real_distribution<float> dist(config.min_value, config.max_value);
        for (size_t i = 0; i < sample_count; ++i) {
            data.push_back(dist(rng_));
        }
        
        current_flight_->parameter_data[param_id] = std::move(data);
        current_flight_->data_size += sample_count * sizeof(float);
    }

    stored_flights_.push_back(std::move(*current_flight_));
    current_flight_.reset();

    recording_ = false;
    status_ = QARStatus::IDLE;
    recording_rate_mbps_ = 0.0f;

    return true;
}

bool QuickAccessRecorderSimDriver::markFlightSegment(FlightSegment segment) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!recording_ || !current_flight_) {
        return false;
    }

    current_flight_->segments.emplace_back(segment, std::chrono::system_clock::now());
    return true;
}

bool QuickAccessRecorderSimDriver::markEvent(const std::string& event_id, 
                                             const std::map<std::string, std::string>& data) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!recording_ || !current_flight_) {
        return false;
    }

    current_flight_->events.emplace_back(event_id, data);
    return true;
}

bool QuickAccessRecorderSimDriver::configureParameter(const QARParameterConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (recording_) {
        return false; // Cannot modify during recording
    }

    parameters_[config.parameter_id] = config;
    return true;
}

bool QuickAccessRecorderSimDriver::removeParameter(const std::string& parameter_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (recording_) {
        return false;
    }

    return parameters_.erase(parameter_id) > 0;
}

std::vector<QARParameterConfig> QuickAccessRecorderSimDriver::getParameterList() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<QARParameterConfig> result;
    result.reserve(parameters_.size());
    
    for (const auto& [id, config] : parameters_) {
        result.push_back(config);
    }
    
    return result;
}

std::vector<std::string> QuickAccessRecorderSimDriver::getAvailableFlights() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<std::string> flights;
    flights.reserve(stored_flights_.size());
    
    for (const auto& flight : stored_flights_) {
        flights.push_back(flight.flight_number);
    }
    
    return flights;
}

bool QuickAccessRecorderSimDriver::queryData(const QARQueryParams& params,
                                            std::function<void(const uint8_t*, size_t)> data_callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return false;
    }

    // Find matching flights
    std::vector<const SimulatedFlight*> matching_flights;
    for (const auto& flight : stored_flights_) {
        bool matches = true;
        
        // Check time range
        if (flight.start_time < params.start_time || flight.end_time > params.end_time) {
            matches = false;
        }
        
        // Check flight numbers if specified
        if (!params.flight_numbers.empty()) {
            auto it = std::find(params.flight_numbers.begin(), 
                               params.flight_numbers.end(), 
                               flight.flight_number);
            if (it == params.flight_numbers.end()) {
                matches = false;
            }
        }
        
        if (matches) {
            matching_flights.push_back(&flight);
        }
    }

    // Generate and return data for matching flights
    for (const auto* flight : matching_flights) {
        auto data = generateFlightData(*flight, params, QARDataFormat::COMPRESSED);
        if (!data.empty()) {
            data_callback(data.data(), data.size());
        }
    }

    return true;
}

uint64_t QuickAccessRecorderSimDriver::getEstimatedDataSize(const QARQueryParams& params) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    uint64_t total_size = 0;
    
    for (const auto& flight : stored_flights_) {
        bool matches = true;
        
        if (flight.start_time < params.start_time || flight.end_time > params.end_time) {
            matches = false;
        }
        
        if (!params.flight_numbers.empty()) {
            auto it = std::find(params.flight_numbers.begin(), 
                               params.flight_numbers.end(), 
                               flight.flight_number);
            if (it == params.flight_numbers.end()) {
                matches = false;
            }
        }
        
        if (matches) {
            total_size += flight.data_size;
        }
    }

    // Apply compression estimate
    return static_cast<uint64_t>(total_size / compression_ratio_);
}

bool QuickAccessRecorderSimDriver::startDownload(const QARQueryParams& params,
                                                QARProtocol protocol,
                                                QARDataFormat format,
                                                const std::string& destination) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_ || storage_failed_ || downloading_) {
        return false;
    }

    // Start download thread
    downloading_ = true;
    download_progress_ = 0.0f;
    status_ = QARStatus::DOWNLOADING;

    download_thread_ = std::thread(&QuickAccessRecorderSimDriver::downloadThread, 
                                  this, params, protocol, format, destination);

    return true;
}

bool QuickAccessRecorderSimDriver::cancelDownload() {
    downloading_ = false;
    
    if (download_thread_.joinable()) {
        download_thread_.join();
    }
    
    status_ = QARStatus::IDLE;
    return true;
}

float QuickAccessRecorderSimDriver::getDownloadProgress() const {
    return download_progress_;
}

QARDownloadSession QuickAccessRecorderSimDriver::getCurrentDownloadSession() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (current_download_) {
        return *current_download_;
    }
    
    return QARDownloadSession{};
}

std::vector<QARDownloadSession> QuickAccessRecorderSimDriver::getDownloadHistory(size_t limit) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<QARDownloadSession> result;
    size_t count = std::min(limit, download_history_.size());
    
    if (count > 0) {
        result.assign(download_history_.end() - count, download_history_.end());
    }
    
    return result;
}

bool QuickAccessRecorderSimDriver::configureWirelessOffload(const WirelessOffloadConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    wireless_config_ = config;
    return true;
}

bool QuickAccessRecorderSimDriver::startWirelessOffload() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!wireless_config_.auto_offload_enabled || wireless_offload_active_) {
        return false;
    }

    wireless_offload_active_ = true;
    status_ = QARStatus::TRANSMITTING;

    offload_thread_ = std::thread(&QuickAccessRecorderSimDriver::wirelessOffloadThread, this);

    return true;
}

bool QuickAccessRecorderSimDriver::stopWirelessOffload() {
    wireless_offload_active_ = false;
    
    if (offload_thread_.joinable()) {
        offload_thread_.join();
    }
    
    status_ = QARStatus::IDLE;
    return true;
}

bool QuickAccessRecorderSimDriver::isWirelessOffloadActive() const {
    return wireless_offload_active_;
}

std::chrono::system_clock::time_point QuickAccessRecorderSimDriver::getLastOffloadTime() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_offload_time_;
}

bool QuickAccessRecorderSimDriver::exportMaintenanceReport(const std::string& flight_number,
                                                          QARDataFormat format,
                                                          std::function<void(const uint8_t*, size_t)> data_callback) {
    (void)format;
    std::lock_guard<std::mutex> lock(mutex_);

    // Find the flight
    auto it = std::find_if(stored_flights_.begin(), stored_flights_.end(),
                          [&](const SimulatedFlight& f) { return f.flight_number == flight_number; });
    
    if (it == stored_flights_.end()) {
        return false;
    }

    // Generate maintenance report
    std::stringstream report;
    report << "Maintenance Report - Flight " << flight_number << "\n";
    report << "=====================================\n\n";
    
    report << "Flight Time: " 
           << std::chrono::duration_cast<std::chrono::minutes>(it->end_time - it->start_time).count() 
           << " minutes\n";
    
    report << "\nFlight Segments:\n";
    for (const auto& [segment, time] : it->segments) {
        report << "  - " << static_cast<int>(segment) << " at " 
               << std::chrono::duration_cast<std::chrono::seconds>(time - it->start_time).count() 
               << "s\n";
    }
    
    report << "\nEvents:\n";
    for (const auto& [event_id, data] : it->events) {
        report << "  - " << event_id << "\n";
    }
    
    report << "\nParameter Summary:\n";
    for (const auto& [param_id, data] : it->parameter_data) {
        if (!data.empty()) {
            auto [min_it, max_it] = std::minmax_element(data.begin(), data.end());
            float avg = std::accumulate(data.begin(), data.end(), 0.0f) / data.size();
            
            report << "  - " << param_id << ": "
                   << "min=" << *min_it << ", "
                   << "max=" << *max_it << ", "
                   << "avg=" << avg << "\n";
        }
    }

    std::string report_str = report.str();
    data_callback(reinterpret_cast<const uint8_t*>(report_str.data()), report_str.size());

    return true;
}

bool QuickAccessRecorderSimDriver::exportExceedanceReport(const QARQueryParams& params,
                                                         std::function<void(const uint8_t*, size_t)> data_callback) {
    (void)params;
    std::lock_guard<std::mutex> lock(mutex_);

    std::stringstream report;
    report << "Exceedance Report\n";
    report << "=================\n\n";
    
    // Simulate some exceedances
    report << "Altitude Exceedances: 0\n";
    report << "Speed Exceedances: 1 (VMO+5 for 2 seconds)\n";
    report << "G-Force Exceedances: 0\n";
    report << "Bank Angle Exceedances: 2 (>35° in cruise)\n";
    report << "Engine Temp Exceedances: 0\n";
    
    std::string report_str = report.str();
    data_callback(reinterpret_cast<const uint8_t*>(report_str.data()), report_str.size());

    return true;
}

bool QuickAccessRecorderSimDriver::exportEventLog(const QARQueryParams& params,
                                                 std::function<void(const uint8_t*, size_t)> data_callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::stringstream log;
    log << "Event Log Export\n";
    log << "================\n\n";
    
    for (const auto& flight : stored_flights_) {
        if (flight.start_time >= params.start_time && flight.end_time <= params.end_time) {
            log << "Flight: " << flight.flight_number << "\n";
            
            for (const auto& [event_id, data] : flight.events) {
                log << "  [EVENT] " << event_id << "\n";
                for (const auto& [key, value] : data) {
                    log << "    " << key << ": " << value << "\n";
                }
            }
            log << "\n";
        }
    }

    std::string log_str = log.str();
    data_callback(reinterpret_cast<const uint8_t*>(log_str.data()), log_str.size());

    return true;
}

uint64_t QuickAccessRecorderSimDriver::getTotalStorageCapacity() const {
    return storage_capacity_bytes_;
}

uint64_t QuickAccessRecorderSimDriver::getUsedStorage() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    uint64_t used = 0;
    for (const auto& flight : stored_flights_) {
        used += flight.data_size;
    }
    
    return used;
}

bool QuickAccessRecorderSimDriver::purgeOldData(std::chrono::system_clock::time_point before_date) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto initial_size = stored_flights_.size();
    
    stored_flights_.erase(
        std::remove_if(stored_flights_.begin(), stored_flights_.end(),
                      [&](const SimulatedFlight& f) { return f.end_time < before_date; }),
        stored_flights_.end()
    );

    return stored_flights_.size() < initial_size;
}

bool QuickAccessRecorderSimDriver::backupToExternalStorage(const std::string& backup_path) {
    (void)backup_path;
    std::lock_guard<std::mutex> lock(mutex_);

    // Simulate backup operation
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    
    return !storage_failed_;
}

float QuickAccessRecorderSimDriver::getRecordingDataRate() const {
    return recording_rate_mbps_;
}

float QuickAccessRecorderSimDriver::getCompressionRatio() const {
    return compression_ratio_;
}

uint32_t QuickAccessRecorderSimDriver::getDroppedFrameCount() const {
    return dropped_frames_;
}

std::chrono::milliseconds QuickAccessRecorderSimDriver::getAverageAccessTime() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (access_times_.empty()) {
        return std::chrono::milliseconds(10); // Default
    }

    auto sum = std::accumulate(access_times_.begin(), access_times_.end(), 
                              std::chrono::milliseconds(0));
    return sum / access_times_.size();
}

bool QuickAccessRecorderSimDriver::linkToFDR(std::shared_ptr<FlightDataRecorderInterface> fdr) {
    std::lock_guard<std::mutex> lock(mutex_);
    linked_fdr_ = fdr;
    return true;
}

bool QuickAccessRecorderSimDriver::linkToMaintenanceComputer(std::shared_ptr<MaintenanceComputerInterface> mc) {
    std::lock_guard<std::mutex> lock(mutex_);
    linked_mc_ = mc;
    return true;
}

std::string QuickAccessRecorderSimDriver::getVersionInfo() const {
    return "QAR Simulation Driver v1.0.0 - DO-178C DAL B";
}

bool QuickAccessRecorderSimDriver::performBuiltInTest() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Simulate BIT tests
    bool tests_passed = true;
    
    // Memory test
    tests_passed &= !storage_failed_;
    
    // Data integrity test
    tests_passed &= (corruption_rate_ < 0.01f);
    
    // Performance test
    tests_passed &= (dropped_frames_ < 100);
    
    return tests_passed;
}

std::vector<std::string> QuickAccessRecorderSimDriver::getActiveAlerts() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<std::string> alerts;
    uint64_t used_storage = 0;
    for (const auto& flight : stored_flights_) {
        used_storage += flight.data_size;
    }
    
    if (storage_failed_) {
        alerts.push_back("STORAGE_FAILURE");
    }
    
    if (used_storage > storage_capacity_bytes_ * 0.9) {
        alerts.push_back("STORAGE_NEAR_FULL");
    }
    
    if (dropped_frames_ > 1000) {
        alerts.push_back("EXCESSIVE_DROPPED_FRAMES");
    }
    
    if (corruption_rate_ > 0.05f) {
        alerts.push_back("HIGH_DATA_CORRUPTION");
    }

    return alerts;
}

void QuickAccessRecorderSimDriver::simulateNetworkConditions(const WirelessNetworkSim& conditions) {
    std::lock_guard<std::mutex> lock(mutex_);
    network_conditions_ = conditions;
}

void QuickAccessRecorderSimDriver::simulateStorageFailure(bool failed) {
    storage_failed_ = failed;
}

void QuickAccessRecorderSimDriver::simulateDataCorruption(float corruption_rate) {
    corruption_rate_ = corruption_rate;
}

void QuickAccessRecorderSimDriver::setSimulationSpeed(float speed_multiplier) {
    sim_speed_ = speed_multiplier;
}

void QuickAccessRecorderSimDriver::downloadThread(const QARQueryParams& params,
                                                 QARProtocol protocol,
                                                 QARDataFormat format,
                                                 const std::string& destination) {
    auto session = std::make_unique<QARDownloadSession>();
    session->session_id = "DL" + std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
    session->start_time = std::chrono::system_clock::now();
    session->protocol = protocol;
    session->format = format;
    session->destination = destination;
    session->bytes_transferred = 0;
    session->flights_included = 0;
    session->compressed = (format == QARDataFormat::COMPRESSED);
    session->compression_ratio = compression_ratio_;

    {
        std::lock_guard<std::mutex> lock(mutex_);
        current_download_ = std::make_unique<QARDownloadSession>(*session);
    }

    // Simulate download
    uint64_t total_size = getEstimatedDataSize(params);
    total_size = std::max<uint64_t>(total_size, 1);
    float download_speed = simulateDownloadSpeed(protocol);
    download_speed = std::max(download_speed, 0.001f);
    
    while (downloading_ && session->bytes_transferred < total_size) {
        // Simulate data transfer
        uint64_t chunk_size = static_cast<uint64_t>(download_speed * 1024 * 1024 / 10); // 100ms chunks
        session->bytes_transferred += chunk_size;
        
        if (session->bytes_transferred > total_size) {
            session->bytes_transferred = total_size;
        }
        
        download_progress_ = 100.0f * static_cast<float>(session->bytes_transferred) /
                              static_cast<float>(total_size);
        
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(100 / sim_speed_)));
    }

    session->end_time = std::chrono::system_clock::now();

    {
        std::lock_guard<std::mutex> lock(mutex_);
        download_history_.push_back(*session);
        if (download_history_.size() > 100) {
            download_history_.erase(download_history_.begin());
        }
        current_download_ = std::make_unique<QARDownloadSession>(*session);
    }

    downloading_ = false;
    download_progress_ = 100.0f;
    status_ = QARStatus::IDLE;
}

void QuickAccessRecorderSimDriver::wirelessOffloadThread() {
    while (wireless_offload_active_) {
        if (simulateWirelessConnection()) {
            // Find flights that haven't been offloaded
            std::lock_guard<std::mutex> lock(mutex_);
            
            for (const auto& flight : stored_flights_) {
                if (!wireless_offload_active_) break;
                
                // Simulate offloading each flight
                auto params = QARQueryParams{};
                params.flight_numbers.push_back(flight.flight_number);
                
                // Simulate transfer
                std::this_thread::sleep_for(std::chrono::seconds(5));
                
                last_offload_time_ = std::chrono::system_clock::now();
            }
        }
        
        // Wait before retry
        std::this_thread::sleep_for(wireless_config_.retry_interval);
    }
    
    status_ = QARStatus::IDLE;
}

std::vector<uint8_t> QuickAccessRecorderSimDriver::generateFlightData(
    const SimulatedFlight& flight,
    const QARQueryParams& params,
    QARDataFormat format) {
    
    std::vector<uint8_t> data;
    
    // Generate header
    data.push_back(0xAA); // Sync byte
    data.push_back(0x55); // Sync byte
    data.push_back(static_cast<uint8_t>(format));
    
    // Add flight info
    data.insert(data.end(), flight.flight_number.begin(), flight.flight_number.end());
    
    // Add some parameter data (simplified)
    for (const auto& [param_id, values] : flight.parameter_data) {
        if (!params.parameter_groups.empty()) {
            // Filter by requested parameters
            continue; // Simplified for now
        }
        
        // Add parameter header
        data.insert(data.end(), param_id.begin(), param_id.end());
        
        // Add sample count
        uint32_t count = values.size();
        data.push_back((count >> 24) & 0xFF);
        data.push_back((count >> 16) & 0xFF);
        data.push_back((count >> 8) & 0xFF);
        data.push_back(count & 0xFF);
        
        // Add samples (simplified - just first few)
        size_t samples_to_add = std::min(size_t(100), values.size());
        for (size_t i = 0; i < samples_to_add; ++i) {
            uint32_t value = *reinterpret_cast<const uint32_t*>(&values[i]);
            data.push_back((value >> 24) & 0xFF);
            data.push_back((value >> 16) & 0xFF);
            data.push_back((value >> 8) & 0xFF);
            data.push_back(value & 0xFF);
        }
    }

    if (format == QARDataFormat::COMPRESSED) {
        return compressData(data);
    }
    
    return data;
}

std::vector<uint8_t> QuickAccessRecorderSimDriver::compressData(const std::vector<uint8_t>& data) {
    // Simulate compression (just return smaller data for simulation)
    std::vector<uint8_t> compressed;
    compressed.reserve(data.size() / 4);
    
    // Simple run-length encoding simulation
    compressed.push_back(0xCC); // Compressed marker
    compressed.insert(compressed.end(), data.begin(), data.begin() + data.size() / 4);
    
    return compressed;
}

float QuickAccessRecorderSimDriver::simulateDownloadSpeed(QARProtocol protocol) const {
    switch (protocol) {
        case QARProtocol::ETHERNET:
            return 100.0f; // MB/s
        case QARProtocol::USB_3_0:
            return 400.0f; // MB/s
        case QARProtocol::WIFI_802_11AC:
            return network_conditions_.bandwidth_mbps;
        case QARProtocol::CELLULAR_LTE:
            return 5.0f; // MB/s
        case QARProtocol::SATELLITE:
            return 0.5f; // MB/s
        default:
            return 1.0f;
    }
}

bool QuickAccessRecorderSimDriver::simulateWirelessConnection() {
    if (wireless_config_.preferred_protocol == QARProtocol::WIFI_802_11AC) {
        return network_conditions_.connected && network_conditions_.signal_strength_dbm > -80.0f;
    } else if (wireless_config_.preferred_protocol == QARProtocol::CELLULAR_LTE) {
        return network_conditions_.signal_strength_dbm > -100.0f;
    }
    return false;
}

SimulatedFlight QuickAccessRecorderSimDriver::generateHistoricalFlight(
    const std::string& flight_number,
    std::chrono::system_clock::time_point start_time) {
    
    SimulatedFlight flight;
    flight.flight_number = flight_number;
    flight.start_time = start_time;
    flight.end_time = start_time + std::chrono::hours(2) + std::chrono::minutes(30);
    
    // Add typical flight segments
    auto current_time = start_time;
    flight.segments.emplace_back(FlightSegment::PRE_FLIGHT, current_time);
    current_time += std::chrono::minutes(15);
    flight.segments.emplace_back(FlightSegment::ENGINE_START, current_time);
    current_time += std::chrono::minutes(5);
    flight.segments.emplace_back(FlightSegment::TAXI_OUT, current_time);
    current_time += std::chrono::minutes(10);
    flight.segments.emplace_back(FlightSegment::TAKEOFF, current_time);
    current_time += std::chrono::minutes(20);
    flight.segments.emplace_back(FlightSegment::CLIMB, current_time);
    current_time += std::chrono::minutes(90);
    flight.segments.emplace_back(FlightSegment::CRUISE, current_time);
    current_time += std::chrono::minutes(20);
    flight.segments.emplace_back(FlightSegment::DESCENT, current_time);
    current_time += std::chrono::minutes(10);
    flight.segments.emplace_back(FlightSegment::APPROACH, current_time);
    current_time += std::chrono::minutes(5);
    flight.segments.emplace_back(FlightSegment::LANDING, current_time);
    current_time += std::chrono::minutes(5);
    flight.segments.emplace_back(FlightSegment::TAXI_IN, current_time);
    
    // Generate parameter data
    auto duration_seconds = std::chrono::duration_cast<std::chrono::seconds>(
        flight.end_time - flight.start_time).count();
    
    for (const auto& [param_id, config] : parameters_) {
        size_t sample_count = static_cast<size_t>(duration_seconds * config.sample_rate_hz);
        std::vector<float> data;
        data.reserve(sample_count);
        
        std::normal_distribution<float> dist(
            (config.min_value + config.max_value) / 2.0f,
            (config.max_value - config.min_value) / 6.0f
        );
        
        for (size_t i = 0; i < sample_count; ++i) {
            float value = dist(rng_);
            value = std::max(config.min_value, std::min(config.max_value, value));
            data.push_back(value);
        }
        
        flight.parameter_data[param_id] = std::move(data);
    }
    
    flight.data_size = duration_seconds * 1024 * 50; // ~50KB/s typical
    
    return flight;
}

} // namespace drivers
} // namespace avionics
