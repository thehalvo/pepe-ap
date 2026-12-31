#include "fcc_fms_navigation_interface.h"
#include "control_path_lock.h"
#include "fcc_fms_arinc429_protocol.h"
#include "approach_lateral_guidance.h"
#include "approach_vertical_guidance.h"
#include "logger.h"
#include "subsystem_errors.h"
#include "certification.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace ap {
namespace {

bool isNewerSequence(uint16_t candidate, uint16_t previous) {
    const uint16_t difference = static_cast<uint16_t>(candidate - previous);
    return difference != 0 && difference < 0x8000U;
}

}

// Default constructor
FCCFMSNavigationInterface::FCCFMSNavigationInterface()
    : FCCFMSNavigationInterface(Config{}) {
}

// Constructor
FCCFMSNavigationInterface::FCCFMSNavigationInterface(const Config& config)
    : config_(config) {
    // Initialize reception statistics
    reception_stats_.stats_reset_time = std::chrono::steady_clock::now();
    external_plan_assembly_.reserve(fcc_fms_arinc429::MAX_PLAN_TRANSFER_WORDS);
    external_guidance_assembly_.reserve(
        fcc_fms_arinc429::GUIDANCE_TRANSFER_WORD_COUNT);
}

// Destructor
FCCFMSNavigationInterface::~FCCFMSNavigationInterface() {
    if (initialized_) {
        shutdown();
    }
}

// Initialize the FMS navigation interface
StatusCode FCCFMSNavigationInterface::initialize() {
    AP_REQUIREMENT_TRACE("IR-FCC-06",
        "Interface with FMS to receive flight plan and navigation data");

    if (initialized_) {
        return StatusCode::OK;
    }

    if ((config_.external_guidance_required && !config_.enable_arinc429_interface) ||
        (config_.enable_process_word_transport &&
         !config_.external_guidance_required) ||
        config_.max_data_age.count() <= 0 ||
        config_.guidance_update_timeout.count() <= 0 ||
        config_.max_plan_transfer_duration.count() <= 0 ||
        config_.max_waypoints_cached == 0 ||
        config_.max_waypoints_cached > FMSValidationCriteria::MAX_WAYPOINTS_PER_PLAN) {
        return StatusCode::INVALID_PARAMETER;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Initializing FCC-FMS Navigation Interface");

    // Initialize data structures
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        lateral_guidance_ = FCCLateralGuidance{};
        vertical_guidance_ = FCCVerticalGuidance{};
        flight_plan_data_ = FCCFlightPlanData{};
        waypoint_cache_.clear();
        waypoint_cache_.reserve(config_.max_waypoints_cached);
        plan_snapshot_ = FlightPlan{};
        plan_snapshot_.waypoints.reserve(FMSValidationCriteria::MAX_WAYPOINTS_PER_PLAN);
        timing_metrics_.try_emplace("initialization_time_ms", 0.0);
        timing_metrics_.try_emplace("last_process_time_ms", 0.0);
    }
    {
        std::lock_guard<std::mutex> lock(external_guidance_mutex_);
        external_guidance_assembly_.clear();
        last_external_guidance_sequence_ = 0;
        last_external_guidance_revision_ = 0;
    }
    external_guidance_seen_ = false;
    external_guidance_fault_ = false;
    external_plan_fault_ = false;

    last_external_plan_revision_ = 0;
    resetReceptionStats();

    // Record initialization timing
    auto init_start = std::chrono::steady_clock::now();

    // Initialize ARINC 429 handlers if interface available
    if (arinc429_interface_ && config_.enable_arinc429_interface) {
        StatusCode status = registerARINC429Handlers();
        if (status != StatusCode::OK) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Failed to register ARINC 429 handlers for FMS data");
            unregisterARINC429Handlers();
            return status;
        }
    }

    auto init_end = std::chrono::steady_clock::now();
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        timing_metrics_["initialization_time_ms"] =
            std::chrono::duration<double, std::milli>(init_end - init_start).count();
    }

    initialized_ = true;
    data_status_ = FCCFMSDataStatus::INITIALIZING;

    const auto worker_status = startExternalReceiver();
    if (worker_status != StatusCode::OK) {
        shutdown();
        return worker_status;
    }

    logOperation("initialize", StatusCode::OK, "FCC-FMS interface initialized");
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "FCC-FMS Navigation Interface initialized successfully");

    return StatusCode::OK;
}

// Shutdown the FMS navigation interface
StatusCode FCCFMSNavigationInterface::shutdown() {
    if (!initialized_ && !external_receiver_.joinable()) {
        return StatusCode::OK;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Shutting down FCC-FMS Navigation Interface");

    unregisterARINC429Handlers();

    {
        std::lock_guard<std::mutex> lock(external_queue_mutex_);
        external_receiver_stopping_ = true;
        external_queue_overflow_ = false;
        external_queue_size_ = 0;
        external_queue_head_ = external_queue_tail_;
    }
    external_queue_cv_.notify_all();
    if (external_receiver_.joinable()) {
        external_receiver_.join();
    }
    external_plan_assembly_.clear();
    if (fms_interface_ && fms_interface_->isExternalNavigationGuidanceEnabled()) {
        fms_interface_->invalidateExternalNavigationGuidance();
    }
    external_guidance_seen_ = false;
    external_guidance_fault_ = false;
    external_plan_fault_ = false;

    // Clear data
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        lateral_guidance_ = FCCLateralGuidance{};
        vertical_guidance_ = FCCVerticalGuidance{};
        last_external_guidance_reception_ = {};
        flight_plan_data_ = FCCFlightPlanData{};
        waypoint_cache_.clear();
    }

    initialized_ = false;
    operational_ = false;
    data_status_ = FCCFMSDataStatus::NO_DATA;

    logOperation("shutdown", StatusCode::OK, "FCC-FMS interface shutdown");
    return StatusCode::OK;
}

// Check if interface is initialized and operational
bool FCCFMSNavigationInterface::isOperational() const {
    return initialized_ && operational_;
}

// Connect to FMS via ARINC 429 interface
StatusCode FCCFMSNavigationInterface::connectARINC429(
    std::shared_ptr<avionics::ARINC429Interface> arinc429_interface) {

    AP_REQUIREMENT_TRACE("IR-FCC-01",
        "Receive sensor data via ARINC 429 or equivalent avionic data bus");

    if (!arinc429_interface) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "Invalid ARINC 429 interface provided");
        return StatusCode::INVALID_PARAMETER;
    }
    if (config_.enable_process_word_transport) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    if (!arinc429_interface->isInitialized()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "ARINC 429 interface not initialized");
        return StatusCode::ERROR_INVALID_STATE;
    }

    if (arinc429_interface_) {
        return arinc429_interface_ == arinc429_interface
            ? StatusCode::OK : StatusCode::ALREADY_INITIALIZED;
    }
    arinc429_interface_ = arinc429_interface;

    // Register handlers if already initialized
    if (initialized_ && config_.enable_arinc429_interface) {
        StatusCode status = registerARINC429Handlers();
        if (status != StatusCode::OK) {
            unregisterARINC429Handlers();
            arinc429_interface_.reset();
            return status;
        }
    }

    logOperation("connectARINC429", StatusCode::OK, "ARINC 429 interface connected");
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Connected to ARINC 429 interface for FMS data reception");

    return StatusCode::OK;
}

// Connect to FMS interface directly
StatusCode FCCFMSNavigationInterface::connectFMSInterface(
    std::shared_ptr<FMSInterface> fms_interface) {

    AP_REQUIREMENT_TRACE("IR-FCC-06",
        "Interface with FMS to receive flight plan and navigation data");

    if (!fms_interface) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "Invalid FMS interface provided");
        return StatusCode::INVALID_PARAMETER;
    }

    if (config_.external_guidance_required &&
        !fms_interface->isExternalNavigationGuidanceEnabled()) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    if (fms_interface_ && fms_interface_ != fms_interface && external_receiver_.joinable()) {
        return StatusCode::ALREADY_INITIALIZED;
    }
    fms_interface_ = fms_interface;
    const auto worker_status = startExternalReceiver();
    if (worker_status != StatusCode::OK) return worker_status;
    operational_ = !config_.external_guidance_required;

    logOperation("connectFMSInterface", StatusCode::OK, "FMS interface connected");
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Connected to FMS interface for navigation data reception");

    return StatusCode::OK;
}

StatusCode FCCFMSNavigationInterface::receiveExternalARINC429Words(
    const std::vector<avionics::ARINC429Word>& words,
    bool stream_gap_before) {
    if (!initialized_ || !config_.enable_process_word_transport || !fms_interface_) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    const auto status = fcc_fms_arinc429::validateWordBatch(words);
    if (status != StatusCode::OK) return status;
    return enqueueExternalWords(words.data(), words.size(), stream_gap_before);
}

void FCCFMSNavigationInterface::notifyExternalReceptionGap() {
    if (initialized_ && config_.enable_process_word_transport && fms_interface_) {
        enqueueExternalWords(nullptr, 0, true);
    }
}

// Process incoming FMS navigation data
StatusCode FCCFMSNavigationInterface::processNavigationData(
    const AircraftState& current_state,
    TimePoint deadline) {

    AP_REQUIREMENT_TRACE("IR-FCC-06",
        "Interface with FMS to receive flight plan and navigation data");

    if (!initialized_) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
        return StatusCode::ERROR_TIMEOUT;
    }
    std::unique_lock<std::mutex> processing_lock =
        lockForControl(navigation_processing_mutex_, deadline);
    if (!processing_lock.owns_lock()) {
        return StatusCode::ERROR_TIMEOUT;
    }

    auto process_start = std::chrono::steady_clock::now();

    // Retain the last complete snapshot with its original age while a receiver
    // is committing a new revision. Never publish a mix of different revisions.
    std::unique_lock<std::mutex> reception(external_guidance_mutex_, std::defer_lock);
    const bool sample = fms_interface_ &&
        (!config_.external_guidance_required || reception.try_lock());
    LateralGuidanceCommand lateral{};
    VerticalGuidanceCommand vertical{};
    if (sample) {
        const auto result = fms_interface_->sampleNavigation(
            current_state, deadline, lateral, vertical, plan_snapshot_);
        if (result != StatusCode::OK) return result;
    }

    auto data_lock = lockWithDeadline(data_mutex_, deadline);
    if (!data_lock.owns_lock()) return StatusCode::ERROR_TIMEOUT;
    if (sample) {
        updateLateralGuidanceUnlocked(lateral);
        updateVerticalGuidanceUnlocked(current_state, vertical);
        updateFlightPlanCacheUnlocked(plan_snapshot_);
    }
    const bool valid = !config_.enable_validation ||
        validateNavigationData(lateral_guidance_, vertical_guidance_);
    updateDataStatusUnlocked();
    const double xte = lateral_guidance_.cross_track_error_nm;
    const double vdev = vertical_guidance_.vertical_deviation_ft;
    const auto process_time_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - process_start).count();
    timing_metrics_.at("last_process_time_ms") = process_time_ms;
    data_lock.unlock();
    if (reception.owns_lock()) reception.unlock();

    updateReceptionStats(valid, process_time_ms, deadline);
    if (std::abs(xte) > config_.max_cross_track_error_nm) {
        std::unique_lock<std::mutex> lock = lockForControl(callback_mutex_, deadline);
        if (lock.owns_lock() && alert_callback_) {
            alert_callback_("Cross-track error exceeds limit: " +
                           std::to_string(xte) + " NM");
        }
    }

    if (std::abs(vdev) > config_.max_vertical_deviation_ft) {
        std::unique_lock<std::mutex> lock = lockForControl(callback_mutex_, deadline);
        if (lock.owns_lock() && alert_callback_) {
            alert_callback_("Vertical deviation exceeds limit: " +
                           std::to_string(vdev) + " ft");
        }
    }

    // Notify data update callback
    {
        std::unique_lock<std::mutex> lock = lockForControl(callback_mutex_, deadline);
        if (lock.owns_lock() && data_update_callback_) {
            data_update_callback_(data_status_.load());
        }
    }

    if (!valid) return StatusCode::ERROR_SENSOR_FAILURE;
    return std::chrono::steady_clock::now() >= deadline
        ? StatusCode::ERROR_TIMEOUT : StatusCode::OK;
}

FCCFMSGuidanceSnapshot FCCFMSNavigationInterface::getGuidanceSnapshot() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    FCCFMSGuidanceSnapshot snapshot;
    if (config_.external_guidance_required &&
        (!external_guidance_seen_ || external_guidance_fault_)) {
        return snapshot;
    }

    const auto now = std::chrono::steady_clock::now();
    if (lateral_guidance_.guidance_valid && isDataFresh(lateral_guidance_.timestamp, now)) {
        snapshot.lateral = lateral_guidance_;
    }
    if (vertical_guidance_.guidance_valid && isDataFresh(vertical_guidance_.timestamp, now)) {
        snapshot.vertical = vertical_guidance_;
    }
    return snapshot;
}

bool FCCFMSNavigationInterface::tryGetGuidanceSnapshot(
    FCCFMSGuidanceSnapshot& snapshot) const {
    std::unique_lock<std::mutex> lock(data_mutex_, std::try_to_lock);
    if (!lock.owns_lock()) return false;

    snapshot = {};
    if (config_.external_guidance_required &&
        (!external_guidance_seen_ || external_guidance_fault_)) {
        return true;
    }

    const auto now = std::chrono::steady_clock::now();
    if (lateral_guidance_.guidance_valid && isDataFresh(lateral_guidance_.timestamp, now)) {
        snapshot.lateral = lateral_guidance_;
    }
    if (vertical_guidance_.guidance_valid && isDataFresh(vertical_guidance_.timestamp, now)) {
        snapshot.vertical = vertical_guidance_;
    }
    return true;
}

std::optional<ApproachGuidanceSample>
FCCFMSNavigationInterface::tryGetApproachGuidance(TimePoint deadline) const {
    auto reception_lock = lockForControl(external_guidance_mutex_, deadline);
    if (!reception_lock.owns_lock() || std::chrono::steady_clock::now() >= deadline ||
        !initialized_ || !config_.external_guidance_required ||
        external_receiver_stopping_.load(std::memory_order_acquire) ||
        !external_guidance_seen_ || external_guidance_fault_ || !fms_interface_) {
        return std::nullopt;
    }

    auto sample = fms_interface_->tryGetApproachGuidance(deadline);
    if (!sample || sample->plan_version.revision == 0 ||
        !isApproachLateralGuidanceValid(*sample) ||
        !isApproachVerticalGuidanceValid(*sample)) {
        return std::nullopt;
    }

    const auto now = std::chrono::steady_clock::now();
    if (sample->timestamp <= TimePoint{} || sample->timestamp > now ||
        sample->timestamp < now - config_.max_data_age || now >= deadline ||
        external_receiver_stopping_.load(std::memory_order_acquire) ||
        external_guidance_fault_ || !initialized_) {
        return std::nullopt;
    }
    return sample;
}

bool FCCFMSNavigationInterface::isApproachGuidanceCurrent(
    const FMSPlanVersion& version,
    TimePoint sampled_at,
    TimePoint deadline) const {
    auto reception_lock = lockForControl(external_guidance_mutex_, deadline);
    if (!reception_lock.owns_lock() || std::chrono::steady_clock::now() >= deadline ||
        !initialized_ || !config_.external_guidance_required ||
        external_receiver_stopping_.load(std::memory_order_acquire) ||
        !external_guidance_seen_ || external_guidance_fault_ || !fms_interface_) {
        return false;
    }

    const auto now = std::chrono::steady_clock::now();
    if (sampled_at <= TimePoint{} || sampled_at > now ||
        sampled_at < now - config_.max_data_age) {
        return false;
    }

    return fms_interface_->isApproachGuidanceCurrent(version, sampled_at, deadline) &&
           std::chrono::steady_clock::now() < deadline &&
           !external_receiver_stopping_.load(std::memory_order_acquire) &&
           !external_guidance_fault_ && initialized_;
}

std::optional<FCCLateralGuidance> FCCFMSNavigationInterface::getLateralGuidance() const {
    return getGuidanceSnapshot().lateral;
}

std::optional<FCCVerticalGuidance> FCCFMSNavigationInterface::getVerticalGuidance() const {
    return getGuidanceSnapshot().vertical;
}

// Get current flight plan summary
std::optional<FCCFlightPlanData> FCCFMSNavigationInterface::getFlightPlanData() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!flight_plan_data_.plan_valid) {
        return std::nullopt;
    }

    return flight_plan_data_;
}

// Get active waypoint navigation data
std::optional<FCCNavigationWaypoint> FCCFMSNavigationInterface::getActiveWaypoint() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& wp : waypoint_cache_) {
        if (wp.is_active) {
            return wp;
        }
    }

    return std::nullopt;
}

// Get next waypoint in flight plan
std::optional<FCCNavigationWaypoint> FCCFMSNavigationInterface::getNextWaypoint() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    bool found_active = false;
    for (const auto& wp : waypoint_cache_) {
        if (found_active) {
            return wp;
        }
        if (wp.is_active) {
            found_active = true;
        }
    }

    return std::nullopt;
}

// Get cached waypoints
std::vector<FCCNavigationWaypoint> FCCFMSNavigationInterface::getCachedWaypoints() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return waypoint_cache_;
}

// Get current FMS data status
FCCFMSDataStatus FCCFMSNavigationInterface::getDataStatus() const {
    return data_status_.load();
}

// Check if lateral guidance is valid and current
bool FCCFMSNavigationInterface::isLateralGuidanceValid() const {
    return getGuidanceSnapshot().lateral.has_value();
}

// Check if vertical guidance is valid and current
bool FCCFMSNavigationInterface::isVerticalGuidanceValid() const {
    return getGuidanceSnapshot().vertical.has_value();
}

// Check if flight plan data is valid
bool FCCFMSNavigationInterface::isFlightPlanValid() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return flight_plan_data_.plan_valid && flight_plan_data_.plan_active;
}

bool FCCFMSNavigationInterface::isExternalGuidanceRequired() const noexcept {
    return config_.external_guidance_required;
}

bool FCCFMSNavigationInterface::hasFreshExternalGuidance() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return external_guidance_seen_ &&
           !external_guidance_fault_ &&
           last_external_guidance_reception_ !=
               std::chrono::steady_clock::time_point{} &&
           isDataFresh(last_external_guidance_reception_);
}

// Get reception statistics
FCCFMSReceptionStats FCCFMSNavigationInterface::getReceptionStats() const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    return reception_stats_;
}

// Reset reception statistics
void FCCFMSNavigationInterface::resetReceptionStats() {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    reception_stats_ = FCCFMSReceptionStats{};
    reception_stats_.stats_reset_time = std::chrono::steady_clock::now();
}

// Register callback for FMS data updates
void FCCFMSNavigationInterface::registerDataUpdateCallback(
    std::function<void(FCCFMSDataStatus)> callback) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    data_update_callback_ = std::move(callback);
}

// Register callback for navigation alerts
void FCCFMSNavigationInterface::registerAlertCallback(
    std::function<void(const std::string&)> callback) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    alert_callback_ = std::move(callback);
}

// Get timing metrics
std::map<std::string, double> FCCFMSNavigationInterface::getTimingMetrics() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return timing_metrics_;
}

// Generate certification compliance report
bool FCCFMSNavigationInterface::generateComplianceReport(
    const std::string& filename) const {

    AP_REQUIREMENT_TRACE("VR-FCC-05",
        "Requirements traceability maintained from system requirements through test cases");

    std::ofstream report(filename);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "Failed to create FCC-FMS compliance report: " + filename);
        return false;
    }

    auto now = std::chrono::system_clock::now();
    auto time_t_now = std::chrono::system_clock::to_time_t(now);

    report << "========================================================\n";
    report << "FCC-FMS NAVIGATION INTERFACE COMPLIANCE REPORT\n";
    report << "DO-178C DAL B Certification Evidence\n";
    report << "========================================================\n";
    report << "Generated: " << std::ctime(&time_t_now);
    report << "\n";

    // Requirement traceability
    report << "1. REQUIREMENT TRACEABILITY\n";
    report << "-----------------------------------------------------------\n";
    report << "Primary Requirement: IR-FCC-06\n";
    report << "  \"The system shall interface with the Flight Management System (FMS)\n";
    report << "   to receive flight plan and navigation data.\"\n";
    report << "\n";
    report << "Supporting Requirements:\n";
    report << "  - IR-FCC-01: ARINC 429 data bus interface\n";
    report << "  - FR-FCC-05: Accept high-level mode commands from AFD\n";
    report << "  - FR-AFDM-02: Receive flight plan data from FMS\n";
    report << "\n";

    // Interface status
    report << "2. INTERFACE STATUS\n";
    report << "-----------------------------------------------------------\n";
    report << "Initialized: " << (initialized_ ? "YES" : "NO") << "\n";
    report << "Operational: " << (operational_ ? "YES" : "NO") << "\n";
    report << "Data Status: ";
    switch (data_status_.load()) {
        case FCCFMSDataStatus::VALID: report << "VALID"; break;
        case FCCFMSDataStatus::PARTIAL: report << "PARTIAL"; break;
        case FCCFMSDataStatus::STALE: report << "STALE"; break;
        case FCCFMSDataStatus::INVALID: report << "INVALID"; break;
        case FCCFMSDataStatus::NO_DATA: report << "NO_DATA"; break;
        case FCCFMSDataStatus::INITIALIZING: report << "INITIALIZING"; break;
    }
    report << "\n";
    report << "ARINC 429 Interface: " << (arinc429_interface_ ? "Connected" : "Not connected") << "\n";
    report << "FMS Interface: " << (fms_interface_ ? "Connected" : "Not connected") << "\n";
    report << "\n";

    // Reception statistics
    FCCFMSReceptionStats stats = getReceptionStats();
    report << "3. RECEPTION STATISTICS\n";
    report << "-----------------------------------------------------------\n";
    report << "Total Messages Received: " << stats.total_messages_received << "\n";
    report << "Valid Messages: " << stats.valid_messages << "\n";
    report << "Invalid Messages: " << stats.invalid_messages << "\n";
    report << "Stale Messages: " << stats.stale_messages << "\n";
    report << "Sequence Errors: " << stats.sequence_errors << "\n";
    report << "Average Latency: " << std::fixed << std::setprecision(2)
           << stats.average_latency_ms << " ms\n";
    report << "Maximum Latency: " << stats.max_latency_ms << " ms\n";
    report << "Minimum Update Rate: " << stats.min_update_rate_hz << " Hz\n";

    double validity_rate = (stats.total_messages_received > 0) ?
        (static_cast<double>(stats.valid_messages) / stats.total_messages_received * 100.0) : 0.0;
    report << "Data Validity Rate: " << std::fixed << std::setprecision(1)
           << validity_rate << "%\n";
    report << "\n";

    // Timing metrics
    report << "4. TIMING METRICS\n";
    report << "-----------------------------------------------------------\n";
    std::map<std::string, double> metrics = getTimingMetrics();
    for (const auto& [name, value] : metrics) {
        report << name << ": " << std::fixed << std::setprecision(3) << value << "\n";
    }
    report << "\n";

    // Validation thresholds
    report << "5. VALIDATION THRESHOLDS\n";
    report << "-----------------------------------------------------------\n";
    report << "Max Data Age: " << config_.max_data_age.count() << " ms\n";
    report << "Guidance Update Timeout: " << config_.guidance_update_timeout.count() << " ms\n";
    report << "Max Cross-Track Error Alert: " << config_.max_cross_track_error_nm << " NM\n";
    report << "Max Vertical Deviation Alert: " << config_.max_vertical_deviation_ft << " ft\n";
    report << "Critical XTE (RNP): " << FCCFMSValidation::CRITICAL_CROSS_TRACK_ERROR_NM << " NM\n";
    report << "Critical VDEV: " << FCCFMSValidation::CRITICAL_VERTICAL_DEVIATION_FT << " ft\n";
    report << "\n";

    // Current navigation state
    report << "6. CURRENT NAVIGATION STATE\n";
    report << "-----------------------------------------------------------\n";
    {
        std::lock_guard<std::mutex> lock(data_mutex_);

        report << "Lateral Guidance:\n";
        report << "  Valid: " << (lateral_guidance_.guidance_valid ? "YES" : "NO") << "\n";
        if (lateral_guidance_.guidance_valid) {
            report << "  Desired Track: " << lateral_guidance_.desired_track << " deg\n";
            report << "  Cross-Track Error: " << lateral_guidance_.cross_track_error_nm << " NM\n";
            report << "  Track Angle Error: " << lateral_guidance_.track_angle_error_deg << " deg\n";
            report << "  Waypoint Distance: " << lateral_guidance_.waypoint_distance_nm << " NM\n";
        }

        report << "Vertical Guidance:\n";
        report << "  Valid: " << (vertical_guidance_.guidance_valid ? "YES" : "NO") << "\n";
        if (vertical_guidance_.guidance_valid) {
            report << "  Target Altitude: " << vertical_guidance_.target_altitude << " ft\n";
            report << "  Vertical Deviation: " << vertical_guidance_.vertical_deviation_ft << " ft\n";
            report << "  Target VS: " << vertical_guidance_.target_vertical_speed_fpm << " fpm\n";
        }

        report << "Flight Plan:\n";
        report << "  Active: " << (flight_plan_data_.plan_active ? "YES" : "NO") << "\n";
        if (flight_plan_data_.plan_active) {
            report << "  ID: " << flight_plan_data_.flight_plan_id << "\n";
            report << "  Route: " << flight_plan_data_.departure_airport
                   << " -> " << flight_plan_data_.arrival_airport << "\n";
            report << "  Active Waypoint: " << flight_plan_data_.active_waypoint_index
                   << " of " << flight_plan_data_.total_waypoints << "\n";
            report << "  Remaining Distance: " << flight_plan_data_.remaining_distance_nm << " NM\n";
        }

        report << "Cached Waypoints: " << waypoint_cache_.size() << "\n";
    }
    report << "\n";

    // Compliance status
    report << "7. COMPLIANCE STATUS\n";
    report << "-----------------------------------------------------------\n";
    bool timing_compliant = (stats.average_latency_ms < 100.0);
    bool rate_compliant = (stats.min_update_rate_hz >= FCCFMSValidation::MIN_UPDATE_RATE_HZ ||
                          stats.total_messages_received == 0);
    bool validity_compliant = (validity_rate >= 99.0 || stats.total_messages_received < 100);

    report << "Timing Compliance (latency < 100ms): "
           << (timing_compliant ? "PASS" : "FAIL") << "\n";
    report << "Update Rate Compliance (>= " << FCCFMSValidation::MIN_UPDATE_RATE_HZ << " Hz): "
           << (rate_compliant ? "PASS" : "FAIL") << "\n";
    report << "Data Validity Compliance (>= 99%): "
           << (validity_compliant ? "PASS" : "FAIL") << "\n";

    bool overall_compliant = timing_compliant && rate_compliant && validity_compliant;
    report << "\nOVERALL COMPLIANCE: " << (overall_compliant ? "PASS" : "FAIL") << "\n";
    report << "\n";

    // Operation log (last 100 entries)
    report << "8. OPERATION LOG (Recent Entries)\n";
    report << "-----------------------------------------------------------\n";
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        size_t start_idx = (operation_log_.size() > 100) ?
                          (operation_log_.size() - 100) : 0;
        for (size_t i = start_idx; i < operation_log_.size(); ++i) {
            report << operation_log_[i] << "\n";
        }
    }
    report << "\n";

    report << "========================================================\n";
    report << "END OF REPORT\n";
    report << "========================================================\n";

    report.close();

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Generated FCC-FMS compliance report: " + filename);
    return true;
}

// Validate FMS guidance against flight envelope
StatusCode FCCFMSNavigationInterface::validateGuidance(
    const FCCLateralGuidance& lateral_guidance,
    const FCCVerticalGuidance& vertical_guidance,
    const AircraftState& current_state) const {

    // Validate lateral guidance
    if (lateral_guidance.guidance_valid) {
        // Check track angle error limit
        if (std::abs(lateral_guidance.track_angle_error_deg) >
            FCCFMSValidation::MAX_TRACK_ERROR_DEG) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Track angle error exceeds limit: " +
                          std::to_string(lateral_guidance.track_angle_error_deg));
            return StatusCode::ERROR_SENSOR_FAILURE;
        }

        // Check cross-track error for RNP containment
        if (std::abs(lateral_guidance.cross_track_error_nm) >
            FCCFMSValidation::MAX_CROSS_TRACK_ERROR_NM) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Cross-track error exceeds limit: " +
                          std::to_string(lateral_guidance.cross_track_error_nm));
            return StatusCode::ERROR_SENSOR_FAILURE;
        }
    }

    // Validate vertical guidance
    if (vertical_guidance.guidance_valid) {
        // Check vertical speed limit
        if (std::abs(vertical_guidance.target_vertical_speed_fpm) >
            FCCFMSValidation::MAX_VERTICAL_SPEED_FPM) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Vertical speed command exceeds limit: " +
                          std::to_string(vertical_guidance.target_vertical_speed_fpm));
            return StatusCode::ERROR_SENSOR_FAILURE;
        }

        // Check flight path angle limit
        if (std::abs(vertical_guidance.flight_path_angle_deg) >
            FCCFMSValidation::MAX_FLIGHT_PATH_ANGLE_DEG) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Flight path angle exceeds limit: " +
                          std::to_string(vertical_guidance.flight_path_angle_deg));
            return StatusCode::ERROR_SENSOR_FAILURE;
        }

        // Check vertical deviation
        if (std::abs(vertical_guidance.vertical_deviation_ft) >
            FCCFMSValidation::MAX_VERTICAL_DEVIATION_FT) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Vertical deviation exceeds limit: " +
                          std::to_string(vertical_guidance.vertical_deviation_ft));
            return StatusCode::ERROR_SENSOR_FAILURE;
        }
    }

    return StatusCode::OK;
}

// Get cross-track error for monitoring
double FCCFMSNavigationInterface::getCrossTrackError() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return lateral_guidance_.cross_track_error_nm;
}

// Get vertical deviation for monitoring
double FCCFMSNavigationInterface::getVerticalDeviation() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return vertical_guidance_.vertical_deviation_ft;
}

// Check if waypoint sequencing is imminent
bool FCCFMSNavigationInterface::isWaypointSequencingImminent(
    double distance_threshold_nm) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return lateral_guidance_.guidance_valid &&
           lateral_guidance_.waypoint_distance_nm < distance_threshold_nm &&
           lateral_guidance_.waypoint_distance_nm > 0.0;
}

StatusCode FCCFMSNavigationInterface::startExternalReceiver() {
    if (!config_.external_guidance_required || !initialized_ || !fms_interface_ ||
        external_receiver_.joinable()) return StatusCode::OK;
    {
        std::lock_guard<std::mutex> lock(external_queue_mutex_);
        external_receiver_stopping_ = false;
    }
    try {
        external_receiver_ =
            std::thread(&FCCFMSNavigationInterface::receiveExternalWords, this);
    } catch (const std::system_error& error) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     std::string("FMS receiver could not start: ") + error.what());
        return StatusCode::ERROR_GENERAL;
    }
    return StatusCode::OK;
}

void FCCFMSNavigationInterface::unregisterARINC429Handlers() {
    if (!arinc429_interface_ || !config_.enable_arinc429_interface) return;
    using avionics::ARINC429Label;
    if (!config_.external_guidance_required) {
        for (const auto label : {
                 ARINC429Label::DESIRED_TRACK,
                 ARINC429Label::CROSS_TRACK_DEVIATION,
                 ARINC429Label::TRACK_ANGLE_ERROR,
                 ARINC429Label::ALONG_TRACK_DISTANCE,
                 ARINC429Label::WAYPOINT_BEARING,
                 ARINC429Label::WAYPOINT_DISTANCE,
                 ARINC429Label::SELECTED_ALTITUDE,
                 ARINC429Label::SELECTED_HEADING}) {
            arinc429_interface_->unregisterLabelHandler(label);
        }
        return;
    }
    const auto remove_range = [this](ARINC429Label first, ARINC429Label last) {
        for (uint16_t value = static_cast<uint16_t>(first);
             value <= static_cast<uint16_t>(last); ++value) {
            arinc429_interface_->unregisterLabelHandler(static_cast<ARINC429Label>(value));
        }
    };
    remove_range(ARINC429Label::FMS_PLAN_START, ARINC429Label::FMS_PLAN_ABORT);
    remove_range(ARINC429Label::FMS_GUIDANCE_START, ARINC429Label::FMS_GUIDANCE_PLAN_REVISION);
}

StatusCode FCCFMSNavigationInterface::registerARINC429Handlers() {
    if (!arinc429_interface_) return StatusCode::ERROR_INVALID_STATE;
    using namespace avionics;
    // Standalone labels must never modify a verified external guidance frame.
    if (!config_.external_guidance_required) {
        struct Field {
            ARINC429Label label;
            void (FCCFMSNavigationInterface::*handler)(const ARINC429Word&);
            bool critical;
        };
        using Receiver = FCCFMSNavigationInterface;
        static constexpr Field fields[] = {
            {ARINC429Label::DESIRED_TRACK, &Receiver::handleDesiredTrack, true},
            {ARINC429Label::CROSS_TRACK_DEVIATION, &Receiver::handleCrossTrackDeviation, true},
            {ARINC429Label::TRACK_ANGLE_ERROR, &Receiver::handleTrackAngleError, true},
            {ARINC429Label::ALONG_TRACK_DISTANCE, &Receiver::handleAlongTrackDistance, false},
            {ARINC429Label::WAYPOINT_BEARING, &Receiver::handleWaypointBearing, false},
            {ARINC429Label::WAYPOINT_DISTANCE, &Receiver::handleWaypointDistance, true},
            {ARINC429Label::SELECTED_ALTITUDE, &Receiver::handleSelectedAltitude, false},
            {ARINC429Label::SELECTED_HEADING, &Receiver::handleSelectedHeading, false}
        };
        for (const auto& field : fields) {
            const auto status = arinc429_interface_->registerLabelHandler(
                field.label, ARINC429LabelHandler(
                    [this, handler = field.handler](const ARINC429Word& word) {
                        (this->*handler)(word);
                    },
                    std::chrono::milliseconds(field.critical ? 200 : 500), field.critical));
            if (status != StatusCode::OK) return status;
        }
        return StatusCode::OK;
    }

    const auto receive_word = [this](const ARINC429Word& word) {
        enqueueExternalWords(&word, 1, false);
    };
    for (uint16_t value = static_cast<uint16_t>(ARINC429Label::FMS_PLAN_START);
         value <= static_cast<uint16_t>(ARINC429Label::FMS_PLAN_ABORT);
         ++value) {
        const auto status = arinc429_interface_->registerLabelHandler(
            static_cast<ARINC429Label>(value),
            ARINC429LabelHandler(
                receive_word,
                config_.max_plan_transfer_duration,
                false));
        if (status != StatusCode::OK) return status;
    }

    for (uint16_t value = static_cast<uint16_t>(ARINC429Label::FMS_GUIDANCE_START);
         value <= static_cast<uint16_t>(ARINC429Label::FMS_GUIDANCE_PLAN_REVISION);
         ++value) {
        const auto status = arinc429_interface_->registerLabelHandler(
            static_cast<ARINC429Label>(value),
            ARINC429LabelHandler(
                receive_word,
                config_.guidance_update_timeout,
                value != static_cast<uint16_t>(ARINC429Label::FMS_GUIDANCE_ABORT)));
        if (status != StatusCode::OK) return status;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Registered ARINC 429 handlers for FMS navigation labels");

    return StatusCode::OK;
}

StatusCode FCCFMSNavigationInterface::enqueueExternalWords(
    const avionics::ARINC429Word* words, size_t count, bool stream_gap_before) {
    {
        std::lock_guard<std::mutex> lock(external_queue_mutex_);
        if (external_receiver_stopping_) return StatusCode::ERROR_INVALID_STATE;
        if (stream_gap_before || count > EXTERNAL_WORD_QUEUE_CAPACITY - external_queue_size_) {
            external_queue_overflow_ = true;
            external_plan_fault_ = true;
            external_guidance_fault_ = true;
            external_queue_head_ = external_queue_tail_;
            external_queue_size_ = 0;
        }
        for (size_t i = 0; i < count; ++i) {
            external_word_queue_[external_queue_tail_] = words[i];
            external_queue_tail_ = (external_queue_tail_ + 1) % EXTERNAL_WORD_QUEUE_CAPACITY;
        }
        external_queue_size_ += count;
    }
    external_queue_cv_.notify_one();
    return StatusCode::OK;
}

void FCCFMSNavigationInterface::receiveExternalWords() {
    while (true) {
        avionics::ARINC429Word word;
        bool have_word = false;
        bool overflow = false;
        {
            std::unique_lock<std::mutex> lock(external_queue_mutex_);
            external_queue_cv_.wait_for(
                lock,
                std::chrono::milliseconds(50),
                [this] {
                    return external_queue_size_ != 0 ||
                           external_queue_overflow_ ||
                           external_receiver_stopping_;
                });
            if (external_receiver_stopping_ && external_queue_size_ == 0) {
                break;
            }
            overflow = external_queue_overflow_;
            external_queue_overflow_ = false;
            if (external_queue_size_ != 0) {
                word = external_word_queue_[external_queue_head_];
                external_queue_head_ =
                    (external_queue_head_ + 1) %
                    EXTERNAL_WORD_QUEUE_CAPACITY;
                --external_queue_size_;
                have_word = true;
            }
        }

        if (overflow) {
            // A gap can split either frame. Resume at the next valid start word.
            external_plan_assembly_.clear();
            external_plan_deadline_ = {};
            std::lock_guard<std::mutex> lock(external_guidance_mutex_);
            external_guidance_assembly_.clear();
            external_plan_fault_ = true;
            external_guidance_fault_ = true;
            fms_interface_->invalidateExternalNavigationGuidance();
            updateReceptionStats(false, 0.0);
        }
        if (!external_plan_assembly_.empty() &&
            std::chrono::steady_clock::now() > external_plan_deadline_) {
            external_plan_assembly_.clear();
            external_plan_deadline_ = {};
            external_plan_fault_ = true;
            updateReceptionStats(false, 0.0);
        }
        if (!have_word) continue;
        if (word.getLabel() >= static_cast<uint8_t>(avionics::ARINC429Label::FMS_GUIDANCE_START)) {
            handleExternalGuidanceWord(word);
        } else {
            processExternalPlanWord(word);
        }
    }
}

void FCCFMSNavigationInterface::processExternalPlanWord(
    const avionics::ARINC429Word& word) {
    using avionics::ARINC429Label;
    const auto start_label =
        static_cast<uint8_t>(ARINC429Label::FMS_PLAN_START);
    const auto commit_label =
        static_cast<uint8_t>(ARINC429Label::FMS_PLAN_COMMIT);
    const auto abort_label =
        static_cast<uint8_t>(ARINC429Label::FMS_PLAN_ABORT);
    const auto is_normal_word = [&word] {
        return word.isValid() &&
            word.getSSM() == static_cast<uint8_t>(
                avionics::ARINC429SSM::NORMAL_OPERATION);
    };

    if (word.getLabel() == start_label) {
        external_plan_assembly_.clear();
        external_plan_deadline_ = {};
        const auto now = std::chrono::steady_clock::now();
        if (!is_normal_word() || word.timestamp <= TimePoint{} || word.timestamp > now ||
            now - word.timestamp > config_.max_plan_transfer_duration ||
            ((word.getData() >> 16U) & 0x7U) !=
                fcc_fms_arinc429::PROTOCOL_VERSION ||
            (word.getData() & 0xFFFFU) == 0) {
            external_plan_fault_ = true;
            updateReceptionStats(false, 0.0);
            return;
        }
        external_plan_assembly_.push_back(word);
        external_plan_deadline_ = word.timestamp + config_.max_plan_transfer_duration;
        return;
    }

    if (word.getLabel() == abort_label) {
        external_plan_assembly_.clear();
        external_plan_deadline_ = {};
        external_plan_fault_ = true;
        updateReceptionStats(false, 0.0);
        return;
    }

    if (external_plan_assembly_.empty()) return;
    if (word.timestamp <= TimePoint{} ||
        word.timestamp < external_plan_assembly_.back().timestamp ||
        word.timestamp > std::chrono::steady_clock::now() || !is_normal_word() ||
        external_plan_assembly_.size() >= fcc_fms_arinc429::MAX_PLAN_TRANSFER_WORDS) {
        external_plan_assembly_.clear();
        external_plan_deadline_ = {};
        external_plan_fault_ = true;
        updateReceptionStats(false, 0.0);
        return;
    }

    external_plan_assembly_.push_back(word);
    if (word.getLabel() != commit_label) return;

    const auto assembly_time = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() -
        (external_plan_deadline_ - config_.max_plan_transfer_duration)).count();
    const auto plan_revision =
        fcc_fms_arinc429::decodeFlightPlan(external_plan_assembly_);
    external_plan_assembly_.clear();
    external_plan_deadline_ = {};
    if (!plan_revision) {
        external_plan_fault_ = true;
        updateReceptionStats(false, assembly_time);
        return;
    }

    if (last_external_plan_revision_ != 0 &&
        !isNewerSequence(plan_revision->revision, last_external_plan_revision_)) {
        external_plan_fault_ = true;
        {
            std::lock_guard<std::mutex> lock(stats_mutex_);
            ++reception_stats_.sequence_errors;
        }
        updateReceptionStats(false, assembly_time);
        return;
    }

    if (!fms_interface_) {
        external_plan_fault_ = true;
        updateReceptionStats(false, assembly_time);
        return;
    }

    std::unique_lock<std::mutex> guidance_commit_lock(external_guidance_mutex_);
    const StatusCode load_status = fms_interface_->loadExternalFlightPlan(
        plan_revision->flight_plan, plan_revision->revision);
    if (load_status != StatusCode::OK) {
        external_plan_fault_ = true;
        updateReceptionStats(false, assembly_time);
        return;
    }

    const auto committed_plan = fms_interface_->getActiveFlightPlan();
    last_external_plan_revision_ = plan_revision->revision;
    external_plan_fault_ = false;
    external_guidance_assembly_.clear();
    last_external_guidance_sequence_ = 0;
    last_external_guidance_revision_ = 0;
    external_guidance_seen_ = false;
    external_guidance_fault_ = false;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        lateral_guidance_ = FCCLateralGuidance{};
        vertical_guidance_ = FCCVerticalGuidance{};
        last_external_guidance_reception_ = {};
        updateFlightPlanCacheUnlocked(committed_plan);
    }
    guidance_commit_lock.unlock();
    updateReceptionStats(true, assembly_time);
}

void FCCFMSNavigationInterface::handleExternalGuidanceWord(
    const avionics::ARINC429Word& word) {
    using avionics::ARINC429Label;
    const auto start_label =
        static_cast<uint8_t>(ARINC429Label::FMS_GUIDANCE_START);
    const auto abort_label =
        static_cast<uint8_t>(ARINC429Label::FMS_GUIDANCE_ABORT);
    std::vector<avionics::ARINC429Word> complete_frame;
    bool invalidate_source = false;

    {
        std::lock_guard<std::mutex> lock(external_guidance_mutex_);
        if (word.getLabel() == start_label) {
            external_guidance_assembly_.clear();
            const uint32_t header = word.getData();
            const auto now = std::chrono::steady_clock::now();
            if (!word.isValid() ||
                word.getSSM() != static_cast<uint8_t>(
                    avionics::ARINC429SSM::NORMAL_OPERATION) ||
                word.timestamp <= TimePoint{} || word.timestamp > now ||
                now - word.timestamp > config_.guidance_update_timeout ||
                ((header >> 16U) & 0x7U) !=
                    fcc_fms_arinc429::PROTOCOL_VERSION ||
                (header & 0xFFFFU) == 0) {
                external_guidance_fault_ = true;
                invalidate_source = true;
            } else {
                external_guidance_assembly_.push_back(word);
            }
        } else if (word.getLabel() == abort_label) {
            external_guidance_assembly_.clear();
            external_guidance_fault_ = true;
            invalidate_source = true;
        } else if (!external_guidance_assembly_.empty()) {
            const auto frame_start = external_guidance_assembly_.front().timestamp;
            const auto now = std::chrono::steady_clock::now();
            if (!word.isValid() ||
                word.getSSM() != static_cast<uint8_t>(
                    avionics::ARINC429SSM::NORMAL_OPERATION) ||
                word.timestamp < external_guidance_assembly_.back().timestamp ||
                word.timestamp > now ||
                now - frame_start > config_.guidance_update_timeout ||
                external_guidance_assembly_.size() >=
                    fcc_fms_arinc429::GUIDANCE_TRANSFER_WORD_COUNT) {
                external_guidance_assembly_.clear();
                external_guidance_fault_ = true;
                invalidate_source = true;
            } else {
                external_guidance_assembly_.push_back(word);
                if (external_guidance_assembly_.size() ==
                    fcc_fms_arinc429::GUIDANCE_TRANSFER_WORD_COUNT) {
                    complete_frame = external_guidance_assembly_;
                    external_guidance_assembly_.clear();
                }
            }
        }
    }

    if (invalidate_source && fms_interface_ &&
        fms_interface_->isExternalNavigationGuidanceEnabled()) {
        fms_interface_->invalidateExternalNavigationGuidance();
    }
    if (!complete_frame.empty()) commitExternalGuidance(complete_frame);
}

void FCCFMSNavigationInterface::commitExternalGuidance(
    const std::vector<avionics::ARINC429Word>& words) {
    const double frame_time_ms = std::chrono::duration<double, std::milli>(
        words.back().timestamp - words.front().timestamp).count();
    const auto snapshot = fcc_fms_arinc429::decodeGuidance(words);
    if (!snapshot || frame_time_ms < 0.0 ||
        frame_time_ms > config_.guidance_update_timeout.count()) {
        external_guidance_fault_ = true;
        if (fms_interface_ &&
            fms_interface_->isExternalNavigationGuidanceEnabled()) {
            fms_interface_->invalidateExternalNavigationGuidance();
        }
        updateReceptionStats(false, frame_time_ms);
        return;
    }

    if (!fms_interface_ ||
        !fms_interface_->isExternalNavigationGuidanceEnabled()) {
        if (config_.external_guidance_required) {
            external_guidance_fault_ = true;
        }
        updateReceptionStats(false, frame_time_ms);
        return;
    }

    std::lock_guard<std::mutex> lock(external_guidance_mutex_);
    if (snapshot->plan_revision == last_external_guidance_revision_ &&
        last_external_guidance_sequence_ != 0 &&
        !isNewerSequence(snapshot->sequence, last_external_guidance_sequence_)) {
        {
            std::lock_guard<std::mutex> stats_lock(stats_mutex_);
            ++reception_stats_.sequence_errors;
        }
        updateReceptionStats(false, frame_time_ms);
        return;
    }

    LateralGuidanceCommand lateral;
    lateral.target_heading = snapshot->lateral.target_heading;
    lateral.target_track = snapshot->lateral.desired_track;
    lateral.cross_track_error_nm = snapshot->lateral.cross_track_error_nm;
    lateral.track_angle_error_deg = snapshot->lateral.track_angle_error_deg;
    lateral.capture_mode = snapshot->lateral.capture_mode;
    lateral.guidance_valid = snapshot->lateral.guidance_valid;
    lateral.distance_to_waypoint_nm = snapshot->lateral.waypoint_distance_nm;
    lateral.waypoint_bearing_deg = snapshot->lateral.waypoint_bearing;
    lateral.roll_steering_command_deg =
        snapshot->lateral.roll_steering_command_deg;

    VerticalGuidanceCommand vertical;
    vertical.target_altitude = snapshot->vertical.target_altitude;
    vertical.target_vertical_speed =
        snapshot->vertical.target_vertical_speed_fpm;
    vertical.vertical_deviation_ft = snapshot->vertical.vertical_deviation_ft;
    vertical.guidance_valid = snapshot->vertical.guidance_valid;
    vertical.top_of_descent_reached =
        snapshot->vertical.top_of_descent_reached;
    vertical.distance_to_tod_nm = snapshot->vertical.distance_to_tod_nm;
    vertical.flight_path_angle_deg =
        snapshot->vertical.flight_path_angle_deg;
    vertical.pitch_steering_command_deg =
        snapshot->vertical.pitch_steering_command_deg;
    vertical.vnav_path_mode = snapshot->vertical.vnav_path_mode;
    vertical.vnav_altitude_mode = snapshot->vertical.vnav_altitude_mode;

    const StatusCode publish_status =
        fms_interface_->publishExternalNavigationGuidance(
            lateral,
            vertical,
            snapshot->plan_revision,
            snapshot->active_waypoint_index,
            snapshot->lateral.timestamp);
    if (publish_status != StatusCode::OK) {
        if (publish_status == StatusCode::INVALID_DATA ||
            publish_status == StatusCode::ERROR_TIMING_VIOLATION) {
            external_guidance_fault_ = true;
            fms_interface_->invalidateExternalNavigationGuidance();
        }
        {
            std::lock_guard<std::mutex> stats_lock(stats_mutex_);
            ++reception_stats_.sequence_errors;
        }
        updateReceptionStats(false, frame_time_ms);
        return;
    }

    last_external_guidance_sequence_ = snapshot->sequence;
    last_external_guidance_revision_ = snapshot->plan_revision;
    const bool guidance_available = lateral.guidance_valid || vertical.guidance_valid;
    {
        std::unique_lock<std::mutex> cache_lock(data_mutex_);
        if (guidance_available &&
            flight_plan_data_.active_waypoint_index != snapshot->active_waypoint_index) {
            // The reception lock keeps the leg stable while reading the FMS.
            cache_lock.unlock();
            const auto plan = fms_interface_->getActiveFlightPlan();
            cache_lock.lock();
            updateFlightPlanCacheUnlocked(plan);
        }
        lateral_guidance_ = snapshot->lateral;
        vertical_guidance_ = snapshot->vertical;
        last_external_guidance_reception_ = guidance_available ? snapshot->lateral.timestamp : TimePoint{};
        external_guidance_seen_ = guidance_available;
        external_guidance_fault_ = false;
    }
    updateReceptionStats(true, frame_time_ms);
}

// ARINC 429 handlers
void FCCFMSNavigationInterface::handleDesiredTrack(const avionics::ARINC429Word& word) {
    if (!word.isValid()) return;

    std::lock_guard<std::mutex> lock(data_mutex_);

    // Decode track angle (0.0055 deg/bit resolution typical for ARINC 429)
    double track = avionics::arinc429_utils::decodeAttitude(word);

    lateral_guidance_.desired_track = track;
    lateral_guidance_.timestamp = word.timestamp;
}

void FCCFMSNavigationInterface::handleCrossTrackDeviation(const avionics::ARINC429Word& word) {
    if (!word.isValid()) return;

    std::lock_guard<std::mutex> lock(data_mutex_);

    // Decode cross-track error (typically in NM with scale factor)
    int32_t raw_data = static_cast<int32_t>(word.getData());
    double xte = raw_data * 0.0001; // Scale factor for NM

    lateral_guidance_.cross_track_error_nm = xte;
    lateral_guidance_.timestamp = word.timestamp;
}

void FCCFMSNavigationInterface::handleTrackAngleError(const avionics::ARINC429Word& word) {
    if (!word.isValid()) return;

    std::lock_guard<std::mutex> lock(data_mutex_);

    double tae = avionics::arinc429_utils::decodeAttitude(word);

    lateral_guidance_.track_angle_error_deg = tae;
    lateral_guidance_.timestamp = word.timestamp;
}

void FCCFMSNavigationInterface::handleAlongTrackDistance(const avionics::ARINC429Word& word) {
    if (!word.isValid()) return;

    std::lock_guard<std::mutex> lock(data_mutex_);

    // Decode along-track distance in NM
    int32_t raw_data = static_cast<int32_t>(word.getData());
    double atd = raw_data * 0.001; // Scale factor for NM

    // Update flight plan remaining distance
    flight_plan_data_.remaining_distance_nm = atd;
    flight_plan_data_.timestamp = word.timestamp;
}

void FCCFMSNavigationInterface::handleWaypointBearing(const avionics::ARINC429Word& word) {
    if (!word.isValid()) return;

    std::lock_guard<std::mutex> lock(data_mutex_);

    double bearing = avionics::arinc429_utils::decodeAttitude(word);

    lateral_guidance_.waypoint_bearing = bearing;
    lateral_guidance_.timestamp = word.timestamp;
}

void FCCFMSNavigationInterface::handleWaypointDistance(const avionics::ARINC429Word& word) {
    if (!word.isValid()) return;

    std::lock_guard<std::mutex> lock(data_mutex_);

    // Decode waypoint distance in NM
    int32_t raw_data = static_cast<int32_t>(word.getData());
    double distance = raw_data * 0.001; // Scale factor for NM

    lateral_guidance_.waypoint_distance_nm = distance;
    lateral_guidance_.guidance_valid = true;
    lateral_guidance_.timestamp = word.timestamp;
}

void FCCFMSNavigationInterface::handleSelectedAltitude(const avionics::ARINC429Word& word) {
    if (!word.isValid()) return;

    std::lock_guard<std::mutex> lock(data_mutex_);

    Feet altitude = avionics::arinc429_utils::decodeAltitude(word);

    vertical_guidance_.target_altitude = altitude;
    vertical_guidance_.guidance_valid = true;
    vertical_guidance_.timestamp = word.timestamp;
}

void FCCFMSNavigationInterface::handleSelectedHeading(const avionics::ARINC429Word& word) {
    if (!word.isValid()) return;

    std::lock_guard<std::mutex> lock(data_mutex_);

    Degrees heading = avionics::arinc429_utils::decodeAttitude(word);

    lateral_guidance_.target_heading = heading;
    lateral_guidance_.timestamp = word.timestamp;
}

void FCCFMSNavigationInterface::updateLateralGuidanceUnlocked(
    const LateralGuidanceCommand& fms_lateral) {
    // Convert FMS lateral guidance to FCC format
    lateral_guidance_.desired_track = fms_lateral.target_track;
    lateral_guidance_.target_heading = fms_lateral.target_heading;
    lateral_guidance_.cross_track_error_nm = fms_lateral.cross_track_error_nm;
    lateral_guidance_.track_angle_error_deg = fms_lateral.track_angle_error_deg;
    lateral_guidance_.waypoint_distance_nm = fms_lateral.distance_to_waypoint_nm;
    lateral_guidance_.waypoint_bearing = fms_lateral.waypoint_bearing_deg;
    lateral_guidance_.guidance_valid = fms_lateral.guidance_valid;
    lateral_guidance_.timestamp = fms_lateral.timestamp ==
            std::chrono::steady_clock::time_point{}
        ? std::chrono::steady_clock::now()
        : fms_lateral.timestamp;

    if (fms_lateral.external_source) {
        lateral_guidance_.roll_steering_command_deg =
            fms_lateral.roll_steering_command_deg;
    } else {
        const double xte_gain = 10.0;
        const double max_roll_command = 25.0;
        double roll_command = -lateral_guidance_.cross_track_error_nm * xte_gain;
        roll_command = std::max(-max_roll_command,
                                std::min(max_roll_command, roll_command));
        lateral_guidance_.roll_steering_command_deg = roll_command;
    }

    if (fms_lateral.external_source) {
        lateral_guidance_.capture_mode = fms_lateral.capture_mode;
    } else {
        lateral_guidance_.capture_mode =
            std::abs(lateral_guidance_.track_angle_error_deg) >
            FMSValidationCriteria::MAX_TRACKING_ANGLE_ERROR_DEG;
    }
}

void FCCFMSNavigationInterface::updateVerticalGuidanceUnlocked(
    const AircraftState& state, const VerticalGuidanceCommand& fms_vertical) {
    // Convert FMS vertical guidance to FCC format
    vertical_guidance_.target_altitude = fms_vertical.target_altitude;
    vertical_guidance_.target_vertical_speed_fpm = fms_vertical.target_vertical_speed;
    vertical_guidance_.vertical_deviation_ft = fms_vertical.vertical_deviation_ft;
    vertical_guidance_.top_of_descent_reached = fms_vertical.top_of_descent_reached;
    vertical_guidance_.distance_to_tod_nm = fms_vertical.distance_to_tod_nm;
    vertical_guidance_.guidance_valid = fms_vertical.guidance_valid;
    vertical_guidance_.timestamp = fms_vertical.timestamp ==
            std::chrono::steady_clock::time_point{}
        ? std::chrono::steady_clock::now()
        : fms_vertical.timestamp;

    if (fms_vertical.external_source) {
        vertical_guidance_.flight_path_angle_deg =
            fms_vertical.flight_path_angle_deg;
        vertical_guidance_.pitch_steering_command_deg =
            fms_vertical.pitch_steering_command_deg;
        vertical_guidance_.vnav_path_mode = fms_vertical.vnav_path_mode;
        vertical_guidance_.vnav_altitude_mode = fms_vertical.vnav_altitude_mode;
    } else {
        if (state.airspeed > 50.0) {
            const double ground_speed_fps = state.airspeed * 1.68781;
            const double vertical_speed_fps =
                vertical_guidance_.target_vertical_speed_fpm / 60.0;
            vertical_guidance_.flight_path_angle_deg =
                std::atan2(vertical_speed_fps, ground_speed_fps) * 180.0 / M_PI;
        }

        const double vertical_deviation_gain = 0.02;
        const double max_pitch_command = 15.0;
        double pitch_command =
            -vertical_guidance_.vertical_deviation_ft * vertical_deviation_gain;
        pitch_command = std::max(-max_pitch_command,
                                 std::min(max_pitch_command, pitch_command));
        vertical_guidance_.pitch_steering_command_deg = pitch_command;

        const double altitude_error =
            std::abs(vertical_guidance_.target_altitude - state.altitude);
        vertical_guidance_.vnav_altitude_mode = altitude_error < 200.0;
        vertical_guidance_.vnav_path_mode =
            !vertical_guidance_.vnav_altitude_mode;
    }
}

void FCCFMSNavigationInterface::updateFlightPlanCacheUnlocked(const FlightPlan& fms_plan) {
    const auto now = std::chrono::steady_clock::now();
    flight_plan_data_.flight_plan_id = fms_plan.flight_plan_id;
    flight_plan_data_.departure_airport = fms_plan.departure_airport;
    flight_plan_data_.arrival_airport = fms_plan.arrival_airport;
    flight_plan_data_.total_waypoints = static_cast<uint32_t>(fms_plan.waypoints.size());
    flight_plan_data_.active_waypoint_index = fms_plan.active_waypoint_index;
    flight_plan_data_.total_distance_nm = fms_plan.total_distance_nm;
    flight_plan_data_.estimated_time_remaining = fms_plan.total_flight_time;
    flight_plan_data_.plan_active = fms_plan.is_active;
    flight_plan_data_.plan_valid = fms_plan.is_valid;
    flight_plan_data_.timestamp = now;

    // Calculate remaining distance from active waypoint
    double remaining = 0.0;
    for (size_t i = fms_plan.active_waypoint_index; i < fms_plan.waypoints.size(); ++i) {
        remaining += fms_plan.waypoints[i].distance_nm;
    }
    flight_plan_data_.remaining_distance_nm = remaining;
    const size_t start_idx = fms_plan.active_waypoint_index;
    const size_t count = start_idx < fms_plan.waypoints.size()
        ? std::min<size_t>(config_.max_waypoints_cached,
                   fms_plan.waypoints.size() - start_idx)
        : 0U;
    waypoint_cache_.resize(count);

    for (size_t index = 0; index < count; ++index) {
        const size_t fms_index = start_idx + index;
        const Waypoint& fms_wp = fms_plan.waypoints[fms_index];
        auto& fcc_wp = waypoint_cache_[index];
        fcc_wp.identifier = fms_wp.identifier;
        fcc_wp.latitude_deg = fms_wp.position.latitude_degrees;
        fcc_wp.longitude_deg = fms_wp.position.longitude_degrees;
        fcc_wp.target_altitude = fms_wp.target_altitude;
        fcc_wp.target_speed = fms_wp.target_speed;
        fcc_wp.course_to_waypoint = fms_wp.course_to_waypoint;
        fcc_wp.distance_nm = fms_wp.distance_nm;
        fcc_wp.altitude_constraint = fms_wp.altitude_constraint;
        fcc_wp.speed_constraint = fms_wp.speed_constraint;
        fcc_wp.is_active = fms_index == start_idx;
        fcc_wp.timestamp = now;
    }
}

// Validate received navigation data
bool FCCFMSNavigationInterface::validateNavigationData(
    const FCCLateralGuidance& lateral,
    const FCCVerticalGuidance& vertical) const {

    // Check data freshness
    if (lateral.guidance_valid && !isDataFresh(lateral.timestamp)) {
        return false;
    }

    if (vertical.guidance_valid && !isDataFresh(vertical.timestamp)) {
        return false;
    }

    // Validate lateral guidance values
    if (lateral.guidance_valid) {
        if (std::abs(lateral.cross_track_error_nm) >
            FCCFMSValidation::MAX_CROSS_TRACK_ERROR_NM) {
            return false;
        }

        if (std::abs(lateral.track_angle_error_deg) >
            FCCFMSValidation::MAX_TRACK_ERROR_DEG) {
            return false;
        }

        // Check for NaN or infinity
        if (!std::isfinite(lateral.desired_track) ||
            !std::isfinite(lateral.cross_track_error_nm)) {
            return false;
        }
    }

    // Validate vertical guidance values
    if (vertical.guidance_valid) {
        if (std::abs(vertical.vertical_deviation_ft) >
            FCCFMSValidation::MAX_VERTICAL_DEVIATION_FT) {
            return false;
        }

        if (std::abs(vertical.target_vertical_speed_fpm) >
            FCCFMSValidation::MAX_VERTICAL_SPEED_FPM) {
            return false;
        }

        // Check for NaN or infinity
        if (!std::isfinite(vertical.target_altitude) ||
            !std::isfinite(vertical.vertical_deviation_ft)) {
            return false;
        }
    }

    return true;
}

// Check data freshness against configured timeout
bool FCCFMSNavigationInterface::isDataFresh(
    const std::chrono::steady_clock::time_point& timestamp,
    std::chrono::steady_clock::time_point now) const {
    return timestamp != std::chrono::steady_clock::time_point{} &&
           timestamp <= now + std::chrono::milliseconds(10) &&
           timestamp >= now - config_.max_data_age;
}

// Update data status based on current state
void FCCFMSNavigationInterface::updateDataStatusUnlocked() {
    bool lateral_valid = lateral_guidance_.guidance_valid &&
                        isDataFresh(lateral_guidance_.timestamp);
    bool vertical_valid = vertical_guidance_.guidance_valid &&
                         isDataFresh(vertical_guidance_.timestamp);
    bool plan_valid = flight_plan_data_.plan_valid;

    if (config_.external_guidance_required) {
        if (external_guidance_fault_) {
            data_status_ = FCCFMSDataStatus::INVALID;
            operational_ = false;
        } else if (lateral_valid && vertical_valid && plan_valid) {
            data_status_ = FCCFMSDataStatus::VALID;
            operational_ = true;
        } else if (plan_valid && (lateral_valid || vertical_valid)) {
            data_status_ = FCCFMSDataStatus::PARTIAL;
            operational_ = true;
        } else if (last_external_guidance_reception_ !=
                       std::chrono::steady_clock::time_point{} &&
                   !isDataFresh(last_external_guidance_reception_)) {
            data_status_ = FCCFMSDataStatus::STALE;
            operational_ = false;
        } else if (external_plan_fault_ && !plan_valid) {
            data_status_ = FCCFMSDataStatus::INVALID;
            operational_ = false;
        } else {
            data_status_ = FCCFMSDataStatus::NO_DATA;
            operational_ = false;
        }
        return;
    }

    if (lateral_valid && vertical_valid && plan_valid) {
        data_status_ = FCCFMSDataStatus::VALID;
        operational_ = true;
    } else if (lateral_valid || vertical_valid) {
        data_status_ = FCCFMSDataStatus::PARTIAL;
        operational_ = true;
    } else if (lateral_guidance_.guidance_valid || vertical_guidance_.guidance_valid) {
        data_status_ = FCCFMSDataStatus::STALE;
        operational_ = false;
    } else {
        data_status_ = FCCFMSDataStatus::NO_DATA;
        operational_ = false;
    }
}

// Log operation for certification evidence
void FCCFMSNavigationInterface::logOperation(
    const std::string& operation,
    StatusCode result,
    const std::string& details) const {

    if (!config_.enable_logging) {
        return;
    }

    auto now = std::chrono::system_clock::now();
    auto time_t_now = std::chrono::system_clock::to_time_t(now);

    std::ostringstream log_entry;
    log_entry << std::put_time(std::localtime(&time_t_now), "%Y-%m-%d %H:%M:%S");
    log_entry << " | " << operation;
    log_entry << " | " << static_cast<int>(result);
    if (!details.empty()) {
        log_entry << " | " << details;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (operation_log_.size() >= MAX_LOG_ENTRIES) {
        operation_log_.erase(operation_log_.begin(),
                            operation_log_.begin() + MAX_LOG_ENTRIES / 2);
    }

    operation_log_.push_back(log_entry.str());
}

// Update reception statistics
void FCCFMSNavigationInterface::updateReceptionStats(bool valid, double latency_ms, TimePoint deadline) {
    auto lock = lockWithDeadline(stats_mutex_, deadline);
    if (!lock.owns_lock()) return;

    reception_stats_.total_messages_received++;

    if (valid) {
        reception_stats_.valid_messages++;
        reception_stats_.last_valid_reception = std::chrono::steady_clock::now();
    } else {
        reception_stats_.invalid_messages++;
    }

    // Update latency statistics
    if (reception_stats_.total_messages_received == 1) {
        reception_stats_.average_latency_ms = latency_ms;
        reception_stats_.max_latency_ms = latency_ms;
    } else {
        // Running average
        reception_stats_.average_latency_ms =
            (reception_stats_.average_latency_ms *
             (reception_stats_.total_messages_received - 1) + latency_ms) /
            reception_stats_.total_messages_received;

        if (latency_ms > reception_stats_.max_latency_ms) {
            reception_stats_.max_latency_ms = latency_ms;
        }
    }

    // Calculate update rate
    auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::steady_clock::now() - reception_stats_.stats_reset_time).count();

    if (elapsed > 0) {
        double current_rate = static_cast<double>(reception_stats_.total_messages_received) / elapsed;

        if (reception_stats_.min_update_rate_hz == 0.0 ||
            current_rate < reception_stats_.min_update_rate_hz) {
            reception_stats_.min_update_rate_hz = current_rate;
        }
    }
}

} // namespace ap
