#include "fcc_fms_navigation_interface.h"
#include "logger.h"
#include "subsystem_errors.h"
#include "certification.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace ap {

// Default constructor
FCCFMSNavigationInterface::FCCFMSNavigationInterface()
    : FCCFMSNavigationInterface(Config{}) {
}

// Constructor
FCCFMSNavigationInterface::FCCFMSNavigationInterface(const Config& config)
    : config_(config) {
    // Initialize reception statistics
    reception_stats_.stats_reset_time = std::chrono::steady_clock::now();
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

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Initializing FCC-FMS Navigation Interface");

    // Initialize data structures
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        lateral_guidance_ = FCCLateralGuidance{};
        vertical_guidance_ = FCCVerticalGuidance{};
        flight_plan_data_ = FCCFlightPlanData{};
        waypoint_cache_.clear();
    }

    // Reset statistics
    resetReceptionStats();

    // Record initialization timing
    timing_metrics_["initialization_time_ms"] = 0.0;
    auto init_start = std::chrono::steady_clock::now();

    // Initialize ARINC 429 handlers if interface available
    if (arinc429_interface_ && config_.enable_arinc429_interface) {
        StatusCode status = registerARINC429Handlers();
        if (status != StatusCode::OK) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Failed to register ARINC 429 handlers for FMS data");
            // Continue - may use direct FMS interface instead
        }
    }

    auto init_end = std::chrono::steady_clock::now();
    timing_metrics_["initialization_time_ms"] =
        std::chrono::duration<double, std::milli>(init_end - init_start).count();

    initialized_ = true;
    data_status_ = FCCFMSDataStatus::INITIALIZING;

    logOperation("initialize", StatusCode::OK, "FCC-FMS interface initialized");
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "FCC-FMS Navigation Interface initialized successfully");

    return StatusCode::OK;
}

// Shutdown the FMS navigation interface
StatusCode FCCFMSNavigationInterface::shutdown() {
    if (!initialized_) {
        return StatusCode::OK;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Shutting down FCC-FMS Navigation Interface");

    // Clear data
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        lateral_guidance_ = FCCLateralGuidance{};
        vertical_guidance_ = FCCVerticalGuidance{};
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

    if (!arinc429_interface->isInitialized()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "ARINC 429 interface not initialized");
        return StatusCode::ERROR_INVALID_STATE;
    }

    arinc429_interface_ = arinc429_interface;

    // Register handlers if already initialized
    if (initialized_ && config_.enable_arinc429_interface) {
        StatusCode status = registerARINC429Handlers();
        if (status != StatusCode::OK) {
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

    fms_interface_ = fms_interface;
    operational_ = true;

    logOperation("connectFMSInterface", StatusCode::OK, "FMS interface connected");
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Connected to FMS interface for navigation data reception");

    return StatusCode::OK;
}

// Process incoming FMS navigation data
StatusCode FCCFMSNavigationInterface::processNavigationData(
    const AircraftState& current_state) {

    AP_REQUIREMENT_TRACE("IR-FCC-06",
        "Interface with FMS to receive flight plan and navigation data");

    if (!initialized_) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    auto process_start = std::chrono::steady_clock::now();

    StatusCode overall_status = StatusCode::OK;

    // Update from FMS interface if available
    if (fms_interface_) {
        Position current_position(
            current_state.position.latitude,
            current_state.position.longitude,
            current_state.position.altitude);
        const StatusCode position_status =
            fms_interface_->updateCurrentPosition(current_position);
        if (position_status != StatusCode::OK) {
            overall_status = position_status;
        }

        const StatusCode update_status = fms_interface_->processUpdates(current_state);
        if (update_status != StatusCode::OK && overall_status == StatusCode::OK) {
            overall_status = update_status;
        }

        // Update lateral guidance
        StatusCode lat_status = updateLateralGuidanceFromFMS(current_state);
        if (lat_status != StatusCode::OK) {
            overall_status = lat_status;
        }

        // Update vertical guidance
        StatusCode vert_status = updateVerticalGuidanceFromFMS(current_state);
        if (vert_status != StatusCode::OK && overall_status == StatusCode::OK) {
            overall_status = vert_status;
        }

        // Update flight plan data
        StatusCode plan_status = updateFlightPlanFromFMS();
        if (plan_status != StatusCode::OK && overall_status == StatusCode::OK) {
            overall_status = plan_status;
        }

        // Update waypoint cache
        StatusCode wp_status = updateWaypointCache();
        if (wp_status != StatusCode::OK && overall_status == StatusCode::OK) {
            overall_status = wp_status;
        }
    }

    // Validate navigation data if enabled
    if (config_.enable_validation) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (!validateNavigationData(lateral_guidance_, vertical_guidance_)) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "FMS navigation data validation failed");
            overall_status = StatusCode::ERROR_SENSOR_FAILURE;
        }
    }

    // Update data status
    updateDataStatus();

    // Record timing
    auto process_end = std::chrono::steady_clock::now();
    double process_time_ms =
        std::chrono::duration<double, std::milli>(process_end - process_start).count();
    timing_metrics_["last_process_time_ms"] = process_time_ms;

    // Update statistics
    updateReceptionStats(overall_status == StatusCode::OK, process_time_ms);

    // Check for alerts
    double xte = getCrossTrackError();
    if (std::abs(xte) > config_.max_cross_track_error_nm) {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        if (alert_callback_) {
            alert_callback_("Cross-track error exceeds limit: " +
                           std::to_string(xte) + " NM");
        }
    }

    double vdev = getVerticalDeviation();
    if (std::abs(vdev) > config_.max_vertical_deviation_ft) {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        if (alert_callback_) {
            alert_callback_("Vertical deviation exceeds limit: " +
                           std::to_string(vdev) + " ft");
        }
    }

    // Notify data update callback
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        if (data_update_callback_) {
            data_update_callback_(data_status_.load());
        }
    }

    return overall_status;
}

// Get current lateral guidance from FMS
std::optional<FCCLateralGuidance> FCCFMSNavigationInterface::getLateralGuidance() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!lateral_guidance_.guidance_valid) {
        return std::nullopt;
    }

    if (!isDataFresh(lateral_guidance_.timestamp)) {
        return std::nullopt;
    }

    return lateral_guidance_;
}

// Get current vertical guidance from FMS
std::optional<FCCVerticalGuidance> FCCFMSNavigationInterface::getVerticalGuidance() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!vertical_guidance_.guidance_valid) {
        return std::nullopt;
    }

    if (!isDataFresh(vertical_guidance_.timestamp)) {
        return std::nullopt;
    }

    return vertical_guidance_;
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
    std::lock_guard<std::mutex> lock(data_mutex_);
    return lateral_guidance_.guidance_valid &&
           isDataFresh(lateral_guidance_.timestamp);
}

// Check if vertical guidance is valid and current
bool FCCFMSNavigationInterface::isVerticalGuidanceValid() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return vertical_guidance_.guidance_valid &&
           isDataFresh(vertical_guidance_.timestamp);
}

// Check if flight plan data is valid
bool FCCFMSNavigationInterface::isFlightPlanValid() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return flight_plan_data_.plan_valid && flight_plan_data_.plan_active;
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

// Register ARINC 429 label handlers for FMS data
StatusCode FCCFMSNavigationInterface::registerARINC429Handlers() {
    if (!arinc429_interface_) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    using namespace avionics;

    // Register handler for desired track (label 050)
    arinc429_interface_->registerLabelHandler(
        ARINC429Label::DESIRED_TRACK,
        ARINC429LabelHandler(
            [this](const ARINC429Word& word) { handleDesiredTrack(word); },
            std::chrono::milliseconds(200),
            true  // critical
        )
    );

    // Register handler for cross-track deviation (label 051)
    arinc429_interface_->registerLabelHandler(
        ARINC429Label::CROSS_TRACK_DEVIATION,
        ARINC429LabelHandler(
            [this](const ARINC429Word& word) { handleCrossTrackDeviation(word); },
            std::chrono::milliseconds(200),
            true
        )
    );

    // Register handler for track angle error (label 052)
    arinc429_interface_->registerLabelHandler(
        ARINC429Label::TRACK_ANGLE_ERROR,
        ARINC429LabelHandler(
            [this](const ARINC429Word& word) { handleTrackAngleError(word); },
            std::chrono::milliseconds(200),
            true
        )
    );

    // Register handler for along-track distance (label 053)
    arinc429_interface_->registerLabelHandler(
        ARINC429Label::ALONG_TRACK_DISTANCE,
        ARINC429LabelHandler(
            [this](const ARINC429Word& word) { handleAlongTrackDistance(word); },
            std::chrono::milliseconds(500),
            false
        )
    );

    // Register handler for waypoint bearing (label 054)
    arinc429_interface_->registerLabelHandler(
        ARINC429Label::WAYPOINT_BEARING,
        ARINC429LabelHandler(
            [this](const ARINC429Word& word) { handleWaypointBearing(word); },
            std::chrono::milliseconds(500),
            false
        )
    );

    // Register handler for waypoint distance (label 055)
    arinc429_interface_->registerLabelHandler(
        ARINC429Label::WAYPOINT_DISTANCE,
        ARINC429LabelHandler(
            [this](const ARINC429Word& word) { handleWaypointDistance(word); },
            std::chrono::milliseconds(200),
            true
        )
    );

    // Register handler for selected altitude (label 074)
    arinc429_interface_->registerLabelHandler(
        ARINC429Label::SELECTED_ALTITUDE,
        ARINC429LabelHandler(
            [this](const ARINC429Word& word) { handleSelectedAltitude(word); },
            std::chrono::milliseconds(500),
            false
        )
    );

    // Register handler for selected heading (label 075)
    arinc429_interface_->registerLabelHandler(
        ARINC429Label::SELECTED_HEADING,
        ARINC429LabelHandler(
            [this](const ARINC429Word& word) { handleSelectedHeading(word); },
            std::chrono::milliseconds(500),
            false
        )
    );

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Registered ARINC 429 handlers for FMS navigation labels");

    return StatusCode::OK;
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

// Update lateral guidance from FMS interface
StatusCode FCCFMSNavigationInterface::updateLateralGuidanceFromFMS(
    const AircraftState& state) {

    if (!fms_interface_) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    // Get lateral guidance from FMS
    LateralGuidanceCommand fms_lateral = fms_interface_->computeLateralGuidance(state);

    std::lock_guard<std::mutex> lock(data_mutex_);

    // Convert FMS lateral guidance to FCC format
    lateral_guidance_.desired_track = fms_lateral.target_track;
    lateral_guidance_.target_heading = fms_lateral.target_heading;
    lateral_guidance_.cross_track_error_nm = fms_lateral.cross_track_error_nm;
    lateral_guidance_.track_angle_error_deg = fms_lateral.track_angle_error_deg;
    lateral_guidance_.waypoint_distance_nm = fms_lateral.distance_to_waypoint_nm;
    lateral_guidance_.guidance_valid = fms_lateral.guidance_valid;
    lateral_guidance_.timestamp = std::chrono::steady_clock::now();

    // Calculate roll steering command based on cross-track error
    // Simple proportional command for demonstration
    const double XTE_GAIN = 10.0;  // deg per NM
    const double MAX_ROLL_CMD = 25.0;  // deg
    double roll_cmd = -lateral_guidance_.cross_track_error_nm * XTE_GAIN;
    roll_cmd = std::max(-MAX_ROLL_CMD, std::min(MAX_ROLL_CMD, roll_cmd));
    lateral_guidance_.roll_steering_command_deg = roll_cmd;

    // Determine if in capture mode
    lateral_guidance_.capture_mode =
        (std::abs(lateral_guidance_.track_angle_error_deg) > 5.0);

    return StatusCode::OK;
}

// Update vertical guidance from FMS interface
StatusCode FCCFMSNavigationInterface::updateVerticalGuidanceFromFMS(
    const AircraftState& state) {

    if (!fms_interface_) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    // Get vertical guidance from FMS
    VerticalGuidanceCommand fms_vertical = fms_interface_->computeVerticalGuidance(state);

    std::lock_guard<std::mutex> lock(data_mutex_);

    // Convert FMS vertical guidance to FCC format
    vertical_guidance_.target_altitude = fms_vertical.target_altitude;
    vertical_guidance_.target_vertical_speed_fpm = fms_vertical.target_vertical_speed;
    vertical_guidance_.vertical_deviation_ft = fms_vertical.vertical_deviation_ft;
    vertical_guidance_.top_of_descent_reached = fms_vertical.top_of_descent_reached;
    vertical_guidance_.distance_to_tod_nm = fms_vertical.distance_to_tod_nm;
    vertical_guidance_.guidance_valid = fms_vertical.guidance_valid;
    vertical_guidance_.timestamp = std::chrono::steady_clock::now();

    // Calculate flight path angle from vertical speed and ground speed
    if (state.airspeed > 50.0) {  // Avoid division by zero
        double ground_speed_fps = state.airspeed * 1.68781;  // knots to fps
        double vs_fps = vertical_guidance_.target_vertical_speed_fpm / 60.0;
        vertical_guidance_.flight_path_angle_deg =
            std::atan2(vs_fps, ground_speed_fps) * 180.0 / M_PI;
    }

    // Calculate pitch steering command
    const double VDEV_GAIN = 0.02;  // deg per ft
    const double MAX_PITCH_CMD = 15.0;  // deg
    double pitch_cmd = -vertical_guidance_.vertical_deviation_ft * VDEV_GAIN;
    pitch_cmd = std::max(-MAX_PITCH_CMD, std::min(MAX_PITCH_CMD, pitch_cmd));
    vertical_guidance_.pitch_steering_command_deg = pitch_cmd;

    // Determine VNAV mode
    double alt_error = std::abs(vertical_guidance_.target_altitude - state.altitude);
    vertical_guidance_.vnav_altitude_mode = (alt_error < 200.0);
    vertical_guidance_.vnav_path_mode = !vertical_guidance_.vnav_altitude_mode;

    return StatusCode::OK;
}

// Update flight plan data from FMS interface
StatusCode FCCFMSNavigationInterface::updateFlightPlanFromFMS() {
    if (!fms_interface_) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    // Get flight plan from FMS
    FlightPlan fms_plan = fms_interface_->getActiveFlightPlan();

    std::lock_guard<std::mutex> lock(data_mutex_);

    flight_plan_data_.flight_plan_id = fms_plan.flight_plan_id;
    flight_plan_data_.departure_airport = fms_plan.departure_airport;
    flight_plan_data_.arrival_airport = fms_plan.arrival_airport;
    flight_plan_data_.total_waypoints = static_cast<uint32_t>(fms_plan.waypoints.size());
    flight_plan_data_.active_waypoint_index = fms_plan.active_waypoint_index;
    flight_plan_data_.total_distance_nm = fms_plan.total_distance_nm;
    flight_plan_data_.estimated_time_remaining = fms_plan.total_flight_time;
    flight_plan_data_.plan_active = fms_plan.is_active;
    flight_plan_data_.plan_valid = fms_plan.is_valid;
    flight_plan_data_.timestamp = std::chrono::steady_clock::now();

    // Calculate remaining distance from active waypoint
    double remaining = 0.0;
    for (size_t i = fms_plan.active_waypoint_index; i < fms_plan.waypoints.size(); ++i) {
        remaining += fms_plan.waypoints[i].distance_nm;
    }
    flight_plan_data_.remaining_distance_nm = remaining;

    return StatusCode::OK;
}

// Update waypoint cache from FMS interface
StatusCode FCCFMSNavigationInterface::updateWaypointCache() {
    if (!fms_interface_) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    // Get flight plan from FMS
    FlightPlan fms_plan = fms_interface_->getActiveFlightPlan();

    std::lock_guard<std::mutex> lock(data_mutex_);

    waypoint_cache_.clear();
    auto now = std::chrono::steady_clock::now();

    // Cache waypoints starting from active waypoint
    uint32_t start_idx = fms_plan.active_waypoint_index;
    uint32_t count = 0;

    for (size_t i = start_idx;
         i < fms_plan.waypoints.size() && count < config_.max_waypoints_cached;
         ++i, ++count) {

        const Waypoint& fms_wp = fms_plan.waypoints[i];

        FCCNavigationWaypoint fcc_wp;
        fcc_wp.identifier = fms_wp.identifier;
        fcc_wp.latitude_deg = fms_wp.position.latitude_degrees;
        fcc_wp.longitude_deg = fms_wp.position.longitude_degrees;
        fcc_wp.target_altitude = fms_wp.target_altitude;
        fcc_wp.target_speed = fms_wp.target_speed;
        fcc_wp.course_to_waypoint = fms_wp.course_to_waypoint;
        fcc_wp.distance_nm = fms_wp.distance_nm;
        fcc_wp.altitude_constraint = fms_wp.altitude_constraint;
        fcc_wp.speed_constraint = fms_wp.speed_constraint;
        fcc_wp.is_active = (i == start_idx);
        fcc_wp.timestamp = now;

        waypoint_cache_.push_back(fcc_wp);
    }

    return StatusCode::OK;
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
    const std::chrono::steady_clock::time_point& timestamp) const {

    auto now = std::chrono::steady_clock::now();
    auto age = std::chrono::duration_cast<std::chrono::milliseconds>(now - timestamp);

    return age <= config_.max_data_age;
}

// Update data status based on current state
void FCCFMSNavigationInterface::updateDataStatus() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    bool lateral_valid = lateral_guidance_.guidance_valid &&
                        isDataFresh(lateral_guidance_.timestamp);
    bool vertical_valid = vertical_guidance_.guidance_valid &&
                         isDataFresh(vertical_guidance_.timestamp);
    bool plan_valid = flight_plan_data_.plan_valid;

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
void FCCFMSNavigationInterface::updateReceptionStats(bool valid, double latency_ms) {
    std::lock_guard<std::mutex> lock(stats_mutex_);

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
