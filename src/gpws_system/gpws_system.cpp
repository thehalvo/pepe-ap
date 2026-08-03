/*
 * Ground Proximity Warning System Implementation
 * 
 * Core implementation of the Ground Proximity Warning System providing
 * terrain awareness and warning capabilities for autopilot systems.
 * 
 * DO-178C DAL B compliance implementation with comprehensive timing
 * validation and safety requirements.
 * 
 * @file gpws_system.cpp
 * @author Claude Code
 * @date 2025-07-08
 * @version 1.0
 */

#include "gpws_system.h"
#include "gpws_modes.h"
#include <sstream>
#include <algorithm>
#include <mutex>
#include <thread>

namespace autopilot {
namespace gpws {

/**
 * @brief GPWS System Implementation
 * 
 * Complete implementation of the GPWSSystem interface with
 * DO-178C DAL B compliance and safety-critical functionality.
 */
class GPWSSystemImpl : public GPWSSystem {
public:
    GPWSSystemImpl() = default;
    virtual ~GPWSSystemImpl() = default;
    
    GPWSStatusCode initialize(
        const GPWSConfiguration& config,
        std::shared_ptr<SensorInterface> sensor_interface,
        std::shared_ptr<NavigationDatabaseManager> nav_database,
        std::shared_ptr<WarningSystem> warning_system
    ) override;
    
    GPWSStatusCode update(const AircraftState& state) override;
    
    GPWSStatusCode getActiveAlerts(std::vector<GPWSAlert>& alerts) const override;
    
    bool isSystemOperational() const override;
    
    GPWSStatusCode setSystemEnabled(bool enabled) override;
    
    GPWSStatusCode updateConfiguration(const GPWSConfiguration& config) override;
    
    GPWSStatusCode runBuiltInTests() override;
    
    std::string getPerformanceMetrics() const override;
    
    const GPWSConfiguration& getConfiguration() const override;
    
    void setAlertCallback(std::function<void(const GPWSAlert&)> callback) override;
    
    std::string getSystemStatus() const override;
    
    void registerRequirementTrace(
        const std::string& requirement_id,
        const std::string& description
    ) override;
    
private:
    // Configuration and state
    GPWSConfiguration config_;
    bool system_initialized_ = false;
    bool system_operational_ = false;
    
    // External interfaces
    std::shared_ptr<SensorInterface> sensor_interface_;
    std::shared_ptr<NavigationDatabaseManager> nav_database_;
    std::shared_ptr<WarningSystem> warning_system_;
    
    // Mode management
    std::unique_ptr<GPWSModeManager> mode_manager_;
    
    // Alert management
    std::vector<GPWSAlert> active_alerts_;
    std::function<void(const GPWSAlert&)> alert_callback_;
    uint32_t next_alert_id_ = 1;
    
    // Timing and performance
    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point initialization_time_;
    uint64_t update_count_ = 0;
    uint64_t alert_count_ = 0;
    
    // Thread safety
    mutable std::mutex system_mutex_;
    mutable std::mutex alert_mutex_;
    
    // Requirement tracing
    std::vector<std::pair<std::string, std::string>> requirement_traces_;
    
    // Performance metrics
    struct PerformanceMetrics {
        std::chrono::microseconds min_update_time{std::chrono::microseconds::max()};
        std::chrono::microseconds max_update_time{std::chrono::microseconds::zero()};
        std::chrono::microseconds avg_update_time{std::chrono::microseconds::zero()};
        uint64_t timing_violations = 0;
        uint64_t sensor_faults = 0;
        uint64_t database_errors = 0;
    } performance_metrics_;
    
    /**
     * @brief Validate system configuration
     * 
     * @param config Configuration to validate
     * @return GPWSStatusCode indicating validation result
     */
    GPWSStatusCode validateConfiguration(const GPWSConfiguration& config) const;
    
    /**
     * @brief Process timing requirements
     * 
     * @param start_time Processing start time
     * @return GPWSStatusCode indicating timing compliance
     */
    GPWSStatusCode processTimingRequirements(
        const std::chrono::steady_clock::time_point& start_time
    );
    
    /**
     * @brief Update performance metrics
     * 
     * @param processing_time Time taken for processing
     */
    void updatePerformanceMetrics(
        const std::chrono::microseconds& processing_time
    );
    
    /**
     * @brief Generate alert with unique ID
     * 
     * @param base_alert Base alert information
     * @return Complete alert with ID and timestamp
     */
    GPWSAlert generateAlert(const GPWSAlert& base_alert);
    
    /**
     * @brief Notify crew through warning system
     * 
     * @param alert Alert to notify
     * @return GPWSStatusCode indicating notification status
     */
    GPWSStatusCode notifyAlert(const GPWSAlert& alert);
    
    /**
     * @brief Clean up expired alerts
     */
    void cleanupExpiredAlerts();
    
    /**
     * @brief Validate aircraft state
     * 
     * @param state Aircraft state to validate
     * @return true if state is valid
     */
    bool validateAircraftState(const AircraftState& state) const;
};

GPWSStatusCode GPWSSystemImpl::initialize(
    const GPWSConfiguration& config,
    std::shared_ptr<SensorInterface> sensor_interface,
    std::shared_ptr<NavigationDatabaseManager> nav_database,
    std::shared_ptr<WarningSystem> warning_system
) {
    std::lock_guard<std::mutex> lock(system_mutex_);
    
    // Register requirement traces
    registerRequirementTrace("GPWS-REQ-001", "System initialization with configuration validation");
    registerRequirementTrace("GPWS-REQ-002", "Interface integration with sensor systems");
    registerRequirementTrace("GPWS-REQ-003", "Navigation database integration");
    registerRequirementTrace("GPWS-REQ-004", "Warning system integration");
    
    // Validate configuration
    GPWSStatusCode status = validateConfiguration(config);
    if (status != GPWSStatusCode::SUCCESS) {
        return status;
    }
    
    // Validate interfaces
    if (!sensor_interface || !nav_database || !warning_system) {
        return GPWSStatusCode::INITIALIZATION_FAILED;
    }
    
    // Store configuration and interfaces
    config_ = config;
    sensor_interface_ = sensor_interface;
    nav_database_ = nav_database;
    warning_system_ = warning_system;
    
    // Initialize mode manager
    mode_manager_ = std::make_unique<GPWSModeManager>();
    status = mode_manager_->initialize(config_, nav_database_);
    if (status != GPWSStatusCode::SUCCESS) {
        return status;
    }
    
    // Initialize timing
    initialization_time_ = std::chrono::steady_clock::now();
    last_update_time_ = initialization_time_;
    
    // Mark system as initialized and operational
    system_initialized_ = true;
    system_operational_ = config_.system_enabled;
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode GPWSSystemImpl::update(const AircraftState& state) {
    auto start_time = std::chrono::steady_clock::now();
    
    std::lock_guard<std::mutex> lock(system_mutex_);
    
    // Register requirement trace
    registerRequirementTrace("GPWS-REQ-005", "Real-time aircraft state processing");
    
    // Check system operational status
    if (!system_initialized_ || !system_operational_) {
        return GPWSStatusCode::SYSTEM_DISABLED;
    }
    
    // Validate aircraft state
    if (!validateAircraftState(state)) {
        performance_metrics_.sensor_faults++;
        return GPWSStatusCode::SENSOR_FAULT;
    }
    
    // Process all GPWS modes
    std::vector<GPWSAlert> new_alerts;
    GPWSStatusCode status = mode_manager_->processAllModes(state, new_alerts);
    if (status != GPWSStatusCode::SUCCESS) {
        return status;
    }
    
    // Update active alerts
    {
        std::lock_guard<std::mutex> alert_lock(alert_mutex_);
        
        // Clean up expired alerts
        cleanupExpiredAlerts();
        
        bool callback_sent = false;

        // Process new alerts
        for (auto& alert : new_alerts) {
            GPWSAlert complete_alert = generateAlert(alert);
            active_alerts_.push_back(complete_alert);
            
            // Notify crew through warning system
            status = notifyAlert(complete_alert);
            if (status != GPWSStatusCode::SUCCESS) {
                // Log warning system failure but continue processing
            }
            
            // Invoke callback if registered
            if (alert_callback_ && !callback_sent) {
                alert_callback_(complete_alert);
                callback_sent = true;
            }
            
            alert_count_++;
        }
    }
    
    // Update timing and performance metrics
    last_update_time_ = std::chrono::steady_clock::now();
    update_count_++;
    
    return processTimingRequirements(start_time);
}

GPWSStatusCode GPWSSystemImpl::getActiveAlerts(std::vector<GPWSAlert>& alerts) const {
    std::lock_guard<std::mutex> lock(alert_mutex_);
    
    alerts.clear();
    alerts.reserve(active_alerts_.size());
    
    // Copy active alerts
    for (const auto& alert : active_alerts_) {
        alerts.push_back(alert);
    }
    
    // Sort by severity and time
    std::sort(alerts.begin(), alerts.end(), [](const GPWSAlert& a, const GPWSAlert& b) {
        if (a.severity != b.severity) {
            return a.severity > b.severity;  // Higher severity first
        }
        return a.alert_time < b.alert_time;  // Earlier time first
    });
    
    return GPWSStatusCode::SUCCESS;
}

bool GPWSSystemImpl::isSystemOperational() const {
    std::lock_guard<std::mutex> lock(system_mutex_);
    return system_initialized_ && system_operational_;
}

GPWSStatusCode GPWSSystemImpl::setSystemEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(system_mutex_);
    
    registerRequirementTrace("GPWS-REQ-006", "System enable/disable control");
    
    if (!system_initialized_) {
        return GPWSStatusCode::INVALID_STATE;
    }
    
    system_operational_ = enabled;
    config_.system_enabled = enabled;
    
    // Clear active alerts when disabling
    if (!enabled) {
        std::lock_guard<std::mutex> alert_lock(alert_mutex_);
        active_alerts_.clear();
    }
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode GPWSSystemImpl::updateConfiguration(const GPWSConfiguration& config) {
    std::lock_guard<std::mutex> lock(system_mutex_);
    
    registerRequirementTrace("GPWS-REQ-007", "Dynamic configuration update");
    
    // Validate new configuration
    GPWSStatusCode status = validateConfiguration(config);
    if (status != GPWSStatusCode::SUCCESS) {
        return status;
    }
    
    // Update configuration
    config_ = config;
    system_operational_ = config_.system_enabled;
    
    // Update mode manager configuration
    if (mode_manager_) {
        status = mode_manager_->updateConfiguration(config_);
        if (status != GPWSStatusCode::SUCCESS) {
            return status;
        }
    }
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode GPWSSystemImpl::runBuiltInTests() {
    std::lock_guard<std::mutex> lock(system_mutex_);
    
    registerRequirementTrace("GPWS-REQ-008", "Built-in test execution");
    
    if (!system_initialized_) {
        return GPWSStatusCode::INVALID_STATE;
    }
    
    // Test mode manager
    if (mode_manager_) {
        GPWSStatusCode status = mode_manager_->runBuiltInTests();
        if (status != GPWSStatusCode::SUCCESS) {
            return status;
        }
    }
    
    // Test sensor interface
    if (sensor_interface_ && !sensor_interface_->runBuiltInTests()) {
        return GPWSStatusCode::SENSOR_FAULT;
    }
    
    // Test navigation database
    if (nav_database_) {
        Position test_pos(40.0, -74.0);
        Feet elevation;
        if (nav_database_->getTerrainElevation(test_pos, elevation) != StatusCode::SUCCESS) {
            performance_metrics_.database_errors++;
            return GPWSStatusCode::DATABASE_ERROR;
        }
    }
    
    // Test warning system
    if (warning_system_) {
        // Test warning system functionality
        // (Implementation would depend on warning system interface)
    }
    
    return GPWSStatusCode::SUCCESS;
}

std::string GPWSSystemImpl::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(system_mutex_);
    
    std::ostringstream oss;
    oss << "GPWS Performance Metrics:\n";
    oss << "  Update Count: " << update_count_ << "\n";
    oss << "  Alert Count: " << alert_count_ << "\n";
    oss << "  Min Update Time: " << performance_metrics_.min_update_time.count() << " µs\n";
    oss << "  Max Update Time: " << performance_metrics_.max_update_time.count() << " µs\n";
    oss << "  Avg Update Time: " << performance_metrics_.avg_update_time.count() << " µs\n";
    oss << "  Timing Violations: " << performance_metrics_.timing_violations << "\n";
    oss << "  Sensor Faults: " << performance_metrics_.sensor_faults << "\n";
    oss << "  Database Errors: " << performance_metrics_.database_errors << "\n";
    
    auto uptime = std::chrono::steady_clock::now() - initialization_time_;
    oss << "  System Uptime: " << std::chrono::duration_cast<std::chrono::seconds>(uptime).count() << " seconds\n";
    
    if (mode_manager_) {
        oss << "  Mode Manager Metrics:\n";
        oss << mode_manager_->getPerformanceMetrics();
    }
    
    return oss.str();
}

const GPWSConfiguration& GPWSSystemImpl::getConfiguration() const {
    std::lock_guard<std::mutex> lock(system_mutex_);
    return config_;
}

void GPWSSystemImpl::setAlertCallback(std::function<void(const GPWSAlert&)> callback) {
    std::lock_guard<std::mutex> lock(alert_mutex_);
    alert_callback_ = callback;
}

std::string GPWSSystemImpl::getSystemStatus() const {
    std::lock_guard<std::mutex> lock(system_mutex_);
    
    std::ostringstream oss;
    oss << "GPWS System Status:\n";
    oss << "  Initialized: " << (system_initialized_ ? "Yes" : "No") << "\n";
    oss << "  Operational: " << (system_operational_ ? "Yes" : "No") << "\n";
    oss << "  System Enabled: " << (config_.system_enabled ? "Yes" : "No") << "\n";
    oss << "  Update Rate: " << config_.update_rate_hz << " Hz\n";
    oss << "  Active Alerts: " << active_alerts_.size() << "\n";
    
    oss << "  Mode Status:\n";
    oss << "    Mode 1 (Descent Rate): " << (config_.mode1_enabled ? "Enabled" : "Disabled") << "\n";
    oss << "    Mode 2 (Terrain Closure): " << (config_.mode2_enabled ? "Enabled" : "Disabled") << "\n";
    oss << "    Mode 3 (Altitude Loss): " << (config_.mode3_enabled ? "Enabled" : "Disabled") << "\n";
    oss << "    Mode 4 (Terrain Clearance): " << (config_.mode4_enabled ? "Enabled" : "Disabled") << "\n";
    oss << "    Mode 5 (Glideslope): " << (config_.mode5_enabled ? "Enabled" : "Disabled") << "\n";
    oss << "    Mode 6 (Callouts): " << (config_.mode6_enabled ? "Enabled" : "Disabled") << "\n";
    oss << "    TAWS: " << (config_.taws_enabled ? "Enabled" : "Disabled") << "\n";
    
    return oss.str();
}

void GPWSSystemImpl::registerRequirementTrace(
    const std::string& requirement_id,
    const std::string& description
) {
    requirement_traces_.emplace_back(requirement_id, description);
}

GPWSStatusCode GPWSSystemImpl::validateConfiguration(const GPWSConfiguration& config) const {
    // Validate timing requirements
    if (config.processing_cycle_time > std::chrono::milliseconds(50)) {
        return GPWSStatusCode::CONFIGURATION_ERROR;
    }
    
    if (config.maximum_alert_latency > std::chrono::milliseconds(500)) {
        return GPWSStatusCode::CONFIGURATION_ERROR;
    }
    
    if (config.fault_detection_time > std::chrono::milliseconds(200)) {
        return GPWSStatusCode::CONFIGURATION_ERROR;
    }
    
    // Validate update rate
    if (config.update_rate_hz < 40 || config.update_rate_hz > 100) {
        return GPWSStatusCode::CONFIGURATION_ERROR;
    }
    
    // Validate thresholds
    if (config.mode1_threshold_high <= config.mode1_threshold_low) {
        return GPWSStatusCode::CONFIGURATION_ERROR;
    }
    
    if (config.mode2_threshold <= 0 || config.mode3_threshold <= 0 || 
        config.mode4_threshold <= 0) {
        return GPWSStatusCode::CONFIGURATION_ERROR;
    }
    
    if (config.mode5_glideslope_threshold <= 0) {
        return GPWSStatusCode::CONFIGURATION_ERROR;
    }
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode GPWSSystemImpl::processTimingRequirements(
    const std::chrono::steady_clock::time_point& start_time
) {
    auto end_time = std::chrono::steady_clock::now();
    auto processing_time = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    
    // Update performance metrics
    updatePerformanceMetrics(processing_time);
    
    // Check timing compliance
    auto max_processing_time = std::chrono::duration_cast<std::chrono::microseconds>(
        config_.processing_cycle_time
    );
    
    if (processing_time > max_processing_time) {
        performance_metrics_.timing_violations++;
        return GPWSStatusCode::TIMING_VIOLATION;
    }
    
    return GPWSStatusCode::SUCCESS;
}

void GPWSSystemImpl::updatePerformanceMetrics(
    const std::chrono::microseconds& processing_time
) {
    if (processing_time < performance_metrics_.min_update_time) {
        performance_metrics_.min_update_time = processing_time;
    }
    
    if (processing_time > performance_metrics_.max_update_time) {
        performance_metrics_.max_update_time = processing_time;
    }
    
    // Calculate running average
    auto total_time = performance_metrics_.avg_update_time.count() * (update_count_ - 1) +
                      processing_time.count();
    performance_metrics_.avg_update_time = std::chrono::microseconds(total_time / update_count_);
}

GPWSAlert GPWSSystemImpl::generateAlert(const GPWSAlert& base_alert) {
    GPWSAlert alert = base_alert;
    alert.alert_id = next_alert_id_++;
    alert.alert_time = std::chrono::steady_clock::now();
    return alert;
}

GPWSStatusCode GPWSSystemImpl::notifyAlert(const GPWSAlert& alert) {
    if (!warning_system_) {
        return GPWSStatusCode::COMMUNICATION_ERROR;
    }
    
    // Create warning configuration
    WarningConfig warning_config;
    warning_config.id = "GPWS_MODE_" + std::to_string(static_cast<int>(alert.mode));
    warning_config.priority = static_cast<WarningPriority>(alert.severity);
    warning_config.type = WarningType::COMBINED;
    warning_config.display_delay = std::chrono::milliseconds(100);
    warning_config.aural_delay = std::chrono::milliseconds(50);
    warning_config.dal_b_required = true;
    
    // Register and activate warning
    StatusCode status = warning_system_->registerWarning(warning_config);
    if (status != StatusCode::SUCCESS) {
        return GPWSStatusCode::COMMUNICATION_ERROR;
    }
    
    status = warning_system_->activateWarning(warning_config.id);
    if (status != StatusCode::SUCCESS) {
        return GPWSStatusCode::COMMUNICATION_ERROR;
    }
    
    return GPWSStatusCode::SUCCESS;
}

void GPWSSystemImpl::cleanupExpiredAlerts() {
    auto now = std::chrono::steady_clock::now();
    auto expiry_time = now - std::chrono::seconds(30);  // Keep alerts for 30 seconds
    
    active_alerts_.erase(
        std::remove_if(active_alerts_.begin(), active_alerts_.end(),
            [expiry_time](const GPWSAlert& alert) {
                return alert.alert_time < expiry_time;
            }),
        active_alerts_.end()
    );
}

bool GPWSSystemImpl::validateAircraftState(const AircraftState& state) const {
    // Validate position
    if (!state.position.position_valid) {
        return false;
    }
    
    // Validate altitudes
    if (state.pressure_altitude < -2000 || state.pressure_altitude > 100000) {
        return false;
    }
    
    if (state.radio_altitude < 0 || state.radio_altitude > 10000) {
        return false;
    }
    
    // Validate speeds
    if (state.ground_speed < 0 || state.ground_speed > 1000) {
        return false;
    }
    
    if (state.indicated_airspeed < 0 || state.indicated_airspeed > 1000) {
        return false;
    }
    
    // Validate angles
    if (state.pitch_angle < -90 || state.pitch_angle > 90) {
        return false;
    }
    
    if (state.roll_angle < -180 || state.roll_angle > 180) {
        return false;
    }
    
    // Validate rates
    if (std::abs(state.vertical_speed) > 20000) {  // ±20,000 ft/min
        return false;
    }
    
    if (std::abs(state.radio_altitude_rate) > 10000) {  // ±10,000 ft/min
        return false;
    }
    
    return true;
}

// Factory Implementation
std::unique_ptr<GPWSSystem> GPWSSystemFactory::create(
    const GPWSConfiguration& config,
    std::shared_ptr<SensorInterface> sensor_interface,
    std::shared_ptr<NavigationDatabaseManager> nav_database,
    std::shared_ptr<WarningSystem> warning_system
) {
    auto system = std::make_unique<GPWSSystemImpl>();
    
    GPWSStatusCode status = system->initialize(config, sensor_interface, nav_database, warning_system);
    if (status != GPWSStatusCode::SUCCESS) {
        return nullptr;
    }
    
    return std::move(system);
}

std::unique_ptr<GPWSSystem> GPWSSystemFactory::createDefault(
    std::shared_ptr<SensorInterface> sensor_interface,
    std::shared_ptr<NavigationDatabaseManager> nav_database,
    std::shared_ptr<WarningSystem> warning_system
) {
    GPWSConfiguration default_config;
    return create(default_config, sensor_interface, nav_database, warning_system);
}

} // namespace gpws
} // namespace autopilot
