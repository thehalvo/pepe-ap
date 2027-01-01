#include "cockpit_display_coordinator.h"
#include "arinc664_display_driver.h"
#include "cockpit_display_renderer.h"
#include "stall_protection.h"
#include <chrono>
#include <algorithm>
#include <array>
#include <cctype>
#include <iostream>
#include <unordered_set>
#include <utility>

namespace pilot_interfaces {

namespace {

constexpr char MODE_INTEGRITY_SOURCE[] = "FCC_MODE_STATUS";

struct ScopeExit {
    std::function<void()> action;

    ~ScopeExit() {
        if (action) {
            action();
        }
    }
};

}

CockpitDisplayCoordinator::CockpitDisplayCoordinator() 
    : mcp_(std::make_unique<ModeControlPanel>()),
      pfd_(std::make_unique<PrimaryFlightDisplay>()),
      nd_(std::make_unique<NavigationDisplay>()) {
    
    // Initialize compliance metrics
    compliance_metrics_ = {};
    compliance_metrics_.mcp_timing_compliant = true;
    compliance_metrics_.pfd_timing_compliant = true;
    compliance_metrics_.nd_timing_compliant = true;
    compliance_metrics_.aural_timing_compliant = true;
}

CockpitDisplayCoordinator::~CockpitDisplayCoordinator() {
    if (sensor_interface_) {
        sensor_interface_->getValidationManager().setCrewAlertDispatcher({});
    }
    stopSensorFaultDispatch();

    if (afd_ && annunciation_callback_id_ > 0) {
        afd_->getAnnunciationManager().unregisterDisplayUpdateCallback(
            annunciation_callback_id_);
        annunciation_callback_id_ = 0;
    }

    disconnectMCPInputDriver();
    disconnectDisplayRenderer();
    disconnectDisplayOutput();
}

void CockpitDisplayCoordinator::initialize(
    AutopilotFlightDirector* afd,
    SensorInterface* sensors,
    FlightEnvelopeProtection* fep,
    FMSInterface* fms,
    NavigationDatabaseManager* nav_db,
    TCASInterface* tcas,
    WeatherRadarInterface* weather_radar,
    WarningSystem* warning_system,
    std::shared_ptr<ap::StallProtectionSystem> stall_protection) {

    if (afd_ != afd && afd_ && annunciation_callback_id_ > 0) {
        afd_->getAnnunciationManager().unregisterDisplayUpdateCallback(
            annunciation_callback_id_);
        annunciation_callback_id_ = 0;
    }

    if (sensor_interface_ && sensor_interface_ != sensors) {
        sensor_interface_->getValidationManager().setCrewAlertDispatcher({});
    }

    afd_ = afd;
    sensor_interface_ = sensors;
    sensor_failure_monitor_start_ = std::chrono::steady_clock::now();
    warning_system_ = warning_system;
    stall_protection_system_ = std::move(stall_protection);
    pfd_->setStallProtectionSystem(stall_protection_system_.get());
    aural_system_ = nullptr;
    direct_stall_annunciation_active_ = false;
    direct_stall_audio_active_ = false;

    if (sensor_interface_) {
        sensor_interface_->getValidationManager().setCrewAlertDispatcher(
            [this](const ap::SensorValidationManager::FaultTimingRecord& fault)
                -> std::optional<std::chrono::steady_clock::time_point> {
                if (!beginSensorFaultDispatch()) {
                    return std::nullopt;
                }
                const ScopeExit dispatch_guard{
                    [this] { endSensorFaultDispatch(); }};

                std::string sensor_label = fault.sensor_id;
                std::transform(sensor_label.begin(), sensor_label.end(),
                               sensor_label.begin(), [](unsigned char character) {
                    if (character == '_') {
                        return ' ';
                    }
                    return static_cast<char>(std::toupper(character));
                });
                const std::string message = "SENSOR FAULT: " + sensor_label;
                addAlert(message, DisplayPriority::CAUTION, true);
                queueAuralAlert("SENSOR FAULT", 0.8f, false);

                if (!publishSensorFailureAnnunciation(message, true)) {
                    return std::nullopt;
                }
                return std::chrono::steady_clock::now();
            });
    }

    // Initialize MCP
    if (afd) {
        auto& annunciator = afd->getAnnunciationManager();
        mcp_->initialize(afd, &annunciator);

        const ap::StatusCode fault_handler_result = mcp_->initializeFaultHandler();
        if (fault_handler_result == ap::StatusCode::SUCCESS) {
            const ap::StatusCode post_result = mcp_->executePowerOnSelfTest();
            if (post_result != ap::StatusCode::SUCCESS) {
                std::cerr << "MCP power on self test failed" << std::endl;
            }
        } else {
            std::cerr << "MCP fault handler initialization failed" << std::endl;
        }

        // Initialize MCP lamp driver for button illumination
        // Requirement: IR-AFDM-01, SR-AFDM-05, PR-AFDM-03
        ap::StatusCode lamp_result = mcp_->initializeLampDriver();
        if (lamp_result != ap::StatusCode::SUCCESS) {
            std::cerr << "[COCKPIT DISPLAY] Warning: MCP lamp driver initialization failed"
                      << std::endl;
        }

        // Register MCP state change callback
        mcp_->registerStateChangeCallback(
            [this](const MCPState& state) { onMCPStateChange(state); }
        );

        if (annunciation_callback_id_ == 0) {
            annunciation_callback_id_ =
                afd->getAnnunciationManager().registerDisplayUpdateCallback(
                    [this](const ap::ModeAnnunciation& annunciation,
                           const ap::ModeAnnunciationConfig& config) {
                        return onModeAnnunciation(annunciation, config);
                    });
        }
    } else {
        mcp_->initialize(nullptr, nullptr);
    }

    // Initialize PFD
    pfd_->initialize(afd, sensors, fep, warning_system);

    // Initialize ND
    nd_->initialize(fms, nav_db, tcas, weather_radar, afd);

    // Get aural system reference
    if (afd) {
        aural_system_ = afd->getAuralAlertSystem();
    }

}

bool CockpitDisplayCoordinator::beginSensorFaultDispatch() {
    std::lock_guard<std::mutex> lock(sensor_fault_dispatch_mutex_);
    if (!sensor_fault_dispatch_active_) {
        return false;
    }
    ++active_sensor_fault_dispatches_;
    return true;
}

void CockpitDisplayCoordinator::endSensorFaultDispatch() {
    std::lock_guard<std::mutex> lock(sensor_fault_dispatch_mutex_);
    if (active_sensor_fault_dispatches_ > 0) {
        --active_sensor_fault_dispatches_;
    }
    if (active_sensor_fault_dispatches_ == 0) {
        sensor_fault_dispatch_cv_.notify_all();
    }
}

void CockpitDisplayCoordinator::stopSensorFaultDispatch() {
    std::unique_lock<std::mutex> lock(sensor_fault_dispatch_mutex_);
    sensor_fault_dispatch_active_ = false;
    sensor_fault_dispatch_cv_.wait(lock, [this] {
        return active_sensor_fault_dispatches_ == 0;
    });
}

bool CockpitDisplayCoordinator::connectMCPInputDriver(
    std::shared_ptr<ap::ARINC664DisplayDriver> driver) {
    if (!mcp_ || !driver || !driver->isInitialized()) {
        return false;
    }

    if (driver == mcp_input_driver_ && mcp_input_callback_id_ > 0) {
        return true;
    }

    disconnectMCPInputDriver();
    const int callback_id = driver->registerModeSelectCallback(
        [this](const ap::ModeSelectRequestPayload& request) {
            receiveMCPModeSelectRequest(request);
        });
    if (callback_id <= 0) {
        return false;
    }

    mcp_input_driver_ = std::move(driver);
    mcp_input_callback_id_ = callback_id;
    return true;
}

void CockpitDisplayCoordinator::disconnectMCPInputDriver() {
    if (mcp_input_driver_ && mcp_input_callback_id_ > 0) {
        mcp_input_driver_->unregisterModeSelectCallback(mcp_input_callback_id_);
    }
    mcp_input_driver_.reset();
    mcp_input_callback_id_ = 0;
}

bool CockpitDisplayCoordinator::connectDisplayOutput(
    std::shared_ptr<ap::ARINC664DisplayDriver> driver) {
    if (!driver || !driver->isInitialized()) {
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(display_output_mutex_);
        display_output_driver_ = std::move(driver);
        if (display_renderer_) {
            display_renderer_->setDisplayDriver(display_output_driver_);
        }
    }
    replayActiveSensorFailureAnnunciations();
    replayActiveWarningAnnunciations();
    return true;
}

void CockpitDisplayCoordinator::disconnectDisplayOutput() {
    std::lock_guard<std::mutex> lock(display_output_mutex_);
    display_output_driver_.reset();
    if (display_renderer_) {
        display_renderer_->setDisplayDriver(nullptr);
    }
}

bool CockpitDisplayCoordinator::connectDisplayRenderer(
    ap::CockpitDisplayRenderer* renderer) {
    if (!renderer || !renderer->isInitialized()) {
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(display_output_mutex_);
        display_renderer_ = renderer;
        renderer->setDisplayDriver(display_output_driver_);
    }
    replayActiveSensorFailureAnnunciations();
    replayActiveWarningAnnunciations();
    return true;
}

void CockpitDisplayCoordinator::disconnectDisplayRenderer() {
    std::lock_guard<std::mutex> lock(display_output_mutex_);
    if (display_renderer_) {
        display_renderer_->setDisplayDriver(nullptr);
    }
    display_renderer_ = nullptr;
}

void CockpitDisplayCoordinator::receiveMCPModeSelectRequest(
    const ap::ModeSelectRequestPayload& request) {
    const auto mode = ap::ARINC664DisplayDriver::decodeModeCode(request.requested_mode);
    if (!mode || request.target_type > static_cast<uint8_t>(MCPModeTargetType::BOTH) ||
        request.action > static_cast<uint8_t>(MCPModeAction::DISARM)) {
        return;
    }

    MCPModeRequest queued_request;
    queued_request.requested_mode = *mode;
    queued_request.target_type = static_cast<MCPModeTargetType>(request.target_type);
    queued_request.action = static_cast<MCPModeAction>(request.action);
    queued_request.priority = request.priority;
    queued_request.timestamp_ms = request.timestamp_ms;

    const bool includes_lateral =
        queued_request.target_type == MCPModeTargetType::LATERAL ||
        queued_request.target_type == MCPModeTargetType::BOTH;
    const bool includes_vertical =
        queued_request.target_type == MCPModeTargetType::VERTICAL ||
        queued_request.target_type == MCPModeTargetType::BOTH;

    if (includes_lateral &&
        (*mode == AutopilotMode::HEADING_HOLD ||
         *mode == AutopilotMode::NAVIGATION ||
         *mode == AutopilotMode::LNAV ||
         *mode == AutopilotMode::APPROACH ||
         *mode == AutopilotMode::APPROACH_LNAV ||
         *mode == AutopilotMode::LNAV_VNAV ||
         *mode == AutopilotMode::GO_AROUND)) {
        queued_request.target_heading_deg = request.target_heading_deg;
    }

    if (includes_vertical) {
        if (*mode == AutopilotMode::ALTITUDE_HOLD ||
            *mode == AutopilotMode::APPROACH ||
            *mode == AutopilotMode::APPROACH_VNAV ||
            *mode == AutopilotMode::LNAV_VNAV ||
            *mode == AutopilotMode::GO_AROUND) {
            queued_request.target_altitude_ft = request.target_altitude_ft;
        }
        if (*mode == AutopilotMode::VERTICAL_SPEED) {
            queued_request.target_vertical_speed_fpm = request.target_vs_fpm;
        }
        if (*mode == AutopilotMode::FLIGHT_LEVEL_CHANGE ||
            *mode == AutopilotMode::IAS_MACH_HOLD ||
            *mode == AutopilotMode::SPEED) {
            if (request.target_speed_kts > 0) {
                queued_request.target_speed_kts = request.target_speed_kts;
            }
        }
    }

    mcp_->enqueueModeRequest(queued_request);
}

void CockpitDisplayCoordinator::update(double dt) {
    uint32_t start_time = getCurrentTimeMs();

    // Update all display components
    latest_cockpit_state_available_ = afd_ != nullptr;
    if (latest_cockpit_state_available_) {
        latest_cockpit_state_ = afd_->getCockpitState();
    } else {
        latest_cockpit_state_ = {};
        latest_cockpit_state_.mode_status_valid = false;
        latest_cockpit_state_.guidance_confirmed = false;
        last_coordinated_mode_ = AutopilotMode::NONE;
    }
    mcp_->update(dt, latest_cockpit_state_);
    updateModeIntegrityAlert();
    pfd_->update(dt, latest_cockpit_state_);
    nd_->update(dt, latest_cockpit_state_);
    updateSensorFailureAnnunciations();

    // Update MCP lamp driver if initialized
    if (mcp_->getLampDriver()) {
        mcp_->getLampDriver()->update(dt);

        // Update button illumination based on autopilot state
        if (!mcp_->isLampTestActive()) {
            mcp_->updateButtonIllumination(latest_cockpit_state_);
        }
    }

    // Coordinate displays
    coordinateModeChanges(latest_cockpit_state_available_
        ? &latest_cockpit_state_ : nullptr);
    coordinateWarnings();
    coordinateAuralAlerts();
    if (aural_system_) {
        aural_system_->update(dt);
    } else {
        std::cerr << "Cockpit audio interface is not connected" << std::endl;
    }

    // Update alert display
    updateAlertDisplay();
    pruneExpiredAlerts();

    // Process system warnings
    processWarningSystemAlerts();
    processFEPAlerts();
    processTCASAlerts();

    publishDisplayFrames();

    // Sync displays
    syncMCPWithAutopilot();
    syncDisplaysWithMCP();

    // Update compliance metrics
    updateComplianceMetrics();
    compliance_metrics_.last_update_duration_ms = getCurrentTimeMs() - start_time;
}

void CockpitDisplayCoordinator::addAlert(const std::string& message, 
                                        DisplayPriority priority,
                                        bool requires_ack, 
                                        uint32_t duration_ms,
                                        const std::string& source_id,
                                        bool aural_active) {
    std::lock_guard<std::mutex> lock(alerts_mutex_);

    if (!source_id.empty()) {
        auto existing = std::find_if(active_alerts_.begin(), active_alerts_.end(),
            [&source_id](const DisplayAlert& alert) {
                return alert.source_id == source_id;
            });
        if (existing != active_alerts_.end()) {
            existing->message = message;
            existing->priority = priority;
            existing->requires_acknowledgment = requires_ack;
            existing->display_duration_ms = duration_ms > 0
                ? duration_ms
                : DEFAULT_ALERT_DURATION_MS;
            existing->aural_active = aural_active;
            return;
        }
    }
    
    // Limit number of alerts
    if (active_alerts_.size() >= MAX_ALERTS) {
        // Remove oldest non-critical alert
        auto it = std::find_if(active_alerts_.begin(), active_alerts_.end(),
            [](const DisplayAlert& alert) {
                return alert.priority != DisplayPriority::CRITICAL;
            });
        if (it != active_alerts_.end()) {
            active_alerts_.erase(it);
        }
    }
    
    DisplayAlert alert;
    alert.message = message;
    alert.source_id = source_id;
    alert.priority = priority;
    alert.requires_acknowledgment = requires_ack;
    alert.timestamp_ms = getCurrentTimeMs();
    alert.display_duration_ms = duration_ms > 0 ? duration_ms : DEFAULT_ALERT_DURATION_MS;
    alert.acknowledged = false;
    alert.aural_active = aural_active;
    
    active_alerts_.push_back(alert);
    
    // Sort by priority
    std::sort(active_alerts_.begin(), active_alerts_.end(),
        [](const DisplayAlert& a, const DisplayAlert& b) {
            return static_cast<int>(a.priority) < static_cast<int>(b.priority);
        });
    
    // Notify callbacks
    for (const auto& callback : alert_callbacks_) {
        callback(alert);
    }
}

void CockpitDisplayCoordinator::updateSensorFailureAnnunciations() {
    if (!sensor_interface_) {
        return;
    }

    using SensorType = ap::SensorInterface::SensorSourceType;
    using Clock = std::chrono::steady_clock;
    const Clock::time_point now = Clock::now();
    if (sensor_failure_monitor_start_ == Clock::time_point{}) {
        sensor_failure_monitor_start_ = now;
    }
    const bool startup_grace_elapsed =
        now - sensor_failure_monitor_start_ >=
        std::chrono::milliseconds(SENSOR_STARTUP_GRACE_MS);

    const auto registrations = sensor_interface_->getRegisteredSensorSources();
    const auto runtime_statuses =
        sensor_interface_->getSensorSourceRuntimeStatus();
    const auto sensor_data = sensor_interface_->getSensorData();

    std::unordered_map<std::string,
                       ap::SensorInterface::SensorSourceRuntimeStatus>
        runtime_by_source;
    runtime_by_source.reserve(runtime_statuses.size());
    for (const auto& status : runtime_statuses) {
        runtime_by_source.emplace(status.source_id, status);
    }

    std::array<size_t, 4> configured_bus_sources{};
    std::array<size_t, 4> configured_direct_sources{};
    std::unordered_set<std::string> failed_source_ids;
    const auto typeIndex = [](SensorType type) {
        return static_cast<size_t>(type);
    };

    for (const auto& registration : registrations) {
        if (!registration.critical) {
            continue;
        }
        const size_t index = typeIndex(registration.type);
        if (registration.kind ==
            ap::SensorInterface::SensorSourceKind::BUS) {
            ++configured_bus_sources[index];

            const auto status = runtime_by_source.find(registration.source_id);
            const bool has_update =
                status != runtime_by_source.end() &&
                status->second.last_update != Clock::time_point{};
            bool source_is_healthy = false;
            if (has_update) {
                const auto age = now - status->second.last_update;
                const bool timestamp_is_fresh =
                    age >= Clock::duration::zero() &&
                    age <= std::chrono::milliseconds(SENSOR_SOURCE_FRESHNESS_MS);
                source_is_healthy = status->second.valid &&
                                    status->second.fresh &&
                                    timestamp_is_fresh;
            }

            if (!source_is_healthy && (has_update || startup_grace_elapsed)) {
                failed_source_ids.insert(registration.source_id);
            }
        } else {
            ++configured_direct_sources[index];
        }
    }

    const bool has_any_registered_source = !registrations.empty();
    const bool has_recent_fused_sample =
        sensor_data.fusion_metadata.valid &&
        sensor_data.timestamp != Clock::time_point{} &&
        sensor_data.timestamp <= now &&
        now - sensor_data.timestamp <=
            std::chrono::milliseconds(SENSOR_SOURCE_FRESHNESS_MS);

    const auto aggregateTypeValid = [&sensor_data](SensorType type) {
        switch (type) {
            case SensorType::AIR_DATA:
                return sensor_data.airspeed_valid && sensor_data.altitude_valid;
            case SensorType::INERTIAL:
                return sensor_data.attitude_valid && sensor_data.rates_valid;
            case SensorType::ANGLE_OF_ATTACK:
                return sensor_data.aoa_valid;
            case SensorType::POSITION:
                return sensor_data.gps_valid;
        }
        return false;
    };

    const std::array<SensorType, 4> sensor_types = {
        SensorType::AIR_DATA,
        SensorType::INERTIAL,
        SensorType::ANGLE_OF_ATTACK,
        SensorType::POSITION};
    const std::array<const char*, 4> sensor_type_names = {
        "AIR DATA", "INERTIAL", "AOA", "GPS"};

    for (const SensorType type : sensor_types) {
        const size_t index = typeIndex(type);
        if (configured_bus_sources[index] > 0 ||
            (configured_direct_sources[index] == 0 &&
             has_any_registered_source)) {
            continue;
        }

        const bool valid = aggregateTypeValid(type);
        const bool failure_detected =
            (!valid && has_recent_fused_sample) ||
            (!valid && startup_grace_elapsed) ||
            (valid && !has_recent_fused_sample);
        if (failure_detected) {
            failed_source_ids.insert(
                std::string("SENSOR_DATA_UNAVAILABLE_") + sensor_type_names[index]);
        }
    }

    const auto sourceLabel = [](const std::string& source_id,
                                SensorType type) {
        const char* type_name = "SENSOR";
        switch (type) {
            case SensorType::AIR_DATA: type_name = "AIR DATA"; break;
            case SensorType::INERTIAL: type_name = "INERTIAL"; break;
            case SensorType::ANGLE_OF_ATTACK: type_name = "AOA"; break;
            case SensorType::POSITION: type_name = "GPS"; break;
        }

        std::string channel;
        if (source_id.find("PRIMARY") != std::string::npos) {
            channel = "PRIMARY";
        } else if (source_id.find("SECONDARY") != std::string::npos) {
            channel = "SECONDARY";
        } else {
            channel = source_id;
        }
        return channel + " " + type_name + " SENSOR FAIL";
    };

    std::unordered_map<std::string, std::string> expected_annunciations;
    expected_annunciations.reserve(failed_source_ids.size());
    for (const auto& source_id : failed_source_ids) {
        const auto registration = std::find_if(
            registrations.begin(), registrations.end(),
            [&source_id](const auto& value) {
                return value.source_id == source_id;
            });
        if (registration != registrations.end()) {
            expected_annunciations.emplace(
                source_id, sourceLabel(source_id, registration->type));
            continue;
        }

        const size_t separator = source_id.find_last_of('_');
        const std::string type_name = separator == std::string::npos
            ? source_id
            : source_id.substr(separator + 1);
        expected_annunciations.emplace(
            source_id, type_name + " SENSOR DATA INVALID");
    }

    struct Transition {
        std::string message;
        bool active;
    };
    std::vector<Transition> transitions;
    {
        std::lock_guard<std::mutex> lock(sensor_failure_mutex_);
        for (const auto& expected : expected_annunciations) {
            const auto current =
                active_sensor_failure_annunciations_.find(expected.first);
            if (current == active_sensor_failure_annunciations_.end()) {
                active_sensor_failure_annunciations_.emplace(
                    expected.first, SensorFailureAnnunciation{expected.second});
                transitions.push_back({expected.second, true});
            } else if (current->second.message != expected.second) {
                transitions.push_back({current->second.message, false});
                current->second.message = expected.second;
                transitions.push_back({expected.second, true});
            }
        }

        for (auto current = active_sensor_failure_annunciations_.begin();
             current != active_sensor_failure_annunciations_.end();) {
            if (expected_annunciations.find(current->first) ==
                expected_annunciations.end()) {
                transitions.push_back({current->second.message, false});
                current = active_sensor_failure_annunciations_.erase(current);
            } else {
                ++current;
            }
        }
    }

    for (const auto& transition : transitions) {
        if (transition.active) {
            addAlert(transition.message, DisplayPriority::CAUTION, true);
        } else {
            removeAlertByMessage(transition.message);
        }
        publishSensorFailureAnnunciation(transition.message,
                                         transition.active);
    }
}

bool CockpitDisplayCoordinator::publishSensorFailureAnnunciation(
    const std::string& message,
    bool active) {
    std::shared_ptr<ap::ARINC664DisplayDriver> driver;
    ap::CockpitDisplayRenderer* renderer = nullptr;
    {
        std::lock_guard<std::mutex> lock(display_output_mutex_);
        driver = display_output_driver_;
        renderer = display_renderer_;
    }

    bool delivered = false;
    if (renderer && renderer->isRunning()) {
        if (active) {
            ap::WarningDisplay warning{};
            warning.message = message;
            warning.severity = 2;
            warning.color = 0xFFFFA500;
            warning.flashing = false;
            warning.aural_active = false;
            warning.activation_time = std::chrono::steady_clock::now();
            warning.requires_acknowledgment = true;
            warning.acknowledged = false;
            const ap::StatusCode result = renderer->displayWarning(warning);
            delivered = result == ap::StatusCode::SUCCESS ||
                        result == ap::StatusCode::OK;
        } else {
            renderer->clearWarning(message);
        }
    }

    if (driver && driver->isRunning()) {
        const ap::StatusCode result = driver->transmitWarningAlert(
            SENSOR_FAILURE_ALERT_TYPE, 2, message, active);
        delivered = delivered || result == ap::StatusCode::SUCCESS ||
                    result == ap::StatusCode::OK;
    }
    return delivered;
}

void CockpitDisplayCoordinator::removeAlertByMessage(
    const std::string& message) {
    std::lock_guard<std::mutex> lock(alerts_mutex_);
    active_alerts_.erase(
        std::remove_if(active_alerts_.begin(), active_alerts_.end(),
            [&message](const DisplayAlert& alert) {
                return alert.message == message;
            }),
        active_alerts_.end());
}

void CockpitDisplayCoordinator::replayActiveSensorFailureAnnunciations() {
    std::vector<std::string> messages;
    {
        std::lock_guard<std::mutex> lock(sensor_failure_mutex_);
        messages.reserve(active_sensor_failure_annunciations_.size());
        for (const auto& failure : active_sensor_failure_annunciations_) {
            messages.push_back(failure.second.message);
        }
    }

    for (const auto& message : messages) {
        publishSensorFailureAnnunciation(message, true);
    }
}

void CockpitDisplayCoordinator::acknowledgeAlert(size_t alert_index) {
    std::lock_guard<std::mutex> lock(alerts_mutex_);
    
    if (alert_index < active_alerts_.size()) {
        active_alerts_[alert_index].acknowledged = true;
    }
}

void CockpitDisplayCoordinator::clearAlert(size_t alert_index) {
    std::lock_guard<std::mutex> lock(alerts_mutex_);
    
    if (alert_index < active_alerts_.size()) {
        active_alerts_.erase(active_alerts_.begin() + alert_index);
    }
}

std::vector<DisplayAlert> CockpitDisplayCoordinator::getActiveAlerts() const {
    std::lock_guard<std::mutex> lock(alerts_mutex_);
    return active_alerts_;
}

void CockpitDisplayCoordinator::queueAuralAlert(const std::string& callout, 
                                               float volume, bool interrupt,
                                               bool mode_callout) {
    std::lock_guard<std::mutex> lock(aural_mutex_);
    
    AuralCommand command;
    command.callout = callout;
    command.volume = std::min(1.0f, std::max(0.0f, volume));
    command.interrupt_current = interrupt;
    command.timestamp_ms = getCurrentTimeMs();
    command.mode_callout = mode_callout;
    
    // Check if we should interrupt current playback
    if (interrupt && aural_playing_) {
        float new_priority = getAuralPriority(callout);
        float current_priority = aural_queue_.empty() ? 0.0f : 
            getAuralPriority(aural_queue_.front().callout);
        
        if (shouldInterruptForPriority(new_priority, current_priority)) {
            aural_playing_ = false;
            aural_end_time_ms_ = 0;
        }
    }
    
    aural_queue_.push_back(command);
}

void CockpitDisplayCoordinator::processAuralQueue() {
    std::lock_guard<std::mutex> lock(aural_mutex_);
    
    uint32_t current_time = getCurrentTimeMs();
    
    // Check if current aural is finished
    if (aural_playing_ && current_time >= aural_end_time_ms_) {
        aural_playing_ = false;
    }
    
    // Process next in queue if not playing
    if (!aural_playing_ && !aural_queue_.empty()) {
        // Sort by priority
        std::sort(aural_queue_.begin(), aural_queue_.end(),
            [this](const AuralCommand& a, const AuralCommand& b) {
                return getAuralPriority(a.callout) > getAuralPriority(b.callout);
            });
        
        AuralCommand next = aural_queue_.front();
        aural_queue_.erase(aural_queue_.begin());
        
        // Play the aural
        if (aural_system_) {
            ap::AuralAlertPriority priority = ap::AuralAlertPriority::ADVISORY;
            const float alert_priority = getAuralPriority(next.callout);
            if (alert_priority >= AuralPriority::TCAS_RA) {
                priority = ap::AuralAlertPriority::CRITICAL;
            } else if (alert_priority >= AuralPriority::STALL) {
                priority = ap::AuralAlertPriority::WARNING;
            } else if (alert_priority >= AuralPriority::AUTOPILOT) {
                priority = ap::AuralAlertPriority::CAUTION;
            }

            const auto result = aural_system_->triggerCustomAlert(
                next.callout, priority, next.callout);
            aural_playing_ = result == ap::StatusCode::SUCCESS ||
                             result == ap::StatusCode::OK;
            
            // Estimate duration (simplified - real system would know actual duration)
            uint32_t estimated_duration = 2000; // 2 seconds default
            aural_end_time_ms_ = current_time + estimated_duration + AURAL_MIN_SPACING_MS;
        }
    }
}

void CockpitDisplayCoordinator::syncMCPWithAutopilot() {
    if (!afd_ || !mcp_) return;
    
    const AutopilotState& ap_state = afd_->getCurrentState();
    const MCPState& mcp_state = mcp_->getState();
    
    // Sync selected values if they differ significantly
    if (std::abs(static_cast<int>(mcp_state.selected_heading) - 
                static_cast<int>(ap_state.selected_heading)) > 1) {
        mcp_->setSelectedHeading(ap_state.selected_heading);
    }
    
    if (mcp_state.selected_altitude != ap_state.selected_altitude) {
        mcp_->setSelectedAltitude(ap_state.selected_altitude);
    }
    
    if (mcp_state.selected_vertical_speed != ap_state.selected_vertical_speed) {
        mcp_->setSelectedVerticalSpeed(ap_state.selected_vertical_speed);
    }
}

void CockpitDisplayCoordinator::syncDisplaysWithMCP() {
    if (!mcp_ || !pfd_ || !nd_) return;
    
    const MCPState& mcp_state = mcp_->getState();
    
    // Update PFD with MCP bug values
    PFDConfiguration pfd_config = pfd_->getConfiguration();
    pfd_config.speed_in_mach = mcp_state.speed_is_mach;
    pfd_->setConfiguration(pfd_config);
    
    // Update ND mode based on MCP selections
    if (mcp_state.lateral_mode == AutopilotMode::APPROACH) {
        nd_->setMode(NDMode::APP);
    } else if (mcp_state.lateral_mode == AutopilotMode::NAVIGATION) {
        nd_->setMode(NDMode::NAV);
    }
}

void CockpitDisplayCoordinator::setDisplayBrightness(uint8_t brightness) {
    display_state_.brightness = brightness;
    pfd_->setBrightness(brightness);
    nd_->setBrightness(brightness);
}

void CockpitDisplayCoordinator::setDisplayUnits(bool metric) {
    display_state_.metric_units = metric;
    
    PFDConfiguration pfd_config = pfd_->getConfiguration();
    pfd_config.altitude_in_meters = metric;
    pfd_config.baro_in_hpa = metric;
    pfd_->setConfiguration(pfd_config);
}

void CockpitDisplayCoordinator::activateDisplayTest(bool active) {
    display_state_.test_mode = active;
    pfd_->activateTestPattern(active);
    nd_->activateTestPattern(active);
}

void CockpitDisplayCoordinator::activateLampTest(bool active) {
    display_state_.lamp_test = active;

    // Control MCP lamp test via lamp driver
    if (mcp_) {
        if (active) {
            mcp_->startLampTest();
        } else {
            mcp_->stopLampTest();
        }
    }
}

CockpitDisplayCoordinator::ComplianceMetrics 
CockpitDisplayCoordinator::getComplianceMetrics() const {
    return compliance_metrics_;
}

void CockpitDisplayCoordinator::registerAlertCallback(AlertCallback callback) {
    alert_callbacks_.push_back(callback);
}

void CockpitDisplayCoordinator::updateModeIntegrityAlert() {
    const char* message = nullptr;
    if (latest_cockpit_state_available_) {
        if (!latest_cockpit_state_.mode_status_valid) {
            message = "FCC MODE STATUS UNAVAILABLE";
        } else if (latest_cockpit_state_.mode_discrepancy) {
            message = "FCC MODE DISAGREE";
        }
    }

    const auto is_mode_alert = [](const DisplayAlert& alert) {
        return alert.source_id == MODE_INTEGRITY_SOURCE;
    };
    bool remove_previous = false;
    {
        std::lock_guard<std::mutex> lock(alerts_mutex_);
        const auto previous = std::find_if(
            active_alerts_.begin(), active_alerts_.end(), is_mode_alert);
        if (previous != active_alerts_.end()) {
            if (message && previous->message == message) return;
            remove_previous = true;
        }
    }
    if (remove_previous) removeAlertBySourceId(MODE_INTEGRITY_SOURCE);
    if (!message) return;

    addAlert(message, DisplayPriority::CAUTION, true, 0, MODE_INTEGRITY_SOURCE);
    const auto alerts = getActiveAlerts();
    const auto added = std::find_if(alerts.begin(), alerts.end(), is_mode_alert);
    if (added != alerts.end()) publishWarningAnnunciation(*added, true);
}

void CockpitDisplayCoordinator::coordinateModeChanges(
    const AutopilotState* cockpit_state) {
    if (!mcp_ || !cockpit_state || !cockpit_state->mode_status_valid) {
        std::lock_guard<std::mutex> lock(aural_mutex_);
        aural_queue_.erase(
            std::remove_if(aural_queue_.begin(), aural_queue_.end(),
                [](const AuralCommand& command) {
                    return command.mode_callout;
                }),
            aural_queue_.end());
        last_coordinated_mode_ = AutopilotMode::NONE;
        return;
    }

    if (cockpit_state->current_mode != last_coordinated_mode_) {
        {
            std::lock_guard<std::mutex> lock(aural_mutex_);
            aural_queue_.erase(
                std::remove_if(aural_queue_.begin(), aural_queue_.end(),
                    [](const AuralCommand& command) {
                        return command.mode_callout;
                    }),
                aural_queue_.end());
        }
        // Queue mode change aural
        std::string mode_callout = getModeName(cockpit_state->current_mode);
        if (!mode_callout.empty()) {
            queueAuralAlert(mode_callout, 0.8f, false, true);
        }
        last_coordinated_mode_ = cockpit_state->current_mode;
    }
}

ap::StatusCode CockpitDisplayCoordinator::onModeAnnunciation(
    const ap::ModeAnnunciation& annunciation,
    const ap::ModeAnnunciationConfig& config) {
    std::shared_ptr<ap::ARINC664DisplayDriver> driver;
    ap::CockpitDisplayRenderer* renderer = nullptr;
    {
        std::lock_guard<std::mutex> lock(display_output_mutex_);
        driver = display_output_driver_;
        renderer = display_renderer_;
    }

    const bool has_running_renderer = renderer && renderer->isRunning();
    const bool has_running_driver = driver && driver->isRunning();
    if (!has_running_renderer && !has_running_driver) {
        return ap::StatusCode::OK;
    }

    ap::StatusCode result = ap::StatusCode::OK;
    if (has_running_renderer) {
        const ap::AnnunciationRegion region = annunciation.active
            ? ap::AnnunciationRegion::TOP_CENTER
            : ap::AnnunciationRegion::TOP_LEFT;
        const bool flashing = static_cast<int>(annunciation.priority) <=
                              static_cast<int>(ap::AnnunciationPriority::WARNING);
        if (annunciation.active || annunciation.armed) {
            result = renderer->displayModeAnnunciation(
                annunciation.mode, region, config.display_text, flashing,
                annunciation.active);
        } else {
            const ap::StatusCode remove_result =
                renderer->removeModeAnnunciation(annunciation.mode);
            if (remove_result != ap::StatusCode::SUCCESS &&
                remove_result != ap::StatusCode::NOT_FOUND) {
                result = remove_result;
            }
        }
    } else if (has_running_driver) {
        uint8_t transition_type = 1;
        if (annunciation.active) {
            transition_type = 0;
        } else if (annunciation.armed) {
            transition_type = 2;
        }
        result = driver->transmitModeAnnunciation(
            annunciation.mode,
            annunciation.previous_mode,
            transition_type,
            config.display_text,
            config.requires_pilot_acknowledgment);
    }

    if (result == ap::StatusCode::SUCCESS || result == ap::StatusCode::OK) {
        last_annunciation_mode_ = annunciation.active || annunciation.armed
            ? annunciation.mode
            : ap::AutopilotMode::NONE;
    }
    return result;
}

void CockpitDisplayCoordinator::publishDisplayFrames() {
    std::shared_ptr<ap::ARINC664DisplayDriver> driver;
    ap::CockpitDisplayRenderer* renderer = nullptr;
    {
        std::lock_guard<std::mutex> lock(display_output_mutex_);
        driver = display_output_driver_;
        renderer = display_renderer_;
    }

    if (renderer && renderer->isRunning()) {
        const ap::StatusCode pfd_result = renderer->renderPFDFrame(
            pfd_->getDisplayData());
        const ap::StatusCode nd_result = renderer->renderNDFrame(
            nd_->getDisplayData());
        if (pfd_result != ap::StatusCode::SUCCESS ||
            nd_result != ap::StatusCode::SUCCESS) {
            std::cerr << "Cockpit display renderer update failed" << std::endl;
        }
        return;
    }

    if (!driver || !driver->isRunning()) {
        return;
    }

    const ap::StatusCode pfd_result = driver->transmitPFDData(
        pfd_->getDisplayData());
    const ap::StatusCode nd_result = driver->transmitNDData(
        nd_->getDisplayData());
    if (pfd_result != ap::StatusCode::SUCCESS ||
        nd_result != ap::StatusCode::SUCCESS) {
        std::cerr << "Cockpit display data transmission failed" << std::endl;
    }
}

void CockpitDisplayCoordinator::coordinateWarnings() {
    if (!pfd_) return;
    
    const PFDData& pfd_data = pfd_->getDisplayData();

    const bool stall_warning_active = pfd_data.warnings.stall_warning;
    bool stall_warning_system_active = false;
    if (warning_system_) {
        const auto active_warnings = warning_system_->getActiveWarnings();
        stall_warning_system_active = std::any_of(
            active_warnings.begin(), active_warnings.end(),
            [](const ap::ActiveWarning& warning) {
                const bool stall_warning =
                    warning.config.id == "STALL_WARNING" ||
                    warning.config.id == "STALL_PROTECTION" ||
                    warning.config.id == "AIRCRAFT_STALLED" ||
                    warning.config.id == "AIRSPEED_BACKUP_STALL_WARNING";
                return stall_warning &&
                       (warning.state == ap::WarningState::ACTIVE ||
                        warning.state == ap::WarningState::SILENCED);
            });
    }

    const bool direct_stall_warning_active =
        stall_warning_active && !stall_warning_system_active;
    if (direct_stall_warning_active && !direct_stall_annunciation_active_) {
        addAlert("STALL WARNING", DisplayPriority::CRITICAL, false, 0,
                 "STALL_PROTECTION_DIRECT", true);
        const auto alerts = getActiveAlerts();
        const auto stall_alert = std::find_if(
            alerts.begin(), alerts.end(),
            [](const DisplayAlert& alert) {
                return alert.source_id == "STALL_PROTECTION_DIRECT";
            });
        if (stall_alert != alerts.end()) {
            publishWarningAnnunciation(*stall_alert, true);
        }
        direct_stall_annunciation_active_ = true;
    } else if (!direct_stall_warning_active && direct_stall_annunciation_active_) {
        removeAlertBySourceId("STALL_PROTECTION_DIRECT");
        direct_stall_annunciation_active_ = false;
    }

    if (direct_stall_warning_active && aural_system_ &&
        !direct_stall_audio_active_) {
        queueAuralAlert("STALL STALL", 1.0f, true);
        direct_stall_audio_active_ = true;
    } else if (!direct_stall_warning_active && direct_stall_audio_active_) {
        {
            std::lock_guard<std::mutex> lock(aural_mutex_);
            aural_queue_.erase(
                std::remove_if(aural_queue_.begin(), aural_queue_.end(),
                    [](const AuralCommand& command) {
                        return command.callout == "STALL STALL";
                    }),
                aural_queue_.end());
        }
        if (aural_system_) {
            aural_system_->cancelAlert("STALL STALL");
        }
        direct_stall_audio_active_ = false;
    }
    
    // Check for warning conditions
    if (pfd_data.warnings.overspeed_warning) {
        addAlert("OVERSPEED", DisplayPriority::WARNING, false, 0);
        queueAuralAlert("OVERSPEED", 1.0f, true);
    }
    
    if (pfd_data.warnings.bank_angle_warning) {
        addAlert("BANK ANGLE", DisplayPriority::WARNING, false, 5000);
        queueAuralAlert("BANK ANGLE", 0.9f, false);
    }
}

void CockpitDisplayCoordinator::coordinateAuralAlerts() {
    processAuralQueue();
}

void CockpitDisplayCoordinator::updateAlertDisplay() {
    // This would update the actual display hardware
    // For now, just ensure alerts are sorted by priority
    std::lock_guard<std::mutex> lock(alerts_mutex_);
    
    std::sort(active_alerts_.begin(), active_alerts_.end(),
        [](const DisplayAlert& a, const DisplayAlert& b) {
            if (a.priority != b.priority) {
                return static_cast<int>(a.priority) < static_cast<int>(b.priority);
            }
            return a.timestamp_ms < b.timestamp_ms;
        });
}

void CockpitDisplayCoordinator::pruneExpiredAlerts() {
    std::lock_guard<std::mutex> lock(alerts_mutex_);
    
    uint32_t current_time = getCurrentTimeMs();
    
    active_alerts_.erase(
        std::remove_if(active_alerts_.begin(), active_alerts_.end(),
            [current_time](const DisplayAlert& alert) {
                return !alert.requires_acknowledgment && 
                       (current_time - alert.timestamp_ms) > alert.display_duration_ms;
            }),
        active_alerts_.end()
    );
}

void CockpitDisplayCoordinator::onMCPStateChange(const MCPState& state) {
    // Handle MCP state changes
    if (state.mode_change_requested) {
        // Mode change will be handled by the autopilot
        // We just need to update displays accordingly
        syncDisplaysWithMCP();
    }
}

void CockpitDisplayCoordinator::processWarningSystemAlerts() {
    if (!warning_system_) return;
    
    // Get active warnings
    auto warnings = warning_system_->getActiveWarnings();
    std::unordered_set<std::string> active_warning_ids;
    
    for (const auto& warning : warnings) {
        if (warning.state != ap::WarningState::ACTIVE &&
            warning.state != ap::WarningState::SILENCED) {
            continue;
        }

        const std::string source_id = "WARNING:" + warning.config.id;
        active_warning_ids.insert(source_id);
        DisplayPriority priority = DisplayPriority::ADVISORY;
        
        switch (warning.config.priority) {
            case ap::WarningPriority::EMERGENCY:
                priority = DisplayPriority::CRITICAL;
                break;
            case ap::WarningPriority::HIGH:
                priority = DisplayPriority::WARNING;
                break;
            case ap::WarningPriority::MEDIUM:
                priority = DisplayPriority::CAUTION;
                break;
            case ap::WarningPriority::LOW:
                priority = DisplayPriority::ADVISORY;
                break;
        }
        
        const bool requires_acknowledgment =
            warning.config.priority != ap::WarningPriority::LOW;
        const bool has_aural_output =
            warning.config.type == ap::WarningType::AURAL ||
            warning.config.type == ap::WarningType::COMBINED;
        const bool aural_active =
            has_aural_output && warning.state == ap::WarningState::ACTIVE;
        bool was_active = false;
        bool display_state_changed = false;
        {
            std::lock_guard<std::mutex> lock(alerts_mutex_);
            auto existing = std::find_if(
                active_alerts_.begin(), active_alerts_.end(),
                [&source_id](const DisplayAlert& alert) {
                    return alert.source_id == source_id;
                });
            if (existing != active_alerts_.end()) {
                was_active = true;
                display_state_changed =
                    existing->message != warning.config.message ||
                    existing->priority != priority ||
                    existing->requires_acknowledgment != requires_acknowledgment ||
                    existing->aural_active != aural_active;
            }
        }
        addAlert(warning.config.message, priority, requires_acknowledgment,
                 0, source_id, aural_active);

        if (!was_active || display_state_changed) {
            auto alerts = getActiveAlerts();
            auto alert = std::find_if(alerts.begin(), alerts.end(),
                [&source_id](const DisplayAlert& current) {
                    return current.source_id == source_id;
                });
            if (alert != alerts.end()) {
                publishWarningAnnunciation(*alert, true);
            }
        }
        
        const bool aural_system_handles_warning =
            aural_system_ &&
            warning.config.priority >= ap::WarningPriority::MEDIUM &&
            has_aural_output;
        if (!was_active && warning.state == ap::WarningState::ACTIVE &&
            has_aural_output && !aural_system_handles_warning) {
            queueAuralAlert(warning.config.message, 1.0f,
                           priority == DisplayPriority::CRITICAL);
        }
    }

    std::vector<DisplayAlert> cleared_alerts;
    {
        std::lock_guard<std::mutex> lock(alerts_mutex_);
        for (const auto& alert : active_alerts_) {
            if (alert.source_id.compare(0, 8, "WARNING:") == 0 &&
                active_warning_ids.find(alert.source_id) == active_warning_ids.end()) {
                cleared_alerts.push_back(alert);
            }
        }
        active_alerts_.erase(
            std::remove_if(active_alerts_.begin(), active_alerts_.end(),
                [&active_warning_ids](const DisplayAlert& alert) {
                    return alert.source_id.compare(0, 8, "WARNING:") == 0 &&
                           active_warning_ids.find(alert.source_id) ==
                               active_warning_ids.end();
                }),
            active_alerts_.end());
    }
    for (const auto& alert : cleared_alerts) {
        publishWarningAnnunciation(alert, false);
    }
}

void CockpitDisplayCoordinator::processFEPAlerts() {
    if (!pfd_) return;
    
    const PFDData& pfd_data = pfd_->getDisplayData();
    
    if (pfd_data.warnings.envelope_protection_active) {
        const std::string source_id = "FEP_PROTECTION_ACTIVE";
        bool was_active = false;
        {
            std::lock_guard<std::mutex> lock(alerts_mutex_);
            was_active = std::any_of(
                active_alerts_.begin(), active_alerts_.end(),
                [&source_id](const DisplayAlert& alert) {
                    return alert.source_id == source_id;
                });
        }
        addAlert("ENVELOPE PROTECTION", DisplayPriority::CAUTION, true, 0,
                 source_id);
        if (!was_active) {
            auto alerts = getActiveAlerts();
            auto alert = std::find_if(alerts.begin(), alerts.end(),
                [&source_id](const DisplayAlert& current) {
                    return current.source_id == source_id;
                });
            if (alert != alerts.end()) {
                publishWarningAnnunciation(*alert, true);
            }
        }
    } else {
        removeAlertBySourceId("FEP_PROTECTION_ACTIVE");
    }
}

void CockpitDisplayCoordinator::publishWarningAnnunciation(
    const DisplayAlert& alert,
    bool active) {
    std::shared_ptr<ap::ARINC664DisplayDriver> driver;
    ap::CockpitDisplayRenderer* renderer = nullptr;
    {
        std::lock_guard<std::mutex> lock(display_output_mutex_);
        driver = display_output_driver_;
        renderer = display_renderer_;
    }

    const uint8_t severity = static_cast<uint8_t>(alert.priority);
    uint32_t color = 0xFF00FFFF;
    switch (alert.priority) {
        case DisplayPriority::CRITICAL:
            color = 0xFFFF0000;
            break;
        case DisplayPriority::WARNING:
            color = 0xFFFFA500;
            break;
        case DisplayPriority::CAUTION:
            color = 0xFFFFFF00;
            break;
        case DisplayPriority::ADVISORY:
        case DisplayPriority::STATUS:
            break;
    }

    bool delivered = false;
    if (renderer && renderer->isRunning()) {
        if (active) {
            ap::WarningDisplay warning{};
            warning.message = alert.message;
            warning.severity = severity;
            warning.color = color;
            warning.flashing = alert.priority == DisplayPriority::CRITICAL;
            warning.aural_active = alert.aural_active;
            warning.activation_time = std::chrono::steady_clock::now();
            warning.requires_acknowledgment = alert.requires_acknowledgment;
            warning.acknowledged = alert.acknowledged;
            const ap::StatusCode result = renderer->displayWarning(warning);
            delivered = result == ap::StatusCode::SUCCESS ||
                        result == ap::StatusCode::OK;
        } else {
            const ap::StatusCode result = renderer->clearWarning(alert.message);
            delivered = result == ap::StatusCode::SUCCESS ||
                        result == ap::StatusCode::OK ||
                        result == ap::StatusCode::NOT_FOUND;
        }
    }

    if (driver && driver->isRunning()) {
        const ap::StatusCode result = driver->transmitWarningAlert(
            WARNING_SYSTEM_ALERT_TYPE, severity, alert.message, active);
        delivered = delivered || result == ap::StatusCode::SUCCESS ||
                    result == ap::StatusCode::OK;
    }

    if (!delivered && ((renderer && renderer->isRunning()) ||
                       (driver && driver->isRunning()))) {
        std::cerr << "Cockpit warning annunciation delivery failed: "
                  << alert.message << std::endl;
    }
}

void CockpitDisplayCoordinator::replayActiveWarningAnnunciations() {
    std::vector<DisplayAlert> alerts;
    {
        std::lock_guard<std::mutex> lock(alerts_mutex_);
        for (const auto& alert : active_alerts_) {
            if (alert.source_id.compare(0, 8, "WARNING:") == 0 ||
                alert.source_id == "FEP_PROTECTION_ACTIVE" ||
                alert.source_id == MODE_INTEGRITY_SOURCE) {
                alerts.push_back(alert);
            }
        }
    }

    for (const auto& alert : alerts) {
        publishWarningAnnunciation(alert, true);
    }
}

void CockpitDisplayCoordinator::removeAlertBySourceId(
    const std::string& source_id) {
    std::vector<DisplayAlert> removed_alerts;
    {
        std::lock_guard<std::mutex> lock(alerts_mutex_);
        for (const auto& alert : active_alerts_) {
            if (alert.source_id == source_id) {
                removed_alerts.push_back(alert);
            }
        }
        active_alerts_.erase(
            std::remove_if(active_alerts_.begin(), active_alerts_.end(),
                [&source_id](const DisplayAlert& alert) {
                    return alert.source_id == source_id;
                }),
            active_alerts_.end());
    }
    for (const auto& alert : removed_alerts) {
        publishWarningAnnunciation(alert, false);
    }
}

void CockpitDisplayCoordinator::processTCASAlerts() {
    if (!nd_) return;
    
    const NDDisplayData& nd_data = nd_->getDisplayData();
    
    for (const auto& target : nd_data.traffic_targets) {
        if (target.alert_level == TrafficAdvisoryType::RESOLUTION ||
            target.alert_level == TrafficAdvisoryType::CORRECTIVE ||
            target.alert_level == TrafficAdvisoryType::PREVENTIVE) {
            std::string message = "TCAS RA";
            addAlert(message, DisplayPriority::CRITICAL, true);
            queueAuralAlert("TRAFFIC TRAFFIC", 1.0f, true);
            break; // Only one RA alert needed
        } else if (target.alert_level == TrafficAdvisoryType::TRAFFIC) {
            if (!target.is_threat) continue;
            addAlert("TCAS TA", DisplayPriority::WARNING, false, 10000);
            break; // Only one TA alert needed
        }
    }
}

float CockpitDisplayCoordinator::getAuralPriority(const std::string& callout) const {
    // Map callouts to priorities
    if (callout.find("TRAFFIC") != std::string::npos ||
        callout.find("TCAS") != std::string::npos) {
        return AuralPriority::TCAS_RA;
    } else if (callout.find("TERRAIN") != std::string::npos ||
               callout.find("PULL UP") != std::string::npos) {
        return AuralPriority::TERRAIN;
    } else if (callout.find("WINDSHEAR") != std::string::npos) {
        return AuralPriority::WINDSHEAR;
    } else if (callout.find("STALL") != std::string::npos) {
        return AuralPriority::STALL;
    } else if (callout.find("OVERSPEED") != std::string::npos) {
        return AuralPriority::OVERSPEED;
    } else if (callout.find("AUTOPILOT") != std::string::npos ||
               callout.find("DISCONNECT") != std::string::npos) {
        return AuralPriority::AUTOPILOT;
    } else if (callout.find("ALTITUDE") != std::string::npos) {
        return AuralPriority::ALTITUDE;
    } else {
        return AuralPriority::MODE_CHANGE;
    }
}

bool CockpitDisplayCoordinator::shouldInterruptForPriority(
    float new_priority, float current_priority) const {
    // Interrupt if new priority is significantly higher
    return new_priority > current_priority + 0.1f;
}

std::string CockpitDisplayCoordinator::getModeName(AutopilotMode mode) const {
    switch (mode) {
        case AutopilotMode::ALTITUDE_HOLD: return "ALTITUDE HOLD";
        case AutopilotMode::HEADING_HOLD: return "HEADING HOLD";
        case AutopilotMode::APPROACH: return "APPROACH";
        case AutopilotMode::GO_AROUND: return "GO AROUND";
        case AutopilotMode::VERTICAL_SPEED: return "VERTICAL SPEED";
        case AutopilotMode::FLIGHT_LEVEL_CHANGE: return "FLIGHT LEVEL CHANGE";
        case AutopilotMode::LNAV: return "LNAV";
        case AutopilotMode::VNAV: return "VNAV";
        case AutopilotMode::LNAV_VNAV: return "LNAV VNAV";
        case AutopilotMode::NAVIGATION: return "NAV";
        case AutopilotMode::CLIMB: return "CLIMB";
        case AutopilotMode::DESCENT: return "DESCENT";
        case AutopilotMode::AUTOLAND: return "AUTOLAND";
        default: return "";
    }
}

uint32_t CockpitDisplayCoordinator::getCurrentTimeMs() const {
    using namespace std::chrono;
    return static_cast<uint32_t>(
        duration_cast<milliseconds>(
            steady_clock::now().time_since_epoch()
        ).count()
    );
}

void CockpitDisplayCoordinator::updateComplianceMetrics() {
    compliance_metrics_.mcp_timing_compliant = mcp_->isUpdateTimeCompliant();
    compliance_metrics_.pfd_timing_compliant = pfd_->isUpdateRateCompliant();
    compliance_metrics_.nd_timing_compliant = nd_->isUpdateRateCompliant();

    // Include lamp timing compliance in MCP compliance check
    if (mcp_->getLampDriver()) {
        compliance_metrics_.mcp_timing_compliant =
            compliance_metrics_.mcp_timing_compliant && mcp_->isLampTimingCompliant();
    }

    // Check coordination time
    if (compliance_metrics_.last_update_duration_ms > MAX_COORDINATION_TIME_MS) {
        compliance_metrics_.max_coordination_time_ms =
            std::max(compliance_metrics_.max_coordination_time_ms,
                    compliance_metrics_.last_update_duration_ms);
    }
}

} // namespace pilot_interfaces
