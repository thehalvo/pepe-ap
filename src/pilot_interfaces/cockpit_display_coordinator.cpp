#include "cockpit_display_coordinator.h"
#include "arinc664_display_driver.h"
#include "cockpit_display_renderer.h"
#include <chrono>
#include <algorithm>
#include <iostream>
#include <utility>

namespace pilot_interfaces {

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
    WarningSystem* warning_system) {

    if (afd_ != afd && afd_ && annunciation_callback_id_ > 0) {
        afd_->getAnnunciationManager().unregisterDisplayUpdateCallback(
            annunciation_callback_id_);
        annunciation_callback_id_ = 0;
    }

    afd_ = afd;
    warning_system_ = warning_system;
    aural_system_ = nullptr;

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

    std::lock_guard<std::mutex> lock(display_output_mutex_);
    display_output_driver_ = std::move(driver);
    if (display_renderer_) {
        display_renderer_->setDisplayDriver(display_output_driver_);
    }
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

    std::lock_guard<std::mutex> lock(display_output_mutex_);
    display_renderer_ = renderer;
    renderer->setDisplayDriver(display_output_driver_);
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
    mcp_->update(dt);
    pfd_->update(dt);
    nd_->update(dt);

    // Update MCP lamp driver if initialized
    if (mcp_->getLampDriver()) {
        mcp_->getLampDriver()->update(dt);

        // Update button illumination based on autopilot state
        if (!mcp_->isLampTestActive()) {
            mcp_->updateButtonIllumination();
        }
    }

    // Coordinate displays
    coordinateModeChanges();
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
                                        uint32_t duration_ms) {
    std::lock_guard<std::mutex> lock(alerts_mutex_);
    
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
    alert.priority = priority;
    alert.requires_acknowledgment = requires_ack;
    alert.timestamp_ms = getCurrentTimeMs();
    alert.display_duration_ms = duration_ms > 0 ? duration_ms : DEFAULT_ALERT_DURATION_MS;
    alert.acknowledged = false;
    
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
                                               float volume, bool interrupt) {
    std::lock_guard<std::mutex> lock(aural_mutex_);
    
    AuralCommand command;
    command.callout = callout;
    command.volume = std::min(1.0f, std::max(0.0f, volume));
    command.interrupt_current = interrupt;
    command.timestamp_ms = getCurrentTimeMs();
    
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

void CockpitDisplayCoordinator::coordinateModeChanges() {
    if (!afd_ || !mcp_) return;
    
    const AutopilotState& ap_state = afd_->getCurrentState();
    
    // Check for mode changes
    static AutopilotMode last_mode = AutopilotMode::NONE;
    if (ap_state.current_mode != last_mode) {
        // Queue mode change aural
        std::string mode_callout = getModeName(ap_state.current_mode);
        if (!mode_callout.empty()) {
            queueAuralAlert(mode_callout, 0.8f, false);
        }
        last_mode = ap_state.current_mode;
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
    
    // Check for warning conditions
    if (pfd_data.warnings.stall_warning) {
        addAlert("STALL", DisplayPriority::CRITICAL, false, 0);
        queueAuralAlert("STALL STALL", 1.0f, true);
    }
    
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
    
    for (const auto& warning : warnings) {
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
        addAlert(warning.config.message, priority, requires_acknowledgment);
        
        if (warning.config.type == ap::WarningType::AURAL ||
            warning.config.type == ap::WarningType::COMBINED) {
            queueAuralAlert(warning.config.message, 1.0f,
                           priority == DisplayPriority::CRITICAL);
        }
    }
}

void CockpitDisplayCoordinator::processFEPAlerts() {
    if (!pfd_) return;
    
    const PFDData& pfd_data = pfd_->getDisplayData();
    
    if (pfd_data.warnings.envelope_protection_active) {
        addAlert("ENVELOPE PROT", DisplayPriority::CAUTION, false, 5000);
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
