#include "rnp_rnav_autopilot_integration.h"
#include <algorithm>
#include <sstream>
#include <iomanip>

namespace ap {

//=============================================================================
// RNPRNAVAutopilotIntegration Implementation
//=============================================================================

RNPRNAVAutopilotIntegration::RNPRNAVAutopilotIntegration() {
    integration_log_.reserve(1000);
}

RNPRNAVAutopilotIntegration::~RNPRNAVAutopilotIntegration() = default;

StatusCode RNPRNAVAutopilotIntegration::initialize(
    std::shared_ptr<RNPRNAVApproachSystem> rnp_system,
    std::shared_ptr<AutopilotFlightDirector> autopilot,
    std::shared_ptr<FMSAutopilotIntegration> fms_integration,
    std::shared_ptr<FlightControlComputer> fcc) {
    
    if (!rnp_system || !autopilot || !fms_integration || !fcc) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    rnp_system_ = rnp_system;
    autopilot_ = autopilot;
    fms_integration_ = fms_integration;
    fcc_ = fcc;
    
    // Initialize guidance
    current_guidance_ = IntegratedRNPGuidance{};
    current_guidance_.status_message = "System Initialized";
    
    // Perform self-test
    auto test_result = performSelfTest();
    if (test_result != StatusCode::SUCCESS) {
        updateIntegrationStatus(RNPIntegrationStatus::FAILED);
        return test_result;
    }
    
    updateIntegrationStatus(RNPIntegrationStatus::STANDBY);
    logIntegrationEvent("RNP/RNAV autopilot integration initialized", "INFO");
    
    return StatusCode::SUCCESS;
}

StatusCode RNPRNAVAutopilotIntegration::processIntegration(const AircraftState& state) {
    auto start_time = std::chrono::steady_clock::now();
    
    // Check system health
    if (integration_status_ == RNPIntegrationStatus::FAILED) {
        return StatusCode::SYSTEM_FAULT;
    }
    
    // Update RNP system guidance
    if (rnp_mode_active_ && rnp_system_->isApproachActive()) {
        auto update_result = rnp_system_->updateGuidance(state);
        if (update_result != StatusCode::SUCCESS) {
            consecutive_invalid_updates_++;
            if (consecutive_invalid_updates_ > 5) {
                executeReversion("Consecutive guidance update failures");
                return StatusCode::ERROR_GENERAL;
            }
        } else {
            consecutive_invalid_updates_ = 0;
        }
        
        // Get RNP guidance
        auto rnp_guidance = rnp_system_->getGuidance();
        auto nav_performance = rnp_system_->getPerformanceMetrics();
        
        // Validate guidance
        if (!validateGuidance(rnp_guidance, state)) {
            logIntegrationEvent("Invalid RNP guidance received", "WARNING");
            current_guidance_.guidance_degraded = true;
        } else {
            // Convert to integrated guidance
            IntegratedRNPGuidance new_guidance;
            auto convert_result = convertGuidance(rnp_guidance, state, new_guidance);
            
            if (convert_result == StatusCode::SUCCESS) {
                // Update containment status
                new_guidance.containment_status = nav_performance.containment_status;
                new_guidance.anp_to_rnp_ratio = nav_performance.containment_ratio;
                
                // Handle containment alerts
                handleContainmentAlert(nav_performance.containment_status);
                
                // Update guidance with mutex
                {
                    std::lock_guard<std::mutex> lock(guidance_mutex_);
                    current_guidance_ = new_guidance;
                }
                
                // Send commands to autopilot if coupled
                if (autopilot_->getActiveMode() == AutopilotMode::APPROACH_LNAV ||
                    autopilot_->getActiveMode() == AutopilotMode::APPROACH_VNAV) {

                    autopilot_->setModeTarget(
                        AutopilotMode::HEADING_HOLD,
                        new_guidance.heading_command,
                        ModeTargetSource::FMS,
                        state.timestamp);

                    if (new_guidance.vertical_valid) {
                        autopilot_->setModeTarget(
                            AutopilotMode::ALTITUDE_HOLD,
                            new_guidance.altitude_command,
                            ModeTargetSource::FMS,
                            state.timestamp);
                    }
                }
            }
        }
        
        // Monitor approach progress
        monitorApproachProgress(state);
        
        // Check reversion conditions
        if (checkReversionConditions(state)) {
            executeReversion("Reversion conditions met");
        }
    }
    
    // Update metrics
    total_integration_cycles_++;
    last_update_time_ = std::chrono::steady_clock::now();
    
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        last_update_time_ - start_time);
    performance_metrics_["integration_cycle_us"] = duration.count();
    
    return StatusCode::SUCCESS;
}

StatusCode RNPRNAVAutopilotIntegration::armRNPApproach(
    const RNPModeSelection& mode_selection) {
    
    // Check if approach is available
    if (!isRNPApproachAvailable()) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    
    // Store mode selection
    current_mode_selection_ = mode_selection;
    
    // Arm the approach in RNP system
    auto arm_result = rnp_system_->armApproach(mode_selection.selected_approach_type);
    if (arm_result != StatusCode::SUCCESS) {
        return arm_result;
    }
    
    updateIntegrationStatus(RNPIntegrationStatus::ARMED);
    logIntegrationEvent("RNP approach armed", "INFO");
    
    return StatusCode::SUCCESS;
}

StatusCode RNPRNAVAutopilotIntegration::activateRNPApproach() {
    if (integration_status_ != RNPIntegrationStatus::ARMED) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    
    // Activate approach in RNP system
    auto activate_result = rnp_system_->activateApproach();
    if (activate_result != StatusCode::SUCCESS) {
        return activate_result;
    }
    
    // Couple to autopilot
    auto couple_result = rnp_system_->coupleToAutopilot(*autopilot_);
    if (couple_result != StatusCode::SUCCESS) {
        rnp_system_->decoupleFromAutopilot();
        return couple_result;
    }
    
    rnp_mode_active_ = true;
    mode_activation_time_ = std::chrono::steady_clock::now();
    updateIntegrationStatus(RNPIntegrationStatus::ACTIVE);
    
    logIntegrationEvent("RNP approach activated", "INFO");
    
    return StatusCode::SUCCESS;
}

StatusCode RNPRNAVAutopilotIntegration::deactivateRNPApproach() {
    if (!rnp_mode_active_) {
        return StatusCode::SUCCESS;
    }
    
    // Decouple from autopilot
    rnp_system_->decoupleFromAutopilot();
    
    // Deactivate in RNP system
    rnp_mode_active_ = false;
    updateIntegrationStatus(RNPIntegrationStatus::STANDBY);
    
    // Clear guidance
    {
        std::lock_guard<std::mutex> lock(guidance_mutex_);
        current_guidance_ = IntegratedRNPGuidance{};
        current_guidance_.status_message = "RNP Approach Deactivated";
    }
    
    logIntegrationEvent("RNP approach deactivated", "INFO");
    
    return StatusCode::SUCCESS;
}

IntegratedRNPGuidance RNPRNAVAutopilotIntegration::getIntegratedGuidance() const {
    std::lock_guard<std::mutex> lock(guidance_mutex_);
    return current_guidance_;
}

RNPIntegrationStatus RNPRNAVAutopilotIntegration::getIntegrationStatus() const {
    return integration_status_.load();
}

bool RNPRNAVAutopilotIntegration::isRNPApproachAvailable() const {
    // Check all required systems
    if (!rnp_system_ || !autopilot_ || !fms_integration_ || !fcc_) {
        return false;
    }
    
    // Check if procedure is loaded
    if (!rnp_system_->getLoadedProcedure().has_value()) {
        return false;
    }
    
    // Check system health
    if (integration_status_ == RNPIntegrationStatus::FAILED ||
        integration_status_ == RNPIntegrationStatus::DISCONNECTED) {
        return false;
    }
    
    // Check FMS status
    if (fms_integration_->getFMSDataValidity() != FMSDataValidity::VALID) {
        return false;
    }
    
    return true;
}

StatusCode RNPRNAVAutopilotIntegration::handlePilotOverride() {
    if (!rnp_mode_active_) {
        return StatusCode::SUCCESS;
    }
    
    pilot_override_active_ = true;
    
    // Log override event
    logIntegrationEvent("Pilot override detected", "WARNING");
    
    // Deactivate RNP approach
    return deactivateRNPApproach();
}

StatusCode RNPRNAVAutopilotIntegration::getDisplayData(
    ApproachDisplayData& display_data) const {
    
    if (!rnp_mode_active_) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    
    std::lock_guard<std::mutex> lock(guidance_mutex_);
    
    // Fill display data
    display_data.approach_type = "RNAV";
    display_data.approach_active = true;
    display_data.lateral_deviation = current_guidance_.lateral_deviation_dots;
    display_data.vertical_deviation = current_guidance_.vertical_deviation_dots;
    display_data.lateral_scale = "RNP";
    display_data.vertical_scale = current_guidance_.vertical_valid ? "VNAV" : "";
    
    // Add RNP-specific data
    auto procedure = rnp_system_->getLoadedProcedure();
    if (procedure.has_value()) {
        display_data.approach_id = procedure->procedure_id;
        display_data.runway = procedure->runway_id;
    }
    
    // Performance monitoring display
    auto perf = rnp_system_->getPerformanceMetrics();
    display_data.performance_scale = std::to_string(perf.required_rnp_nm) + " RNP";
    
    return StatusCode::SUCCESS;
}

StatusCode RNPRNAVAutopilotIntegration::performSelfTest() {
    // Test all interfaces
    if (!rnp_system_ || !autopilot_ || !fms_integration_ || !fcc_) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }
    
    // Test RNP system
    auto rnp_test = rnp_system_->performBuiltInTest();
    if (rnp_test != StatusCode::SUCCESS) {
        logIntegrationEvent("RNP system self-test failed", "ERROR");
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }
    
    // Test autopilot interface
    if (!autopilot_->isSystemHealthy()) {
        logIntegrationEvent("Autopilot not operational", "ERROR");
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }
    
    // Test FMS integration
    if (fms_integration_->getFMSDataValidity() == FMSDataValidity::FAILED) {
        logIntegrationEvent("FMS integration failed", "ERROR");
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }
    
    logIntegrationEvent("Self-test passed", "INFO");
    return StatusCode::SUCCESS;
}

std::map<std::string, std::string> RNPRNAVAutopilotIntegration::getCertificationMetrics() const {
    std::map<std::string, std::string> metrics;
    
    // Performance metrics
    for (const auto& [key, value] : performance_metrics_) {
        metrics["integration_" + key] = std::to_string(value);
    }
    
    // Integration statistics
    metrics["total_integration_cycles"] = std::to_string(total_integration_cycles_);
    metrics["consecutive_invalid_updates"] = std::to_string(consecutive_invalid_updates_);
    metrics["containment_alert_count"] = std::to_string(containment_alert_count_);
    metrics["pilot_override_active"] = pilot_override_active_ ? "true" : "false";
    
    // Status
    metrics["integration_status"] = std::to_string(static_cast<int>(integration_status_.load()));
    metrics["rnp_mode_active"] = rnp_mode_active_ ? "true" : "false";
    
    // Integration log
    std::stringstream log_summary;
    for (const auto& entry : integration_log_) {
        log_summary << entry << "\n";
    }
    metrics["integration_log"] = log_summary.str();
    
    return metrics;
}

bool RNPRNAVAutopilotIntegration::validateGuidance(
    const RNPApproachGuidance& guidance,
    const AircraftState& state) {
    
    // Check guidance validity flags
    if (!guidance.lateral_guidance_valid) {
        return false;
    }
    
    // Check guidance age
    auto age = std::chrono::steady_clock::now() - guidance.timestamp;
    if (std::chrono::duration_cast<std::chrono::milliseconds>(age).count() > 500) {
        return false;
    }
    
    // Validate command ranges
    if (guidance.command_heading < 0.0 || guidance.command_heading >= 360.0) {
        return false;
    }
    
    // Check cross track error reasonable
    if (std::abs(guidance.cross_track_error_nm) > 5.0) {
        return false;
    }
    
    // Validate vertical guidance if present
    if (guidance.vertical_guidance_available) {
        if (guidance.target_altitude < 0.0 || guidance.target_altitude > 50000.0) {
            return false;
        }
        
        if (std::abs(guidance.sink_rate_fpm) > 2000.0) {
            return false;
        }
    }
    
    return true;
}

StatusCode RNPRNAVAutopilotIntegration::convertGuidance(
    const RNPApproachGuidance& rnp_guidance,
    const AircraftState& state,
    IntegratedRNPGuidance& integrated_guidance) {
    
    // Convert lateral guidance
    integrated_guidance.heading_command = rnp_guidance.command_heading;
    integrated_guidance.lateral_deviation_dots = rnp_guidance.cross_track_error_nm / 0.5; // Scale to dots
    integrated_guidance.lateral_valid = rnp_guidance.lateral_guidance_valid;
    
    // Calculate bank angle command
    double track_error = rnp_guidance.track_angle_error_deg;
    double bank_command = std::clamp(track_error * 0.5, -30.0, 30.0); // Simple proportional
    
    // Add cross track correction
    double xtk_correction = std::clamp(rnp_guidance.cross_track_error_nm * 10.0, -15.0, 15.0);
    integrated_guidance.bank_angle_command = bank_command + xtk_correction;
    
    // Convert vertical guidance
    if (rnp_guidance.vertical_guidance_available) {
        integrated_guidance.altitude_command = rnp_guidance.target_altitude;
        integrated_guidance.vertical_speed_command = rnp_guidance.sink_rate_fpm;
        integrated_guidance.vertical_deviation_dots = rnp_guidance.vertical_deviation_ft / 75.0; // Scale
        integrated_guidance.vertical_valid = true;
        
        // Calculate pitch command
        double pitch_command = -rnp_guidance.sink_rate_fpm / 100.0; // Simple approximation
        integrated_guidance.pitch_command = std::clamp(pitch_command, -10.0, 5.0);
    } else {
        integrated_guidance.vertical_valid = false;
    }
    
    // Speed guidance (from procedure)
    auto procedure = rnp_system_->getLoadedProcedure();
    if (procedure.has_value() && rnp_guidance.current_phase == RNPApproachPhase::FINAL_APPROACH) {
        // Use approach speed from aircraft config
        integrated_guidance.speed_command = state.airspeed_reference;
        integrated_guidance.speed_valid = true;
    } else {
        integrated_guidance.speed_valid = false;
    }
    
    // Status
    integrated_guidance.approach_phase = rnp_guidance.current_phase;
    integrated_guidance.guidance_degraded = false;
    
    // Status message
    std::stringstream status;
    status << "Phase: " << static_cast<int>(rnp_guidance.current_phase)
           << " WPT: " << rnp_guidance.active_waypoint_id
           << " Dist: " << std::fixed << std::setprecision(1) 
           << rnp_guidance.distance_to_waypoint_nm << "nm";
    integrated_guidance.status_message = status.str();
    
    return StatusCode::SUCCESS;
}

void RNPRNAVAutopilotIntegration::monitorApproachProgress(const AircraftState& state) {
    auto phase = rnp_system_->getCurrentPhase();
    
    // Log phase transitions
    static RNPApproachPhase last_phase = RNPApproachPhase::INACTIVE;
    if (phase != last_phase) {
        std::stringstream event;
        event << "Approach phase transition: " << static_cast<int>(last_phase)
              << " -> " << static_cast<int>(phase);
        logIntegrationEvent(event.str(), "INFO");
        last_phase = phase;
    }
    
    // Check for approach completion
    if (phase == RNPApproachPhase::COMPLETE) {
        deactivateRNPApproach();
    }
    
    // Monitor decision altitude
    auto procedure = rnp_system_->getLoadedProcedure();
    if (procedure.has_value() && phase == RNPApproachPhase::FINAL_APPROACH) {
        if (state.altitude <= procedure->decision_altitude) {
            logIntegrationEvent("Decision altitude reached", "INFO");
            // Pilot must take action - continue or go around
        }
    }
}

void RNPRNAVAutopilotIntegration::handleContainmentAlert(RNPContainmentStatus containment_status) {
    static RNPContainmentStatus last_status = RNPContainmentStatus::NORMAL;
    
    if (containment_status != last_status) {
        switch (containment_status) {
            case RNPContainmentStatus::EXCEEDED:
                logIntegrationEvent("RNP containment exceeded - immediate action required", "ERROR");
                containment_alert_count_++;
                // Consider automatic reversion
                if (current_mode_selection_.auto_sequencing_enabled) {
                    executeReversion("RNP containment exceeded");
                }
                break;
                
            case RNPContainmentStatus::WARNING:
                logIntegrationEvent("RNP containment warning", "WARNING");
                containment_alert_count_++;
                break;
                
            case RNPContainmentStatus::CAUTION:
                logIntegrationEvent("RNP containment caution", "WARNING");
                break;
                
            default:
                break;
        }
        
        last_containment_alert_ = std::chrono::steady_clock::now();
        last_status = containment_status;
    }
}

bool RNPRNAVAutopilotIntegration::checkReversionConditions(const AircraftState& state) {
    // Check for system failures
    if (integration_status_ == RNPIntegrationStatus::FAILED) {
        return true;
    }
    
    // Check RNP containment
    auto perf = rnp_system_->getPerformanceMetrics();
    if (perf.containment_status == RNPContainmentStatus::EXCEEDED) {
        return true;
    }
    
    // Check consecutive invalid updates
    if (consecutive_invalid_updates_ > 5) {
        return true;
    }
    
    // Check autopilot mode consistency
    auto ap_mode = autopilot_->getActiveMode();
    if (ap_mode != AutopilotMode::APPROACH_LNAV &&
        ap_mode != AutopilotMode::APPROACH_VNAV &&
        ap_mode != AutopilotMode::APPROACH) {
        return true;
    }
    
    return false;
}

StatusCode RNPRNAVAutopilotIntegration::executeReversion(const std::string& reason) {
    logIntegrationEvent("Executing mode reversion: " + reason, "WARNING");
    
    // Deactivate RNP approach
    deactivateRNPApproach();
    
    // Revert to basic heading/altitude hold
    autopilot_->engageMode(AutopilotMode::HEADING_HOLD);
    autopilot_->engageMode(AutopilotMode::ALTITUDE_HOLD);
    
    // Update status
    updateIntegrationStatus(RNPIntegrationStatus::DEGRADED);
    
    return StatusCode::SUCCESS;
}

void RNPRNAVAutopilotIntegration::updateIntegrationStatus(RNPIntegrationStatus new_status) {
    auto old_status = integration_status_.load();
    integration_status_ = new_status;
    
    if (old_status != new_status) {
        std::stringstream event;
        event << "Integration status changed: " << static_cast<int>(old_status)
              << " -> " << static_cast<int>(new_status);
        logIntegrationEvent(event.str(), "INFO");
    }
}

void RNPRNAVAutopilotIntegration::logIntegrationEvent(
    const std::string& event, 
    const std::string& severity) {
    
    std::stringstream entry;
    auto now = std::chrono::steady_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    
    entry << "[" << std::put_time(std::localtime(&time_t), "%H:%M:%S") << "] "
          << "[" << severity << "] " << event;
    
    integration_log_.push_back(entry.str());
    
    // Limit log size
    if (integration_log_.size() > 1000) {
        integration_log_.erase(integration_log_.begin());
    }
}

//=============================================================================
// RNPProcedureLoader Implementation
//=============================================================================

RNPProcedureLoader::RNPProcedureLoader(
    std::shared_ptr<NavigationDatabaseManager> nav_database)
    : nav_database_(nav_database) {
}

StatusCode RNPProcedureLoader::loadProcedure(
    const std::string& procedure_id,
    const std::string& airport_icao,
    const std::string& runway_id,
    RNPApproachProcedure& procedure) {
    
    // Find procedures for airport
    std::vector<NavigationProcedure> nav_procedures;
    auto result = nav_database_->findProcedures(
        airport_icao, 
        NavigationProcedure::Type::APPROACH,
        nav_procedures);
    
    if (result != StatusCode::SUCCESS) {
        return result;
    }
    
    // Find matching procedure
    for (const auto& nav_proc : nav_procedures) {
        if (nav_proc.procedure_id == procedure_id &&
            nav_proc.runway_identifier == runway_id) {
            return convertProcedure(nav_proc, procedure);
        }
    }
    
    return StatusCode::ERROR_NOT_FOUND;
}

StatusCode RNPProcedureLoader::findAvailableProcedures(
    const std::string& airport_icao,
    std::vector<RNPApproachProcedure>& procedures) {
    
    std::vector<NavigationProcedure> nav_procedures;
    auto result = nav_database_->findProcedures(
        airport_icao,
        NavigationProcedure::Type::APPROACH,
        nav_procedures);
    
    if (result != StatusCode::SUCCESS) {
        return result;
    }
    
    procedures.clear();
    for (const auto& nav_proc : nav_procedures) {
        // Filter for RNAV/RNP procedures
        if (nav_proc.procedure_name.find("RNAV") != std::string::npos ||
            nav_proc.procedure_name.find("RNP") != std::string::npos) {
            
            RNPApproachProcedure rnp_proc;
            if (convertProcedure(nav_proc, rnp_proc) == StatusCode::SUCCESS) {
                procedures.push_back(rnp_proc);
            }
        }
    }
    
    return StatusCode::SUCCESS;
}

bool RNPProcedureLoader::validateAircraftCapability(
    const RNPApproachProcedure& procedure,
    const AircraftConfiguration& aircraft_config) {
    
    // Check basic RNAV capability
    if (!aircraft_config.has_fms || !aircraft_config.has_gps) {
        return false;
    }
    
    // Check RNP monitoring capability
    if (procedure.authorization_required && !aircraft_config.has_rnp_capability) {
        return false;
    }
    
    // Check approach type specific requirements
    switch (procedure.approach_type) {
        case RNAVApproachType::LNAV_VNAV:
            if (!aircraft_config.has_vnav) {
                return false;
            }
            break;
            
        case RNAVApproachType::LPV:
            if (!aircraft_config.has_sbas) {
                return false;
            }
            break;
            
        case RNAVApproachType::RNP_AR:
            if (!aircraft_config.has_rf_leg_capability) {
                return false;
            }
            break;
            
        default:
            break;
    }
    
    return true;
}

StatusCode RNPProcedureLoader::convertProcedure(
    const NavigationProcedure& nav_proc,
    RNPApproachProcedure& rnp_proc) {
    
    rnp_proc.procedure_id = nav_proc.procedure_id;
    rnp_proc.airport_icao = nav_proc.airport_icao;
    rnp_proc.runway_id = nav_proc.runway_identifier;
    rnp_proc.effective_date = nav_proc.effective_date;
    rnp_proc.expiry_date = nav_proc.expiry_date;
    
    // Determine approach type from procedure name
    if (nav_proc.procedure_name.find("LPV") != std::string::npos) {
        rnp_proc.approach_type = RNAVApproachType::LPV;
    } else if (nav_proc.procedure_name.find("LNAV/VNAV") != std::string::npos) {
        rnp_proc.approach_type = RNAVApproachType::LNAV_VNAV;
    } else if (nav_proc.procedure_name.find("RNP AR") != std::string::npos) {
        rnp_proc.approach_type = RNAVApproachType::RNP_AR;
        rnp_proc.authorization_required = true;
    } else {
        rnp_proc.approach_type = RNAVApproachType::LNAV;
    }
    
    // Build segments
    RNPApproachProcedure::ApproachSegment current_segment;
    current_segment.segment_name = "INITIAL";
    current_segment.required_rnp = determineSegmentRNP("INITIAL", rnp_proc.approach_type);
    
    for (const auto& waypoint : nav_proc.waypoints) {
        // Check for segment boundaries
        if (waypoint.identifier.find("FAF") != std::string::npos) {
            rnp_proc.segments.push_back(current_segment);
            current_segment = RNPApproachProcedure::ApproachSegment();
            current_segment.segment_name = "FINAL";
            current_segment.required_rnp = determineSegmentRNP("FINAL", rnp_proc.approach_type);
            
            rnp_proc.final_approach_point = GeoPosition{
                waypoint.position.latitude_degrees,
                waypoint.position.longitude_degrees,
                waypoint.position.altitude_msl
            };
        }
        
        if (waypoint.identifier.find("MAP") != std::string::npos) {
            rnp_proc.missed_approach_point = GeoPosition{
                waypoint.position.latitude_degrees,
                waypoint.position.longitude_degrees,
                waypoint.position.altitude_msl
            };
        }
        
        // Check for RF legs
        if (waypoint.leg_type == LegType::RADIUS_TO_FIX) {
            current_segment.rf_leg_required = true;
        }
        
        current_segment.waypoints.push_back(waypoint);
    }
    
    // Add final segment
    if (!current_segment.waypoints.empty()) {
        rnp_proc.segments.push_back(current_segment);
    }
    
    // Set default values for missing data
    if (rnp_proc.vertical_path_angle == 0.0) {
        rnp_proc.vertical_path_angle = 3.0; // Standard 3-degree glidepath
    }
    
    if (rnp_proc.threshold_crossing_height == 0.0) {
        rnp_proc.threshold_crossing_height = 50.0; // Standard TCH
    }
    
    return StatusCode::SUCCESS;
}

RNPValue RNPProcedureLoader::determineSegmentRNP(
    const std::string& segment_name,
    RNAVApproachType approach_type) {
    
    if (segment_name == "INITIAL") {
        return RNPValue::RNP_1;
    } else if (segment_name == "INTERMEDIATE") {
        return RNPValue::RNP_1;
    } else if (segment_name == "FINAL") {
        switch (approach_type) {
            case RNAVApproachType::RNP_AR:
                return RNPValue::RNP_0_1;
            case RNAVApproachType::LPV:
            case RNAVApproachType::LNAV_VNAV:
                return RNPValue::RNP_0_3;
            default:
                return RNPValue::RNP_0_3;
        }
    } else if (segment_name == "MISSED") {
        return RNPValue::RNP_1;
    }
    
    return RNPValue::RNP_1;
}

//=============================================================================
// RNPSystemHealthMonitor Implementation
//=============================================================================

RNPSystemHealthMonitor::RNPSystemHealthMonitor() {
    system_start_time_ = std::chrono::steady_clock::now();
    fault_history_.reserve(100);
}

RNPSystemHealthMonitor::HealthStatus RNPSystemHealthMonitor::updateHealthStatus(
    const RNPRNAVApproachSystem& rnp_system,
    const RNPRNAVAutopilotIntegration& integration) {
    
    current_status_.last_check = std::chrono::steady_clock::now();
    
    // Check GPS health
    auto nav_perf = rnp_system.getPerformanceMetrics();
    current_status_.gps_healthy = nav_perf.integrity_available;
    
    // Check FMS health
    current_status_.fms_healthy = (integration.getIntegrationStatus() != 
                                  RNPIntegrationStatus::FAILED);
    
    // Check database currency
    current_status_.database_current = rnp_system.getLoadedProcedure().has_value();
    
    // Check performance
    current_status_.performance_nominal = 
        (nav_perf.containment_status == RNPContainmentStatus::NORMAL);
    
    // Overall health
    current_status_.system_healthy = current_status_.gps_healthy &&
                                    current_status_.fms_healthy &&
                                    current_status_.database_current;
    
    // Update availability tracking
    auto elapsed = current_status_.last_check - system_start_time_;
    total_operating_time_ = elapsed;
    
    if (current_status_.system_healthy) {
        total_available_time_ += std::chrono::duration<double>(
            current_status_.last_check - system_start_time_);
    }
    
    // Check for new faults
    current_status_.active_faults.clear();
    
    if (!current_status_.gps_healthy) {
        current_status_.active_faults.push_back("GPS_UNHEALTHY");
        fault_history_.push_back({"GPS_UNHEALTHY", current_status_.last_check});
    }
    
    if (!current_status_.fms_healthy) {
        current_status_.active_faults.push_back("FMS_UNHEALTHY");
        fault_history_.push_back({"FMS_UNHEALTHY", current_status_.last_check});
    }
    
    if (!current_status_.database_current) {
        current_status_.active_faults.push_back("DATABASE_EXPIRED");
        fault_history_.push_back({"DATABASE_EXPIRED", current_status_.last_check});
    }
    
    if (!current_status_.performance_nominal) {
        current_status_.active_faults.push_back("PERFORMANCE_DEGRADED");
        fault_history_.push_back({"PERFORMANCE_DEGRADED", current_status_.last_check});
    }
    
    // Calculate availability
    if (total_operating_time_.count() > 0) {
        current_status_.system_availability_percent = 
            (total_available_time_.count() / total_operating_time_.count()) * 100.0;
    }
    
    return current_status_;
}

double RNPSystemHealthMonitor::getSystemAvailability() const {
    return current_status_.system_availability_percent;
}

std::vector<std::pair<std::string, std::chrono::steady_clock::time_point>> 
RNPSystemHealthMonitor::getFaultHistory() const {
    return fault_history_;
}

void RNPSystemHealthMonitor::clearFaultHistory() {
    fault_history_.clear();
}

} // namespace ap
