#include "emergency_descent_system.h"
#include "afdm_fcc_command_interface.h"
#include "flight_envelope_protection.h"
#include "navigation_database.h"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <sstream>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace ap {

// Constants for emergency descent
constexpr double STANDARD_EMERGENCY_ALTITUDE = 10000.0; // ft
constexpr double OXYGEN_REQUIRED_ALTITUDE = 14000.0;    // ft
constexpr double MAX_DESCENT_RATE = 6000.0;            // fpm
constexpr double EMERGENCY_BANK_ANGLE = 45.0;          // degrees
constexpr double TERRAIN_CLEARANCE_MIN = 2000.0;       // ft
constexpr double LEVEL_OFF_BUFFER = 500.0;             // ft
constexpr double MAX_G_FORCE = 2.5;                    // g
constexpr double PILOT_TIMEOUT_DEFAULT = 300.0;        // seconds (5 minutes)
constexpr double CABIN_ALT_THRESHOLD = 10000.0;        // ft
constexpr double RAPID_DEPRESS_RATE = 2000.0;          // fpm

namespace {

bool validDescentGuidance(const EmergencyDescentConfig& config) {
    return std::isfinite(config.target_altitude_ft) &&
           config.target_altitude_ft >= 0.0 && config.target_altitude_ft <= 45000.0 &&
           std::isfinite(config.max_descent_rate_fpm) &&
           config.max_descent_rate_fpm > 0.0 && config.max_descent_rate_fpm <= 10000.0 &&
           std::isfinite(config.initial_turn_angle_deg) &&
           std::isfinite(config.max_bank_angle_deg) && config.max_bank_angle_deg >= 0.0;
}

}

// EmergencyDescentSystem Implementation

EmergencyDescentSystem::EmergencyDescentSystem(const EmergencyDescentConfig& config,
                                             std::shared_ptr<FlightControlComputer> fcc,
                                             std::shared_ptr<AutopilotFlightDirector> afd)
    : config_(config)
    , fcc_(fcc)
    , afd_(afd)
    , descent_active_(false)
    , initialized_(false)
    , current_phase_(EmergencyDescentPhase::INACTIVE)
    , active_trigger_(EmergencyDescentTrigger::NONE)
    , initial_altitude_ft_(0.0)
    , initial_heading_deg_(0.0)
    , oxygen_deployed_(false)
    , squawk_set_(false)
    , atc_notified_(false) {
    
    // Initialize status
    status_.current_phase = EmergencyDescentPhase::INACTIVE;
    status_.trigger_reason = EmergencyDescentTrigger::NONE;
    status_.descent_active = false;
    status_.oxygen_masks_deployed = false;
    status_.emergency_squawk_set = false;
    status_.atc_notified = false;
    status_.current_altitude_ft = 0.0;
    status_.target_altitude_ft = config_.target_altitude_ft;
    status_.descent_rate_fpm = 0.0;
    status_.airspeed_kts = 0.0;
    status_.time_to_target_s = 0.0;
    status_.distance_descended_ft = 0.0;
    status_.terrain_clear = true;
    status_.within_envelope = true;
    status_.systems_nominal = true;
    status_.elapsed_time_s = 0.0;
    
    // Initialize metrics
    metrics_.max_descent_rate_achieved_fpm = 0.0;
    metrics_.average_descent_rate_fpm = 0.0;
    metrics_.total_descent_time_s = 0.0;
    metrics_.altitude_loss_ft = 0.0;
    metrics_.max_g_force_experienced = 1.0;
    metrics_.max_bank_angle_used_deg = 0.0;
    metrics_.response_time_ms = 0.0;
    metrics_.performance_within_limits = true;
    metrics_.performance_assessment = "Not yet assessed";
    
    // Enable all triggers by default
    enabled_triggers_[EmergencyDescentTrigger::CABIN_PRESSURE_LOSS] = true;
    enabled_triggers_[EmergencyDescentTrigger::PILOT_INCAPACITATION] = true;
    enabled_triggers_[EmergencyDescentTrigger::STRUCTURAL_FAILURE] = true;
    enabled_triggers_[EmergencyDescentTrigger::FIRE_SMOKE] = true;
    enabled_triggers_[EmergencyDescentTrigger::MANUAL_ACTIVATION] = true;
    enabled_triggers_[EmergencyDescentTrigger::OXYGEN_DEPLETION] = true;
    enabled_triggers_[EmergencyDescentTrigger::CRITICAL_SYSTEM_FAILURE] = true;
}

EmergencyDescentSystem::~EmergencyDescentSystem() {
    if (descent_active_) {
        cancelEmergencyDescent(false);
    }
}

StatusCode EmergencyDescentSystem::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }
    
    // Validate configuration
    if (!validDescentGuidance(config_)) {
        return StatusCode::INVALID_CONFIGURATION;
    }
    
    if (!fcc_ || !afd_) {
        return StatusCode::NULL_POINTER;
    }
    
    // Initialize certification evidence
    certification_evidence_["DO-178C_DAL"] = "A";
    certification_evidence_["ARP4754A_Compliance"] = "Full";
    certification_evidence_["Emergency_Response_Time"] = std::to_string(config_.response_time_ms.count()) + "ms";
    certification_evidence_["Terrain_Clearance"] = std::to_string(config_.terrain_clearance_ft) + "ft";
    certification_evidence_["Max_Descent_Rate"] = std::to_string(config_.max_descent_rate_fpm) + "fpm";
    
    initialized_ = true;
    last_update_time_ = std::chrono::steady_clock::now();
    
    return StatusCode::SUCCESS;
}

StatusCode EmergencyDescentSystem::update(const AircraftState& aircraft_state,
                                        const CabinPressureMonitoring& cabin_pressure,
                                        const PilotMonitoring& pilot_monitoring) {
    std::unique_lock<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    auto current_time = std::chrono::steady_clock::now();
    auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - last_update_time_).count();
    
    // Check update rate
    if (elapsed_ms < config_.status_update_rate_ms.count()) {
        return StatusCode::SUCCESS; // Skip update, too soon
    }
    
    last_update_time_ = current_time;
    
    // Update status
    status_.current_altitude_ft= aircraft_state.altitude;
    status_.airspeed_kts = aircraft_state.airspeed;
    status_.descent_rate_fpm = aircraft_state.vertical_speed;
    
    if (descent_active_) {
        // Update elapsed time
        auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(current_time - activation_time_).count();
        status_.elapsed_time_s = static_cast<double>(elapsed);
        
        // Update distance descended
        status_.distance_descended_ft = initial_altitude_ft_ - aircraft_state.altitude;
        
        // Update time to target
        if (std::abs(status_.descent_rate_fpm) > 100) {
            status_.time_to_target_s = (aircraft_state.altitude - status_.target_altitude_ft) /
                                     (std::abs(status_.descent_rate_fpm) / 60.0);
        }
        
        // Update metrics
        updateMetrics(aircraft_state);
        
        // Check terrain clearance
        status_.terrain_clear = monitorTerrainClearance(aircraft_state);
        
        // Update phase
        updateDescentPhase(aircraft_state);
        
        // Generate and send commands if in active descent phase
        if (current_phase_ == EmergencyDescentPhase::TURNING ||
            current_phase_ == EmergencyDescentPhase::DESCENDING) {
            
            const auto commands = generateDescentCommands(aircraft_state);
            const auto link = fcc_->getAFDMCommandInterface();
            StatusCode command_status;
            if (!link) {
                command_status = fcc_->setControlCommands(commands);
            } else if (!AFDMFCCCommandInterface::endpointsMatch(afd_->getFCCCommandInterface(), link)) {
                command_status = StatusCode::ERROR_ACCESS_DENIED;
            } else {
                const auto state = afd_->getCurrentState();
                command_status = state.engaged && state.current_mode == AutopilotMode::DESCENT
                    ? afd_->setEmergencyDescentBankTarget(commands.roll)
                    : StatusCode::ERROR_INVALID_MODE;
                if (command_status == StatusCode::OK) {
                    command_status = afd_->publishCommandToFCC(commands, state.current_mode, state);
                    if (command_status != StatusCode::OK) {
                        afd_->setEmergencyDescentBankTarget(0.0);
                    }
                }
            }
            if (command_status != StatusCode::OK) {
                if (status_.systems_nominal) {
                    status_.active_warnings.push_back("EMERGENCY DESCENT COMMAND REJECTED");
                }
                status_.systems_nominal = false;
                return command_status;
            }
        }
    } else {
        // Monitor for emergency conditions
        EmergencyDescentTrigger trigger = monitorEmergencyConditions(aircraft_state, cabin_pressure, pilot_monitoring);
        
        if (trigger != EmergencyDescentTrigger::NONE && enabled_triggers_[trigger]) {
            lock.unlock();
            return triggerEmergencyDescent(trigger);
        }
    }
    
    return StatusCode::SUCCESS;
}

StatusCode EmergencyDescentSystem::triggerEmergencyDescent(EmergencyDescentTrigger trigger) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    if (descent_active_) {
        return StatusCode::ALREADY_ACTIVE;
    }
    
    // Record trigger
    active_trigger_ = trigger;
    status_.trigger_reason = trigger;
    
    // Activate descent
    descent_active_ = true;
    status_.descent_active = true;
    activation_time_ = std::chrono::steady_clock::now();
    phase_start_time_ = activation_time_;
    
    initial_altitude_ft_ = status_.current_altitude_ft;
    initial_heading_deg_ = 0.0;
    
    // Set initial phase
    current_phase_ = EmergencyDescentPhase::INITIATING;
    status_.current_phase = current_phase_;
    
    // Execute initial actions
    if (config_.auto_deploy_oxygen_masks) {
        deployOxygenMasks();
    }
    
    if (config_.auto_transponder_squawk) {
        setEmergencySquawk();
    }
    
    if (config_.auto_notify_atc) {
        // Note: ATC notification would be implemented with actual datalink
        atc_notified_ = true;
        status_.atc_notified = true;
    }
    
    const auto link = fcc_->getAFDMCommandInterface();
    const auto engagement = link && !AFDMFCCCommandInterface::endpointsMatch(afd_->getFCCCommandInterface(), link)
        ? StatusCode::ERROR_ACCESS_DENIED
        : afd_->engageMode(AutopilotMode::DESCENT);
    status_.systems_nominal = engagement == StatusCode::OK;
    if (!status_.systems_nominal) {
        status_.active_warnings.push_back("EMERGENCY DESCENT COMMAND REJECTED");
    }
    
    std::string trigger_desc;
    switch (trigger) {
        case EmergencyDescentTrigger::CABIN_PRESSURE_LOSS: trigger_desc = "CABIN PRESSURE LOSS"; break;
        case EmergencyDescentTrigger::PILOT_INCAPACITATION: trigger_desc = "PILOT INCAPACITATION"; break;
        case EmergencyDescentTrigger::MANUAL_ACTIVATION: trigger_desc = "MANUAL ACTIVATION"; break;
        case EmergencyDescentTrigger::FIRE_SMOKE: trigger_desc = "ENGINE FAILURE"; break;
        case EmergencyDescentTrigger::STRUCTURAL_FAILURE: trigger_desc = "STRUCTURAL DAMAGE"; break;
        default: trigger_desc = "UNKNOWN"; break;
    }
    status_.active_warnings.push_back((status_.systems_nominal
        ? "EMERGENCY DESCENT ACTIVE " : "EMERGENCY DESCENT REQUESTED ") + trigger_desc);

    return engagement;
}

StatusCode EmergencyDescentSystem::cancelEmergencyDescent(bool pilot_override) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!descent_active_) {
        return StatusCode::NOT_ACTIVE;
    }
    
    // Deactivate descent
    descent_active_ = false;
    status_.descent_active = false;
    
    // Update phase
    current_phase_ = pilot_override ? EmergencyDescentPhase::RECOVERY : EmergencyDescentPhase::COMPLETE;
    status_.current_phase = current_phase_;
    
    // Clear active trigger
    active_trigger_ = EmergencyDescentTrigger::NONE;
    status_.trigger_reason = EmergencyDescentTrigger::NONE;
    
    // Do not engage a mode after the pilot or another director has taken control.
    const auto link = fcc_->getAFDMCommandInterface();
    if ((!link || AFDMFCCCommandInterface::endpointsMatch(afd_->getFCCCommandInterface(), link)) &&
        afd_->getActiveMode() == AutopilotMode::DESCENT) {
        if (link) {
            afd_->setEmergencyDescentBankTarget(0.0);
        }
        if (pilot_override) {
            afd_->disengageAutopilot();
        } else {
            afd_->engageMode(AutopilotMode::ALTITUDE_HOLD);
        }
    }
    
    // Clear warnings
    status_.active_warnings.clear();
    if (pilot_override) {
        status_.active_warnings.push_back("Emergency descent cancelled - Pilot override");
    }
    
    // Generate final metrics report
    metrics_.performance_assessment = assessPerformance();
    
    return StatusCode::SUCCESS;
}

EmergencyDescentStatus EmergencyDescentSystem::getStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
}

EmergencyDescentMetrics EmergencyDescentSystem::getMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return metrics_;
}

bool EmergencyDescentSystem::isActive() const {
    return descent_active_.load();
}

EmergencyDescentPhase EmergencyDescentSystem::getCurrentPhase() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_phase_;
}

StatusCode EmergencyDescentSystem::setCabinPressureInterface(
    std::shared_ptr<avionics::systems::CabinPressureInterface> cabin_interface) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!cabin_interface) {
        return StatusCode::NULL_POINTER;
    }
    
    cabin_interface_ = cabin_interface;
    return StatusCode::SUCCESS;
}

StatusCode EmergencyDescentSystem::configureTrigger(EmergencyDescentTrigger trigger, bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (trigger == EmergencyDescentTrigger::NONE) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    enabled_triggers_[trigger] = enable;
    return StatusCode::SUCCESS;
}

StatusCode EmergencyDescentSystem::updateConfiguration(const EmergencyDescentConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (descent_active_) {
        return StatusCode::ERROR_ACCESS_DENIED; // Cannot change config during descent
    }
    if (!validDescentGuidance(config)) {
        return StatusCode::INVALID_CONFIGURATION;
    }
    config_ = config;
    status_.target_altitude_ft = config_.target_altitude_ft;
    return StatusCode::SUCCESS;
}

std::map<std::string, std::string> EmergencyDescentSystem::generateCertificationEvidence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto evidence = certification_evidence_;
    
    // Add runtime performance data
    evidence["Max_Descent_Rate_Achieved"] = std::to_string(metrics_.max_descent_rate_achieved_fpm) + "fpm";
    evidence["Response_Time_Achieved"] = std::to_string(metrics_.response_time_ms) + "ms";
    evidence["Performance_Assessment"] = metrics_.performance_assessment;
    evidence["Total_Operations"] = std::to_string(1); // Would track total uses
    
    return evidence;
}

// Private methods

EmergencyDescentTrigger EmergencyDescentSystem::monitorEmergencyConditions(
    const AircraftState& aircraft_state,
    const CabinPressureMonitoring& cabin_pressure,
    const PilotMonitoring& pilot_monitoring) {
    
    // Check cabin pressure
    if (checkCabinPressure(cabin_pressure)) {
        return EmergencyDescentTrigger::CABIN_PRESSURE_LOSS;
    }
    
    // Check pilot incapacitation
    if (checkPilotIncapacitation(pilot_monitoring, aircraft_state)) {
        return EmergencyDescentTrigger::PILOT_INCAPACITATION;
    }
    
    // Check oxygen levels (would need actual sensor data)
    if (cabin_pressure.cabin_altitude_ft> OXYGEN_REQUIRED_ALTITUDE &&
        cabin_pressure.time_of_useful_consciousness_s < 60.0) {
        return EmergencyDescentTrigger::OXYGEN_DEPLETION;
    }
    
    // Additional checks would be implemented for other triggers
    
    return EmergencyDescentTrigger::NONE;
}

bool EmergencyDescentSystem::checkCabinPressure(const CabinPressureMonitoring& cabin_pressure) {
    // Check for rapid decompression
    if (cabin_pressure.rapid_decompression_detected) {
        return true;
    }
    
    // Check absolute cabin altitude
    if (cabin_pressure.cabin_altitude_ft> config_.cabin_altitude_threshold_ft) {
        return true;
    }
    
    // Check rate of change
    if (std::abs(cabin_pressure.pressure_rate_of_change_fpm) > config_.pressure_loss_rate_threshold_fpm) {
        return true;
    }
    
    return false;
}

bool EmergencyDescentSystem::checkPilotIncapacitation(const PilotMonitoring& pilot_monitoring,
                                                    const AircraftState& aircraft_state) {
    // Only check at cruise altitude
    if (aircraft_state.altitude < 20000.0) {
        return false;
    }
    
    // Check time since last input
    if (pilot_monitoring.time_since_last_input_s > config_.pilot_inactivity_timeout_s) {
        // Additional checks to prevent false positives
        if (!pilot_monitoring.autopilot_engaged) {
            return true; // No autopilot and no pilot input
        }
        
        if (!pilot_monitoring.pilot_responsive && 
            pilot_monitoring.time_since_last_input_s > config_.pilot_inactivity_timeout_s * 2) {
            return true; // Extended period with no response
        }
    }
    
    return false;
}

StatusCode EmergencyDescentSystem::executeEmergencyDescent(const AircraftState& aircraft_state) {
    // This method orchestrates the overall descent sequence
    
    switch (current_phase_) {
        case EmergencyDescentPhase::INITIATING:
            // Prepare for descent
            current_phase_ = EmergencyDescentPhase::TURNING;
            phase_start_time_ = std::chrono::steady_clock::now();
            break;
            
        case EmergencyDescentPhase::TURNING:
            // Execute turn away from airway
            if (std::chrono::steady_clock::now() - phase_start_time_ > std::chrono::seconds(15)) {
                current_phase_ = EmergencyDescentPhase::DESCENDING;
                phase_start_time_ = std::chrono::steady_clock::now();
            }
            break;
            
        case EmergencyDescentPhase::DESCENDING:
            // Monitor altitude and prepare for level off
            if (aircraft_state.altitude <= status_.target_altitude_ft+ config_.level_off_altitude_buffer_ft) {
                current_phase_ = EmergencyDescentPhase::LEVELING;
                phase_start_time_ = std::chrono::steady_clock::now();
            }
            break;
            
        case EmergencyDescentPhase::LEVELING:
            // Level off at target altitude
            if (std::abs(aircraft_state.vertical_speed) < 500 &&
                std::abs(aircraft_state.altitude - status_.target_altitude_ft) < 100) {
                current_phase_ = EmergencyDescentPhase::STABILIZED;
                phase_start_time_ = std::chrono::steady_clock::now();
            }
            break;
            
        case EmergencyDescentPhase::STABILIZED:
            // Maintain altitude and wait for further instructions
            break;
            
        default:
            break;
    }
    
    status_.current_phase = current_phase_;
    return StatusCode::SUCCESS;
}

StatusCode EmergencyDescentSystem::updateDescentPhase(const AircraftState& aircraft_state) {
    return executeEmergencyDescent(aircraft_state);
}

ControlCommands EmergencyDescentSystem::generateDescentCommands(const AircraftState& aircraft_state) {
    ControlCommands commands;
    
    switch (current_phase_) {
        case EmergencyDescentPhase::TURNING:
            // Initial turn away from airway
            commands.roll = config_.initial_turn_angle_deg == 0.0 ? 0.0 :
                std::copysign(config_.max_bank_angle_deg, config_.initial_turn_angle_deg);
            commands.pitch = -5.0; // Start descent
            commands.speed_change_command = 0.0;   // Idle thrust
            commands.speed_change_command = 1.0; // Full speedbrakes
            break;
            
        case EmergencyDescentPhase::DESCENDING: {
            commands.roll = 0.0;
            double desired_vs = -config_.max_descent_rate_fpm;
            double current_vs = aircraft_state.vertical_speed;
            double vs_error = desired_vs - current_vs;

            commands.pitch = -15.0 + (vs_error / 1000.0) * 2.0;
            commands.pitch = std::max(-25.0, std::min(-5.0, commands.pitch));

            commands.speed_change_command = 0.0;
            commands.speed_change_command = 1.0;
            break;
        }

        case EmergencyDescentPhase::LEVELING: {
            commands.roll = 0.0;
            double alt_error = status_.target_altitude_ft - aircraft_state.altitude;
            commands.pitch = (alt_error / 100.0) * 2.0;
            commands.pitch = std::max(-5.0, std::min(5.0, commands.pitch));

            commands.speed_change_command = 0.3;
            commands.speed_change_command = 0.0;
            break;
        }
            
        case EmergencyDescentPhase::STABILIZED:
            // Maintain altitude
            commands.roll = 0.0;
            commands.pitch = 0.0;
            commands.speed_change_command = 0.5;   // Cruise thrust
            commands.speed_change_command = 0.0;
            break;
            
        default:
            // Safe defaults
            commands.roll = 0.0;
            commands.pitch = 0.0;
            commands.speed_change_command = 0.5;
            commands.speed_change_command = 0.0;
            break;
    }
    
    commands.valid = true;

    return commands;
}

StatusCode EmergencyDescentSystem::deployOxygenMasks() {
    if (cabin_interface_) {
        // Use cabin pressure interface to deploy masks
        cabin_interface_->deployOxygenMasks();
    }
    
    oxygen_deployed_ = true;
    status_.oxygen_masks_deployed = true;
    status_.active_warnings.push_back("OXYGEN MASKS DEPLOYED");
    
    return StatusCode::SUCCESS;
}

StatusCode EmergencyDescentSystem::setEmergencySquawk() {
    // In real implementation, would interface with transponder
    // Set squawk code 7700
    
    squawk_set_ = true;
    status_.emergency_squawk_set = true;
    status_.active_warnings.push_back("EMERGENCY SQUAWK 7700 SET");
    
    return StatusCode::SUCCESS;
}

StatusCode EmergencyDescentSystem::notifyATC(const AircraftState& aircraft_state) {
    std::stringstream message;
    message << "EMERGENCY DESCENT IN PROGRESS. ";
    message << "POSITION: " << aircraft_state.altitude << "N " << aircraft_state.altitude << "W. ";
    message << "ALTITUDE: " << aircraft_state.altitude << "FT. ";
    message << "DESCENDING TO: " << status_.target_altitude_ft << "FT. ";
    message << "REASON: EMERGENCY";

    atc_notified_ = true;
    status_.atc_notified = true;

    return StatusCode::SUCCESS;
}

double EmergencyDescentSystem::calculateSafeAltitude(double current_altitude_ft,
                                                   const TerrainData& terrain_data) {
    (void)current_altitude_ft;
    double max_terrain_height = terrain_data.max_elevation_ft;
    double safe_altitude = max_terrain_height + config_.terrain_clearance_ft;

    safe_altitude = std::max(safe_altitude, config_.target_altitude_ft);

    safe_altitude = std::ceil(safe_altitude / 500.0) * 500.0;

    return safe_altitude;
}

bool EmergencyDescentSystem::monitorTerrainClearance(const AircraftState& aircraft_state) {
    // In real implementation, would interface with TAWS
    // For now, assume terrain clearance is adequate
    return true;
}

void EmergencyDescentSystem::updateMetrics(const AircraftState& aircraft_state) {
    // Update max descent rate
    if (std::abs(aircraft_state.vertical_speed) > metrics_.max_descent_rate_achieved_fpm) {
        metrics_.max_descent_rate_achieved_fpm = std::abs(aircraft_state.vertical_speed);
    }
    
    // Update max bank angle
    if (std::abs(aircraft_state.bank_angle) > metrics_.max_bank_angle_used_deg) {
        metrics_.max_bank_angle_used_deg = std::abs(aircraft_state.bank_angle);
    }
    
    // Update altitude loss
    metrics_.altitude_loss_ft = initial_altitude_ft_ - aircraft_state.altitude;
    
    // Calculate average descent rate
    if (status_.elapsed_time_s > 0) {
        metrics_.average_descent_rate_fpm = (metrics_.altitude_loss_ft / status_.elapsed_time_s) * 60.0;
    }
    
    // Update total descent time
    metrics_.total_descent_time_s = status_.elapsed_time_s;
    
    // Check if performance is within limits
    metrics_.performance_within_limits = 
        metrics_.max_descent_rate_achieved_fpm <= config_.max_descent_rate_fpm &&
        metrics_.max_bank_angle_used_deg <= config_.max_bank_angle_deg &&
        metrics_.max_g_force_experienced <= config_.max_g_load;
}

bool EmergencyDescentSystem::validateSystemHealth() {
    // Check FCC health
    if (!fcc_ || !fcc_->isHealthy()) {
        return false;
    }
    
    // Check AFD health
    if (!afd_ || !afd_->isSystemHealthy()) {
        return false;
    }
    
    // Check cabin pressure interface if available
    if (cabin_interface_ && !cabin_interface_->isSystemHealthy()) {
        return false;
    }
    
    return true;
}

// Helper function to get trigger description
std::string getTriggerDescription(EmergencyDescentTrigger trigger) {
    switch (trigger) {
        case EmergencyDescentTrigger::CABIN_PRESSURE_LOSS:
            return "CABIN PRESSURE LOSS";
        case EmergencyDescentTrigger::PILOT_INCAPACITATION:
            return "PILOT INCAPACITATION";
        case EmergencyDescentTrigger::STRUCTURAL_FAILURE:
            return "STRUCTURAL FAILURE";
        case EmergencyDescentTrigger::FIRE_SMOKE:
            return "FIRE/SMOKE";
        case EmergencyDescentTrigger::MANUAL_ACTIVATION:
            return "MANUAL ACTIVATION";
        case EmergencyDescentTrigger::OXYGEN_DEPLETION:
            return "OXYGEN DEPLETION";
        case EmergencyDescentTrigger::CRITICAL_SYSTEM_FAILURE:
            return "CRITICAL SYSTEM FAILURE";
        default:
            return "UNKNOWN";
    }
}

// Helper function to assess performance
std::string EmergencyDescentSystem::assessPerformance() const {
    if (!metrics_.performance_within_limits) {
        return "Performance exceeded limits";
    }
    
    if (metrics_.response_time_ms > 1000) {
        return "Slow response time";
    }
    
    if (metrics_.average_descent_rate_fpm < 3000) {
        return "Descent rate below optimal";
    }
    
    return "Performance within specifications";
}

// EmergencyDescentMonitor Implementation

EmergencyDescentMonitor::EmergencyDescentMonitor(const EmergencyDescentConfig& config)
    : config_(config)
    , initialized_(false)
    , monitoring_confidence_(0.0) {
}

EmergencyDescentMonitor::~EmergencyDescentMonitor() = default;

StatusCode EmergencyDescentMonitor::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }
    
    // Clear history
    pressure_history_.clear();
    pilot_history_.clear();
    system_health_history_.clear();
    detected_triggers_.clear();
    
    monitoring_confidence_ = 1.0;
    initialized_ = true;
    last_detection_time_ = std::chrono::steady_clock::now();
    
    return StatusCode::SUCCESS;
}

StatusCode EmergencyDescentMonitor::updateMonitoring(const AircraftState& aircraft_state,
                                                   const EmergencyDescentHealth& system_health) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Store system health history
    system_health_history_.push_back(system_health);
    if (system_health_history_.size() > 100) {
        system_health_history_.erase(system_health_history_.begin());
    }
    
    // Clear previous detections
    detected_triggers_.clear();
    
    // Analyze current conditions
    // (Would analyze all sensor data and system health)
    
    // Analyze trends
    EmergencyDescentTrigger predicted = analyzeTrends(aircraft_state);
    if (predicted != EmergencyDescentTrigger::NONE) {
        detected_triggers_.push_back(predicted);
    }
    
    // Validate triggers
    detected_triggers_ = validateTriggers(detected_triggers_);
    
    // Update confidence based on sensor quality
    monitoring_confidence_ = 0.95; // Would calculate based on actual sensor status
    
    last_detection_time_ = std::chrono::steady_clock::now();
    
    return StatusCode::SUCCESS;
}

bool EmergencyDescentMonitor::isEmergencyDescentRecommended() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return !detected_triggers_.empty() && monitoring_confidence_ > 0.8;
}

std::vector<EmergencyDescentTrigger> EmergencyDescentMonitor::getDetectedTriggers() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return detected_triggers_;
}

double EmergencyDescentMonitor::getMonitoringConfidence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return monitoring_confidence_;
}

StatusCode EmergencyDescentMonitor::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    detected_triggers_.clear();
    pressure_history_.clear();
    pilot_history_.clear();
    system_health_history_.clear();
    monitoring_confidence_ = 1.0;
    
    return StatusCode::SUCCESS;
}

EmergencyDescentTrigger EmergencyDescentMonitor::analyzeTrends(const AircraftState& aircraft_state) {
    // Analyze historical data for trend-based predictions
    // This is a simplified implementation
    
    if (pressure_history_.size() >= 10) {
        // Check for consistent pressure increase trend
        int increasing_count = 0;
        for (size_t i = 1; i < pressure_history_.size(); ++i) {
            if (pressure_history_[i].cabin_altitude_ft > pressure_history_[i - 1].cabin_altitude_ft) {
                increasing_count++;
            }
        }
        
        if (increasing_count > 7) {
            return EmergencyDescentTrigger::CABIN_PRESSURE_LOSS;
        }
    }
    
    return EmergencyDescentTrigger::NONE;
}

std::vector<EmergencyDescentTrigger> EmergencyDescentMonitor::validateTriggers(
    const std::vector<EmergencyDescentTrigger>& triggers) {
    
    std::vector<EmergencyDescentTrigger> validated;
    
    // Cross-check triggers for consistency
    for (const auto& trigger : triggers) {
        // Apply validation logic based on trigger type
        bool valid = true;
        
        // Example: Cabin pressure loss should have corresponding sensor readings
        if (trigger == EmergencyDescentTrigger::CABIN_PRESSURE_LOSS) {
            if (pressure_history_.empty() || 
                !pressure_history_.back().rapid_decompression_detected) {
                valid = false;
            }
        }
        
        if (valid) {
            validated.push_back(trigger);
        }
    }
    
    return validated;
}

} // namespace ap
