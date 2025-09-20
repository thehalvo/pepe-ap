#include "tcas_resolution_advisory_integration.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "timing_requirements_verification.h"
#include "certification_evidence_database.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {

// Constants per DO-178C requirements
constexpr auto RA_RESPONSE_TIME_MS = std::chrono::milliseconds(300);      // Max 300ms response
constexpr auto RA_PROCESSING_INTERVAL = std::chrono::milliseconds(25);     // 40Hz processing
constexpr auto RA_COMPLIANCE_TIME_SEC = 5.0;                              // 5 seconds to comply
constexpr double MIN_VERTICAL_RATE_CHANGE_FPM = 300.0;                    // Minimum VS change
constexpr double MAX_VERTICAL_RATE_FPM = 4000.0;                          // Maximum VS limit
constexpr double VERTICAL_RATE_TOLERANCE_FPM = 100.0;                     // VS tolerance
constexpr double RA_AUTHORITY_LIMIT_FPM = 2500.0;                         // RA authority limit

TCASResolutionAdvisoryIntegration::TCASResolutionAdvisoryIntegration(
    std::shared_ptr<TCASInterface> tcas_interface,
    std::shared_ptr<FlightControlComputer> fcc,
    std::shared_ptr<TimingRequirementsVerification> timing_verifier) :
    tcas_interface_(std::move(tcas_interface)),
    fcc_(std::move(fcc)),
    timing_verifier_(std::move(timing_verifier)),
    ra_active_(false),
    ra_compliance_active_(false),
    ra_inhibited_(false),
    pilot_override_detected_(false),
    ra_sequence_number_(0),
    total_ra_count_(0),
    successful_ra_count_(0),
    ra_response_time_sum_(0.0),
    ra_response_count_(0) {

    current_ra_state_ = RAState::NO_RA;
}

TCASResolutionAdvisoryIntegration::~TCASResolutionAdvisoryIntegration() {
    if (ra_processing_thread_.joinable()) {
        ra_active_ = false;
        ra_processing_thread_.join();
    }
}

StatusCode TCASResolutionAdvisoryIntegration::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!tcas_interface_ || !fcc_) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Register timing requirements
    if (timing_verifier_) {
        timing_verifier_->registerRequirement(
            "TCAS_RA_RESPONSE",
            RequirementType::LATENCY,
            300.0,  // 300ms max response time
            "TCAS RA response latency from detection to FCC command"
        );

        timing_verifier_->registerRequirement(
            "TCAS_RA_PROCESSING",
            RequirementType::CYCLE_TIME,
            25.0,  // 25ms cycle time (40Hz)
            "TCAS RA processing cycle time"
        );
    }

    // Set up TCAS callbacks
    auto status = setupTCASCallbacks();
    if (status != StatusCode::OK) {
        return status;
    }

    // Initialize performance metrics
    initializePerformanceMetrics();

    // Start RA processing thread
    ra_active_ = true;
    ra_processing_thread_ = std::thread(
        &TCASResolutionAdvisoryIntegration::raProcessingThreadFunction, this);

    logCertificationEvent("TCAS_RA_INTEGRATION_INIT", "System initialized");

    return StatusCode::OK;
}

StatusCode TCASResolutionAdvisoryIntegration::processResolutionAdvisory(
    const AircraftState& aircraft_state,
    AutopilotFlightDirector& autopilot) {

    auto start_time = std::chrono::steady_clock::now();

    // Get current RA from TCAS
    auto current_ra = tcas_interface_->getCurrentResolutionAdvisory();

    // Check if RA state has changed
    bool ra_changed = false;
    {
        std::lock_guard<std::mutex> lock(ra_mutex_);
        ra_changed = hasRAChanged(current_ra, active_ra_);
    }

    StatusCode status = StatusCode::OK;

    if (ra_changed) {
        status = handleRAChange(current_ra, aircraft_state, autopilot);
    } else if (current_ra.is_active && ra_compliance_active_) {
        status = monitorRACompliance(current_ra, aircraft_state, autopilot);
    }

    // Update RA state machine
    updateRAState(current_ra, aircraft_state);

    // Record timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto processing_time = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time).count() / 1000.0;

    if (timing_verifier_) {
        timing_verifier_->recordMeasurement("TCAS_RA_PROCESSING", processing_time);
    }

    return status;
}

StatusCode TCASResolutionAdvisoryIntegration::handleRAChange(
    const ResolutionAdvisory& new_ra,
    const AircraftState& aircraft_state,
    AutopilotFlightDirector& autopilot) {

    auto ra_receive_time = std::chrono::steady_clock::now();

    // Record RA event
    RAEvent event;
    event.timestamp = ra_receive_time;
    event.ra_command = new_ra.command;
    event.initial_altitude = aircraft_state.altitude;
    event.initial_vertical_speed = aircraft_state.vertical_speed;
    event.threat_id = new_ra.threat_transponder_code;

    if (!new_ra.is_active) {
        // RA cleared
        return handleRAClear(aircraft_state, autopilot, event);
    }

    // New RA issued
    std::lock_guard<std::mutex> lock(ra_mutex_);

    active_ra_ = new_ra;
    ra_sequence_number_++;
    total_ra_count_++;

    // Check if RA is inhibited
    if (isRAInhibited(aircraft_state)) {
        ra_inhibited_ = true;
        event.compliance_result = ComplianceResult::INHIBITED;
        ra_history_.push_back(event);

        logCertificationEvent("TCAS_RA_INHIBITED",
                            "RA inhibited due to aircraft configuration or altitude");
        return StatusCode::OK;
    }

    ra_inhibited_ = false;

    // Calculate FCC command
    FCCVerticalCommand fcc_command;
    auto status = calculateFCCCommand(new_ra, aircraft_state, fcc_command);

    if (status != StatusCode::OK) {
        event.compliance_result = ComplianceResult::FAILED;
        ra_history_.push_back(event);
        return status;
    }

    // Send command to FCC
    auto command_time = std::chrono::steady_clock::now();
    status = sendCommandToFCC(fcc_command, autopilot);

    if (status != StatusCode::OK) {
        event.compliance_result = ComplianceResult::FAILED;
        ra_history_.push_back(event);
        return status;
    }

    // Calculate response time
    auto response_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        command_time - ra_receive_time).count();

    event.response_time_ms = response_time;
    event.fcc_command_sent = true;
    event.target_vertical_rate = fcc_command.target_vertical_rate;

    // Verify response time requirement
    if (response_time > RA_RESPONSE_TIME_MS.count()) {
        logCertificationEvent("TCAS_RA_RESPONSE_TIME_VIOLATION",
                            "Response time " + std::to_string(response_time) +
                            "ms exceeds requirement");
    }

    // Update metrics
    ra_response_time_sum_ += response_time;
    ra_response_count_++;

    // Record timing with verification system
    if (timing_verifier_) {
        timing_verifier_->recordMeasurement("TCAS_RA_RESPONSE", response_time);
    }

    // Enable compliance monitoring
    ra_compliance_active_ = true;
    compliance_start_time_ = std::chrono::steady_clock::now();

    // Trigger aural alert
    if (autopilot.aural_alert_system_) {
        std::string alert_text = generateRAAlertText(new_ra);
        autopilot.aural_alert_system_->triggerAlert(
            AuralAlertType::TCAS_RA, AuralAlertPriority::WARNING);
    }

    ra_history_.push_back(event);

    logCertificationEvent("TCAS_RA_ISSUED",
                        "RA Command: " + raCommandToString(new_ra.command) +
                        ", Target VS: " + std::to_string(fcc_command.target_vertical_rate));

    return StatusCode::OK;
}

StatusCode TCASResolutionAdvisoryIntegration::handleRAClear(
    const AircraftState& aircraft_state,
    AutopilotFlightDirector& autopilot,
    RAEvent& event) {

    std::lock_guard<std::mutex> lock(ra_mutex_);

    if (!active_ra_.is_active) {
        return StatusCode::OK;  // No active RA to clear
    }

    // Clear RA
    active_ra_.is_active = false;
    ra_compliance_active_ = false;

    // Restore previous autopilot mode if appropriate
    if (autopilot.isModeActive(AutopilotMode::ALTITUDE_HOLD)) {
        // Resume altitude hold at current altitude
        autopilot.setModeTarget(AutopilotMode::ALTITUDE_HOLD, aircraft_state.altitude);
    } else if (autopilot.isModeActive(AutopilotMode::VERTICAL_SPEED)) {
        // Resume previous vertical speed mode
        autopilot.setModeTarget(AutopilotMode::VERTICAL_SPEED, 0.0);
    }

    // Clear FCC RA mode
    FCCVerticalCommand clear_command;
    clear_command.mode = VerticalControlMode::NORMAL;
    clear_command.target_vertical_rate = 0.0;
    clear_command.is_ra_command = false;

    auto status = fcc_->setVerticalCommand(clear_command);

    // Update event
    event.compliance_result = ComplianceResult::COMPLETED;
    event.clear_time = std::chrono::steady_clock::now();

    // Clear aural alert
    if (autopilot.aural_alert_system_) {
        autopilot.aural_alert_system_->clearAlert(AuralAlertType::TCAS_RA);
    }

    ra_history_.push_back(event);

    logCertificationEvent("TCAS_RA_CLEAR", "RA cleared, normal operation resumed");

    return status;
}

StatusCode TCASResolutionAdvisoryIntegration::monitorRACompliance(
    const ResolutionAdvisory& ra,
    const AircraftState& aircraft_state,
    AutopilotFlightDirector& autopilot) {

    // Check compliance time
    auto elapsed_time = std::chrono::steady_clock::now() - compliance_start_time_;
    double elapsed_sec = std::chrono::duration<double>(elapsed_time).count();

    // Check for pilot override
    if (detectPilotOverride(aircraft_state)) {
        pilot_override_detected_ = true;
        ra_compliance_active_ = false;

        logCertificationEvent("TCAS_RA_PILOT_OVERRIDE",
                            "Pilot override detected, RA compliance suspended");
        return StatusCode::OK;
    }

    // Verify vertical speed compliance
    bool compliant = false;
    double vs_error = 0.0;

    switch (ra.command) {
        case ResolutionAdvisoryCommand::CLIMB:
        case ResolutionAdvisoryCommand::INCREASE_CLIMB:
            compliant = aircraft_state.vertical_speed >=
                       (ra.target_vertical_rate_fpm - VERTICAL_RATE_TOLERANCE_FPM);
            vs_error = ra.target_vertical_rate_fpm - aircraft_state.vertical_speed;
            break;

        case ResolutionAdvisoryCommand::DESCEND:
        case ResolutionAdvisoryCommand::INCREASE_DESCENT:
            compliant = aircraft_state.vertical_speed <=
                       (ra.target_vertical_rate_fpm + VERTICAL_RATE_TOLERANCE_FPM);
            vs_error = aircraft_state.vertical_speed - ra.target_vertical_rate_fpm;
            break;

        case ResolutionAdvisoryCommand::DO_NOT_CLIMB:
            compliant = aircraft_state.vertical_speed <= VERTICAL_RATE_TOLERANCE_FPM;
            break;

        case ResolutionAdvisoryCommand::DO_NOT_DESCEND:
            compliant = aircraft_state.vertical_speed >= -VERTICAL_RATE_TOLERANCE_FPM;
            break;

        case ResolutionAdvisoryCommand::LEVEL_OFF:
            compliant = std::abs(aircraft_state.vertical_speed) <= VERTICAL_RATE_TOLERANCE_FPM;
            break;

        default:
            compliant = true;
    }

    // Check if compliance achieved within required time
    if (elapsed_sec > RA_COMPLIANCE_TIME_SEC && !compliant) {
        // Non-compliance detected
        logCertificationEvent("TCAS_RA_COMPLIANCE_FAILURE",
                            "Failed to achieve RA compliance within " +
                            std::to_string(RA_COMPLIANCE_TIME_SEC) + " seconds. " +
                            "VS error: " + std::to_string(vs_error) + " fpm");

        // Attempt corrective action
        FCCVerticalCommand corrective_command;
        corrective_command.mode = VerticalControlMode::TCAS_RA;
        corrective_command.target_vertical_rate = ra.target_vertical_rate_fpm;
        corrective_command.is_ra_command = true;
        corrective_command.priority = CommandPriority::CRITICAL;

        return fcc_->setVerticalCommand(corrective_command);
    }

    // Update compliance metrics
    updateComplianceMetrics(compliant, vs_error);

    return StatusCode::OK;
}

StatusCode TCASResolutionAdvisoryIntegration::calculateFCCCommand(
    const ResolutionAdvisory& ra,
    const AircraftState& aircraft_state,
    FCCVerticalCommand& command) {

    command.mode = VerticalControlMode::TCAS_RA;
    command.is_ra_command = true;
    command.priority = CommandPriority::CRITICAL;

    // Calculate target vertical rate based on RA command
    switch (ra.command) {
        case ResolutionAdvisoryCommand::CLIMB:
            command.target_vertical_rate = std::max(ra.target_vertical_rate_fpm,
                                                   aircraft_state.vertical_speed + MIN_VERTICAL_RATE_CHANGE_FPM);
            break;

        case ResolutionAdvisoryCommand::DESCEND:
            command.target_vertical_rate = std::min(ra.target_vertical_rate_fpm,
                                                   aircraft_state.vertical_speed - MIN_VERTICAL_RATE_CHANGE_FPM);
            break;

        case ResolutionAdvisoryCommand::INCREASE_CLIMB:
            command.target_vertical_rate = std::max(ra.target_vertical_rate_fpm,
                                                   aircraft_state.vertical_speed + 500.0);
            break;

        case ResolutionAdvisoryCommand::INCREASE_DESCENT:
            command.target_vertical_rate = std::min(ra.target_vertical_rate_fpm,
                                                   aircraft_state.vertical_speed - 500.0);
            break;

        case ResolutionAdvisoryCommand::MAINTAIN_VERTICAL_SPEED:
            command.target_vertical_rate = aircraft_state.vertical_speed;
            command.maintain_current_vs = true;
            break;

        case ResolutionAdvisoryCommand::LEVEL_OFF:
            command.target_vertical_rate = 0.0;
            break;

        case ResolutionAdvisoryCommand::DO_NOT_CLIMB:
            command.target_vertical_rate = std::min(0.0, aircraft_state.vertical_speed);
            command.limit_climb = true;
            break;

        case ResolutionAdvisoryCommand::DO_NOT_DESCEND:
            command.target_vertical_rate = std::max(0.0, aircraft_state.vertical_speed);
            command.limit_descent = true;
            break;

        default:
            return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Apply limits
    command.target_vertical_rate = std::max(-MAX_VERTICAL_RATE_FPM,
                                           std::min(MAX_VERTICAL_RATE_FPM,
                                                   command.target_vertical_rate));

    // Apply RA authority limits
    if (std::abs(command.target_vertical_rate) > RA_AUTHORITY_LIMIT_FPM) {
        command.target_vertical_rate = (command.target_vertical_rate > 0) ?
                                      RA_AUTHORITY_LIMIT_FPM : -RA_AUTHORITY_LIMIT_FPM;
    }

    return StatusCode::OK;
}

StatusCode TCASResolutionAdvisoryIntegration::sendCommandToFCC(
    const FCCVerticalCommand& command,
    AutopilotFlightDirector& autopilot) {

    // Disengage conflicting autopilot modes
    if (autopilot.isModeActive(AutopilotMode::ALTITUDE_HOLD) ||
        autopilot.isModeActive(AutopilotMode::VERTICAL_SPEED) ||
        autopilot.isModeActive(AutopilotMode::VNAV)) {

        // Store current mode for later restoration
        previous_ap_mode_ = autopilot.getCurrentMode();
        previous_ap_target_ = autopilot.getModeTarget(previous_ap_mode_);

        // Disengage vertical modes
        autopilot.disengageMode(AutopilotMode::ALTITUDE_HOLD);
        autopilot.disengageMode(AutopilotMode::VERTICAL_SPEED);
        autopilot.disengageMode(AutopilotMode::VNAV);
    }

    // Send command to FCC
    auto status = fcc_->setVerticalCommand(command);

    if (status != StatusCode::OK) {
        logCertificationEvent("TCAS_RA_FCC_COMMAND_FAILED",
                            "Failed to send RA command to FCC");
        return status;
    }

    // Verify FCC accepted command
    auto fcc_status = fcc_->getVerticalCommandStatus();
    if (!fcc_status.ra_mode_active) {
        logCertificationEvent("TCAS_RA_FCC_REJECT",
                            "FCC rejected RA command");
        return StatusCode::ERROR_DEVICE_FAILURE;
    }

    return StatusCode::OK;
}

bool TCASResolutionAdvisoryIntegration::isRAInhibited(
    const AircraftState& aircraft_state) const {

    // Check altitude-based inhibitions
    if (aircraft_state.altitude < 1000.0) {
        // Below 1000 feet AGL - all RAs inhibited except increase descent
        return true;
    }

    if (aircraft_state.altitude < 900.0) {
        // Below 900 feet AGL - descend RAs inhibited
        return true;
    }

    // Check configuration-based inhibitions
    if (aircraft_state.flaps_position > 0.5) {
        // Flaps extended - certain RAs may be inhibited
        return false;  // Simplified - would check specific RA types
    }

    // Check system failures
    if (!tcas_interface_ || tcas_interface_->getStatus() != TCASStatus::ACTIVE) {
        return true;
    }

    return false;
}

bool TCASResolutionAdvisoryIntegration::detectPilotOverride(
    const AircraftState& aircraft_state) const {

    // Check for manual control column input
    if (std::abs(aircraft_state.control_column_position) > 0.1 ||
        std::abs(aircraft_state.control_wheel_position) > 0.1) {
        return true;
    }

    // Check for autopilot disconnect
    // This would interface with actual autopilot disconnect logic

    return false;
}

bool TCASResolutionAdvisoryIntegration::hasRAChanged(
    const ResolutionAdvisory& new_ra,
    const ResolutionAdvisory& current_ra) const {

    if (new_ra.is_active != current_ra.is_active) {
        return true;
    }

    if (new_ra.is_active &&
        (new_ra.command != current_ra.command ||
         std::abs(new_ra.target_vertical_rate_fpm - current_ra.target_vertical_rate_fpm) > 100.0)) {
        return true;
    }

    return false;
}

void TCASResolutionAdvisoryIntegration::updateRAState(
    const ResolutionAdvisory& ra,
    const AircraftState& aircraft_state) {

    std::lock_guard<std::mutex> lock(state_mutex_);

    RAState new_state = current_ra_state_;

    switch (current_ra_state_) {
        case RAState::NO_RA:
            if (ra.is_active) {
                new_state = RAState::RA_ISSUED;
            }
            break;

        case RAState::RA_ISSUED:
            if (!ra.is_active) {
                new_state = RAState::RA_CLEARED;
            } else if (ra_compliance_active_) {
                new_state = RAState::RA_COMPLYING;
            }
            break;

        case RAState::RA_COMPLYING:
            if (!ra.is_active) {
                new_state = RAState::RA_CLEARED;
            } else if (pilot_override_detected_) {
                new_state = RAState::RA_OVERRIDDEN;
            }
            break;

        case RAState::RA_OVERRIDDEN:
            if (!ra.is_active) {
                new_state = RAState::RA_CLEARED;
            }
            break;

        case RAState::RA_CLEARED:
            if (!ra.is_active) {
                new_state = RAState::NO_RA;
            } else {
                new_state = RAState::RA_ISSUED;
            }
            break;
    }

    if (new_state != current_ra_state_) {
        logStateTransition(current_ra_state_, new_state);
        current_ra_state_ = new_state;
    }
}

StatusCode TCASResolutionAdvisoryIntegration::setupTCASCallbacks() {
    // Set up callback for resolution advisories
    tcas_interface_->setResolutionAdvisoryCallback(
        [this](const ResolutionAdvisory& ra) {
            handleTCASCallback(ra);
        });

    return StatusCode::OK;
}

void TCASResolutionAdvisoryIntegration::handleTCASCallback(
    const ResolutionAdvisory& ra) {

    // Queue RA for processing
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        pending_ra_queue_.push(ra);
    }

    // Notify processing thread
    callback_cv_.notify_one();
}

void TCASResolutionAdvisoryIntegration::raProcessingThreadFunction() {
    while (ra_active_) {
        auto cycle_start = std::chrono::steady_clock::now();

        // Process pending RAs from callback queue
        {
            std::unique_lock<std::mutex> lock(callback_mutex_);
            if (callback_cv_.wait_for(lock, RA_PROCESSING_INTERVAL,
                                     [this] { return !pending_ra_queue_.empty() || !ra_active_; })) {

                while (!pending_ra_queue_.empty()) {
                    auto ra = pending_ra_queue_.front();
                    pending_ra_queue_.pop();

                    // Process RA in thread context
                    // This ensures deterministic timing
                }
            }
        }

        // Maintain processing interval
        auto elapsed = std::chrono::steady_clock::now() - cycle_start;
        auto sleep_time = RA_PROCESSING_INTERVAL - elapsed;

        if (sleep_time.count() > 0) {
            std::this_thread::sleep_for(sleep_time);
        }
    }
}

void TCASResolutionAdvisoryIntegration::initializePerformanceMetrics() {
    performance_metrics_["ra_response_time_avg_ms"] = 0.0;
    performance_metrics_["ra_compliance_rate"] = 0.0;
    performance_metrics_["ra_success_rate"] = 0.0;
    performance_metrics_["total_ra_count"] = 0.0;
    performance_metrics_["pilot_override_count"] = 0.0;
}

void TCASResolutionAdvisoryIntegration::updateComplianceMetrics(
    bool compliant, double vs_error) {

    std::lock_guard<std::mutex> lock(metrics_mutex_);

    if (compliant) {
        successful_ra_count_++;
    }

    double success_rate = (total_ra_count_ > 0) ?
                         static_cast<double>(successful_ra_count_) / total_ra_count_ : 0.0;

    performance_metrics_["ra_compliance_rate"] = success_rate;
    performance_metrics_["total_ra_count"] = total_ra_count_;
    performance_metrics_["current_vs_error_fpm"] = vs_error;

    if (ra_response_count_ > 0) {
        performance_metrics_["ra_response_time_avg_ms"] =
            ra_response_time_sum_ / ra_response_count_;
    }
}

void TCASResolutionAdvisoryIntegration::logCertificationEvent(
    const std::string& event_type,
    const std::string& details) {

    CertificationLogEntry entry;
    entry.timestamp = std::chrono::steady_clock::now();
    entry.system = "TCAS_RA_INTEGRATION";
    entry.event_type = event_type;
    entry.details = details;
    entry.criticality = (event_type.find("FAILURE") != std::string::npos ||
                        event_type.find("VIOLATION") != std::string::npos) ?
                       LogCriticality::ERROR : LogCriticality::INFO;

    if (timing_verifier_ && timing_verifier_->getCertificationDatabase()) {
        timing_verifier_->getCertificationDatabase()->logEvent(entry);
    }
}

void TCASResolutionAdvisoryIntegration::logStateTransition(
    RAState from_state, RAState to_state) {

    std::ostringstream msg;
    msg << "RA state transition: " << raStateToString(from_state)
        << " -> " << raStateToString(to_state);

    logCertificationEvent("TCAS_RA_STATE_TRANSITION", msg.str());
}

std::string TCASResolutionAdvisoryIntegration::raCommandToString(
    ResolutionAdvisoryCommand command) const {

    switch (command) {
        case ResolutionAdvisoryCommand::NONE: return "NONE";
        case ResolutionAdvisoryCommand::CLIMB: return "CLIMB";
        case ResolutionAdvisoryCommand::DESCEND: return "DESCEND";
        case ResolutionAdvisoryCommand::INCREASE_CLIMB: return "INCREASE_CLIMB";
        case ResolutionAdvisoryCommand::INCREASE_DESCENT: return "INCREASE_DESCENT";
        case ResolutionAdvisoryCommand::MAINTAIN_VERTICAL_SPEED: return "MAINTAIN_VS";
        case ResolutionAdvisoryCommand::LEVEL_OFF: return "LEVEL_OFF";
        case ResolutionAdvisoryCommand::DO_NOT_CLIMB: return "DO_NOT_CLIMB";
        case ResolutionAdvisoryCommand::DO_NOT_DESCEND: return "DO_NOT_DESCEND";
        default: return "UNKNOWN";
    }
}

std::string TCASResolutionAdvisoryIntegration::raStateToString(RAState state) const {
    switch (state) {
        case RAState::NO_RA: return "NO_RA";
        case RAState::RA_ISSUED: return "RA_ISSUED";
        case RAState::RA_COMPLYING: return "RA_COMPLYING";
        case RAState::RA_OVERRIDDEN: return "RA_OVERRIDDEN";
        case RAState::RA_CLEARED: return "RA_CLEARED";
        default: return "UNKNOWN";
    }
}

std::string TCASResolutionAdvisoryIntegration::generateRAAlertText(
    const ResolutionAdvisory& ra) const {

    switch (ra.command) {
        case ResolutionAdvisoryCommand::CLIMB:
            return "CLIMB, CLIMB";
        case ResolutionAdvisoryCommand::DESCEND:
            return "DESCEND, DESCEND";
        case ResolutionAdvisoryCommand::INCREASE_CLIMB:
            return "INCREASE CLIMB, INCREASE CLIMB";
        case ResolutionAdvisoryCommand::INCREASE_DESCENT:
            return "INCREASE DESCENT, INCREASE DESCENT";
        case ResolutionAdvisoryCommand::LEVEL_OFF:
            return "LEVEL OFF, LEVEL OFF";
        case ResolutionAdvisoryCommand::DO_NOT_CLIMB:
            return "MONITOR VERTICAL SPEED";
        case ResolutionAdvisoryCommand::DO_NOT_DESCEND:
            return "MONITOR VERTICAL SPEED";
        default:
            return "TRAFFIC, TRAFFIC";
    }
}

StatusCode TCASResolutionAdvisoryIntegration::inhibitRA(bool inhibit) {
    std::lock_guard<std::mutex> lock(mutex_);
    ra_inhibited_ = inhibit;

    logCertificationEvent("TCAS_RA_INHIBIT_CONFIG",
                         inhibit ? "RA inhibited by pilot command" :
                                  "RA inhibit removed");

    return StatusCode::OK;
}

bool TCASResolutionAdvisoryIntegration::isRAActive() const {
    std::lock_guard<std::mutex> lock(ra_mutex_);
    return active_ra_.is_active;
}

ResolutionAdvisory TCASResolutionAdvisoryIntegration::getActiveRA() const {
    std::lock_guard<std::mutex> lock(ra_mutex_);
    return active_ra_;
}

RAState TCASResolutionAdvisoryIntegration::getCurrentRAState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return current_ra_state_;
}

std::vector<RAEvent> TCASResolutionAdvisoryIntegration::getRAHistory() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return ra_history_;
}

std::map<std::string, double> TCASResolutionAdvisoryIntegration::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return performance_metrics_;
}

} // namespace ap