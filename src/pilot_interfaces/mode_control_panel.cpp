#include "mode_control_panel.h"
#include <chrono>
#include <algorithm>
#include <cmath>

namespace pilot_interfaces {

ModeControlPanel::ModeControlPanel() {
    // Initialize button states
    for (int i = static_cast<int>(MCPButton::CMD_A); 
         i <= static_cast<int>(MCPButton::FD_B); ++i) {
        button_states_[static_cast<MCPButton>(i)] = ButtonState{};
    }
    
    // Initialize knob states
    for (int i = static_cast<int>(MCPKnob::HDG); 
         i <= static_cast<int>(MCPKnob::CRS_B); ++i) {
        knob_states_[static_cast<MCPKnob>(i)] = KnobState{};
    }
}

void ModeControlPanel::initialize(AutopilotFlightDirector* afd,
                                 ModeAnnunciationManager* annunciator) {
    afd_ = afd;
    annunciator_ = annunciator;
    
    // Sync initial state with autopilot
    syncWithAutopilot();
}

void ModeControlPanel::onButtonPress(MCPButton button) {
    uint32_t current_time_ms = getCurrentTimeMs();
    ButtonState& btn_state = button_states_[button];

    // Update fault handler with button state
    if (fault_handler_) {
        auto now = std::chrono::steady_clock::now();
        fault_handler_->updateButtonState(static_cast<uint8_t>(button), true, now);

        // Check if button is operational before processing
        if (!fault_handler_->isButtonOperational(static_cast<uint8_t>(button))) {
            // Button has hardware fault, log but do not process
            return;
        }
    }

    // Debounce check
    if (current_time_ms - btn_state.release_time_ms < DEBOUNCE_TIME_MS) {
        return;
    }

    btn_state.pressed = true;
    btn_state.press_time_ms = current_time_ms;
    
    // Handle button press
    switch (button) {
        case MCPButton::CMD_A:
            handleAutopilotEngage(true);
            break;
        case MCPButton::CMD_B:
            handleAutopilotEngage(false);
            break;
        case MCPButton::AP_DISENGAGE:
            handleAutopilotDisengage();
            break;
        case MCPButton::FD_A:
            handleFlightDirectorToggle(true);
            break;
        case MCPButton::FD_B:
            handleFlightDirectorToggle(false);
            break;
        case MCPButton::TO_GA:
            handleTOGA();
            break;
        case MCPButton::SPD:
        case MCPButton::IAS:
        case MCPButton::MACH:
            handleSpeedModeChange();
            break;
        default:
            handleModeSelection(button);
            break;
    }
}

void ModeControlPanel::onButtonRelease(MCPButton button) {
    uint32_t current_time_ms = getCurrentTimeMs();
    ButtonState& btn_state = button_states_[button];

    // Update fault handler with button state
    if (fault_handler_) {
        auto now = std::chrono::steady_clock::now();
        fault_handler_->updateButtonState(static_cast<uint8_t>(button), false, now);
    }

    btn_state.pressed = false;
    btn_state.release_time_ms = current_time_ms;
}

void ModeControlPanel::onKnobTurn(MCPKnob knob, int16_t delta) {
    uint32_t current_time_ms = getCurrentTimeMs();
    KnobState& knob_state = knob_states_[knob];
    
    // Calculate acceleration based on turn rate
    if (current_time_ms - knob_state.last_turn_time_ms < 100) {
        knob_state.acceleration_factor = std::min(5.0f, 
            knob_state.acceleration_factor * 1.2f);
    } else {
        knob_state.acceleration_factor = 1.0f;
    }
    
    knob_state.last_turn_time_ms = current_time_ms;
    int16_t accelerated_delta = static_cast<int16_t>(
        delta * knob_state.acceleration_factor);
    
    switch (knob) {
        case MCPKnob::HDG:
            handleHeadingChange(accelerated_delta);
            break;
        case MCPKnob::ALT:
            handleAltitudeChange(accelerated_delta);
            break;
        case MCPKnob::V_S:
            handleVerticalSpeedChange(accelerated_delta);
            break;
        case MCPKnob::SPD:
            handleSpeedChange(accelerated_delta);
            break;
        case MCPKnob::CRS_A:
            handleCourseChange(accelerated_delta, true);
            break;
        case MCPKnob::CRS_B:
            handleCourseChange(accelerated_delta, false);
            break;
    }
    
    notifyStateChange();
}

void ModeControlPanel::onKnobPush(MCPKnob knob) {
    // Knob push typically synchronizes selected value with current value
    if (!afd_) return;
    
    switch (knob) {
        case MCPKnob::HDG:
            state_.selected_heading = static_cast<uint16_t>(
                afd_->getCurrentState().heading);
            break;
        case MCPKnob::ALT:
            state_.selected_altitude = static_cast<uint32_t>(
                afd_->getCurrentState().altitude);
            break;
        case MCPKnob::SPD:
            state_.selected_speed = static_cast<uint16_t>(
                afd_->getCurrentState().speed);
            break;
        default:
            break;
    }
    
    notifyStateChange();
}

void ModeControlPanel::onKnobPull(MCPKnob knob) {
    // Knob pull typically enables the associated mode
    switch (knob) {
        case MCPKnob::HDG:
            onButtonPress(MCPButton::HDG_SEL);
            break;
        case MCPKnob::ALT:
            onButtonPress(MCPButton::ALT_SEL);
            break;
        case MCPKnob::V_S:
            onButtonPress(MCPButton::V_S);
            break;
        case MCPKnob::SPD:
            onButtonPress(MCPButton::SPD);
            break;
        default:
            break;
    }
}

void ModeControlPanel::setSelectedHeading(uint16_t heading) {
    state_.selected_heading = constrainHeading(heading);
    notifyStateChange();
}

void ModeControlPanel::setSelectedAltitude(uint32_t altitude) {
    state_.selected_altitude = constrainAltitude(altitude);
    notifyStateChange();
}

void ModeControlPanel::setSelectedVerticalSpeed(int16_t vs) {
    state_.selected_vertical_speed = constrainVerticalSpeed(vs);
    notifyStateChange();
}

void ModeControlPanel::setSelectedSpeed(uint16_t speed, bool is_mach) {
    state_.selected_speed = constrainSpeed(speed, is_mach);
    state_.speed_is_mach = is_mach;
    notifyStateChange();
}

void ModeControlPanel::setSelectedCourse(uint16_t course, bool is_captain) {
    course = constrainHeading(course);
    if (is_captain) {
        state_.selected_course_a = course;
    } else {
        state_.selected_course_b = course;
    }
    notifyStateChange();
}

void ModeControlPanel::update(double dt) {
    uint32_t start_time = getCurrentTimeMs();

    // Update fault handler
    if (fault_handler_) {
        fault_handler_->update(dt);

        // Check if MCP is still operational
        if (!fault_handler_->isMCPOperational()) {
            // MCP has critical fault, do not process inputs
            // Sync state only for display purposes
            syncWithAutopilot();
            last_update_time_ms_ = getCurrentTimeMs() - start_time;
            return;
        }
    }

    // Process any pending mode changes
    if (state_.mode_change_requested && afd_) {
        afd_->selectMode(state_.requested_mode);
        state_.mode_change_requested = false;

        // Update annunciator
        if (annunciator_) {
            const auto& autopilot_state = afd_->getCurrentState();
            annunciator_->requestModeAnnunciation(
                state_.requested_mode,
                autopilot_state.current_mode == state_.requested_mode,
                false,
                AnnunciationPriority::STATUS);
        }
    }

    // Sync state with autopilot
    syncWithAutopilot();

    // Update timing compliance
    last_update_time_ms_ = getCurrentTimeMs() - start_time;
}

void ModeControlPanel::registerStateChangeCallback(StateChangeCallback callback) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    state_callbacks_.push_back(callback);
}

bool ModeControlPanel::isUpdateTimeCompliant() const {
    return last_update_time_ms_ <= MAX_UPDATE_TIME_MS;
}

AutopilotMode ModeControlPanel::mapButtonToMode(MCPButton button) const {
    switch (button) {
        case MCPButton::HDG_SEL:
        case MCPButton::HDG_HOLD:
            return AutopilotMode::HEADING_HOLD;
        case MCPButton::NAV:
            return AutopilotMode::NAVIGATION;
        case MCPButton::LNAV:
            return AutopilotMode::LNAV;
        case MCPButton::LOC:
        case MCPButton::APP:
            return AutopilotMode::APPROACH;
        case MCPButton::ALT_HOLD:
        case MCPButton::ALT_SEL:
            return AutopilotMode::ALTITUDE_HOLD;
        case MCPButton::V_S:
            return AutopilotMode::VERTICAL_SPEED;
        case MCPButton::FLC:
            return AutopilotMode::FLIGHT_LEVEL_CHANGE;
        case MCPButton::VNAV:
            return AutopilotMode::VNAV;
        case MCPButton::TO_GA:
            return AutopilotMode::GO_AROUND;
        default:
            return AutopilotMode::NONE;
    }
}

bool ModeControlPanel::isLateralMode(MCPButton button) const {
    switch (button) {
        case MCPButton::HDG_SEL:
        case MCPButton::HDG_HOLD:
        case MCPButton::NAV:
        case MCPButton::LNAV:
        case MCPButton::LOC:
        case MCPButton::APP:
            return true;
        default:
            return false;
    }
}

bool ModeControlPanel::isVerticalMode(MCPButton button) const {
    switch (button) {
        case MCPButton::ALT_HOLD:
        case MCPButton::ALT_SEL:
        case MCPButton::V_S:
        case MCPButton::FLC:
        case MCPButton::VNAV:
        case MCPButton::GS:
            return true;
        default:
            return false;
    }
}

void ModeControlPanel::handleAutopilotEngage(bool is_captain) {
    if (!afd_) return;

    AutopilotMode mode = afd_->getActiveMode();
    if (mode == AutopilotMode::NONE) {
        mode = state_.lateral_mode != AutopilotMode::NONE
            ? state_.lateral_mode
            : state_.vertical_mode;
        if (mode == AutopilotMode::NONE ||
            afd_->engageMode(mode) != ap::StatusCode::OK) {
            return;
        }
    }

    if (is_captain) {
        state_.cmd_a_engaged = true;
        state_.cmd_b_engaged = false;
    } else {
        state_.cmd_a_engaged = false;
        state_.cmd_b_engaged = true;
    }
    
    if (annunciator_) {
        annunciator_->requestModeAnnunciation(
            mode, true, false, AnnunciationPriority::STATUS);
    }
}

void ModeControlPanel::handleAutopilotDisengage() {
    if (!afd_) return;

    const AutopilotMode previous_mode = afd_->getActiveMode();
    if (afd_->disengage() != ap::StatusCode::OK) {
        return;
    }

    state_.cmd_a_engaged = false;
    state_.cmd_b_engaged = false;

    if (annunciator_ && previous_mode != AutopilotMode::NONE) {
        annunciator_->requestModeAnnunciation(
            previous_mode, false, false, AnnunciationPriority::WARNING);
    }
}

void ModeControlPanel::handleFlightDirectorToggle(bool is_captain) {
    if (is_captain) {
        state_.fd_a_active = !state_.fd_a_active;
    } else {
        state_.fd_b_active = !state_.fd_b_active;
    }
    
    // Flight director logic would be implemented here
    notifyStateChange();
}

void ModeControlPanel::handleModeSelection(MCPButton button) {
    AutopilotMode mode = mapButtonToMode(button);
    if (mode == AutopilotMode::NONE) return;
    
    // Update state based on mode type
    if (isLateralMode(button)) {
        state_.lateral_mode = mode;
    } else if (isVerticalMode(button)) {
        state_.vertical_mode = mode;
    }
    
    // Special handling for approach mode
    if (button == MCPButton::APP) {
        state_.approach_armed = true;
    }
    
    // Request mode change
    state_.requested_mode = mode;
    state_.mode_change_requested = true;
}

void ModeControlPanel::handleSpeedModeChange() {
    state_.speed_is_mach = !state_.speed_is_mach;
    
    // Convert speed value between IAS and Mach
    if (state_.speed_is_mach && state_.selected_speed > MAX_MACH) {
        state_.selected_speed = 250; // Default Mach 0.25
    } else if (!state_.speed_is_mach && state_.selected_speed < MIN_IAS) {
        state_.selected_speed = 250; // Default 250 knots
    }
    
    notifyStateChange();
}

void ModeControlPanel::handleTOGA() {
    if (!afd_) return;
    
    // TOGA overrides all other modes
    state_.requested_mode = AutopilotMode::GO_AROUND;
    state_.mode_change_requested = true;
    
    // Set appropriate targets
    state_.selected_speed = state_.speed_is_mach ? 350 : 250; // Mach 0.35 or 250 kts
    state_.selected_vertical_speed = 2000; // 2000 fpm climb
    
}

void ModeControlPanel::handleHeadingChange(int16_t delta) {
    int32_t new_heading = state_.selected_heading + delta;
    state_.selected_heading = constrainHeading(new_heading);
}

void ModeControlPanel::handleAltitudeChange(int16_t delta) {
    // Altitude changes in 100 ft increments
    int32_t increment = delta * 100;
    int32_t new_altitude = state_.selected_altitude + increment;
    state_.selected_altitude = constrainAltitude(new_altitude);
}

void ModeControlPanel::handleVerticalSpeedChange(int16_t delta) {
    // VS changes in 100 fpm increments
    int32_t increment = delta * 100;
    int32_t new_vs = state_.selected_vertical_speed + increment;
    state_.selected_vertical_speed = constrainVerticalSpeed(new_vs);
}

void ModeControlPanel::handleSpeedChange(int16_t delta) {
    if (state_.speed_is_mach) {
        // Mach changes in 0.01 increments
        int32_t increment = delta * 10;
        int32_t new_speed = state_.selected_speed + increment;
        state_.selected_speed = constrainSpeed(new_speed, true);
    } else {
        // IAS changes in 1 knot increments
        int32_t new_speed = state_.selected_speed + delta;
        state_.selected_speed = constrainSpeed(new_speed, false);
    }
}

void ModeControlPanel::handleCourseChange(int16_t delta, bool is_captain) {
    if (is_captain) {
        int32_t new_course = state_.selected_course_a + delta;
        state_.selected_course_a = constrainHeading(new_course);
    } else {
        int32_t new_course = state_.selected_course_b + delta;
        state_.selected_course_b = constrainHeading(new_course);
    }
}

void ModeControlPanel::syncWithAutopilot() {
    if (!afd_) return;
    
    const AutopilotState& ap_state = afd_->getCurrentState();
    
    // Sync engagement state
    if (!state_.cmd_a_engaged && !state_.cmd_b_engaged) {
        // If MCP shows disengaged but autopilot is engaged, sync it
        if (ap_state.engaged) {
            state_.cmd_a_engaged = true;
        }
    }
    
    // Sync active modes
    state_.lateral_mode = ap_state.current_mode;
    state_.vertical_mode = ap_state.current_mode;
}

void ModeControlPanel::notifyStateChange() {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    for (const auto& callback : state_callbacks_) {
        callback(state_);
    }
}

uint16_t ModeControlPanel::constrainHeading(int32_t heading) const {
    while (heading < 0) heading += 360;
    while (heading >= 360) heading -= 360;
    return static_cast<uint16_t>(heading);
}

uint32_t ModeControlPanel::constrainAltitude(int32_t altitude) const {
    return static_cast<uint32_t>(
        std::max(static_cast<int32_t>(MIN_ALTITUDE),
                std::min(static_cast<int32_t>(MAX_ALTITUDE), altitude))
    );
}

int16_t ModeControlPanel::constrainVerticalSpeed(int32_t vs) const {
    return static_cast<int16_t>(
        std::max(static_cast<int32_t>(MIN_VERTICAL_SPEED),
                std::min(static_cast<int32_t>(MAX_VERTICAL_SPEED), vs))
    );
}

uint16_t ModeControlPanel::constrainSpeed(int32_t speed, bool is_mach) const {
    if (is_mach) {
        return static_cast<uint16_t>(
            std::max(static_cast<int32_t>(MIN_MACH),
                    std::min(static_cast<int32_t>(MAX_MACH), speed))
        );
    } else {
        return static_cast<uint16_t>(
            std::max(static_cast<int32_t>(MIN_IAS),
                    std::min(static_cast<int32_t>(MAX_IAS), speed))
        );
    }
}

uint32_t ModeControlPanel::getCurrentTimeMs() const {
    using namespace std::chrono;
    return static_cast<uint32_t>(
        duration_cast<milliseconds>(
            steady_clock::now().time_since_epoch()
        ).count()
    );
}

// =========================================================================
// MCP Hardware Fault Handling Implementation
// =========================================================================

ap::StatusCode ModeControlPanel::initializeFaultHandler() {
    fault_handler_ = std::make_unique<MCPFaultHandler>();
    return fault_handler_->initialize();
}

ap::StatusCode ModeControlPanel::initializeFaultHandler(const MCPFaultHandlerConfig& config) {
    fault_handler_ = std::make_unique<MCPFaultHandler>(config);
    return fault_handler_->initialize();
}

ap::StatusCode ModeControlPanel::executePowerOnSelfTest() {
    if (!fault_handler_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }
    return fault_handler_->executePowerOnSelfTest();
}

ap::StatusCode ModeControlPanel::startContinuousBIT() {
    if (!fault_handler_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }
    return fault_handler_->startContinuousBIT();
}

void ModeControlPanel::stopContinuousBIT() {
    if (fault_handler_) {
        fault_handler_->stopContinuousBIT();
    }
}

bool ModeControlPanel::isMCPOperational() const {
    if (!fault_handler_) {
        return true; // Assume operational if no fault handler
    }
    return fault_handler_->isMCPOperational();
}

bool ModeControlPanel::isMCPDegraded() const {
    if (!fault_handler_) {
        return false;
    }
    return fault_handler_->isMCPDegraded();
}

MCPHardwareFaultStatus ModeControlPanel::getMCPFaultStatus() const {
    if (!fault_handler_) {
        return MCPHardwareFaultStatus{};
    }
    return fault_handler_->getFaultStatus();
}

void ModeControlPanel::registerFaultCallback(MCPFaultHandler::FaultCallback callback) {
    if (fault_handler_) {
        fault_handler_->registerFaultCallback(callback);
    }
}

std::vector<uint8_t> ModeControlPanel::checkForStuckButtons() {
    if (!fault_handler_) {
        return {};
    }
    return fault_handler_->checkForStuckButtons();
}

void ModeControlPanel::updatePowerMeasurements(double supply_voltage_v, double total_current_ma) {
    if (fault_handler_) {
        fault_handler_->updatePowerMeasurements(supply_voltage_v, total_current_ma);
    }
}

bool ModeControlPanel::processMCPMessage(const uint8_t* message_data, size_t length, uint32_t crc) {
    if (!fault_handler_) {
        return true; // Pass through if no fault handler
    }
    return fault_handler_->processReceivedMessage(message_data, length, crc);
}

std::string ModeControlPanel::generateMCPBITReport() const {
    if (!fault_handler_) {
        return "MCP Fault Handler not initialized";
    }
    return fault_handler_->generateBITReport();
}

std::string ModeControlPanel::generateMCPFaultReport() const {
    if (!fault_handler_) {
        return "MCP Fault Handler not initialized";
    }
    return fault_handler_->generateFaultReport();
}

std::map<std::string, double> ModeControlPanel::getMCPHealthMetrics() const {
    if (!fault_handler_) {
        return {};
    }
    return fault_handler_->getHealthMetrics();
}

// =========================================================================
// MCP Button Lamp Illumination Implementation
// =========================================================================

ap::StatusCode ModeControlPanel::initializeLampDriver() {
    lamp_driver_ = std::make_unique<MCPLampDriver>();
    ap::StatusCode result = lamp_driver_->initialize();
    if (result != ap::StatusCode::SUCCESS) {
        lamp_driver_.reset();
        return result;
    }

    lamp_controller_ = std::make_unique<MCPLampController>();
    result = lamp_controller_->initialize(lamp_driver_.get());
    if (result != ap::StatusCode::SUCCESS) {
        lamp_controller_.reset();
        lamp_driver_.reset();
        return result;
    }

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ModeControlPanel::initializeLampDriver(const MCPLampDriverConfig& config) {
    lamp_driver_ = std::make_unique<MCPLampDriver>(config);
    ap::StatusCode result = lamp_driver_->initialize();
    if (result != ap::StatusCode::SUCCESS) {
        lamp_driver_.reset();
        return result;
    }

    lamp_controller_ = std::make_unique<MCPLampController>();
    result = lamp_controller_->initialize(lamp_driver_.get());
    if (result != ap::StatusCode::SUCCESS) {
        lamp_controller_.reset();
        lamp_driver_.reset();
        return result;
    }

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ModeControlPanel::updateButtonIllumination() {
    if (!lamp_controller_ || !afd_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    // Get current autopilot state and update lamp illumination
    const AutopilotState& ap_state = afd_->getCurrentState();
    return lamp_controller_->updateFromAutopilotState(ap_state);
}

ap::StatusCode ModeControlPanel::setButtonLampState(MCPButton button, LampState state,
                                                     LampColor color) {
    if (!lamp_driver_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    return lamp_driver_->setLampState(button, state, color);
}

MCPButtonLampState ModeControlPanel::getButtonLampState(MCPButton button) const {
    if (!lamp_driver_) {
        return MCPButtonLampState{};
    }

    return lamp_driver_->getLampState(button);
}

ap::StatusCode ModeControlPanel::startLampTest() {
    if (!lamp_driver_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    return lamp_driver_->startLampTest();
}

ap::StatusCode ModeControlPanel::stopLampTest() {
    if (!lamp_driver_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    return lamp_driver_->stopLampTest();
}

bool ModeControlPanel::isLampTestActive() const {
    if (!lamp_driver_) {
        return false;
    }

    return lamp_driver_->isLampTestActive();
}

std::map<MCPButton, bool> ModeControlPanel::getLampTestResults() const {
    if (!lamp_driver_) {
        return {};
    }

    return lamp_driver_->getLampTestResults();
}

ap::StatusCode ModeControlPanel::syncLampsWithAnnunciations() {
    if (!lamp_controller_ || !annunciator_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    // Get active annunciations and sync lamp states
    std::vector<ModeAnnunciation> active_annunciations = annunciator_->getActiveAnnunciations();
    return lamp_controller_->syncWithAnnunciations(active_annunciations);
}

std::string ModeControlPanel::generateLampDriverReport() const {
    if (!lamp_driver_) {
        return "MCP Lamp Driver not initialized";
    }

    return lamp_driver_->generateComplianceReport();
}

std::map<std::string, double> ModeControlPanel::getLampTimingStatistics() const {
    std::map<std::string, double> stats;

    if (lamp_controller_) {
        stats = lamp_controller_->getTimingStatistics();
    }

    if (lamp_driver_) {
        const MCPLampDriverMetrics& metrics = lamp_driver_->getMetrics();
        stats["lamp_total_updates"] = static_cast<double>(metrics.total_updates.load());
        stats["lamp_successful_updates"] = static_cast<double>(metrics.successful_updates.load());
        stats["lamp_failed_updates"] = static_cast<double>(metrics.failed_updates.load());
        stats["lamp_avg_update_time_us"] = metrics.avg_update_time_us.load();
        stats["lamp_max_update_time_us"] = metrics.max_update_time_us.load();
        stats["lamp_timing_compliance_rate"] = metrics.timing_compliance_rate.load();
        stats["lamp_flash_cycles"] = static_cast<double>(metrics.flash_cycles.load());
        stats["lamp_test_count"] = static_cast<double>(metrics.lamp_test_count.load());
    }

    return stats;
}

bool ModeControlPanel::isLampTimingCompliant() const {
    if (!lamp_driver_) {
        return true;  // No driver means no violations
    }

    return lamp_driver_->isTimingCompliant();
}

} // namespace pilot_interfaces
