#include "mode_control_panel.h"
#include <chrono>
#include <algorithm>
#include <cmath>
#include <tuple>

namespace pilot_interfaces {
namespace {
constexpr uint8_t ALTITUDE_TARGET = 1U;
constexpr uint8_t HEADING_TARGET = 2U;
constexpr uint8_t VERTICAL_SPEED_TARGET = 4U;
constexpr uint8_t SPEED_TARGET = 8U;

auto captureDisplayedStatus(const MCPState& state) {
    return std::make_tuple(
        state.lateral_mode.load(), state.vertical_mode.load(),
        state.approach_armed.load(), state.mode_status_valid.load(),
        state.autopilot_engaged.load(), state.flight_director_active.load(),
        state.cmd_a_engaged.load(), state.cmd_b_engaged.load(),
        state.fd_a_active.load(), state.fd_b_active.load(), state.at_active.load());
}

}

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
    const int button_id = static_cast<int>(button);
    if (button_id < static_cast<int>(MCPButton::CMD_A) ||
        button_id > static_cast<int>(MCPButton::FD_B)) {
        return;
    }

    uint32_t current_time_ms = getCurrentTimeMs();
    ButtonState& btn_state = button_states_[button];

    if (btn_state.pressed) {
        return;
    }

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

    notifyStateChange();
}

void ModeControlPanel::onButtonRelease(MCPButton button) {
    const int button_id = static_cast<int>(button);
    if (button_id < static_cast<int>(MCPButton::CMD_A) ||
        button_id > static_cast<int>(MCPButton::FD_B)) {
        return;
    }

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
    const int knob_id = static_cast<int>(knob);
    if (knob_id < static_cast<int>(MCPKnob::HDG) ||
        knob_id > static_cast<int>(MCPKnob::CRS_B)) {
        return;
    }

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
            if (afd_) {
                afd_->setModeTarget(AutopilotMode::HEADING_HOLD,
                                    state_.selected_heading.load());
            }
            break;
        case MCPKnob::ALT:
            handleAltitudeChange(accelerated_delta);
            if (afd_) {
                afd_->setModeTarget(AutopilotMode::ALTITUDE_HOLD,
                                    state_.selected_altitude.load());
            }
            break;
        case MCPKnob::V_S:
            handleVerticalSpeedChange(accelerated_delta);
            if (afd_) {
                afd_->setModeTarget(AutopilotMode::VERTICAL_SPEED,
                                    state_.selected_vertical_speed.load());
            }
            break;
        case MCPKnob::SPD:
            handleSpeedChange(accelerated_delta);
            if (afd_) {
                afd_->setModeTarget(AutopilotMode::SPEED,
                                    state_.selected_speed.load());
            }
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

    const int knob_id = static_cast<int>(knob);
    if (knob_id < static_cast<int>(MCPKnob::HDG) ||
        knob_id > static_cast<int>(MCPKnob::CRS_B)) {
        return;
    }
    
    switch (knob) {
        case MCPKnob::HDG:
            state_.selected_heading = static_cast<uint16_t>(
                afd_->getCurrentState().heading);
            break;
        case MCPKnob::ALT:
            state_.selected_altitude = static_cast<uint32_t>(
                afd_->getCurrentState().altitude);
            break;
        case MCPKnob::V_S:
            state_.selected_vertical_speed = static_cast<int16_t>(
                afd_->getCurrentState().vertical_speed);
            break;
        case MCPKnob::SPD:
            state_.selected_speed = static_cast<uint16_t>(
                afd_->getCurrentState().speed);
            break;
        default:
            break;
    }

    switch (knob) {
        case MCPKnob::HDG:
            afd_->setModeTarget(AutopilotMode::HEADING_HOLD,
                                state_.selected_heading.load());
            break;
        case MCPKnob::ALT:
            afd_->setModeTarget(AutopilotMode::ALTITUDE_HOLD,
                                state_.selected_altitude.load());
            break;
        case MCPKnob::V_S:
            afd_->setModeTarget(AutopilotMode::VERTICAL_SPEED,
                                state_.selected_vertical_speed.load());
            break;
        case MCPKnob::SPD:
            afd_->setModeTarget(AutopilotMode::SPEED,
                                state_.selected_speed.load());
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
            onButtonRelease(MCPButton::HDG_SEL);
            break;
        case MCPKnob::ALT:
            onButtonPress(MCPButton::ALT_SEL);
            onButtonRelease(MCPButton::ALT_SEL);
            break;
        case MCPKnob::V_S:
            onButtonPress(MCPButton::V_S);
            onButtonRelease(MCPButton::V_S);
            break;
        case MCPKnob::SPD:
            onButtonPress(MCPButton::SPD);
            onButtonRelease(MCPButton::SPD);
            break;
        default:
            break;
    }
}

void ModeControlPanel::setSelectedHeading(uint16_t heading) {
    state_.selected_heading = constrainHeading(heading);
    if (afd_) {
        afd_->setModeTarget(AutopilotMode::HEADING_HOLD,
                            state_.selected_heading.load());
    }
    notifyStateChange();
}

void ModeControlPanel::setSelectedAltitude(uint32_t altitude) {
    state_.selected_altitude = constrainAltitude(altitude);
    if (afd_) {
        afd_->setModeTarget(AutopilotMode::ALTITUDE_HOLD,
                            state_.selected_altitude.load());
    }
    notifyStateChange();
}

void ModeControlPanel::setSelectedVerticalSpeed(int16_t vs) {
    state_.selected_vertical_speed = constrainVerticalSpeed(vs);
    if (afd_) {
        afd_->setModeTarget(AutopilotMode::VERTICAL_SPEED,
                            state_.selected_vertical_speed.load());
    }
    notifyStateChange();
}

void ModeControlPanel::setSelectedSpeed(uint16_t speed, bool is_mach) {
    state_.selected_speed = constrainSpeed(speed, is_mach);
    state_.speed_is_mach = is_mach;
    if (afd_) {
        afd_->setModeTarget(AutopilotMode::SPEED,
                            state_.selected_speed.load());
    }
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

bool ModeControlPanel::enqueueModeRequest(const MCPModeRequest& request) {
    if (!afd_ || !isMCPOperational() || !validateModeRequest(request)) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mode_request_mutex_);
    const uint32_t current_time_ms = getCurrentTimeMs();

    size_t retained_count = 0;
    for (size_t index = 0; index < pending_mode_request_count_; ++index) {
        if (isModeRequestFresh(pending_mode_requests_[index], current_time_ms)) {
            pending_mode_requests_[retained_count++] = pending_mode_requests_[index];
        }
    }
    pending_mode_request_count_ = retained_count;

    MCPModeRequest accepted_request = request;
    if (accepted_request.timestamp_ms == 0) {
        accepted_request.timestamp_ms = current_time_ms;
    }
    if (!isModeRequestFresh(accepted_request, current_time_ms)) {
        return false;
    }

    if (pending_mode_request_count_ >= MAX_PENDING_MODE_REQUESTS) {
        return false;
    }

    pending_mode_requests_[pending_mode_request_count_++] = accepted_request;
    return true;
}

void ModeControlPanel::update(double dt) {
    if (afd_) {
        const auto cockpit_state = afd_->getCockpitState();
        updateWithCockpitState(dt, &cockpit_state);
        return;
    }
    updateWithCockpitState(dt, nullptr);
}

void ModeControlPanel::update(double dt, const ap::AutopilotState& cockpit_state) {
    updateWithCockpitState(dt, &cockpit_state);
}

void ModeControlPanel::updateWithCockpitState(
    double dt, const ap::AutopilotState* cockpit_state) {
    uint32_t start_time = getCurrentTimeMs();
    if (cockpit_state) {
        updateCockpitState(*cockpit_state);
    }

    // Update fault handler
    if (fault_handler_) {
        fault_handler_->update(dt);

        // Check if MCP is still operational
        if (!fault_handler_->isMCPOperational()) {
            // MCP has critical fault, do not process inputs
            // Sync state only for display purposes
            {
                std::lock_guard<std::mutex> lock(mode_request_mutex_);
                pending_mode_request_count_ = 0;
            }
            state_.mode_change_requested = false;
            last_update_time_ms_ = getCurrentTimeMs() - start_time;
            return;
        }
    }

    if (afd_) {
        struct PendingCandidate {
            MCPModeRequest request;
            uint32_t age_ms;
            size_t arrival_index;
        };

        std::array<PendingCandidate, MAX_PENDING_MODE_REQUESTS> candidates{};
        size_t candidate_count = 0;
        {
            std::lock_guard<std::mutex> lock(mode_request_mutex_);
            const uint32_t current_time_ms = getCurrentTimeMs();
            for (size_t index = 0; index < pending_mode_request_count_; ++index) {
                uint32_t age_ms = 0;
                if (isModeRequestFresh(pending_mode_requests_[index], current_time_ms,
                                       &age_ms)) {
                    candidates[candidate_count++] = {
                        pending_mode_requests_[index], age_ms, index};
                }
            }
            pending_mode_request_count_ = 0;
        }

        std::sort(candidates.begin(), candidates.begin() + candidate_count,
                  [](const PendingCandidate& first, const PendingCandidate& second) {
                      if (first.request.priority != second.request.priority) {
                          return first.request.priority > second.request.priority;
                      }
                      if (first.age_ms != second.age_ms) {
                          return first.age_ms < second.age_ms;
                      }
                      return first.arrival_index > second.arrival_index;
                  });

        // Select each action once. An independent arm request may still run,
        // but it cannot replace a target already chosen by a higher priority request.
        size_t selected_count = 0;
        uint8_t reserved_targets = 0;
        for (size_t index = 0; index < candidate_count; ++index) {
            auto& request = candidates[index].request;
            if (std::any_of(candidates.begin(), candidates.begin() + selected_count,
                            [&](const PendingCandidate& selected) {
                                return modeRequestsConflict(request, selected.request);
                            })) {
                continue;
            }
            if (reserved_targets & ALTITUDE_TARGET) request.target_altitude_ft.reset();
            if (reserved_targets & HEADING_TARGET) request.target_heading_deg.reset();
            if (reserved_targets & VERTICAL_SPEED_TARGET) request.target_vertical_speed_fpm.reset();
            if (reserved_targets & SPEED_TARGET) request.target_speed_kts.reset();
            reserved_targets |= modeRequestTargetMask(request);
            candidates[selected_count++] = candidates[index];
        }

        for (size_t index = 0; index < selected_count; ++index) {
            processQueuedModeRequest(candidates[index].request);
        }
        processPendingButtonModeRequest();
    }

    if (afd_ && !fcc_confirmation_required_) {
        syncWithAutopilot();
    }

    // Update timing compliance
    last_update_time_ms_ = getCurrentTimeMs() - start_time;
}

void ModeControlPanel::registerStateChangeCallback(StateChangeCallback callback) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    state_callbacks_.push_back(callback);
}

bool ModeControlPanel::validateModeRequest(const MCPModeRequest& request) const {
    const int mode_value = static_cast<int>(request.requested_mode);
    if (mode_value < static_cast<int>(AutopilotMode::NONE) ||
        mode_value >= static_cast<int>(AutopilotMode::NUM_MODES)) {
        return false;
    }

    const bool valid_target = request.target_type == MCPModeTargetType::LATERAL ||
                              request.target_type == MCPModeTargetType::VERTICAL ||
                              request.target_type == MCPModeTargetType::BOTH;
    const bool valid_action = request.action == MCPModeAction::ENGAGE ||
                              request.action == MCPModeAction::DISENGAGE ||
                              request.action == MCPModeAction::ARM ||
                              request.action == MCPModeAction::DISARM;
    if (!valid_target || !valid_action) {
        return false;
    }

    if (request.requested_mode == AutopilotMode::NONE &&
        request.action != MCPModeAction::DISENGAGE) {
        return false;
    }

    const bool includes_lateral =
        request.target_type == MCPModeTargetType::LATERAL ||
        request.target_type == MCPModeTargetType::BOTH;
    const bool includes_vertical =
        request.target_type == MCPModeTargetType::VERTICAL ||
        request.target_type == MCPModeTargetType::BOTH;

    return (!request.target_altitude_ft ||
            includes_vertical) &&
           (!request.target_heading_deg ||
            includes_lateral) &&
           (!request.target_vertical_speed_fpm ||
            includes_vertical) &&
           (!request.target_speed_kts ||
            includes_vertical) &&
           (!request.target_altitude_ft ||
            *request.target_altitude_ft <= MAX_ALTITUDE) &&
           (!request.target_heading_deg ||
            *request.target_heading_deg < MAX_HEADING) &&
           (!request.target_vertical_speed_fpm ||
            (*request.target_vertical_speed_fpm >= MIN_VERTICAL_SPEED &&
             *request.target_vertical_speed_fpm <= MAX_VERTICAL_SPEED)) &&
           (!request.target_speed_kts ||
            *request.target_speed_kts <= MAX_IAS);
}

bool ModeControlPanel::isModeRequestFresh(const MCPModeRequest& request,
                                          uint32_t current_time_ms,
                                          uint32_t* age_ms) const {
    const uint32_t elapsed_ms = current_time_ms - request.timestamp_ms;
    if (elapsed_ms > MAX_MODE_REQUEST_AGE_MS) {
        return false;
    }

    if (age_ms) {
        *age_ms = elapsed_ms;
    }
    return true;
}

bool ModeControlPanel::modeRequestsConflict(const MCPModeRequest& first,
                                            const MCPModeRequest& second) const {
    if (first.action == MCPModeAction::DISENGAGE ||
        second.action == MCPModeAction::DISENGAGE) {
        return true;
    }

    const bool first_engages = first.action == MCPModeAction::ENGAGE;
    const bool second_engages = second.action == MCPModeAction::ENGAGE;
    if (first_engages && second_engages) {
        return true;
    }

    const bool first_changes_armed_state =
        first.action == MCPModeAction::ARM || first.action == MCPModeAction::DISARM;
    const bool second_changes_armed_state =
        second.action == MCPModeAction::ARM || second.action == MCPModeAction::DISARM;
    if (first_changes_armed_state && second_changes_armed_state &&
        first.requested_mode == second.requested_mode) {
        return true;
    }

    return false;
}

uint8_t ModeControlPanel::modeRequestTargetMask(const MCPModeRequest& request) const {
    if (request.action != MCPModeAction::ENGAGE &&
        request.action != MCPModeAction::ARM) {
        return 0;
    }

    uint8_t mask = 0;
    if (request.target_altitude_ft) {
        mask |= ALTITUDE_TARGET;
    }
    if (request.target_heading_deg) {
        mask |= HEADING_TARGET;
    }
    if (request.target_vertical_speed_fpm) {
        mask |= VERTICAL_SPEED_TARGET;
    }
    if (request.target_speed_kts) {
        mask |= SPEED_TARGET;
    }

    switch (request.requested_mode) {
        case AutopilotMode::HEADING_HOLD:
            mask |= HEADING_TARGET;
            break;
        case AutopilotMode::ALTITUDE_HOLD:
        case AutopilotMode::APPROACH:
        case AutopilotMode::APPROACH_VNAV:
            mask |= ALTITUDE_TARGET;
            break;
        case AutopilotMode::VERTICAL_SPEED:
            mask |= VERTICAL_SPEED_TARGET;
            break;
        case AutopilotMode::FLIGHT_LEVEL_CHANGE:
        case AutopilotMode::SPEED:
        case AutopilotMode::IAS_MACH_HOLD:
            mask |= SPEED_TARGET;
            break;
        default:
            break;
    }
    return mask;
}

void ModeControlPanel::processQueuedModeRequest(const MCPModeRequest& request) {
    if (!afd_ || !isMCPOperational() ||
        !isModeRequestFresh(request, getCurrentTimeMs())) {
        return;
    }

    if (request.action == MCPModeAction::ENGAGE ||
        request.action == MCPModeAction::ARM) {
        applyRequestTargets(request);
        applySelectedTarget(request.requested_mode);
    }

    const AutopilotMode previous_mode = afd_->getActiveMode();
    ap::StatusCode result = ap::StatusCode::ERROR_INVALID_PARAMETER;
    switch (request.action) {
        case MCPModeAction::ENGAGE:
            result = afd_->selectMode(request.requested_mode);
            break;
        case MCPModeAction::DISENGAGE:
            result = afd_->disengage();
            break;
        case MCPModeAction::ARM:
            result = afd_->armMode(request.requested_mode);
            break;
        case MCPModeAction::DISARM:
            result = afd_->disarmMode(request.requested_mode);
            break;
    }

    if (result == ap::StatusCode::OK) {
        if (request.action == MCPModeAction::DISENGAGE) {
            state_.cmd_a_engaged = false;
            state_.cmd_b_engaged = false;
            state_.approach_armed = false;
            if (annunciator_ && previous_mode != AutopilotMode::NONE &&
                !fcc_confirmation_required_) {
                annunciator_->requestModeAnnunciation(
                    previous_mode, false, false, AnnunciationPriority::WARNING);
            }
        } else if (annunciator_ && !fcc_confirmation_required_) {
            const AutopilotMode active_mode = afd_->getActiveMode();
            annunciator_->requestModeAnnunciation(
                request.requested_mode,
                request.action == MCPModeAction::ENGAGE &&
                    active_mode == request.requested_mode,
                request.action == MCPModeAction::ARM ||
                    afd_->isModeArmed(request.requested_mode),
                AnnunciationPriority::STATUS);
        }
        if (request.requested_mode == AutopilotMode::APPROACH) {
            state_.approach_armed = request.action == MCPModeAction::ARM;
        }
    }

    notifyStateChange();
}

void ModeControlPanel::applySelectedTarget(AutopilotMode mode) {
    if (!afd_) {
        return;
    }

    switch (mode) {
        case AutopilotMode::HEADING_HOLD:
            afd_->setModeTarget(mode, state_.selected_heading.load());
            break;
        case AutopilotMode::ALTITUDE_HOLD:
            afd_->setModeTarget(mode, state_.selected_altitude.load());
            break;
        case AutopilotMode::APPROACH:
        case AutopilotMode::APPROACH_VNAV:
            afd_->setModeTarget(mode, state_.selected_altitude.load());
            break;
        case AutopilotMode::VERTICAL_SPEED:
            afd_->setModeTarget(mode, state_.selected_vertical_speed.load());
            break;
        case AutopilotMode::FLIGHT_LEVEL_CHANGE:
        case AutopilotMode::SPEED:
        case AutopilotMode::IAS_MACH_HOLD:
            afd_->setModeTarget(mode, state_.selected_speed.load());
            break;
        default:
            break;
    }
}

void ModeControlPanel::applyRequestTargets(const MCPModeRequest& request) {
    if (!afd_) {
        return;
    }

    const bool includes_lateral =
        request.target_type == MCPModeTargetType::LATERAL ||
        request.target_type == MCPModeTargetType::BOTH;
    const bool includes_vertical =
        request.target_type == MCPModeTargetType::VERTICAL ||
        request.target_type == MCPModeTargetType::BOTH;

    if (includes_vertical && request.target_altitude_ft) {
        state_.selected_altitude = *request.target_altitude_ft;
        afd_->setModeTarget(AutopilotMode::ALTITUDE_HOLD,
                            state_.selected_altitude.load());
        if (request.requested_mode == AutopilotMode::APPROACH ||
            request.requested_mode == AutopilotMode::APPROACH_VNAV) {
            afd_->setModeTarget(request.requested_mode,
                                state_.selected_altitude.load());
        }
    }
    if (includes_lateral && request.target_heading_deg) {
        state_.selected_heading = *request.target_heading_deg;
        afd_->setModeTarget(AutopilotMode::HEADING_HOLD,
                            state_.selected_heading.load());
    }
    if (includes_vertical && request.target_vertical_speed_fpm) {
        state_.selected_vertical_speed = *request.target_vertical_speed_fpm;
        afd_->setModeTarget(AutopilotMode::VERTICAL_SPEED,
                            state_.selected_vertical_speed.load());
        if (request.requested_mode == AutopilotMode::CLIMB ||
            request.requested_mode == AutopilotMode::DESCENT) {
            afd_->setModeTarget(request.requested_mode,
                                state_.selected_vertical_speed.load());
        }
    }
    if (includes_vertical && request.target_speed_kts) {
        state_.selected_speed = *request.target_speed_kts;
        state_.speed_is_mach = false;
        afd_->setModeTarget(AutopilotMode::SPEED,
                            state_.selected_speed.load());
        if (request.requested_mode == AutopilotMode::SPEED ||
            request.requested_mode == AutopilotMode::FLIGHT_LEVEL_CHANGE ||
            request.requested_mode == AutopilotMode::IAS_MACH_HOLD) {
            afd_->setModeTarget(request.requested_mode,
                                state_.selected_speed.load());
        }
    }
}

void ModeControlPanel::processPendingButtonModeRequest() {
    if (!state_.mode_change_requested.exchange(false)) {
        return;
    }

    const AutopilotMode requested_mode = state_.requested_mode.load();
    if (requested_mode == AutopilotMode::NONE || !afd_ || !isMCPOperational()) {
        return;
    }

    applySelectedTarget(requested_mode);
    const ap::StatusCode result = afd_->selectMode(requested_mode);
    if (result == ap::StatusCode::OK && annunciator_ &&
        !fcc_confirmation_required_) {
        const AutopilotMode active_mode = afd_->getActiveMode();
        annunciator_->requestModeAnnunciation(
            requested_mode, active_mode == requested_mode, false,
            AnnunciationPriority::STATUS);
    }

    notifyStateChange();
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
            afd_->selectMode(mode) != ap::StatusCode::OK) {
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
    
    if (annunciator_ && !fcc_confirmation_required_) {
        annunciator_->requestModeAnnunciation(
            mode, true, false, AnnunciationPriority::STATUS);
    }
}

void ModeControlPanel::handleAutopilotDisengage() {
    if (!afd_) return;

    {
        std::lock_guard<std::mutex> lock(mode_request_mutex_);
        pending_mode_request_count_ = 0;
    }
    state_.requested_mode = AutopilotMode::NONE;
    state_.mode_change_requested = false;

    const AutopilotMode previous_mode = afd_->getActiveMode();
    if (afd_->disengage() != ap::StatusCode::OK) {
        return;
    }

    state_.cmd_a_engaged = false;
    state_.cmd_b_engaged = false;

    if (annunciator_ && previous_mode != AutopilotMode::NONE &&
        !fcc_confirmation_required_) {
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
    const auto ap_state = afd_->getCockpitState();
    updateCockpitState(ap_state);

    bool target_changed = false;
    if (ap_state.heading_target_available &&
        ap_state.selected_heading >= 0.0 && ap_state.selected_heading < MAX_HEADING) {
        const auto heading = static_cast<uint16_t>(ap_state.selected_heading);
        target_changed = target_changed || state_.selected_heading.load() != heading;
        state_.selected_heading = heading;
    }
    if (ap_state.altitude_target_available &&
        ap_state.selected_altitude >= MIN_ALTITUDE &&
        ap_state.selected_altitude <= MAX_ALTITUDE) {
        const auto altitude = static_cast<uint32_t>(ap_state.selected_altitude);
        target_changed = target_changed || state_.selected_altitude.load() != altitude;
        state_.selected_altitude = altitude;
    }
    if (ap_state.vertical_speed_target_available &&
        ap_state.selected_vertical_speed >= MIN_VERTICAL_SPEED &&
        ap_state.selected_vertical_speed <= MAX_VERTICAL_SPEED) {
        const auto vertical_speed = static_cast<int16_t>(ap_state.selected_vertical_speed);
        target_changed = target_changed ||
            state_.selected_vertical_speed.load() != vertical_speed;
        state_.selected_vertical_speed = vertical_speed;
    }
    if (ap_state.selected_speed >= MIN_IAS && ap_state.selected_speed <= MAX_IAS) {
        const auto speed = static_cast<uint16_t>(ap_state.selected_speed);
        target_changed = target_changed || state_.selected_speed.load() != speed;
        state_.selected_speed = speed;
    }
    if (target_changed) notifyStateChange();
}

void ModeControlPanel::updateCockpitState(const ap::AutopilotState& ap_state) {
    const auto previous_status = captureDisplayedStatus(displayed_state_);

    fcc_confirmation_required_ = !ap_state.mode_status_valid ||
        ap_state.mode_status_timestamp != ap::TimePoint{};

    if (!fcc_confirmation_required_) {
        if (!ap_state.engaged) {
            state_.cmd_a_engaged = false;
            state_.cmd_b_engaged = false;
        } else if (!state_.cmd_a_engaged && !state_.cmd_b_engaged) {
            state_.cmd_a_engaged = true;
        }

        state_.lateral_mode = ap_state.lateral_mode;
        state_.vertical_mode = ap_state.vertical_mode;
        state_.approach_armed = afd_ && afd_->isModeArmed(AutopilotMode::APPROACH);
    }

    displayed_state_.lateral_mode = ap_state.mode_status_valid
        ? ap_state.lateral_mode : AutopilotMode::NONE;
    displayed_state_.vertical_mode = ap_state.mode_status_valid
        ? ap_state.vertical_mode : AutopilotMode::NONE;
    displayed_state_.approach_armed = ap_state.mode_status_valid &&
        (ap_state.armed_lateral_mode == AutopilotMode::APPROACH ||
         ap_state.armed_lateral_mode == AutopilotMode::APPROACH_LNAV ||
         ap_state.armed_lateral_mode == AutopilotMode::APPROACH_VNAV ||
         ap_state.armed_vertical_mode == AutopilotMode::APPROACH ||
         ap_state.armed_vertical_mode == AutopilotMode::APPROACH_LNAV ||
         ap_state.armed_vertical_mode == AutopilotMode::APPROACH_VNAV);
    displayed_state_.autopilot_engaged = fcc_confirmation_required_
        ? ap_state.mode_status_valid && ap_state.engaged
        : state_.cmd_a_engaged.load() || state_.cmd_b_engaged.load();
    displayed_state_.flight_director_active = fcc_confirmation_required_
        ? ap_state.mode_status_valid && ap_state.fd_active
        : state_.fd_a_active.load() || state_.fd_b_active.load();
    displayed_state_.cmd_a_engaged = !fcc_confirmation_required_ &&
        state_.cmd_a_engaged.load();
    displayed_state_.cmd_b_engaged = !fcc_confirmation_required_ &&
        state_.cmd_b_engaged.load();
    displayed_state_.fd_a_active = !fcc_confirmation_required_ && state_.fd_a_active.load();
    displayed_state_.fd_b_active = !fcc_confirmation_required_ && state_.fd_b_active.load();
    displayed_state_.at_active = ap_state.mode_status_valid && ap_state.at_active;
    displayed_state_.mode_status_valid = ap_state.mode_status_valid;

    if (previous_status != captureDisplayedStatus(displayed_state_)) {
        notifyStateChange();
    }
}

void ModeControlPanel::notifyStateChange() {
    displayed_state_.selected_heading = state_.selected_heading.load();
    displayed_state_.selected_altitude = state_.selected_altitude.load();
    displayed_state_.selected_vertical_speed = state_.selected_vertical_speed.load();
    displayed_state_.selected_speed = state_.selected_speed.load();
    displayed_state_.selected_course_a = state_.selected_course_a.load();
    displayed_state_.selected_course_b = state_.selected_course_b.load();
    displayed_state_.speed_is_mach = state_.speed_is_mach.load();
    displayed_state_.requested_mode = state_.requested_mode.load();
    displayed_state_.mode_change_requested = state_.mode_change_requested.load();

    if (!fcc_confirmation_required_) {
        displayed_state_.autopilot_engaged = state_.cmd_a_engaged.load() ||
            state_.cmd_b_engaged.load();
        displayed_state_.flight_director_active = state_.fd_a_active.load() ||
            state_.fd_b_active.load();
        displayed_state_.cmd_a_engaged = state_.cmd_a_engaged.load();
        displayed_state_.cmd_b_engaged = state_.cmd_b_engaged.load();
        displayed_state_.fd_a_active = state_.fd_a_active.load();
        displayed_state_.fd_b_active = state_.fd_b_active.load();
        displayed_state_.at_active = state_.at_active.load();
        displayed_state_.lateral_mode = state_.lateral_mode.load();
        displayed_state_.vertical_mode = state_.vertical_mode.load();
        displayed_state_.approach_armed = state_.approach_armed.load();
        displayed_state_.mode_status_valid = true;
    }

    std::lock_guard<std::mutex> lock(callback_mutex_);
    for (const auto& callback : state_callbacks_) {
        callback(displayed_state_);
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
    const AutopilotState ap_state = afd_->getCockpitState();
    return updateButtonIllumination(ap_state);
}

ap::StatusCode ModeControlPanel::updateButtonIllumination(
    const ap::AutopilotState& cockpit_state) {
    if (!lamp_controller_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    const bool engagement_channels_known = cockpit_state.mode_status_valid &&
        cockpit_state.mode_status_timestamp == ap::TimePoint{};
    return lamp_controller_->updateFromAutopilotState(
        cockpit_state, engagement_channels_known);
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
    if (!lamp_controller_ || !annunciator_ || !afd_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    const auto ap_state = afd_->getCockpitState();
    if (!ap_state.mode_status_valid) {
        return lamp_controller_->clearAllIlluminations();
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
