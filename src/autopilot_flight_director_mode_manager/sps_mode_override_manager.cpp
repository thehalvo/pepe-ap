#include "autopilot_flight_director.h"
#include "stall_protection.h"
#include "sps_reversionary_coordinator.h"
#include "logger.h"
#include <memory>
#include <chrono>

namespace ap {

/**
 * @brief SPS Mode Override Manager for Autopilot
 *
 * Manages autopilot mode overrides and transitions based on
 * stall protection system state and requirements.
 *
 * DAL: A (critical for stall safety)
 */
class SPSModeOverrideManager {
public:
    /**
     * @brief Override decision result
     */
    struct OverrideDecision {
        bool override_required;
        AutopilotMode target_mode;
        std::string reason;
        bool immediate_action;
        std::chrono::milliseconds transition_deadline;
    };

    /**
     * @brief Mode safety assessment
     */
    struct ModeSafetyAssessment {
        AutopilotMode mode;
        bool safe_for_current_conditions;
        double safety_margin; // 0.0 = unsafe, 1.0 = fully safe
        std::vector<std::string> risk_factors;
    };

    /**
     * @brief Constructor
     * @param afd Autopilot Flight Director instance
     * @param sps Stall Protection System instance
     */
    SPSModeOverrideManager(
        std::shared_ptr<AutopilotFlightDirector> afd,
        std::shared_ptr<StallProtectionSystem> sps)
        : afd_(afd)
        , sps_(sps)
        , override_active_(false)
        , last_override_time_(std::chrono::steady_clock::now()) {

        initializeSafetyRules();
    }

    /**
     * @brief Process SPS reversionary event and determine override
     * @param event SPS reversionary event
     * @param state Current aircraft state
     * @return Override decision
     */
    OverrideDecision processReversionaryEvent(
        const SPSReversionaryEvent& event,
        const AircraftState& state) {

        AP_REQUIREMENT_TRACE("STALL-5.2", "Coordinate or override autopilot during stall protection");

        OverrideDecision decision;
        decision.override_required = false;
        decision.target_mode = afd_->getActiveMode();
        decision.immediate_action = false;
        decision.transition_deadline = std::chrono::milliseconds(1000); // Default 1s

        // Assess current mode safety
        auto current_mode = afd_->getActiveMode();
        auto safety = assessModeSafety(current_mode, event.new_state, state);

        // Determine if override is needed
        if (!safety.safe_for_current_conditions) {
            decision.override_required = true;
            decision.target_mode = selectSafeMode(event.new_state, state);
            decision.reason = "Current mode unsafe: " + joinStrings(safety.risk_factors);

            // Immediate action for critical states
            if (event.new_state >= StallProtectionState::STALL_PROTECTION) {
                decision.immediate_action = true;
                decision.transition_deadline = std::chrono::milliseconds(200); // 200ms for emergency
            }
        }

        // Handle specific state requirements
        switch (event.new_state) {
            case StallProtectionState::STALL_PROTECTION:
                // Stick pusher active - must disengage complex modes
                if (isComplexMode(current_mode)) {
                    decision.override_required = true;
                    decision.target_mode = AutopilotMode::NONE;
                    decision.reason = "Stick pusher active - disengaging autopilot";
                    decision.immediate_action = true;
                }
                break;

            case StallProtectionState::STALL_WARNING:
                // Stick shaker active - switch to simple modes
                if (isComplexMode(current_mode) || isAltitudeMode(current_mode)) {
                    decision.override_required = true;
                    decision.target_mode = AutopilotMode::FLIGHT_LEVEL_CHANGE;
                    decision.reason = "Stall warning - switching to speed priority mode";
                }
                break;

            case StallProtectionState::APPROACHING_STALL:
                // Approaching stall - avoid modes that trade speed
                if (current_mode == AutopilotMode::ALTITUDE_HOLD) {
                    decision.override_required = true;
                    decision.target_mode = AutopilotMode::VERTICAL_SPEED;
                    decision.reason = "Approaching stall - switching from altitude hold";
                }
                break;

            default:
                // Check if we can restore original mode after recovery
                if (override_active_ && event.new_state == StallProtectionState::NORMAL) {
                    auto elapsed = std::chrono::steady_clock::now() - last_override_time_;
                    if (elapsed > std::chrono::seconds(5)) {
                        // Safe to consider restoring original mode
                        decision.override_required = false;
                        override_active_ = false;
                    }
                }
                break;
        }

        // Log decision
        if (decision.override_required) {
            Logger::getInstance().log(LogLevel::INFO, Subsystem::STALL_PROTECTION,
                "SPS mode override decision: " + decision.reason +
                " Target: " + std::to_string(static_cast<int>(decision.target_mode)));
        }

        return decision;
    }

    /**
     * @brief Execute mode override
     * @param decision Override decision
     * @return Status code
     */
    StatusCode executeOverride(const OverrideDecision& decision) {
        if (!decision.override_required) {
            return StatusCode::OK;
        }

        auto start_time = std::chrono::steady_clock::now();

        // Store original mode if first override
        if (!override_active_) {
            original_mode_ = afd_->getActiveMode();
            override_active_ = true;
            last_override_time_ = start_time;
        }

        // Execute mode change
        StatusCode status;
        if (decision.target_mode == AutopilotMode::NONE) {
            // Disengage autopilot
            status = afd_->disengageAll();
        } else {
            // Change to target mode
            status = afd_->engageMode(decision.target_mode);
        }

        // Verify timing requirement
        auto duration = std::chrono::steady_clock::now() - start_time;
        if (duration > decision.transition_deadline) {
            Logger::getInstance().log(LogLevel::WARNING, Subsystem::STALL_PROTECTION,
                "Mode override exceeded deadline: " +
                std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count()) +
                " ms");
        }

        return status;
    }

    /**
     * @brief Check if mode restoration is safe
     * @param state Current aircraft state
     * @return true if safe to restore original mode
     */
    bool canRestoreOriginalMode(const AircraftState& state) {
        if (!override_active_) {
            return false;
        }

        // Check SPS state is normal
        if (sps_->getState() != StallProtectionState::NORMAL) {
            return false;
        }

        // Check sufficient margin
        auto margin = sps_->getAoAMargin();
        if (margin < 10.0) { // degrees
            return false;
        }

        // Check time since override
        auto elapsed = std::chrono::steady_clock::now() - last_override_time_;
        if (elapsed < std::chrono::seconds(10)) {
            return false;
        }

        return true;
    }

    /**
     * @brief Get override status
     * @return true if override is active
     */
    bool isOverrideActive() const {
        return override_active_;
    }

    /**
     * @brief Get original mode before override
     * @return Original autopilot mode
     */
    AutopilotMode getOriginalMode() const {
        return original_mode_;
    }

private:
    /**
     * @brief Initialize safety rules for mode assessment
     */
    void initializeSafetyRules() {
        // Define which modes are safe for each SPS state
        safe_modes_[StallProtectionState::NORMAL] = {
            AutopilotMode::HEADING_HOLD,
            AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::VERTICAL_SPEED,
            AutopilotMode::FLIGHT_LEVEL_CHANGE,
            AutopilotMode::APPROACH,
            AutopilotMode::VNAV,
            AutopilotMode::LNAV,
            AutopilotMode::GO_AROUND
        };

        safe_modes_[StallProtectionState::APPROACHING_STALL] = {
            AutopilotMode::HEADING_HOLD,
            AutopilotMode::VERTICAL_SPEED,
            AutopilotMode::FLIGHT_LEVEL_CHANGE,
            AutopilotMode::GO_AROUND
        };

        safe_modes_[StallProtectionState::STALL_WARNING] = {
            AutopilotMode::HEADING_HOLD,
            AutopilotMode::FLIGHT_LEVEL_CHANGE,
            AutopilotMode::GO_AROUND
        };

        safe_modes_[StallProtectionState::STALL_PROTECTION] = {
            AutopilotMode::NONE // Only manual control
        };

        safe_modes_[StallProtectionState::STALLED] = {
            AutopilotMode::NONE // Only manual control
        };
    }

    /**
     * @brief Assess mode safety for current conditions
     */
    ModeSafetyAssessment assessModeSafety(
        AutopilotMode mode,
        StallProtectionState sps_state,
        const AircraftState& state) {

        ModeSafetyAssessment assessment;
        assessment.mode = mode;
        assessment.safe_for_current_conditions = true;
        assessment.safety_margin = 1.0;

        // Check if mode is in safe list for SPS state
        auto& safe_list = safe_modes_[sps_state];
        bool in_safe_list = std::find(safe_list.begin(), safe_list.end(), mode) != safe_list.end();

        if (!in_safe_list) {
            assessment.safe_for_current_conditions = false;
            assessment.safety_margin = 0.0;
            assessment.risk_factors.push_back("Mode not safe for current SPS state");
        }

        // Additional checks for specific modes
        if (mode == AutopilotMode::ALTITUDE_HOLD && sps_state >= StallProtectionState::APPROACHING_STALL) {
            assessment.safety_margin *= 0.5;
            assessment.risk_factors.push_back("Altitude hold may trade speed for altitude");
        }

        if (mode == AutopilotMode::APPROACH && sps_state >= StallProtectionState::STALL_WARNING) {
            assessment.safe_for_current_conditions = false;
            assessment.safety_margin = 0.0;
            assessment.risk_factors.push_back("Approach mode unsafe during stall warning");
        }

        if (isComplexMode(mode) && sps_state >= StallProtectionState::STALL_WARNING) {
            assessment.safety_margin *= 0.3;
            assessment.risk_factors.push_back("Complex mode during stall condition");
        }

        // Check energy state
        if (state.vstall_current > 0.0 && state.airspeed < state.vstall_current * 1.3) {
            assessment.safety_margin *= 0.7;
            assessment.risk_factors.push_back("Low energy state");
        }

        return assessment;
    }

    /**
     * @brief Select safe mode for current conditions
     */
    AutopilotMode selectSafeMode(StallProtectionState sps_state, const AircraftState& state) {
        // Priority order for mode selection
        std::vector<AutopilotMode> priority_modes;

        switch (sps_state) {
            case StallProtectionState::STALL_PROTECTION:
            case StallProtectionState::STALLED:
                return AutopilotMode::NONE; // Manual only

            case StallProtectionState::STALL_WARNING:
                priority_modes = {
                    AutopilotMode::GO_AROUND,         // If low altitude
                    AutopilotMode::FLIGHT_LEVEL_CHANGE, // Speed priority
                    AutopilotMode::HEADING_HOLD       // Basic lateral
                };
                break;

            case StallProtectionState::APPROACHING_STALL:
                priority_modes = {
                    AutopilotMode::FLIGHT_LEVEL_CHANGE,
                    AutopilotMode::VERTICAL_SPEED,
                    AutopilotMode::HEADING_HOLD
                };
                break;

            default:
                return afd_->getActiveMode(); // Keep current
        }

        // Select first available mode
        for (auto mode : priority_modes) {
            auto assessment = assessModeSafety(mode, sps_state, state);
            if (assessment.safe_for_current_conditions) {
                // Special case: GO_AROUND only if near ground
                if (mode == AutopilotMode::GO_AROUND && state.radar_altitude > 1000.0) {
                    continue;
                }
                return mode;
            }
        }

        return AutopilotMode::NONE; // Default to manual
    }

    /**
     * @brief Check if mode is complex
     */
    bool isComplexMode(AutopilotMode mode) const {
        return mode == AutopilotMode::APPROACH ||
               mode == AutopilotMode::VNAV ||
               mode == AutopilotMode::LNAV;
    }

    /**
     * @brief Check if mode controls altitude
     */
    bool isAltitudeMode(AutopilotMode mode) const {
        return mode == AutopilotMode::ALTITUDE_HOLD ||
               mode == AutopilotMode::VNAV;
    }

    /**
     * @brief Join strings with separator
     */
    std::string joinStrings(const std::vector<std::string>& strings) const {
        std::string result;
        for (size_t i = 0; i < strings.size(); ++i) {
            result += strings[i];
            if (i < strings.size() - 1) {
                result += ", ";
            }
        }
        return result;
    }

    // Components
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<StallProtectionSystem> sps_;

    // State tracking
    bool override_active_;
    AutopilotMode original_mode_;
    std::chrono::steady_clock::time_point last_override_time_;

    // Safety rules
    std::map<StallProtectionState, std::vector<AutopilotMode>> safe_modes_;
};

/**
 * @brief Factory function to create SPS Mode Override Manager
 */
std::unique_ptr<SPSModeOverrideManager> createSPSModeOverrideManager(
    std::shared_ptr<AutopilotFlightDirector> afd,
    std::shared_ptr<StallProtectionSystem> sps) {
    return std::make_unique<SPSModeOverrideManager>(afd, sps);
}

} // namespace ap
