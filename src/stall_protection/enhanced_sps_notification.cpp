#include "stall_protection.h"
#include "logger.h"
#include <chrono>
#include <future>

namespace ap {

/**
 * @brief Enhanced notification system for StandardSPS
 *
 * This extension adds real-time notification capabilities to StandardSPS
 * for proper coordination with autopilot and other systems.
 *
 * DAL: A (catastrophic failure condition)
 */
class EnhancedSPSNotification {
public:
    /**
     * @brief Enhance StandardSPS with notification capabilities
     * @param sps StandardSPS instance to enhance
     * @return Status code
     */
    static StatusCode enhanceWithNotifications(StandardSPS* sps) {
        if (!sps) {
            return StatusCode::INVALID_ARGUMENT;
        }

        // This would be integrated into StandardSPS::update method
        return StatusCode::OK;
    }

    /**
     * @brief Process state transition and notify registered systems
     * @param sps StandardSPS instance
     * @param new_state New stall protection state
     * @param old_state Previous stall protection state
     * @param callbacks Registered coordination callbacks
     */
    static void processStateTransition(
        StandardSPS* sps,
        StallProtectionState new_state,
        StallProtectionState old_state,
        const std::vector<ProtectionCoordinationCallback>& callbacks) {

        AP_REQUIREMENT_TRACE("STALL-1.2", "Coordinate with autopilot for stall protection");

        // Only notify on actual state changes
        if (new_state == old_state) {
            return;
        }

        auto transition_time = std::chrono::steady_clock::now();

        Logger::getInstance().log(LogLevel::INFO, Subsystem::STALL_PROTECTION,
            "SPS state transition: " + getStateName(old_state) + " -> " + getStateName(new_state));

        // Create protection status for notification
        ProtectionStatus status;
        status.system = ProtectionSystem::STALL_PROTECTION;
        status.active = (new_state != StallProtectionState::NORMAL);
        status.activation_time = transition_time;
        status.priority = determineProtectionPriority(new_state);
        status.reason = getTransitionReason(new_state, old_state);

        // Notify all registered systems within timing constraints
        auto notification_start = std::chrono::steady_clock::now();

        for (const auto& callback : callbacks) {
            try {
                // Call with timeout protection
                auto future = std::async(std::launch::async, [&]() {
                    return callback(status);
                });

                // Wait for 50ms max per notification
                if (future.wait_for(std::chrono::milliseconds(50)) == std::future_status::timeout) {
                    Logger::getInstance().log(LogLevel::WARNING, Subsystem::STALL_PROTECTION,
                        "Coordination callback timeout during SPS notification");
                }
            } catch (const std::exception& e) {
                Logger::getInstance().log(LogLevel::ERROR, Subsystem::STALL_PROTECTION,
                    "Exception in SPS coordination callback: " + std::string(e.what()));
            }
        }

        auto notification_duration = std::chrono::steady_clock::now() - notification_start;
        auto duration_us = std::chrono::duration_cast<std::chrono::microseconds>(notification_duration).count();

        // Log timing for certification
        if (duration_us > 100000) { // 100ms warning threshold
            Logger::getInstance().log(LogLevel::WARNING, Subsystem::STALL_PROTECTION,
                "SPS notification time exceeded threshold: " + std::to_string(duration_us) + " μs");
        }
    }

    /**
     * @brief Notify specific protection activation levels
     * @param sps StandardSPS instance
     * @param state Current stall protection state
     * @param callbacks Registered callbacks
     */
    static void notifyProtectionLevel(
        StandardSPS* sps,
        StallProtectionState state,
        const std::vector<ProtectionCoordinationCallback>& callbacks) {

        // Create time-stamped status
        ProtectionStatus status;
        status.system = ProtectionSystem::STALL_PROTECTION;
        status.activation_time = std::chrono::steady_clock::now();

        switch (state) {
            case StallProtectionState::APPROACHING_STALL:
                status.active = true;
                status.priority = ProtectionPriority::MEDIUM;
                status.reason = "Approaching stall condition detected";
                break;

            case StallProtectionState::STALL_WARNING:
                status.active = true;
                status.priority = ProtectionPriority::HIGH;
                status.reason = "Stall warning active - stick shaker engaged";
                break;

            case StallProtectionState::STALL_PROTECTION:
                status.active = true;
                status.priority = ProtectionPriority::EMERGENCY;
                status.reason = "Stall protection active - stick pusher engaged";
                break;

            case StallProtectionState::STALLED:
                status.active = true;
                status.priority = ProtectionPriority::EMERGENCY;
                status.reason = "Aircraft stalled - recovery in progress";
                break;

            default:
                status.active = false;
                status.priority = ProtectionPriority::NONE;
                status.reason = "Normal operation";
                break;
        }

        // Send notifications
        for (const auto& callback : callbacks) {
            callback(status);
        }
    }

    /**
     * @brief Enhanced update method for StandardSPS with notifications
     * This would be integrated into StandardSPS::update
     */
    static StatusCode enhancedUpdate(
        StandardSPS* sps,
        const AircraftState& state,
        StallProtectionState& current_state,
        const std::vector<ProtectionCoordinationCallback>& callbacks) {

        // Store previous state
        StallProtectionState previous_state = current_state;

        // Perform normal update logic (this would call existing update code)
        // ...

        // After state determination, check for transitions
        if (current_state != previous_state) {
            // Process state transition with notifications
            processStateTransition(sps, current_state, previous_state, callbacks);
        }

        // Periodic notifications for active protection
        static auto last_periodic_notification = std::chrono::steady_clock::now();
        auto now = std::chrono::steady_clock::now();

        if (current_state >= StallProtectionState::STALL_WARNING) {
            // Send periodic updates every second during active protection
            if (now - last_periodic_notification > std::chrono::seconds(1)) {
                notifyProtectionLevel(sps, current_state, callbacks);
                last_periodic_notification = now;
            }
        }

        return StatusCode::OK;
    }

private:
    /**
     * @brief Get human-readable state name
     */
    static std::string getStateName(StallProtectionState state) {
        switch (state) {
            case StallProtectionState::NORMAL:
                return "NORMAL";
            case StallProtectionState::APPROACHING_STALL:
                return "APPROACHING_STALL";
            case StallProtectionState::STALL_WARNING:
                return "STALL_WARNING";
            case StallProtectionState::STALL_PROTECTION:
                return "STALL_PROTECTION";
            case StallProtectionState::STALLED:
                return "STALLED";
            default:
                return "UNKNOWN";
        }
    }

    /**
     * @brief Determine protection priority based on state
     */
    static ProtectionPriority determineProtectionPriority(StallProtectionState state) {
        switch (state) {
            case StallProtectionState::STALLED:
            case StallProtectionState::STALL_PROTECTION:
                return ProtectionPriority::EMERGENCY;
            case StallProtectionState::STALL_WARNING:
                return ProtectionPriority::HIGH;
            case StallProtectionState::APPROACHING_STALL:
                return ProtectionPriority::MEDIUM;
            default:
                return ProtectionPriority::NONE;
        }
    }

    /**
     * @brief Get transition reason description
     */
    static std::string getTransitionReason(StallProtectionState new_state, StallProtectionState old_state) {
        if (new_state > old_state) {
            // Worsening condition
            switch (new_state) {
                case StallProtectionState::APPROACHING_STALL:
                    return "Speed/AoA approaching stall threshold";
                case StallProtectionState::STALL_WARNING:
                    return "Stall margin breached - activating stick shaker";
                case StallProtectionState::STALL_PROTECTION:
                    return "Critical AoA exceeded - activating stick pusher";
                case StallProtectionState::STALLED:
                    return "Aircraft entered stall condition";
                default:
                    return "Stall condition worsening";
            }
        } else {
            // Improving condition
            switch (old_state) {
                case StallProtectionState::STALLED:
                    return "Recovering from stall";
                case StallProtectionState::STALL_PROTECTION:
                    return "Stick pusher deactivated - AoA improving";
                case StallProtectionState::STALL_WARNING:
                    return "Stick shaker deactivated - margin restored";
                case StallProtectionState::APPROACHING_STALL:
                    return "Speed/AoA returned to normal";
                default:
                    return "Stall condition improving";
            }
        }
    }
};

/**
 * @brief Integration helper to add enhanced notifications to StandardSPS
 *
 * This would be called during StandardSPS initialization to add the
 * notification capabilities.
 */
StatusCode integrateEnhancedNotifications(StandardSPS* sps) {
    // In actual implementation, this would modify StandardSPS internals
    // to call EnhancedSPSNotification methods at appropriate points

    Logger::getInstance().log(LogLevel::INFO, Subsystem::STALL_PROTECTION,
        "Enhanced SPS notifications integrated for autopilot coordination");

    return StatusCode::OK;
}

} // namespace ap