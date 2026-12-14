#ifndef FCC_CONTROL_WARNING_H
#define FCC_CONTROL_WARNING_H

#include "flight_control_computer.h"
#include "warning_system.h"
#include "watchdog_monitor.h"
#include <chrono>

namespace ap {

// The application owns one crew alert for the loss of current FCC control.
class FCCControlWarning {
public:
    inline static constexpr char id[] = "FCC_CONTROL_UNAVAILABLE";

    explicit FCCControlWarning(TimePoint start) : last_delivery_(start) {}

    static WarningConfig configuration() {
        WarningConfig config{};
        config.id = id;
        config.message = "FCC FAIL";
        config.priority = WarningPriority::EMERGENCY;
        config.type = WarningType::COMBINED;
        config.source = Subsystem::FLIGHT_CONTROL;
        config.visual_color = "red";
        return config;
    }

    static bool hasCurrentDelivery(const FCCActuatorDelivery& delivery,
                                   TimePoint now) {
        constexpr auto timeout = std::chrono::milliseconds(FCC_WATCHDOG_TIMEOUT_MS);
        return delivery.source == FCCActuatorSource::CHANNEL_VOTE &&
            delivery.channel_mask != 0 && delivery.input_sequence != 0 &&
            delivery.sample_time != TimePoint{} && delivery.sample_time <= delivery.command_time &&
            delivery.command_time <= delivery.accepted_at && delivery.accepted_at <= now &&
            now < delivery.valid_until && now - delivery.accepted_at < timeout;
    }

    bool update(bool published, bool in_safe_state, const FCCActuatorDelivery& delivery,
                TimePoint now) {
        constexpr auto timeout = std::chrono::milliseconds(FCC_WATCHDOG_TIMEOUT_MS);
        const bool current = hasCurrentDelivery(delivery, now);

        // The watchdog interval tolerates an ordinary gap between releases.
        // Only a fresh vote accepted after the failure can end an alert.
        if (published && !in_safe_state && current &&
            (!active_ || delivery.command_time > loss_time_)) {
            last_delivery_ = delivery.accepted_at;
            active_ = false;
        } else if (!active_ && (!published || in_safe_state ||
                   delivery.source == FCCActuatorSource::SAFE_STATE ||
                   now - last_delivery_ >= timeout)) {
            loss_time_ = now;
            active_ = true;
        }
        return active_;
    }

private:
    TimePoint last_delivery_;
    TimePoint loss_time_{};
    bool active_ = false;
};

} // namespace ap

#endif
