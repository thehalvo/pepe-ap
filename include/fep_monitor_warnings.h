#ifndef FEP_MONITOR_WARNINGS_H
#define FEP_MONITOR_WARNINGS_H

#include "fep_redundant_monitoring_channels.h"
#include "warning_system.h"
#include <array>
#include <cmath>

namespace ap {

// Independent crew alerts have no path to the control surfaces or stick pusher.
class FEPMonitorWarnings {
public:
    explicit FEPMonitorWarnings(WarningSystem& warnings) : warnings_(warnings) {}

    StatusCode initialize() {
        for (const auto& alert : alerts_) {
            WarningConfig config{};
            config.id = alert.id;
            config.message = alert.message;
            config.priority = alert.disagreement ? WarningPriority::MEDIUM : WarningPriority::HIGH;
            config.type = WarningType::COMBINED;
            config.source = Subsystem::ENVELOPE_PROTECTION;
            config.visual_color = alert.disagreement ? "amber" : "red";
            const auto result = warnings_.registerWarning(config);
            if (result != StatusCode::OK) return result;
        }
        return StatusCode::OK;
    }

    StatusCode update(const FEPRedundantMonitoringChannels& monitors, bool primary_current) {
        std::array<bool, alerts_.size()> requested{};
        if (!primary_current) {
            for (const auto& sample : monitors.getEnvelopeLimitObservations()) {
                if (!sample.snapshot_available || !sample.measurement_received ||
                    sample.measurement_stale) continue;
                if (sample.conflicting) {
                    requested.back() = true;
                    continue;
                }
                if (!sample.measurement_valid || !sample.hard_limit_exceeded ||
                    !std::isfinite(sample.value)) continue;
                const bool lower = sample.lower_limit_present && sample.value < sample.lower_hard_limit;
                for (size_t index = 0; index < alerts_.size(); ++index) {
                    const auto& alert = alerts_[index];
                    if (!alert.disagreement && alert.parameter == sample.parameter_type &&
                        (alert.lower == lower || alert.parameter == Parameter::BANK_ANGLE)) {
                        requested[index] = true;
                    }
                }
            }
        }

        StatusCode result = StatusCode::OK;
        for (size_t index = 0; index < alerts_.size(); ++index) {
            if (active_[index] == requested[index]) continue;
            const auto status = requested[index]
                ? warnings_.activateWarning(alerts_[index].id)
                : warnings_.deactivateWarning(alerts_[index].id);
            if (status == StatusCode::OK) active_[index] = requested[index];
            else result = status;
        }
        return result;
    }

private:
    using Parameter = EnvelopeParameterType;
    struct Alert {
        Parameter parameter;
        bool lower;
        const char* id;
        const char* message;
        bool disagreement;
    };
    static constexpr std::array<Alert, 10> alerts_{{
        {Parameter::AIRSPEED, false, "FEP_MONITOR_OVERSPEED", "OVERSPEED", false},
        {Parameter::AIRSPEED, true, "FEP_MONITOR_UNDERSPEED", "AIRSPEED LOW", false},
        {Parameter::AOA, false, "FEP_MONITOR_HIGH_AOA", "AOA HIGH", false},
        {Parameter::AOA, true, "FEP_MONITOR_LOW_AOA", "AOA LOW", false},
        {Parameter::BANK_ANGLE, false, "FEP_MONITOR_BANK", "BANK ANGLE", false},
        {Parameter::PITCH_ANGLE, false, "FEP_MONITOR_PITCH_UP", "PITCH HIGH", false},
        {Parameter::PITCH_ANGLE, true, "FEP_MONITOR_PITCH_DOWN", "PITCH LOW", false},
        {Parameter::LOAD_FACTOR, false, "FEP_MONITOR_HIGH_LOAD", "LOAD FACTOR HIGH", false},
        {Parameter::LOAD_FACTOR, true, "FEP_MONITOR_LOW_LOAD", "LOAD FACTOR LOW", false},
        {Parameter::AIRSPEED, false, "FEP_MONITOR_DISAGREE", "ENVELOPE SENSORS DISAGREE", true}
    }};
    WarningSystem& warnings_;
    std::array<bool, alerts_.size()> active_{};
};

} // namespace ap

#endif
