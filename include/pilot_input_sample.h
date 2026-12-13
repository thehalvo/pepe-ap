#ifndef PILOT_INPUT_SAMPLE_H
#define PILOT_INPUT_SAMPLE_H

#include "ap_types.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>

namespace ap {

// Display events update one axis at a time. A different axis cannot renew a sample.
struct PilotInputSample {
    static constexpr Milliseconds maximum_age_ms = 500.0;
    enum Axis : std::size_t { ELEVATOR, AILERON, RUDDER, THROTTLE };
    static constexpr std::array<double ControlCommands::*, 4> axes{
        &ControlCommands::elevator, &ControlCommands::aileron,
        &ControlCommands::rudder, &ControlCommands::throttle};
    using ReceptionTimes = std::array<TimePoint, axes.size()>;

    ControlCommands commands{};
    ReceptionTimes received_at{};

    static PilotInputSample simultaneous(const ControlCommands& controls, TimePoint now) noexcept {
        PilotInputSample sample;
        sample.commands = controls;
        sample.received_at.fill(now);
        return sample;
    }

    TimePoint latest() const noexcept {
        return *std::max_element(received_at.begin(), received_at.end());
    }

    static bool fresh(TimePoint received, TimePoint now,
                      Milliseconds limit_ms = maximum_age_ms) noexcept {
        return received > TimePoint{} && received <= now &&
               now - received < std::chrono::duration<double, std::milli>(limit_ms);
    }

    // Return the oldest contributing observation so a derived result expires with it.
    static TimePoint retainCurrent(ControlCommands& values, const ReceptionTimes& times,
                                   TimePoint now, Milliseconds limit_ms,
                                   const ControlCommands& fallback) noexcept {
        TimePoint oldest{};
        for (std::size_t i = 0; i < axes.size(); ++i) {
            if (!fresh(times[i], now, limit_ms)) {
                values.*axes[i] = fallback.*axes[i];
            } else if (oldest == TimePoint{} || times[i] < oldest) {
                oldest = times[i];
            }
        }
        return oldest;
    }

    ControlCommands current(TimePoint now) const noexcept {
        if (!commands.valid) return {};
        auto result = commands;
        if (retainCurrent(result, received_at, now, maximum_age_ms, {}) == TimePoint{}) return {};
        return result;
    }

    bool merge(const PilotInputSample& update, TimePoint now,
               Milliseconds limit_ms = maximum_age_ms) noexcept {
        if (!update.commands.valid) return false;
        bool changed = false;
        for (std::size_t i = 0; i < axes.size(); ++i) {
            const auto received = update.received_at[i];
            if (received > received_at[i] && fresh(received, now, limit_ms)) {
                commands.*axes[i] = update.commands.*axes[i];
                received_at[i] = received;
                changed = true;
            }
        }
        if (changed) commands.valid = true;
        return changed;
    }
};

}

#endif
