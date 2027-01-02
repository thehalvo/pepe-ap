#ifndef AP_ANNUNCIATION_DELIVERY_H
#define AP_ANNUNCIATION_DELIVERY_H

#include "ap_types.h"
#include <atomic>
#include <chrono>
#include <optional>

namespace ap {

// PR AFDM 03, PR AFDM 04 and SR AFDM 04. Each output owns a separate
// receipt. Only feedback from the device can complete that receipt.
class AnnunciationDelivery {
public:
    static constexpr auto deadline = std::chrono::milliseconds(500);

    explicit AnnunciationDelivery(TimePoint transition_time)
        : transition_time_(transition_time) {}

    TimePoint transitionTime() const { return transition_time_; }

    bool confirm(TimePoint output_time) {
        if (transition_time_ <= TimePoint{} || output_time < transition_time_ ||
            output_time > std::chrono::steady_clock::now()) {
            return false;
        }
        TimePoint empty{};
        return output_time_.compare_exchange_strong(empty, output_time);
    }

    // Resolve a race between feedback and timeout exactly once. Closing a
    // pending receipt leaves its physical output time unknown.
    void retire() {
        TimePoint empty{};
        output_time_.compare_exchange_strong(empty, TimePoint::min());
    }

    std::optional<TimePoint> outputTime() const {
        const auto output = output_time_.load();
        if (output <= TimePoint{}) return std::nullopt;
        return output;
    }

    bool metDeadline() const {
        const auto output = outputTime();
        return output && !expired(*output);
    }

    bool expired(TimePoint now) const {
        return transition_time_ <= TimePoint{} || now < transition_time_ ||
               now - transition_time_ > deadline;
    }

private:
    const TimePoint transition_time_;
    std::atomic<TimePoint> output_time_{TimePoint{}};
};

} // namespace ap

#endif
