#pragma once

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "channel_failover_transient_analyzer.h"
#include "control_surface_type.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <optional>

namespace ap {

constexpr double PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG = 2.0;

namespace failover {

// Allow for floating point roundoff at inclusive measurement boundaries.
inline constexpr Degrees measurement_roundoff = 1e-12;

class TransferWindow {
public:
    void start(TimePoint now) noexcept {
        started_at_ = now;
        started_ = true;
    }

    bool canRelease(TimePoint oldest_sample,
                    TimePoint last_accepted_command,
                    bool settled) const noexcept {
        if (!started_ || !settled || last_accepted_command < started_at_ ||
            oldest_sample <= last_accepted_command) {
            return false;
        }

        constexpr auto minimum_elapsed = std::chrono::duration_cast<Duration>(
            std::chrono::duration<double, std::milli>(
                ChannelFailoverTransientAnalyzer::MAX_TRANSIENT_DURATION_MS));
        if (started_at_ > TimePoint::max() - minimum_elapsed) return false;
        return oldest_sample >= started_at_ + minimum_elapsed;
    }

private:
    TimePoint started_at_{};
    bool started_ = false;
};

struct PositionRange {
    Degrees low;
    Degrees high;
};

class PositionAgreement {
public:
    void add(Degrees position, Degrees tolerance) noexcept {
        if (!std::isfinite(position) || !std::isfinite(tolerance) || tolerance < 0.0) {
            malformed_ = true;
            return;
        }

        if (!has_position_) {
            low_ = position;
            high_ = position;
            tolerance_ = tolerance;
            has_position_ = true;
            return;
        }

        low_ = std::min(low_, position);
        high_ = std::max(high_, position);
        tolerance_ = std::min(tolerance_, tolerance);
    }

    void merge(const PositionAgreement& other) noexcept {
        if (other.malformed_) malformed_ = true;
        if (other.has_position_) {
            add(other.low_, other.tolerance_);
            add(other.high_, other.tolerance_);
        }
    }

    Degrees tolerance() const noexcept { return tolerance_; }

    bool disagrees() const noexcept {
        return malformed_ || (has_position_ && high_ - low_ > tolerance_ + measurement_roundoff);
    }

    std::optional<PositionRange> agreed() const noexcept {
        if (!has_position_ || disagrees()) {
            return std::nullopt;
        }
        return PositionRange{low_, high_};
    }

private:
    Degrees low_ = 0.0;
    Degrees high_ = 0.0;
    Degrees tolerance_ = std::numeric_limits<Degrees>::infinity();
    bool has_position_ = false;
    bool malformed_ = false;
};

struct SurfaceFeedback {
    PositionAgreement positions;
    TimePoint oldest = TimePoint::max();
    bool transfer = false;
};

using FeedbackFrame = std::array<SurfaceFeedback, static_cast<size_t>(ControlSurfaceType::CUSTOM)>;

// Compare the two boards before either worker can move a shared surface.
// Only the first worker may proceed alone when its peer misses the exchange.
class FeedbackExchange {
public:
    struct Release {
        FeedbackExchange* exchange = nullptr;
        uint64_t sequence = 0;
    };

    Release begin(TimePoint deadline, bool transfer) {
        std::lock_guard<std::mutex> lock(mutex_);
        ++sequence_;
        if (!transfer && !monitoring_) return {};
        const auto now = std::chrono::steady_clock::now();
        cutoff_ = now + (deadline - now) / 2;
        arrived_ = false;
        closed_ = false;
        monitoring_ = false;
        return {this, sequence_};
    }

    bool compare(uint64_t sequence, FeedbackFrame& frame, bool monitoring) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (sequence_ != sequence || closed_) return false;
        monitoring_ = monitoring_ || monitoring;
        if (arrived_) {
            for (size_t i = 0; i < frame.size(); ++i) {
                frame[i].positions.merge(first_[i].positions);
                frame[i].transfer = frame[i].transfer || first_[i].transfer;
                frame[i].oldest = std::min(frame[i].oldest, first_[i].oldest);
            }
            first_ = frame;
            closed_ = true;
            ready_.notify_one();
            return true;
        }

        // Reserve the second half of the release for command delivery.
        first_ = frame;
        arrived_ = true;
        ready_.wait_until(lock, cutoff_, [&] { return closed_ || sequence_ != sequence; });
        if (sequence_ != sequence) return false;
        frame = first_;
        closed_ = true;
        return true;
    }

private:
    std::mutex mutex_;
    std::condition_variable ready_;
    TimePoint cutoff_{};
    FeedbackFrame first_{};
    uint64_t sequence_ = 0;
    bool monitoring_ = false;
    bool arrived_ = false;
    bool closed_ = false;
};

class TravelMonitor {
public:
    void observe(Degrees position) noexcept {
        if (!std::isfinite(position) || !valid_) {
            invalidate();
            return;
        }

        if (!has_reference_) {
            reference_ = position;
            previous_ = position;
            displacement_ = 0.0;
            travel_ = 0.0;
            has_reference_ = true;
            return;
        }

        const Degrees step = std::abs(position - previous_);
        const Degrees excursion = std::abs(position - reference_);
        const Degrees total = travel_ + step;
        if (!std::isfinite(step) || !std::isfinite(excursion) || !std::isfinite(total)) {
            invalidate();
            return;
        }

        previous_ = position;
        displacement_ = excursion;
        travel_ = total;
    }

    Degrees reference() const noexcept { return reference_; }

    Degrees displacement() const noexcept {
        return displacement_;
    }

    Degrees travel() const noexcept {
        return travel_;
    }

    bool exceeded() const noexcept {
        return !has_reference_ || !valid_ || travel_ > PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG + measurement_roundoff;
    }

    Degrees remaining() const noexcept {
        if (exceeded()) return 0.0;
        return std::max(0.0, PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG - travel_);
    }

private:
    void invalidate() noexcept {
        valid_ = false;
        displacement_ = std::numeric_limits<Degrees>::infinity();
        travel_ = std::numeric_limits<Degrees>::infinity();
    }

    Degrees reference_ = 0.0;
    Degrees previous_ = 0.0;
    Degrees displacement_ = 0.0;
    Degrees travel_ = 0.0;
    bool has_reference_ = false;
    bool valid_ = true;
};

class CommandBounds {
public:
    explicit CommandBounds(PositionRange origin) noexcept {
        if (!std::isfinite(origin.low) || !std::isfinite(origin.high) ||
            origin.low > origin.high) {
            return;
        }

        constexpr Degrees limit = PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG;
        lower_ = origin.high - limit;
        upper_ = origin.low + limit;
        feasible_ = lower_ <= upper_;
    }

    void invalidate() noexcept { feasible_ = false; }

    void restrictTo(Degrees low, Degrees high) noexcept {
        if (!feasible_) return;
        if (!std::isfinite(low) || !std::isfinite(high) || low > high) {
            feasible_ = false;
            return;
        }

        lower_ = std::max(lower_, low);
        upper_ = std::min(upper_, high);
        feasible_ = lower_ <= upper_;
    }

    std::optional<Degrees> limit(Degrees requested) const noexcept {
        if (!feasible_ || !std::isfinite(requested)) return std::nullopt;

        const double minimum_grid = inwardGridIndex(lower_, true);
        const double maximum_grid = inwardGridIndex(upper_, false);
        if (!std::isfinite(minimum_grid) || !std::isfinite(maximum_grid) ||
            minimum_grid > maximum_grid) {
            return std::nullopt;
        }

        constexpr double scale = 1.0 / ACTUATOR_COMMAND_RESOLUTION_DEG;
        const Degrees bounded = std::clamp(requested, lower_, upper_);
        const double scaled_request = bounded * scale;
        if (!std::isfinite(scaled_request)) return std::nullopt;

        const double nearest_grid = std::round(scaled_request);
        const double selected_grid = std::clamp(nearest_grid, minimum_grid, maximum_grid);
        const Degrees selected = selected_grid / scale;
        return std::isfinite(selected) ? std::optional<Degrees>(selected) : std::nullopt;
    }

private:
    static double inwardGridIndex(Degrees bound, bool lower) noexcept {
        constexpr double scale = 1.0 / ACTUATOR_COMMAND_RESOLUTION_DEG;
        double scaled = bound * scale;
        const double nearest = std::round(scaled);
        const double tolerance = 8.0 * std::numeric_limits<double>::epsilon() *
            std::max(std::abs(scaled), std::abs(nearest));
        if (std::abs(scaled - nearest) <= tolerance) scaled = nearest;
        return lower ? std::ceil(scaled) : std::floor(scaled);
    }

    Degrees lower_ = 0.0;
    Degrees upper_ = 0.0;
    bool feasible_ = false;
};

class TrackingError {
public:
    void observe(Degrees previous_command, Degrees measured, Degrees tolerance) noexcept {
        if (!std::isfinite(previous_command) || !std::isfinite(measured) ||
            !std::isfinite(tolerance) || tolerance < 0.0) {
            malformed_ = true;
            maximum_ = std::numeric_limits<Degrees>::infinity();
            return;
        }

        const Degrees error = std::abs(previous_command - measured);
        maximum_ = std::max(maximum_, error);
        if (error <= tolerance + measurement_roundoff) return;

        outside_tolerance_ = true;
        if (previous_command > measured) {
            upper_ = std::min(upper_, previous_command);
        } else if (previous_command < measured) {
            lower_ = std::max(lower_, previous_command);
        }
    }

    Degrees maximum() const noexcept {
        return maximum_;
    }

    bool outsideTolerance() const noexcept {
        return malformed_ || outside_tolerance_;
    }

    void constrain(CommandBounds& bounds) const noexcept {
        if (malformed_) {
            bounds.invalidate();
            return;
        }
        if (!outside_tolerance_) return;

        bounds.restrictTo(lower_, upper_);
    }

private:
    Degrees lower_ = -std::numeric_limits<Degrees>::max();
    Degrees upper_ = std::numeric_limits<Degrees>::max();
    Degrees maximum_ = 0.0;
    bool outside_tolerance_ = false;
    bool malformed_ = false;
};

} // namespace failover

} // namespace ap
