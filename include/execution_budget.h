#ifndef AP_EXECUTION_BUDGET_H
#define AP_EXECUTION_BUDGET_H

#include <algorithm>
#include <atomic>
#include <chrono>

namespace ap {

class ExecutionBudget {
public:
    using Clock = std::chrono::steady_clock;
    using Duration = Clock::duration;
    using TimePoint = Clock::time_point;

    explicit ExecutionBudget(Duration budget, TimePoint start = Clock::now()) noexcept
        : start_(start),
          deadline_(start + std::max(budget, Duration::zero())) {}

    bool checkpoint(TimePoint now = Clock::now()) const noexcept {
        if (now >= deadline_) {
            expired_.store(true, std::memory_order_relaxed);
        }
        return !expired_.load(std::memory_order_relaxed);
    }

    bool expired(TimePoint now = Clock::now()) const noexcept {
        return !checkpoint(now);
    }

    bool permitsActuatorCommit(TimePoint now = Clock::now()) const noexcept {
        return checkpoint(now);
    }

    Duration elapsed(TimePoint now = Clock::now()) const noexcept {
        return now > start_ ? now - start_ : Duration::zero();
    }

    Duration overrun(TimePoint now = Clock::now()) const noexcept {
        checkpoint(now);
        return now > deadline_ ? now - deadline_ : Duration::zero();
    }

    TimePoint deadline() const noexcept {
        return deadline_;
    }

private:
    TimePoint start_;
    TimePoint deadline_;
    mutable std::atomic<bool> expired_{false};
};

}

#endif
