#pragma once

#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>

namespace ap {

// One coordinator submits and collects one request at a time. Only the worker
// touches the payload while the callback is active. No driver call holds the
// lock used by the coordinator to enforce the deadline.
template<class Request, class Reply>
class FCCProcessorWorker {
public:
    using Clock = std::chrono::steady_clock;
    using Callback = std::function<Reply(const Request&)>;

    explicit FCCProcessorWorker(Callback callback)
        : state_(std::make_shared<State>(std::move(callback))) {
        if (!state_->callback) throw std::invalid_argument("FCC processor callback is empty");
        worker_ = std::thread([state = state_] { run(*state); });
    }

    FCCProcessorWorker(const FCCProcessorWorker&) = delete;
    FCCProcessorWorker& operator=(const FCCProcessorWorker&) = delete;

    ~FCCProcessorWorker() {
        bool active;
        {
            std::lock_guard<std::mutex> lock(state_->mutex);
            active = state_->active;
            state_->status = Status::STOPPING;
        }
        state_->signal.notify_one();
        // An unresponsive callback retains its own storage and driver until
        // it returns. It cannot receive new work or publish another result.
        if (active) worker_.detach();
        else worker_.join();
    }

    bool submit(Request request, Clock::time_point deadline) {
        auto& state = *state_;
        std::lock_guard<std::mutex> lock(state.mutex);
        if (state.status != Status::IDLE || deadline == Clock::time_point::max() ||
            Clock::now() >= deadline) return false;
        try {
            state.request.emplace(std::move(request));
        } catch (...) {
            quarantine(state);
            return false;
        }
        state.deadline = deadline;
        state.status = Status::SUBMITTED;
        state.signal.notify_one();
        return true;
    }

    bool collect(Reply& reply) {
        auto& state = *state_;
        std::unique_lock<std::mutex> lock(state.mutex);
        if (!state.signal.wait_until(lock, state.deadline, [&] {
                return state.status != Status::SUBMITTED;
            })) {
            quarantine(state);
            return false;
        }
        // A peer may have consumed the wait budget. A reply published before
        // the cutoff remains eligible when collected after it.
        if (state.status != Status::READY) return false;
        try {
            reply = std::move(*state.reply);
        } catch (...) {
            quarantine(state);
            return false;
        }
        state.reply.reset();
        state.status = Status::IDLE;
        return true;
    }

    bool quarantined() const {
        std::lock_guard<std::mutex> lock(state_->mutex);
        if (state_->status == Status::SUBMITTED && Clock::now() >= state_->deadline) {
            quarantine(*state_);
        }
        return state_->status == Status::QUARANTINED;
    }

    bool active() const {
        std::lock_guard<std::mutex> lock(state_->mutex);
        return state_->active;
    }

private:
    enum class Status { IDLE, SUBMITTED, READY, QUARANTINED, STOPPING };

    struct State {
        explicit State(Callback operation) : callback(std::move(operation)) {}
        std::mutex mutex;
        std::condition_variable signal;
        Callback callback;
        std::optional<Request> request;
        std::optional<Reply> reply;
        Clock::time_point deadline{};
        Status status = Status::IDLE;
        bool active = false;
    };

    static void quarantine(State& state) {
        state.status = Status::QUARANTINED;
        state.signal.notify_all();
    }

    static void run(State& state) {
        std::unique_lock<std::mutex> lock(state.mutex);
        for (;;) {
            state.signal.wait(lock, [&] {
                return state.status != Status::IDLE && state.status != Status::READY;
            });
            if (state.status != Status::SUBMITTED) return;
            if (Clock::now() >= state.deadline) return quarantine(state);

            state.active = true;
            lock.unlock();
            try {
                state.reply.emplace(state.callback(*state.request));
            } catch (...) {
                state.reply.reset();
            }
            state.request.reset();
            lock.lock();
            state.active = false;
            if (state.status != Status::SUBMITTED) return;
            if (!state.reply || Clock::now() >= state.deadline) return quarantine(state);
            state.status = Status::READY;
            state.signal.notify_one();
        }
    }

    std::shared_ptr<State> state_;
    std::thread worker_;
};

}
