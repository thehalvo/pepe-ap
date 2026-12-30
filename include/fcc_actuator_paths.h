#pragma once

#include "control_surface_actuator_manager.h"
#include <array>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

namespace ap {

// A release has one producer. Each physical manager owns one worker and at
// most one outstanding frame. A late driver never queues the next release.
template<class Permit>
class FCCActuatorPaths {
public:
    struct Receipt {
        StatusCode status = StatusCode::ERROR_TIMEOUT;
        TimePoint command_time{};
        TimePoint accepted_at{};
        std::optional<ControlSurfaceDeflections> reference;
    };

    using Managers = std::array<std::shared_ptr<ControlSurfaceActuatorManager>, 2>;
    using Receipts = std::array<Receipt, 2>;

    ~FCCActuatorPaths() { stop(); }

    void start(const Managers& managers) {
        for (size_t i = 0; i < paths_.size(); ++i) {
            if (managers[i]) paths_[i].start(managers[i]);
        }
    }

    void stop() {
        for (auto& path : paths_) path.stop();
    }

    Receipts send(const ControlSurfaceDeflections& frame, bool transfer,
                  const std::array<bool, 2>& recovering, const Permit& permit,
                  TimePoint deadline) {
        Receipts receipts;
        std::array<bool, 2> submitted{};
        const auto release = feedback_.begin(deadline, transfer || recovering[0] || recovering[1]);
        for (size_t i = 0; i < paths_.size(); ++i) {
            submitted[i] = paths_[i].submit({
                frame, transfer || recovering[i], recovering[i] ? references_[1 - i] : std::nullopt,
                permit, deadline, release});
        }
        // Both requests have already been issued. Wait against one absolute
        // deadline and collect only receipts belonging to this release.
        for (size_t i = 0; i < paths_.size(); ++i) {
            if (!submitted[i]) continue;
            auto& receipt = receipts[i];
            receipt = paths_[i].collect(deadline);
            if (receipt.status == StatusCode::OK) references_[i] = receipt.reference;
        }
        return receipts;
    }

    void expireReferences(TimePoint oldest, TimePoint now) {
        for (auto& reference : references_) {
            if (reference && (reference->timestamp <= oldest || reference->timestamp > now)) {
                reference.reset();
            }
        }
    }

private:
    struct Request {
        ControlSurfaceDeflections frame;
        bool transfer;
        std::optional<ControlSurfaceDeflections> reference;
        Permit permit;
        TimePoint deadline;
        failover::FeedbackExchange::Release release;
    };

    class Path {
    public:
        void start(std::shared_ptr<ControlSurfaceActuatorManager> manager) {
            stopping_ = false;
            worker_ = std::thread([this, manager = std::move(manager)] { run(*manager); });
        }

        void stop() {
            if (!worker_.joinable()) return;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                stopping_ = true;
                request_.reset();
            }
            signal_.notify_all();
            worker_.join();
        }

        bool submit(Request request) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (stopping_ || busy_ || request_) return false;
                request_.emplace(std::move(request));
                receipt_ = {};
            }
            signal_.notify_one();
            return true;
        }

        Receipt collect(TimePoint deadline) {
            std::unique_lock<std::mutex> lock(mutex_);
            if (!signal_.wait_until(lock, deadline, [&] { return !request_ && !busy_; })) {
                return {};
            }
            return receipt_;
        }

        static Receipt deliver(ControlSurfaceActuatorManager& manager, const Request& request) {
            const auto permitted = [&] {
                return std::chrono::steady_clock::now() < request.deadline &&
                       request.permit() && std::chrono::steady_clock::now() < request.deadline;
            };
            const auto start = std::chrono::steady_clock::now();
            if (!permitted()) return {};
            Receipt receipt;
            receipt.status = manager.trySendCommands(request.frame, request.transfer,
                request.reference ? &*request.reference : nullptr, permitted,
                &receipt.command_time, request.deadline, request.release);
            receipt.accepted_at = std::chrono::steady_clock::now();
            if (receipt.status == StatusCode::OK &&
                (receipt.command_time < start || receipt.command_time > receipt.accepted_at ||
                 !permitted() ||
                 !manager.tryGetLastAcceptedDeflections(receipt.reference, request.deadline) ||
                 !receipt.reference || receipt.reference->timestamp != receipt.command_time)) {
                receipt.status = StatusCode::ERROR_TIMING_VIOLATION;
            }
            return receipt;
        }

        void run(ControlSurfaceActuatorManager& manager) {
            std::unique_lock<std::mutex> lock(mutex_);
            for (;;) {
                signal_.wait(lock, [&] { return stopping_ || request_; });
                if (stopping_) return;
                auto request = std::move(*request_);
                request_.reset();
                busy_ = true;
                lock.unlock();
                Receipt result;
                try {
                    result = deliver(manager, request);
                } catch (...) {
                    result.status = StatusCode::ERROR_HARDWARE_FAILURE;
                }
                lock.lock();
                receipt_ = std::move(result);
                busy_ = false;
                signal_.notify_all();
            }
        }

    private:
        std::mutex mutex_;
        std::condition_variable signal_;
        std::thread worker_;
        bool stopping_ = true;
        bool busy_ = false;
        std::optional<Request> request_;
        Receipt receipt_;
    };

    failover::FeedbackExchange feedback_;
    std::array<Path, 2> paths_;
    std::array<std::optional<ControlSurfaceDeflections>, 2> references_;
};

}
