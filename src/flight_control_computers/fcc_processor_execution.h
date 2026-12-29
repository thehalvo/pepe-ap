#pragma once

#include "fcc_processor_worker.h"
#include "multi_fcc_hardware_architecture.h"

#include <memory>
#include <utility>

namespace ap {

class FCCProcessorExecution {
private:
    enum class Operation {
        CONTROL,
        TARGETS
    };

    struct Request {
        Operation operation = Operation::CONTROL;
        SensorData input;
        AutopilotMode mode = AutopilotMode::NONE;
        FMSGuidanceTargets guidance;
        uint64_t sequence = 0;
        bool update_targets = false;
        TimePoint deadline{};
    };

    struct Reply {
        bool successful = false;
        FCCControlProcessorResponse response;
    };

    using Worker = FCCProcessorWorker<Request, Reply>;

public:
    FCCProcessorExecution(
        std::shared_ptr<FCCControlProcessorHandle> processor,
        int channel_id)
        : worker_([processor = std::move(processor), channel_id](
                      const Request& request) {
              return execute(processor, channel_id, request);
          }) {}

    FCCProcessorExecution(const FCCProcessorExecution&) = delete;
    FCCProcessorExecution& operator=(const FCCProcessorExecution&) = delete;
    FCCProcessorExecution(FCCProcessorExecution&&) = delete;
    FCCProcessorExecution& operator=(FCCProcessorExecution&&) = delete;

    bool submitControl(const SensorData& input,
                       AutopilotMode mode,
                       const FMSGuidanceTargets& guidance,
                       uint64_t sequence,
                       bool update_targets,
                       TimePoint deadline) {
        if (sequence == 0 || input.timestamp == TimePoint{} ||
            deadline <= Worker::Clock::now()) {
            return false;
        }

        try {
            Request request;
            request.operation = Operation::CONTROL;
            request.input = input;
            request.mode = mode;
            request.guidance = guidance;
            request.sequence = sequence;
            request.update_targets = update_targets;
            request.deadline = deadline;
            return worker_.submit(std::move(request), deadline);
        } catch (...) {
            return false;
        }
    }

    bool submitTargets(Feet altitude,
                       Degrees heading,
                       double vertical_speed,
                       TimePoint deadline) {
        Request request;
        request.operation = Operation::TARGETS;
        request.guidance.target_altitude_ft = altitude;
        request.guidance.target_heading_deg = heading;
        request.guidance.target_vertical_speed_fpm = vertical_speed;
        request.deadline = deadline;
        return worker_.submit(std::move(request), deadline);
    }

    bool collect(FCCControlProcessorResponse& response) {
        response = FCCControlProcessorResponse{};
        try {
            Reply reply;
            if (!worker_.collect(reply) || !reply.successful) {
                return false;
            }
            response = std::move(reply.response);
            return true;
        } catch (...) {
            response = FCCControlProcessorResponse{};
            return false;
        }
    }

    bool active() const {
        return worker_.active();
    }

private:
    static Reply execute(
        const std::shared_ptr<FCCControlProcessorHandle>& processor,
        int channel_id,
        const Request& request) {
        Reply reply;
        if (!processor || Worker::Clock::now() >= request.deadline) {
            return reply;
        }

        const bool targets_only = request.operation == Operation::TARGETS;
        if (!targets_only && (!processor->isHealthy() || Worker::Clock::now() >= request.deadline)) {
            return reply;
        }

        if (targets_only || request.update_targets) {
            const auto status = processor->setTargets(
                request.guidance.target_altitude_ft,
                request.guidance.target_heading_deg,
                request.guidance.target_vertical_speed_fpm);
            if (status != StatusCode::SUCCESS ||
                Worker::Clock::now() >= request.deadline) {
                return reply;
            }
            if (targets_only) {
                reply.successful = true;
                return reply;
            }
        }

        FCCControlProcessorResponse response =
            processor->processVerifiedInputUntil(
                request.input, request.mode, request.guidance,
                request.sequence, request.deadline);
        if (Worker::Clock::now() >= request.deadline) {
            return reply;
        }

        const bool healthy_after = processor->isHealthy();
        if (!healthy_after || Worker::Clock::now() >= request.deadline ||
            !response.matches(channel_id, request.sequence,
                              request.input.timestamp)) {
            return reply;
        }

        reply.response = std::move(response);
        reply.successful = true;
        return reply;
    }

    Worker worker_;
};

}
