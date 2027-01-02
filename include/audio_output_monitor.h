#pragma once

#include "audio_hardware_interface.h"

#include <cstddef>
#include <cstdint>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <utility>

namespace ap {

struct AudioOutputRequest {
    std::uint64_t request_id{0};
    std::uint64_t output_device_id{0};
    AudioDeviceType device_type{AudioDeviceType::COCKPIT_SPEAKER};
    AudioFormat source_format{AudioFormat::PCM_16BIT_MONO};
    int source_sample_rate{0};
    int output_sample_rate{0};
    int output_channels{0};
    std::size_t sample_count{0};
    std::uint64_t payload_fingerprint{0};
    double effective_gain{0.0};
    bool contains_nonzero_samples{false};
    TimePoint transition_time{};
};

struct AudioOutputObservation {
    std::uint64_t request_id{0};
    std::uint64_t output_device_id{0};
    TimePoint observed_at{};
    std::uint64_t observed_sample_frames{0};
    bool audible_output_detected{false};
};

class AudioOutputMonitor {
public:
    class Registration {
    public:
        virtual ~Registration() = default;

        // Cancellation is idempotent and safe to call from the callback.
        // It must not wait for that callback to return.
        virtual void cancel() noexcept = 0;
    };

    using ObservationCallback =
        std::function<void(const AudioOutputObservation&)>;

    virtual ~AudioOutputMonitor() = default;

    // Implementations report audible output only from the actual device or a
    // connected measurement instrument for the armed request.
    virtual std::unique_ptr<Registration> arm(
        const AudioOutputRequest& request,
        ObservationCallback callback) = 0;
};

// Platform implementations opt in by deriving from this separate capability.
// Existing PlatformHAL implementations do not need another virtual method.
class AudioOutputMonitorProvider {
public:
    virtual ~AudioOutputMonitorProvider() = default;
    virtual std::shared_ptr<AudioOutputMonitor> getAudioOutputMonitor() = 0;
};

class AudioOutputDeliveryGate {
public:
    AudioOutputDeliveryGate(
        AudioOutputRequest request,
        std::shared_ptr<AnnunciationDelivery> delivery)
        : request_(std::move(request)), delivery_(std::move(delivery)) {}

    bool markStarted(TimePoint dispatch_time) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = std::chrono::steady_clock::now();
        if (cancelled_ || started_ || !delivery_ ||
            request_.request_id == 0 || request_.output_device_id == 0 ||
            request_.source_sample_rate <= 0 || request_.output_sample_rate <= 0 ||
            request_.output_channels <= 0 || request_.sample_count == 0 ||
            !std::isfinite(request_.effective_gain) ||
            request_.effective_gain <= 0.0 || !request_.contains_nonzero_samples ||
            request_.transition_time != delivery_->transitionTime() ||
            dispatch_time > now || delivery_->expired(dispatch_time) ||
            delivery_->expired(now)) {
            cancelled_ = true;
            return false;
        }

        dispatch_time_ = dispatch_time;
        started_ = true;
        return true;
    }

    bool observe(const AudioOutputObservation& observation,
                 TimePoint now = std::chrono::steady_clock::now()) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (cancelled_ || confirmed_ || !started_ || !delivery_ ||
            observation.request_id != request_.request_id ||
            observation.output_device_id != request_.output_device_id ||
            observation.observed_sample_frames == 0 ||
            !observation.audible_output_detected ||
            observation.observed_at < dispatch_time_ ||
            observation.observed_at < delivery_->transitionTime() ||
            observation.observed_at > now ||
            observation.observed_at - delivery_->transitionTime() >
                AnnunciationDelivery::deadline) {
            return false;
        }

        confirmed_ = delivery_->confirm(observation.observed_at);
        return confirmed_;
    }

    void cancel() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!confirmed_) {
            cancelled_ = true;
        }
    }

private:
    const AudioOutputRequest request_;
    const std::shared_ptr<AnnunciationDelivery> delivery_;
    std::mutex mutex_;
    TimePoint dispatch_time_{};
    bool started_{false};
    bool confirmed_{false};
    bool cancelled_{false};
};

} // namespace ap
