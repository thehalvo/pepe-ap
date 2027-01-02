#include "audio_hardware_interface.h"
#include "audio_output_monitor.h"
#include "hal/platform/platform_hal.h"
#include "voice_synthesis_engine.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#if defined(AP_HAS_SDL3)
#include <SDL3/SDL.h>
#endif

namespace ap {

namespace {

bool isSupportedFormat(AudioFormat format) {
    return format == AudioFormat::PCM_16BIT_MONO ||
           format == AudioFormat::PCM_16BIT_STEREO;
}

int channelCount(AudioFormat format) {
    return format == AudioFormat::PCM_16BIT_STEREO ? 2 : 1;
}

std::uint64_t fingerprintSamples(const std::vector<int16_t>& samples) {
    std::uint64_t fingerprint = 14695981039346656037ULL;
    for (const int16_t sample : samples) {
        const auto bits = static_cast<std::uint16_t>(sample);
        fingerprint ^= static_cast<std::uint8_t>(bits & 0xffU);
        fingerprint *= 1099511628211ULL;
        fingerprint ^= static_cast<std::uint8_t>((bits >> 8U) & 0xffU);
        fingerprint *= 1099511628211ULL;
    }
    return fingerprint;
}

bool containsNonzeroSamples(const std::vector<int16_t>& samples) {
    return std::any_of(samples.begin(), samples.end(), [](int16_t sample) {
        return sample != 0;
    });
}

std::uint64_t nextAudioOutputRequestId() {
    static std::atomic<std::uint64_t> next_id{1};
    std::uint64_t request_id = next_id.fetch_add(1, std::memory_order_relaxed);
    while (request_id == 0) {
        request_id = next_id.fetch_add(1, std::memory_order_relaxed);
    }
    return request_id;
}

bool isValidToneSpecification(const ToneSpecification& specification,
                              int sample_rate) {
    return sample_rate > 0 &&
           std::isfinite(specification.frequency_hz) &&
           specification.frequency_hz >= 0.0 &&
           specification.frequency_hz <= static_cast<double>(sample_rate) / 2.0 &&
           specification.duration_ms >= 0 &&
           (specification.continuous || specification.duration_ms > 0) &&
           specification.volume >= 0.0 && specification.volume <= 1.0 &&
           std::isfinite(specification.volume) &&
           specification.fade_in_ms >= 0 && specification.fade_out_ms >= 0;
}

std::vector<int16_t> expandChannels(const std::vector<int16_t>& input,
                                    int channels) {
    if (channels == 1) {
        return input;
    }

    std::vector<int16_t> output;
    output.reserve(input.size() * static_cast<size_t>(channels));
    for (const int16_t sample : input) {
        for (int channel = 0; channel < channels; ++channel) {
            output.push_back(sample);
        }
    }
    return output;
}

void appendSilence(std::vector<int16_t>& samples,
                   int sample_rate,
                   int channels,
                   int duration_ms) {
    if (duration_ms <= 0 || sample_rate <= 0 || channels <= 0) {
        return;
    }

    const auto frame_count = static_cast<size_t>(duration_ms) *
                             static_cast<size_t>(sample_rate) / 1000U;
    samples.insert(samples.end(), frame_count * static_cast<size_t>(channels), 0);
}

#if defined(AP_HAS_SDL3)

class SystemPlaybackState : public std::enable_shared_from_this<SystemPlaybackState> {
public:
    SystemPlaybackState(SDL_AudioStream* stream,
                        std::vector<int16_t> samples,
                        int sample_rate,
                        int channels,
                        bool repeat,
                        int)
        : stream_(stream),
          samples_(std::move(samples)),
          sample_rate_(sample_rate),
          channels_(channels),
          repeat_(repeat),
          cycle_bytes_(static_cast<int>(samples_.size() * sizeof(int16_t))),
          cycle_duration_ms_(calculateDurationMs(samples_.size(), sample_rate_, channels_)),
          start_time_(std::chrono::steady_clock::now()) {
        if (cycle_duration_ms_ <= 0) {
            cycle_duration_ms_ = 1;
        }
    }

    ~SystemPlaybackState() {
        stop();
    }

    bool prepare(double gain) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stream_ == nullptr || samples_.empty() || prepared_) {
            return false;
        }

        if (!queueCycleLocked() || (repeat_ && !queueCycleLocked())) {
            return false;
        }

        if (!SDL_SetAudioStreamGain(stream_, static_cast<float>(gain)) ||
            !SDL_FlushAudioStream(stream_)) {
            return false;
        }

        prepared_ = true;
        return true;
    }

    bool start() {
        std::unique_lock<std::mutex> lock(mutex_);
        if (stream_ == nullptr || !prepared_) {
            return false;
        }

        const auto dispatch_time = std::chrono::steady_clock::now();
        std::unique_ptr<AudioOutputMonitor::Registration> registration_to_cancel;
        if (delivery_gate_ && !delivery_gate_->markStarted(dispatch_time)) {
            registration_to_cancel = std::move(output_registration_);
        }

        if (!SDL_ResumeAudioStreamDevice(stream_)) {
            playing_ = false;
            if (delivery_gate_) {
                delivery_gate_->cancel();
            }
            if (output_registration_) {
                registration_to_cancel = std::move(output_registration_);
            }
            lock.unlock();
            if (registration_to_cancel) {
                registration_to_cancel->cancel();
            }
            return false;
        }

        playing_ = true;
        paused_ = false;
        stop_requested_ = false;
        start_time_ = dispatch_time;

        if (repeat_) {
            refill_thread_ = std::thread([this]() { refillLoop(); });
        }

        lock.unlock();
        if (registration_to_cancel) {
            registration_to_cancel->cancel();
        }
        return true;
    }

    void stop() {
        std::thread refill_thread;
        std::unique_ptr<AudioOutputMonitor::Registration> registration;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_requested_ = true;
            playing_ = false;
            if (delivery_gate_) {
                delivery_gate_->cancel();
            }
            registration = std::move(output_registration_);
            condition_.notify_all();
            refill_thread = std::move(refill_thread_);
        }

        if (registration) {
            registration->cancel();
        }

        if (refill_thread.joinable()) {
            refill_thread.join();
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (stream_ != nullptr) {
            SDL_ClearAudioStream(stream_);
            SDL_DestroyAudioStream(stream_);
            stream_ = nullptr;
        }
    }

    void pause() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stream_ == nullptr || !playing_ || paused_) {
            return;
        }

        if (SDL_PauseAudioStreamDevice(stream_)) {
            paused_ = true;
            pause_time_ = std::chrono::steady_clock::now();
        }
    }

    void resume() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stream_ == nullptr || !playing_ || !paused_) {
            return;
        }

        if (SDL_ResumeAudioStreamDevice(stream_)) {
            paused_total_ += std::chrono::steady_clock::now() - pause_time_;
            paused_ = false;
            condition_.notify_all();
        }
    }

    bool isPlaying() const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!playing_) {
            return false;
        }
        if (repeat_ || paused_) {
            return true;
        }
        return getElapsedTimeLocked().count() < cycle_duration_ms_;
    }

    std::chrono::milliseconds getElapsedTime() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return getElapsedTimeLocked();
    }

    std::chrono::milliseconds getRemainingDuration() const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (repeat_) {
            return std::chrono::milliseconds::max();
        }

        const auto elapsed = getElapsedTimeLocked().count();
        return std::chrono::milliseconds(std::max<int64_t>(
            0, static_cast<int64_t>(cycle_duration_ms_) - elapsed));
    }

    void setGain(double gain) {
        std::unique_ptr<AudioOutputMonitor::Registration> registration;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stream_ != nullptr) {
                SDL_SetAudioStreamGain(stream_, static_cast<float>(gain));
            }
            if (gain <= 0.0 && delivery_gate_) {
                delivery_gate_->cancel();
                registration = std::move(output_registration_);
            }
        }
        if (registration) {
            registration->cancel();
        }
    }

    void armOutputMonitor(
        const std::shared_ptr<AudioOutputMonitor>& monitor,
        const AudioOutputRequest& request,
        const std::shared_ptr<AnnunciationDelivery>& delivery) {
        if (!monitor || !delivery) {
            return;
        }

        auto gate = std::make_shared<AudioOutputDeliveryGate>(request, delivery);
        std::weak_ptr<SystemPlaybackState> weak_state = shared_from_this();
        std::unique_ptr<AudioOutputMonitor::Registration> registration;
        try {
            registration = monitor->arm(
                request,
                [weak_state](const AudioOutputObservation& observation) {
                    if (auto state = weak_state.lock()) {
                        state->handleOutputObservation(observation);
                    }
                });
        } catch (...) {
            return;
        }

        if (!registration) {
            return;
        }

        bool cancel_registration = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stop_requested_ || !stream_) {
                gate->cancel();
                cancel_registration = true;
            } else {
                delivery_gate_ = std::move(gate);
                output_registration_ = std::move(registration);
            }
        }
        if (cancel_registration && registration) {
            registration->cancel();
        }
    }

private:
    static int calculateDurationMs(size_t sample_count,
                                   int sample_rate,
                                   int channels) {
        if (sample_rate <= 0 || channels <= 0) {
            return 0;
        }
        const size_t frame_count = sample_count / static_cast<size_t>(channels);
        return static_cast<int>((frame_count * 1000U) /
                                static_cast<size_t>(sample_rate));
    }

    bool queueCycleLocked() {
        return SDL_PutAudioStreamData(
            stream_,
            samples_.data(),
            static_cast<int>(samples_.size() * sizeof(int16_t)));
    }

    std::chrono::milliseconds getElapsedTimeLocked() const {
        auto end_time = paused_ ? pause_time_ : std::chrono::steady_clock::now();
        const auto elapsed = end_time - start_time_ - paused_total_;
        return std::chrono::duration_cast<std::chrono::milliseconds>(elapsed);
    }

    void refillLoop() {
        const auto wait_time = std::chrono::milliseconds(
            std::max(10, cycle_duration_ms_ / 4));
        std::unique_ptr<AudioOutputMonitor::Registration> registration_to_cancel;

        std::unique_lock<std::mutex> lock(mutex_);
        while (!stop_requested_) {
            if (paused_) {
                condition_.wait(lock, [this]() {
                    return stop_requested_ || !paused_;
                });
                continue;
            }

            const int queued_bytes = SDL_GetAudioStreamQueued(stream_);
            if (queued_bytes < 0) {
                playing_ = false;
                stop_requested_ = true;
                if (delivery_gate_) {
                    delivery_gate_->cancel();
                }
                registration_to_cancel = std::move(output_registration_);
                break;
            }

            if (queued_bytes <= cycle_bytes_ &&
                (!queueCycleLocked() || !SDL_FlushAudioStream(stream_))) {
                playing_ = false;
                stop_requested_ = true;
                if (delivery_gate_) {
                    delivery_gate_->cancel();
                }
                registration_to_cancel = std::move(output_registration_);
                break;
            }

            condition_.wait_for(lock, wait_time, [this]() {
                return stop_requested_ || paused_;
            });
        }

        lock.unlock();
        if (registration_to_cancel) {
            registration_to_cancel->cancel();
        }
    }

    void handleOutputObservation(const AudioOutputObservation& observation) {
        std::unique_ptr<AudioOutputMonitor::Registration> registration;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!playing_ || !delivery_gate_ ||
                !delivery_gate_->observe(observation)) {
                return;
            }
            registration = std::move(output_registration_);
        }
        if (registration) {
            registration->cancel();
        }
    }

    mutable std::mutex mutex_;
    std::condition_variable condition_;
    SDL_AudioStream* stream_{nullptr};
    std::vector<int16_t> samples_;
    int sample_rate_{0};
    int channels_{1};
    bool repeat_{false};
    int cycle_bytes_{0};
    int cycle_duration_ms_{0};
    bool playing_{false};
    bool paused_{false};
    bool prepared_{false};
    bool stop_requested_{false};
    std::chrono::steady_clock::time_point start_time_;
    std::chrono::steady_clock::time_point pause_time_;
    std::chrono::steady_clock::duration paused_total_{};
    std::thread refill_thread_;
    std::shared_ptr<AudioOutputDeliveryGate> delivery_gate_;
    std::unique_ptr<AudioOutputMonitor::Registration> output_registration_;
};

class SystemPlaybackHandle final : public AudioPlaybackHandle {
public:
    explicit SystemPlaybackHandle(std::shared_ptr<SystemPlaybackState> state)
        : state_(std::move(state)) {
    }

    ~SystemPlaybackHandle() override {
        stop();
    }

    void stop() override {
        if (state_) {
            state_->stop();
        }
    }

    void pause() override {
        if (state_) {
            state_->pause();
        }
    }

    void resume() override {
        if (state_) {
            state_->resume();
        }
    }

    bool isPlaying() const override {
        return state_ && state_->isPlaying();
    }

    std::chrono::milliseconds getElapsedTime() const override {
        return state_ ? state_->getElapsedTime() : std::chrono::milliseconds(0);
    }

    std::chrono::milliseconds getRemainingDuration() const override {
        return state_ ? state_->getRemainingDuration() : std::chrono::milliseconds(0);
    }

private:
    std::shared_ptr<SystemPlaybackState> state_;
};

#endif

} 

class SystemAudioHardware::Impl {
public:
    Impl()
        : metrics_{{"total_playbacks", 0.0},
                   {"average_latency_ms", 0.0},
                   {"max_latency_ms", 0.0},
                   {"min_latency_ms", 999.0},
                   {"compliance_violations", 0.0}},
          next_callback_id_(0) {
    }

    StatusCode initialize(AudioDeviceType device_type,
                          int sample_rate,
                          AudioFormat format) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (initialized_) {
            return StatusCode::OK;
        }
        if (sample_rate <= 0 || !isSupportedFormat(format)) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }

        device_type_ = device_type;
        sample_rate_ = sample_rate;
        format_ = format;

#if defined(AP_HAS_SDL3)
        if (!SDL_InitSubSystem(SDL_INIT_AUDIO)) {
            last_error_ = SDL_GetError();
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        audio_subsystem_initialized_ = true;

        SDL_AudioSpec requested{};
        requested.freq = sample_rate_;
        requested.format = SDL_AUDIO_S16;
        requested.channels = channelCount(format_);

        SDL_AudioStream* probe = SDL_OpenAudioDeviceStream(
            SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK,
            &requested,
            nullptr,
            nullptr);
        if (probe == nullptr) {
            last_error_ = SDL_GetError();
            SDL_QuitSubSystem(SDL_INIT_AUDIO);
            audio_subsystem_initialized_ = false;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        device_id_ = SDL_GetAudioStreamDevice(probe);
        SDL_AudioSpec actual{};
        if (SDL_GetAudioStreamFormat(probe, nullptr, &actual)) {
            actual_sample_rate_ = actual.freq;
            actual_channels_ = actual.channels;
        } else {
            actual_sample_rate_ = sample_rate_;
            actual_channels_ = channelCount(format_);
        }

        SDL_DestroyAudioStream(probe);
        auto platform =
            autopilot::hal::platform::PlatformHALProviderRegistry::get();
        auto provider =
            std::dynamic_pointer_cast<AudioOutputMonitorProvider>(platform);
        if (provider) {
            try {
                output_monitor_ = provider->getAudioOutputMonitor();
            } catch (...) {
                output_monitor_.reset();
            }
        }
        initialized_ = true;
        operational_ = true;
        last_error_.clear();
        return StatusCode::OK;
#else
        last_error_ = "System audio backend unavailable";
        return StatusCode::ERROR_NOT_SUPPORTED;
#endif
    }

    StatusCode shutdown() {
#if defined(AP_HAS_SDL3)
        std::vector<std::shared_ptr<SystemPlaybackState>> states;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!initialized_) {
                return StatusCode::OK;
            }
            initialized_ = false;
            operational_ = false;
            for (const auto& weak_state : active_states_) {
                if (auto state = weak_state.lock()) {
                    states.push_back(std::move(state));
                }
            }
            active_states_.clear();
        }

        for (const auto& state : states) {
            state->stop();
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (audio_subsystem_initialized_) {
            SDL_QuitSubSystem(SDL_INIT_AUDIO);
            audio_subsystem_initialized_ = false;
        }
        output_monitor_.reset();
        device_id_ = 0;
        return StatusCode::OK;
#else
        std::lock_guard<std::mutex> lock(mutex_);
        initialized_ = false;
        operational_ = false;
        return StatusCode::OK;
#endif
    }

    AudioDeviceCapabilities getCapabilities() const {
        std::lock_guard<std::mutex> lock(mutex_);
        AudioDeviceCapabilities capabilities{};
        capabilities.device_type = device_type_;
        capabilities.supported_sample_rates = {22050, 44100, 48000};
        capabilities.supported_formats = {
            AudioFormat::PCM_16BIT_MONO,
            AudioFormat::PCM_16BIT_STEREO};
        capabilities.max_channels = 2;
        capabilities.supports_voice_synthesis = true;
        capabilities.supports_tone_generation = true;
        capabilities.min_latency_ms = 1.0;
        capabilities.max_latency_ms = 100.0;
        return capabilities;
    }

    AudioDeviceStatus getStatus() const {
        std::lock_guard<std::mutex> lock(mutex_);
        AudioDeviceStatus status{};
        status.is_operational = initialized_ && operational_;
        status.is_muted = muted_;
        status.current_volume = volume_;
        status.active_channels = 0;
#if defined(AP_HAS_SDL3)
        for (const auto& weak_state : active_states_) {
            if (auto state = weak_state.lock(); state && state->isPlaying()) {
                ++status.active_channels;
            }
        }
#endif
        status.measured_latency_ms = measured_latency_ms_;
        status.latency_compliant = measured_latency_ms_ <= 100.0;
        status.last_health_check = std::chrono::steady_clock::now();
        status.error_message = last_error_;
        return status;
    }

    std::unique_ptr<AudioPlaybackHandle> playTone(const ToneSpecification& spec) {
        if (!isValidToneSpecification(spec, sample_rate_)) {
            return nullptr;
        }

        std::vector<int16_t> samples;
        if (generateAudioToneSamples(spec, sample_rate_, samples) <= 0) {
            return nullptr;
        }

        return playSamples(std::move(samples),
                           spec.continuous,
                           0,
                           spec.volume,
                           0,
                           spec.delivery);
    }

    std::unique_ptr<AudioPlaybackHandle> playPattern(const PatternSpecification& pattern) {
        if (pattern.repeat_count < 0 || pattern.repeat_interval_ms < 0 ||
            pattern.tones.empty()) {
            return nullptr;
        }

        for (const auto& tone : pattern.tones) {
            if (!isValidToneSpecification(tone, sample_rate_)) {
                return nullptr;
            }
        }

        for (const int interval : pattern.intervals_ms) {
            if (interval < 0) {
                return nullptr;
            }
        }

        if (pattern.intervals_ms.size() > pattern.tones.size()) {
            return nullptr;
        }

        std::vector<int16_t> samples;
        if (generateAudioPatternSamples(pattern, sample_rate_, samples) <= 0) {
            return nullptr;
        }

        const bool repeat = pattern.repeat_count == 0;
        if (repeat) {
            appendSilence(samples,
                          sample_rate_,
                          channelCount(format_),
                          pattern.repeat_interval_ms);
        }

        return playSamples(std::move(samples), repeat, 0, 1.0, 0,
                           pattern.delivery);
    }

    std::unique_ptr<AudioPlaybackHandle> playVoice(const VoiceParameters& params) {
        if (params.message.empty() || !std::isfinite(params.speech_rate) ||
            params.speech_rate <= 0.0 || !std::isfinite(params.pitch) ||
            params.pitch <= 0.0 || !std::isfinite(params.volume) ||
            params.volume < 0.0 || params.volume > 1.0) {
            return nullptr;
        }

        std::vector<int16_t> samples;
        if (synthesizeVoiceMessage(params, sample_rate_, samples) <= 0) {
            return nullptr;
        }

        return playSamples(std::move(samples), false, 0, params.volume, 0,
                           params.delivery);
    }

    std::unique_ptr<AudioPlaybackHandle> playPCM(const int16_t* buffer,
                                                 int sample_count,
                                                 int sample_rate) {
        if (buffer == nullptr || sample_count <= 0 || sample_rate <= 0) {
            return nullptr;
        }

        std::vector<int16_t> samples(buffer, buffer + sample_count);
        return playSamples(std::move(samples), false, 0, 1.0, sample_rate);
    }

    StatusCode stopAll() {
#if defined(AP_HAS_SDL3)
        std::vector<std::shared_ptr<SystemPlaybackState>> states;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (const auto& weak_state : active_states_) {
                if (auto state = weak_state.lock()) {
                    states.push_back(std::move(state));
                }
            }
            active_states_.clear();
        }
        for (const auto& state : states) {
            state->stop();
        }
#endif
        return StatusCode::OK;
    }

    StatusCode setVolume(double volume) {
        if (!std::isfinite(volume) || volume < 0.0 || volume > 1.0) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        volume_ = volume;
#if defined(AP_HAS_SDL3)
        for (const auto& weak_state : active_states_) {
            if (auto state = weak_state.lock()) {
                state->setGain(muted_ ? 0.0 : volume_);
            }
        }
#endif
        return StatusCode::OK;
    }

    StatusCode setMute(bool mute) {
        std::lock_guard<std::mutex> lock(mutex_);
        muted_ = mute;
#if defined(AP_HAS_SDL3)
        for (const auto& weak_state : active_states_) {
            if (auto state = weak_state.lock()) {
                state->setGain(muted_ ? 0.0 : volume_);
            }
        }
#endif
        return StatusCode::OK;
    }

    StatusCode performBIT(const std::string&) {
        if (!isOperational()) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        ToneSpecification test_tone{};
        test_tone.waveform = WaveformType::SINE;
        test_tone.frequency_hz = 1000.0;
        test_tone.duration_ms = 50;
        test_tone.volume = 0.1;
        test_tone.fade_in_ms = 5;
        test_tone.fade_out_ms = 5;
        test_tone.continuous = false;

        auto handle = playTone(test_tone);
        if (!handle) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        handle->stop();
        return StatusCode::OK;
    }

    bool isOperational() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return initialized_ && operational_;
    }

    double measureLatency() {
        std::lock_guard<std::mutex> lock(mutex_);
#if defined(AP_HAS_SDL3)
        if (!initialized_ || !operational_) {
            return std::numeric_limits<double>::infinity();
        }

        SDL_AudioSpec actual{};
        int sample_frames = 0;
        if (SDL_GetAudioDeviceFormat(
                SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK,
                &actual,
                &sample_frames) &&
            actual.freq > 0 && sample_frames > 0) {
            measured_latency_ms_ =
                static_cast<double>(sample_frames) * 1000.0 /
                static_cast<double>(actual.freq);
        } else {
            measured_latency_ms_ = 10.0;
        }
        return measured_latency_ms_;
#else
        return std::numeric_limits<double>::infinity();
#endif
    }

    bool isLatencyCompliant(int priority_level) const {
        std::lock_guard<std::mutex> lock(mutex_);
        const double latency = measured_latency_ms_;
        const double maximum = priority_level == 0 ? 100.0 :
                               priority_level == 1 ? 200.0 : 500.0;
        return latency <= maximum;
    }

    int registerFaultCallback(
        std::function<void(const std::string& fault_description)> callback) {
        std::lock_guard<std::mutex> lock(mutex_);
        const int callback_id = next_callback_id_++;
        fault_callbacks_[callback_id] = std::move(callback);
        return callback_id;
    }

    bool unregisterFaultCallback(int callback_id) {
        std::lock_guard<std::mutex> lock(mutex_);
        return fault_callbacks_.erase(callback_id) > 0;
    }

    std::map<std::string, double> getTimingMetrics() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return metrics_;
    }

    void setDetailedLogging(bool enable) {
        std::lock_guard<std::mutex> lock(mutex_);
        detailed_logging_ = enable;
    }

private:
    std::unique_ptr<AudioPlaybackHandle> playSamples(std::vector<int16_t> samples,
                                                     bool repeat,
                                                     int repeat_interval_ms,
                                                     double gain,
                                                     int source_sample_rate = 0,
                                                     const std::shared_ptr<AnnunciationDelivery>& delivery = {}) {
#if defined(AP_HAS_SDL3)
        const int source_rate = source_sample_rate > 0 ? source_sample_rate : sample_rate_;
        if (source_rate <= 0 || samples.empty()) {
            return nullptr;
        }

        const int channels = channelCount(format_);
        samples = expandChannels(samples, channels);

        std::lock_guard<std::mutex> lock(mutex_);
        if (!initialized_ || !operational_ || !audio_subsystem_initialized_) {
            return nullptr;
        }

        SDL_AudioSpec requested{};
        requested.freq = source_rate;
        requested.format = SDL_AUDIO_S16;
        requested.channels = channels;
        SDL_AudioStream* stream = SDL_OpenAudioDeviceStream(
            SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK,
            &requested,
            nullptr,
            nullptr);
        if (stream == nullptr) {
            last_error_ = SDL_GetError();
            return nullptr;
        }

        const double effective_gain = muted_ ? 0.0 : volume_ * gain;
        const bool monitor_output = delivery && output_monitor_ && effective_gain > 0.0 &&
            !delivery->outputTime() && !delivery->expired(std::chrono::steady_clock::now()) &&
            containsNonzeroSamples(samples);
        const std::uint64_t payload_fingerprint =
            monitor_output ? fingerprintSamples(samples) : 0;
        const std::size_t sample_count = samples.size();
        auto state = std::make_shared<SystemPlaybackState>(
            stream,
            std::move(samples),
            source_rate,
            channels,
            repeat,
            repeat_interval_ms);
        if (!state->prepare(effective_gain)) {
            state->stop();
            last_error_ = SDL_GetError();
            return nullptr;
        }
        SDL_AudioSpec output_spec{};
        const bool output_format_known =
            SDL_GetAudioStreamFormat(stream, nullptr, &output_spec) &&
            output_spec.freq > 0 && output_spec.channels > 0;
        const SDL_AudioDeviceID output_device_id =
            SDL_GetAudioStreamDevice(stream);
        if (monitor_output && output_device_id != 0 && output_format_known) {
            AudioOutputRequest request;
            request.request_id = nextAudioOutputRequestId();
            request.output_device_id =
                static_cast<std::uint64_t>(output_device_id);
            request.device_type = device_type_;
            request.source_format = format_;
            request.source_sample_rate = source_rate;
            request.output_sample_rate = output_spec.freq;
            request.output_channels = output_spec.channels;
            request.sample_count = sample_count;
            request.payload_fingerprint = payload_fingerprint;
            request.effective_gain = effective_gain;
            request.contains_nonzero_samples = true;
            request.transition_time = delivery->transitionTime();
            state->armOutputMonitor(output_monitor_, request, delivery);
        }
        if (!state->start()) {
            state->stop();
            last_error_ = SDL_GetError();
            return nullptr;
        }

        active_states_.push_back(state);
        updateTimingMetricsLocked(0.0);
        return std::make_unique<SystemPlaybackHandle>(std::move(state));
#else
        static_cast<void>(samples);
        static_cast<void>(repeat);
        static_cast<void>(repeat_interval_ms);
        static_cast<void>(gain);
        static_cast<void>(source_sample_rate);
        static_cast<void>(delivery);
        return nullptr;
#endif
    }

    void updateTimingMetricsLocked(double latency_ms) {
        const double total = metrics_["total_playbacks"];
        const double average = metrics_["average_latency_ms"];
        metrics_["total_playbacks"] = total + 1.0;
        metrics_["average_latency_ms"] =
            ((average * total) + latency_ms) / (total + 1.0);
        metrics_["max_latency_ms"] =
            std::max(metrics_["max_latency_ms"], latency_ms);
        metrics_["min_latency_ms"] =
            std::min(metrics_["min_latency_ms"], latency_ms);
    }

    mutable std::mutex mutex_;
    AudioDeviceType device_type_{AudioDeviceType::COCKPIT_SPEAKER};
    AudioFormat format_{AudioFormat::PCM_16BIT_MONO};
    int sample_rate_{48000};
    int actual_sample_rate_{48000};
    int actual_channels_{1};
    double volume_{0.8};
    bool muted_{false};
    bool initialized_{false};
    bool operational_{false};
    bool detailed_logging_{false};
    double measured_latency_ms_{10.0};
    std::string last_error_;
    std::map<std::string, double> metrics_;
    std::map<int, std::function<void(const std::string&)>> fault_callbacks_;
    int next_callback_id_;
    std::shared_ptr<AudioOutputMonitor> output_monitor_;
#if defined(AP_HAS_SDL3)
    bool audio_subsystem_initialized_{false};
    SDL_AudioDeviceID device_id_{0};
    std::vector<std::weak_ptr<SystemPlaybackState>> active_states_;
#endif
};

SystemAudioHardware::SystemAudioHardware()
    : impl_(std::make_unique<Impl>()) {
}

SystemAudioHardware::~SystemAudioHardware() = default;

StatusCode SystemAudioHardware::initialize(AudioDeviceType device_type,
                                           int sample_rate,
                                           AudioFormat format) {
    return impl_->initialize(device_type, sample_rate, format);
}

StatusCode SystemAudioHardware::shutdown() {
    return impl_->shutdown();
}

AudioDeviceCapabilities SystemAudioHardware::getCapabilities() const {
    return impl_->getCapabilities();
}

AudioDeviceStatus SystemAudioHardware::getStatus() const {
    return impl_->getStatus();
}

std::unique_ptr<AudioPlaybackHandle> SystemAudioHardware::playTone(
    const ToneSpecification& spec) {
    return impl_->playTone(spec);
}

std::unique_ptr<AudioPlaybackHandle> SystemAudioHardware::playPattern(
    const PatternSpecification& pattern) {
    return impl_->playPattern(pattern);
}

std::unique_ptr<AudioPlaybackHandle> SystemAudioHardware::playVoice(
    const VoiceParameters& params) {
    return impl_->playVoice(params);
}

std::unique_ptr<AudioPlaybackHandle> SystemAudioHardware::playPCM(
    const int16_t* buffer,
    int sample_count,
    int sample_rate) {
    return impl_->playPCM(buffer, sample_count, sample_rate);
}

StatusCode SystemAudioHardware::stopAll() {
    return impl_->stopAll();
}

StatusCode SystemAudioHardware::setVolume(double volume) {
    return impl_->setVolume(volume);
}

StatusCode SystemAudioHardware::setMute(bool mute) {
    return impl_->setMute(mute);
}

StatusCode SystemAudioHardware::performBIT(const std::string& test_type) {
    return impl_->performBIT(test_type);
}

bool SystemAudioHardware::isOperational() const {
    return impl_->isOperational();
}

double SystemAudioHardware::measureLatency() {
    return impl_->measureLatency();
}

bool SystemAudioHardware::isLatencyCompliant(int priority_level) const {
    return impl_->isLatencyCompliant(priority_level);
}

int SystemAudioHardware::registerFaultCallback(
    std::function<void(const std::string& fault_description)> callback) {
    return impl_->registerFaultCallback(std::move(callback));
}

bool SystemAudioHardware::unregisterFaultCallback(int callback_id) {
    return impl_->unregisterFaultCallback(callback_id);
}

std::map<std::string, double> SystemAudioHardware::getTimingMetrics() const {
    return impl_->getTimingMetrics();
}

void SystemAudioHardware::setDetailedLogging(bool enable) {
    impl_->setDetailedLogging(enable);
}

} 
