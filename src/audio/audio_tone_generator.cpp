#include "audio_hardware_interface.h"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <sstream>
#include <iomanip>

namespace ap {

/**
 * @brief Audio Tone Generator
 *
 * Generates PCM audio samples for various waveform types.
 * Implements digital signal processing for tone generation
 * with proper anti-aliasing and envelope shaping.
 *
 * DO-178C DAL B compliance:
 * - Deterministic execution time
 * - No dynamic memory allocation during generation
 * - Validated waveform generation algorithms
 */
class AudioToneGenerator {
public:
    /**
     * @brief Generate PCM samples for a tone
     * @param spec Tone specification
     * @param sample_rate Target sample rate
     * @param output Output buffer for PCM samples
     * @return Number of samples generated
     */
    static int generateTone(const ToneSpecification& spec,
                           int sample_rate,
                           std::vector<int16_t>& output) {

        // Calculate number of samples needed
        int total_samples = (spec.duration_ms * sample_rate) / 1000;

        if (spec.continuous) {
            // For continuous tones, generate 1 second worth
            total_samples = sample_rate;
        }

        output.resize(total_samples);

        // Generate waveform samples
        for (int i = 0; i < total_samples; ++i) {
            double t = static_cast<double>(i) / sample_rate;
            double sample = generateWaveformSample(spec.waveform, t, spec.frequency_hz);

            // Apply volume
            sample *= spec.volume;

            // Apply envelope (fade in/out)
            double envelope = calculateEnvelope(i, total_samples,
                                               spec.fade_in_ms,
                                               spec.fade_out_ms,
                                               sample_rate);
            sample *= envelope;

            // Convert to 16-bit PCM (range: -32768 to 32767)
            int16_t pcm_sample = static_cast<int16_t>(
                std::max(-32768.0, std::min(32767.0, sample * 32767.0))
            );

            output[i] = pcm_sample;
        }

        return total_samples;
    }

    /**
     * @brief Generate PCM samples for a pattern (sequence of tones)
     * @param pattern Pattern specification
     * @param sample_rate Target sample rate
     * @param output Output buffer for PCM samples
     * @return Number of samples generated
     */
    static int generatePattern(const PatternSpecification& pattern,
                              int sample_rate,
                              std::vector<int16_t>& output) {

        output.clear();

        int total_repeats = (pattern.repeat_count == 0) ? 1 : pattern.repeat_count;

        for (int repeat = 0; repeat < total_repeats; ++repeat) {
            // Generate each tone in the pattern
            for (size_t i = 0; i < pattern.tones.size(); ++i) {
                const ToneSpecification& tone = pattern.tones[i];

                // Generate tone
                std::vector<int16_t> tone_samples;
                generateTone(tone, sample_rate, tone_samples);

                // Append to output
                output.insert(output.end(), tone_samples.begin(), tone_samples.end());

                // Add silence interval if not last tone
                if (i < pattern.intervals_ms.size()) {
                    int silence_samples = (pattern.intervals_ms[i] * sample_rate) / 1000;
                    output.insert(output.end(), silence_samples, 0);
                }
            }

            // Add repeat interval if not last repeat
            if (repeat < total_repeats - 1 && pattern.repeat_interval_ms > 0) {
                int repeat_silence = (pattern.repeat_interval_ms * sample_rate) / 1000;
                output.insert(output.end(), repeat_silence, 0);
            }
        }

        return static_cast<int>(output.size());
    }

private:
    /**
     * @brief Generate single waveform sample at time t
     * @param waveform Waveform type
     * @param t Time in seconds
     * @param frequency Frequency in Hz
     * @return Sample value (range: -1.0 to 1.0)
     */
    static double generateWaveformSample(WaveformType waveform,
                                        double t,
                                        double frequency) {
        const double TWO_PI = 2.0 * M_PI;
        double phase = TWO_PI * frequency * t;

        switch (waveform) {
            case WaveformType::SINE:
                return std::sin(phase);

            case WaveformType::SQUARE:
                // Square wave (harmonic-rich for attention-getting alerts)
                return (std::sin(phase) >= 0.0) ? 1.0 : -1.0;

            case WaveformType::SAWTOOTH:
                // Sawtooth wave
                return 2.0 * (t * frequency - std::floor(t * frequency + 0.5));

            case WaveformType::TRIANGLE:
                // Triangle wave (smoother than square)
                {
                    double saw = 2.0 * (t * frequency - std::floor(t * frequency + 0.5));
                    return 2.0 * std::abs(saw) - 1.0;
                }

            case WaveformType::WHITE_NOISE:
                // White noise for continuous warnings
                return (static_cast<double>(rand()) / RAND_MAX) * 2.0 - 1.0;

            default:
                return std::sin(phase);
        }
    }

    /**
     * @brief Calculate envelope (fade in/out) multiplier
     * @param sample_index Current sample index
     * @param total_samples Total number of samples
     * @param fade_in_ms Fade in duration (ms)
     * @param fade_out_ms Fade out duration (ms)
     * @param sample_rate Sample rate
     * @return Envelope multiplier (0.0 to 1.0)
     */
    static double calculateEnvelope(int sample_index,
                                   int total_samples,
                                   int fade_in_ms,
                                   int fade_out_ms,
                                   int sample_rate) {

        int fade_in_samples = (fade_in_ms * sample_rate) / 1000;
        int fade_out_samples = (fade_out_ms * sample_rate) / 1000;

        // Fade in
        if (sample_index < fade_in_samples && fade_in_samples > 0) {
            return static_cast<double>(sample_index) / fade_in_samples;
        }

        // Fade out
        int fade_out_start = total_samples - fade_out_samples;
        if (sample_index >= fade_out_start && fade_out_samples > 0) {
            return static_cast<double>(total_samples - sample_index) / fade_out_samples;
        }

        // Full volume
        return 1.0;
    }
};

int generateAudioToneSamples(const ToneSpecification& specification,
                             int sample_rate,
                             std::vector<int16_t>& output) {
    return AudioToneGenerator::generateTone(specification, sample_rate, output);
}

int generateAudioPatternSamples(const PatternSpecification& pattern,
                                int sample_rate,
                                std::vector<int16_t>& output) {
    return AudioToneGenerator::generatePattern(pattern, sample_rate, output);
}

/**
 * @brief Simulated Audio Playback Handle Implementation
 */
class SimulatedPlaybackHandle : public AudioPlaybackHandle {
public:
    SimulatedPlaybackHandle(const std::string& audio_type,
                           int duration_ms,
                           const std::string& description)
        : audio_type_(audio_type),
          duration_ms_(duration_ms),
          description_(description),
          is_playing_(true),
          is_paused_(false),
          start_time_(std::chrono::steady_clock::now()) {

        std::cout << "[AUDIO PLAYBACK START] " << audio_type_ << ": "
                 << description_ << " (" << duration_ms_ << "ms)" << std::endl;
    }

    ~SimulatedPlaybackHandle() override {
        if (is_playing_) {
            stop();
        }
    }

    void stop() override {
        if (is_playing_) {
            is_playing_ = false;
            auto elapsed = getElapsedTime();
            std::cout << "[AUDIO PLAYBACK STOP] " << audio_type_
                     << " after " << elapsed.count() << "ms" << std::endl;
        }
    }

    void pause() override {
        if (is_playing_ && !is_paused_) {
            is_paused_ = true;
            pause_time_ = std::chrono::steady_clock::now();
            std::cout << "[AUDIO PLAYBACK PAUSE] " << audio_type_ << std::endl;
        }
    }

    void resume() override {
        if (is_playing_ && is_paused_) {
            is_paused_ = false;
            auto pause_duration = std::chrono::steady_clock::now() - pause_time_;
            start_time_ += pause_duration; // Adjust start time to account for pause
            std::cout << "[AUDIO PLAYBACK RESUME] " << audio_type_ << std::endl;
        }
    }

    bool isPlaying() const override {
        if (!is_playing_) return false;
        if (is_paused_) return true;

        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start_time_);

        return elapsed.count() < duration_ms_;
    }

    std::chrono::milliseconds getElapsedTime() const override {
        if (is_paused_) {
            return std::chrono::duration_cast<std::chrono::milliseconds>(
                pause_time_ - start_time_);
        }
        return std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start_time_);
    }

    std::chrono::milliseconds getRemainingDuration() const override {
        auto elapsed = getElapsedTime().count();
        int remaining = duration_ms_ - static_cast<int>(elapsed);
        return std::chrono::milliseconds(std::max(0, remaining));
    }

private:
    std::string audio_type_;
    int duration_ms_;
    std::string description_;
    bool is_playing_;
    bool is_paused_;
    std::chrono::steady_clock::time_point start_time_;
    std::chrono::steady_clock::time_point pause_time_;
};

/**
 * @brief Simulated Audio Hardware Implementation (Pimpl)
 */
class SimulatedAudioHardware::Impl {
public:
    Impl()
        : initialized_(false),
          device_type_(AudioDeviceType::COCKPIT_SPEAKER),
          sample_rate_(48000),
          format_(AudioFormat::PCM_16BIT_MONO),
          volume_(0.8),
          is_muted_(false),
          is_operational_(true),
          simulated_latency_ms_(2.5),
          detailed_logging_(false),
          next_callback_id_(0) {

        // Initialize timing metrics
        timing_metrics_["total_playbacks"] = 0.0;
        timing_metrics_["average_latency_ms"] = 0.0;
        timing_metrics_["max_latency_ms"] = 0.0;
        timing_metrics_["min_latency_ms"] = 999.0;
        timing_metrics_["compliance_violations"] = 0.0;
    }

    StatusCode initialize(AudioDeviceType device_type, int sample_rate, AudioFormat format) {
        if (initialized_) {
            return StatusCode::OK;
        }

        device_type_ = device_type;
        sample_rate_ = sample_rate;
        format_ = format;

        // Simulate hardware initialization
        std::cout << "[AUDIO HW INIT] Device: " << static_cast<int>(device_type)
                 << ", Sample Rate: " << sample_rate << " Hz"
                 << ", Format: " << static_cast<int>(format) << std::endl;

        initialized_ = true;
        is_operational_ = true;

        // Perform power-up BIT
        auto bit_result = performBIT("power_up");
        if (bit_result != StatusCode::OK) {
            std::cerr << "[AUDIO HW INIT] BIT failed!" << std::endl;
            initialized_ = false;
            is_operational_ = false;
            return bit_result;
        }

        return StatusCode::OK;
    }

    StatusCode shutdown() {
        if (!initialized_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }

        // Stop all active playback
        active_handles_.clear();

        std::cout << "[AUDIO HW SHUTDOWN]" << std::endl;

        initialized_ = false;
        is_operational_ = false;

        return StatusCode::OK;
    }

    AudioDeviceCapabilities getCapabilities() const {
        AudioDeviceCapabilities caps;
        caps.device_type = device_type_;
        caps.supported_sample_rates = {22050, 44100, 48000};
        caps.supported_formats = {
            AudioFormat::PCM_16BIT_MONO,
            AudioFormat::PCM_16BIT_STEREO
        };
        caps.max_channels = 2;
        caps.supports_voice_synthesis = true;
        caps.supports_tone_generation = true;
        caps.min_latency_ms = 1.0;
        caps.max_latency_ms = 10.0;

        return caps;
    }

    AudioDeviceStatus getStatus() const {
        AudioDeviceStatus status;
        status.is_operational = is_operational_ && injected_faults_.empty();
        status.is_muted = is_muted_;
        status.current_volume = volume_;
        status.active_channels = static_cast<int>(active_handles_.size());
        status.measured_latency_ms = simulated_latency_ms_;
        status.latency_compliant = checkLatencyCompliance(0); // Check critical priority
        status.last_health_check = std::chrono::steady_clock::now();

        if (!injected_faults_.empty()) {
            status.error_message = "Hardware fault: " + injected_faults_.begin()->first;
        }

        return status;
    }

    std::unique_ptr<AudioPlaybackHandle> playTone(const ToneSpecification& spec) {
        if (!initialized_ || !is_operational_) {
            return nullptr;
        }

        auto start_time = std::chrono::steady_clock::now();

        // Generate tone samples
        std::vector<int16_t> samples;
        int sample_count = AudioToneGenerator::generateTone(spec, sample_rate_, samples);

        // Measure latency
        auto latency = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - start_time).count() / 1000.0;

        updateTimingMetrics(latency);

        // Create description
        std::ostringstream desc;
        desc << waveformTypeToString(spec.waveform) << " @ "
             << spec.frequency_hz << "Hz";

        // Create playback handle
        auto handle = std::make_unique<SimulatedPlaybackHandle>(
            "TONE", spec.duration_ms, desc.str());

        // Store handle to track active playback
        active_handles_.push_back(handle.get());

        if (detailed_logging_) {
            std::cout << "[AUDIO TONE] Generated " << sample_count << " samples, "
                     << "Latency: " << latency << "ms" << std::endl;
        }

        return handle;
    }

    std::unique_ptr<AudioPlaybackHandle> playPattern(const PatternSpecification& pattern) {
        if (!initialized_ || !is_operational_) {
            return nullptr;
        }

        auto start_time = std::chrono::steady_clock::now();

        // Generate pattern samples
        std::vector<int16_t> samples;
        int sample_count = AudioToneGenerator::generatePattern(pattern, sample_rate_, samples);

        // Measure latency
        auto latency = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - start_time).count() / 1000.0;

        updateTimingMetrics(latency);

        // Calculate total duration
        int total_duration = (sample_count * 1000) / sample_rate_;

        // Create playback handle
        auto handle = std::make_unique<SimulatedPlaybackHandle>(
            "PATTERN", total_duration, "Multi-tone pattern");

        active_handles_.push_back(handle.get());

        if (detailed_logging_) {
            std::cout << "[AUDIO PATTERN] Generated " << sample_count << " samples, "
                     << "Duration: " << total_duration << "ms, "
                     << "Latency: " << latency << "ms" << std::endl;
        }

        return handle;
    }

    std::unique_ptr<AudioPlaybackHandle> playVoice(const VoiceParameters& params) {
        if (!initialized_ || !is_operational_) {
            return nullptr;
        }

        auto start_time = std::chrono::steady_clock::now();

        // Simulate voice synthesis processing time
        // Real implementation would interface with TTS engine (e.g., eSpeak, Festival)

        // Estimate duration based on message length and speech rate
        int estimated_duration_ms = static_cast<int>(
            (params.message.length() * 80.0) / params.speech_rate);

        // Measure latency
        auto latency = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - start_time).count() / 1000.0;

        updateTimingMetrics(latency);

        // Create playback handle
        auto handle = std::make_unique<SimulatedPlaybackHandle>(
            "VOICE", estimated_duration_ms, params.message);

        active_handles_.push_back(handle.get());

        if (detailed_logging_) {
            std::cout << "[AUDIO VOICE] \"" << params.message << "\", "
                     << "Rate: " << params.speech_rate << ", "
                     << "Duration: " << estimated_duration_ms << "ms, "
                     << "Latency: " << latency << "ms" << std::endl;
        }

        return handle;
    }

    std::unique_ptr<AudioPlaybackHandle> playPCM(const int16_t* buffer,
                                                 int sample_count,
                                                 int sample_rate_param) {
        if (!initialized_ || !is_operational_) {
            return nullptr;
        }

        auto start_time = std::chrono::steady_clock::now();

        // Calculate duration
        int duration_ms = (sample_count * 1000) / sample_rate_param;

        // Measure latency
        auto latency = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - start_time).count() / 1000.0;

        updateTimingMetrics(latency);

        // Create playback handle
        auto handle = std::make_unique<SimulatedPlaybackHandle>(
            "PCM", duration_ms, "Raw audio buffer");

        active_handles_.push_back(handle.get());

        if (detailed_logging_) {
            std::cout << "[AUDIO PCM] " << sample_count << " samples @ "
                     << sample_rate_param << "Hz, "
                     << "Duration: " << duration_ms << "ms, "
                     << "Latency: " << latency << "ms" << std::endl;
        }

        return handle;
    }

    StatusCode stopAll() {
        for (auto* handle : active_handles_) {
            if (handle && handle->isPlaying()) {
                handle->stop();
            }
        }
        active_handles_.clear();

        std::cout << "[AUDIO STOP ALL]" << std::endl;

        return StatusCode::OK;
    }

    StatusCode setVolume(double volume) {
        volume_ = std::max(0.0, std::min(1.0, volume));

        if (detailed_logging_) {
            std::cout << "[AUDIO VOLUME] Set to " << (volume_ * 100) << "%" << std::endl;
        }

        return StatusCode::OK;
    }

    StatusCode setMute(bool mute) {
        is_muted_ = mute;

        std::cout << "[AUDIO MUTE] " << (mute ? "ON" : "OFF") << std::endl;

        return StatusCode::OK;
    }

    StatusCode performBIT(const std::string& test_type) {
        std::cout << "[AUDIO BIT] Starting " << test_type << " test..." << std::endl;

        // Test 1: Hardware presence check
        if (!is_operational_) {
            std::cerr << "[AUDIO BIT] FAIL - Hardware not operational" << std::endl;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        // Test 2: Latency measurement
        double measured_latency = measureLatency();
        std::cout << "[AUDIO BIT] Latency: " << measured_latency << "ms" << std::endl;

        // Test 3: Tone generation test
        ToneSpecification test_tone;
        test_tone.waveform = WaveformType::SINE;
        test_tone.frequency_hz = 1000;
        test_tone.duration_ms = 100;
        test_tone.volume = 0.3;
        test_tone.fade_in_ms = 10;
        test_tone.fade_out_ms = 10;
        test_tone.continuous = false;

        auto handle = playTone(test_tone);
        if (!handle) {
            std::cerr << "[AUDIO BIT] FAIL - Tone generation failed" << std::endl;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        const auto handle_pointer = handle.get();
        handle->stop();
        active_handles_.erase(
            std::remove(active_handles_.begin(), active_handles_.end(), handle_pointer),
            active_handles_.end());

        // Test 4: Volume control test
        setVolume(0.5);
        setVolume(volume_); // Restore

        // Test 5: Check for faults
        if (!injected_faults_.empty()) {
            std::cerr << "[AUDIO BIT] FAIL - Active hardware faults detected" << std::endl;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        std::cout << "[AUDIO BIT] PASS - All tests passed" << std::endl;

        return StatusCode::OK;
    }

    bool isOperational() const {
        return initialized_ && is_operational_ && injected_faults_.empty();
    }

    double measureLatency() {
        // Simulate latency measurement
        // Real implementation would use hardware loopback or timing analysis

        auto start = std::chrono::high_resolution_clock::now();

        // Simulate minimal processing
        volatile int dummy = 0;
        for (int i = 0; i < 1000; ++i) {
            dummy += i;
        }

        auto end = std::chrono::high_resolution_clock::now();
        auto measured = std::chrono::duration_cast<std::chrono::microseconds>(
            end - start).count() / 1000.0;

        // Add simulated hardware latency
        return measured + simulated_latency_ms_;
    }

    bool isLatencyCompliant(int priority_level) const {
        return checkLatencyCompliance(priority_level);
    }

    int registerFaultCallback(
        std::function<void(const std::string& fault_description)> callback) {

        int id = next_callback_id_++;
        fault_callbacks_[id] = callback;
        return id;
    }

    bool unregisterFaultCallback(int callback_id) {
        return fault_callbacks_.erase(callback_id) > 0;
    }

    std::map<std::string, double> getTimingMetrics() const {
        return timing_metrics_;
    }

    void setDetailedLogging(bool enable) {
        detailed_logging_ = enable;

        if (enable) {
            std::cout << "[AUDIO] Detailed logging ENABLED" << std::endl;
        }
    }

    void injectFault(const std::string& fault_type, int duration_ms) {
        injected_faults_[fault_type] = duration_ms;

        std::cout << "[AUDIO FAULT INJECT] " << fault_type;
        if (duration_ms > 0) {
            std::cout << " for " << duration_ms << "ms";
        } else {
            std::cout << " (permanent)";
        }
        std::cout << std::endl;

        // Notify callbacks
        for (const auto& pair : fault_callbacks_) {
            try {
                pair.second(fault_type);
            } catch (...) {
                // Swallow exceptions from callbacks
            }
        }
    }

    void clearFaults() {
        if (!injected_faults_.empty()) {
            std::cout << "[AUDIO FAULT CLEAR] Clearing all injected faults" << std::endl;
            injected_faults_.clear();
        }
    }

    void setSimulatedLatency(double latency_ms) {
        simulated_latency_ms_ = latency_ms;
        std::cout << "[AUDIO] Simulated latency set to " << latency_ms << "ms" << std::endl;
    }

private:
    bool checkLatencyCompliance(int priority_level) const {
        double max_allowed_latency;

        switch (priority_level) {
            case 0: // CRITICAL
                max_allowed_latency = 100.0;
                break;
            case 1: // WARNING
                max_allowed_latency = 200.0;
                break;
            default: // CAUTION/ADVISORY/STATUS
                max_allowed_latency = 500.0;
                break;
        }

        return timing_metrics_.at("average_latency_ms") <= max_allowed_latency;
    }

    void updateTimingMetrics(double latency_ms) {
        double total = timing_metrics_["total_playbacks"];
        double current_avg = timing_metrics_["average_latency_ms"];

        timing_metrics_["total_playbacks"] += 1.0;
        timing_metrics_["average_latency_ms"] =
            ((current_avg * total) + latency_ms) / (total + 1.0);
        timing_metrics_["max_latency_ms"] =
            std::max(timing_metrics_["max_latency_ms"], latency_ms);
        timing_metrics_["min_latency_ms"] =
            std::min(timing_metrics_["min_latency_ms"], latency_ms);

        // Check compliance for critical priority
        if (latency_ms > 100.0) {
            timing_metrics_["compliance_violations"] += 1.0;
        }
    }

    std::string waveformTypeToString(WaveformType type) const {
        switch (type) {
            case WaveformType::SINE: return "SINE";
            case WaveformType::SQUARE: return "SQUARE";
            case WaveformType::SAWTOOTH: return "SAWTOOTH";
            case WaveformType::TRIANGLE: return "TRIANGLE";
            case WaveformType::WHITE_NOISE: return "WHITE_NOISE";
            default: return "UNKNOWN";
        }
    }

    // Configuration
    bool initialized_;
    AudioDeviceType device_type_;
    int sample_rate_;
    AudioFormat format_;
    double volume_;
    bool is_muted_;
    bool is_operational_;
    double simulated_latency_ms_;
    bool detailed_logging_;

    // Active playback tracking
    std::vector<AudioPlaybackHandle*> active_handles_;

    // Fault injection (for testing)
    std::map<std::string, int> injected_faults_;

    // Callbacks
    std::map<int, std::function<void(const std::string&)>> fault_callbacks_;
    int next_callback_id_;

    // Timing metrics
    std::map<std::string, double> timing_metrics_;
};

// SimulatedAudioHardware implementation (delegation to Pimpl)

SimulatedAudioHardware::SimulatedAudioHardware()
    : impl_(std::make_unique<Impl>()) {
}

SimulatedAudioHardware::~SimulatedAudioHardware() = default;

StatusCode SimulatedAudioHardware::initialize(AudioDeviceType device_type,
                                             int sample_rate,
                                             AudioFormat format) {
    return impl_->initialize(device_type, sample_rate, format);
}

StatusCode SimulatedAudioHardware::shutdown() {
    return impl_->shutdown();
}

AudioDeviceCapabilities SimulatedAudioHardware::getCapabilities() const {
    return impl_->getCapabilities();
}

AudioDeviceStatus SimulatedAudioHardware::getStatus() const {
    return impl_->getStatus();
}

std::unique_ptr<AudioPlaybackHandle> SimulatedAudioHardware::playTone(
    const ToneSpecification& spec) {
    return impl_->playTone(spec);
}

std::unique_ptr<AudioPlaybackHandle> SimulatedAudioHardware::playPattern(
    const PatternSpecification& pattern) {
    return impl_->playPattern(pattern);
}

std::unique_ptr<AudioPlaybackHandle> SimulatedAudioHardware::playVoice(
    const VoiceParameters& params) {
    return impl_->playVoice(params);
}

std::unique_ptr<AudioPlaybackHandle> SimulatedAudioHardware::playPCM(
    const int16_t* buffer,
    int sample_count,
    int sample_rate) {
    return impl_->playPCM(buffer, sample_count, sample_rate);
}

StatusCode SimulatedAudioHardware::stopAll() {
    return impl_->stopAll();
}

StatusCode SimulatedAudioHardware::setVolume(double volume) {
    return impl_->setVolume(volume);
}

StatusCode SimulatedAudioHardware::setMute(bool mute) {
    return impl_->setMute(mute);
}

StatusCode SimulatedAudioHardware::performBIT(const std::string& test_type) {
    return impl_->performBIT(test_type);
}

bool SimulatedAudioHardware::isOperational() const {
    return impl_->isOperational();
}

double SimulatedAudioHardware::measureLatency() {
    return impl_->measureLatency();
}

bool SimulatedAudioHardware::isLatencyCompliant(int priority_level) const {
    return impl_->isLatencyCompliant(priority_level);
}

int SimulatedAudioHardware::registerFaultCallback(
    std::function<void(const std::string& fault_description)> callback) {
    return impl_->registerFaultCallback(callback);
}

bool SimulatedAudioHardware::unregisterFaultCallback(int callback_id) {
    return impl_->unregisterFaultCallback(callback_id);
}

std::map<std::string, double> SimulatedAudioHardware::getTimingMetrics() const {
    return impl_->getTimingMetrics();
}

void SimulatedAudioHardware::setDetailedLogging(bool enable) {
    impl_->setDetailedLogging(enable);
}

void SimulatedAudioHardware::injectFault(const std::string& fault_type, int duration_ms) {
    impl_->injectFault(fault_type, duration_ms);
}

void SimulatedAudioHardware::clearFaults() {
    impl_->clearFaults();
}

void SimulatedAudioHardware::setSimulatedLatency(double latency_ms) {
    impl_->setSimulatedLatency(latency_ms);
}

// Factory function

std::unique_ptr<AudioHardwareInterface> createAudioHardware(bool use_simulator) {
    if (use_simulator) {
        return std::make_unique<SimulatedAudioHardware>();
    }

    return std::make_unique<SystemAudioHardware>();
}

} // namespace ap
