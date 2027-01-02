#ifndef AUDIO_HARDWARE_INTERFACE_H
#define AUDIO_HARDWARE_INTERFACE_H

#include "ap_types.h"
#include "annunciation_delivery.h"
#include <memory>
#include <vector>
#include <map>
#include <chrono>
#include <functional>

namespace ap {

/**
 * @brief Audio output device types
 */
enum class AudioDeviceType {
    COCKPIT_SPEAKER,      // Main cockpit speaker system
    HEADSET_LEFT,         // Left headset channel
    HEADSET_RIGHT,        // Right headset channel
    WARNING_SPEAKER,      // Dedicated warning/alert speaker
    INTERCOM               // Intercom system
};

/**
 * @brief Audio waveform types for tone generation
 */
enum class WaveformType {
    SINE,                 // Pure sine wave
    SQUARE,               // Square wave (harsher, more attention-getting)
    SAWTOOTH,             // Sawtooth wave
    TRIANGLE,             // Triangle wave
    WHITE_NOISE           // White noise for continuous warnings
};

/**
 * @brief Audio sample format
 */
enum class AudioFormat {
    PCM_16BIT_MONO,       // 16-bit PCM, mono
    PCM_16BIT_STEREO,     // 16-bit PCM, stereo
    PCM_24BIT_MONO,       // 24-bit PCM, mono
    PCM_24BIT_STEREO      // 24-bit PCM, stereo
};

/**
 * @brief Audio device capabilities
 */
struct AudioDeviceCapabilities {
    AudioDeviceType device_type;
    std::vector<int> supported_sample_rates;  // e.g., 44100, 48000
    std::vector<AudioFormat> supported_formats;
    int max_channels;
    bool supports_voice_synthesis;
    bool supports_tone_generation;
    double min_latency_ms;    // Minimum achievable latency
    double max_latency_ms;    // Maximum acceptable latency
};

/**
 * @brief Audio device status
 */
struct AudioDeviceStatus {
    bool is_operational;
    bool is_muted;
    double current_volume;
    int active_channels;
    double measured_latency_ms;
    bool latency_compliant;   // Meets DO-178C requirements
    std::chrono::steady_clock::time_point last_health_check;
    std::string error_message;
};

/**
 * @brief Audio tone specification
 */
struct ToneSpecification {
    WaveformType waveform;
    double frequency_hz;
    int duration_ms;
    double volume;            // 0.0 to 1.0
    int fade_in_ms;          // Fade in duration
    int fade_out_ms;         // Fade out duration
    bool continuous;          // Play continuously until stopped
    std::shared_ptr<AnnunciationDelivery> delivery{};
};

/**
 * @brief Audio pattern specification (for alert patterns)
 */
struct PatternSpecification {
    std::vector<ToneSpecification> tones;
    std::vector<int> intervals_ms;  // Silence between tones
    int repeat_count;               // 0 = infinite
    int repeat_interval_ms;         // Delay before repeat
    std::shared_ptr<AnnunciationDelivery> delivery{};
};

/**
 * @brief Voice synthesis parameters
 */
struct VoiceParameters {
    std::string message;
    std::string voice_name;       // e.g., "male", "female", "robotic"
    double speech_rate;           // 0.5 to 2.0 (1.0 = normal)
    double pitch;                 // 0.5 to 2.0 (1.0 = normal)
    double volume;                // 0.0 to 1.0
    std::string language;         // e.g., "en-US"
    bool add_emphasis;            // Add emphasis for critical messages
    std::shared_ptr<AnnunciationDelivery> delivery{};
};

/**
 * @brief Audio playback handle for controlling active audio
 */
class AudioPlaybackHandle {
public:
    virtual ~AudioPlaybackHandle() = default;

    /**
     * @brief Stop the audio playback
     */
    virtual void stop() = 0;

    /**
     * @brief Pause the audio playback
     */
    virtual void pause() = 0;

    /**
     * @brief Resume paused audio playback
     */
    virtual void resume() = 0;

    /**
     * @brief Check if audio is still playing
     */
    virtual bool isPlaying() const = 0;

    /**
     * @brief Get elapsed time since playback started
     */
    virtual std::chrono::milliseconds getElapsedTime() const = 0;

    /**
     * @brief Get estimated remaining duration
     */
    virtual std::chrono::milliseconds getRemainingDuration() const = 0;
};

/**
 * @brief Audio Hardware Interface
 *
 * Provides abstraction layer for audio output hardware to support
 * aural alerts and warnings in the autopilot system.
 *
 * Key features:
 * - Multiple audio output device support
 * - Tone generation with multiple waveforms
 * - Voice synthesis integration
 * - Pattern-based alert playback
 * - DO-178C timing compliance validation
 * - Built-In Test (BIT) capabilities
 * - Hardware fault detection
 *
 * DAL: B (Required for safety-critical aural alerts)
 *
 * DO-178C Requirements:
 * - Latency < 100ms for critical alerts (priority 0)
 * - Latency < 200ms for warning alerts (priority 1)
 * - Latency < 500ms for caution/advisory alerts
 * - Built-In Test execution at power-up
 * - Continuous health monitoring
 * - Fault detection and isolation within 100ms
 */
class AudioHardwareInterface {
public:
    virtual ~AudioHardwareInterface() = default;

    /**
     * @brief Initialize the audio hardware
     * @param device_type Primary audio device to use
     * @param sample_rate Desired sample rate (Hz)
     * @param format Desired audio format
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize(AudioDeviceType device_type,
                                 int sample_rate = 48000,
                                 AudioFormat format = AudioFormat::PCM_16BIT_MONO) = 0;

    /**
     * @brief Shutdown and cleanup audio hardware
     * @return Status code indicating success or failure
     */
    virtual StatusCode shutdown() = 0;

    /**
     * @brief Get audio device capabilities
     * @return Device capabilities structure
     */
    virtual AudioDeviceCapabilities getCapabilities() const = 0;

    /**
     * @brief Get current device status
     * @return Device status structure
     */
    virtual AudioDeviceStatus getStatus() const = 0;

    /**
     * @brief Play a single tone
     * @param spec Tone specification
     * @return Playback handle for controlling the audio
     */
    virtual std::unique_ptr<AudioPlaybackHandle> playTone(const ToneSpecification& spec) = 0;

    /**
     * @brief Play a tone pattern (sequence of tones and silence)
     * @param pattern Pattern specification
     * @return Playback handle for controlling the audio
     */
    virtual std::unique_ptr<AudioPlaybackHandle> playPattern(const PatternSpecification& pattern) = 0;

    /**
     * @brief Play synthesized voice message
     * @param params Voice synthesis parameters
     * @return Playback handle for controlling the audio
     */
    virtual std::unique_ptr<AudioPlaybackHandle> playVoice(const VoiceParameters& params) = 0;

    /**
     * @brief Play audio from PCM buffer
     * @param buffer PCM audio buffer
     * @param sample_count Number of samples in buffer
     * @param sample_rate Sample rate of the audio
     * @return Playback handle for controlling the audio
     */
    virtual std::unique_ptr<AudioPlaybackHandle> playPCM(const int16_t* buffer,
                                                         int sample_count,
                                                         int sample_rate) = 0;

    /**
     * @brief Stop all active audio playback
     * @return Status code indicating success or failure
     */
    virtual StatusCode stopAll() = 0;

    /**
     * @brief Set master volume
     * @param volume Volume level (0.0 to 1.0)
     * @return Status code indicating success or failure
     */
    virtual StatusCode setVolume(double volume) = 0;

    /**
     * @brief Mute/unmute audio output
     * @param mute True to mute, false to unmute
     * @return Status code indicating success or failure
     */
    virtual StatusCode setMute(bool mute) = 0;

    /**
     * @brief Perform Built-In Test (BIT) on audio hardware
     *
     * Tests audio output capability, latency compliance, and
     * hardware functionality. Required for DO-178C certification.
     *
     * @param test_type Type of test: "power_up", "periodic", "on_demand"
     * @return Status code indicating test result
     */
    virtual StatusCode performBIT(const std::string& test_type) = 0;

    /**
     * @brief Check if audio hardware is operational
     *
     * Performs health check to detect hardware faults.
     * Should complete within 100ms per DO-178C requirements.
     *
     * @return True if hardware is operational
     */
    virtual bool isOperational() const = 0;

    /**
     * @brief Measure actual audio latency
     *
     * Measures end-to-end latency from playback request to
     * audio output. Used for DO-178C timing validation.
     *
     * @return Measured latency in milliseconds
     */
    virtual double measureLatency() = 0;

    /**
     * @brief Check if current latency meets DO-178C requirements
     * @param priority_level Alert priority level
     * @return True if latency is compliant
     */
    virtual bool isLatencyCompliant(int priority_level) const = 0;

    /**
     * @brief Register callback for hardware fault detection
     * @param callback Function to call when fault is detected
     * @return Callback ID for later removal
     */
    virtual int registerFaultCallback(
        std::function<void(const std::string& fault_description)> callback) = 0;

    /**
     * @brief Unregister fault callback
     * @param callback_id ID returned from registerFaultCallback
     * @return True if callback was removed
     */
    virtual bool unregisterFaultCallback(int callback_id) = 0;

    /**
     * @brief Get timing metrics for certification evidence
     * @return Map of timing metrics
     */
    virtual std::map<std::string, double> getTimingMetrics() const = 0;

    /**
     * @brief Enable/disable detailed logging for certification
     * @param enable True to enable detailed logging
     */
    virtual void setDetailedLogging(bool enable) = 0;
};

/**
 * @brief Software-based audio hardware simulator
 *
 * Simulates audio hardware for testing and HIL validation.
 * Provides realistic timing behavior and fault injection capabilities.
 */
class SimulatedAudioHardware : public AudioHardwareInterface {
public:
    SimulatedAudioHardware();
    ~SimulatedAudioHardware() override;

    StatusCode initialize(AudioDeviceType device_type,
                         int sample_rate = 48000,
                         AudioFormat format = AudioFormat::PCM_16BIT_MONO) override;

    StatusCode shutdown() override;

    AudioDeviceCapabilities getCapabilities() const override;
    AudioDeviceStatus getStatus() const override;

    std::unique_ptr<AudioPlaybackHandle> playTone(const ToneSpecification& spec) override;
    std::unique_ptr<AudioPlaybackHandle> playPattern(const PatternSpecification& pattern) override;
    std::unique_ptr<AudioPlaybackHandle> playVoice(const VoiceParameters& params) override;
    std::unique_ptr<AudioPlaybackHandle> playPCM(const int16_t* buffer,
                                                 int sample_count,
                                                 int sample_rate) override;

    StatusCode stopAll() override;
    StatusCode setVolume(double volume) override;
    StatusCode setMute(bool mute) override;

    StatusCode performBIT(const std::string& test_type) override;
    bool isOperational() const override;
    double measureLatency() override;
    bool isLatencyCompliant(int priority_level) const override;

    int registerFaultCallback(
        std::function<void(const std::string& fault_description)> callback) override;
    bool unregisterFaultCallback(int callback_id) override;

    std::map<std::string, double> getTimingMetrics() const override;
    void setDetailedLogging(bool enable) override;

    // Simulation-specific methods

    /**
     * @brief Inject simulated hardware fault for testing
     * @param fault_type Type of fault to inject
     * @param duration_ms Duration of fault (0 = permanent until cleared)
     */
    void injectFault(const std::string& fault_type, int duration_ms = 0);

    /**
     * @brief Clear injected faults
     */
    void clearFaults();

    /**
     * @brief Set simulated latency for testing
     * @param latency_ms Simulated latency in milliseconds
     */
    void setSimulatedLatency(double latency_ms);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

class SystemAudioHardware : public AudioHardwareInterface {
public:
    SystemAudioHardware();
    ~SystemAudioHardware() override;

    StatusCode initialize(AudioDeviceType device_type,
                         int sample_rate = 48000,
                         AudioFormat format = AudioFormat::PCM_16BIT_MONO) override;

    StatusCode shutdown() override;

    AudioDeviceCapabilities getCapabilities() const override;
    AudioDeviceStatus getStatus() const override;

    std::unique_ptr<AudioPlaybackHandle> playTone(const ToneSpecification& spec) override;
    std::unique_ptr<AudioPlaybackHandle> playPattern(const PatternSpecification& pattern) override;
    std::unique_ptr<AudioPlaybackHandle> playVoice(const VoiceParameters& params) override;
    std::unique_ptr<AudioPlaybackHandle> playPCM(const int16_t* buffer,
                                                 int sample_count,
                                                 int sample_rate) override;

    StatusCode stopAll() override;
    StatusCode setVolume(double volume) override;
    StatusCode setMute(bool mute) override;

    StatusCode performBIT(const std::string& test_type) override;
    bool isOperational() const override;
    double measureLatency() override;
    bool isLatencyCompliant(int priority_level) const override;

    int registerFaultCallback(
        std::function<void(const std::string& fault_description)> callback) override;
    bool unregisterFaultCallback(int callback_id) override;

    std::map<std::string, double> getTimingMetrics() const override;
    void setDetailedLogging(bool enable) override;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

int generateAudioToneSamples(const ToneSpecification& specification,
                             int sample_rate,
                             std::vector<int16_t>& output);

int generateAudioPatternSamples(const PatternSpecification& pattern,
                                int sample_rate,
                                std::vector<int16_t>& output);

/**
 * @brief Factory function to create audio hardware interface
 *
 * Creates either real hardware interface or simulator based on
 * configuration and platform availability.
 *
 * @param use_simulator Force use of simulator (for testing)
 * @return Unique pointer to audio hardware interface
 */
std::unique_ptr<AudioHardwareInterface> createAudioHardware(bool use_simulator = false);

} // namespace ap

#endif // AUDIO_HARDWARE_INTERFACE_H
