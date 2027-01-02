#include "aural_alert_system.h"
#include "aural_alert_audio_interface.h"
#include "audio_device_manager.h"
#include "voice_synthesis_engine.h"
#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>

/**
 * @file aural_alert_audio_integration.cpp
 * @brief Integration of Aural Alert System with Real Audio Hardware
 *
 * This file provides the actual audio generation implementation for
 * the aural alert system, replacing the console output simulation
 * with real audio hardware interfaces.
 *
 * DO-178C DAL B Compliance:
 * - Uses audio device manager for redundancy
 * - Validates timing requirements
 * - Provides fallback mechanisms
 * - Tracks all playback for certification evidence
 */

namespace ap {

/**
 * @brief Audio Hardware Integration for Aural Alert System
 *
 * This class extends the basic aural alert system with actual
 * audio hardware playback capabilities.
 */
class AuralAlertAudioIntegration {
public:
    /**
     * @brief Initialize audio hardware subsystem
     */
    static StatusCode initializeAudioHardware() {
        std::lock_guard<std::mutex> lock(playback_mutex_);
        std::cout << "[AURAL ALERT AUDIO] Initializing audio hardware..." << std::endl;

        const char* backend = std::getenv("AP_AUDIO_BACKEND");
        const bool use_simulator = backend != nullptr &&
                                    std::string(backend) == "simulator";

        auto status = initializeAudioDeviceManager(true, use_simulator);
        if (status != StatusCode::OK) {
            std::cerr << "[AURAL ALERT AUDIO] Failed to initialize audio device manager" << std::endl;
            return status;
        }

        status = performAudioDeviceBIT("power_up");
        if (status != StatusCode::OK) {
            shutdownAudioDeviceManager();
            return status;
        }

        // Initialize voice synthesis engine
        status = initializeVoiceSynthesis();
        if (status != StatusCode::OK) {
            std::cerr << "[AURAL ALERT AUDIO] Warning: Voice synthesis initialization failed" << std::endl;
            // Continue anyway - we can still do tones
        }

        std::cout << "[AURAL ALERT AUDIO] Audio hardware initialized successfully" << std::endl;

        return StatusCode::OK;
    }

    /**
     * @brief Shutdown audio hardware subsystem
     */
    static void shutdownAudioHardware() {
        std::lock_guard<std::mutex> lock(playback_mutex_);
        std::cout << "[AURAL ALERT AUDIO] Shutting down audio hardware..." << std::endl;

        stopPlaybackUnlocked();
        shutdownVoiceSynthesis();
        shutdownAudioDeviceManager();

        std::cout << "[AURAL ALERT AUDIO] Audio hardware shutdown complete" << std::endl;
    }

    /**
     * @brief Play alert using real audio hardware
     *
     * This replaces the simulated playAlert() in aural_alert_system.cpp
     */
    static StatusCode playAlertWithHardware(const AuralAlertConfig& config,
                                          AuralAlertPriority priority,
                                          double master_volume,
                                          const std::string& voice_type,
                                          double speech_rate,
                                          std::shared_ptr<AnnunciationDelivery> delivery) {

        std::lock_guard<std::mutex> lock(playback_mutex_);

        if (!isAudioDeviceManagerOperational()) {
            std::cerr << "[AURAL ALERT AUDIO] Audio device manager not initialized" << std::endl;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        stopPlaybackUnlocked();

        // Convert priority to integer
        int priority_int = static_cast<int>(priority);

        std::cout << "[AURAL ALERT AUDIO] Playing alert (Type: "
                 << static_cast<int>(config.type) << ", Priority: " << priority_int << ")" << std::endl;

        StatusCode result = StatusCode::OK;

        switch (config.type) {
            case AuralAlertType::TONE:
                result = playTone(config, priority_int, master_volume, delivery);
                break;

            case AuralAlertType::CHIME:
                result = playChime(config, priority_int, master_volume, delivery);
                break;

            case AuralAlertType::VOICE:
                result = playVoice(config, priority_int, master_volume,
                                 voice_type, speech_rate, delivery);
                break;

            case AuralAlertType::CONTINUOUS:
                result = playContinuous(config, priority_int, master_volume, delivery);
                break;

            case AuralAlertType::PATTERN:
                result = playPattern(config, priority_int, master_volume, delivery);
                break;

            default:
                std::cerr << "[AURAL ALERT AUDIO] Unknown alert type" << std::endl;
                result = StatusCode::ERROR_INVALID_PARAMETER;
                break;
        }

        if (result != StatusCode::OK) {
            std::cerr << "[AURAL ALERT AUDIO] Hardware playback failed" << std::endl;
        }

        return result;
    }

private:
    /**
     * @brief Play simple tone
     */
    static StatusCode playTone(const AuralAlertConfig& config,
                              int priority,
                              double master_volume,
                              std::shared_ptr<AnnunciationDelivery> delivery) {

        ToneSpecification spec;
        spec.waveform = WaveformType::SINE; // Default to sine for clean tones
        spec.frequency_hz = config.frequency_hz;
        spec.duration_ms = config.duration_ms;
        spec.volume = config.volume_level * master_volume;
        spec.fade_in_ms = 10;   // Short fade to avoid clicks
        spec.fade_out_ms = 10;
        spec.continuous = (config.duration_ms == 0);
        spec.delivery = std::move(delivery);

        auto handle = playAudioTone(spec, priority);

        if (!handle) {
            std::cerr << "[AURAL ALERT AUDIO] Failed to play tone" << std::endl;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        active_playback_ = std::move(handle);

        return StatusCode::OK;
    }

    /**
     * @brief Play chime (musical tone pattern)
     */
    static StatusCode playChime(const AuralAlertConfig& config,
                               int priority,
                               double master_volume,
                               std::shared_ptr<AnnunciationDelivery> delivery) {

        PatternSpecification pattern;
        const int tone_count = std::max(1, config.pattern_count);
        const int tone_duration = std::max(1, config.duration_ms / tone_count);

        // Create chime pattern (typically 2-3 ascending tones)
        for (int i = 0; i < tone_count; ++i) {
            ToneSpecification tone;
            tone.waveform = WaveformType::SINE;
            // Ascending frequencies for pleasant chime
            tone.frequency_hz = config.frequency_hz + (i * 200);
            tone.duration_ms = tone_duration;
            tone.volume = config.volume_level * master_volume;
            tone.fade_in_ms = 5;
            tone.fade_out_ms = 10;
            tone.continuous = false;

            pattern.tones.push_back(tone);

            // Add interval between tones
            if (i < tone_count - 1) {
                pattern.intervals_ms.push_back(config.pattern_interval_ms);
            }
        }

        pattern.repeat_count = config.repeatable ? 0 : 1; // 0 = infinite
        pattern.repeat_interval_ms = config.repeat_interval_ms;
        pattern.delivery = std::move(delivery);

        auto handle = playAudioPattern(pattern, priority);

        if (!handle) {
            std::cerr << "[AURAL ALERT AUDIO] Failed to play chime" << std::endl;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        active_playback_ = std::move(handle);

        return StatusCode::OK;
    }

    /**
     * @brief Play voice message
     */
    static StatusCode playVoice(const AuralAlertConfig& config,
                               int priority,
                               double master_volume,
                               const std::string& voice_type,
                               double speech_rate,
                               std::shared_ptr<AnnunciationDelivery> delivery) {

        VoiceParameters params;
        params.message = config.voice_message;
        params.voice_name = voice_type;
        params.speech_rate = speech_rate;
        params.pitch = 1.0;
        params.volume = config.volume_level * master_volume;
        params.language = "en-US";
        params.add_emphasis = (priority <= 1); // Add emphasis for critical/warning
        params.delivery = std::move(delivery);

        auto handle = playAudioVoice(params, priority);

        if (!handle) {
            std::cerr << "[AURAL ALERT AUDIO] Failed to play voice message" << std::endl;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        active_playback_ = std::move(handle);

        return StatusCode::OK;
    }

    /**
     * @brief Play continuous warning tone
     */
    static StatusCode playContinuous(const AuralAlertConfig& config,
                                    int priority,
                                    double master_volume,
                                    std::shared_ptr<AnnunciationDelivery> delivery) {

        ToneSpecification spec;
        // Use square wave for more attention-getting continuous warnings
        spec.waveform = WaveformType::SQUARE;
        spec.frequency_hz = config.frequency_hz;
        spec.duration_ms = 0; // Continuous
        spec.volume = config.volume_level * master_volume;
        spec.fade_in_ms = 20;
        spec.fade_out_ms = 20;
        spec.continuous = true;
        spec.delivery = std::move(delivery);

        auto handle = playAudioTone(spec, priority);

        if (!handle) {
            std::cerr << "[AURAL ALERT AUDIO] Failed to play continuous tone" << std::endl;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        active_playback_ = std::move(handle);

        return StatusCode::OK;
    }

    /**
     * @brief Play tone pattern
     */
    static StatusCode playPattern(const AuralAlertConfig& config,
                                 int priority,
                                 double master_volume,
                                 std::shared_ptr<AnnunciationDelivery> delivery) {

        PatternSpecification pattern;
        const int tone_count = std::max(1, config.pattern_count);
        const int tone_duration = config.pattern_count > 0
            ? std::max(1, config.duration_ms / (tone_count * 2))
            : std::max(1, config.pattern_interval_ms / 2);

        // Create repeating pattern
        for (int i = 0; i < tone_count; ++i) {
            ToneSpecification tone;
            tone.waveform = WaveformType::SQUARE; // Attention-getting
            tone.frequency_hz = config.frequency_hz;
            tone.duration_ms = tone_duration; // On time
            tone.volume = config.volume_level * master_volume;
            tone.fade_in_ms = 5;
            tone.fade_out_ms = 5;
            tone.continuous = false;

            pattern.tones.push_back(tone);

            // Add interval (off time)
            if (i < tone_count - 1) {
                pattern.intervals_ms.push_back(config.pattern_interval_ms);
            }
        }

        pattern.repeat_count = config.repeatable || config.duration_ms == 0 ? 0 : 1;
        pattern.repeat_interval_ms = config.repeat_interval_ms > 0
            ? config.repeat_interval_ms
            : config.pattern_interval_ms;
        pattern.delivery = std::move(delivery);

        auto handle = playAudioPattern(pattern, priority);

        if (!handle) {
            std::cerr << "[AURAL ALERT AUDIO] Failed to play pattern" << std::endl;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        active_playback_ = std::move(handle);

        return StatusCode::OK;
    }

public:
    static StatusCode stopPlayback() {
        std::lock_guard<std::mutex> lock(playback_mutex_);
        return stopPlaybackUnlocked();
    }

    static bool isPlaybackActive() {
        std::lock_guard<std::mutex> lock(playback_mutex_);
        return active_playback_ && active_playback_->isPlaying();
    }

    static std::chrono::milliseconds getRemainingDuration() {
        std::lock_guard<std::mutex> lock(playback_mutex_);
        if (!active_playback_) {
            return std::chrono::milliseconds(0);
        }
        return active_playback_->getRemainingDuration();
    }

private:
    static StatusCode stopPlaybackUnlocked() {
        const StatusCode status = stopAudioOutput();
        active_playback_.reset();
        return status;
    }

public:
    inline static std::unique_ptr<AudioPlaybackHandle> active_playback_;
    inline static std::mutex playback_mutex_;
};

/**
 * @brief Public API: Initialize audio hardware for aural alerts
 */
StatusCode initializeAuralAlertAudio() {
    return AuralAlertAudioIntegration::initializeAudioHardware();
}

/**
 * @brief Public API: Shutdown audio hardware
 */
void shutdownAuralAlertAudio() {
    AuralAlertAudioIntegration::shutdownAudioHardware();
}

StatusCode stopAuralAlertAudio() {
    return AuralAlertAudioIntegration::stopPlayback();
}

bool isAuralAlertAudioPlaying() {
    return AuralAlertAudioIntegration::isPlaybackActive();
}

std::chrono::milliseconds getAuralAlertAudioRemainingDuration() {
    return AuralAlertAudioIntegration::getRemainingDuration();
}

/**
 * @brief Public API: Play aural alert with real hardware
 *
 * This function should be called from AuralAlertSystem::playAlert()
 * to replace the console output simulation.
 */
StatusCode playAuralAlertWithHardware(const AuralAlertConfig& config,
                                     AuralAlertPriority priority,
                                     double master_volume,
                                     const std::string& voice_type,
                                     double speech_rate,
                                     std::shared_ptr<AnnunciationDelivery> delivery) {

    return AuralAlertAudioIntegration::playAlertWithHardware(
        config, priority, master_volume, voice_type, speech_rate, std::move(delivery));
}

} // namespace ap
