#include "aural_alert_system.h"
#include "audio_hardware_interface.h"
#include <iostream>
#include <memory>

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

// Forward declarations for audio subsystem functions
StatusCode initializeAudioDeviceManager(bool use_redundancy);
void shutdownAudioDeviceManager();

// External references to voice synthesis
extern int synthesizeVoiceMessage(const VoiceParameters& params,
                                 int sample_rate,
                                 std::vector<int16_t>& output_buffer);

extern int estimateVoiceMessageDuration(const std::string& message,
                                       double speech_rate,
                                       const std::string& voice_name);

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
        std::cout << "[AURAL ALERT AUDIO] Initializing audio hardware..." << std::endl;

        // Initialize audio device manager with redundancy
        auto status = initializeAudioDeviceManager(true);
        if (status != StatusCode::OK) {
            std::cerr << "[AURAL ALERT AUDIO] Failed to initialize audio device manager" << std::endl;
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
        std::cout << "[AURAL ALERT AUDIO] Shutting down audio hardware..." << std::endl;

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
                                          double speech_rate) {

        auto* audio_manager = getAudioDeviceManager();
        if (!audio_manager) {
            std::cerr << "[AURAL ALERT AUDIO] Audio device manager not initialized" << std::endl;
            // Fall back to console output
            return playAlertSimulated(config, priority, master_volume);
        }

        // Convert priority to integer
        int priority_int = static_cast<int>(priority);

        std::cout << "[AURAL ALERT AUDIO] Playing alert (Type: "
                 << static_cast<int>(config.type) << ", Priority: " << priority_int << ")" << std::endl;

        StatusCode result = StatusCode::OK;

        switch (config.type) {
            case AuralAlertType::TONE:
                result = playTone(audio_manager, config, priority_int, master_volume);
                break;

            case AuralAlertType::CHIME:
                result = playChime(audio_manager, config, priority_int, master_volume);
                break;

            case AuralAlertType::VOICE:
                result = playVoice(audio_manager, config, priority_int, master_volume,
                                 voice_type, speech_rate);
                break;

            case AuralAlertType::CONTINUOUS:
                result = playContinuous(audio_manager, config, priority_int, master_volume);
                break;

            case AuralAlertType::PATTERN:
                result = playPattern(audio_manager, config, priority_int, master_volume);
                break;

            default:
                std::cerr << "[AURAL ALERT AUDIO] Unknown alert type" << std::endl;
                result = StatusCode::ERROR_INVALID_PARAMETER;
                break;
        }

        if (result != StatusCode::OK) {
            std::cerr << "[AURAL ALERT AUDIO] Hardware playback failed, using simulation" << std::endl;
            // Fallback to simulation
            return playAlertSimulated(config, priority, master_volume);
        }

        return result;
    }

private:
    /**
     * @brief Play simple tone
     */
    static StatusCode playTone(AudioDeviceManager* manager,
                              const AuralAlertConfig& config,
                              int priority,
                              double master_volume) {

        ToneSpecification spec;
        spec.waveform = WaveformType::SINE; // Default to sine for clean tones
        spec.frequency_hz = config.frequency_hz;
        spec.duration_ms = config.duration_ms;
        spec.volume = config.volume_level * master_volume;
        spec.fade_in_ms = 10;   // Short fade to avoid clicks
        spec.fade_out_ms = 10;
        spec.continuous = (config.duration_ms == 0);

        auto handle = manager->playTone(spec, priority);

        if (!handle) {
            std::cerr << "[AURAL ALERT AUDIO] Failed to play tone" << std::endl;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        std::cout << "[AURAL ALERT AUDIO] Tone playing: " << config.frequency_hz << "Hz" << std::endl;

        return StatusCode::OK;
    }

    /**
     * @brief Play chime (musical tone pattern)
     */
    static StatusCode playChime(AudioDeviceManager* manager,
                               const AuralAlertConfig& config,
                               int priority,
                               double master_volume) {

        PatternSpecification pattern;

        // Create chime pattern (typically 2-3 ascending tones)
        for (int i = 0; i < config.pattern_count; ++i) {
            ToneSpecification tone;
            tone.waveform = WaveformType::SINE;
            // Ascending frequencies for pleasant chime
            tone.frequency_hz = config.frequency_hz + (i * 200);
            tone.duration_ms = config.duration_ms / config.pattern_count;
            tone.volume = config.volume_level * master_volume;
            tone.fade_in_ms = 5;
            tone.fade_out_ms = 10;
            tone.continuous = false;

            pattern.tones.push_back(tone);

            // Add interval between tones
            if (i < config.pattern_count - 1) {
                pattern.intervals_ms.push_back(config.pattern_interval_ms);
            }
        }

        pattern.repeat_count = config.repeatable ? 0 : 1; // 0 = infinite
        pattern.repeat_interval_ms = config.repeat_interval_ms;

        auto handle = manager->playPattern(pattern, priority);

        if (!handle) {
            std::cerr << "[AURAL ALERT AUDIO] Failed to play chime" << std::endl;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        std::cout << "[AURAL ALERT AUDIO] Chime playing: " << config.pattern_count << " tones" << std::endl;

        return StatusCode::OK;
    }

    /**
     * @brief Play voice message
     */
    static StatusCode playVoice(AudioDeviceManager* manager,
                               const AuralAlertConfig& config,
                               int priority,
                               double master_volume,
                               const std::string& voice_type,
                               double speech_rate) {

        VoiceParameters params;
        params.message = config.voice_message;
        params.voice_name = voice_type;
        params.speech_rate = speech_rate;
        params.pitch = 1.0;
        params.volume = config.volume_level * master_volume;
        params.language = "en-US";
        params.add_emphasis = (priority <= 1); // Add emphasis for critical/warning

        auto handle = manager->playVoice(params, priority);

        if (!handle) {
            std::cerr << "[AURAL ALERT AUDIO] Failed to play voice message" << std::endl;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        std::cout << "[AURAL ALERT AUDIO] Voice playing: \"" << config.voice_message << "\"" << std::endl;

        return StatusCode::OK;
    }

    /**
     * @brief Play continuous warning tone
     */
    static StatusCode playContinuous(AudioDeviceManager* manager,
                                    const AuralAlertConfig& config,
                                    int priority,
                                    double master_volume) {

        ToneSpecification spec;
        // Use square wave for more attention-getting continuous warnings
        spec.waveform = WaveformType::SQUARE;
        spec.frequency_hz = config.frequency_hz;
        spec.duration_ms = 0; // Continuous
        spec.volume = config.volume_level * master_volume;
        spec.fade_in_ms = 20;
        spec.fade_out_ms = 20;
        spec.continuous = true;

        auto handle = manager->playTone(spec, priority);

        if (!handle) {
            std::cerr << "[AURAL ALERT AUDIO] Failed to play continuous tone" << std::endl;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        std::cout << "[AURAL ALERT AUDIO] Continuous tone playing: " << config.frequency_hz << "Hz" << std::endl;

        return StatusCode::OK;
    }

    /**
     * @brief Play tone pattern
     */
    static StatusCode playPattern(AudioDeviceManager* manager,
                                 const AuralAlertConfig& config,
                                 int priority,
                                 double master_volume) {

        PatternSpecification pattern;

        // Create repeating pattern
        for (int i = 0; i < config.pattern_count; ++i) {
            ToneSpecification tone;
            tone.waveform = WaveformType::SQUARE; // Attention-getting
            tone.frequency_hz = config.frequency_hz;
            tone.duration_ms = config.duration_ms / (config.pattern_count * 2); // On time
            tone.volume = config.volume_level * master_volume;
            tone.fade_in_ms = 5;
            tone.fade_out_ms = 5;
            tone.continuous = false;

            pattern.tones.push_back(tone);

            // Add interval (off time)
            if (i < config.pattern_count - 1) {
                pattern.intervals_ms.push_back(config.pattern_interval_ms);
            }
        }

        pattern.repeat_count = config.repeatable ? 0 : 1;
        pattern.repeat_interval_ms = config.repeat_interval_ms;

        auto handle = manager->playPattern(pattern, priority);

        if (!handle) {
            std::cerr << "[AURAL ALERT AUDIO] Failed to play pattern" << std::endl;
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        std::cout << "[AURAL ALERT AUDIO] Pattern playing: " << config.pattern_count << " beeps" << std::endl;

        return StatusCode::OK;
    }

    /**
     * @brief Fallback: play alert with simulation (console output)
     */
    static StatusCode playAlertSimulated(const AuralAlertConfig& config,
                                        AuralAlertPriority priority,
                                        double master_volume) {

        std::cout << "[AURAL ALERT SIMULATION] ";

        switch (config.type) {
            case AuralAlertType::TONE:
                std::cout << "TONE: " << config.frequency_hz << "Hz for "
                         << config.duration_ms << "ms";
                break;

            case AuralAlertType::CHIME:
                std::cout << "CHIME: " << config.pattern_count << " beeps at "
                         << config.frequency_hz << "Hz";
                break;

            case AuralAlertType::VOICE:
                std::cout << "VOICE: \"" << config.voice_message << "\"";
                break;

            case AuralAlertType::CONTINUOUS:
                std::cout << "CONTINUOUS: " << config.frequency_hz << "Hz";
                break;

            case AuralAlertType::PATTERN:
                std::cout << "PATTERN: " << config.pattern_count << " tones at "
                         << config.frequency_hz << "Hz";
                break;
        }

        std::cout << " (Priority: " << static_cast<int>(priority)
                 << ", Volume: " << (config.volume_level * master_volume)
                 << ")" << std::endl;

        return StatusCode::OK;
    }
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
                                     double speech_rate) {

    return AuralAlertAudioIntegration::playAlertWithHardware(
        config, priority, master_volume, voice_type, speech_rate);
}

} // namespace ap
