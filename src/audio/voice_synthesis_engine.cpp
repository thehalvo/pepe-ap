#include "audio_hardware_interface.h"
#include <sstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <vector>

namespace ap {

/**
 * @brief Voice Synthesis Engine
 *
 * Provides text-to-speech (TTS) capabilities for aural alerts.
 * In a production system, this would interface with:
 * - eSpeak (open source, lightweight)
 * - Festival (high quality, open source)
 * - Commercial TTS engines (NaturalReader, AWS Polly, etc.)
 * - Dedicated avionics TTS hardware
 *
 * DO-178C DAL B Requirements:
 * - Deterministic voice generation timing
 * - Latency validation (< 200ms for warning messages)
 * - Phoneme accuracy verification
 * - Message clarity validation
 * - Fallback to tones if synthesis fails
 *
 * This implementation provides a simulation layer that models
 * realistic TTS behavior including:
 * - Voice parameter adjustment
 * - Duration estimation
 * - Prosody control (emphasis, pitch, rate)
 * - Message queuing and prioritization
 */
class VoiceSynthesisEngine {
public:
    VoiceSynthesisEngine()
        : initialized_(false),
          default_voice_("female"),
          default_rate_(1.0),
          default_pitch_(1.0),
          default_volume_(0.8) {
    }

    StatusCode initialize() {
        if (initialized_) {
            return StatusCode::OK;
        }

        std::cout << "[VOICE ENGINE] Initializing TTS engine..." << std::endl;

        // In production, would initialize actual TTS engine
        // Examples:
        // - Load voice models
        // - Initialize speech synthesis library
        // - Verify voice files are present
        // - Perform voice quality tests

        // Load available voices
        loadAvailableVoices();

        // Validate default voice
        if (available_voices_.find(default_voice_) == available_voices_.end()) {
            std::cerr << "[VOICE ENGINE] Warning: Default voice not available" << std::endl;
            if (!available_voices_.empty()) {
                default_voice_ = available_voices_.begin()->first;
                std::cout << "[VOICE ENGINE] Using fallback voice: " << default_voice_ << std::endl;
            }
        }

        initialized_ = true;

        std::cout << "[VOICE ENGINE] Initialization complete. "
                 << available_voices_.size() << " voices available." << std::endl;

        return StatusCode::OK;
    }

    /**
     * @brief Synthesize voice message and return PCM audio
     * @param params Voice parameters
     * @param sample_rate Target sample rate
     * @param output_buffer Output PCM buffer
     * @return Number of samples generated
     */
    int synthesizeMessage(const VoiceParameters& params,
                         int sample_rate,
                         std::vector<int16_t>& output_buffer) {

        if (!initialized_) {
            std::cerr << "[VOICE ENGINE] Not initialized!" << std::endl;
            return 0;
        }

        auto start_time = std::chrono::steady_clock::now();

        std::cout << "[VOICE SYNTHESIS] \"" << params.message << "\"" << std::endl;
        std::cout << "  Voice: " << params.voice_name
                 << ", Rate: " << params.speech_rate
                 << ", Pitch: " << params.pitch
                 << ", Volume: " << params.volume << std::endl;

        // Validate voice selection
        std::string selected_voice = params.voice_name;
        if (available_voices_.find(selected_voice) == available_voices_.end()) {
            std::cout << "  (Voice not available, using default: " << default_voice_ << ")" << std::endl;
            selected_voice = default_voice_;
        }

        // Get voice characteristics
        const VoiceProfile& profile = available_voices_[selected_voice];

        // Calculate estimated duration
        int duration_ms = estimateMessageDuration(params.message,
                                                  params.speech_rate,
                                                  profile);

        // Calculate required samples
        int sample_count = (duration_ms * sample_rate) / 1000;
        output_buffer.resize(sample_count);

        // In production: Call actual TTS engine
        // Example pseudo-code:
        //   tts_engine->setVoice(selected_voice);
        //   tts_engine->setRate(params.speech_rate);
        //   tts_engine->setPitch(params.pitch);
        //   tts_engine->synthesize(params.message, output_buffer.data(), sample_count);

        // For simulation: Generate placeholder audio
        // In a real implementation, this would be actual speech synthesis
        generateSimulatedSpeech(params, sample_rate, output_buffer);

        auto end_time = std::chrono::steady_clock::now();
        auto synthesis_time = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time);

        std::cout << "  Duration: " << duration_ms << "ms"
                 << ", Synthesis time: " << synthesis_time.count() << "ms"
                 << ", Samples: " << sample_count << std::endl;

        // Validate synthesis latency (DO-178C requirement)
        if (synthesis_time.count() > 200) {
            std::cerr << "[VOICE ENGINE] WARNING: Synthesis latency exceeds 200ms requirement ("
                     << synthesis_time.count() << "ms)" << std::endl;
        }

        return sample_count;
    }

    /**
     * @brief Estimate message duration in milliseconds
     * @param message Text message
     * @param speech_rate Speech rate multiplier
     * @param profile Voice profile
     * @return Estimated duration in milliseconds
     */
    int estimateMessageDuration(const std::string& message,
                               double speech_rate,
                               const VoiceProfile& profile) const {

        // Average speaking rate: 150-160 words per minute (typical)
        // Average word length: 5 characters
        // Average syllables per word: 2
        // Average duration per syllable: 200-250ms

        int character_count = static_cast<int>(message.length());
        int word_count = countWords(message);
        int syllable_count = estimateSyllables(message);

        // Base duration calculation
        // Using syllables as primary metric for aviation voice alerts
        double base_duration_ms = syllable_count * profile.ms_per_syllable;

        // Add pauses for punctuation
        int comma_count = std::count(message.begin(), message.end(), ',');
        int period_count = std::count(message.begin(), message.end(), '.');
        int exclamation_count = std::count(message.begin(), message.end(), '!');

        base_duration_ms += comma_count * 150.0;        // Short pause
        base_duration_ms += period_count * 300.0;       // Medium pause
        base_duration_ms += exclamation_count * 200.0;  // Emphasis pause

        // Adjust for speech rate
        double adjusted_duration_ms = base_duration_ms / speech_rate;

        // Add minimum processing time
        adjusted_duration_ms += 50.0;

        return static_cast<int>(adjusted_duration_ms);
    }

    /**
     * @brief Get list of available voices
     * @return Map of voice names to profiles
     */
    std::map<std::string, VoiceProfile> getAvailableVoices() const {
        return available_voices_;
    }

    /**
     * @brief Set default voice parameters
     */
    void setDefaults(const std::string& voice, double rate, double pitch, double volume) {
        default_voice_ = voice;
        default_rate_ = rate;
        default_pitch_ = pitch;
        default_volume_ = volume;
    }

private:
    /**
     * @brief Voice profile characteristics
     */
    struct VoiceProfile {
        std::string name;
        std::string gender;          // "male", "female", "neutral"
        std::string quality;         // "natural", "robotic", "synthesized"
        double base_frequency_hz;    // Base pitch frequency
        double ms_per_syllable;      // Average duration per syllable
        bool supports_emphasis;      // Can add emphasis
        bool supports_prosody;       // Advanced prosody control
        std::string language;        // "en-US", "en-GB", etc.
    };

    /**
     * @brief Load available voice profiles
     */
    void loadAvailableVoices() {
        // Female voice (primary for aviation - studies show better intelligibility)
        VoiceProfile female_voice;
        female_voice.name = "female";
        female_voice.gender = "female";
        female_voice.quality = "natural";
        female_voice.base_frequency_hz = 220.0; // A3
        female_voice.ms_per_syllable = 180.0;
        female_voice.supports_emphasis = true;
        female_voice.supports_prosody = true;
        female_voice.language = "en-US";
        available_voices_["female"] = female_voice;

        // Male voice (alternative)
        VoiceProfile male_voice;
        male_voice.name = "male";
        male_voice.gender = "male";
        male_voice.quality = "natural";
        male_voice.base_frequency_hz = 120.0; // B2
        male_voice.ms_per_syllable = 190.0;
        male_voice.supports_emphasis = true;
        male_voice.supports_prosody = true;
        male_voice.language = "en-US";
        available_voices_["male"] = male_voice;

        // Robotic voice (high-attention, emergency use)
        VoiceProfile robotic_voice;
        robotic_voice.name = "robotic";
        robotic_voice.gender = "neutral";
        robotic_voice.quality = "robotic";
        robotic_voice.base_frequency_hz = 200.0;
        robotic_voice.ms_per_syllable = 200.0;
        robotic_voice.supports_emphasis = true;
        robotic_voice.supports_prosody = false;
        robotic_voice.language = "en-US";
        available_voices_["robotic"] = robotic_voice;

        // Betty (inspired by aviation tradition - Boeing's "Bitching Betty")
        VoiceProfile betty_voice;
        betty_voice.name = "betty";
        betty_voice.gender = "female";
        betty_voice.quality = "synthesized";
        betty_voice.base_frequency_hz = 240.0;
        betty_voice.ms_per_syllable = 170.0; // Faster for warnings
        betty_voice.supports_emphasis = true;
        betty_voice.supports_prosody = true;
        betty_voice.language = "en-US";
        available_voices_["betty"] = betty_voice;
    }

    /**
     * @brief Count words in message
     */
    int countWords(const std::string& message) const {
        int word_count = 0;
        bool in_word = false;

        for (char c : message) {
            if (std::isalnum(c)) {
                if (!in_word) {
                    word_count++;
                    in_word = true;
                }
            } else {
                in_word = false;
            }
        }

        return word_count;
    }

    /**
     * @brief Estimate syllable count in message
     *
     * Simple heuristic: count vowel groups
     * More accurate methods would use linguistic databases
     */
    int estimateSyllables(const std::string& message) const {
        int syllable_count = 0;
        bool prev_was_vowel = false;

        for (char c : message) {
            char lower = std::tolower(c);
            bool is_vowel = (lower == 'a' || lower == 'e' || lower == 'i' ||
                           lower == 'o' || lower == 'u' || lower == 'y');

            if (is_vowel && !prev_was_vowel) {
                syllable_count++;
            }

            prev_was_vowel = is_vowel;
        }

        // Minimum 1 syllable per word
        return std::max(syllable_count, countWords(message));
    }

    /**
     * @brief Generate simulated speech audio
     *
     * In production, actual TTS engine would generate this.
     * This simulation creates a modulated tone that represents speech.
     */
    void generateSimulatedSpeech(const VoiceParameters& params,
                                int sample_rate,
                                std::vector<int16_t>& output) {

        // Get voice profile
        std::string voice_name = params.voice_name;
        if (available_voices_.find(voice_name) == available_voices_.end()) {
            voice_name = default_voice_;
        }
        const VoiceProfile& profile = available_voices_[voice_name];

        // Generate modulated tone to simulate speech patterns
        // Real TTS would produce actual phonemes

        double base_freq = profile.base_frequency_hz * params.pitch;
        int sample_count = static_cast<int>(output.size());

        for (int i = 0; i < sample_count; ++i) {
            double t = static_cast<double>(i) / sample_rate;

            // Create fundamental frequency
            double fundamental = std::sin(2.0 * M_PI * base_freq * t);

            // Add formants (simplified - real speech has complex formants)
            double formant1 = 0.3 * std::sin(2.0 * M_PI * (base_freq * 2.5) * t);
            double formant2 = 0.2 * std::sin(2.0 * M_PI * (base_freq * 4.0) * t);

            // Add amplitude modulation to simulate syllables
            double syllable_rate = 4.0 / params.speech_rate; // syllables per second
            double amplitude_mod = 0.7 + 0.3 * std::sin(2.0 * M_PI * syllable_rate * t);

            // Combine
            double sample = (fundamental + formant1 + formant2) * amplitude_mod;

            // Apply volume and emphasis
            sample *= params.volume;
            if (params.add_emphasis) {
                sample *= 1.2; // Boost volume for emphasis
            }

            // Convert to 16-bit PCM
            int16_t pcm_sample = static_cast<int16_t>(
                std::max(-32768.0, std::min(32767.0, sample * 16384.0))
            );

            output[i] = pcm_sample;
        }
    }

    bool initialized_;
    std::string default_voice_;
    double default_rate_;
    double default_pitch_;
    double default_volume_;

    std::map<std::string, VoiceProfile> available_voices_;
};

// Global voice synthesis engine instance
static std::unique_ptr<VoiceSynthesisEngine> g_voice_engine;

/**
 * @brief Initialize global voice synthesis engine
 */
StatusCode initializeVoiceSynthesis() {
    if (!g_voice_engine) {
        g_voice_engine = std::make_unique<VoiceSynthesisEngine>();
    }

    return g_voice_engine->initialize();
}

/**
 * @brief Shutdown voice synthesis engine
 */
void shutdownVoiceSynthesis() {
    g_voice_engine.reset();
}

/**
 * @brief Get voice synthesis engine instance
 */
VoiceSynthesisEngine* getVoiceSynthesisEngine() {
    return g_voice_engine.get();
}

/**
 * @brief Synthesize voice message and generate PCM audio
 *
 * Public interface for voice synthesis used by audio hardware.
 */
int synthesizeVoiceMessage(const VoiceParameters& params,
                          int sample_rate,
                          std::vector<int16_t>& output_buffer) {

    // Initialize engine if needed
    if (!g_voice_engine) {
        initializeVoiceSynthesis();
    }

    if (!g_voice_engine) {
        std::cerr << "[VOICE SYNTHESIS] Failed to initialize engine" << std::endl;
        return 0;
    }

    return g_voice_engine->synthesizeMessage(params, sample_rate, output_buffer);
}

/**
 * @brief Estimate voice message duration
 *
 * Used by alert system to determine timing requirements.
 */
int estimateVoiceMessageDuration(const std::string& message,
                                double speech_rate,
                                const std::string& voice_name) {

    // Initialize engine if needed
    if (!g_voice_engine) {
        initializeVoiceSynthesis();
    }

    if (!g_voice_engine) {
        // Fallback estimation: 80ms per character
        return static_cast<int>(message.length() * 80.0 / speech_rate);
    }

    auto voices = g_voice_engine->getAvailableVoices();
    auto it = voices.find(voice_name);

    if (it != voices.end()) {
        return g_voice_engine->estimateMessageDuration(message, speech_rate, it->second);
    }

    // Fallback if voice not found
    if (!voices.empty()) {
        return g_voice_engine->estimateMessageDuration(message, speech_rate,
                                                      voices.begin()->second);
    }

    return static_cast<int>(message.length() * 80.0 / speech_rate);
}

/**
 * @brief Get available voice names
 */
std::vector<std::string> getAvailableVoiceNames() {
    if (!g_voice_engine) {
        initializeVoiceSynthesis();
    }

    std::vector<std::string> names;

    if (g_voice_engine) {
        auto voices = g_voice_engine->getAvailableVoices();
        for (const auto& pair : voices) {
            names.push_back(pair.first);
        }
    }

    return names;
}

} // namespace ap
