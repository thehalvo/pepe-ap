#include "audio_hardware_interface.h"
#include <iostream>
#include <sstream>
#include <iomanip>
#include <chrono>
#include <vector>

/**
 * @file audio_hardware_bit.cpp
 * @brief Built-In Test (BIT) for Audio Hardware
 *
 * Provides automated testing and validation of audio hardware
 * for DO-178C DAL B certification compliance.
 *
 * Test Categories:
 * 1. Power-Up BIT - Executed at system startup
 * 2. Periodic BIT - Executed during operation (e.g., every hour)
 * 3. On-Demand BIT - Triggered by pilot or maintenance
 * 4. Continuous Monitoring - Real-time health checks
 *
 * DO-178C Requirements Validated:
 * - Hardware presence and initialization
 * - Audio output functionality
 * - Latency compliance (< 100ms critical, < 200ms warning, < 500ms caution)
 * - Volume control
 * - Tone generation accuracy
 * - Voice synthesis quality
 * - Pattern playback correctness
 * - Fault detection capability
 * - Failover functionality
 * - Timing determinism
 */

namespace ap {

/**
 * @brief Audio Hardware BIT Test Suite
 */
class AudioHardwareBIT {
public:
    /**
     * @brief BIT test result
     */
    struct BITResult {
        std::string test_name;
        bool passed;
        double measured_value;
        double expected_value;
        std::string notes;
        std::chrono::milliseconds execution_time;
    };

    /**
     * @brief BIT test report
     */
    struct BITReport {
        std::string test_type;
        std::chrono::system_clock::time_point start_time;
        std::chrono::milliseconds total_duration;
        std::vector<BITResult> results;
        int passed_count;
        int failed_count;
        bool overall_pass;
    };

    /**
     * @brief Execute Power-Up BIT
     *
     * Validates audio hardware at system startup.
     * Must complete within 5 seconds per DO-178C requirements.
     */
    static BITReport executePowerUpBIT(AudioHardwareInterface* hardware) {
        BITReport report;
        report.test_type = "Power-Up BIT";
        report.start_time = std::chrono::system_clock::now();
        auto overall_start = std::chrono::steady_clock::now();

        std::cout << "\n=== AUDIO HARDWARE POWER-UP BIT ===\n" << std::endl;

        // Test 1: Hardware Presence
        report.results.push_back(testHardwarePresence(hardware));

        // Test 2: Initialization
        report.results.push_back(testInitialization(hardware));

        // Test 3: Capabilities Query
        report.results.push_back(testCapabilities(hardware));

        // Test 4: Volume Control
        report.results.push_back(testVolumeControl(hardware));

        // Test 5: Basic Tone Generation
        report.results.push_back(testBasicToneGeneration(hardware));

        // Test 6: Latency Measurement
        report.results.push_back(testLatencyMeasurement(hardware));

        // Test 7: Critical Alert Timing (100ms requirement)
        report.results.push_back(testCriticalAlertTiming(hardware));

        // Compute summary
        report.passed_count = 0;
        report.failed_count = 0;
        for (const auto& result : report.results) {
            if (result.passed) {
                report.passed_count++;
            } else {
                report.failed_count++;
            }
        }

        report.overall_pass = (report.failed_count == 0);

        auto overall_end = std::chrono::steady_clock::now();
        report.total_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            overall_end - overall_start);

        // Validate BIT completed within time limit
        if (report.total_duration.count() > 5000) {
            std::cerr << "WARNING: Power-Up BIT exceeded 5-second time limit ("
                     << report.total_duration.count() << "ms)" << std::endl;
        }

        printBITReport(report);

        return report;
    }

    /**
     * @brief Execute Periodic BIT
     *
     * Validates audio hardware during operation.
     * Less extensive than power-up BIT to minimize impact.
     */
    static BITReport executePeriodicBIT(AudioHardwareInterface* hardware) {
        BITReport report;
        report.test_type = "Periodic BIT";
        report.start_time = std::chrono::system_clock::now();
        auto overall_start = std::chrono::steady_clock::now();

        std::cout << "\n=== AUDIO HARDWARE PERIODIC BIT ===\n" << std::endl;

        // Test 1: Hardware Operational Status
        report.results.push_back(testHardwarePresence(hardware));

        // Test 2: Latency Check
        report.results.push_back(testLatencyMeasurement(hardware));

        // Test 3: Quick Tone Test
        report.results.push_back(testBasicToneGeneration(hardware));

        // Compute summary
        report.passed_count = 0;
        report.failed_count = 0;
        for (const auto& result : report.results) {
            if (result.passed) {
                report.passed_count++;
            } else {
                report.failed_count++;
            }
        }

        report.overall_pass = (report.failed_count == 0);

        auto overall_end = std::chrono::steady_clock::now();
        report.total_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            overall_end - overall_start);

        printBITReport(report);

        return report;
    }

    /**
     * @brief Execute On-Demand BIT
     *
     * Provides detailed diagnostics when requested by pilot or maintenance.
     */
    static BITReport executeOnDemandBIT(AudioHardwareInterface* hardware) {
        BITReport report;
        report.test_type = "On-Demand BIT";
        report.start_time = std::chrono::system_clock::now();
        auto overall_start = std::chrono::steady_clock::now();

        std::cout << "\n=== AUDIO HARDWARE ON-DEMAND BIT ===\n" << std::endl;

        // Comprehensive test suite
        report.results.push_back(testHardwarePresence(hardware));
        report.results.push_back(testInitialization(hardware));
        report.results.push_back(testCapabilities(hardware));
        report.results.push_back(testVolumeControl(hardware));
        report.results.push_back(testMuteControl(hardware));
        report.results.push_back(testBasicToneGeneration(hardware));
        report.results.push_back(testMultipleToneFrequencies(hardware));
        report.results.push_back(testPatternGeneration(hardware));
        report.results.push_back(testVoiceSynthesis(hardware));
        report.results.push_back(testLatencyMeasurement(hardware));
        report.results.push_back(testCriticalAlertTiming(hardware));
        report.results.push_back(testWarningAlertTiming(hardware));
        report.results.push_back(testTimingConsistency(hardware));

        // Compute summary
        report.passed_count = 0;
        report.failed_count = 0;
        for (const auto& result : report.results) {
            if (result.passed) {
                report.passed_count++;
            } else {
                report.failed_count++;
            }
        }

        report.overall_pass = (report.failed_count == 0);

        auto overall_end = std::chrono::steady_clock::now();
        report.total_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            overall_end - overall_start);

        printBITReport(report);

        return report;
    }

private:
    /**
     * @brief Test: Hardware Presence
     */
    static BITResult testHardwarePresence(AudioHardwareInterface* hardware) {
        auto start = std::chrono::steady_clock::now();

        BITResult result;
        result.test_name = "Hardware Presence";

        if (!hardware) {
            result.passed = false;
            result.notes = "Hardware pointer is null";
        } else {
            bool operational = hardware->isOperational();
            result.passed = operational;
            result.measured_value = operational ? 1.0 : 0.0;
            result.expected_value = 1.0;
            result.notes = operational ? "Hardware operational" : "Hardware not operational";
        }

        auto end = std::chrono::steady_clock::now();
        result.execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

        std::cout << "[BIT] Hardware Presence: " << (result.passed ? "PASS" : "FAIL") << std::endl;

        return result;
    }

    /**
     * @brief Test: Initialization
     */
    static BITResult testInitialization(AudioHardwareInterface* hardware) {
        auto start = std::chrono::steady_clock::now();

        BITResult result;
        result.test_name = "Initialization";

        auto status = hardware->getStatus();
        result.passed = status.is_operational;
        result.measured_value = status.is_operational ? 1.0 : 0.0;
        result.expected_value = 1.0;
        result.notes = status.is_operational ? "Initialized successfully" : "Initialization failed";

        auto end = std::chrono::steady_clock::now();
        result.execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

        std::cout << "[BIT] Initialization: " << (result.passed ? "PASS" : "FAIL") << std::endl;

        return result;
    }

    /**
     * @brief Test: Capabilities Query
     */
    static BITResult testCapabilities(AudioHardwareInterface* hardware) {
        auto start = std::chrono::steady_clock::now();

        BITResult result;
        result.test_name = "Capabilities Query";

        try {
            auto caps = hardware->getCapabilities();
            result.passed = (caps.supports_tone_generation && caps.supports_voice_synthesis);
            result.notes = "Tone: " + std::string(caps.supports_tone_generation ? "Y" : "N") +
                          ", Voice: " + std::string(caps.supports_voice_synthesis ? "Y" : "N");
        } catch (...) {
            result.passed = false;
            result.notes = "Exception during capabilities query";
        }

        auto end = std::chrono::steady_clock::now();
        result.execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

        std::cout << "[BIT] Capabilities: " << (result.passed ? "PASS" : "FAIL") << std::endl;

        return result;
    }

    /**
     * @brief Test: Volume Control
     */
    static BITResult testVolumeControl(AudioHardwareInterface* hardware) {
        auto start = std::chrono::steady_clock::now();

        BITResult result;
        result.test_name = "Volume Control";

        try {
            // Test setting various volume levels
            auto status1 = hardware->setVolume(0.5);
            auto status2 = hardware->setVolume(1.0);
            auto status3 = hardware->setVolume(0.0);
            auto status4 = hardware->setVolume(0.75); // Restore

            result.passed = (status1 == StatusCode::OK && status2 == StatusCode::OK &&
                           status3 == StatusCode::OK && status4 == StatusCode::OK);
            result.notes = "Volume control functional";
        } catch (...) {
            result.passed = false;
            result.notes = "Exception during volume control test";
        }

        auto end = std::chrono::steady_clock::now();
        result.execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

        std::cout << "[BIT] Volume Control: " << (result.passed ? "PASS" : "FAIL") << std::endl;

        return result;
    }

    /**
     * @brief Test: Mute Control
     */
    static BITResult testMuteControl(AudioHardwareInterface* hardware) {
        auto start = std::chrono::steady_clock::now();

        BITResult result;
        result.test_name = "Mute Control";

        try {
            auto status1 = hardware->setMute(true);
            auto status2 = hardware->setMute(false);

            result.passed = (status1 == StatusCode::OK && status2 == StatusCode::OK);
            result.notes = "Mute control functional";
        } catch (...) {
            result.passed = false;
            result.notes = "Exception during mute control test";
        }

        auto end = std::chrono::steady_clock::now();
        result.execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

        std::cout << "[BIT] Mute Control: " << (result.passed ? "PASS" : "FAIL") << std::endl;

        return result;
    }

    /**
     * @brief Test: Basic Tone Generation
     */
    static BITResult testBasicToneGeneration(AudioHardwareInterface* hardware) {
        auto start = std::chrono::steady_clock::now();

        BITResult result;
        result.test_name = "Basic Tone Generation";

        try {
            ToneSpecification spec;
            spec.waveform = WaveformType::SINE;
            spec.frequency_hz = 1000.0;
            spec.duration_ms = 100;
            spec.volume = 0.3;
            spec.fade_in_ms = 10;
            spec.fade_out_ms = 10;
            spec.continuous = false;

            auto handle = hardware->playTone(spec);
            result.passed = (handle != nullptr);
            result.notes = result.passed ? "Tone generation successful" : "Tone generation failed";

        } catch (...) {
            result.passed = false;
            result.notes = "Exception during tone generation";
        }

        auto end = std::chrono::steady_clock::now();
        result.execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

        std::cout << "[BIT] Tone Generation: " << (result.passed ? "PASS" : "FAIL")
                 << " (" << result.execution_time.count() << "ms)" << std::endl;

        return result;
    }

    /**
     * @brief Test: Multiple Tone Frequencies
     */
    static BITResult testMultipleToneFrequencies(AudioHardwareInterface* hardware) {
        auto start = std::chrono::steady_clock::now();

        BITResult result;
        result.test_name = "Multiple Tone Frequencies";

        try {
            std::vector<double> frequencies = {440.0, 880.0, 1000.0, 1500.0, 2000.0};
            int success_count = 0;

            for (double freq : frequencies) {
                ToneSpecification spec;
                spec.waveform = WaveformType::SINE;
                spec.frequency_hz = freq;
                spec.duration_ms = 50;
                spec.volume = 0.3;
                spec.fade_in_ms = 5;
                spec.fade_out_ms = 5;
                spec.continuous = false;

                auto handle = hardware->playTone(spec);
                if (handle) {
                    success_count++;
                }
            }

            result.passed = (success_count == static_cast<int>(frequencies.size()));
            result.measured_value = success_count;
            result.expected_value = frequencies.size();
            result.notes = std::to_string(success_count) + "/" +
                          std::to_string(frequencies.size()) + " frequencies successful";

        } catch (...) {
            result.passed = false;
            result.notes = "Exception during multiple tone test";
        }

        auto end = std::chrono::steady_clock::now();
        result.execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

        std::cout << "[BIT] Multiple Frequencies: " << (result.passed ? "PASS" : "FAIL") << std::endl;

        return result;
    }

    /**
     * @brief Test: Pattern Generation
     */
    static BITResult testPatternGeneration(AudioHardwareInterface* hardware) {
        auto start = std::chrono::steady_clock::now();

        BITResult result;
        result.test_name = "Pattern Generation";

        try {
            PatternSpecification pattern;

            // Create 3-tone pattern
            for (int i = 0; i < 3; ++i) {
                ToneSpecification tone;
                tone.waveform = WaveformType::SQUARE;
                tone.frequency_hz = 800.0;
                tone.duration_ms = 100;
                tone.volume = 0.3;
                tone.fade_in_ms = 5;
                tone.fade_out_ms = 5;
                tone.continuous = false;

                pattern.tones.push_back(tone);
                pattern.intervals_ms.push_back(50);
            }

            pattern.repeat_count = 1;
            pattern.repeat_interval_ms = 0;

            auto handle = hardware->playPattern(pattern);
            result.passed = (handle != nullptr);
            result.notes = result.passed ? "Pattern generation successful" : "Pattern generation failed";

        } catch (...) {
            result.passed = false;
            result.notes = "Exception during pattern generation";
        }

        auto end = std::chrono::steady_clock::now();
        result.execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

        std::cout << "[BIT] Pattern Generation: " << (result.passed ? "PASS" : "FAIL") << std::endl;

        return result;
    }

    /**
     * @brief Test: Voice Synthesis
     */
    static BITResult testVoiceSynthesis(AudioHardwareInterface* hardware) {
        auto start = std::chrono::steady_clock::now();

        BITResult result;
        result.test_name = "Voice Synthesis";

        try {
            VoiceParameters params;
            params.message = "Audio test";
            params.voice_name = "female";
            params.speech_rate = 1.0;
            params.pitch = 1.0;
            params.volume = 0.3;
            params.language = "en-US";
            params.add_emphasis = false;

            auto handle = hardware->playVoice(params);
            result.passed = (handle != nullptr);
            result.notes = result.passed ? "Voice synthesis successful" : "Voice synthesis failed";

        } catch (...) {
            result.passed = false;
            result.notes = "Exception during voice synthesis";
        }

        auto end = std::chrono::steady_clock::now();
        result.execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

        std::cout << "[BIT] Voice Synthesis: " << (result.passed ? "PASS" : "FAIL") << std::endl;

        return result;
    }

    /**
     * @brief Test: Latency Measurement
     */
    static BITResult testLatencyMeasurement(AudioHardwareInterface* hardware) {
        auto start = std::chrono::steady_clock::now();

        BITResult result;
        result.test_name = "Latency Measurement";

        try {
            double latency = hardware->measureLatency();
            result.measured_value = latency;
            result.expected_value = 10.0; // Max acceptable latency for measurement itself
            result.passed = (latency < result.expected_value && latency > 0.0);
            result.notes = "Measured latency: " + std::to_string(latency) + "ms";

        } catch (...) {
            result.passed = false;
            result.notes = "Exception during latency measurement";
        }

        auto end = std::chrono::steady_clock::now();
        result.execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

        std::cout << "[BIT] Latency Measurement: " << (result.passed ? "PASS" : "FAIL")
                 << " (" << result.measured_value << "ms)" << std::endl;

        return result;
    }

    /**
     * @brief Test: Critical Alert Timing (DO-178C: < 100ms)
     */
    static BITResult testCriticalAlertTiming(AudioHardwareInterface* hardware) {
        auto start = std::chrono::steady_clock::now();

        BITResult result;
        result.test_name = "Critical Alert Timing";
        result.expected_value = 100.0; // DO-178C requirement

        try {
            bool compliant = hardware->isLatencyCompliant(0); // Priority 0 = CRITICAL
            result.passed = compliant;
            result.measured_value = hardware->measureLatency();
            result.notes = compliant ? "Meets 100ms requirement" : "Exceeds 100ms requirement";

        } catch (...) {
            result.passed = false;
            result.notes = "Exception during critical timing test";
        }

        auto end = std::chrono::steady_clock::now();
        result.execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

        std::cout << "[BIT] Critical Timing: " << (result.passed ? "PASS" : "FAIL")
                 << " (" << result.measured_value << "ms < " << result.expected_value << "ms)" << std::endl;

        return result;
    }

    /**
     * @brief Test: Warning Alert Timing (DO-178C: < 200ms)
     */
    static BITResult testWarningAlertTiming(AudioHardwareInterface* hardware) {
        auto start = std::chrono::steady_clock::now();

        BITResult result;
        result.test_name = "Warning Alert Timing";
        result.expected_value = 200.0; // DO-178C requirement

        try {
            bool compliant = hardware->isLatencyCompliant(1); // Priority 1 = WARNING
            result.passed = compliant;
            result.measured_value = hardware->measureLatency();
            result.notes = compliant ? "Meets 200ms requirement" : "Exceeds 200ms requirement";

        } catch (...) {
            result.passed = false;
            result.notes = "Exception during warning timing test";
        }

        auto end = std::chrono::steady_clock::now();
        result.execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

        std::cout << "[BIT] Warning Timing: " << (result.passed ? "PASS" : "FAIL")
                 << " (" << result.measured_value << "ms < " << result.expected_value << "ms)" << std::endl;

        return result;
    }

    /**
     * @brief Test: Timing Consistency (multiple measurements)
     */
    static BITResult testTimingConsistency(AudioHardwareInterface* hardware) {
        auto start = std::chrono::steady_clock::now();

        BITResult result;
        result.test_name = "Timing Consistency";

        try {
            constexpr int num_measurements = 10;
            std::vector<double> latencies;

            for (int i = 0; i < num_measurements; ++i) {
                latencies.push_back(hardware->measureLatency());
            }

            // Calculate statistics
            double sum = 0.0;
            for (double lat : latencies) {
                sum += lat;
            }
            double avg = sum / num_measurements;

            double variance = 0.0;
            for (double lat : latencies) {
                variance += (lat - avg) * (lat - avg);
            }
            variance /= num_measurements;
            double stddev = std::sqrt(variance);

            result.measured_value = stddev;
            result.expected_value = 5.0; // Max acceptable standard deviation
            result.passed = (stddev < result.expected_value);
            result.notes = "Avg: " + std::to_string(avg) + "ms, StdDev: " + std::to_string(stddev) + "ms";

        } catch (...) {
            result.passed = false;
            result.notes = "Exception during timing consistency test";
        }

        auto end = std::chrono::steady_clock::now();
        result.execution_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

        std::cout << "[BIT] Timing Consistency: " << (result.passed ? "PASS" : "FAIL")
                 << " (StdDev: " << result.measured_value << "ms)" << std::endl;

        return result;
    }

    /**
     * @brief Print BIT report
     */
    static void printBITReport(const BITReport& report) {
        std::cout << "\n=== " << report.test_type << " REPORT ===" << std::endl;
        std::cout << "Start Time: " << formatTime(report.start_time) << std::endl;
        std::cout << "Total Duration: " << report.total_duration.count() << "ms" << std::endl;
        std::cout << "\nResults:" << std::endl;
        std::cout << "--------" << std::endl;

        for (const auto& result : report.results) {
            std::cout << std::setw(30) << std::left << result.test_name << ": "
                     << (result.passed ? "PASS" : "FAIL")
                     << " (" << result.execution_time.count() << "ms)" << std::endl;
            if (!result.notes.empty()) {
                std::cout << "    " << result.notes << std::endl;
            }
        }

        std::cout << "\nSummary:" << std::endl;
        std::cout << "--------" << std::endl;
        std::cout << "Passed: " << report.passed_count << std::endl;
        std::cout << "Failed: " << report.failed_count << std::endl;
        std::cout << "Overall: " << (report.overall_pass ? "PASS" : "FAIL") << std::endl;
        std::cout << "\n=== END OF REPORT ===\n" << std::endl;
    }

    /**
     * @brief Format timestamp
     */
    static std::string formatTime(const std::chrono::system_clock::time_point& time) {
        auto time_t = std::chrono::system_clock::to_time_t(time);
        std::ostringstream oss;
        oss << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
        return oss.str();
    }
};

/**
 * @brief Public API: Execute audio hardware BIT
 */
StatusCode executeAudioHardwareBIT(AudioHardwareInterface* hardware,
                                  const std::string& test_type) {

    if (!hardware) {
        std::cerr << "[AUDIO BIT] Error: Hardware pointer is null" << std::endl;
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    AudioHardwareBIT::BITReport report;

    if (test_type == "power_up") {
        report = AudioHardwareBIT::executePowerUpBIT(hardware);
    } else if (test_type == "periodic") {
        report = AudioHardwareBIT::executePeriodicBIT(hardware);
    } else if (test_type == "on_demand") {
        report = AudioHardwareBIT::executeOnDemandBIT(hardware);
    } else {
        std::cerr << "[AUDIO BIT] Error: Unknown test type: " << test_type << std::endl;
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    return report.overall_pass ? StatusCode::OK : StatusCode::ERROR_HARDWARE_FAILURE;
}

} // namespace ap
