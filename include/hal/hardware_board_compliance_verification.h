#pragma once

#include "hal_types.h"
#include "board_support_package.h"
#include "hardware_compliance_tracker.h"
#include "../sensor_interface.h"
#include <memory>
#include <vector>
#include <chrono>
#include <atomic>
#include <functional>
#include <unordered_map>

namespace autopilot {
namespace hal {

/**
 * @brief Hardware Board Compliance Verification System
 *
 * Implements DO-254 hardware board compliance verification per Section 3
 * of the Hardware Interface Requirements. Provides comprehensive hardware
 * validation including register-level tests, signal integrity verification,
 * timing compliance, and built-in self-tests.
 *
 * DAL: A (Critical for hardware/software interface safety)
 */
class HardwareBoardComplianceVerification {
public:
    /**
     * @brief Hardware register definition for direct access testing
     */
    struct HardwareRegister {
        uint32_t base_address;
        uint32_t offset;
        uint32_t read_mask;
        uint32_t write_mask;
        uint32_t reset_value;
        std::string register_name;
        bool is_read_only;
        bool is_write_only;
    };

    /**
     * @brief Test pattern for hardware verification
     */
    enum class TestPattern : uint32_t {
        ALTERNATING_BITS = 0xAAAAAAAA,   // Test pattern 1
        INVERSE_BITS = 0x55555555,       // Test pattern 2
        BYTE_PATTERN = 0xFF00FF00,       // Test pattern 3
        INVERSE_BYTES = 0x00FF00FF,      // Test pattern 4
        ALL_ONES = 0xFFFFFFFF,           // All bits set
        ALL_ZEROS = 0x00000000,          // All bits clear
        WALKING_ONE = 0x00000001,        // Walking one pattern
        WALKING_ZERO = 0xFFFFFFFE        // Walking zero pattern
    };

    /**
     * @brief Hardware interface test result
     */
    struct HardwareTestResult {
        bool passed;
        std::string test_name;
        std::string test_category;
        std::chrono::steady_clock::time_point start_time;
        std::chrono::steady_clock::time_point end_time;
        std::chrono::microseconds execution_time;
        std::vector<std::string> error_messages;
        std::unordered_map<std::string, double> measurements;
        uint32_t iterations_completed;
        uint32_t errors_detected;
    };

    /**
     * @brief Signal integrity measurement
     */
    struct SignalIntegrityMeasurement {
        double signal_quality_percent;      // 0-100%
        double rise_time_ns;               // Nanoseconds
        double fall_time_ns;               // Nanoseconds
        double jitter_ps;                  // Picoseconds
        double crosstalk_db;               // Decibels
        double voltage_swing_v;            // Volts
        bool meets_specification;
    };

    /**
     * @brief Timing compliance measurement
     */
    struct TimingComplianceMeasurement {
        double measured_frequency_hz;
        double frequency_deviation_ppm;
        double period_jitter_ns;
        double duty_cycle_percent;
        double setup_time_ns;
        double hold_time_ns;
        double propagation_delay_ns;
        bool timing_compliant;
    };

    /**
     * @brief DMA channel verification
     */
    struct DMAChannelVerification {
        uint32_t channel_id;
        bool channel_active;
        bool configuration_valid;
        uint32_t transfer_count;
        uint32_t error_count;
        double throughput_mbps;
        bool burst_mode_functional;
        bool circular_mode_functional;
    };

    /**
     * @brief Interrupt verification
     */
    struct InterruptVerification {
        uint32_t interrupt_id;
        bool interrupt_enabled;
        bool handler_registered;
        uint32_t trigger_count;
        double avg_latency_us;
        double max_latency_us;
        double min_latency_us;
        bool priority_correct;
        bool timing_compliant;
    };

    /**
     * @brief Comprehensive hardware verification report
     */
    struct ComplianceVerificationReport {
        // Overall status
        bool hardware_compliant;
        bool timing_compliant;
        bool signal_integrity_compliant;
        bool bit_compliant;
        double overall_health_score;  // 0-100%

        // Test results by category
        std::vector<HardwareTestResult> register_tests;
        std::vector<HardwareTestResult> memory_tests;
        std::vector<HardwareTestResult> interface_tests;
        std::vector<HardwareTestResult> timing_tests;
        std::vector<HardwareTestResult> bit_tests;

        // Detailed measurements
        std::unordered_map<std::string, SignalIntegrityMeasurement> signal_measurements;
        std::unordered_map<std::string, TimingComplianceMeasurement> timing_measurements;
        std::vector<DMAChannelVerification> dma_verifications;
        std::vector<InterruptVerification> interrupt_verifications;

        // Compliance evidence
        ap::HardwareComplianceStatus do254_compliance_status;
        std::vector<std::string> compliance_violations;
        std::vector<std::string> warnings;
        std::vector<std::string> recommendations;

        // Timestamps
        std::chrono::steady_clock::time_point verification_start;
        std::chrono::steady_clock::time_point verification_end;
        std::chrono::milliseconds total_duration;
    };

    /**
     * @brief Hardware verification configuration
     */
    struct VerificationConfiguration {
        // Test enables
        bool enable_register_tests = true;
        bool enable_memory_tests = true;
        bool enable_signal_integrity_tests = true;
        bool enable_timing_tests = true;
        bool enable_dma_tests = true;
        bool enable_interrupt_tests = true;
        bool enable_stress_tests = false;

        // Test parameters
        uint32_t memory_test_size = 0x10000;        // 64KB default
        uint32_t register_test_iterations = 1000;
        uint32_t timing_test_duration_ms = 5000;
        uint32_t signal_sample_count = 10000;
        uint32_t stress_test_duration_ms = 30000;

        // Thresholds
        double min_signal_integrity_percent = 90.0;
        double max_timing_jitter_ns = 50.0;
        double max_interrupt_latency_us = 50.0;
        double min_dma_throughput_mbps = 100.0;

        // Compliance levels
        ap::HardwareDAL required_dal_level = ap::HardwareDAL::LEVEL_A;
        bool enforce_do254_compliance = true;
        bool generate_certification_evidence = true;
    };

    HardwareBoardComplianceVerification();
    ~HardwareBoardComplianceVerification();

    /**
     * @brief Initialize the verification system
     * @param tracker Hardware compliance tracker
     * @return Status code
     */
    HALResult initialize(std::shared_ptr<ap::HardwareComplianceTracker> tracker);

    /**
     * @brief Configure verification parameters
     * @param config Verification configuration
     * @return Status code
     */
    HALResult configure(const VerificationConfiguration& config);

    /**
     * @brief Register hardware interface for verification
     * @param interface_name Interface identifier
     * @param registers Hardware registers to verify
     * @return Status code
     */
    HALResult registerHardwareInterface(const std::string& interface_name,
                                        const std::vector<HardwareRegister>& registers);

    /**
     * @brief Execute comprehensive hardware verification
     * @return Compliance verification report
     */
    ComplianceVerificationReport executeComprehensiveVerification();

    /**
     * @brief Execute specific category of tests
     * @param category Test category to execute
     * @return Test results
     */
    std::vector<HardwareTestResult> executeCategoryTests(const std::string& category);

    /**
     * @brief Verify hardware register access
     * @param reg Register to verify
     * @return Test result
     */
    HardwareTestResult verifyRegisterAccess(const HardwareRegister& reg);

    /**
     * @brief Verify memory interface
     * @param base_addr Memory base address
     * @param size Memory size to test
     * @return Test result
     */
    HardwareTestResult verifyMemoryInterface(uint32_t base_addr, size_t size);

    /**
     * @brief Verify signal integrity
     * @param signal_name Signal to verify
     * @return Signal integrity measurement
     */
    SignalIntegrityMeasurement verifySignalIntegrity(const std::string& signal_name);

    /**
     * @brief Verify timing compliance
     * @param clock_name Clock signal to verify
     * @return Timing compliance measurement
     */
    TimingComplianceMeasurement verifyTimingCompliance(const std::string& clock_name);

    /**
     * @brief Verify DMA channel
     * @param channel_id DMA channel to verify
     * @return DMA channel verification
     */
    DMAChannelVerification verifyDMAChannel(uint32_t channel_id);

    /**
     * @brief Verify interrupt handling
     * @param interrupt_id Interrupt to verify
     * @return Interrupt verification
     */
    InterruptVerification verifyInterruptHandling(uint32_t interrupt_id);

    /**
     * @brief Execute power-on self-test
     * @return POST result
     */
    HardwareTestResult executePowerOnSelfTest();

    /**
     * @brief Execute continuous built-in test
     * @return CBIT result
     */
    HardwareTestResult executeContinuousBIT();

    /**
     * @brief Execute initiated built-in test
     * @return IBIT result
     */
    HardwareTestResult executeInitiatedBIT();

    /**
     * @brief Generate DO-254 compliance evidence
     * @param output_path Path for evidence files
     * @return Status code
     */
    HALResult generateComplianceEvidence(const std::string& output_path);

    /**
     * @brief Get current verification status
     * @return Current status
     */
    ComplianceVerificationReport getCurrentStatus() const;

    /**
     * @brief Set test completion callback
     * @param callback Function to call on test completion
     */
    void setCompletionCallback(std::function<void(const HardwareTestResult&)> callback);

    /**
     * @brief Abort ongoing verification
     */
    void abortVerification();

    /**
     * @brief Check if verification is in progress
     * @return true if verification active
     */
    bool isVerificationActive() const { return verification_active_.load(); }

private:
    // Configuration and state
    VerificationConfiguration config_;
    std::shared_ptr<ap::HardwareComplianceTracker> compliance_tracker_;
    std::atomic<bool> verification_active_;
    std::atomic<bool> abort_requested_;

    // Hardware interfaces
    std::unordered_map<std::string, std::vector<HardwareRegister>> hardware_interfaces_;

    // Test results
    ComplianceVerificationReport current_report_;
    std::vector<HardwareTestResult> test_history_;

    // Callbacks
    std::function<void(const HardwareTestResult&)> completion_callback_;

    // Mutex for thread safety
    mutable std::mutex mutex_;

    // Internal test methods
    HardwareTestResult performRegisterPatternTest(const HardwareRegister& reg);
    HardwareTestResult performMemoryPatternTest(uint32_t base_addr, size_t size);
    HardwareTestResult performAddressBusTest(uint32_t base_addr, size_t size);
    HardwareTestResult performDataBusTest(uint32_t base_addr);
    bool verifyTestPattern(uint32_t address, TestPattern pattern);
    double measureSignalQuality(const std::string& signal_name);
    double measureTimingAccuracy(const std::string& clock_name);
    void logTestResult(const HardwareTestResult& result);
    void updateComplianceStatus(const HardwareTestResult& result);
};

} // namespace hal
} // namespace autopilot