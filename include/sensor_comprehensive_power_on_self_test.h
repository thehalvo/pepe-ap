#ifndef SENSOR_COMPREHENSIVE_POWER_ON_SELF_TEST_H
#define SENSOR_COMPREHENSIVE_POWER_ON_SELF_TEST_H

#include "ap_types.h"
#include "sensor_interface.h"
#include "sensor_bit_framework.h"
#include "hardware_compliance_tracker.h"
#include <chrono>
#include <memory>
#include <vector>
#include <unordered_map>
#include <functional>
#include <atomic>

namespace ap {

/**
 * @brief Comprehensive Power-On Self-Test for Sensor Interfaces
 *
 * This class implements an exhaustive power-up self-test sequence that goes
 * beyond basic BIT requirements. It performs deep hardware validation,
 * signal path verification, timing analysis, and comprehensive fault detection
 * before the system enters operational mode.
 *
 * Compliant with:
 * - DO-178C DAL A requirements for critical sensor validation
 * - DO-254 hardware/software interface verification
 * - ARP4754A system integration requirements
 *
 * DAL: A (catastrophic failure condition prevention)
 */
class SensorComprehensivePowerOnSelfTest {
public:
    /**
     * @brief Comprehensive test categories beyond basic BIT
     */
    enum class TestCategory {
        // Hardware interface tests
        HARDWARE_INTEGRITY,          // Deep hardware validation
        SIGNAL_PATH_VERIFICATION,    // End-to-end signal path
        TIMING_CHARACTERIZATION,     // Precise timing measurements
        POWER_SEQUENCING,           // Power-up sequence validation

        // Communication tests
        PROTOCOL_COMPLIANCE,        // Bus protocol verification
        DATA_INTEGRITY,            // CRC/checksum validation
        BANDWIDTH_VERIFICATION,    // Communication bandwidth
        ERROR_INJECTION,          // Controlled error testing

        // Sensor-specific tests
        CALIBRATION_VERIFICATION,  // Factory calibration check
        DRIFT_CHARACTERIZATION,   // Initial drift measurement
        NOISE_FLOOR_ANALYSIS,     // Noise characterization
        DYNAMIC_RESPONSE,         // Step response testing

        // System integration tests
        REDUNDANCY_VERIFICATION,   // Cross-channel checks
        VOTING_LOGIC_TEST,        // Voting algorithm verification
        FAILOVER_SIMULATION,      // Failover mechanism test
        TIME_SYNCHRONIZATION,     // Multi-sensor time sync

        // Environmental tests
        TEMPERATURE_COMPENSATION,  // Temp compensation verify
        EMI_SUSCEPTIBILITY,       // EMI baseline measurement
        VIBRATION_BASELINE,       // Vibration noise floor
        PRESSURE_CORRELATION      // Pressure sensor correlation
    };

    /**
     * @brief Detailed test specification
     */
    struct TestSpecification {
        std::string test_id;
        std::string test_name;
        TestCategory category;
        std::vector<std::string> applicable_sensors;
        std::chrono::milliseconds timeout;
        bool is_critical;              // Must pass for system start
        bool requires_special_mode;    // Needs special test mode
        double pass_threshold;         // Pass criteria (0.0-1.0)
        std::string failure_impact;    // Impact of test failure

        // Test parameters
        std::unordered_map<std::string, double> parameters;

        // Expected results
        struct ExpectedResult {
            double min_value;
            double max_value;
            double nominal_value;
            double tolerance_percent;
        };
        std::unordered_map<std::string, ExpectedResult> expected_results;
    };

    /**
     * @brief Comprehensive test result with detailed diagnostics
     */
    struct ComprehensiveTestResult {
        TestSpecification specification;
        bool passed;
        double score;                  // 0.0-1.0 quality score
        std::chrono::steady_clock::time_point start_time;
        std::chrono::steady_clock::time_point end_time;
        double execution_time_ms;

        // Detailed measurements
        std::unordered_map<std::string, double> measurements;
        std::vector<std::string> anomalies;
        std::string failure_analysis;

        // Hardware-specific results
        struct HardwareTestData {
            uint32_t register_tests_passed;
            uint32_t register_tests_failed;
            std::vector<uint32_t> failed_addresses;
            double signal_integrity_score;
            double timing_accuracy_us;
        } hardware_data;

        // Statistical analysis
        struct StatisticalData {
            double mean;
            double std_deviation;
            double min_value;
            double max_value;
            uint32_t sample_count;
            double confidence_interval;
        } statistics;
    };

    /**
     * @brief POST sequence configuration
     */
    struct POSTConfiguration {
        // Test selection
        std::vector<TestSpecification> test_sequence;
        bool enable_all_tests;
        bool stop_on_first_failure;
        bool enable_debug_output;

        // Timing constraints
        std::chrono::milliseconds total_timeout;
        std::chrono::milliseconds critical_test_timeout;

        // Hardware-specific settings
        bool enable_loopback_tests;
        bool enable_error_injection;
        bool enable_stress_testing;
        double stress_test_margin;     // % above nominal

        // Calibration settings
        bool verify_factory_calibration;
        bool allow_field_calibration;
        std::chrono::system_clock::time_point calibration_expiry;

        POSTConfiguration() :
            enable_all_tests(true),
            stop_on_first_failure(false),
            enable_debug_output(false),
            total_timeout(30000),      // 30 seconds
            critical_test_timeout(5000), // 5 seconds
            enable_loopback_tests(true),
            enable_error_injection(true),
            enable_stress_testing(false),
            stress_test_margin(10.0),
            verify_factory_calibration(true),
            allow_field_calibration(false) {}
    };

    /**
     * @brief POST execution status
     */
    struct POSTStatus {
        bool in_progress;
        bool completed;
        bool passed;
        TestCategory current_category;
        std::string current_test;
        double progress_percent;
        uint32_t tests_completed;
        uint32_t tests_remaining;
        uint32_t tests_passed;
        uint32_t tests_failed;
        uint32_t tests_skipped;
        std::chrono::steady_clock::time_point start_time;
        std::chrono::milliseconds elapsed_time;
        std::chrono::milliseconds estimated_time_remaining;
    };

    /**
     * @brief Sensor health assessment from POST
     */
    struct SensorHealthAssessment {
        std::string sensor_id;
        double overall_health_score;   // 0.0-1.0
        bool ready_for_operation;

        // Detailed health metrics
        struct HealthMetrics {
            double hardware_integrity;
            double signal_quality;
            double timing_accuracy;
            double noise_level;
            double calibration_validity;
            double environmental_stability;
        } metrics;

        // Predicted performance
        struct PerformancePrediction {
            double expected_accuracy;
            double expected_drift_rate;
            double expected_mtbf_hours;
            std::chrono::hours calibration_interval;
        } prediction;

        // Maintenance recommendations
        std::vector<std::string> maintenance_items;
        std::chrono::system_clock::time_point next_maintenance;
    };

    SensorComprehensivePowerOnSelfTest();
    ~SensorComprehensivePowerOnSelfTest();

    /**
     * @brief Initialize comprehensive POST system
     * @param sensor_interface Sensor interface reference
     * @param bit_framework BIT framework reference
     * @return Status code
     */
    StatusCode initialize(std::shared_ptr<SensorInterface> sensor_interface,
                         std::shared_ptr<SensorBITFramework> bit_framework);

    /**
     * @brief Configure POST sequence
     * @param config POST configuration
     * @return Status code
     */
    StatusCode configure(const POSTConfiguration& config);

    /**
     * @brief Execute comprehensive power-on self-test
     * @return Overall test result
     */
    StatusCode executeComprehensivePOST();

    /**
     * @brief Execute specific test category
     * @param category Test category to execute
     * @return Test results for category
     */
    std::vector<ComprehensiveTestResult> executeTestCategory(TestCategory category);

    /**
     * @brief Get current POST status
     * @return Current execution status
     */
    POSTStatus getStatus() const;

    /**
     * @brief Get comprehensive test results
     * @return All test results
     */
    std::vector<ComprehensiveTestResult> getTestResults() const;

    /**
     * @brief Get sensor health assessment
     * @param sensor_id Sensor identifier
     * @return Health assessment
     */
    SensorHealthAssessment getSensorHealthAssessment(const std::string& sensor_id) const;

    /**
     * @brief Generate POST report for certification
     * @return Detailed POST report
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Register custom comprehensive test
     * @param spec Test specification
     * @param test_func Test implementation
     */
    void registerCustomTest(const TestSpecification& spec,
                           std::function<ComprehensiveTestResult()> test_func);

    /**
     * @brief Set progress callback
     * @param callback Progress notification function
     */
    void setProgressCallback(std::function<void(const POSTStatus&)> callback);

    /**
     * @brief Abort running POST
     * @return Status code
     */
    StatusCode abortPOST();

private:
    // Hardware interface tests
    ComprehensiveTestResult executeHardwareIntegrityTest(const std::string& sensor_id);
    ComprehensiveTestResult executeSignalPathVerification(const std::string& sensor_id);
    ComprehensiveTestResult executeTimingCharacterization(const std::string& sensor_id);
    ComprehensiveTestResult executePowerSequencingTest(const std::string& sensor_id);

    // Communication tests
    ComprehensiveTestResult executeProtocolComplianceTest(const std::string& sensor_id);
    ComprehensiveTestResult executeDataIntegrityTest(const std::string& sensor_id);
    ComprehensiveTestResult executeBandwidthVerification(const std::string& sensor_id);
    ComprehensiveTestResult executeErrorInjectionTest(const std::string& sensor_id);

    // Sensor-specific tests
    ComprehensiveTestResult executeCalibrationVerification(const std::string& sensor_id);
    ComprehensiveTestResult executeDriftCharacterization(const std::string& sensor_id);
    ComprehensiveTestResult executeNoiseFloorAnalysis(const std::string& sensor_id);
    ComprehensiveTestResult executeDynamicResponseTest(const std::string& sensor_id);

    // System integration tests
    ComprehensiveTestResult executeRedundancyVerification();
    ComprehensiveTestResult executeVotingLogicTest();
    ComprehensiveTestResult executeFailoverSimulation();
    ComprehensiveTestResult executeTimeSynchronizationTest();

    // Environmental tests
    ComprehensiveTestResult executeTemperatureCompensationTest(const std::string& sensor_id);
    ComprehensiveTestResult executeEMISusceptibilityTest(const std::string& sensor_id);
    ComprehensiveTestResult executeVibrationBaselineTest(const std::string& sensor_id);
    ComprehensiveTestResult executePressureCorrelationTest();

    // Helper functions
    void updateHealthAssessment(const std::string& sensor_id);
    void analyzeTestTrends();
    void performRootCauseAnalysis(const ComprehensiveTestResult& failed_test);
    bool meetsMinimumRequirements() const;
    void generateMaintenancePredictions();

    // Core components
    std::shared_ptr<SensorInterface> sensor_interface_;
    std::shared_ptr<SensorBITFramework> bit_framework_;
    std::shared_ptr<HardwareComplianceTracker> hw_compliance_;

    // Configuration
    POSTConfiguration config_;
    std::vector<TestSpecification> test_specifications_;

    // State management
    std::atomic<bool> post_active_;
    std::atomic<bool> abort_requested_;
    POSTStatus current_status_;

    // Results storage
    std::vector<ComprehensiveTestResult> test_results_;
    std::unordered_map<std::string, SensorHealthAssessment> health_assessments_;

    // Custom tests
    std::unordered_map<std::string, std::function<ComprehensiveTestResult()>> custom_tests_;

    // Callbacks
    std::function<void(const POSTStatus&)> progress_callback_;

    // Performance tracking
    std::chrono::steady_clock::time_point post_start_time_;
    std::unordered_map<TestCategory, std::chrono::milliseconds> category_durations_;

    // Thread safety
    mutable std::mutex mutex_;

    // Constants
    static constexpr double MIN_HEALTH_SCORE_FOR_OPERATION = 0.85;
    static constexpr size_t MAX_RETRY_ATTEMPTS = 3;
    static constexpr std::chrono::milliseconds INTER_TEST_DELAY{100};
};

} // namespace ap

#endif // SENSOR_COMPREHENSIVE_POWER_ON_SELF_TEST_H