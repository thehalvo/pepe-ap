#ifndef ENVIRONMENTAL_QUALIFICATION_TESTING_H
#define ENVIRONMENTAL_QUALIFICATION_TESTING_H

#include "ap_types.h"
#include <chrono>
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <functional>

namespace ap {

/**
 * @file environmental_qualification_testing.h
 * @brief Environmental Qualification Testing Framework
 *
 * Provides environmental stress testing documentation and validation for
 * autopilot system software under extreme environmental conditions.
 * Software testing is complete; this framework generates environmental
 * qualification test evidence for certification.
 *
 * Compliance:
 * - DO-178C: Software under environmental stress validation
 * - DO-160G: Environmental testing standards (all categories)
 * - ARP4754A: System-level environmental qualification requirements
 * - DO-254: Hardware environmental stress correlation
 *
 * Environmental Test Categories (DO-160G):
 * - Section 4: Temperature and Altitude
 * - Section 5: Temperature Variation
 * - Section 6: Humidity
 * - Section 7: Operational Shocks and Crash Safety
 * - Section 8: Vibration
 * - Section 9: Waterproofness
 * - Section 10: Fluids Susceptibility
 * - Section 15: Magnetic Effect
 * - Section 16: Power Input
 * - Section 17: Voltage Spike
 * - Section 18: Audio Frequency Conducted Susceptibility
 * - Section 19: Induced Signal Susceptibility
 * - Section 20: Radio Frequency Susceptibility
 * - Section 21: Emission of Radio Frequency Energy
 *
 * DAL: A (catastrophic failure)
 */

/**
 * @brief Environmental stress test categories per DO-160G
 */
enum class EnvironmentalTestCategory {
    TEMPERATURE_ALTITUDE,           // DO-160G Section 4
    TEMPERATURE_VARIATION,          // DO-160G Section 5
    HUMIDITY,                       // DO-160G Section 6
    OPERATIONAL_SHOCK,              // DO-160G Section 7
    CRASH_SAFETY,                   // DO-160G Section 7
    VIBRATION,                      // DO-160G Section 8
    WATERPROOFNESS,                 // DO-160G Section 9
    FLUIDS_SUSCEPTIBILITY,          // DO-160G Section 10
    SAND_AND_DUST,                  // DO-160G Section 12
    MAGNETIC_EFFECT,                // DO-160G Section 15
    POWER_INPUT,                    // DO-160G Section 16
    VOLTAGE_SPIKE,                  // DO-160G Section 17
    AUDIO_FREQUENCY_SUSCEPTIBILITY, // DO-160G Section 18
    INDUCED_SIGNAL_SUSCEPTIBILITY,  // DO-160G Section 19
    RADIO_FREQUENCY_SUSCEPTIBILITY, // DO-160G Section 20
    RADIO_FREQUENCY_EMISSION,       // DO-160G Section 21
    ELECTROSTATIC_DISCHARGE,        // DO-160G Section 25
    COMBINED_ENVIRONMENT            // Multiple simultaneous stressors
};

/**
 * @brief Environmental severity levels per DO-160G
 */
enum class EnvironmentalSeverityLevel {
    CATEGORY_A,  // Most severe
    CATEGORY_B,
    CATEGORY_C,
    CATEGORY_D,
    CATEGORY_E,
    CATEGORY_F,
    CATEGORY_S,  // Special (project-specific)
    CATEGORY_Z   // Not applicable
};

/**
 * @brief Temperature test profile
 */
struct TemperatureTestProfile {
    double low_operating_temp_c;      // Low operating temperature (°C)
    double high_operating_temp_c;     // High operating temperature (°C)
    double low_storage_temp_c;        // Low storage temperature (°C)
    double high_storage_temp_c;       // High storage temperature (°C)
    double ramp_rate_c_per_min;       // Temperature change rate (°C/min)
    double soak_duration_minutes;     // Duration at extreme temperature
    uint32_t thermal_cycle_count;     // Number of thermal cycles

    // Standard profiles per DO-160G Section 4
    static TemperatureTestProfile createCategory(EnvironmentalSeverityLevel level);
};

/**
 * @brief Altitude test profile
 */
struct AltitudeTestProfile {
    double min_pressure_altitude_ft;  // Minimum pressure altitude (feet)
    double max_pressure_altitude_ft;  // Maximum pressure altitude (feet)
    double rapid_decompression_rate_ft_per_sec; // Rapid decompression rate
    double soak_duration_minutes;     // Duration at altitude
    uint32_t altitude_cycle_count;    // Number of altitude cycles

    // Standard profiles per DO-160G Section 4
    static AltitudeTestProfile createCategory(EnvironmentalSeverityLevel level);
};

/**
 * @brief Humidity test profile
 */
struct HumidityTestProfile {
    double relative_humidity_percent; // Relative humidity (%)
    double temperature_c;             // Temperature during humidity test (°C)
    double duration_hours;            // Test duration (hours)
    uint32_t humidity_cycle_count;    // Number of humidity cycles

    // Standard profiles per DO-160G Section 6
    static HumidityTestProfile createCategory(EnvironmentalSeverityLevel level);
};

/**
 * @brief Vibration test profile
 */
struct VibrationTestProfile {
    double frequency_min_hz;          // Minimum frequency (Hz)
    double frequency_max_hz;          // Maximum frequency (Hz)
    double amplitude_g_rms;           // Vibration amplitude (g RMS)
    double duration_minutes_per_axis; // Test duration per axis
    std::vector<double> resonant_frequencies; // Critical frequencies
    bool sine_wave;                   // True for sine, false for random

    // Standard profiles per DO-160G Section 8
    static VibrationTestProfile createCategory(EnvironmentalSeverityLevel level);
};

/**
 * @brief Shock test profile
 */
struct ShockTestProfile {
    double peak_acceleration_g;       // Peak shock (g)
    double pulse_duration_ms;         // Shock pulse duration (ms)
    uint32_t shocks_per_axis;         // Number of shocks per axis
    std::string pulse_shape;          // Pulse shape (half-sine, sawtooth, etc.)

    // Standard profiles per DO-160G Section 7
    static ShockTestProfile createCategory(EnvironmentalSeverityLevel level);
};

/**
 * @brief EMI/EMC test profile
 */
struct EMITestProfile {
    double frequency_min_mhz;         // Minimum frequency (MHz)
    double frequency_max_mhz;         // Maximum frequency (MHz)
    double field_strength_v_per_m;    // Field strength (V/m)
    double modulation_percent;        // Amplitude modulation (%)
    double modulation_frequency_hz;   // Modulation frequency (Hz)
    std::vector<std::string> test_standards; // Applicable standards

    // Standard profiles per DO-160G Sections 18-21
    static EMITestProfile createCategory(EnvironmentalSeverityLevel level);
};

/**
 * @brief Environmental test conditions
 */
struct EnvironmentalTestConditions {
    EnvironmentalTestCategory category;
    EnvironmentalSeverityLevel severity_level;

    // Test profiles
    TemperatureTestProfile temperature_profile;
    AltitudeTestProfile altitude_profile;
    HumidityTestProfile humidity_profile;
    VibrationTestProfile vibration_profile;
    ShockTestProfile shock_profile;
    EMITestProfile emi_profile;

    // Test configuration
    std::string test_facility;        // Test facility identifier
    std::string test_equipment;       // Test equipment used
    std::string test_procedure_id;    // Test procedure reference
    std::chrono::system_clock::time_point test_date;
    std::string test_engineer;        // Test engineer name
    std::string witness;              // Witness name (certification)

    // Combined environment
    bool combined_temperature_altitude;
    bool combined_temperature_vibration;
    bool combined_humidity_vibration;
    bool combined_emi_vibration;
};

/**
 * @brief Software performance under environmental stress
 */
struct SoftwareEnvironmentalPerformance {
    // Timing performance
    double nominal_cycle_time_ms;     // Nominal cycle time
    double measured_cycle_time_ms;    // Measured under stress
    double max_cycle_time_ms;         // Maximum observed
    double cycle_time_variance_ms;    // Cycle time variance
    bool timing_requirements_met;     // Within timing requirements

    // Functional performance
    uint32_t total_test_cycles;       // Total cycles executed
    uint32_t successful_cycles;       // Successful cycles
    uint32_t functional_errors;       // Functional errors detected
    uint32_t timing_violations;       // Timing violations
    uint32_t watchdog_resets;         // Watchdog timer resets
    uint32_t unexpected_behaviors;    // Unexpected behaviors

    // Memory performance
    double memory_utilization_percent; // Memory utilization (%)
    uint32_t memory_errors;           // Memory errors (ECC/parity)
    uint32_t heap_fragmentation_percent; // Heap fragmentation

    // CPU performance
    double cpu_utilization_percent;   // CPU utilization (%)
    double interrupt_latency_us;      // Interrupt latency (μs)
    uint32_t context_switches;        // Task context switches

    // Communication performance
    uint32_t communication_errors;    // Bus/network errors
    double message_latency_ms;        // Message latency
    uint32_t message_loss_count;      // Lost messages

    // Safety system performance
    bool safety_monitors_functional;  // Safety monitors operational
    bool redundancy_maintained;       // Redundancy maintained
    bool fault_detection_active;      // Fault detection functional

    // Overall assessment
    bool performance_acceptable;      // Performance meets requirements
    std::vector<std::string> degradations; // Performance degradations
    std::vector<std::string> anomalies;    // Anomalies detected
};

/**
 * @brief Environmental test measurement
 */
struct EnvironmentalTestMeasurement {
    std::chrono::steady_clock::time_point timestamp;

    // Environmental parameters
    double temperature_c;             // Current temperature
    double pressure_altitude_ft;      // Current altitude
    double humidity_percent;          // Current humidity
    double vibration_g_rms;           // Current vibration
    double emi_field_strength_v_per_m; // Current EMI field

    // Software state
    bool software_operational;        // Software running normally
    double cycle_time_ms;             // Current cycle time
    double cpu_load_percent;          // Current CPU load
    double memory_used_percent;       // Current memory usage

    // Errors and faults
    uint32_t error_count;             // Errors since test start
    std::vector<std::string> active_faults; // Active fault conditions

    // Protection system status
    bool fep_operational;             // FEP operational
    bool sps_operational;             // SPS operational
    bool sensor_fusion_operational;   // Sensor fusion operational
};

/**
 * @brief Environmental test result
 */
struct EnvironmentalTestResult {
    EnvironmentalTestConditions test_conditions;
    std::chrono::steady_clock::time_point start_time;
    std::chrono::steady_clock::time_point end_time;
    std::chrono::seconds duration;

    // Performance data
    SoftwareEnvironmentalPerformance performance;
    std::vector<EnvironmentalTestMeasurement> measurements;

    // Pass/fail criteria
    bool test_passed;                 // Overall pass/fail
    bool functional_test_passed;      // Functional requirements met
    bool timing_test_passed;          // Timing requirements met
    bool safety_test_passed;          // Safety requirements met
    bool performance_test_passed;     // Performance requirements met

    // Compliance assessment
    bool do160g_compliant;            // DO-160G compliance
    bool do178c_compliant;            // DO-178C compliance
    bool arp4754a_compliant;          // ARP4754A compliance

    // Failure analysis
    std::vector<std::string> failure_modes; // Failure modes detected
    std::vector<std::string> root_causes;   // Root cause analysis
    std::vector<std::string> corrective_actions; // Corrective actions

    // Test data
    std::string test_data_file;       // Test data file path
    std::string video_recording;      // Video recording path
    std::vector<std::string> photographs; // Photograph paths

    // Notes and observations
    std::string test_summary;
    std::vector<std::string> observations;
    std::vector<std::string> recommendations;
};

/**
 * @brief Test suite configuration
 */
struct EnvironmentalTestSuiteConfig {
    std::string test_suite_id;
    std::string aircraft_type;
    std::string system_configuration;
    std::string software_version;
    std::string hardware_version;

    // Test categories to execute
    std::vector<EnvironmentalTestCategory> categories_to_test;

    // Severity levels to test
    std::vector<EnvironmentalSeverityLevel> severity_levels;

    // Test duration settings
    bool perform_extended_duration_tests;
    double extended_test_duration_hours;

    // Combined environment testing
    bool test_combined_environments;
    std::vector<std::pair<EnvironmentalTestCategory, EnvironmentalTestCategory>>
        combined_test_pairs;

    // Pass/fail criteria
    double max_acceptable_timing_degradation_percent;
    double max_acceptable_error_rate;
    uint32_t max_acceptable_functional_errors;
    bool require_zero_safety_violations;

    // Certification requirements
    bool generate_certification_package;
    bool require_witness_signatures;
    std::string certification_authority;
};

/**
 * @brief Certification evidence package
 */
struct EnvironmentalCertificationEvidencePackage {
    std::string package_id;
    std::chrono::system_clock::time_point generation_date;

    // Test results
    std::vector<EnvironmentalTestResult> test_results;

    // Summary statistics
    uint32_t total_tests_performed;
    uint32_t tests_passed;
    uint32_t tests_failed;
    double pass_rate_percent;

    // Coverage metrics
    std::map<EnvironmentalTestCategory, bool> category_coverage;
    std::map<EnvironmentalSeverityLevel, bool> severity_coverage;
    double environmental_coverage_percent;

    // Compliance assessment
    bool all_do160g_tests_passed;
    bool all_do178c_requirements_met;
    bool all_arp4754a_requirements_met;
    bool certification_ready;

    // Documentation
    std::string test_report_path;
    std::string certification_report_path;
    std::string traceability_matrix_path;
    std::string evidence_archive_path;

    // Signatures
    std::string test_engineer_signature;
    std::string quality_assurance_signature;
    std::string certification_authority_signature;
    std::chrono::system_clock::time_point signature_date;

    // Recommendations
    std::vector<std::string> certification_recommendations;
    std::vector<std::string> open_items;
};

/**
 * @brief Environmental Qualification Testing Framework
 *
 * Provides environmental stress testing and certification documentation
 * for autopilot software systems. Validates software performance under
 * extreme environmental conditions per DO-160G standards.
 *
 * Key Features:
 * - DO-160G environmental test execution and documentation
 * - DO-178C software environmental qualification evidence
 * - ARP4754A system-level environmental compliance
 * - Automated certification evidence generation
 * - Real-time performance monitoring under stress
 * - Combined environment testing
 *
 * DAL: A (catastrophic failure)
 */
class EnvironmentalQualificationTesting {
public:
    /**
     * @brief Constructor
     */
    EnvironmentalQualificationTesting();

    /**
     * @brief Destructor
     */
    ~EnvironmentalQualificationTesting() = default;

    // Configuration

    /**
     * @brief Configure test suite
     * @param config Test suite configuration
     * @return StatusCode::OK on success
     */
    StatusCode configureTestSuite(const EnvironmentalTestSuiteConfig& config);

    /**
     * @brief Get current test suite configuration
     * @return Current configuration
     */
    const EnvironmentalTestSuiteConfig& getConfiguration() const { return config_; }

    // Test Execution

    /**
     * @brief Execute single environmental test
     * @param conditions Test conditions
     * @param system_under_test System being tested
     * @return Test result
     */
    EnvironmentalTestResult executeEnvironmentalTest(
        const EnvironmentalTestConditions& conditions,
        std::function<void(const EnvironmentalTestMeasurement&)> system_under_test);

    /**
     * @brief Execute complete test suite
     * @param system_under_test System being tested
     * @return Vector of all test results
     */
    std::vector<EnvironmentalTestResult> executeTestSuite(
        std::function<void(const EnvironmentalTestMeasurement&)> system_under_test);

    /**
     * @brief Execute temperature stress test
     * @param profile Temperature test profile
     * @param system_under_test System being tested
     * @return Test result
     */
    EnvironmentalTestResult executeTemperatureTest(
        const TemperatureTestProfile& profile,
        std::function<void(const EnvironmentalTestMeasurement&)> system_under_test);

    /**
     * @brief Execute altitude stress test
     * @param profile Altitude test profile
     * @param system_under_test System being tested
     * @return Test result
     */
    EnvironmentalTestResult executeAltitudeTest(
        const AltitudeTestProfile& profile,
        std::function<void(const EnvironmentalTestMeasurement&)> system_under_test);

    /**
     * @brief Execute vibration stress test
     * @param profile Vibration test profile
     * @param system_under_test System being tested
     * @return Test result
     */
    EnvironmentalTestResult executeVibrationTest(
        const VibrationTestProfile& profile,
        std::function<void(const EnvironmentalTestMeasurement&)> system_under_test);

    /**
     * @brief Execute EMI/EMC test
     * @param profile EMI test profile
     * @param system_under_test System being tested
     * @return Test result
     */
    EnvironmentalTestResult executeEMITest(
        const EMITestProfile& profile,
        std::function<void(const EnvironmentalTestMeasurement&)> system_under_test);

    /**
     * @brief Execute combined environment test
     * @param conditions Combined test conditions
     * @param system_under_test System being tested
     * @return Test result
     */
    EnvironmentalTestResult executeCombinedEnvironmentTest(
        const EnvironmentalTestConditions& conditions,
        std::function<void(const EnvironmentalTestMeasurement&)> system_under_test);

    // Performance Monitoring

    /**
     * @brief Record test measurement
     * @param measurement Test measurement data
     */
    void recordMeasurement(const EnvironmentalTestMeasurement& measurement);

    /**
     * @brief Evaluate software performance under stress
     * @param measurements Vector of measurements
     * @return Performance assessment
     */
    SoftwareEnvironmentalPerformance evaluatePerformance(
        const std::vector<EnvironmentalTestMeasurement>& measurements) const;

    /**
     * @brief Check if performance meets requirements
     * @param performance Performance data
     * @return true if requirements met
     */
    bool meetsPerformanceRequirements(
        const SoftwareEnvironmentalPerformance& performance) const;

    // Certification and Reporting

    /**
     * @brief Generate certification evidence package
     * @param test_results All test results
     * @return Certification evidence package
     */
    CertificationEvidencePackage generateCertificationPackage(
        const std::vector<EnvironmentalTestResult>& test_results);

    /**
     * @brief Generate DO-160G compliance report
     * @param test_results Test results
     * @param output_filename Output file path
     * @return true if report generated successfully
     */
    bool generateDO160GComplianceReport(
        const std::vector<EnvironmentalTestResult>& test_results,
        const std::string& output_filename) const;

    /**
     * @brief Generate DO-178C environmental qualification report
     * @param test_results Test results
     * @param output_filename Output file path
     * @return true if report generated successfully
     */
    bool generateDO178CEnvironmentalReport(
        const std::vector<EnvironmentalTestResult>& test_results,
        const std::string& output_filename) const;

    /**
     * @brief Generate ARP4754A system environmental report
     * @param test_results Test results
     * @param output_filename Output file path
     * @return true if report generated successfully
     */
    bool generateARP4754AEnvironmentalReport(
        const std::vector<EnvironmentalTestResult>& test_results,
        const std::string& output_filename) const;

    /**
     * @brief Generate traceability matrix
     * @param test_results Test results
     * @param output_filename Output file path
     * @return true if matrix generated successfully
     */
    bool generateTraceabilityMatrix(
        const std::vector<EnvironmentalTestResult>& test_results,
        const std::string& output_filename) const;

    /**
     * @brief Archive certification evidence
     * @param package Certification evidence package
     * @param archive_path Archive directory path
     * @return true if archived successfully
     */
    bool archiveCertificationEvidence(
        const CertificationEvidencePackage& package,
        const std::string& archive_path) const;

    // Compliance Validation

    /**
     * @brief Validate DO-160G compliance
     * @param test_results Test results
     * @return true if compliant
     */
    bool validateDO160GCompliance(
        const std::vector<EnvironmentalTestResult>& test_results) const;

    /**
     * @brief Validate DO-178C environmental requirements
     * @param test_results Test results
     * @return true if requirements met
     */
    bool validateDO178CRequirements(
        const std::vector<EnvironmentalTestResult>& test_results) const;

    /**
     * @brief Validate ARP4754A environmental requirements
     * @param test_results Test results
     * @return true if requirements met
     */
    bool validateARP4754ARequirements(
        const std::vector<EnvironmentalTestResult>& test_results) const;

    /**
     * @brief Check environmental test coverage
     * @param test_results Test results
     * @return Coverage percentage (0.0 to 100.0)
     */
    double calculateEnvironmentalCoverage(
        const std::vector<EnvironmentalTestResult>& test_results) const;

    // Test History

    /**
     * @brief Add test result to history
     * @param result Test result
     */
    void addTestResult(const EnvironmentalTestResult& result);

    /**
     * @brief Get all test results
     * @return Vector of test results
     */
    const std::vector<EnvironmentalTestResult>& getAllTestResults() const {
        return test_history_;
    }

    /**
     * @brief Clear test history
     */
    void clearTestHistory();

    /**
     * @brief Get test results by category
     * @param category Environmental test category
     * @return Test results for category
     */
    std::vector<EnvironmentalTestResult> getTestResultsByCategory(
        EnvironmentalTestCategory category) const;

private:
    // Helper methods

    /**
     * @brief Initialize environmental test conditions
     * @param category Test category
     * @param severity Severity level
     * @return Test conditions
     */
    EnvironmentalTestConditions initializeTestConditions(
        EnvironmentalTestCategory category,
        EnvironmentalSeverityLevel severity) const;

    /**
     * @brief Assess test pass/fail
     * @param result Test result to assess
     * @return true if test passed
     */
    bool assessTestResult(EnvironmentalTestResult& result) const;

    /**
     * @brief Generate test summary
     * @param result Test result
     * @return Summary string
     */
    std::string generateTestSummary(const EnvironmentalTestResult& result) const;

    /**
     * @brief Format environmental conditions for report
     * @param conditions Test conditions
     * @return Formatted string
     */
    std::string formatTestConditions(const EnvironmentalTestConditions& conditions) const;

    /**
     * @brief Format performance data for report
     * @param performance Performance data
     * @return Formatted string
     */
    std::string formatPerformanceData(
        const SoftwareEnvironmentalPerformance& performance) const;

    // Configuration
    EnvironmentalTestSuiteConfig config_;

    // Test history
    std::vector<EnvironmentalTestResult> test_history_;

    // Current test state
    std::unique_ptr<EnvironmentalTestResult> current_test_;
    bool test_in_progress_;

    // Statistics
    struct Statistics {
        uint32_t total_tests_executed;
        uint32_t tests_passed;
        uint32_t tests_failed;
        std::chrono::system_clock::time_point first_test_date;
        std::chrono::system_clock::time_point last_test_date;
    };
    Statistics statistics_;

    // Certification evidence
    std::unique_ptr<CertificationEvidencePackage> current_package_;
};

} // namespace ap

#endif // ENVIRONMENTAL_QUALIFICATION_TESTING_H
