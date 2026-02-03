#ifndef DAL_A_SENSOR_CORRECTION_VALIDATOR_H
#define DAL_A_SENSOR_CORRECTION_VALIDATOR_H

/**
 * @file dal_a_sensor_correction_validator.h
 * @brief DAL A Validation Framework for Advanced Sensor Corrections
 *
 * This component implements validation that software performing advanced
 * sensor corrections meets DO-178C DAL A requirements per SR-SIF-02:
 *
 * "The software shall meet DO-178C DAL A for advanced corrections or
 *  functions with direct effect on safety."
 *
 * Advanced corrections include:
 * - Sensor fusion algorithms that affect flight control decisions
 * - Calibration corrections applied to safety-critical sensor data
 * - Error compensation algorithms (bias, drift, scale factor)
 * - Cross-sensor validation and voting logic
 * - Sensor health assessment that affects data selection
 *
 * The framework validates:
 * - MC/DC structural coverage requirements (CR-SW-01)
 * - Requirements traceability (CR-SW-05, CR-SW-08)
 * - Safety-critical data integrity
 * - Real-time execution constraints
 * - Deterministic behavior under fault conditions
 *
 * Reference Standards:
 * - DO-178C Software Considerations in Airborne Systems
 * - DO-254 Design Assurance Guidance for Airborne Electronic Hardware
 * - ARP4754A Guidelines for Development of Civil Aircraft and Systems
 */

#include "certification.h"
#include "ap_types.h"
#include "sensor_interface.h"
#include <memory>
#include <string>
#include <vector>
#include <unordered_map>
#include <chrono>
#include <mutex>
#include <functional>
#include <optional>
#include <atomic>

namespace ap {
namespace validation {

/**
 * @brief Categories of advanced sensor corrections requiring DAL A
 */
enum class AdvancedCorrectionCategory {
    // Sensor Fusion Corrections
    KALMAN_FILTER_FUSION,           ///< Kalman filter based sensor fusion
    COMPLEMENTARY_FILTER_FUSION,    ///< Complementary filter fusion
    WEIGHTED_AVERAGE_FUSION,        ///< Weighted average fusion
    BAYESIAN_FUSION,                ///< Bayesian estimation fusion

    // Calibration Corrections
    BIAS_CORRECTION,                ///< Sensor bias compensation
    SCALE_FACTOR_CORRECTION,        ///< Scale factor compensation
    TEMPERATURE_COMPENSATION,       ///< Temperature-based correction
    POSITION_ERROR_CORRECTION,      ///< Position error correction (air data)
    ALIGNMENT_CORRECTION,           ///< Sensor alignment correction (INS)

    // Error Compensation
    DRIFT_COMPENSATION,             ///< Long-term drift compensation
    NONLINEARITY_CORRECTION,        ///< Nonlinearity compensation
    HYSTERESIS_CORRECTION,          ///< Hysteresis compensation
    QUANTIZATION_CORRECTION,        ///< Quantization error correction

    // Validation and Selection
    CROSS_SENSOR_VALIDATION,        ///< Cross-check between sensors
    VOTING_LOGIC,                   ///< Multi-sensor voting
    DATA_SOURCE_SELECTION,          ///< Active source selection
    REASONABLENESS_CHECK,           ///< Value reasonableness validation

    // Health Assessment
    HEALTH_SCORE_CALCULATION,       ///< Sensor health scoring
    DEGRADATION_DETECTION,          ///< Degradation pattern detection
    FAILURE_MODE_DETECTION,         ///< Failure mode identification
    RUL_PREDICTION                  ///< Remaining useful life prediction
};

/**
 * @brief DO-178C DAL A objective categories
 */
enum class DALA_ObjectiveCategory {
    // Software Planning Process
    PLANNING_PROCESS,               ///< Section 4 objectives

    // Software Development Process
    REQUIREMENTS_PROCESS,           ///< Section 5.1 objectives
    DESIGN_PROCESS,                 ///< Section 5.2 objectives
    CODING_STANDARDS,               ///< Section 5.3 objectives
    INTEGRATION_PROCESS,            ///< Section 5.4 objectives

    // Software Verification Process
    VERIFICATION_PLANNING,          ///< Section 6.1 objectives
    REQUIREMENTS_VERIFICATION,      ///< Section 6.2 objectives
    DESIGN_VERIFICATION,            ///< Section 6.3 objectives
    CODE_VERIFICATION,              ///< Section 6.4 objectives
    INTEGRATION_VERIFICATION,       ///< Section 6.5 objectives
    STRUCTURAL_COVERAGE             ///< Section 6.4.4 objectives (MC/DC)
};

/**
 * @brief MC/DC coverage measurement
 */
struct MCDCCoverageData {
    std::string function_id;
    std::string function_name;
    uint32_t total_conditions;
    uint32_t covered_conditions;
    uint32_t total_decisions;
    uint32_t covered_decisions;
    double condition_coverage_percent;
    double decision_coverage_percent;
    double mcdc_coverage_percent;
    bool meets_dal_a_requirement;
    std::vector<std::string> uncovered_conditions;
    std::vector<std::string> uncovered_decisions;
    std::chrono::system_clock::time_point analysis_date;
};

/**
 * @brief Advanced correction function registration
 */
struct AdvancedCorrectionFunction {
    std::string function_id;
    std::string function_name;
    AdvancedCorrectionCategory category;
    std::string source_file;
    uint32_t line_number_start;
    uint32_t line_number_end;
    std::vector<std::string> input_parameters;
    std::vector<std::string> output_parameters;
    std::vector<std::string> affected_sensor_types;
    bool affects_flight_control;
    bool requires_dal_a;
    std::string dal_a_justification;
    MCDCCoverageData coverage_data;
    std::vector<std::string> requirement_trace_ids;
    std::vector<std::string> test_case_ids;
};

/**
 * @brief DAL A validation result for a correction function
 */
struct DALAValidationResult {
    std::string function_id;
    bool is_compliant;

    // MC/DC Coverage (CR-SW-01)
    bool mcdc_coverage_met;
    double mcdc_coverage_achieved;
    std::vector<std::string> coverage_gaps;

    // Requirements Traceability (CR-SW-05, CR-SW-08)
    bool requirements_traced;
    size_t requirements_count;
    size_t traced_requirements_count;
    std::vector<std::string> untraced_requirements;

    // Test Coverage (CR-SW-08)
    bool test_coverage_met;
    size_t test_cases_count;
    size_t test_cases_passed;
    std::vector<std::string> failed_test_cases;

    // Data Integrity
    bool data_integrity_verified;
    std::vector<std::string> data_integrity_issues;

    // Timing Analysis
    bool timing_requirements_met;
    double max_execution_time_us;
    double allowed_execution_time_us;
    std::vector<std::string> timing_violations;

    // Determinism
    bool deterministic_behavior_verified;
    std::vector<std::string> non_deterministic_paths;

    // Overall Assessment
    std::string compliance_status;
    std::vector<std::string> blocking_issues;
    std::vector<std::string> recommendations;
    std::chrono::system_clock::time_point validation_date;
    std::string validated_by;
};

/**
 * @brief Configuration for DAL A validation
 */
struct DALAValidationConfig {
    // Coverage thresholds
    double required_mcdc_coverage{100.0};           ///< Required MC/DC (100% for DAL A)
    double required_condition_coverage{100.0};      ///< Required condition coverage
    double required_decision_coverage{100.0};       ///< Required decision coverage

    // Requirements traceability
    bool enforce_requirements_trace{true};          ///< Require requirements traceability
    bool enforce_test_case_trace{true};             ///< Require test case traceability

    // Timing analysis
    bool enforce_timing_analysis{true};             ///< Require timing analysis
    double default_max_execution_us{1000.0};        ///< Default max execution time

    // Data integrity
    bool enforce_data_integrity_checks{true};       ///< Require data integrity checks
    bool enforce_crc_protection{true};              ///< Require CRC on data

    // Independence requirements
    bool require_independent_verification{true};    ///< Require independent verification
    bool require_independent_review{true};          ///< Require independent review

    // Reporting
    bool generate_detailed_reports{true};
    bool log_validation_activities{true};
};

/**
 * @brief DAL A compliance statistics
 */
struct DALAComplianceStatistics {
    size_t total_correction_functions;
    size_t dal_a_required_functions;
    size_t compliant_functions;
    size_t non_compliant_functions;
    size_t pending_verification;

    double overall_mcdc_coverage;
    double overall_requirements_trace_coverage;
    double overall_test_coverage;

    std::map<AdvancedCorrectionCategory, size_t> functions_by_category;
    std::map<AdvancedCorrectionCategory, double> coverage_by_category;

    std::vector<std::string> critical_gaps;
    std::vector<std::string> improvement_areas;
};

/**
 * @brief DAL A Sensor Correction Validator
 *
 * This class validates that software performing advanced sensor corrections
 * meets DO-178C DAL A requirements per SR-SIF-02. It tracks coverage,
 * requirements traceability, and generates certification evidence.
 *
 * Implements requirements:
 * - SR-SIF-02: Software shall meet DO-178C DAL A for advanced corrections
 *              or functions with direct effect on safety
 * - CR-SW-01: All DAL A software modules shall achieve MC/DC structural coverage
 * - CR-SW-05: Software requirements shall be traceable to system requirements
 * - CR-SW-08: Test cases shall be traceable to software requirements
 */
class DALASensorCorrectionValidator {
public:
    DALASensorCorrectionValidator();
    ~DALASensorCorrectionValidator();

    /**
     * @brief Initialize the validator
     * @param config Validation configuration
     * @return Status code
     */
    StatusCode initialize(const DALAValidationConfig& config);

    /**
     * @brief Shutdown the validator
     * @return Status code
     */
    StatusCode shutdown();

    // =========================================================================
    // Correction Function Registration
    // =========================================================================

    /**
     * @brief Register an advanced correction function for DAL A tracking
     * @param function Function registration record
     * @return Status code
     */
    StatusCode registerCorrectionFunction(const AdvancedCorrectionFunction& function);

    /**
     * @brief Unregister a correction function
     * @param function_id Function identifier
     * @return Status code
     */
    StatusCode unregisterCorrectionFunction(const std::string& function_id);

    /**
     * @brief Get registered correction function
     * @param function_id Function identifier
     * @return Function record if found
     */
    std::optional<AdvancedCorrectionFunction> getCorrectionFunction(
        const std::string& function_id) const;

    /**
     * @brief Get all registered correction functions
     * @return Vector of function records
     */
    std::vector<AdvancedCorrectionFunction> getAllCorrectionFunctions() const;

    /**
     * @brief Get correction functions by category
     * @param category Correction category
     * @return Vector of matching functions
     */
    std::vector<AdvancedCorrectionFunction> getFunctionsByCategory(
        AdvancedCorrectionCategory category) const;

    /**
     * @brief Get functions requiring DAL A
     * @return Vector of DAL A required functions
     */
    std::vector<AdvancedCorrectionFunction> getDALARequiredFunctions() const;

    // =========================================================================
    // Coverage Data Management
    // =========================================================================

    /**
     * @brief Update MC/DC coverage data for a function
     * @param function_id Function identifier
     * @param coverage Coverage data
     * @return Status code
     */
    StatusCode updateMCDCCoverage(const std::string& function_id,
                                  const MCDCCoverageData& coverage);

    /**
     * @brief Get coverage data for a function
     * @param function_id Function identifier
     * @return Coverage data if available
     */
    std::optional<MCDCCoverageData> getMCDCCoverage(
        const std::string& function_id) const;

    /**
     * @brief Import coverage data from analysis tool
     * @param coverage_file_path Path to coverage analysis file
     * @return Status code
     */
    StatusCode importCoverageData(const std::string& coverage_file_path);

    // =========================================================================
    // Requirements Traceability
    // =========================================================================

    /**
     * @brief Link requirement to correction function
     * @param function_id Function identifier
     * @param requirement_id Requirement identifier
     * @return Status code
     */
    StatusCode linkRequirement(const std::string& function_id,
                               const std::string& requirement_id);

    /**
     * @brief Link test case to correction function
     * @param function_id Function identifier
     * @param test_case_id Test case identifier
     * @return Status code
     */
    StatusCode linkTestCase(const std::string& function_id,
                            const std::string& test_case_id);

    /**
     * @brief Get traceability for function
     * @param function_id Function identifier
     * @return Pair of requirement IDs and test case IDs
     */
    std::pair<std::vector<std::string>, std::vector<std::string>>
    getTraceability(const std::string& function_id) const;

    // =========================================================================
    // Validation
    // =========================================================================

    /**
     * @brief Validate DAL A compliance for a function
     * @param function_id Function identifier
     * @return Validation result
     */
    DALAValidationResult validateFunction(const std::string& function_id);

    /**
     * @brief Validate DAL A compliance for all registered functions
     * @return Map of function IDs to validation results
     */
    std::unordered_map<std::string, DALAValidationResult> validateAllFunctions();

    /**
     * @brief Validate MC/DC coverage meets DAL A requirements
     * @param function_id Function identifier
     * @return true if coverage meets requirements
     */
    bool validateMCDCCoverage(const std::string& function_id) const;

    /**
     * @brief Validate requirements traceability
     * @param function_id Function identifier
     * @return Vector of traceability issues
     */
    std::vector<std::string> validateRequirementsTraceability(
        const std::string& function_id) const;

    /**
     * @brief Validate test coverage
     * @param function_id Function identifier
     * @return Vector of test coverage gaps
     */
    std::vector<std::string> validateTestCoverage(
        const std::string& function_id) const;

    // =========================================================================
    // Compliance Assessment
    // =========================================================================

    /**
     * @brief Check if function is DAL A compliant
     * @param function_id Function identifier
     * @return true if compliant
     */
    bool isFunctionCompliant(const std::string& function_id) const;

    /**
     * @brief Get compliance statistics
     * @return Compliance statistics
     */
    DALAComplianceStatistics getComplianceStatistics() const;

    /**
     * @brief Get non-compliant functions
     * @return Vector of non-compliant function IDs with reasons
     */
    std::vector<std::pair<std::string, std::string>> getNonCompliantFunctions() const;

    /**
     * @brief Get functions with coverage gaps
     * @return Vector of function IDs with coverage below threshold
     */
    std::vector<std::pair<std::string, double>> getFunctionsWithCoverageGaps() const;

    // =========================================================================
    // Certification Support
    // =========================================================================

    /**
     * @brief Generate DAL A compliance report
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateComplianceReport(const std::string& output_path);

    /**
     * @brief Generate MC/DC coverage report
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateCoverageReport(const std::string& output_path);

    /**
     * @brief Generate requirements traceability matrix
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateTraceabilityMatrix(const std::string& output_path);

    /**
     * @brief Generate certification evidence package
     * @param output_directory Output directory
     * @return Status code
     */
    StatusCode generateCertificationEvidence(const std::string& output_directory);

    /**
     * @brief Generate SR-SIF-02 compliance report
     * @return Compliance report string
     */
    std::string generateSRSIF02ComplianceReport() const;

    // =========================================================================
    // Runtime Monitoring
    // =========================================================================

    /**
     * @brief Start runtime execution monitoring
     * @param function_id Function identifier
     * @return Monitoring session ID
     */
    uint64_t startExecutionMonitoring(const std::string& function_id);

    /**
     * @brief End runtime execution monitoring
     * @param session_id Monitoring session ID
     * @param execution_time_us Actual execution time in microseconds
     */
    void endExecutionMonitoring(uint64_t session_id, double execution_time_us);

    /**
     * @brief Get execution statistics for function
     * @param function_id Function identifier
     * @return Execution statistics (min, max, avg times)
     */
    std::tuple<double, double, double> getExecutionStatistics(
        const std::string& function_id) const;

    /**
     * @brief Check if function meets timing requirements
     * @param function_id Function identifier
     * @param max_allowed_time_us Maximum allowed execution time
     * @return true if timing requirements met
     */
    bool checkTimingCompliance(const std::string& function_id,
                               double max_allowed_time_us) const;

    // =========================================================================
    // Callbacks
    // =========================================================================

    /**
     * @brief Set compliance violation callback
     * @param callback Function called on compliance violations
     */
    void setComplianceViolationCallback(
        std::function<void(const std::string& function_id,
                          const std::string& violation_type,
                          const std::string& details)> callback);

    /**
     * @brief Set coverage threshold breach callback
     * @param callback Function called when coverage drops below threshold
     */
    void setCoverageThresholdCallback(
        std::function<void(const std::string& function_id,
                          double current_coverage,
                          double required_coverage)> callback);

private:
    // Configuration
    DALAValidationConfig config_;
    std::atomic<bool> initialized_{false};

    // Data storage
    mutable std::mutex data_mutex_;
    std::unordered_map<std::string, AdvancedCorrectionFunction> functions_;
    std::unordered_map<std::string, DALAValidationResult> validation_results_;

    // Execution monitoring
    struct ExecutionSession {
        std::string function_id;
        std::chrono::steady_clock::time_point start_time;
    };
    std::unordered_map<uint64_t, ExecutionSession> active_sessions_;
    std::unordered_map<std::string, std::vector<double>> execution_times_;
    std::atomic<uint64_t> next_session_id_{1};

    // Callbacks
    std::function<void(const std::string&, const std::string&,
                      const std::string&)> violation_callback_;
    std::function<void(const std::string&, double, double)> coverage_callback_;

    // Internal helper methods
    bool validateDataIntegrity(const std::string& function_id) const;
    bool validateDeterminism(const std::string& function_id) const;
    std::string categoryToString(AdvancedCorrectionCategory category) const;
    std::string generateUniqueId(const std::string& prefix) const;
    std::string formatTimestamp(std::chrono::system_clock::time_point tp) const;
    void notifyComplianceViolation(const std::string& function_id,
                                   const std::string& type,
                                   const std::string& details);
    void notifyCoverageThreshold(const std::string& function_id,
                                 double current, double required);
};

/**
 * @brief Factory for creating DAL A validation infrastructure
 */
class DALASensorCorrectionValidatorFactory {
public:
    /**
     * @brief Create validator with standard DAL A configuration
     * @return Unique pointer to validator
     */
    static std::unique_ptr<DALASensorCorrectionValidator> createStandardValidator();

    /**
     * @brief Create correction function registration for common algorithms
     * @param category Correction category
     * @param function_name Function name
     * @param source_file Source file path
     * @return Pre-configured function registration
     */
    static AdvancedCorrectionFunction createStandardFunction(
        AdvancedCorrectionCategory category,
        const std::string& function_name,
        const std::string& source_file);

    /**
     * @brief Register standard sensor fusion functions
     * @param validator Validator instance
     */
    static void registerStandardFusionFunctions(
        DALASensorCorrectionValidator& validator);

    /**
     * @brief Register standard calibration functions
     * @param validator Validator instance
     */
    static void registerStandardCalibrationFunctions(
        DALASensorCorrectionValidator& validator);

    /**
     * @brief Register standard validation functions
     * @param validator Validator instance
     */
    static void registerStandardValidationFunctions(
        DALASensorCorrectionValidator& validator);
};

} // namespace validation
} // namespace ap

#endif // DAL_A_SENSOR_CORRECTION_VALIDATOR_H
