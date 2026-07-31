#ifndef FLIGHT_TEST_TIMING_PROCEDURES_H
#define FLIGHT_TEST_TIMING_PROCEDURES_H

/**
 * @file flight_test_timing_procedures.h
 * @brief Flight Test Timing Procedures for CR-PT-03/CR-PT-04 Compliance
 *
 * This module provides operational flight test procedures for real-time timing
 * verification during actual aircraft operation. It bridges the gap between
 * HIL test infrastructure timing validation and flight test certification evidence.
 *
 * Requirements addressed:
 * - CR-PT-03: Flight test results shall demonstrate compliance with all real-time
 *             constraints under nominal conditions
 * - CR-PT-04: Flight test results shall demonstrate compliance with all real-time
 *             constraints under fault conditions
 * - VR-FCC-01: Lab and HIL tests shall demonstrate all functional modes under
 *              normal and fault conditions meet timing and performance constraints
 * - VR-FCC-03: Latency tests shall confirm the 20 ms cycle time under worst-case loads
 * - PR-FCC-01: System shall complete each FCC iteration cycle within 20 ms
 * - PR-FCC-02: Total loop delay from sensor input to actuator command <= 40 ms
 * - PR-FEP-01: FEP shall detect envelope exceedance and initiate override within 200 ms
 * - PR-SP-03: Stick pusher command within 1 second of sustained critical AoA exceedance
 *
 * DAL: A (certification critical)
 */

#include "ap_types.h"
#include "flight_test_compliance_documentation.h"
#include "fcc_flight_test_certification.h"
#include "fcc_hil_test_framework_integration.h"
#include "flight_data_recorder_acquisition.h"
#include "airborne_telemetry_acquisition.h"
#include "reliability_compliance_validator.h"
#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <map>
#include <functional>
#include <mutex>
#include <atomic>

namespace ap {
namespace flight_test {
namespace timing {

using ap::DesignAssuranceLevel;

/**
 * @brief Timing test condition category
 */
enum class TimingTestCondition {
    NOMINAL,                    // Normal operating conditions
    WORST_CASE_LOAD,           // Maximum computational load
    SENSOR_DEGRADED,           // Single sensor failure
    CHANNEL_FAILOVER,          // During FCC channel transition
    HIGH_TURBULENCE,           // High sensor update rate
    EXTREME_TEMPERATURE,       // Hot or cold operational limits
    HIGH_ALTITUDE,             // Reduced air density effects
    COMBINED_STRESS            // Multiple stress factors
};

/**
 * @brief Timing acceptance criteria type
 */
enum class AcceptanceCriteriaType {
    ABSOLUTE_LIMIT,            // Must not exceed absolute value
    STATISTICAL_LIMIT,         // 99th percentile requirement
    ZERO_VIOLATIONS,           // No single violation allowed
    MARGIN_REQUIREMENT,        // Must maintain specified margin
    TREND_REQUIREMENT          // Must not show degrading trend
};

/**
 * @brief Timing measurement source
 */
enum class TimingMeasurementSource {
    EMBEDDED_INSTRUMENTATION,  // Built-in timing instrumentation
    EXTERNAL_ANALYZER,         // External logic analyzer
    FDR_TIMESTAMPS,            // Flight Data Recorder timestamps
    TELEMETRY_TIMESTAMPS,      // Telemetry system timestamps
    SYNCHRONIZED_SOURCES       // Multiple synchronized sources
};

/**
 * @brief Flight maneuver category for timing tests
 */
enum class TimingTestManeuver {
    STEADY_LEVEL_FLIGHT,       // Baseline timing measurement
    COORDINATED_TURN,          // Bank angle protection timing
    PITCH_DOUBLET,             // Pitch control response timing
    ACCELERATION_DECELERATION, // Speed protection timing
    STALL_APPROACH,            // Stall protection timing
    OVERSPEED_APPROACH,        // Overspeed protection timing
    AUTOPILOT_ENGAGEMENT,      // Mode transition timing
    AUTOPILOT_DISCONNECT,      // Disconnect response timing
    FAULT_INSERTION,           // Simulated fault response
    GO_AROUND_EXECUTION        // Go-around mode timing
};

/**
 * @brief Single timing measurement record
 */
struct TimingMeasurement {
    std::string measurement_id;
    std::chrono::high_resolution_clock::time_point timestamp;

    std::string timing_parameter;
    double measured_value_ms;
    double required_limit_ms;
    double margin_ms;
    bool within_limit;

    TimingMeasurementSource source;
    double measurement_uncertainty_ms;

    TimingTestCondition condition;
    TimingTestManeuver maneuver;

    struct AircraftContext {
        double altitude_ft;
        double airspeed_kts;
        double aoa_deg;
        double bank_angle_deg;
        double pitch_angle_deg;
        double mach_number;
        double outside_air_temp_c;
        std::string autopilot_mode;
        std::string aircraft_configuration;
    } context;

    std::string notes;
};

/**
 * @brief Timing test acceptance criteria
 */
struct TimingAcceptanceCriteria {
    std::string criteria_id;
    std::string requirement_id;
    std::string parameter_name;

    AcceptanceCriteriaType criteria_type;
    double limit_value_ms;
    double warning_threshold_ms;
    double required_margin_percent;

    size_t minimum_sample_count;
    double maximum_violation_rate_percent;

    std::string pass_statement;
    std::string fail_statement;

    bool is_critical;
    DesignAssuranceLevel dal_level;
};

/**
 * @brief Flight test card for timing verification
 */
struct TimingFlightTestCard {
    std::string test_card_id;
    std::string test_card_number;
    std::string revision;
    std::chrono::system_clock::time_point revision_date;

    std::string title;
    std::string objective;
    std::vector<std::string> requirements_verified;

    DesignAssuranceLevel dal_level;
    TimingTestCondition test_condition;

    struct TestConfiguration {
        double min_altitude_ft;
        double max_altitude_ft;
        double min_airspeed_kts;
        double max_airspeed_kts;
        std::string required_configuration;
        std::string weather_requirements;
        double min_visibility_sm;
        std::string time_of_day_requirement;
        std::vector<std::string> equipment_required;
        std::vector<std::string> crew_required;
    } configuration;

    struct TestProcedure {
        std::vector<std::string> setup_steps;
        std::vector<std::string> execution_steps;
        std::vector<std::string> data_recording_steps;
        std::vector<std::string> completion_steps;
        double estimated_duration_minutes;
        size_t required_repetitions;
    } procedure;

    struct DataRequirements {
        double minimum_sample_rate_hz;
        std::vector<std::string> required_parameters;
        std::vector<std::string> timing_parameters;
        double minimum_data_quality_percent;
        TimingMeasurementSource preferred_source;
        bool require_synchronized_sources;
    } data_requirements;

    std::vector<TimingAcceptanceCriteria> acceptance_criteria;

    struct SafetyConsiderations {
        std::vector<std::string> hazards;
        std::vector<std::string> mitigations;
        std::vector<std::string> abort_criteria;
        std::string recovery_procedure;
        bool requires_chase_aircraft;
        bool requires_telemetry_monitoring;
    } safety;

    std::string approved_by;
    std::string approval_date;
};

/**
 * @brief Result of a timing test card execution
 */
struct TimingTestCardResult {
    std::string result_id;
    std::string test_card_id;
    std::string flight_number;
    std::chrono::system_clock::time_point execution_date;

    struct TestCrew {
        std::string test_pilot;
        std::string test_conductor;
        std::string flight_test_engineer;
        std::string safety_observer;
    } crew;

    struct ActualConditions {
        double altitude_ft;
        double airspeed_kts;
        double outside_air_temp_c;
        double wind_speed_kts;
        double wind_direction_deg;
        std::string turbulence_level;
        std::string actual_configuration;
    } conditions;

    bool test_completed;
    bool test_aborted;
    std::string abort_reason;

    std::vector<TimingMeasurement> measurements;

    struct TimingStatistics {
        std::string parameter;
        double minimum_ms;
        double maximum_ms;
        double average_ms;
        double std_deviation_ms;
        double percentile_99_ms;
        size_t sample_count;
        size_t violations;
        double violation_rate_percent;
    };
    std::vector<TimingStatistics> statistics;

    struct CriteriaResult {
        std::string criteria_id;
        bool passed;
        double measured_value;
        double required_value;
        double margin;
        std::string disposition;
    };
    std::vector<CriteriaResult> criteria_results;

    bool all_criteria_passed;
    std::string overall_result;
    std::vector<std::string> deviations;
    std::vector<std::string> anomalies;

    struct EvidenceArtifacts {
        std::string data_file_path;
        std::string report_file_path;
        std::vector<std::string> plot_file_paths;
        std::string video_file_path;
        std::vector<std::string> telemetry_file_paths;
    } evidence;

    std::string test_pilot_signature;
    std::string fte_signature;
    std::string reviewer_signature;
    std::chrono::system_clock::time_point review_date;
};

/**
 * @brief HIL to flight test correlation for timing
 */
struct TimingCorrelationResult {
    std::string correlation_id;
    std::string hil_test_id;
    std::string flight_test_id;
    std::chrono::system_clock::time_point analysis_date;

    struct ParameterCorrelation {
        std::string parameter;
        double hil_average_ms;
        double flight_average_ms;
        double difference_ms;
        double difference_percent;
        double correlation_coefficient;
        bool acceptable;
        double acceptance_threshold_percent;
    };
    std::vector<ParameterCorrelation> parameter_correlations;

    double overall_correlation_score;
    bool correlation_acceptable;
    double minimum_acceptable_correlation;

    std::vector<std::string> discrepancies;
    std::vector<std::string> discrepancy_resolutions;

    bool suitable_for_certification;
    std::string certification_statement;
};

/**
 * @brief Configuration for flight test timing procedures
 */
struct FlightTestTimingConfig {
    std::string program_id;
    std::string aircraft_type;
    std::string software_version;

    struct TimingRequirements {
        double fcc_cycle_time_limit_ms = 20.0;
        double fcc_loop_delay_limit_ms = 40.0;
        double fep_response_limit_ms = 200.0;
        double stall_warning_limit_ms = 100.0;
        double stick_pusher_limit_ms = 1000.0;
        double mode_transition_limit_ms = 1000.0;
        double pilot_override_limit_ms = 100.0;
        double fault_detection_limit_ms = 100.0;
        double channel_failover_limit_ms = 200.0;
    } timing_requirements;

    struct CorrelationThresholds {
        double min_correlation_score = 0.90;
        double max_timing_difference_percent = 20.0;
        double max_timing_difference_ms = 5.0;
    } correlation_thresholds;

    struct DataQualityRequirements {
        double min_sample_rate_hz = 100.0;
        double min_data_completeness_percent = 99.0;
        double max_timestamp_uncertainty_ms = 0.1;
    } data_quality;

    std::string output_directory;
    bool generate_detailed_reports;
    bool generate_correlation_plots;
};

/**
 * @brief Flight Test Timing Procedure Manager
 *
 * Manages the complete lifecycle of flight test timing procedures from
 * test card generation through execution, data collection, analysis,
 * and certification evidence generation.
 *
 * DAL: A (certification critical)
 */
class FlightTestTimingProcedureManager {
public:
    FlightTestTimingProcedureManager();
    virtual ~FlightTestTimingProcedureManager();

    /**
     * @brief Initialize the manager
     * @param config Configuration settings
     * @return Status code
     */
    virtual StatusCode initialize(const FlightTestTimingConfig& config);

    /**
     * @brief Shutdown the manager
     * @return Status code
     */
    virtual StatusCode shutdown();

    /**
     * @brief Register a timing test card
     * @param test_card Test card definition
     * @return Status code
     */
    virtual StatusCode registerTestCard(const TimingFlightTestCard& test_card);

    /**
     * @brief Load test cards from file
     * @param filepath Path to test card definition file
     * @return Number of cards loaded
     */
    virtual size_t loadTestCards(const std::string& filepath);

    /**
     * @brief Get all registered test cards
     * @return Vector of test cards
     */
    virtual std::vector<TimingFlightTestCard> getTestCards() const;

    /**
     * @brief Get test cards for specific condition
     * @param condition Test condition
     * @return Vector of applicable test cards
     */
    virtual std::vector<TimingFlightTestCard> getTestCardsForCondition(
        TimingTestCondition condition) const;

    /**
     * @brief Start test execution session
     * @param test_card_id Test card to execute
     * @param flight_number Flight number
     * @return Status code
     */
    virtual StatusCode startTestExecution(
        const std::string& test_card_id,
        const std::string& flight_number);

    /**
     * @brief Record timing measurement during execution
     * @param measurement Timing measurement
     * @return Status code
     */
    virtual StatusCode recordMeasurement(const TimingMeasurement& measurement);

    /**
     * @brief Stop test execution and generate results
     * @return Test card result
     */
    virtual TimingTestCardResult stopTestExecution();

    /**
     * @brief Analyze timing data against acceptance criteria
     * @param measurements Vector of measurements
     * @param criteria Acceptance criteria
     * @return Analysis passed status
     */
    virtual bool analyzeTimingData(
        const std::vector<TimingMeasurement>& measurements,
        const std::vector<TimingAcceptanceCriteria>& criteria);

    /**
     * @brief Correlate flight test results with HIL results
     * @param flight_result Flight test result
     * @param hil_test_id HIL test identifier
     * @return Correlation result
     */
    virtual TimingCorrelationResult correlateWithHIL(
        const TimingTestCardResult& flight_result,
        const std::string& hil_test_id);

    /**
     * @brief Generate test card document
     * @param test_card_id Test card ID
     * @param output_file Output file path
     * @return true if successful
     */
    virtual bool generateTestCardDocument(
        const std::string& test_card_id,
        const std::string& output_file);

    /**
     * @brief Generate test result report
     * @param result Test result
     * @param output_file Output file path
     * @return true if successful
     */
    virtual bool generateResultReport(
        const TimingTestCardResult& result,
        const std::string& output_file);

    /**
     * @brief Generate certification compliance report
     * @param results All test results
     * @param output_file Output file path
     * @return true if successful
     */
    virtual bool generateComplianceReport(
        const std::vector<TimingTestCardResult>& results,
        const std::string& output_file);

    /**
     * @brief Generate timing plots
     * @param result Test result
     * @param output_directory Output directory
     * @return true if successful
     */
    virtual bool generateTimingPlots(
        const TimingTestCardResult& result,
        const std::string& output_directory);

    /**
     * @brief Calculate timing statistics
     * @param measurements Vector of measurements
     * @param parameter Parameter name to analyze
     * @return Statistics structure
     */
    virtual TimingTestCardResult::TimingStatistics calculateStatistics(
        const std::vector<TimingMeasurement>& measurements,
        const std::string& parameter);

    /**
     * @brief Check if all required tests are complete
     * @param condition Test condition to check
     * @return Completeness status
     */
    virtual bool checkTestCompleteness(TimingTestCondition condition) const;

    /**
     * @brief Get certification readiness status
     * @return Readiness assessment
     */
    struct CertificationReadiness {
        bool nominal_tests_complete;
        bool fault_tests_complete;
        bool all_criteria_passed;
        bool hil_correlation_complete;
        double overall_readiness_percent;
        std::vector<std::string> outstanding_items;
        std::vector<std::string> blocking_issues;
    };
    virtual CertificationReadiness getCertificationReadiness() const;

    /**
     * @brief Set telemetry acquisition interface
     * @param telemetry Telemetry interface
     */
    void setTelemetryAcquisition(
        std::shared_ptr<AirborneTelemetryAcquisition> telemetry);

    /**
     * @brief Set FDR acquisition interface
     * @param fdr FDR interface
     */
    void setFDRAcquisition(
        std::shared_ptr<FlightDataRecorderAcquisition> fdr);

    /**
     * @brief Set HIL test framework for correlation
     * @param hil HIL framework interface
     */
    void setHILFramework(
        std::shared_ptr<fcc::test::FCCHILTestFrameworkIntegration> hil);

private:
    FlightTestTimingConfig config_;

    mutable std::mutex test_cards_mutex_;
    std::map<std::string, TimingFlightTestCard> test_cards_;

    mutable std::mutex results_mutex_;
    std::vector<TimingTestCardResult> test_results_;

    mutable std::mutex execution_mutex_;
    std::atomic<bool> execution_active_{false};
    std::string current_test_card_id_;
    std::string current_flight_number_;
    std::vector<TimingMeasurement> current_measurements_;
    std::chrono::system_clock::time_point execution_start_;

    std::shared_ptr<AirborneTelemetryAcquisition> telemetry_;
    std::shared_ptr<FlightDataRecorderAcquisition> fdr_;
    std::shared_ptr<fcc::test::FCCHILTestFrameworkIntegration> hil_framework_;

    std::atomic<bool> initialized_{false};

    void computeStatistics(TimingTestCardResult& result);
    void evaluateCriteria(TimingTestCardResult& result);
    void generateHTMLReport(const TimingTestCardResult& result,
                           const std::string& filepath);
    void generatePlotData(const std::vector<TimingMeasurement>& measurements,
                         const std::string& output_dir);
    std::string formatCondition(TimingTestCondition condition) const;
    std::string formatManeuver(TimingTestManeuver maneuver) const;
    std::string formatAcceptanceType(AcceptanceCriteriaType type) const;
};

/**
 * @brief Factory for standard timing test cards
 */
class StandardTimingTestCardFactory {
public:
    static TimingFlightTestCard createFCCCycleTimeNominal();
    static TimingFlightTestCard createFCCCycleTimeWorstCase();
    static TimingFlightTestCard createFCCLoopDelayTest();
    static TimingFlightTestCard createFEPResponseTimeTest();
    static TimingFlightTestCard createStallProtectionTimingTest();
    static TimingFlightTestCard createOverspeedProtectionTimingTest();
    static TimingFlightTestCard createChannelFailoverTimingTest();
    static TimingFlightTestCard createModeTransitionTimingTest();
    static TimingFlightTestCard createPilotOverrideTimingTest();
    static TimingFlightTestCard createFaultDetectionTimingTest();
    static TimingFlightTestCard createCombinedStressTimingTest();

    static std::vector<TimingFlightTestCard> createNominalTestSuite();
    static std::vector<TimingFlightTestCard> createFaultConditionTestSuite();
    static std::vector<TimingFlightTestCard> createCompleteCertificationSuite();
};

/**
 * @brief Real-time timing data collector for flight tests
 */
class FlightTestTimingDataCollector {
public:
    FlightTestTimingDataCollector();
    ~FlightTestTimingDataCollector();

    /**
     * @brief Initialize the collector
     * @param sample_rate_hz Target sample rate
     * @return Status code
     */
    StatusCode initialize(double sample_rate_hz);

    /**
     * @brief Start collection
     * @return Status code
     */
    StatusCode startCollection();

    /**
     * @brief Stop collection
     * @return Status code
     */
    StatusCode stopCollection();

    /**
     * @brief Record FCC cycle time
     * @param cycle_time_ms Measured cycle time
     * @param context Aircraft context
     */
    void recordFCCCycleTime(double cycle_time_ms,
                           const TimingMeasurement::AircraftContext& context);

    /**
     * @brief Record sensor to actuator latency
     * @param latency_ms Measured latency
     * @param context Aircraft context
     */
    void recordSensorToActuatorLatency(double latency_ms,
                                       const TimingMeasurement::AircraftContext& context);

    /**
     * @brief Record FEP intervention response time
     * @param response_time_ms Measured response time
     * @param limit_type Type of limit triggered
     * @param context Aircraft context
     */
    void recordFEPResponse(double response_time_ms,
                          const std::string& limit_type,
                          const TimingMeasurement::AircraftContext& context);

    /**
     * @brief Record mode transition timing
     * @param transition_time_ms Measured transition time
     * @param from_mode Previous mode
     * @param to_mode New mode
     * @param context Aircraft context
     */
    void recordModeTransition(double transition_time_ms,
                             const std::string& from_mode,
                             const std::string& to_mode,
                             const TimingMeasurement::AircraftContext& context);

    /**
     * @brief Record fault detection timing
     * @param detection_time_ms Time to detect fault
     * @param fault_type Type of fault
     * @param context Aircraft context
     */
    void recordFaultDetection(double detection_time_ms,
                             const std::string& fault_type,
                             const TimingMeasurement::AircraftContext& context);

    /**
     * @brief Get collected measurements
     * @return Vector of timing measurements
     */
    std::vector<TimingMeasurement> getMeasurements() const;

    /**
     * @brief Get data quality metrics
     * @return Data quality assessment
     */
    struct DataQualityMetrics {
        double actual_sample_rate_hz;
        double data_completeness_percent;
        size_t dropped_samples;
        double timestamp_accuracy_ms;
        bool meets_requirements;
    };
    DataQualityMetrics getDataQuality() const;

    /**
     * @brief Register callback for real-time monitoring
     * @param callback Callback function
     */
    void registerCallback(
        std::function<void(const TimingMeasurement&)> callback);

private:
    double target_sample_rate_hz_;
    std::atomic<bool> collecting_{false};

    mutable std::mutex measurements_mutex_;
    std::vector<TimingMeasurement> measurements_;

    size_t measurement_counter_;
    std::chrono::high_resolution_clock::time_point collection_start_;

    std::function<void(const TimingMeasurement&)> callback_;

    std::string generateMeasurementId();
};

/**
 * @brief Utility functions for timing analysis
 */
class TimingAnalysisUtils {
public:
    static double calculatePercentile(
        const std::vector<double>& values,
        double percentile);

    static double calculateCorrelationCoefficient(
        const std::vector<double>& x,
        const std::vector<double>& y);

    static bool checkTrendStability(
        const std::vector<TimingMeasurement>& measurements,
        double max_degradation_percent);

    static std::vector<size_t> detectOutliers(
        const std::vector<double>& values,
        double sigma_threshold);

    static std::string generateComplianceStatement(
        const std::vector<TimingTestCardResult>& results,
        TimingTestCondition condition);
};

} // namespace timing
} // namespace flight_test
} // namespace ap

#endif // FLIGHT_TEST_TIMING_PROCEDURES_H
