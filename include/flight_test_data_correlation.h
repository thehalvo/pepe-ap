#ifndef FLIGHT_TEST_DATA_CORRELATION_H
#define FLIGHT_TEST_DATA_CORRELATION_H

#include "hil_test_framework.h"
#include "fep_flight_test_validation.h"
#include "sps_flight_test_environment.h"
#include "reference_instrumentation_comparison_framework.h"
#include "flight_data_recorder_acquisition.h"
#include "airborne_telemetry_acquisition.h"
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>

// Flight Test Data Correlation Framework
// Provides correlation between HIL simulation results and actual flight test data
// for DO-178C certification evidence

namespace flight_test_correlation {

// Test scenario type classification
enum class TestScenarioType {
    FCC_LATENCY,
    SENSOR_FAULT_DETECTION,
    FEP_INTERVENTION,
    SPS_WARNING_ACTIVATION,
    SPS_PUSHER_ACTIVATION,
    MODE_TRANSITION,
    ENVELOPE_LIMIT_APPROACH,
    STALL_APPROACH,
    OVERSPEED_PROTECTION,
    BANK_ANGLE_LIMIT,
    LOAD_FACTOR_LIMIT,
    WINDSHEAR_RECOVERY,
    PILOT_OVERRIDE,
    SENSOR_FUSION_VALIDATION,
    ENVIRONMENTAL_CORRELATION
};

// Flight phase classification for matching
enum class FlightPhase {
    GROUND,
    TAKEOFF,
    CLIMB,
    CRUISE,
    DESCENT,
    APPROACH,
    LANDING,
    GO_AROUND
};

// Environmental conditions for test matching
struct EnvironmentalConditions {
    double temperature_celsius;
    double pressure_altitude_ft;
    double density_altitude_ft;
    double wind_speed_knots;
    double wind_direction_deg;
    double turbulence_level;  // 0-1 scale
    bool icing_conditions;
    double visibility_sm;

    // Tolerance for matching similar conditions
    bool matches(const EnvironmentalConditions& other, double tolerance_factor = 0.1) const {
        return (std::abs(temperature_celsius - other.temperature_celsius) < 10.0 * tolerance_factor &&
                std::abs(pressure_altitude_ft - other.pressure_altitude_ft) < 1000.0 * tolerance_factor &&
                std::abs(turbulence_level - other.turbulence_level) < 0.2 * tolerance_factor);
    }
};

// Aircraft state snapshot for correlation
struct AircraftStateSnapshot {
    double timestamp_sec;

    // Flight state
    double airspeed_kias;
    double altitude_ft;
    double aoa_deg;
    double pitch_deg;
    double roll_deg;
    double yaw_deg;
    double pitch_rate_dps;
    double roll_rate_dps;
    double yaw_rate_dps;
    double vertical_speed_fpm;
    double load_factor_g;

    // Control surfaces
    double elevator_deg;
    double aileron_deg;
    double rudder_deg;

    // Pilot inputs
    double pilot_pitch_input;
    double pilot_roll_input;
    double pilot_yaw_input;

    // System states
    bool fep_active;
    bool sps_active;
    bool stick_shaker_active;
    bool stick_pusher_active;

    FlightPhase phase;
    EnvironmentalConditions environment;
};

// Generic test data point that can represent HIL or flight test data
struct GenericTestDataPoint {
    std::string test_id;
    TestScenarioType scenario_type;
    double timestamp_sec;
    AircraftStateSnapshot state;

    // Test-specific metrics
    std::map<std::string, double> metrics;  // Key = parameter name, Value = measured value

    // Data source identification
    enum class DataSource {
        HIL_SIMULATION,
        FLIGHT_TEST,
        IRON_BIRD,
        DESKTOP_SIMULATION
    } source;

    std::string source_identifier;  // e.g., "HIL-2024-03-15-001", "Flight-Test-N123AB-20240320"
};

// Time series of test data
struct TestDataTimeSeries {
    std::string test_id;
    TestScenarioType scenario_type;
    GenericTestDataPoint::DataSource source;
    std::string source_identifier;
    std::vector<GenericTestDataPoint> data_points;

    // Test metadata
    std::string aircraft_registration;
    std::string test_pilot;
    std::chrono::system_clock::time_point test_date;
    double test_duration_sec;
    std::string test_objectives;

    // Condition summary
    FlightPhase primary_phase;
    EnvironmentalConditions avg_environment;
};

// Correlation result for a single parameter
struct ParameterCorrelation {
    std::string parameter_name;

    // Statistical measures
    double pearson_correlation;      // -1 to +1
    double spearman_correlation;     // -1 to +1 (rank-based, robust to outliers)
    double mean_absolute_error;
    double root_mean_square_error;
    double max_absolute_error;
    double normalized_rmse;          // RMSE / mean of reference data

    // Bias analysis
    double mean_bias;                // Average (HIL - Flight)
    double bias_trend;               // Linear trend in bias over time

    // Time alignment
    double optimal_time_lag_sec;     // Best time shift for correlation
    double cross_correlation_peak;   // Max cross-correlation value

    // Tolerance analysis
    double percent_within_tolerance; // % of points within acceptable tolerance
    double tolerance_threshold;      // The threshold used

    // Quality metrics
    int sample_count;
    bool meets_certification_criteria;
    std::string discrepancy_notes;
};

// Overall correlation result for a test scenario
struct ScenarioCorrelationResult {
    std::string hil_test_id;
    std::string flight_test_id;
    TestScenarioType scenario_type;

    double scenario_match_score;     // 0-1, how well scenarios match

    // Parameter-by-parameter correlation
    std::map<std::string, ParameterCorrelation> parameter_correlations;

    // Overall statistics
    double overall_correlation_score;    // Weighted average of parameter correlations
    double overall_rmse_normalized;      // Combined normalized RMSE
    int parameters_meeting_criteria;
    int total_parameters;

    // Timing validation
    struct TimingValidation {
        std::string timing_requirement;
        double hil_timing_ms;
        double flight_timing_ms;
        double difference_ms;
        bool meets_requirement;
        double requirement_limit_ms;
    };
    std::vector<TimingValidation> timing_validations;

    // Discrepancies requiring investigation
    struct Discrepancy {
        std::string parameter_name;
        std::string description;
        double severity;  // 0-1, 1 = critical
        std::string recommended_action;
    };
    std::vector<Discrepancy> discrepancies;

    // Certification assessment
    bool suitable_for_certification_credit;
    std::string certification_notes;
    std::vector<std::string> evidence_artifacts;  // Paths to supporting data
};

// Configuration for correlation analysis
struct CorrelationConfig {
    // Matching tolerances
    double time_alignment_window_sec = 10.0;
    double state_matching_tolerance = 0.2;  // 20% tolerance for state matching

    // Parameter-specific tolerances
    std::map<std::string, double> parameter_tolerances;

    // Certification criteria
    double min_correlation_for_cert = 0.90;     // Pearson >= 0.90
    double max_normalized_rmse = 0.10;          // NRMSE <= 10%
    double min_within_tolerance_pct = 95.0;     // 95% within tolerance

    // Time series alignment
    bool auto_align_time_series = true;
    double max_time_lag_sec = 2.0;

    // Filtering
    bool exclude_transient_startup = true;
    double transient_exclusion_time_sec = 5.0;

    // Report generation
    bool generate_plots = true;
    bool generate_summary_report = true;
    bool generate_detailed_report = true;
};

// Flight Test Data Correlation Engine
class FlightTestDataCorrelationEngine {
public:
    FlightTestDataCorrelationEngine(const CorrelationConfig& config = CorrelationConfig());

    // Load test data
    void loadHILTestData(const TestDataTimeSeries& hil_data);
    void loadFlightTestData(const TestDataTimeSeries& flight_data);

    // Import from existing frameworks
    void importFromHILFramework(const std::string& hil_log_path);
    void importFromFEPFlightTest(const ap::flight_test::FlightTestDataPoint& data);
    void importFromSPSFlightTest(const ap::test::SPSTestDataPoint& data);

    // Import from actual flight test data files (CSV/DAT)
    // Requirements: VR-FCC-01, VR-FCC-03, VR-FCC-05, CR-PT-03, CR-DEL-01
    struct FileImportResult {
        bool success = false;
        std::string error_message;
        std::string test_id;
        uint64_t rows_imported = 0;
        double data_completeness_percent = 0.0;
        std::string chain_of_custody_hash;
        std::vector<std::string> warnings;
    };

    // Import flight test data from CSV file
    FileImportResult importFlightTestCSV(
        const std::string& csv_filepath,
        TestScenarioType scenario_type);

    // Import flight test data from DAT file (raw FDR format)
    FileImportResult importFlightTestDAT(
        const std::string& dat_filepath,
        TestScenarioType scenario_type);

    // Import HIL test data from CSV file
    FileImportResult importHILTestCSV(
        const std::string& csv_filepath,
        TestScenarioType scenario_type);

    // Batch import multiple flight test files
    std::vector<FileImportResult> importFlightTestDirectory(
        const std::string& directory_path,
        TestScenarioType scenario_type);

    // Batch import multiple HIL test files
    std::vector<FileImportResult> importHILTestDirectory(
        const std::string& directory_path,
        TestScenarioType scenario_type);

    // Import from FDR acquisition system
    FileImportResult importFromFDRAcquisition(
        const std::vector<ap::flight_test::FDRDataFrame>& frames,
        const std::string& test_id,
        TestScenarioType scenario_type);

    // Import from telemetry acquisition system
    FileImportResult importFromTelemetryAcquisition(
        const std::vector<ap::flight_test::TelemetryFrame>& frames,
        const std::string& test_id,
        TestScenarioType scenario_type);

    // Validate imported data against timing requirements
    // Requirements: PR-FCC-01 (20ms cycle), PR-SIF-01 (40Hz sensor rate)
    struct DataValidation {
        bool valid = false;
        bool timing_valid = false;
        bool range_valid = false;
        double measured_sample_rate_hz = 0.0;
        double max_sample_interval_ms = 0.0;
        bool meets_50hz_requirement = false;
        std::vector<std::string> validation_errors;
        std::vector<std::string> validation_warnings;
    };
    DataValidation validateImportedData(const std::string& test_id);

    // Scenario matching
    struct ScenarioMatch {
        std::string hil_test_id;
        std::string flight_test_id;
        double match_score;  // 0-1
        std::string match_rationale;
    };
    std::vector<ScenarioMatch> findMatchingScenarios(double min_match_score = 0.7);

    // Correlation analysis
    ScenarioCorrelationResult correlateScenarios(
        const std::string& hil_test_id,
        const std::string& flight_test_id
    );

    // Batch correlation
    std::vector<ScenarioCorrelationResult> correlateAllMatches(double min_match_score = 0.7);

    // Time series alignment
    struct AlignmentResult {
        std::vector<GenericTestDataPoint> aligned_hil;
        std::vector<GenericTestDataPoint> aligned_flight;
        double time_offset_sec;
        double alignment_quality;  // 0-1
    };
    AlignmentResult alignTimeSeries(
        const std::vector<GenericTestDataPoint>& hil_data,
        const std::vector<GenericTestDataPoint>& flight_data
    );

    // Parameter correlation
    ParameterCorrelation correlateParameter(
        const std::string& parameter_name,
        const std::vector<double>& hil_values,
        const std::vector<double>& flight_values,
        const std::vector<double>& timestamps
    );

    // Statistical analysis
    struct CorrelationStatistics {
        int total_scenarios_analyzed;
        int scenarios_meeting_criteria;
        double avg_correlation_score;
        double avg_normalized_rmse;
        int critical_discrepancies;
        int minor_discrepancies;
    };
    CorrelationStatistics computeOverallStatistics();

    // Discrepancy detection
    struct DiscrepancyAnalysis {
        std::vector<ScenarioCorrelationResult::Discrepancy> all_discrepancies;
        std::vector<ScenarioCorrelationResult::Discrepancy> critical_discrepancies;
        std::map<std::string, int> discrepancy_by_parameter;  // Parameter -> count
        std::string root_cause_analysis;
    };
    DiscrepancyAnalysis analyzeDiscrepancies();

    // Certification reporting
    struct CertificationReport {
        std::string report_id;
        std::chrono::system_clock::time_point generation_date;

        // Summary
        CorrelationStatistics statistics;
        bool overall_suitability_for_cert;

        // Detailed results
        std::vector<ScenarioCorrelationResult> scenario_results;
        DiscrepancyAnalysis discrepancy_analysis;

        // DO-178C compliance
        struct DO178CCompliance {
            bool timing_requirements_validated;
            bool functional_behavior_validated;
            bool fault_response_validated;
            bool envelope_protection_validated;
            bool stall_protection_validated;
            std::vector<std::string> evidence_artifacts;
            std::string compliance_summary;
        } do178c_compliance;

        // Recommendations
        std::vector<std::string> recommendations;
        std::string certification_statement;
    };
    CertificationReport generateCertificationReport();

    // Export reports
    void exportReportToMarkdown(const CertificationReport& report, const std::string& output_path);
    void exportReportToJSON(const CertificationReport& report, const std::string& output_path);
    void exportCorrelationPlots(const std::string& output_directory);

    // Data visualization
    void generateCorrelationPlot(
        const std::string& parameter_name,
        const std::vector<double>& hil_values,
        const std::vector<double>& flight_values,
        const std::string& output_path
    );

    void generateTimeSeriesComparisonPlot(
        const TestDataTimeSeries& hil_data,
        const TestDataTimeSeries& flight_data,
        const std::string& output_path
    );

    // Configuration
    void setConfig(const CorrelationConfig& config) { config_ = config; }
    CorrelationConfig getConfig() const { return config_; }

    // Data access
    std::vector<TestDataTimeSeries> getHILTestData() const { return hil_test_data_; }
    std::vector<TestDataTimeSeries> getFlightTestData() const { return flight_test_data_; }

private:
    CorrelationConfig config_;
    std::vector<TestDataTimeSeries> hil_test_data_;
    std::vector<TestDataTimeSeries> flight_test_data_;
    std::vector<ScenarioCorrelationResult> correlation_results_;

    // Helper methods
    double computeScenarioMatchScore(
        const TestDataTimeSeries& hil,
        const TestDataTimeSeries& flight
    );

    double computeStateMatchScore(
        const AircraftStateSnapshot& state1,
        const AircraftStateSnapshot& state2
    );

    std::vector<std::pair<size_t, size_t>> findCorrespondingPoints(
        const std::vector<GenericTestDataPoint>& hil_data,
        const std::vector<GenericTestDataPoint>& flight_data,
        double time_window_sec
    );

    double computePearsonCorrelation(
        const std::vector<double>& x,
        const std::vector<double>& y
    );

    double computeSpearmanCorrelation(
        const std::vector<double>& x,
        const std::vector<double>& y
    );

    std::pair<double, double> findOptimalTimeLag(
        const std::vector<double>& signal1,
        const std::vector<double>& signal2,
        const std::vector<double>& timestamps,
        double max_lag_sec
    );

    void validateTimingRequirements(
        const TestDataTimeSeries& hil_data,
        const TestDataTimeSeries& flight_data,
        ScenarioCorrelationResult& result
    );

    void detectDiscrepancies(
        const std::map<std::string, ParameterCorrelation>& correlations,
        ScenarioCorrelationResult& result
    );

    std::string generateCertificationStatement(
        const CorrelationStatistics& stats,
        const DiscrepancyAnalysis& discrepancies
    );
};

// Utility functions for data conversion

// Convert HIL log to time series
TestDataTimeSeries convertHILLogToTimeSeries(
    const std::string& hil_log_path,
    TestScenarioType scenario_type
);

// Convert FEP flight test to time series
TestDataTimeSeries convertFEPFlightTestToTimeSeries(
    const std::vector<ap::flight_test::FlightTestDataPoint>& fep_data,
    const std::string& test_id
);

// Convert SPS flight test to time series
TestDataTimeSeries convertSPSFlightTestToTimeSeries(
    const std::vector<ap::test::SPSTestDataPoint>& sps_data,
    const std::string& test_id
);

// Quick correlation check for parameter
struct QuickCorrelationCheck {
    std::string parameter_name;
    double correlation;
    double rmse;
    bool passes;
    std::string status_message;
};

QuickCorrelationCheck quickCheckParameter(
    const std::string& parameter_name,
    const std::vector<double>& hil_values,
    const std::vector<double>& flight_values,
    double min_correlation = 0.90,
    double max_rmse_percent = 10.0
);

// Batch import from directory
std::vector<TestDataTimeSeries> batchImportHILTests(const std::string& directory_path);
std::vector<TestDataTimeSeries> batchImportFlightTests(const std::string& directory_path);

} // namespace flight_test_correlation

#endif // FLIGHT_TEST_DATA_CORRELATION_H
