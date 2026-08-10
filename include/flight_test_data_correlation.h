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
#include <limits>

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
    double temperature_celsius = std::numeric_limits<double>::quiet_NaN();
    double pressure_altitude_ft = std::numeric_limits<double>::quiet_NaN();
    double density_altitude_ft = std::numeric_limits<double>::quiet_NaN();
    double wind_speed_knots = std::numeric_limits<double>::quiet_NaN();
    double wind_direction_deg = std::numeric_limits<double>::quiet_NaN();
    double turbulence_level = std::numeric_limits<double>::quiet_NaN();
    bool icing_conditions = false;
    double visibility_sm = std::numeric_limits<double>::quiet_NaN();

    // Tolerance for matching similar conditions
    bool matches(const EnvironmentalConditions& other, double tolerance_factor = 0.1) const {
        return (std::abs(temperature_celsius - other.temperature_celsius) <= 10.0 * tolerance_factor &&
                std::abs(pressure_altitude_ft - other.pressure_altitude_ft) <= 1000.0 * tolerance_factor &&
                std::abs(turbulence_level - other.turbulence_level) <= 0.2 * tolerance_factor);
    }
};

// Aircraft state snapshot for correlation
struct AircraftStateSnapshot {
    double timestamp_sec = 0.0;

    // Flight state
    double airspeed_kias = std::numeric_limits<double>::quiet_NaN();
    double altitude_ft = std::numeric_limits<double>::quiet_NaN();
    double aoa_deg = std::numeric_limits<double>::quiet_NaN();
    double pitch_deg = std::numeric_limits<double>::quiet_NaN();
    double roll_deg = std::numeric_limits<double>::quiet_NaN();
    double yaw_deg = std::numeric_limits<double>::quiet_NaN();
    double pitch_rate_dps = std::numeric_limits<double>::quiet_NaN();
    double roll_rate_dps = std::numeric_limits<double>::quiet_NaN();
    double yaw_rate_dps = std::numeric_limits<double>::quiet_NaN();
    double vertical_speed_fpm = std::numeric_limits<double>::quiet_NaN();
    double load_factor_g = std::numeric_limits<double>::quiet_NaN();

    // Control surfaces
    double elevator_deg = std::numeric_limits<double>::quiet_NaN();
    double aileron_deg = std::numeric_limits<double>::quiet_NaN();
    double rudder_deg = std::numeric_limits<double>::quiet_NaN();

    // Pilot inputs
    double pilot_pitch_input = std::numeric_limits<double>::quiet_NaN();
    double pilot_roll_input = std::numeric_limits<double>::quiet_NaN();
    double pilot_yaw_input = std::numeric_limits<double>::quiet_NaN();

    // System states
    bool fep_active = false;
    bool sps_active = false;
    bool stick_shaker_active = false;
    bool stick_pusher_active = false;

    FlightPhase phase = FlightPhase::GROUND;
    EnvironmentalConditions environment;
};

// Generic test data point that can represent HIL or flight test data
struct GenericTestDataPoint {
    std::string test_id;
    TestScenarioType scenario_type = TestScenarioType::FCC_LATENCY;
    double timestamp_sec = 0.0;
    AircraftStateSnapshot state;

    // Test-specific metrics
    std::map<std::string, double> metrics;  // Key = parameter name, Value = measured value

    // Data source identification
    enum class DataSource {
        HIL_SIMULATION,
        FLIGHT_TEST,
        IRON_BIRD,
        DESKTOP_SIMULATION,
        UNKNOWN
    } source = DataSource::UNKNOWN;

    std::string source_identifier;

    // Reference instrumentation values recorded with the fused state
    bool has_reference_state = false;
    AircraftStateSnapshot reference_state;
};

// Time series of test data
struct TestDataTimeSeries {
    std::string test_id;
    TestScenarioType scenario_type = TestScenarioType::FCC_LATENCY;
    GenericTestDataPoint::DataSource source = GenericTestDataPoint::DataSource::UNKNOWN;
    std::string source_identifier;
    std::vector<GenericTestDataPoint> data_points;

    // Test metadata
    std::string aircraft_registration;
    std::string aircraft_type;
    std::string flight_number;
    std::string test_pilot;
    std::string recorder_identifier;
    std::string reference_instrument_identifier;
    std::string test_campaign_id;
    std::string source_file_hash;
    bool actual_flight_recording = false;
    bool provenance_complete = false;
    std::chrono::system_clock::time_point test_date;
    double test_duration_sec = 0.0;
    std::string test_objectives;

    // Condition summary
    FlightPhase primary_phase = FlightPhase::GROUND;
    EnvironmentalConditions avg_environment;
};

// Correlation result for a single parameter
struct ParameterCorrelation {
    std::string parameter_name;

    // Statistical measures
    double pearson_correlation = 0.0;
    double spearman_correlation = 0.0;
    double mean_absolute_error = 0.0;
    double root_mean_square_error = 0.0;
    double max_absolute_error = 0.0;
    double normalized_rmse = 0.0;

    // Bias analysis
    double mean_bias = 0.0;
    double bias_trend = 0.0;

    // Time alignment
    double optimal_time_lag_sec = 0.0;
    double cross_correlation_peak = 0.0;

    // Tolerance analysis
    double percent_within_tolerance = 0.0;
    double tolerance_threshold = 0.0;

    // Quality metrics
    int sample_count = 0;
    bool meets_certification_criteria = false;
    std::string discrepancy_notes;
};

// Overall correlation result for a test scenario
struct ScenarioCorrelationResult {
    std::string hil_test_id;
    std::string flight_test_id;
    TestScenarioType scenario_type = TestScenarioType::FCC_LATENCY;

    double scenario_match_score = 0.0;

    // Parameter-by-parameter correlation
    std::map<std::string, ParameterCorrelation> parameter_correlations;

    // Overall statistics
    double overall_correlation_score = 0.0;
    double overall_rmse_normalized = 1.0;
    int parameters_meeting_criteria = 0;
    int total_parameters = 0;

    struct RequirementVerification {
        std::string requirement_id;
        bool evaluated = false;
        bool passed = false;
        int samples_evaluated = 0;
        int violations = 0;
        double maximum_error = 0.0;
        double threshold = 0.0;
        double first_violation_time_sec = std::numeric_limits<double>::quiet_NaN();
        std::string details;
    };
    std::vector<RequirementVerification> requirement_verifications;

    // Timing validation
    struct TimingValidation {
        std::string timing_requirement;
        double hil_timing_ms = 0.0;
        double flight_timing_ms = 0.0;
        double difference_ms = 0.0;
        bool meets_requirement = false;
        double requirement_limit_ms = 0.0;
    };
    std::vector<TimingValidation> timing_validations;

    // Discrepancies requiring investigation
    struct Discrepancy {
        std::string parameter_name;
        std::string description;
        double severity = 0.0;
        std::string recommended_action;
    };
    std::vector<Discrepancy> discrepancies;

    // Certification assessment
    bool suitable_for_certification_credit = false;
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
    double timing_min_within_tolerance_pct = 90.0;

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

    // Flight test verification thresholds
    double sensor_fusion_airspeed_tolerance_kias = 3.0;
    double sensor_fusion_altitude_tolerance_ft = 50.0;
    double sensor_fusion_attitude_tolerance_deg = 0.5;
    double stall_warning_aoa_margin_deg = 1.0;
    double stall_warning_min_lead_time_sec = 3.0;
    double fep_overspeed_activation_margin_kias = 5.0;
    double fep_aoa_activation_margin_deg = 0.5;
    double fep_bank_activation_margin_deg = 2.0;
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
        std::string aircraft_registration;
        std::string flight_number;
        std::string reference_instrument_identifier;
        bool actual_flight_recording = false;
        bool provenance_complete = false;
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

    FileImportResult importFlightTestFile(
        const std::string& filepath,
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
        uint64_t reference_rows = 0;
        uint64_t valid_reference_rows = 0;
        bool reference_data_complete = false;
        std::vector<std::string> validation_errors;
        std::vector<std::string> validation_warnings;
    };
    DataValidation validateImportedData(const std::string& test_id);

    std::vector<ScenarioCorrelationResult::RequirementVerification>
    verifyFlightTestRequirements(const std::string& flight_test_id) const;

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
        bool overall_suitability_for_cert = false;

        // Detailed results
        std::vector<ScenarioCorrelationResult> scenario_results;
        DiscrepancyAnalysis discrepancy_analysis;

        // DO-178C compliance
        struct DO178CCompliance {
            bool timing_requirements_validated = false;
            bool functional_behavior_validated = false;
            bool fault_response_validated = false;
            bool sensor_fusion_validated = false;
            bool envelope_protection_validated = false;
            bool stall_protection_validated = false;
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
    void exportReportToXML(const CertificationReport& report, const std::string& output_path);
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
    double correlation = 0.0;
    double rmse = 0.0;
    bool passes = false;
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
