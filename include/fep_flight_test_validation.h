#ifndef FEP_FLIGHT_TEST_VALIDATION_H
#define FEP_FLIGHT_TEST_VALIDATION_H

#include "ap_types.h"
#include "flight_envelope_protection.h"
#include "issue_anomaly_tracker.h"
#include <vector>
#include <string>
#include <memory>
#include <chrono>
#include <map>
#include <functional>

namespace ap {
namespace flight_test {

/**
 * @brief Flight test validation phases
 */
enum class TestPhase {
    PRE_FLIGHT,              // Ground tests before flight
    TAKEOFF,                 // Takeoff phase
    CLIMB,                   // Initial climb
    CRUISE,                  // Cruise flight tests
    DESCENT,                 // Descent phase
    APPROACH,                // Approach tests
    LANDING,                 // Landing phase
    POST_FLIGHT              // Post-flight analysis
};

/**
 * @brief Flight test data collection point
 */
struct FlightTestDataPoint {
    double timestamp;
    AircraftState state;
    ControlCommands pilot_input;
    ControlCommands fep_output;
    std::vector<EnvelopeLimit> active_limits;

    // Environmental data
    double outside_air_temp;
    double pressure_altitude;
    double density_altitude;

    // Test conditions
    bool test_active;
    std::string test_id;
    TestPhase phase;

    // Data quality metrics
    double gps_accuracy;
    double ins_drift;
    int sensor_failures;

    // Pilot feedback
    int pilot_workload_rating;  // 1-10 scale
    std::string pilot_comments;
};

/**
 * @brief Flight test maneuver definition
 */
struct TestManeuver {
    std::string id;
    std::string name;
    std::string description;
    TestPhase phase;

    // Entry conditions
    double min_altitude_ft;
    double max_altitude_ft;
    double min_airspeed_kts;
    double max_airspeed_kts;
    std::string configuration;  // "CLEAN", "FLAPS_10", etc.

    // Maneuver parameters
    std::vector<std::string> steps;
    double estimated_duration_sec;
    std::vector<std::string> required_crew;

    // Success criteria
    std::vector<std::string> success_criteria;
    std::vector<std::string> safety_limits;

    // Data collection requirements
    double min_data_rate_hz;
    std::vector<std::string> required_parameters;
};

/**
 * @brief Flight test execution result
 */
struct FlightTestResult {
    TestManeuver maneuver;
    std::string flight_number;
    std::chrono::system_clock::time_point test_date;

    // Test execution data
    std::vector<FlightTestDataPoint> data_points;
    double actual_duration_sec;

    // Results
    bool test_completed;
    bool success_criteria_met;
    std::vector<std::string> deviations;
    std::vector<std::string> safety_events;

    // FEP performance metrics
    double max_intervention_magnitude;
    double avg_response_time_ms;
    int num_interventions;
    std::map<LimitType, int> limit_approaches;

    // Data quality
    double data_completeness_percent;
    double sensor_validity_percent;

    // Certification evidence
    std::string data_file_path;
    std::string video_file_path;
    std::vector<std::string> telemetry_files;
};

/**
 * @brief Flight test validation framework for FEP
 *
 * Manages flight test planning, execution, and validation
 * for DO-178C certification compliance
 *
 * DAL: A (certification critical)
 */
class FEPFlightTestValidation {
public:
    FEPFlightTestValidation();
    ~FEPFlightTestValidation();

    /**
     * @brief Initialize the flight test validation framework
     * @param aircraft_type Aircraft type identifier
     * @param test_aircraft_id Test aircraft registration
     * @return Success status
     */
    bool initialize(const std::string& aircraft_type,
                   const std::string& test_aircraft_id);

    /**
     * @brief Load test maneuver database
     * @param maneuver_file Path to maneuver definition file
     * @return Success status
     */
    bool loadTestManeuvers(const std::string& maneuver_file);

    /**
     * @brief Register a test maneuver
     * @param maneuver Test maneuver definition
     */
    void registerManeuver(const TestManeuver& maneuver);

    /**
     * @brief Get all registered test maneuvers
     * @return Vector of test maneuvers
     */
    std::vector<TestManeuver> getTestManeuvers() const;

    /**
     * @brief Start recording flight test data
     * @param flight_number Flight number identifier
     * @param maneuver_id Test maneuver ID
     * @return Success status
     */
    bool startRecording(const std::string& flight_number,
                       const std::string& maneuver_id);

    /**
     * @brief Record a data point during flight test
     * @param data_point Flight test data point
     */
    void recordDataPoint(const FlightTestDataPoint& data_point);

    /**
     * @brief Stop recording and finalize test
     * @return Flight test result
     */
    FlightTestResult stopRecording();

    /**
     * @brief Validate test results against requirements
     * @param result Test result to validate
     * @return Validation passed status
     */
    bool validateTestResult(const FlightTestResult& result);

    /**
     * @brief Generate certification evidence package
     * @param results Vector of test results
     * @param output_dir Output directory path
     * @return Success status
     */
    bool generateCertificationEvidence(
        const std::vector<FlightTestResult>& results,
        const std::string& output_dir);

    /**
     * @brief Analyze FEP effectiveness from flight test data
     * @param results Test results to analyze
     * @return Analysis report
     */
    std::string analyzeFEPEffectiveness(
        const std::vector<FlightTestResult>& results);

    /**
     * @brief Check if all required tests have been completed
     * @param completed_tests Completed test results
     * @return Completeness status
     */
    bool checkTestCompleteness(
        const std::vector<FlightTestResult>& completed_tests);

    /**
     * @brief Set anomaly tracker for issue reporting
     * @param tracker Anomaly tracker instance
     */
    void setAnomalyTracker(
        std::shared_ptr<certification::IssueAnomalyTracker> tracker);

    /**
     * @brief Register callback for real-time monitoring
     * @param callback Monitoring callback
     */
    void registerMonitoringCallback(
        std::function<void(const FlightTestDataPoint&)> callback);

private:
    struct ValidationState;
    std::unique_ptr<ValidationState> state_;

    // Internal methods
    bool checkSafetyCriteria(const FlightTestDataPoint& data_point,
                            const TestManeuver& maneuver);

    void calculateMetrics(FlightTestResult& result);

    void detectAnomalies(const FlightTestResult& result);

    std::string generateTestReport(const FlightTestResult& result);
};

/**
 * @brief Standard FEP flight test maneuvers
 */
class StandardFEPTestManeuvers {
public:
    static TestManeuver createStallApproachTest();
    static TestManeuver createOverspeedApproachTest();
    static TestManeuver createBankAngleLimitTest();
    static TestManeuver createLoadFactorLimitTest();
    static TestManeuver createWindshearRecoveryTest();
    static TestManeuver createDegradedModeTest();
    static TestManeuver createPilotOverrideTest();
    static TestManeuver createConfigurationChangeTest();
    static TestManeuver createHighAltitudeTest();
    static TestManeuver createCrosswindLimitTest();

    static std::vector<TestManeuver> getAllRequiredManeuvers();
};

/**
 * @brief Flight test data analyzer
 */
class FlightTestDataAnalyzer {
public:
    /**
     * @brief Analyze response time performance
     * @param data_points Test data points
     * @return Response time statistics
     */
    static std::map<std::string, double> analyzeResponseTimes(
        const std::vector<FlightTestDataPoint>& data_points);

    /**
     * @brief Analyze envelope margin trends
     * @param data_points Test data points
     * @return Envelope margin analysis
     */
    static std::map<LimitType, double> analyzeEnvelopeMargins(
        const std::vector<FlightTestDataPoint>& data_points);

    /**
     * @brief Detect and classify anomalies
     * @param data_points Test data points
     * @return Detected anomalies
     */
    static std::vector<std::string> detectAnomalies(
        const std::vector<FlightTestDataPoint>& data_points);

    /**
     * @brief Calculate pilot workload metrics
     * @param data_points Test data points
     * @return Workload analysis
     */
    static std::map<std::string, double> analyzePilotWorkload(
        const std::vector<FlightTestDataPoint>& data_points);
};

} // namespace flight_test
} // namespace ap

#endif // FEP_FLIGHT_TEST_VALIDATION_H