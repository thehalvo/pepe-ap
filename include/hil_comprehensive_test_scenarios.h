#ifndef HIL_COMPREHENSIVE_TEST_SCENARIOS_H
#define HIL_COMPREHENSIVE_TEST_SCENARIOS_H

#include <memory>
#include <vector>
#include <string>
#include <functional>
#include <map>

#include "ap_types.h"
#include "hil_test_framework.h"
#include "hil_performance_metrics.h"
#include "hil_realtime_sensor_simulation.h"
#include "hil_certification_reporting.h"

namespace ap {
namespace test {

/**
 * @brief Flight envelope boundary conditions for testing
 */
struct FlightEnvelopeBoundaries {
    // Speed envelope
    double v_stall_kts = 135.0;           // Stall speed
    double v_s1_kts = 140.0;              // Stall speed in landing configuration
    double v_fe_kts = 200.0;              // Maximum flap extended speed
    double v_a_kts = 280.0;               // Design maneuvering speed
    double v_no_kts = 320.0;              // Maximum structural cruising speed
    double v_ne_kts = 350.0;              // Never exceed speed
    double v_mo_kts = 340.0;              // Maximum operating speed
    
    // Altitude envelope  
    double min_altitude_ft = 0.0;         // Sea level
    double max_altitude_ft = 41000.0;     // Service ceiling
    double max_certified_altitude_ft = 45000.0;  // Maximum certified altitude
    
    // Angle of attack envelope
    double min_aoa_deg = -5.0;            // Minimum AoA
    double max_aoa_deg = 15.0;            // Maximum operational AoA
    double critical_aoa_deg = 18.0;       // Critical AoA (stall)
    double warning_aoa_deg = 12.0;        // AoA warning threshold
    
    // Bank angle envelope
    double max_bank_normal_deg = 30.0;    // Maximum bank in normal law
    double max_bank_alternate_deg = 45.0; // Maximum bank in alternate law
    double max_bank_direct_deg = 67.0;    // Maximum bank in direct law
    
    // Load factor envelope
    double min_load_factor = -1.0;        // Minimum load factor
    double max_load_factor_clean = 2.5;   // Maximum load factor (clean)
    double max_load_factor_flaps = 2.0;   // Maximum load factor (flaps)
    
    // Environmental limits
    double max_wind_speed_kts = 50.0;     // Maximum crosswind for testing
    double max_turbulence_intensity = 0.3; // Maximum turbulence intensity
    double min_temperature_c = -54.0;     // Minimum operating temperature
    double max_temperature_c = 55.0;      // Maximum operating temperature
};

/**
 * @brief Flight phase definitions for comprehensive testing
 */
enum class FlightPhase {
    TAXI,
    TAKEOFF,
    CLIMB,
    CRUISE,
    DESCENT,
    APPROACH,
    LANDING,
    GO_AROUND,
    EMERGENCY_DESCENT,
    HOLDING,
    CIRCLING_APPROACH
};

/**
 * @brief Weather conditions for environmental testing
 */
struct WeatherConditions {
    double wind_speed_kts = 0.0;
    double wind_direction_deg = 0.0;
    double turbulence_intensity = 0.0;
    double temperature_c = 15.0;
    double pressure_hpa = 1013.25;
    double humidity_percent = 50.0;
    bool icing_conditions = false;
    double visibility_m = 10000.0;
    double cloud_base_ft = 10000.0;
};

/**
 * @brief Comprehensive test scenario definition
 */
struct ComprehensiveTestScenario {
    std::string scenario_id;
    std::string name;
    std::string description;
    std::string category;  // "NORMAL", "ABNORMAL", "EMERGENCY", "CERTIFICATION"
    
    // Flight conditions
    FlightPhase flight_phase = FlightPhase::CRUISE;
    FlightEnvelopeBoundaries envelope_boundaries;
    WeatherConditions weather;
    
    // Test configuration
    HILTestConfig test_config;
    double test_duration_sec = 60.0;
    bool require_pilot_actions = false;
    bool require_fault_injection = false;
    
    // Aircraft initial conditions
    AircraftState initial_state;
    AirData initial_air_data;
    InertialData initial_inertial_data;
    
    // Test objectives
    std::vector<std::string> test_objectives;
    std::vector<std::string> success_criteria;
    std::vector<std::string> certification_requirements;
    
    // Expected results
    struct ExpectedResults {
        bool should_trigger_fep = false;
        bool should_trigger_sps = false;
        bool should_trigger_warnings = false;
        double max_expected_altitude_error_ft = 50.0;
        double max_expected_heading_error_deg = 2.0;
        double max_expected_speed_error_kts = 3.0;
    } expected_results;
    
    // Setup and validation functions
    std::function<void(HILTestFramework&)> setup_function;
    std::function<bool(const HILTestResults&)> completion_criteria;
    std::function<bool(const HILTestResults&)> validation_function;
};

/**
 * @brief Comprehensive HIL test scenario manager
 */
class ComprehensiveTestScenarioManager {
public:
    ComprehensiveTestScenarioManager();
    ~ComprehensiveTestScenarioManager();
    
    // Configuration
    bool initialize(std::shared_ptr<HILTestFramework> hil_framework);
    void setFlightEnvelopeBoundaries(const FlightEnvelopeBoundaries& boundaries);
    void enablePerformanceMetrics(std::shared_ptr<HILPerformanceMetrics> metrics);
    void enableCertificationReporting(std::shared_ptr<HILCertificationReporting> reporting);
    
    // Scenario management
    void addScenario(const ComprehensiveTestScenario& scenario);
    void removeScenario(const std::string& scenario_id);
    std::vector<ComprehensiveTestScenario> getScenarios(const std::string& category = "") const;
    ComprehensiveTestScenario getScenario(const std::string& scenario_id) const;
    
    // Execute scenarios
    HILTestResults executeScenario(const std::string& scenario_id);
    std::vector<HILTestResults> executeScenarioSuite(const std::vector<std::string>& scenario_ids);
    std::vector<HILTestResults> executeCertificationSuite();
    std::vector<HILTestResults> executeFullRegressionSuite();
    
    // Built-in scenario generators
    void generateNormalOperationScenarios();
    void generateAbnormalOperationScenarios();
    void generateEmergencyScenarios();
    void generateCertificationScenarios();
    void generateEnvironmentalScenarios();
    void generatePerformanceBoundaryScenarios();
    
    // Flight envelope testing
    std::vector<HILTestResults> testSpeedEnvelope();
    std::vector<HILTestResults> testAltitudeEnvelope();
    std::vector<HILTestResults> testAngleOfAttackEnvelope();
    std::vector<HILTestResults> testBankAngleEnvelope();
    std::vector<HILTestResults> testLoadFactorEnvelope();
    
    // Environmental condition testing
    std::vector<HILTestResults> testTurbulentConditions();
    std::vector<HILTestResults> testCrosswindLimits();
    std::vector<HILTestResults> testTemperatureExtremes();
    std::vector<HILTestResults> testIcingConditions();
    std::vector<HILTestResults> testHighAltitudeOperations();
    
    // Failure mode testing
    std::vector<HILTestResults> testSensorFailures();
    std::vector<HILTestResults> testActuatorFailures();
    std::vector<HILTestResults> testSystemFailures();
    std::vector<HILTestResults> testMultipleFailures();
    std::vector<HILTestResults> testFailureRecovery();
    
    // Performance validation testing
    std::vector<HILTestResults> testTimingRequirements();
    std::vector<HILTestResults> testAccuracyRequirements();
    std::vector<HILTestResults> testStabilityRequirements();
    std::vector<HILTestResults> testThroughputRequirements();
    
    // Pilot interaction testing
    std::vector<HILTestResults> testModeTransitions();
    std::vector<HILTestResults> testPilotOverrides();
    std::vector<HILTestResults> testEmergencyProcedures();
    std::vector<HILTestResults> testAbnormalConditionHandling();
    
    // Stress testing
    std::vector<HILTestResults> performStressTesting();
    std::vector<HILTestResults> performEnduranceTesting();
    std::vector<HILTestResults> performWorstCaseScenarios();
    
    // Reporting and analysis
    void generateScenarioReport(const std::string& scenario_id, const HILTestResults& results,
                               const std::string& output_file);
    void generateSuiteReport(const std::vector<HILTestResults>& suite_results,
                           const std::string& output_file);
    void generateComprehensiveReport(const std::string& output_directory);
    
    // Statistics and metrics
    struct ScenarioStatistics {
        int total_scenarios = 0;
        int passed_scenarios = 0;
        int failed_scenarios = 0;
        int skipped_scenarios = 0;
        double total_test_time_sec = 0.0;
        double coverage_percentage = 0.0;
        
        // By category
        std::map<std::string, int> category_distribution;
        std::map<FlightPhase, int> flight_phase_distribution;
        
        // Performance metrics
        double avg_execution_time_ms = 0.0;
        double max_execution_time_ms = 0.0;
        int timing_violations = 0;
        int performance_violations = 0;
    };
    
    ScenarioStatistics getStatistics() const;
    
    // Test configuration optimization
    void optimizeTestSequence(std::vector<std::string>& scenario_ids);
    void parallelizeIndependentTests(const std::vector<std::string>& scenario_ids);
    
private:
    // Framework components
    std::shared_ptr<HILTestFramework> hil_framework_;
    std::shared_ptr<HILPerformanceMetrics> performance_metrics_;
    std::shared_ptr<HILCertificationReporting> certification_reporting_;
    
    // Scenario database
    std::map<std::string, ComprehensiveTestScenario> scenarios_;
    FlightEnvelopeBoundaries envelope_boundaries_;
    
    // Execution state
    std::vector<HILTestResults> execution_history_;
    ScenarioStatistics current_statistics_;
    
    // Built-in scenario creators
    ComprehensiveTestScenario createNormalCruiseScenario();
    ComprehensiveTestScenario createClimbScenario();
    ComprehensiveTestScenario createDescentScenario();
    ComprehensiveTestScenario createApproachScenario();
    ComprehensiveTestScenario createGoAroundScenario();
    ComprehensiveTestScenario createHoldingScenario();
    
    // Abnormal operation scenarios
    ComprehensiveTestScenario createOverspeedScenario();
    ComprehensiveTestScenario createUnderspeedScenario();
    ComprehensiveTestScenario createHighAoAScenario();
    ComprehensiveTestScenario createExcessiveBankScenario();
    ComprehensiveTestScenario createTurbulenceEncounterScenario();
    
    // Emergency scenarios
    ComprehensiveTestScenario createEmergencyDescentScenario();
    ComprehensiveTestScenario createStallRecoveryScenario();
    ComprehensiveTestScenario createUpsetRecoveryScenario();
    ComprehensiveTestScenario createSystemFailureScenario();
    ComprehensiveTestScenario createMultipleFailureScenario();
    
    // Certification scenarios
    ComprehensiveTestScenario createDO178CTimingScenario();
    ComprehensiveTestScenario createDO178CPerformanceScenario();
    ComprehensiveTestScenario createARP4754ASafetyScenario();
    ComprehensiveTestScenario createFaultToleranceScenario();
    
    // Environmental scenarios
    ComprehensiveTestScenario createIcingConditionsScenario();
    ComprehensiveTestScenario createTurbulentWeatherScenario();
    ComprehensiveTestScenario createCrosswindScenario();
    ComprehensiveTestScenario createTemperatureExtremeScenario();
    ComprehensiveTestScenario createHighAltitudeScenario();
    
    // Envelope boundary scenarios
    ComprehensiveTestScenario createSpeedBoundaryScenario(double target_speed_kts);
    ComprehensiveTestScenario createAltitudeBoundaryScenario(double target_altitude_ft);
    ComprehensiveTestScenario createAoABoundaryScenario(double target_aoa_deg);
    ComprehensiveTestScenario createBankBoundaryScenario(double target_bank_deg);
    ComprehensiveTestScenario createLoadFactorBoundaryScenario(double target_load_factor);
    
    // Utility methods
    AircraftState createInitialState(FlightPhase phase, double altitude_ft, double speed_kts);
    WeatherConditions createWeatherConditions(const std::string& condition_type);
    HILTestConfig createTestConfig(const std::string& scenario_type, double duration_sec);
    
    // Validation helpers
    bool validateScenario(const ComprehensiveTestScenario& scenario);
    bool isWithinFlightEnvelope(const AircraftState& state);
    bool checkSafetyLimits(const HILTestResults& results);
    
    // Statistics update
    void updateStatistics(const HILTestResults& results, const ComprehensiveTestScenario& scenario);
    
    // Report generation helpers
    void writeScenarioSummary(std::ofstream& file, const ComprehensiveTestScenario& scenario,
                             const HILTestResults& results);
    void writeEnvelopeAnalysis(std::ofstream& file, const std::vector<HILTestResults>& results);
    void writePerformanceAnalysis(std::ofstream& file, const std::vector<HILTestResults>& results);
    void writeSafetyAnalysis(std::ofstream& file, const std::vector<HILTestResults>& results);
    void writeRecommendations(std::ofstream& file, const std::vector<HILTestResults>& results);
};

/**
 * @brief Predefined test suite definitions for certification
 */
class CertificationTestSuites {
public:
    // DO-178C compliance test suites
    static std::vector<std::string> getDO178C_DAL_A_TestSuite();
    static std::vector<std::string> getDO178C_DAL_B_TestSuite();
    static std::vector<std::string> getDO178C_TimingTestSuite();
    static std::vector<std::string> getDO178C_PerformanceTestSuite();
    
    // ARP4754A compliance test suites
    static std::vector<std::string> getARP4754A_SafetyTestSuite();
    static std::vector<std::string> getARP4754A_FaultToleranceTestSuite();
    static std::vector<std::string> getARP4754A_HazardAnalysisTestSuite();
    
    // Flight envelope test suites
    static std::vector<std::string> getSpeedEnvelopeTestSuite();
    static std::vector<std::string> getAltitudeEnvelopeTestSuite();
    static std::vector<std::string> getAttitudeEnvelopeTestSuite();
    static std::vector<std::string> getLoadFactorTestSuite();
    
    // Environmental test suites
    static std::vector<std::string> getWeatherTestSuite();
    static std::vector<std::string> getTurbulenceTestSuite();
    static std::vector<std::string> getIcingTestSuite();
    static std::vector<std::string> getTemperatureTestSuite();
    
    // Failure mode test suites
    static std::vector<std::string> getSensorFailureTestSuite();
    static std::vector<std::string> getActuatorFailureTestSuite();
    static std::vector<std::string> getSystemFailureTestSuite();
    static std::vector<std::string> getMultipleFailureTestSuite();
    
    // Performance validation test suites
    static std::vector<std::string> getTimingValidationTestSuite();
    static std::vector<std::string> getAccuracyValidationTestSuite();
    static std::vector<std::string> getStabilityValidationTestSuite();
    static std::vector<std::string> getThroughputValidationTestSuite();
    
    // Regression test suites
    static std::vector<std::string> getFullRegressionTestSuite();
    static std::vector<std::string> getQuickRegressionTestSuite();
    static std::vector<std::string> getNightlyRegressionTestSuite();
    
    // Custom test suite builders
    static std::vector<std::string> buildCustomTestSuite(
        const std::vector<FlightPhase>& phases,
        const std::vector<std::string>& categories,
        const FlightEnvelopeBoundaries& boundaries);
    
    static std::vector<std::string> buildRiskBasedTestSuite(
        const std::map<std::string, double>& risk_priorities);
};

} // namespace test
} // namespace ap

#endif // HIL_COMPREHENSIVE_TEST_SCENARIOS_H