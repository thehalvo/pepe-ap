#ifndef HIL_CERTIFICATION_REPORTING_H
#define HIL_CERTIFICATION_REPORTING_H

#include <memory>
#include <vector>
#include <string>
#include <map>
#include <chrono>
#include <fstream>

#include "ap_types.h"
#include "hil_test_framework.h"
#include "hil_performance_metrics.h"

namespace ap {
namespace test {

/**
 * @brief DO-178C Development Assurance Level (DAL) requirements
 */
enum class DO178C_DAL {
    DAL_A,  // Catastrophic failure condition
    DAL_B,  // Hazardous failure condition  
    DAL_C,  // Major failure condition
    DAL_D,  // Minor failure condition
    DAL_E   // No effect failure condition
};

/**
 * @brief ARP4754A system safety assessment levels
 */
enum class ARP4754A_Level {
    CATASTROPHIC,   // Level 1 - Loss of aircraft
    HAZARDOUS,      // Level 2 - Large reduction in safety margins
    MAJOR,          // Level 3 - Significant reduction in safety margins
    MINOR,          // Level 4 - Slight reduction in safety margins  
    NO_EFFECT       // Level 5 - No effect on safety
};

/**
 * @brief Certification requirement definition
 */
struct CertificationRequirement {
    std::string requirement_id;
    std::string title;
    std::string description;
    std::string standard;  // "DO-178C" or "ARP4754A"
    DO178C_DAL dal_level = DO178C_DAL::DAL_C;
    ARP4754A_Level safety_level = ARP4754A_Level::MAJOR;
    
    // Requirement details
    double numeric_limit = 0.0;
    std::string limit_units;
    std::string verification_method;
    bool is_timing_requirement = false;
    bool is_performance_requirement = false;
    bool is_safety_requirement = false;
    
    // Traceability
    std::vector<std::string> derived_from;
    std::vector<std::string> traced_to_tests;
    std::vector<std::string> traced_to_code;
    
    // Compliance status
    bool verified = false;
    std::string verification_evidence;
    std::string test_case_id;
    std::chrono::system_clock::time_point verification_date;
};

/**
 * @brief Test case result for certification
 */
struct HILCertificationTestResult {
    std::string test_case_id;
    std::string test_name;
    std::string requirement_id;
    bool passed = false;
    double measured_value = 0.0;
    double limit_value = 0.0;
    std::string units;
    std::string failure_reason;
    std::chrono::system_clock::time_point execution_date;
    double test_duration_sec = 0.0;
    
    // Coverage information
    double statement_coverage_percent = 0.0;
    double branch_coverage_percent = 0.0;
    double mcdc_coverage_percent = 0.0;
    
    // Test environment
    std::string test_configuration;
    std::string software_version;
    std::string hardware_version;
    
    // Evidence files
    std::vector<std::string> log_files;
    std::vector<std::string> data_files;
    std::vector<std::string> screenshot_files;
};

/**
 * @brief Automated certification compliance reporting system
 */
class HILCertificationReporting {
public:
    HILCertificationReporting();
    ~HILCertificationReporting();
    
    // Configuration
    bool initialize(const std::string& project_name, const std::string& output_directory);
    void setProjectInfo(const std::string& name, const std::string& version, const std::string& description);
    void setCertificationAuthority(const std::string& authority);
    void setAircraftType(const std::string& aircraft_type);
    
    // Requirements management
    void loadRequirements(const std::string& requirements_file);
    void addRequirement(const CertificationRequirement& requirement);
    void updateRequirement(const std::string& requirement_id, const CertificationRequirement& requirement);
    std::vector<CertificationRequirement> getRequirements(const std::string& standard = "") const;
    
    // Test results management
    void addTestResult(const HILCertificationTestResult& result);
    void addHILTestResults(const HILTestResults& hil_results, const std::string& test_case_id);
    void addPerformanceMetrics(const HILPerformanceMetrics::ComplianceMetrics& metrics);
    
    // DO-178C specific reporting
    void generateDO178CComplianceReport(const std::string& output_file);
    void generateDO178CTimingReport(const std::string& output_file);
    void generateDO178CCoverageReport(const std::string& output_file);
    void generateDO178CTraceabilityMatrix(const std::string& output_file);
    
    // ARP4754A specific reporting
    void generateARP4754ASystemSafetyAssessment(const std::string& output_file);
    void generateARP4754AFaultHazardAnalysis(const std::string& output_file);
    void generateARP4754ACommonCauseAnalysis(const std::string& output_file);
    void generateARP4754APreliminaryRiskAssessment(const std::string& output_file);
    
    // Integrated compliance reports
    void generateMasterComplianceReport(const std::string& output_file);
    void generateExecutiveSummary(const std::string& output_file);
    void generateCertificationPackage(const std::string& package_directory);
    
    // Timing requirements validation
    bool validateFCCTimingRequirements(const std::vector<HILTestResults>& test_results);
    bool validateSensorTimingRequirements(const std::vector<HILTestResults>& test_results);
    bool validateFEPTimingRequirements(const std::vector<HILTestResults>& test_results);
    bool validateSPSTimingRequirements(const std::vector<HILTestResults>& test_results);
    
    // Performance requirements validation
    bool validateAltitudeAccuracyRequirements(const std::vector<HILTestResults>& test_results);
    bool validateHeadingAccuracyRequirements(const std::vector<HILTestResults>& test_results);
    bool validateSpeedAccuracyRequirements(const std::vector<HILTestResults>& test_results);
    
    // Safety requirements validation
    bool validateFaultDetectionRequirements(const std::vector<HILTestResults>& test_results);
    bool validateFailsafeRequirements(const std::vector<HILTestResults>& test_results);
    bool validateRedundancyRequirements(const std::vector<HILTestResults>& test_results);
    
    // Gap analysis
    struct ComplianceGap {
        std::string requirement_id;
        std::string title;
        std::string gap_description;
        std::string recommended_action;
        std::string priority;
        std::chrono::system_clock::time_point target_closure_date;
    };
    
    std::vector<ComplianceGap> performGapAnalysis();
    void generateGapAnalysisReport(const std::string& output_file);
    
    // Evidence collection
    void collectTestEvidence(const std::string& test_case_id, const std::string& evidence_file);
    void collectLogFiles(const std::string& log_directory);
    void collectCoverageData(const std::string& coverage_file);
    void collectTimingData(const std::string& timing_file);
    
    // Statistics and metrics
    struct ComplianceStatistics {
        int total_requirements = 0;
        int verified_requirements = 0;
        int failed_requirements = 0;
        int pending_requirements = 0;
        double compliance_percentage = 0.0;
        
        // By standard
        int do178c_requirements = 0;
        int arp4754a_requirements = 0;
        
        // By DAL level
        std::map<DO178C_DAL, int> dal_distribution;
        std::map<ARP4754A_Level, int> safety_level_distribution;
        
        // By category
        int timing_requirements = 0;
        int performance_requirements = 0;
        int safety_requirements = 0;
    };
    
    ComplianceStatistics getComplianceStatistics() const;
    
    // Real-time monitoring during HIL tests
    void startRealtimeCompliance(double monitoring_rate_hz = 1.0);
    void stopRealtimeCompliance();
    void updateRealtimeStatus(const HILTestResults& current_results);
    
    // Export/Import
    void exportRequirements(const std::string& output_file, const std::string& format = "CSV");
    void exportTestResults(const std::string& output_file, const std::string& format = "CSV");
    void importRequirements(const std::string& input_file, const std::string& format = "CSV");
    
    // Validation and verification
    bool validateRequirementsCompleteness();
    bool validateTestCoverage();
    bool validateTraceability();
    std::vector<std::string> getValidationErrors() const;

private:
    // Project information
    std::string project_name_;
    std::string project_version_;
    std::string project_description_;
    std::string certification_authority_;
    std::string aircraft_type_;
    std::string output_directory_;
    
    // Requirements database
    std::map<std::string, CertificationRequirement> requirements_;
    std::vector<HILCertificationTestResult> test_results_;
    
    // Evidence collection
    std::map<std::string, std::vector<std::string>> test_evidence_;
    std::vector<std::string> log_files_;
    std::vector<std::string> coverage_files_;
    std::vector<std::string> timing_files_;
    
    // Real-time monitoring
    std::atomic<bool> realtime_monitoring_{false};
    std::thread monitoring_thread_;
    double monitoring_rate_hz_ = 1.0;
    
    // Validation errors
    mutable std::vector<std::string> validation_errors_;
    
    // Standard requirements definitions
    void loadStandardDO178CRequirements();
    void loadStandardARP4754ARequirements();
    
    // Report generation helpers
    void writeHTMLHeader(std::ofstream& file, const std::string& title);
    void writeHTMLFooter(std::ofstream& file);
    void writeRequirementTable(std::ofstream& file, const std::vector<CertificationRequirement>& requirements);
    void writeTestResultTable(std::ofstream& file, const std::vector<HILCertificationTestResult>& results);
    void writeComplianceMatrix(std::ofstream& file);
    void writeCoverageMatrix(std::ofstream& file);
    void writeTimingAnalysis(std::ofstream& file);
    void writePerformanceAnalysis(std::ofstream& file);
    void writeSafetyAnalysis(std::ofstream& file);
    
    // CSV export helpers
    void writeCSVRequirements(std::ofstream& file, const std::vector<CertificationRequirement>& requirements);
    void writeCSVTestResults(std::ofstream& file, const std::vector<HILCertificationTestResult>& results);
    
    // Analysis helpers
    bool isRequirementVerified(const std::string& requirement_id) const;
    std::vector<HILCertificationTestResult> getTestResultsForRequirement(const std::string& requirement_id) const;
    double calculateCompliancePercentage() const;
    std::string getDALString(DO178C_DAL dal) const;
    std::string getSafetyLevelString(ARP4754A_Level level) const;
    
    // Real-time monitoring implementation
    void realtimeMonitoringLoop();
    void checkRealtimeCompliance(const HILTestResults& results);
    
    // Requirement templates
    CertificationRequirement createFCCTimingRequirement();
    CertificationRequirement createSensorLatencyRequirement();
    CertificationRequirement createFEPResponseRequirement();
    CertificationRequirement createSPSTimingRequirement();
    CertificationRequirement createAltitudeAccuracyRequirement();
    CertificationRequirement createHeadingAccuracyRequirement();
    CertificationRequirement createSpeedAccuracyRequirement();
    CertificationRequirement createFaultDetectionRequirement();
    CertificationRequirement createCPUUtilizationRequirement();
    
    // Validation helpers
    bool validateRequirementId(const std::string& requirement_id) const;
    bool validateTestCaseId(const std::string& test_case_id) const;
    bool validateDALAssignment(const CertificationRequirement& requirement) const;
    bool validateTraceabilityLinks(const CertificationRequirement& requirement) const;
};

/**
 * @brief Certification report templates and generators
 */
class CertificationReportTemplates {
public:
    // Standard report templates
    static void generateDO178CTemplate(const std::string& output_file);
    static void generateARP4754ATemplate(const std::string& output_file);
    static void generateRequirementsTemplate(const std::string& output_file);
    static void generateTestPlanTemplate(const std::string& output_file);
    
    // Custom report builders
    static void buildTimingComplianceReport(
        const std::vector<HILTestResults>& test_results,
        const std::vector<CertificationRequirement>& requirements,
        const std::string& output_file);
    
    static void buildPerformanceComplianceReport(
        const std::vector<HILTestResults>& test_results,
        const std::vector<CertificationRequirement>& requirements,
        const std::string& output_file);
    
    static void buildSafetyComplianceReport(
        const std::vector<HILTestResults>& test_results,
        const std::vector<CertificationRequirement>& requirements,
        const std::string& output_file);
    
    // Interactive dashboards (HTML/JavaScript)
    static void generateInteractiveDashboard(
        const HILCertificationReporting& reporting_system,
        const std::string& output_directory);
    
    static void generateRealtimeMonitoringDashboard(
        const std::string& output_directory);
};

} // namespace test
} // namespace ap

#endif // HIL_CERTIFICATION_REPORTING_H