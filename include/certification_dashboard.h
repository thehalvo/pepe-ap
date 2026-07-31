#ifndef CERTIFICATION_DASHBOARD_H
#define CERTIFICATION_DASHBOARD_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <fstream>
#include <json/json.h>
#include "certification_integration.h"
#include "issue_anomaly_tracker.h"

namespace AP {

// DO-178C Certification Dashboard
// Provides unified view of certification status across all tools
// AP_REQUIREMENT_TRACE: HLR-CI-001
class CertificationDashboard {
public:
    struct CertificationMetrics {
        // Requirements Traceability
        struct {
            int total_requirements;
            int traced_requirements;
            int untraced_requirements;
            int bidirectional_complete;
            float coverage_percentage;
        } rtm;

        // Structural Coverage
        struct {
            float statement_coverage;
            float branch_coverage;
            float mcdc_coverage;
            float function_coverage;
            int dal_a_components;
            int dal_a_compliant;
        } coverage;

        // Test Procedures
        struct {
            int total_procedures;
            int executed_procedures;
            int passed_procedures;
            int failed_procedures;
            int blocked_procedures;
        } test;

        // Issue/Anomaly Tracking
        struct {
            int catastrophic_open;
            int hazardous_open;
            int major_open;
            int minor_open;
            int total_closed;
            float closure_rate;
        } issues;

        // Configuration Management
        struct {
            std::string current_version;
            std::string baseline_version;
            int config_items;
            int controlled_items;
            std::chrono::system_clock::time_point last_baseline;
        } config;

        std::chrono::system_clock::time_point generated_at;
    };

    struct DashboardConfig {
        std::string output_directory;
        bool generate_html = true;
        bool generate_json = true;
        bool generate_pdf = false;
        bool auto_refresh = false;
        std::chrono::seconds refresh_interval{300}; // 5 minutes
    };

    CertificationDashboard();
    ~CertificationDashboard() = default;

    // Initialize dashboard with configuration
    void initialize(const DashboardConfig& config);

    // Collect metrics from all certification tools
    CertificationMetrics collectMetrics();

    // Generate dashboard reports
    void generateDashboard();

    // Get certification readiness score (0-100%)
    float getCertificationReadiness() const;

    // Check if ready for certification submission
    bool isReadyForSubmission() const;

    // Get blocking issues for certification
    std::vector<std::string> getBlockingIssues() const;

    // Schedule automatic report generation
    void scheduleReportGeneration(std::chrono::seconds interval);

    // Integration with existing tools
    void integrateRTMTool(const std::string& rtm_path);
    void integrateCoverageTool(const std::string& coverage_path);
    void integrateTestManager(const std::string& test_path);
    void integrateIssueTracker(std::shared_ptr<ap::certification::IssueAnomalyTracker> tracker);

    // Generate certification package
    void generateCertificationPackage(const std::string& output_path);

private:
    DashboardConfig config_;
    CertificationMetrics current_metrics_;
    std::shared_ptr<ap::certification::IssueAnomalyTracker> issue_tracker_;
    
    // Tool integration paths
    std::string rtm_tool_path_;
    std::string coverage_tool_path_;
    std::string test_manager_path_;

    // Report generation
    void generateHTMLReport(const CertificationMetrics& metrics);
    void generateJSONReport(const CertificationMetrics& metrics);
    void generatePDFReport(const CertificationMetrics& metrics);

    // Metric collection helpers
    void collectRTMMetrics(CertificationMetrics& metrics);
    void collectCoverageMetrics(CertificationMetrics& metrics);
    void collectTestMetrics(CertificationMetrics& metrics);
    void collectIssueMetrics(CertificationMetrics& metrics);
    void collectConfigMetrics(CertificationMetrics& metrics);

    // Validation
    bool validateMetrics(const CertificationMetrics& metrics) const;
    
    // DO-178C compliance checks
    bool checkDO178CCompliance(const CertificationMetrics& metrics) const;
    bool checkDALACompliance(const CertificationMetrics& metrics) const;
};

// Configuration Index Manager
// Manages formal configuration items for DO-178C
// AP_REQUIREMENT_TRACE: HLR-CI-002
class ConfigurationIndexManager {
public:
    struct ConfigurationItem {
        std::string id;
        std::string name;
        std::string version;
        std::string hash;
        std::string type; // source, document, data, tool
        std::string status; // controlled, draft, obsolete
        std::chrono::system_clock::time_point created;
        std::chrono::system_clock::time_point modified;
        std::vector<std::string> dependencies;
    };

    ConfigurationIndexManager();

    // Add configuration item
    void addConfigurationItem(const ConfigurationItem& item);

    // Generate configuration index document
    void generateConfigurationIndex(const std::string& output_path);

    // Version control integration
    void syncWithGit();
    void createBaseline(const std::string& baseline_name);
    void tagRelease(const std::string& release_version);

    // Get configuration status
    std::vector<ConfigurationItem> getControlledItems() const;
    bool isUnderControl(const std::string& item_id) const;

private:
    std::map<std::string, ConfigurationItem> items_;
    std::string git_repo_path_;
    
    void collectSourceFiles();
    void collectDocuments();
    void collectTestData();
    void validateConfiguration();
};

// Automated RTM Generator
// Generates Requirements Traceability Matrix from code annotations
// AP_REQUIREMENT_TRACE: HLR-CI-003
class AutomatedRTMGenerator {
public:
    struct RequirementTrace {
        std::string requirement_id;
        std::string file_path;
        int line_number;
        std::string context;
        std::string component;
        std::string dal_level;
    };

    AutomatedRTMGenerator();

    // Scan codebase for requirement traces
    void scanCodebase(const std::string& root_path);

    // Generate RTM in various formats
    void generateRTM(const std::string& output_path);
    void generateRTMExcel(const std::string& output_path);
    void generateRTMHTML(const std::string& output_path);

    // Validate traceability
    std::vector<std::string> findUntracedRequirements() const;
    std::vector<std::string> findOrphanedTraces() const;

    // Integration with requirements database
    void loadRequirementsDatabase(const std::string& db_path);

private:
    std::vector<RequirementTrace> traces_;
    std::map<std::string, std::string> requirements_db_;
    
    void parseSourceFile(const std::string& file_path);
    void extractTraceFromLine(const std::string& line, const std::string& file_path, int line_num);
    void validateTrace(const RequirementTrace& trace);
};

// Structural Coverage Report Scheduler
// Automates generation of MC/DC and coverage reports
// AP_REQUIREMENT_TRACE: HLR-CI-004
class CoverageReportScheduler {
public:
    struct ScheduleConfig {
        bool enabled = true;
        std::chrono::hours interval{24}; // Daily by default
        std::string coverage_tool_path;
        std::string output_directory;
        bool email_notification = false;
        std::vector<std::string> recipients;
    };

    CoverageReportScheduler();

    // Configure scheduling
    void configure(const ScheduleConfig& config);

    // Manual report generation
    void generateCoverageReport();

    // Start/stop scheduler
    void startScheduler();
    void stopScheduler();

    // Get last report status
    struct ReportStatus {
        std::chrono::system_clock::time_point generated_at;
        bool success;
        float overall_coverage;
        float mcdc_coverage;
        std::string report_path;
    };
    ReportStatus getLastReportStatus() const;

private:
    ScheduleConfig config_;
    bool scheduler_running_;
    ReportStatus last_report_;
    
    void runCoverageAnalysis();
    void notifyRecipients(const ReportStatus& status);
    void archiveReport(const std::string& report_path);
};

// Formal Test Procedure Manager
// Creates and manages DO-178C compliant test procedures
// AP_REQUIREMENT_TRACE: HLR-CI-005
class FormalTestProcedureManager {
public:
    struct TestProcedure {
        std::string id;
        std::string name;
        std::string requirement_id;
        std::string dal_level;
        std::string type; // functional, performance, safety
        std::vector<std::string> preconditions;
        std::vector<std::string> steps;
        std::vector<std::string> expected_results;
        std::string pass_criteria;
        std::string certification_credit;
    };

    FormalTestProcedureManager();

    // Create test procedure from template
    void createTestProcedure(const TestProcedure& procedure);

    // Generate formal test procedure document
    void generateTestProcedureDocument(const std::string& procedure_id, const std::string& output_path);

    // Generate test procedure package for certification
    void generateCertificationTestPackage(const std::string& output_path);

    // Load standard templates
    void loadDO178CTemplates();

    // Validate procedures against DO-178C
    bool validateProcedure(const std::string& procedure_id) const;

private:
    std::map<std::string, TestProcedure> procedures_;
    std::map<std::string, std::string> templates_;
    
    void loadTemplate(const std::string& template_name);
    void applyTemplate(TestProcedure& procedure, const std::string& template_name);
    bool checkDO178CCompliance(const TestProcedure& procedure) const;
};

} // namespace AP

#endif // CERTIFICATION_DASHBOARD_H