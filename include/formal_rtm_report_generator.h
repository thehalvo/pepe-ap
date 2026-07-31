/**
 * @file formal_rtm_report_generator.h
 * @brief Formal Requirements Traceability Matrix Report Generator for DO-178C Compliance
 *
 * This module generates formal RTM reports in industry-standard formats
 * compliant with DO-178C requirements for certification submission.
 *
 * Key Features:
 * - DO-178C Table A-3 through A-10 format generation
 * - Multi-format export (PDF, Excel, HTML, LaTeX)
 * - Bidirectional traceability visualization
 * - Coverage gap analysis with remediation
 * - Certification-ready formatting
 *
 * Requirements Addressed:
 * - Automated RTM generation in formal DO-178C format
 * - Requirements Traceability Matrix showing coverage
 * - Certification deliverable automation
 */

#ifndef FORMAL_RTM_REPORT_GENERATOR_H
#define FORMAL_RTM_REPORT_GENERATOR_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include "requirements_traceability_matrix.h"
#include "certification_types.h"

namespace autopilot {
namespace certification {

using ap::certification::RequirementType;
using ap::certification::RequirementsTraceabilityMatrix;
using ap::certification::RequirementRecord;
using Requirement = ap::certification::RequirementRecord;

/**
 * @enum RTMReportFormat
 * @brief Supported output formats for RTM reports
 */
enum class RTMReportFormat {
    PDF,           // Professional PDF with graphics
    EXCEL,         // Multi-sheet Excel workbook
    HTML,          // Interactive HTML with filtering
    LATEX,         // LaTeX for technical documentation
    DOCX,          // Microsoft Word format
    CSV,           // Simple CSV for data exchange
    XML            // Structured XML for tool integration
};

/**
 * @struct RTMReportConfiguration
 * @brief Configuration for RTM report generation
 */
struct RTMReportConfiguration {
    std::string project_name;
    std::string project_version;
    std::string company_name;
    std::string certification_authority{"FAA/EASA"};
    DALLevel dal_level{DALLevel::A};

    // Report content options
    bool include_executive_summary{true};
    bool include_coverage_charts{true};
    bool include_gap_analysis{true};
    bool include_verification_matrix{true};
    bool include_change_history{true};
    bool include_approval_signatures{true};

    // Formatting options
    bool use_color_coding{true};
    bool include_company_logo{false};
    std::string logo_path;
    std::string template_path;

    // Compliance options
    bool include_do178c_tables{true};
    bool include_arp4754a_references{true};
    bool include_do254_hardware_traces{false};
};

/**
 * @struct RTMStatistics
 * @brief Statistical summary of RTM data
 */
struct RTMStatistics {
    size_t total_requirements;
    size_t implemented_requirements;
    size_t verified_requirements;
    size_t traced_to_code;
    size_t traced_to_tests;

    std::map<RequirementType, size_t> requirements_by_type;
    std::map<RequirementType, float> coverage_by_type;

    float overall_implementation_coverage;
    float overall_verification_coverage;
    float bidirectional_traceability_percentage;

    std::vector<std::string> missing_traces;
    std::vector<std::string> orphaned_tests;
    std::vector<std::string> untested_requirements;
};

/**
 * @struct DO178CTableEntry
 * @brief Entry for DO-178C compliance tables
 */
struct DO178CTableEntry {
    std::string objective_id;
    std::string objective_description;
    std::string applicable_data;
    std::string compliance_status;
    std::string verification_method;
    std::string evidence_reference;
    DALLevel applicable_dal_levels;
};

/**
 * @class FormalRTMReportGenerator
 * @brief Generates formal RTM reports for DO-178C certification
 */
class FormalRTMReportGenerator {
public:
    FormalRTMReportGenerator();
    ~FormalRTMReportGenerator();

    /**
     * @brief Load RTM data from existing matrix
     * @param rtm Requirements Traceability Matrix
     * @return Success status
     */
    bool loadRTMData(const RequirementsTraceabilityMatrix& rtm);

    /**
     * @brief Configure report generation settings
     * @param config Report configuration
     */
    void configure(const RTMReportConfiguration& config);

    /**
     * @brief Generate formal RTM report
     * @param format Output format
     * @param output_path Output file path
     * @return Success status
     */
    bool generateReport(RTMReportFormat format, const std::string& output_path);

    /**
     * @brief Generate DO-178C Table A-3 (System Requirements)
     * @param output_path Output file path
     * @return Success status
     */
    bool generateTableA3(const std::string& output_path);

    /**
     * @brief Generate DO-178C Table A-4 (Software Requirements)
     * @param output_path Output file path
     * @return Success status
     */
    bool generateTableA4(const std::string& output_path);

    /**
     * @brief Generate DO-178C Table A-5 (Software Design)
     * @param output_path Output file path
     * @return Success status
     */
    bool generateTableA5(const std::string& output_path);

    /**
     * @brief Generate DO-178C Table A-7 (Verification Results)
     * @param output_path Output file path
     * @return Success status
     */
    bool generateTableA7(const std::string& output_path);

    /**
     * @brief Generate executive summary
     * @return Executive summary content
     */
    std::string generateExecutiveSummary() const;

    /**
     * @brief Calculate RTM statistics
     * @return Statistical summary
     */
    RTMStatistics calculateStatistics() const;

    /**
     * @brief Generate coverage visualization
     * @param output_path Path for visualization files
     * @return Success status
     */
    bool generateCoverageVisualization(const std::string& output_path);

    /**
     * @brief Generate gap analysis report
     * @return Gap analysis content
     */
    std::string generateGapAnalysis() const;

    /**
     * @brief Generate change history section
     * @param since_date Generate changes since this date
     * @return Change history content
     */
    std::string generateChangeHistory(const std::chrono::system_clock::time_point& since_date) const;

    /**
     * @brief Validate report completeness for certification
     * @return Validation result with details
     */
    std::pair<bool, std::vector<std::string>> validateForCertification() const;

    /**
     * @brief Generate multi-format report package
     * @param formats List of formats to generate
     * @param output_dir Output directory
     * @return Map of format to file path
     */
    std::map<RTMReportFormat, std::string> generateReportPackage(
        const std::vector<RTMReportFormat>& formats,
        const std::string& output_dir);

    /**
     * @brief Add custom section to report
     * @param section_name Name of custom section
     * @param content Section content
     */
    void addCustomSection(const std::string& section_name, const std::string& content);

    /**
     * @brief Set report metadata
     * @param key Metadata key
     * @param value Metadata value
     */
    void setMetadata(const std::string& key, const std::string& value);

private:
    class Impl;
    std::unique_ptr<Impl> pImpl;

    // Report generation helpers
    bool generatePDFReport(const std::string& output_path);
    bool generateExcelReport(const std::string& output_path);
    bool generateHTMLReport(const std::string& output_path);
    bool generateLaTeXReport(const std::string& output_path);
    bool generateDOCXReport(const std::string& output_path);

    // DO-178C table generators
    std::vector<DO178CTableEntry> generateDO178CObjectives() const;
    std::string formatDO178CTable(const std::vector<DO178CTableEntry>& entries) const;

    // Formatting helpers
    std::string formatRequirementRow(const Requirement& req) const;
    std::string formatTraceabilityLinks(const std::vector<std::string>& links) const;
    std::string generateColorCode(float coverage_percentage) const;
};

/**
 * @class RTMReportBuilder
 * @brief Builder pattern for complex RTM reports
 */
class RTMReportBuilder {
public:
    RTMReportBuilder();

    RTMReportBuilder& withProjectInfo(const std::string& name,
                                     const std::string& version,
                                     const std::string& company);

    RTMReportBuilder& withDALLevel(DALLevel level);

    RTMReportBuilder& includeExecutiveSummary(bool include = true);

    RTMReportBuilder& includeCoverageCharts(bool include = true);

    RTMReportBuilder& includeGapAnalysis(bool include = true);

    RTMReportBuilder& includeDO178CTables(bool include = true);

    RTMReportBuilder& withCompanyLogo(const std::string& logo_path);

    RTMReportBuilder& withTemplate(const std::string& template_path);

    RTMReportBuilder& withCustomSection(const std::string& name, const std::string& content);

    std::unique_ptr<FormalRTMReportGenerator> build();

private:
    RTMReportConfiguration config_;
    std::map<std::string, std::string> custom_sections_;
};

} // namespace certification
} // namespace autopilot

#endif // FORMAL_RTM_REPORT_GENERATOR_H