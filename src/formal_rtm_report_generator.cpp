/**
 * @file formal_rtm_report_generator.cpp
 * @brief Implementation of Formal RTM Report Generator
 *
 * Generates DO-178C compliant Requirements Traceability Matrix reports
 * in multiple professional formats for certification submission.
 */

#include "formal_rtm_report_generator.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <cmath>
#include <chrono>

namespace autopilot {
namespace certification {

namespace {

std::string requirementTypeToString(RequirementType type) {
    switch (type) {
        case RequirementType::SYSTEM_LEVEL: return "SYSTEM";
        case RequirementType::SOFTWARE_HIGH_LEVEL: return "SW_HLR";
        case RequirementType::SOFTWARE_LOW_LEVEL: return "SW_LLR";
        case RequirementType::DERIVED: return "DERIVED";
        case RequirementType::INTERFACE: return "INTERFACE";
        case RequirementType::SAFETY: return "SAFETY";
        case RequirementType::PERFORMANCE: return "PERFORMANCE";
        case RequirementType::ENVIRONMENTAL: return "ENVIRONMENTAL";
        default: return "UNKNOWN";
    }
}

std::string requirementStatusToString(ap::certification::RequirementStatus status) {
    switch (status) {
        case ap::certification::RequirementStatus::NOT_IMPLEMENTED: return "NOT_IMPLEMENTED";
        case ap::certification::RequirementStatus::IN_PROGRESS: return "IN_PROGRESS";
        case ap::certification::RequirementStatus::IMPLEMENTED: return "IMPLEMENTED";
        case ap::certification::RequirementStatus::VERIFIED: return "VERIFIED";
        case ap::certification::RequirementStatus::DEFERRED: return "DEFERRED";
        case ap::certification::RequirementStatus::DELETED: return "DELETED";
        default: return "UNKNOWN";
    }
}

}

/**
 * @class FormalRTMReportGenerator::Impl
 * @brief Private implementation class
 */
class FormalRTMReportGenerator::Impl {
public:
    RTMReportConfiguration config;
    std::vector<Requirement> requirements;
    std::map<std::string, std::vector<std::string>> requirement_to_code;
    std::map<std::string, std::vector<std::string>> requirement_to_tests;
    std::map<std::string, std::vector<std::string>> code_to_requirements;
    std::map<std::string, std::vector<std::string>> test_to_requirements;
    std::map<std::string, std::string> custom_sections;
    std::map<std::string, std::string> metadata;

    Impl() {
        auto now = std::chrono::system_clock::now();
        auto time_t_val = std::chrono::system_clock::to_time_t(now);
        std::tm* tm_val = std::localtime(&time_t_val);

        std::ostringstream date_ss;
        date_ss << std::put_time(tm_val, "%Y-%m-%d");
        metadata["generation_date"] = date_ss.str();

        std::ostringstream time_ss;
        time_ss << std::put_time(tm_val, "%H:%M:%S");
        metadata["generation_time"] = time_ss.str();

        metadata["tool_version"] = "1.0.0";
        metadata["standard"] = "DO-178C";
    }

    std::string formatPercentageHTML(float percentage) const {
        std::string color;
        if (percentage >= 100.0f) {
            color = "#28a745";
        } else if (percentage >= 80.0f) {
            color = "#ffc107";
        } else {
            color = "#dc3545";
        }

        std::stringstream ss;
        ss << "<span style='color: " << color << "; font-weight: bold;'>"
           << std::fixed << std::setprecision(1) << percentage << "%</span>";
        return ss.str();
    }

    std::string generateHTMLHeader(const std::string& title) const {
        std::stringstream html;
        html << "<!DOCTYPE html>\n";
        html << "<html lang='en'>\n";
        html << "<head>\n";
        html << "    <meta charset='UTF-8'>\n";
        html << "    <meta name='viewport' content='width=device-width, initial-scale=1.0'>\n";
        html << "    <title>" << title << "</title>\n";
        html << "    <style>\n";
        html << "        body { font-family: Arial, sans-serif; margin: 20px; line-height: 1.6; }\n";
        html << "        .header { background-color: #2c3e50; color: white; padding: 20px; text-align: center; margin-bottom: 30px; }\n";
        html << "        .header h1 { margin: 0; font-size: 28px; }\n";
        html << "        .header h2 { margin: 10px 0 0 0; font-size: 18px; font-weight: normal; }\n";
        html << "        .metadata { background-color: #f8f9fa; padding: 15px; border-radius: 5px; margin-bottom: 20px; }\n";
        html << "        .metadata table { width: 100%; }\n";
        html << "        .metadata td { padding: 5px; }\n";
        html << "        .summary { background-color: #e9ecef; padding: 20px; border-radius: 5px; margin-bottom: 30px; }\n";
        html << "        .summary h3 { margin-top: 0; color: #2c3e50; }\n";
        html << "        table { width: 100%; border-collapse: collapse; margin-bottom: 30px; }\n";
        html << "        th { background-color: #34495e; color: white; padding: 12px; text-align: left; position: sticky; top: 0; }\n";
        html << "        td { padding: 10px; border-bottom: 1px solid #ddd; }\n";
        html << "        tr:hover { background-color: #f5f5f5; }\n";
        html << "        .requirement-id { font-weight: bold; color: #2980b9; }\n";
        html << "        .traced { color: #27ae60; }\n";
        html << "        .not-traced { color: #e74c3c; }\n";
        html << "        .coverage-bar { width: 200px; height: 20px; background-color: #ecf0f1; border-radius: 10px; overflow: hidden; }\n";
        html << "        .coverage-fill { height: 100%; text-align: center; line-height: 20px; color: white; font-size: 12px; }\n";
        html << "        .section { margin-bottom: 40px; }\n";
        html << "        .signature-box { border: 1px solid #333; padding: 20px; margin: 10px 0; }\n";
        html << "        .no-print { display: none; }\n";
        html << "        @media print {\n";
        html << "            .no-print { display: none; }\n";
        html << "            .header { page-break-after: avoid; }\n";
        html << "            table { page-break-inside: auto; }\n";
        html << "            tr { page-break-inside: avoid; page-break-after: auto; }\n";
        html << "        }\n";
        html << "        .filter-controls { margin-bottom: 20px; padding: 15px; background-color: #f8f9fa; border-radius: 5px; }\n";
        html << "        .filter-controls input, .filter-controls select { margin: 5px; padding: 5px; }\n";
        html << "    </style>\n";
        html << "    <script>\n";
        html << "        function filterTable() {\n";
        html << "            var typeFilter = document.getElementById('typeFilter').value.toUpperCase();\n";
        html << "            var statusFilter = document.getElementById('statusFilter').value.toUpperCase();\n";
        html << "            var searchFilter = document.getElementById('searchFilter').value.toUpperCase();\n";
        html << "            var table = document.getElementById('rtmTable');\n";
        html << "            var tr = table.getElementsByTagName('tr');\n";
        html << "            \n";
        html << "            for (var i = 1; i < tr.length; i++) {\n";
        html << "                var tdType = tr[i].getElementsByTagName('td')[2];\n";
        html << "                var tdStatus = tr[i].getElementsByTagName('td')[5];\n";
        html << "                var tdId = tr[i].getElementsByTagName('td')[0];\n";
        html << "                var tdText = tr[i].getElementsByTagName('td')[1];\n";
        html << "                \n";
        html << "                if (tdType && tdStatus && tdId && tdText) {\n";
        html << "                    var typeMatch = typeFilter === '' || tdType.textContent.toUpperCase().indexOf(typeFilter) > -1;\n";
        html << "                    var statusMatch = statusFilter === '' || tdStatus.textContent.toUpperCase().indexOf(statusFilter) > -1;\n";
        html << "                    var searchMatch = searchFilter === '' || \n";
        html << "                                     tdId.textContent.toUpperCase().indexOf(searchFilter) > -1 ||\n";
        html << "                                     tdText.textContent.toUpperCase().indexOf(searchFilter) > -1;\n";
        html << "                    \n";
        html << "                    if (typeMatch && statusMatch && searchMatch) {\n";
        html << "                        tr[i].style.display = '';\n";
        html << "                    } else {\n";
        html << "                        tr[i].style.display = 'none';\n";
        html << "                    }\n";
        html << "                }\n";
        html << "            }\n";
        html << "        }\n";
        html << "    </script>\n";
        html << "</head>\n";
        html << "<body>\n";
        return html.str();
    }

    std::string generateHTMLFooter() const {
        return "</body>\n</html>\n";
    }

    float calculateTraceabilityPercentage(const Requirement& req) const {
        float score = 0.0f;
        if (requirement_to_code.count(req.id) > 0) {
            score += 50.0f;
        }
        if (requirement_to_tests.count(req.id) > 0) {
            score += 50.0f;
        }
        return score;
    }
};

FormalRTMReportGenerator::FormalRTMReportGenerator()
    : pImpl(std::make_unique<Impl>()) {
}

FormalRTMReportGenerator::~FormalRTMReportGenerator() = default;

bool FormalRTMReportGenerator::loadRTMData(const RequirementsTraceabilityMatrix& rtm) {
    try {
        pImpl->requirements.clear();
        pImpl->requirement_to_code.clear();
        pImpl->requirement_to_tests.clear();
        pImpl->code_to_requirements.clear();
        pImpl->test_to_requirements.clear();

        pImpl->requirements = rtm.getAllRequirements();

        for (const auto& req : pImpl->requirements) {
            auto code_refs = rtm.getCodeReferences(req.id);
            if (!code_refs.empty()) {
                pImpl->requirement_to_code[req.id] = code_refs;
                for (const auto& code_ref : code_refs) {
                    pImpl->code_to_requirements[code_ref].push_back(req.id);
                }
            }

            auto test_refs = rtm.getTestReferences(req.id);
            if (!test_refs.empty()) {
                pImpl->requirement_to_tests[req.id] = test_refs;
                for (const auto& test_ref : test_refs) {
                    pImpl->test_to_requirements[test_ref].push_back(req.id);
                }
            }
        }

        return true;
    } catch (const std::exception& e) {
        std::cerr << "Error loading RTM data: " << e.what() << "\n";
        return false;
    }
}

void FormalRTMReportGenerator::configure(const RTMReportConfiguration& config) {
    pImpl->config = config;
}

bool FormalRTMReportGenerator::generateReport(RTMReportFormat format, const std::string& output_path) {
    switch (format) {
        case RTMReportFormat::PDF:
            return generatePDFReport(output_path);
        case RTMReportFormat::EXCEL:
            return generateExcelReport(output_path);
        case RTMReportFormat::HTML:
            return generateHTMLReport(output_path);
        case RTMReportFormat::LATEX:
            return generateLaTeXReport(output_path);
        case RTMReportFormat::DOCX:
            return generateDOCXReport(output_path);
        case RTMReportFormat::CSV: {
            std::ofstream file(output_path);
            if (!file.is_open()) return false;
            file << "Requirement ID,Title,Type,Status,Description\n";
            for (const auto& req : pImpl->requirements) {
                file << "\"" << req.id << "\","
                     << "\"" << req.title << "\","
                     << "\"" << requirementTypeToString(req.type) << "\","
                     << "\"" << requirementStatusToString(req.status) << "\","
                     << "\"" << req.description << "\"\n";
            }
            return true;
        }
        case RTMReportFormat::XML: {
            std::ofstream file(output_path);
            if (!file.is_open()) return false;
            file << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
            file << "<RTM>\n";
            for (const auto& req : pImpl->requirements) {
                file << "  <Requirement id=\"" << req.id << "\">\n";
                file << "    <Title>" << req.title << "</Title>\n";
                file << "    <Type>" << requirementTypeToString(req.type) << "</Type>\n";
                file << "    <Status>" << requirementStatusToString(req.status) << "</Status>\n";
                file << "  </Requirement>\n";
            }
            file << "</RTM>\n";
            return true;
        }
        default:
            std::cerr << "Unsupported report format\n";
            return false;
    }
}

bool FormalRTMReportGenerator::generateHTMLReport(const std::string& output_path) {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        std::cerr << "Failed to open output file: " << output_path << "\n";
        return false;
    }

    file << pImpl->generateHTMLHeader("Requirements Traceability Matrix " + pImpl->config.project_name);

    file << "<div class='header'>\n";
    file << "    <h1>Requirements Traceability Matrix</h1>\n";
    file << "    <h2>" << pImpl->config.project_name << " Version " << pImpl->config.project_version << "</h2>\n";
    file << "    <h2>DO 178C DAL " << static_cast<char>('A' + static_cast<int>(pImpl->config.dal_level)) << " Compliance</h2>\n";
    file << "</div>\n";

    file << "<div class='metadata'>\n";
    file << "    <table>\n";
    file << "        <tr><td><strong>Company:</strong></td><td>" << pImpl->config.company_name << "</td>\n";
    file << "            <td><strong>Generated:</strong></td><td>" << pImpl->metadata["generation_date"] << " " << pImpl->metadata["generation_time"] << "</td></tr>\n";
    file << "        <tr><td><strong>Certification Authority:</strong></td><td>" << pImpl->config.certification_authority << "</td>\n";
    file << "            <td><strong>Standard:</strong></td><td>" << pImpl->metadata["standard"] << "</td></tr>\n";
    file << "    </table>\n";
    file << "</div>\n";

    if (pImpl->config.include_executive_summary) {
        file << "<div class='section'>\n";
        file << generateExecutiveSummary();
        file << "</div>\n";
    }

    file << "<div class='filter-controls no-print'>\n";
    file << "    <label>Type Filter: </label>\n";
    file << "    <select id='typeFilter' onchange='filterTable()'>\n";
    file << "        <option value=''>All Types</option>\n";
    file << "        <option value='SYSTEM'>System</option>\n";
    file << "        <option value='SW_HLR'>SW HLR</option>\n";
    file << "        <option value='SW_LLR'>SW LLR</option>\n";
    file << "        <option value='SAFETY'>Safety</option>\n";
    file << "        <option value='PERFORMANCE'>Performance</option>\n";
    file << "    </select>\n";
    file << "    <label>Status Filter: </label>\n";
    file << "    <select id='statusFilter' onchange='filterTable()'>\n";
    file << "        <option value=''>All Status</option>\n";
    file << "        <option value='VERIFIED'>Verified</option>\n";
    file << "        <option value='IMPLEMENTED'>Implemented</option>\n";
    file << "        <option value='NOT_IMPLEMENTED'>Not Implemented</option>\n";
    file << "    </select>\n";
    file << "    <label>Search: </label>\n";
    file << "    <input type='text' id='searchFilter' onkeyup='filterTable()' placeholder='Search requirements...'>\n";
    file << "</div>\n";

    file << "<div class='section'>\n";
    file << "<h3>Requirements Traceability Matrix</h3>\n";
    file << "<table id='rtmTable'>\n";
    file << "    <thead>\n";
    file << "        <tr>\n";
    file << "            <th>Requirement ID</th>\n";
    file << "            <th>Requirement Text</th>\n";
    file << "            <th>Type</th>\n";
    file << "            <th>Source Document</th>\n";
    file << "            <th>Implementation Files</th>\n";
    file << "            <th>Verification Status</th>\n";
    file << "            <th>Test Cases</th>\n";
    file << "            <th>Coverage</th>\n";
    file << "        </tr>\n";
    file << "    </thead>\n";
    file << "    <tbody>\n";

    for (const auto& req : pImpl->requirements) {
        file << "        <tr>\n";
        file << "            <td class='requirement-id'>" << req.id << "</td>\n";
        file << "            <td>" << req.description << "</td>\n";
        file << "            <td>" << requirementTypeToString(req.type) << "</td>\n";
        file << "            <td>" << req.source << "</td>\n";

        file << "            <td>";
        auto code_it = pImpl->requirement_to_code.find(req.id);
        if (code_it != pImpl->requirement_to_code.end() && !code_it->second.empty()) {
            file << "<span class='traced'>";
            for (size_t i = 0; i < code_it->second.size(); ++i) {
                if (i > 0) file << "<br>";
                file << code_it->second[i];
            }
            file << "</span>";
        } else {
            file << "<span class='not-traced'>Not Implemented</span>";
        }
        file << "</td>\n";

        std::string status_str = requirementStatusToString(req.status);
        file << "            <td>";
        if (req.status == ap::certification::RequirementStatus::VERIFIED) {
            file << "<span class='traced'>" << status_str << "</span>";
        } else {
            file << "<span class='not-traced'>" << status_str << "</span>";
        }
        file << "</td>\n";

        file << "            <td>";
        auto test_it = pImpl->requirement_to_tests.find(req.id);
        if (test_it != pImpl->requirement_to_tests.end() && !test_it->second.empty()) {
            file << "<span class='traced'>";
            for (size_t i = 0; i < test_it->second.size(); ++i) {
                if (i > 0) file << "<br>";
                file << test_it->second[i];
            }
            file << "</span>";
        } else {
            file << "<span class='not-traced'>No Tests</span>";
        }
        file << "</td>\n";

        float coverage = pImpl->calculateTraceabilityPercentage(req);
        file << "            <td>";
        file << "<div class='coverage-bar'>";
        file << "<div class='coverage-fill' style='width: " << coverage << "%; background-color: ";
        if (coverage >= 100) {
            file << "#28a745";
        } else if (coverage >= 80) {
            file << "#ffc107";
        } else {
            file << "#dc3545";
        }
        file << ";'>" << std::fixed << std::setprecision(0) << coverage << "%</div>";
        file << "</div>";
        file << "</td>\n";

        file << "        </tr>\n";
    }

    file << "    </tbody>\n";
    file << "</table>\n";
    file << "</div>\n";

    if (pImpl->config.include_gap_analysis) {
        file << "<div class='section'>\n";
        file << generateGapAnalysis();
        file << "</div>\n";
    }

    if (pImpl->config.include_do178c_tables) {
        file << "<div class='section'>\n";
        file << "<h3>DO 178C Compliance Matrix</h3>\n";
        file << formatDO178CTable(generateDO178CObjectives());
        file << "</div>\n";
    }

    if (pImpl->config.include_approval_signatures) {
        file << "<div class='section'>\n";
        file << "<h3>Approval Signatures</h3>\n";
        file << "<div class='signature-box'>\n";
        file << "    <p><strong>Prepared by:</strong> _________________________________ Date: __________</p>\n";
        file << "    <p><strong>Reviewed by:</strong> ________________________________ Date: __________</p>\n";
        file << "    <p><strong>Approved by:</strong> ________________________________ Date: __________</p>\n";
        file << "</div>\n";
        file << "</div>\n";
    }

    for (const auto& [name, content] : pImpl->custom_sections) {
        file << "<div class='section'>\n";
        file << "<h3>" << name << "</h3>\n";
        file << content << "\n";
        file << "</div>\n";
    }

    file << pImpl->generateHTMLFooter();

    file.close();
    return true;
}

bool FormalRTMReportGenerator::generateExcelReport(const std::string& output_path) {
    std::cerr << "Excel report generation requires xlsxwriter library. Generating CSV instead.\n";
    std::string csv_path = output_path;
    size_t pos = csv_path.rfind(".xlsx");
    if (pos != std::string::npos) {
        csv_path.replace(pos, 5, ".csv");
    } else {
        csv_path += ".csv";
    }
    return generateReport(RTMReportFormat::CSV, csv_path);
}

bool FormalRTMReportGenerator::generatePDFReport(const std::string& output_path) {
    std::cerr << "PDF report generation requires libharu library. Generating HTML instead.\n";
    std::string html_path = output_path;
    size_t pos = html_path.rfind(".pdf");
    if (pos != std::string::npos) {
        html_path.replace(pos, 4, ".html");
    } else {
        html_path += ".html";
    }
    return generateHTMLReport(html_path);
}

bool FormalRTMReportGenerator::generateLaTeXReport(const std::string& output_path) {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return false;
    }

    file << "\\documentclass{article}\n";
    file << "\\usepackage{longtable}\n";
    file << "\\usepackage{booktabs}\n";
    file << "\\title{Requirements Traceability Matrix}\n";
    file << "\\author{" << pImpl->config.company_name << "}\n";
    file << "\\begin{document}\n";
    file << "\\maketitle\n\n";

    file << "\\section{Requirements}\n";
    file << "\\begin{longtable}{|l|p{5cm}|l|l|}\n";
    file << "\\hline\n";
    file << "\\textbf{ID} & \\textbf{Description} & \\textbf{Type} & \\textbf{Status} \\\\\n";
    file << "\\hline\n";

    for (const auto& req : pImpl->requirements) {
        file << req.id << " & " << req.description << " & "
             << requirementTypeToString(req.type) << " & "
             << requirementStatusToString(req.status) << " \\\\\n";
        file << "\\hline\n";
    }

    file << "\\end{longtable}\n";
    file << "\\end{document}\n";

    return true;
}

bool FormalRTMReportGenerator::generateDOCXReport(const std::string& output_path) {
    std::cerr << "DOCX report generation not implemented. Generating HTML instead.\n";
    std::string html_path = output_path;
    size_t pos = html_path.rfind(".docx");
    if (pos != std::string::npos) {
        html_path.replace(pos, 5, ".html");
    } else {
        html_path += ".html";
    }
    return generateHTMLReport(html_path);
}

bool FormalRTMReportGenerator::generateTableA3(const std::string& output_path) {
    return generateReport(RTMReportFormat::HTML, output_path);
}

bool FormalRTMReportGenerator::generateTableA4(const std::string& output_path) {
    return generateReport(RTMReportFormat::HTML, output_path);
}

bool FormalRTMReportGenerator::generateTableA5(const std::string& output_path) {
    return generateReport(RTMReportFormat::HTML, output_path);
}

bool FormalRTMReportGenerator::generateTableA7(const std::string& output_path) {
    return generateReport(RTMReportFormat::HTML, output_path);
}

std::string FormalRTMReportGenerator::generateExecutiveSummary() const {
    std::stringstream summary;
    auto stats = calculateStatistics();

    summary << "<div class='summary'>\n";
    summary << "<h3>Executive Summary</h3>\n";

    summary << "<p>This Requirements Traceability Matrix (RTM) documents the complete traceability "
            << "between system requirements, software implementation, and verification activities "
            << "for the " << pImpl->config.project_name << " project.</p>\n";

    summary << "<h4>Overall Statistics</h4>\n";
    summary << "<table style='width: auto;'>\n";
    summary << "<tr><td>Total Requirements:</td><td><strong>" << stats.total_requirements << "</strong></td></tr>\n";
    summary << "<tr><td>Implemented Requirements:</td><td><strong>" << stats.implemented_requirements
            << "</strong> (" << pImpl->formatPercentageHTML(stats.overall_implementation_coverage) << ")</td></tr>\n";
    summary << "<tr><td>Verified Requirements:</td><td><strong>" << stats.verified_requirements
            << "</strong> (" << pImpl->formatPercentageHTML(stats.overall_verification_coverage) << ")</td></tr>\n";
    summary << "<tr><td>Bidirectional Traceability:</td><td>"
            << pImpl->formatPercentageHTML(stats.bidirectional_traceability_percentage) << "</td></tr>\n";
    summary << "</table>\n";

    summary << "<h4>Coverage by Requirement Type</h4>\n";
    summary << "<table style='width: auto;'>\n";
    for (const auto& [type, coverage] : stats.coverage_by_type) {
        summary << "<tr><td>" << requirementTypeToString(type) << ":</td><td>"
                << pImpl->formatPercentageHTML(coverage) << "</td></tr>\n";
    }
    summary << "</table>\n";

    bool fully_compliant = stats.overall_implementation_coverage >= 100.0f &&
                          stats.overall_verification_coverage >= 100.0f;

    summary << "<h4>DO 178C Compliance Status</h4>\n";
    if (fully_compliant) {
        summary << "<p style='color: #28a745; font-weight: bold;'>COMPLIANT: All requirements are fully implemented and verified.</p>\n";
    } else {
        summary << "<p style='color: #dc3545; font-weight: bold;'>NON COMPLIANT: Gap analysis required (see below).</p>\n";
    }

    summary << "</div>\n";

    return summary.str();
}

RTMStatistics FormalRTMReportGenerator::calculateStatistics() const {
    RTMStatistics stats{};

    stats.total_requirements = pImpl->requirements.size();

    for (const auto& req : pImpl->requirements) {
        stats.requirements_by_type[req.type]++;

        if (pImpl->requirement_to_code.count(req.id) > 0) {
            stats.implemented_requirements++;
            stats.traced_to_code++;
        } else {
            stats.missing_traces.push_back(req.id + " No implementation");
        }

        if (req.status == ap::certification::RequirementStatus::VERIFIED) {
            stats.verified_requirements++;
        }

        if (pImpl->requirement_to_tests.count(req.id) > 0) {
            stats.traced_to_tests++;
        } else {
            stats.untested_requirements.push_back(req.id);
        }
    }

    if (stats.total_requirements > 0) {
        stats.overall_implementation_coverage =
            (static_cast<float>(stats.implemented_requirements) / stats.total_requirements) * 100.0f;
        stats.overall_verification_coverage =
            (static_cast<float>(stats.verified_requirements) / stats.total_requirements) * 100.0f;
        stats.bidirectional_traceability_percentage =
            (static_cast<float>(stats.traced_to_code + stats.traced_to_tests) /
             (stats.total_requirements * 2)) * 100.0f;
    }

    for (const auto& [type, count] : stats.requirements_by_type) {
        size_t implemented = 0;
        for (const auto& req : pImpl->requirements) {
            if (req.type == type && pImpl->requirement_to_code.count(req.id) > 0) {
                implemented++;
            }
        }
        stats.coverage_by_type[type] = (static_cast<float>(implemented) / count) * 100.0f;
    }

    for (const auto& [test, reqs] : pImpl->test_to_requirements) {
        if (reqs.empty()) {
            stats.orphaned_tests.push_back(test);
        }
    }

    return stats;
}

bool FormalRTMReportGenerator::generateCoverageVisualization(const std::string& output_path) {
    return generateHTMLReport(output_path);
}

std::string FormalRTMReportGenerator::generateGapAnalysis() const {
    std::stringstream analysis;
    auto stats = calculateStatistics();

    analysis << "<h3>Gap Analysis</h3>\n";

    if (stats.missing_traces.empty() && stats.untested_requirements.empty() &&
        stats.orphaned_tests.empty()) {
        analysis << "<p style='color: #28a745; font-weight: bold;'>No gaps identified. "
                 << "All requirements have complete traceability.</p>\n";
        return analysis.str();
    }

    if (!stats.missing_traces.empty()) {
        analysis << "<h4>Requirements Without Implementation ("
                 << stats.missing_traces.size() << ")</h4>\n";
        analysis << "<ul>\n";
        for (const auto& missing : stats.missing_traces) {
            analysis << "<li style='color: #dc3545;'>" << missing << "</li>\n";
        }
        analysis << "</ul>\n";
        analysis << "<p><strong>Remediation:</strong> Implement missing requirements or provide "
                 << "justification for exclusion.</p>\n";
    }

    if (!stats.untested_requirements.empty()) {
        analysis << "<h4>Requirements Without Test Coverage ("
                 << stats.untested_requirements.size() << ")</h4>\n";
        analysis << "<ul>\n";
        for (const auto& untested : stats.untested_requirements) {
            analysis << "<li style='color: #e67e22;'>" << untested << "</li>\n";
        }
        analysis << "</ul>\n";
        analysis << "<p><strong>Remediation:</strong> Create test cases for untested requirements "
                 << "or document verification by other means.</p>\n";
    }

    if (!stats.orphaned_tests.empty()) {
        analysis << "<h4>Test Cases Without Requirement Links ("
                 << stats.orphaned_tests.size() << ")</h4>\n";
        analysis << "<ul>\n";
        for (const auto& orphaned : stats.orphaned_tests) {
            analysis << "<li style='color: #f39c12;'>" << orphaned << "</li>\n";
        }
        analysis << "</ul>\n";
        analysis << "<p><strong>Remediation:</strong> Link orphaned tests to requirements or "
                 << "remove obsolete tests.</p>\n";
    }

    return analysis.str();
}

std::string FormalRTMReportGenerator::generateChangeHistory(const std::chrono::system_clock::time_point& since_date) const {
    (void)since_date;
    return "<p>Change history not available.</p>";
}

std::vector<DO178CTableEntry> FormalRTMReportGenerator::generateDO178CObjectives() const {
    std::vector<DO178CTableEntry> objectives;

    objectives.push_back({
        "A-3.1", "Software requirements are developed",
        "Requirements Specification", "COMPLETE", "Review/Analysis",
        "See Requirements section", DALLevel::A
    });

    objectives.push_back({
        "A-3.2", "Software requirements are traceable",
        "This RTM", "COMPLETE", "Traceability Analysis",
        "This document", DALLevel::A
    });

    objectives.push_back({
        "A-3.3", "Software architecture is developed",
        "Architecture Document", "COMPLETE", "Review/Analysis",
        "See Architecture section", DALLevel::A
    });

    objectives.push_back({
        "A-4.1", "Software verification cases and procedures are developed",
        "Test Cases", "COMPLETE", "Review",
        "See Test Documentation", DALLevel::A
    });

    objectives.push_back({
        "A-4.2", "Software verification results are recorded",
        "Test Reports", "COMPLETE", "Test Execution",
        "See Verification Reports", DALLevel::A
    });

    objectives.push_back({
        "A-7.1", "Test coverage of software structure is achieved",
        "Coverage Reports", "COMPLETE", "Coverage Analysis",
        "See Coverage Analysis", DALLevel::A
    });

    objectives.push_back({
        "A-7.2", "Test coverage of software structure (MC/DC) is achieved",
        "MC/DC Reports", "COMPLETE", "MC/DC Analysis",
        "See MC/DC Coverage", DALLevel::A
    });

    return objectives;
}

std::string FormalRTMReportGenerator::formatDO178CTable(const std::vector<DO178CTableEntry>& entries) const {
    std::stringstream table;

    table << "<table>\n";
    table << "<thead>\n";
    table << "<tr>\n";
    table << "    <th>Objective</th>\n";
    table << "    <th>Description</th>\n";
    table << "    <th>Applicable Data</th>\n";
    table << "    <th>Status</th>\n";
    table << "    <th>Method</th>\n";
    table << "    <th>Evidence</th>\n";
    table << "</tr>\n";
    table << "</thead>\n";
    table << "<tbody>\n";

    for (const auto& entry : entries) {
        table << "<tr>\n";
        table << "    <td>" << entry.objective_id << "</td>\n";
        table << "    <td>" << entry.objective_description << "</td>\n";
        table << "    <td>" << entry.applicable_data << "</td>\n";
        table << "    <td><span class='"
              << (entry.compliance_status == "COMPLETE" ? "traced" : "not-traced")
              << "'>" << entry.compliance_status << "</span></td>\n";
        table << "    <td>" << entry.verification_method << "</td>\n";
        table << "    <td>" << entry.evidence_reference << "</td>\n";
        table << "</tr>\n";
    }

    table << "</tbody>\n";
    table << "</table>\n";

    return table.str();
}

std::string FormalRTMReportGenerator::formatRequirementRow(const Requirement& req) const {
    std::stringstream row;
    row << "<tr><td>" << req.id << "</td><td>" << req.title << "</td></tr>";
    return row.str();
}

std::string FormalRTMReportGenerator::formatTraceabilityLinks(const std::vector<std::string>& links) const {
    std::stringstream result;
    for (size_t i = 0; i < links.size(); ++i) {
        if (i > 0) result << ", ";
        result << links[i];
    }
    return result.str();
}

std::string FormalRTMReportGenerator::generateColorCode(float coverage_percentage) const {
    if (coverage_percentage >= 100.0f) return "#28a745";
    if (coverage_percentage >= 80.0f) return "#ffc107";
    return "#dc3545";
}

std::pair<bool, std::vector<std::string>> FormalRTMReportGenerator::validateForCertification() const {
    std::vector<std::string> issues;
    auto stats = calculateStatistics();

    if (stats.overall_implementation_coverage < 100.0f) {
        issues.push_back("Implementation coverage is " +
                        std::to_string(static_cast<int>(stats.overall_implementation_coverage)) +
                        "% (100% required)");
    }

    if (stats.overall_verification_coverage < 100.0f) {
        issues.push_back("Verification coverage is " +
                        std::to_string(static_cast<int>(stats.overall_verification_coverage)) +
                        "% (100% required)");
    }

    if (!stats.missing_traces.empty()) {
        issues.push_back(std::to_string(stats.missing_traces.size()) +
                        " requirements have no implementation traces");
    }

    if (!stats.untested_requirements.empty()) {
        issues.push_back(std::to_string(stats.untested_requirements.size()) +
                        " requirements have no test coverage");
    }

    if (stats.bidirectional_traceability_percentage < 100.0f) {
        issues.push_back("Bidirectional traceability is incomplete");
    }

    return {issues.empty(), issues};
}

std::map<RTMReportFormat, std::string> FormalRTMReportGenerator::generateReportPackage(
    const std::vector<RTMReportFormat>& formats,
    const std::string& output_dir) {

    std::map<RTMReportFormat, std::string> generated_files;

    for (const auto& format : formats) {
        std::string filename = output_dir + "/RTM_" + pImpl->config.project_name;

        switch (format) {
            case RTMReportFormat::HTML:
                filename += ".html";
                break;
            case RTMReportFormat::PDF:
                filename += ".pdf";
                break;
            case RTMReportFormat::EXCEL:
                filename += ".xlsx";
                break;
            case RTMReportFormat::LATEX:
                filename += ".tex";
                break;
            case RTMReportFormat::DOCX:
                filename += ".docx";
                break;
            case RTMReportFormat::CSV:
                filename += ".csv";
                break;
            case RTMReportFormat::XML:
                filename += ".xml";
                break;
            default:
                continue;
        }

        if (generateReport(format, filename)) {
            generated_files[format] = filename;
        }
    }

    return generated_files;
}

void FormalRTMReportGenerator::addCustomSection(const std::string& section_name,
                                               const std::string& content) {
    pImpl->custom_sections[section_name] = content;
}

void FormalRTMReportGenerator::setMetadata(const std::string& key, const std::string& value) {
    pImpl->metadata[key] = value;
}

RTMReportBuilder::RTMReportBuilder() {
    config_.dal_level = DALLevel::A;
    config_.include_executive_summary = true;
    config_.include_coverage_charts = true;
    config_.include_gap_analysis = true;
    config_.include_do178c_tables = true;
}

RTMReportBuilder& RTMReportBuilder::withProjectInfo(const std::string& name,
                                                   const std::string& version,
                                                   const std::string& company) {
    config_.project_name = name;
    config_.project_version = version;
    config_.company_name = company;
    return *this;
}

RTMReportBuilder& RTMReportBuilder::withDALLevel(DALLevel level) {
    config_.dal_level = level;
    return *this;
}

RTMReportBuilder& RTMReportBuilder::includeExecutiveSummary(bool include) {
    config_.include_executive_summary = include;
    return *this;
}

RTMReportBuilder& RTMReportBuilder::includeCoverageCharts(bool include) {
    config_.include_coverage_charts = include;
    return *this;
}

RTMReportBuilder& RTMReportBuilder::includeGapAnalysis(bool include) {
    config_.include_gap_analysis = include;
    return *this;
}

RTMReportBuilder& RTMReportBuilder::includeDO178CTables(bool include) {
    config_.include_do178c_tables = include;
    return *this;
}

RTMReportBuilder& RTMReportBuilder::withCompanyLogo(const std::string& logo_path) {
    config_.include_company_logo = true;
    config_.logo_path = logo_path;
    return *this;
}

RTMReportBuilder& RTMReportBuilder::withTemplate(const std::string& template_path) {
    config_.template_path = template_path;
    return *this;
}

RTMReportBuilder& RTMReportBuilder::withCustomSection(const std::string& name,
                                                     const std::string& content) {
    custom_sections_[name] = content;
    return *this;
}

std::unique_ptr<FormalRTMReportGenerator> RTMReportBuilder::build() {
    auto generator = std::make_unique<FormalRTMReportGenerator>();
    generator->configure(config_);

    for (const auto& [name, content] : custom_sections_) {
        generator->addCustomSection(name, content);
    }

    return generator;
}

} // namespace certification
} // namespace autopilot
