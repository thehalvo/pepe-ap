#include "requirements_traceability_matrix.h"
#include <iostream>
#include <sstream>
#include <fstream>
#include <filesystem>
#include <regex>
#include <algorithm>
#include <iomanip>
#include <ctime>

namespace ap {
namespace certification {

namespace fs = std::filesystem;

RequirementsTraceabilityMatrix::RequirementsTraceabilityMatrix()
    : last_update_(std::chrono::system_clock::now()) {
}

void RequirementsTraceabilityMatrix::configure(size_t estimated_requirements, size_t estimated_code_files) {
    (void)estimated_requirements;
    (void)estimated_code_files;
}

size_t RequirementsTraceabilityMatrix::scanCodeFile(const std::string& file_path) {
    parseCodeFile(file_path);
    return 0;
}

size_t RequirementsTraceabilityMatrix::scanTestFile(const std::string& file_path) {
    parseCodeFile(file_path);
    return 0;
}

RTMCoverageStatistics RequirementsTraceabilityMatrix::generateStatistics() const {
    return calculateCoverageStatistics();
}

RequirementsTraceabilityMatrix::~RequirementsTraceabilityMatrix() = default;

StatusCode RequirementsTraceabilityMatrix::initialize(
    const std::string& project_name, 
    const std::string& certification_basis) {
    
    project_name_ = project_name;
    certification_basis_ = certification_basis;
    last_update_ = std::chrono::system_clock::now();
    
    std::cout << "RTM initialized for project: " << project_name_ 
              << " with certification basis: " << certification_basis_ << std::endl;
    
    return StatusCode::SUCCESS;
}

StatusCode RequirementsTraceabilityMatrix::importRequirementsFromJSON(
    const std::string& json_file) {
    
    std::ifstream file(json_file);
    if (!file.is_open()) {
        return StatusCode::FILE_NOT_FOUND;
    }
    
    Json::Value root;
    Json::Reader reader;
    
    std::string content((std::istreambuf_iterator<char>(file)),
                         std::istreambuf_iterator<char>());
    if (!reader.parse(content, root, true)) {
        return StatusCode::INVALID_ARGUMENT;
    }
    
    const Json::Value& requirements_array = root["requirements"];
    for (size_t i = 0; i < requirements_array.size(); ++i) {
        const Json::Value& req_json = requirements_array[static_cast<int>(i)];
        RequirementRecord req;
        req.id = req_json["id"].asString();
        req.title = req_json["title"].asString();
        req.description = req_json["description"].asString();
        req.type = static_cast<RequirementType>(req_json["type"].asInt());
        req.dal = static_cast<DesignAssuranceLevel>(req_json["dal"].asInt());
        req.status = static_cast<RequirementStatus>(req_json["status"].asInt());
        req.rationale = req_json["rationale"].asString();
        req.source = req_json["source"].asString();
        req.version = req_json["version"].asString();
        req.is_mandatory = req_json["is_mandatory"].asBool();
        req.affects_safety = req_json["affects_safety"].asBool();

        const Json::Value& parents_array = req_json["parent_requirements"];
        for (size_t j = 0; j < parents_array.size(); ++j) {
            req.parent_requirements.insert(parents_array[static_cast<int>(j)].asString());
        }

        const Json::Value& tests_array = req_json["test_cases"];
        for (size_t j = 0; j < tests_array.size(); ++j) {
            req.test_cases.insert(tests_array[static_cast<int>(j)].asString());
        }

        requirements_[req.id] = req;
    }
    
    last_update_ = std::chrono::system_clock::now();
    return StatusCode::SUCCESS;
}

StatusCode RequirementsTraceabilityMatrix::addRequirement(
    const RequirementRecord& requirement) {
    
    if (!validateRequirementId(requirement.id)) {
        return StatusCode::INVALID_ARGUMENT;
    }
    
    requirements_[requirement.id] = requirement;
    last_update_ = std::chrono::system_clock::now();
    
    return StatusCode::SUCCESS;
}

StatusCode RequirementsTraceabilityMatrix::updateRequirement(
    const std::string& req_id, 
    const RequirementRecord& updated) {
    
    auto it = requirements_.find(req_id);
    if (it == requirements_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    it->second = updated;
    it->second.modified = std::chrono::system_clock::now();
    last_update_ = std::chrono::system_clock::now();
    
    return StatusCode::SUCCESS;
}

StatusCode RequirementsTraceabilityMatrix::linkRequirementToCode(
    const std::string& req_id, 
    const std::string& file_path, 
    int line_number) {
    
    auto it = requirements_.find(req_id);
    if (it == requirements_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    std::stringstream location;
    location << file_path << ":" << line_number;
    
    it->second.implementing_components.insert(file_path);
    it->second.implementation_files[file_path] = location.str();
    
    // Update reverse mapping
    code_to_requirements_[file_path].insert(req_id);
    
    // Create traceability link
    TraceabilityLink link;
    link.source_id = req_id;
    link.source_type = "requirement";
    link.target_id = location.str();
    link.target_type = "code";
    link.link_type = "implements";
    link.bidirectional = true;
    link.created = std::chrono::system_clock::now();
    traceability_links_.push_back(link);
    
    last_update_ = std::chrono::system_clock::now();
    return StatusCode::SUCCESS;
}

StatusCode RequirementsTraceabilityMatrix::linkRequirementToTest(
    const std::string& req_id, 
    const std::string& test_id) {
    
    auto it = requirements_.find(req_id);
    if (it == requirements_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    it->second.test_cases.insert(test_id);
    test_to_requirements_[test_id].insert(req_id);
    
    // Create traceability link
    TraceabilityLink link;
    link.source_id = req_id;
    link.source_type = "requirement";
    link.target_id = test_id;
    link.target_type = "test";
    link.link_type = "verified_by";
    link.bidirectional = true;
    link.created = std::chrono::system_clock::now();
    traceability_links_.push_back(link);
    
    last_update_ = std::chrono::system_clock::now();
    return StatusCode::SUCCESS;
}

size_t RequirementsTraceabilityMatrix::scanCodebaseForTraces(
    const std::string& root_path) {
    
    size_t traces_found = 0;
    
    // Common requirement trace patterns
    std::regex trace_pattern(R"((?:@requirement|REQ\[|AP_REQUIREMENT_TRACE:|//\s*REQ:)\s*([A-Z0-9\-_]+))");
    
    for (const auto& entry : fs::recursive_directory_iterator(root_path)) {
        if (entry.is_regular_file()) {
            const auto& path = entry.path();
            
            // Only process source files
            if (path.extension() == ".cpp" || path.extension() == ".h" ||
                path.extension() == ".cc" || path.extension() == ".hpp") {
                
                std::ifstream file(path);
                std::string line;
                int line_number = 0;
                
                while (std::getline(file, line)) {
                    line_number++;
                    
                    std::smatch match;
                    if (std::regex_search(line, match, trace_pattern)) {
                        std::string req_id = match[1].str();
                        
                        // Link requirement to code location
                        if (linkRequirementToCode(req_id, path.string(), line_number) 
                            == StatusCode::SUCCESS) {
                            traces_found++;
                        }
                    }
                }
            }
        }
    }
    
    return traces_found;
}

std::vector<std::string> RequirementsTraceabilityMatrix::findUntracedRequirements() const {
    std::vector<std::string> untraced;
    
    for (const auto& [req_id, req] : requirements_) {
        if (req.implementing_components.empty() && req.test_cases.empty()) {
            untraced.push_back(req_id);
        }
    }
    
    return untraced;
}

std::vector<std::string> RequirementsTraceabilityMatrix::findOrphanedCode() const {
    std::vector<std::string> orphaned;
    
    for (const auto& [file_path, req_ids] : code_to_requirements_) {
        if (req_ids.empty()) {
            orphaned.push_back(file_path);
        }
    }
    
    return orphaned;
}

std::vector<std::string> RequirementsTraceabilityMatrix::findMissingTests() const {
    std::vector<std::string> missing_tests;
    
    for (const auto& [req_id, req] : requirements_) {
        // Check if requirement needs testing based on DAL and verification methods
        bool needs_testing = false;
        for (const auto& method : req.verification_methods) {
            if (method == VerificationMethod::TEST) {
                needs_testing = true;
                break;
            }
        }
        
        if (needs_testing && req.test_cases.empty()) {
            missing_tests.push_back(req_id);
        }
    }
    
    return missing_tests;
}

RTMCoverageStatistics RequirementsTraceabilityMatrix::calculateCoverageStatistics() const {
    RTMCoverageStatistics stats{};
    
    stats.total_requirements = requirements_.size();
    
    for (const auto& [req_id, req] : requirements_) {
        // Count by status
        if (req.status == RequirementStatus::IMPLEMENTED ||
            req.status == RequirementStatus::VERIFIED) {
            stats.implemented_requirements++;
        }
        
        if (req.status == RequirementStatus::VERIFIED) {
            stats.verified_requirements++;
        }
        
        // Count untraced
        if (req.implementing_components.empty()) {
            stats.untraced_requirements++;
        }
        
        // Count by type
        stats.requirements_by_type[req.type]++;
        stats.requirements_by_status[req.status]++;
        stats.requirements_by_dal[req.dal]++;
        
        // Count mandatory and safety
        if (req.is_mandatory) {
            stats.mandatory_requirements++;
            if (req.status == RequirementStatus::VERIFIED) {
                stats.mandatory_verified++;
            }
        }
        
        if (req.affects_safety) {
            stats.safety_requirements++;
            if (req.status == RequirementStatus::VERIFIED) {
                stats.safety_verified++;
            }
        }
    }
    
    // Calculate percentages
    if (stats.total_requirements > 0) {
        stats.implementation_coverage = 
            (static_cast<double>(stats.implemented_requirements) / stats.total_requirements) * 100.0;
        stats.verification_coverage = 
            (static_cast<double>(stats.verified_requirements) / stats.total_requirements) * 100.0;
    }
    
    // Count orphaned implementations
    for (const auto& [file_path, req_ids] : code_to_requirements_) {
        if (req_ids.empty()) {
            stats.orphaned_implementations++;
        }
    }
    
    return stats;
}

std::vector<std::string> RequirementsTraceabilityMatrix::checkDO178CCompliance() const {
    std::vector<std::string> issues;
    
    // Check for untraced high-level requirements
    auto untraced = findUntracedRequirements();
    if (!untraced.empty()) {
        issues.push_back("DO-178C Section 5.0: Found " + std::to_string(untraced.size()) + 
                        " untraced requirements");
    }
    
    // Check for missing bidirectional traces
    size_t missing_bidirectional = 0;
    for (const auto& [req_id, req] : requirements_) {
        bool has_forward_trace = !req.implementing_components.empty() || !req.test_cases.empty();
        bool has_backward_trace = false;
        
        // Check if implementation traces back
        for (const auto& file : req.implementing_components) {
            if (code_to_requirements_.find(file) != code_to_requirements_.end()) {
                has_backward_trace = true;
                break;
            }
        }
        
        if (has_forward_trace && !has_backward_trace) {
            missing_bidirectional++;
        }
    }
    
    if (missing_bidirectional > 0) {
        issues.push_back("DO-178C Section 5.5: Missing bidirectional traceability for " +
                        std::to_string(missing_bidirectional) + " requirements");
    }
    
    // Check DAL A/B requirements have MC/DC coverage
    for (const auto& [req_id, req] : requirements_) {
        if (req.dal == DesignAssuranceLevel::DAL_A ||
            req.dal == DesignAssuranceLevel::DAL_B) {
            
            bool has_coverage_evidence = false;
            for (const auto& evidence : req.verification_evidence) {
                if (evidence.find("coverage") != std::string::npos ||
                    evidence.find("mcdc") != std::string::npos) {
                    has_coverage_evidence = true;
                    break;
                }
            }
            
            if (!has_coverage_evidence && req.status == RequirementStatus::IMPLEMENTED) {
                issues.push_back("DO-178C Table A-7: Requirement " + req_id + 
                                " (DAL " + std::to_string(static_cast<int>(req.dal)) + 
                                ") lacks structural coverage evidence");
            }
        }
    }
    
    // Check for derived requirements documentation
    size_t underived_documented = 0;
    for (const auto& [req_id, req] : requirements_) {
        if (req.type == RequirementType::DERIVED && req.rationale.empty()) {
            underived_documented++;
        }
    }
    
    if (underived_documented > 0) {
        issues.push_back("DO-178C Section 5.1.2: " + std::to_string(underived_documented) +
                        " derived requirements lack rationale documentation");
    }
    
    // Check mandatory requirements
    auto stats = calculateCoverageStatistics();
    if (stats.mandatory_requirements > stats.mandatory_verified) {
        issues.push_back("Mandatory requirements not fully verified: " +
                        std::to_string(stats.mandatory_verified) + "/" +
                        std::to_string(stats.mandatory_requirements));
    }
    
    return issues;
}

bool RequirementsTraceabilityMatrix::generateRTMReport(
    const std::string& output_file, 
    const std::string& format) {
    
    try {
        std::string report_content;
        
        if (format == "HTML") {
            report_content = generateHTMLReport();
        } else if (format == "MARKDOWN") {
            report_content = generateMarkdownReport();
        } else if (format == "JSON") {
            report_content = generateJSONReport();
        } else {
            return false;
        }
        
        std::ofstream file(output_file);
        if (!file.is_open()) {
            return false;
        }
        
        file << report_content;
        file.close();
        
        return true;
    } catch (const std::exception& e) {
        std::cerr << "Error generating RTM report: " << e.what() << std::endl;
        return false;
    }
}

std::string RequirementsTraceabilityMatrix::generateHTMLReport() const {
    std::stringstream html;
    
    // HTML header
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Requirements Traceability Matrix - " << project_name_ << "</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << "h1, h2, h3 { color: #333; }\n";
    html << "table { border-collapse: collapse; width: 100%; margin: 20px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #f2f2f2; }\n";
    html << "tr:nth-child(even) { background-color: #f9f9f9; }\n";
    html << ".verified { background-color: #d4edda; }\n";
    html << ".implemented { background-color: #fff3cd; }\n";
    html << ".not-implemented { background-color: #f8d7da; }\n";
    html << ".stats { display: flex; flex-wrap: wrap; margin: 20px 0; }\n";
    html << ".stat-box { border: 1px solid #ddd; padding: 15px; margin: 10px; flex: 1; min-width: 200px; }\n";
    html << "</style>\n</head>\n<body>\n";
    
    // Header
    html << "<h1>Requirements Traceability Matrix</h1>\n";
    html << "<p><strong>Project:</strong> " << project_name_ << "</p>\n";
    html << "<p><strong>Certification Basis:</strong> " << certification_basis_ << "</p>\n";
    auto last_update_time_t = std::chrono::system_clock::to_time_t(last_update_);
    html << "<p><strong>Generated:</strong> " << std::put_time(std::localtime(&last_update_time_t), "%Y-%m-%d %H:%M:%S") << "</p>\n";
    
    // Coverage statistics
    auto stats = calculateCoverageStatistics();
    html << "<h2>Coverage Statistics</h2>\n";
    html << "<div class='stats'>\n";
    html << "<div class='stat-box'><h3>Total Requirements</h3><p>" << stats.total_requirements << "</p></div>\n";
    html << "<div class='stat-box'><h3>Implementation Coverage</h3><p>" 
         << std::fixed << std::setprecision(1) << stats.implementation_coverage << "%</p></div>\n";
    html << "<div class='stat-box'><h3>Verification Coverage</h3><p>" 
         << std::fixed << std::setprecision(1) << stats.verification_coverage << "%</p></div>\n";
    html << "<div class='stat-box'><h3>Untraced Requirements</h3><p>" << stats.untraced_requirements << "</p></div>\n";
    html << "</div>\n";
    
    // Requirements table
    html << "<h2>Requirements Traceability</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Requirement ID</th><th>Title</th><th>Type</th><th>DAL</th>";
    html << "<th>Status</th><th>Implementation</th><th>Tests</th><th>Evidence</th></tr>\n";
    
    for (const auto& [req_id, req] : requirements_) {
        std::string status_class;
        if (req.status == RequirementStatus::VERIFIED) {
            status_class = "verified";
        } else if (req.status == RequirementStatus::IMPLEMENTED) {
            status_class = "implemented";
        } else if (req.status == RequirementStatus::NOT_IMPLEMENTED) {
            status_class = "not-implemented";
        }
        
        html << "<tr class='" << status_class << "'>\n";
        html << "<td>" << req.id << "</td>\n";
        html << "<td>" << req.title << "</td>\n";
        html << "<td>" << formatRequirementType(req.type) << "</td>\n";
        html << "<td>DAL " << static_cast<char>('A' + static_cast<int>(req.dal)) << "</td>\n";
        html << "<td>" << formatRequirementStatus(req.status) << "</td>\n";
        
        // Implementation files
        html << "<td>";
        for (const auto& [file, location] : req.implementation_files) {
            html << location << "<br>";
        }
        html << "</td>\n";
        
        // Test cases
        html << "<td>";
        for (const auto& test : req.test_cases) {
            html << test << "<br>";
        }
        html << "</td>\n";
        
        // Verification evidence
        html << "<td>";
        for (const auto& evidence : req.verification_evidence) {
            html << evidence << "<br>";
        }
        html << "</td>\n";
        
        html << "</tr>\n";
    }
    
    html << "</table>\n";
    
    // Compliance issues
    auto issues = checkDO178CCompliance();
    if (!issues.empty()) {
        html << "<h2>DO-178C Compliance Issues</h2>\n";
        html << "<ul>\n";
        for (const auto& issue : issues) {
            html << "<li>" << issue << "</li>\n";
        }
        html << "</ul>\n";
    }
    
    html << "</body>\n</html>\n";
    
    return html.str();
}

std::string RequirementsTraceabilityMatrix::formatRequirementType(RequirementType type) const {
    switch (type) {
        case RequirementType::SYSTEM_LEVEL: return "System";
        case RequirementType::SOFTWARE_HIGH_LEVEL: return "SW-HLR";
        case RequirementType::SOFTWARE_LOW_LEVEL: return "SW-LLR";
        case RequirementType::DERIVED: return "Derived";
        case RequirementType::INTERFACE: return "Interface";
        case RequirementType::SAFETY: return "Safety";
        case RequirementType::PERFORMANCE: return "Performance";
        case RequirementType::ENVIRONMENTAL: return "Environmental";
        default: return "Unknown";
    }
}

std::string RequirementsTraceabilityMatrix::formatRequirementStatus(RequirementStatus status) const {
    switch (status) {
        case RequirementStatus::NOT_IMPLEMENTED: return "Not Implemented";
        case RequirementStatus::IN_PROGRESS: return "In Progress";
        case RequirementStatus::IMPLEMENTED: return "Implemented";
        case RequirementStatus::VERIFIED: return "Verified";
        case RequirementStatus::DEFERRED: return "Deferred";
        case RequirementStatus::DELETED: return "Deleted";
        default: return "Unknown";
    }
}

bool RequirementsTraceabilityMatrix::validateRequirementId(const std::string& req_id) const {
    // Basic validation - alphanumeric with dashes and underscores
    std::regex id_pattern("^[A-Z0-9][A-Z0-9_-]*$");
    return std::regex_match(req_id, id_pattern);
}

std::vector<RequirementRecord> RequirementsTraceabilityMatrix::getAllRequirements() const {
    std::vector<RequirementRecord> result;
    result.reserve(requirements_.size());
    for (const auto& [id, req] : requirements_) {
        result.push_back(req);
    }
    return result;
}

std::vector<std::string> RequirementsTraceabilityMatrix::getImplementingFiles(const std::string& req_id) const {
    std::vector<std::string> result;
    auto it = requirements_.find(req_id);
    if (it != requirements_.end()) {
        for (const auto& [file, line] : it->second.implementation_files) {
            result.push_back(file + ":" + line);
        }
    }
    return result;
}

std::vector<std::string> RequirementsTraceabilityMatrix::getCodeReferences(const std::string& req_id) const {
    return getImplementingFiles(req_id);
}

std::vector<std::string> RequirementsTraceabilityMatrix::getVerifyingTests(const std::string& req_id) const {
    std::vector<std::string> result;
    auto it = requirements_.find(req_id);
    if (it != requirements_.end()) {
        result.assign(it->second.test_cases.begin(), it->second.test_cases.end());
    }
    return result;
}

std::vector<std::string> RequirementsTraceabilityMatrix::getTestReferences(const std::string& req_id) const {
    return getVerifyingTests(req_id);
}

std::vector<RequirementRecord> RequirementsTraceabilityMatrix::getRequirementsByType(RequirementType type) const {
    std::vector<RequirementRecord> result;
    for (const auto& [id, req] : requirements_) {
        if (req.type == type) {
            result.push_back(req);
        }
    }
    return result;
}

std::vector<RequirementRecord> RequirementsTraceabilityMatrix::getRequirementsByStatus(RequirementStatus status) const {
    std::vector<RequirementRecord> result;
    for (const auto& [id, req] : requirements_) {
        if (req.status == status) {
            result.push_back(req);
        }
    }
    return result;
}

std::vector<RequirementRecord> RequirementsTraceabilityMatrix::getRequirementsByDAL(DesignAssuranceLevel dal) const {
    std::vector<RequirementRecord> result;
    for (const auto& [id, req] : requirements_) {
        if (req.dal == dal) {
            result.push_back(req);
        }
    }
    return result;
}

std::vector<RequirementRecord> RequirementsTraceabilityMatrix::getSafetyRequirements() const {
    std::vector<RequirementRecord> result;
    for (const auto& [id, req] : requirements_) {
        if (req.affects_safety || req.type == RequirementType::SAFETY) {
            result.push_back(req);
        }
    }
    return result;
}

std::vector<RequirementRecord> RequirementsTraceabilityMatrix::getMandatoryRequirements() const {
    std::vector<RequirementRecord> result;
    for (const auto& [id, req] : requirements_) {
        if (req.is_mandatory) {
            result.push_back(req);
        }
    }
    return result;
}

std::vector<std::string> RequirementsTraceabilityMatrix::getChildRequirements(const std::string& req_id) const {
    std::vector<std::string> result;
    auto it = requirements_.find(req_id);
    if (it != requirements_.end()) {
        result.assign(it->second.child_requirements.begin(), it->second.child_requirements.end());
    }
    return result;
}

std::vector<std::string> RequirementsTraceabilityMatrix::getParentRequirements(const std::string& req_id) const {
    std::vector<std::string> result;
    auto it = requirements_.find(req_id);
    if (it != requirements_.end()) {
        result.assign(it->second.parent_requirements.begin(), it->second.parent_requirements.end());
    }
    return result;
}

std::optional<RequirementRecord> RequirementsTraceabilityMatrix::getRequirement(const std::string& req_id) const {
    auto it = requirements_.find(req_id);
    if (it != requirements_.end()) {
        return it->second;
    }
    return std::nullopt;
}

// RTMReportGenerator implementation
bool RTMReportGenerator::generateExecutiveSummary(
    const RequirementsTraceabilityMatrix& rtm,
    const std::string& output_file) {
    
    try {
        std::ofstream file(output_file);
        if (!file.is_open()) {
            return false;
        }
        
        auto stats = rtm.calculateCoverageStatistics();
        auto issues = rtm.checkDO178CCompliance();
        
        file << "# Requirements Traceability Matrix - Executive Summary\n\n";
        file << "## Coverage Overview\n\n";
        file << "- **Total Requirements:** " << stats.total_requirements << "\n";
        file << "- **Implementation Coverage:** " 
             << std::fixed << std::setprecision(1) << stats.implementation_coverage << "%\n";
        file << "- **Verification Coverage:** " 
             << std::fixed << std::setprecision(1) << stats.verification_coverage << "%\n";
        file << "- **Mandatory Requirements Verified:** " 
             << stats.mandatory_verified << "/" << stats.mandatory_requirements << "\n";
        file << "- **Safety Requirements Verified:** " 
             << stats.safety_verified << "/" << stats.safety_requirements << "\n\n";
        
        file << "## Requirements by DAL\n\n";
        for (const auto& [dal, count] : stats.requirements_by_dal) {
            file << "- **DAL " << static_cast<char>('A' + static_cast<int>(dal)) 
                 << ":** " << count << " requirements\n";
        }
        
        file << "\n## Compliance Status\n\n";
        if (issues.empty()) {
            file << "✓ All DO-178C traceability requirements satisfied\n";
        } else {
            file << "⚠ Found " << issues.size() << " compliance issues:\n\n";
            for (const auto& issue : issues) {
                file << "- " << issue << "\n";
            }
        }
        
        file << "\n## Key Metrics\n\n";
        file << "- **Untraced Requirements:** " << stats.untraced_requirements << "\n";
        file << "- **Orphaned Implementations:** " << stats.orphaned_implementations << "\n";
        file << "- **Bidirectional Coverage:** " 
             << std::fixed << std::setprecision(1) << stats.bidirectional_coverage << "%\n";
        
        file.close();
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error generating executive summary: " << e.what() << std::endl;
        return false;
    }
}

void RequirementsTraceabilityMatrix::parseCodeFile(const std::string& file_path) {
    std::ifstream file(file_path);
    if (!file.is_open()) {
        return;
    }

    std::string line;
    std::regex req_pattern(R"(@requirement\s*\[([^\]]+)\])");
    std::regex derived_pattern(R"(@derived_from\s*\[([^\]]+)\])");

    size_t line_num = 0;
    while (std::getline(file, line)) {
        ++line_num;
        std::smatch match;

        if (std::regex_search(line, match, req_pattern)) {
            std::string req_id = match[1].str();
            auto it = requirements_.find(req_id);
            if (it != requirements_.end()) {
                it->second.implementation_files[file_path] = std::to_string(line_num);
            }
        }

        if (std::regex_search(line, match, derived_pattern)) {
            std::string parent_id = match[1].str();
            (void)parent_id;
        }
    }
}

std::string RequirementsTraceabilityMatrix::generateMarkdownReport() const {
    std::ostringstream oss;
    auto stats = calculateCoverageStatistics();

    oss << "# Requirements Traceability Matrix Report\n\n";
    oss << "## Summary\n\n";
    oss << "| Metric | Value |\n";
    oss << "|--------|-------|\n";
    oss << "| Total Requirements | " << stats.total_requirements << " |\n";
    oss << "| Implementation Coverage | " << std::fixed << std::setprecision(1)
        << stats.implementation_coverage << "% |\n";
    oss << "| Verification Coverage | " << stats.verification_coverage << "% |\n\n";

    oss << "## Requirements\n\n";
    for (const auto& [req_id, entry] : requirements_) {
        oss << "### " << req_id << "\n\n";
        oss << "**Description:** " << entry.description << "\n\n";
        oss << "**DAL:** " << static_cast<char>('A' + static_cast<int>(entry.dal)) << "\n\n";
        if (!entry.implementation_files.empty()) {
            oss << "**Implementations:**\n";
            for (const auto& [filepath, linenum] : entry.implementation_files) {
                oss << "- " << filepath << ":" << linenum << "\n";
            }
            oss << "\n";
        }
    }

    return oss.str();
}

std::string RequirementsTraceabilityMatrix::generateJSONReport() const {
    std::ostringstream oss;
    auto stats = calculateCoverageStatistics();

    oss << "{\n";
    oss << "  \"summary\": {\n";
    oss << "    \"total_requirements\": " << stats.total_requirements << ",\n";
    oss << "    \"implementation_coverage\": " << std::fixed << std::setprecision(1)
        << stats.implementation_coverage << ",\n";
    oss << "    \"verification_coverage\": " << stats.verification_coverage << "\n";
    oss << "  },\n";
    oss << "  \"requirements\": [\n";

    bool first = true;
    for (const auto& [req_id, entry] : requirements_) {
        if (!first) oss << ",\n";
        first = false;
        oss << "    {\n";
        oss << "      \"id\": \"" << req_id << "\",\n";
        oss << "      \"description\": \"" << entry.description << "\",\n";
        oss << "      \"dal\": \"" << static_cast<char>('A' + static_cast<int>(entry.dal)) << "\",\n";
        oss << "      \"implementations\": " << entry.implementation_files.size() << "\n";
        oss << "    }";
    }

    oss << "\n  ]\n";
    oss << "}\n";

    return oss.str();
}

} // namespace certification
} // namespace ap