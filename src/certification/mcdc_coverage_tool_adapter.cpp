#include "mcdc_coverage_tool_adapter.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <fstream>
#include <sstream>
#include <regex>
#include <filesystem>
#include <cstring>

namespace ap {

// Real-time collector instance
RealTimeCoverageCollector* RealTimeCoverageCollector::instance_ = nullptr;

MCDCCoverageToolAdapter::MCDCCoverageToolAdapter()
    : tool_handle_(nullptr, [](void*){}) {
}

StatusCode MCDCCoverageToolAdapter::initialize(const CoverageToolConfig& config) {
    AP_REQUIREMENT_TRACE("DO-178C-6.4.4.2", "Initialize MC/DC coverage tool integration");
    
    config_ = config;
    instrumentation_data_.clear();
    coverage_points_.clear();
    
    // Validate tool configuration
    if (config.tool_type == CoverageToolConfig::ToolType::CUSTOM && 
        config.tool_path.empty()) {
        AP_LOG_ERROR(Subsystem::CERTIFICATION,
            "Custom tool specified but no tool path provided");
        return StatusCode::ERROR_INVALID_CONFIG;
    }
    
    // Check tool qualification
    if (!validateToolQualification()) {
        AP_LOG_WARNING(Subsystem::CERTIFICATION,
            "Coverage tool not qualified for DO-178C - results require additional verification");
    }
    
    // Create data directories if needed
    if (!config.data_directory.empty()) {
        std::filesystem::create_directories(config.data_directory);
    }
    
    AP_LOG_INFO(Subsystem::CERTIFICATION,
        "MC/DC coverage tool adapter initialized for " + 
        std::to_string(static_cast<int>(config.tool_type)));
    
    return StatusCode::OK;
}

StatusCode MCDCCoverageToolAdapter::startCollection(const std::string& test_id) {
    if (collection_active_) {
        AP_LOG_WARNING(Subsystem::CERTIFICATION,
            "Coverage collection already active");
        return StatusCode::ERROR_ALREADY_EXISTS;
    }
    
    current_test_id_ = test_id;
    collection_active_ = true;
    
    // Tool-specific collection start
    switch (config_.tool_type) {
        case CoverageToolConfig::ToolType::GCOV:
            // Reset gcov counters
            std::system("find . -name '*.gcda' -delete");
            break;
            
        case CoverageToolConfig::ToolType::LLVM_COV:
            // Set LLVM profiling environment
            setenv("LLVM_PROFILE_FILE", 
                   (config_.data_directory + "/" + test_id + ".profraw").c_str(), 1);
            break;
            
        case CoverageToolConfig::ToolType::VECTORCAST:
            // VectorCAST specific initialization
            AP_LOG_INFO(Subsystem::CERTIFICATION,
                "Starting VectorCAST coverage collection for test: " + test_id);
            break;
            
        default:
            break;
    }
    
    return StatusCode::OK;
}

StatusCode MCDCCoverageToolAdapter::stopCollection() {
    if (!collection_active_) {
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    collection_active_ = false;
    
    // Tool-specific collection stop
    switch (config_.tool_type) {
        case CoverageToolConfig::ToolType::GCOV:
            // Flush gcov data
            std::system("gcov -b *.gcda");
            break;
            
        case CoverageToolConfig::ToolType::LLVM_COV:
            // Process LLVM profile data
            unsetenv("LLVM_PROFILE_FILE");
            break;
            
        default:
            break;
    }
    
    return StatusCode::OK;
}

StatusCode MCDCCoverageToolAdapter::parseCoverageData(
    const std::vector<std::string>& coverage_files) {
    
    AP_LOG_INFO(Subsystem::CERTIFICATION,
        "Parsing " + std::to_string(coverage_files.size()) + " coverage files");
    
    for (const auto& file : coverage_files) {
        StatusCode status = StatusCode::OK;
        
        switch (config_.tool_type) {
            case CoverageToolConfig::ToolType::GCOV:
                status = parseGCOVData(file);
                break;
                
            case CoverageToolConfig::ToolType::LLVM_COV:
                status = parseLLVMCovData(file);
                break;
                
            case CoverageToolConfig::ToolType::VECTORCAST:
                status = parseVectorCASTData(file);
                break;
                
            case CoverageToolConfig::ToolType::LDRA:
                status = parseLDRAData(file);
                break;
                
            case CoverageToolConfig::ToolType::CANTATA:
                status = parseCantataData(file);
                break;
                
            default:
                AP_LOG_ERROR(Subsystem::CERTIFICATION,
                    "Unsupported coverage tool type");
                return StatusCode::ERROR_NOT_SUPPORTED;
        }
        
        if (status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::CERTIFICATION,
                "Failed to parse coverage file: " + file);
            return status;
        }
    }
    
    AP_LOG_INFO(Subsystem::CERTIFICATION,
        "Parsed " + std::to_string(total_decisions_found_) + " decisions with " +
        std::to_string(total_conditions_found_) + " conditions");
    
    return StatusCode::OK;
}

StatusCode MCDCCoverageToolAdapter::parseGCOVData(const std::string& gcda_file) {
    std::ifstream file(gcda_file);
    if (!file.is_open()) {
        return StatusCode::ERROR_FILE_NOT_FOUND;
    }
    
    std::string line;
    std::string current_file;
    std::string current_function;
    
    // Regex patterns for gcov output
    std::regex file_pattern(R"(File '(.+)')");
    std::regex function_pattern(R"(Function '(.+)')");
    std::regex branch_pattern(R"(branch\s+(\d+)\s+taken\s+(\d+))");
    std::regex condition_pattern(R"(condition\s+(\d+)\s+taken\s+(\d+))");
    
    while (std::getline(file, line)) {
        std::smatch match;
        
        if (std::regex_search(line, match, file_pattern)) {
            current_file = match[1];
        } else if (std::regex_search(line, match, function_pattern)) {
            current_function = match[1];
        } else if (std::regex_search(line, match, branch_pattern)) {
            // Process branch coverage data
            size_t line_num = std::stoul(match[1]);
            uint64_t exec_count = std::stoull(match[2]);
            
            if (exec_count > 0) {
                InstrumentationData data;
                data.source_file = current_file;
                data.line_number = line_num;
                data.function_name = current_function;
                data.execution_count = exec_count;
                data.timestamp = std::chrono::steady_clock::now();
                
                instrumentation_data_[current_file].push_back(data);
                total_test_vectors_++;
            }
        }
    }
    
    return StatusCode::OK;
}

StatusCode MCDCCoverageToolAdapter::parseLLVMCovData(const std::string& profdata_file) {
    // Convert raw profile to indexed format
    std::string cmd = "llvm-profdata merge -sparse " + profdata_file + 
                     " -o " + profdata_file + ".profdata";
    if (std::system(cmd.c_str()) != 0) {
        return StatusCode::ERROR_SYSTEM_ERROR;
    }
    
    // Export to text format for parsing
    cmd = "llvm-cov export -instr-profile=" + profdata_file + ".profdata " +
          config_.build_directory + "/autopilot -format=text > " + 
          profdata_file + ".json";
    
    if (std::system(cmd.c_str()) != 0) {
        return StatusCode::ERROR_SYSTEM_ERROR;
    }
    
    // Parse JSON output (simplified - would use JSON library in production)
    std::ifstream json_file(profdata_file + ".json");
    if (!json_file.is_open()) {
        return StatusCode::ERROR_FILE_NOT_FOUND;
    }
    
    // Parse decision/condition coverage from LLVM output
    // This is simplified - actual implementation would parse full JSON
    
    return StatusCode::OK;
}

StatusCode MCDCCoverageToolAdapter::parseVectorCASTData(const std::string& vcast_file) {
    // VectorCAST produces XML output for DO-178C compliance
    std::ifstream file(vcast_file);
    if (!file.is_open()) {
        return StatusCode::ERROR_FILE_NOT_FOUND;
    }
    
    std::string line;
    std::regex decision_pattern(R"(<decision file="([^"]+)" line="(\d+)" column="(\d+)">)");
    std::regex condition_pattern(R"(<condition index="(\d+)" value="([TF])" />)");
    std::regex outcome_pattern(R"(<outcome value="([TF])" />)");
    
    std::string current_file;
    size_t current_line = 0;
    std::vector<bool> current_conditions;
    bool current_outcome = false;
    
    while (std::getline(file, line)) {
        std::smatch match;
        
        if (std::regex_search(line, match, decision_pattern)) {
            // New decision point
            current_file = match[1];
            current_line = std::stoul(match[2]);
            current_conditions.clear();
            
        } else if (std::regex_search(line, match, condition_pattern)) {
            // Condition value
            bool value = (match[2] == "T");
            current_conditions.push_back(value);
            
        } else if (std::regex_search(line, match, outcome_pattern)) {
            // Decision outcome
            current_outcome = (match[1] == "T");
            
            // Create instrumentation data
            InstrumentationData data;
            data.source_file = current_file;
            data.line_number = current_line;
            data.condition_values = current_conditions;
            data.decision_outcome = current_outcome;
            data.execution_count = 1;
            data.timestamp = std::chrono::steady_clock::now();
            
            instrumentation_data_[current_file].push_back(data);
            total_test_vectors_++;
            total_conditions_found_ += current_conditions.size();
            total_decisions_found_++;
        }
    }
    
    return StatusCode::OK;
}

StatusCode MCDCCoverageToolAdapter::parseLDRAData(const std::string& ldra_file) {
    // LDRA produces detailed MC/DC analysis
    // Format varies by version - this is a simplified parser
    
    std::ifstream file(ldra_file);
    if (!file.is_open()) {
        return StatusCode::ERROR_FILE_NOT_FOUND;
    }
    
    // LDRA specific parsing logic
    // Would integrate with LDRA API in production
    
    return StatusCode::OK;
}

StatusCode MCDCCoverageToolAdapter::parseCantataData(const std::string& cantata_file) {
    // Cantata++ produces XML reports for aviation compliance
    std::ifstream file(cantata_file);
    if (!file.is_open()) {
        return StatusCode::ERROR_FILE_NOT_FOUND;
    }
    
    // Cantata specific parsing logic
    // Would use Cantata's API in production
    
    return StatusCode::OK;
}

size_t MCDCCoverageToolAdapter::importToReporter(FCCMCDCCoverageReporter& reporter) {
    size_t imported_count = 0;
    
    for (const auto& [file, data_vec] : instrumentation_data_) {
        // Group by line number to identify decisions
        std::map<size_t, std::vector<InstrumentationData>> by_line;
        
        for (const auto& data : data_vec) {
            by_line[data.line_number].push_back(data);
        }
        
        // Register decisions and import test executions
        for (const auto& [line, test_cases] : by_line) {
            if (test_cases.empty()) continue;
            
            // Create decision ID
            std::string decision_id = file + ":" + std::to_string(line);
            
            // Extract coverage point from first test case
            MCDCCoveragePoint point;
            point.file_path = file;
            point.line_number = line;
            point.function_name = test_cases[0].function_name;
            point.decision_expression = test_cases[0].condition_expression;
            point.num_conditions = test_cases[0].condition_values.size();
            
            // Generate condition names (C1, C2, etc.)
            for (size_t i = 0; i < point.num_conditions; i++) {
                point.conditions.push_back("C" + std::to_string(i + 1));
            }
            
            point.is_complex_decision = (point.num_conditions > 2);
            
            // Register with reporter
            if (reporter.registerDecision(decision_id, point) == StatusCode::OK) {
                // Import test executions
                for (const auto& test : test_cases) {
                    reporter.recordTestExecution(
                        decision_id,
                        test.condition_values,
                        test.decision_outcome
                    );
                    imported_count++;
                }
            }
        }
    }
    
    AP_LOG_INFO(Subsystem::CERTIFICATION,
        "Imported " + std::to_string(imported_count) + " test executions to MC/DC reporter");
    
    return imported_count;
}

std::vector<InstrumentationData> MCDCCoverageToolAdapter::getInstrumentationData(
    const std::string& source_file) const {
    
    auto it = instrumentation_data_.find(source_file);
    if (it != instrumentation_data_.end()) {
        return it->second;
    }
    
    return {};
}

bool MCDCCoverageToolAdapter::generateInstrumentationMacros(const std::string& output_file) {
    std::ofstream macros(output_file);
    if (!macros.is_open()) {
        return false;
    }
    
    macros << "#ifndef AP_MCDC_INSTRUMENTATION_H\n";
    macros << "#define AP_MCDC_INSTRUMENTATION_H\n\n";
    
    macros << "#ifdef DO178C_COVERAGE_ENABLED\n\n";
    
    macros << "// MC/DC instrumentation macros for DO-178C compliance\n";
    macros << "// Auto-generated by MCDCCoverageToolAdapter\n\n";
    
    macros << "#include <stdbool.h>\n\n";
    
    macros << "// Coverage hook declaration\n";
    macros << "extern \"C\" void __mcdc_coverage_hook(\n";
    macros << "    const char* file, int line, const char* expr,\n";
    macros << "    const bool* conditions, size_t num_conditions, bool outcome);\n\n";
    
    macros << "// Decision coverage macro\n";
    macros << "#define MCDC_DECISION(expr) \\\n";
    macros << "    ({ \\\n";
    macros << "        bool __result = (expr); \\\n";
    macros << "        __mcdc_coverage_hook(__FILE__, __LINE__, #expr, \\\n";
    macros << "                           NULL, 0, __result); \\\n";
    macros << "        __result; \\\n";
    macros << "    })\n\n";
    
    macros << "// 2-condition MC/DC macro\n";
    macros << "#define MCDC_DECISION_2(c1, c2, expr) \\\n";
    macros << "    ({ \\\n";
    macros << "        bool __c[] = {(c1), (c2)}; \\\n";
    macros << "        bool __result = (expr); \\\n";
    macros << "        __mcdc_coverage_hook(__FILE__, __LINE__, #expr, \\\n";
    macros << "                           __c, 2, __result); \\\n";
    macros << "        __result; \\\n";
    macros << "    })\n\n";
    
    macros << "// 3-condition MC/DC macro\n";
    macros << "#define MCDC_DECISION_3(c1, c2, c3, expr) \\\n";
    macros << "    ({ \\\n";
    macros << "        bool __c[] = {(c1), (c2), (c3)}; \\\n";
    macros << "        bool __result = (expr); \\\n";
    macros << "        __mcdc_coverage_hook(__FILE__, __LINE__, #expr, \\\n";
    macros << "                           __c, 3, __result); \\\n";
    macros << "        __result; \\\n";
    macros << "    })\n\n";
    
    macros << "// 4-condition MC/DC macro\n";
    macros << "#define MCDC_DECISION_4(c1, c2, c3, c4, expr) \\\n";
    macros << "    ({ \\\n";
    macros << "        bool __c[] = {(c1), (c2), (c3), (c4)}; \\\n";
    macros << "        bool __result = (expr); \\\n";
    macros << "        __mcdc_coverage_hook(__FILE__, __LINE__, #expr, \\\n";
    macros << "                           __c, 4, __result); \\\n";
    macros << "        __result; \\\n";
    macros << "    })\n\n";
    
    macros << "#else // DO178C_COVERAGE_ENABLED\n\n";
    
    macros << "// No-op macros when coverage is disabled\n";
    macros << "#define MCDC_DECISION(expr) (expr)\n";
    macros << "#define MCDC_DECISION_2(c1, c2, expr) (expr)\n";
    macros << "#define MCDC_DECISION_3(c1, c2, c3, expr) (expr)\n";
    macros << "#define MCDC_DECISION_4(c1, c2, c3, c4, expr) (expr)\n\n";
    
    macros << "#endif // DO178C_COVERAGE_ENABLED\n\n";
    
    macros << "#endif // AP_MCDC_INSTRUMENTATION_H\n";
    
    macros.close();
    
    AP_LOG_INFO(Subsystem::CERTIFICATION,
        "Generated MC/DC instrumentation macros: " + output_file);
    
    return true;
}

bool MCDCCoverageToolAdapter::validateToolQualification() const {
    // Check if tool is qualified for DO-178C
    switch (config_.tool_type) {
        case CoverageToolConfig::ToolType::VECTORCAST:
        case CoverageToolConfig::ToolType::LDRA:
        case CoverageToolConfig::ToolType::CANTATA:
            // These are pre-qualified tools
            return true;
            
        case CoverageToolConfig::ToolType::GCOV:
        case CoverageToolConfig::ToolType::LLVM_COV:
            // These require additional qualification
            AP_LOG_WARNING(Subsystem::CERTIFICATION,
                "Tool requires qualification for DO-178C compliance");
            return false;
            
        default:
            return false;
    }
}

std::map<std::string, std::string> MCDCCoverageToolAdapter::getToolQualificationData() const {
    std::map<std::string, std::string> qual_data;
    
    qual_data["tool_name"] = "Unknown";
    qual_data["tool_version"] = "Unknown";
    qual_data["qualification_level"] = "TQL-5";
    qual_data["qualification_standard"] = "DO-330";
    
    switch (config_.tool_type) {
        case CoverageToolConfig::ToolType::VECTORCAST:
            qual_data["tool_name"] = "VectorCAST";
            qual_data["tool_version"] = "2023.sp2";
            qual_data["qualification_level"] = "TQL-1";
            qual_data["qualification_kit"] = "VectorCAST/QA";
            qual_data["certification_credit"] = "Full automation credit";
            break;
            
        case CoverageToolConfig::ToolType::LDRA:
            qual_data["tool_name"] = "LDRA Testbed";
            qual_data["tool_version"] = "10.0";
            qual_data["qualification_level"] = "TQL-1";
            qual_data["qualification_kit"] = "LDRA-TQK";
            qual_data["certification_credit"] = "Full automation credit";
            break;
            
        case CoverageToolConfig::ToolType::CANTATA:
            qual_data["tool_name"] = "Cantata++";
            qual_data["tool_version"] = "9.2";
            qual_data["qualification_level"] = "TQL-1";
            qual_data["qualification_kit"] = "Cantata Qualification Kit";
            qual_data["certification_credit"] = "Full automation credit";
            break;
            
        case CoverageToolConfig::ToolType::GCOV:
            qual_data["tool_name"] = "GNU gcov";
            qual_data["tool_version"] = "11.2.0";
            qual_data["qualification_level"] = "TQL-5";
            qual_data["qualification_kit"] = "None - requires user qualification";
            qual_data["certification_credit"] = "No automation credit";
            break;
            
        default:
            break;
    }
    
    return qual_data;
}

StatusCode MCDCCoverageToolAdapter::exportDO178CFormat(const std::string& export_path) {
    std::filesystem::create_directories(export_path);
    
    // Export tool qualification data
    std::ofstream qual_file(export_path + "/tool_qualification.xml");
    if (!qual_file.is_open()) {
        return StatusCode::ERROR_FILE_NOT_FOUND;
    }
    
    auto qual_data = getToolQualificationData();
    
    qual_file << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    qual_file << "<ToolQualificationData standard=\"DO-330\">\n";
    
    for (const auto& [key, value] : qual_data) {
        qual_file << "  <" << key << ">" << value << "</" << key << ">\n";
    }
    
    qual_file << "  <QualificationEvidence>\n";
    qual_file << "    <ToolOperationalRequirements>TOR-MCDC-001</ToolOperationalRequirements>\n";
    qual_file << "    <ToolAccomplishmentSummary>TAS-MCDC-001</ToolAccomplishmentSummary>\n";
    qual_file << "    <ToolQualificationPlan>TQP-MCDC-001</ToolQualificationPlan>\n";
    qual_file << "  </QualificationEvidence>\n";
    
    qual_file << "</ToolQualificationData>\n";
    qual_file.close();
    
    // Export coverage data in DO-178C format
    std::ofstream coverage_file(export_path + "/mcdc_coverage_data.xml");
    if (!coverage_file.is_open()) {
        return StatusCode::ERROR_FILE_NOT_FOUND;
    }
    
    coverage_file << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    coverage_file << "<DO178C_Coverage type=\"MC/DC\">\n";
    coverage_file << "  <Project>Autopilot System</Project>\n";
    coverage_file << "  <Standard>DO-178C</Standard>\n";
    coverage_file << "  <CoverageLevel>MC/DC</CoverageLevel>\n";
    coverage_file << "  <ExportDate>" << getCurrentTimestamp() << "</ExportDate>\n";
    
    coverage_file << "  <CoverageData>\n";
    
    for (const auto& [file, data_vec] : instrumentation_data_) {
        coverage_file << "    <SourceFile path=\"" << file << "\">\n";
        
        for (const auto& data : data_vec) {
            coverage_file << "      <CoveragePoint>\n";
            coverage_file << "        <Line>" << data.line_number << "</Line>\n";
            coverage_file << "        <Function>" << data.function_name << "</Function>\n";
            coverage_file << "        <Expression>" << data.condition_expression << "</Expression>\n";
            coverage_file << "        <ExecutionCount>" << data.execution_count << "</ExecutionCount>\n";
            coverage_file << "      </CoveragePoint>\n";
        }
        
        coverage_file << "    </SourceFile>\n";
    }
    
    coverage_file << "  </CoverageData>\n";
    coverage_file << "</DO178C_Coverage>\n";
    coverage_file.close();
    
    AP_LOG_INFO(Subsystem::CERTIFICATION,
        "Exported DO-178C coverage data to: " + export_path);
    
    return StatusCode::OK;
}

MCDCCoveragePoint MCDCCoverageToolAdapter::extractCoveragePoint(
    const std::string& file,
    size_t line,
    const std::string& expression) {
    
    MCDCCoveragePoint point;
    point.file_path = file;
    point.line_number = line;
    point.decision_expression = expression;
    
    // Simple parser to extract conditions from expression
    // In production, would use proper expression parser
    std::regex condition_pattern(R"(\b(\w+)\s*[<>=!]+)");
    std::smatch match;
    std::string expr_copy = expression;
    
    while (std::regex_search(expr_copy, match, condition_pattern)) {
        point.conditions.push_back(match[1]);
        expr_copy = match.suffix();
    }
    
    point.num_conditions = point.conditions.size();
    point.is_complex_decision = (point.num_conditions > 2);
    
    return point;
}

// Real-time coverage collector implementation

void RealTimeCoverageCollector::coverageHook(
    const char* file,
    int line,
    const char* expression,
    const bool* conditions,
    size_t num_conditions,
    bool outcome) {
    
    if (!instance_ || !instance_->collection_active_) {
        return;
    }
    
    InstrumentationData data;
    data.source_file = file;
    data.line_number = line;
    data.condition_expression = expression;
    data.decision_outcome = outcome;
    data.execution_count = 1;
    data.timestamp = std::chrono::steady_clock::now();
    
    if (conditions && num_conditions > 0) {
        data.condition_values.assign(conditions, conditions + num_conditions);
    }
    
    std::lock_guard<std::mutex> lock(instance_->collection_mutex_);
    instance_->real_time_buffer_.push_back(data);
}

StatusCode RealTimeCoverageCollector::enableRealTimeCollection() {
    instance_ = this;
    real_time_buffer_.clear();
    real_time_buffer_.reserve(10000); // Pre-allocate for performance
    
    AP_LOG_INFO(Subsystem::CERTIFICATION,
        "Real-time MC/DC coverage collection enabled");
    
    return StatusCode::OK;
}

StatusCode RealTimeCoverageCollector::disableRealTimeCollection() {
    instance_ = nullptr;
    
    AP_LOG_INFO(Subsystem::CERTIFICATION,
        "Real-time MC/DC coverage collection disabled");
    
    return StatusCode::OK;
}

StatusCode RealTimeCoverageCollector::flushCollectedData() {
    std::lock_guard<std::mutex> lock(collection_mutex_);
    
    // Move data from real-time buffer to main storage
    for (const auto& data : real_time_buffer_) {
        instrumentation_data_[data.source_file].push_back(data);
    }
    
    size_t flushed = real_time_buffer_.size();
    real_time_buffer_.clear();
    
    AP_LOG_INFO(Subsystem::CERTIFICATION,
        "Flushed " + std::to_string(flushed) + " real-time coverage records");
    
    return StatusCode::OK;
}

} // namespace ap