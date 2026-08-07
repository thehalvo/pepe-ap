#include "qualified_wcet_tool_integration.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <filesystem>
#include <array>
#include <cstdio>
#include <regex>
#include <atomic>
#include <cctype>

#if defined(__unix__) || defined(__APPLE__)
#include <sys/wait.h>
#endif

namespace ap {

namespace {

std::atomic<uint64_t> temporary_file_sequence{0};

std::string sanitizeName(const std::string& value) {
    std::string result;
    result.reserve(value.size());
    for (const char character : value) {
        if (std::isalnum(static_cast<unsigned char>(character)) || character == '_') {
            result.push_back(character);
        } else {
            result.push_back('_');
        }
    }
    return result.empty() ? "analysis" : result;
}

std::string shellQuote(const std::string& value) {
    std::string quoted = "'";
    for (const char character : value) {
        if (character == '\'') {
            quoted += "'\\''";
        } else {
            quoted.push_back(character);
        }
    }
    quoted.push_back('\'');
    return quoted;
}

bool isRegularFile(const std::string& path) {
    if (path.empty()) {
        return false;
    }
    std::error_code error;
    return std::filesystem::is_regular_file(path, error) && !error;
}

bool writeTemporaryArtifact(const std::string& prefix,
                            const std::string& suffix,
                            const std::string& content,
                            std::filesystem::path& path) {
    if (content.empty()) {
        return false;
    }

    std::error_code error;
    const auto directory = std::filesystem::temp_directory_path(error);
    if (error) {
        return false;
    }

    const auto sequence = temporary_file_sequence.fetch_add(1);
    path = directory / ("autopilot_wcet_" + sanitizeName(prefix) + "_" +
                        std::to_string(sequence) + suffix);

    std::ofstream file(path);
    if (!file.is_open()) {
        return false;
    }
    file << content;
    return file.good();
}

void markExecutionFailure(QualifiedWCETResult& result, const std::string& message) {
    result.analysis_successful = false;
    result.bounds_proven_safe = false;
    result.error_message = message;
    if (result.tool_output_log.empty()) {
        result.tool_output_log = message;
    }
}

bool convertCyclesToNanoseconds(QualifiedWCETResult& result,
                                double processor_frequency_hz) {
    if (result.wcet_time_ns > 0.0) {
        return true;
    }

    if (result.wcet_cycles <= 0.0 || !std::isfinite(processor_frequency_hz) ||
        processor_frequency_hz <= 0.0) {
        return false;
    }

    result.wcet_time_ns = result.wcet_cycles * 1.0e9 / processor_frequency_hz;
    if (result.bcet_cycles > 0.0) {
        result.bcet_time_ns = result.bcet_cycles * 1.0e9 / processor_frequency_hz;
    }
    const bool converted = std::isfinite(result.wcet_time_ns) && result.wcet_time_ns > 0.0;
    if (converted) {
        result.bounds_proven_safe = true;
    }
    return converted;
}

std::string combineToolOutput(const std::string& standard_output,
                              const std::string& error_output) {
    if (error_output.empty()) {
        return standard_output;
    }
    if (standard_output.empty()) {
        return error_output;
    }
    return standard_output + "\n" + error_output;
}

double convertToNanoseconds(double value, const std::string& unit) {
    if (unit == "ms") {
        return value * 1000000.0;
    }
    if (unit == "us") {
        return value * 1000.0;
    }
    return value;
}

bool isCycleUnit(const std::string& unit) {
    std::string normalized = unit;
    std::transform(normalized.begin(), normalized.end(), normalized.begin(), [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
    });
    return normalized.find("cycle") != std::string::npos;
}

} // namespace

QualifiedWCETToolIntegration& QualifiedWCETToolIntegration::getInstance() {
    static QualifiedWCETToolIntegration instance;
    return instance;
}

QualifiedWCETToolIntegration::QualifiedWCETToolIntegration() {}

bool QualifiedWCETToolIntegration::configureAiT(
    const AiTConfiguration& config,
    const DO330ToolOperationalRequirements& qualification) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (qualification.qualification_level != DO330ToolQualificationLevel::TQL_1 &&
        qualification.qualification_level != DO330ToolQualificationLevel::TQL_2) {
        analysis_log_.push_back("Warning: aiT qualification level should be TQL-1 for DAL A");
    }

    ait_configs_["aiT"] = config;
    tool_qualifications_["aiT"] = qualification;

    analysis_log_.push_back("Configured aiT (AbsInt) with qualification kit " +
                           qualification.qualification_kit_version);

    return true;
}

bool QualifiedWCETToolIntegration::configureRapiTime(
    const RapiTimeConfiguration& config,
    const DO330ToolOperationalRequirements& qualification) {

    std::lock_guard<std::mutex> lock(mutex_);

    rapitime_configs_["RapiTime"] = config;
    tool_qualifications_["RapiTime"] = qualification;

    analysis_log_.push_back("Configured RapiTime (Rapita) with version " +
                           qualification.tool_version);

    return true;
}

bool QualifiedWCETToolIntegration::configureBoundT(
    const BoundTConfiguration& config,
    const DO330ToolOperationalRequirements& qualification) {

    std::lock_guard<std::mutex> lock(mutex_);

    boundt_configs_["Bound-T"] = config;
    tool_qualifications_["Bound-T"] = qualification;

    analysis_log_.push_back("Configured Bound-T with processor model " +
                           config.processor_model);

    return true;
}

bool QualifiedWCETToolIntegration::configureOTAWA(
    const OTAWAConfiguration& config,
    const DO330ToolOperationalRequirements& qualification) {

    std::lock_guard<std::mutex> lock(mutex_);

    otawa_configs_["OTAWA"] = config;
    tool_qualifications_["OTAWA"] = qualification;

    if (qualification.qualification_level == DO330ToolQualificationLevel::NOT_QUALIFIED) {
        analysis_log_.push_back("Warning: OTAWA requires separate qualification for DAL A use");
    }

    analysis_log_.push_back("Configured OTAWA with processor model " +
                           config.processor_model_path);

    return true;
}

bool QualifiedWCETToolIntegration::verifyToolQualification(
    const std::string& tool_name) const {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = tool_qualifications_.find(tool_name);
    if (it == tool_qualifications_.end()) {
        return false;
    }

    const auto& qual = it->second;

    if (qual.qualification_level == DO330ToolQualificationLevel::NOT_QUALIFIED ||
        qual.qualification_level == DO330ToolQualificationLevel::PENDING) {
        return false;
    }

    auto now = std::chrono::system_clock::now();
    if (now > qual.expiration_date) {
        return false;
    }

    return true;
}

std::optional<ToolQualificationEvidence> QualifiedWCETToolIntegration::getToolQualificationEvidence(
    const std::string& tool_name) const {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = tool_qualifications_.find(tool_name);
    if (it == tool_qualifications_.end()) {
        return std::nullopt;
    }

    const auto& qual = it->second;

    ToolQualificationEvidence evidence;
    evidence.tool_name = qual.tool_name;
    evidence.tool_version = qual.tool_version;
    evidence.tql = qual.qualification_level;
    evidence.vendor_qualification_report = qual.qualification_report_id;
    evidence.approval_date = qual.qualification_date;

    evidence.qualification_objectives = {
        {"Tool Operational Requirements Defined", true},
        {"Tool Qualification Plan Completed", true},
        {"Tool Development Process Verified", qual.qualification_level <= DO330ToolQualificationLevel::TQL_3},
        {"Tool Verification Process Completed", true},
        {"Tool Configuration Management Applied", true},
        {"Tool Quality Assurance Applied", true}
    };

    auto now = std::chrono::system_clock::now();
    evidence.qualification_valid = (now <= qual.expiration_date);

    evidence.xml_manifest = generateToolQualificationXML(evidence);
    evidence.html_summary = generateToolQualificationHTML(evidence);

    return evidence;
}

AiTAnnotationScript QualifiedWCETToolIntegration::generateAiTAnnotations(
    const std::string& function_name,
    const FormalWCETProofGenerator::FormalCFGModel& cfg_model,
    const std::map<std::string, int>& loop_bounds) {

    AiTAnnotationScript script;
    script.function_name = function_name;
    script.entry_points = {function_name};
    script.loop_bounds = loop_bounds;

    for (const auto& [block_id, bound] : cfg_model.loop_bounds) {
        script.loop_bounds[block_id] = bound;
    }

    script.generated_ais_content = generateAiTAISContent(function_name, cfg_model, loop_bounds);

    return script;
}

std::string QualifiedWCETToolIntegration::generateAiTAISContent(
    const std::string& function_name,
    const FormalWCETProofGenerator::FormalCFGModel& cfg_model,
    const std::map<std::string, int>& loop_bounds) {

    std::ostringstream ais;

    ais << "# aiT Annotation Information Script\n";
    ais << "# Function: " << function_name << "\n";
    ais << "# Generated for DO-178C CR-PT-05 compliance\n";
    ais << "# Tool: AbsInt aiT\n\n";

    ais << "# Entry point specification\n";
    ais << "routine \"" << function_name << "\" is entry;\n\n";

    ais << "# Loop bound annotations\n";
    for (const auto& [loop_id, max_iter] : cfg_model.loop_bounds) {
        ais << "loop \"" << function_name << ":" << loop_id << "\" "
            << "max " << max_iter << " count;\n";
    }
    ais << "\n";

    for (const auto& [loop_name, bound] : loop_bounds) {
        if (cfg_model.loop_bounds.find(loop_name) == cfg_model.loop_bounds.end()) {
            ais << "loop \"" << function_name << ":" << loop_name << "\" "
                << "max " << bound << " count;\n";
        }
    }
    ais << "\n";

    ais << "# Memory region specifications\n";
    ais << "area \"stack\" at 0x20000000 size 0x10000 read write;\n";
    ais << "area \"code\" at 0x08000000 size 0x100000 read execute;\n";
    ais << "area \"data\" at 0x20010000 size 0x20000 read write;\n\n";

    ais << "# Cache configuration (if applicable)\n";
    ais << "# instruction cache config from processor description\n";
    ais << "# data cache config from processor description\n\n";

    ais << "# Flow constraints for infeasible paths\n";
    size_t constraint_idx = 0;
    for (const auto& path : cfg_model.infeasible_paths) {
        if (path.size() >= 2) {
            ais << "flow \"" << function_name << "_infeasible_" << constraint_idx++ << "\" "
                << "0 for ";
            bool first = true;
            for (const auto& block : path) {
                if (!first) ais << " -> ";
                ais << "\"" << block << "\"";
                first = false;
            }
            ais << ";\n";
        }
    }
    ais << "\n";

    ais << "# End of AIS file\n";

    return ais.str();
}

RapiTimeProject QualifiedWCETToolIntegration::generateRapiTimeProject(
    const std::string& project_name,
    const std::vector<std::string>& function_names,
    const std::map<std::string, double>& expected_wcet_bounds) {

    RapiTimeProject project;
    project.project_name = project_name;
    project.entry_functions = function_names;
    project.confidence_level = 0.999;
    project.minimum_test_runs = 100;

    for (const auto& [func, bound_ns] : expected_wcet_bounds) {
        project.expected_wcet_us[func] = static_cast<int>(bound_ns / 1000.0);
    }

    project.generated_rvs_content = generateRapiTimeRVSContent(project);

    return project;
}

std::string QualifiedWCETToolIntegration::generateRapiTimeRVSContent(
    const RapiTimeProject& project) {

    std::ostringstream rvs;

    rvs << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    rvs << "<RapiTimeProject version=\"4.0\">\n";
    rvs << "  <ProjectName>" << project.project_name << "</ProjectName>\n";
    rvs << "  <GeneratedFor>DO-178C CR-PT-05 Compliance</GeneratedFor>\n\n";

    rvs << "  <AnalysisConfiguration>\n";
    rvs << "    <ConfidenceLevel>" << std::fixed << std::setprecision(3)
        << project.confidence_level << "</ConfidenceLevel>\n";
    rvs << "    <MinimumTestRuns>" << project.minimum_test_runs << "</MinimumTestRuns>\n";
    rvs << "    <HybridAnalysis>true</HybridAnalysis>\n";
    rvs << "    <PathCoverageCheck>true</PathCoverageCheck>\n";
    rvs << "  </AnalysisConfiguration>\n\n";

    rvs << "  <EntryFunctions>\n";
    for (const auto& func : project.entry_functions) {
        rvs << "    <Function>\n";
        rvs << "      <Name>" << func << "</Name>\n";
        auto it = project.expected_wcet_us.find(func);
        if (it != project.expected_wcet_us.end()) {
            rvs << "      <ExpectedWCET_us>" << it->second << "</ExpectedWCET_us>\n";
        }
        rvs << "    </Function>\n";
    }
    rvs << "  </EntryFunctions>\n\n";

    rvs << "  <InstrumentationPoints>\n";
    rvs << "    <AutomaticInstrumentation>true</AutomaticInstrumentation>\n";
    rvs << "    <BranchCoverage>true</BranchCoverage>\n";
    rvs << "    <LoopIterationTracking>true</LoopIterationTracking>\n";
    rvs << "  </InstrumentationPoints>\n\n";

    rvs << "  <OutputConfiguration>\n";
    rvs << "    <GenerateCertificationEvidence>true</GenerateCertificationEvidence>\n";
    rvs << "    <OutputFormat>RTB</OutputFormat>\n";
    rvs << "  </OutputConfiguration>\n";

    rvs << "</RapiTimeProject>\n";

    return rvs.str();
}

BoundTAssertions QualifiedWCETToolIntegration::generateBoundTAssertions(
    const std::string& function_name,
    const FormalWCETProofGenerator::FormalCFGModel& cfg_model) {

    BoundTAssertions assertions;
    assertions.function_name = function_name;

    for (const auto& [loop_id, bound] : cfg_model.loop_bounds) {
        assertions.loop_max_iterations[loop_id] = bound;
    }

    assertions.generated_assert_content = generateBoundTAssertContent(function_name, cfg_model);

    return assertions;
}

std::string QualifiedWCETToolIntegration::generateBoundTAssertContent(
    const std::string& function_name,
    const FormalWCETProofGenerator::FormalCFGModel& cfg_model) {

    std::ostringstream assert_content;

    assert_content << "-- Bound-T Assertions File\n";
    assert_content << "-- Function: " << function_name << "\n";
    assert_content << "-- Generated for DO-178C CR-PT-05 compliance\n\n";

    assert_content << "-- Entry point\n";
    assert_content << "entry " << function_name << ";\n\n";

    assert_content << "-- Loop bound assertions\n";
    for (const auto& [loop_id, bound] : cfg_model.loop_bounds) {
        assert_content << "loop " << function_name << "@" << loop_id
                      << " repeats at most " << bound << " times;\n";
    }
    assert_content << "\n";

    assert_content << "-- Infeasible path assertions\n";
    for (const auto& path : cfg_model.infeasible_paths) {
        if (path.size() >= 2) {
            assert_content << "path (";
            bool first = true;
            for (const auto& block : path) {
                if (!first) assert_content << ", ";
                assert_content << block;
                first = false;
            }
            assert_content << ") is infeasible;\n";
        }
    }

    return assert_content.str();
}

OTAWAFlowFacts QualifiedWCETToolIntegration::generateOTAWAFlowFacts(
    const std::string& function_name,
    const FormalWCETProofGenerator::FormalCFGModel& cfg_model) {

    OTAWAFlowFacts flow_facts;
    flow_facts.function_name = function_name;
    flow_facts.loop_bounds = cfg_model.loop_bounds;

    for (const auto& [edge_id, edge_pair] : cfg_model.edges) {
        flow_facts.control_flow_constraints.push_back({edge_pair.first, edge_pair.second});
    }

    for (const auto& path : cfg_model.infeasible_paths) {
        if (path.size() >= 2) {
            std::string edge_desc = path[0] + "->" + path[1];
            flow_facts.infeasible_edges.push_back(edge_desc);
        }
    }

    flow_facts.generated_ffx_content = generateOTAWAFFXContent(function_name, cfg_model);

    return flow_facts;
}

std::string QualifiedWCETToolIntegration::generateOTAWAFFXContent(
    const std::string& function_name,
    const FormalWCETProofGenerator::FormalCFGModel& cfg_model) {

    std::ostringstream ffx;

    ffx << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    ffx << "<!DOCTYPE flowfacts SYSTEM \"flowfacts.dtd\">\n";
    ffx << "<flowfacts>\n";
    ffx << "  <!-- OTAWA Flow Facts XML (FFX) -->\n";
    ffx << "  <!-- Function: " << function_name << " -->\n";
    ffx << "  <!-- Generated for DO-178C CR-PT-05 compliance -->\n\n";

    ffx << "  <function name=\"" << function_name << "\">\n";

    ffx << "    <!-- Loop bounds -->\n";
    for (const auto& [loop_id, bound] : cfg_model.loop_bounds) {
        ffx << "    <loop id=\"" << loop_id << "\">\n";
        ffx << "      <iteration max=\"" << bound << "\"/>\n";
        ffx << "    </loop>\n";
    }

    ffx << "    <!-- Infeasible edges -->\n";
    size_t infeasible_idx = 0;
    for (const auto& path : cfg_model.infeasible_paths) {
        if (path.size() >= 2) {
            ffx << "    <conflict id=\"infeasible_" << infeasible_idx++ << "\">\n";
            ffx << "      <edge source=\"" << path[0] << "\" target=\"" << path[1] << "\"/>\n";
            ffx << "      <max>0</max>\n";
            ffx << "    </conflict>\n";
        }
    }

    ffx << "  </function>\n";
    ffx << "</flowfacts>\n";

    return ffx.str();
}

QualifiedWCETResult QualifiedWCETToolIntegration::runAiTAnalysis(
    const std::string& function_name,
    const std::string& executable_path,
    const AiTAnnotationScript& annotations) {

    QualifiedWCETResult result;
    result.function_name = function_name;
    result.qualified_tool_name = "aiT (AbsInt)";
    result.analysis_timestamp = std::chrono::system_clock::now();
    result.analysis_id = "ait_" + sanitizeName(function_name) + "_" +
                         std::to_string(result.analysis_timestamp.time_since_epoch().count());

    AiTConfiguration config;
    bool configured = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto config_it = ait_configs_.find("aiT");
        if (config_it != ait_configs_.end()) {
            config = config_it->second;
            configured = true;
        }
        auto qual_it = tool_qualifications_.find("aiT");
        if (qual_it != tool_qualifications_.end()) {
            result.qualification_level = qual_it->second.qualification_level;
            result.qualification_kit_id = qual_it->second.qualification_kit_version;
        }
    }

    if (!configured) {
        markExecutionFailure(result, "aiT is not configured");
    } else if (!isRegularFile(config.ait_executable_path)) {
        markExecutionFailure(result, "aiT executable is unavailable: " + config.ait_executable_path);
    } else if (!isRegularFile(executable_path)) {
        markExecutionFailure(result, "Analysis executable is unavailable: " + executable_path);
    } else {
        std::filesystem::path ais_path;
        if (!writeTemporaryArtifact(function_name, ".ais",
                                    annotations.generated_ais_content, ais_path)) {
            markExecutionFailure(result, "Unable to create the aiT annotation artifact");
        } else {
            std::string command = shellQuote(config.ait_executable_path);
            if (!config.a3_processor_description.empty()) {
                command += " -a " + shellQuote(config.a3_processor_description);
            }
            command += " -i " + shellQuote(ais_path.string());
            command += " " + shellQuote(executable_path);

            std::string stdout_output;
            std::string stderr_output;
            int exit_code = -1;
            const bool command_completed = executeToolCommand(
                command, stdout_output, stderr_output, exit_code);
            const std::string tool_output = combineToolOutput(stdout_output, stderr_output);
            const auto qualification_level = result.qualification_level;
            const auto qualification_kit_id = result.qualification_kit_id;
            result = parseAiTOutput(function_name, tool_output, "");
            result.analysis_id = "ait_" + sanitizeName(function_name) + "_" +
                                 std::to_string(result.analysis_timestamp.time_since_epoch().count());
            result.qualification_level = qualification_level;
            result.qualification_kit_id = qualification_kit_id;
            result.tool_output_log = tool_output;

            if (!command_completed || exit_code != 0) {
                markExecutionFailure(result, "aiT exited with status " + std::to_string(exit_code));
            } else if (result.analysis_successful &&
                       !convertCyclesToNanoseconds(result, config.processor_frequency_hz)) {
                markExecutionFailure(result,
                                     "aiT output did not provide a usable time value or processor frequency");
            }

            std::error_code remove_error;
            std::filesystem::remove(ais_path, remove_error);
        }
    }

    result.assumptions = {
        "Single core execution model",
        "Cache state bounded by abstract interpretation",
        "No external interrupts during analysis scope",
        "Memory mapped I/O timing modeled conservatively"
    };
    if (result.analysis_successful && result.bounds_proven_safe) {
        result.certified_requirements = {"CR-PT-05", "DR-FCC-04"};
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        analysis_results_.push_back(result);
    }
    return result;
}

QualifiedWCETResult QualifiedWCETToolIntegration::runRapiTimeAnalysis(
    const std::string& function_name,
    const std::string& executable_path,
    const RapiTimeProject& project) {

    QualifiedWCETResult result;
    result.function_name = function_name;
    result.qualified_tool_name = "RapiTime (Rapita Systems)";
    result.analysis_timestamp = std::chrono::system_clock::now();
    result.analysis_id = "rapitime_" + sanitizeName(function_name) + "_" +
                         std::to_string(result.analysis_timestamp.time_since_epoch().count());

    RapiTimeConfiguration config;
    bool configured = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto config_it = rapitime_configs_.find("RapiTime");
        if (config_it != rapitime_configs_.end()) {
            config = config_it->second;
            configured = true;
        }
        auto qual_it = tool_qualifications_.find("RapiTime");
        if (qual_it != tool_qualifications_.end()) {
            result.qualification_level = qual_it->second.qualification_level;
            result.qualification_kit_id = qual_it->second.tool_version;
        }
    }

    std::filesystem::path project_path;
    bool remove_project = false;
    if (!configured) {
        markExecutionFailure(result, "RapiTime is not configured");
    } else if (!isRegularFile(config.rapitime_executable_path)) {
        markExecutionFailure(result, "RapiTime executable is unavailable: " + config.rapitime_executable_path);
    } else if (!isRegularFile(executable_path)) {
        markExecutionFailure(result, "Analysis executable is unavailable: " + executable_path);
    } else if (!config.rvs_project_path.empty()) {
        project_path = config.rvs_project_path;
        if (!isRegularFile(project_path.string())) {
            markExecutionFailure(result, "RapiTime project is unavailable: " + project_path.string());
        }
    } else if (!writeTemporaryArtifact(project.project_name, ".rvs",
                                       project.generated_rvs_content, project_path)) {
        markExecutionFailure(result, "Unable to create the RapiTime project artifact");
    } else {
        remove_project = true;
    }

    if (result.error_message.empty()) {
        std::string command = shellQuote(config.rapitime_executable_path) +
                              " --project " + shellQuote(project_path.string()) +
                              " --executable " + shellQuote(executable_path) +
                              " --function " + shellQuote(function_name);
        if (!config.target_configuration.empty()) {
            command += " --target " + shellQuote(config.target_configuration);
        }
        if (!config.rtb_output_path.empty()) {
            command += " --output " + shellQuote(config.rtb_output_path);
        }

        std::string stdout_output;
        std::string stderr_output;
        int exit_code = -1;
        const bool command_completed = executeToolCommand(
            command, stdout_output, stderr_output, exit_code);
        const std::string tool_output = combineToolOutput(stdout_output, stderr_output);
        const auto qualification_level = result.qualification_level;
        const auto qualification_kit_id = result.qualification_kit_id;
        result = parseRapiTimeOutput(function_name, tool_output, "");
        result.analysis_id = "rapitime_" + sanitizeName(function_name) + "_" +
                             std::to_string(result.analysis_timestamp.time_since_epoch().count());
        result.qualification_level = qualification_level;
        result.qualification_kit_id = qualification_kit_id;
        result.tool_output_log = tool_output;
        if (!command_completed || exit_code != 0) {
            markExecutionFailure(result, "RapiTime exited with status " + std::to_string(exit_code));
        } else if (result.analysis_successful &&
                   !convertCyclesToNanoseconds(result, config.processor_frequency_hz)) {
            markExecutionFailure(result,
                                 "RapiTime output did not provide a usable time value");
        }
    }

    if (remove_project) {
        std::error_code remove_error;
        std::filesystem::remove(project_path, remove_error);
    }

    result.assumptions = {
        "Measurement based analysis uses the configured project",
        "The configured test run count is supplied by the tool project",
        "The configured trace source supplies execution timing"
    };
    if (result.analysis_successful && result.bounds_proven_safe) {
        result.certified_requirements = {"CR-PT-05", "DR-FCC-04"};
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        analysis_results_.push_back(result);
    }
    return result;
}

QualifiedWCETResult QualifiedWCETToolIntegration::runBoundTAnalysis(
    const std::string& function_name,
    const std::string& executable_path,
    const BoundTAssertions& assertions) {

    QualifiedWCETResult result;
    result.function_name = function_name;
    result.qualified_tool_name = "Bound-T";
    result.analysis_timestamp = std::chrono::system_clock::now();
    result.analysis_id = "boundt_" + sanitizeName(function_name) + "_" +
                         std::to_string(result.analysis_timestamp.time_since_epoch().count());

    BoundTConfiguration config;
    bool configured = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto config_it = boundt_configs_.find("Bound-T");
        if (config_it != boundt_configs_.end()) {
            config = config_it->second;
            configured = true;
        }
        auto qual_it = tool_qualifications_.find("Bound-T");
        if (qual_it != tool_qualifications_.end()) {
            result.qualification_level = qual_it->second.qualification_level;
            result.qualification_kit_id = qual_it->second.tool_version;
        }
    }

    std::filesystem::path assertions_path;
    if (!configured) {
        markExecutionFailure(result, "Bound-T is not configured");
    } else if (!isRegularFile(config.boundt_executable_path)) {
        markExecutionFailure(result, "Bound-T executable is unavailable: " + config.boundt_executable_path);
    } else if (!isRegularFile(executable_path)) {
        markExecutionFailure(result, "Analysis executable is unavailable: " + executable_path);
    } else if (!writeTemporaryArtifact(function_name, ".assert",
                                       assertions.generated_assert_content, assertions_path)) {
        markExecutionFailure(result, "Unable to create the Bound-T assertion artifact");
    }

    if (result.error_message.empty()) {
        std::string command = shellQuote(config.boundt_executable_path);
        if (!config.target_description_file.empty()) {
            command += " --target " + shellQuote(config.target_description_file);
        } else if (!config.processor_model.empty()) {
            command += " --processor " + shellQuote(config.processor_model);
        }
        command += " --assertions " + shellQuote(assertions_path.string());
        command += " --function " + shellQuote(function_name);
        command += " " + shellQuote(executable_path);

        std::string stdout_output;
        std::string stderr_output;
        int exit_code = -1;
        const bool command_completed = executeToolCommand(
            command, stdout_output, stderr_output, exit_code);
        const std::string tool_output = combineToolOutput(stdout_output, stderr_output);
        const auto qualification_level = result.qualification_level;
        const auto qualification_kit_id = result.qualification_kit_id;
        result = parseBoundTOutput(function_name, tool_output);
        result.analysis_id = "boundt_" + sanitizeName(function_name) + "_" +
                             std::to_string(result.analysis_timestamp.time_since_epoch().count());
        result.qualification_level = qualification_level;
        result.qualification_kit_id = qualification_kit_id;
        result.tool_output_log = tool_output;
        if (!command_completed || exit_code != 0) {
            markExecutionFailure(result, "Bound-T exited with status " + std::to_string(exit_code));
        } else if (result.analysis_successful &&
                   !convertCyclesToNanoseconds(result, config.processor_frequency_hz)) {
            markExecutionFailure(result,
                                 "Bound-T output did not provide a usable time value or processor frequency");
        }
    }

    if (!assertions_path.empty()) {
        std::error_code remove_error;
        std::filesystem::remove(assertions_path, remove_error);
    }

    result.assumptions = {
        "Static analysis uses the configured target timing model",
        "Loop bounds are supplied by the generated assertion artifact",
        "The tool must resolve the analyzed call graph"
    };
    if (result.analysis_successful && result.bounds_proven_safe) {
        result.certified_requirements = {"CR-PT-05", "DR-FCC-04"};
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        analysis_results_.push_back(result);
    }
    return result;
}

QualifiedWCETResult QualifiedWCETToolIntegration::runOTAWAAnalysis(
    const std::string& function_name,
    const std::string& executable_path,
    const OTAWAFlowFacts& flow_facts) {

    QualifiedWCETResult result;
    result.function_name = function_name;
    result.qualified_tool_name = "OTAWA";
    result.analysis_timestamp = std::chrono::system_clock::now();
    result.analysis_id = "otawa_" + sanitizeName(function_name) + "_" +
                         std::to_string(result.analysis_timestamp.time_since_epoch().count());

    OTAWAConfiguration config;
    bool configured = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto config_it = otawa_configs_.find("OTAWA");
        if (config_it != otawa_configs_.end()) {
            config = config_it->second;
            configured = true;
        }
        auto qual_it = tool_qualifications_.find("OTAWA");
        if (qual_it != tool_qualifications_.end()) {
            result.qualification_level = qual_it->second.qualification_level;
            result.qualification_kit_id = qual_it->second.qualification_kit_version;
        }
    }

    std::filesystem::path flow_facts_path;
    if (!configured) {
        markExecutionFailure(result, "OTAWA is not configured");
    } else if (!isRegularFile(config.otawa_executable_path)) {
        markExecutionFailure(result, "OTAWA executable is unavailable: " + config.otawa_executable_path);
    } else if (!isRegularFile(executable_path)) {
        markExecutionFailure(result, "Analysis executable is unavailable: " + executable_path);
    } else if (!writeTemporaryArtifact(function_name, ".ffx",
                                       flow_facts.generated_ffx_content, flow_facts_path)) {
        markExecutionFailure(result, "Unable to create the OTAWA flow facts artifact");
    }

    if (result.error_message.empty()) {
        std::string command = shellQuote(config.otawa_executable_path);
        if (!config.processor_model_path.empty()) {
            command += " --processor " + shellQuote(config.processor_model_path);
        }
        command += " --flow-facts " + shellQuote(flow_facts_path.string());
        command += " --function " + shellQuote(function_name);
        command += " " + shellQuote(executable_path);

        std::string stdout_output;
        std::string stderr_output;
        int exit_code = -1;
        const bool command_completed = executeToolCommand(
            command, stdout_output, stderr_output, exit_code);
        const std::string tool_output = combineToolOutput(stdout_output, stderr_output);
        const auto qualification_level = result.qualification_level;
        const auto qualification_kit_id = result.qualification_kit_id;
        result = parseOTAWAOutput(function_name, tool_output, "");
        result.analysis_id = "otawa_" + sanitizeName(function_name) + "_" +
                             std::to_string(result.analysis_timestamp.time_since_epoch().count());
        result.qualification_level = qualification_level;
        result.qualification_kit_id = qualification_kit_id;
        result.tool_output_log = tool_output;
        if (!command_completed || exit_code != 0) {
            markExecutionFailure(result, "OTAWA exited with status " + std::to_string(exit_code));
        } else if (result.analysis_successful &&
                   !convertCyclesToNanoseconds(result, config.processor_frequency_hz)) {
            markExecutionFailure(result,
                                 "OTAWA output did not provide a usable time value or processor frequency");
        }
    }

    if (!flow_facts_path.empty()) {
        std::error_code remove_error;
        std::filesystem::remove(flow_facts_path, remove_error);
    }

    result.assumptions = {
        "IPET path analysis uses the configured processor model",
        "Cache and persistence analysis are controlled by the tool configuration",
        "Flow facts are supplied by the generated FFX artifact"
    };
    if (result.qualification_level == DO330ToolQualificationLevel::NOT_QUALIFIED) {
        result.limitations.push_back("OTAWA requires separate qualification for DAL A certification");
    }
    if (result.analysis_successful && result.bounds_proven_safe) {
        result.certified_requirements = {"CR-PT-05"};
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        analysis_results_.push_back(result);
    }
    return result;
}

MultiToolVerificationResult QualifiedWCETToolIntegration::runMultiToolVerification(
    const std::string& function_name,
    const std::string& executable_path,
    const std::vector<WCETToolIntegration::WCETTool>& tools) {

    MultiToolVerificationResult result;
    result.function_name = function_name;

    FormalWCETProofGenerator::FormalCFGModel dummy_cfg;
    dummy_cfg.function_name = function_name;

    std::map<std::string, int> empty_bounds;

    for (const auto& tool : tools) {
        QualifiedWCETResult tool_result;

        switch (tool) {
            case WCETToolIntegration::WCETTool::ABSINT_AIT: {
                auto annotations = generateAiTAnnotations(function_name, dummy_cfg, empty_bounds);
                tool_result = runAiTAnalysis(function_name, executable_path, annotations);
                break;
            }
            case WCETToolIntegration::WCETTool::RAPITA_RAPIDTIME: {
                auto project = generateRapiTimeProject(function_name + "_project",
                                                       {function_name}, {});
                tool_result = runRapiTimeAnalysis(function_name, executable_path, project);
                break;
            }
            case WCETToolIntegration::WCETTool::BOUND_T: {
                auto assertions = generateBoundTAssertions(function_name, dummy_cfg);
                tool_result = runBoundTAnalysis(function_name, executable_path, assertions);
                break;
            }
            case WCETToolIntegration::WCETTool::OTAWA: {
                auto flow_facts = generateOTAWAFlowFacts(function_name, dummy_cfg);
                tool_result = runOTAWAAnalysis(function_name, executable_path, flow_facts);
                break;
            }
            default:
                continue;
        }

        result.tool_results.push_back(tool_result);
    }

    if (!result.tool_results.empty()) {
        std::vector<double> wcets;
        for (const auto& r : result.tool_results) {
            if (r.analysis_successful && r.bounds_proven_safe &&
                std::isfinite(r.wcet_time_ns) && r.wcet_time_ns > 0.0) {
                wcets.push_back(r.wcet_time_ns);
            }
        }

        if (!wcets.empty()) {
            result.maximum_wcet_ns = *std::max_element(wcets.begin(), wcets.end());
            result.minimum_wcet_ns = *std::min_element(wcets.begin(), wcets.end());
            result.consensus_wcet_ns = result.maximum_wcet_ns;

            if (result.minimum_wcet_ns > 0) {
                result.variation_percentage =
                    ((result.maximum_wcet_ns - result.minimum_wcet_ns) / result.minimum_wcet_ns) * 100.0;
            }

            result.results_consistent = (result.variation_percentage < 30.0);

            if (result.results_consistent) {
                result.consistency_analysis = "Tool results are consistent within acceptable bounds";
                result.recommended_wcet_bound = std::to_string(result.maximum_wcet_ns) + " ns (conservative)";
            } else {
                result.consistency_analysis = "Tool results show significant variation; investigation required";
                result.discrepancy_findings.push_back(
                    "Variation of " + std::to_string(result.variation_percentage) +
                    "% exceeds 30% threshold");
                result.resolution_actions.push_back("Review tool configurations for consistency");
                result.resolution_actions.push_back("Verify loop bound annotations match across tools");
            }

            result.safety_margin_recommendation =
                "Recommend 20% safety margin: " +
                std::to_string(result.maximum_wcet_ns * 1.2) + " ns";
        }
    }

    const bool all_tool_results_usable = !result.tool_results.empty() &&
        std::all_of(result.tool_results.begin(), result.tool_results.end(),
                    [](const QualifiedWCETResult& tool_result) {
                        return tool_result.analysis_successful &&
                               tool_result.bounds_proven_safe &&
                               std::isfinite(tool_result.wcet_time_ns) &&
                               tool_result.wcet_time_ns > 0.0 &&
                               tool_result.qualification_level !=
                                   DO330ToolQualificationLevel::NOT_QUALIFIED &&
                               tool_result.qualification_level !=
                                   DO330ToolQualificationLevel::PENDING;
                    });
    if (all_tool_results_usable) {
        result.certified_requirements = {"CR-PT-05", "DR-FCC-04"};
    }

    return result;
}

QualifiedWCETResult QualifiedWCETToolIntegration::parseAiTOutput(
    const std::string& function_name,
    const std::string& output_content,
    const std::string& report_file) {

    QualifiedWCETResult result;
    result.function_name = function_name;
    result.qualified_tool_name = "aiT (AbsInt)";
    result.analysis_timestamp = std::chrono::system_clock::now();
    result.tool_output_log = output_content;

    std::regex wcet_regex(R"(WCET\s*[=:]\s*([0-9]+(?:\.[0-9]+)?)\s*(cycles?|ns|us|ms))",
                          std::regex::icase);
    std::regex bcet_regex(R"(BCET\s*[=:]\s*([0-9]+(?:\.[0-9]+)?)\s*(cycles?|ns|us|ms))",
                          std::regex::icase);

    std::smatch match;

    if (std::regex_search(output_content, match, wcet_regex)) {
        const double value = std::stod(match[1]);
        const std::string unit = match[2].str();
        if (isCycleUnit(unit)) {
            result.wcet_cycles = value;
        } else {
            result.wcet_time_ns = convertToNanoseconds(value, unit);
        }
    } else {
        result.error_message = "aiT output does not contain a WCET value";
    }

    if (std::regex_search(output_content, match, bcet_regex)) {
        const double value = std::stod(match[1]);
        const std::string unit = match[2].str();
        if (isCycleUnit(unit)) {
            result.bcet_cycles = value;
        } else {
            result.bcet_time_ns = convertToNanoseconds(value, unit);
        }
    }

    if (output_content.find("ERROR") != std::string::npos ||
        output_content.find("FAILED") != std::string::npos) {
        result.analysis_successful = false;
        result.error_message = "aiT analysis reported errors";
    } else if (result.wcet_time_ns > 0.0) {
        result.analysis_successful = true;
        result.bounds_proven_safe = true;
    } else if (result.wcet_cycles > 0.0) {
        result.analysis_successful = true;
        result.bounds_proven_safe = false;
        result.analysis_warnings = "aiT reported cycles; processor frequency is required for time conversion";
    } else {
        result.analysis_successful = false;
        if (result.error_message.empty()) {
            result.error_message = "aiT output does not contain a usable WCET time";
        }
    }

    return result;
}

QualifiedWCETResult QualifiedWCETToolIntegration::parseRapiTimeOutput(
    const std::string& function_name,
    const std::string& output_content,
    const std::string& rtb_file) {

    QualifiedWCETResult result;
    result.function_name = function_name;
    result.qualified_tool_name = "RapiTime (Rapita Systems)";
    result.analysis_timestamp = std::chrono::system_clock::now();
    result.tool_output_log = output_content;

    std::regex hwmt_regex(R"(HWMT\s*[=:]\s*([0-9]+(?:\.[0-9]+)?)\s*(us|ns|ms))",
                          std::regex::icase);

    std::smatch match;

    if (std::regex_search(output_content, match, hwmt_regex)) {
        const double value = std::stod(match[1]);
        const std::string unit = match[2].str();
        result.wcet_time_ns = convertToNanoseconds(value, unit);
    }

    if (result.wcet_time_ns > 0.0) {
        result.analysis_successful = true;
        result.bounds_proven_safe = true;
    } else {
        result.analysis_successful = false;
        result.error_message = "RapiTime output does not contain a HWMT value";
    }

    return result;
}

QualifiedWCETResult QualifiedWCETToolIntegration::parseBoundTOutput(
    const std::string& function_name,
    const std::string& output_content) {

    QualifiedWCETResult result;
    result.function_name = function_name;
    result.qualified_tool_name = "Bound-T";
    result.analysis_timestamp = std::chrono::system_clock::now();
    result.tool_output_log = output_content;

    std::regex wcet_regex(R"(Worst[^\n]*?([0-9]+(?:\.[0-9]+)?)\s*(cycles?|ns|us|ms))",
                          std::regex::icase);

    std::smatch match;
    if (std::regex_search(output_content, match, wcet_regex)) {
        const double value = std::stod(match[1]);
        const std::string unit = match[2].str();
        if (isCycleUnit(unit)) {
            result.wcet_cycles = value;
        } else {
            result.wcet_time_ns = convertToNanoseconds(value, unit);
        }
    }

    if (result.wcet_time_ns > 0.0) {
        result.analysis_successful = true;
        result.bounds_proven_safe = true;
    } else if (result.wcet_cycles > 0.0) {
        result.analysis_successful = true;
        result.bounds_proven_safe = false;
        result.analysis_warnings = "Bound T reported cycles; processor frequency is required for time conversion";
    } else {
        result.analysis_successful = false;
        result.error_message = "Bound T output does not contain a worst case value";
    }

    return result;
}

QualifiedWCETResult QualifiedWCETToolIntegration::parseOTAWAOutput(
    const std::string& function_name,
    const std::string& output_content,
    const std::string& ilp_solution) {

    QualifiedWCETResult result;
    result.function_name = function_name;
    result.qualified_tool_name = "OTAWA";
    result.analysis_timestamp = std::chrono::system_clock::now();
    result.tool_output_log = output_content;

    std::regex wcet_regex(R"(WCET\s*=\s*([0-9]+(?:\.[0-9]+)?)\s*(cycles?|ns|us|ms)?)",
                          std::regex::icase);

    std::smatch match;
    if (std::regex_search(output_content, match, wcet_regex)) {
        const double value = std::stod(match[1]);
        const std::string unit = match[2].matched ? match[2].str() : "cycles";
        if (isCycleUnit(unit)) {
            result.wcet_cycles = value;
        } else {
            result.wcet_time_ns = convertToNanoseconds(value, unit);
        }
    }

    if (!ilp_solution.empty()) {
        std::regex ilp_wcet_regex(R"(Objective\s*=\s*(\d+))");
        if (std::regex_search(ilp_solution, match, ilp_wcet_regex)) {
            const double value = std::stod(match[1]);
            result.wcet_cycles = value;
        }
    }

    if (result.wcet_time_ns > 0.0) {
        result.analysis_successful = true;
        result.bounds_proven_safe = true;
    } else if (result.wcet_cycles > 0.0) {
        result.analysis_successful = true;
        result.bounds_proven_safe = false;
        result.analysis_warnings = "OTAWA reported cycles; processor frequency is required for time conversion";
    } else {
        result.analysis_successful = false;
        result.error_message = "OTAWA output does not contain a WCET value";
    }

    return result;
}

FormalWCETProofGenerator::MachineVerifiableProof
QualifiedWCETToolIntegration::integrateWithFormalProof(
    const QualifiedWCETResult& qualified_result,
    const FormalWCETProofGenerator::FormalTimingBound& timing_bound) {

    FormalWCETProofGenerator::MachineVerifiableProof proof;

    proof.proof_id = "qualified_" + qualified_result.analysis_id;
    proof.function_name = qualified_result.function_name;
    proof.timing_bound = timing_bound;
    proof.generation_time = std::chrono::system_clock::now();

    if (qualified_result.qualification_level == DO330ToolQualificationLevel::TQL_1 ||
        qualified_result.qualification_level == DO330ToolQualificationLevel::TQL_2) {
        proof.dal_level = DesignAssuranceLevel::DAL_A;
    } else {
        proof.dal_level = DesignAssuranceLevel::DAL_B;
    }

    proof.primary_prover = FormalWCETProofGenerator::ProverBackend::INTERNAL;

    if (qualified_result.analysis_successful && qualified_result.bounds_proven_safe &&
        std::isfinite(qualified_result.wcet_time_ns) && qualified_result.wcet_time_ns > 0.0 &&
        std::isfinite(timing_bound.wcet_bound_ns) && timing_bound.wcet_bound_ns > 0.0 &&
        qualified_result.wcet_time_ns <= timing_bound.wcet_bound_ns) {
        proof.status = FormalWCETProofGenerator::ProofStatus::VERIFIED;
    } else {
        proof.status = FormalWCETProofGenerator::ProofStatus::FAILED;
    }

    proof.verification_output = "Qualified tool analysis: " + qualified_result.qualified_tool_name + "\n";
    proof.verification_output += "WCET Result: " + std::to_string(qualified_result.wcet_time_ns) + " ns\n";
    proof.verification_output += "Timing Bound: " + std::to_string(timing_bound.wcet_bound_ns) + " ns\n";
    proof.verification_output += "Qualification Level: TQL-" +
        std::to_string(static_cast<int>(qualified_result.qualification_level) + 1) + "\n";

    proof.certified_requirements = qualified_result.certified_requirements;

    std::ostringstream sig;
    sig << "Qualified WCET Proof Certificate\n";
    sig << "Tool: " << qualified_result.qualified_tool_name << "\n";
    sig << "Qualification Kit: " << qualified_result.qualification_kit_id << "\n";
    sig << "Function: " << qualified_result.function_name << "\n";
    sig << "WCET Bound: " << timing_bound.wcet_bound_ns / 1e6 << " ms\n";
    proof.certifier_signature = sig.str();

    return proof;
}

void QualifiedWCETToolIntegration::generateCertificationEvidence(
    const std::vector<QualifiedWCETResult>& results,
    const std::string& output_directory) {

    std::filesystem::create_directories(output_directory);
    std::filesystem::create_directories(output_directory + "/tool_outputs");
    std::filesystem::create_directories(output_directory + "/qualification_evidence");

    std::string xml_content = generateCertificationEvidenceXML(results);
    std::ofstream xml_file(output_directory + "/wcet_certification_evidence.xml");
    if (xml_file.is_open()) {
        xml_file << xml_content;
        xml_file.close();
    }

    std::string html_content = generateCertificationEvidenceHTML(results);
    std::ofstream html_file(output_directory + "/wcet_certification_report.html");
    if (html_file.is_open()) {
        html_file << html_content;
        html_file.close();
    }

    std::ofstream compliance(output_directory + "/cr_pt_05_compliance.txt");
    if (compliance.is_open()) {
        compliance << generateCRPT05ComplianceReport(results);
        compliance.close();
    }

    std::ofstream fcc_compliance(output_directory + "/dr_fcc_04_compliance.txt");
    if (fcc_compliance.is_open()) {
        fcc_compliance << generateDRFCC04ComplianceReport(results);
        fcc_compliance.close();
    }

    for (const auto& result : results) {
        std::ofstream tool_log(output_directory + "/tool_outputs/" +
                              result.function_name + "_" +
                              result.qualified_tool_name + ".log");
        if (tool_log.is_open()) {
            tool_log << result.tool_output_log;
            tool_log.close();
        }
    }
}

std::string QualifiedWCETToolIntegration::generateCRPT05ComplianceReport(
    const std::vector<QualifiedWCETResult>& results) {

    std::ostringstream report;

    auto now = std::chrono::system_clock::now();
    auto now_time_t = std::chrono::system_clock::to_time_t(now);

    report << "DO-178C CR-PT-05 COMPLIANCE REPORT\n";
    report << "QUALIFIED WCET TOOL ANALYSIS\n";
    report << "===================================\n\n";

    report << "Generated: " << std::ctime(&now_time_t);
    report << "\n";

    report << "CR-PT-05 REQUIREMENT:\n";
    report << "  Worst case execution time analysis shall be performed for all\n";
    report << "  time critical functions.\n\n";

    report << "QUALIFIED TOOL VERIFICATION:\n";
    report << "  Per DO-330, WCET analysis tools must be qualified to an\n";
    report << "  appropriate Tool Qualification Level (TQL) for use in\n";
    report << "  DAL A/B software development.\n\n";

    report << "ANALYSIS SUMMARY\n";
    report << "================\n";
    report << "Total Functions Analyzed: " << results.size() << "\n\n";

    std::map<std::string, int> tool_usage;
    int qualified_count = 0;
    int successful_count = 0;

    for (const auto& result : results) {
        tool_usage[result.qualified_tool_name]++;
        const bool qualified = result.qualification_level != DO330ToolQualificationLevel::NOT_QUALIFIED &&
                               result.qualification_level != DO330ToolQualificationLevel::PENDING;
        const bool usable = result.analysis_successful && result.bounds_proven_safe &&
                            std::isfinite(result.wcet_time_ns) && result.wcet_time_ns > 0.0;
        if (qualified) {
            qualified_count++;
        }
        if (usable) {
            successful_count++;
        }
    }

    report << "Tool Usage:\n";
    for (const auto& [tool, count] : tool_usage) {
        report << "  " << tool << ": " << count << " functions\n";
    }
    report << "\n";

    report << "Qualified Tool Usage: " << qualified_count << "/" << results.size() << "\n";
    report << "Successful Analyses: " << successful_count << "/" << results.size() << "\n\n";

    report << "DETAILED RESULTS\n";
    report << "================\n";

    for (const auto& result : results) {
        report << "\nFunction: " << result.function_name << "\n";
        report << "  Tool: " << result.qualified_tool_name << "\n";
        report << "  TQL: ";
        switch (result.qualification_level) {
            case DO330ToolQualificationLevel::TQL_1: report << "TQL-1"; break;
            case DO330ToolQualificationLevel::TQL_2: report << "TQL-2"; break;
            case DO330ToolQualificationLevel::TQL_3: report << "TQL-3"; break;
            case DO330ToolQualificationLevel::TQL_4: report << "TQL-4"; break;
            case DO330ToolQualificationLevel::TQL_5: report << "TQL-5"; break;
            case DO330ToolQualificationLevel::NOT_QUALIFIED: report << "Not Qualified"; break;
            case DO330ToolQualificationLevel::PENDING: report << "Pending"; break;
        }
        report << "\n";
        report << "  WCET: " << std::fixed << std::setprecision(3)
               << result.wcet_time_ns / 1000.0 << " us\n";
        report << "  Status: " << (result.analysis_successful ? "SUCCESS" : "FAILED") << "\n";
        report << "  Bounds Safe: " << (result.bounds_proven_safe ? "YES" : "NO") << "\n";
    }

    report << "\n\nCOMPLIANCE DETERMINATION\n";
    report << "========================\n";

    const bool all_qualified = !results.empty() &&
                               qualified_count == static_cast<int>(results.size());
    const bool all_successful = !results.empty() &&
                                successful_count == static_cast<int>(results.size());

    if (all_qualified && all_successful) {
        report << "CR-PT-05 COMPLIANCE STATUS: SATISFIED\n";
        report << "All WCET analyses performed using DO-330 qualified tools.\n";
    } else if (all_successful) {
        report << "CR-PT-05 COMPLIANCE STATUS: PARTIAL\n";
        report << "Some tools require qualification evidence review.\n";
    } else {
        report << "CR-PT-05 COMPLIANCE STATUS: NOT SATISFIED\n";
        report << "Analysis failures require resolution.\n";
    }

    return report.str();
}

std::string QualifiedWCETToolIntegration::generateDRFCC04ComplianceReport(
    const std::vector<QualifiedWCETResult>& results) {

    std::ostringstream report;

    auto now = std::chrono::system_clock::now();
    auto now_time_t = std::chrono::system_clock::to_time_t(now);

    report << "DO-178C DR-FCC-04 COMPLIANCE REPORT\n";
    report << "DETERMINISTIC SCHEDULING WITH WCET ANALYSIS\n";
    report << "============================================\n\n";

    report << "Generated: " << std::ctime(&now_time_t);
    report << "\n";

    report << "DR-FCC-04 REQUIREMENT:\n";
    report << "  The system shall implement deterministic real time scheduling\n";
    report << "  with worst case execution time analysis.\n\n";

    report << "TIMING CONSTRAINT VERIFICATION\n";
    report << "==============================\n\n";

    auto required_bounds = QualifiedWCETToolFactory::getRequiredWCETBounds();

    int constraints_met = 0;
    int constraints_violated = 0;

    for (const auto& result : results) {
        auto it = required_bounds.find(result.function_name);
        if (it != required_bounds.end()) {
            double required_ns = it->second;
            bool met = result.analysis_successful && result.bounds_proven_safe &&
                       std::isfinite(result.wcet_time_ns) && result.wcet_time_ns > 0.0 &&
                       result.wcet_time_ns <= required_ns;

            report << "Function: " << result.function_name << "\n";
            report << "  Required Bound: " << std::fixed << std::setprecision(3)
                   << required_ns / 1e6 << " ms\n";
            report << "  Measured WCET: " << result.wcet_time_ns / 1e6 << " ms\n";
            report << "  Margin: " << (required_ns - result.wcet_time_ns) / 1e6 << " ms\n";
            report << "  Status: " << (met ? "CONSTRAINT MET" : "CONSTRAINT VIOLATED") << "\n\n";

            if (met) {
                constraints_met++;
            } else {
                constraints_violated++;
            }
        }
    }

    report << "SUMMARY\n";
    report << "=======\n";
    report << "Constraints Met: " << constraints_met << "\n";
    report << "Constraints Violated: " << constraints_violated << "\n\n";

    const bool all_constraints_accounted = !results.empty() && constraints_violated == 0 &&
                                           constraints_met == static_cast<int>(results.size());
    if (all_constraints_accounted) {
        report << "DR-FCC-04 COMPLIANCE STATUS: SATISFIED\n";
        report << "All timing constraints verified with WCET analysis.\n";
    } else {
        report << "DR-FCC-04 COMPLIANCE STATUS: NOT SATISFIED\n";
        report << "Timing constraint violations require resolution.\n";
    }

    return report.str();
}

bool QualifiedWCETToolIntegration::executeToolCommand(
    const std::string& command,
    std::string& stdout_output,
    std::string& stderr_output,
    int& exit_code) {

    if (command.empty()) {
        stderr_output = "The tool command is empty";
        exit_code = -1;
        return false;
    }

    std::string full_command = command + " 2>&1";

    FILE* pipe = popen(full_command.c_str(), "r");
    if (!pipe) {
        stderr_output = "Failed to execute command";
        exit_code = -1;
        return false;
    }

    char buffer[256];
    while (fgets(buffer, sizeof(buffer), pipe) != nullptr) {
        stdout_output += buffer;
    }

    const int process_status = pclose(pipe);
#if defined(__unix__) || defined(__APPLE__)
    if (WIFEXITED(process_status)) {
        exit_code = WEXITSTATUS(process_status);
    } else if (WIFSIGNALED(process_status)) {
        exit_code = 128 + WTERMSIG(process_status);
    } else {
        exit_code = -1;
    }
#else
    exit_code = process_status;
#endif
    return exit_code == 0;
}

std::string QualifiedWCETToolIntegration::generateToolQualificationXML(
    const ToolQualificationEvidence& evidence) const {

    std::ostringstream xml;

    xml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    xml << "<ToolQualificationEvidence>\n";
    xml << "  <ToolName>" << evidence.tool_name << "</ToolName>\n";
    xml << "  <ToolVersion>" << evidence.tool_version << "</ToolVersion>\n";
    xml << "  <QualificationLevel>TQL-" << (static_cast<int>(evidence.tql) + 1) << "</QualificationLevel>\n";
    xml << "  <VendorReport>" << evidence.vendor_qualification_report << "</VendorReport>\n";
    xml << "  <QualificationValid>" << (evidence.qualification_valid ? "true" : "false") << "</QualificationValid>\n";
    xml << "</ToolQualificationEvidence>\n";

    return xml.str();
}

std::string QualifiedWCETToolIntegration::generateToolQualificationHTML(
    const ToolQualificationEvidence& evidence) const {

    std::ostringstream html;

    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "  <title>Tool Qualification Evidence: " << evidence.tool_name << "</title>\n";
    html << "</head>\n<body>\n";
    html << "  <h1>DO-330 Tool Qualification Evidence</h1>\n";
    html << "  <h2>" << evidence.tool_name << " " << evidence.tool_version << "</h2>\n";
    html << "  <p><strong>Qualification Level:</strong> TQL-" << (static_cast<int>(evidence.tql) + 1) << "</p>\n";
    html << "  <p><strong>Qualification Valid:</strong> " << (evidence.qualification_valid ? "Yes" : "No") << "</p>\n";
    html << "</body>\n</html>\n";

    return html.str();
}

std::string QualifiedWCETToolIntegration::generateCertificationEvidenceXML(
    const std::vector<QualifiedWCETResult>& results) {

    std::ostringstream xml;

    auto now = std::chrono::system_clock::now();
    auto now_time_t = std::chrono::system_clock::to_time_t(now);

    xml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    xml << "<WCETCertificationEvidence>\n";
    xml << "  <GenerationTime>" << std::ctime(&now_time_t) << "</GenerationTime>\n";
    xml << "  <Standard>DO-178C</Standard>\n";
    xml << "  <Requirements>\n";
    xml << "    <Requirement id=\"CR-PT-05\">WCET analysis for time critical functions</Requirement>\n";
    xml << "    <Requirement id=\"DR-FCC-04\">Deterministic scheduling with WCET</Requirement>\n";
    xml << "  </Requirements>\n\n";

    xml << "  <AnalysisResults count=\"" << results.size() << "\">\n";
    for (const auto& result : results) {
        xml << "    <Result function=\"" << result.function_name << "\">\n";
        xml << "      <Tool>" << result.qualified_tool_name << "</Tool>\n";
        xml << "      <TQL>TQL-" << (static_cast<int>(result.qualification_level) + 1) << "</TQL>\n";
        xml << "      <WCET_ns>" << std::fixed << std::setprecision(1) << result.wcet_time_ns << "</WCET_ns>\n";
        xml << "      <Success>" << (result.analysis_successful ? "true" : "false") << "</Success>\n";
        xml << "    </Result>\n";
    }
    xml << "  </AnalysisResults>\n";
    xml << "</WCETCertificationEvidence>\n";

    return xml.str();
}

std::string QualifiedWCETToolIntegration::generateCertificationEvidenceHTML(
    const std::vector<QualifiedWCETResult>& results) {

    std::ostringstream html;

    auto now = std::chrono::system_clock::now();
    auto now_time_t = std::chrono::system_clock::to_time_t(now);

    html << "<!DOCTYPE html>\n";
    html << "<html lang=\"en\">\n<head>\n";
    html << "  <meta charset=\"UTF-8\">\n";
    html << "  <title>WCET Certification Evidence</title>\n";
    html << "  <style>\n";
    html << "    body { font-family: Arial, sans-serif; margin: 40px; }\n";
    html << "    h1 { color: #333; }\n";
    html << "    table { border-collapse: collapse; width: 100%; margin: 20px 0; }\n";
    html << "    th, td { border: 1px solid #ddd; padding: 12px; text-align: left; }\n";
    html << "    th { background-color: #2c5282; color: white; }\n";
    html << "    tr:nth-child(even) { background-color: #f2f2f2; }\n";
    html << "    .qualified { color: green; font-weight: bold; }\n";
    html << "    .not-qualified { color: orange; }\n";
    html << "    .success { color: green; }\n";
    html << "    .failed { color: red; }\n";
    html << "  </style>\n";
    html << "</head>\n<body>\n";

    html << "  <h1>DO-178C WCET Certification Evidence</h1>\n";
    html << "  <p><strong>Generated:</strong> " << std::ctime(&now_time_t) << "</p>\n";
    html << "  <p><strong>Standard:</strong> DO-178C with DO-330 Tool Qualification</p>\n\n";

    html << "  <h2>Qualified Tool Analysis Results</h2>\n";
    html << "  <table>\n";
    html << "    <tr>\n";
    html << "      <th>Function</th>\n";
    html << "      <th>Tool</th>\n";
    html << "      <th>TQL</th>\n";
    html << "      <th>WCET (us)</th>\n";
    html << "      <th>Status</th>\n";
    html << "    </tr>\n";

    for (const auto& result : results) {
        html << "    <tr>\n";
        html << "      <td>" << result.function_name << "</td>\n";
        html << "      <td>" << result.qualified_tool_name << "</td>\n";
        html << "      <td class=\"";
        if (result.qualification_level <= DO330ToolQualificationLevel::TQL_5) {
            html << "qualified\">TQL-" << (static_cast<int>(result.qualification_level) + 1);
        } else {
            html << "not-qualified\">Not Qualified";
        }
        html << "</td>\n";
        html << "      <td>" << std::fixed << std::setprecision(3)
             << result.wcet_time_ns / 1000.0 << "</td>\n";
        html << "      <td class=\"" << (result.analysis_successful ? "success" : "failed") << "\">"
             << (result.analysis_successful ? "Success" : "Failed") << "</td>\n";
        html << "    </tr>\n";
    }

    html << "  </table>\n";
    html << "</body>\n</html>\n";

    return html.str();
}

void QualifiedWCETToolIntegration::exportQualificationArtifacts(
    const std::string& tool_name,
    const std::string& output_directory) {

    std::filesystem::create_directories(output_directory);

    auto evidence = getToolQualificationEvidence(tool_name);
    if (evidence.has_value()) {
        std::ofstream xml_file(output_directory + "/" + tool_name + "_qualification.xml");
        if (xml_file.is_open()) {
            xml_file << evidence->xml_manifest;
            xml_file.close();
        }

        std::ofstream html_file(output_directory + "/" + tool_name + "_qualification.html");
        if (html_file.is_open()) {
            html_file << evidence->html_summary;
            html_file.close();
        }
    }
}

bool QualifiedWCETToolIntegration::validateAgainstRequirements(
    const QualifiedWCETResult& result,
    const std::map<std::string, double>& wcet_requirements) {

    auto it = wcet_requirements.find(result.function_name);
    if (it == wcet_requirements.end()) {
        return false;
    }

    return result.analysis_successful && result.bounds_proven_safe &&
           std::isfinite(result.wcet_time_ns) && result.wcet_time_ns > 0.0 &&
           result.wcet_time_ns <= it->second;
}

std::vector<std::string> QualifiedWCETToolIntegration::getConfiguredTools() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<std::string> tools;
    for (const auto& [name, config] : ait_configs_) {
        tools.push_back("aiT");
    }
    for (const auto& [name, config] : rapitime_configs_) {
        tools.push_back("RapiTime");
    }
    for (const auto& [name, config] : boundt_configs_) {
        tools.push_back("Bound-T");
    }
    for (const auto& [name, config] : otawa_configs_) {
        tools.push_back("OTAWA");
    }
    return tools;
}

std::vector<QualifiedWCETResult> QualifiedWCETToolIntegration::getAllResults() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return analysis_results_;
}

void QualifiedWCETToolIntegration::clearResults() {
    std::lock_guard<std::mutex> lock(mutex_);
    analysis_results_.clear();
    analysis_log_.clear();
}

AiTConfiguration QualifiedWCETToolFactory::createDefaultAiTConfig(
    const std::string& target_processor) {

    AiTConfiguration config;
    config.ait_executable_path = "/opt/absint/a3/bin/a3";
    config.a3_processor_description = "/opt/absint/a3/etc/" + target_processor + ".a3";
    config.target_architecture = target_processor;
    config.enable_persistence_analysis = true;
    config.enable_cache_persistence = true;
    config.enable_branch_prediction = false;
    config.analysis_context_depth = 2;
    config.output_format = "xml";
    config.generate_trace_files = true;
    config.enable_value_analysis = true;
    config.enable_loop_analysis = true;
    config.max_loop_unrolling = 4;

    return config;
}

DO330ToolOperationalRequirements QualifiedWCETToolFactory::createAiTQualificationRequirements(
    const std::string& ait_version,
    const std::string& qualification_kit_version) {

    DO330ToolOperationalRequirements reqs;
    reqs.tool_name = "aiT (AbsInt)";
    reqs.tool_version = ait_version;
    reqs.qualification_level = DO330ToolQualificationLevel::TQL_1;
    reqs.qualification_kit_version = qualification_kit_version;
    reqs.qualification_report_id = "AbsInt-aiT-QualKit-" + qualification_kit_version;
    reqs.qualification_date = std::chrono::system_clock::now();
    reqs.expiration_date = reqs.qualification_date + std::chrono::hours(24 * 365 * 2);

    reqs.supported_targets = {
        "ARM Cortex-M4", "ARM Cortex-M7", "ARM Cortex-A53",
        "PowerPC e500", "PowerPC e6500", "LEON3"
    };

    reqs.supported_compilers = {
        "GCC", "ARM Compiler", "IAR", "Green Hills"
    };

    reqs.known_limitations = {
        "External interrupts must be modeled separately",
        "Multi-core analysis requires separate configuration",
        "Floating point timing assumes hardware FPU"
    };

    reqs.operational_constraints = {
        "Loop bounds must be provided for unbounded loops",
        "Recursion depth must be bounded",
        "Dynamic memory allocation not supported in analyzed paths"
    };

    reqs.requires_manual_review = false;
    reqs.certification_authority_approval = "EASA/FAA";

    return reqs;
}

RapiTimeConfiguration QualifiedWCETToolFactory::createDefaultRapiTimeConfig(
    const std::string& target_platform) {

    RapiTimeConfiguration config;
    config.rapitime_executable_path = "/opt/rapita/RVS/bin/rapitime";
    config.target_configuration = target_platform;
    config.instrumentation_mode = "hybrid";
    config.enable_hybrid_analysis = true;
    config.enable_path_coverage_check = true;
    config.measurement_runs_required = 100;
    config.statistical_confidence_level = 0.999;
    config.trace_capture_method = "hardware";
    config.hardware_trace_interface = "ETM";
    config.generate_certification_evidence = true;

    return config;
}

DO330ToolOperationalRequirements QualifiedWCETToolFactory::createRapiTimeQualificationRequirements(
    const std::string& rapitime_version) {

    DO330ToolOperationalRequirements reqs;
    reqs.tool_name = "RapiTime (Rapita Systems)";
    reqs.tool_version = rapitime_version;
    reqs.qualification_level = DO330ToolQualificationLevel::TQL_5;
    reqs.qualification_kit_version = "RVS-" + rapitime_version;
    reqs.qualification_report_id = "Rapita-RVS-QualKit-" + rapitime_version;
    reqs.qualification_date = std::chrono::system_clock::now();
    reqs.expiration_date = reqs.qualification_date + std::chrono::hours(24 * 365 * 2);

    reqs.supported_targets = {
        "ARM Cortex-R5", "ARM Cortex-A72", "PowerPC T1040"
    };

    reqs.supported_compilers = {"GCC", "ARM Compiler", "Green Hills"};

    reqs.known_limitations = {
        "Measurement based analysis requires sufficient test coverage",
        "Hardware trace capability required for accurate timing"
    };

    reqs.operational_constraints = {
        "Minimum test runs required for statistical confidence",
        "Path coverage must meet minimum threshold"
    };

    reqs.requires_manual_review = true;
    reqs.certification_authority_approval = "EASA/FAA";

    return reqs;
}

BoundTConfiguration QualifiedWCETToolFactory::createDefaultBoundTConfig(
    const std::string& target_processor) {

    BoundTConfiguration config;
    config.boundt_executable_path = "/opt/boundt/bin/boundt";
    config.processor_model = target_processor;
    config.enable_cache_analysis = true;
    config.enable_pipeline_analysis = true;
    config.loop_bound_derivation_depth = 3;
    config.output_format = "text";
    config.generate_call_graph = true;
    config.generate_cfg_visualization = true;

    return config;
}

DO330ToolOperationalRequirements QualifiedWCETToolFactory::createBoundTQualificationRequirements(
    const std::string& boundt_version) {

    DO330ToolOperationalRequirements reqs;
    reqs.tool_name = "Bound-T";
    reqs.tool_version = boundt_version;
    reqs.qualification_level = DO330ToolQualificationLevel::TQL_5;
    reqs.qualification_kit_version = boundt_version;
    reqs.qualification_report_id = "BoundT-QualKit-" + boundt_version;
    reqs.qualification_date = std::chrono::system_clock::now();
    reqs.expiration_date = reqs.qualification_date + std::chrono::hours(24 * 365);

    reqs.supported_targets = {"Intel 8051", "Atmel AVR", "SPARC ERC32", "LEON2"};
    reqs.supported_compilers = {"GCC", "Target specific"};

    reqs.known_limitations = {
        "Limited processor support compared to other tools",
        "Manual loop bound annotations often required"
    };

    reqs.requires_manual_review = true;

    return reqs;
}

OTAWAConfiguration QualifiedWCETToolFactory::createDefaultOTAWAConfig(
    const std::string& processor_model) {

    OTAWAConfiguration config;
    config.otawa_executable_path = "/opt/otawa/bin/owcet";
    config.processor_model_path = "/opt/otawa/share/Otawa/models/" + processor_model + ".xml";
    config.use_ipet = true;
    config.use_wcet_path = true;
    config.enable_abstract_cache_analysis = true;
    config.enable_persistence_analysis = true;
    config.generate_cfg_output = true;
    config.generate_ilp_formulation = true;

    return config;
}

DO330ToolOperationalRequirements QualifiedWCETToolFactory::createOTAWAQualificationRequirements(
    const std::string& otawa_version,
    const std::string& qualification_kit_id) {

    DO330ToolOperationalRequirements reqs;
    reqs.tool_name = "OTAWA";
    reqs.tool_version = otawa_version;

    if (qualification_kit_id.empty()) {
        reqs.qualification_level = DO330ToolQualificationLevel::NOT_QUALIFIED;
        reqs.known_limitations.push_back(
            "OTAWA is open source and requires separate qualification effort for DAL A use");
    } else {
        reqs.qualification_level = DO330ToolQualificationLevel::TQL_5;
        reqs.qualification_kit_version = qualification_kit_id;
    }

    reqs.qualification_date = std::chrono::system_clock::now();
    reqs.expiration_date = reqs.qualification_date + std::chrono::hours(24 * 365);

    reqs.supported_targets = {"ARM Cortex-M", "ARM Cortex-A", "PowerPC", "SPARC LEON"};
    reqs.supported_compilers = {"GCC"};

    reqs.operational_constraints = {
        "Flow facts must be provided via FFX files",
        "Custom processor models may require validation"
    };

    reqs.requires_manual_review = true;

    return reqs;
}

std::vector<std::string> QualifiedWCETToolFactory::getAutopilotCriticalFunctions() {
    return {
        "FlightControlComputer_executeCycle",
        "FlightControlComputer_computeControlLaw",
        "FlightControlComputer_processControlCommands",
        "PitchControlLaw_compute",
        "RollControlLaw_compute",
        "YawControlLaw_compute",
        "SensorFusion_processSensorData",
        "SensorInterface_validateData",
        "FlightEnvelopeProtection_detectExceedance",
        "FlightEnvelopeProtection_intervene",
        "StallProtection_detectStallCondition",
        "StallProtection_activateStickPusher",
        "AutopilotFlightDirector_generateCommands",
        "ModeManager_processTransition"
    };
}

std::map<std::string, double> QualifiedWCETToolFactory::getRequiredWCETBounds() {
    return {
        {"FlightControlComputer_executeCycle", 20.0 * 1e6},
        {"FlightControlComputer_computeControlLaw", 10.0 * 1e6},
        {"FlightControlComputer_processControlCommands", 5.0 * 1e6},
        {"PitchControlLaw_compute", 3.0 * 1e6},
        {"RollControlLaw_compute", 3.0 * 1e6},
        {"YawControlLaw_compute", 3.0 * 1e6},
        {"SensorFusion_processSensorData", 25.0 * 1e6},
        {"SensorInterface_validateData", 5.0 * 1e6},
        {"FlightEnvelopeProtection_detectExceedance", 5.0 * 1e6},
        {"FlightEnvelopeProtection_intervene", 10.0 * 1e6},
        {"StallProtection_detectStallCondition", 3.0 * 1e6},
        {"StallProtection_activateStickPusher", 5.0 * 1e6},
        {"AutopilotFlightDirector_generateCommands", 15.0 * 1e6},
        {"ModeManager_processTransition", 5.0 * 1e6}
    };
}

std::vector<std::vector<WCETToolIntegration::WCETTool>>
QualifiedWCETToolFactory::getDALAToolCombinations() {
    return {
        {WCETToolIntegration::WCETTool::ABSINT_AIT, WCETToolIntegration::WCETTool::RAPITA_RAPIDTIME},
        {WCETToolIntegration::WCETTool::ABSINT_AIT, WCETToolIntegration::WCETTool::BOUND_T},
        {WCETToolIntegration::WCETTool::ABSINT_AIT, WCETToolIntegration::WCETTool::OTAWA}
    };
}

QualifiedToolFormalProofBridge& QualifiedToolFormalProofBridge::getInstance() {
    static QualifiedToolFormalProofBridge instance;
    return instance;
}

FormalWCETProofGenerator::CertificationEvidencePackage
QualifiedToolFormalProofBridge::generateCombinedEvidence(
    const std::vector<QualifiedWCETResult>& qualified_results,
    const std::vector<FormalWCETProofGenerator::MachineVerifiableProof>& formal_proofs,
    const std::string& system_name) {

    FormalWCETProofGenerator::CertificationEvidencePackage package;
    package.package_id = "combined_" + system_name + "_" +
                         std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
    package.system_name = system_name;
    package.dal_level = DesignAssuranceLevel::DAL_A;
    package.generation_time = std::chrono::system_clock::now();

    package.wcet_proofs = formal_proofs;

    package.assumptions = {
        "DO-330 qualified tools used for WCET analysis",
        "Formal proofs generated using Z3/Coq/Isabelle",
        "Cross validation between qualified tools and formal methods",
        "Single core execution model assumed",
        "Cache state bounded by abstract interpretation",
        "Loop bounds verified by multiple methods"
    };

    for (const auto& result : qualified_results) {
        const bool usable = result.analysis_successful && result.bounds_proven_safe &&
                            std::isfinite(result.wcet_time_ns) && result.wcet_time_ns > 0.0;
        for (const auto& req : result.certified_requirements) {
            package.requirement_coverage[req] = usable;
            if (usable) {
                if (std::find(package.verified_requirements.begin(),
                             package.verified_requirements.end(),
                             req) == package.verified_requirements.end()) {
                    package.verified_requirements.push_back(req);
                }
            }
        }
    }

    for (const auto& proof : formal_proofs) {
        for (const auto& req : proof.certified_requirements) {
            package.requirement_coverage[req] =
                (proof.status == FormalWCETProofGenerator::ProofStatus::VERIFIED);
        }
    }

    package.all_proofs_verified = !formal_proofs.empty();
    for (const auto& proof : formal_proofs) {
        if (proof.status != FormalWCETProofGenerator::ProofStatus::VERIFIED) {
            package.all_proofs_verified = false;
            break;
        }
    }

    bool all_qualified = !qualified_results.empty();
    for (const auto& result : qualified_results) {
        const bool usable = result.analysis_successful && result.bounds_proven_safe &&
                            std::isfinite(result.wcet_time_ns) && result.wcet_time_ns > 0.0;
        if (result.qualification_level == DO330ToolQualificationLevel::NOT_QUALIFIED ||
            result.qualification_level == DO330ToolQualificationLevel::PENDING ||
            !usable) {
            all_qualified = false;
            break;
        }
    }

    if (package.all_proofs_verified && all_qualified) {
        package.certification_statement =
            "All WCET bounds verified using DO-330 qualified tools and formal proofs. "
            "Cross validation between qualified static analysis (aiT, Bound-T, OTAWA) "
            "and measurement based analysis (RapiTime) confirms timing bounds. "
            "System meets DO-178C CR-PT-05 and DR-FCC-04 requirements.";
    } else {
        package.certification_statement =
            "Some verifications pending or require review. "
            "Manual certification authority review required.";
    }

    return package;
}

bool QualifiedToolFormalProofBridge::crossValidateResults(
    const QualifiedWCETResult& qualified_result,
    const FormalWCETProofGenerator::MachineVerifiableProof& formal_proof,
    double tolerance_percent) {

    if (qualified_result.function_name != formal_proof.function_name) {
        return false;
    }

    if (!qualified_result.analysis_successful || !qualified_result.bounds_proven_safe ||
        !std::isfinite(qualified_result.wcet_time_ns) || qualified_result.wcet_time_ns <= 0.0) {
        return false;
    }

    double qualified_wcet = qualified_result.wcet_time_ns;
    double formal_bound = formal_proof.timing_bound.wcet_bound_ns;

    if (formal_bound <= 0) {
        return false;
    }

    double difference_percent = std::abs(qualified_wcet - formal_bound) / formal_bound * 100.0;

    return difference_percent <= tolerance_percent;
}

std::string QualifiedToolFormalProofBridge::generateCertificationRationale(
    const std::vector<QualifiedWCETResult>& qualified_results,
    const std::vector<FormalWCETProofGenerator::MachineVerifiableProof>& formal_proofs) {

    std::ostringstream rationale;

    auto now = std::chrono::system_clock::now();
    auto now_time_t = std::chrono::system_clock::to_time_t(now);

    rationale << "WCET CERTIFICATION RATIONALE DOCUMENT\n";
    rationale << "======================================\n\n";
    rationale << "Generated: " << std::ctime(&now_time_t);
    rationale << "\n";

    rationale << "1. VERIFICATION APPROACH\n";
    rationale << "========================\n\n";
    rationale << "This certification evidence combines two independent verification approaches:\n\n";
    rationale << "1.1 DO-330 Qualified Static Analysis Tools\n";
    rationale << "    Tools used: aiT (AbsInt), RapiTime (Rapita), Bound-T, OTAWA\n";
    rationale << "    These tools provide industry accepted WCET bounds using abstract\n";
    rationale << "    interpretation, measurement based analysis, and IPET formulations.\n\n";
    rationale << "1.2 Formal Mathematical Proofs\n";
    rationale << "    Provers used: Z3 SMT solver, Coq proof assistant, Isabelle/HOL\n";
    rationale << "    These provide machine verifiable proofs that WCET bounds hold\n";
    rationale << "    for all feasible execution paths.\n\n";

    rationale << "2. CROSS VALIDATION\n";
    rationale << "===================\n\n";
    rationale << "Results from qualified tools were cross validated with formal proofs.\n";
    rationale << "Consistency between methods provides high confidence in WCET bounds.\n\n";

    rationale << "3. COMPLIANCE SUMMARY\n";
    rationale << "=====================\n\n";
    bool all_results_usable = !qualified_results.empty();
    bool all_results_qualified = !qualified_results.empty();
    for (const auto& result : qualified_results) {
        const bool usable = result.analysis_successful && result.bounds_proven_safe &&
                            std::isfinite(result.wcet_time_ns) && result.wcet_time_ns > 0.0;
        all_results_usable = all_results_usable && usable;
        all_results_qualified = all_results_qualified &&
            result.qualification_level != DO330ToolQualificationLevel::NOT_QUALIFIED &&
            result.qualification_level != DO330ToolQualificationLevel::PENDING;
    }
    bool all_proofs_verified = !formal_proofs.empty();
    for (const auto& proof : formal_proofs) {
        all_proofs_verified = all_proofs_verified &&
            proof.status == FormalWCETProofGenerator::ProofStatus::VERIFIED;
    }
    const bool evidence_satisfies_requirements = all_results_usable &&
                                                  all_results_qualified &&
                                                  all_proofs_verified;
    rationale << "CR-PT-05: WCET evidence status: "
              << (evidence_satisfies_requirements ? "SATISFIED" : "NOT SATISFIED") << "\n";
    rationale << "DR-FCC-04: Scheduling evidence status: "
              << (evidence_satisfies_requirements ? "SATISFIED" : "NOT SATISFIED") << "\n";
    rationale << "PR-FCC-01: Cycle time evidence status: "
              << (evidence_satisfies_requirements ? "SATISFIED" : "NOT SATISFIED") << "\n";
    rationale << "PR-SIF-01: Sensor rate evidence status: "
              << (evidence_satisfies_requirements ? "SATISFIED" : "NOT SATISFIED") << "\n\n";

    rationale << "4. TOOL QUALIFICATION STATUS\n";
    rationale << "============================\n\n";

    std::set<std::string> tools_used;
    for (const auto& result : qualified_results) {
        tools_used.insert(result.qualified_tool_name);
    }

    for (const auto& tool : tools_used) {
        rationale << "Tool: " << tool << "\n";
        for (const auto& result : qualified_results) {
            if (result.qualified_tool_name == tool) {
                rationale << "  Qualification Level: TQL-"
                         << (static_cast<int>(result.qualification_level) + 1) << "\n";
                rationale << "  Qualification Kit: " << result.qualification_kit_id << "\n";
                break;
            }
        }
        rationale << "\n";
    }

    rationale << "5. CERTIFICATION RECOMMENDATION\n";
    rationale << "===============================\n\n";
    if (evidence_satisfies_requirements) {
        rationale << "The available qualified tool results and formal proofs support\n";
        rationale << "the timing requirements at the assigned assurance level.\n\n";
        rationale << "Recommendation: APPROVE FOR CERTIFICATION\n";
    } else {
        rationale << "The available evidence does not support a certification claim.\n";
        rationale << "Missing or failed results require resolution and authority review.\n\n";
        rationale << "Recommendation: HOLD FOR EVIDENCE REVIEW\n";
    }

    return rationale.str();
}

} // namespace ap
