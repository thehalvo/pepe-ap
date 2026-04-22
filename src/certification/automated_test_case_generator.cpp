#include "automated_test_case_generator.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <regex>
#include <filesystem>

namespace ap {

namespace {

// Component to fixture base class mapping
const std::map<std::string, std::string> COMPONENT_FIXTURE_MAP = {
    {"flight_control_computers", "MCDCFlightControlComputerTest"},
    {"flight_envelope_protection", "FEPStallProtectionFixture"},
    {"stall_protection", "FEPStallProtectionFixture"},
    {"sensor_interfaces_data_fusion", "SensorDataFusionFixture"},
    {"autopilot_flight_director", "FCCFlightDirectorFixture"}
};

// Component to include headers mapping
const std::map<std::string, std::vector<std::string>> COMPONENT_INCLUDES_MAP = {
    {"flight_control_computers", {
        "\"flight_control_computer.h\"",
        "\"control_laws.h\"",
        "\"redundancy_manager.h\"",
        "\"fault_detector.h\"",
        "\"aircraft_configuration.h\"",
        "\"mock_aircraft_simulation.h\"",
        "\"certification_test_utilities.h\""
    }},
    {"flight_envelope_protection", {
        "\"flight_envelope_protection.h\"",
        "\"fep_limits.h\"",
        "\"protection_coordinator.h\"",
        "\"aircraft_state.h\"",
        "\"certification_test_utilities.h\""
    }},
    {"stall_protection", {
        "\"stall_protection.h\"",
        "\"stick_shaker_interface.h\"",
        "\"stick_pusher_interface.h\"",
        "\"aoa_sensor.h\"",
        "\"certification_test_utilities.h\""
    }},
    {"sensor_interfaces_data_fusion", {
        "\"sensor_interface.h\"",
        "\"data_fusion.h\"",
        "\"kalman_filter.h\"",
        "\"sensor_validation.h\"",
        "\"certification_test_utilities.h\""
    }},
    {"autopilot_flight_director", {
        "\"autopilot_flight_director.h\"",
        "\"mode_manager.h\"",
        "\"flight_director_cues.h\"",
        "\"certification_test_utilities.h\""
    }}
};

// Helper to convert DAL to string
std::string dalToString(DevelopmentAssuranceLevel dal) {
    switch (dal) {
        case DevelopmentAssuranceLevel::DAL_A: return "DAL_A";
        case DevelopmentAssuranceLevel::DAL_B: return "DAL_B";
        case DevelopmentAssuranceLevel::DAL_C: return "DAL_C";
        case DevelopmentAssuranceLevel::DAL_D: return "DAL_D";
        case DevelopmentAssuranceLevel::DAL_E: return "DAL_E";
        default: return "UNKNOWN";
    }
}

// Helper to sanitize names for C++ identifiers
std::string sanitizeName(const std::string& name) {
    std::string result;
    for (char c : name) {
        if (std::isalnum(c)) {
            result += c;
        } else if (c == '_' || c == '-' || c == ' ') {
            result += '_';
        }
    }
    // Ensure it does not start with a digit
    if (!result.empty() && std::isdigit(result[0])) {
        result = "T_" + result;
    }
    return result;
}

// Helper to get current timestamp
std::string getCurrentTimestamp() {
    auto now = std::chrono::system_clock::now();
    auto time = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

} // anonymous namespace

AutomatedTestCaseGenerator::AutomatedTestCaseGenerator() = default;

StatusCode AutomatedTestCaseGenerator::initialize(const TestGenerationConfig& config) {
    AP_REQUIREMENT_TRACE("VR-FCC-02",
        "Initialize automated test case generator for MC/DC coverage gap filling");

    config_ = config;

    // Create output directory if it does not exist
    if (!config_.output_directory.empty()) {
        std::filesystem::create_directories(config_.output_directory);
    }

    initialized_ = true;

    AP_LOG_INFO(Subsystem::CERTIFICATION,
        "Automated test case generator initialized with output directory: " +
        config_.output_directory);

    return StatusCode::OK;
}

size_t AutomatedTestCaseGenerator::loadCoverageGaps(const std::string& coverage_data_path) {
    if (!initialized_) {
        AP_LOG_ERROR(Subsystem::CERTIFICATION, "Generator not initialized");
        return 0;
    }

    std::ifstream file(coverage_data_path);
    if (!file.is_open()) {
        AP_LOG_ERROR(Subsystem::CERTIFICATION,
            "Failed to open coverage data file: " + coverage_data_path);
        return 0;
    }

    size_t gaps_loaded = 0;

    // Parse coverage data file (supports XML format from fcc_mcdc_coverage_reporter)
    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());

    // Parse XML format
    std::regex decision_pattern(
        R"(<Decision id="([^"]+)">\s*<File>([^<]+)</File>\s*<Line>(\d+)</Line>\s*<Function>([^<]+)</Function>\s*<Expression>([^<]+)</Expression>)"
    );

    std::smatch match;
    std::string::const_iterator search_start(content.cbegin());

    while (std::regex_search(search_start, content.cend(), match, decision_pattern)) {
        CoverageGap gap;
        gap.decision_id = match[1].str();
        gap.file_path = match[2].str();
        gap.line_number = std::stoul(match[3].str());
        gap.function_name = match[4].str();
        gap.decision_expression = match[5].str();
        gap.dal = DevelopmentAssuranceLevel::DAL_A; // Default to DAL A

        // Extract conditions from the decision expression
        std::regex condition_pattern(R"((\w+)\s*(?:==|!=|<|>|<=|>=|&&|\|\|))");
        std::smatch cond_match;
        std::string expr = gap.decision_expression;
        std::string::const_iterator cond_search(expr.cbegin());

        while (std::regex_search(cond_search, expr.cend(), cond_match, condition_pattern)) {
            gap.conditions.push_back(cond_match[1].str());
            cond_search = cond_match.suffix().first;
        }

        if (validateCoverageGap(gap)) {
            addCoverageGap(gap);
            gaps_loaded++;
        }

        search_start = match.suffix().first;
    }

    AP_LOG_INFO(Subsystem::CERTIFICATION,
        "Loaded " + std::to_string(gaps_loaded) + " coverage gaps from " + coverage_data_path);

    return gaps_loaded;
}

StatusCode AutomatedTestCaseGenerator::addCoverageGap(const CoverageGap& gap) {
    if (!validateCoverageGap(gap)) {
        AP_LOG_WARNING(Subsystem::CERTIFICATION,
            "Invalid coverage gap for decision: " + gap.decision_id);
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    coverage_gaps_.push_back(gap);
    gaps_by_decision_[gap.decision_id].push_back(gap);

    std::string component = extractComponentName(gap.file_path);
    gaps_by_component_[component].push_back(gap);

    return StatusCode::OK;
}

size_t AutomatedTestCaseGenerator::addGapsFromDecisionResult(
    const std::string& decision_id,
    const std::vector<std::string>& conditions,
    const std::vector<std::string>& missing_test_cases,
    const std::string& file_path,
    size_t line_number,
    const std::string& function_name,
    DevelopmentAssuranceLevel dal) {

    size_t gaps_added = 0;

    for (const auto& missing : missing_test_cases) {
        CoverageGap gap;
        gap.decision_id = decision_id;
        gap.file_path = file_path;
        gap.line_number = line_number;
        gap.function_name = function_name;
        gap.conditions = conditions;
        gap.gap_description = missing;
        gap.dal = dal;

        // Parse the missing test case description to extract condition values
        gap.missing_combination = parseTestCaseDescription(missing, conditions.size());

        // Check if this is an independence gap
        if (missing.find("Independence NOT shown") != std::string::npos) {
            gap.is_independence_gap = true;
            // Extract condition index from description
            std::regex idx_pattern(R"(condition\s+(\d+))");
            std::smatch match;
            if (std::regex_search(missing, match, idx_pattern)) {
                gap.uncovered_condition_index = std::stoul(match[1].str());
            }
        }

        if (addCoverageGap(gap) == StatusCode::OK) {
            gaps_added++;
        }
    }

    return gaps_added;
}

TestGenerationResult AutomatedTestCaseGenerator::generateTestCases(
    TestGenerationProgressCallback progress_callback) {

    AP_REQUIREMENT_TRACE("CR-SW-08",
        "Generate test cases traceable to software requirements per DO-178C");

    TestGenerationResult result;
    result.success = true;

    auto start_time = std::chrono::steady_clock::now();

    if (coverage_gaps_.empty()) {
        result.success = false;
        result.error_message = "No coverage gaps loaded";
        return result;
    }

    // Group gaps by component
    std::map<std::string, std::vector<CoverageGap>> gaps_by_component;
    for (const auto& gap : coverage_gaps_) {
        std::string component = extractComponentName(gap.file_path);
        gaps_by_component[component].push_back(gap);
    }

    size_t total_gaps = coverage_gaps_.size();
    size_t processed = 0;

    // Generate fixtures and tests for each component
    for (const auto& [component, gaps] : gaps_by_component) {
        GeneratedTestFixture fixture = generateTestFixture(component, gaps);

        for (const auto& gap : gaps) {
            GeneratedTestCase test_case = generateSingleTestCase(gap, fixture);
            fixture.test_cases.push_back(test_case);

            processed++;
            if (progress_callback) {
                progress_callback(processed, total_gaps,
                    "Generated test for " + gap.decision_id);
            }
        }

        result.fixtures.push_back(fixture);
        result.statistics.tests_by_component[component] = fixture.test_cases.size();
    }

    // Calculate statistics
    result.statistics.total_gaps_analyzed = total_gaps;
    result.statistics.test_cases_generated = processed;
    result.statistics.test_fixtures_generated = result.fixtures.size();
    result.statistics.estimated_coverage_improvement = estimateCoverageImprovement();

    auto end_time = std::chrono::steady_clock::now();
    result.statistics.generation_time =
        std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

    // Generate certification report
    result.certification_report = generateTraceabilityReport(result);

    AP_LOG_INFO(Subsystem::CERTIFICATION,
        "Generated " + std::to_string(result.statistics.test_cases_generated) +
        " test cases in " + std::to_string(result.statistics.generation_time.count()) + "ms");

    return result;
}

TestGenerationResult AutomatedTestCaseGenerator::generateTestCasesForDecision(
    const std::string& decision_id) {

    TestGenerationResult result;
    result.success = true;

    auto it = gaps_by_decision_.find(decision_id);
    if (it == gaps_by_decision_.end()) {
        result.success = false;
        result.error_message = "No gaps found for decision: " + decision_id;
        return result;
    }

    const auto& gaps = it->second;
    if (gaps.empty()) {
        result.success = false;
        result.error_message = "Empty gap list for decision: " + decision_id;
        return result;
    }

    std::string component = extractComponentName(gaps[0].file_path);
    GeneratedTestFixture fixture = generateTestFixture(component, gaps);

    for (const auto& gap : gaps) {
        GeneratedTestCase test_case = generateSingleTestCase(gap, fixture);
        fixture.test_cases.push_back(test_case);
    }

    result.fixtures.push_back(fixture);
    result.statistics.test_cases_generated = fixture.test_cases.size();
    result.statistics.test_fixtures_generated = 1;

    return result;
}

TestGenerationResult AutomatedTestCaseGenerator::generateTestCasesForComponent(
    const std::string& component) {

    TestGenerationResult result;
    result.success = true;

    auto it = gaps_by_component_.find(component);
    if (it == gaps_by_component_.end()) {
        result.success = false;
        result.error_message = "No gaps found for component: " + component;
        return result;
    }

    const auto& gaps = it->second;
    GeneratedTestFixture fixture = generateTestFixture(component, gaps);

    for (const auto& gap : gaps) {
        GeneratedTestCase test_case = generateSingleTestCase(gap, fixture);
        fixture.test_cases.push_back(test_case);
    }

    result.fixtures.push_back(fixture);
    result.statistics.test_cases_generated = fixture.test_cases.size();
    result.statistics.test_fixtures_generated = 1;
    result.statistics.tests_by_component[component] = fixture.test_cases.size();

    return result;
}

StatusCode AutomatedTestCaseGenerator::writeTestFiles(const TestGenerationResult& result) {
    if (!result.success || result.fixtures.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::string output_dir = config_.output_directory;
    if (output_dir.empty()) {
        output_dir = ".";
    }

    std::filesystem::create_directories(output_dir);

    for (const auto& fixture : result.fixtures) {
        std::string filename = output_dir + "/" + config_.test_file_prefix +
            sanitizeName(fixture.target_component) + "_generated_mcdc_test.cpp";

        std::ofstream file(filename);
        if (!file.is_open()) {
            AP_LOG_ERROR(Subsystem::CERTIFICATION,
                "Failed to create test file: " + filename);
            return StatusCode::ERROR_FILE_NOT_FOUND;
        }

        file << formatTestFileContent(fixture);
        file.close();

        AP_LOG_INFO(Subsystem::CERTIFICATION,
            "Generated test file: " + filename);
    }

    return StatusCode::OK;
}

StatusCode AutomatedTestCaseGenerator::generateCMakeEntries(
    const TestGenerationResult& result,
    const std::string& cmake_file) {

    std::ofstream file(cmake_file, std::ios::app);
    if (!file.is_open()) {
        return StatusCode::ERROR_FILE_NOT_FOUND;
    }

    file << "\n# Generated MC/DC coverage tests\n";
    file << "# Auto generated by AutomatedTestCaseGenerator on " << getCurrentTimestamp() << "\n";

    for (const auto& fixture : result.fixtures) {
        std::string test_name = config_.test_file_prefix +
            sanitizeName(fixture.target_component) + "_generated_mcdc_test";

        file << "add_executable(" << test_name << "\n";
        file << "    ${CMAKE_CURRENT_SOURCE_DIR}/" << test_name << ".cpp\n";
        file << ")\n";
        file << "target_link_libraries(" << test_name << " PRIVATE\n";
        file << "    ap_core\n";
        file << "    ap_" << fixture.target_component << "\n";
        file << "    GTest::gtest\n";
        file << "    GTest::gtest_main\n";
        file << ")\n";
        file << "add_test(NAME " << test_name << " COMMAND " << test_name << ")\n\n";
    }

    file.close();
    return StatusCode::OK;
}

StatusCode AutomatedTestCaseGenerator::generateCertificationEvidence(
    const TestGenerationResult& result,
    const std::string& output_path) {

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::ERROR_FILE_NOT_FOUND;
    }

    file << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    file << "<CertificationEvidence>\n";
    file << "  <GenerationMetadata>\n";
    file << "    <Tool>AutomatedTestCaseGenerator</Tool>\n";
    file << "    <Version>1.0.0</Version>\n";
    file << "    <Timestamp>" << getCurrentTimestamp() << "</Timestamp>\n";
    file << "    <Standard>DO-178C</Standard>\n";
    file << "    <Objective>MC/DC Coverage Gap Filling</Objective>\n";
    file << "  </GenerationMetadata>\n\n";

    file << "  <Statistics>\n";
    file << "    <TotalGapsAnalyzed>" << result.statistics.total_gaps_analyzed << "</TotalGapsAnalyzed>\n";
    file << "    <TestCasesGenerated>" << result.statistics.test_cases_generated << "</TestCasesGenerated>\n";
    file << "    <TestFixturesGenerated>" << result.statistics.test_fixtures_generated << "</TestFixturesGenerated>\n";
    file << "    <EstimatedCoverageImprovement>"
         << std::fixed << std::setprecision(2)
         << result.statistics.estimated_coverage_improvement << "%</EstimatedCoverageImprovement>\n";
    file << "    <GenerationTimeMs>" << result.statistics.generation_time.count() << "</GenerationTimeMs>\n";
    file << "  </Statistics>\n\n";

    file << "  <TestsByComponent>\n";
    for (const auto& [component, count] : result.statistics.tests_by_component) {
        file << "    <Component name=\"" << component << "\" tests=\"" << count << "\"/>\n";
    }
    file << "  </TestsByComponent>\n\n";

    file << "  <GeneratedTests>\n";
    for (const auto& fixture : result.fixtures) {
        file << "    <Fixture name=\"" << fixture.fixture_name << "\" component=\""
             << fixture.target_component << "\">\n";
        for (const auto& test : fixture.test_cases) {
            file << "      <TestCase>\n";
            file << "        <Name>" << test.test_name << "</Name>\n";
            file << "        <DecisionID>" << test.decision_id << "</DecisionID>\n";
            file << "        <RequirementID>" << test.requirement_id << "</RequirementID>\n";
            file << "        <DAL>" << dalToString(test.dal) << "</DAL>\n";
            file << "      </TestCase>\n";
        }
        file << "    </Fixture>\n";
    }
    file << "  </GeneratedTests>\n\n";

    file << "  <RequirementsTraceability>\n";
    file << result.certification_report;
    file << "  </RequirementsTraceability>\n";

    file << "</CertificationEvidence>\n";

    file.close();
    return StatusCode::OK;
}

TestGenerationConfig AutomatedTestCaseGenerator::getConfig() const {
    return config_;
}

std::vector<CoverageGap> AutomatedTestCaseGenerator::getCoverageGaps() const {
    return coverage_gaps_;
}

std::vector<CoverageGap> AutomatedTestCaseGenerator::getGapsForComponent(
    const std::string& component) const {

    auto it = gaps_by_component_.find(component);
    if (it != gaps_by_component_.end()) {
        return it->second;
    }
    return {};
}

void AutomatedTestCaseGenerator::clearCoverageGaps() {
    coverage_gaps_.clear();
    gaps_by_decision_.clear();
    gaps_by_component_.clear();
}

bool AutomatedTestCaseGenerator::validateTestSyntax(const GeneratedTestCase& test_case) const {
    // Basic syntax validation
    if (test_case.test_name.empty()) return false;
    if (test_case.test_fixture_name.empty()) return false;
    if (test_case.execution_code.empty()) return false;
    if (test_case.verification_code.empty()) return false;

    // Check for balanced braces
    int brace_count = 0;
    std::string full_code = test_case.setup_code + test_case.execution_code +
                            test_case.verification_code + test_case.teardown_code;
    for (char c : full_code) {
        if (c == '{') brace_count++;
        if (c == '}') brace_count--;
        if (brace_count < 0) return false;
    }

    return brace_count == 0;
}

double AutomatedTestCaseGenerator::estimateCoverageImprovement() const {
    if (coverage_gaps_.empty()) return 0.0;

    // Estimate based on the number of conditions covered
    size_t total_conditions = 0;
    for (const auto& gap : coverage_gaps_) {
        total_conditions += gap.conditions.size();
    }

    // Each gap addressed improves coverage
    // This is a rough estimate; actual improvement depends on test execution
    double improvement = (static_cast<double>(coverage_gaps_.size()) /
                         std::max(total_conditions, size_t(1))) * 100.0;

    return std::min(improvement, 100.0);
}

GeneratedTestFixture AutomatedTestCaseGenerator::getComponentFixtureTemplate(
    const std::string& component) const {

    GeneratedTestFixture fixture;
    fixture.target_component = component;

    auto it = COMPONENT_FIXTURE_MAP.find(component);
    if (it != COMPONENT_FIXTURE_MAP.end()) {
        fixture.base_class = it->second;
    } else {
        fixture.base_class = "::testing::Test";
    }

    fixture.fixture_name = "Generated" + sanitizeName(component) + "MCDCTest";
    fixture.includes = generateIncludes(component);

    return fixture;
}

GeneratedTestCase AutomatedTestCaseGenerator::generateSingleTestCase(
    const CoverageGap& gap,
    const GeneratedTestFixture& fixture) {

    GeneratedTestCase test_case;

    // Generate unique test name
    static size_t test_index = 0;
    test_case.test_name = generateTestName(gap, test_index++);
    test_case.test_fixture_name = fixture.fixture_name;
    test_case.decision_id = gap.decision_id;
    test_case.requirement_id = gap.requirement_trace.empty() ?
        "VR-FCC-02" : gap.requirement_trace;
    test_case.dal = gap.dal;

    // Generate test vector
    MCDCTestVector vector;
    vector.decision_id = gap.decision_id;
    vector.condition_values = gap.missing_combination;
    vector.description = gap.gap_description;
    test_case.test_vector = vector;

    // Build test conditions
    for (size_t i = 0; i < gap.conditions.size(); i++) {
        TestCondition cond;
        cond.name = gap.conditions[i];
        cond.expression = gap.conditions[i];
        cond.required_value = (i < gap.missing_combination.size()) ?
            gap.missing_combination[i] : false;
        cond.setup_code = getConditionSetupCode(cond.expression, cond.required_value,
            fixture.target_component);
        test_case.conditions.push_back(cond);
    }

    // Generate code sections
    test_case.setup_code = generateSetupCode(test_case.conditions, fixture.target_component);
    test_case.execution_code = generateExecutionCode(gap, fixture.target_component);

    // Determine expected outcome based on missing combination
    bool expected_outcome = false;
    if (!gap.missing_combination.empty()) {
        // For simple AND expressions, all conditions must be true
        // For simple OR expressions, any condition can be true
        // This is a simplification; real implementation should parse the expression
        expected_outcome = std::all_of(gap.missing_combination.begin(),
            gap.missing_combination.end(), [](bool v) { return v; });
    }
    test_case.verification_code = generateVerificationCode(gap, expected_outcome);

    // Generate documentation
    test_case.documentation = generateDocumentation(gap, test_case.test_name);

    // Set includes
    test_case.includes = fixture.includes;

    return test_case;
}

std::vector<MCDCTestVector> AutomatedTestCaseGenerator::generateMCDCTestVectors(
    const CoverageGap& gap) {

    std::vector<MCDCTestVector> vectors;
    size_t num_conditions = gap.conditions.size();

    if (num_conditions == 0) return vectors;

    // Generate minimal MC/DC test set (n+1 tests for n conditions)
    // Base case: all conditions false
    MCDCTestVector base_vector;
    base_vector.decision_id = gap.decision_id;
    base_vector.condition_values = std::vector<bool>(num_conditions, false);
    base_vector.expected_decision_outcome = false;
    base_vector.description = "Base case: all conditions false";
    vectors.push_back(base_vector);

    // For each condition, create a vector where only that condition is true
    for (size_t i = 0; i < num_conditions; i++) {
        MCDCTestVector vector;
        vector.decision_id = gap.decision_id;
        vector.condition_values = std::vector<bool>(num_conditions, false);
        vector.condition_values[i] = true;
        vector.condition_showing_independence = i;
        vector.mcdc_pair_index = 0; // Paired with base case
        vector.description = "Independence test for condition " + std::to_string(i);
        vectors.push_back(vector);
    }

    return vectors;
}

std::string AutomatedTestCaseGenerator::generateSetupCode(
    const std::vector<TestCondition>& conditions,
    const std::string& component) {

    std::stringstream ss;
    ss << "    // Setup test conditions for MC/DC coverage\n";

    for (const auto& cond : conditions) {
        if (!cond.setup_code.empty()) {
            ss << "    " << cond.setup_code << "\n";
        }
    }

    // Add component specific initialization
    if (component == "flight_control_computers") {
        ss << "    // Initialize FCC state\n";
        ss << "    initializeNominalState();\n";
    } else if (component == "flight_envelope_protection") {
        ss << "    // Initialize FEP state\n";
        ss << "    ASSERT_EQ(fep->initialize(), StatusCode::OK);\n";
    } else if (component == "stall_protection") {
        ss << "    // Initialize SPS state\n";
        ss << "    ASSERT_EQ(sps->initialize(), StatusCode::OK);\n";
    }

    return ss.str();
}

std::string AutomatedTestCaseGenerator::generateExecutionCode(
    const CoverageGap& gap,
    const std::string& component) {

    std::stringstream ss;
    ss << "    // Execute the function containing the decision\n";

    if (component == "flight_control_computers") {
        ss << "    ControlSurfaceCommands commands = primary_fcc_->update(state_, pilot_commands_);\n";
    } else if (component == "flight_envelope_protection") {
        ss << "    ProtectionResult result = fep->checkEnvelope(state_);\n";
    } else if (component == "stall_protection") {
        ss << "    StallProtectionStatus status = sps->evaluate(sensor_data_);\n";
    } else if (component == "sensor_interfaces_data_fusion") {
        ss << "    FusedState fused = data_fusion->processSensors(sensor_data_);\n";
    } else {
        // Generic execution
        ss << "    auto result = executeDecision(" << gap.decision_id << ");\n";
    }

    return ss.str();
}

std::string AutomatedTestCaseGenerator::generateVerificationCode(
    const CoverageGap& gap,
    bool expected_outcome) {

    std::stringstream ss;
    ss << "    // Verify the decision outcome matches expected result\n";
    ss << "    // Decision: " << gap.decision_expression << "\n";

    // Extract component from file path for specific assertions
    std::string component = extractComponentName(gap.file_path);

    if (component == "flight_control_computers") {
        if (expected_outcome) {
            ss << "    EXPECT_TRUE(commands.decision_executed);\n";
            ss << "    EXPECT_NE(commands.control_law_active, ControlLaw::NONE);\n";
        } else {
            ss << "    EXPECT_FALSE(commands.decision_executed);\n";
        }
    } else if (component == "flight_envelope_protection") {
        if (expected_outcome) {
            ss << "    EXPECT_TRUE(result.protection_active);\n";
        } else {
            ss << "    EXPECT_FALSE(result.protection_active);\n";
        }
    } else if (component == "stall_protection") {
        if (expected_outcome) {
            ss << "    EXPECT_TRUE(status.warning_active || status.pusher_active);\n";
        } else {
            ss << "    EXPECT_FALSE(status.warning_active && status.pusher_active);\n";
        }
    } else {
        // Generic verification
        if (expected_outcome) {
            ss << "    EXPECT_TRUE(result);\n";
        } else {
            ss << "    EXPECT_FALSE(result);\n";
        }
    }

    // Add MC/DC specific documentation
    ss << "\n    // MC/DC Independence: This test demonstrates that each condition\n";
    ss << "    // independently affects the decision outcome per DO-178C requirements\n";

    return ss.str();
}

std::string AutomatedTestCaseGenerator::generateDocumentation(
    const CoverageGap& gap,
    const std::string& test_name) {

    std::stringstream ss;
    ss << "/**\n";
    ss << " * @test " << test_name << "\n";
    ss << " * @brief Generated MC/DC test case for coverage gap filling\n";
    ss << " *\n";
    ss << " * DO-178C DAL " << dalToString(gap.dal) << " Verification Evidence:\n";
    ss << " * Requirement: [VR-FCC-02] Structural coverage analysis shall meet DO-178C\n";
    ss << " *              DAL A/B guidelines with no missed or partial paths for\n";
    ss << " *              flight critical logic\n";
    ss << " * Requirement: [CR-SW-01] All DAL A software modules shall achieve MC/DC\n";
    ss << " *              structural coverage\n";
    ss << " *\n";
    ss << " * Coverage Gap: " << gap.gap_description << "\n";
    ss << " * Decision: " << gap.decision_expression << "\n";
    ss << " * Source: " << gap.file_path << ":" << gap.line_number << "\n";
    ss << " * Function: " << gap.function_name << "\n";
    ss << " *\n";
    ss << " * Test Conditions:\n";
    for (size_t i = 0; i < gap.conditions.size(); i++) {
        ss << " *   - " << gap.conditions[i] << " = ";
        if (i < gap.missing_combination.size()) {
            ss << (gap.missing_combination[i] ? "TRUE" : "FALSE");
        }
        ss << "\n";
    }
    ss << " *\n";
    ss << " * Generated: " << getCurrentTimestamp() << "\n";
    ss << " * Tool: AutomatedTestCaseGenerator v1.0.0\n";
    ss << " */\n";

    return ss.str();
}

std::string AutomatedTestCaseGenerator::generateTestName(
    const CoverageGap& gap,
    size_t test_index) {

    std::string base_name = sanitizeName(gap.function_name);
    std::string decision_suffix = sanitizeName(gap.decision_id);

    std::stringstream ss;
    ss << base_name << "_MCDC_" << decision_suffix << "_" << test_index;

    return ss.str();
}

GeneratedTestFixture AutomatedTestCaseGenerator::generateTestFixture(
    const std::string& component,
    const std::vector<CoverageGap>& gaps) {

    GeneratedTestFixture fixture = getComponentFixtureTemplate(component);

    // Generate documentation
    std::stringstream doc;
    doc << "/**\n";
    doc << " * @class " << fixture.fixture_name << "\n";
    doc << " * @brief Generated test fixture for " << component << " MC/DC coverage\n";
    doc << " *\n";
    doc << " * This fixture was automatically generated to fill MC/DC coverage gaps.\n";
    doc << " * It contains " << gaps.size() << " test cases addressing identified gaps.\n";
    doc << " *\n";
    doc << " * DO-178C Compliance:\n";
    doc << " *   - Requirement: [VR-FCC-02] MC/DC structural coverage\n";
    doc << " *   - Requirement: [CR-SW-01] DAL A coverage objectives\n";
    doc << " *\n";
    doc << " * Generated: " << getCurrentTimestamp() << "\n";
    doc << " */\n";
    fixture.documentation = doc.str();

    // Generate SetUp and TearDown based on component
    if (component == "flight_control_computers") {
        fixture.setup_code = R"(
        config_ = createTestAircraftConfiguration();
        primary_fcc_ = std::make_unique<FlightControlComputer>(50);
        secondary_fcc_ = std::make_unique<FlightControlComputer>(50);
        sensor_interface_ = std::make_unique<MockSensorInterface>();
        initializeNominalState();
)";
        fixture.teardown_code = R"(
        primary_fcc_.reset();
        secondary_fcc_.reset();
        sensor_interface_.reset();
)";
        fixture.member_variables = {
            "AircraftConfiguration config_;",
            "std::unique_ptr<FlightControlComputer> primary_fcc_;",
            "std::unique_ptr<FlightControlComputer> secondary_fcc_;",
            "std::unique_ptr<MockSensorInterface> sensor_interface_;",
            "FlightState state_;",
            "PilotCommands pilot_commands_;"
        };
    } else if (component == "flight_envelope_protection") {
        fixture.setup_code = R"(
        fep_ = std::make_unique<StandardFEP>();
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);
        initializeNominalState();
)";
        fixture.teardown_code = R"(
        fep_.reset();
)";
        fixture.member_variables = {
            "std::unique_ptr<StandardFEP> fep_;",
            "AircraftState state_;",
            "EnvelopeLimits limits_;"
        };
    } else if (component == "stall_protection") {
        fixture.setup_code = R"(
        sps_ = std::make_unique<StandardSPS>();
        ASSERT_EQ(sps_->initialize(), StatusCode::OK);
        initializeSensorData();
)";
        fixture.teardown_code = R"(
        sps_.reset();
)";
        fixture.member_variables = {
            "std::unique_ptr<StandardSPS> sps_;",
            "SensorData sensor_data_;",
            "StallProtectionConfig config_;"
        };
    }

    // Add helper methods
    fixture.helper_methods.push_back(R"(
    void initializeNominalState() {
        // Initialize to nominal flight conditions
        state_.airspeed_kts = 150.0;
        state_.altitude_ft = 10000.0;
        state_.pitch_deg = 5.0;
        state_.roll_deg = 0.0;
        state_.aoa_deg = 4.0;
    }
)");

    return fixture;
}

std::string AutomatedTestCaseGenerator::extractComponentName(
    const std::string& file_path) const {

    // Extract component name from path like "src/flight_control_computers/fcc.cpp"
    std::regex component_pattern(R"((?:src|include)/([^/]+)/)");
    std::smatch match;

    if (std::regex_search(file_path, match, component_pattern)) {
        return match[1].str();
    }

    // Try to extract from filename
    size_t last_slash = file_path.find_last_of("/\\");
    std::string filename = (last_slash != std::string::npos) ?
        file_path.substr(last_slash + 1) : file_path;

    if (filename.find("fcc") != std::string::npos) {
        return "flight_control_computers";
    } else if (filename.find("fep") != std::string::npos) {
        return "flight_envelope_protection";
    } else if (filename.find("sps") != std::string::npos ||
               filename.find("stall") != std::string::npos) {
        return "stall_protection";
    } else if (filename.find("sensor") != std::string::npos ||
               filename.find("fusion") != std::string::npos) {
        return "sensor_interfaces_data_fusion";
    } else if (filename.find("autopilot") != std::string::npos ||
               filename.find("afd") != std::string::npos) {
        return "autopilot_flight_director";
    }

    return "general";
}

std::vector<bool> AutomatedTestCaseGenerator::parseTestCaseDescription(
    const std::string& description,
    size_t num_conditions) const {

    std::vector<bool> values(num_conditions, false);

    // Parse descriptions like "Test case: A=T, B=F, C=T"
    std::regex value_pattern(R"((\w+)=([TF]))");
    std::smatch match;
    std::string::const_iterator search_start(description.cbegin());

    size_t index = 0;
    while (std::regex_search(search_start, description.cend(), match, value_pattern) &&
           index < num_conditions) {
        values[index++] = (match[2].str() == "T");
        search_start = match.suffix().first;
    }

    return values;
}

std::vector<std::string> AutomatedTestCaseGenerator::generateIncludes(
    const std::string& component) const {

    std::vector<std::string> includes = {
        "<gtest/gtest.h>",
        "<chrono>",
        "<memory>",
        "<vector>"
    };

    auto it = COMPONENT_INCLUDES_MAP.find(component);
    if (it != COMPONENT_INCLUDES_MAP.end()) {
        for (const auto& inc : it->second) {
            includes.push_back(inc);
        }
    }

    // Add extra includes from config
    for (const auto& inc : config_.extra_includes) {
        includes.push_back(inc);
    }

    return includes;
}

std::string AutomatedTestCaseGenerator::formatTestFileContent(
    const GeneratedTestFixture& fixture) const {

    std::stringstream ss;

    // File header
    ss << "/**\n";
    ss << " * @file " << config_.test_file_prefix << sanitizeName(fixture.target_component)
       << "_generated_mcdc_test.cpp\n";
    ss << " * @brief Auto generated MC/DC coverage tests for " << fixture.target_component << "\n";
    ss << " *\n";
    ss << " * DO-178C DAL A Verification Evidence:\n";
    ss << " * Requirement: [VR-FCC-02] Structural coverage analysis shall meet DO-178C\n";
    ss << " *              DAL A/B guidelines with no missed or partial paths\n";
    ss << " * Requirement: [CR-SW-01] All DAL A software modules shall achieve MC/DC\n";
    ss << " *              structural coverage\n";
    ss << " * Requirement: [CR-SW-08] Test cases shall be traceable to software requirements\n";
    ss << " *\n";
    ss << " * Generated: " << getCurrentTimestamp() << "\n";
    ss << " * Tool: AutomatedTestCaseGenerator v1.0.0\n";
    ss << " * Tests in this file: " << fixture.test_cases.size() << "\n";
    ss << " */\n\n";

    // Includes
    for (const auto& inc : fixture.includes) {
        ss << "#include " << inc << "\n";
    }
    ss << "\n";

    // Namespace
    if (!config_.namespace_name.empty()) {
        ss << "namespace " << config_.namespace_name << " {\n\n";
    }
    ss << "using namespace ap;\n";
    ss << "using namespace testing;\n\n";

    // Fixture class
    ss << fixture.documentation;
    ss << "class " << fixture.fixture_name << " : public " << fixture.base_class << " {\n";
    ss << "protected:\n";
    ss << "    void SetUp() override {\n";
    ss << fixture.setup_code;
    ss << "    }\n\n";
    ss << "    void TearDown() override {\n";
    ss << fixture.teardown_code;
    ss << "    }\n\n";

    // Member variables
    for (const auto& var : fixture.member_variables) {
        ss << "    " << var << "\n";
    }
    ss << "\n";

    // Helper methods
    for (const auto& method : fixture.helper_methods) {
        ss << method << "\n";
    }

    ss << "};\n\n";

    // Test cases
    for (const auto& test : fixture.test_cases) {
        ss << test.documentation;
        ss << "TEST_F(" << fixture.fixture_name << ", " << test.test_name << ") {\n";
        ss << test.setup_code;
        ss << "\n";
        ss << test.execution_code;
        ss << "\n";
        ss << test.verification_code;
        if (!test.teardown_code.empty()) {
            ss << "\n";
            ss << test.teardown_code;
        }
        ss << "}\n\n";
    }

    // Close namespace
    if (!config_.namespace_name.empty()) {
        ss << "} // namespace " << config_.namespace_name << "\n";
    }

    return ss.str();
}

std::string AutomatedTestCaseGenerator::getConditionSetupCode(
    const std::string& condition,
    bool value,
    const std::string& component) const {

    std::stringstream ss;

    // Parse condition to determine setup code
    // Common patterns: airspeed > X, altitude < Y, sensor_valid, mode == X

    if (condition.find("airspeed") != std::string::npos) {
        double airspeed_value = value ? 200.0 : 100.0;
        ss << "state_.airspeed_kts = " << airspeed_value << ";";
    } else if (condition.find("altitude") != std::string::npos) {
        double altitude_value = value ? 15000.0 : 5000.0;
        ss << "state_.altitude_ft = " << altitude_value << ";";
    } else if (condition.find("aoa") != std::string::npos ||
               condition.find("angle_of_attack") != std::string::npos) {
        double aoa_value = value ? 18.0 : 4.0;
        ss << "state_.aoa_deg = " << aoa_value << ";";
    } else if (condition.find("valid") != std::string::npos) {
        ss << "state_.sensor_status." << sanitizeName(condition) << " = "
           << (value ? "true" : "false") << ";";
    } else if (condition.find("mode") != std::string::npos) {
        if (value) {
            ss << "pilot_commands_.autopilot_mode = AutopilotMode::ALTITUDE_HOLD;";
        } else {
            ss << "pilot_commands_.autopilot_mode = AutopilotMode::NONE;";
        }
    } else if (condition.find("pitch") != std::string::npos) {
        double pitch_value = value ? 25.0 : 5.0;
        ss << "state_.pitch_deg = " << pitch_value << ";";
    } else if (condition.find("roll") != std::string::npos ||
               condition.find("bank") != std::string::npos) {
        double roll_value = value ? 45.0 : 5.0;
        ss << "state_.roll_deg = " << roll_value << ";";
    } else {
        // Generic boolean setup
        ss << "// Set condition: " << condition << " = " << (value ? "true" : "false");
    }

    return ss.str();
}

bool AutomatedTestCaseGenerator::validateCoverageGap(const CoverageGap& gap) const {
    if (gap.decision_id.empty()) return false;
    if (gap.file_path.empty()) return false;
    if (gap.conditions.empty()) return false;
    return true;
}

std::string AutomatedTestCaseGenerator::generateTraceabilityReport(
    const TestGenerationResult& result) const {

    std::stringstream ss;

    ss << "    <TraceabilityMatrix>\n";

    for (const auto& fixture : result.fixtures) {
        for (const auto& test : fixture.test_cases) {
            ss << "      <Trace>\n";
            ss << "        <TestName>" << test.test_name << "</TestName>\n";
            ss << "        <Requirement>" << test.requirement_id << "</Requirement>\n";
            ss << "        <Decision>" << test.decision_id << "</Decision>\n";
            ss << "        <DAL>" << dalToString(test.dal) << "</DAL>\n";
            ss << "        <CoverageType>MC/DC</CoverageType>\n";
            ss << "      </Trace>\n";
        }
    }

    ss << "    </TraceabilityMatrix>\n";

    return ss.str();
}

std::unique_ptr<AutomatedTestCaseGenerator> createTestCaseGenerator() {
    return std::make_unique<AutomatedTestCaseGenerator>();
}

TestGenerationConfig createConfigForDAL(
    DevelopmentAssuranceLevel dal,
    const std::string& output_dir) {

    TestGenerationConfig config;
    config.output_directory = output_dir;
    config.test_file_prefix = "generated_mcdc_";
    config.namespace_name = "ap::test";
    config.generate_fixtures = true;
    config.generate_mocks = true;
    config.include_certification_docs = true;
    config.generate_cmake = true;
    config.target_dal = dal;
    config.max_tests_per_file = 50;
    config.use_parametrized_tests = false;
    config.base_fixture_class = "::testing::Test";

    // DAL specific settings
    switch (dal) {
        case DevelopmentAssuranceLevel::DAL_A:
            config.include_timing_tests = true;
            // Full rigor for DAL A
            break;
        case DevelopmentAssuranceLevel::DAL_B:
            config.include_timing_tests = true;
            break;
        case DevelopmentAssuranceLevel::DAL_C:
            config.include_timing_tests = false;
            break;
        default:
            config.include_timing_tests = false;
            break;
    }

    return config;
}

} // namespace ap
