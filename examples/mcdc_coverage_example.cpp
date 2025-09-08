#include "fcc_mcdc_coverage_reporter.h"
#include "mcdc_coverage_tool_adapter.h"
#include "logger.h"
#include <iostream>
#include <vector>

using namespace ap;

// Example function with decisions requiring MC/DC coverage
bool flightEnvelopeCheck(double altitude, double airspeed, double angle_of_attack, double bank_angle) {
    // Decision 1: Altitude limits (2 conditions)
    bool altitude_valid = (altitude >= 1000.0) && (altitude <= 45000.0);
    
    // Decision 2: Speed envelope (3 conditions)  
    bool speed_valid = (airspeed >= 60.0) && (airspeed <= 350.0) && (airspeed < (altitude * 0.01 + 250));
    
    // Decision 3: Attitude limits (4 conditions)
    bool attitude_valid = (angle_of_attack < 15.0) && (angle_of_attack > -5.0) && 
                         (bank_angle < 35.0) && (bank_angle > -35.0);
    
    // Decision 4: Combined safety check
    return altitude_valid && speed_valid && attitude_valid;
}

void demonstrateMCDCCoverage() {
    std::cout << "\n=== DO-178C MC/DC Coverage Demonstration ===\n\n";
    
    // Initialize coverage reporter
    FCCMCDCCoverageReporter reporter;
    reporter.initialize();
    
    // Register decisions for coverage tracking
    MCDCCoveragePoint altitude_decision;
    altitude_decision.file_path = __FILE__;
    altitude_decision.line_number = 12;  // Line of altitude_valid decision
    altitude_decision.function_name = "flightEnvelopeCheck";
    altitude_decision.decision_expression = "(altitude >= 1000.0) && (altitude <= 45000.0)";
    altitude_decision.conditions = {"altitude >= 1000.0", "altitude <= 45000.0"};
    altitude_decision.num_conditions = 2;
    altitude_decision.is_complex_decision = false;
    
    reporter.registerDecision("ALTITUDE_CHECK", altitude_decision);
    
    MCDCCoveragePoint speed_decision;
    speed_decision.file_path = __FILE__;
    speed_decision.line_number = 15;  // Line of speed_valid decision
    speed_decision.function_name = "flightEnvelopeCheck";
    speed_decision.decision_expression = "(airspeed >= 60.0) && (airspeed <= 350.0) && (airspeed < (altitude * 0.01 + 250))";
    speed_decision.conditions = {"airspeed >= 60.0", "airspeed <= 350.0", "airspeed < (altitude * 0.01 + 250)"};
    speed_decision.num_conditions = 3;
    speed_decision.is_complex_decision = true;
    
    reporter.registerDecision("SPEED_CHECK", speed_decision);
    
    // Test cases for MC/DC coverage
    struct TestCase {
        double altitude;
        double airspeed;
        double aoa;
        double bank;
        std::string description;
    };
    
    std::vector<TestCase> test_cases = {
        // MC/DC test cases for altitude decision
        {500.0, 150.0, 5.0, 10.0, "Below min altitude"},      // F,F -> F
        {1500.0, 150.0, 5.0, 10.0, "Valid altitude"},         // T,T -> T
        {50000.0, 150.0, 5.0, 10.0, "Above max altitude"},    // T,F -> F
        {1000.0, 150.0, 5.0, 10.0, "At min altitude"},        // T,T -> T (boundary)
        
        // MC/DC test cases for speed decision
        {15000.0, 50.0, 5.0, 10.0, "Below min speed"},        // F,T,T -> F
        {15000.0, 200.0, 5.0, 10.0, "Valid speed"},           // T,T,T -> T
        {15000.0, 360.0, 5.0, 10.0, "Above max speed"},       // T,F,T -> F
        {15000.0, 300.0, 5.0, 10.0, "High but valid speed"},  // T,T,F -> F
    };
    
    std::cout << "Executing MC/DC test cases...\n\n";
    
    // Execute test cases and record coverage
    for (size_t i = 0; i < test_cases.size(); i++) {
        const auto& tc = test_cases[i];
        
        // Execute function
        bool result = flightEnvelopeCheck(tc.altitude, tc.airspeed, tc.aoa, tc.bank);
        
        // Record altitude decision coverage
        std::vector<bool> altitude_conditions = {
            tc.altitude >= 1000.0,
            tc.altitude <= 45000.0
        };
        bool altitude_outcome = altitude_conditions[0] && altitude_conditions[1];
        
        auto altitude_test_id = reporter.recordTestExecution(
            "ALTITUDE_CHECK", altitude_conditions, altitude_outcome);
        
        // Record speed decision coverage
        std::vector<bool> speed_conditions = {
            tc.airspeed >= 60.0,
            tc.airspeed <= 350.0,
            tc.airspeed < (tc.altitude * 0.01 + 250)
        };
        bool speed_outcome = speed_conditions[0] && speed_conditions[1] && speed_conditions[2];
        
        auto speed_test_id = reporter.recordTestExecution(
            "SPEED_CHECK", speed_conditions, speed_outcome);
        
        std::cout << "Test " << (i + 1) << ": " << tc.description << "\n";
        std::cout << "  Result: " << (result ? "PASS" : "FAIL") << "\n";
        std::cout << "  Altitude decision: " << altitude_outcome << 
                     " (test ID: " << altitude_test_id << ")\n";
        std::cout << "  Speed decision: " << speed_outcome << 
                     " (test ID: " << speed_test_id << ")\n\n";
    }
    
    // Analyze coverage
    std::cout << "\n=== Coverage Analysis ===\n\n";
    
    auto altitude_coverage = reporter.analyzeDecisionCoverage("ALTITUDE_CHECK");
    std::cout << "Altitude Check Coverage:\n";
    std::cout << "  Coverage: " << altitude_coverage.coverage_percentage << "%\n";
    std::cout << "  Tests executed: " << altitude_coverage.test_cases_executed << "\n";
    std::cout << "  Fully covered: " << (altitude_coverage.fully_covered ? "YES" : "NO") << "\n";
    
    if (!altitude_coverage.fully_covered) {
        std::cout << "  Missing test cases:\n";
        for (const auto& missing : altitude_coverage.missing_test_cases) {
            std::cout << "    - " << missing << "\n";
        }
    }
    
    auto speed_coverage = reporter.analyzeDecisionCoverage("SPEED_CHECK");
    std::cout << "\nSpeed Check Coverage:\n";
    std::cout << "  Coverage: " << speed_coverage.coverage_percentage << "%\n";
    std::cout << "  Tests executed: " << speed_coverage.test_cases_executed << "\n";
    std::cout << "  Fully covered: " << (speed_coverage.fully_covered ? "YES" : "NO") << "\n";
    
    // Generate reports
    reporter.generateCoverageReport("mcdc_coverage_report.txt");
    reporter.generateTestCaseMatrix("ALTITUDE_CHECK", "altitude_mcdc_matrix.txt");
    reporter.generateTestCaseMatrix("SPEED_CHECK", "speed_mcdc_matrix.txt");
    
    // Get overall statistics
    auto stats = reporter.getOverallStatistics();
    std::cout << "\n=== Overall MC/DC Statistics ===\n";
    std::cout << "Total decisions: " << stats.total_decisions << "\n";
    std::cout << "Covered decisions: " << stats.covered_decisions << "\n";
    std::cout << "Overall coverage: " << stats.overall_coverage_percentage << "%\n";
    std::cout << "Complex decision coverage: " << stats.complex_decision_coverage << "%\n";
    
    // Check DO-178C compliance
    bool compliant = reporter.validateMCDCRequirements(100.0);
    std::cout << "\nDO-178C MC/DC Compliance: " << (compliant ? "MET" : "NOT MET") << "\n";
}

void demonstrateCoverageToolIntegration() {
    std::cout << "\n\n=== Coverage Tool Integration Demo ===\n\n";
    
    // Configure coverage tool adapter
    CoverageToolConfig config;
    config.tool_type = CoverageToolConfig::ToolType::GCOV;  // Or VECTORCAST for certified tool
    config.data_directory = "./coverage_data";
    config.build_directory = "./build";
    config.source_filters = {"*.cpp", "*.h"};
    
    MCDCCoverageToolAdapter adapter;
    adapter.initialize(config);
    
    // Generate instrumentation macros
    std::cout << "Generating instrumentation macros...\n";
    adapter.generateInstrumentationMacros("mcdc_instrumentation.h");
    
    // Start coverage collection for a test
    std::cout << "Starting coverage collection...\n";
    adapter.startCollection("TEST_001");
    
    // Run some tests (in real scenario, this would be your test suite)
    flightEnvelopeCheck(15000, 250, 8.0, 20.0);
    flightEnvelopeCheck(500, 100, 5.0, 10.0);
    flightEnvelopeCheck(30000, 400, 10.0, 30.0);
    
    // Stop collection
    adapter.stopCollection();
    
    // Parse coverage data (would come from actual tool output)
    std::vector<std::string> coverage_files = {
        "coverage_data/test_001.gcda"  // Example file
    };
    
    // In real use, this would parse actual coverage data
    // adapter.parseCoverageData(coverage_files);
    
    // Check tool qualification
    std::cout << "\nTool Qualification Status:\n";
    auto qual_data = adapter.getToolQualificationData();
    for (const auto& [key, value] : qual_data) {
        std::cout << "  " << key << ": " << value << "\n";
    }
    
    bool qualified = adapter.validateToolQualification();
    std::cout << "\nTool qualified for DO-178C: " << (qualified ? "YES" : "NO") << "\n";
    
    // Export in DO-178C format
    std::cout << "\nExporting coverage data in DO-178C format...\n";
    adapter.exportDO178CFormat("./do178c_coverage");
}

int main() {
    // Initialize logging
    Logger::getInstance().setLevel(LogLevel::INFO);
    
    try {
        // Demonstrate MC/DC coverage reporting
        demonstrateMCDCCoverage();
        
        // Demonstrate coverage tool integration
        demonstrateCoverageToolIntegration();
        
        std::cout << "\n\n=== Demo Complete ===\n";
        std::cout << "Coverage reports generated:\n";
        std::cout << "  - mcdc_coverage_report.txt\n";
        std::cout << "  - altitude_mcdc_matrix.txt\n";
        std::cout << "  - speed_mcdc_matrix.txt\n";
        std::cout << "  - mcdc_instrumentation.h\n";
        std::cout << "  - do178c_coverage/\n";
        
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
    
    return 0;
}