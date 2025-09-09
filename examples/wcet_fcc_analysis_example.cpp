#include <iostream>
#include <iomanip>
#include <chrono>
#include <vector>
#include <algorithm>
#include "wcet_analysis_tools.h"
#include "wcet_tool_integration.h"
#include "flight_control_computer.h"
#include "performance_measurement_tools.h"

using namespace ap;

/**
 * @brief Example demonstrating WCET analysis for FCC components
 * 
 * This example shows how to:
 * 1. Configure WCET analysis for DO-178C DAL A requirements
 * 2. Annotate critical code paths
 * 3. Run analysis with multiple tools
 * 4. Validate against timing requirements
 * 5. Generate certification evidence
 */

// Example FCC control law with WCET annotations
class AnnotatedFlightControlComputer : public FlightControlComputer {
public:
    StatusCode executeControlLaw(const AirData& air_data,
                                const InertialData& inertial_data,
                                ControlCommands& control_commands) override {
        WCET_PROFILER("FlightControlComputer::executeControlLaw");
        
        // Validate inputs (bounded time)
        WCET_ENTER_BLOCK("input_validation");
        if (!validateInputs(air_data, inertial_data)) {
            WCET_EXIT_BLOCK("input_validation");
            return StatusCode::INVALID_INPUT;
        }
        WCET_EXIT_BLOCK("input_validation");
        
        // Process control modes (bounded iterations)
        WCET_ENTER_BLOCK("mode_processing");
        WCET_LOOP_BOUND(1, 10)  // Maximum 10 active modes
        for (size_t i = 0; i < active_modes_.size() && i < 10; i++) {
            WCET_LOOP_ITERATION("mode_loop", i);
            processSingleMode(active_modes_[i], air_data, inertial_data);
        }
        WCET_EXIT_BLOCK("mode_processing");
        
        // Compute control outputs
        WCET_ENTER_BLOCK("control_computation");
        computePitchControl(air_data, inertial_data, control_commands);
        computeRollControl(air_data, inertial_data, control_commands);
        computeYawControl(air_data, inertial_data, control_commands);
        WCET_EXIT_BLOCK("control_computation");
        
        // Apply safety limits (constant time)
        WCET_ENTER_BLOCK("safety_limits");
        applySafetyLimits(control_commands);
        WCET_EXIT_BLOCK("safety_limits");
        
        return StatusCode::SUCCESS;
    }
    
private:
    // Helper functions with bounded execution time
    bool validateInputs(const AirData& air_data, 
                       const InertialData& inertial_data) {
        WCET_SCOPE("input_validation");
        
        // Check ranges (constant time)
        if (air_data.indicated_airspeed < 0 || air_data.indicated_airspeed > 500) {
            return false;
        }
        
        if (std::abs(inertial_data.pitch) > 90.0 || 
            std::abs(inertial_data.roll) > 180.0) {
            return false;
        }
        
        return true;
    }
    
    void processSingleMode(const std::string& mode,
                          const AirData& air_data,
                          const InertialData& inertial_data) {
        WCET_SCOPE("single_mode_processing");
        
        // Mode-specific processing with bounded complexity
        if (mode == "ALT_HOLD") {
            // Simple proportional control
            double alt_error = target_altitude_ - air_data.pressure_altitude;
            mode_contributions_["pitch"] += kAltitudeGain * alt_error;
        }
        else if (mode == "HDG_HOLD") {
            // Heading control with wrap-around
            double hdg_error = normalizeHeadingError(
                target_heading_ - inertial_data.yaw);
            mode_contributions_["roll"] += kHeadingGain * hdg_error;
        }
        // Other modes...
    }
    
    void computePitchControl(const AirData& air_data,
                            const InertialData& inertial_data,
                            ControlCommands& control_commands) {
        WCET_SCOPE("pitch_control");
        
        // PID control with anti-windup (bounded operations)
        double error = mode_contributions_["pitch"];
        
        // Proportional term
        double p_term = kPitchP * error;
        
        // Integral term with windup protection
        pitch_integral_ += error * kDt;
        pitch_integral_ = std::clamp(pitch_integral_, -kMaxIntegral, kMaxIntegral);
        double i_term = kPitchI * pitch_integral_;
        
        // Derivative term with filtering
        double d_term = kPitchD * (error - pitch_prev_error_) / kDt;
        pitch_prev_error_ = error;
        
        control_commands.elevator_command = p_term + i_term + d_term;
    }
    
    void applySafetyLimits(ControlCommands& control_commands) {
        WCET_SCOPE("safety_limits");
        
        // Apply hard limits (constant time)
        control_commands.elevator_command = std::clamp(
            control_commands.elevator_command, -1.0, 1.0);
        control_commands.aileron_command = std::clamp(
            control_commands.aileron_command, -1.0, 1.0);
        control_commands.rudder_command = std::clamp(
            control_commands.rudder_command, -1.0, 1.0);
        control_commands.throttle_command = std::clamp(
            control_commands.throttle_command, 0.0, 1.0);
    }
    
    // Control parameters
    static constexpr double kDt = 0.02;  // 50 Hz update rate
    static constexpr double kAltitudeGain = 0.01;
    static constexpr double kHeadingGain = 0.02;
    static constexpr double kPitchP = 0.5;
    static constexpr double kPitchI = 0.1;
    static constexpr double kPitchD = 0.2;
    static constexpr double kMaxIntegral = 10.0;
    
    // State variables
    std::vector<std::string> active_modes_;
    std::map<std::string, double> mode_contributions_;
    double target_altitude_ = 10000.0;
    double target_heading_ = 0.0;
    double pitch_integral_ = 0.0;
    double pitch_prev_error_ = 0.0;
    
    double normalizeHeadingError(double error) {
        while (error > 180.0) error -= 360.0;
        while (error < -180.0) error += 360.0;
        return error;
    }
};

// Main example function
void runFCCWCETAnalysisExample() {
    std::cout << "=== FCC WCET Analysis Example ===\n\n";
    
    // Step 1: Configure processor model for target hardware
    std::cout << "Step 1: Configuring processor model...\n";
    
    WCETToolIntegration::ProcessorTimingModel processor_model = {
        "NXP MPC5777C",      // Aerospace-grade PowerPC
        300.0,               // 300 MHz
        32,                  // 32KB I-cache
        32,                  // 32KB D-cache
        32,                  // 32-byte cache line
        7,                   // 7-stage pipeline
        true,                // Branch prediction
        false,               // In-order execution
        {
            {"ADD", 1},
            {"SUB", 1},
            {"MUL", 2},
            {"DIV", 35},
            {"FADD", 4},
            {"FMUL", 5},
            {"FDIV", 32},
            {"LOAD", 3},
            {"STORE", 2},
            {"BRANCH", 3}
        }
    };
    
    auto& tool_integration = WCETToolIntegration::getInstance();
    tool_integration.setProcessorModel(processor_model);
    
    // Step 2: Register WCET requirements
    std::cout << "\nStep 2: Registering DO-178C timing requirements...\n";
    
    auto& wcet_tools = WCETAnalysisTools::getInstance();
    
    // FCC main loop requirement (20ms)
    WCETAnalysisTools::WCETRequirement fcc_main_req = {
        "REQ-FCC-001",
        "FlightControlComputer::executeControlLaw",
        "FCC Main Loop",
        20'000'000.0,  // 20ms in nanoseconds
        DevelopmentAssuranceLevel::DAL_A,
        "FCC control law shall execute within 20ms per DO-178C",
        true
    };
    wcet_tools.registerRequirement(fcc_main_req);
    
    // Individual component requirements
    std::vector<WCETAnalysisTools::WCETRequirement> component_reqs = {
        {"REQ-FCC-002", "validateInputs", "Input Validation", 
         1'000'000.0, DevelopmentAssuranceLevel::DAL_A,
         "Input validation shall complete within 1ms", true},
        
        {"REQ-FCC-003", "computePitchControl", "Pitch Control",
         3'000'000.0, DevelopmentAssuranceLevel::DAL_A,
         "Pitch control computation shall complete within 3ms", true},
        
        {"REQ-FCC-004", "applySafetyLimits", "Safety Limits",
         500'000.0, DevelopmentAssuranceLevel::DAL_A,
         "Safety limit application shall complete within 0.5ms", true}
    };
    
    for (const auto& req : component_reqs) {
        wcet_tools.registerRequirement(req);
    }
    
    // Step 3: Configure analysis options for DAL A
    std::cout << "\nStep 3: Configuring WCET analysis for DAL A...\n";
    
    auto dal_a_options = WCETAnalysisTools::getDAL_A_Options();
    dal_a_options.method = WCETAnalysisTools::AnalysisMethod::HYBRID;
    dal_a_options.safety_margin = 0.2;  // 20% safety margin
    dal_a_options.confidence_level = 0.99;  // 99% confidence
    wcet_tools.configureAnalysis(dal_a_options);
    
    // Step 4: Run measurement-based analysis
    std::cout << "\nStep 4: Running measurement-based WCET analysis...\n";
    
    // Create test instance
    AnnotatedFlightControlComputer fcc;
    
    // Generate test data
    std::vector<AirData> air_data_samples(1000);
    std::vector<InertialData> inertial_data_samples(1000);
    
    // Populate with representative test cases
    for (size_t i = 0; i < 1000; i++) {
        air_data_samples[i] = {
            150.0 + (i % 100),  // Airspeed variation
            10000.0 + (i % 500), // Altitude variation  
            2.0 + (i % 10) * 0.1, // AoA variation
            1013.25
        };
        
        inertial_data_samples[i] = {
            -5.0 + (i % 20) * 0.5,  // Pitch variation
            -10.0 + (i % 40) * 0.5, // Roll variation
            0.0 + (i % 360),        // Heading variation
            0.1 * (i % 10),         // Pitch rate
            0.2 * (i % 5),          // Roll rate
            0.05 * (i % 8)          // Yaw rate
        };
    }
    
    // Record execution times
    std::cout << "Collecting execution time samples...\n";
    for (size_t i = 0; i < 1000; i++) {
        ControlCommands commands;
        
        auto start = std::chrono::high_resolution_clock::now();
        fcc.executeControlLaw(air_data_samples[i], inertial_data_samples[i], commands);
        auto end = std::chrono::high_resolution_clock::now();
        
        double exec_time_ns = std::chrono::duration<double, std::nano>(end - start).count();
        wcet_tools.recordExecutionTime("FlightControlComputer::executeControlLaw", exec_time_ns);
        
        if (i % 100 == 0) {
            std::cout << "  Sample " << i << ": " << exec_time_ns / 1000.0 << " us\n";
        }
    }
    
    // Step 5: Analyze results
    std::cout << "\nStep 5: Analyzing WCET results...\n";
    
    auto result = wcet_tools.analyzeFunction("FlightControlComputer::executeControlLaw");
    
    std::cout << std::fixed << std::setprecision(3);
    std::cout << "\nWCET Analysis Results:\n";
    std::cout << "- Function: " << result.function_name << "\n";
    std::cout << "- WCET estimate: " << result.wcet_estimate_ns / 1000.0 << " us\n";
    std::cout << "- WCET bound (with margin): " << result.wcet_bound_ns / 1000.0 << " us\n";
    std::cout << "- BCET: " << result.bcet_ns / 1000.0 << " us\n";
    std::cout << "- Average: " << result.average_execution_ns / 1000.0 << " us\n";
    std::cout << "- Std deviation: " << result.standard_deviation_ns / 1000.0 << " us\n";
    std::cout << "- Samples analyzed: " << result.sample_count << "\n";
    std::cout << "- Requirement: 20000 us\n";
    std::cout << "- Status: " << (result.passes_requirement ? "PASS" : "FAIL") << "\n";
    
    // Step 6: Run comparative analysis with external tools
    std::cout << "\nStep 6: Running comparative analysis with external tools...\n";
    
    // Note: This would actually call external tools if configured
    std::vector<WCETToolIntegration::WCETTool> tools = {
        WCETToolIntegration::WCETTool::OTAWA,
        WCETToolIntegration::WCETTool::BOUND_T
    };
    
    auto comparative_results = tool_integration.runComparativeAnalysis(
        "FlightControlComputer::executeControlLaw",
        "src/flight_control_computers/flight_control_computer.cpp",
        tools
    );
    
    std::cout << "\nComparative Analysis Results:\n";
    for (const auto& [tool, tool_result] : comparative_results) {
        std::cout << "- Tool: " << static_cast<int>(tool) << "\n";
        std::cout << "  WCET: " << tool_result.wcet_time_ns / 1000.0 << " us\n";
        std::cout << "  Status: " << (tool_result.analysis_successful ? "Success" : "Failed") << "\n";
    }
    
    // Step 7: Generate certification report
    std::cout << "\nStep 7: Generating DO-178C certification evidence...\n";
    
    wcet_tools.generateWCETReport("fcc_wcet_analysis_report.txt");
    wcet_tools.generateDO178CComplianceReport("fcc_do178c_wcet_compliance.txt");
    wcet_tools.exportWCETDataToCSV("fcc_wcet_data.csv");
    
    // Step 8: Check overall compliance
    std::cout << "\nStep 8: Validating overall WCET compliance...\n";
    
    if (wcet_tools.verifyAllWCETRequirements()) {
        std::cout << "\n✓ All WCET requirements satisfied!\n";
        std::cout << "  System is compliant with DO-178C timing requirements.\n";
    } else {
        std::cout << "\n✗ WCET requirement violations detected!\n";
        auto violations = wcet_tools.getWCETViolations();
        for (const auto& [func, count] : violations) {
            if (count > 0) {
                std::cout << "  - " << func << ": " << count << " violations\n";
            }
        }
    }
    
    // Additional analysis: Find bottlenecks
    std::cout << "\nAdditional Analysis - Performance Bottlenecks:\n";
    auto bottlenecks = wcet_tools.findBottlenecks("FlightControlComputer::executeControlLaw");
    for (const auto& bottleneck : bottlenecks) {
        std::cout << "- " << bottleneck << "\n";
    }
    
    // Generate optimization recommendations
    std::cout << "\nOptimization Recommendations:\n";
    auto recommendations = wcet_tools.generateOptimizationRecommendations(
        "FlightControlComputer::executeControlLaw");
    for (const auto& rec : recommendations) {
        std::cout << "- " << rec << "\n";
    }
}

// Entry point
int main() {
    try {
        runFCCWCETAnalysisExample();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}