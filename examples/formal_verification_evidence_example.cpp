#include <iostream>
#include <filesystem>
#include <chrono>
#include <iomanip>
#include "formal_verification_evidence_generator.h"
#include "formal_verification_integration.h"

using namespace ap::certification;
using namespace ap::verification;
namespace fs = std::filesystem;

/**
 * @brief Example demonstrating formal verification evidence generation
 * 
 * This example shows how to:
 * 1. Configure the evidence generator
 * 2. Define formal properties for autopilot systems
 * 3. Integrate verification results
 * 4. Generate DO-178C compliant artifacts
 * 5. Validate evidence completeness
 */

// Helper function to create autopilot-specific properties
PropertyDocumentation createAutopilotProperty(
    const std::string& id,
    const std::string& name,
    const std::string& category,
    const std::string& ltl_formula,
    const std::vector<std::string>& requirements) {
    
    PropertyDocumentation prop;
    prop.property_id = id;
    prop.property_name = name;
    prop.category = category;
    prop.formal_notation = "LTL";
    prop.property_formula = ltl_formula;
    prop.natural_language_description = name;
    prop.derived_from_requirements = requirements;
    prop.verification_approach = "Bounded model checking with k=100";
    prop.verification_tool = "CBMC";
    
    return prop;
}

// Helper function to create verification results
FormalVerificationResult createVerificationResult(
    const std::string& spec_id,
    bool verified,
    double state_coverage,
    double transition_coverage) {
    
    FormalVerificationResult result;
    result.spec_id = spec_id;
    result.tool_used = FormalToolType::CBMC;
    result.property_holds = verified;
    
    result.details.verification_date = std::chrono::system_clock::now();
    result.details.verification_time_sec = 45.2;
    result.details.states_explored = 1500000;
    result.details.memory_used_mb = 2048;
    
    result.coverage.state_coverage_percent = state_coverage;
    result.coverage.transition_coverage_percent = transition_coverage;
    result.coverage.property_coverage_percent = 100.0;
    
    result.certification_acceptable = verified;
    
    if (!verified) {
        result.counter_example.found = true;
        result.counter_example.violation_description = "Property violated in error state";
    }
    
    return result;
}

int main(int argc, char* argv[]) {
    std::cout << "=== Formal Verification Evidence Generation Example ===\n\n";
    
    // 1. Configure the evidence generator
    std::cout << "1. Configuring evidence generator...\n";
    
    EvidenceGenerationConfig config;
    config.output_directory = "./certification_evidence";
    config.project_name = "Autopilot System";
    config.project_version = "2.0.0";
    config.dal_level = DevelopmentAssuranceLevel::DAL_A;
    
    // Enable all evidence types
    config.generate_verification_reports = true;
    config.generate_coverage_reports = true;
    config.generate_traceability_matrix = true;
    config.generate_property_specifications = true;
    config.generate_tool_qualification = true;
    config.generate_assumption_documentation = true;
    config.generate_limitation_analysis = true;
    
    // DO-178C specific options
    config.include_do333_supplement = true;
    config.include_independence_evidence = true;
    config.auto_generate_summaries = true;
    config.auto_validate_completeness = true;
    
    // Output formats
    config.output_formats = {
        EvidenceGenerationConfig::OutputFormat::PDF,
        EvidenceGenerationConfig::OutputFormat::HTML,
        EvidenceGenerationConfig::OutputFormat::JSON
    };
    
    FormalVerificationEvidenceGenerator generator;
    if (generator.configure(config) != StatusCode::SUCCESS) {
        std::cerr << "Failed to configure evidence generator\n";
        return 1;
    }
    
    std::cout << "   Output directory: " << config.output_directory << "\n";
    std::cout << "   Project: " << config.project_name << " v" << config.project_version << "\n";
    std::cout << "   DAL Level: " << static_cast<char>('A' + static_cast<int>(config.dal_level)) << "\n\n";
    
    // 2. Define formal properties for autopilot subsystems
    std::cout << "2. Defining formal properties...\n";
    
    // Flight Control Computer properties
    std::vector<PropertyDocumentation> fcc_properties = {
        createAutopilotProperty(
            "FCC-P001",
            "Control Loop Execution Time Bound",
            "timing",
            "G(control_loop_start -> F<=20ms control_loop_complete)",
            {"FCC-REQ-001", "FCC-REQ-002"}
        ),
        createAutopilotProperty(
            "FCC-P002",
            "Redundant Channel Agreement",
            "safety",
            "G((channel1.output != channel2.output) -> error_state)",
            {"FCC-REQ-003", "FCC-REQ-004"}
        ),
        createAutopilotProperty(
            "FCC-P003",
            "No Control Surface Runaway",
            "safety",
            "G(|control_surface_rate| <= MAX_RATE)",
            {"FCC-REQ-005"}
        )
    };
    
    // Flight Envelope Protection properties
    std::vector<PropertyDocumentation> fep_properties = {
        createAutopilotProperty(
            "FEP-P001",
            "Stall Prevention Activation",
            "safety",
            "G((aoa >= CRITICAL_AOA - MARGIN) -> F<=200ms stall_protection_active)",
            {"FEP-REQ-001", "FEP-REQ-002"}
        ),
        createAutopilotProperty(
            "FEP-P002",
            "Overspeed Prevention",
            "safety",
            "G((airspeed >= VMO - 5kt) -> F<=200ms speed_intervention)",
            {"FEP-REQ-003"}
        ),
        createAutopilotProperty(
            "FEP-P003",
            "Bank Angle Limitation",
            "safety",
            "G(autopilot_engaged -> |bank_angle| <= 30deg)",
            {"FEP-REQ-004"}
        )
    };
    
    // Mode Manager properties
    std::vector<PropertyDocumentation> mode_properties = {
        createAutopilotProperty(
            "MODE-P001",
            "Mode Transition Exclusivity",
            "safety",
            "G(!(altitude_hold && vertical_speed_hold))",
            {"MODE-REQ-001"}
        ),
        createAutopilotProperty(
            "MODE-P002",
            "Go-Around Priority",
            "safety",
            "G(go_around_pressed -> X(active_mode = GO_AROUND))",
            {"MODE-REQ-002", "MODE-REQ-003"}
        )
    };
    
    // Add all properties with assumptions
    for (auto& prop : fcc_properties) {
        prop.assumptions = {
            "Sensors provide valid data within specified tolerances",
            "Actuators respond within specified time bounds",
            "Power supply remains within nominal range"
        };
        prop.environmental_constraints = {
            "Operating temperature: -40°C to +85°C",
            "Vibration: DO-160 Category M",
            "EMI: DO-160 Category B"
        };
        generator.addPropertyDocumentation(prop);
    }
    
    for (auto& prop : fep_properties) {
        prop.assumptions = {
            "AOA sensors are calibrated and functional",
            "Airspeed data is accurate within ±3 knots"
        };
        generator.addPropertyDocumentation(prop);
    }
    
    for (auto& prop : mode_properties) {
        prop.assumptions = {
            "Mode selection inputs are debounced",
            "Mode manager state machine is deterministic"
        };
        generator.addPropertyDocumentation(prop);
    }
    
    std::cout << "   Added " << (fcc_properties.size() + fep_properties.size() + mode_properties.size()) 
              << " formal properties\n\n";
    
    // 3. Add verification results
    std::cout << "3. Adding verification results...\n";
    
    std::vector<FormalVerificationResult> results = {
        // FCC results
        createVerificationResult("FCC-P001", true, 98.5, 96.2),
        createVerificationResult("FCC-P002", true, 95.0, 93.5),
        createVerificationResult("FCC-P003", true, 99.2, 98.8),
        
        // FEP results
        createVerificationResult("FEP-P001", true, 96.8, 94.5),
        createVerificationResult("FEP-P002", true, 97.5, 95.0),
        createVerificationResult("FEP-P003", false, 85.0, 82.0), // Failed property
        
        // Mode results
        createVerificationResult("MODE-P001", true, 100.0, 100.0),
        createVerificationResult("MODE-P002", true, 99.5, 98.0)
    };
    
    generator.integrateVerificationResults(results);
    
    int verified_count = 0;
    for (const auto& result : results) {
        if (result.property_holds) verified_count++;
    }
    
    std::cout << "   Verification results: " << verified_count << "/" << results.size() << " passed\n\n";
    
    // 4. Add tool qualification evidence
    std::cout << "4. Adding tool qualification evidence...\n";
    
    ToolQualificationEvidence cbmc_qual;
    cbmc_qual.tool_name = "CBMC";
    cbmc_qual.tool_version = "5.11";
    cbmc_qual.tool_vendor = "University of Oxford";
    cbmc_qual.qualification_level = "TQL-1";
    cbmc_qual.tool_purpose = "Bounded model checking for C/C++ verification";
    cbmc_qual.tool_category = "verification";
    cbmc_qual.tool_capabilities = {
        "Memory safety verification",
        "Assertion checking",
        "Temporal property verification",
        "Concurrency analysis"
    };
    cbmc_qual.qualification_method = "Tool Operational Requirements (TOR) satisfied per DO-330";
    cbmc_qual.qualification_tests = {
        "Memory bounds checking test",
        "Assertion propagation test",
        "LTL to automata conversion test",
        "Counter-example generation test"
    };
    cbmc_qual.test_results = {
        {"Memory bounds checking test", true},
        {"Assertion propagation test", true},
        {"LTL to automata conversion test", true},
        {"Counter-example generation test", true}
    };
    cbmc_qual.executable_hash = "sha256:1234567890abcdef...";
    cbmc_qual.known_limitations = {
        "Limited to bounded verification",
        "May not find bugs beyond bound k",
        "Performance degrades with large state spaces"
    };
    cbmc_qual.max_dal_level = DevelopmentAssuranceLevel::DAL_A;
    
    generator.addToolQualification(cbmc_qual);
    std::cout << "   Tool qualification added for: " << cbmc_qual.tool_name << "\n\n";
    
    // 5. Validate evidence completeness
    std::cout << "5. Validating evidence completeness...\n";
    
    auto validation_issues = generator.validateEvidenceCompleteness();
    if (validation_issues.empty()) {
        std::cout << "   ✓ Evidence is complete\n";
    } else {
        std::cout << "   ⚠ Validation issues found:\n";
        for (const auto& issue : validation_issues) {
            std::cout << "     - " << issue << "\n";
        }
    }
    
    // 6. Check DO-178C compliance
    std::cout << "\n6. Checking DO-178C/DO-333 compliance...\n";
    
    auto do178c_objectives = generator.checkDO178CObjectiveSatisfaction();
    int satisfied_objectives = 0;
    for (const auto& [objective, satisfied] : do178c_objectives) {
        if (satisfied) satisfied_objectives++;
    }
    
    std::cout << "   DO-178C objectives satisfied: " << satisfied_objectives 
              << "/" << do178c_objectives.size() << "\n";
    
    // 7. Calculate metrics
    std::cout << "\n7. Calculating evidence metrics...\n";
    
    auto metrics = generator.calculateMetrics();
    std::cout << "   Total properties: " << metrics.total_properties << "\n";
    std::cout << "   Verified properties: " << metrics.verified_properties << "\n";
    std::cout << "   Failed properties: " << metrics.failed_properties << "\n";
    std::cout << "   Property coverage: " << std::fixed << std::setprecision(1) 
              << (metrics.property_coverage * 100) << "%\n";
    
    // 8. Generate evidence package
    std::cout << "\n8. Generating complete evidence package...\n";
    
    auto start_time = std::chrono::steady_clock::now();
    auto result = generator.generateCompleteEvidencePackage();
    auto end_time = std::chrono::steady_clock::now();
    
    if (result.success) {
        std::cout << "   ✓ Evidence package generated successfully\n";
        std::cout << "   Generated artifacts: " << result.generated_artifacts.size() << "\n";
        std::cout << "   Generation time: " 
                  << std::chrono::duration_cast<std::chrono::milliseconds>(
                         result.generation_time).count() << " ms\n";
        
        // List generated artifacts
        std::cout << "\n   Generated artifacts:\n";
        for (const auto& artifact : result.generated_artifacts) {
            std::cout << "     - " << artifact.artifact_name 
                      << " (" << artifact.artifact_type << ")"
                      << " -> " << fs::path(artifact.file_path).filename() << "\n";
        }
        
        // Show compliance gaps if any
        if (!result.compliance_gaps.empty()) {
            std::cout << "\n   ⚠ Compliance gaps identified:\n";
            for (const auto& gap : result.compliance_gaps) {
                std::cout << "     - " << gap << "\n";
            }
        }
        
    } else {
        std::cout << "   ✗ Evidence generation failed\n";
        std::cout << "   Errors:\n";
        for (const auto& error : result.errors) {
            std::cout << "     - " << error << "\n";
        }
    }
    
    // 9. Generate specific reports
    std::cout << "\n9. Generating specific reports...\n";
    
    // Coverage report for FCC
    auto coverage_result = generator.generateCoverageReport("FCC");
    if (coverage_result.success) {
        std::cout << "   ✓ FCC coverage report generated\n";
    }
    
    // DO-333 compliance matrix
    auto do333_result = generator.generateDO333ComplianceMatrix();
    if (do333_result.success) {
        std::cout << "   ✓ DO-333 compliance matrix generated\n";
    }
    
    // Summary
    std::cout << "\n=== Summary ===\n";
    std::cout << "Evidence package location: " << fs::absolute(config.output_directory) << "\n";
    std::cout << "Total artifacts generated: " << result.generated_artifacts.size() << "\n";
    std::cout << "Properties verified: " << verified_count << "/" << results.size() << "\n";
    std::cout << "DO-178C compliance: " << satisfied_objectives << "/" << do178c_objectives.size() 
              << " objectives\n";
    
    if (result.success && validation_issues.empty() && verified_count == results.size()) {
        std::cout << "\n✓ System ready for certification submission\n";
    } else {
        std::cout << "\n⚠ Additional work required before certification submission\n";
    }
    
    return 0;
}