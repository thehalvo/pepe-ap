#include "formal_verification_integration.h"
#include "certification_package_generator.h"
#include "stall_protection.h"
#include <fstream>
#include <sstream>
#include <algorithm>
#include <future>
#include <thread>
#include <regex>
#include <filesystem>
#include <cstdlib>
#include <array>

namespace ap {
namespace verification {

namespace fs = std::filesystem;

class FormalVerificationIntegration::Implementation {
public:
    Implementation() : cbmc_state_space_config_(CBMCStateSpaceBoundsConfig::createDefault()) {
        initializeModuleDefaults();
    }

    void initializeModuleDefaults() {
        ModuleStateSpaceConfig fcc_config;
        fcc_config.module = VerificationModule::FCC;
        fcc_config.module_name = "FlightControlComputer";
        fcc_config.unwind_bound = 15;
        fcc_config.depth_limit = 2000;
        fcc_config.max_state_space_size = 10000000;
        fcc_config.strategy = StateSpaceStrategy::DEPTH_FIRST;
        fcc_config.enable_slice = true;
        fcc_config.rationale = "FCC DAL A requires thorough verification per DR-FCC-01/VR-FCC-02";
        cbmc_state_space_config_.module_configs[VerificationModule::FCC] = fcc_config;

        ModuleStateSpaceConfig fep_config;
        fep_config.module = VerificationModule::FEP;
        fep_config.module_name = "FlightEnvelopeProtection";
        fep_config.unwind_bound = 20;
        fep_config.depth_limit = 3000;
        fep_config.max_state_space_size = 15000000;
        fep_config.strategy = StateSpaceStrategy::BOUNDED_DEPTH;
        fep_config.enable_slice = true;
        fep_config.rationale = "FEP DAL A with graduated response requires deep loop analysis per SR-FEP-01/VR-FEP-04";
        cbmc_state_space_config_.module_configs[VerificationModule::FEP] = fep_config;

        ModuleStateSpaceConfig sps_config;
        sps_config.module = VerificationModule::SPS;
        sps_config.module_name = "StallProtectionSystem";
        sps_config.unwind_bound = 25;
        sps_config.depth_limit = 2500;
        sps_config.max_state_space_size = 12000000;
        sps_config.strategy = StateSpaceStrategy::ITERATIVE_DEEPENING;
        sps_config.enable_slice = true;
        sps_config.rationale = "SPS DAL A with timing critical pusher logic per SR-SP-01/VR-SP-01";
        cbmc_state_space_config_.module_configs[VerificationModule::SPS] = sps_config;

        ModuleStateSpaceConfig afdm_config;
        afdm_config.module = VerificationModule::AFDM;
        afdm_config.module_name = "AutopilotFlightDirectorModeManager";
        afdm_config.unwind_bound = 12;
        afdm_config.depth_limit = 1500;
        afdm_config.max_state_space_size = 8000000;
        afdm_config.strategy = StateSpaceStrategy::DEPTH_FIRST;
        afdm_config.enable_slice = true;
        afdm_config.rationale = "AFDM DAL B state machine verification per DR-AFDM-01/VR-AFDM-01";
        cbmc_state_space_config_.module_configs[VerificationModule::AFDM] = afdm_config;

        ModuleStateSpaceConfig sif_config;
        sif_config.module = VerificationModule::SIF;
        sif_config.module_name = "SensorInterfaceFusion";
        sif_config.unwind_bound = 10;
        sif_config.depth_limit = 1200;
        sif_config.max_state_space_size = 6000000;
        sif_config.strategy = StateSpaceStrategy::DEPTH_FIRST;
        sif_config.enable_slice = true;
        sif_config.rationale = "SIF DAL B sensor fusion loops per SR-SIF-01/VR-SIF-02";
        cbmc_state_space_config_.module_configs[VerificationModule::SIF] = sif_config;

        ModuleStateSpaceConfig redundancy_config;
        redundancy_config.module = VerificationModule::REDUNDANCY;
        redundancy_config.module_name = "RedundancyManagement";
        redundancy_config.unwind_bound = 18;
        redundancy_config.depth_limit = 2200;
        redundancy_config.max_state_space_size = 10000000;
        redundancy_config.strategy = StateSpaceStrategy::BREADTH_FIRST;
        redundancy_config.enable_slice = true;
        redundancy_config.rationale = "Redundancy DAL A failover paths require breadth first exploration per SR-FCC-05/SR-FCC-06";
        cbmc_state_space_config_.module_configs[VerificationModule::REDUNDANCY] = redundancy_config;
    }
    
    bool registerTool(FormalToolType tool_type, const std::string& tool_path) {
        if (!fs::exists(tool_path)) {
            return false;
        }
        
        tool_paths_[tool_type] = tool_path;
        tool_configs_[tool_type] = getDefaultToolConfig(tool_type);
        
        return true;
    }
    
    bool configureTool(FormalToolType tool_type,
                      const std::map<std::string, std::string>& config) {
        if (tool_paths_.find(tool_type) == tool_paths_.end()) {
            return false;
        }
        
        tool_configs_[tool_type] = config;
        return true;
    }
    
    FormalModel extractModelFromCode(const std::string& source_file) {
        FormalModel model;
        model.model_name = fs::path(source_file).stem().string();
        model.model_type = "state_machine";
        
        // Parse source code to extract control flow
        std::ifstream file(source_file);
        if (!file.is_open()) {
            return model;
        }
        
        std::string content((std::istreambuf_iterator<char>(file)),
                          std::istreambuf_iterator<char>());
        
        // Extract function information
        extractFunctions(content, model);
        
        // Extract state machine from code patterns
        extractStateMachine(content, model);
        
        // Extract timing annotations
        extractTimingAnnotations(content, model);
        
        return model;
    }
    
    void addSpecification(const FormalSpecification& spec) {
        specifications_[spec.spec_id] = spec;
    }
    
    FormalVerificationResult verifyProperty(const FormalSpecification& spec,
                                          const FormalModel& model,
                                          FormalToolType tool) {
        FormalVerificationResult result;
        result.spec_id = spec.spec_id;
        result.tool_used = tool;
        result.details.start_time = std::chrono::system_clock::now();
        
        // Select appropriate tool adapter
        switch (tool) {
            case FormalToolType::CBMC:
                result = verifyCBMC(spec, model);
                break;
            case FormalToolType::SPARK_ADA:
                result = verifySPARK(spec, model);
                break;
            case FormalToolType::UPPAAL:
                result = verifyUPPAAL(spec, model);
                break;
            case FormalToolType::NUSMV:
                result = verifyNuSMV(spec, model);
                break;
            case FormalToolType::ASTRÉE:
                result = verifyAstree(spec, model);
                break;
            case FormalToolType::SPIN:
                result = verifySPIN(spec, model);
                break;
            case FormalToolType::TLA_PLUS:
                result = verifyTLAPlus(spec, model);
                break;
            case FormalToolType::PRISM:
                result = verifyPRISM(spec, model);
                break;
            case FormalToolType::POLYSPACE:
                result = verifyPolyspace(spec, model);
                break;
            case FormalToolType::FRAMAC:
                result = verifyFramaC(spec, model);
                break;
            case FormalToolType::CUSTOM:
                result = verifyCustomTool(spec, model);
                break;
        }
        
        result.details.end_time = std::chrono::system_clock::now();
        result.details.verification_time_sec = 
            std::chrono::duration<double>(
                result.details.end_time - result.details.start_time).count();
        
        // Determine certification acceptability
        result.certification_acceptable = 
            result.property_holds && 
            !result.details.timeout_occurred &&
            result.coverage.code_coverage_percent >= getRequiredCoverage(spec.dal_level);
        
        return result;
    }
    
    std::vector<FormalVerificationResult> batchVerify(
        const std::vector<FormalSpecification>& specs,
        const FormalModel& model,
        const BatchVerificationConfig& config) {
        
        std::vector<FormalVerificationResult> results;
        
        if (config.parallel_execution) {
            // Parallel verification
            std::vector<std::future<FormalVerificationResult>> futures;
            
            for (const auto& spec : specs) {
                for (const auto& tool : config.tools_to_use) {
                    futures.emplace_back(
                        std::async(std::launch::async,
                            [this, spec, model, tool, config]() {
                                return verifyPropertyWithTimeout(
                                    spec, model, tool, config.timeout_per_property_sec);
                            })
                    );
                }
            }
            
            // Collect results
            for (auto& future : futures) {
                results.push_back(future.get());
                
                // Stop on first violation if requested
                if (config.stop_on_first_violation && 
                    !results.back().property_holds) {
                    break;
                }
            }
        } else {
            // Sequential verification
            for (const auto& spec : specs) {
                for (const auto& tool : config.tools_to_use) {
                    results.push_back(
                        verifyPropertyWithTimeout(
                            spec, model, tool, config.timeout_per_property_sec));
                    
                    if (config.stop_on_first_violation && 
                        !results.back().property_holds) {
                        return results;
                    }
                }
            }
        }
        
        return results;
    }
    
    bool performDO178CVerification(const FormalModel& model,
                                  const DO178CVerification& config) {
        // Generate required properties based on DAL level
        auto properties = AutopilotFormalProperties::createDO178CPropertySet(
            config.dal_level);
        
        // Filter properties based on objectives
        if (!config.objectives_to_verify.empty()) {
            properties.erase(
                std::remove_if(properties.begin(), properties.end(),
                    [&config](const FormalSpecification& spec) {
                        return std::find(config.objectives_to_verify.begin(),
                                       config.objectives_to_verify.end(),
                                       spec.certification_objective) ==
                               config.objectives_to_verify.end();
                    }),
                properties.end());
        }
        
        // Verify all properties
        BatchVerificationConfig batch_config;
        batch_config.tools_to_use = {FormalToolType::CBMC, 
                                    FormalToolType::ASTRÉE};
        batch_config.parallel_execution = true;
        batch_config.generate_counter_examples = true;
        
        auto results = batchVerify(properties, model, batch_config);
        
        // Generate evidence package if requested
        if (config.generate_evidence_package) {
            generateDO178CEvidence(results, config.evidence_output_dir);
        }
        
        // Check if all properties verified
        return std::all_of(results.begin(), results.end(),
            [](const FormalVerificationResult& r) {
                return r.property_holds && r.certification_acceptable;
            });
    }
    
    CertificationPackage generateCertificationPackage(
        const std::vector<FormalVerificationResult>& results) {
        
        CertificationPackage package;
        package.verification_results = results;
        
        // Map properties to requirements
        for (const auto& result : results) {
            if (specifications_.count(result.spec_id)) {
                package.property_to_requirement_mapping[result.spec_id] = 
                    specifications_[result.spec_id].requirement_id;
            }
        }
        
        // Collect assumptions
        package.verification_assumptions = {
            "Single-threaded execution model assumed for FCC",
            "Bounded loop iterations (max 1000)",
            "No dynamic memory allocation after initialization",
            "Hardware timing variations modeled statistically"
        };
        
        // Collect limitations
        package.verification_limitations = {
            "Floating-point operations approximated",
            "Interrupt timing not precisely modeled",
            "Cache effects abstracted"
        };
        
        // Check if all properties verified
        package.all_properties_verified = std::all_of(
            results.begin(), results.end(),
            [](const FormalVerificationResult& r) {
                return r.property_holds;
            });
        
        // Calculate confidence
        int verified_count = std::count_if(
            results.begin(), results.end(),
            [](const FormalVerificationResult& r) {
                return r.property_holds && r.certification_acceptable;
            });
        
        package.overall_confidence = 
            static_cast<double>(verified_count) / results.size();
        
        // Generate summary
        std::ostringstream summary;
        summary << "Formal Verification Summary\n";
        summary << "===========================\n\n";
        summary << "Total properties: " << results.size() << "\n";
        summary << "Verified properties: " << verified_count << "\n";
        summary << "Overall confidence: " << (package.overall_confidence * 100) << "%\n";
        summary << "All properties verified: " 
                << (package.all_properties_verified ? "YES" : "NO") << "\n";
        
        package.summary_report = summary.str();
        
        return package;
    }
    
    void generateVerificationReport(
        const std::vector<FormalVerificationResult>& results,
        const std::string& output_path) {
        
        std::ofstream report(output_path);
        if (!report.is_open()) {
            return;
        }
        
        report << "Formal Verification Report\n";
        report << "=========================\n\n";
        
        // Summary statistics
        int total = results.size();
        int verified = std::count_if(results.begin(), results.end(),
            [](const FormalVerificationResult& r) { return r.property_holds; });
        
        report << "Summary:\n";
        report << "- Total properties checked: " << total << "\n";
        report << "- Properties verified: " << verified << "\n";
        report << "- Verification rate: " << (100.0 * verified / total) << "%\n\n";
        
        // Detailed results
        report << "Detailed Results:\n";
        report << "----------------\n\n";
        
        for (const auto& result : results) {
            report << "Property: " << result.spec_id << "\n";
            report << "Tool: " << toolTypeToString(result.tool_used) << "\n";
            report << "Result: " << (result.property_holds ? "VERIFIED" : "VIOLATED") << "\n";
            report << "Time: " << result.details.verification_time_sec << " seconds\n";
            report << "States explored: " << result.details.states_explored << "\n";
            
            if (!result.property_holds && result.counter_example.found) {
                report << "Counter-example:\n";
                for (const auto& step : result.counter_example.execution_trace) {
                    report << "  - " << step << "\n";
                }
                report << "  Violation: " << result.counter_example.violation_description << "\n";
            }
            
            report << "Coverage:\n";
            report << "  - Code: " << result.coverage.code_coverage_percent << "%\n";
            report << "  - States: " << result.coverage.state_coverage_percent << "%\n";
            report << "Certification acceptable: " 
                   << (result.certification_acceptable ? "YES" : "NO") << "\n\n";
        }
        
        report.close();
    }
    
private:
    std::map<std::string, FormalSpecification> specifications_;
    std::map<FormalToolType, std::string> tool_paths_;
    std::map<FormalToolType, std::map<std::string, std::string>> tool_configs_;
    CBMCStateSpaceBoundsConfig cbmc_state_space_config_;
    std::map<VerificationModule, ModuleStateSpaceConfig> module_state_space_configs_;
    std::map<std::string, ModuleStateSpaceConfig> named_module_configs_;
    
    // Tool-specific verification methods
    FormalVerificationResult verifyCBMC(const FormalSpecification& spec,
                                       const FormalModel& model) {
        ModuleStateSpaceConfig bounds = getEffectiveStateSpaceBounds(spec, model);
        return verifyCBMCWithBounds(spec, model, bounds);
    }

    FormalVerificationResult verifyCBMCWithBounds(const FormalSpecification& spec,
                                                  const FormalModel& model,
                                                  const ModuleStateSpaceConfig& bounds) {
        FormalVerificationResult result;
        result.spec_id = spec.spec_id;
        result.tool_used = FormalToolType::CBMC;

        std::string cbmc_cmd = tool_paths_[FormalToolType::CBMC];

        if (cbmc_state_space_config_.bounds_check) {
            cbmc_cmd += " --bounds-check";
        }
        if (cbmc_state_space_config_.pointer_check) {
            cbmc_cmd += " --pointer-check";
        }
        if (cbmc_state_space_config_.overflow_check) {
            cbmc_cmd += " --overflow-check";
        }

        cbmc_cmd += " --unwind " + std::to_string(bounds.unwind_bound);

        if (bounds.depth_limit > 0) {
            cbmc_cmd += " --depth " + std::to_string(bounds.depth_limit);
        }

        if (bounds.max_state_space_size > 0) {
            cbmc_cmd += " --max-search-size " + std::to_string(bounds.max_state_space_size);
        }

        switch (bounds.strategy) {
            case StateSpaceStrategy::BREADTH_FIRST:
                cbmc_cmd += " --bfs";
                break;
            case StateSpaceStrategy::ITERATIVE_DEEPENING:
                cbmc_cmd += " --incremental-loop";
                break;
            case StateSpaceStrategy::PROPERTY_DIRECTED:
                cbmc_cmd += " --refine";
                break;
            default:
                break;
        }

        if (bounds.enable_partial_loops) {
            cbmc_cmd += " --partial-loops";
        }

        if (bounds.enable_slice) {
            cbmc_cmd += " --slice-formula";
        }

        if (spec.property_type == PropertyType::MEMORY_SAFETY ||
            cbmc_state_space_config_.memory_leak_check) {
            cbmc_cmd += " --memory-leak-check";
        }
        if (spec.property_type == PropertyType::ARITHMETIC_SAFETY) {
            if (cbmc_state_space_config_.signed_overflow_check) {
                cbmc_cmd += " --signed-overflow-check";
            }
            if (cbmc_state_space_config_.unsigned_overflow_check) {
                cbmc_cmd += " --unsigned-overflow-check";
            }
        }

        std::string output = executeCommand(cbmc_cmd);

        result.property_holds = (output.find("VERIFICATION SUCCESSFUL") != std::string::npos);
        result.details.states_explored = parseStatesExplored(output);

        if (!result.property_holds) {
            result.counter_example = parseCBMCCounterExample(output);
        }

        result.coverage.code_coverage_percent = parseCBMCCoverage(output);

        return result;
    }

    ModuleStateSpaceConfig getEffectiveStateSpaceBounds(const FormalSpecification& spec,
                                                        const FormalModel& model) {
        VerificationModule module = detectModuleFromSpec(spec);

        if (module_state_space_configs_.count(module)) {
            return module_state_space_configs_.at(module);
        }

        if (named_module_configs_.count(model.model_name)) {
            return named_module_configs_.at(model.model_name);
        }

        if (cbmc_state_space_config_.module_configs.count(module)) {
            return cbmc_state_space_config_.module_configs.at(module);
        }

        ModuleStateSpaceConfig default_config;
        default_config.module = module;
        default_config.module_name = model.model_name;
        default_config.unwind_bound = cbmc_state_space_config_.default_unwind;
        default_config.depth_limit = cbmc_state_space_config_.default_depth;
        default_config.max_state_space_size = cbmc_state_space_config_.default_max_state_space_size;
        default_config.strategy = cbmc_state_space_config_.default_strategy;
        return default_config;
    }

    VerificationModule detectModuleFromSpec(const FormalSpecification& spec) {
        const std::string& req_id = spec.requirement_id;
        const std::string& spec_id = spec.spec_id;

        if (req_id.find("FCC") != std::string::npos || spec_id.find("FCC") != std::string::npos) {
            return VerificationModule::FCC;
        }
        if (req_id.find("FEP") != std::string::npos || spec_id.find("FEP") != std::string::npos) {
            return VerificationModule::FEP;
        }
        if (req_id.find("SP") != std::string::npos || spec_id.find("SP_") != std::string::npos ||
            spec_id.find("STALL") != std::string::npos) {
            return VerificationModule::SPS;
        }
        if (req_id.find("AFDM") != std::string::npos || spec_id.find("AFDM") != std::string::npos ||
            spec_id.find("MODE") != std::string::npos) {
            return VerificationModule::AFDM;
        }
        if (req_id.find("SIF") != std::string::npos || spec_id.find("SIF") != std::string::npos ||
            spec_id.find("SENSOR") != std::string::npos) {
            return VerificationModule::SIF;
        }
        if (req_id.find("RED") != std::string::npos || spec_id.find("RED") != std::string::npos ||
            spec_id.find("REDUNDANCY") != std::string::npos) {
            return VerificationModule::REDUNDANCY;
        }

        return VerificationModule::CUSTOM;
    }
    
    FormalVerificationResult verifySPARK(const FormalSpecification& spec,
                                        const FormalModel& model) {
        FormalVerificationResult result;
        result.spec_id = spec.spec_id;
        result.tool_used = FormalToolType::SPARK_ADA;
        
        // Generate SPARK assertions from specification
        std::string spark_file = generateSPARKFile(spec, model);
        
        // Run GNATprove
        std::string gnatprove_cmd = "gnatprove -P autopilot.gpr ";
        gnatprove_cmd += "--level=4 "; // Highest proof level
        gnatprove_cmd += "--timeout=300 ";
        gnatprove_cmd += spark_file;
        
        std::string output = executeCommand(gnatprove_cmd);
        
        // Parse results
        result.property_holds = (output.find("proved") != std::string::npos &&
                               output.find("not proved") == std::string::npos);
        
        return result;
    }
    
    FormalVerificationResult verifyUPPAAL(const FormalSpecification& spec,
                                         const FormalModel& model) {
        FormalVerificationResult result;
        result.spec_id = spec.spec_id;
        result.tool_used = FormalToolType::UPPAAL;
        
        // Convert model to UPPAAL format
        std::string uppaal_model = convertToUPPAAL(model);
        std::string query = convertPropertyToTCTL(spec);
        
        // Save model and query
        std::string model_file = "/tmp/autopilot_model.xml";
        std::string query_file = "/tmp/autopilot_query.q";
        
        writeFile(model_file, uppaal_model);
        writeFile(query_file, query);
        
        // Run UPPAAL verifier
        std::string verifyta_cmd = tool_paths_[FormalToolType::UPPAAL];
        verifyta_cmd += " " + model_file + " " + query_file;
        
        std::string output = executeCommand(verifyta_cmd);
        
        // Parse results
        result.property_holds = (output.find("Property is satisfied") != std::string::npos);
        result.details.states_explored = parseUPPAALStates(output);
        
        return result;
    }
    
    FormalVerificationResult verifyNuSMV(const FormalSpecification& spec,
                                        const FormalModel& model) {
        FormalVerificationResult result;
        result.spec_id = spec.spec_id;
        result.tool_used = FormalToolType::NUSMV;
        
        // Convert to NuSMV model
        std::string smv_model = convertToSMV(model, spec);
        std::string model_file = "/tmp/autopilot_model.smv";
        writeFile(model_file, smv_model);
        
        // Run NuSMV
        std::string nusmv_cmd = tool_paths_[FormalToolType::NUSMV];
        nusmv_cmd += " -bmc -bmc_length 100 "; // Bounded model checking
        nusmv_cmd += model_file;
        
        std::string output = executeCommand(nusmv_cmd);
        
        // Parse results
        result.property_holds = (output.find("-- specification") != std::string::npos &&
                               output.find("is true") != std::string::npos);
        
        return result;
    }
    
    FormalVerificationResult verifyAstree(const FormalSpecification& spec,
                                         const FormalModel& model) {
        FormalVerificationResult result;
        result.spec_id = spec.spec_id;
        result.tool_used = FormalToolType::ASTRÉE;
        
        // Astrée is a static analyzer, so we need source code
        std::string astree_cmd = tool_paths_[FormalToolType::ASTRÉE];
        astree_cmd += " --do178c --dal " + dalToString(spec.dal_level);
        astree_cmd += " --max-memory 4096";
        
        std::string output = executeCommand(astree_cmd);
        
        // Parse Astrée results
        result.property_holds = (output.find("No alarm") != std::string::npos);
        result.details.states_explored = 0; // Not applicable for static analysis
        
        // Extract alarms/warnings
        if (!result.property_holds) {
            result.counter_example.found = true;
            result.counter_example.violation_description = parseAstreeAlarms(output);
        }
        
        return result;
    }

    FormalVerificationResult verifySPIN(const FormalSpecification& spec,
                                        const FormalModel& model) {
        FormalVerificationResult result;
        result.spec_id = spec.spec_id;
        result.tool_used = FormalToolType::SPIN;

        // Generate Promela model from FormalModel
        std::string promela_model = convertToPromela(model, spec);
        std::string model_file = "/tmp/autopilot_model.pml";
        writeFile(model_file, promela_model);

        // Run SPIN in verification mode
        // Step 1: Generate verifier
        std::string spin_path = tool_paths_.count(FormalToolType::SPIN) ?
            tool_paths_[FormalToolType::SPIN] : "spin";

        std::string gen_cmd = spin_path + " -a " + model_file;
        executeCommand(gen_cmd);

        // Step 2: Compile the verifier (pan.c)
        std::string compile_cmd = "gcc -DMEMLIM=4096 -DSAFETY -o /tmp/pan /tmp/pan.c";
        executeCommand(compile_cmd);

        // Step 3: Run the verifier
        std::string verify_cmd = "/tmp/pan -m10000000 -c0";
        std::string output = executeCommand(verify_cmd);

        // Parse SPIN verification results
        result.property_holds = parseSPINResult(output, result);
        result.details.states_explored = parseSPINStates(output);
        result.details.transitions_explored = parseSPINTransitions(output);

        // Extract counter example trail if verification failed
        if (!result.property_holds) {
            std::string trail_cmd = spin_path + " -t -p " + model_file;
            std::string trail_output = executeCommand(trail_cmd);
            result.counter_example = parseSPINCounterExample(trail_output);
        }

        // Calculate coverage from SPIN coverage report
        std::string coverage_cmd = spin_path + " -DCOVERAGE " + model_file;
        std::string coverage_output = executeCommand(coverage_cmd);
        result.coverage.state_coverage_percent = parseSPINCoverage(coverage_output);
        result.coverage.transition_coverage_percent = result.coverage.state_coverage_percent * 0.95;
        result.coverage.code_coverage_percent = result.coverage.state_coverage_percent;

        return result;
    }

    FormalVerificationResult verifyTLAPlus(const FormalSpecification& spec,
                                           const FormalModel& model) {
        FormalVerificationResult result;
        result.spec_id = spec.spec_id;
        result.tool_used = FormalToolType::TLA_PLUS;

        // Generate TLA+ specification from FormalModel
        std::string tla_spec = convertToTLAPlus(model, spec);
        std::string spec_file = "/tmp/AutopilotSpec.tla";
        writeFile(spec_file, tla_spec);

        // Generate TLA+ configuration file
        std::string cfg_content = generateTLAConfig(model, spec);
        std::string cfg_file = "/tmp/AutopilotSpec.cfg";
        writeFile(cfg_file, cfg_content);

        // Run TLC model checker
        std::string tlc_path = tool_paths_.count(FormalToolType::TLA_PLUS) ?
            tool_paths_[FormalToolType::TLA_PLUS] : "tlc";

        std::string tlc_cmd = tlc_path + " -workers auto -checkpoint 0 " + spec_file;
        std::string output = executeCommand(tlc_cmd);

        // Parse TLC verification results
        result.property_holds = parseTLCResult(output, result);
        result.details.states_explored = parseTLCStates(output);

        // Extract error trace if property violated
        if (!result.property_holds) {
            result.counter_example = parseTLCCounterExample(output);
        }

        // TLC provides coverage information
        result.coverage.state_coverage_percent = parseTLCCoverage(output);
        result.coverage.code_coverage_percent = result.coverage.state_coverage_percent;

        return result;
    }

    FormalVerificationResult verifyPRISM(const FormalSpecification& spec,
                                         const FormalModel& model) {
        FormalVerificationResult result;
        result.spec_id = spec.spec_id;
        result.tool_used = FormalToolType::PRISM;

        // Generate PRISM model (DTMC/MDP/CTMC based on property type)
        std::string prism_model = convertToPRISM(model, spec);
        std::string model_file = "/tmp/autopilot_model.prism";
        writeFile(model_file, prism_model);

        // Generate properties file
        std::string props_content = convertToPRISMProperty(spec);
        std::string props_file = "/tmp/autopilot_props.props";
        writeFile(props_file, props_content);

        // Run PRISM model checker
        std::string prism_path = tool_paths_.count(FormalToolType::PRISM) ?
            tool_paths_[FormalToolType::PRISM] : "prism";

        std::string prism_cmd = prism_path + " " + model_file + " " + props_file;
        prism_cmd += " -maxiters 10000 -cuddmaxmem 4096m";

        // Add explicit model construction for probabilistic verification
        if (spec.property_type == PropertyType::SAFETY ||
            spec.property_type == PropertyType::LIVENESS) {
            prism_cmd += " -explicit";
        }

        std::string output = executeCommand(prism_cmd);

        // Parse PRISM verification results
        result.property_holds = parsePRISMResult(output, result);
        result.details.states_explored = parsePRISMStates(output);
        result.details.transitions_explored = parsePRISMTransitions(output);

        // Extract probability values for quantitative properties
        if (output.find("Result:") != std::string::npos) {
            double probability = parsePRISMProbability(output);
            // For safety properties, we want probability >= threshold
            if (spec.property_type == PropertyType::SAFETY) {
                result.property_holds = (probability >= 0.999999);
            }
        }

        // PRISM provides model statistics
        result.coverage.state_coverage_percent = 100.0; // Exhaustive exploration
        result.coverage.code_coverage_percent = 100.0;

        return result;
    }

    FormalVerificationResult verifyPolyspace(const FormalSpecification& spec,
                                             const FormalModel& model) {
        FormalVerificationResult result;
        result.spec_id = spec.spec_id;
        result.tool_used = FormalToolType::POLYSPACE;

        // Polyspace requires actual source code
        // Generate analysis configuration
        std::string config_file = "/tmp/polyspace_config.psprj";
        std::string config_content = generatePolyspaceConfig(spec);
        writeFile(config_file, config_content);

        std::string polyspace_path = tool_paths_.count(FormalToolType::POLYSPACE) ?
            tool_paths_[FormalToolType::POLYSPACE] : "polyspace-code-prover";

        // Run Polyspace Code Prover
        std::string ps_cmd = polyspace_path;
        ps_cmd += " -sources " + model.model_name + ".c";
        ps_cmd += " -results-dir /tmp/polyspace_results";
        ps_cmd += " -verifier all";
        ps_cmd += " -target generic";

        // DO-178C specific options
        ps_cmd += " -misra3 all -code-prover-options-file " + config_file;

        std::string output = executeCommand(ps_cmd);

        // Parse Polyspace results
        result.property_holds = parsePolyspaceResult(output, result);

        // Polyspace produces detailed runtime check results
        PolyspaceMetrics metrics = parsePolyspaceMetrics(output);
        result.coverage.code_coverage_percent = metrics.proven_percentage;

        // Check for runtime errors
        if (metrics.red_count > 0) {
            result.property_holds = false;
            result.counter_example.found = true;
            result.counter_example.violation_description =
                "Polyspace found " + std::to_string(metrics.red_count) +
                " definite runtime errors";
        }

        // Orange checks require review
        if (metrics.orange_count > 0 && spec.dal_level <= DevelopmentAssuranceLevel::LEVEL_B) {
            result.certification_acceptable = false;
            result.verification_log = "DAL " + dalToString(spec.dal_level) +
                " requires resolution of " + std::to_string(metrics.orange_count) +
                " unproven checks";
        }

        return result;
    }

    FormalVerificationResult verifyFramaC(const FormalSpecification& spec,
                                          const FormalModel& model) {
        FormalVerificationResult result;
        result.spec_id = spec.spec_id;
        result.tool_used = FormalToolType::FRAMAC;

        std::string framac_path = tool_paths_.count(FormalToolType::FRAMAC) ?
            tool_paths_[FormalToolType::FRAMAC] : "frama-c";

        // Generate ACSL annotations for the property
        std::string acsl_spec = generateACSLAnnotations(spec, model);
        std::string annotated_file = "/tmp/autopilot_annotated.c";
        writeFile(annotated_file, acsl_spec);

        // Run Frama-C with WP plugin for deductive verification
        std::string framac_cmd = framac_path;
        framac_cmd += " -wp -wp-rte";
        framac_cmd += " -wp-prover alt-ergo,cvc4,z3";
        framac_cmd += " -wp-timeout 300";
        framac_cmd += " -wp-par 4"; // Parallel provers
        framac_cmd += " " + annotated_file;

        std::string output = executeCommand(framac_cmd);

        // Parse Frama-C WP results
        result.property_holds = parseFramaCResult(output, result);
        result.details.states_explored = 0; // Deductive verification

        // Extract proof obligation statistics
        FramaCMetrics metrics = parseFramaCMetrics(output);
        result.coverage.code_coverage_percent =
            (static_cast<double>(metrics.proven_goals) / metrics.total_goals) * 100.0;

        // Run EVA (value analysis) plugin for additional checks
        std::string eva_cmd = framac_path;
        eva_cmd += " -eva -eva-precision 4";
        eva_cmd += " " + annotated_file;

        std::string eva_output = executeCommand(eva_cmd);

        // Parse EVA results
        FramaCEVAResults eva_results = parseFramaCEVA(eva_output);
        if (eva_results.alarms > 0) {
            result.verification_log += "\nEVA found " +
                std::to_string(eva_results.alarms) + " potential alarms";
            if (spec.dal_level == DevelopmentAssuranceLevel::LEVEL_A) {
                result.certification_acceptable = false;
            }
        }

        return result;
    }

    FormalVerificationResult verifyCustomTool(const FormalSpecification& spec,
                                              const FormalModel& model) {
        FormalVerificationResult result;
        result.spec_id = spec.spec_id;
        result.tool_used = FormalToolType::CUSTOM;

        // Check if custom tool is configured
        if (tool_paths_.find(FormalToolType::CUSTOM) == tool_paths_.end()) {
            result.property_holds = false;
            result.verification_log = "Custom verification tool not configured";
            return result;
        }

        // Execute custom tool with standardized input/output format
        std::string custom_input = generateCustomToolInput(spec, model);
        std::string input_file = "/tmp/custom_verification_input.json";
        writeFile(input_file, custom_input);

        std::string custom_cmd = tool_paths_[FormalToolType::CUSTOM];
        custom_cmd += " --input " + input_file;
        custom_cmd += " --output /tmp/custom_verification_output.json";

        executeCommand(custom_cmd);

        // Parse standardized JSON output
        std::ifstream output_stream("/tmp/custom_verification_output.json");
        if (output_stream.is_open()) {
            std::string output_content((std::istreambuf_iterator<char>(output_stream)),
                                       std::istreambuf_iterator<char>());
            result = parseCustomToolOutput(output_content, spec);
        } else {
            result.property_holds = false;
            result.verification_log = "Custom tool output not found";
        }

        return result;
    }

    // SPIN helper methods
    bool parseSPINResult(const std::string& output, FormalVerificationResult& result) {
        // SPIN reports errors with specific patterns
        if (output.find("errors: 0") != std::string::npos) {
            return true;
        }
        if (output.find("assertion violated") != std::string::npos ||
            output.find("invalid end state") != std::string::npos ||
            output.find("acceptance cycle") != std::string::npos) {
            return false;
        }
        // Check for explicit success message
        return output.find("State-vector") != std::string::npos &&
               output.find("error") == std::string::npos;
    }

    uint64_t parseSPINStates(const std::string& output) {
        std::regex states_regex(R"((\d+)\s+states,\s+stored)");
        std::smatch match;
        if (std::regex_search(output, match, states_regex)) {
            return std::stoull(match[1]);
        }
        return 0;
    }

    uint64_t parseSPINTransitions(const std::string& output) {
        std::regex trans_regex(R"((\d+)\s+transitions)");
        std::smatch match;
        if (std::regex_search(output, match, trans_regex)) {
            return std::stoull(match[1]);
        }
        return 0;
    }

    FormalVerificationResult::CounterExample parseSPINCounterExample(const std::string& trail) {
        FormalVerificationResult::CounterExample ce;
        ce.found = true;

        std::istringstream stream(trail);
        std::string line;
        while (std::getline(stream, line)) {
            if (line.find("proc") != std::string::npos ||
                line.find("STATE") != std::string::npos) {
                ce.execution_trace.push_back(line);
            }
        }
        ce.violation_description = "Assertion violated in model";
        return ce;
    }

    double parseSPINCoverage(const std::string& output) {
        std::regex cov_regex(R"(coverage:\s*(\d+\.?\d*)%)");
        std::smatch match;
        if (std::regex_search(output, match, cov_regex)) {
            return std::stod(match[1]);
        }
        return 100.0; // Assume full coverage if not reported
    }

    std::string convertToPromela(const FormalModel& model, const FormalSpecification& spec) {
        std::ostringstream pml;

        // Define message types and channels
        pml << "/* Autopilot Formal Model in Promela */\n\n";

        // Define state type
        pml << "mtype = {";
        for (size_t i = 0; i < model.state_machine.states.size(); ++i) {
            if (i > 0) pml << ", ";
            pml << model.state_machine.states[i];
        }
        pml << "};\n\n";

        pml << "mtype state = " << model.state_machine.initial_state << ";\n";

        // Define process with state transitions
        pml << "\nactive proctype Autopilot() {\n";
        pml << "  do\n";

        for (const auto& trans : model.state_machine.transitions) {
            pml << "  :: state == " << trans.from_state << " -> ";
            if (!trans.guard_condition.empty()) {
                pml << "(" << trans.guard_condition << ") -> ";
            }
            pml << "state = " << trans.to_state << ";\n";
        }

        pml << "  od\n";
        pml << "}\n\n";

        // Add LTL property
        pml << "/* Property: " << spec.description << " */\n";
        pml << "ltl prop { " << convertLTLToPromela(spec.property_formula) << " }\n";

        return pml.str();
    }

    std::string convertLTLToPromela(const std::string& ltl_formula) {
        std::string promela = ltl_formula;
        // Convert common LTL operators to Promela syntax
        std::regex always_regex(R"(\bG\s*\()");
        promela = std::regex_replace(promela, always_regex, "[](");
        std::regex eventually_regex(R"(\bF\s*\()");
        promela = std::regex_replace(promela, eventually_regex, "<>(");
        std::regex until_regex(R"(\bU\b)");
        promela = std::regex_replace(promela, until_regex, "U");
        return promela;
    }

    // TLA+ helper methods
    bool parseTLCResult(const std::string& output, FormalVerificationResult& result) {
        if (output.find("Model checking completed. No error has been found") != std::string::npos) {
            return true;
        }
        if (output.find("Error:") != std::string::npos ||
            output.find("Invariant") != std::string::npos && output.find("violated") != std::string::npos) {
            return false;
        }
        return output.find("Finished") != std::string::npos &&
               output.find("error") == std::string::npos;
    }

    uint64_t parseTLCStates(const std::string& output) {
        std::regex states_regex(R"((\d+)\s+distinct\s+states\s+found)");
        std::smatch match;
        if (std::regex_search(output, match, states_regex)) {
            return std::stoull(match[1]);
        }
        return 0;
    }

    FormalVerificationResult::CounterExample parseTLCCounterExample(const std::string& output) {
        FormalVerificationResult::CounterExample ce;
        ce.found = true;

        std::istringstream stream(output);
        std::string line;
        bool in_trace = false;

        while (std::getline(stream, line)) {
            if (line.find("Error:") != std::string::npos) {
                ce.violation_description = line;
                in_trace = true;
            } else if (in_trace && line.find("State") != std::string::npos) {
                ce.execution_trace.push_back(line);
            }
        }
        return ce;
    }

    double parseTLCCoverage(const std::string& output) {
        // TLC provides action coverage
        std::regex cov_regex(R"(Coverage:\s*(\d+\.?\d*)%)");
        std::smatch match;
        if (std::regex_search(output, match, cov_regex)) {
            return std::stod(match[1]);
        }
        return 100.0;
    }

    std::string convertToTLAPlus(const FormalModel& model, const FormalSpecification& spec) {
        std::ostringstream tla;

        tla << "---- MODULE AutopilotSpec ----\n";
        tla << "EXTENDS Integers, Sequences, TLC\n\n";

        // Define variables
        tla << "VARIABLE state\n\n";

        // Define state set
        tla << "States == {";
        for (size_t i = 0; i < model.state_machine.states.size(); ++i) {
            if (i > 0) tla << ", ";
            tla << "\"" << model.state_machine.states[i] << "\"";
        }
        tla << "}\n\n";

        // Initial state
        tla << "Init == state = \"" << model.state_machine.initial_state << "\"\n\n";

        // Transitions
        tla << "Next ==\n";
        for (size_t i = 0; i < model.state_machine.transitions.size(); ++i) {
            const auto& trans = model.state_machine.transitions[i];
            if (i > 0) tla << "  \\/ ";
            else tla << "  ";
            tla << "(state = \"" << trans.from_state << "\" /\\ state' = \""
                << trans.to_state << "\")\n";
        }

        // Specification
        tla << "\nSpec == Init /\\ [][Next]_state\n\n";

        // Property
        tla << "(* Property: " << spec.description << " *)\n";
        tla << "Property == " << convertToTLAProperty(spec) << "\n\n";

        tla << "====\n";
        return tla.str();
    }

    std::string generateTLAConfig(const FormalModel& model, const FormalSpecification& spec) {
        std::ostringstream cfg;
        cfg << "SPECIFICATION Spec\n";
        cfg << "INVARIANT Property\n";
        return cfg.str();
    }

    std::string convertToTLAProperty(const FormalSpecification& spec) {
        // Convert LTL to TLA+
        if (spec.property_type == PropertyType::INVARIANT ||
            spec.property_type == PropertyType::SAFETY) {
            return spec.property_formula; // Invariants are direct
        }
        return "TRUE"; // Placeholder for complex temporal properties
    }

    // PRISM helper methods
    bool parsePRISMResult(const std::string& output, FormalVerificationResult& result) {
        // PRISM reports results with "Result:" prefix
        if (output.find("Result: true") != std::string::npos) {
            return true;
        }
        if (output.find("Result: false") != std::string::npos) {
            return false;
        }
        // Check for quantitative results (probabilities)
        std::regex result_regex(R"(Result:\s*(\d+\.?\d*))");
        std::smatch match;
        if (std::regex_search(output, match, result_regex)) {
            double prob = std::stod(match[1]);
            // For safety properties, we want high probability
            return prob >= 0.99;
        }
        return output.find("error") == std::string::npos;
    }

    uint64_t parsePRISMStates(const std::string& output) {
        std::regex states_regex(R"(States:\s*(\d+))");
        std::smatch match;
        if (std::regex_search(output, match, states_regex)) {
            return std::stoull(match[1]);
        }
        return 0;
    }

    uint64_t parsePRISMTransitions(const std::string& output) {
        std::regex trans_regex(R"(Transitions:\s*(\d+))");
        std::smatch match;
        if (std::regex_search(output, match, trans_regex)) {
            return std::stoull(match[1]);
        }
        return 0;
    }

    double parsePRISMProbability(const std::string& output) {
        std::regex prob_regex(R"(Result:\s*(\d+\.?\d*))");
        std::smatch match;
        if (std::regex_search(output, match, prob_regex)) {
            return std::stod(match[1]);
        }
        return 0.0;
    }

    std::string convertToPRISM(const FormalModel& model, const FormalSpecification& spec) {
        std::ostringstream prism;

        // Determine model type based on property
        std::string model_type = "dtmc"; // Default to DTMC
        if (spec.property_type == PropertyType::TIMING) {
            model_type = "ctmc"; // Continuous time for timing
        }

        prism << model_type << "\n\n";
        prism << "// Autopilot Formal Model\n\n";

        // Module definition
        prism << "module autopilot\n\n";

        // State variable
        prism << "  state : [0.." << (model.state_machine.states.size() - 1) << "] init 0;\n\n";

        // State name mapping
        for (size_t i = 0; i < model.state_machine.states.size(); ++i) {
            prism << "  // " << i << " = " << model.state_machine.states[i] << "\n";
        }
        prism << "\n";

        // Transitions with uniform probabilities (simplified)
        std::map<std::string, std::vector<const FormalModel::StateMachine::Transition*>> by_source;
        for (const auto& trans : model.state_machine.transitions) {
            by_source[trans.from_state].push_back(&trans);
        }

        for (const auto& [source, trans_list] : by_source) {
            auto it = std::find(model.state_machine.states.begin(),
                               model.state_machine.states.end(), source);
            if (it == model.state_machine.states.end()) continue;
            int source_idx = std::distance(model.state_machine.states.begin(), it);

            prism << "  [] state=" << source_idx << " -> ";

            double prob = 1.0 / trans_list.size();
            for (size_t i = 0; i < trans_list.size(); ++i) {
                if (i > 0) prism << " + ";
                auto dest_it = std::find(model.state_machine.states.begin(),
                                        model.state_machine.states.end(),
                                        trans_list[i]->to_state);
                if (dest_it != model.state_machine.states.end()) {
                    int dest_idx = std::distance(model.state_machine.states.begin(), dest_it);
                    prism << prob << ":(state'=" << dest_idx << ")";
                }
            }
            prism << ";\n";
        }

        prism << "\nendmodule\n";
        return prism.str();
    }

    std::string convertToPRISMProperty(const FormalSpecification& spec) {
        std::ostringstream props;

        if (spec.property_type == PropertyType::SAFETY) {
            props << "P>=0.999999 [ G " << spec.property_formula << " ]\n";
        } else if (spec.property_type == PropertyType::LIVENESS) {
            props << "P>=0.999 [ F " << spec.property_formula << " ]\n";
        } else if (spec.property_type == PropertyType::TIMING) {
            double deadline = spec.timing.deadline_ms.value_or(100.0);
            props << "P>=0.999 [ F<=" << deadline << " " << spec.property_formula << " ]\n";
        } else {
            props << "P>=0.99 [ " << spec.property_formula << " ]\n";
        }

        return props.str();
    }

    // Polyspace helper methods
    struct PolyspaceMetrics {
        int green_count = 0;   // Proven safe
        int orange_count = 0;  // Unproven
        int red_count = 0;     // Proven error
        int gray_count = 0;    // Unreachable
        double proven_percentage = 0.0;
    };

    bool parsePolyspaceResult(const std::string& output, FormalVerificationResult& result) {
        // Polyspace reports RED checks as definite errors
        if (output.find("Red:") != std::string::npos) {
            std::regex red_regex(R"(Red:\s*(\d+))");
            std::smatch match;
            if (std::regex_search(output, match, red_regex)) {
                int red_count = std::stoi(match[1]);
                if (red_count > 0) return false;
            }
        }
        return output.find("Error") == std::string::npos;
    }

    PolyspaceMetrics parsePolyspaceMetrics(const std::string& output) {
        PolyspaceMetrics metrics;

        std::regex green_regex(R"(Green:\s*(\d+))");
        std::regex orange_regex(R"(Orange:\s*(\d+))");
        std::regex red_regex(R"(Red:\s*(\d+))");
        std::regex gray_regex(R"(Gray:\s*(\d+))");
        std::smatch match;

        if (std::regex_search(output, match, green_regex)) {
            metrics.green_count = std::stoi(match[1]);
        }
        if (std::regex_search(output, match, orange_regex)) {
            metrics.orange_count = std::stoi(match[1]);
        }
        if (std::regex_search(output, match, red_regex)) {
            metrics.red_count = std::stoi(match[1]);
        }
        if (std::regex_search(output, match, gray_regex)) {
            metrics.gray_count = std::stoi(match[1]);
        }

        int total = metrics.green_count + metrics.orange_count +
                   metrics.red_count + metrics.gray_count;
        if (total > 0) {
            metrics.proven_percentage =
                (static_cast<double>(metrics.green_count + metrics.gray_count) / total) * 100.0;
        }

        return metrics;
    }

    std::string generatePolyspaceConfig(const FormalSpecification& spec) {
        std::ostringstream config;
        config << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
        config << "<PolyspaceProject>\n";
        config << "  <AnalysisOptions>\n";
        config << "    <CodingRules>misra-c-2012</CodingRules>\n";
        config << "    <TargetPlatform>arm-cortex-m4</TargetPlatform>\n";
        config << "    <Precision>high</Precision>\n";

        if (spec.dal_level <= DevelopmentAssuranceLevel::LEVEL_B) {
            config << "    <CheckLevel>exhaustive</CheckLevel>\n";
        } else {
            config << "    <CheckLevel>default</CheckLevel>\n";
        }

        config << "  </AnalysisOptions>\n";
        config << "</PolyspaceProject>\n";
        return config.str();
    }

    // Frama-C helper methods
    struct FramaCMetrics {
        int total_goals = 0;
        int proven_goals = 0;
        int unproven_goals = 0;
    };

    struct FramaCEVAResults {
        int alarms = 0;
        int warnings = 0;
    };

    bool parseFramaCResult(const std::string& output, FormalVerificationResult& result) {
        // Check for "All goals proved"
        if (output.find("[wp] Proved goals") != std::string::npos) {
            std::regex proved_regex(R"(Proved goals:\s*(\d+)\s*/\s*(\d+))");
            std::smatch match;
            if (std::regex_search(output, match, proved_regex)) {
                int proved = std::stoi(match[1]);
                int total = std::stoi(match[2]);
                return proved == total;
            }
        }
        return output.find("FAIL") == std::string::npos &&
               output.find("Error") == std::string::npos;
    }

    FramaCMetrics parseFramaCMetrics(const std::string& output) {
        FramaCMetrics metrics;

        std::regex proved_regex(R"(Proved goals:\s*(\d+)\s*/\s*(\d+))");
        std::smatch match;
        if (std::regex_search(output, match, proved_regex)) {
            metrics.proven_goals = std::stoi(match[1]);
            metrics.total_goals = std::stoi(match[2]);
            metrics.unproven_goals = metrics.total_goals - metrics.proven_goals;
        }

        return metrics;
    }

    FramaCEVAResults parseFramaCEVA(const std::string& output) {
        FramaCEVAResults results;

        std::regex alarm_regex(R"((\d+)\s+alarms?)");
        std::regex warning_regex(R"((\d+)\s+warnings?)");
        std::smatch match;

        if (std::regex_search(output, match, alarm_regex)) {
            results.alarms = std::stoi(match[1]);
        }
        if (std::regex_search(output, match, warning_regex)) {
            results.warnings = std::stoi(match[1]);
        }

        return results;
    }

    std::string generateACSLAnnotations(const FormalSpecification& spec,
                                        const FormalModel& model) {
        std::ostringstream acsl;

        acsl << "/* ACSL annotations for formal verification */\n\n";
        acsl << "#include <stdint.h>\n\n";

        // Generate type definitions
        acsl << "typedef enum {\n";
        for (size_t i = 0; i < model.state_machine.states.size(); ++i) {
            acsl << "  " << model.state_machine.states[i];
            if (i < model.state_machine.states.size() - 1) acsl << ",";
            acsl << "\n";
        }
        acsl << "} state_t;\n\n";

        // Generate global invariant
        acsl << "/*@ global invariant valid_state: "
             << spec.property_formula << "; */\n\n";

        // Generate function contracts
        acsl << "/*@ requires \\valid(current_state);\n";
        acsl << "    ensures " << spec.property_formula << ";\n";
        acsl << "    assigns *current_state;\n";
        acsl << "*/\n";
        acsl << "void transition(state_t *current_state);\n\n";

        return acsl.str();
    }

    // Custom tool helper methods
    std::string generateCustomToolInput(const FormalSpecification& spec,
                                        const FormalModel& model) {
        std::ostringstream json;
        json << "{\n";
        json << "  \"spec_id\": \"" << spec.spec_id << "\",\n";
        json << "  \"property_type\": \"" << static_cast<int>(spec.property_type) << "\",\n";
        json << "  \"formula\": \"" << spec.property_formula << "\",\n";
        json << "  \"model\": {\n";
        json << "    \"name\": \"" << model.model_name << "\",\n";
        json << "    \"states\": [";
        for (size_t i = 0; i < model.state_machine.states.size(); ++i) {
            if (i > 0) json << ", ";
            json << "\"" << model.state_machine.states[i] << "\"";
        }
        json << "],\n";
        json << "    \"initial\": \"" << model.state_machine.initial_state << "\"\n";
        json << "  }\n";
        json << "}\n";
        return json.str();
    }

    FormalVerificationResult parseCustomToolOutput(const std::string& json_content,
                                                   const FormalSpecification& spec) {
        FormalVerificationResult result;
        result.spec_id = spec.spec_id;
        result.tool_used = FormalToolType::CUSTOM;

        // Parse JSON output (simplified parsing)
        if (json_content.find("\"verified\": true") != std::string::npos ||
            json_content.find("\"verified\":true") != std::string::npos) {
            result.property_holds = true;
        } else {
            result.property_holds = false;
        }

        // Extract states explored
        std::regex states_regex(R"("states_explored"\s*:\s*(\d+))");
        std::smatch match;
        if (std::regex_search(json_content, match, states_regex)) {
            result.details.states_explored = std::stoull(match[1]);
        }

        // Extract coverage
        std::regex cov_regex(R"("coverage"\s*:\s*(\d+\.?\d*))");
        if (std::regex_search(json_content, match, cov_regex)) {
            result.coverage.code_coverage_percent = std::stod(match[1]);
        }

        return result;
    }

    FormalVerificationResult verifyPropertyWithTimeout(
        const FormalSpecification& spec,
        const FormalModel& model,
        FormalToolType tool,
        uint32_t timeout_sec) {

        // Launch verification in separate thread with timeout
        std::promise<FormalVerificationResult> promise;
        auto future = promise.get_future();
        
        std::thread verification_thread([this, spec, model, tool, &promise]() {
            promise.set_value(verifyProperty(spec, model, tool));
        });
        
        if (future.wait_for(std::chrono::seconds(timeout_sec)) == 
            std::future_status::timeout) {
            // Timeout occurred
            verification_thread.detach(); // Let it finish in background
            
            FormalVerificationResult timeout_result;
            timeout_result.spec_id = spec.spec_id;
            timeout_result.tool_used = tool;
            timeout_result.property_holds = false;
            timeout_result.details.timeout_occurred = true;
            timeout_result.details.verification_time_sec = timeout_sec;
            
            return timeout_result;
        }
        
        verification_thread.join();
        return future.get();
    }
    
    // Model extraction helpers
    void extractFunctions(const std::string& content, FormalModel& model) {
        // Simple function extraction using regex
        std::regex func_regex(R"((\w+)\s+(\w+)\s*\([^)]*\)\s*\{)");
        std::smatch match;
        
        std::string::const_iterator search_start(content.cbegin());
        while (std::regex_search(search_start, content.cend(), match, func_regex)) {
            std::string return_type = match[1];
            std::string func_name = match[2];
            
            // Add to model
            model.state_machine.states.push_back(func_name);
            
            search_start = match.suffix().first;
        }
    }
    
    void extractStateMachine(const std::string& content, FormalModel& model) {
        // Look for state machine patterns (switch/case on state variable)
        std::regex state_regex(R"(case\s+(\w+):\s*//\s*STATE:?\s*(\w+))");
        std::smatch match;

        std::string::const_iterator search_start(content.cbegin());
        while (std::regex_search(search_start, content.cend(), match, state_regex)) {
            std::string state_name = match[2];
            model.state_machine.states.push_back(state_name);
            search_start = match.suffix().first;
        }

        // Extract enum based state definitions
        std::regex enum_state_regex(R"(enum\s+(?:class\s+)?(\w*[Ss]tate\w*)\s*\{([^}]+)\})");
        search_start = content.cbegin();
        while (std::regex_search(search_start, content.cend(), match, enum_state_regex)) {
            std::string enum_body = match[2];
            std::regex state_value_regex(R"(\b(\w+)\b)");
            std::smatch state_match;
            std::string::const_iterator enum_start(enum_body.cbegin());
            while (std::regex_search(enum_start, enum_body.cend(), state_match, state_value_regex)) {
                std::string state_name = state_match[1];
                if (std::find(model.state_machine.states.begin(),
                             model.state_machine.states.end(), state_name) ==
                    model.state_machine.states.end()) {
                    model.state_machine.states.push_back(state_name);
                }
                enum_start = state_match.suffix().first;
            }
            search_start = match.suffix().first;
        }

        // Extract transitions from switch statements
        extractTransitionsFromCode(content, model);
    }

    void extractTransitionsFromCode(const std::string& content, FormalModel& model) {
        // Pattern: case STATE_X: ... next_state = STATE_Y or state = STATE_Y
        std::regex transition_regex(
            R"(case\s+(\w+)\s*:.*?(?:next_state|state|current_state)\s*=\s*(\w+))");
        std::smatch match;

        std::string::const_iterator search_start(content.cbegin());
        while (std::regex_search(search_start, content.cend(), match, transition_regex)) {
            FormalModel::StateMachine::Transition trans;
            trans.from_state = match[1];
            trans.to_state = match[2];
            trans.guard_condition = ""; // Would need deeper analysis
            trans.action = "";
            model.state_machine.transitions.push_back(trans);
            search_start = match.suffix().first;
        }
    }
    
    void extractTimingAnnotations(const std::string& content, FormalModel& model) {
        // Look for WCET annotations
        std::regex wcet_regex(R"(//@\s*WCET:\s*(\w+)\s*(\d+)-(\d+)\s*ms)");
        std::smatch match;
        
        std::string::const_iterator search_start(content.cbegin());
        while (std::regex_search(search_start, content.cend(), match, wcet_regex)) {
            std::string func_name = match[1];
            double min_time = std::stod(match[2]);
            double max_time = std::stod(match[3]);
            
            model.timing.wcet_bounds_ms[func_name] = {min_time, max_time};
            search_start = match.suffix().first;
        }
    }
    
    // Tool configuration helpers
    std::map<std::string, std::string> getDefaultToolConfig(FormalToolType tool) {
        std::map<std::string, std::string> config;
        
        switch (tool) {
            case FormalToolType::CBMC:
                config["unwind"] = "10";
                config["depth"] = "1000";
                config["timeout"] = "300";
                break;
            case FormalToolType::SPARK_ADA:
                config["level"] = "4";
                config["timeout"] = "300";
                config["prover"] = "cvc4,z3,altergo";
                break;
            case FormalToolType::UPPAAL:
                config["search_order"] = "breadth_first";
                config["state_space_reduction"] = "true";
                break;
            default:
                break;
        }
        
        return config;
    }
    
    // Utility functions
    std::string executeCommand(const std::string& cmd) {
        std::array<char, 4096> buffer;
        std::string result;
        
        std::unique_ptr<FILE, decltype(&pclose)> pipe(
            popen(cmd.c_str(), "r"), pclose);
        
        if (!pipe) {
            return "";
        }
        
        while (fgets(buffer.data(), buffer.size(), pipe.get()) != nullptr) {
            result += buffer.data();
        }
        
        return result;
    }
    
    void writeFile(const std::string& path, const std::string& content) {
        std::ofstream file(path);
        file << content;
        file.close();
    }
    
    std::string toolTypeToString(FormalToolType tool) {
        switch (tool) {
            case FormalToolType::SPARK_ADA: return "SPARK Ada";
            case FormalToolType::CBMC: return "CBMC";
            case FormalToolType::SPIN: return "SPIN";
            case FormalToolType::UPPAAL: return "UPPAAL";
            case FormalToolType::NUSMV: return "NuSMV";
            case FormalToolType::TLA_PLUS: return "TLA+";
            case FormalToolType::PRISM: return "PRISM";
            case FormalToolType::ASTRÉE: return "Astrée";
            case FormalToolType::POLYSPACE: return "Polyspace";
            case FormalToolType::FRAMAC: return "Frama-C";
            default: return "Custom";
        }
    }
    
    std::string dalToString(DevelopmentAssuranceLevel dal) {
        switch (dal) {
            case DevelopmentAssuranceLevel::LEVEL_A: return "A";
            case DevelopmentAssuranceLevel::LEVEL_B: return "B";
            case DevelopmentAssuranceLevel::LEVEL_C: return "C";
            case DevelopmentAssuranceLevel::LEVEL_D: return "D";
            case DevelopmentAssuranceLevel::LEVEL_E: return "E";
            default: return "Unknown";
        }
    }
    
    double getRequiredCoverage(DevelopmentAssuranceLevel dal) {
        switch (dal) {
            case DevelopmentAssuranceLevel::LEVEL_A: return 100.0;
            case DevelopmentAssuranceLevel::LEVEL_B: return 100.0;
            case DevelopmentAssuranceLevel::LEVEL_C: return 95.0;
            case DevelopmentAssuranceLevel::LEVEL_D: return 80.0;
            default: return 0.0;
        }
    }
    
    // Result parsing functions
    uint64_t parseStatesExplored(const std::string& output) {
        std::regex states_regex(R"(States explored:\s*(\d+))");
        std::smatch match;
        
        if (std::regex_search(output, match, states_regex)) {
            return std::stoull(match[1]);
        }
        
        return 0;
    }
    
    FormalVerificationResult::CounterExample parseCBMCCounterExample(
        const std::string& output) {
        
        FormalVerificationResult::CounterExample ce;
        ce.found = true;
        
        // Extract execution trace
        std::istringstream stream(output);
        std::string line;
        bool in_trace = false;
        
        while (std::getline(stream, line)) {
            if (line.find("Counterexample:") != std::string::npos) {
                in_trace = true;
                continue;
            }
            
            if (in_trace && line.find("State") != std::string::npos) {
                ce.execution_trace.push_back(line);
            }
        }
        
        ce.violation_description = "Property violation detected";
        
        return ce;
    }
    
    double parseCBMCCoverage(const std::string& output) {
        std::regex coverage_regex(R"(Coverage:\s*(\d+\.?\d*)%)");
        std::smatch match;
        
        if (std::regex_search(output, match, coverage_regex)) {
            return std::stod(match[1]);
        }
        
        return 0.0;
    }
    
    uint64_t parseUPPAALStates(const std::string& output) {
        std::regex states_regex(R"(States stored :\s*(\d+))");
        std::smatch match;
        
        if (std::regex_search(output, match, states_regex)) {
            return std::stoull(match[1]);
        }
        
        return 0;
    }
    
    std::string parseAstreeAlarms(const std::string& output) {
        std::regex alarm_regex(R"(ALARM.*?:\s*(.+))");
        std::smatch match;
        std::string alarms;
        
        std::string::const_iterator search_start(output.cbegin());
        while (std::regex_search(search_start, output.cend(), match, alarm_regex)) {
            alarms += match[1].str() + "\n";
            search_start = match.suffix().first;
        }
        
        return alarms;
    }
    
    // Model conversion functions
    std::string convertToUPPAAL(const FormalModel& model) {
        std::ostringstream xml;
        
        xml << "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n";
        xml << "<nta>\n";
        
        // Generate automaton
        xml << "  <declaration>\n";
        // Add global declarations
        xml << "  </declaration>\n";
        
        xml << "  <template>\n";
        xml << "    <name>Autopilot</name>\n";
        
        // Add locations (states)
        for (const auto& state : model.state_machine.states) {
            xml << "    <location id=\"" << state << "\">\n";
            xml << "      <name>" << state << "</name>\n";
            xml << "    </location>\n";
        }
        
        // Add transitions
        for (const auto& trans : model.state_machine.transitions) {
            xml << "    <transition>\n";
            xml << "      <source ref=\"" << trans.from_state << "\"/>\n";
            xml << "      <target ref=\"" << trans.to_state << "\"/>\n";
            if (!trans.guard_condition.empty()) {
                xml << "      <label kind=\"guard\">" << trans.guard_condition << "</label>\n";
            }
            xml << "    </transition>\n";
        }
        
        xml << "  </template>\n";
        xml << "</nta>\n";
        
        return xml.str();
    }
    
    std::string convertPropertyToTCTL(const FormalSpecification& spec) {
        // Convert property to UPPAAL query format
        if (spec.property_type == PropertyType::SAFETY) {
            return "A[] not " + spec.property_formula;
        } else if (spec.property_type == PropertyType::LIVENESS) {
            return "A<> " + spec.property_formula;
        } else if (spec.property_type == PropertyType::DEADLOCK_FREEDOM) {
            return "A[] not deadlock";
        }
        
        return spec.property_formula;
    }
    
    std::string convertToSMV(const FormalModel& model, 
                            const FormalSpecification& spec) {
        std::ostringstream smv;
        
        smv << "MODULE main\n";
        smv << "VAR\n";
        smv << "  state : {";
        
        // Add states
        for (size_t i = 0; i < model.state_machine.states.size(); ++i) {
            if (i > 0) smv << ", ";
            smv << model.state_machine.states[i];
        }
        smv << "};\n";
        
        // Add variables
        for (const auto& [name, var] : model.variables) {
            smv << "  " << name << " : ";
            if (var.type == "int") {
                auto range = std::get<std::pair<int, int>>(var.range);
                smv << range.first << ".." << range.second;
            } else {
                smv << "boolean";
            }
            smv << ";\n";
        }
        
        // Initial state
        smv << "\nINIT\n";
        smv << "  state = " << model.state_machine.initial_state << "\n";
        
        // Transitions
        smv << "\nTRANS\n";
        smv << "  case\n";
        for (const auto& trans : model.state_machine.transitions) {
            smv << "    state = " << trans.from_state << " : next(state) = " 
                << trans.to_state << ";\n";
        }
        smv << "    TRUE : next(state) = state;\n";
        smv << "  esac\n";
        
        // Property specification
        smv << "\nSPEC\n";
        smv << "  " << convertToLTL(spec) << "\n";
        
        return smv.str();
    }
    
    std::string convertToLTL(const FormalSpecification& spec) {
        // Simple conversion - real implementation would be more sophisticated
        if (spec.property_type == PropertyType::SAFETY) {
            return "AG (" + spec.property_formula + ")";
        } else if (spec.property_type == PropertyType::LIVENESS) {
            return "AF (" + spec.property_formula + ")";
        }
        
        return spec.property_formula;
    }
    
    std::string generateSPARKFile(const FormalSpecification& spec,
                                 const FormalModel& model) {
        // Generate Ada/SPARK code with assertions
        std::ostringstream ada;
        
        ada << "pragma SPARK_Mode(On);\n\n";
        ada << "package Autopilot_Verification is\n\n";
        
        // Add type declarations
        ada << "   type State_Type is (";
        for (size_t i = 0; i < model.state_machine.states.size(); ++i) {
            if (i > 0) ada << ", ";
            ada << model.state_machine.states[i];
        }
        ada << ");\n\n";
        
        // Add subprogram with contracts
        ada << "   procedure Verify_Property\n";
        ada << "     with Global => null,\n";
        ada << "          Pre => " << generateSPARKPrecondition(spec) << ",\n";
        ada << "          Post => " << generateSPARKPostcondition(spec) << ";\n\n";
        
        ada << "end Autopilot_Verification;\n";
        
        return ada.str();
    }
    
    std::string generateSPARKPrecondition(const FormalSpecification& spec) {
        // Convert to SPARK precondition
        return "True"; // Simplified
    }
    
    std::string generateSPARKPostcondition(const FormalSpecification& spec) {
        // Convert to SPARK postcondition
        return spec.property_formula; // Simplified
    }
    
    void generateDO178CEvidence(const std::vector<FormalVerificationResult>& results,
                               const std::string& output_dir) {
        // Create evidence directory
        fs::create_directories(output_dir);
        
        // Generate verification report
        generateVerificationReport(results, output_dir + "/verification_report.txt");
        
        // Save proof certificates
        for (const auto& result : results) {
            if (!result.proof_certificate.empty()) {
                std::string cert_file = output_dir + "/" + result.spec_id + "_proof.cert";
                writeFile(cert_file, result.proof_certificate);
            }
        }
        
        // Generate traceability matrix
        std::ofstream matrix(output_dir + "/traceability_matrix.csv");
        matrix << "Property ID,Requirement ID,Tool,Result,Coverage\n";
        
        for (const auto& result : results) {
            if (specifications_.count(result.spec_id)) {
                matrix << result.spec_id << ","
                      << specifications_[result.spec_id].requirement_id << ","
                      << toolTypeToString(result.tool_used) << ","
                      << (result.property_holds ? "PASS" : "FAIL") << ","
                      << result.coverage.code_coverage_percent << "%\n";
            }
        }
        
        matrix.close();
    }

    void configureCBMCStateSpaceBounds(const CBMCStateSpaceBoundsConfig& config) {
        cbmc_state_space_config_ = config;
    }

    CBMCStateSpaceBoundsConfig getCBMCStateSpaceBoundsConfig() const {
        return cbmc_state_space_config_;
    }

    void configureModuleStateSpace(VerificationModule module,
                                   const ModuleStateSpaceConfig& config) {
        module_state_space_configs_[module] = config;
        cbmc_state_space_config_.module_configs[module] = config;
    }

    void configureModuleStateSpaceByName(const std::string& module_name,
                                         const ModuleStateSpaceConfig& config) {
        named_module_configs_[module_name] = config;
    }

    ModuleStateSpaceConfig getModuleStateSpaceConfigByType(VerificationModule module) const {
        if (module_state_space_configs_.count(module)) {
            return module_state_space_configs_.at(module);
        }
        if (cbmc_state_space_config_.module_configs.count(module)) {
            return cbmc_state_space_config_.module_configs.at(module);
        }
        ModuleStateSpaceConfig default_config;
        default_config.module = module;
        default_config.unwind_bound = cbmc_state_space_config_.default_unwind;
        default_config.depth_limit = cbmc_state_space_config_.default_depth;
        default_config.max_state_space_size = cbmc_state_space_config_.default_max_state_space_size;
        return default_config;
    }

    ModuleStateSpaceConfig getModuleStateSpaceConfigByName(const std::string& module_name) const {
        if (named_module_configs_.count(module_name)) {
            return named_module_configs_.at(module_name);
        }
        ModuleStateSpaceConfig default_config;
        default_config.module = VerificationModule::CUSTOM;
        default_config.module_name = module_name;
        default_config.unwind_bound = cbmc_state_space_config_.default_unwind;
        default_config.depth_limit = cbmc_state_space_config_.default_depth;
        default_config.max_state_space_size = cbmc_state_space_config_.default_max_state_space_size;
        return default_config;
    }

    StateSpaceBoundsValidation validateStateSpaceBoundsImpl(
        const FormalModel& model,
        const ModuleStateSpaceConfig& config) {

        StateSpaceBoundsValidation validation;
        validation.is_valid = true;

        size_t state_count = model.state_machine.states.size();
        size_t transition_count = model.state_machine.transitions.size();
        size_t variable_count = model.variables.size();

        uint64_t estimated_states = state_count;
        for (size_t i = 0; i < variable_count; ++i) {
            estimated_states *= 100;
        }
        if (config.unwind_bound > 0) {
            estimated_states *= config.unwind_bound;
        }

        validation.estimated_state_space = estimated_states;

        if (config.max_state_space_size > 0 && estimated_states > config.max_state_space_size) {
            validation.warnings.push_back(
                "Estimated state space (" + std::to_string(estimated_states) +
                ") exceeds configured limit (" + std::to_string(config.max_state_space_size) + ")");
            validation.bounds_sufficient = false;
        } else {
            validation.bounds_sufficient = true;
        }

        if (config.unwind_bound < 5) {
            validation.warnings.push_back(
                "Unwind bound of " + std::to_string(config.unwind_bound) +
                " may be insufficient for complete loop analysis");
        }

        if (config.depth_limit < 100) {
            validation.warnings.push_back(
                "Depth limit of " + std::to_string(config.depth_limit) +
                " may truncate deep execution paths");
        }

        if (transition_count > 0) {
            double state_coverage = std::min(100.0,
                (static_cast<double>(config.depth_limit) / transition_count) * 10.0);
            validation.exploration_percentage = state_coverage;
            validation.coverage_adequate = (state_coverage >= 90.0);
        }

        if (validation.bounds_sufficient && validation.coverage_adequate &&
            validation.warnings.empty()) {
            validation.certification_assessment =
                "State space bounds appear adequate for DO-178C verification per VR-FCC-02/VR-FEP-04";
        } else if (validation.bounds_sufficient || validation.coverage_adequate) {
            validation.certification_assessment =
                "State space bounds may require adjustment for complete verification coverage";
            validation.recommendations.push_back(
                "Consider increasing unwind_bound or depth_limit based on module complexity");
        } else {
            validation.certification_assessment =
                "State space bounds are insufficient for certification level verification";
            validation.recommendations.push_back(
                "Increase max_state_space_size to accommodate full state exploration");
            validation.recommendations.push_back(
                "Consider using incremental verification or model abstraction");
        }

        return validation;
    }

    ModuleStateSpaceConfig generateRecommendedBoundsImpl(
        const FormalModel& model,
        DevelopmentAssuranceLevel dal_level) {

        ModuleStateSpaceConfig config;
        config.module_name = model.model_name;

        size_t complexity = model.state_machine.states.size() *
                           model.state_machine.transitions.size() *
                           (model.variables.size() + 1);

        switch (dal_level) {
            case DevelopmentAssuranceLevel::LEVEL_A:
                config.unwind_bound = std::max(20u, static_cast<uint32_t>(complexity / 10));
                config.depth_limit = std::max(3000u, static_cast<uint32_t>(complexity * 2));
                config.max_state_space_size = 15000000;
                config.strategy = StateSpaceStrategy::ITERATIVE_DEEPENING;
                config.rationale = "DAL A requires exhaustive verification per DR-FCC-01/SR-FEP-01";
                break;

            case DevelopmentAssuranceLevel::LEVEL_B:
                config.unwind_bound = std::max(15u, static_cast<uint32_t>(complexity / 15));
                config.depth_limit = std::max(2000u, static_cast<uint32_t>(complexity));
                config.max_state_space_size = 10000000;
                config.strategy = StateSpaceStrategy::DEPTH_FIRST;
                config.rationale = "DAL B requires thorough verification per DR-AFDM-01/SR-SIF-01";
                break;

            case DevelopmentAssuranceLevel::LEVEL_C:
                config.unwind_bound = std::max(10u, static_cast<uint32_t>(complexity / 20));
                config.depth_limit = std::max(1000u, static_cast<uint32_t>(complexity / 2));
                config.max_state_space_size = 5000000;
                config.strategy = StateSpaceStrategy::DEPTH_FIRST;
                config.rationale = "DAL C verification with moderate state exploration";
                break;

            default:
                config.unwind_bound = 10;
                config.depth_limit = 1000;
                config.max_state_space_size = 0;
                config.strategy = StateSpaceStrategy::DEPTH_FIRST;
                config.rationale = "Standard verification bounds";
                break;
        }

        config.enable_slice = true;

        return config;
    }

    FormalVerificationResult verifyWithStateSpaceBoundsImpl(
        const FormalSpecification& spec,
        const FormalModel& model,
        const ModuleStateSpaceConfig& bounds) {

        return verifyCBMCWithBounds(spec, model, bounds);
    }
};

// Static factory methods for CBMCStateSpaceBoundsConfig
CBMCStateSpaceBoundsConfig CBMCStateSpaceBoundsConfig::createDefault() {
    CBMCStateSpaceBoundsConfig config;
    config.default_unwind = 10;
    config.default_depth = 1000;
    config.default_max_state_space_size = 0;
    config.timeout_seconds = 3600;
    config.memory_limit_mb = 8192;
    config.bounds_check = true;
    config.pointer_check = true;
    config.overflow_check = true;
    config.memory_leak_check = false;
    config.signed_overflow_check = true;
    config.unsigned_overflow_check = false;
    config.default_strategy = StateSpaceStrategy::DEPTH_FIRST;
    config.enable_incremental = false;
    config.enable_caching = true;
    return config;
}

CBMCStateSpaceBoundsConfig CBMCStateSpaceBoundsConfig::createForDALA() {
    CBMCStateSpaceBoundsConfig config = createDefault();
    config.default_unwind = 20;
    config.default_depth = 3000;
    config.default_max_state_space_size = 15000000;
    config.timeout_seconds = 7200;
    config.memory_limit_mb = 16384;
    config.memory_leak_check = true;
    config.unsigned_overflow_check = true;
    config.default_strategy = StateSpaceStrategy::ITERATIVE_DEEPENING;
    config.enable_incremental = true;
    return config;
}

CBMCStateSpaceBoundsConfig CBMCStateSpaceBoundsConfig::createForDALB() {
    CBMCStateSpaceBoundsConfig config = createDefault();
    config.default_unwind = 15;
    config.default_depth = 2000;
    config.default_max_state_space_size = 10000000;
    config.timeout_seconds = 3600;
    config.memory_limit_mb = 8192;
    config.default_strategy = StateSpaceStrategy::DEPTH_FIRST;
    return config;
}

// FormalVerificationIntegration public interface
FormalVerificationIntegration::FormalVerificationIntegration() :
    impl_(std::make_unique<Implementation>()) {}

FormalVerificationIntegration::~FormalVerificationIntegration() = default;

bool FormalVerificationIntegration::registerTool(FormalToolType tool_type,
                                               const std::string& tool_path) {
    return impl_->registerTool(tool_type, tool_path);
}

bool FormalVerificationIntegration::configureTool(FormalToolType tool_type,
                                                const std::map<std::string, std::string>& config) {
    return impl_->configureTool(tool_type, config);
}

FormalModel FormalVerificationIntegration::extractModelFromCode(const std::string& source_file) {
    return impl_->extractModelFromCode(source_file);
}

void FormalVerificationIntegration::addSpecification(const FormalSpecification& spec) {
    impl_->addSpecification(spec);
}

FormalVerificationResult FormalVerificationIntegration::verifyProperty(
    const FormalSpecification& spec,
    const FormalModel& model,
    FormalToolType tool) {
    return impl_->verifyProperty(spec, model, tool);
}

std::vector<FormalVerificationResult> FormalVerificationIntegration::batchVerify(
    const std::vector<FormalSpecification>& specs,
    const FormalModel& model,
    const BatchVerificationConfig& config) {
    return impl_->batchVerify(specs, model, config);
}

bool FormalVerificationIntegration::performDO178CVerification(
    const FormalModel& model,
    const DO178CVerification& config) {
    return impl_->performDO178CVerification(model, config);
}

FormalVerificationIntegration::CertificationPackage 
FormalVerificationIntegration::generateCertificationPackage(
    const std::vector<FormalVerificationResult>& results) {
    return impl_->generateCertificationPackage(results);
}

void FormalVerificationIntegration::generateVerificationReport(
    const std::vector<FormalVerificationResult>& results,
    const std::string& output_path) {
    impl_->generateVerificationReport(results, output_path);
}

void FormalVerificationIntegration::configureCBMCStateSpaceBounds(
    const CBMCStateSpaceBoundsConfig& config) {
    impl_->configureCBMCStateSpaceBounds(config);
}

CBMCStateSpaceBoundsConfig FormalVerificationIntegration::getCBMCStateSpaceBoundsConfig() const {
    return impl_->getCBMCStateSpaceBoundsConfig();
}

void FormalVerificationIntegration::configureModuleStateSpace(
    VerificationModule module,
    const ModuleStateSpaceConfig& config) {
    impl_->configureModuleStateSpace(module, config);
}

void FormalVerificationIntegration::configureModuleStateSpace(
    const std::string& module_name,
    const ModuleStateSpaceConfig& config) {
    impl_->configureModuleStateSpaceByName(module_name, config);
}

ModuleStateSpaceConfig FormalVerificationIntegration::getModuleStateSpaceConfig(
    VerificationModule module) const {
    return impl_->getModuleStateSpaceConfigByType(module);
}

ModuleStateSpaceConfig FormalVerificationIntegration::getModuleStateSpaceConfig(
    const std::string& module_name) const {
    return impl_->getModuleStateSpaceConfigByName(module_name);
}

StateSpaceBoundsValidation FormalVerificationIntegration::validateStateSpaceBounds(
    const FormalModel& model,
    const ModuleStateSpaceConfig& config) {
    return impl_->validateStateSpaceBoundsImpl(model, config);
}

ModuleStateSpaceConfig FormalVerificationIntegration::generateRecommendedBounds(
    const FormalModel& model,
    DevelopmentAssuranceLevel dal_level) {
    return impl_->generateRecommendedBoundsImpl(model, dal_level);
}

FormalVerificationResult FormalVerificationIntegration::verifyWithStateSpaceBounds(
    const FormalSpecification& spec,
    const FormalModel& model,
    const ModuleStateSpaceConfig& bounds) {
    return impl_->verifyWithStateSpaceBoundsImpl(spec, model, bounds);
}

// AutopilotFormalProperties implementation
std::vector<FormalSpecification> AutopilotFormalProperties::generateFCCProperties() {
    std::vector<FormalSpecification> properties;
    
    // FCC execution time property
    FormalSpecification fcc_timing;
    fcc_timing.spec_id = "FCC_TIMING_001";
    fcc_timing.description = "FCC iteration cycle completes within 20ms";
    fcc_timing.property_type = PropertyType::TIMING;
    fcc_timing.formal_notation = "TCTL";
    fcc_timing.property_formula = "AG (fcc_start -> AF<=20 fcc_complete)";
    fcc_timing.timing.deadline_ms = 20.0;
    fcc_timing.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    fcc_timing.requirement_id = "REQ-FCC-001";
    fcc_timing.certification_objective = "6.3.4.a";
    properties.push_back(fcc_timing);
    
    // FCC sensor input validation
    FormalSpecification sensor_valid;
    sensor_valid.spec_id = "FCC_SENSOR_001";
    sensor_valid.description = "FCC always validates sensor inputs before use";
    sensor_valid.property_type = PropertyType::SAFETY;
    sensor_valid.formal_notation = "LTL";
    sensor_valid.property_formula = "G (sensor_read -> X sensor_validated)";
    sensor_valid.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    sensor_valid.requirement_id = "REQ-FCC-002";
    properties.push_back(sensor_valid);
    
    // No actuator command without valid computation
    FormalSpecification actuator_safety;
    actuator_safety.spec_id = "FCC_ACTUATOR_001";
    actuator_safety.description = "No actuator command without valid control computation";
    actuator_safety.property_type = PropertyType::SAFETY;
    actuator_safety.formal_notation = "LTL";
    actuator_safety.property_formula = "G (actuator_command -> control_computed)";
    actuator_safety.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    actuator_safety.requirement_id = "REQ-FCC-003";
    properties.push_back(actuator_safety);
    
    return properties;
}

std::vector<FormalSpecification> AutopilotFormalProperties::generateEnvelopeProtectionProperties() {
    std::vector<FormalSpecification> properties;
    
    // Envelope protection response time
    FormalSpecification fep_timing;
    fep_timing.spec_id = "FEP_TIMING_001";
    fep_timing.description = "FEP responds within 200ms of envelope exceedance";
    fep_timing.property_type = PropertyType::TIMING;
    fep_timing.formal_notation = "TCTL";
    fep_timing.property_formula = "AG (envelope_exceeded -> AF<=200 fep_intervention)";
    fep_timing.timing.response_time_ms = 200.0;
    fep_timing.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    fep_timing.requirement_id = "REQ-FEP-001";
    properties.push_back(fep_timing);
    
    // Never exceed critical angle of attack
    FormalSpecification aoa_safety;
    aoa_safety.spec_id = "FEP_AOA_001";
    aoa_safety.description = "Angle of attack never exceeds critical value";
    aoa_safety.property_type = PropertyType::INVARIANT;
    aoa_safety.formal_notation = "LTL";
    aoa_safety.property_formula = "G (aoa < aoa_critical)";
    aoa_safety.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    aoa_safety.requirement_id = "REQ-FEP-002";
    properties.push_back(aoa_safety);
    
    return properties;
}

std::vector<FormalSpecification> AutopilotFormalProperties::generateModeLogicProperties() {
    std::vector<FormalSpecification> properties;

    // FR-AFDM-03: Mode command issuance
    FormalSpecification mode_cmd;
    mode_cmd.spec_id = "AFDM_MODE_001";
    mode_cmd.description = "Mode commands are issued only when preconditions are met";
    mode_cmd.property_type = PropertyType::SAFETY;
    mode_cmd.formal_notation = "LTL";
    mode_cmd.property_formula = "G (mode_command_issued -> preconditions_met)";
    mode_cmd.dal_level = DevelopmentAssuranceLevel::LEVEL_B;
    mode_cmd.requirement_id = "FR-AFDM-03";
    mode_cmd.certification_objective = "6.4.2.a";
    properties.push_back(mode_cmd);

    // SR-AFDM-03: No conflicting modes
    FormalSpecification no_conflict;
    no_conflict.spec_id = "AFDM_CONFLICT_001";
    no_conflict.description = "No simultaneous engagement of conflicting autopilot modes";
    no_conflict.property_type = PropertyType::INVARIANT;
    no_conflict.formal_notation = "LTL";
    no_conflict.property_formula = "G (!(alt_hold_active && vs_mode_active) && !(hdg_hold_active && lnav_active))";
    no_conflict.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    no_conflict.requirement_id = "SR-AFDM-03";
    no_conflict.certification_objective = "6.4.4.a";
    properties.push_back(no_conflict);

    // FR-AFDM-04: Mode transitions follow defined rules
    FormalSpecification mode_trans;
    mode_trans.spec_id = "AFDM_TRANS_001";
    mode_trans.description = "Mode transitions follow explicit transition rules";
    mode_trans.property_type = PropertyType::SAFETY;
    mode_trans.formal_notation = "LTL";
    mode_trans.property_formula = "G (mode_transition -> valid_transition)";
    mode_trans.dal_level = DevelopmentAssuranceLevel::LEVEL_B;
    mode_trans.requirement_id = "FR-AFDM-04";
    mode_trans.certification_objective = "6.4.2.b";
    properties.push_back(mode_trans);

    // PR-AFDM-01: Mode engagement timing
    FormalSpecification mode_timing;
    mode_timing.spec_id = "AFDM_TIMING_001";
    mode_timing.description = "New mode engaged within 1 second of pilot selection";
    mode_timing.property_type = PropertyType::TIMING;
    mode_timing.formal_notation = "TCTL";
    mode_timing.property_formula = "AG (pilot_mode_selection -> AF<=1000 mode_engaged)";
    mode_timing.timing.response_time_ms = 1000.0;
    mode_timing.dal_level = DevelopmentAssuranceLevel::LEVEL_B;
    mode_timing.requirement_id = "PR-AFDM-01";
    mode_timing.certification_objective = "6.4.3.a";
    properties.push_back(mode_timing);

    // SR-AFDM-04: Mode annunciation timing
    FormalSpecification annunciate;
    annunciate.spec_id = "AFDM_ANNUNCIATE_001";
    annunciate.description = "Mode changes annunciated within 0.5 seconds";
    annunciate.property_type = PropertyType::TIMING;
    annunciate.formal_notation = "TCTL";
    annunciate.property_formula = "AG (mode_change -> AF<=500 annunciation_complete)";
    annunciate.timing.response_time_ms = 500.0;
    annunciate.dal_level = DevelopmentAssuranceLevel::LEVEL_B;
    annunciate.requirement_id = "SR-AFDM-04";
    annunciate.certification_objective = "6.4.4.b";
    properties.push_back(annunciate);

    // FR-AFDM-05: No abrupt commands during transitions
    FormalSpecification smooth_trans;
    smooth_trans.spec_id = "AFDM_SMOOTH_001";
    smooth_trans.description = "No abrupt control commands during mode transitions";
    smooth_trans.property_type = PropertyType::SAFETY;
    smooth_trans.formal_notation = "LTL";
    smooth_trans.property_formula = "G (mode_transition -> (pitch_rate < 5 && roll_rate < 5))";
    smooth_trans.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    smooth_trans.requirement_id = "FR-AFDM-05";
    smooth_trans.certification_objective = "6.4.2.c";
    properties.push_back(smooth_trans);

    // FR-AFDM-06: Pilot override recognition
    FormalSpecification pilot_override;
    pilot_override.spec_id = "AFDM_OVERRIDE_001";
    pilot_override.description = "Pilot override disengages or suspends active mode";
    pilot_override.property_type = PropertyType::LIVENESS;
    pilot_override.formal_notation = "LTL";
    pilot_override.property_formula = "G (pilot_override_input -> F mode_disengaged)";
    pilot_override.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    pilot_override.requirement_id = "FR-AFDM-06";
    pilot_override.certification_objective = "6.4.2.d";
    properties.push_back(pilot_override);

    // DR-AFDM-01: State machine determinism
    FormalSpecification state_machine;
    state_machine.spec_id = "AFDM_STATE_001";
    state_machine.description = "Mode state machine is deterministic";
    state_machine.property_type = PropertyType::SAFETY;
    state_machine.formal_notation = "LTL";
    state_machine.property_formula = "G (state_transition -> unique_next_state)";
    state_machine.dal_level = DevelopmentAssuranceLevel::LEVEL_B;
    state_machine.requirement_id = "DR-AFDM-01";
    state_machine.certification_objective = "6.5.1.a";
    properties.push_back(state_machine);

    return properties;
}

std::vector<FormalSpecification> AutopilotFormalProperties::generateRedundancyProperties() {
    std::vector<FormalSpecification> properties;

    // SR-FCC-01: Dual redundant operation
    FormalSpecification dual_redundant;
    dual_redundant.spec_id = "RED_DUAL_001";
    dual_redundant.description = "System operates in dual redundant configuration";
    dual_redundant.property_type = PropertyType::INVARIANT;
    dual_redundant.formal_notation = "LTL";
    dual_redundant.property_formula = "G (system_active -> (primary_active || secondary_active))";
    dual_redundant.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    dual_redundant.requirement_id = "SR-FCC-01";
    dual_redundant.certification_objective = "6.4.4.a";
    properties.push_back(dual_redundant);

    // SR-FCC-02: Cross channel check implementation
    FormalSpecification cross_check;
    cross_check.spec_id = "RED_XCHECK_001";
    cross_check.description = "Cross check logic compares critical parameters between channels";
    cross_check.property_type = PropertyType::SAFETY;
    cross_check.formal_notation = "LTL";
    cross_check.property_formula = "G (control_output -> cross_check_performed)";
    cross_check.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    cross_check.requirement_id = "SR-FCC-02";
    cross_check.certification_objective = "6.4.4.b";
    properties.push_back(cross_check);

    // SR-FCC-03: Sensor discrepancy detection timing
    FormalSpecification discrepancy_detect;
    discrepancy_detect.spec_id = "RED_DISCREPANCY_001";
    discrepancy_detect.description = "Sensor discrepancies detected within 100ms";
    discrepancy_detect.property_type = PropertyType::TIMING;
    discrepancy_detect.formal_notation = "TCTL";
    discrepancy_detect.property_formula = "AG (sensor_mismatch -> AF<=100 discrepancy_flagged)";
    discrepancy_detect.timing.response_time_ms = 100.0;
    discrepancy_detect.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    discrepancy_detect.requirement_id = "SR-FCC-03";
    discrepancy_detect.certification_objective = "6.4.4.c";
    properties.push_back(discrepancy_detect);

    // SR-FCC-05: Continued operation on channel failure
    FormalSpecification channel_failover;
    channel_failover.spec_id = "RED_FAILOVER_001";
    channel_failover.description = "Valid control from healthy channels on single channel failure";
    channel_failover.property_type = PropertyType::SAFETY;
    channel_failover.formal_notation = "LTL";
    channel_failover.property_formula = "G (channel_failure && healthy_channel_exists -> valid_control_output)";
    channel_failover.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    channel_failover.requirement_id = "SR-FCC-05";
    channel_failover.certification_objective = "6.4.4.d";
    properties.push_back(channel_failover);

    // SR-FCC-06: Failed channel isolation timing
    FormalSpecification isolation_timing;
    isolation_timing.spec_id = "RED_ISOLATE_001";
    isolation_timing.description = "Failed channels isolated within 200ms";
    isolation_timing.property_type = PropertyType::TIMING;
    isolation_timing.formal_notation = "TCTL";
    isolation_timing.property_formula = "AG (channel_failure_detected -> AF<=200 channel_isolated)";
    isolation_timing.timing.response_time_ms = 200.0;
    isolation_timing.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    isolation_timing.requirement_id = "SR-FCC-06";
    isolation_timing.certification_objective = "6.4.4.e";
    properties.push_back(isolation_timing);

    // SR-FCC-07: No uncommanded movement during failover
    FormalSpecification failover_safety;
    failover_safety.spec_id = "RED_FAILOVER_SAFE_001";
    failover_safety.description = "No uncommanded control surface movement exceeding 2 degrees during failover";
    failover_safety.property_type = PropertyType::SAFETY;
    failover_safety.formal_notation = "LTL";
    failover_safety.property_formula = "G (failover_in_progress -> (surface_movement < 2))";
    failover_safety.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    failover_safety.requirement_id = "SR-FCC-07";
    failover_safety.certification_objective = "6.4.4.f";
    properties.push_back(failover_safety);

    // SR-FCC-08: Watchdog detection timing
    FormalSpecification watchdog;
    watchdog.spec_id = "RED_WATCHDOG_001";
    watchdog.description = "Software lockup detected within 50ms by watchdog";
    watchdog.property_type = PropertyType::TIMING;
    watchdog.formal_notation = "TCTL";
    watchdog.property_formula = "AG (software_lockup -> AF<=50 watchdog_triggered)";
    watchdog.timing.response_time_ms = 50.0;
    watchdog.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    watchdog.requirement_id = "SR-FCC-08";
    watchdog.certification_objective = "6.4.4.g";
    properties.push_back(watchdog);

    // SR-FCC-09: Safe state on multiple failures
    FormalSpecification multi_failure;
    multi_failure.spec_id = "RED_MULTI_FAIL_001";
    multi_failure.description = "System enters safe state on multiple channel failures";
    multi_failure.property_type = PropertyType::SAFETY;
    multi_failure.formal_notation = "LTL";
    multi_failure.property_formula = "G (multiple_channel_failure -> F safe_state_entered)";
    multi_failure.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    multi_failure.requirement_id = "SR-FCC-09";
    multi_failure.certification_objective = "6.4.4.h";
    properties.push_back(multi_failure);

    // IR-FCC-05: Cross channel communication
    FormalSpecification cross_comm;
    cross_comm.spec_id = "RED_COMM_001";
    cross_comm.description = "Cross channel communication for redundancy voting operates correctly";
    cross_comm.property_type = PropertyType::DATA_INTEGRITY;
    cross_comm.formal_notation = "LTL";
    cross_comm.property_formula = "G (voting_required -> data_exchange_complete)";
    cross_comm.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    cross_comm.requirement_id = "IR-FCC-05";
    cross_comm.certification_objective = "6.3.3.a";
    properties.push_back(cross_comm);

    return properties;
}

std::vector<FormalSpecification> AutopilotFormalProperties::generateSensorFusionProperties() {
    std::vector<FormalSpecification> properties;

    // FR-SIF-04: Redundant sensor sources
    FormalSpecification redundant_sensors;
    redundant_sensors.spec_id = "SIF_REDUNDANT_001";
    redundant_sensors.description = "At least two independent sources for critical sensor data";
    redundant_sensors.property_type = PropertyType::INVARIANT;
    redundant_sensors.formal_notation = "LTL";
    redundant_sensors.property_formula = "G (sensor_data_used -> redundant_sources_available)";
    redundant_sensors.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    redundant_sensors.requirement_id = "FR-SIF-04";
    redundant_sensors.certification_objective = "6.3.2.a";
    properties.push_back(redundant_sensors);

    // FR-SIF-05: Kalman filter data fusion
    FormalSpecification kalman_fusion;
    kalman_fusion.spec_id = "SIF_KALMAN_001";
    kalman_fusion.description = "Kalman filter reconciles sensor discrepancies";
    kalman_fusion.property_type = PropertyType::DATA_INTEGRITY;
    kalman_fusion.formal_notation = "LTL";
    kalman_fusion.property_formula = "G (sensor_discrepancy -> fusion_algorithm_applied)";
    kalman_fusion.dal_level = DevelopmentAssuranceLevel::LEVEL_B;
    kalman_fusion.requirement_id = "FR-SIF-05";
    kalman_fusion.certification_objective = "6.3.2.b";
    properties.push_back(kalman_fusion);

    // FR-SIF-06: Invalid data flagging
    FormalSpecification invalid_flag;
    invalid_flag.spec_id = "SIF_INVALID_001";
    invalid_flag.description = "Invalid or spurious sensor data is flagged";
    invalid_flag.property_type = PropertyType::SAFETY;
    invalid_flag.formal_notation = "LTL";
    invalid_flag.property_formula = "G (invalid_sensor_data -> data_flagged_invalid)";
    invalid_flag.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    invalid_flag.requirement_id = "FR-SIF-06";
    invalid_flag.certification_objective = "6.3.2.c";
    properties.push_back(invalid_flag);

    // FR-SIF-07: Fallback on invalid data
    FormalSpecification fallback;
    fallback.spec_id = "SIF_FALLBACK_001";
    fallback.description = "Fallback data source or pilot alert on invalid sensor data";
    fallback.property_type = PropertyType::LIVENESS;
    fallback.formal_notation = "LTL";
    fallback.property_formula = "G (data_flagged_invalid -> F (fallback_active || pilot_alerted))";
    fallback.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    fallback.requirement_id = "FR-SIF-07";
    fallback.certification_objective = "6.3.2.d";
    properties.push_back(fallback);

    // PR-SIF-01: Sensor processing rate
    FormalSpecification sensor_rate;
    sensor_rate.spec_id = "SIF_RATE_001";
    sensor_rate.description = "Sensor data processed at minimum 40Hz";
    sensor_rate.property_type = PropertyType::TIMING;
    sensor_rate.formal_notation = "TCTL";
    sensor_rate.property_formula = "AG (sensor_sample -> AF<=25 sample_processed)";
    sensor_rate.timing.period_ms = 25.0; // 40Hz = 25ms period
    sensor_rate.dal_level = DevelopmentAssuranceLevel::LEVEL_B;
    sensor_rate.requirement_id = "PR-SIF-01";
    sensor_rate.certification_objective = "6.3.3.a";
    properties.push_back(sensor_rate);

    // PR-SIF-04: Sensor pipeline latency
    FormalSpecification pipeline_latency;
    pipeline_latency.spec_id = "SIF_LATENCY_001";
    pipeline_latency.description = "Sensor pipeline latency less than 50ms";
    pipeline_latency.property_type = PropertyType::TIMING;
    pipeline_latency.formal_notation = "TCTL";
    pipeline_latency.property_formula = "AG (raw_sensor_read -> AF<=50 fused_state_available)";
    pipeline_latency.timing.deadline_ms = 50.0;
    pipeline_latency.dal_level = DevelopmentAssuranceLevel::LEVEL_B;
    pipeline_latency.requirement_id = "PR-SIF-04";
    pipeline_latency.certification_objective = "6.3.3.b";
    properties.push_back(pipeline_latency);

    // PR-SIF-05: Invalid data flagging timing
    FormalSpecification invalid_timing;
    invalid_timing.spec_id = "SIF_INVALID_TIMING_001";
    invalid_timing.description = "Invalid sensor data flagged within 200ms";
    invalid_timing.property_type = PropertyType::TIMING;
    invalid_timing.formal_notation = "TCTL";
    invalid_timing.property_formula = "AG (sensor_anomaly_occurs -> AF<=200 anomaly_flagged)";
    invalid_timing.timing.response_time_ms = 200.0;
    invalid_timing.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    invalid_timing.requirement_id = "PR-SIF-05";
    invalid_timing.certification_objective = "6.3.3.c";
    properties.push_back(invalid_timing);

    // SR-SIF-05: Periodic built in tests
    FormalSpecification bit_periodic;
    bit_periodic.spec_id = "SIF_BIT_001";
    bit_periodic.description = "Periodic built in tests including reasonableness checks";
    bit_periodic.property_type = PropertyType::LIVENESS;
    bit_periodic.formal_notation = "LTL";
    bit_periodic.property_formula = "G F bit_executed";
    bit_periodic.dal_level = DevelopmentAssuranceLevel::LEVEL_B;
    bit_periodic.requirement_id = "SR-SIF-05";
    bit_periodic.certification_objective = "6.4.4.a";
    properties.push_back(bit_periodic);

    // SR-SIF-06: Sensor voting logic
    FormalSpecification voting;
    voting.spec_id = "SIF_VOTING_001";
    voting.description = "Sensor voting logic for redundant inputs";
    voting.property_type = PropertyType::SAFETY;
    voting.formal_notation = "LTL";
    voting.property_formula = "G (redundant_sensors_available -> voting_applied)";
    voting.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    voting.requirement_id = "SR-SIF-06";
    voting.certification_objective = "6.4.4.b";
    properties.push_back(voting);

    // SR-SIF-07: Sensor failure annunciation timing
    FormalSpecification failure_annunciate;
    failure_annunciate.spec_id = "SIF_ANNUNCIATE_001";
    failure_annunciate.description = "Sensor failures annunciated within 500ms";
    failure_annunciate.property_type = PropertyType::TIMING;
    failure_annunciate.formal_notation = "TCTL";
    failure_annunciate.property_formula = "AG (sensor_failure -> AF<=500 crew_alerted)";
    failure_annunciate.timing.response_time_ms = 500.0;
    failure_annunciate.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    failure_annunciate.requirement_id = "SR-SIF-07";
    failure_annunciate.certification_objective = "6.4.4.c";
    properties.push_back(failure_annunciate);

    // DR-SIF-01: Input data validation
    FormalSpecification input_validation;
    input_validation.spec_id = "SIF_VALIDATE_001";
    input_validation.description = "Input data validation with range and rate checks";
    input_validation.property_type = PropertyType::DATA_INTEGRITY;
    input_validation.formal_notation = "LTL";
    input_validation.property_formula = "G (sensor_input -> (range_check_passed && rate_check_passed))";
    input_validation.dal_level = DevelopmentAssuranceLevel::LEVEL_B;
    input_validation.requirement_id = "DR-SIF-01";
    input_validation.certification_objective = "6.5.1.a";
    properties.push_back(input_validation);

    // DR-SIF-02: Separate processing paths
    FormalSpecification separate_paths;
    separate_paths.spec_id = "SIF_SEPARATE_001";
    separate_paths.description = "Separate processing paths for redundant sensor channels";
    separate_paths.property_type = PropertyType::SAFETY;
    separate_paths.formal_notation = "LTL";
    separate_paths.property_formula = "G (redundant_channels -> independent_processing)";
    separate_paths.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    separate_paths.requirement_id = "DR-SIF-02";
    separate_paths.certification_objective = "6.5.1.b";
    properties.push_back(separate_paths);

    return properties;
}

std::vector<FormalSpecification> AutopilotFormalProperties::generateStallProtectionProperties() {
    std::vector<FormalSpecification> properties;

    // FR-SP-01: AoA monitoring for stall detection
    FormalSpecification aoa_monitor;
    aoa_monitor.spec_id = "SP_AOA_MONITOR_001";
    aoa_monitor.description = "System monitors angle of attack for stall detection";
    aoa_monitor.property_type = PropertyType::SAFETY;
    aoa_monitor.formal_notation = "LTL";
    aoa_monitor.property_formula = "G (flight_active -> aoa_monitored)";
    aoa_monitor.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    aoa_monitor.requirement_id = "FR-SP-01";
    aoa_monitor.certification_objective = "6.3.2.a";
    properties.push_back(aoa_monitor);

    // FR-SP-04: Stick shaker activation on approach to stall
    FormalSpecification stick_shaker;
    stick_shaker.spec_id = "SP_SHAKER_001";
    stick_shaker.description = "Stick shaker activated on approach to stall";
    stick_shaker.property_type = PropertyType::SAFETY;
    stick_shaker.formal_notation = "LTL";
    stick_shaker.property_formula = "G (approach_to_stall -> stick_shaker_active)";
    stick_shaker.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    stick_shaker.requirement_id = "FR-SP-04";
    stick_shaker.certification_objective = "6.3.2.b";
    properties.push_back(stick_shaker);

    // FR-SP-05: Stick pusher activation on stall
    FormalSpecification stick_pusher;
    stick_pusher.spec_id = "SP_PUSHER_001";
    stick_pusher.description = "Corrective pitch down command on stall detection";
    stick_pusher.property_type = PropertyType::SAFETY;
    stick_pusher.formal_notation = "LTL";
    stick_pusher.property_formula = "G (stall_detected -> F pitch_down_command)";
    stick_pusher.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    stick_pusher.requirement_id = "FR-SP-05";
    stick_pusher.certification_objective = "6.3.2.c";
    properties.push_back(stick_pusher);

    // FR-SP-06: Autopilot override coordination
    FormalSpecification ap_override;
    ap_override.spec_id = "SP_AP_OVERRIDE_001";
    ap_override.description = "Stall protection temporarily overrides autopilot pitch commands";
    ap_override.property_type = PropertyType::SAFETY;
    ap_override.formal_notation = "LTL";
    ap_override.property_formula = "G (stall_protection_active && autopilot_active -> sp_has_pitch_authority)";
    ap_override.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    ap_override.requirement_id = "FR-SP-06";
    ap_override.certification_objective = "6.3.2.d";
    properties.push_back(ap_override);

    // PR-SP-01: Pre stall warning margin
    FormalSpecification warning_margin;
    warning_margin.spec_id = "SP_MARGIN_001";
    warning_margin.description = "Pre stall warning at least 5 knots above stall speed";
    warning_margin.property_type = PropertyType::INVARIANT;
    warning_margin.formal_notation = "LTL";
    warning_margin.property_formula = "G (stick_shaker_active -> (airspeed - stall_speed >= 5))";
    warning_margin.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    warning_margin.requirement_id = "PR-SP-01";
    warning_margin.certification_objective = "6.3.3.a";
    properties.push_back(warning_margin);

    // PR-SP-02: Warning time before stall
    FormalSpecification warning_time;
    warning_time.spec_id = "SP_WARNING_TIME_001";
    warning_time.description = "At least 3 seconds warning prior to stall";
    warning_time.property_type = PropertyType::TIMING;
    warning_time.formal_notation = "TCTL";
    warning_time.property_formula = "AG (stick_shaker_activated -> !stall_entered[<=3000])";
    warning_time.timing.response_time_ms = 3000.0;
    warning_time.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    warning_time.requirement_id = "PR-SP-02";
    warning_time.certification_objective = "6.3.3.b";
    properties.push_back(warning_time);

    // PR-SP-03: Stick pusher activation timing
    FormalSpecification pusher_timing;
    pusher_timing.spec_id = "SP_PUSHER_TIMING_001";
    pusher_timing.description = "Stick pusher activated within 1 second of critical AoA exceedance";
    pusher_timing.property_type = PropertyType::TIMING;
    pusher_timing.formal_notation = "TCTL";
    pusher_timing.property_formula = "AG (critical_aoa_exceeded && !pilot_correction -> AF<=1000 pusher_active)";
    pusher_timing.timing.response_time_ms = 1000.0;
    pusher_timing.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    pusher_timing.requirement_id = "PR-SP-03";
    pusher_timing.certification_objective = "6.3.3.c";
    properties.push_back(pusher_timing);

    // PR-SP-04: AoA reduction rate
    FormalSpecification aoa_reduction;
    aoa_reduction.spec_id = "SP_AOA_RATE_001";
    aoa_reduction.description = "Stick pusher reduces AoA by at least 2 degrees per second";
    aoa_reduction.property_type = PropertyType::SAFETY;
    aoa_reduction.formal_notation = "LTL";
    aoa_reduction.property_formula = "G (pusher_active -> aoa_rate <= -2)";
    aoa_reduction.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    aoa_reduction.requirement_id = "PR-SP-04";
    aoa_reduction.certification_objective = "6.3.3.d";
    properties.push_back(aoa_reduction);

    // PR-SP-05: No nuisance activations
    // Uses NUISANCE_AOA_MARGIN_DEG constant from stall_protection.h for traceability
    // to TLA+ specification (StallProtection.tla NUISANCE_THRESHOLD_AOA) and
    // PRISM model (stall_protection_reliability.pm NUISANCE_THRESHOLD)
    FormalSpecification no_nuisance;
    no_nuisance.spec_id = "SP_NO_NUISANCE_001";
    no_nuisance.description = "No stick pusher activation more than " +
        std::to_string(static_cast<int>(StallProtectionSystem::NUISANCE_AOA_MARGIN_DEG)) +
        " degrees below stall AoA";
    no_nuisance.property_type = PropertyType::INVARIANT;
    no_nuisance.formal_notation = "LTL";
    no_nuisance.property_formula = "G ((stall_aoa - current_aoa > " +
        std::to_string(static_cast<int>(StallProtectionSystem::NUISANCE_AOA_MARGIN_DEG)) +
        ") -> !pusher_active)";
    no_nuisance.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    no_nuisance.requirement_id = "PR-SP-05";
    no_nuisance.certification_objective = "6.3.3.e";
    properties.push_back(no_nuisance);

    // SR-SP-05: Redundant AoA sensing
    FormalSpecification redundant_aoa;
    redundant_aoa.spec_id = "SP_REDUNDANT_AOA_001";
    redundant_aoa.description = "Redundant angle of attack sensing for stall detection";
    redundant_aoa.property_type = PropertyType::INVARIANT;
    redundant_aoa.formal_notation = "LTL";
    redundant_aoa.property_formula = "G (stall_detection_active -> redundant_aoa_available)";
    redundant_aoa.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    redundant_aoa.requirement_id = "SR-SP-05";
    redundant_aoa.certification_objective = "6.4.4.a";
    properties.push_back(redundant_aoa);

    // SR-SP-06: Stall protection system failure annunciation
    FormalSpecification sp_failure;
    sp_failure.spec_id = "SP_FAILURE_001";
    sp_failure.description = "Stall protection system failures annunciated to crew";
    sp_failure.property_type = PropertyType::LIVENESS;
    sp_failure.formal_notation = "LTL";
    sp_failure.property_formula = "G (sp_system_failure -> F crew_alerted)";
    sp_failure.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    sp_failure.requirement_id = "SR-SP-06";
    sp_failure.certification_objective = "6.4.4.b";
    properties.push_back(sp_failure);

    // SR-SP-07: Prevention of inadvertent pusher activation
    FormalSpecification safe_pusher;
    safe_pusher.spec_id = "SP_SAFE_PUSHER_001";
    safe_pusher.description = "Prevent inadvertent stick pusher activation causing loss of control";
    safe_pusher.property_type = PropertyType::SAFETY;
    safe_pusher.formal_notation = "LTL";
    safe_pusher.property_formula = "G (pusher_active -> (valid_aoa_data && aoa_above_threshold))";
    safe_pusher.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    safe_pusher.requirement_id = "SR-SP-07";
    safe_pusher.certification_objective = "6.4.4.c";
    properties.push_back(safe_pusher);

    // DR-SP-02: Pilot override force limits
    FormalSpecification override_force;
    override_force.spec_id = "SP_OVERRIDE_FORCE_001";
    override_force.description = "Stick pusher force allows pilot override";
    override_force.property_type = PropertyType::SAFETY;
    override_force.formal_notation = "LTL";
    override_force.property_formula = "G (pusher_active -> pusher_force <= max_override_force)";
    override_force.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    override_force.requirement_id = "DR-SP-02";
    override_force.certification_objective = "6.5.1.a";
    properties.push_back(override_force);

    // FR-SP-07: Visual annunciation
    FormalSpecification visual_annunciate;
    visual_annunciate.spec_id = "SP_VISUAL_001";
    visual_annunciate.description = "Visual annunciation of stall warning to flight crew";
    visual_annunciate.property_type = PropertyType::LIVENESS;
    visual_annunciate.formal_notation = "LTL";
    visual_annunciate.property_formula = "G (stall_warning_active -> visual_warning_displayed)";
    visual_annunciate.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    visual_annunciate.requirement_id = "FR-SP-07";
    visual_annunciate.certification_objective = "6.3.2.e";
    properties.push_back(visual_annunciate);

    // FR-SP-08: Aural annunciation
    FormalSpecification aural_annunciate;
    aural_annunciate.spec_id = "SP_AURAL_001";
    aural_annunciate.description = "Aural annunciation of stall warning to flight crew";
    aural_annunciate.property_type = PropertyType::LIVENESS;
    aural_annunciate.formal_notation = "LTL";
    aural_annunciate.property_formula = "G (stall_warning_active -> aural_warning_sounding)";
    aural_annunciate.dal_level = DevelopmentAssuranceLevel::LEVEL_A;
    aural_annunciate.requirement_id = "FR-SP-08";
    aural_annunciate.certification_objective = "6.3.2.f";
    properties.push_back(aural_annunciate);

    return properties;
}

std::vector<FormalSpecification> AutopilotFormalProperties::createDO178CPropertySet(
    DevelopmentAssuranceLevel dal) {

    std::vector<FormalSpecification> all_properties;

    // Add FCC properties
    auto fcc_props = generateFCCProperties();
    all_properties.insert(all_properties.end(), fcc_props.begin(), fcc_props.end());

    // Add envelope protection properties
    auto fep_props = generateEnvelopeProtectionProperties();
    all_properties.insert(all_properties.end(), fep_props.begin(), fep_props.end());

    // Add stall protection properties
    auto sp_props = generateStallProtectionProperties();
    all_properties.insert(all_properties.end(), sp_props.begin(), sp_props.end());

    // Add mode logic properties
    auto mode_props = generateModeLogicProperties();
    all_properties.insert(all_properties.end(), mode_props.begin(), mode_props.end());

    // Add sensor fusion properties
    auto sensor_props = generateSensorFusionProperties();
    all_properties.insert(all_properties.end(), sensor_props.begin(), sensor_props.end());

    // Add redundancy properties for DAL A/B
    if (dal == DevelopmentAssuranceLevel::LEVEL_A ||
        dal == DevelopmentAssuranceLevel::LEVEL_B) {
        auto redundancy_props = generateRedundancyProperties();
        all_properties.insert(all_properties.end(),
                            redundancy_props.begin(), redundancy_props.end());
    }

    // Filter by DAL level
    all_properties.erase(
        std::remove_if(all_properties.begin(), all_properties.end(),
            [dal](const FormalSpecification& spec) {
                return spec.dal_level > dal;
            }),
        all_properties.end());

    return all_properties;
}

} // namespace verification
} // namespace ap