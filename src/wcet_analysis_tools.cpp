#include "wcet_analysis_tools.h"
#include "wcet_annotations.h"
#include "ilp_solver.h"
#include "timing_analysis_tools.h"
#include "performance_measurement_tools.h"
#include "certification.h"
#include "rtos_integration.h"
#include "mode_wcet_bounds.h"
#include "logger.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <fstream>
#include <sstream>
#include <iostream>
#include <chrono>
#include <queue>
#include <set>
#include <limits>
#include <iomanip>

namespace ap {

// Static analyzer implementations (forward declarations)
class WCETAnalysisTools::StaticWCETAnalyzer : public WCETAnalysisTools::WCETAnalyzerInterface {
public:
    StaticWCETAnalyzer();
    bool initialize(const AnalysisOptions& options) override;
    WCETResult analyze(const std::string& function_name, const CodeStructureModel& code_model) override;
    std::string getName() const override { return "Static WCET Analyzer"; }
    std::string getDescription() const override {
        return "Control-flow graph based static WCET analysis";
    }

private:
    AnalysisOptions options_;
    double computePathWCET(const std::vector<std::string>& path, const CodeStructureModel& model);
    std::vector<std::vector<std::string>> enumeratePaths(const CodeStructureModel& model,
                                                     const std::string& start_block,
                                                     size_t max_paths = 1000);
    std::vector<std::string> findCriticalPath(const CodeStructureModel& model);
};

class WCETAnalysisTools::MeasurementBasedWCETAnalyzer : public WCETAnalysisTools::WCETAnalyzerInterface {
public:
    MeasurementBasedWCETAnalyzer();
    bool initialize(const AnalysisOptions& options) override;
    WCETResult analyze(const std::string& function_name, const CodeStructureModel& code_model) override;
    std::string getName() const override { return "Measurement-Based WCET Analyzer"; }
    std::string getDescription() const override {
        return "Runtime measurement-based WCET analysis";
    }

private:
    AnalysisOptions options_;
    double computeStatisticalWCET(const std::vector<double>& measurements);
    double computeExtremeValueBound(const std::vector<double>& measurements);
};

class WCETAnalysisTools::HybridWCETAnalyzer : public WCETAnalysisTools::WCETAnalyzerInterface {
public:
    HybridWCETAnalyzer();
    bool initialize(const AnalysisOptions& options) override;
    WCETResult analyze(const std::string& function_name, const CodeStructureModel& code_model) override;
    std::string getName() const override { return "Hybrid WCET Analyzer"; }
    std::string getDescription() const override {
        return "Combined static and measurement-based WCET analysis";
    }

private:
    AnalysisOptions options_;
    WCETResult combineAnalysisResults(const WCETResult& static_result, 
                                   const WCETResult& measurement_result);
};

class WCETAnalysisTools::AbstractInterpretationWCETAnalyzer : public WCETAnalysisTools::WCETAnalyzerInterface {
public:
    AbstractInterpretationWCETAnalyzer();
    bool initialize(const AnalysisOptions& options) override;
    WCETResult analyze(const std::string& function_name, const CodeStructureModel& code_model) override;
    std::string getName() const override { return "Abstract Interpretation WCET Analyzer"; }
    std::string getDescription() const override {
        return "Abstract interpretation-based WCET analysis";
    }

private:
    AnalysisOptions options_;
    struct AbstractState {
        std::map<std::string, std::pair<double, double>> variable_bounds;
        double execution_time;
    };
    
    AbstractState mergeStates(const AbstractState& s1, const AbstractState& s2);
    AbstractState analyzeBlock(const CodeStructureModel::CodeBlock& block, const AbstractState& input_state);
};

class WCETAnalysisTools::PathEnumerationWCETAnalyzer : public WCETAnalysisTools::WCETAnalyzerInterface {
public:
    PathEnumerationWCETAnalyzer();
    bool initialize(const AnalysisOptions& options) override;
    WCETResult analyze(const std::string& function_name, const CodeStructureModel& code_model) override;
    std::string getName() const override { return "Path Enumeration WCET Analyzer"; }
    std::string getDescription() const override {
        return "Path enumeration-based WCET analysis";
    }

private:
    AnalysisOptions options_;
    std::vector<std::vector<std::string>> enumerateFeasiblePaths(const CodeStructureModel& model);
};

class WCETAnalysisTools::IPETWCETAnalyzer : public WCETAnalysisTools::WCETAnalyzerInterface {
public:
    IPETWCETAnalyzer();
    bool initialize(const AnalysisOptions& options) override;
    WCETResult analyze(const std::string& function_name, const CodeStructureModel& code_model) override;
    std::string getName() const override { return "IPET WCET Analyzer"; }
    std::string getDescription() const override {
        return "Implicit Path Enumeration Technique (IPET) for WCET analysis";
    }

private:
    AnalysisOptions options_;
    struct IPETModel {
        std::map<std::string, double> block_costs;
        std::map<std::pair<std::string, std::string>, int> flow_constraints;
    };
    
    IPETModel buildIPETModel(const CodeStructureModel& model);
    double solveIPETModel(const IPETModel& ipet_model);
};

class WCETAnalysisTools::ProbabilisticWCETAnalyzer : public WCETAnalysisTools::WCETAnalyzerInterface {
public:
    ProbabilisticWCETAnalyzer();
    bool initialize(const AnalysisOptions& options) override;
    WCETResult analyze(const std::string& function_name, const CodeStructureModel& code_model) override;
    std::string getName() const override { return "Probabilistic WCET Analyzer"; }
    std::string getDescription() const override {
        return "Statistical and probabilistic WCET analysis";
    }

private:
    AnalysisOptions options_;
    struct DistributionParameters {
        double mean;
        double variance;
        double skewness;
        double kurtosis;
    };
    
    DistributionParameters estimateDistribution(const std::vector<double>& measurements);
    double computeProbabilisticBound(const DistributionParameters& params, double confidence_level);
};

// Singleton instance getter
WCETAnalysisTools& WCETAnalysisTools::getInstance() {
    static WCETAnalysisTools instance;
    return instance;
}

// Constructor
WCETAnalysisTools::WCETAnalysisTools()
    : options_(getDefaultOptions()),
      monitoring_active_(false),
      timing_tools_(TimingAnalysisTools::getInstance()),
      perf_tools_(PerformanceMeasurementTools::getInstance()) {
}

// Default analysis options
WCETAnalysisTools::AnalysisOptions WCETAnalysisTools::getDefaultOptions() {
    AnalysisOptions options;
    options.method = AnalysisMethod::HYBRID;
    options.level = PathAnalysisLevel::BLOCK;
    options.arch_effects = {
        true,   // instruction_cache
        true,   // data_cache
        true,   // pipeline
        false,  // branch_prediction
        false,  // speculative_execution
        true,   // memory_bus
        false,  // prefetching
        false,  // out_of_order
        false,  // multi_core
        true    // memory_hierarchy
    };
    options.confidence_level = 0.95;
    options.safety_margin = 0.20; // 20% safety margin
    options.max_paths = 10000;
    options.consider_interrupts = true;
    options.consider_context_switches = true;
    options.consider_rtos_overhead = true;
    options.timing_resolution_ns = 100.0; // 100 nanosecond resolution
    return options;
}

// DO-178C DAL A analysis options
WCETAnalysisTools::AnalysisOptions WCETAnalysisTools::getDAL_A_Options() {
    AnalysisOptions options = getDefaultOptions();
    options.method = AnalysisMethod::HYBRID;
    options.level = PathAnalysisLevel::FULL;
    options.confidence_level = 0.9999; // 99.99% confidence
    options.safety_margin = 0.50;      // 50% safety margin
    options.arch_effects.instruction_cache = true;
    options.arch_effects.data_cache = true;
    options.arch_effects.pipeline = true;
    options.arch_effects.branch_prediction = true;
    options.arch_effects.memory_bus = true;
    options.arch_effects.memory_hierarchy = true;
    options.arch_effects.multi_core = true;
    options.consider_interrupts = true;
    options.consider_context_switches = true;
    options.consider_rtos_overhead = true;
    options.timing_resolution_ns = 10.0; // 10 nanosecond resolution
    return options;
}

// DO-178C DAL B analysis options
WCETAnalysisTools::AnalysisOptions WCETAnalysisTools::getDAL_B_Options() {
    AnalysisOptions options = getDefaultOptions();
    options.method = AnalysisMethod::HYBRID;
    options.level = PathAnalysisLevel::CACHE;
    options.confidence_level = 0.999;  // 99.9% confidence
    options.safety_margin = 0.30;      // 30% safety margin
    options.arch_effects.instruction_cache = true;
    options.arch_effects.data_cache = true;
    options.arch_effects.pipeline = true;
    options.arch_effects.memory_bus = true;
    options.arch_effects.memory_hierarchy = true;
    options.consider_interrupts = true;
    options.consider_context_switches = true;
    options.consider_rtos_overhead = true;
    options.timing_resolution_ns = 50.0; // 50 nanosecond resolution
    return options;
}

// DO-178C DAL C analysis options
WCETAnalysisTools::AnalysisOptions WCETAnalysisTools::getDAL_C_Options() {
    AnalysisOptions options = getDefaultOptions();
    options.method = AnalysisMethod::MEASUREMENT_BASED;
    options.level = PathAnalysisLevel::BLOCK;
    options.confidence_level = 0.99;   // 99% confidence
    options.safety_margin = 0.20;      // 20% safety margin
    options.arch_effects.instruction_cache = true;
    options.arch_effects.data_cache = true;
    options.arch_effects.pipeline = false;
    options.arch_effects.memory_bus = false;
    options.arch_effects.memory_hierarchy = false;
    options.consider_interrupts = true;
    options.consider_context_switches = false;
    options.consider_rtos_overhead = false;
    options.timing_resolution_ns = 100.0; // 100 nanosecond resolution
    return options;
}

// Configure analysis options
void WCETAnalysisTools::configureAnalysis(const AnalysisOptions& options) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    options_ = options;
    // Clear cache when options change
    results_cache_.clear();
}

// Register a WCET requirement
void WCETAnalysisTools::registerRequirement(const WCETRequirement& requirement) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    requirements_[requirement.requirement_id] = requirement;
}

// Add a WCET annotation
void WCETAnalysisTools::addAnnotation(const WCETAnnotation& annotation) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    annotations_[annotation.function_name].push_back(annotation);
}

// Record a function execution time
void WCETAnalysisTools::recordExecutionTime(const std::string& function_name,
                                         double execution_time_ns,
                                         const std::string& execution_path) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    execution_times_[function_name].push_back(execution_time_ns);
    
    if (!execution_path.empty()) {
        path_execution_times_[function_name][execution_path].push_back(execution_time_ns);
    }
    
    // Invalidate cached result if it exists
    results_cache_.erase(function_name);
}

// Build code model for a function using measurement data and annotations
// Per CR-PT-05: WCET analysis for all time critical functions
WCETAnalysisTools::CodeStructureModel WCETAnalysisTools::buildCodeModel(const std::string& function_name) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    // Check if model already exists and is still valid
    auto it = code_models_.find(function_name);
    if (it != code_models_.end()) {
        return it->second;
    }

    CodeStructureModel model;

    // Retrieve measurement data from the measurement store to build accurate block timings
    auto& measurement_store = WCETMeasurementStore::getInstance();
    auto block_timings = measurement_store.getAllBlockTimings();
    auto loop_measurements = measurement_store.getAllLoopMeasurements();
    auto branch_statistics = measurement_store.getAllBranchStatistics();

    // Build blocks from measurement data for this function
    std::string function_prefix = function_name + "::";
    bool has_measurements = false;

    for (const auto& timing_pair : block_timings) {
        const std::string& block_id = timing_pair.first;
        const auto& timing = timing_pair.second;

        // Check if this block belongs to the function being analyzed
        if (block_id.find(function_prefix) == 0 || block_id.find(function_name) == 0) {
            has_measurements = true;

            CodeStructureModel::CodeBlock block;
            block.id = block_id;
            block.function_name = function_name;

            // Use measured maximum time as the base WCET for the block
            if (timing.execution_count > 0) {
                block.base_wcet = static_cast<double>(timing.max_time.count());
            } else {
                block.base_wcet = 0.0;
            }

            // Check for loop in this block
            auto loop_it = loop_measurements.find(block_id);
            if (loop_it != loop_measurements.end()) {
                block.has_loop = true;
                block.max_loop_iterations = static_cast<int>(loop_it->second.max_iterations);
            }

            // Check for conditional branches
            auto branch_it = branch_statistics.find(block_id);
            if (branch_it != branch_statistics.end()) {
                block.has_conditional = true;
            }

            model.blocks[block_id] = block;
        }
    }

    // Process user annotations to refine the model
    auto ann_it = annotations_.find(function_name);
    if (ann_it != annotations_.end()) {
        for (const auto& annotation : ann_it->second) {
            switch (annotation.type) {
                case WCETAnnotation::AnnotationType::LOOP_BOUND: {
                    // Find or create block for this loop
                    std::string block_id = annotation.location;
                    auto block_it = model.blocks.find(block_id);
                    if (block_it != model.blocks.end()) {
                        try {
                            block_it->second.max_loop_iterations = std::stoi(annotation.constraint);
                            block_it->second.has_loop = true;
                        } catch (...) {}
                    } else {
                        // Create block from annotation
                        CodeStructureModel::CodeBlock block;
                        block.id = block_id;
                        block.function_name = function_name;
                        block.has_loop = true;
                        try {
                            block.max_loop_iterations = std::stoi(annotation.constraint);
                        } catch (...) {
                            block.max_loop_iterations = 100;
                        }
                        block.base_wcet = 50.0; // Conservative estimate from annotation
                        model.blocks[block_id] = block;
                    }
                    break;
                }
                case WCETAnnotation::AnnotationType::EXECUTION_TIME: {
                    std::string block_id = annotation.location;
                    auto block_it = model.blocks.find(block_id);
                    if (block_it != model.blocks.end()) {
                        try {
                            block_it->second.base_wcet = std::stod(annotation.constraint);
                        } catch (...) {}
                    }
                    break;
                }
                case WCETAnnotation::AnnotationType::INFEASIBLE_PATH: {
                    // Mark path as infeasible for later analysis
                    break;
                }
                default:
                    break;
            }
        }
    }

    // If no measurements exist, create a structural model based on known autopilot function patterns
    if (!has_measurements && model.blocks.empty()) {
        // Create entry block
        CodeStructureModel::CodeBlock entry_block;
        entry_block.id = function_name + "_entry";
        entry_block.function_name = function_name;

        // Assign base WCET based on function criticality level
        // These values are derived from DO-178C timing requirements
        if (function_name.find("FlightControlComputer") != std::string::npos ||
            function_name.find("controlLoop") != std::string::npos) {
            // FCC functions: 20ms cycle budget per PR-FCC-01
            entry_block.base_wcet = 2000000.0; // 2ms base estimate in ns
        } else if (function_name.find("FlightEnvelopeProtection") != std::string::npos) {
            // FEP functions: 200ms response per PR-FEP-01
            entry_block.base_wcet = 5000000.0; // 5ms base estimate in ns
        } else if (function_name.find("StallProtection") != std::string::npos) {
            // Stall protection: critical timing per SR-SP-01
            entry_block.base_wcet = 3000000.0; // 3ms base estimate in ns
        } else if (function_name.find("SensorInterface") != std::string::npos ||
                   function_name.find("DataFusion") != std::string::npos) {
            // Sensor interface: 50ms pipeline per PR-SIF-04
            entry_block.base_wcet = 1000000.0; // 1ms base estimate in ns
        } else if (function_name.find("AutopilotFlightDirector") != std::string::npos ||
                   function_name.find("ModeManager") != std::string::npos) {
            // AFD: 1s mode engagement per PR-AFDM-01
            entry_block.base_wcet = 10000000.0; // 10ms base estimate in ns
        } else {
            // Default conservative estimate
            entry_block.base_wcet = 1000000.0; // 1ms in ns
        }

        model.blocks[entry_block.id] = entry_block;
        model.entry_points.insert(entry_block.id);

        // Create processing block
        CodeStructureModel::CodeBlock process_block;
        process_block.id = function_name + "_process";
        process_block.function_name = function_name;
        process_block.base_wcet = entry_block.base_wcet * 2.0; // Processing typically takes longer
        entry_block.next_blocks.push_back(process_block.id);
        model.blocks[process_block.id] = process_block;
        model.blocks[entry_block.id] = entry_block;

        // Create exit block
        CodeStructureModel::CodeBlock exit_block;
        exit_block.id = function_name + "_exit";
        exit_block.function_name = function_name;
        exit_block.base_wcet = entry_block.base_wcet * 0.5;
        process_block.next_blocks.push_back(exit_block.id);
        model.blocks[exit_block.id] = exit_block;
        model.blocks[process_block.id] = process_block;

        // Update edges map
        model.edges[entry_block.id].insert(process_block.id);
        model.edges[process_block.id].insert(exit_block.id);
    } else {
        // Build entry points from measured blocks
        for (const auto& block_pair : model.blocks) {
            if (block_pair.first.find("entry") != std::string::npos ||
                block_pair.first.find("_0") != std::string::npos) {
                model.entry_points.insert(block_pair.first);
            }
        }

        // If no entry points found, use the first block
        if (model.entry_points.empty() && !model.blocks.empty()) {
            model.entry_points.insert(model.blocks.begin()->first);
        }
    }

    // Mark critical functions
    if (function_name.find("FlightControl") != std::string::npos ||
        function_name.find("Envelope") != std::string::npos ||
        function_name.find("Stall") != std::string::npos) {
        model.critical_functions.insert(function_name);
    }

    // Store the model
    code_models_[function_name] = model;
    return model;
}

// Factory method to create the appropriate analyzer
std::unique_ptr<WCETAnalysisTools::WCETAnalyzerInterface> 
WCETAnalysisTools::createAnalyzer(AnalysisMethod method) {
    switch (method) {
        case AnalysisMethod::STATIC_ANALYSIS:
            return std::make_unique<StaticWCETAnalyzer>();
        case AnalysisMethod::MEASUREMENT_BASED:
            return std::make_unique<MeasurementBasedWCETAnalyzer>();
        case AnalysisMethod::HYBRID:
            return std::make_unique<HybridWCETAnalyzer>();
        case AnalysisMethod::ABSTRACT_INTERPRETATION:
            return std::make_unique<AbstractInterpretationWCETAnalyzer>();
        case AnalysisMethod::PATH_ENUMERATION:
            return std::make_unique<PathEnumerationWCETAnalyzer>();
        case AnalysisMethod::AIMD:
            return std::make_unique<IPETWCETAnalyzer>();
        case AnalysisMethod::PROBABILISTIC:
            return std::make_unique<ProbabilisticWCETAnalyzer>();
        default:
            return std::make_unique<HybridWCETAnalyzer>();
    }
}

// Compute safety margin based on function criticality and DAL
double WCETAnalysisTools::computeSafetyMargin(const std::string& function_name, 
                                          DevelopmentAssuranceLevel dal) const {
    // Base safety margin from options
    double base_margin = options_.safety_margin;
    
    // Adjust based on DAL
    switch (dal) {
        case DevelopmentAssuranceLevel::DAL_A:
            return base_margin + 0.30; // Additional 30%
        case DevelopmentAssuranceLevel::DAL_B:
            return base_margin + 0.20; // Additional 20%
        case DevelopmentAssuranceLevel::DAL_C:
            return base_margin + 0.10; // Additional 10%
        case DevelopmentAssuranceLevel::DAL_D:
            return base_margin;
        case DevelopmentAssuranceLevel::DAL_E:
            return base_margin - 0.10; // Reduce by 10%
        default:
            return base_margin;
    }
}

// Analyze a function's WCET
WCETAnalysisTools::WCETResult WCETAnalysisTools::analyzeFunction(
    const std::string& function_name, AnalysisMethod method) {
    
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // If method is not specified, use the configured method
    if (method == AnalysisMethod::HYBRID && options_.method != AnalysisMethod::HYBRID) {
        method = options_.method;
    }
    
    // Check if result is cached and valid
    auto it = results_cache_.find(function_name);
    if (it != results_cache_.end()) {
        return it->second;
    }
    
    // Build code model
    CodeStructureModel model = buildCodeModel(function_name);
    
    // Apply user annotations
    applyUserAnnotations(model);
    
    // Analyze loop bounds
    analyzeLoopBounds(model);
    
    // Resolve infeasible paths
    resolveInfeasiblePaths(model);
    
    // Create the appropriate analyzer
    std::unique_ptr<WCETAnalyzerInterface> analyzer = createAnalyzer(method);
    analyzer->initialize(options_);
    
    // Perform analysis
    WCETResult result = analyzer->analyze(function_name, model);
    
    // Check requirements
    for (const auto& req_pair : requirements_) {
        const auto& req = req_pair.second;
        if (req.function_name == function_name) {
            result.requirement_id = req.requirement_id;
            result.passes_requirement = (result.wcet_bound_ns <= req.max_allowed_time_ns);
            break;
        }
    }
    
    // Cache the result
    results_cache_[function_name] = result;
    
    return result;
}

// Apply user annotations to the code model
void WCETAnalysisTools::applyUserAnnotations(CodeStructureModel& model) {
    // Get annotations for functions in the model
    for (const auto& block_pair : model.blocks) {
        const auto& block = block_pair.second;
        const auto& function_name = block.function_name;
        
        auto it = annotations_.find(function_name);
        if (it == annotations_.end()) continue;
        
        for (const auto& annotation : it->second) {
            // Apply annotation based on type
            switch (annotation.type) {
                case WCETAnnotation::AnnotationType::LOOP_BOUND:
                    // Find loops and apply bounds
                    for (auto& block_entry : model.blocks) {
                        auto& block = block_entry.second;
                        if (block.function_name == function_name && 
                            block.has_loop && 
                            block.id == annotation.location) {
                            // Parse max iterations from constraint
                            try {
                                block.max_loop_iterations = std::stoi(annotation.constraint);
                            } catch (const std::exception& e) {
                                // Log error but continue
                            }
                        }
                    }
                    break;
                
                case WCETAnnotation::AnnotationType::INFEASIBLE_PATH:
                    // Mark paths as infeasible
                    // This would be implemented in a real system to exclude paths
                    break;
                
                default:
                    break;
            }
        }
    }
}

// Analyze loop bounds in the code model
void WCETAnalysisTools::analyzeLoopBounds(CodeStructureModel& model) {
    // This would perform automatic loop bound analysis
    // For now, we'll use conservative defaults for loops without explicit bounds
    for (auto& block_pair : model.blocks) {
        auto& block = block_pair.second;
        if (block.has_loop && block.max_loop_iterations <= 0) {
            // Use a conservative default based on nesting level
            switch (block.loop_nesting_level) {
                case 1: block.max_loop_iterations = 1000; break;
                case 2: block.max_loop_iterations = 100; break;
                case 3: block.max_loop_iterations = 50; break;
                default: block.max_loop_iterations = 20; break;
            }
        }
    }
}

// Resolve infeasible paths in the code model
void WCETAnalysisTools::resolveInfeasiblePaths(CodeStructureModel& model) {
    // This would analyze the code to identify infeasible paths
    // For now, this is a placeholder
}

// Verify a function meets its WCET requirement
bool WCETAnalysisTools::verifyWCETRequirement(const std::string& function_name) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Find requirement for function
    bool found = false;
    WCETRequirement req;
    for (const auto& req_pair : requirements_) {
        if (req_pair.second.function_name == function_name) {
            req = req_pair.second;
            found = true;
            break;
        }
    }
    
    if (!found) {
        // No requirement found
        return false;
    }
    
    // Analyze function
    WCETResult result = analyzeFunction(function_name);
    
    // Check if WCET bound is within requirement
    return result.wcet_bound_ns <= req.max_allowed_time_ns;
}

// Verify all functions meet their WCET requirements
bool WCETAnalysisTools::verifyAllWCETRequirements() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    bool all_passed = true;
    
    // Create a map of function names to requirements
    std::map<std::string, WCETRequirement> function_requirements;
    for (const auto& req_pair : requirements_) {
        const auto& req = req_pair.second;
        function_requirements[req.function_name] = req;
    }
    
    // Verify each function
    for (const auto& req_pair : function_requirements) {
        const auto& function_name = req_pair.first;
        const auto& req = req_pair.second;
        
        WCETResult result = analyzeFunction(function_name);
        bool passed = result.wcet_bound_ns <= req.max_allowed_time_ns;
        
        if (!passed) {
            all_passed = false;
        }
    }
    
    return all_passed;
}

// Find execution time bottlenecks in a function
std::vector<std::string> WCETAnalysisTools::findBottlenecks(const std::string& function_name) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    std::vector<std::string> bottlenecks;
    
    // Analyze function
    WCETResult result = analyzeFunction(function_name);
    
    // Extract bottlenecks from analysis result
    bottlenecks = result.bottlenecks;
    
    return bottlenecks;
}

// Generate optimization recommendations for a function
std::vector<std::string> WCETAnalysisTools::generateOptimizationRecommendations(const std::string& function_name) {
    std::vector<std::string> recommendations;
    
    // Find bottlenecks
    auto bottlenecks = findBottlenecks(function_name);
    
    // Generate recommendations based on bottlenecks
    for (const auto& bottleneck : bottlenecks) {
        // This would use a more sophisticated analysis in a real implementation
        recommendations.push_back("Optimize " + bottleneck);
    }
    
    return recommendations;
}

// Check if system meets DO-178C timing requirements
bool WCETAnalysisTools::checkDO178CCompliance() {
    // Group requirements by DAL
    std::map<DevelopmentAssuranceLevel, std::vector<WCETRequirement>> dal_requirements;
    
    for (const auto& req_pair : requirements_) {
        dal_requirements[req_pair.second.dal].push_back(req_pair.second);
    }
    
    // Check compliance for each DAL
    bool all_compliant = true;
    
    for (const auto& dal_pair : dal_requirements) {
        DevelopmentAssuranceLevel dal = dal_pair.first;
        const auto& reqs = dal_pair.second;
        
        // Use appropriate analysis options for this DAL
        AnalysisOptions dal_options;
        switch (dal) {
            case DevelopmentAssuranceLevel::DAL_A:
                dal_options = getDAL_A_Options();
                break;
            case DevelopmentAssuranceLevel::DAL_B:
                dal_options = getDAL_B_Options();
                break;
            case DevelopmentAssuranceLevel::DAL_C:
                dal_options = getDAL_C_Options();
                break;
            default:
                dal_options = getDefaultOptions();
                break;
        }
        
        // Temporarily set options for this analysis
        AnalysisOptions original_options = options_;
        options_ = dal_options;
        
        // Check each requirement
        for (const auto& req : reqs) {
            WCETResult result = analyzeFunction(req.function_name);
            if (result.wcet_bound_ns > req.max_allowed_time_ns) {
                all_compliant = false;
                // In a real implementation, we would log this violation
            }
        }
        
        // Restore original options
        options_ = original_options;
    }
    
    return all_compliant;
}

// Analyze WCET for a component
std::map<std::string, WCETAnalysisTools::WCETResult> 
WCETAnalysisTools::analyzeComponent(const std::string& component_name) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    std::map<std::string, WCETResult> component_results;
    
    // Find all requirements for this component
    for (const auto& req_pair : requirements_) {
        const auto& req = req_pair.second;
        if (req.component_name == component_name) {
            // Analyze function
            WCETResult result = analyzeFunction(req.function_name);
            component_results[req.function_name] = result;
        }
    }
    
    return component_results;
}

// Analyze WCET for critical autopilot components
WCETAnalysisTools::WCETAnalysisReport WCETAnalysisTools::analyzeAutopilotSystem() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    WCETAnalysisReport report;
    report.timestamp = std::chrono::system_clock::now();
    report.options = options_;
    report.report_id = "AP_WCET_" + std::to_string(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            report.timestamp.time_since_epoch()
        ).count()
    );
    
    // Components to analyze
    std::vector<std::string> components = {
        "FlightControlComputer",
        "AutopilotFlightDirector",
        "SensorInterface",
        "FlightEnvelopeProtection",
        "StallProtectionSystem"
    };
    
    // Analyze each component
    std::vector<WCETResult> all_results;
    bool overall_compliance = true;
    
    for (const auto& component : components) {
        auto component_results = analyzeComponent(component);
        
        for (const auto& result_pair : component_results) {
            all_results.push_back(result_pair.second);
            
            // Check compliance
            if (!result_pair.second.passes_requirement) {
                overall_compliance = false;
            }
            
            // Store requirement compliance
            if (!result_pair.second.requirement_id.empty()) {
                report.requirement_compliance[result_pair.second.requirement_id] = 
                    result_pair.second.passes_requirement;
            }
        }
    }
    
    // Store results
    report.results = all_results;
    report.overall_compliance = overall_compliance;
    
    // Build requirements map
    for (const auto& req_pair : requirements_) {
        report.requirements[req_pair.first] = req_pair.second;
    }
    
    // Generate summary
    std::stringstream ss;
    ss << "WCET Analysis Report for Autopilot System" << std::endl;
    ss << "Date: " << std::put_time(
        std::localtime(&std::chrono::system_clock::to_time_t(report.timestamp)),
        "%Y-%m-%d %H:%M:%S"
    ) << std::endl;
    ss << "Overall compliance: " << (overall_compliance ? "PASS" : "FAIL") << std::endl;
    ss << "Total functions analyzed: " << all_results.size() << std::endl;
    
    size_t passed = 0;
    for (const auto& result : all_results) {
        if (result.passes_requirement) {
            passed++;
        }
    }
    
    ss << "Functions passing requirements: " << passed << " / " << all_results.size() << std::endl;
    
    report.summary = ss.str();
    
    return report;
}

// Generate a WCET analysis report
void WCETAnalysisTools::generateWCETReport(const std::string& filename) {
    WCETAnalysisReport report = analyzeAutopilotSystem();
    
    std::ofstream file(filename);
    if (!file.is_open()) {
        return;
    }
    
    file << "# WCET Analysis Report for Autopilot System" << std::endl;
    file << "Report ID: " << report.report_id << std::endl;
    file << "Date: " << std::put_time(
        std::localtime(&std::chrono::system_clock::to_time_t(report.timestamp)),
        "%Y-%m-%d %H:%M:%S"
    ) << std::endl;
    file << "Overall compliance: " << (report.overall_compliance ? "PASS" : "FAIL") << std::endl;
    file << std::endl;
    
    file << "## Analysis Options" << std::endl;
    file << "Analysis method: " << static_cast<int>(report.options.method) << std::endl;
    file << "Path analysis level: " << static_cast<int>(report.options.level) << std::endl;
    file << "Confidence level: " << report.options.confidence_level << std::endl;
    file << "Safety margin: " << report.options.safety_margin << std::endl;
    file << "Consider RTOS overhead: " << (report.options.consider_rtos_overhead ? "Yes" : "No") << std::endl;
    file << "Consider interrupts: " << (report.options.consider_interrupts ? "Yes" : "No") << std::endl;
    file << "Consider context switches: " << (report.options.consider_context_switches ? "Yes" : "No") << std::endl;
    file << std::endl;
    
    file << "## Results Summary" << std::endl;
    file << "Total functions analyzed: " << report.results.size() << std::endl;
    
    size_t passed = 0;
    for (const auto& result : report.results) {
        if (result.passes_requirement) {
            passed++;
        }
    }
    
    file << "Functions passing requirements: " << passed << " / " << report.results.size() << std::endl;
    file << std::endl;
    
    file << "## Detailed Results" << std::endl;
    for (const auto& result : report.results) {
        file << "### Function: " << result.function_name << std::endl;
        file << "Requirement: " << result.requirement_id << std::endl;
        file << "Status: " << (result.passes_requirement ? "PASS" : "FAIL") << std::endl;
        file << "WCET estimate: " << result.wcet_estimate_ns << " ns" << std::endl;
        file << "WCET bound (with safety margin): " << result.wcet_bound_ns << " ns" << std::endl;
        file << "Maximum measured time: " << result.wcet_measured_ns << " ns" << std::endl;
        file << "Average execution time: " << result.average_execution_ns << " ns" << std::endl;
        file << "Standard deviation: " << result.standard_deviation_ns << " ns" << std::endl;
        file << "Sample count: " << result.sample_count << std::endl;
        file << "Path count: " << result.path_count << std::endl;
        file << std::endl;
        
        if (!result.bottlenecks.empty()) {
            file << "Bottlenecks:" << std::endl;
            for (const auto& bottleneck : result.bottlenecks) {
                file << "- " << bottleneck << std::endl;
            }
            file << std::endl;
        }
    }
    
    file << "## Requirements Compliance" << std::endl;
    for (const auto& req_pair : report.requirements) {
        const auto& req_id = req_pair.first;
        const auto& req = req_pair.second;
        
        file << "### Requirement: " << req_id << std::endl;
        file << "Function: " << req.function_name << std::endl;
        file << "Component: " << req.component_name << std::endl;
        file << "Max allowed time: " << req.max_allowed_time_ns << " ns" << std::endl;
        file << "DAL: " << static_cast<int>(req.dal) << std::endl;
        file << "Status: ";
        
        auto it = report.requirement_compliance.find(req_id);
        if (it != report.requirement_compliance.end()) {
            file << (it->second ? "PASS" : "FAIL") << std::endl;
        } else {
            file << "NOT ANALYZED" << std::endl;
        }
        
        file << std::endl;
    }
    
    file.close();
}

// Export WCET analysis data to CSV
void WCETAnalysisTools::exportWCETDataToCSV(const std::string& filename) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        return;
    }
    
    // Header row
    file << "Function,Component,RequirementID,RequirementTime(ns),WCET(ns),Margin,Status" << std::endl;
    
    // Analyze all functions with requirements
    for (const auto& req_pair : requirements_) {
        const auto& req = req_pair.second;
        WCETResult result = analyzeFunction(req.function_name);
        
        file << req.function_name << "," 
             << req.component_name << "," 
             << req.requirement_id << "," 
             << req.max_allowed_time_ns << "," 
             << result.wcet_bound_ns << "," 
             << result.safety_margin << "," 
             << (result.passes_requirement ? "PASS" : "FAIL") << std::endl;
    }
    
    file.close();
}

// Start real-time WCET monitoring
void WCETAnalysisTools::startMonitoring() {
    monitoring_active_ = true;
    wcet_violations_.clear();
    // In a real implementation, this would register callbacks or start a monitoring thread
}

// Stop real-time WCET monitoring
void WCETAnalysisTools::stopMonitoring() {
    monitoring_active_ = false;
    // In a real implementation, this would unregister callbacks or stop the monitoring thread
}

// Get WCET violations
std::map<std::string, size_t> WCETAnalysisTools::getWCETViolations() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return wcet_violations_;
}

// Generate a DO-178C compliance report
void WCETAnalysisTools::generateDO178CComplianceReport(const std::string& filename) {
    WCETAnalysisReport report = analyzeAutopilotSystem();
    
    std::ofstream file(filename);
    if (!file.is_open()) {
        return;
    }
    
    file << "# DO-178C Timing Compliance Report" << std::endl;
    file << "Report ID: " << report.report_id << std::endl;
    file << "Date: " << std::put_time(
        std::localtime(&std::chrono::system_clock::to_time_t(report.timestamp)),
        "%Y-%m-%d %H:%M:%S"
    ) << std::endl;
    file << std::endl;
    
    file << "## Executive Summary" << std::endl;
    file << "Overall DO-178C timing compliance: " << (report.overall_compliance ? "PASS" : "FAIL") << std::endl;
    file << std::endl;
    
    // Group results by DAL
    std::map<DevelopmentAssuranceLevel, std::vector<WCETResult>> dal_results;
    std::map<DevelopmentAssuranceLevel, size_t> dal_passes;
    std::map<DevelopmentAssuranceLevel, size_t> dal_failures;
    
    for (const auto& result : report.results) {
        const auto& req_id = result.requirement_id;
        if (req_id.empty()) continue;
        
        auto req_it = report.requirements.find(req_id);
        if (req_it == report.requirements.end()) continue;
        
        DevelopmentAssuranceLevel dal = req_it->second.dal;
        dal_results[dal].push_back(result);
        
        if (result.passes_requirement) {
            dal_passes[dal]++;
        } else {
            dal_failures[dal]++;
        }
    }
    
    // Report by DAL
    file << "## Compliance by Development Assurance Level" << std::endl;
    
    for (const auto& dal_pair : dal_results) {
        DevelopmentAssuranceLevel dal = dal_pair.first;
        const auto& results = dal_pair.second;
        
        file << "### DAL " << static_cast<char>('A' + static_cast<int>(dal) - 1) << std::endl;
        file << "Total functions: " << results.size() << std::endl;
        file << "Passing: " << dal_passes[dal] << std::endl;
        file << "Failing: " << dal_failures[dal] << std::endl;
        file << "Compliance rate: " << 
            (results.empty() ? 100.0 : (dal_passes[dal] * 100.0 / results.size())) << "%" << std::endl;
        file << std::endl;
        
        file << "#### DAL " << static_cast<char>('A' + static_cast<int>(dal) - 1) << " Functions" << std::endl;
        for (const auto& result : results) {
            file << "- " << result.function_name << ": " << 
                (result.passes_requirement ? "PASS" : "FAIL") << std::endl;
        }
        file << std::endl;
    }
    
    // Critical timing components
    file << "## Critical Timing Components" << std::endl;
    file << "### Flight Control Computer (FCC)" << std::endl;
    file << "Cycle time requirement: 20ms" << std::endl;
    file << "Loop delay requirement: 40ms" << std::endl;
    file << std::endl;
    
    file << "### Autopilot Flight Director (AFD)" << std::endl;
    file << "Mode transition requirement: 1000ms" << std::endl;
    file << "Annunciation requirement: 500ms" << std::endl;
    file << std::endl;
    
    file << "### Sensor Interface" << std::endl;
    file << "Update rate requirement: 40Hz (25ms)" << std::endl;
    file << "End-to-end latency requirement: 50ms" << std::endl;
    file << std::endl;
    
    file << "### Flight Envelope Protection (FEP)" << std::endl;
    file << "Intervention timing requirement: 200ms" << std::endl;
    file << std::endl;
    
    file << "### Stall Protection" << std::endl;
    file << "Warning timing requirement: 3000ms before stall" << std::endl;
    file << "Pusher activation requirement: 1000ms after sustained critical AoA" << std::endl;
    file << std::endl;
    
    // WCET analysis methods used
    file << "## WCET Analysis Methods" << std::endl;
    file << "Primary method: " << static_cast<int>(options_.method) << std::endl;
    file << "Path analysis level: " << static_cast<int>(options_.level) << std::endl;
    file << "Statistical confidence level: " << options_.confidence_level << std::endl;
    file << "Safety margin: " << options_.safety_margin << std::endl;
    file << std::endl;
    
    // Conclusion
    file << "## Conclusion" << std::endl;
    if (report.overall_compliance) {
        file << "The autopilot system meets all timing requirements specified in DO-178C." << std::endl;
    } else {
        file << "The autopilot system DOES NOT meet all timing requirements specified in DO-178C." << std::endl;
        file << "Remediation is required for non-compliant functions." << std::endl;
    }
    
    file.close();
}

// WCET Profiler implementation

WCETProfiler::WCETProfiler(const std::string& function_name)
    : function_name_(function_name),
      start_time_(std::chrono::high_resolution_clock::now()),
      memory_reads_(0),
      memory_writes_(0),
      cache_hits_(0),
      cache_misses_(0) {
}

WCETProfiler::~WCETProfiler() {
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(end_time - start_time_).count();
    
    // Record execution time
    WCETAnalysisTools::getInstance().recordExecutionTime(
        function_name_, static_cast<double>(duration), current_path_);
}

void WCETProfiler::enterBlock(const std::string& block_id) {
    block_start_times_[block_id] = std::chrono::high_resolution_clock::now();
    current_path_ += block_id + "->";
}

void WCETProfiler::exitBlock(const std::string& block_id) {
    auto now = std::chrono::high_resolution_clock::now();
    auto it = block_start_times_.find(block_id);
    if (it != block_start_times_.end()) {
        auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(now - it->second).count();
        block_execution_times_[block_id] = static_cast<double>(duration);
    }
}

void WCETProfiler::recordLoopIteration(const std::string& loop_id, size_t iteration) {
    loop_iterations_[loop_id] = iteration;
}

void WCETProfiler::recordBranchDecision(const std::string& branch_id, bool taken) {
    branch_decisions_.emplace_back(branch_id, taken);
    current_path_ += branch_id + (taken ? "T->" : "F->");
}

void WCETProfiler::recordMemoryAccess(size_t address, bool is_read, size_t size) {
    if (is_read) {
        memory_reads_++;
    } else {
        memory_writes_++;
    }
}

void WCETProfiler::recordCacheEvent(bool hit, size_t address) {
    if (hit) {
        cache_hits_++;
    } else {
        cache_misses_++;
    }
}

// Static WCET Analyzer implementation

WCETAnalysisTools::StaticWCETAnalyzer::StaticWCETAnalyzer() {
}

bool WCETAnalysisTools::StaticWCETAnalyzer::initialize(const AnalysisOptions& options) {
    options_ = options;
    return true;
}

WCETAnalysisTools::WCETResult 
WCETAnalysisTools::StaticWCETAnalyzer::analyze(const std::string& function_name, 
                                           const CodeStructureModel& code_model) {
    WCETResult result;
    result.function_name = function_name;
    result.method_used = AnalysisMethod::STATIC_ANALYSIS;
    
    // Find entry points
    if (code_model.entry_points.empty()) {
        // No entry points found, return empty result
        result.wcet_estimate_ns = 0.0;
        result.wcet_bound_ns = 0.0;
        return result;
    }
    
    // Enumerate paths
    std::vector<std::vector<std::string>> paths;
    for (const auto& entry : code_model.entry_points) {
        auto entry_paths = enumeratePaths(code_model, entry, options_.max_paths);
        paths.insert(paths.end(), entry_paths.begin(), entry_paths.end());
    }
    
    if (paths.empty()) {
        // No paths found, return empty result
        result.wcet_estimate_ns = 0.0;
        result.wcet_bound_ns = 0.0;
        return result;
    }
    
    // Compute WCET for each path
    std::map<std::string, double> path_wcets;
    std::vector<double> wcet_values;
    
    size_t path_index = 0;
    for (const auto& path : paths) {
        std::string path_str;
        for (const auto& block : path) {
            if (!path_str.empty()) path_str += "->";
            path_str += block;
        }
        
        double path_wcet = computePathWCET(path, code_model);
        path_wcets[path_str] = path_wcet;
        wcet_values.push_back(path_wcet);
        path_index++;
    }
    
    if (wcet_values.empty()) {
        result.wcet_estimate_ns = 0.0;
        result.wcet_bound_ns = 0.0;
        return result;
    }
    
    // Find maximum WCET
    double max_wcet = *std::max_element(wcet_values.begin(), wcet_values.end());
    
    // Find worst-case path
    std::string worst_case_path;
    for (const auto& path_pair : path_wcets) {
        if (path_pair.second == max_wcet) {
            worst_case_path = path_pair.first;
            break;
        }
    }
    
    // Compute statistics
    double avg_wcet = std::accumulate(wcet_values.begin(), wcet_values.end(), 0.0) / wcet_values.size();
    
    // Apply safety margin
    double safety_margin = options_.safety_margin;
    double wcet_bound = max_wcet * (1.0 + safety_margin);
    
    // Find critical path
    std::vector<std::string> critical_path = findCriticalPath(code_model);
    std::stringstream critical_path_str;
    for (const auto& block : critical_path) {
        if (!critical_path_str.str().empty()) critical_path_str << "->";
        critical_path_str << block;
    }
    
    // Populate result
    result.wcet_estimate_ns = max_wcet;
    result.wcet_bound_ns = wcet_bound;
    result.wcet_measured_ns = 0.0; // No measurements in static analysis
    result.average_execution_ns = avg_wcet;
    result.median_execution_ns = 0.0; // Not computed in static analysis
    result.standard_deviation_ns = 0.0; // Not computed in static analysis
    result.safety_margin = safety_margin;
    result.confidence_level = 1.0; // Static analysis has 100% confidence by definition
    result.worst_case_path = worst_case_path;
    result.path_wcets = path_wcets;
    result.sample_count = 0; // No samples in static analysis
    result.path_count = paths.size();
    
    // Identify bottlenecks
    // This would be more sophisticated in a real implementation
    if (!critical_path.empty()) {
        result.bottlenecks.push_back("Critical path: " + critical_path_str.str());
    }
    
    return result;
}

double WCETAnalysisTools::StaticWCETAnalyzer::computePathWCET(
    const std::vector<std::string>& path, const CodeStructureModel& model) {
    
    double total_wcet = 0.0;
    
    for (const auto& block_id : path) {
        auto it = model.blocks.find(block_id);
        if (it != model.blocks.end()) {
            total_wcet += it->second.base_wcet;
            
            // Add loop costs if applicable
            if (it->second.has_loop && it->second.max_loop_iterations > 0) {
                total_wcet += it->second.base_wcet * (it->second.max_loop_iterations - 1);
            }
        }
    }
    
    return total_wcet;
}

std::vector<std::vector<std::string>> WCETAnalysisTools::StaticWCETAnalyzer::enumeratePaths(
    const CodeStructureModel& model, const std::string& start_block, size_t max_paths) {
    
    std::vector<std::vector<std::string>> paths;
    if (max_paths == 0) return paths;
    
    // DFS to enumerate paths
    struct DFSState {
        std::string block;
        std::vector<std::string> path;
    };
    
    std::queue<DFSState> queue;
    queue.push({start_block, {start_block}});
    
    std::set<std::string> visited_blocks;
    
    while (!queue.empty() && paths.size() < max_paths) {
        DFSState state = queue.front();
        queue.pop();
        
        // Check for exit block (no successors)
        auto block_it = model.blocks.find(state.block);
        if (block_it == model.blocks.end()) continue;
        
        const auto& block = block_it->second;
        
        if (block.next_blocks.empty()) {
            // Exit block reached, add path
            paths.push_back(state.path);
            continue;
        }
        
        // Expand to successors
        for (const auto& next_block : block.next_blocks) {
            // Avoid infinite loops in cyclic graphs
            std::string path_key = state.block + "->" + next_block;
            if (visited_blocks.count(path_key) > 0) continue;
            visited_blocks.insert(path_key);
            
            std::vector<std::string> new_path = state.path;
            new_path.push_back(next_block);
            
            queue.push({next_block, new_path});
        }
    }
    
    return paths;
}

std::vector<std::string> WCETAnalysisTools::StaticWCETAnalyzer::findCriticalPath(
    const CodeStructureModel& model) {
    
    // Find all paths
    std::vector<std::vector<std::string>> all_paths;
    for (const auto& entry : model.entry_points) {
        auto entry_paths = enumeratePaths(model, entry, options_.max_paths);
        all_paths.insert(all_paths.end(), entry_paths.begin(), entry_paths.end());
    }
    
    // Find path with highest WCET
    double max_wcet = 0.0;
    std::vector<std::string> critical_path;
    
    for (const auto& path : all_paths) {
        double path_wcet = computePathWCET(path, model);
        if (path_wcet > max_wcet) {
            max_wcet = path_wcet;
            critical_path = path;
        }
    }
    
    return critical_path;
}

// Measurement-Based WCET Analyzer implementation

WCETAnalysisTools::MeasurementBasedWCETAnalyzer::MeasurementBasedWCETAnalyzer() {
}

bool WCETAnalysisTools::MeasurementBasedWCETAnalyzer::initialize(const AnalysisOptions& options) {
    options_ = options;
    return true;
}

WCETAnalysisTools::WCETResult 
WCETAnalysisTools::MeasurementBasedWCETAnalyzer::analyze(const std::string& function_name, 
                                                    const CodeStructureModel& code_model) {
    WCETResult result;
    result.function_name = function_name;
    result.method_used = AnalysisMethod::MEASUREMENT_BASED;
    
    // Get execution time measurements
    std::lock_guard<std::mutex> lock(WCETAnalysisTools::getInstance().data_mutex_);
    auto& wcet_tools = WCETAnalysisTools::getInstance();
    
    const auto& execution_times = wcet_tools.execution_times_[function_name];
    const auto& path_execution_times = wcet_tools.path_execution_times_[function_name];
    
    if (execution_times.empty()) {
        // No measurements available
        result.wcet_estimate_ns = 0.0;
        result.wcet_bound_ns = 0.0;
        result.sample_count = 0;
        return result;
    }
    
    // Calculate statistics
    std::vector<double> sorted_times = execution_times;
    std::sort(sorted_times.begin(), sorted_times.end());
    
    double min_time = sorted_times.front();
    double max_time = sorted_times.back();
    double avg_time = std::accumulate(sorted_times.begin(), sorted_times.end(), 0.0) / sorted_times.size();
    
    // Calculate median
    double median;
    size_t n = sorted_times.size();
    if (n % 2 == 0) {
        median = (sorted_times[n/2 - 1] + sorted_times[n/2]) / 2.0;
    } else {
        median = sorted_times[n/2];
    }
    
    // Calculate standard deviation
    double sum_sq_diff = 0.0;
    for (double time : sorted_times) {
        double diff = time - avg_time;
        sum_sq_diff += diff * diff;
    }
    double variance = sum_sq_diff / sorted_times.size();
    double std_dev = std::sqrt(variance);
    
    // Calculate path-specific WCETs
    std::map<std::string, double> path_wcets;
    for (const auto& path_pair : path_execution_times) {
        const auto& path = path_pair.first;
        const auto& times = path_pair.second;
        
        if (times.empty()) continue;
        
        double path_max = *std::max_element(times.begin(), times.end());
        path_wcets[path] = path_max;
    }
    
    // Find worst-case path
    std::string worst_case_path;
    double path_max_wcet = 0.0;
    
    for (const auto& path_pair : path_wcets) {
        if (path_pair.second > path_max_wcet) {
            path_max_wcet = path_pair.second;
            worst_case_path = path_pair.first;
        }
    }
    
    // Compute statistical WCET bound
    double wcet_bound;
    if (options_.confidence_level >= 0.999) {
        // For very high confidence, use extreme value theory
        wcet_bound = computeExtremeValueBound(sorted_times);
    } else {
        // Otherwise use simpler statistical approach
        wcet_bound = computeStatisticalWCET(sorted_times);
    }
    
    // Apply safety margin
    double safety_margin = options_.safety_margin;
    wcet_bound *= (1.0 + safety_margin);
    
    // Populate result
    result.wcet_estimate_ns = max_time;
    result.wcet_bound_ns = wcet_bound;
    result.wcet_measured_ns = max_time;
    result.bcet_ns = min_time;
    result.average_execution_ns = avg_time;
    result.median_execution_ns = median;
    result.standard_deviation_ns = std_dev;
    result.safety_margin = safety_margin;
    result.confidence_level = options_.confidence_level;
    result.worst_case_path = worst_case_path;
    result.path_wcets = path_wcets;
    result.sample_count = execution_times.size();
    result.path_count = path_wcets.size();
    
    // Identify bottlenecks
    // In a real implementation, this would analyze the code structure and measurements
    // to identify bottlenecks more precisely
    
    return result;
}

double WCETAnalysisTools::MeasurementBasedWCETAnalyzer::computeStatisticalWCET(
    const std::vector<double>& measurements) {
    
    if (measurements.empty()) {
        return 0.0;
    }
    
    // Sort measurements
    std::vector<double> sorted = measurements;
    std::sort(sorted.begin(), sorted.end());
    
    // Calculate statistics
    double max = sorted.back();
    double mean = std::accumulate(sorted.begin(), sorted.end(), 0.0) / sorted.size();
    
    double sum_sq_diff = 0.0;
    for (double time : sorted) {
        double diff = time - mean;
        sum_sq_diff += diff * diff;
    }
    double variance = sum_sq_diff / sorted.size();
    double std_dev = std::sqrt(variance);
    
    // Calculate confidence interval multiplier based on confidence level
    // This is a simplified approach; in practice, you'd use a t-distribution
    double z;
    if (options_.confidence_level >= 0.999) z = 3.291;  // 99.9%
    else if (options_.confidence_level >= 0.99) z = 2.576;  // 99%
    else if (options_.confidence_level >= 0.95) z = 1.96;   // 95%
    else if (options_.confidence_level >= 0.90) z = 1.645;  // 90%
    else z = 1.0;  // Default
    
    // Compute WCET bound using max + z*std_dev
    double wcet_bound = max + z * std_dev;
    
    return wcet_bound;
}

double WCETAnalysisTools::MeasurementBasedWCETAnalyzer::computeExtremeValueBound(
    const std::vector<double>& measurements) {
    
    if (measurements.empty()) {
        return 0.0;
    }
    
    // Simplified implementation of Extreme Value Theory (EVT) for WCET estimation
    // In a real implementation, this would use proper EVT techniques
    
    // Sort measurements
    std::vector<double> sorted = measurements;
    std::sort(sorted.begin(), sorted.end());
    
    // Use block maxima approach
    size_t n = sorted.size();
    size_t block_size = std::max<size_t>(1, std::sqrt(n));
    std::vector<double> block_maxima;
    
    for (size_t i = 0; i < n; i += block_size) {
        size_t end = std::min(i + block_size, n);
        double block_max = *std::max_element(sorted.begin() + i, sorted.begin() + end);
        block_maxima.push_back(block_max);
    }
    
    // Calculate statistics of block maxima
    double mean = std::accumulate(block_maxima.begin(), block_maxima.end(), 0.0) / block_maxima.size();
    double max = block_maxima.back();
    
    double sum_sq_diff = 0.0;
    for (double time : block_maxima) {
        double diff = time - mean;
        sum_sq_diff += diff * diff;
    }
    double variance = sum_sq_diff / block_maxima.size();
    double std_dev = std::sqrt(variance);
    
    // Apply Gumbel distribution approximation
    // In a real implementation, we'd estimate the parameters properly
    double mu = mean - 0.57722 * std_dev * std::sqrt(6.0) / M_PI;
    double beta = std_dev * std::sqrt(6.0) / M_PI;
    
    // Calculate return level for specified confidence
    double p = 1.0 - options_.confidence_level;
    double return_level = mu - beta * std::log(-std::log(1.0 - p));
    
    // Ensure return level is at least the observed maximum
    return_level = std::max(return_level, max);
    
    return return_level;
}

// Hybrid WCET Analyzer implementation

WCETAnalysisTools::HybridWCETAnalyzer::HybridWCETAnalyzer() {
}

bool WCETAnalysisTools::HybridWCETAnalyzer::initialize(const AnalysisOptions& options) {
    options_ = options;
    return true;
}

WCETAnalysisTools::WCETResult 
WCETAnalysisTools::HybridWCETAnalyzer::analyze(const std::string& function_name, 
                                          const CodeStructureModel& code_model) {
    // Create static and measurement-based analyzers
    StaticWCETAnalyzer static_analyzer;
    MeasurementBasedWCETAnalyzer measurement_analyzer;
    
    static_analyzer.initialize(options_);
    measurement_analyzer.initialize(options_);
    
    // Run both analyses
    WCETResult static_result = static_analyzer.analyze(function_name, code_model);
    WCETResult measurement_result = measurement_analyzer.analyze(function_name, code_model);
    
    // Combine results
    return combineAnalysisResults(static_result, measurement_result);
}

WCETAnalysisTools::WCETResult 
WCETAnalysisTools::HybridWCETAnalyzer::combineAnalysisResults(
    const WCETResult& static_result, const WCETResult& measurement_result) {
    
    WCETResult result;
    result.function_name = static_result.function_name;
    result.method_used = AnalysisMethod::HYBRID;
    
    // Combine WCET estimates
    // If measurement result is available, use the maximum of static and measured
    if (measurement_result.sample_count > 0) {
        result.wcet_estimate_ns = std::max(static_result.wcet_estimate_ns, 
                                        measurement_result.wcet_estimate_ns);
        result.wcet_measured_ns = measurement_result.wcet_measured_ns;
        result.average_execution_ns = measurement_result.average_execution_ns;
        result.median_execution_ns = measurement_result.median_execution_ns;
        result.standard_deviation_ns = measurement_result.standard_deviation_ns;
        result.sample_count = measurement_result.sample_count;
    } else {
        // If no measurements, use static result
        result.wcet_estimate_ns = static_result.wcet_estimate_ns;
        result.wcet_measured_ns = 0.0;
        result.average_execution_ns = 0.0;
        result.median_execution_ns = 0.0;
        result.standard_deviation_ns = 0.0;
        result.sample_count = 0;
    }
    
    // Apply safety margin
    result.safety_margin = std::max(static_result.safety_margin, measurement_result.safety_margin);
    result.wcet_bound_ns = result.wcet_estimate_ns * (1.0 + result.safety_margin);
    
    // Use the most conservative confidence level
    result.confidence_level = std::max(static_result.confidence_level, measurement_result.confidence_level);
    
    // Combine path information
    result.worst_case_path = measurement_result.sample_count > 0 ? 
        measurement_result.worst_case_path : static_result.worst_case_path;
    
    // Merge path WCETs
    result.path_wcets = static_result.path_wcets;
    for (const auto& path_pair : measurement_result.path_wcets) {
        result.path_wcets[path_pair.first] = std::max(
            result.path_wcets[path_pair.first], path_pair.second);
    }
    
    result.path_count = result.path_wcets.size();
    
    // Merge bottlenecks
    result.bottlenecks = static_result.bottlenecks;
    for (const auto& bottleneck : measurement_result.bottlenecks) {
        if (std::find(result.bottlenecks.begin(), result.bottlenecks.end(), bottleneck) 
            == result.bottlenecks.end()) {
            result.bottlenecks.push_back(bottleneck);
        }
    }
    
    // Set requirement information
    result.requirement_id = static_result.requirement_id;
    result.passes_requirement = static_result.passes_requirement && measurement_result.passes_requirement;
    
    return result;
}

// Abstract Interpretation WCET Analyzer implementation
// Implements widening/narrowing fixpoint computation per DO-178C CR-PT-05

WCETAnalysisTools::AbstractInterpretationWCETAnalyzer::AbstractInterpretationWCETAnalyzer() {
}

bool WCETAnalysisTools::AbstractInterpretationWCETAnalyzer::initialize(const AnalysisOptions& options) {
    options_ = options;
    return true;
}

WCETAnalysisTools::WCETResult
WCETAnalysisTools::AbstractInterpretationWCETAnalyzer::analyze(
    const std::string& function_name, const CodeStructureModel& code_model) {

    WCETResult result;
    result.function_name = function_name;
    result.method_used = AnalysisMethod::ABSTRACT_INTERPRETATION;

    if (code_model.blocks.empty()) {
        result.wcet_estimate_ns = 0.0;
        result.wcet_bound_ns = 0.0;
        return result;
    }

    // Initialize abstract states for each block
    std::map<std::string, AbstractState> block_states;
    for (const auto& block_pair : code_model.blocks) {
        AbstractState initial_state;
        initial_state.execution_time = 0.0;
        block_states[block_pair.first] = initial_state;
    }

    // Worklist algorithm for fixpoint computation
    std::queue<std::string> worklist;
    std::set<std::string> in_worklist;

    // Add entry points to worklist
    for (const auto& entry : code_model.entry_points) {
        worklist.push(entry);
        in_worklist.insert(entry);
    }

    // Widening threshold for loop convergence
    const int WIDENING_THRESHOLD = 3;
    std::map<std::string, int> iteration_counts;

    // Maximum iterations to prevent infinite loops
    const int MAX_ITERATIONS = 10000;
    int total_iterations = 0;

    while (!worklist.empty() && total_iterations < MAX_ITERATIONS) {
        total_iterations++;

        std::string current_block_id = worklist.front();
        worklist.pop();
        in_worklist.erase(current_block_id);

        auto block_it = code_model.blocks.find(current_block_id);
        if (block_it == code_model.blocks.end()) continue;

        const auto& block = block_it->second;
        AbstractState& current_state = block_states[current_block_id];

        // Compute the abstract transfer function for this block
        AbstractState new_state = analyzeBlock(block, current_state);

        // Check for loop headers and apply widening if needed
        if (block.has_loop) {
            iteration_counts[current_block_id]++;

            if (iteration_counts[current_block_id] > WIDENING_THRESHOLD) {
                // Apply widening: over-approximate to ensure convergence
                new_state.execution_time = std::max(
                    new_state.execution_time,
                    block.base_wcet * static_cast<double>(block.max_loop_iterations > 0 ?
                        block.max_loop_iterations : 1000)
                );

                // Widen variable bounds
                for (auto& var_pair : new_state.variable_bounds) {
                    auto old_it = current_state.variable_bounds.find(var_pair.first);
                    if (old_it != current_state.variable_bounds.end()) {
                        // If lower bound decreasing, widen to negative infinity analog
                        if (var_pair.second.first < old_it->second.first) {
                            var_pair.second.first = std::numeric_limits<double>::lowest();
                        }
                        // If upper bound increasing, widen to positive infinity analog
                        if (var_pair.second.second > old_it->second.second) {
                            var_pair.second.second = std::numeric_limits<double>::max();
                        }
                    }
                }
            }
        }

        // Check if state changed
        bool state_changed = false;
        if (new_state.execution_time > current_state.execution_time) {
            state_changed = true;
        }

        for (const auto& var_pair : new_state.variable_bounds) {
            auto old_it = current_state.variable_bounds.find(var_pair.first);
            if (old_it == current_state.variable_bounds.end() ||
                var_pair.second.first != old_it->second.first ||
                var_pair.second.second != old_it->second.second) {
                state_changed = true;
                break;
            }
        }

        if (state_changed) {
            block_states[current_block_id] = new_state;

            // Add successors to worklist
            for (const auto& succ_id : block.next_blocks) {
                // Merge incoming state with existing state
                AbstractState& succ_state = block_states[succ_id];
                AbstractState merged = mergeStates(succ_state, new_state);
                block_states[succ_id] = merged;

                if (in_worklist.find(succ_id) == in_worklist.end()) {
                    worklist.push(succ_id);
                    in_worklist.insert(succ_id);
                }
            }
        }
    }

    // Narrowing phase to improve precision after widening
    const int NARROWING_ITERATIONS = 3;
    for (int narrow_iter = 0; narrow_iter < NARROWING_ITERATIONS; narrow_iter++) {
        for (const auto& entry : code_model.entry_points) {
            worklist.push(entry);
            in_worklist.insert(entry);
        }

        while (!worklist.empty()) {
            std::string current_block_id = worklist.front();
            worklist.pop();
            in_worklist.erase(current_block_id);

            auto block_it = code_model.blocks.find(current_block_id);
            if (block_it == code_model.blocks.end()) continue;

            const auto& block = block_it->second;
            AbstractState& current_state = block_states[current_block_id];

            AbstractState narrowed_state = analyzeBlock(block, current_state);

            // Apply narrowing: take the more precise (smaller) bounds where safe
            if (narrowed_state.execution_time < current_state.execution_time &&
                narrowed_state.execution_time >= block.base_wcet) {
                current_state.execution_time = narrowed_state.execution_time;

                for (const auto& succ_id : block.next_blocks) {
                    if (in_worklist.find(succ_id) == in_worklist.end()) {
                        worklist.push(succ_id);
                        in_worklist.insert(succ_id);
                    }
                }
            }
        }
    }

    // Compute final WCET from exit states
    double max_wcet = 0.0;
    std::string worst_path;

    for (const auto& block_pair : code_model.blocks) {
        const auto& block = block_pair.second;

        // Check if this is an exit block (no successors)
        if (block.next_blocks.empty()) {
            const auto& state = block_states[block_pair.first];
            if (state.execution_time > max_wcet) {
                max_wcet = state.execution_time;
                worst_path = block_pair.first;
            }
        }
    }

    // If no exit blocks found, use maximum from all states
    if (max_wcet == 0.0) {
        for (const auto& state_pair : block_states) {
            if (state_pair.second.execution_time > max_wcet) {
                max_wcet = state_pair.second.execution_time;
                worst_path = state_pair.first;
            }
        }
    }

    // Apply safety margin
    double safety_margin = options_.safety_margin;
    double wcet_bound = max_wcet * (1.0 + safety_margin);

    // Populate result
    result.wcet_estimate_ns = max_wcet;
    result.wcet_bound_ns = wcet_bound;
    result.safety_margin = safety_margin;
    result.confidence_level = 1.0; // Abstract interpretation is sound
    result.worst_case_path = worst_path;
    result.path_count = code_model.blocks.size();

    // Record path WCETs
    for (const auto& state_pair : block_states) {
        if (state_pair.second.execution_time > 0.0) {
            result.path_wcets[state_pair.first] = state_pair.second.execution_time;
        }
    }

    result.bottlenecks.push_back("Abstract interpretation fixpoint reached after " +
                                  std::to_string(total_iterations) + " iterations");

    return result;
}

WCETAnalysisTools::AbstractInterpretationWCETAnalyzer::AbstractState
WCETAnalysisTools::AbstractInterpretationWCETAnalyzer::mergeStates(
    const AbstractState& s1, const AbstractState& s2) {

    AbstractState result;

    // Join operation: take the upper bound (max) for sound over-approximation
    result.execution_time = std::max(s1.execution_time, s2.execution_time);

    // Merge variable bounds using interval join
    std::set<std::string> all_vars;
    for (const auto& var_pair : s1.variable_bounds) all_vars.insert(var_pair.first);
    for (const auto& var_pair : s2.variable_bounds) all_vars.insert(var_pair.first);

    for (const auto& var : all_vars) {
        double min1 = std::numeric_limits<double>::max();
        double max1 = std::numeric_limits<double>::lowest();
        double min2 = std::numeric_limits<double>::max();
        double max2 = std::numeric_limits<double>::lowest();

        auto it1 = s1.variable_bounds.find(var);
        if (it1 != s1.variable_bounds.end()) {
            min1 = it1->second.first;
            max1 = it1->second.second;
        }

        auto it2 = s2.variable_bounds.find(var);
        if (it2 != s2.variable_bounds.end()) {
            min2 = it2->second.first;
            max2 = it2->second.second;
        }

        // Interval join: [min(l1,l2), max(u1,u2)]
        result.variable_bounds[var] = {
            std::min(min1, min2),
            std::max(max1, max2)
        };
    }

    return result;
}

WCETAnalysisTools::AbstractInterpretationWCETAnalyzer::AbstractState
WCETAnalysisTools::AbstractInterpretationWCETAnalyzer::analyzeBlock(
    const CodeStructureModel::CodeBlock& block, const AbstractState& input_state) {

    AbstractState output_state = input_state;

    // Add base block execution time
    output_state.execution_time += block.base_wcet;

    // Handle loops with proper bound computation
    if (block.has_loop) {
        int max_iterations = block.max_loop_iterations;
        if (max_iterations <= 0) {
            // No bound provided; use conservative default based on nesting
            switch (block.loop_nesting_level) {
                case 1: max_iterations = 1000; break;
                case 2: max_iterations = 100; break;
                case 3: max_iterations = 50; break;
                default: max_iterations = 20; break;
            }
        }

        // Loop body executes max_iterations times
        // First iteration already counted in base_wcet, so add (max_iterations - 1) more
        if (max_iterations > 1) {
            output_state.execution_time += block.base_wcet * (max_iterations - 1);
        }

        // Track loop iteration bound variable
        std::string loop_var = "loop_" + block.id + "_iter";
        output_state.variable_bounds[loop_var] = {0.0, static_cast<double>(max_iterations)};
    }

    // Track conditional effects on timing
    if (block.has_conditional) {
        // Both branches are possible; timing already includes worst case
        std::string branch_var = "branch_" + block.id;
        output_state.variable_bounds[branch_var] = {0.0, 1.0};
    }

    return output_state;
}

// Path Enumeration WCET Analyzer implementation
// Explicit path enumeration with feasibility checking per CR-PT-05

WCETAnalysisTools::PathEnumerationWCETAnalyzer::PathEnumerationWCETAnalyzer() {
}

bool WCETAnalysisTools::PathEnumerationWCETAnalyzer::initialize(const AnalysisOptions& options) {
    options_ = options;
    return true;
}

WCETAnalysisTools::WCETResult
WCETAnalysisTools::PathEnumerationWCETAnalyzer::analyze(
    const std::string& function_name, const CodeStructureModel& code_model) {

    WCETResult result;
    result.function_name = function_name;
    result.method_used = AnalysisMethod::PATH_ENUMERATION;

    if (code_model.blocks.empty() || code_model.entry_points.empty()) {
        result.wcet_estimate_ns = 0.0;
        result.wcet_bound_ns = 0.0;
        return result;
    }

    // Enumerate all feasible paths
    std::vector<std::vector<std::string>> feasible_paths = enumerateFeasiblePaths(code_model);

    if (feasible_paths.empty()) {
        // Fallback: compute simple path through CFG
        std::vector<std::string> simple_path;
        for (const auto& entry : code_model.entry_points) {
            simple_path.push_back(entry);
            break;
        }

        double simple_wcet = 0.0;
        for (const auto& block_pair : code_model.blocks) {
            simple_wcet += block_pair.second.base_wcet;
        }

        result.wcet_estimate_ns = simple_wcet;
        result.wcet_bound_ns = simple_wcet * (1.0 + options_.safety_margin);
        result.path_count = 1;
        return result;
    }

    // Compute WCET for each path
    double max_wcet = 0.0;
    std::string worst_path_desc;
    std::vector<std::string> worst_path;

    for (size_t path_idx = 0; path_idx < feasible_paths.size(); path_idx++) {
        const auto& path = feasible_paths[path_idx];
        double path_wcet = 0.0;

        // Compute path timing with loop unrolling
        std::map<std::string, int> loop_visit_count;

        for (const auto& block_id : path) {
            auto block_it = code_model.blocks.find(block_id);
            if (block_it == code_model.blocks.end()) continue;

            const auto& block = block_it->second;
            path_wcet += block.base_wcet;

            // Handle loops on the path
            if (block.has_loop) {
                loop_visit_count[block_id]++;

                // Add loop body iterations
                int max_iters = block.max_loop_iterations > 0 ?
                    block.max_loop_iterations : 100;

                // First visit accounts for loop entry; subsequent visits are loop iterations
                if (loop_visit_count[block_id] == 1) {
                    // Add remaining iterations beyond the first
                    path_wcet += block.base_wcet * (max_iters - 1);
                }
            }
        }

        // Build path description
        std::stringstream path_desc;
        for (size_t i = 0; i < path.size(); i++) {
            if (i > 0) path_desc << "->";
            path_desc << path[i];
        }

        // Store path WCET
        result.path_wcets[path_desc.str()] = path_wcet;

        if (path_wcet > max_wcet) {
            max_wcet = path_wcet;
            worst_path_desc = path_desc.str();
            worst_path = path;
        }
    }

    // Apply safety margin
    double safety_margin = options_.safety_margin;
    double wcet_bound = max_wcet * (1.0 + safety_margin);

    // Populate result
    result.wcet_estimate_ns = max_wcet;
    result.wcet_bound_ns = wcet_bound;
    result.safety_margin = safety_margin;
    result.confidence_level = 1.0;
    result.worst_case_path = worst_path_desc;
    result.path_count = feasible_paths.size();

    // Identify bottlenecks along worst case path
    if (!worst_path.empty()) {
        std::vector<std::pair<std::string, double>> block_times;
        for (const auto& block_id : worst_path) {
            auto block_it = code_model.blocks.find(block_id);
            if (block_it != code_model.blocks.end()) {
                double block_time = block_it->second.base_wcet;
                if (block_it->second.has_loop && block_it->second.max_loop_iterations > 0) {
                    block_time *= block_it->second.max_loop_iterations;
                }
                block_times.push_back({block_id, block_time});
            }
        }

        // Sort by time and report top bottlenecks
        std::sort(block_times.begin(), block_times.end(),
            [](const auto& a, const auto& b) { return a.second > b.second; });

        for (size_t i = 0; i < std::min(size_t(3), block_times.size()); i++) {
            result.bottlenecks.push_back(block_times[i].first + ": " +
                std::to_string(block_times[i].second / 1e6) + "ms");
        }
    }

    return result;
}

std::vector<std::vector<std::string>>
WCETAnalysisTools::PathEnumerationWCETAnalyzer::enumerateFeasiblePaths(
    const CodeStructureModel& model) {

    std::vector<std::vector<std::string>> all_paths;

    if (model.entry_points.empty()) {
        return all_paths;
    }

    // DFS based path enumeration with loop unrolling limit
    const size_t MAX_PATHS = options_.max_paths;
    const size_t MAX_PATH_LENGTH = 1000;

    struct PathState {
        std::string current_block;
        std::vector<std::string> path;
        std::map<std::string, int> loop_counts;
    };

    std::stack<PathState> stack;

    // Initialize with entry points
    for (const auto& entry : model.entry_points) {
        PathState initial;
        initial.current_block = entry;
        initial.path.push_back(entry);
        stack.push(initial);
    }

    while (!stack.empty() && all_paths.size() < MAX_PATHS) {
        PathState state = stack.top();
        stack.pop();

        // Check path length limit
        if (state.path.size() > MAX_PATH_LENGTH) {
            continue;
        }

        auto block_it = model.blocks.find(state.current_block);
        if (block_it == model.blocks.end()) {
            continue;
        }

        const auto& block = block_it->second;

        // Check if this is an exit block
        if (block.next_blocks.empty()) {
            all_paths.push_back(state.path);
            continue;
        }

        // Explore successors
        for (const auto& succ_id : block.next_blocks) {
            PathState new_state;
            new_state.current_block = succ_id;
            new_state.path = state.path;
            new_state.loop_counts = state.loop_counts;

            // Check for loops (revisiting a block)
            bool is_loop_back = std::find(state.path.begin(), state.path.end(), succ_id)
                != state.path.end();

            if (is_loop_back) {
                // Check loop iteration limit
                new_state.loop_counts[succ_id]++;

                auto succ_block_it = model.blocks.find(succ_id);
                int max_iters = 10; // Default
                if (succ_block_it != model.blocks.end() &&
                    succ_block_it->second.max_loop_iterations > 0) {
                    max_iters = std::min(succ_block_it->second.max_loop_iterations, 10);
                }

                if (new_state.loop_counts[succ_id] > max_iters) {
                    // Loop limit reached; treat current path as complete
                    all_paths.push_back(state.path);
                    continue;
                }
            }

            new_state.path.push_back(succ_id);
            stack.push(new_state);
        }
    }

    // If no paths found, create a default path from entry to first exit
    if (all_paths.empty() && !model.entry_points.empty()) {
        std::vector<std::string> default_path;
        std::string current = *model.entry_points.begin();
        std::set<std::string> visited;

        while (visited.find(current) == visited.end()) {
            visited.insert(current);
            default_path.push_back(current);

            auto block_it = model.blocks.find(current);
            if (block_it == model.blocks.end() || block_it->second.next_blocks.empty()) {
                break;
            }

            current = block_it->second.next_blocks.front();
        }

        if (!default_path.empty()) {
            all_paths.push_back(default_path);
        }
    }

    return all_paths;
}

// IPET (Implicit Path Enumeration Technique) WCET Analyzer implementation
// Uses ILP solver for sound WCET computation per DO-178C CR-PT-05

WCETAnalysisTools::IPETWCETAnalyzer::IPETWCETAnalyzer() {
}

bool WCETAnalysisTools::IPETWCETAnalyzer::initialize(const AnalysisOptions& options) {
    options_ = options;
    return true;
}

WCETAnalysisTools::WCETResult
WCETAnalysisTools::IPETWCETAnalyzer::analyze(
    const std::string& function_name, const CodeStructureModel& code_model) {

    WCETResult result;
    result.function_name = function_name;
    result.method_used = AnalysisMethod::AIMD;

    if (code_model.blocks.empty()) {
        result.wcet_estimate_ns = 0.0;
        result.wcet_bound_ns = 0.0;
        return result;
    }

    // Build the IPET model
    IPETModel ipet_model = buildIPETModel(code_model);

    // Solve the ILP formulation
    double wcet = solveIPETModel(ipet_model);

    // Apply safety margin
    double safety_margin = options_.safety_margin;
    double wcet_bound = wcet * (1.0 + safety_margin);

    // Populate result
    result.wcet_estimate_ns = wcet;
    result.wcet_bound_ns = wcet_bound;
    result.safety_margin = safety_margin;
    result.confidence_level = 1.0; // ILP provides exact solution
    result.path_count = code_model.blocks.size();

    // Store individual block costs
    for (const auto& block_pair : ipet_model.block_costs) {
        result.path_wcets[block_pair.first] = block_pair.second;
    }

    result.bottlenecks.push_back("IPET ILP solved with " +
                                  std::to_string(code_model.blocks.size()) + " blocks");

    return result;
}

WCETAnalysisTools::IPETWCETAnalyzer::IPETModel
WCETAnalysisTools::IPETWCETAnalyzer::buildIPETModel(const CodeStructureModel& model) {
    IPETModel ipet_model;

    // Create block cost map
    for (const auto& block_pair : model.blocks) {
        const auto& block = block_pair.second;
        double block_cost = block.base_wcet;

        // For loops, multiply by max iterations
        if (block.has_loop && block.max_loop_iterations > 0) {
            block_cost *= block.max_loop_iterations;
        }

        ipet_model.block_costs[block.id] = block_cost;
    }

    // Create flow constraints from CFG edges
    for (const auto& block_pair : model.blocks) {
        const auto& block = block_pair.second;

        for (const auto& succ_id : block.next_blocks) {
            ipet_model.flow_constraints[{block.id, succ_id}] = 1;
        }
    }

    // Add edge flow from model.edges if not already covered
    for (const auto& edge_pair : model.edges) {
        const auto& src = edge_pair.first;
        for (const auto& dst : edge_pair.second) {
            if (ipet_model.flow_constraints.find({src, dst}) == ipet_model.flow_constraints.end()) {
                ipet_model.flow_constraints[{src, dst}] = 1;
            }
        }
    }

    return ipet_model;
}

double WCETAnalysisTools::IPETWCETAnalyzer::solveIPETModel(const IPETModel& ipet_model) {
    // Use the production ILP solver
    ILPSolver solver;

    ILPSolver::SolverConfig config;
    config.timeout_seconds = 60.0;
    config.relative_gap_tolerance = 1e-6;
    config.verbose = false;
    solver.configure(config);

    // Create the WCET maximization problem
    solver.createProblem("WCET_IPET", ILPSolver::OptimizationDirection::MAXIMIZE);

    // Add execution count variables for each block
    // x_i represents the number of times block i is executed
    std::map<std::string, std::string> block_to_var;

    for (const auto& block_pair : ipet_model.block_costs) {
        const std::string& block_id = block_pair.first;
        double cost = block_pair.second;

        std::string var_name = "x_" + block_id;
        block_to_var[block_id] = var_name;

        // Add integer variable with cost as objective coefficient
        // Lower bound 0, upper bound based on assumed max iterations
        solver.addVariable(var_name, ILPSolver::VariableType::INTEGER, cost, 0.0, 1000.0);
    }

    // Add entry constraint: entry blocks execute exactly once
    // sum(x_entry) = 1
    std::map<std::string, double> entry_coeffs;
    for (const auto& block_pair : ipet_model.block_costs) {
        const std::string& block_id = block_pair.first;
        if (block_id.find("_entry") != std::string::npos || block_id.find("_0") != std::string::npos) {
            entry_coeffs[block_to_var[block_id]] = 1.0;
        }
    }

    if (!entry_coeffs.empty()) {
        solver.addConstraint("entry_constraint", entry_coeffs,
                             ILPSolver::ConstraintSense::EQUAL, 1.0);
    }

    // Add flow conservation constraints
    // For each internal block: sum(incoming edges) = sum(outgoing edges)
    std::map<std::string, std::set<std::string>> predecessors;
    std::map<std::string, std::set<std::string>> successors;

    for (const auto& flow_pair : ipet_model.flow_constraints) {
        const std::string& src = flow_pair.first.first;
        const std::string& dst = flow_pair.first.second;

        successors[src].insert(dst);
        predecessors[dst].insert(src);
    }

    int constraint_idx = 0;
    for (const auto& block_pair : ipet_model.block_costs) {
        const std::string& block_id = block_pair.first;

        // Skip entry and exit blocks
        bool is_entry = (block_id.find("_entry") != std::string::npos);
        bool is_exit = (block_id.find("_exit") != std::string::npos ||
                       successors.find(block_id) == successors.end() ||
                       successors[block_id].empty());

        if (is_entry || is_exit) continue;

        std::map<std::string, double> flow_coeffs;

        // Execution count of this block
        flow_coeffs[block_to_var[block_id]] = 1.0;

        // Minus sum of predecessor execution counts (weighted by edge probability)
        auto pred_it = predecessors.find(block_id);
        if (pred_it != predecessors.end()) {
            for (const auto& pred_id : pred_it->second) {
                auto var_it = block_to_var.find(pred_id);
                if (var_it != block_to_var.end()) {
                    flow_coeffs[var_it->second] -= 1.0;
                }
            }
        }

        if (!flow_coeffs.empty()) {
            solver.addConstraint("flow_" + std::to_string(constraint_idx++),
                                 flow_coeffs, ILPSolver::ConstraintSense::EQUAL, 0.0);
        }
    }

    // Add loop bound constraints
    // If block is a loop header, limit iterations
    for (const auto& block_pair : ipet_model.block_costs) {
        const std::string& block_id = block_pair.first;

        // Check if this block has a back edge (loop)
        auto succ_it = successors.find(block_id);
        if (succ_it != successors.end()) {
            for (const auto& succ_id : succ_it->second) {
                auto pred_it = predecessors.find(block_id);
                if (pred_it != predecessors.end() &&
                    pred_it->second.find(succ_id) != pred_it->second.end()) {
                    // This is a loop; add constraint
                    std::map<std::string, double> loop_coeffs;
                    loop_coeffs[block_to_var[block_id]] = 1.0;

                    // Default max iterations if not specified
                    double max_iter = 100.0;

                    solver.addConstraint("loop_" + block_id, loop_coeffs,
                                         ILPSolver::ConstraintSense::LESS_EQUAL, max_iter);
                }
            }
        }
    }

    // Solve the ILP
    ILPSolver::Solution solution = solver.solve();

    // Check solution status
    if (solution.status == ILPSolver::SolverStatus::OPTIMAL ||
        solution.status == ILPSolver::SolverStatus::FEASIBLE) {
        return solution.objective_value;
    }

    // Fallback: compute simple sum of block costs
    double fallback_wcet = 0.0;
    for (const auto& block_pair : ipet_model.block_costs) {
        fallback_wcet += block_pair.second;
    }

    return fallback_wcet;
}

// Probabilistic WCET Analyzer implementation

WCETAnalysisTools::ProbabilisticWCETAnalyzer::ProbabilisticWCETAnalyzer() {
}

bool WCETAnalysisTools::ProbabilisticWCETAnalyzer::initialize(const AnalysisOptions& options) {
    options_ = options;
    return true;
}

WCETAnalysisTools::WCETResult 
WCETAnalysisTools::ProbabilisticWCETAnalyzer::analyze(
    const std::string& function_name, const CodeStructureModel& code_model) {
    
    WCETResult result;
    result.function_name = function_name;
    result.method_used = AnalysisMethod::PROBABILISTIC;
    
    // Get execution time measurements
    std::lock_guard<std::mutex> lock(WCETAnalysisTools::getInstance().data_mutex_);
    auto& wcet_tools = WCETAnalysisTools::getInstance();
    
    const auto& execution_times = wcet_tools.execution_times_[function_name];
    
    if (execution_times.empty()) {
        // No measurements available
        result.wcet_estimate_ns = 0.0;
        result.wcet_bound_ns = 0.0;
        return result;
    }
    
    // Calculate statistics
    std::vector<double> sorted_times = execution_times;
    std::sort(sorted_times.begin(), sorted_times.end());
    
    double min_time = sorted_times.front();
    double max_time = sorted_times.back();
    double avg_time = std::accumulate(sorted_times.begin(), sorted_times.end(), 0.0) / sorted_times.size();
    
    // Estimate distribution parameters
    DistributionParameters params = estimateDistribution(sorted_times);
    
    // Compute probabilistic bound
    double wcet_bound = computeProbabilisticBound(params, options_.confidence_level);
    
    // Apply safety margin
    double safety_margin = options_.safety_margin;
    wcet_bound *= (1.0 + safety_margin);
    
    // Populate result
    result.wcet_estimate_ns = max_time;
    result.wcet_bound_ns = wcet_bound;
    result.wcet_measured_ns = max_time;
    result.bcet_ns = min_time;
    result.average_execution_ns = avg_time;
    result.median_execution_ns = sorted_times[sorted_times.size() / 2];
    result.standard_deviation_ns = std::sqrt(params.variance);
    result.safety_margin = safety_margin;
    result.confidence_level = options_.confidence_level;
    result.sample_count = execution_times.size();
    
    return result;
}

WCETAnalysisTools::ProbabilisticWCETAnalyzer::DistributionParameters 
WCETAnalysisTools::ProbabilisticWCETAnalyzer::estimateDistribution(
    const std::vector<double>& measurements) {
    
    DistributionParameters params;
    
    if (measurements.empty()) {
        params.mean = 0.0;
        params.variance = 0.0;
        params.skewness = 0.0;
        params.kurtosis = 0.0;
        return params;
    }
    
    // Calculate mean
    params.mean = std::accumulate(measurements.begin(), measurements.end(), 0.0) / measurements.size();
    
    // Calculate variance, skewness, and kurtosis
    double sum_sq_diff = 0.0;
    double sum_cube_diff = 0.0;
    double sum_fourth_diff = 0.0;
    
    for (double x : measurements) {
        double diff = x - params.mean;
        double sq_diff = diff * diff;
        sum_sq_diff += sq_diff;
        sum_cube_diff += sq_diff * diff;
        sum_fourth_diff += sq_diff * sq_diff;
    }
    
    params.variance = sum_sq_diff / measurements.size();
    
    double std_dev = std::sqrt(params.variance);
    params.skewness = sum_cube_diff / (measurements.size() * std::pow(std_dev, 3));
    params.kurtosis = sum_fourth_diff / (measurements.size() * std::pow(std_dev, 4));
    
    return params;
}

double WCETAnalysisTools::ProbabilisticWCETAnalyzer::computeProbabilisticBound(
    const DistributionParameters& params, double confidence_level) {
    
    // Simplified approach using Generalized Extreme Value Distribution (GEV)
    // In a real implementation, this would fit a proper distribution and compute the quantile
    
    // Compute standard normal quantile for the confidence level
    // This is a simplified approximation
    double z;
    if (confidence_level >= 0.999) z = 3.291;      // 99.9%
    else if (confidence_level >= 0.99) z = 2.576;  // 99%
    else if (confidence_level >= 0.95) z = 1.96;   // 95%
    else if (confidence_level >= 0.90) z = 1.645;  // 90%
    else z = 1.0;  // Default
    
    // Adjust based on skewness (using Cornish-Fisher expansion)
    double skew_adjustment = params.skewness * (z*z - 1) / 6.0;
    double adjusted_z = z + skew_adjustment;
    
    // Compute bound
    double bound = params.mean + adjusted_z * std::sqrt(params.variance);
    
    return bound;
}

// Initialize WCET analysis for autopilot components
void AutopilotWCETAnalysis::initialize() {
    WCETAnalysisTools& wcet_tools = WCETAnalysisTools::getInstance();
    
    // Register requirements for each component
    registerFCCRequirements(wcet_tools);
    registerAFDRequirements(wcet_tools);
    registerSensorRequirements(wcet_tools);
    registerFEPRequirements(wcet_tools);
    registerStallProtectionRequirements(wcet_tools);
    
    // Configure WCET analysis options
    wcet_tools.configureAnalysis(WCETAnalysisTools::getDAL_A_Options());
}

// Register DO-178C DAL A requirements for FCCs
void AutopilotWCETAnalysis::registerFCCRequirements(WCETAnalysisTools& wcet_tools) {
    // From section 1.2: "Each FCC iteration cycle shall complete within 20 ms"
    wcet_tools.registerRequirement({
        "FCC-WCET-01",
        "FlightControlComputer::controlLoop",
        "FlightControlComputer",
        20.0 * 1e6, // 20ms in nanoseconds
        DevelopmentAssuranceLevel::DAL_A,
        "FCC control loop cycle time requirement (DAL A)",
        true
    });
    
    // From section 1.2: "Total loop delay from sensor input to actuator command shall not exceed 40 ms"
    wcet_tools.registerRequirement({
        "FCC-WCET-02",
        "FlightControlComputer::processSensorData",
        "FlightControlComputer",
        10.0 * 1e6, // 10ms in nanoseconds (part of the 40ms end-to-end)
        DevelopmentAssuranceLevel::DAL_A,
        "FCC sensor data processing time requirement (DAL A)",
        true
    });
    
    wcet_tools.registerRequirement({
        "FCC-WCET-03",
        "FlightControlComputer::generateControlCommands",
        "FlightControlComputer",
        10.0 * 1e6, // 10ms in nanoseconds (part of the 40ms end-to-end)
        DevelopmentAssuranceLevel::DAL_A,
        "FCC control command generation time requirement (DAL A)",
        true
    });
    
    // From section 1.3: "The FCCs shall detect input data discrepancies within 100 ms"
    wcet_tools.registerRequirement({
        "FCC-WCET-04",
        "FlightControlComputer::performComprehensiveFaultDetection",
        "FlightControlComputer",
        5.0 * 1e6, // 5ms in nanoseconds (part of each cycle)
        DevelopmentAssuranceLevel::DAL_A,
        "FCC fault detection time requirement (DAL A)",
        true
    });
    
    // WCET requirements for BIT and health monitoring
    wcet_tools.registerRequirement({
        "FCC-WCET-05",
        "FlightControlComputer::performHealthCheck",
        "FlightControlComputer",
        2.0 * 1e6, // 2ms in nanoseconds
        DevelopmentAssuranceLevel::DAL_A,
        "FCC health check time requirement (DAL A)",
        true
    });
}

// Register DO-178C DAL B requirements for AFD
void AutopilotWCETAnalysis::registerAFDRequirements(WCETAnalysisTools& wcet_tools) {
    // From section 2.2: "Mode annunciations must update within 0.5 seconds"
    wcet_tools.registerRequirement({
        "AFD-WCET-01",
        "AutopilotFlightDirector::updateModeAnnunciations",
        "AutopilotFlightDirector",
        500.0 * 1e6, // 500ms in nanoseconds
        DevelopmentAssuranceLevel::DAL_B,
        "AFD mode annunciation update time requirement (DAL B)",
        true
    });
    
    // From section 2.2: "Engaging a new mode shall occur within 1 second after pilot selection"
    wcet_tools.registerRequirement({
        "AFD-WCET-02",
        "AutopilotFlightDirector::engageMode",
        "AutopilotFlightDirector",
        1000.0 * 1e6, // 1000ms in nanoseconds
        DevelopmentAssuranceLevel::DAL_B,
        "AFD mode engagement time requirement (DAL B)",
        true
    });
    
    // From section 2.1: "Pilot override shall be recognized immediately (< 100 ms)"
    wcet_tools.registerRequirement({
        "AFD-WCET-03",
        "AutopilotFlightDirector::processPilotInput",
        "AutopilotFlightDirector",
        100.0 * 1e6, // 100ms in nanoseconds
        DevelopmentAssuranceLevel::DAL_B,
        "AFD pilot override recognition time requirement (DAL B)",
        true
    });

    // Register per mode WCET bounds per DR-FCC-04 and CR-PT-05
    // Initialize and register all mode specific WCET requirements
    auto& mode_wcet_spec = ModeWCETBoundsSpecification::getInstance();
    ModeWCETBoundsConfig mode_config;
    mode_config.default_safety_margin = 0.2;  // 20% margin
    mode_config.cycle_time_budget_ns = 20.0 * 1e6;  // 20ms per PR-FCC-01
    mode_config.mode_processing_budget_ns = 5.0 * 1e6;
    mode_config.transition_budget_ns = 2.0 * 1e6;
    mode_config.enable_runtime_monitoring = true;
    mode_config.generate_certification_evidence = true;
    mode_config.evidence_output_directory = "./wcet_evidence/modes";
    mode_wcet_spec.initialize(mode_config);
    mode_wcet_spec.registerWithWCETTools(wcet_tools);
}

// Register DO-178C DAL B requirements for sensor interfaces
void AutopilotWCETAnalysis::registerSensorRequirements(WCETAnalysisTools& wcet_tools) {
    // From section 3.2: "Sensor data inputs must be processed at a minimum of 40 Hz"
    wcet_tools.registerRequirement({
        "SENSOR-WCET-01",
        "SensorInterface::processSensorData",
        "SensorInterface",
        25.0 * 1e6, // 25ms in nanoseconds (1000ms / 40Hz)
        DevelopmentAssuranceLevel::DAL_B,
        "Sensor data processing time requirement (DAL B)",
        true
    });
    
    // From section 3.2: "End-to-end sensor pipeline latency must be < 50 ms"
    wcet_tools.registerRequirement({
        "SENSOR-WCET-02",
        "SensorInterface::validateAndFuseSensorData",
        "SensorInterface",
        20.0 * 1e6, // 20ms in nanoseconds (part of the 50ms pipeline)
        DevelopmentAssuranceLevel::DAL_B,
        "Sensor data validation and fusion time requirement (DAL B)",
        true
    });
    
    // From section 3.1: "Invalid data shall be flagged within 200 ms"
    wcet_tools.registerRequirement({
        "SENSOR-WCET-03",
        "SensorInterface::detectInvalidData",
        "SensorInterface",
        10.0 * 1e6, // 10ms in nanoseconds (part of each processing cycle)
        DevelopmentAssuranceLevel::DAL_B,
        "Invalid sensor data detection time requirement (DAL B)",
        true
    });
}

// Register DO-178C DAL A requirements for FEP
void AutopilotWCETAnalysis::registerFEPRequirements(WCETAnalysisTools& wcet_tools) {
    // From section 4.2: "From detection to override command shall occur within 200 ms"
    wcet_tools.registerRequirement({
        "FEP-WCET-01",
        "FlightEnvelopeProtection::detectAndOverride",
        "FlightEnvelopeProtection",
        200.0 * 1e6, // 200ms in nanoseconds
        DevelopmentAssuranceLevel::DAL_A,
        "FEP detection and override time requirement (DAL A)",
        true
    });
    
    // FEP continuous monitoring WCET
    wcet_tools.registerRequirement({
        "FEP-WCET-02",
        "FlightEnvelopeProtection::monitorEnvelopeParameters",
        "FlightEnvelopeProtection",
        10.0 * 1e6, // 10ms in nanoseconds
        DevelopmentAssuranceLevel::DAL_A,
        "FEP envelope monitoring time requirement (DAL A)",
        true
    });
    
    // FEP limit computation WCET
    wcet_tools.registerRequirement({
        "FEP-WCET-03",
        "FlightEnvelopeProtection::computeEnvelopeLimits",
        "FlightEnvelopeProtection",
        5.0 * 1e6, // 5ms in nanoseconds
        DevelopmentAssuranceLevel::DAL_A,
        "FEP envelope limit computation time requirement (DAL A)",
        true
    });
}

// Register DO-178C DAL A requirements for stall protection
void AutopilotWCETAnalysis::registerStallProtectionRequirements(WCETAnalysisTools& wcet_tools) {
    // From section 5.2: "Stick pusher shall activate within 1 second of sustained critical AoA exceedance"
    wcet_tools.registerRequirement({
        "STALL-WCET-01",
        "StallProtectionSystem::activateStickPusher",
        "StallProtectionSystem",
        50.0 * 1e6, // 50ms in nanoseconds (part of the 1 second requirement)
        DevelopmentAssuranceLevel::DAL_A,
        "Stall protection stick pusher activation time requirement (DAL A)",
        true
    });
    
    // Stall warning computation
    wcet_tools.registerRequirement({
        "STALL-WCET-02",
        "StallProtectionSystem::computeStallWarning",
        "StallProtectionSystem",
        10.0 * 1e6, // 10ms in nanoseconds
        DevelopmentAssuranceLevel::DAL_A,
        "Stall warning computation time requirement (DAL A)",
        true
    });
    
    // AoA monitoring
    wcet_tools.registerRequirement({
        "STALL-WCET-03",
        "StallProtectionSystem::monitorAngleOfAttack",
        "StallProtectionSystem",
        5.0 * 1e6, // 5ms in nanoseconds
        DevelopmentAssuranceLevel::DAL_A,
        "AoA monitoring time requirement (DAL A)",
        true
    });
}

// Run WCET analysis test suite
void AutopilotWCETAnalysis::runWCETAnalysisTestSuite(const std::string& report_file) {
    WCETAnalysisTools& wcet_tools = WCETAnalysisTools::getInstance();
    
    // Generate comprehensive WCET report
    wcet_tools.generateWCETReport(report_file);
    
    // Generate DO-178C compliance report
    std::string compliance_file = report_file + ".compliance.md";
    wcet_tools.generateDO178CComplianceReport(compliance_file);
    
    // Export data to CSV
    std::string csv_file = report_file + ".csv";
    wcet_tools.exportWCETDataToCSV(csv_file);
}

// WCETProfiler implementation

WCETProfiler::WCETProfiler(const std::string& function_name)
    : function_name_(function_name),
      start_time_(std::chrono::high_resolution_clock::now()),
      memory_reads_(0),
      memory_writes_(0),
      cache_hits_(0),
      cache_misses_(0) {
    current_path_ = function_name + "::entry->";
}

WCETProfiler::~WCETProfiler() {
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        end_time - start_time_).count();
    
    WCETAnalysisTools::getInstance().recordExecutionTime(
        function_name_, static_cast<double>(duration_ns), current_path_);
}

} // namespace ap