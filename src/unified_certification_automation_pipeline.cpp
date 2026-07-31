/**
 * @file unified_certification_automation_pipeline.cpp
 * @brief Implementation of Unified Certification Automation Pipeline
 *
 * Orchestrates all certification deliverable generation, validation,
 * and packaging for DO-178C/ARP4754A compliance.
 */

#include "unified_certification_automation_pipeline.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <filesystem>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <chrono>
#include <iomanip>
#include <json/json.h>
#include <zip.h>
#include <curl/curl.h>

namespace autopilot {
namespace certification {

namespace fs = std::filesystem;
using ap::certification::CoverageFormat;

/**
 * @class UnifiedCertificationAutomationPipeline::Impl
 * @brief Private implementation
 */
class UnifiedCertificationAutomationPipeline::Impl {
public:
    PipelineConfiguration config;
    PipelineStatus status;

    // Component instances
    std::unique_ptr<RequirementsTraceabilityMatrix> rtm;
    std::unique_ptr<StructuralCoverageAnalyzer> coverage_analyzer;
    std::unique_ptr<ExternalDefectTrackingIntegration> defect_tracker;
    std::unique_ptr<FormalRTMReportGenerator> rtm_reporter;
    std::unique_ptr<FormalCoverageReportGenerator> coverage_reporter;
    std::unique_ptr<ARP4754ASSATemplateGenerator> ssa_generator;

    // Threading
    std::thread execution_thread;
    std::mutex status_mutex;
    std::condition_variable status_cv;
    bool stop_requested{false};

    // Callbacks
    std::function<void(const PipelineStatus&)> progress_callback;
    std::map<PipelineStage, std::function<void(bool, const std::string&)>> stage_callbacks;

    // Monitoring
    std::thread monitoring_thread;
    std::chrono::seconds monitoring_interval{300}; // 5 minutes default
    bool monitoring_enabled{false};

    // Generated artifacts
    std::map<std::string, std::string> artifact_paths;

    Impl() {
        status.current_stage = PipelineStage::INITIALIZATION;
        status.overall_progress = 0.0f;
        status.certification_ready = false;
        status.start_time = std::chrono::system_clock::now();
    }

    void updateStatus(PipelineStage stage, float progress, const std::string& message = "") {
        std::lock_guard<std::mutex> lock(status_mutex);
        status.current_stage = stage;
        status.overall_progress = progress;

        if (!message.empty()) {
            std::cout << "[" << getPipelineStageString(stage) << "] " << message << "\n";
        }

        if (progress_callback) {
            progress_callback(status);
        }
    }

    void addWarning(const std::string& warning) {
        std::lock_guard<std::mutex> lock(status_mutex);
        status.warnings.push_back(warning);
        std::cerr << "WARNING: " << warning << "\n";
    }

    void addError(const std::string& error) {
        std::lock_guard<std::mutex> lock(status_mutex);
        status.errors.push_back(error);
        std::cerr << "ERROR: " << error << "\n";
    }

    std::string getPipelineStageString(PipelineStage stage) const {
        switch (stage) {
            case PipelineStage::INITIALIZATION: return "INITIALIZATION";
            case PipelineStage::DATA_COLLECTION: return "DATA_COLLECTION";
            case PipelineStage::ANALYSIS: return "ANALYSIS";
            case PipelineStage::VALIDATION: return "VALIDATION";
            case PipelineStage::REPORT_GENERATION: return "REPORT_GENERATION";
            case PipelineStage::PACKAGING: return "PACKAGING";
            case PipelineStage::VERIFICATION: return "VERIFICATION";
            case PipelineStage::DELIVERY: return "DELIVERY";
            default: return "UNKNOWN";
        }
    }

    void createOutputDirectories() {
        fs::create_directories(config.output_directory);
        fs::create_directories(config.output_directory + "/rtm");
        fs::create_directories(config.output_directory + "/coverage");
        fs::create_directories(config.output_directory + "/ssa");
        fs::create_directories(config.output_directory + "/issues");
        fs::create_directories(config.output_directory + "/evidence");
        fs::create_directories(config.output_directory + "/package");
    }
};

// Constructor
UnifiedCertificationAutomationPipeline::UnifiedCertificationAutomationPipeline()
    : pImpl(std::make_unique<Impl>()) {
}

// Destructor
UnifiedCertificationAutomationPipeline::~UnifiedCertificationAutomationPipeline() {
    stop();
}

// Configure pipeline
bool UnifiedCertificationAutomationPipeline::configure(const PipelineConfiguration& config) {
    pImpl->config = config;

    // Initialize components
    pImpl->rtm = std::make_unique<RequirementsTraceabilityMatrix>();
    pImpl->coverage_analyzer = std::make_unique<StructuralCoverageAnalyzer>();
    pImpl->defect_tracker = std::make_unique<ExternalDefectTrackingIntegration>();
    pImpl->rtm_reporter = std::make_unique<FormalRTMReportGenerator>();
    pImpl->coverage_reporter = std::make_unique<FormalCoverageReportGenerator>();
    pImpl->ssa_generator = std::make_unique<ARP4754ASSATemplateGenerator>();

    // Configure external integrations
    if (config.enable_jira_integration || config.enable_github_integration) {
        if (!pImpl->defect_tracker->configure(config.defect_tracking_config)) {
            pImpl->addError("Failed to configure defect tracking integration");
            return false;
        }
    }

    // Create output directory structure
    pImpl->createOutputDirectories();

    return true;
}

// Execute pipeline
bool UnifiedCertificationAutomationPipeline::execute() {
    pImpl->status.start_time = std::chrono::system_clock::now();
    pImpl->stop_requested = false;

    try {
        // Execute each stage
        if (!executeInitialization()) return false;
        if (pImpl->stop_requested) return false;

        if (!executeDataCollection()) return false;
        if (pImpl->stop_requested) return false;

        if (!executeAnalysis()) return false;
        if (pImpl->stop_requested) return false;

        if (!executeValidation()) return false;
        if (pImpl->stop_requested) return false;

        if (!executeReportGeneration()) return false;
        if (pImpl->stop_requested) return false;

        if (!executePackaging()) return false;
        if (pImpl->stop_requested) return false;

        if (!executeVerification()) return false;
        if (pImpl->stop_requested) return false;

        if (!executeDelivery()) return false;

        pImpl->updateStatus(PipelineStage::DELIVERY, 100.0f, "Pipeline completed successfully");
        return true;

    } catch (const std::exception& e) {
        pImpl->addError("Pipeline execution failed: " + std::string(e.what()));
        return false;
    }
}

// Execute asynchronously
std::future<bool> UnifiedCertificationAutomationPipeline::executeAsync() {
    return std::async(std::launch::async, [this]() {
        return execute();
    });
}

// Execute initialization stage
bool UnifiedCertificationAutomationPipeline::executeInitialization() {
    pImpl->updateStatus(PipelineStage::INITIALIZATION, 0.0f, "Starting initialization");

    // Validate configuration
    if (pImpl->config.source_directory.empty() || !fs::exists(pImpl->config.source_directory)) {
        pImpl->addError("Invalid source directory");
        return false;
    }

    if (pImpl->config.test_directory.empty() || !fs::exists(pImpl->config.test_directory)) {
        pImpl->addError("Invalid test directory");
        return false;
    }

    // Initialize RTM
    pImpl->rtm->configure(100, 500); // Estimated requirements and code files

    // Configure report generators
    RTMReportConfiguration rtm_config;
    rtm_config.project_name = pImpl->config.project_name;
    rtm_config.project_version = pImpl->config.project_version;
    rtm_config.company_name = pImpl->config.company_name;
    rtm_config.dal_level = pImpl->config.dal_level;
    pImpl->rtm_reporter->configure(rtm_config);

    CoverageReportConfiguration coverage_config;
    coverage_config.project_name = pImpl->config.project_name;
    coverage_config.project_version = pImpl->config.project_version;
    coverage_config.company_name = pImpl->config.company_name;
    coverage_config.dal_level = pImpl->config.dal_level;
    pImpl->coverage_reporter->configure(coverage_config);

    SSAConfiguration ssa_config;
    ssa_config.system_name = pImpl->config.project_name;
    ssa_config.aircraft_type = "Generic Aircraft";
    ssa_config.certification_basis = "14 CFR Part 25";
    pImpl->ssa_generator->configure(ssa_config);

    pImpl->status.completed_stages[PipelineStage::INITIALIZATION] = true;
    pImpl->updateStatus(PipelineStage::INITIALIZATION, 10.0f, "Initialization complete");

    if (pImpl->stage_callbacks.count(PipelineStage::INITIALIZATION)) {
        pImpl->stage_callbacks[PipelineStage::INITIALIZATION](true, "Initialization successful");
    }

    return true;
}

// Execute data collection stage
bool UnifiedCertificationAutomationPipeline::executeDataCollection() {
    pImpl->updateStatus(PipelineStage::DATA_COLLECTION, 10.0f, "Starting data collection");

    try {
        // Scan for requirements
        pImpl->updateStatus(PipelineStage::DATA_COLLECTION, 15.0f, "Scanning for requirements");
        std::vector<fs::path> requirement_files;
        for (const auto& entry : fs::recursive_directory_iterator(pImpl->config.source_directory)) {
            if (entry.is_regular_file()) {
                std::string content;
                std::ifstream file(entry.path());
                if (file.is_open()) {
                    std::string line;
                    while (std::getline(file, line)) {
                        if (line.find("AP_REQUIREMENT:") != std::string::npos ||
                            line.find("@requirement") != std::string::npos) {
                            requirement_files.push_back(entry.path());
                            break;
                        }
                    }
                }
            }
        }

        // Scan code files
        pImpl->updateStatus(PipelineStage::DATA_COLLECTION, 20.0f, "Scanning code files");
        size_t code_files_scanned = 0;
        for (const auto& entry : fs::recursive_directory_iterator(pImpl->config.source_directory)) {
            if (entry.is_regular_file() &&
                (entry.path().extension() == ".cpp" ||
                 entry.path().extension() == ".h" ||
                 entry.path().extension() == ".cc")) {
                pImpl->rtm->scanCodeFile(entry.path().string());
                code_files_scanned++;
            }
        }

        // Scan test files
        pImpl->updateStatus(PipelineStage::DATA_COLLECTION, 25.0f, "Scanning test files");
        size_t test_files_scanned = 0;
        for (const auto& entry : fs::recursive_directory_iterator(pImpl->config.test_directory)) {
            if (entry.is_regular_file() &&
                (entry.path().extension() == ".cpp" ||
                 entry.path().extension() == ".cc")) {
                pImpl->rtm->scanTestFile(entry.path().string());
                test_files_scanned++;
            }
        }

        // Collect coverage data
        pImpl->updateStatus(PipelineStage::DATA_COLLECTION, 28.0f, "Collecting coverage data");
        if (fs::exists(pImpl->config.build_directory + "/coverage")) {
            pImpl->coverage_analyzer->loadCoverageData(
                pImpl->config.build_directory + "/coverage",
                CoverageFormat::LCOV
            );
        }

        // Sync issues from external systems
        if (pImpl->config.enable_jira_integration || pImpl->config.enable_github_integration) {
            pImpl->updateStatus(PipelineStage::DATA_COLLECTION, 30.0f, "Syncing external issues");
            size_t synced = pImpl->defect_tracker->synchronizeIssues();
            pImpl->updateStatus(PipelineStage::DATA_COLLECTION, 30.0f,
                              "Synced " + std::to_string(synced) + " issues");
        }

        pImpl->status.completed_stages[PipelineStage::DATA_COLLECTION] = true;
        pImpl->updateStatus(PipelineStage::DATA_COLLECTION, 30.0f,
                          "Data collection complete - Scanned " +
                          std::to_string(code_files_scanned) + " code files, " +
                          std::to_string(test_files_scanned) + " test files");

        if (pImpl->stage_callbacks.count(PipelineStage::DATA_COLLECTION)) {
            pImpl->stage_callbacks[PipelineStage::DATA_COLLECTION](true, "Data collection successful");
        }

        return true;

    } catch (const std::exception& e) {
        pImpl->addError("Data collection failed: " + std::string(e.what()));
        return false;
    }
}

// Execute analysis stage
bool UnifiedCertificationAutomationPipeline::executeAnalysis() {
    pImpl->updateStatus(PipelineStage::ANALYSIS, 30.0f, "Starting analysis");

    try {
        // Analyze RTM completeness
        pImpl->updateStatus(PipelineStage::ANALYSIS, 35.0f, "Analyzing requirements traceability");
        auto rtm_stats = pImpl->rtm->generateStatistics();

        // Analyze coverage
        pImpl->updateStatus(PipelineStage::ANALYSIS, 40.0f, "Analyzing structural coverage");
        auto coverage_results = pImpl->coverage_analyzer->analyzeCoverage();

        // Check certification blocking issues
        pImpl->updateStatus(PipelineStage::ANALYSIS, 45.0f, "Checking certification blocking issues");
        auto blocking_issues = pImpl->defect_tracker->getCertificationBlockingIssues();

        // Perform gap analysis
        pImpl->updateStatus(PipelineStage::ANALYSIS, 48.0f, "Performing gap analysis");

        if (rtm_stats.implementation_percentage < 100.0f) {
            pImpl->addWarning("Requirements implementation incomplete: " +
                            std::to_string(rtm_stats.implementation_percentage) + "%");
        }

        if (!coverage_results.dal_a_compliant) {
            pImpl->addWarning("Structural coverage does not meet DAL A requirements");
        }

        if (!blocking_issues.empty()) {
            pImpl->addWarning("Found " + std::to_string(blocking_issues.size()) +
                            " certification blocking issues");
        }

        pImpl->status.completed_stages[PipelineStage::ANALYSIS] = true;
        pImpl->updateStatus(PipelineStage::ANALYSIS, 50.0f, "Analysis complete");

        if (pImpl->stage_callbacks.count(PipelineStage::ANALYSIS)) {
            pImpl->stage_callbacks[PipelineStage::ANALYSIS](true, "Analysis successful");
        }

        return true;

    } catch (const std::exception& e) {
        pImpl->addError("Analysis failed: " + std::string(e.what()));
        return false;
    }
}

// Execute validation stage
bool UnifiedCertificationAutomationPipeline::executeValidation() {
    pImpl->updateStatus(PipelineStage::VALIDATION, 50.0f, "Starting validation");

    bool validation_passed = true;

    // Validate RTM completeness
    if (!validateRTMCompleteness()) {
        pImpl->addError("RTM validation failed");
        validation_passed = false;
    }

    // Validate coverage adequacy
    if (!validateCoverageAdequacy()) {
        pImpl->addError("Coverage validation failed");
        validation_passed = false;
    }

    // Validate SSA completeness
    if (!validateSSACompleteness()) {
        pImpl->addError("SSA validation failed");
        validation_passed = false;
    }

    // Validate no blocking issues
    if (!validateNoBlockingIssues()) {
        pImpl->addError("Blocking issues validation failed");
        validation_passed = false;
    }

    pImpl->status.completed_stages[PipelineStage::VALIDATION] = validation_passed;
    pImpl->updateStatus(PipelineStage::VALIDATION, 60.0f,
                      validation_passed ? "Validation complete" : "Validation failed");

    if (pImpl->stage_callbacks.count(PipelineStage::VALIDATION)) {
        pImpl->stage_callbacks[PipelineStage::VALIDATION](validation_passed,
            validation_passed ? "Validation successful" : "Validation failed with errors");
    }

    return validation_passed || !pImpl->config.strict_validation;
}

// Execute report generation stage
bool UnifiedCertificationAutomationPipeline::executeReportGeneration() {
    pImpl->updateStatus(PipelineStage::REPORT_GENERATION, 60.0f, "Starting report generation");

    try {
        // Generate RTM reports
        pImpl->updateStatus(PipelineStage::REPORT_GENERATION, 65.0f, "Generating RTM reports");
        pImpl->rtm_reporter->loadRTMData(*pImpl->rtm);

        for (const auto& format : pImpl->config.rtm_formats) {
            std::string filename = pImpl->config.output_directory + "/rtm/RTM_Report";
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
                default:
                    continue;
            }

            if (pImpl->rtm_reporter->generateReport(format, filename)) {
                pImpl->artifact_paths["rtm_" + std::to_string(static_cast<int>(format))] = filename;
            }
        }

        // Generate coverage reports
        pImpl->updateStatus(PipelineStage::REPORT_GENERATION, 70.0f, "Generating coverage reports");
        pImpl->coverage_reporter->loadCoverageData(*pImpl->coverage_analyzer);

        for (const auto& format : pImpl->config.coverage_formats) {
            std::string filename = pImpl->config.output_directory + "/coverage/Coverage_Report";
            switch (format) {
                case CoverageReportFormat::HTML:
                    filename += ".html";
                    break;
                case CoverageReportFormat::PDF:
                    filename += ".pdf";
                    break;
                case CoverageReportFormat::EXCEL:
                    filename += ".xlsx";
                    break;
                default:
                    continue;
            }

            if (pImpl->coverage_reporter->generateReport(format, filename)) {
                pImpl->artifact_paths["coverage_" + std::to_string(static_cast<int>(format))] = filename;
            }
        }

        // Generate SSA documents
        pImpl->updateStatus(PipelineStage::REPORT_GENERATION, 75.0f, "Generating SSA documents");
        auto ssa_files = pImpl->ssa_generator->generateCompleteSSAPackage(
            pImpl->config.output_directory + "/ssa"
        );

        for (size_t i = 0; i < ssa_files.size(); ++i) {
            pImpl->artifact_paths["ssa_" + std::to_string(i)] = ssa_files[i];
        }

        // Generate issue log
        pImpl->updateStatus(PipelineStage::REPORT_GENERATION, 78.0f, "Generating issue log");
        std::string issue_report = pImpl->config.output_directory + "/issues/Issue_Log.html";
        if (pImpl->defect_tracker->generateSyncReport(issue_report)) {
            pImpl->artifact_paths["issue_log"] = issue_report;
        }

        pImpl->status.completed_stages[PipelineStage::REPORT_GENERATION] = true;
        pImpl->updateStatus(PipelineStage::REPORT_GENERATION, 80.0f, "Report generation complete");

        if (pImpl->stage_callbacks.count(PipelineStage::REPORT_GENERATION)) {
            pImpl->stage_callbacks[PipelineStage::REPORT_GENERATION](true, "Reports generated successfully");
        }

        return true;

    } catch (const std::exception& e) {
        pImpl->addError("Report generation failed: " + std::string(e.what()));
        return false;
    }
}

// Execute packaging stage
bool UnifiedCertificationAutomationPipeline::executePackaging() {
    pImpl->updateStatus(PipelineStage::PACKAGING, 80.0f, "Starting packaging");

    try {
        std::string package_name = pImpl->config.project_name + "_" +
                                  pImpl->config.project_version + "_Certification_Package";
        std::string package_path = packageDeliverables(package_name);

        if (!package_path.empty()) {
            pImpl->artifact_paths["certification_package"] = package_path;
            pImpl->status.generated_deliverables[DeliverableType::COMPLETE_PACKAGE] = package_path;
        }

        pImpl->status.completed_stages[PipelineStage::PACKAGING] = true;
        pImpl->updateStatus(PipelineStage::PACKAGING, 90.0f, "Packaging complete");

        if (pImpl->stage_callbacks.count(PipelineStage::PACKAGING)) {
            pImpl->stage_callbacks[PipelineStage::PACKAGING](true, "Package created: " + package_path);
        }

        return true;

    } catch (const std::exception& e) {
        pImpl->addError("Packaging failed: " + std::string(e.what()));
        return false;
    }
}

// Execute verification stage
bool UnifiedCertificationAutomationPipeline::executeVerification() {
    pImpl->updateStatus(PipelineStage::VERIFICATION, 90.0f, "Starting verification");

    auto [valid, issues] = validateDeliverables();

    if (!valid) {
        for (const auto& issue : issues) {
            pImpl->addWarning("Verification issue: " + issue);
        }
    }

    pImpl->status.completed_stages[PipelineStage::VERIFICATION] = valid;
    pImpl->updateStatus(PipelineStage::VERIFICATION, 95.0f,
                      valid ? "Verification complete" : "Verification completed with warnings");

    if (pImpl->stage_callbacks.count(PipelineStage::VERIFICATION)) {
        pImpl->stage_callbacks[PipelineStage::VERIFICATION](valid,
            valid ? "Verification successful" : "Verification completed with issues");
    }

    return true; // Continue even with warnings
}

// Execute delivery stage
bool UnifiedCertificationAutomationPipeline::executeDelivery() {
    pImpl->updateStatus(PipelineStage::DELIVERY, 95.0f, "Preparing delivery");

    // Generate final certification summary
    std::string summary_path = pImpl->config.output_directory + "/Certification_Summary.json";
    Json::Value summary;

    summary["project"]["name"] = pImpl->config.project_name;
    summary["project"]["version"] = pImpl->config.project_version;
    summary["project"]["company"] = pImpl->config.company_name;
    summary["project"]["dal_level"] = "DAL " + std::string(1, 'A' + static_cast<int>(pImpl->config.dal_level));

    auto now = std::chrono::system_clock::now();
    auto time_t_val = std::chrono::system_clock::to_time_t(now);
    std::ostringstream timestamp_ss;
    timestamp_ss << std::put_time(std::localtime(&time_t_val), "%Y-%m-%d %H:%M:%S");
    summary["generation"]["timestamp"] = timestamp_ss.str();
    summary["generation"]["duration_seconds"] =
        std::chrono::duration_cast<std::chrono::seconds>(now - pImpl->status.start_time).count();

    summary["artifacts"]["count"] = static_cast<int>(pImpl->artifact_paths.size());
    for (const auto& [key, path] : pImpl->artifact_paths) {
        summary["artifacts"]["files"][key] = path;
    }

    summary["validation"]["errors"] = static_cast<int>(pImpl->status.errors.size());
    summary["validation"]["warnings"] = static_cast<int>(pImpl->status.warnings.size());

    Json::StreamWriterBuilder writer;
    std::ofstream summary_file(summary_path);
    summary_file << Json::writeString(writer, summary);
    summary_file.close();

    pImpl->artifact_paths["certification_summary"] = summary_path;

    pImpl->status.completed_stages[PipelineStage::DELIVERY] = true;
    pImpl->status.certification_ready = pImpl->status.errors.empty();
    pImpl->updateStatus(PipelineStage::DELIVERY, 100.0f, "Delivery complete");

    if (pImpl->stage_callbacks.count(PipelineStage::DELIVERY)) {
        pImpl->stage_callbacks[PipelineStage::DELIVERY](true, "Certification package ready for delivery");
    }

    return true;
}

// Validate RTM completeness
bool UnifiedCertificationAutomationPipeline::validateRTMCompleteness() {
    auto stats = pImpl->rtm->generateStatistics();

    if (stats.implementation_percentage < 100.0f) {
        pImpl->addWarning("RTM implementation coverage: " +
                         std::to_string(stats.implementation_percentage) + "% (100% required)");
        return false;
    }

    if (stats.verification_percentage < 100.0f) {
        pImpl->addWarning("RTM verification coverage: " +
                         std::to_string(stats.verification_percentage) + "% (100% required)");
        return false;
    }

    return true;
}

// Validate coverage adequacy
bool UnifiedCertificationAutomationPipeline::validateCoverageAdequacy() {
    auto [compliant, issues] = pImpl->coverage_reporter->validateDALCompliance(pImpl->config.dal_level);

    if (!compliant) {
        for (const auto& issue : issues) {
            pImpl->addWarning("Coverage issue: " + issue);
        }
    }

    return compliant;
}

// Validate SSA completeness
bool UnifiedCertificationAutomationPipeline::validateSSACompleteness() {
    auto [complete, gaps] = pImpl->ssa_generator->validateSSACompleteness();

    if (!complete) {
        for (const auto& gap : gaps) {
            pImpl->addWarning("SSA gap: " + gap);
        }
    }

    return complete;
}

// Validate no blocking issues
bool UnifiedCertificationAutomationPipeline::validateNoBlockingIssues() {
    auto [ready, details] = pImpl->defect_tracker->checkCertificationReadiness();

    if (!ready) {
        pImpl->addWarning("Certification blocking issues found: " + details);
    }

    return ready;
}

// Package deliverables
std::string UnifiedCertificationAutomationPipeline::packageDeliverables(const std::string& package_name) {
    std::string package_path = pImpl->config.output_directory + "/package/" + package_name + ".zip";

    // Create ZIP archive
    int error = 0;
    zip_t* archive = zip_open(package_path.c_str(), ZIP_CREATE | ZIP_TRUNCATE, &error);

    if (!archive) {
        pImpl->addError("Failed to create package archive");
        return "";
    }

    // Add all artifacts to archive
    for (const auto& [key, file_path] : pImpl->artifact_paths) {
        if (fs::exists(file_path)) {
            zip_source_t* source = zip_source_file(archive, file_path.c_str(), 0, -1);
            if (source) {
                std::string archive_name = fs::path(file_path).filename().string();
                if (zip_file_add(archive, archive_name.c_str(), source, ZIP_FL_OVERWRITE) < 0) {
                    zip_source_free(source);
                }
            }
        }
    }

    // Add manifest
    Json::Value manifest;
    manifest["package_name"] = package_name;
    manifest["created"] = std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
    manifest["contents"] = Json::arrayValue;

    for (const auto& [key, path] : pImpl->artifact_paths) {
        Json::Value item;
        item["key"] = key;
        item["filename"] = fs::path(path).filename().string();
        item["size"] = static_cast<Json::Int64>(fs::file_size(path));
        manifest["contents"].append(item);
    }

    Json::StreamWriterBuilder writer;
    std::string manifest_str = Json::writeString(writer, manifest);

    zip_source_t* manifest_source = zip_source_buffer(archive, manifest_str.c_str(),
                                                     manifest_str.size(), 0);
    if (manifest_source) {
        zip_file_add(archive, "MANIFEST.json", manifest_source, ZIP_FL_OVERWRITE);
    }

    zip_close(archive);

    return package_path;
}

// Get status
PipelineStatus UnifiedCertificationAutomationPipeline::getStatus() const {
    std::lock_guard<std::mutex> lock(pImpl->status_mutex);
    return pImpl->status;
}

// Assess readiness
CertificationReadinessReport UnifiedCertificationAutomationPipeline::assessReadiness() {
    CertificationReadinessReport report;
    report.assessment_date = std::chrono::system_clock::now();

    // Check RTM
    auto rtm_stats = pImpl->rtm->generateStatistics();
    report.rtm_complete = (rtm_stats.implementation_percentage >= 100.0f &&
                          rtm_stats.verification_percentage >= 100.0f);

    // Check coverage
    auto coverage_summary = pImpl->coverage_reporter->getAnalysisSummary();
    report.coverage_adequate = coverage_summary.dal_a_compliant;

    // Check SSA
    auto [ssa_complete, ssa_gaps] = pImpl->ssa_generator->validateSSACompleteness();
    report.ssa_complete = ssa_complete;
    report.ssa_gaps = ssa_gaps;

    // Check issues
    auto [no_blocking, issue_details] = pImpl->defect_tracker->checkCertificationReadiness();
    report.no_blocking_issues = no_blocking;

    // Calculate readiness
    int ready_components = 0;
    if (report.rtm_complete) ready_components++;
    if (report.coverage_adequate) ready_components++;
    if (report.ssa_complete) ready_components++;
    if (report.no_blocking_issues) ready_components++;

    report.readiness_score = (ready_components / 4.0f) * 100.0f;
    report.is_ready = (ready_components == 4);

    // Estimate time to ready
    report.estimated_days_to_ready = 0;
    if (!report.rtm_complete) report.estimated_days_to_ready += 5;
    if (!report.coverage_adequate) report.estimated_days_to_ready += 10;
    if (!report.ssa_complete) report.estimated_days_to_ready += 3;
    if (!report.no_blocking_issues) report.estimated_days_to_ready += 7;

    return report;
}

// Validate deliverables
std::pair<bool, std::vector<std::string>> UnifiedCertificationAutomationPipeline::validateDeliverables() {
    std::vector<std::string> issues;

    // Check all expected artifacts exist
    if (pImpl->artifact_paths.empty()) {
        issues.push_back("No artifacts generated");
    }

    // Verify file integrity
    for (const auto& [key, path] : pImpl->artifact_paths) {
        if (!fs::exists(path)) {
            issues.push_back("Missing artifact: " + path);
        } else if (fs::file_size(path) == 0) {
            issues.push_back("Empty artifact: " + path);
        }
    }

    // Check for required deliverables
    bool has_rtm = false;
    bool has_coverage = false;
    bool has_ssa = false;
    bool has_issues = false;

    for (const auto& [key, path] : pImpl->artifact_paths) {
        if (key.find("rtm_") == 0) has_rtm = true;
        if (key.find("coverage_") == 0) has_coverage = true;
        if (key.find("ssa_") == 0) has_ssa = true;
        if (key == "issue_log") has_issues = true;
    }

    if (!has_rtm) issues.push_back("Missing RTM report");
    if (!has_coverage) issues.push_back("Missing coverage report");
    if (!has_ssa) issues.push_back("Missing SSA documents");
    if (!has_issues) issues.push_back("Missing issue log");

    return {issues.empty(), issues};
}

// Set progress callback
void UnifiedCertificationAutomationPipeline::setProgressCallback(
    std::function<void(const PipelineStatus&)> callback) {
    pImpl->progress_callback = callback;
}

// Set stage callback
void UnifiedCertificationAutomationPipeline::setStageCallback(
    PipelineStage stage,
    std::function<void(bool success, const std::string& message)> callback) {
    pImpl->stage_callbacks[stage] = callback;
}

// Get artifact paths
std::map<std::string, std::string> UnifiedCertificationAutomationPipeline::getArtifactPaths() const {
    return pImpl->artifact_paths;
}

// Stop pipeline
void UnifiedCertificationAutomationPipeline::stop() {
    pImpl->stop_requested = true;

    if (pImpl->execution_thread.joinable()) {
        pImpl->execution_thread.join();
    }

    if (pImpl->monitoring_thread.joinable()) {
        pImpl->monitoring_enabled = false;
        pImpl->monitoring_thread.join();
    }
}

} // namespace certification
} // namespace autopilot