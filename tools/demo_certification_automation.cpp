/**
 * @file demo_certification_automation.cpp
 * @brief Demonstration of Unified Certification Automation Pipeline
 *
 * This tool demonstrates how to use the complete certification automation
 * pipeline to generate DO-178C/ARP4754A compliant deliverables.
 */

#include <iostream>
#include <filesystem>
#include <chrono>
#include <thread>
#include "unified_certification_automation_pipeline.h"
#include "external_defect_tracking_integration.h"

using namespace autopilot::certification;
namespace fs = std::filesystem;

// Progress callback to display pipeline status
void progressCallback(const PipelineStatus& status) {
    std::cout << "\n[PROGRESS] Stage: ";
    switch (status.current_stage) {
        case PipelineStage::INITIALIZATION:
            std::cout << "Initialization";
            break;
        case PipelineStage::DATA_COLLECTION:
            std::cout << "Data Collection";
            break;
        case PipelineStage::ANALYSIS:
            std::cout << "Analysis";
            break;
        case PipelineStage::VALIDATION:
            std::cout << "Validation";
            break;
        case PipelineStage::REPORT_GENERATION:
            std::cout << "Report Generation";
            break;
        case PipelineStage::PACKAGING:
            std::cout << "Packaging";
            break;
        case PipelineStage::VERIFICATION:
            std::cout << "Verification";
            break;
        case PipelineStage::DELIVERY:
            std::cout << "Delivery";
            break;
    }
    std::cout << " - " << status.overall_progress << "% complete\n";

    if (!status.warnings.empty()) {
        std::cout << "Warnings: " << status.warnings.size() << "\n";
    }
    if (!status.errors.empty()) {
        std::cout << "Errors: " << status.errors.size() << "\n";
    }
}

// Stage completion callback
void stageCallback(PipelineStage stage, bool success, const std::string& message) {
    std::cout << "\n[STAGE COMPLETE] ";
    if (success) {
        std::cout << "✓ ";
    } else {
        std::cout << "✗ ";
    }
    std::cout << message << "\n";
}

int main(int argc, char* argv[]) {
    std::cout << "==============================================\n";
    std::cout << "Certification Automation Pipeline Demonstration\n";
    std::cout << "==============================================\n\n";

    // Check command line arguments
    if (argc < 4) {
        std::cerr << "Usage: " << argv[0] << " <source_dir> <test_dir> <build_dir> [output_dir]\n";
        std::cerr << "\n";
        std::cerr << "Arguments:\n";
        std::cerr << "  source_dir  - Directory containing source code\n";
        std::cerr << "  test_dir    - Directory containing test code\n";
        std::cerr << "  build_dir   - Build directory with coverage data\n";
        std::cerr << "  output_dir  - Output directory for deliverables (optional)\n";
        return 1;
    }

    std::string source_dir = argv[1];
    std::string test_dir = argv[2];
    std::string build_dir = argv[3];
    std::string output_dir = argc > 4 ? argv[4] : "certification_output";

    // Validate directories
    if (!fs::exists(source_dir)) {
        std::cerr << "Error: Source directory does not exist: " << source_dir << "\n";
        return 1;
    }
    if (!fs::exists(test_dir)) {
        std::cerr << "Error: Test directory does not exist: " << test_dir << "\n";
        return 1;
    }
    if (!fs::exists(build_dir)) {
        std::cerr << "Error: Build directory does not exist: " << build_dir << "\n";
        return 1;
    }

    // Create pipeline configuration
    PipelineConfiguration config;
    config.project_name = "Autopilot System";
    config.project_version = "1.0.0";
    config.company_name = "Aerospace Company";
    config.certification_authority = "FAA/EASA";
    config.dal_level = DALLevel::A;

    config.source_directory = source_dir;
    config.test_directory = test_dir;
    config.build_directory = build_dir;
    config.output_directory = output_dir;

    // Configure output formats
    config.rtm_formats = {RTMReportFormat::HTML, RTMReportFormat::PDF, RTMReportFormat::EXCEL};
    config.coverage_formats = {CoverageReportFormat::HTML, CoverageReportFormat::PDF};

    // Optional: Configure external defect tracking
    char use_jira;
    std::cout << "Configure JIRA integration? (y/n): ";
    std::cin >> use_jira;

    if (use_jira == 'y' || use_jira == 'Y') {
        config.enable_jira_integration = true;

        std::cout << "Enter JIRA URL: ";
        std::cin >> config.defect_tracking_config.base_url;

        std::cout << "Enter JIRA API token: ";
        std::cin >> config.defect_tracking_config.api_token;

        std::cout << "Enter JIRA project key: ";
        std::cin >> config.defect_tracking_config.project_key;

        config.defect_tracking_config.system_type = ExternalSystemType::JIRA;
        config.defect_tracking_config.certification_blocking_labels = {
            "catastrophic", "hazardous", "safety-critical", "certification-blocker"
        };
    }

    // Create and configure pipeline
    std::cout << "\nInitializing certification pipeline...\n";
    UnifiedCertificationAutomationPipeline pipeline;

    if (!pipeline.configure(config)) {
        std::cerr << "Failed to configure pipeline\n";
        return 1;
    }

    // Set callbacks
    pipeline.setProgressCallback(progressCallback);

    // Set stage callbacks for all stages
    for (int stage = static_cast<int>(PipelineStage::INITIALIZATION);
         stage <= static_cast<int>(PipelineStage::DELIVERY);
         stage++) {
        pipeline.setStageCallback(static_cast<PipelineStage>(stage),
            [stage](bool success, const std::string& message) {
                stageCallback(static_cast<PipelineStage>(stage), success, message);
            });
    }

    // First, run readiness assessment
    std::cout << "\nPerforming certification readiness assessment...\n";
    auto readiness = pipeline.assessReadiness();

    std::cout << "\nCertification Readiness Report:\n";
    std::cout << "==============================\n";
    std::cout << "Overall Readiness: " << readiness.readiness_score << "%\n";
    std::cout << "Status: " << (readiness.is_ready ? "READY" : "NOT READY") << "\n";
    std::cout << "\nComponent Status:\n";
    std::cout << "  RTM Complete: " << (readiness.rtm_complete ? "Yes" : "No") << "\n";
    std::cout << "  Coverage Adequate: " << (readiness.coverage_adequate ? "Yes" : "No") << "\n";
    std::cout << "  SSA Complete: " << (readiness.ssa_complete ? "Yes" : "No") << "\n";
    std::cout << "  No Blocking Issues: " << (readiness.no_blocking_issues ? "Yes" : "No") << "\n";

    if (!readiness.is_ready) {
        std::cout << "\nEstimated days to ready: " << readiness.estimated_days_to_ready << "\n";
        std::cout << "\nRequired actions:\n";
        for (const auto& action : readiness.required_actions) {
            std::cout << "  - " << action << "\n";
        }
    }

    // Ask user if they want to proceed
    char proceed;
    std::cout << "\nProceed with certification package generation? (y/n): ";
    std::cin >> proceed;

    if (proceed != 'y' && proceed != 'Y') {
        std::cout << "Certification generation cancelled\n";
        return 0;
    }

    // Execute pipeline
    std::cout << "\nExecuting certification pipeline...\n";
    auto start_time = std::chrono::steady_clock::now();

    bool success = pipeline.execute();

    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::seconds>(end_time - start_time);

    std::cout << "\n\nPipeline execution completed in " << duration.count() << " seconds\n";

    if (success) {
        std::cout << "\n✓ Certification package generated successfully!\n";

        // Display generated artifacts
        auto artifacts = pipeline.getArtifactPaths();
        std::cout << "\nGenerated Artifacts (" << artifacts.size() << "):\n";
        std::cout << "====================\n";
        for (const auto& [key, path] : artifacts) {
            std::cout << "  " << key << ": " << path << "\n";
        }

        // Get final status
        auto final_status = pipeline.getStatus();
        if (!final_status.warnings.empty()) {
            std::cout << "\nWarnings (" << final_status.warnings.size() << "):\n";
            for (const auto& warning : final_status.warnings) {
                std::cout << "  ⚠ " << warning << "\n";
            }
        }

        std::cout << "\nCertification package location: " << output_dir << "\n";
        std::cout << "\nNext steps:\n";
        std::cout << "1. Review all generated reports for accuracy\n";
        std::cout << "2. Address any warnings or gaps identified\n";
        std::cout << "3. Obtain required approvals and signatures\n";
        std::cout << "4. Submit package to certification authority\n";

    } else {
        std::cout << "\n✗ Certification package generation failed!\n";

        auto final_status = pipeline.getStatus();
        if (!final_status.errors.empty()) {
            std::cout << "\nErrors (" << final_status.errors.size() << "):\n";
            for (const auto& error : final_status.errors) {
                std::cout << "  ✗ " << error << "\n";
            }
        }

        std::cout << "\nPlease address the errors and try again.\n";
        return 1;
    }

    // Optionally export metrics
    std::cout << "\nExport pipeline metrics? (y/n): ";
    char export_metrics;
    std::cin >> export_metrics;

    if (export_metrics == 'y' || export_metrics == 'Y') {
        std::string metrics_file = output_dir + "/pipeline_metrics.json";
        if (pipeline.exportMetrics(metrics_file)) {
            std::cout << "Metrics exported to: " << metrics_file << "\n";
        }
    }

    std::cout << "\nCertification automation demonstration complete.\n";
    return 0;
}