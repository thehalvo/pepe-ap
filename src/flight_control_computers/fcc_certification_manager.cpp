#include "fcc_certification_manager.h"
#include "logger.h"
#include "fcc_report_metadata.h"
#include <filesystem>
#include <sstream>
#include <iomanip>

namespace ap {

FCCCertificationManager::FCCCertificationManager() {
    // Create all certification components
    tracking_accuracy_validator_ = std::make_shared<FCCTrackingAccuracyValidator>();
    loop_delay_validator_ = std::make_shared<FCCLoopDelayValidator>();
    cpu_utilization_monitor_ = std::make_shared<FCCCpuUtilizationMonitor>();
    fault_detection_tracker_ = std::make_shared<FCCFaultDetectionTimingTracker>();
    mcdc_reporter_ = std::make_shared<FCCMCDCCoverageReporter>();
    performance_monitor_ = std::make_shared<FCCPerformanceRequirementsMonitor>();
}

StatusCode FCCCertificationManager::initialize() {
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
        "Initializing FCC Certification Manager for DO-178C compliance");
    
    // Initialize tracking accuracy validator
    if (tracking_accuracy_validator_->initialize() != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to initialize tracking accuracy validator");
        return StatusCode::ERROR_GENERAL;
    }
    
    // Initialize loop delay validator
    if (loop_delay_validator_->initialize() != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to initialize loop delay validator");
        return StatusCode::ERROR_GENERAL;
    }
    
    // Initialize CPU utilization monitor
    if (cpu_utilization_monitor_->initialize() != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to initialize CPU utilization monitor");
        return StatusCode::ERROR_GENERAL;
    }
    
    // Initialize fault detection tracker
    if (fault_detection_tracker_->initialize() != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to initialize fault detection tracker");
        return StatusCode::ERROR_GENERAL;
    }
    
    // Initialize MC/DC reporter
    if (mcdc_reporter_->initialize() != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to initialize MC/DC coverage reporter");
        return StatusCode::ERROR_GENERAL;
    }

    // Initialize performance requirements monitor
    if (performance_monitor_->initialize(tracking_accuracy_validator_,
                                         cpu_utilization_monitor_,
                                         loop_delay_validator_) != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to initialize performance requirements monitor");
        return StatusCode::ERROR_GENERAL;
    }

    // Start continuous performance monitoring
    if (performance_monitor_->startContinuousMonitoring() != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to start continuous performance monitoring");
        return StatusCode::ERROR_GENERAL;
    }

    initialized_ = true;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "FCC Certification Manager initialized successfully");
    
    return StatusCode::OK;
}

bool FCCCertificationManager::generateCertificationReports(const std::string& output_dir) {
    if (!initialized_) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Certification Manager not initialized");
        return false;
    }
    
    // Create output directory if it doesn't exist
    std::error_code directory_error;
    std::filesystem::create_directories(output_dir, directory_error);
    if (directory_error) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, directory_error.message());
        return false;
    }
    
    bool all_success = true;
    
    // Generate tracking accuracy report
    std::string accuracy_report = output_dir + "/FCC_Tracking_Accuracy_Report.txt";
    if (!tracking_accuracy_validator_->generateCertificationReport(accuracy_report)) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to generate tracking accuracy report");
        all_success = false;
    }
    
    // Generate loop delay report
    std::string delay_report = output_dir + "/FCC_Loop_Delay_Report.txt";
    if (!loop_delay_validator_->generateCertificationReport(delay_report)) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to generate loop delay report");
        all_success = false;
    }
    
    // Generate CPU utilization report
    std::string cpu_report = output_dir + "/FCC_CPU_Utilization_Report.txt";
    if (!cpu_utilization_monitor_->generateCertificationReport(cpu_report)) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to generate CPU utilization report");
        all_success = false;
    }
    
    // Generate fault detection timing report
    std::string fault_report = output_dir + "/FCC_Fault_Detection_Timing_Report.txt";
    if (!fault_detection_tracker_->generateCertificationReport(fault_report)) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to generate fault detection timing report");
        all_success = false;
    }
    
    // Generate MC/DC coverage report
    std::string mcdc_report = output_dir + "/FCC_MCDC_Coverage_Report.txt";
    if (!mcdc_reporter_->generateCoverageReport(mcdc_report)) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to generate MC/DC coverage report");
        all_success = false;
    }

    // Generate performance requirements evidence
    if (!performance_monitor_->generateCertificationEvidence(output_dir)) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to generate performance requirements evidence");
        all_success = false;
    }

    // Generate overall summary report
    std::string summary_report = output_dir + "/FCC_Certification_Summary.txt";
    std::ofstream summary(summary_report);
    if (summary.is_open()) {
        summary << getCertificationReadinessSummary();
        summary.close();
        if (!summary) all_success = false;
    } else {
        all_success = false;
    }
    
    if (all_success) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
            "All certification reports generated successfully in: " + output_dir);
    }
    
    return all_success;
}

std::map<std::string, bool> FCCCertificationManager::getOverallComplianceStatus() const {
    std::map<std::string, bool> overall_status;
    
    if (!initialized_) {
        return overall_status;
    }
    
    overall_status["FCC observation integrity"] = loop_delay_validator_->getMeasurementCount() > 0 &&
        performance_monitor_->getLostObservationCount() == 0U;

    // Get tracking accuracy compliance
    auto accuracy_status = tracking_accuracy_validator_->getComplianceStatus();
    overall_status.insert(accuracy_status.begin(), accuracy_status.end());
    
    // Get loop delay compliance
    auto delay_status = loop_delay_validator_->getComplianceStatus();
    overall_status.insert(delay_status.begin(), delay_status.end());
    
    // Get CPU utilization compliance
    auto cpu_status = cpu_utilization_monitor_->getComplianceStatus();
    overall_status.insert(cpu_status.begin(), cpu_status.end());
    
    // Get fault detection compliance
    auto fault_status = fault_detection_tracker_->getComplianceStatus();
    overall_status.insert(fault_status.begin(), fault_status.end());
    
    // Get MC/DC coverage compliance
    overall_status["DO-178C-MCDC"] = mcdc_reporter_->validateMCDCRequirements(100.0);

    // Get performance requirements compliance
    auto perf_status = performance_monitor_->getStatus();
    overall_status["FCC-1.2-ALT-CONTINUOUS"] = perf_status.altitude_accuracy_compliant;
    overall_status["FCC-1.2-HDG-CONTINUOUS"] = perf_status.heading_accuracy_compliant;
    overall_status["FCC-1.2-CPU-HEADROOM"] = perf_status.cpu_headroom_compliant;

    return overall_status;
}

void FCCCertificationManager::setContinuousValidation(bool enabled) {
    tracking_accuracy_validator_->setContinuousValidation(enabled);
    loop_delay_validator_->setContinuousValidation(enabled);
    cpu_utilization_monitor_->setContinuousMonitoring(enabled);
    fault_detection_tracker_->setContinuousValidation(enabled);
    // Performance monitor manages its own continuous monitoring
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Continuous validation " + std::string(enabled ? "enabled" : "disabled") +
        " for all certification components");
}

std::string FCCCertificationManager::getCertificationReadinessSummary() const {
    std::stringstream summary;
    
    summary << "=============================================================\n";
    summary << "FCC DO-178C CERTIFICATION READINESS SUMMARY\n";
    summary << "=============================================================\n\n";
    
    summary << "Generated: " << fcc_report::generatedAt() << "\n\n";
    
    summary << "Lost FCC observations " << performance_monitor_->getLostObservationCount() << "\n";

    if (!initialized_ || (loop_delay_validator_->getMeasurementCount() == 0 &&
        tracking_accuracy_validator_->getSampleCount() == 0 &&
        cpu_utilization_monitor_->getSampleCount() == 0 &&
        fault_detection_tracker_->getEventCount() == 0 &&
        mcdc_reporter_->getOverallStatistics().total_decisions == 0)) {
        summary << "No observations available. No requirements have been verified.\n";
        return summary.str();
    }

    auto compliance = getOverallComplianceStatus();
    
    // Count compliant vs non-compliant
    size_t compliant_count = 0;
    size_t total_count = compliance.size();
    for (const auto& [req, status] : compliance) {
        if (status) compliant_count++;
    }
    
    double overall_compliance_rate = 
        (total_count > 0) ? (static_cast<double>(compliant_count) / total_count * 100.0) : 0.0;
    
    summary << "OVERALL COMPLIANCE\n";
    summary << "==================\n";
    summary << std::fixed << std::setprecision(1);
    summary << "Compliance Rate: " << overall_compliance_rate << "%\n";
    summary << "Requirements Met: " << compliant_count << " / " << total_count << "\n\n";
    
    // Tracking accuracy summary
    summary << "TRACKING ACCURACY (FCC-1.2)\n";
    summary << "===========================\n";
    auto accuracy_metrics = tracking_accuracy_validator_->getMetrics();
    summary << "Altitude Compliance: " << accuracy_metrics.altitude_compliance_rate * 100 << "%\n";
    summary << "Heading Compliance: " << accuracy_metrics.heading_compliance_rate * 100 << "%\n";
    summary << "Samples Analyzed: " << accuracy_metrics.total_samples << "\n";
    summary << "Status: " << (compliance["FCC-1.2-ALT"] && compliance["FCC-1.2-HDG"] ? "PASS" : "FAIL") << "\n\n";
    
    // Loop delay summary
    summary << "LOOP DELAY (FCC-1.2-LATENCY)\n";
    summary << "============================\n";
    auto delay_stats = loop_delay_validator_->getStatistics();
    summary << "Mean Delay: " << delay_stats.mean_delay << " ms\n";
    summary << "Max Delay: " << delay_stats.max_delay << " ms\n";
    summary << "Compliance Rate: " << delay_stats.compliance_rate * 100 << "%\n";
    summary << "Status: " << (compliance["FCC-1.2-LATENCY"] ? "PASS" : "FAIL") << "\n\n";
    
    // CPU utilization summary
    summary << "CPU UTILIZATION (FCC-1.3)\n";
    summary << "=========================\n";
    auto cpu_stats = cpu_utilization_monitor_->getStatistics();
    summary << "Mean Utilization: " << cpu_stats.mean_utilization << "%\n";
    summary << "Max Utilization: " << cpu_stats.max_utilization << "%\n";
    summary << "Compliance Rate: " << cpu_stats.compliance_rate * 100 << "%\n";
    summary << "Status: " << (compliance["FCC-1.3-CPU"] ? "PASS" : "FAIL") << "\n\n";

    // Performance requirements summary
    summary << "PERFORMANCE REQUIREMENTS MONITORING (FCC-1.2)\n";
    summary << "============================================\n";
    auto perf_status = performance_monitor_->getStatus();
    summary << "Continuous Monitoring: ACTIVE\n";
    summary << "Altitude Hold Accuracy: " <<
        (perf_status.altitude_accuracy_compliant ? "COMPLIANT" : "NON-COMPLIANT") <<
        " (current: " << std::setprecision(2) << perf_status.altitude_accuracy_current << "ft)\n";
    summary << "Heading Hold Accuracy: " <<
        (perf_status.heading_accuracy_compliant ? "COMPLIANT" : "NON-COMPLIANT") <<
        " (current: " << perf_status.heading_accuracy_current << "°)\n";
    summary << "CPU Headroom: " << perf_status.cpu_headroom_percent << "% " <<
        (perf_status.cpu_headroom_compliant ? "(SUFFICIENT)" : "(INSUFFICIENT)") << "\n";
    summary << "Active Alerts: " << perf_status.active_alerts << "\n";
    summary << "Overall Status: " <<
        (perf_status.all_requirements_met ? "PASS" : "FAIL") << "\n\n";

    // Fault detection summary
    summary << "FAULT DETECTION TIMING (FCC-3.2)\n";
    summary << "================================\n";
    auto fault_stats = fault_detection_tracker_->getStatistics();
    summary << "Mean Detection Time: " << fault_stats.mean_detection_time << " ms\n";
    summary << "Max Detection Time: " << fault_stats.max_detection_time << " ms\n";
    summary << "Compliance Rate: " << fault_stats.compliance_rate * 100 << "%\n";
    summary << "Status: " << (compliance["FCC-3.2"] ? "PASS" : "FAIL") << "\n\n";
    
    // MC/DC coverage summary
    summary << "MC/DC COVERAGE (DO-178C)\n";
    summary << "========================\n";
    auto mcdc_stats = mcdc_reporter_->getOverallStatistics();
    summary << "Overall Coverage: " << mcdc_stats.overall_coverage_percentage << "%\n";
    summary << "Decisions Covered: " << mcdc_stats.covered_decisions << " / " << mcdc_stats.total_decisions << "\n";
    summary << "Status: " << (compliance["DO-178C-MCDC"] ? "PASS" : "FAIL") << "\n\n";
    
    // Detailed requirement status
    summary << "DETAILED REQUIREMENT STATUS\n";
    summary << "===========================\n";
    for (const auto& [req_id, status] : compliance) {
        summary << std::left << std::setw(20) << req_id << ": " 
                << (status ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    }
    
    summary << "\nThese counters describe observed samples only.\n";
    summary << "Certification requires separate review and approval.\n";

    summary << "\n=============================================================\n";
    summary << "End of Summary\n";
    summary << "=============================================================\n";
    
    return summary.str();
}

} // namespace ap