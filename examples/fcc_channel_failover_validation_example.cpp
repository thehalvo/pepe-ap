/**
 * @file fcc_channel_failover_validation_example.cpp
 * @brief Example demonstrating explicit quantitative validation of FCC channel failover
 *        transient disruptions per DO-178C DAL A requirement FCC-1.3
 *
 * This example shows how to use the FCCChannelFailoverTransientValidator to
 * validate that channel failovers occur "without significant transient disruptions"
 * using explicit, measurable, quantitative criteria.
 *
 * DAL: A (critical for flight safety)
 */

#include "fcc_channel_failover_transient_validator.h"
#include "redundancy_manager.h"
#include "logger.h"
#include <iostream>
#include <iomanip>
#include <memory>

using namespace ap;

/**
 * @brief Simulates a complete FCC channel failover with validation
 */
void demonstrateChannelFailoverValidation() {
    std::cout << "=============================================================\n";
    std::cout << " FCC Channel Failover Transient Disruption Validation\n";
    std::cout << " DO-178C DAL A Compliance Example\n";
    std::cout << "=============================================================\n\n";

    // 1. Create and initialize the validator
    auto validator = std::make_unique<FCCChannelFailoverTransientValidator>();

    // Initialize with explicit quantitative criteria
    FCCFailoverTransientCriteria criteria;
    criteria.requirement_id = "FCC-1.3";
    criteria.requirement_text = "Channel failover without significant transient disruptions";

    // Define explicit quantitative limits (Section 1.3)
    criteria.max_elevator_rate_deg_per_sec = 10.0;
    criteria.max_aileron_rate_deg_per_sec = 15.0;
    criteria.max_rudder_rate_deg_per_sec = 8.0;
    criteria.max_throttle_rate_percent_per_sec = 20.0;

    // SR-FCC-07: Max 2 degrees uncommanded movement during channel failover
    criteria.max_elevator_deflection_change_deg = 2.0;
    criteria.max_aileron_deflection_change_deg = 2.0;
    criteria.max_rudder_deflection_change_deg = 2.0;
    criteria.max_throttle_change_percent = 10.0;

    criteria.max_transient_duration_ms = 100.0;  // FCC-1.3.3
    criteria.max_settling_time_ms = 500.0;       // FCC-1.3.4
    criteria.max_failover_detection_time_ms = 100.0;  // FCC-1.3.3

    // Section 2.2: "no uncommanded attitude changes > ±5°"
    criteria.max_pitch_excursion_deg = 5.0;
    criteria.max_roll_excursion_deg = 5.0;
    criteria.max_yaw_excursion_deg = 5.0;

    StatusCode init_status = validator->initialize(criteria);
    if (init_status != StatusCode::OK) {
        std::cerr << "Failed to initialize validator\n";
        return;
    }

    std::cout << "✓ Validator initialized with explicit quantitative criteria\n\n";

    // Display criteria
    std::cout << "EXPLICIT QUANTITATIVE CRITERIA (FCC-1.3):\n";
    std::cout << "-------------------------------------------\n";
    std::cout << "Control Surface Rate Limits:\n";
    std::cout << "  Elevator: <= " << criteria.max_elevator_rate_deg_per_sec << " deg/s\n";
    std::cout << "  Aileron:  <= " << criteria.max_aileron_rate_deg_per_sec << " deg/s\n";
    std::cout << "  Rudder:   <= " << criteria.max_rudder_rate_deg_per_sec << " deg/s\n";
    std::cout << "  Throttle: <= " << criteria.max_throttle_rate_percent_per_sec << " %/s\n\n";

    std::cout << "Timing Requirements:\n";
    std::cout << "  Fault Detection: <= " << criteria.max_failover_detection_time_ms << " ms\n";
    std::cout << "  Transient Duration: <= " << criteria.max_transient_duration_ms << " ms\n";
    std::cout << "  Settling Time: <= " << criteria.max_settling_time_ms << " ms\n\n";

    std::cout << "Attitude Excursion Limits (Section 2.2):\n";
    std::cout << "  Pitch: <= ±" << criteria.max_pitch_excursion_deg << "°\n";
    std::cout << "  Roll:  <= ±" << criteria.max_roll_excursion_deg << "°\n";
    std::cout << "  Yaw:   <= ±" << criteria.max_yaw_excursion_deg << "°\n\n";

    // 2. Set up violation callback for real-time alerting
    validator->setViolationCallback(
        [](const FCCFailoverCriterionResult& violation) {
            std::cout << "⚠️  VIOLATION DETECTED: " << violation.criterion_name
                      << " = " << violation.measured_value << " " << violation.units
                      << " (limit: " << violation.limit_value << ")"
                      << " [" << violation.requirement_trace << "]\n";

            if (violation.is_critical) {
                std::cout << "   ⛔ CRITICAL (DAL A) - Flight safety impact\n";
            }
        });

    // 3. Simulate channel failover scenario
    std::cout << "SIMULATING CHANNEL FAILOVER: Channel 0 -> Channel 1\n";
    std::cout << "-----------------------------------------------------\n";

    // Initial conditions before failover
    ControlCommands initial_commands;
    initial_commands.elevator_deflection = -2.0;
    initial_commands.aileron_deflection = 1.5;
    initial_commands.rudder_deflection = 0.5;
    initial_commands.throttle_percent = 65.0;

    AttitudeData initial_attitude;
    initial_attitude.pitch = 5.0;
    initial_attitude.roll = -3.0;
    initial_attitude.yaw = 180.0;

    std::cout << "Initial conditions:\n";
    std::cout << "  Elevator: " << initial_commands.elevator_deflection << "°\n";
    std::cout << "  Pitch: " << initial_attitude.pitch << "°\n\n";

    // Fault detected at t=0
    auto detection_start_time = std::chrono::steady_clock::now();

    // Simulate fault detection processing (e.g., 60ms)
    std::this_thread::sleep_for(std::chrono::milliseconds(60));

    // 4. Start failover validation
    std::cout << "Starting failover validation...\n";
    validator->startFailoverValidation(0, 1, initial_commands, detection_start_time);

    // 5. Simulate transient period with real-time validation
    std::cout << "\nTransient monitoring:\n";

    ControlCommands current_commands = initial_commands;
    AttitudeData current_attitude = initial_attitude;

    // Simulate 80ms transient with gradual changes
    for (int i = 1; i <= 8; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        // Gradual control command changes (bumpless transfer)
        double alpha = i / 8.0;  // 0.125 to 1.0
        current_commands.elevator_deflection = initial_commands.elevator_deflection + alpha * 1.0;
        current_commands.aileron_deflection = initial_commands.aileron_deflection - alpha * 0.5;
        current_commands.rudder_deflection = initial_commands.rudder_deflection + alpha * 0.3;
        current_commands.throttle_percent = initial_commands.throttle_percent + alpha * 2.0;

        // Attitude changes (should remain within ±5°)
        current_attitude.pitch = initial_attitude.pitch + alpha * 2.5;  // Max 2.5° change
        current_attitude.roll = initial_attitude.roll + alpha * 1.8;    // Max 1.8° change
        current_attitude.yaw = initial_attitude.yaw + alpha * 0.5;      // Max 0.5° change

        // Validate transient in real-time
        auto results = validator->validateFailoverTransient(current_commands, current_attitude);

        std::cout << "  t=" << std::setw(3) << (i * 10) << "ms: ";
        std::cout << "Elev=" << std::fixed << std::setprecision(2)
                  << current_commands.elevator_deflection << "° ";
        std::cout << "Pitch=" << current_attitude.pitch << "° ";

        // Check if any criteria failed
        bool all_pass = std::all_of(results.begin(), results.end(),
            [](const FCCFailoverCriterionResult& r) { return r.passed; });

        std::cout << (all_pass ? "✓" : "✗") << "\n";
    }

    // 6. End validation and generate report
    ControlCommands final_commands = current_commands;
    AttitudeData final_attitude = current_attitude;

    std::cout << "\nEnding failover validation...\n";
    auto report = validator->endFailoverValidation(final_commands, final_attitude);

    // 7. Display validation results
    std::cout << "\n=============================================================\n";
    std::cout << " VALIDATION REPORT\n";
    std::cout << "=============================================================\n";
    std::cout << "Failover: Channel " << report.source_channel_id
              << " -> Channel " << report.target_channel_id << "\n";
    std::cout << "DAL Level: " << report.dal_level << "\n";
    std::cout << "Total Duration: " << report.total_duration_ms << " ms\n\n";

    std::cout << "CRITERIA VALIDATION:\n";
    std::cout << "  Total Criteria Checked: " << report.total_criteria_checked << "\n";
    std::cout << "  Criteria Passed: " << report.criteria_passed << "\n";
    std::cout << "  Criteria Failed: " << report.criteria_failed << "\n";
    std::cout << "  Critical Violations: " << report.critical_violations_count << "\n\n";

    std::cout << "MEASURED VALUES:\n";
    std::cout << "  Detection Time: " << report.measured_values.detection_time_ms << " ms\n";
    std::cout << "  Transient Duration: " << report.measured_values.transient_duration_ms << " ms\n";
    std::cout << "  Settling Time: " << report.measured_values.settling_time_ms << " ms\n\n";

    std::cout << "  Max Elevator Rate: " << report.measured_values.max_elevator_rate << " deg/s\n";
    std::cout << "  Max Aileron Rate: " << report.measured_values.max_aileron_rate << " deg/s\n";
    std::cout << "  Max Rudder Rate: " << report.measured_values.max_rudder_rate << " deg/s\n";
    std::cout << "  Max Throttle Rate: " << report.measured_values.max_throttle_rate << " %/s\n\n";

    std::cout << "  Pitch Excursion: " << report.measured_values.estimated_pitch_excursion << "°\n";
    std::cout << "  Roll Excursion: " << report.measured_values.estimated_roll_excursion << "°\n";
    std::cout << "  Yaw Excursion: " << report.measured_values.estimated_yaw_excursion << "°\n\n";

    std::cout << "OVERALL RESULT: "
              << (report.overall_pass ? "✓ PASS" : "✗ FAIL") << "\n";
    std::cout << "FCC-1.3 COMPLIANCE: "
              << (report.meets_fcc_1_3_requirements ? "✓ COMPLIANT" : "✗ NON-COMPLIANT") << "\n\n";

    std::cout << "CERTIFICATION STATUS:\n";
    std::cout << report.certification_status << "\n\n";

    if (!report.violations.empty()) {
        std::cout << "VIOLATIONS:\n";
        for (const auto& violation : report.violations) {
            std::cout << "  ⚠️  " << violation << "\n";
        }
        std::cout << "\n";
    }

    std::cout << "Worst Case Margin: " << report.worst_case_margin
              << " (" << report.worst_case_criterion << ")\n\n";

    // 8. Export report to JSON for certification records
    std::cout << "JSON EXPORT (for certification records):\n";
    std::cout << "----------------------------------------\n";
    std::string json = validator->exportReportToJSON(report);
    std::cout << json << "\n\n";

    // 9. Demonstrate multiple failovers and compliance tracking
    std::cout << "=============================================================\n";
    std::cout << " COMPLIANCE TRACKING (Multiple Failover Events)\n";
    std::cout << "=============================================================\n";

    std::cout << "Simulating 20 additional failover events...\n";
    for (int i = 0; i < 20; ++i) {
        auto det_time = std::chrono::steady_clock::now();
        validator->startFailoverValidation(i % 2, (i + 1) % 2, initial_commands, det_time);

        std::this_thread::sleep_for(std::chrono::milliseconds(70));

        validator->endFailoverValidation(final_commands, final_attitude);
    }

    std::cout << "✓ 20 failover events simulated\n\n";

    // Get compliance statistics
    double compliance_1h = validator->getCompliancePercentage(1.0);
    double compliance_24h = validator->getCompliancePercentage(24.0);

    std::cout << "COMPLIANCE STATISTICS:\n";
    std::cout << "  Last 1 Hour:  " << std::fixed << std::setprecision(1)
              << compliance_1h << "%\n";
    std::cout << "  Last 24 Hours: " << compliance_24h << "%\n\n";

    bool ready = validator->isReadyForCertification(20);
    std::cout << "CERTIFICATION READINESS: "
              << (ready ? "✓ READY" : "✗ NOT READY") << "\n";
    std::cout << "  (Minimum 20 failover events: " << (ready ? "Met" : "Not Met") << ")\n\n";

    // 10. Generate full certification evidence document
    std::cout << "=============================================================\n";
    std::cout << " CERTIFICATION EVIDENCE DOCUMENT\n";
    std::cout << "=============================================================\n";
    std::string evidence = validator->generateCertificationEvidence();
    std::cout << evidence << "\n";
}

/**
 * @brief Demonstrates integration with RedundancyManager
 */
void demonstrateIntegrationWithRedundancyManager() {
    std::cout << "\n\n";
    std::cout << "=============================================================\n";
    std::cout << " INTEGRATION WITH REDUNDANCY MANAGER\n";
    std::cout << "=============================================================\n\n";

    std::cout << "The FCCChannelFailoverTransientValidator should be integrated\n";
    std::cout << "into the RedundancyManager to provide real-time validation\n";
    std::cout << "during actual channel failover operations.\n\n";

    std::cout << "Integration pattern:\n";
    std::cout << "1. Add validator instance to RedundancyManager\n";
    std::cout << "2. Start validation when failover is triggered\n";
    std::cout << "3. Validate transient at each control loop iteration\n";
    std::cout << "4. End validation when failover is complete\n";
    std::cout << "5. Log violations and generate certification reports\n\n";

    std::cout << "See redundancy_manager.cpp for full integration example.\n";
}

int main() {
    std::cout << "\n";
    std::cout << "###############################################################\n";
    std::cout << "# FCC CHANNEL FAILOVER TRANSIENT DISRUPTION VALIDATION\n";
    std::cout << "# Explicit Quantitative Criteria for DO-178C DAL A Compliance\n";
    std::cout << "# Requirement FCC-1.3: \"without significant transient disruptions\"\n";
    std::cout << "###############################################################\n\n";

    try {
        demonstrateChannelFailoverValidation();
        demonstrateIntegrationWithRedundancyManager();

        std::cout << "\n✓ Example completed successfully\n\n";
        return 0;

    } catch (const std::exception& e) {
        std::cerr << "\n✗ Error: " << e.what() << "\n\n";
        return 1;
    }
}
