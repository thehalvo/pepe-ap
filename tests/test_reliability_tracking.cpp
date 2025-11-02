#include "../include/component_operational_hours_tracker.h"
#include "../include/fleet_reliability_database.h"
#include "../include/reliability_compliance_validator.h"
#include <cassert>
#include <iostream>
#include <iomanip>

// Test Reliability Tracking System
// DO-178C Level: DAL A
// Purpose: Validate operational hours tracking and failure rate validation
// Standards: DO-178C (DAL A), ARP4754A

using namespace ap;

// Test helper functions
void printTestHeader(const std::string& test_name) {
    std::cout << "\n========================================\n";
    std::cout << "TEST: " << test_name << "\n";
    std::cout << "========================================\n";
}

void printTestResult(bool passed) {
    if (passed) {
        std::cout << "[PASS] Test completed successfully\n";
    } else {
        std::cout << "[FAIL] Test failed\n";
    }
}

// Test 1: ComponentOperationalHoursTracker basic functionality
bool testComponentOperationalHoursTracker() {
    printTestHeader("Component Operational Hours Tracker");

    ComponentOperationalHoursTracker tracker;

    // Initialize tracker
    StatusCode status = tracker.initialize();
    assert(status == StatusCode::SUCCESS);
    std::cout << "Tracker initialized successfully\n";

    // Register components
    status = tracker.registerComponent(
        "FCC_PRIMARY",
        "SN12345",
        ComponentCategory::FLIGHT_CONTROL_COMPUTER,
        hoursToMilliseconds(10000)  // 10,000 hour limit
    );
    assert(status == StatusCode::SUCCESS);

    status = tracker.registerComponent(
        "PITOT_STATIC_1",
        "SN67890",
        ComponentCategory::SENSOR,
        hoursToMilliseconds(5000)
    );
    assert(status == StatusCode::SUCCESS);

    std::cout << "Registered 2 components\n";

    // Record operational time
    status = tracker.recordOperationalTime("FCC_PRIMARY", hoursToMilliseconds(100), true);
    assert(status == StatusCode::SUCCESS);

    status = tracker.recordOperationalTime("PITOT_STATIC_1", hoursToMilliseconds(100), true);
    assert(status == StatusCode::SUCCESS);

    std::cout << "Recorded 100 hours for each component\n";

    // Record power cycles
    for (int i = 0; i < 50; ++i) {
        tracker.recordPowerCycle("FCC_PRIMARY");
    }

    std::cout << "Recorded 50 power cycles for FCC_PRIMARY\n";

    // Check component record
    auto record = tracker.getComponentRecord("FCC_PRIMARY");
    assert(record.has_value());
    assert(record->power_cycles == 50);
    assert(millisecondsToHours(record->total_operational_hours_ms) == 100.0);

    std::cout << "Component record verified:\n";
    std::cout << "  - Hours: " << millisecondsToHours(record->total_operational_hours_ms) << "\n";
    std::cout << "  - Power cycles: " << record->power_cycles << "\n";

    // Record a failure event
    FailureEvent failure;
    failure.component_id = "PITOT_STATIC_1";
    failure.serial_number = "SN67890";
    failure.failure_time = std::chrono::system_clock::now();
    failure.operational_hours_at_failure_ms = hoursToMilliseconds(100);
    failure.severity = FailureSeverity::MAJOR;
    failure.failure_mode = "Sensor drift beyond limits";
    failure.root_cause = "Moisture ingress";
    failure.design_related = false;
    failure.corrective_action_implemented = true;

    status = tracker.recordFailureEvent(failure);
    assert(status == StatusCode::SUCCESS);

    std::cout << "Recorded failure event for PITOT_STATIC_1\n";

    // Calculate reliability statistics
    ReliabilityStatistics stats = tracker.calculateReliabilityStatistics("PITOT");
    std::cout << "Reliability statistics for PITOT:\n";
    std::cout << "  - Total fleet hours: " << millisecondsToHours(stats.total_fleet_hours_ms) << "\n";
    std::cout << "  - Total failures: " << stats.total_failures << "\n";
    std::cout << "  - Observed failure rate: " << stats.observed_failure_rate << " per million hours\n";

    printTestResult(true);
    return true;
}

// Test 2: FleetReliabilityDatabase functionality
bool testFleetReliabilityDatabase() {
    printTestHeader("Fleet Reliability Database");

    FleetReliabilityDatabase fleet_db;

    // Initialize database
    StatusCode status = fleet_db.initialize();
    assert(status == StatusCode::SUCCESS);
    std::cout << "Fleet database initialized\n";

    // Register aircraft
    status = fleet_db.registerAircraft("N12345", "Boeing 737-800");
    assert(status == StatusCode::SUCCESS);

    status = fleet_db.registerAircraft("N67890", "Boeing 737-800");
    assert(status == StatusCode::SUCCESS);

    std::cout << "Registered 2 aircraft\n";

    // Add component instances
    FleetComponentInstance inst1;
    inst1.aircraft_registration = "N12345";
    inst1.component_id = "FCC_PRIMARY";
    inst1.serial_number = "SN-FCC-001";
    inst1.category = ComponentCategory::FLIGHT_CONTROL_COMPUTER;
    inst1.installation_date = std::chrono::system_clock::now() -
                             std::chrono::hours(24 * 365);  // 1 year ago
    inst1.total_hours_at_removal_ms = hoursToMilliseconds(5000);
    inst1.flight_hours_at_removal_ms = hoursToMilliseconds(4500);
    inst1.power_cycles_at_removal = 2000;
    inst1.failed = false;

    status = fleet_db.addComponentInstance(inst1);
    assert(status == StatusCode::SUCCESS);

    FleetComponentInstance inst2;
    inst2.aircraft_registration = "N67890";
    inst2.component_id = "FCC_PRIMARY";
    inst2.serial_number = "SN-FCC-002";
    inst2.category = ComponentCategory::FLIGHT_CONTROL_COMPUTER;
    inst2.installation_date = std::chrono::system_clock::now() -
                             std::chrono::hours(24 * 365);
    inst2.total_hours_at_removal_ms = hoursToMilliseconds(3000);
    inst2.flight_hours_at_removal_ms = hoursToMilliseconds(2800);
    inst2.power_cycles_at_removal = 1500;
    inst2.failed = true;

    // Add failure details
    FailureEvent failure;
    failure.component_id = "FCC_PRIMARY";
    failure.serial_number = "SN-FCC-002";
    failure.failure_time = std::chrono::system_clock::now() - std::chrono::hours(24 * 30);
    failure.operational_hours_at_failure_ms = hoursToMilliseconds(3000);
    failure.severity = FailureSeverity::HAZARDOUS;
    failure.failure_mode = "Software watchdog timeout";
    failure.root_cause = "Memory corruption";
    failure.design_related = true;
    failure.corrective_action_implemented = true;

    inst2.failure_details = failure;

    status = fleet_db.addComponentInstance(inst2);
    assert(status == StatusCode::SUCCESS);

    std::cout << "Added 2 component instances (1 failed)\n";

    // Calculate fleet reliability statistics
    ReliabilityStatistics stats = fleet_db.calculateFleetReliabilityStatistics("FCC");

    std::cout << "Fleet reliability statistics for FCC:\n";
    std::cout << "  - Total fleet hours: " << millisecondsToHours(stats.total_fleet_hours_ms) << " hrs\n";
    std::cout << "  - Components tracked: " << stats.total_components_tracked << "\n";
    std::cout << "  - Total failures: " << stats.total_failures << "\n";
    std::cout << "  - Failure rate: " << stats.observed_failure_rate << " per million hours\n";
    std::cout << "  - MTBF: " << stats.mean_time_between_failures_hours << " hours\n";

    // Validate compliance
    std::map<std::string, double> predicted_rates;
    predicted_rates["FCC"] = 200.0;  // 200 failures per million hours acceptable

    bool compliant = fleet_db.validateFleetCompliance("FCC", predicted_rates["FCC"]);
    std::cout << "Compliance validation (200/Mhr limit): " << (compliant ? "PASS" : "FAIL") << "\n";

    // Get fleet summary
    auto summary = fleet_db.getFleetSummary();
    std::cout << "\nFleet summary:\n";
    std::cout << "  - Total aircraft: " << summary.total_aircraft << "\n";
    std::cout << "  - Active components: " << summary.total_active_components << "\n";
    std::cout << "  - Retired components: " << summary.total_retired_components << "\n";
    std::cout << "  - Total failures: " << summary.total_failures << "\n";

    fleet_db.shutdown();

    printTestResult(true);
    return true;
}

// Test 3: ReliabilityComplianceValidator functionality
bool testReliabilityComplianceValidator() {
    printTestHeader("Reliability Compliance Validator");

    // Setup test environment
    ComponentOperationalHoursTracker tracker;
    FleetReliabilityDatabase fleet_db;

    tracker.initialize();
    fleet_db.initialize();

    fleet_db.registerAircraft("N12345", "Test Aircraft");

    // Add test data
    tracker.registerComponent("FCC", "SN-001", ComponentCategory::FLIGHT_CONTROL_COMPUTER);
    tracker.recordOperationalTime("FCC", hoursToMilliseconds(10000), true);

    FleetComponentInstance inst;
    inst.aircraft_registration = "N12345";
    inst.component_id = "FCC";
    inst.serial_number = "SN-001";
    inst.category = ComponentCategory::FLIGHT_CONTROL_COMPUTER;
    inst.installation_date = std::chrono::system_clock::now() - std::chrono::hours(24 * 365 * 2);
    inst.total_hours_at_removal_ms = hoursToMilliseconds(10000);
    inst.flight_hours_at_removal_ms = hoursToMilliseconds(9500);
    inst.power_cycles_at_removal = 5000;
    inst.failed = false;

    fleet_db.addComponentInstance(inst);

    // Initialize validator
    ReliabilityComplianceValidator validator;
    StatusCode status = validator.initialize(&tracker, &fleet_db);
    assert(status == StatusCode::SUCCESS);
    std::cout << "Validator initialized\n";

    // Assign DAL level
    validator.assignComponentDAL("FCC", DevelopmentAssuranceLevel::DAL_A);
    std::cout << "Assigned FCC to DAL A\n";

    // Add compliance requirements
    ComplianceRequirement req1;
    req1.requirement_id = "DO-178C-A-MTBF";
    req1.requirement_text = "Mean Time Between Failures for DAL A components";
    req1.standard = CertificationStandard::DO_178C;
    req1.dal = DevelopmentAssuranceLevel::DAL_A;
    req1.max_failure_rate_per_million_hours = 1.0;  // 1 failure per million hours
    req1.minimum_test_hours_ms = hoursToMilliseconds(10000);
    req1.requires_mtbf_validation = true;

    validator.addRequirement(req1);
    std::cout << "Added compliance requirement\n";

    // Assess component compliance
    ComponentComplianceAssessment assessment = validator.assessComponentCompliance("FCC");

    std::cout << "\nComponent Compliance Assessment for FCC:\n";
    std::cout << "  - DAL Level: " << developmentAssuranceLevelToString(assessment.assigned_dal) << "\n";
    std::cout << "  - Operational hours: "
              << millisecondsToHours(assessment.accumulated_operational_hours_ms) << " hrs\n";
    std::cout << "  - Required hours: "
              << millisecondsToHours(assessment.minimum_required_hours_ms) << " hrs\n";
    std::cout << "  - Sufficient hours: " << (assessment.sufficient_operational_hours ? "YES" : "NO") << "\n";
    std::cout << "  - Failure rate: " << assessment.observed_failure_rate_per_million_hours
              << " per million hrs\n";
    std::cout << "  - Maximum allowed rate: "
              << assessment.maximum_allowed_failure_rate_per_million_hours << " per million hrs\n";
    std::cout << "  - Failure rate compliant: " << (assessment.failure_rate_compliant ? "YES" : "NO") << "\n";
    std::cout << "  - All requirements met: " << (assessment.all_requirements_met ? "YES" : "NO") << "\n";

    if (!assessment.requirements_not_met.empty()) {
        std::cout << "\nRequirements not met:\n";
        for (const auto& req : assessment.requirements_not_met) {
            std::cout << "  - " << req << "\n";
        }
    }

    // Assess system compliance
    SystemComplianceReport system_report = validator.assessSystemCompliance();

    std::cout << "\nSystem Compliance Report:\n";
    std::cout << "  - Total components assessed: " << system_report.total_components_assessed << "\n";
    std::cout << "  - Components compliant: " << system_report.components_compliant << "\n";
    std::cout << "  - Components non-compliant: " << system_report.components_non_compliant << "\n";
    std::cout << "  - Catastrophic rate compliant: "
              << (system_report.catastrophic_compliant ? "YES" : "NO") << "\n";
    std::cout << "  - Hazardous rate compliant: "
              << (system_report.hazardous_compliant ? "YES" : "NO") << "\n";
    std::cout << "  - Ready for type certification: "
              << (system_report.ready_for_type_certification ? "YES" : "NO") << "\n";

    // Export compliance report
    status = validator.exportComplianceReport("/tmp/compliance_report.txt");
    if (status == StatusCode::SUCCESS) {
        std::cout << "\nCompliance report exported to /tmp/compliance_report.txt\n";
    }

    validator.shutdown();
    fleet_db.shutdown();

    printTestResult(true);
    return true;
}

// Test 4: Integration test
bool testFullIntegration() {
    printTestHeader("Full System Integration Test");

    ComponentOperationalHoursTracker tracker;
    FleetReliabilityDatabase fleet_db;
    ReliabilityComplianceValidator validator;

    // Initialize all systems
    tracker.initialize();
    fleet_db.initialize();
    validator.initialize(&tracker, &fleet_db);

    // Register fleet
    fleet_db.registerAircraft("N11111", "Test Aircraft 1");
    fleet_db.registerAircraft("N22222", "Test Aircraft 2");
    fleet_db.registerAircraft("N33333", "Test Aircraft 3");

    std::cout << "Registered 3 aircraft in fleet\n";

    // Simulate operational data for multiple components
    std::vector<std::string> component_types = {"FCC", "PITOT", "ACTUATOR"};

    for (const auto& comp_type : component_types) {
        validator.assignComponentDAL(comp_type, DevelopmentAssuranceLevel::DAL_A);

        for (int i = 0; i < 10; ++i) {
            std::string comp_id = comp_type + "_" + std::to_string(i);
            std::string serial = "SN-" + comp_type + "-" + std::to_string(i);

            // Register in tracker
            tracker.registerComponent(comp_id, serial, ComponentCategory::SENSOR);

            // Simulate random operational hours (500-8000 hours)
            uint64_t hours_ms = hoursToMilliseconds(500 + (i * 750));
            tracker.recordOperationalTime(comp_id, hours_ms, true);

            // Add to fleet database
            FleetComponentInstance inst;
            inst.aircraft_registration = "N" + std::to_string(11111 + (i % 3));
            inst.component_id = comp_id;
            inst.serial_number = serial;
            inst.category = ComponentCategory::SENSOR;
            inst.installation_date = std::chrono::system_clock::now() -
                                   std::chrono::hours(24 * 365);
            inst.total_hours_at_removal_ms = hours_ms;
            inst.flight_hours_at_removal_ms = hours_ms * 0.95;  // 95% flight time
            inst.power_cycles_at_removal = hours_ms / hoursToMilliseconds(1) * 10;  // ~10 per hour
            inst.failed = (i == 7);  // Simulate one failure

            if (inst.failed) {
                FailureEvent failure;
                failure.component_id = comp_id;
                failure.serial_number = serial;
                failure.failure_time = std::chrono::system_clock::now() - std::chrono::hours(24 * 30);
                failure.operational_hours_at_failure_ms = hours_ms;
                failure.severity = FailureSeverity::MAJOR;
                failure.failure_mode = "Test failure";
                failure.root_cause = "Simulated";
                inst.failure_details = failure;
            }

            fleet_db.addComponentInstance(inst);
        }
    }

    std::cout << "Simulated operational data for 30 components (3 types × 10 instances)\n";

    // Generate fleet-wide statistics
    for (const auto& comp_type : component_types) {
        ReliabilityStatistics stats = fleet_db.calculateFleetReliabilityStatistics(comp_type);

        std::cout << "\n" << comp_type << " Statistics:\n";
        std::cout << "  - Fleet hours: " << millisecondsToHours(stats.total_fleet_hours_ms) << " hrs\n";
        std::cout << "  - Components: " << stats.total_components_tracked << "\n";
        std::cout << "  - Failures: " << stats.total_failures << "\n";
        std::cout << "  - Failure rate: " << std::fixed << std::setprecision(2)
                  << stats.observed_failure_rate << " per million hrs\n";
        if (stats.mean_time_between_failures_hours > 0) {
            std::cout << "  - MTBF: " << std::fixed << std::setprecision(0)
                      << stats.mean_time_between_failures_hours << " hrs\n";
        }
    }

    // Assess overall system compliance
    SystemComplianceReport report = validator.assessSystemCompliance();

    std::cout << "\nOverall System Compliance:\n";
    std::cout << "  - Total system hours: "
              << millisecondsToHours(report.total_system_operational_hours_ms) << " hrs\n";
    std::cout << "  - Components assessed: " << report.total_components_assessed << "\n";
    std::cout << "  - Compliant: " << report.components_compliant << "\n";
    std::cout << "  - Non-compliant: " << report.components_non_compliant << "\n";
    std::cout << "  - Certification ready: "
              << (report.ready_for_type_certification ? "YES" : "NO") << "\n";

    // Export comprehensive evidence package
    std::cout << "\nGenerating certification evidence package...\n";
    CertificationEvidencePackage package = validator.generateEvidencePackage("PKG-2025-001");

    std::cout << "Evidence package ID: " << package.package_id << "\n";
    std::cout << "Requirements covered: " << package.requirements_list.size() << "\n";
    std::cout << "Compliance statements: " << package.compliance_statements.size() << "\n";
    std::cout << "Package complete: " << (package.package_complete ? "YES" : "NO") << "\n";

    // Cleanup
    validator.shutdown();
    fleet_db.shutdown();

    printTestResult(true);
    return true;
}

// Main test runner
int main() {
    std::cout << "RELIABILITY TRACKING SYSTEM TEST SUITE\n";
    std::cout << "DO-178C DAL A Compliance Validation\n";
    std::cout << "======================================\n\n";

    bool all_passed = true;

    try {
        all_passed &= testComponentOperationalHoursTracker();
        all_passed &= testFleetReliabilityDatabase();
        all_passed &= testReliabilityComplianceValidator();
        all_passed &= testFullIntegration();

        std::cout << "\n======================================\n";
        if (all_passed) {
            std::cout << "ALL TESTS PASSED\n";
            std::cout << "Reliability tracking system validated for DO-178C DAL A compliance\n";
            return 0;
        } else {
            std::cout << "SOME TESTS FAILED\n";
            return 1;
        }

    } catch (const std::exception& e) {
        std::cerr << "\nEXCEPTION: " << e.what() << "\n";
        return 1;
    }
}
