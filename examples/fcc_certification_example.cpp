/**
 * @file fcc_certification_example.cpp
 * @brief Example demonstrating FCC certification compliance validation
 * 
 * This example shows how to use the Flight Control Computer's integrated
 * certification components to validate DO-178C compliance for:
 * - Tracking accuracy (±50ft altitude, ±2° heading)
 * - Loop delay (40ms max)
 * - CPU utilization (70% max)
 * - Fault detection timing (100ms max)
 * - MC/DC code coverage
 */

#include "flight_control_computer.h"
#include "fcc_certification_manager.h"
#include "aircraft_configuration.h"
#include "sensor_data_generator.h"
#include <iostream>
#include <thread>
#include <chrono>
#include <iomanip>

using namespace ap;
using namespace std::chrono;

/**
 * @brief Simulate a flight test scenario
 */
void runFlightTestScenario(FlightControlComputer& fcc) {
    std::cout << "\n=== Starting Flight Test Scenario ===\n";
    
    // Simulate different flight phases
    struct TestPhase {
        FlightPhase phase;
        AutopilotMode mode;
        Feet target_altitude;
        Degrees target_heading;
        duration<double> duration_sec;
        std::string description;
    };
    
    std::vector<TestPhase> test_phases = {
        {FlightPhase::TAXI, AutopilotMode::NONE, 0, 0, 10s, "Taxi"},
        {FlightPhase::TAKEOFF, AutopilotMode::NONE, 0, 90, 30s, "Takeoff"},
        {FlightPhase::CLIMB, AutopilotMode::CLIMB, 10000, 90, 60s, "Climb to 10,000ft"},
        {FlightPhase::CRUISE, AutopilotMode::ALTITUDE_HOLD, 10000, 90, 120s, "Cruise at 10,000ft"},
        {FlightPhase::CRUISE, AutopilotMode::HEADING_HOLD, 10000, 180, 60s, "Turn to heading 180"},
        {FlightPhase::DESCENT, AutopilotMode::DESCENT, 3000, 180, 60s, "Descent to 3,000ft"},
        {FlightPhase::APPROACH, AutopilotMode::APPROACH, 0, 270, 60s, "Approach"},
        {FlightPhase::LANDING, AutopilotMode::NONE, 0, 270, 30s, "Landing"}
    };
    
    // Create sensor data generator
    SensorDataGenerator sensor_gen;
    
    for (const auto& phase : test_phases) {
        std::cout << "\n--- " << phase.description << " ---\n";
        
        // Set flight phase
        fcc.setFlightPhase(phase.phase);
        
        // Set autopilot mode
        fcc.setMode(phase.mode);
        
        // Set targets
        fcc.setTargets(phase.target_altitude, phase.target_heading);
        
        // Run for specified duration
        auto start_time = steady_clock::now();
        while (steady_clock::now() - start_time < phase.duration_sec) {
            // Generate simulated sensor data
            SensorData sensor_data = sensor_gen.generateSensorData(phase.phase);
            
            // Update FCC with sensor data
            fcc.updateSensorData(sensor_data);
            
            // Get control commands
            ControlCommands commands = fcc.getControlCommands();
            
            // Sleep to simulate real-time operation
            std::this_thread::sleep_for(20ms);  // 50Hz update rate
        }
        
        // Print phase statistics
        auto cert_manager = fcc.getCertificationManager();
        if (cert_manager) {
            auto accuracy_metrics = cert_manager->getTrackingAccuracyValidator()->getMetrics();
            auto delay_stats = cert_manager->getLoopDelayValidator()->getStatistics();
            auto cpu_stats = cert_manager->getCpuUtilizationMonitor()->getStatistics();
            
            std::cout << std::fixed << std::setprecision(2);
            std::cout << "  Altitude Error: " << accuracy_metrics.altitude_mean_error << " ft\n";
            std::cout << "  Heading Error: " << accuracy_metrics.heading_mean_error << "°\n";
            std::cout << "  Loop Delay: " << delay_stats.mean_delay << " ms\n";
            std::cout << "  CPU Usage: " << cpu_stats.mean_utilization << "%\n";
        }
    }
    
    std::cout << "\n=== Flight Test Scenario Complete ===\n";
}

/**
 * @brief Simulate fault injection for fault detection timing validation
 */
void runFaultInjectionTest(FlightControlComputer& fcc) {
    std::cout << "\n=== Starting Fault Injection Test ===\n";
    
    auto cert_manager = fcc.getCertificationManager();
    if (!cert_manager) return;
    
    auto fault_tracker = cert_manager->getFaultDetectionTracker();
    
    // Inject various fault types
    struct FaultTest {
        FaultType type;
        Milliseconds detection_delay;
        std::string description;
    };
    
    std::vector<FaultTest> fault_tests = {
        {FaultType::SENSOR_MISMATCH, 50, "Sensor mismatch (50ms)"},
        {FaultType::SENSOR_FAILURE, 75, "Sensor failure (75ms)"},
        {FaultType::CROSS_CHANNEL_MISMATCH, 90, "Cross-channel mismatch (90ms)"},
        {FaultType::TIMING_VIOLATION, 110, "Timing violation (110ms - exceeds limit)"},
        {FaultType::ENVELOPE_EXCEEDANCE, 45, "Envelope exceedance (45ms)"}
    };
    
    for (const auto& test : fault_tests) {
        std::cout << "\nInjecting: " << test.description << "\n";
        uint64_t event_id = fault_tracker->injectSimulatedFault(test.type, test.detection_delay);
        
        // Wait for fault to be detected
        std::this_thread::sleep_for(milliseconds(static_cast<int>(test.detection_delay + 50)));
    }
    
    // Print fault detection statistics
    auto fault_stats = fault_tracker->getStatistics();
    std::cout << "\nFault Detection Results:\n";
    std::cout << "  Mean Detection Time: " << fault_stats.mean_detection_time << " ms\n";
    std::cout << "  Max Detection Time: " << fault_stats.max_detection_time << " ms\n";
    std::cout << "  Compliance Rate: " << fault_stats.compliance_rate * 100 << "%\n";
    
    std::cout << "\n=== Fault Injection Test Complete ===\n";
}

/**
 * @brief Register MC/DC coverage points
 */
void registerMCDCCoveragePoints(FCCMCDCCoverageReporter& mcdc_reporter) {
    // Register example decision points from FCC code
    
    // Example 1: Mode transition logic
    MCDCCoveragePoint mode_transition;
    mode_transition.file_path = "flight_control_computer.cpp";
    mode_transition.line_number = 450;
    mode_transition.function_name = "validateModeTransition";
    mode_transition.decision_expression = "(mode_valid && altitude_ok && speed_ok)";
    mode_transition.conditions = {"mode_valid", "altitude_ok", "speed_ok"};
    mode_transition.num_conditions = 3;
    mode_transition.is_complex_decision = true;
    mcdc_reporter.registerDecision("MODE_TRANSITION_1", mode_transition);
    
    // Example 2: Fault detection logic
    MCDCCoveragePoint fault_detection;
    fault_detection.file_path = "fault_detector.cpp";
    fault_detection.line_number = 120;
    fault_detection.function_name = "detectSensorFault";
    fault_detection.decision_expression = "(sensor_valid && !timeout)";
    fault_detection.conditions = {"sensor_valid", "!timeout"};
    fault_detection.num_conditions = 2;
    fault_detection.is_complex_decision = false;
    mcdc_reporter.registerDecision("FAULT_DETECT_1", fault_detection);
    
    // Record test executions
    // Mode transition tests
    mcdc_reporter.recordTestExecution("MODE_TRANSITION_1", {false, false, false}, false);
    mcdc_reporter.recordTestExecution("MODE_TRANSITION_1", {true, false, false}, false);
    mcdc_reporter.recordTestExecution("MODE_TRANSITION_1", {false, true, false}, false);
    mcdc_reporter.recordTestExecution("MODE_TRANSITION_1", {false, false, true}, false);
    mcdc_reporter.recordTestExecution("MODE_TRANSITION_1", {true, true, true}, true);
    
    // Fault detection tests
    mcdc_reporter.recordTestExecution("FAULT_DETECT_1", {false, true}, false);
    mcdc_reporter.recordTestExecution("FAULT_DETECT_1", {true, false}, false);
    mcdc_reporter.recordTestExecution("FAULT_DETECT_1", {true, true}, true);
}

int main() {
    std::cout << "==============================================\n";
    std::cout << "FCC DO-178C Certification Compliance Example\n";
    std::cout << "==============================================\n";
    
    // Create aircraft configuration
    AircraftConfiguration config;
    config.max_altitude = 45000;
    config.max_speed = 350;
    config.max_bank_angle = 30;
    config.max_pitch_angle = 20;
    
    // Create and initialize FCC
    FlightControlComputer fcc(50.0);  // 50Hz update rate
    fcc.setAircraftConfiguration(config);
    
    if (fcc.initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize FCC\n";
        return 1;
    }
    
    // Start FCC control loop
    if (fcc.start() != StatusCode::OK) {
        std::cerr << "Failed to start FCC\n";
        return 1;
    }
    
    // Get certification manager
    auto cert_manager = fcc.getCertificationManager();
    if (!cert_manager) {
        std::cerr << "Certification manager not available\n";
        return 1;
    }
    
    // Register MC/DC coverage points
    registerMCDCCoveragePoints(*cert_manager->getMCDCReporter());
    
    // Run flight test scenario
    runFlightTestScenario(fcc);
    
    // Run fault injection test
    runFaultInjectionTest(fcc);
    
    // Stop FCC
    fcc.stop();
    
    // Generate certification reports
    std::cout << "\n=== Generating Certification Reports ===\n";
    
    std::string report_dir = "./certification_reports";
    if (cert_manager->generateCertificationReports(report_dir)) {
        std::cout << "Reports generated successfully in: " << report_dir << "\n";
    } else {
        std::cerr << "Failed to generate some reports\n";
    }
    
    // Print certification summary
    std::cout << "\n" << cert_manager->getCertificationReadinessSummary() << "\n";
    
    // Check overall compliance
    auto compliance_status = cert_manager->getOverallComplianceStatus();
    bool all_compliant = true;
    
    std::cout << "\n=== Compliance Status ===\n";
    for (const auto& [req_id, status] : compliance_status) {
        std::cout << std::left << std::setw(25) << req_id << ": " 
                  << (status ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
        if (!status) all_compliant = false;
    }
    
    std::cout << "\n=== Final Result ===\n";
    if (all_compliant) {
        std::cout << "✓ ALL REQUIREMENTS MET - Ready for DO-178C certification\n";
    } else {
        std::cout << "✗ SOME REQUIREMENTS NOT MET - Additional work needed\n";
    }
    
    return all_compliant ? 0 : 1;
}

/**
 * @brief Simple sensor data generator for testing
 */
class SensorDataGenerator {
public:
    SensorData generateSensorData(FlightPhase phase) {
        SensorData data;
        data.timestamp = std::chrono::steady_clock::now();
        
        // Generate data based on flight phase
        switch (phase) {
            case FlightPhase::TAXI:
                data.altitude = 0;
                data.airspeed = 20;
                data.heading = 90;
                data.pitch = 0;
                data.roll = 0;
                break;
                
            case FlightPhase::TAKEOFF:
                data.altitude = 500;
                data.airspeed = 150;
                data.heading = 90;
                data.pitch = 10;
                data.roll = 0;
                break;
                
            case FlightPhase::CLIMB:
                data.altitude = 5000;
                data.airspeed = 250;
                data.heading = 90;
                data.pitch = 5;
                data.roll = 0;
                break;
                
            case FlightPhase::CRUISE:
                data.altitude = 10000;
                data.airspeed = 300;
                data.heading = current_heading_;
                data.pitch = 0;
                data.roll = 0;
                break;
                
            case FlightPhase::DESCENT:
                data.altitude = 6000;
                data.airspeed = 280;
                data.heading = 180;
                data.pitch = -3;
                data.roll = 0;
                break;
                
            case FlightPhase::APPROACH:
                data.altitude = 3000;
                data.airspeed = 180;
                data.heading = 270;
                data.pitch = -2;
                data.roll = 0;
                break;
                
            case FlightPhase::LANDING:
                data.altitude = 50;
                data.airspeed = 140;
                data.heading = 270;
                data.pitch = -1;
                data.roll = 0;
                break;
                
            default:
                break;
        }
        
        // Add some noise
        data.altitude += (rand() % 20 - 10);
        data.heading += (rand() % 4 - 2) * 0.1;
        
        // Set validity flags
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        
        return data;
    }
    
private:
    Degrees current_heading_ = 90;
};