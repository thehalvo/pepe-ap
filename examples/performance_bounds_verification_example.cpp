/**
 * @file performance_bounds_verification_example.cpp
 * @brief Example demonstrating performance bounds verification for autopilot systems
 * 
 * This example shows how to use the performance bounds verification framework
 * to monitor and validate timing requirements according to DO-178C standards.
 */

#include "performance_bounds_verification.h"
#include "performance_metrics.h"
#include "logger.h"
#include <chrono>
#include <iostream>
#include <random>
#include <thread>

using namespace ap;

// Simulate flight control computer execution with varying performance
class SimulatedFlightControlComputer {
public:
    void simulateControlLoop() {
        // Simulate FCC control loop execution
        auto start_time = std::chrono::high_resolution_clock::now();
        
        // Record start of control loop
        AP_RECORD_FCC_CONTROL_LOOP_TIME(0.0); // Will be updated at end
        
        // Simulate control law computations
        simulateControlLawExecution();
        
        // Simulate sensor processing
        simulateSensorProcessing();
        
        // Simulate actuator command generation
        simulateActuatorCommands();
        
        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
        double execution_time_ms = duration.count();
        
        // Record actual execution time
        AP_RECORD_FCC_CONTROL_LOOP_TIME(execution_time_ms);
        
        // Simulate tracking accuracy measurements
        simulateTrackingAccuracy();
        
        // Simulate CPU utilization (random between 50-80%)
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_real_distribution<> cpu_dist(50.0, 80.0);
        double cpu_utilization = cpu_dist(gen);
        
        auto* fcc_monitor = dynamic_cast<FCCBoundsMonitor*>(
            PerformanceBoundsVerificationManager::getInstance()
            .getSubsystemMonitor("FlightControlComputer"));
        if (fcc_monitor) {
            fcc_monitor->recordCPUUtilization(cpu_utilization);
        }
    }
    
    void simulateControlLawExecution() {
        // Simulate variable execution time (normally 5-15ms, occasionally longer)
        std::random_device rd;
        std::mt19937 gen(rd());
        std::normal_distribution<> exec_dist(10.0, 3.0);
        
        double execution_time = std::max(5.0, exec_dist(gen));
        
        // Occasionally simulate performance degradation
        std::uniform_real_distribution<> fault_dist(0.0, 1.0);
        if (fault_dist(gen) < 0.05) { // 5% chance of degradation
            execution_time *= 2.0; // Double execution time
            std::cout << "Simulating performance degradation in control law execution" << std::endl;
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(execution_time)));
    }
    
    void simulateSensorProcessing() {
        // Simulate sensor-to-actuator latency (normally 20-35ms, occasionally higher)
        std::random_device rd;
        std::mt19937 gen(rd());
        std::normal_distribution<> latency_dist(25.0, 5.0);
        
        double latency = std::max(15.0, latency_dist(gen));
        
        // Occasionally simulate sensor delays
        std::uniform_real_distribution<> fault_dist(0.0, 1.0);
        if (fault_dist(gen) < 0.03) { // 3% chance of sensor delay
            latency += 20.0; // Add 20ms delay
            std::cout << "Simulating sensor processing delay" << std::endl;
        }
        
        auto* fcc_monitor = dynamic_cast<FCCBoundsMonitor*>(
            PerformanceBoundsVerificationManager::getInstance()
            .getSubsystemMonitor("FlightControlComputer"));
        if (fcc_monitor) {
            fcc_monitor->recordSensorToActuatorLatency(latency);
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(latency / 5))); // Partial delay
    }
    
    void simulateActuatorCommands() {
        // Minimal processing time for actuator commands
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    
    void simulateTrackingAccuracy() {
        std::random_device rd;
        std::mt19937 gen(rd());
        
        // Altitude tracking error (normally ±10-30 ft, occasionally exceeds ±50 ft)
        std::normal_distribution<> alt_dist(0.0, 15.0);
        double altitude_error = std::abs(alt_dist(gen));
        
        // Heading tracking error (normally ±0.5-1.5°, occasionally exceeds ±2°)
        std::normal_distribution<> hdg_dist(0.0, 0.8);
        double heading_error = std::abs(hdg_dist(gen));
        
        // Occasionally simulate tracking accuracy degradation
        std::uniform_real_distribution<> fault_dist(0.0, 1.0);
        if (fault_dist(gen) < 0.02) { // 2% chance of tracking degradation
            altitude_error *= 3.0;
            heading_error *= 3.0;
            std::cout << "Simulating tracking accuracy degradation" << std::endl;
        }
        
        auto* fcc_monitor = dynamic_cast<FCCBoundsMonitor*>(
            PerformanceBoundsVerificationManager::getInstance()
            .getSubsystemMonitor("FlightControlComputer"));
        if (fcc_monitor) {
            fcc_monitor->recordTrackingAccuracy("altitude", altitude_error);
            fcc_monitor->recordTrackingAccuracy("heading", heading_error);
        }
    }
};

// Simulate flight envelope protection with timing constraints
class SimulatedFlightEnvelopeProtection {
public:
    void simulateEnvelopeCheck() {
        // Simulate FEP intervention detection and response
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_real_distribution<> intervention_dist(0.0, 1.0);
        
        // 10% chance of envelope intervention needed
        if (intervention_dist(gen) < 0.1) {
            auto start_time = std::chrono::high_resolution_clock::now();
            
            // Simulate envelope limit detection and intervention
            simulateInterventionLogic();
            
            auto end_time = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
            double intervention_time_ms = duration.count();
            
            AP_RECORD_FEP_INTERVENTION_TIME(intervention_time_ms);
            
            std::cout << "FEP intervention triggered, response time: " 
                      << intervention_time_ms << "ms" << std::endl;
        }
        
        // Simulate AoA accuracy monitoring
        simulateAoAAccuracy();
    }
    
private:
    void simulateInterventionLogic() {
        // Simulate variable intervention time (normally 100-180ms, occasionally longer)
        std::random_device rd;
        std::mt19937 gen(rd());
        std::normal_distribution<> intervention_dist(140.0, 30.0);
        
        double intervention_time = std::max(80.0, intervention_dist(gen));
        
        // Occasionally simulate delayed intervention
        std::uniform_real_distribution<> fault_dist(0.0, 1.0);
        if (fault_dist(gen) < 0.05) { // 5% chance of delayed intervention
            intervention_time += 100.0; // Add 100ms delay
            std::cout << "Simulating delayed FEP intervention" << std::endl;
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(intervention_time)));
    }
    
    void simulateAoAAccuracy() {
        std::random_device rd;
        std::mt19937 gen(rd());
        std::normal_distribution<> aoa_dist(0.0, 0.2);
        
        double aoa_error = std::abs(aoa_dist(gen));
        
        auto* fep_monitor = dynamic_cast<FEPBoundsMonitor*>(
            PerformanceBoundsVerificationManager::getInstance()
            .getSubsystemMonitor("FlightEnvelopeProtection"));
        if (fep_monitor) {
            fep_monitor->recordAoAAccuracy(aoa_error);
        }
    }
};

// Simulate sensor interface with timing constraints
class SimulatedSensorInterface {
public:
    void simulateSensorProcessing() {
        // Simulate sensor data pipeline
        simulateSensorReads();
        simulateDataFusion();
        simulateFaultDetection();
    }
    
private:
    void simulateSensorReads() {
        // Simulate various sensor update rates
        std::random_device rd;
        std::mt19937 gen(rd());
        
        // Most sensors should run at 50Hz, occasionally degraded to 40Hz or lower
        std::normal_distribution<> rate_dist(50.0, 5.0);
        double update_rate = std::max(30.0, rate_dist(gen));
        
        auto* sensor_monitor = dynamic_cast<SensorInterfaceBoundsMonitor*>(
            PerformanceBoundsVerificationManager::getInstance()
            .getSubsystemMonitor("SensorInterface"));
        if (sensor_monitor) {
            sensor_monitor->recordSensorUpdateRate("airspeed", update_rate);
            sensor_monitor->recordSensorUpdateRate("altitude", update_rate);
            sensor_monitor->recordSensorUpdateRate("attitude", update_rate + 10.0); // Higher rate
        }
    }
    
    void simulateDataFusion() {
        // Simulate pipeline latency (normally 30-45ms, occasionally higher)
        std::random_device rd;
        std::mt19937 gen(rd());
        std::normal_distribution<> latency_dist(37.5, 7.5);
        
        double pipeline_latency = std::max(25.0, latency_dist(gen));
        
        // Occasionally simulate pipeline delays
        std::uniform_real_distribution<> fault_dist(0.0, 1.0);
        if (fault_dist(gen) < 0.04) { // 4% chance of pipeline delay
            pipeline_latency += 25.0; // Add 25ms delay
            std::cout << "Simulating sensor pipeline delay" << std::endl;
        }
        
        AP_RECORD_SENSOR_PIPELINE_LATENCY(pipeline_latency);
        
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(pipeline_latency / 10)));
    }
    
    void simulateFaultDetection() {
        // Simulate fault detection timing (normally 100-180ms, occasionally longer)
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_real_distribution<> fault_check_dist(0.0, 1.0);
        
        // 5% chance of fault detection activity
        if (fault_check_dist(gen) < 0.05) {
            std::normal_distribution<> detection_dist(140.0, 30.0);
            double detection_time = std::max(80.0, detection_dist(gen));
            
            auto* sensor_monitor = dynamic_cast<SensorInterfaceBoundsMonitor*>(
                PerformanceBoundsVerificationManager::getInstance()
                .getSubsystemMonitor("SensorInterface"));
            if (sensor_monitor) {
                sensor_monitor->recordFaultDetectionTime(detection_time);
            }
            
            std::cout << "Sensor fault detected, detection time: " 
                      << detection_time << "ms" << std::endl;
        }
    }
};

// Simulate stall protection system
class SimulatedStallProtection {
public:
    void simulateStallMonitoring() {
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_real_distribution<> stall_dist(0.0, 1.0);
        
        // 3% chance of stall warning activation
        if (stall_dist(gen) < 0.03) {
            simulateStickShaker();
        }
        
        // 1% chance of stick pusher activation
        if (stall_dist(gen) < 0.01) {
            simulateStickPusher();
        }
        
        // Always monitor speed margins
        simulateSpeedMargins();
    }
    
private:
    void simulateStickShaker() {
        // Simulate stick shaker activation (normally 200-400ms)
        std::random_device rd;
        std::mt19937 gen(rd());
        std::normal_distribution<> shaker_dist(300.0, 100.0);
        
        double activation_time = std::max(150.0, shaker_dist(gen));
        
        auto* stall_monitor = dynamic_cast<StallProtectionBoundsMonitor*>(
            PerformanceBoundsVerificationManager::getInstance()
            .getSubsystemMonitor("StallProtection"));
        if (stall_monitor) {
            stall_monitor->recordShakerActivationTime(activation_time);
        }
        
        std::cout << "Stick shaker activated, activation time: " 
                  << activation_time << "ms" << std::endl;
    }
    
    void simulateStickPusher() {
        // Simulate stick pusher activation (normally 500-900ms, should be < 1000ms)
        std::random_device rd;
        std::mt19937 gen(rd());
        std::normal_distribution<> pusher_dist(700.0, 150.0);
        
        double activation_time = std::max(400.0, pusher_dist(gen));
        
        // Occasionally simulate delayed pusher activation
        std::uniform_real_distribution<> fault_dist(0.0, 1.0);
        if (fault_dist(gen) < 0.1) { // 10% chance of delay
            activation_time += 400.0; // Add significant delay
            std::cout << "Simulating delayed stick pusher activation" << std::endl;
        }
        
        AP_RECORD_STALL_PUSHER_TIME(activation_time);
        
        std::cout << "Stick pusher activated, activation time: " 
                  << activation_time << "ms" << std::endl;
    }
    
    void simulateSpeedMargins() {
        // Simulate speed margin monitoring (should be ≥5 knots)
        std::random_device rd;
        std::mt19937 gen(rd());
        std::normal_distribution<> margin_dist(8.0, 3.0);
        
        double speed_margin = std::max(2.0, margin_dist(gen));
        
        auto* stall_monitor = dynamic_cast<StallProtectionBoundsMonitor*>(
            PerformanceBoundsVerificationManager::getInstance()
            .getSubsystemMonitor("StallProtection"));
        if (stall_monitor) {
            stall_monitor->recordSpeedMargin(speed_margin);
        }
    }
};

void demonstratePerformanceBoundsVerification() {
    std::cout << "\n=== Performance Bounds Verification Example ===" << std::endl;
    std::cout << "Simulating autopilot system with timing constraints validation" << std::endl;
    
    // Initialize the performance bounds verification manager
    auto& bounds_manager = PerformanceBoundsVerificationManager::getInstance();
    StatusCode status = bounds_manager.initialize();
    
    if (status != StatusCode::OK) {
        std::cerr << "Failed to initialize performance bounds verification manager" << std::endl;
        return;
    }
    
    // Enable real-time monitoring
    bounds_manager.enableRealTimeMonitoring(true);
    
    // Set up violation callback
    bounds_manager.setViolationCallback([](const BoundsViolation& violation) {
        std::cout << "*** BOUNDS VIOLATION DETECTED: " << violation.toString() << std::endl;
    });
    
    // Create simulated subsystems
    SimulatedFlightControlComputer fcc;
    SimulatedFlightEnvelopeProtection fep;
    SimulatedSensorInterface sensor_interface;
    SimulatedStallProtection stall_protection;
    
    std::cout << "\nRunning simulation for 10 seconds..." << std::endl;
    
    // Run simulation for 10 seconds
    auto start_time = std::chrono::steady_clock::now();
    auto end_time = start_time + std::chrono::seconds(10);
    
    int cycle_count = 0;
    while (std::chrono::steady_clock::now() < end_time) {
        cycle_count++;
        
        // FCC runs at 50Hz (every 20ms)
        fcc.simulateControlLoop();
        
        // FEP runs at 5Hz (every 200ms)
        if (cycle_count % 10 == 0) {
            fep.simulateEnvelopeCheck();
        }
        
        // Sensor interface runs at 50Hz
        sensor_interface.simulateSensorProcessing();
        
        // Stall protection runs at 10Hz (every 100ms)
        if (cycle_count % 5 == 0) {
            stall_protection.simulateStallMonitoring();
        }
        
        // Perform system-wide bounds check every 100 cycles
        if (cycle_count % 100 == 0) {
            std::cout << "Performing system-wide bounds check..." << std::endl;
            bounds_manager.performSystemWideCheck();
            
            // Print current system stats
            auto stats = bounds_manager.getSystemStats();
            std::cout << "System stats - Measurements: " << stats.total_measurements 
                      << ", Violations: " << stats.total_violations 
                      << ", Availability: " << std::fixed << std::setprecision(2) 
                      << stats.system_availability_percent << "%" << std::endl;
        }
        
        // Simulate fault condition every 2 seconds
        if (cycle_count % 500 == 250) { // Halfway through each 2-second period
            std::cout << "\n=== Simulating system fault condition ===" << std::endl;
            bounds_manager.setSystemFaultMode(true);
        } else if (cycle_count % 500 == 0) {
            std::cout << "\n=== Recovering from fault condition ===" << std::endl;
            bounds_manager.setSystemFaultMode(false);
        }
        
        // Sleep for 20ms (50Hz rate)
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    std::cout << "\nSimulation completed. Generating reports..." << std::endl;
    
    // Generate comprehensive compliance report
    bounds_manager.generateBoundsComplianceReport("performance_bounds_compliance_report.txt");
    
    // Get final system statistics
    auto final_stats = bounds_manager.getSystemStats();
    
    std::cout << "\n=== Final System Performance Statistics ===" << std::endl;
    std::cout << "Total Measurements: " << final_stats.total_measurements << std::endl;
    std::cout << "Total Violations: " << final_stats.total_violations << std::endl;
    std::cout << "Critical Violations: " << final_stats.critical_violations << std::endl;
    std::cout << "System Availability: " << std::fixed << std::setprecision(2) 
              << final_stats.system_availability_percent << "%" << std::endl;
    std::cout << "Mean Time Between Violations: " << std::fixed << std::setprecision(1) 
              << final_stats.mean_time_between_violations << " ms" << std::endl;
    
    std::cout << "\nViolations by Subsystem:" << std::endl;
    for (const auto& [subsystem, count] : final_stats.violations_by_subsystem) {
        std::cout << "  " << subsystem << ": " << count << std::endl;
    }
    
    std::cout << "\nViolations by Severity:" << std::endl;
    for (const auto& [severity, count] : final_stats.violations_by_severity) {
        std::cout << "  ";
        switch (severity) {
            case ViolationSeverity::MINOR: std::cout << "MINOR"; break;
            case ViolationSeverity::MAJOR: std::cout << "MAJOR"; break;
            case ViolationSeverity::CRITICAL: std::cout << "CRITICAL"; break;
            case ViolationSeverity::CATASTROPHIC: std::cout << "CATASTROPHIC"; break;
        }
        std::cout << ": " << count << std::endl;
    }
    
    // Demonstrate DO-178C compliance validation
    std::cout << "\n=== DO-178C Compliance Validation ===" << std::endl;
    auto all_violations = bounds_manager.getAllViolations();
    
    std::vector<std::string> subsystems = {
        "FlightControlComputer", "FlightEnvelopeProtection", 
        "SensorInterface", "StallProtection", "AutopilotFlightDirector"
    };
    
    for (const auto& subsystem : subsystems) {
        bool compliant = BoundsValidationUtilities::validateDO178CCompliance(subsystem, all_violations);
        std::cout << subsystem << ": " << (compliant ? "COMPLIANT" : "NON-COMPLIANT") << std::endl;
    }
    
    std::cout << "\nReports generated:" << std::endl;
    std::cout << "- performance_bounds_compliance_report.txt" << std::endl;
    std::cout << "\nExample completed successfully!" << std::endl;
}

int main() {
    try {
        // Initialize logging
        Logger::initialize(LogLevel::INFO);
        
        // Initialize performance metrics manager
        PerformanceMetricsManager::getInstance().initialize();
        
        // Run the demonstration
        demonstratePerformanceBoundsVerification();
        
    } catch (const std::exception& e) {
        std::cerr << "Exception: " << e.what() << std::endl;
        return 1;
    }
    
    return 0;
}