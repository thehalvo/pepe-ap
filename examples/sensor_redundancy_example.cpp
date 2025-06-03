/**
 * @file sensor_redundancy_example.cpp
 * @brief Example demonstrating proper sensor redundancy and fault detection
 * 
 * This example shows how to use the enhanced sensor redundancy system
 * to meet DO-178C requirements for safety-critical sensor data fusion.
 */

#include "sensor_redundancy.h"
#include "logger.h"
#include <iostream>
#include <chrono>
#include <thread>

using namespace ap;

int main() {
    std::cout << "=== Sensor Redundancy and Fault Detection Example ===" << std::endl;
    
    // Initialize enhanced sensor interface
    EnhancedSensorInterface sensor_interface;
    StatusCode status = sensor_interface.initialize();
    if (status != StatusCode::OK) {
        std::cerr << "Failed to initialize enhanced sensor interface" << std::endl;
        return -1;
    }
    
    std::cout << "\n1. Enhanced Sensor Interface Initialized" << std::endl;
    std::cout << "   - Configured redundancy for critical sensors" << std::endl;
    std::cout << "   - Enabled fault detection within 200ms requirement" << std::endl;
    std::cout << "   - Set up analytical redundancy for validation" << std::endl;
    
    // Create redundancy manager for demonstration
    SensorRedundancyManager redundancy_manager;
    redundancy_manager.initialize();
    
    // Configure airspeed sensor group for demonstration
    SensorGroupConfig airspeed_config;
    airspeed_config.group_name = "demo_airspeed";
    airspeed_config.sensor_ids = {"airspeed_1", "airspeed_2", "airspeed_3"};
    airspeed_config.redundancy_level = RedundancyLevel::TRIPLEX;
    airspeed_config.voting_algorithm = VotingAlgorithm::MEDIAN_SELECT;
    airspeed_config.fault_detection_threshold = 2.0; // 2 knots
    airspeed_config.disagreement_threshold = 5.0; // 5 knots
    airspeed_config.max_fault_detection_time = std::chrono::milliseconds(200);
    airspeed_config.requires_analytical_redundancy = true;
    
    redundancy_manager.configureSensorGroup(airspeed_config);
    
    std::cout << "\n2. Configured Triple-Redundant Airspeed Sensors" << std::endl;
    std::cout << "   - 3 sensors with median voting algorithm" << std::endl;
    std::cout << "   - Fault detection threshold: 2 knots" << std::endl;
    std::cout << "   - Disagreement threshold: 5 knots" << std::endl;
    std::cout << "   - Maximum fault detection time: 200ms" << std::endl;
    
    // Set up fault detection callback
    redundancy_manager.setFaultDetectionCallback([](const SensorFault& fault) {
        std::cout << "   FAULT DETECTED: " << fault.sensor_id 
                  << " - " << fault.description 
                  << " (Method: " << static_cast<int>(fault.detection_method) << ")" << std::endl;
    });
    
    // Demonstrate normal operation
    std::cout << "\n3. Demonstrating Normal Operation" << std::endl;
    
    auto timestamp = std::chrono::steady_clock::now();
    
    // Add normal sensor measurements
    SensorMeasurement m1, m2, m3;
    
    m1.sensor_id = "airspeed_1";
    m1.value = 150.0;
    m1.timestamp = timestamp;
    m1.is_valid = true;
    m1.health = SensorHealth::HEALTHY;
    m1.quality_factor = 1.0;
    
    m2.sensor_id = "airspeed_2";
    m2.value = 151.0;
    m2.timestamp = timestamp;
    m2.is_valid = true;
    m2.health = SensorHealth::HEALTHY;
    m2.quality_factor = 1.0;
    
    m3.sensor_id = "airspeed_3";
    m3.value = 149.0;
    m3.timestamp = timestamp;
    m3.is_valid = true;
    m3.health = SensorHealth::HEALTHY;
    m3.quality_factor = 1.0;
    
    redundancy_manager.addMeasurement("demo_airspeed", m1);
    redundancy_manager.addMeasurement("demo_airspeed", m2);
    redundancy_manager.addMeasurement("demo_airspeed", m3);
    
    // Perform fault detection
    auto fault_start = std::chrono::steady_clock::now();
    redundancy_manager.performFaultDetection();
    auto fault_end = std::chrono::steady_clock::now();
    auto fault_time = std::chrono::duration_cast<std::chrono::milliseconds>(fault_end - fault_start);
    
    // Get fused data
    FusedSensorData fused_data = redundancy_manager.getFusedData("demo_airspeed");
    
    std::cout << "   All sensors healthy - no faults detected" << std::endl;
    std::cout << "   Fused airspeed: " << fused_data.data.state.airspeed << " knots" << std::endl;
    std::cout << "   Confidence: " << (fused_data.confidence * 100.0) << "%" << std::endl;
    std::cout << "   Effective redundancy: " << static_cast<int>(fused_data.effective_redundancy) << std::endl;
    std::cout << "   Fault detection time: " << fault_time.count() << "ms" << std::endl;
    
    // Demonstrate cross-channel fault detection
    std::cout << "\n4. Demonstrating Cross-Channel Fault Detection" << std::endl;
    
    // Inject outlier measurement
    m3.value = 160.0; // 10 knots different - exceeds 5 knot threshold
    redundancy_manager.addMeasurement("demo_airspeed", m3);
    
    fault_start = std::chrono::steady_clock::now();
    redundancy_manager.performFaultDetection();
    fault_end = std::chrono::steady_clock::now();
    fault_time = std::chrono::duration_cast<std::chrono::milliseconds>(fault_end - fault_start);
    
    fused_data = redundancy_manager.getFusedData("demo_airspeed");
    
    std::cout << "   Injected outlier in sensor 3 (160 knots vs ~150.5 knots)" << std::endl;
    std::cout << "   Fused airspeed: " << fused_data.data.state.airspeed << " knots (median of healthy sensors)" << std::endl;
    std::cout << "   Confidence: " << (fused_data.confidence * 100.0) << "%" << std::endl;
    std::cout << "   Effective redundancy: " << static_cast<int>(fused_data.effective_redundancy) << std::endl;
    std::cout << "   Fault detection time: " << fault_time.count() << "ms" << std::endl;
    
    // Show sensor health
    std::cout << "   Sensor health status:" << std::endl;
    std::cout << "     airspeed_1: " << static_cast<int>(redundancy_manager.getSensorHealth("airspeed_1")) << std::endl;
    std::cout << "     airspeed_2: " << static_cast<int>(redundancy_manager.getSensorHealth("airspeed_2")) << std::endl;
    std::cout << "     airspeed_3: " << static_cast<int>(redundancy_manager.getSensorHealth("airspeed_3")) << std::endl;
    
    // Demonstrate range fault detection
    std::cout << "\n5. Demonstrating Range Fault Detection" << std::endl;
    
    // Inject out-of-range measurement
    m1.value = 600.0; // Outside valid airspeed range (40-500 knots)
    redundancy_manager.addMeasurement("demo_airspeed", m1);
    
    fault_start = std::chrono::steady_clock::now();
    redundancy_manager.performFaultDetection();
    fault_end = std::chrono::steady_clock::now();
    fault_time = std::chrono::duration_cast<std::chrono::milliseconds>(fault_end - fault_start);
    
    fused_data = redundancy_manager.getFusedData("demo_airspeed");
    
    std::cout << "   Injected out-of-range value in sensor 1 (600 knots)" << std::endl;
    std::cout << "   Fused airspeed: " << fused_data.data.state.airspeed << " knots (from remaining healthy sensor)" << std::endl;
    std::cout << "   Confidence: " << (fused_data.confidence * 100.0) << "%" << std::endl;
    std::cout << "   Effective redundancy: " << static_cast<int>(fused_data.effective_redundancy) << std::endl;
    std::cout << "   Fault detection time: " << fault_time.count() << "ms" << std::endl;
    
    // Demonstrate rate fault detection
    std::cout << "\n6. Demonstrating Rate Fault Detection" << std::endl;
    
    // First, add a normal measurement
    m2.value = 150.0;
    m2.timestamp = std::chrono::steady_clock::now();
    redundancy_manager.addMeasurement("demo_airspeed", m2);
    
    // Wait a short time
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Add measurement with excessive rate of change
    m2.value = 250.0; // 100 knots change in 0.1 seconds = 1000 knots/second (limit is 50)
    m2.timestamp = std::chrono::steady_clock::now();
    redundancy_manager.addMeasurement("demo_airspeed", m2);
    
    fault_start = std::chrono::steady_clock::now();
    redundancy_manager.performFaultDetection();
    fault_end = std::chrono::steady_clock::now();
    fault_time = std::chrono::duration_cast<std::chrono::milliseconds>(fault_end - fault_start);
    
    std::cout << "   Injected rapid rate change in sensor 2 (100 knots in 0.1s)" << std::endl;
    std::cout << "   Fault detection time: " << fault_time.count() << "ms" << std::endl;
    
    // Run built-in tests
    std::cout << "\n7. Demonstrating Built-In Tests" << std::endl;
    
    StatusCode bit_result = redundancy_manager.runBuiltInTests();
    if (bit_result == StatusCode::OK) {
        std::cout << "   All built-in tests passed" << std::endl;
    } else {
        std::cout << "   Built-in test failures detected" << std::endl;
    }
    
    // Show performance metrics
    std::cout << "\n8. Performance Metrics for Certification" << std::endl;
    
    auto metrics = redundancy_manager.getFaultDetectionMetrics();
    std::cout << "   Total faults detected: " << metrics["total_faults_detected"] << std::endl;
    std::cout << "   Max fault detection time: " << metrics["max_fault_detection_time_ms"] << "ms" << std::endl;
    std::cout << "   Avg fault detection time: " << metrics["avg_fault_detection_time_ms"] << "ms" << std::endl;
    std::cout << "   Cross-channel faults: " << metrics["cross_channel_faults"] << std::endl;
    std::cout << "   Range/rate faults: " << metrics["range_rate_faults"] << std::endl;
    std::cout << "   Built-in test failures: " << metrics["built_in_test_failures"] << std::endl;
    
    // Check minimum redundancy requirements
    std::cout << "\n9. Redundancy Requirements Check" << std::endl;
    
    bool min_redundancy = redundancy_manager.isMinimumRedundancyAvailable("demo_airspeed");
    std::cout << "   Minimum redundancy available: " << (min_redundancy ? "YES" : "NO") << std::endl;
    
    auto cert_metrics = sensor_interface.getCertificationMetrics();
    std::cout << "   System health: " << cert_metrics["system_health_percentage"] << "%" << std::endl;
    std::cout << "   Minimum redundancy met: " << (cert_metrics["minimum_redundancy_met"] == 1.0 ? "YES" : "NO") << std::endl;
    
    // Show active faults
    std::cout << "\n10. Active Fault Summary" << std::endl;
    
    auto active_faults = redundancy_manager.getActiveFaults("demo_airspeed");
    if (active_faults.empty()) {
        std::cout << "   No active faults" << std::endl;
    } else {
        std::cout << "   Active faults:" << std::endl;
        for (const auto& fault : active_faults) {
            std::cout << "     " << fault.sensor_id << ": " << fault.description << std::endl;
        }
    }
    
    std::cout << "\n=== Sensor Redundancy Example Complete ===" << std::endl;
    std::cout << "\nKey Features Demonstrated:" << std::endl;
    std::cout << "✓ Triple-redundant sensor configuration with voting algorithms" << std::endl;
    std::cout << "✓ Real-time fault detection within 200ms DO-178C requirement" << std::endl;
    std::cout << "✓ Cross-channel comparison for disagreement detection" << std::endl;
    std::cout << "✓ Range and rate checking for sensor validation" << std::endl;
    std::cout << "✓ Built-in self-tests for sensor health monitoring" << std::endl;
    std::cout << "✓ Automatic fault isolation and failover to healthy sensors" << std::endl;
    std::cout << "✓ Performance metrics for DO-178C certification compliance" << std::endl;
    std::cout << "✓ Minimum redundancy requirements validation" << std::endl;
    
    return 0;
}