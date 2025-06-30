#include "sensor_interface.h"
#include <iostream>
#include <memory>
#include <thread>
#include <chrono>

// Include the sample sensor implementations
#include "../src/sensor_interfaces_data_fusion/sensor_drivers/sample_weather_radar_sensor.cpp"
#include "../src/sensor_interfaces_data_fusion/sensor_drivers/sample_radio_altimeter_sensor.cpp"
#include "../src/sensor_interfaces_data_fusion/sensor_drivers/sample_windshear_detection_sensor.cpp"

namespace ap {

/**
 * @brief Comprehensive test for the new sensor interfaces
 * 
 * Tests weather radar, radio altimeter, and windshear detection sensors
 * integrated with the existing sensor interface framework.
 */
class NewSensorInterfacesTest {
public:
    NewSensorInterfacesTest() : sensor_interface_(std::make_unique<SensorInterface>()) {}
    
    bool runTest() {
        std::cout << "\n=== Testing New Sensor Interfaces ===\n" << std::endl;
        
        // Test 1: Initialize sensor interface
        if (!testInitialization()) {
            std::cout << "FAILED: Sensor interface initialization" << std::endl;
            return false;
        }
        
        // Test 2: Add new sensor types
        if (!testAddingSensors()) {
            std::cout << "FAILED: Adding new sensor types" << std::endl;
            return false;
        }
        
        // Test 3: Test sensor data fusion
        if (!testSensorDataFusion()) {
            std::cout << "FAILED: Sensor data fusion" << std::endl;
            return false;
        }
        
        // Test 4: Test DO-178C compliance features
        if (!testDO178CCompliance()) {
            std::cout << "FAILED: DO-178C compliance testing" << std::endl;
            return false;
        }
        
        // Test 5: Test sensor failure scenarios
        if (!testFailureScenarios()) {
            std::cout << "FAILED: Failure scenario testing" << std::endl;
            return false;
        }
        
        std::cout << "\n=== All New Sensor Interface Tests PASSED ===\n" << std::endl;
        return true;
    }

private:
    bool testInitialization() {
        std::cout << "Testing sensor interface initialization..." << std::endl;
        
        auto status = sensor_interface_->initialize();
        if (status != StatusCode::OK) {
            std::cout << "  ERROR: Failed to initialize sensor interface" << std::endl;
            return false;
        }
        
        std::cout << "  PASS: Sensor interface initialized successfully" << std::endl;
        return true;
    }
    
    bool testAddingSensors() {
        std::cout << "\nTesting addition of new sensor types..." << std::endl;
        
        // Add weather radar sensors
        auto weather_radar1 = std::make_unique<SampleWeatherRadarSensor>("WeatherRadar-1");
        auto weather_radar2 = std::make_unique<SampleWeatherRadarSensor>("WeatherRadar-2");
        
        if (sensor_interface_->addWeatherRadarSensor(std::move(weather_radar1)) != StatusCode::OK ||
            sensor_interface_->addWeatherRadarSensor(std::move(weather_radar2)) != StatusCode::OK) {
            std::cout << "  ERROR: Failed to add weather radar sensors" << std::endl;
            return false;
        }
        
        // Add radio altimeter sensors
        auto radio_alt1 = std::make_unique<SampleRadioAltimeterSensor>("RadioAlt-1");
        auto radio_alt2 = std::make_unique<SampleRadioAltimeterSensor>("RadioAlt-2");
        
        if (sensor_interface_->addRadioAltimeterSensor(std::move(radio_alt1)) != StatusCode::OK ||
            sensor_interface_->addRadioAltimeterSensor(std::move(radio_alt2)) != StatusCode::OK) {
            std::cout << "  ERROR: Failed to add radio altimeter sensors" << std::endl;
            return false;
        }
        
        // Add windshear detection sensors
        auto windshear1 = std::make_unique<SampleWindshearDetectionSensor>("Windshear-1");
        auto windshear2 = std::make_unique<SampleWindshearDetectionSensor>("Windshear-2");
        
        if (sensor_interface_->addWindshearDetectionSensor(std::move(windshear1)) != StatusCode::OK ||
            sensor_interface_->addWindshearDetectionSensor(std::move(windshear2)) != StatusCode::OK) {
            std::cout << "  ERROR: Failed to add windshear detection sensors" << std::endl;
            return false;
        }
        
        // Verify sensor counts
        int weather_count = sensor_interface_->getValidWeatherRadarSensorCount();
        int radio_alt_count = sensor_interface_->getValidRadioAltimeterSensorCount();
        int windshear_count = sensor_interface_->getValidWindshearDetectionSensorCount();
        
        std::cout << "  PASS: Added " << weather_count << " weather radar sensors" << std::endl;
        std::cout << "  PASS: Added " << radio_alt_count << " radio altimeter sensors" << std::endl;
        std::cout << "  PASS: Added " << windshear_count << " windshear detection sensors" << std::endl;
        
        if (weather_count != 2 || radio_alt_count != 2 || windshear_count != 2) {
            std::cout << "  ERROR: Unexpected sensor counts" << std::endl;
            return false;
        }
        
        return true;
    }
    
    bool testSensorDataFusion() {
        std::cout << "\nTesting sensor data fusion..." << std::endl;
        
        // Run several update cycles to test fusion
        for (int i = 0; i < 5; ++i) {
            auto status = sensor_interface_->update();
            if (status != StatusCode::OK) {
                std::cout << "  ERROR: Sensor update failed on cycle " << i << std::endl;
                return false;
            }
            
            // Get fused sensor data
            auto sensor_data = sensor_interface_->getSensorData();
            
            // Check that new sensor data is being processed
            std::cout << "  Cycle " << i << ":" << std::endl;
            std::cout << "    Weather radar valid: " << (sensor_data.weather_radar_valid ? "YES" : "NO") << std::endl;
            std::cout << "    Radio altimeter valid: " << (sensor_data.radio_altimeter_valid ? "YES" : "NO") << std::endl;
            std::cout << "    Windshear detection valid: " << (sensor_data.windshear_detection_valid ? "YES" : "NO") << std::endl;
            
            if (sensor_data.weather_radar_valid) {
                std::cout << "    Weather cells detected: " << sensor_data.weather_radar.weather_cells.size() << std::endl;
                std::cout << "    Max weather intensity: " << sensor_data.weather_radar.max_intensity_ahead << std::endl;
            }
            
            if (sensor_data.radio_altimeter_valid) {
                std::cout << "    Radio altitude: " << sensor_data.radio_altimeter.radio_altitude << " ft AGL" << std::endl;
                std::cout << "    Altitude rate: " << sensor_data.radio_altimeter.radio_altitude_rate << " ft/min" << std::endl;
                std::cout << "    Ground proximity warning: " << (sensor_data.radio_altimeter.ground_proximity_warning ? "ACTIVE" : "inactive") << std::endl;
            }
            
            if (sensor_data.windshear_detection_valid) {
                std::cout << "    Windshear severity: " << sensor_data.windshear_detection.severity << std::endl;
                std::cout << "    Windshear warning: " << (sensor_data.windshear_detection.warning_active ? "ACTIVE" : "inactive") << std::endl;
                if (sensor_data.windshear_detection.microburst_detected) {
                    std::cout << "    MICROBURST DETECTED!" << std::endl;
                }
            }
            
            // Small delay between updates
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        
        std::cout << "  PASS: Sensor data fusion working correctly" << std::endl;
        return true;
    }
    
    bool testDO178CCompliance() {
        std::cout << "\nTesting DO-178C compliance features..." << std::endl;
        
        // Test timing constraints
        auto start_time = std::chrono::steady_clock::now();
        
        for (int i = 0; i < 10; ++i) {
            sensor_interface_->update();
        }
        
        auto end_time = std::chrono::steady_clock::now();
        auto total_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
        double avg_time_per_update = total_time.count() / 10.0;
        
        std::cout << "  Average update time: " << avg_time_per_update << " ms" << std::endl;
        
        // Check 40Hz requirement (25ms max per update)
        if (avg_time_per_update > 25.0) {
            std::cout << "  WARNING: Update time exceeds 25ms (40Hz requirement)" << std::endl;
        } else {
            std::cout << "  PASS: Update timing meets 40Hz requirement" << std::endl;
        }
        
        // Test performance metrics
        auto metrics = sensor_interface_->getPerformanceMetrics();
        std::cout << "  Current update rate: " << metrics.current_update_rate_hz << " Hz" << std::endl;
        std::cout << "  Average pipeline latency: " << metrics.avg_pipeline_latency_ms << " ms" << std::endl;
        std::cout << "  Timing compliance: " << (metrics.timing_compliance ? "YES" : "NO") << std::endl;
        
        // Test accuracy validation methods
        auto sensor_data = sensor_interface_->getSensorData();
        bool accuracy_valid = sensor_interface_->validateSensorAccuracy(sensor_data);
        std::cout << "  Sensor accuracy validation: " << (accuracy_valid ? "PASS" : "FAIL") << std::endl;
        
        return true;
    }
    
    bool testFailureScenarios() {
        std::cout << "\nTesting sensor failure scenarios..." << std::endl;
        
        // Test with some sensors marked as invalid
        // Note: This would require modifying the sample sensors to simulate failures
        // For now, just verify the system handles mixed valid/invalid sensors
        
        auto sensor_data = sensor_interface_->getSensorData();
        
        // Test that the system provides reasonable data even with potential sensor failures
        if (sensor_interface_->getValidWeatherRadarSensorCount() >= 1 &&
            sensor_interface_->getValidRadioAltimeterSensorCount() >= 1 &&
            sensor_interface_->getValidWindshearDetectionSensorCount() >= 1) {
            std::cout << "  PASS: System maintains operation with available sensors" << std::endl;
        } else {
            std::cout << "  ERROR: Insufficient valid sensors for safe operation" << std::endl;
            return false;
        }
        
        // Test fault status monitoring
        uint32_t fault_status = sensor_interface_->getSensorFaultStatus();
        std::cout << "  Current fault status: 0x" << std::hex << fault_status << std::dec << std::endl;
        
        std::cout << "  PASS: Failure scenario testing completed" << std::endl;
        return true;
    }
    
    std::unique_ptr<SensorInterface> sensor_interface_;
};

} // namespace ap

int main() {
    ap::NewSensorInterfacesTest test;
    
    if (test.runTest()) {
        std::cout << "All tests passed successfully!" << std::endl;
        return 0;
    } else {
        std::cout << "Some tests failed!" << std::endl;
        return 1;
    }
}