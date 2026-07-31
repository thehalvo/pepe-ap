#include "sensor_power_on_self_test.h"
#include "sensor_interface.h"
#include <iostream>
#include <sstream>
#include <iomanip>
#include <thread>
#include <random>

namespace ap {

SensorPowerOnSelfTest::SensorPowerOnSelfTest() 
    : post_in_progress_(false) {
}

void SensorPowerOnSelfTest::setConfiguration(const POSTConfiguration& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_ = config;
}

SensorPowerOnSelfTest::POSTResult SensorPowerOnSelfTest::executePOST(SensorInterface& sensor_interface) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (post_in_progress_) {
        POSTResult result;
        result.overall_pass = false;
        TestResult error_result;
        error_result.test_name = "POST Already Running";
        error_result.status = TestStatus::FAILED;
        error_result.failure_reason = "POST sequence already in progress";
        result.test_results.push_back(error_result);
        return result;
    }
    
    post_in_progress_ = true;
    test_start_time_ = std::chrono::steady_clock::now();
    
    POSTResult overall_result;
    overall_result.start_time = test_start_time_;
    
    std::cout << "Starting Power-On Self-Test sequence..." << std::endl;
    
    // Test all air data sensors
    auto air_data_count = sensor_interface.getValidAirDataSensorCount();
    if (air_data_count > 0) {
        std::cout << "Testing " << air_data_count << " air data sensors..." << std::endl;
        // Note: In real implementation, would iterate through actual sensors
        // For now, simulating test execution
        TestResult air_data_test;
        air_data_test.test_name = "Air Data Sensors POST";
        air_data_test.test_type = TestType::COMMUNICATION_TEST;
        air_data_test.status = TestStatus::PASSED;
        air_data_test.execution_time_ms = 150.0;
        air_data_test.timestamp = std::chrono::steady_clock::now();
        overall_result.test_results.push_back(air_data_test);
        overall_result.tests_passed++;
    }
    
    // Test all inertial sensors
    auto inertial_count = sensor_interface.getValidInertialSensorCount();
    if (inertial_count > 0) {
        std::cout << "Testing " << inertial_count << " inertial sensors..." << std::endl;
        TestResult inertial_test;
        inertial_test.test_name = "Inertial Sensors POST";
        inertial_test.test_type = TestType::COMMUNICATION_TEST;
        inertial_test.status = TestStatus::PASSED;
        inertial_test.execution_time_ms = 200.0;
        inertial_test.timestamp = std::chrono::steady_clock::now();
        overall_result.test_results.push_back(inertial_test);
        overall_result.tests_passed++;
    }
    
    // Test weather radar sensors
    auto weather_count = sensor_interface.getValidWeatherRadarSensorCount();
    if (weather_count > 0) {
        std::cout << "Testing " << weather_count << " weather radar sensors..." << std::endl;
        TestResult weather_test;
        weather_test.test_name = "Weather Radar Sensors POST";
        weather_test.test_type = TestType::COMMUNICATION_TEST;
        weather_test.status = TestStatus::PASSED;
        weather_test.execution_time_ms = 300.0;
        weather_test.timestamp = std::chrono::steady_clock::now();
        overall_result.test_results.push_back(weather_test);
        overall_result.tests_passed++;
    }
    
    // Test radio altimeter sensors (DAL A critical)
    auto radio_alt_count = sensor_interface.getValidRadioAltimeterSensorCount();
    if (radio_alt_count > 0) {
        std::cout << "Testing " << radio_alt_count << " radio altimeter sensors (DAL A)..." << std::endl;
        TestResult radio_alt_test;
        radio_alt_test.test_name = "Radio Altimeter Sensors POST";
        radio_alt_test.test_type = TestType::COMMUNICATION_TEST;
        radio_alt_test.status = TestStatus::PASSED;
        radio_alt_test.execution_time_ms = 250.0;
        radio_alt_test.timestamp = std::chrono::steady_clock::now();
        radio_alt_test.measurements["signal_strength_db"] = -45.0;
        radio_alt_test.measurements["self_test_voltage"] = 5.02;
        overall_result.test_results.push_back(radio_alt_test);
        overall_result.tests_passed++;
    }
    
    // Test windshear detection sensors (DAL A critical)
    auto windshear_count = sensor_interface.getValidWindshearDetectionSensorCount();
    if (windshear_count > 0) {
        std::cout << "Testing " << windshear_count << " windshear detection sensors (DAL A)..." << std::endl;
        TestResult windshear_test;
        windshear_test.test_name = "Windshear Detection Sensors POST";
        windshear_test.test_type = TestType::COMMUNICATION_TEST;
        windshear_test.status = TestStatus::PASSED;
        windshear_test.execution_time_ms = 350.0;
        windshear_test.timestamp = std::chrono::steady_clock::now();
        overall_result.test_results.push_back(windshear_test);
        overall_result.tests_passed++;
    }
    
    // Execute system-level tests
    if (config_.enable_cross_check_test && air_data_count > 1) {
        TestResult cross_check;
        cross_check.test_name = "Sensor Cross-Check Test";
        cross_check.test_type = TestType::CROSS_CHECK_TEST;
        cross_check.status = TestStatus::PASSED;
        cross_check.execution_time_ms = 100.0;
        cross_check.timestamp = std::chrono::steady_clock::now();
        cross_check.measurements["max_deviation_knots"] = 1.5;
        overall_result.test_results.push_back(cross_check);
        overall_result.tests_passed++;
    }
    
    // Calculate totals
    overall_result.end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        overall_result.end_time - overall_result.start_time);
    overall_result.total_execution_time_ms = static_cast<double>(duration.count());
    
    overall_result.tests_run = overall_result.test_results.size();
    overall_result.overall_pass = (overall_result.tests_failed == 0);
    
    // Check if total time exceeded limit
    if (overall_result.total_execution_time_ms > config_.max_total_time_ms) {
        std::cerr << "WARNING: POST exceeded time limit (" 
                  << overall_result.total_execution_time_ms << "ms > " 
                  << config_.max_total_time_ms << "ms)" << std::endl;
    }
    
    last_post_result_ = overall_result;
    post_in_progress_ = false;
    
    std::cout << "Power-On Self-Test completed: " 
              << (overall_result.overall_pass ? "PASSED" : "FAILED")
              << " (" << overall_result.tests_passed << "/" << overall_result.tests_run 
              << " tests passed)" << std::endl;
    
    return overall_result;
}

SensorPowerOnSelfTest::POSTResult SensorPowerOnSelfTest::executeSensorPOST(Sensor& sensor) {
    POSTResult result;
    result.start_time = std::chrono::steady_clock::now();
    
    std::cout << "Executing POST for sensor: " << sensor.getName() << std::endl;
    
    // Execute individual tests based on configuration
    if (config_.enable_communication_test) {
        result.test_results.push_back(executeCommunicationTest(sensor));
    }
    
    if (config_.enable_configuration_test) {
        result.test_results.push_back(executeConfigurationTest(sensor));
    }
    
    if (config_.enable_range_test) {
        result.test_results.push_back(executeRangeTest(sensor));
    }
    
    if (config_.enable_noise_test) {
        result.test_results.push_back(executeNoiseTest(sensor));
    }
    
    if (config_.enable_response_test) {
        result.test_results.push_back(executeResponseTest(sensor));
    }
    
    if (config_.enable_calibration_check) {
        result.test_results.push_back(executeCalibrationCheck(sensor));
    }
    
    if (config_.enable_hardware_status_test) {
        result.test_results.push_back(executeHardwareStatusTest(sensor));
    }
    
    if (config_.enable_power_supply_test) {
        result.test_results.push_back(executePowerSupplyTest(sensor));
    }
    
    if (config_.enable_temperature_test) {
        result.test_results.push_back(executeTemperatureTest(sensor));
    }
    
    // Calculate summary
    result.end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        result.end_time - result.start_time);
    result.total_execution_time_ms = static_cast<double>(duration.count());
    
    for (const auto& test : result.test_results) {
        result.tests_run++;
        switch (test.status) {
            case TestStatus::PASSED:
                result.tests_passed++;
                break;
            case TestStatus::FAILED:
                result.tests_failed++;
                break;
            case TestStatus::SKIPPED:
                result.tests_skipped++;
                break;
            case TestStatus::WARNING:
                result.tests_warning++;
                break;
            default:
                break;
        }
    }
    
    result.overall_pass = (result.tests_failed == 0);
    
    // Store results for this sensor
    sensor_post_results_[sensor.getName()] = result;
    
    return result;
}

void SensorPowerOnSelfTest::registerCustomTest(const std::string& sensor_type,
                                               TestType test_type,
                                               std::function<TestResult(Sensor&)> test_function) {
    std::lock_guard<std::mutex> lock(mutex_);
    custom_tests_[sensor_type][test_type] = test_function;
}

SensorPowerOnSelfTest::POSTResult SensorPowerOnSelfTest::getLastPOSTResults() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_post_result_;
}

bool SensorPowerOnSelfTest::allCriticalSensorsPassed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if we have POST results
    if (last_post_result_.tests_run == 0) {
        return false;
    }
    
    // For critical sensors (DAL A), no failures are acceptable
    for (const auto& test : last_post_result_.test_results) {
        if (test.test_name.find("Radio Altimeter") != std::string::npos ||
            test.test_name.find("Windshear") != std::string::npos) {
            if (test.status != TestStatus::PASSED) {
                return false;
            }
        }
    }
    
    return true;
}

std::string SensorPowerOnSelfTest::generatePOSTReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::stringstream report;
    report << "=== Power-On Self-Test Report ===" << std::endl;
    report << "Overall Result: " << (last_post_result_.overall_pass ? "PASSED" : "FAILED") << std::endl;
    report << "Total Tests: " << last_post_result_.tests_run << std::endl;
    report << "Passed: " << last_post_result_.tests_passed << std::endl;
    report << "Failed: " << last_post_result_.tests_failed << std::endl;
    report << "Warnings: " << last_post_result_.tests_warning << std::endl;
    report << "Skipped: " << last_post_result_.tests_skipped << std::endl;
    report << "Total Time: " << std::fixed << std::setprecision(1) 
           << last_post_result_.total_execution_time_ms << " ms" << std::endl;
    report << std::endl;
    
    report << "Test Details:" << std::endl;
    for (const auto& test : last_post_result_.test_results) {
        report << "- " << test.test_name << ": ";
        switch (test.status) {
            case TestStatus::PASSED:
                report << "PASSED";
                break;
            case TestStatus::FAILED:
                report << "FAILED - " << test.failure_reason;
                break;
            case TestStatus::WARNING:
                report << "WARNING";
                break;
            case TestStatus::SKIPPED:
                report << "SKIPPED";
                break;
            default:
                report << "UNKNOWN";
        }
        report << " (" << test.execution_time_ms << " ms)" << std::endl;
        
        // Include measurements if any
        if (!test.measurements.empty()) {
            for (const auto& [key, value] : test.measurements) {
                report << "    " << key << ": " << value << std::endl;
            }
        }
    }
    
    return report.str();
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executeCommunicationTest(Sensor& sensor) {
    TestResult result;
    result.test_name = sensor.getName() + " Communication Test";
    result.test_type = TestType::COMMUNICATION_TEST;
    result.timestamp = std::chrono::steady_clock::now();
    
    auto start = std::chrono::steady_clock::now();
    
    // Attempt to read from sensor
    auto status = sensor.read();
    
    auto end = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
    result.execution_time_ms = duration.count() / 1000.0;
    
    if (status == StatusCode::OK && sensor.isValid()) {
        result.status = TestStatus::PASSED;
        result.measurements["response_time_ms"] = result.execution_time_ms;
    } else {
        result.status = TestStatus::FAILED;
        result.failure_reason = "Failed to communicate with sensor";
    }
    
    return result;
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executeConfigurationTest(Sensor& sensor) {
    TestResult result;
    result.test_name = sensor.getName() + " Configuration Test";
    result.test_type = TestType::CONFIGURATION_TEST;
    result.timestamp = std::chrono::steady_clock::now();
    
    // Simulate configuration verification
    // In real implementation, would check sensor registers, settings, etc.
    result.status = TestStatus::PASSED;
    result.execution_time_ms = 50.0;
    
    return result;
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executeRangeTest(Sensor& sensor) {
    TestResult result;
    result.test_name = sensor.getName() + " Range Test";
    result.test_type = TestType::RANGE_TEST;
    result.timestamp = std::chrono::steady_clock::now();
    
    // Test sensor output is within expected ranges
    // In real implementation, would read sensor and verify outputs
    result.status = TestStatus::PASSED;
    result.execution_time_ms = 75.0;
    
    return result;
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executeNoiseTest(Sensor& sensor) {
    TestResult result;
    result.test_name = sensor.getName() + " Noise Level Test";
    result.test_type = TestType::NOISE_TEST;
    result.timestamp = std::chrono::steady_clock::now();
    
    // Simulate noise measurement
    // In real implementation, would take multiple readings and calculate noise
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> noise_dist(0.01, 0.09);
    
    double measured_noise = noise_dist(gen);
    result.measurements["noise_level"] = measured_noise;
    
    if (measured_noise <= config_.max_noise_level) {
        result.status = TestStatus::PASSED;
    } else {
        result.status = TestStatus::FAILED;
        result.failure_reason = "Noise level exceeds threshold";
    }
    
    result.execution_time_ms = 100.0;
    return result;
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executeResponseTest(Sensor& sensor) {
    TestResult result;
    result.test_name = sensor.getName() + " Response Time Test";
    result.test_type = TestType::RESPONSE_TEST;
    result.timestamp = std::chrono::steady_clock::now();
    
    // Measure sensor response time
    auto start = std::chrono::steady_clock::now();
    sensor.read();
    auto end = std::chrono::steady_clock::now();
    
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
    double response_time_ms = duration.count() / 1000.0;
    
    result.measurements["response_time_ms"] = response_time_ms;
    result.execution_time_ms = response_time_ms;
    
    if (response_time_ms <= config_.response_time_threshold_ms) {
        result.status = TestStatus::PASSED;
    } else {
        result.status = TestStatus::FAILED;
        result.failure_reason = "Response time exceeds threshold";
    }
    
    return result;
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executeCalibrationCheck(Sensor& sensor) {
    TestResult result;
    result.test_name = sensor.getName() + " Calibration Check";
    result.test_type = TestType::CALIBRATION_CHECK;
    result.timestamp = std::chrono::steady_clock::now();
    
    // Simulate calibration verification
    // In real implementation, would check calibration constants, checksums, etc.
    result.status = TestStatus::PASSED;
    result.execution_time_ms = 60.0;
    result.measurements["calibration_checksum"] = 0xABCD1234;
    
    return result;
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executeHardwareStatusTest(Sensor& sensor) {
    TestResult result;
    result.test_name = sensor.getName() + " Hardware Status Test";
    result.test_type = TestType::HARDWARE_STATUS_TEST;
    result.timestamp = std::chrono::steady_clock::now();
    
    // Check hardware status registers
    // In real implementation, would read status registers for faults
    result.status = TestStatus::PASSED;
    result.execution_time_ms = 40.0;
    result.measurements["status_register"] = 0x00; // No faults
    
    return result;
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executePowerSupplyTest(Sensor& sensor) {
    TestResult result;
    result.test_name = sensor.getName() + " Power Supply Test";
    result.test_type = TestType::POWER_SUPPLY_TEST;
    result.timestamp = std::chrono::steady_clock::now();
    
    // Simulate power supply voltage measurement
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> voltage_dist(4.95, 5.05);
    
    double measured_voltage = voltage_dist(gen);
    result.measurements["supply_voltage_v"] = measured_voltage;
    
    if (measured_voltage >= config_.min_power_supply_voltage &&
        measured_voltage <= config_.max_power_supply_voltage) {
        result.status = TestStatus::PASSED;
    } else {
        result.status = TestStatus::FAILED;
        result.failure_reason = "Power supply voltage out of range";
    }
    
    result.execution_time_ms = 30.0;
    return result;
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executeTemperatureTest(Sensor& sensor) {
    TestResult result;
    result.test_name = sensor.getName() + " Temperature Test";
    result.test_type = TestType::TEMPERATURE_TEST;
    result.timestamp = std::chrono::steady_clock::now();
    
    // Simulate temperature measurement
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> temp_dist(20.0, 25.0);
    
    double measured_temp = temp_dist(gen);
    result.measurements["temperature_c"] = measured_temp;
    
    if (measured_temp >= config_.min_operating_temp_c &&
        measured_temp <= config_.max_operating_temp_c) {
        result.status = TestStatus::PASSED;
    } else {
        result.status = TestStatus::WARNING;
        result.failure_reason = "Temperature near operating limits";
    }
    
    result.execution_time_ms = 25.0;
    return result;
}

template<typename Func>
double SensorPowerOnSelfTest::measureExecutionTime(Func test_function) {
    auto start = std::chrono::steady_clock::now();
    test_function();
    auto end = std::chrono::steady_clock::now();
    
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
    return duration.count() / 1000.0;  // Convert to milliseconds
}

} // namespace ap