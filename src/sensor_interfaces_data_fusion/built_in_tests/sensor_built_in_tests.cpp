#include "sensor_interface.h"
#include "data_fusion.h"
#include "logger.h"
#include "subsystem_errors.h"
#include "performance_metrics.h"
#include "timing_validation.h"
#include <iostream>
#include <chrono>
#include <cmath>
#include <vector>
#include <map>

namespace ap {

enum class BITTestType {
    POWER_ON_SELF_TEST,
    PERIODIC_CONTINUOUS_TEST,
    INITIATED_MAINTENANCE_TEST,
    SENSOR_VALIDITY_TEST,
    HARDWARE_STATUS_TEST,
    DATA_PATH_INTEGRITY_TEST,
    TIMING_VALIDATION_TEST
};

enum class BITResult {
    PASS,
    FAIL,
    INCONCLUSIVE,
    NOT_EXECUTED
};

struct BITTestResult {
    BITTestType test_type;
    BITResult result;
    std::string error_message;
    std::chrono::steady_clock::time_point execution_time;
    double execution_duration_ms;
    std::string component_name;
    
    BITTestResult(BITTestType type, const std::string& component) 
        : test_type(type), result(BITResult::NOT_EXECUTED), component_name(component) {
        execution_time = std::chrono::steady_clock::now();
        execution_duration_ms = 0.0;
    }
};

class SensorBuiltInTestManager {
public:
    SensorBuiltInTestManager() : continuous_test_enabled_(false) {}
    
    /**
     * @brief Execute power-on self-test (POST) for all sensors
     * @param sensor_interface Reference to sensor interface
     * @return Overall test result
     */
    BITResult executePowerOnSelfTest(SensorInterface& sensor_interface) {
        AP_REQUIREMENT_TRACE("FCC-3.4", "Sensor interface software shall run built-in self-tests at power-up");
        
        auto start_time = std::chrono::steady_clock::now();
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Starting Power-On Self-Test (POST)");
        
        std::vector<BITTestResult> test_results;
        bool overall_pass = true;
        
        // Test 1: Sensor hardware initialization
        BITTestResult init_test(BITTestType::POWER_ON_SELF_TEST, "SensorInitialization");
        auto test_start = std::chrono::steady_clock::now();
        
        StatusCode init_status = sensor_interface.initialize();
        
        auto test_end = std::chrono::steady_clock::now();
        init_test.execution_duration_ms = std::chrono::duration<double, std::milli>(test_end - test_start).count();
        
        if (init_status == StatusCode::OK) {
            init_test.result = BITResult::PASS;
            AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Sensor initialization test: PASS");
        } else {
            init_test.result = BITResult::FAIL;
            init_test.error_message = "Sensor initialization failed";
            overall_pass = false;
            AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, "Sensor initialization test: FAIL");
        }
        test_results.push_back(init_test);
        
        // Test 2: Sensor data validity check
        BITTestResult validity_test = executeSensorValidityTest(sensor_interface);
        test_results.push_back(validity_test);
        if (validity_test.result != BITResult::PASS) {
            overall_pass = false;
        }
        
        // Test 3: Hardware status monitoring
        BITTestResult hardware_test = executeHardwareStatusTest(sensor_interface);
        test_results.push_back(hardware_test);
        if (hardware_test.result != BITResult::PASS) {
            overall_pass = false;
        }
        
        // Test 4: Data path integrity
        BITTestResult data_path_test = executeDataPathIntegrityTest(sensor_interface);
        test_results.push_back(data_path_test);
        if (data_path_test.result != BITResult::PASS) {
            overall_pass = false;
        }
        
        // Test 5: Timing validation for DO-178C requirements
        BITTestResult timing_test = executeTimingValidationTest(sensor_interface);
        test_results.push_back(timing_test);
        if (timing_test.result != BITResult::PASS) {
            overall_pass = false;
        }
        
        // Record test results
        auto total_duration = std::chrono::steady_clock::now() - start_time;
        double total_duration_ms = std::chrono::duration<double, std::milli>(total_duration).count();
        
        AP_RECORD_METRIC(MetricType::TEST_DURATION, total_duration_ms, 
                         MetricUnit::MILLISECONDS, "SensorBIT", "powerOnSelfTest");
        
        // Log summary
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                    "POST completed in " + std::to_string(total_duration_ms) + 
                    " ms. Result: " + (overall_pass ? "PASS" : "FAIL"));
        
        return overall_pass ? BITResult::PASS : BITResult::FAIL;
    }
    
    /**
     * @brief Execute sensor validity test
     * @param sensor_interface Reference to sensor interface
     * @return Test result
     */
    BITTestResult executeSensorValidityTest(SensorInterface& sensor_interface) {
        BITTestResult test_result(BITTestType::SENSOR_VALIDITY_TEST, "SensorValidity");
        auto test_start = std::chrono::steady_clock::now();
        
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Executing sensor validity test");
        
        try {
            // Check sensor counts
            int valid_air_data_count = sensor_interface.getValidAirDataSensorCount();
            int valid_inertial_count = sensor_interface.getValidInertialSensorCount();
            
            AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                        "Valid sensors - Air data: " + std::to_string(valid_air_data_count) + 
                        ", Inertial: " + std::to_string(valid_inertial_count));
            
            // For DAL B requirements, we need at least one of each type
            if (valid_air_data_count == 0) {
                test_result.result = BITResult::FAIL;
                test_result.error_message = "No valid air data sensors detected";
                AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, test_result.error_message);
            } else if (valid_inertial_count == 0) {
                test_result.result = BITResult::FAIL;
                test_result.error_message = "No valid inertial sensors detected";
                AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, test_result.error_message);
            } else {
                // Test actual sensor data
                StatusCode update_status = sensor_interface.update();
                if (update_status == StatusCode::OK) {
                    SensorData data = sensor_interface.getSensorData();
                    
                    // Validate sensor data ranges
                    bool data_valid = validateSensorDataRanges(data);
                    
                    if (data_valid) {
                        test_result.result = BITResult::PASS;
                        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Sensor validity test: PASS");
                    } else {
                        test_result.result = BITResult::FAIL;
                        test_result.error_message = "Sensor data out of valid ranges";
                        AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, test_result.error_message);
                    }
                } else {
                    test_result.result = BITResult::FAIL;
                    test_result.error_message = "Sensor update failed";
                    AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, test_result.error_message);
                }
            }
            
            // Record sensor count metrics
            AP_RECORD_METRIC(MetricType::COUNT, valid_air_data_count, 
                             MetricUnit::COUNT, "SensorBIT", "validAirDataSensors");
            AP_RECORD_METRIC(MetricType::COUNT, valid_inertial_count, 
                             MetricUnit::COUNT, "SensorBIT", "validInertialSensors");
            
        } catch (const std::exception& e) {
            test_result.result = BITResult::FAIL;
            test_result.error_message = "Exception during sensor validity test: " + std::string(e.what());
            AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, test_result.error_message);
        }
        
        auto test_end = std::chrono::steady_clock::now();
        test_result.execution_duration_ms = std::chrono::duration<double, std::milli>(test_end - test_start).count();
        
        return test_result;
    }
    
    /**
     * @brief Execute hardware status monitoring test
     * @param sensor_interface Reference to sensor interface
     * @return Test result
     */
    BITTestResult executeHardwareStatusTest(SensorInterface& sensor_interface) {
        BITTestResult test_result(BITTestType::HARDWARE_STATUS_TEST, "HardwareStatus");
        auto test_start = std::chrono::steady_clock::now();
        
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Executing hardware status test");
        
        try {
            // Test built-in tests of the sensor interface
            bool bit_passed = sensor_interface.runBuiltInTests();
            
            if (bit_passed) {
                test_result.result = BITResult::PASS;
                AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Hardware status test: PASS");
            } else {
                test_result.result = BITResult::FAIL;
                test_result.error_message = "Sensor built-in tests failed";
                AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, test_result.error_message);
            }
            
            // Check time synchronization if enabled
            auto sync_metrics = sensor_interface.getTimeSyncMetrics();
            if (sync_metrics.total_sensors_registered > 0) {
                bool sync_healthy = (sync_metrics.synchronization_errors == 0) && 
                                   (sync_metrics.max_skew_us < 1000); // 1ms max skew
                
                if (!sync_healthy) {
                    test_result.result = BITResult::FAIL;
                    test_result.error_message = "Time synchronization issues detected";
                    AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, test_result.error_message);
                }
                
                // Record sync metrics
                AP_RECORD_METRIC(MetricType::COUNT, sync_metrics.synchronization_errors, 
                                 MetricUnit::COUNT, "SensorBIT", "syncErrors");
                AP_RECORD_METRIC(MetricType::LATENCY, sync_metrics.max_skew_us / 1000.0, 
                                 MetricUnit::MILLISECONDS, "SensorBIT", "maxTimeSkew");
            }
            
            // Check enhanced performance metrics for certification compliance
            auto perf_metrics = sensor_interface.getPerformanceMetrics();
            
            if (!perf_metrics.timing_compliance) {
                test_result.result = BITResult::FAIL;
                test_result.error_message = "Timing compliance requirements not met";
                AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, test_result.error_message);
            }
            
            if (!perf_metrics.accuracy_compliance) {
                test_result.result = BITResult::FAIL;
                test_result.error_message = "Accuracy compliance requirements not met";
                AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, test_result.error_message);
            }
            
            // Check DAL A redundancy if enabled
            bool dal_a_compliance = sensor_interface.checkDALARedundancyCompliance();
            if (!dal_a_compliance) {
                AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, "DAL A redundancy requirements not met");
            }
            
            // Check for sensor faults
            uint32_t fault_status = sensor_interface.getSensorFaultStatus();
            if (fault_status != 0) {
                test_result.error_message += " Sensor faults detected: 0x" + std::to_string(fault_status);
                AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, "Sensor fault status: 0x" + std::to_string(fault_status));
            }
            
            // Record enhanced performance metrics
            AP_RECORD_METRIC(MetricType::FREQUENCY, perf_metrics.current_update_rate_hz, 
                             MetricUnit::HERTZ, "SensorBIT", "currentUpdateRate");
            AP_RECORD_METRIC(MetricType::LATENCY, perf_metrics.max_pipeline_latency_ms, 
                             MetricUnit::MILLISECONDS, "SensorBIT", "maxPipelineLatency");
            AP_RECORD_METRIC(MetricType::COUNT, perf_metrics.fault_detections, 
                             MetricUnit::COUNT, "SensorBIT", "faultDetections");
            AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, perf_metrics.timing_compliance ? 1.0 : 0.0, 
                             MetricUnit::BOOLEAN, "SensorBIT", "timingCompliance");
            AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, perf_metrics.accuracy_compliance ? 1.0 : 0.0, 
                             MetricUnit::BOOLEAN, "SensorBIT", "accuracyCompliance");
            
        } catch (const std::exception& e) {
            test_result.result = BITResult::FAIL;
            test_result.error_message = "Exception during hardware status test: " + std::string(e.what());
            AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, test_result.error_message);
        }
        
        auto test_end = std::chrono::steady_clock::now();
        test_result.execution_duration_ms = std::chrono::duration<double, std::milli>(test_end - test_start).count();
        
        return test_result;
    }
    
    /**
     * @brief Execute data path integrity test
     * @param sensor_interface Reference to sensor interface
     * @return Test result
     */
    BITTestResult executeDataPathIntegrityTest(SensorInterface& sensor_interface) {
        BITTestResult test_result(BITTestType::DATA_PATH_INTEGRITY_TEST, "DataPathIntegrity");
        auto test_start = std::chrono::steady_clock::now();
        
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Executing data path integrity test");
        
        try {
            // Multiple sensor readings to verify consistency
            std::vector<SensorData> readings;
            const int NUM_READINGS = 5;
            
            for (int i = 0; i < NUM_READINGS; ++i) {
                StatusCode status = sensor_interface.update();
                if (status != StatusCode::OK) {
                    test_result.result = BITResult::FAIL;
                    test_result.error_message = "Sensor update failed during integrity test";
                    AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, test_result.error_message);
                    return test_result;
                }
                
                readings.push_back(sensor_interface.getSensorData());
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            
            // Check for data consistency and reasonable variance
            bool consistency_passed = checkDataConsistency(readings);
            
            if (consistency_passed) {
                test_result.result = BITResult::PASS;
                AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Data path integrity test: PASS");
            } else {
                test_result.result = BITResult::FAIL;
                test_result.error_message = "Data consistency check failed";
                AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, test_result.error_message);
            }
            
        } catch (const std::exception& e) {
            test_result.result = BITResult::FAIL;
            test_result.error_message = "Exception during data path integrity test: " + std::string(e.what());
            AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, test_result.error_message);
        }
        
        auto test_end = std::chrono::steady_clock::now();
        test_result.execution_duration_ms = std::chrono::duration<double, std::milli>(test_end - test_start).count();
        
        return test_result;
    }
    
    /**
     * @brief Execute timing validation test for DO-178C compliance
     * @param sensor_interface Reference to sensor interface
     * @return Test result
     */
    BITTestResult executeTimingValidationTest(SensorInterface& sensor_interface) {
        BITTestResult test_result(BITTestType::TIMING_VALIDATION_TEST, "TimingValidation");
        auto test_start = std::chrono::steady_clock::now();
        
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Executing timing validation test");
        
        try {
            // Test sensor update timing requirements (≤ 50ms per Section 3.2)
            const int NUM_TIMING_TESTS = 10;
            std::vector<double> update_times;
            
            for (int i = 0; i < NUM_TIMING_TESTS; ++i) {
                auto update_start = std::chrono::steady_clock::now();
                StatusCode status = sensor_interface.update();
                auto update_end = std::chrono::steady_clock::now();
                
                if (status != StatusCode::OK) {
                    test_result.result = BITResult::FAIL;
                    test_result.error_message = "Sensor update failed during timing test";
                    AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, test_result.error_message);
                    return test_result;
                }
                
                double update_time_ms = std::chrono::duration<double, std::milli>(update_end - update_start).count();
                update_times.push_back(update_time_ms);
                
                // Small delay between tests
                std::this_thread::sleep_for(std::chrono::milliseconds(25));
            }
            
            // Analyze timing results
            double max_time = *std::max_element(update_times.begin(), update_times.end());
            double avg_time = std::accumulate(update_times.begin(), update_times.end(), 0.0) / update_times.size();
            
            const double TIMING_REQUIREMENT_MS = 50.0; // 50ms requirement per Section 3.2
            
            if (max_time <= TIMING_REQUIREMENT_MS) {
                test_result.result = BITResult::PASS;
                AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                            "Timing validation test: PASS (max: " + std::to_string(max_time) + 
                            " ms, avg: " + std::to_string(avg_time) + " ms)");
            } else {
                test_result.result = BITResult::FAIL;
                test_result.error_message = "Timing requirement exceeded: " + std::to_string(max_time) + 
                                           " ms > " + std::to_string(TIMING_REQUIREMENT_MS) + " ms";
                AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, test_result.error_message);
            }
            
            // Record timing metrics
            AP_RECORD_METRIC(MetricType::LATENCY, max_time, 
                             MetricUnit::MILLISECONDS, "SensorBIT", "maxUpdateTime");
            AP_RECORD_METRIC(MetricType::LATENCY, avg_time, 
                             MetricUnit::MILLISECONDS, "SensorBIT", "avgUpdateTime");
            
        } catch (const std::exception& e) {
            test_result.result = BITResult::FAIL;
            test_result.error_message = "Exception during timing validation test: " + std::string(e.what());
            AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, test_result.error_message);
        }
        
        auto test_end = std::chrono::steady_clock::now();
        test_result.execution_duration_ms = std::chrono::duration<double, std::milli>(test_end - test_start).count();
        
        return test_result;
    }
    
    /**
     * @brief Enable/disable continuous built-in testing
     * @param enable True to enable, false to disable
     */
    void enableContinuousTesting(bool enable) {
        continuous_test_enabled_ = enable;
        if (enable) {
            AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Continuous BIT enabled");
        } else {
            AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Continuous BIT disabled");
        }
    }
    
private:
    bool continuous_test_enabled_;
    
    /**
     * @brief Validate sensor data ranges
     * @param data Sensor data to validate
     * @return True if all data is within valid ranges
     */
    bool validateSensorDataRanges(const SensorData& data) {
        // Check validity flags
        if (!data.airspeed_valid || !data.altitude_valid || !data.attitude_valid || 
            !data.aoa_valid || !data.rates_valid) {
            return false;
        }
        
        // Check airspeed range (40-500 knots for commercial aircraft)
        if (data.state.airspeed < 40.0 || data.state.airspeed > 500.0) {
            AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, 
                           "Airspeed out of range: " + std::to_string(data.state.airspeed) + " knots");
            return false;
        }
        
        // Check altitude range (0-50000 feet)
        if (data.state.altitude < 0.0 || data.state.altitude > 50000.0) {
            AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, 
                           "Altitude out of range: " + std::to_string(data.state.altitude) + " feet");
            return false;
        }
        
        // Check attitude ranges
        if (std::abs(data.state.attitude.pitch) > 60.0 || std::abs(data.state.attitude.roll) > 90.0) {
            AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, 
                           "Attitude out of range: pitch=" + std::to_string(data.state.attitude.pitch) + 
                           "°, roll=" + std::to_string(data.state.attitude.roll) + "°");
            return false;
        }
        
        // Check angle of attack range (-20 to +30 degrees)
        if (data.state.angle_of_attack < -20.0 || data.state.angle_of_attack > 30.0) {
            AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, 
                           "AoA out of range: " + std::to_string(data.state.angle_of_attack) + "°");
            return false;
        }
        
        // Check angular rates (-50 to +50 deg/s)
        if (std::abs(data.state.pitch_rate) > 50.0 || std::abs(data.state.roll_rate) > 50.0 || 
            std::abs(data.state.yaw_rate) > 50.0) {
            AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, 
                           "Angular rates out of range: p=" + std::to_string(data.state.pitch_rate) + 
                           "°/s, q=" + std::to_string(data.state.roll_rate) + 
                           "°/s, r=" + std::to_string(data.state.yaw_rate) + "°/s");
            return false;
        }
        
        // Check accelerations (-3 to +6 g)
        if (data.state.nx < -3.0 || data.state.nx > 6.0 || 
            data.state.ny < -3.0 || data.state.ny > 3.0 || 
            data.state.nz < -3.0 || data.state.nz > 6.0) {
            AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, 
                           "Accelerations out of range: nx=" + std::to_string(data.state.nx) + 
                           "g, ny=" + std::to_string(data.state.ny) + 
                           "g, nz=" + std::to_string(data.state.nz) + "g");
            return false;
        }
        
        return true;
    }
    
    /**
     * @brief Check data consistency across multiple readings
     * @param readings Vector of sensor readings
     * @return True if data is consistent
     */
    bool checkDataConsistency(const std::vector<SensorData>& readings) {
        if (readings.size() < 2) {
            return false;
        }
        
        // Check for frozen data (all readings identical)
        bool all_identical = true;
        for (size_t i = 1; i < readings.size(); ++i) {
            if (std::abs(readings[i].state.airspeed - readings[0].state.airspeed) > 0.1 ||
                std::abs(readings[i].state.altitude - readings[0].state.altitude) > 0.1 ||
                std::abs(readings[i].state.attitude.pitch - readings[0].state.attitude.pitch) > 0.01) {
                all_identical = false;
                break;
            }
        }
        
        if (all_identical) {
            AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, "Sensor data appears frozen");
            return false;
        }
        
        // Check for reasonable variance (not too much noise)
        double airspeed_variance = calculateVariance(readings, 
            [](const SensorData& d) { return d.state.airspeed; });
        double altitude_variance = calculateVariance(readings, 
            [](const SensorData& d) { return d.state.altitude; });
        
        // Variance thresholds (adjust based on expected sensor noise)
        const double MAX_AIRSPEED_VARIANCE = 25.0; // 5 knots standard deviation
        const double MAX_ALTITUDE_VARIANCE = 100.0; // 10 feet standard deviation
        
        if (airspeed_variance > MAX_AIRSPEED_VARIANCE) {
            AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, 
                           "Airspeed variance too high: " + std::to_string(airspeed_variance));
            return false;
        }
        
        if (altitude_variance > MAX_ALTITUDE_VARIANCE) {
            AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, 
                           "Altitude variance too high: " + std::to_string(altitude_variance));
            return false;
        }
        
        return true;
    }
    
    /**
     * @brief Calculate variance of a parameter across readings
     * @param readings Vector of sensor readings
     * @param extractor Function to extract the parameter
     * @return Variance value
     */
    template<typename Extractor>
    double calculateVariance(const std::vector<SensorData>& readings, Extractor extractor) {
        if (readings.empty()) return 0.0;
        
        // Calculate mean
        double sum = 0.0;
        for (const auto& reading : readings) {
            sum += extractor(reading);
        }
        double mean = sum / readings.size();
        
        // Calculate variance
        double variance_sum = 0.0;
        for (const auto& reading : readings) {
            double diff = extractor(reading) - mean;
            variance_sum += diff * diff;
        }
        
        return variance_sum / readings.size();
    }
};

/**
 * @brief Run comprehensive built-in tests on sensors and data fusion
 * @param sensor_interface Reference to the sensor interface
 * @param data_fusion Reference to the data fusion manager
 * @return true if all tests pass, false otherwise
 */
bool runSensorAndDataFusionTests(SensorInterface& sensor_interface, const DataFusionManager& data_fusion) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Run formal built-in tests for sensor data validity and hardware status");
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Starting comprehensive sensor and data fusion BIT");
    
    SensorBuiltInTestManager bit_manager;
    
    // Execute power-on self-test
    BITResult post_result = bit_manager.executePowerOnSelfTest(sensor_interface);
    
    bool all_tests_passed = (post_result == BITResult::PASS);
    
    // Additional data fusion tests
    if (all_tests_passed) {
        // Check if data fusion is valid
        bool data_fusion_valid = data_fusion.isValid();
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                    "Data fusion valid: " + std::string(data_fusion_valid ? "YES" : "NO"));
        
        if (!data_fusion_valid) {
            AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, "Data fusion not valid");
            all_tests_passed = false;
        }
        
        // Check filter counts
        int valid_filter_count = data_fusion.getValidFilterCount();
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                    "Valid filters: " + std::to_string(valid_filter_count));
        
        if (valid_filter_count == 0) {
            AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, "No valid data fusion filters");
            all_tests_passed = false;
        }
        
        // Record data fusion metrics
        AP_RECORD_METRIC(MetricType::COUNT, valid_filter_count, 
                         MetricUnit::COUNT, "DataFusionBIT", "validFilters");
        AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, data_fusion_valid ? 1.0 : 0.0, 
                         MetricUnit::BOOLEAN, "DataFusionBIT", "dataFusionValid");
    }
    
    // Record overall BIT result
    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, all_tests_passed ? 1.0 : 0.0, 
                     MetricUnit::BOOLEAN, "SensorBIT", "overallBITResult");
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                "Comprehensive sensor and data fusion BIT completed. Result: " + 
                std::string(all_tests_passed ? "PASS" : "FAIL"));
    
    return all_tests_passed;
}

/**
 * @brief Create global BIT manager instance
 * @return Reference to BIT manager
 */
SensorBuiltInTestManager& getSensorBITManager() {
    static SensorBuiltInTestManager instance;
    return instance;
}

} // namespace ap