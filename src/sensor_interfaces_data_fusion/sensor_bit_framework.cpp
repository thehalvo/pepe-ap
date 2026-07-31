#include "sensor_bit_framework.h"
#include "logger.h"
#include "subsystem_errors.h"
#include "performance_metrics.h"
#include "timing_validation.h"
#include <algorithm>
#include <numeric>
#include <sstream>
#include <iomanip>

namespace ap {

SensorBITFramework::SensorBITFramework()
    : cbit_active_(false),
      stop_requested_(false),
      framework_start_time_(std::chrono::steady_clock::now()) {
    
    // Initialize coverage metrics
    coverage_metrics_["post_coverage"] = 0.0;
    coverage_metrics_["cbit_coverage"] = 0.0;
    coverage_metrics_["ibit_coverage"] = 0.0;
    coverage_metrics_["mbit_coverage"] = 0.0;
    coverage_metrics_["fault_detection_rate"] = 0.0;
    coverage_metrics_["fault_isolation_rate"] = 0.0;
}

SensorBITFramework::~SensorBITFramework() {
    stopContinuousBIT();
}

StatusCode SensorBITFramework::initialize(std::shared_ptr<SensorInterface> sensor_interface) {
    AP_REQUIREMENT_TRACE("SENSORS-3.3", "Sensor interface software shall run built-in self-tests");
    AP_REQUIREMENT_TRACE("SENSORS-3.3.1", "Built-in self-tests shall detect input data discrepancies within 100 ms");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!sensor_interface) {
        AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, "Invalid sensor interface provided to BIT framework");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    sensor_interface_ = sensor_interface;
    
    // Initialize periodic BIT component
    periodic_bit_ = std::make_shared<SensorPeriodicBIT>();
    StatusCode status = periodic_bit_->initialize(sensor_interface_);
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, "Failed to initialize periodic BIT component");
        return status;
    }
    
    // Configure default BIT tests for standard sensor types
    configureDefaultBITTests();
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Sensor BIT framework initialized successfully");
    return StatusCode::OK;
}

StatusCode SensorBITFramework::configureSensorBIT(const BITConfiguration& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (config.sensor_type.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    bit_configurations_[config.sensor_type] = config;
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                "Configured BIT for sensor type: " + config.sensor_type +
                " with " + std::to_string(config.post_tests.size()) + " POST tests, " +
                std::to_string(config.cbit_tests.size()) + " CBIT tests");
    
    return StatusCode::OK;
}

StatusCode SensorBITFramework::executePowerOnSelfTest(std::chrono::milliseconds timeout_ms) {
    AP_REQUIREMENT_TRACE("SENSORS-3.3.3", "Power-on self-tests shall verify sensor hardware and software integrity");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto start_time = std::chrono::steady_clock::now();
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Starting Power-On Self-Test (POST) for all sensors");
    
    bool overall_pass = true;
    std::vector<std::string> failed_sensors;
    
    // Execute POST for each configured sensor type
    for (const auto& [sensor_type, config] : bit_configurations_) {
        if (!config.critical_sensor && config.post_tests.empty()) {
            continue; // Skip non-critical sensors without POST
        }
        
        auto& bit_status = sensor_bit_status_[sensor_type];
        bit_status.sensor_id = sensor_type;
        bit_status.post_passed = true;
        
        // Execute each POST test
        for (BITTestType test_type : config.post_tests) {
            auto test_result = executeBITTest(sensor_type, test_type);
            test_result.category = BITCategory::POWER_ON_SELF_TEST;
            
            bit_status.latest_results[test_type] = test_result;
            
            if (!test_result.passed) {
                bit_status.post_passed = false;
                overall_pass = false;
                failed_sensors.push_back(sensor_type);
                
                if (config.critical_sensor) {
                    AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE,
                               "Critical sensor " + sensor_type + " failed POST: " +
                               test_result.failure_mode);
                }
            }
            
            // Check timeout
            auto elapsed = std::chrono::steady_clock::now() - start_time;
            if (elapsed > timeout_ms) {
                AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, "POST timeout exceeded");
                return StatusCode::ERROR_TIMEOUT;
            }
        }
        
        bit_status.last_test_time = std::chrono::steady_clock::now();
        updateSensorHealthScore(sensor_type);
    }
    
    // Update coverage metrics
    updateCoverageMetrics();
    
    auto total_duration = std::chrono::steady_clock::now() - start_time;
    double duration_ms = std::chrono::duration<double, std::milli>(total_duration).count();
    
    AP_RECORD_METRIC(MetricType::EXECUTION_TIME, duration_ms, 
                     MetricUnit::MILLISECONDS, "BIT", "postDuration");
    
    if (overall_pass) {
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
                   "POST completed successfully in " + std::to_string(duration_ms) + " ms");
        return StatusCode::OK;
    } else {
        AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE,
                    "POST failed for sensors: " + 
                    std::accumulate(failed_sensors.begin(), failed_sensors.end(), std::string(),
                                   [](const std::string& a, const std::string& b) {
                                       return a.empty() ? b : a + ", " + b;
                                   }));
        return StatusCode::ERROR_BIT_FAILURE;
    }
}

StatusCode SensorBITFramework::startContinuousBIT() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (cbit_active_) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE, "Continuous BIT already active");
        return StatusCode::OK;
    }
    
    cbit_active_ = true;
    stop_requested_ = false;
    
    // Start CBIT thread
    cbit_thread_ = std::make_unique<std::thread>(&SensorBITFramework::continuousBITThread, this);
    
    // Start periodic BIT component
    StatusCode status = periodic_bit_->startPeriodicTesting();
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, "Failed to start periodic BIT testing");
        cbit_active_ = false;
        return status;
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Continuous BIT started successfully");
    return StatusCode::OK;
}

void SensorBITFramework::stopContinuousBIT() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        
        if (!cbit_active_) {
            return;
        }
        
        stop_requested_ = true;
        cbit_active_ = false;
    }
    
    // Stop periodic BIT
    if (periodic_bit_) {
        periodic_bit_->stopPeriodicTesting();
    }
    
    // Join CBIT thread
    if (cbit_thread_ && cbit_thread_->joinable()) {
        cbit_thread_->join();
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Continuous BIT stopped");
}

std::vector<SensorBITFramework::BITTestResult> 
SensorBITFramework::executeInitiatedBIT(const std::string& sensor_id) {
    AP_REQUIREMENT_TRACE("SENSORS-3.3.4", "Initiated BIT shall provide on-demand sensor validation");
    
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<BITTestResult> results;
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
               "Executing Initiated BIT" + (sensor_id.empty() ? " for all sensors" : " for " + sensor_id));
    
    // Determine which sensors to test
    std::vector<std::string> sensors_to_test;
    if (sensor_id.empty()) {
        for (const auto& [type, config] : bit_configurations_) {
            sensors_to_test.push_back(type);
        }
    } else {
        sensors_to_test.push_back(sensor_id);
    }
    
    // Execute IBIT tests for each sensor
    for (const std::string& sensor : sensors_to_test) {
        auto config_it = bit_configurations_.find(sensor);
        if (config_it == bit_configurations_.end()) {
            continue;
        }
        
        const auto& config = config_it->second;
        
        for (BITTestType test_type : config.ibit_tests) {
            auto test_result = executeBITTest(sensor, test_type);
            test_result.category = BITCategory::INITIATED_BIT;
            
            results.push_back(test_result);
            
            // Update sensor status
            auto& bit_status = sensor_bit_status_[sensor];
            bit_status.latest_results[test_type] = test_result;
            
            if (!test_result.passed && test_result.safety_critical) {
                bit_status.has_active_faults = true;
                bit_status.fault_history.push_back(test_result);
                
                // Trim fault history
                if (bit_status.fault_history.size() > MAX_FAULT_HISTORY) {
                    bit_status.fault_history.erase(bit_status.fault_history.begin());
                }
            }
        }
        
        updateSensorHealthScore(sensor);
    }
    
    return results;
}

std::vector<SensorBITFramework::BITTestResult> 
SensorBITFramework::executeMaintenanceBIT(bool comprehensive) {
    AP_REQUIREMENT_TRACE("SENSORS-3.3.5", "Maintenance BIT shall provide comprehensive sensor diagnostics");
    
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<BITTestResult> results;
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
               "Executing " + std::string(comprehensive ? "comprehensive" : "standard") + " Maintenance BIT");
    
    // Execute MBIT tests for all sensors
    for (const auto& [sensor_type, config] : bit_configurations_) {
        std::vector<BITTestType> tests_to_run;
        
        if (comprehensive) {
            // Run all test types in comprehensive mode
            tests_to_run = config.post_tests;
            tests_to_run.insert(tests_to_run.end(), config.cbit_tests.begin(), config.cbit_tests.end());
            tests_to_run.insert(tests_to_run.end(), config.ibit_tests.begin(), config.ibit_tests.end());
            tests_to_run.insert(tests_to_run.end(), config.mbit_tests.begin(), config.mbit_tests.end());
        } else {
            tests_to_run = config.mbit_tests;
        }
        
        for (BITTestType test_type : tests_to_run) {
            auto test_result = executeBITTest(sensor_type, test_type);
            test_result.category = BITCategory::MAINTENANCE_BIT;
            
            // Add maintenance-specific information
            if (!test_result.passed) {
                auto isolation_data = performFaultIsolation(sensor_type);
                test_result.corrective_action = isolation_data.recommended_action;
                test_result.test_metrics["maintenance_code"] = 
                    std::stod(isolation_data.maintenance_code.empty() ? "0" : isolation_data.maintenance_code);
            }
            
            results.push_back(test_result);
        }
        
        // Update maintenance required flag
        auto& bit_status = sensor_bit_status_[sensor_type];
        bit_status.maintenance_required = bit_status.overall_health_score < HEALTH_SCORE_THRESHOLD;
    }
    
    return results;
}

StatusCode SensorBITFramework::executePreflightBIT() {
    AP_REQUIREMENT_TRACE("SENSORS-3.3.6", "Preflight BIT shall verify sensor readiness for flight");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Executing Preflight BIT checks");
    
    bool ready_for_flight = true;
    std::vector<std::string> issues;
    
    // Check all critical sensors
    for (const auto& [sensor_type, config] : bit_configurations_) {
        if (!config.critical_sensor) {
            continue;
        }
        
        auto status_it = sensor_bit_status_.find(sensor_type);
        if (status_it == sensor_bit_status_.end()) {
            issues.push_back(sensor_type + ": No BIT status available");
            ready_for_flight = false;
            continue;
        }
        
        const auto& bit_status = status_it->second;
        
        // Check POST passed
        if (!bit_status.post_passed) {
            issues.push_back(sensor_type + ": POST failed");
            ready_for_flight = false;
        }
        
        // Check for active faults
        if (bit_status.has_active_faults) {
            issues.push_back(sensor_type + ": Active faults present");
            ready_for_flight = false;
        }
        
        // Check health score
        if (bit_status.overall_health_score < HEALTH_SCORE_THRESHOLD) {
            issues.push_back(sensor_type + ": Health score below threshold (" + 
                           std::to_string(bit_status.overall_health_score) + ")");
            ready_for_flight = false;
        }
        
        // Execute quick preflight tests
        auto connectivity_result = executeConnectivityTest(sensor_type);
        if (!connectivity_result.passed) {
            issues.push_back(sensor_type + ": Connectivity test failed");
            ready_for_flight = false;
        }
    }
    
    if (ready_for_flight) {
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Preflight BIT passed - ready for flight");
        return StatusCode::OK;
    } else {
        AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, 
                    "Preflight BIT failed: " + 
                    std::accumulate(issues.begin(), issues.end(), std::string(),
                                   [](const std::string& a, const std::string& b) {
                                       return a.empty() ? b : a + "; " + b;
                                   }));
        return StatusCode::ERROR_PREFLIGHT_CHECK_FAILED;
    }
}

SensorBITFramework::SensorBITStatus 
SensorBITFramework::getSensorBITStatus(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = sensor_bit_status_.find(sensor_id);
    if (it != sensor_bit_status_.end()) {
        return it->second;
    }
    
    // Return default status if not found
    SensorBITStatus status;
    status.sensor_id = sensor_id;
    status.operational_status = "Unknown - no BIT data available";
    return status;
}

std::unordered_map<std::string, std::vector<SensorBITFramework::BITTestResult>> 
SensorBITFramework::getActiveFaults() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::unordered_map<std::string, std::vector<BITTestResult>> active_faults;
    
    for (const auto& [sensor_id, status] : sensor_bit_status_) {
        if (status.has_active_faults) {
            // Get recent failed tests
            std::vector<BITTestResult> sensor_faults;
            for (const auto& [test_type, result] : status.latest_results) {
                if (!result.passed) {
                    sensor_faults.push_back(result);
                }
            }
            
            if (!sensor_faults.empty()) {
                active_faults[sensor_id] = sensor_faults;
            }
        }
    }
    
    return active_faults;
}

SensorBITFramework::FaultIsolationData 
SensorBITFramework::performFaultIsolation(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    FaultIsolationData isolation_data;
    isolation_data.sensor_id = sensor_id;
    isolation_data.isolation_confidence = 0.0;
    
    auto status_it = sensor_bit_status_.find(sensor_id);
    if (status_it == sensor_bit_status_.end()) {
        isolation_data.recommended_action = "No BIT data available for fault isolation";
        return isolation_data;
    }
    
    const auto& bit_status = status_it->second;
    std::unordered_map<std::string, int> failure_mode_count;
    
    // Analyze failure patterns
    for (const auto& [test_type, result] : bit_status.latest_results) {
        if (!result.passed && !result.failure_mode.empty()) {
            failure_mode_count[result.failure_mode]++;
        }
    }
    
    // Determine primary failure mode
    int max_count = 0;
    for (const auto& [mode, count] : failure_mode_count) {
        if (count > max_count) {
            max_count = count;
            isolation_data.primary_failure_mode = mode;
        } else if (count == max_count) {
            isolation_data.secondary_failure_modes.push_back(mode);
        }
    }
    
    // Fault isolation logic based on failure mode
    if (isolation_data.primary_failure_mode == "Communication timeout") {
        isolation_data.suspected_components = {"Data bus", "Sensor interface board", "Wiring harness"};
        isolation_data.recommended_action = "Check data bus connections and wiring integrity";
        isolation_data.maintenance_code = "BIT-COM-001";
        isolation_data.line_replaceable_unit = true;
        isolation_data.isolation_confidence = 0.85;
    } else if (isolation_data.primary_failure_mode == "Out of range") {
        isolation_data.suspected_components = {"Sensor element", "Signal conditioning circuit"};
        isolation_data.recommended_action = "Perform sensor calibration or replace sensor";
        isolation_data.maintenance_code = "BIT-RNG-001";
        isolation_data.line_replaceable_unit = true;
        isolation_data.isolation_confidence = 0.90;
    } else if (isolation_data.primary_failure_mode == "Excessive noise") {
        isolation_data.suspected_components = {"Power supply", "Grounding", "EMI shielding"};
        isolation_data.recommended_action = "Check power supply quality and grounding";
        isolation_data.maintenance_code = "BIT-NSE-001";
        isolation_data.line_replaceable_unit = false;
        isolation_data.isolation_confidence = 0.75;
    } else {
        isolation_data.recommended_action = "Perform comprehensive diagnostic testing";
        isolation_data.maintenance_code = "BIT-GEN-001";
        isolation_data.isolation_confidence = 0.50;
    }
    
    return isolation_data;
}

std::unordered_map<std::string, double> SensorBITFramework::getBITCoverageMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return coverage_metrics_;
}

void SensorBITFramework::registerCustomBITTest(const std::string& test_name,
                                               std::function<BITTestResult(const std::string&)> test_function) {
    std::lock_guard<std::mutex> lock(mutex_);
    custom_tests_[test_name] = test_function;
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Registered custom BIT test: " + test_name);
}

void SensorBITFramework::setFaultDetectionCallback(
    std::function<void(const std::string&, const BITTestResult&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    fault_callback_ = callback;
}

std::string SensorBITFramework::generateMaintenanceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::stringstream report;
    report << "=== SENSOR BIT MAINTENANCE REPORT ===" << std::endl;
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << std::endl;
    report << std::endl;
    
    // Summary section
    report << "SUMMARY:" << std::endl;
    int sensors_ok = 0;
    int sensors_degraded = 0;
    int sensors_failed = 0;
    
    for (const auto& [sensor_id, status] : sensor_bit_status_) {
        if (status.has_active_faults) {
            sensors_failed++;
        } else if (status.overall_health_score < HEALTH_SCORE_THRESHOLD) {
            sensors_degraded++;
        } else {
            sensors_ok++;
        }
    }
    
    report << "  Sensors OK: " << sensors_ok << std::endl;
    report << "  Sensors Degraded: " << sensors_degraded << std::endl;
    report << "  Sensors Failed: " << sensors_failed << std::endl;
    report << std::endl;
    
    // Detailed status for each sensor
    report << "DETAILED STATUS:" << std::endl;
    for (const auto& [sensor_id, status] : sensor_bit_status_) {
        report << std::endl;
        report << "Sensor: " << sensor_id << std::endl;
        report << "  Status: " << status.operational_status << std::endl;
        report << "  Health Score: " << std::fixed << std::setprecision(2) 
               << status.overall_health_score << std::endl;
        report << "  POST Passed: " << (status.post_passed ? "YES" : "NO") << std::endl;
        report << "  Maintenance Required: " << (status.maintenance_required ? "YES" : "NO") << std::endl;
        
        if (!status.fault_history.empty()) {
            report << "  Recent Faults:" << std::endl;
            for (const auto& fault : status.fault_history) {
                report << "    - " << fault.test_name << ": " << fault.failure_mode << std::endl;
            }
        }
        
        // Include fault isolation data
        if (status.has_active_faults) {
            auto isolation = performFaultIsolation(sensor_id);
            report << "  Fault Isolation:" << std::endl;
            report << "    Primary Failure: " << isolation.primary_failure_mode << std::endl;
            report << "    Maintenance Code: " << isolation.maintenance_code << std::endl;
            report << "    Recommended Action: " << isolation.recommended_action << std::endl;
        }
    }
    
    // Coverage metrics
    report << std::endl;
    report << "BIT COVERAGE METRICS:" << std::endl;
    for (const auto& [metric, value] : coverage_metrics_) {
        report << "  " << metric << ": " << std::fixed << std::setprecision(1) 
               << (value * 100.0) << "%" << std::endl;
    }
    
    return report.str();
}

bool SensorBITFramework::meetsMinimumBITRequirements() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check all critical sensors
    for (const auto& [sensor_type, config] : bit_configurations_) {
        if (!config.critical_sensor) {
            continue;
        }
        
        auto status_it = sensor_bit_status_.find(sensor_type);
        if (status_it == sensor_bit_status_.end()) {
            return false; // No BIT status for critical sensor
        }
        
        const auto& status = status_it->second;
        
        // Critical sensor must pass POST and have no active faults
        if (!status.post_passed || status.has_active_faults) {
            return false;
        }
        
        // Health score must be above threshold
        if (status.overall_health_score < HEALTH_SCORE_THRESHOLD) {
            return false;
        }
    }
    
    // Check coverage metrics
    if (coverage_metrics_.at("post_coverage") < 0.95 ||  // 95% POST coverage required
        coverage_metrics_.at("fault_detection_rate") < 0.90) { // 90% fault detection required
        return false;
    }
    
    return true;
}

// Private implementation methods

SensorBITFramework::BITTestResult 
SensorBITFramework::executeBITTest(const std::string& sensor_id, BITTestType test_type) {
    auto start_time = std::chrono::steady_clock::now();
    
    BITTestResult result;
    result.sensor_id = sensor_id;
    result.test_time = start_time;
    
    // Route to appropriate test implementation
    switch (test_type) {
        case BITTestType::CONNECTIVITY_TEST:
            result = executeConnectivityTest(sensor_id);
            break;
        case BITTestType::POWER_SUPPLY_TEST:
            result = executePowerSupplyTest(sensor_id);
            break;
        case BITTestType::TEMPERATURE_TEST:
            result = executeTemperatureTest(sensor_id);
            break;
        case BITTestType::COMMUNICATION_TEST:
            result = executeCommunicationTest(sensor_id);
            break;
        case BITTestType::MEMORY_TEST:
            result = executeMemoryTest(sensor_id);
            break;
        case BITTestType::RANGE_TEST:
            result = executeRangeTest(sensor_id);
            break;
        case BITTestType::RATE_TEST:
            result = executeRateTest(sensor_id);
            break;
        case BITTestType::NOISE_TEST:
            result = executeNoiseTest(sensor_id);
            break;
        case BITTestType::DRIFT_TEST:
            result = executeDriftTest(sensor_id);
            break;
        case BITTestType::STUCK_VALUE_TEST:
            result = executeStuckValueTest(sensor_id);
            break;
        case BITTestType::LATENCY_TEST:
            result = executeLatencyTest(sensor_id);
            break;
        case BITTestType::UPDATE_RATE_TEST:
            result = executeUpdateRateTest(sensor_id);
            break;
        case BITTestType::TIME_SYNC_TEST:
            result = executeTimeSyncTest(sensor_id);
            break;
        case BITTestType::CROSS_CHANNEL_TEST:
            result = executeCrossChannelTest(sensor_id);
            break;
        case BITTestType::VOTING_INTEGRITY_TEST:
            result = executeVotingIntegrityTest(sensor_id);
            break;
        case BITTestType::FAILOVER_TEST:
            result = executeFailoverTest(sensor_id);
            break;
        case BITTestType::ANALYTICAL_COMPARISON:
            result = executeAnalyticalComparison(sensor_id);
            break;
        case BITTestType::RESIDUAL_TEST:
            result = executeResidualTest(sensor_id);
            break;
        case BITTestType::COVARIANCE_TEST:
            result = executeCovarianceTest(sensor_id);
            break;
        case BITTestType::END_TO_END_TEST:
            result = executeEndToEndTest(sensor_id);
            break;
        case BITTestType::LOOP_BACK_TEST:
            result = executeLoopBackTest(sensor_id);
            break;
        case BITTestType::REFERENCE_SIGNAL_TEST:
            result = executeReferenceSignalTest(sensor_id);
            break;
        default:
            result.passed = false;
            result.failure_mode = "Unknown test type";
            break;
    }
    
    // Calculate execution time
    auto end_time = std::chrono::steady_clock::now();
    result.execution_time_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    // Call fault detection callback if test failed
    if (!result.passed && fault_callback_) {
        fault_callback_(sensor_id, result);
    }
    
    return result;
}

void SensorBITFramework::continuousBITThread() {
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "CBIT thread started");
    
    while (!stop_requested_) {
        auto cycle_start = std::chrono::steady_clock::now();
        
        {
            std::lock_guard<std::mutex> lock(mutex_);
            
            // Execute CBIT tests for each sensor
            for (const auto& [sensor_type, config] : bit_configurations_) {
                if (config.cbit_tests.empty()) {
                    continue;
                }
                
                auto& bit_status = sensor_bit_status_[sensor_type];
                
                // Check if it's time to run CBIT for this sensor
                auto time_since_last = std::chrono::steady_clock::now() - bit_status.last_test_time;
                if (time_since_last >= config.cbit_interval) {
                    // Execute CBIT tests
                    for (BITTestType test_type : config.cbit_tests) {
                        auto test_result = executeBITTest(sensor_type, test_type);
                        test_result.category = BITCategory::CONTINUOUS_BIT;
                        
                        bit_status.latest_results[test_type] = test_result;
                        
                        // Update fault tracking
                        if (!test_result.passed) {
                            bit_status.consecutive_failures++;
                            
                            if (bit_status.consecutive_failures >= config.max_consecutive_failures) {
                                bit_status.has_active_faults = true;
                                bit_status.fault_history.push_back(test_result);
                                
                                AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE,
                                           "Sensor " + sensor_type + " exceeded max consecutive failures");
                            }
                        } else {
                            bit_status.consecutive_failures = 0;
                        }
                    }
                    
                    bit_status.last_test_time = std::chrono::steady_clock::now();
                    bit_status.cbit_active = true;
                    updateSensorHealthScore(sensor_type);
                }
            }
        }
        
        // Sleep until next cycle
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "CBIT thread stopped");
}

void SensorBITFramework::updateSensorHealthScore(const std::string& sensor_id) {
    auto& bit_status = sensor_bit_status_[sensor_id];
    
    double score = 1.0;
    int total_tests = 0;
    int passed_tests = 0;
    
    // Calculate score based on test results
    for (const auto& [test_type, result] : bit_status.latest_results) {
        total_tests++;
        if (result.passed) {
            passed_tests++;
        } else if (result.safety_critical) {
            score *= 0.5; // Heavy penalty for safety-critical failures
        } else {
            score *= 0.9; // Minor penalty for non-critical failures
        }
    }
    
    // Factor in test pass rate
    if (total_tests > 0) {
        double pass_rate = static_cast<double>(passed_tests) / total_tests;
        score *= pass_rate;
    }
    
    // Factor in consecutive failures
    if (bit_status.consecutive_failures > 0) {
        score *= std::pow(0.9, bit_status.consecutive_failures);
    }
    
    // Factor in fault history
    if (!bit_status.fault_history.empty()) {
        score *= std::pow(0.95, std::min(bit_status.fault_history.size(), size_t(10)));
    }
    
    bit_status.overall_health_score = std::max(0.0, std::min(1.0, score));
    
    // Update operational status
    if (bit_status.overall_health_score >= 0.9) {
        bit_status.operational_status = "Fully Operational";
    } else if (bit_status.overall_health_score >= 0.7) {
        bit_status.operational_status = "Degraded Performance";
    } else if (bit_status.overall_health_score >= 0.5) {
        bit_status.operational_status = "Limited Functionality";
    } else {
        bit_status.operational_status = "Failed";
    }
}

void SensorBITFramework::updateCoverageMetrics() {
    int total_sensors = bit_configurations_.size();
    if (total_sensors == 0) return;
    
    int post_tested = 0;
    int cbit_active = 0;
    int faults_detected = 0;
    int faults_isolated = 0;
    
    for (const auto& [sensor_id, status] : sensor_bit_status_) {
        if (!status.latest_results.empty()) {
            post_tested++;
        }
        
        if (status.cbit_active) {
            cbit_active++;
        }
        
        if (status.has_active_faults) {
            faults_detected++;
            
            auto isolation = performFaultIsolation(sensor_id);
            if (isolation.isolation_confidence > 0.7) {
                faults_isolated++;
            }
        }
    }
    
    coverage_metrics_["post_coverage"] = static_cast<double>(post_tested) / total_sensors;
    coverage_metrics_["cbit_coverage"] = static_cast<double>(cbit_active) / total_sensors;
    
    if (faults_detected > 0) {
        coverage_metrics_["fault_isolation_rate"] = static_cast<double>(faults_isolated) / faults_detected;
    }
}

void SensorBITFramework::configureDefaultBITTests() {
    // Configure default tests for airspeed sensors
    BITConfiguration airspeed_config;
    airspeed_config.sensor_type = "airspeed";
    airspeed_config.critical_sensor = true;
    airspeed_config.post_tests = {
        BITTestType::CONNECTIVITY_TEST,
        BITTestType::POWER_SUPPLY_TEST,
        BITTestType::COMMUNICATION_TEST,
        BITTestType::RANGE_TEST
    };
    airspeed_config.cbit_tests = {
        BITTestType::RANGE_TEST,
        BITTestType::RATE_TEST,
        BITTestType::STUCK_VALUE_TEST,
        BITTestType::CROSS_CHANNEL_TEST
    };
    airspeed_config.ibit_tests = {
        BITTestType::END_TO_END_TEST,
        BITTestType::ANALYTICAL_COMPARISON
    };
    airspeed_config.mbit_tests = {
        BITTestType::LOOP_BACK_TEST,
        BITTestType::REFERENCE_SIGNAL_TEST,
        BITTestType::DRIFT_TEST
    };
    configureSensorBIT(airspeed_config);
    
    // Configure default tests for attitude sensors
    BITConfiguration attitude_config;
    attitude_config.sensor_type = "attitude";
    attitude_config.critical_sensor = true;
    attitude_config.post_tests = {
        BITTestType::CONNECTIVITY_TEST,
        BITTestType::POWER_SUPPLY_TEST,
        BITTestType::MEMORY_TEST,
        BITTestType::TEMPERATURE_TEST
    };
    attitude_config.cbit_tests = {
        BITTestType::RANGE_TEST,
        BITTestType::NOISE_TEST,
        BITTestType::DRIFT_TEST,
        BITTestType::TIME_SYNC_TEST
    };
    attitude_config.ibit_tests = {
        BITTestType::COVARIANCE_TEST,
        BITTestType::RESIDUAL_TEST
    };
    attitude_config.mbit_tests = {
        BITTestType::REFERENCE_SIGNAL_TEST,
        BITTestType::END_TO_END_TEST
    };
    configureSensorBIT(attitude_config);
    
    // Configure default tests for AoA sensors
    BITConfiguration aoa_config;
    aoa_config.sensor_type = "angle_of_attack";
    aoa_config.critical_sensor = true;
    aoa_config.post_tests = {
        BITTestType::CONNECTIVITY_TEST,
        BITTestType::POWER_SUPPLY_TEST,
        BITTestType::RANGE_TEST
    };
    aoa_config.cbit_tests = {
        BITTestType::RANGE_TEST,
        BITTestType::RATE_TEST,
        BITTestType::STUCK_VALUE_TEST,
        BITTestType::VOTING_INTEGRITY_TEST
    };
    aoa_config.ibit_tests = {
        BITTestType::FAILOVER_TEST,
        BITTestType::CROSS_CHANNEL_TEST
    };
    aoa_config.mbit_tests = {
        BITTestType::DRIFT_TEST,
        BITTestType::NOISE_TEST
    };
    configureSensorBIT(aoa_config);
}

// Test implementation stubs - would contain actual hardware/software test logic

SensorBITFramework::BITTestResult 
SensorBITFramework::executeConnectivityTest(const std::string& sensor_id) {
    BITTestResult result;
    result.test_type = BITTestType::CONNECTIVITY_TEST;
    result.sensor_id = sensor_id;
    result.test_name = "Connectivity Test";
    
    // Simulate connectivity test
    if (sensor_interface_) {
        // Check if sensor responds to basic query
        result.passed = true; // Would check actual connectivity
        result.confidence_level = 0.95;
    } else {
        result.passed = false;
        result.failure_mode = "No sensor interface available";
        result.confidence_level = 0.0;
    }
    
    result.safety_critical = true; // Connectivity is critical
    return result;
}

SensorBITFramework::BITTestResult 
SensorBITFramework::executeRangeTest(const std::string& sensor_id) {
    BITTestResult result;
    result.test_type = BITTestType::RANGE_TEST;
    result.sensor_id = sensor_id;
    result.test_name = "Range Validation Test";
    
    // Get current sensor data and check ranges
    if (sensor_interface_) {
        SensorData data = sensor_interface_->getSensorData();
        
        bool in_range = true;
        if (sensor_id == "airspeed") {
            in_range = (data.state.airspeed >= 0.0 && data.state.airspeed <= 500.0);
            result.test_metrics["current_value"] = data.state.airspeed;
            result.test_metrics["min_range"] = 0.0;
            result.test_metrics["max_range"] = 500.0;
        } else if (sensor_id == "altitude") {
            in_range = (data.state.altitude >= -1000.0 && data.state.altitude <= 50000.0);
            result.test_metrics["current_value"] = data.state.altitude;
            result.test_metrics["min_range"] = -1000.0;
            result.test_metrics["max_range"] = 50000.0;
        }
        
        result.passed = in_range;
        result.confidence_level = in_range ? 0.9 : 0.1;
        if (!in_range) {
            result.failure_mode = "Out of range";
            result.corrective_action = "Check sensor calibration or replace sensor";
        }
    } else {
        result.passed = false;
        result.failure_mode = "No sensor data available";
    }
    
    result.safety_critical = true;
    return result;
}

SensorBITFramework::BITTestResult 
SensorBITFramework::executeLatencyTest(const std::string& sensor_id) {
    BITTestResult result;
    result.test_type = BITTestType::LATENCY_TEST;
    result.sensor_id = sensor_id;
    result.test_name = "Data Latency Test";
    
    // Measure sensor data latency
    const double MAX_ALLOWED_LATENCY_MS = 50.0; // Per requirements
    
    if (sensor_interface_) {
        auto metrics = sensor_interface_->getPerformanceMetrics();
        double latency_ms = metrics.max_pipeline_latency_ms;
        
        result.test_metrics["measured_latency_ms"] = latency_ms;
        result.test_metrics["max_allowed_ms"] = MAX_ALLOWED_LATENCY_MS;
        
        result.passed = (latency_ms <= MAX_ALLOWED_LATENCY_MS);
        result.confidence_level = result.passed ? 0.95 : 0.2;
        
        if (!result.passed) {
            result.failure_mode = "Excessive latency";
            result.corrective_action = "Check communication bus loading and processor utilization";
        }
    } else {
        result.passed = false;
        result.failure_mode = "Cannot measure latency";
    }
    
    result.safety_critical = true; // Latency affects control loop performance
    return result;
}

// Additional test implementations would follow similar pattern...

} // namespace ap