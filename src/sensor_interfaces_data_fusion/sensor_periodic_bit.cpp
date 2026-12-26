#include "sensor_periodic_bit.h"
#include "sensor_interface.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace ap {

SensorPeriodicBIT::SensorPeriodicBIT() 
    : testing_active_(false),
      stop_requested_(false) {
    
    // Initialize performance metrics
    performance_metrics_.total_tests_executed = 0;
    performance_metrics_.total_tests_passed = 0;
    performance_metrics_.total_tests_failed = 0;
    performance_metrics_.average_test_duration_ms = 0.0;
    performance_metrics_.max_test_duration_ms = 0.0;
    performance_metrics_.system_availability = 100.0;
    performance_metrics_.metrics_start_time = std::chrono::steady_clock::now();
}

SensorPeriodicBIT::~SensorPeriodicBIT() {
    stopPeriodicTesting();
}

StatusCode SensorPeriodicBIT::initialize(std::shared_ptr<SensorInterface> sensor_interface) {
    AP_REQUIREMENT_TRACE("SENSORS-3.1", "Periodic built-in self-tests during operation");
    AP_REQUIREMENT_TRACE("SENSORS-3.3", "Fault detection and built-in tests periodically");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!sensor_interface) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION, "Invalid sensor interface provided");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    sensor_interface_ = sensor_interface;
    
    // Initialize default test schedules
    TestSchedule connectivity_schedule;
    connectivity_schedule.test_type = PeriodicTestType::CONNECTIVITY_CHECK;
    connectivity_schedule.interval = std::chrono::milliseconds(5000);  // Every 5 seconds
    connectivity_schedule.enabled = true;
    connectivity_schedule.priority = 10;
    connectivity_schedule.run_in_flight = true;
    connectivity_schedule.run_on_ground = true;
    connectivity_schedule.last_run = std::chrono::steady_clock::now();
    connectivity_schedule.next_scheduled = connectivity_schedule.last_run + connectivity_schedule.interval;
    test_schedules_[PeriodicTestType::CONNECTIVITY_CHECK] = connectivity_schedule;
    
    TestSchedule validity_schedule;
    validity_schedule.test_type = PeriodicTestType::DATA_VALIDITY_CHECK;
    validity_schedule.interval = std::chrono::milliseconds(1000);  // Every second
    validity_schedule.enabled = true;
    validity_schedule.priority = 9;
    validity_schedule.run_in_flight = true;
    validity_schedule.run_on_ground = true;
    validity_schedule.last_run = std::chrono::steady_clock::now();
    validity_schedule.next_scheduled = validity_schedule.last_run + validity_schedule.interval;
    test_schedules_[PeriodicTestType::DATA_VALIDITY_CHECK] = validity_schedule;
    
    TestSchedule range_schedule;
    range_schedule.test_type = PeriodicTestType::RANGE_VERIFICATION;
    range_schedule.interval = std::chrono::milliseconds(2000);  // Every 2 seconds
    range_schedule.enabled = true;
    range_schedule.priority = 8;
    range_schedule.run_in_flight = true;
    range_schedule.run_on_ground = true;
    range_schedule.last_run = std::chrono::steady_clock::now();
    range_schedule.next_scheduled = range_schedule.last_run + range_schedule.interval;
    test_schedules_[PeriodicTestType::RANGE_VERIFICATION] = range_schedule;
    
    TestSchedule noise_schedule;
    noise_schedule.test_type = PeriodicTestType::NOISE_ANALYSIS;
    noise_schedule.interval = std::chrono::milliseconds(10000);  // Every 10 seconds
    noise_schedule.enabled = true;
    noise_schedule.priority = 6;
    noise_schedule.run_in_flight = true;
    noise_schedule.run_on_ground = false;  // Only in flight
    noise_schedule.last_run = std::chrono::steady_clock::now();
    noise_schedule.next_scheduled = noise_schedule.last_run + noise_schedule.interval;
    test_schedules_[PeriodicTestType::NOISE_ANALYSIS] = noise_schedule;
    
    TestSchedule drift_schedule;
    drift_schedule.test_type = PeriodicTestType::DRIFT_DETECTION;
    drift_schedule.interval = std::chrono::milliseconds(30000);  // Every 30 seconds
    drift_schedule.enabled = true;
    drift_schedule.priority = 5;
    drift_schedule.run_in_flight = true;
    drift_schedule.run_on_ground = true;
    drift_schedule.last_run = std::chrono::steady_clock::now();
    drift_schedule.next_scheduled = drift_schedule.last_run + drift_schedule.interval;
    test_schedules_[PeriodicTestType::DRIFT_DETECTION] = drift_schedule;
    
    TestSchedule cross_correlation_schedule;
    cross_correlation_schedule.test_type = PeriodicTestType::CROSS_CORRELATION;
    cross_correlation_schedule.interval = std::chrono::milliseconds(5000);  // Every 5 seconds
    cross_correlation_schedule.enabled = true;
    cross_correlation_schedule.priority = 7;
    cross_correlation_schedule.run_in_flight = true;
    cross_correlation_schedule.run_on_ground = true;
    cross_correlation_schedule.last_run = std::chrono::steady_clock::now();
    cross_correlation_schedule.next_scheduled = cross_correlation_schedule.last_run + cross_correlation_schedule.interval;
    test_schedules_[PeriodicTestType::CROSS_CORRELATION] = cross_correlation_schedule;
    
    TestSchedule response_time_schedule;
    response_time_schedule.test_type = PeriodicTestType::RESPONSE_TIME_CHECK;
    response_time_schedule.interval = std::chrono::milliseconds(15000);  // Every 15 seconds
    response_time_schedule.enabled = true;
    response_time_schedule.priority = 4;
    response_time_schedule.run_in_flight = true;
    response_time_schedule.run_on_ground = true;
    response_time_schedule.last_run = std::chrono::steady_clock::now();
    response_time_schedule.next_scheduled = response_time_schedule.last_run + response_time_schedule.interval;
    test_schedules_[PeriodicTestType::RESPONSE_TIME_CHECK] = response_time_schedule;
    
    TestSchedule calibration_schedule;
    calibration_schedule.test_type = PeriodicTestType::CALIBRATION_CHECK;
    calibration_schedule.interval = std::chrono::milliseconds(60000);  // Every minute
    calibration_schedule.enabled = true;
    calibration_schedule.priority = 3;
    calibration_schedule.run_in_flight = false;  // Only on ground
    calibration_schedule.run_on_ground = true;
    calibration_schedule.last_run = std::chrono::steady_clock::now();
    calibration_schedule.next_scheduled = calibration_schedule.last_run + calibration_schedule.interval;
    test_schedules_[PeriodicTestType::CALIBRATION_CHECK] = calibration_schedule;
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Periodic BIT system initialized");
    return StatusCode::OK;
}

StatusCode SensorPeriodicBIT::startPeriodicTesting() {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (testing_active_) {
        AP_LOG_WARNING(Subsystem::SENSOR_FUSION, "Periodic testing already active");
        return StatusCode::OK;
    }
    
    if (!sensor_interface_) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION, "Sensor interface not initialized");
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    stop_requested_ = false;
    testing_active_ = true;
    
    try {
        test_thread_ = std::make_unique<std::thread>(
            &SensorPeriodicBIT::testExecutionThread, this);
    } catch (const std::exception& exception) {
        testing_active_ = false;
        stop_requested_ = true;
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                     "Unable to start periodic BIT thread: " +
                         std::string(exception.what()));
        return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Periodic BIT testing started");
    return StatusCode::OK;
}

bool SensorPeriodicBIT::isPeriodicTestingActive() const noexcept {
    return testing_active_.load();
}

void SensorPeriodicBIT::stopPeriodicTesting() {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_requested_ = true;
    }
    
    if (test_thread_ && test_thread_->joinable()) {
        test_thread_->join();
    }
    
    {
        std::lock_guard<std::mutex> lock(mutex_);
        testing_active_ = false;
        test_thread_.reset();
    }
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Periodic BIT testing stopped");
}

StatusCode SensorPeriodicBIT::configureTestSchedule(const TestSchedule& schedule) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    test_schedules_[schedule.test_type] = schedule;
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, 
                "Configured test schedule for type: " + 
                std::to_string(static_cast<int>(schedule.test_type)));
    
    return StatusCode::OK;
}

std::vector<SensorPeriodicBIT::TestResult> SensorPeriodicBIT::runTestNow(PeriodicTestType test_type,
                                                      const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<TestResult> results;
    
    if (!sensor_interface_) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION, "Sensor interface not initialized");
        return results;
    }
    
    // Get current sensor data
    SensorData sensor_data = sensor_interface_->getSensorData();
    
    // Run the specified test
    switch (test_type) {
        case PeriodicTestType::CONNECTIVITY_CHECK:
            results = runConnectivityChecks(sensor_id);
            break;
            
        case PeriodicTestType::DATA_VALIDITY_CHECK:
            results.push_back(runDataValidityCheck(sensor_id, sensor_data));
            break;
            
        case PeriodicTestType::RANGE_VERIFICATION:
            results.push_back(runRangeVerification(sensor_id, sensor_data));
            break;
            
        case PeriodicTestType::NOISE_ANALYSIS:
            results.push_back(runNoiseAnalysis(sensor_id, sensor_data));
            break;
            
        case PeriodicTestType::DRIFT_DETECTION:
            results.push_back(runDriftDetection(sensor_id, sensor_data));
            break;
            
        case PeriodicTestType::CROSS_CORRELATION:
            results.push_back(runCrossCorrelation(sensor_id, sensor_data));
            break;
            
        case PeriodicTestType::RESPONSE_TIME_CHECK:
            results.push_back(runResponseTimeCheck(sensor_id));
            break;
            
        case PeriodicTestType::CALIBRATION_CHECK:
            results.push_back(runCalibrationCheck(sensor_id, sensor_data));
            break;
            
        default:
            AP_LOG_WARNING(Subsystem::SENSOR_FUSION, "Unknown test type");
            break;
    }
    
    if (test_type == PeriodicTestType::CONNECTIVITY_CHECK) {
        for (const auto& result : results) {
            recordConnectivityResult(result);
        }
    } else {
        for (const auto& result : results) {
            performance_metrics_.total_tests_executed++;
            if (result.passed) {
                performance_metrics_.total_tests_passed++;
            } else {
                performance_metrics_.total_tests_failed++;
                performance_metrics_.failures_by_sensor[result.sensor_id]++;
            }

            performance_metrics_.tests_by_type[test_type]++;
            performance_metrics_.max_test_duration_ms = std::max(
                performance_metrics_.max_test_duration_ms,
                result.test_duration_ms
            );

            double total_duration = performance_metrics_.average_test_duration_ms *
                                    (performance_metrics_.total_tests_executed - 1);
            performance_metrics_.average_test_duration_ms =
                (total_duration + result.test_duration_ms) /
                performance_metrics_.total_tests_executed;
        }
    }
    
    return results;
}

SensorPeriodicBIT::SensorHealthStatus SensorPeriodicBIT::getSensorHealthStatus(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = sensor_health_.find(sensor_id);
    if (it != sensor_health_.end()) {
        return it->second;
    }
    
    // Return default healthy status
    SensorHealthStatus status;
    status.sensor_id = sensor_id;
    status.is_healthy = true;
    status.health_score = 1.0;
    status.consecutive_failures = 0;
    status.total_tests_run = 0;
    status.total_tests_passed = 0;
    status.availability_percentage = 100.0;
    return status;
}

std::unordered_map<std::string, SensorPeriodicBIT::SensorHealthStatus> SensorPeriodicBIT::getAllSensorHealth() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sensor_health_;
}

SensorPeriodicBIT::BITPerformanceMetrics SensorPeriodicBIT::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Calculate system availability
    if (performance_metrics_.total_tests_executed > 0) {
        performance_metrics_.system_availability = 
            (100.0 * performance_metrics_.total_tests_passed) / 
            performance_metrics_.total_tests_executed;
    }
    
    return performance_metrics_;
}

void SensorPeriodicBIT::registerCustomTest(const std::string& test_name,
                                          std::function<TestResult(const SensorData&)> test_function) {
    std::lock_guard<std::mutex> lock(mutex_);
    custom_tests_[test_name] = test_function;
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Registered custom test: " + test_name);
}

void SensorPeriodicBIT::setTestEnabled(PeriodicTestType test_type, bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = test_schedules_.find(test_type);
    if (it != test_schedules_.end()) {
        it->second.enabled = enabled;
    }
}

std::vector<SensorPeriodicBIT::TestResult> SensorPeriodicBIT::getTestHistory(const std::string& sensor_id,
                                                          size_t max_results) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = test_history_.find(sensor_id);
    if (it != test_history_.end()) {
        const auto& history = it->second;
        size_t count = std::min(max_results, history.size());
        
        // Return most recent results
        if (count < history.size()) {
            return std::vector<TestResult>(history.end() - count, history.end());
        } else {
            return history;
        }
    }
    
    return std::vector<TestResult>();
}

void SensorPeriodicBIT::clearTestHistory(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = test_history_.find(sensor_id);
    if (it != test_history_.end()) {
        it->second.clear();
    }
}

bool SensorPeriodicBIT::hasActiveFaults() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    for (const auto& [sensor_id, health] : sensor_health_) {
        if (!health.is_healthy) {
            return true;
        }
    }
    
    return false;
}

std::vector<std::string> SensorPeriodicBIT::getSensorsWithFaults() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::string> faulty_sensors;
    
    for (const auto& [sensor_id, health] : sensor_health_) {
        if (!health.is_healthy) {
            faulty_sensors.push_back(sensor_id);
        }
    }
    
    return faulty_sensors;
}

void SensorPeriodicBIT::testExecutionThread() {
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Periodic BIT execution thread started");
    
    while (!stop_requested_) {
        executeScheduledTests();
        
        // Sleep for a short interval before checking for next test
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Periodic BIT execution thread stopped");
}

void SensorPeriodicBIT::executeScheduledTests() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto now = std::chrono::steady_clock::now();
    
    // Get current sensor data for tests that need it
    SensorData sensor_data = sensor_interface_->getSensorData();
    
    // Check each test schedule
    for (auto& [test_type, schedule] : test_schedules_) {
        if (!schedule.enabled) {
            continue;
        }
        
        if (now >= schedule.next_scheduled) {
            // Check if test can run in current phase
            bool in_flight = sensor_data.altitude_valid && sensor_data.state.altitude > 100;
            if ((in_flight && !schedule.run_in_flight) || 
                (!in_flight && !schedule.run_on_ground)) {
                continue;
            }
            
            // Run the test
            std::vector<TestResult> results;
            
            switch (test_type) {
                case PeriodicTestType::CONNECTIVITY_CHECK:
                    results = runConnectivityChecks("");
                    break;
                    
                case PeriodicTestType::DATA_VALIDITY_CHECK:
                    results.push_back(runDataValidityCheck("", sensor_data));
                    break;
                    
                case PeriodicTestType::RANGE_VERIFICATION:
                    results.push_back(runRangeVerification("", sensor_data));
                    break;
                    
                case PeriodicTestType::NOISE_ANALYSIS:
                    results.push_back(runNoiseAnalysis("", sensor_data));
                    break;
                    
                case PeriodicTestType::DRIFT_DETECTION:
                    results.push_back(runDriftDetection("", sensor_data));
                    break;
                    
                case PeriodicTestType::CROSS_CORRELATION:
                    results.push_back(runCrossCorrelation("", sensor_data));
                    break;
                    
                case PeriodicTestType::RESPONSE_TIME_CHECK:
                    results.push_back(runResponseTimeCheck(""));
                    break;
                    
                case PeriodicTestType::CALIBRATION_CHECK:
                    results.push_back(runCalibrationCheck("", sensor_data));
                    break;
                    
                default:
                    break;
            }
            
            // Update schedule
            schedule.last_run = now;
            schedule.next_scheduled = now + schedule.interval;
            
            // Process results
            for (const auto& result : results) {
                if (test_type == PeriodicTestType::CONNECTIVITY_CHECK) {
                    recordConnectivityResult(result);
                    continue;
                }

                updateSensorHealth(result.sensor_id, result);
                test_history_[result.sensor_id].push_back(result);
                if (test_history_[result.sensor_id].size() > MAX_HISTORY_SIZE) {
                    test_history_[result.sensor_id].erase(
                        test_history_[result.sensor_id].begin());
                }

                ++performance_metrics_.total_tests_executed;
                if (result.passed) {
                    ++performance_metrics_.total_tests_passed;
                } else {
                    ++performance_metrics_.total_tests_failed;
                    ++performance_metrics_.failures_by_sensor[result.sensor_id];
                }
            }
        }
    }
}

void SensorPeriodicBIT::recordConnectivityResult(const TestResult& result) {
    updateSensorHealth(result.sensor_id, result);
    auto& history = test_history_[result.sensor_id];
    history.push_back(result);
    if (history.size() > MAX_HISTORY_SIZE) {
        history.erase(history.begin());
    }

    const int prior_total = performance_metrics_.total_tests_executed;
    ++performance_metrics_.total_tests_executed;
    ++performance_metrics_.tests_by_type[result.test_type];
    if (result.passed) {
        ++performance_metrics_.total_tests_passed;
    } else {
        ++performance_metrics_.total_tests_failed;
        ++performance_metrics_.failures_by_sensor[result.sensor_id];
    }
    performance_metrics_.max_test_duration_ms = std::max(
        performance_metrics_.max_test_duration_ms, result.test_duration_ms);
    performance_metrics_.average_test_duration_ms =
        (performance_metrics_.average_test_duration_ms * prior_total +
         result.test_duration_ms) / performance_metrics_.total_tests_executed;
}

std::vector<SensorPeriodicBIT::TestResult>
SensorPeriodicBIT::runConnectivityChecks(const std::string& sensor_id) {
    const auto start_time = std::chrono::steady_clock::now();
    const auto connectivity = sensor_interface_->getSensorConnectivitySnapshot();
    std::vector<TestResult> results;
    results.reserve(connectivity.sources.size() + 1);

    const auto previously_failed = [&](const std::string& source_id) {
        const auto health = sensor_health_.find(source_id);
        if (health == sensor_health_.end()) return false;
        const auto previous = health->second.latest_test_results.find(
            PeriodicTestType::CONNECTIVITY_CHECK);
        return previous != health->second.latest_test_results.end() &&
               !previous->second.passed;
    };

    const auto make_source_result = [&](
        const SensorInterface::SensorSourceRuntimeStatus& source) {
        TestResult result;
        result.test_type = PeriodicTestType::CONNECTIVITY_CHECK;
        result.sensor_id = source.source_id;
        result.test_time = start_time;
        result.passed = source.configured && source.valid && source.fresh;

        std::string source_label = source.source_id;
        if (source.kind == SensorInterface::SensorSourceKind::BUS) {
            source_label += " (" + source.interface_name + ")";
        }

        if (result.passed) {
            result.details = previously_failed(source.source_id)
                ? source_label + " recovered and is available"
                : source_label + " is available";
            result.confidence_score = 1.0;
        } else {
            std::string reason;
            if (!source.configured) {
                reason = "source is not configured";
            } else if (!source.fresh && source.last_update == TimePoint{}) {
                reason = source.rejected_updates > 0
                    ? "no accepted sample has been received"
                    : "no sample has been received";
            } else if (!source.fresh) {
                reason = "last sample has expired";
            } else if (source.kind == SensorInterface::SensorSourceKind::BUS) {
                reason = "latest sample was rejected or invalid";
            } else {
                reason = "sensor reports invalid data";
            }
            result.details = source_label + " is unavailable: " + reason;
            result.confidence_score = 0.0;
        }

        result.test_duration_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start_time).count();
        return result;
    };

    if (!sensor_id.empty()) {
        for (const auto& source : connectivity.sources) {
            if (source.source_id == sensor_id) {
                results.push_back(make_source_result(source));
            }
        }
        if (results.empty()) {
            for (const auto& source : connectivity.sources) {
                if (source.interface_name == sensor_id) {
                    results.push_back(make_source_result(source));
                }
            }
        }
        if (results.empty()) {
            TestResult result;
            result.test_type = PeriodicTestType::CONNECTIVITY_CHECK;
            result.sensor_id = sensor_id;
            result.test_time = start_time;
            result.passed = false;
            result.details = "Requested sensor source is not registered: " + sensor_id;
            result.confidence_score = 0.0;
            result.test_duration_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - start_time).count();
            results.push_back(std::move(result));
        }
        return results;
    }

    TestResult aggregate;
    aggregate.test_type = PeriodicTestType::CONNECTIVITY_CHECK;
    aggregate.sensor_id = "all_sensors";
    aggregate.test_time = start_time;
    aggregate.passed = connectivity.available_air_data_sources > 0 &&
                       connectivity.available_inertial_sources > 0;
    if (aggregate.passed) {
        aggregate.details = previously_failed(aggregate.sensor_id)
            ? "Aggregate sensor availability restored: air data=" +
                  std::to_string(connectivity.available_air_data_sources) +
                  ", inertial=" +
                  std::to_string(connectivity.available_inertial_sources)
            : "Aggregate sensor availability passed: air data=" +
                  std::to_string(connectivity.available_air_data_sources) +
                  ", inertial=" +
                  std::to_string(connectivity.available_inertial_sources);
        aggregate.confidence_score = 1.0;
    } else {
        aggregate.details = "Aggregate sensor availability failed:";
        if (connectivity.available_air_data_sources == 0) {
            aggregate.details += " no available air data source";
        }
        if (connectivity.available_inertial_sources == 0) {
            aggregate.details += " no available inertial source";
        }
        aggregate.confidence_score = 0.0;
    }
    aggregate.test_duration_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start_time).count();
    results.push_back(std::move(aggregate));

    for (const auto& source : connectivity.sources) {
        results.push_back(make_source_result(source));
    }
    return results;
}

SensorPeriodicBIT::TestResult SensorPeriodicBIT::runDataValidityCheck(const std::string& sensor_id, 
                                                  const SensorData& data) {
    auto start_time = std::chrono::steady_clock::now();
    
    TestResult result;
    result.test_type = PeriodicTestType::DATA_VALIDITY_CHECK;
    result.sensor_id = sensor_id.empty() ? "sensor_data" : sensor_id;
    result.test_time = start_time;
    
    // Check data validity flags
    int valid_count = 0;
    int total_count = 0;
    
    if (data.airspeed_valid) valid_count++;
    total_count++;
    
    if (data.altitude_valid) valid_count++;
    total_count++;
    
    if (data.attitude_valid) valid_count++;
    total_count++;
    
    if (data.aoa_valid) valid_count++;
    total_count++;
    
    if (data.rates_valid) valid_count++;
    total_count++;
    
    double validity_ratio = (double)valid_count / total_count;
    
    if (validity_ratio < 0.5) {
        result.passed = false;
        result.details = "Low data validity: " + std::to_string(valid_count) + 
                        "/" + std::to_string(total_count);
        result.confidence_score = validity_ratio;
    } else {
        result.passed = true;
        result.details = "Data validity OK: " + std::to_string(valid_count) + 
                        "/" + std::to_string(total_count);
        result.confidence_score = validity_ratio;
    }
    
    auto end_time = std::chrono::steady_clock::now();
    result.test_duration_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    return result;
}

SensorPeriodicBIT::TestResult SensorPeriodicBIT::runRangeVerification(const std::string& sensor_id, 
                                                   const SensorData& data) {
    auto start_time = std::chrono::steady_clock::now();
    
    TestResult result;
    result.test_type = PeriodicTestType::RANGE_VERIFICATION;
    result.sensor_id = sensor_id.empty() ? "sensor_ranges" : sensor_id;
    result.test_time = start_time;
    result.passed = true;
    result.confidence_score = 1.0;
    
    // Use reasonableness bounds to verify ranges
    auto& bounds = sensor_interface_->getReasonablenessBounds();
    
    const auto decision = bounds.evaluateSensorData(data, data, 0.0, data);
    const auto& checks = decision.checks;
    
    std::vector<std::string> failures;
    for (const auto& [param, check] : checks) {
        if (!check.value_in_bounds) {
            failures.push_back(param + ": " + check.failure_reason);
            result.passed = false;
            result.confidence_score *= 0.8;
        }
    }
    
    if (result.passed) {
        result.details = "All sensor values within valid ranges";
    } else {
        result.details = "Range violations: ";
        for (const auto& failure : failures) {
            result.details += failure + "; ";
        }
    }
    
    auto end_time = std::chrono::steady_clock::now();
    result.test_duration_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    return result;
}

SensorPeriodicBIT::TestResult SensorPeriodicBIT::runNoiseAnalysis(const std::string& sensor_id, 
                                               const SensorData& data) {
    auto start_time = std::chrono::steady_clock::now();
    
    TestResult result;
    result.test_type = PeriodicTestType::NOISE_ANALYSIS;
    result.sensor_id = sensor_id.empty() ? "sensor_noise" : sensor_id;
    result.test_time = start_time;
    result.passed = true;
    result.confidence_score = 1.0;
    
    // Store historical data for noise analysis
    auto& historical = historical_data_[result.sensor_id];
    
    if (data.airspeed_valid) {
        historical.recent_values.push_back(data.state.airspeed);
        if (historical.recent_values.size() > HISTORICAL_WINDOW_SIZE) {
            historical.recent_values.erase(historical.recent_values.begin());
        }
        
        if (historical.recent_values.size() >= 10) {
            // Calculate noise (standard deviation)
            double mean = std::accumulate(historical.recent_values.begin(), 
                                        historical.recent_values.end(), 0.0) / 
                         historical.recent_values.size();
            
            double variance = 0.0;
            for (double value : historical.recent_values) {
                variance += std::pow(value - mean, 2);
            }
            variance /= historical.recent_values.size();
            double stddev = std::sqrt(variance);
            
            // Check against baseline
            if (historical.baseline_noise_level == 0.0) {
                historical.baseline_noise_level = stddev;
                historical.baseline_time = start_time;
            } else {
                if (stddev > historical.baseline_noise_level * NOISE_THRESHOLD_MULTIPLIER) {
                    result.passed = false;
                    result.details = "Excessive noise detected: " + 
                                   std::to_string(stddev) + " (baseline: " + 
                                   std::to_string(historical.baseline_noise_level) + ")";
                    result.confidence_score = 0.5;
                } else {
                    result.details = "Noise level acceptable: " + std::to_string(stddev);
                }
            }
        } else {
            result.details = "Insufficient data for noise analysis";
        }
    }
    
    auto end_time = std::chrono::steady_clock::now();
    result.test_duration_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    return result;
}

SensorPeriodicBIT::TestResult SensorPeriodicBIT::runDriftDetection(const std::string& sensor_id, 
                                               const SensorData& data) {
    auto start_time = std::chrono::steady_clock::now();
    
    TestResult result;
    result.test_type = PeriodicTestType::DRIFT_DETECTION;
    result.sensor_id = sensor_id.empty() ? "sensor_drift" : sensor_id;
    result.test_time = start_time;
    result.passed = true;
    result.confidence_score = 1.0;
    
    auto& historical = historical_data_[result.sensor_id];
    
    if (data.altitude_valid) {
        // Set baseline on first run
        if (historical.baseline_value == 0.0) {
            historical.baseline_value = data.state.altitude;
            historical.baseline_time = start_time;
            result.details = "Baseline established: " + std::to_string(historical.baseline_value);
        } else {
            // Check for drift (only meaningful on ground)
            if (data.state.altitude < 100) {  // On ground
                double drift = std::abs(data.state.altitude - historical.baseline_value);
                double drift_percent = (drift / std::abs(historical.baseline_value)) * 100.0;
                
                if (drift_percent > DRIFT_THRESHOLD_PERCENT) {
                    result.passed = false;
                    result.details = "Sensor drift detected: " + 
                                   std::to_string(drift) + " ft (" + 
                                   std::to_string(drift_percent) + "%)";
                    result.confidence_score = 1.0 - (drift_percent / 100.0);
                } else {
                    result.details = "No significant drift: " + std::to_string(drift) + " ft";
                }
            } else {
                result.details = "Drift check skipped (in flight)";
            }
        }
    }
    
    auto end_time = std::chrono::steady_clock::now();
    result.test_duration_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    return result;
}

SensorPeriodicBIT::TestResult SensorPeriodicBIT::runCrossCorrelation(const std::string& sensor_id, 
                                                 const SensorData& data) {
    auto start_time = std::chrono::steady_clock::now();
    
    TestResult result;
    result.test_type = PeriodicTestType::CROSS_CORRELATION;
    result.sensor_id = sensor_id.empty() ? "cross_correlation" : sensor_id;
    result.test_time = start_time;
    result.passed = true;
    result.confidence_score = 1.0;
    
    // Simple cross-correlation checks
    if (data.airspeed_valid && data.altitude_valid) {
        // At high altitude, airspeed should be reasonable
        if (data.state.altitude > 30000 && data.state.airspeed < 200) {
            result.passed = false;
            result.details = "Airspeed too low for altitude: " + 
                           std::to_string(data.state.airspeed) + " kts at " + 
                           std::to_string(data.state.altitude) + " ft";
            result.confidence_score = 0.3;
        } else {
            result.details = "Cross-correlation checks passed";
        }
    }
    
    auto end_time = std::chrono::steady_clock::now();
    result.test_duration_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    return result;
}

SensorPeriodicBIT::TestResult SensorPeriodicBIT::runResponseTimeCheck(const std::string& sensor_id) {
    auto start_time = std::chrono::steady_clock::now();
    
    TestResult result;
    result.test_type = PeriodicTestType::RESPONSE_TIME_CHECK;
    result.sensor_id = sensor_id.empty() ? "response_time" : sensor_id;
    result.test_time = start_time;
    
    // Measure sensor update timing
    auto metrics = sensor_interface_->getPerformanceMetrics();
    
    if (metrics.current_update_rate_hz < SensorInterface::MIN_UPDATE_RATE_HZ) {
        result.passed = false;
        result.details = "Update rate below minimum: " + 
                        std::to_string(metrics.current_update_rate_hz) + " Hz";
        result.confidence_score = metrics.current_update_rate_hz / SensorInterface::MIN_UPDATE_RATE_HZ;
    } else {
        result.passed = true;
        result.details = "Update rate OK: " + std::to_string(metrics.current_update_rate_hz) + " Hz";
        result.confidence_score = 1.0;
    }
    
    auto end_time = std::chrono::steady_clock::now();
    result.test_duration_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    return result;
}

SensorPeriodicBIT::TestResult SensorPeriodicBIT::runCalibrationCheck(const std::string& sensor_id, 
                                                 const SensorData& data) {
    auto start_time = std::chrono::steady_clock::now();
    
    TestResult result;
    result.test_type = PeriodicTestType::CALIBRATION_CHECK;
    result.sensor_id = sensor_id.empty() ? "calibration" : sensor_id;
    result.test_time = start_time;
    
    // Simple calibration check - on ground, sensors should show expected values
    if (data.altitude_valid && data.state.altitude < 100) {  // On ground
        bool calibration_ok = true;
        
        // Check attitude should be near level on ground
        if (data.attitude_valid) {
            if (std::abs(data.state.attitude.pitch) > 10.0 || 
                std::abs(data.state.attitude.roll) > 10.0) {
                calibration_ok = false;
                result.details = "Attitude calibration suspect: pitch=" + 
                               std::to_string(data.state.attitude.pitch) + 
                               ", roll=" + std::to_string(data.state.attitude.roll);
            }
        }
        
        result.passed = calibration_ok;
        result.confidence_score = calibration_ok ? 1.0 : 0.5;
        
        if (calibration_ok && result.details.empty()) {
            result.details = "Calibration checks passed";
        }
    } else {
        result.passed = true;
        result.details = "Calibration check skipped (in flight)";
        result.confidence_score = 1.0;
    }
    
    auto end_time = std::chrono::steady_clock::now();
    result.test_duration_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    return result;
}

void SensorPeriodicBIT::updateSensorHealth(const std::string& sensor_id, const TestResult& result) {
    auto& health = sensor_health_[sensor_id];
    health.sensor_id = sensor_id;
    
    // Update test results
    health.latest_test_results[result.test_type] = result;
    health.last_test_time = result.test_time;
    health.total_tests_run++;
    
    if (result.passed) {
        health.total_tests_passed++;
        health.consecutive_failures = 0;
    } else {
        health.consecutive_failures++;
    }
    
    // Calculate availability
    if (health.total_tests_run > 0) {
        health.availability_percentage = 
            (100.0 * health.total_tests_passed) / health.total_tests_run;
    }
    
    // Calculate overall health score
    health.health_score = calculateHealthScore(health);
    
    // Determine health status
    health.is_healthy = (health.health_score > 0.7) && (health.consecutive_failures < 3);
    
    if (!health.is_healthy) {
        AP_LOG_WARNING(Subsystem::SENSOR_FUSION, 
                      "Sensor " + sensor_id + " health degraded: score=" + 
                      std::to_string(health.health_score));
    }
}

double SensorPeriodicBIT::calculateHealthScore(const SensorHealthStatus& status) const {
    double score = 1.0;
    
    // Factor in test results
    for (const auto& [test_type, result] : status.latest_test_results) {
        score *= result.confidence_score;
    }
    
    // Factor in consecutive failures
    if (status.consecutive_failures > 0) {
        score *= std::max(0.0, 1.0 - (status.consecutive_failures * 0.1));
    }
    
    // Factor in availability
    score *= (status.availability_percentage / 100.0);
    
    return std::max(0.0, std::min(1.0, score));
}

} // namespace ap
