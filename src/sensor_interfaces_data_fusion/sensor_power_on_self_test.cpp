#include "sensor_power_on_self_test.h"
#include "sensor_interface.h"
#include <iostream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <cmath>
#include <exception>

namespace ap {

namespace {

SensorPowerOnSelfTest::TestResult unavailableDiagnostic(
    const std::string& sensor_name,
    SensorPowerOnSelfTest::TestType test_type,
    const std::string& diagnostic_name) {
    using Clock = std::chrono::steady_clock;
    using Milliseconds = std::chrono::duration<double, std::milli>;
    const auto start = Clock::now();
    SensorPowerOnSelfTest::TestResult result{};
    result.test_name = sensor_name + " " + diagnostic_name;
    result.test_type = test_type;
    result.status = SensorPowerOnSelfTest::TestStatus::SKIPPED;
    result.failure_reason = diagnostic_name + " is unavailable";
    result.timestamp = start;
    result.execution_time_ms = Milliseconds(Clock::now() - start).count();
    return result;
}

}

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
    
    using Clock = std::chrono::steady_clock;
    using Milliseconds = std::chrono::duration<double, std::milli>;
    const auto append = [&](TestResult test) {
        switch (test.status) {
            case TestStatus::PASSED:
                ++overall_result.tests_passed;
                break;
            case TestStatus::FAILED:
                ++overall_result.tests_failed;
                break;
            case TestStatus::SKIPPED:
                ++overall_result.tests_skipped;
                break;
            case TestStatus::WARNING:
                ++overall_result.tests_warning;
                break;
            default:
                break;
        }
        overall_result.test_results.push_back(std::move(test));
    };
    const auto record = [&](const std::string& name, TestType type, const auto& inspect) {
        TestResult test{};
        test.test_name = name;
        test.test_type = type;
        test.timestamp = Clock::now();
        test.status = inspect(test) ? TestStatus::PASSED : TestStatus::FAILED;
        test.execution_time_ms = Milliseconds(Clock::now() - test.timestamp).count();
        append(std::move(test));
    };

    const auto bus_sources = sensor_interface.getSensorSourceRuntimeStatus();
    bool communication_test_executed = false;
    bool bus_hardware_tests_satisfied =
        bus_sources.empty() || config_.enable_hardware_status_test;
    if (config_.enable_communication_test) {
        for (const auto& source : bus_sources) {
            communication_test_executed = true;
            record(source.source_id, TestType::COMMUNICATION_TEST, [&](TestResult& test) {
                test.measurements["accepted_samples"] = static_cast<double>(source.accepted_updates);
                if (source.last_update != TimePoint{}) {
                    test.measurements["sample_age_ms"] =
                        Milliseconds(test.timestamp - source.last_update).count();
                }
                if (!source.configured || !source.valid || !source.fresh || source.accepted_updates == 0) {
                    test.failure_reason = "No fresh validated measurement";
                    return false;
                }
                return true;
            });
        }
    }

    std::vector<SensorInterface::SensorBusDiagnosticStatus> bus_diagnostics;
    if (config_.enable_hardware_status_test) {
        bus_diagnostics = sensor_interface.getBusDiagnosticStatuses();
        std::vector<std::string> checked_interfaces;
        for (const auto& source : bus_sources) {
            if (source.interface_name.empty() ||
                std::find(checked_interfaces.begin(), checked_interfaces.end(),
                          source.interface_name) != checked_interfaces.end()) {
                continue;
            }
            checked_interfaces.push_back(source.interface_name);

            TestResult test{};
            test.test_name = source.interface_name + " Hardware Status Test";
            test.test_type = TestType::HARDWARE_STATUS_TEST;
            test.timestamp = Clock::now();
            bool diagnostic_available = false;
            const auto diagnostic = std::find_if(
                bus_diagnostics.begin(), bus_diagnostics.end(),
                [&](const auto& value) {
                    return value.interface_name == source.interface_name;
                });
            if (diagnostic == bus_diagnostics.end()) {
                test.status = TestStatus::FAILED;
                test.failure_reason = "Required bus hardware diagnostic evidence is unavailable";
            } else {
                diagnostic_available = true;
                test.measurements["built_in_test_passed"] =
                    diagnostic->built_in_test_passed ? 1.0 : 0.0;
                test.measurements["healthy"] = diagnostic->healthy ? 1.0 : 0.0;
                const double built_in_test_age_ms =
                    Milliseconds(test.timestamp - diagnostic->built_in_test_checked_at).count();
                const double health_age_ms =
                    Milliseconds(test.timestamp - diagnostic->health_checked_at).count();
                test.measurements["built_in_test_duration_ms"] =
                    diagnostic->built_in_test_duration_ms;
                test.measurements["built_in_test_age_ms"] = built_in_test_age_ms;
                test.measurements["health_age_ms"] = health_age_ms;
                const bool timestamps_valid =
                    diagnostic->built_in_test_checked_at != TimePoint{} &&
                    diagnostic->health_checked_at != TimePoint{} &&
                    diagnostic->built_in_test_checked_at <= diagnostic->health_checked_at &&
                    diagnostic->health_checked_at <= test.timestamp &&
                    built_in_test_age_ms >= 0.0 && health_age_ms >= 0.0;
                const bool health_is_current = timestamps_valid &&
                    health_age_ms <= SensorInterface::MAX_BUS_SOURCE_AGE.count();
                if (diagnostic->built_in_test_passed && diagnostic->healthy &&
                    health_is_current) {
                    test.status = TestStatus::PASSED;
                } else {
                    test.status = TestStatus::FAILED;
                    test.failure_reason = diagnostic->built_in_test_passed
                        ? "Bus hardware is unhealthy or health evidence is stale"
                        : "Bus built in test failed";
                }
                test.execution_time_ms = diagnostic->built_in_test_duration_ms;
            }
            if (!diagnostic_available) {
                test.execution_time_ms = Milliseconds(Clock::now() - test.timestamp).count();
            }
            bus_hardware_tests_satisfied =
                bus_hardware_tests_satisfied && test.status == TestStatus::PASSED;
            append(std::move(test));
        }
    }

    {
        std::lock_guard<std::mutex> interface_lock(sensor_interface.mutex_);
        const auto execute_direct_tests = [&](const auto& sensors) {
            for (const auto& sensor : sensors) {
                const auto sensor_result = executeSensorPOST(*sensor);
                communication_test_executed = communication_test_executed ||
                    std::any_of(sensor_result.test_results.begin(),
                                sensor_result.test_results.end(),
                                [](const TestResult& test) {
                                    return test.test_type == TestType::COMMUNICATION_TEST;
                                });
                for (auto test : sensor_result.test_results) append(std::move(test));
            }
        };
        execute_direct_tests(sensor_interface.air_data_sensors_);
        execute_direct_tests(sensor_interface.inertial_sensors_);
        execute_direct_tests(sensor_interface.weather_radar_sensors_);
        execute_direct_tests(sensor_interface.radio_altimeter_sensors_);
        execute_direct_tests(sensor_interface.windshear_detection_sensors_);
    }

    if (!bus_sources.empty() && config_.enable_cross_check_test) {
        record("Independent sensor paths", TestType::CROSS_CHECK_TEST, [&](TestResult& test) {
            if (!sensor_interface.isRuntimeBusSensorRedundancyCompliant()) {
                test.failure_reason = "Insufficient independent sensor paths";
                return false;
            }
            return true;
        });
    }

    overall_result.end_time = Clock::now();
    overall_result.total_execution_time_ms =
        Milliseconds(overall_result.end_time - overall_result.start_time).count();
    overall_result.tests_run = static_cast<int>(overall_result.test_results.size());
    overall_result.overall_pass = communication_test_executed &&
                                  bus_hardware_tests_satisfied &&
                                  overall_result.tests_failed == 0 &&
                                  overall_result.total_execution_time_ms <= config_.max_total_time_ms;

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
    std::optional<TestResult> communication_result;
    if (config_.enable_communication_test || config_.enable_response_test) {
        communication_result = executeCommunicationTest(sensor);
    }
    if (config_.enable_communication_test) {
        result.test_results.push_back(*communication_result);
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
        result.test_results.push_back(executeResponseTest(
            sensor, communication_result->execution_time_ms,
            communication_result->status == TestStatus::PASSED));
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

    result.end_time = std::chrono::steady_clock::now();
    result.total_execution_time_ms = std::chrono::duration<double, std::milli>(
        result.end_time - result.start_time).count();
    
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
    
    const bool communication_passed = std::any_of(
        result.test_results.begin(), result.test_results.end(),
        [](const TestResult& test) {
            return test.test_type == TestType::COMMUNICATION_TEST &&
                   test.status == TestStatus::PASSED;
        });
    result.overall_pass = communication_passed && result.tests_failed == 0 &&
                          result.total_execution_time_ms <= config_.max_total_time_ms;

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
    
    return last_post_result_.overall_pass && last_post_result_.tests_run > 0 &&
           last_post_result_.tests_failed == 0 && last_post_result_.tests_passed > 0;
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
    using Clock = std::chrono::steady_clock;
    using Milliseconds = std::chrono::duration<double, std::milli>;
    TestResult result{};
    result.test_name = sensor.getName() + " Communication Test";
    result.test_type = TestType::COMMUNICATION_TEST;
    const auto start = Clock::now();
    result.timestamp = start;
    StatusCode status = StatusCode::ERROR_GENERAL;
    TimePoint measurement_time{};
    bool valid = false;
    bool read_threw = false;
    try {
        status = sensor.read();
        if (status == StatusCode::OK) {
            measurement_time = sensor.getLastUpdateTime();
            valid = sensor.isValid();
        }
    } catch (const std::exception& error) {
        read_threw = true;
        result.failure_reason = std::string("Sensor read raised an exception: ") + error.what();
    } catch (...) {
        read_threw = true;
        result.failure_reason = "Sensor read raised an unknown exception";
    }
    const auto end = Clock::now();
    result.execution_time_ms = Milliseconds(end - start).count();
    result.measurements["response_time_ms"] = result.execution_time_ms;
    const bool measurement_timestamp_valid = measurement_time != TimePoint{} &&
        measurement_time <= end &&
        Milliseconds(end - measurement_time).count() <= config_.communication_timeout_ms;
    if (measurement_time != TimePoint{} && measurement_time <= end) {
        result.measurements["measurement_age_ms"] =
            Milliseconds(end - measurement_time).count();
    }

    if (result.execution_time_ms > config_.communication_timeout_ms) {
        result.status = TestStatus::FAILED;
        result.failure_reason = "Sensor read exceeded the communication timeout";
    } else if (read_threw) {
        result.status = TestStatus::FAILED;
    } else if (status != StatusCode::OK) {
        result.status = TestStatus::FAILED;
        result.failure_reason = "Sensor read returned a failure status";
    } else if (!valid) {
        result.status = TestStatus::FAILED;
        result.failure_reason = "Sensor read returned invalid data";
    } else if (!measurement_timestamp_valid) {
        result.status = TestStatus::FAILED;
        result.failure_reason = "Sensor read did not produce a fresh measurement timestamp";
    } else {
        result.status = TestStatus::PASSED;
    }

    return result;
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executeConfigurationTest(Sensor& sensor) {
    return unavailableDiagnostic(sensor.getName(), TestType::CONFIGURATION_TEST,
                                 "Configuration diagnostic");
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executeRangeTest(Sensor& sensor) {
    return unavailableDiagnostic(sensor.getName(), TestType::RANGE_TEST,
                                 "Range diagnostic");
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executeNoiseTest(Sensor& sensor) {
    return unavailableDiagnostic(sensor.getName(), TestType::NOISE_TEST,
                                 "Noise diagnostic");
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executeResponseTest(
    Sensor& sensor,
    double response_time_ms,
    bool communication_passed) {
    TestResult result{};
    result.test_name = sensor.getName() + " Response Time Test";
    result.test_type = TestType::RESPONSE_TEST;
    result.timestamp = std::chrono::steady_clock::now();
    result.measurements["response_time_ms"] = response_time_ms;
    result.execution_time_ms = response_time_ms;

    if (!communication_passed) {
        result.status = TestStatus::FAILED;
        result.failure_reason = "Sensor read failed during response test";
    } else if (response_time_ms <= config_.response_time_threshold_ms) {
        result.status = TestStatus::PASSED;
    } else {
        result.status = TestStatus::FAILED;
        result.failure_reason = "Response time exceeds threshold";
    }
    return result;
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executeCalibrationCheck(Sensor& sensor) {
    return unavailableDiagnostic(sensor.getName(), TestType::CALIBRATION_CHECK,
                                 "Calibration diagnostic");
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executeHardwareStatusTest(Sensor& sensor) {
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();
    TestResult result{};
    result.test_name = sensor.getName() + " Hardware Status Test";
    result.test_type = TestType::HARDWARE_STATUS_TEST;
    result.timestamp = start;
    StatusCode status = StatusCode::ERROR_GENERAL;
    try {
        status = sensor.performHardwareSelfTest();
    } catch (const std::exception& error) {
        result.status = TestStatus::FAILED;
        result.failure_reason = std::string("Hardware self test raised an exception: ") +
                                error.what();
    } catch (...) {
        result.status = TestStatus::FAILED;
        result.failure_reason = "Hardware self test raised an unknown exception";
    }
    if (result.status != TestStatus::FAILED) {
        if (status == StatusCode::OK) {
            result.status = TestStatus::PASSED;
        } else if (status == StatusCode::ERROR_NOT_SUPPORTED) {
            result.status = TestStatus::SKIPPED;
            result.failure_reason = "Sensor hardware self test is unavailable";
        } else {
            result.status = TestStatus::FAILED;
            result.failure_reason = "Sensor hardware self test failed";
        }
    }
    result.execution_time_ms = std::chrono::duration<double, std::milli>(
        Clock::now() - start).count();
    return result;
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executePowerSupplyTest(Sensor& sensor) {
    return unavailableDiagnostic(sensor.getName(), TestType::POWER_SUPPLY_TEST,
                                 "Power supply diagnostic");
}

SensorPowerOnSelfTest::TestResult SensorPowerOnSelfTest::executeTemperatureTest(Sensor& sensor) {
    return unavailableDiagnostic(sensor.getName(), TestType::TEMPERATURE_TEST,
                                 "Temperature diagnostic");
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
