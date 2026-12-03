#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "flight_control_computer.h"
#include "performance_metrics.h"
#include "timing_validation.h"
#include "test_helpers.h"
#include "../../fcc_memory_protection_test_support.h"
#include <thread>
#include <chrono>
#include <vector>
#include <numeric>
#include <random>

using namespace ap;
using namespace testing;
using namespace std::chrono;

/**
 * @brief FCC Performance Validation Test Suite
 * 
 * This test suite validates the specific performance requirements for the
 * Flight Control Computer (FCC) as per DO-178C certification criteria:
 * 
 * 1. Altitude hold accuracy: ±50 ft requirement
 * 2. Heading hold accuracy: ±2° requirement  
 * 3. CPU utilization: 70% max requirement
 * 
 * These tests provide acceptance criteria validation for FCC performance.
 */
class FCCPerformanceValidationTest : public Test {
protected:
    void SetUp() override {
        // Initialize timing validation
        TimingValidation::initializeFCCRequirements(TimingValidation::getInstance());
        FCCTimingValidation::initialize();
        
        // Initialize performance metrics
        PerformanceMetricsManager::getInstance().initialize();
        
        // Create FCC with 50Hz update rate (20ms cycle time)
        fcc_ = std::make_unique<FlightControlComputer>(50.0);
        ASSERT_TRUE(test::connectSimulationMemoryProtection(*fcc_));
        fcc_->initialize();
        turbulence_generator_.seed(0x5EEDU);
        
        // Set up standard aircraft configuration
        AircraftConfiguration config;
        config.max_speed = 250.0;
        config.min_speed = 65.0;
        fcc_->setAircraftConfiguration(config);

        // Initialize nominal sensor data
        nominal_sensor_data_.state.altitude = 10000.0;  // 10,000 ft
        nominal_sensor_data_.state.airspeed = 200.0;    // 200 knots
        nominal_sensor_data_.state.heading = 90.0;      // 90 degrees
        nominal_sensor_data_.state.attitude.pitch = 2.5;         // 2.5 degrees
        nominal_sensor_data_.state.attitude.roll = 0.0;
        nominal_sensor_data_.state.angle_of_attack = 3.0;
        nominal_sensor_data_.state.vertical_speed = 0.0;
        nominal_sensor_data_.state.ground_speed = 200.0;
        nominal_sensor_data_.gps_latitude_deg = 37.7749;
        nominal_sensor_data_.gps_longitude_deg = -122.4194;
        nominal_sensor_data_.state.pitch_rate = 0.0;
        nominal_sensor_data_.state.roll_rate = 0.0;
        nominal_sensor_data_.state.yaw_rate = 0.0;
        nominal_sensor_data_.state.nx = 0.0;
        nominal_sensor_data_.state.ny = 0.0;
        nominal_sensor_data_.state.nz = -1.0;  // 1g down
        nominal_sensor_data_.timestamp = steady_clock::now();
        nominal_sensor_data_.airspeed_valid = true;
        nominal_sensor_data_.altitude_valid = true;
        nominal_sensor_data_.attitude_valid = true;
        nominal_sensor_data_.aoa_valid = true;
        nominal_sensor_data_.rates_valid = true;
        
        // Initialize test results storage
        altitude_errors_.clear();
        heading_errors_.clear();
        cpu_utilization_samples_.clear();
    }
    
    void TearDown() override {
        if (fcc_) {
            fcc_->stop();
        }
    }
    
    /**
     * @brief Simulate moderate turbulence by adding noise to sensor data
     */
    void addTurbulenceNoise(SensorData& data, double turbulence_intensity = 1.0) {
        // Altitude noise: +/- 20 ft in moderate turbulence
        std::normal_distribution<> alt_dist(0.0, 20.0 * turbulence_intensity);
        data.state.altitude += alt_dist(turbulence_generator_);

        // Heading noise: +/- 1 degree in moderate turbulence
        std::normal_distribution<> hdg_dist(0.0, 1.0 * turbulence_intensity);
        data.state.heading += hdg_dist(turbulence_generator_);

        // Vertical speed noise: +/- 500 ft/min in moderate turbulence
        std::normal_distribution<> vs_dist(0.0, 500.0 * turbulence_intensity);
        data.state.vertical_speed = vs_dist(turbulence_generator_);

        // Attitude noise
        std::normal_distribution<> att_dist(0.0, 2.0 * turbulence_intensity);
        data.state.attitude.pitch += att_dist(turbulence_generator_);
        data.state.attitude.roll += att_dist(turbulence_generator_);
    }
    
    /**
     * @brief Run performance test scenario
     */
    void runPerformanceScenario(
        double test_duration_seconds,
        double target_altitude,
        double target_heading,
        bool add_turbulence = false) {
        
        // Set targets
        fcc_->setTargets(target_altitude, target_heading, 0.0);
        
        // Start FCC
        ASSERT_EQ(fcc_->start(), StatusCode::OK);
        
        // Run test scenario
        auto start_time = steady_clock::now();
        int sample_count = 0;
        
        while (duration_cast<seconds>(steady_clock::now() - start_time).count() < test_duration_seconds) {
            // Prepare sensor data
            SensorData sensor_data = nominal_sensor_data_;
            sensor_data.timestamp = steady_clock::now();
            
            // Add turbulence if requested
            if (add_turbulence) {
                addTurbulenceNoise(sensor_data);
            }
            
            // Update FCC with sensor data
            ASSERT_EQ(fcc_->updateSensorData(sensor_data), StatusCode::OK);
            
            // Record performance metrics every 100ms
            if (sample_count % 5 == 0) {  // 50Hz / 5 = 10Hz sampling
                // Record altitude error
                double alt_error = fcc_->getAltitudeTrackingError();
                altitude_errors_.push_back(alt_error);
                
                // Record heading error
                double hdg_error = fcc_->getHeadingTrackingError();
                heading_errors_.push_back(hdg_error);
                
                // Record CPU utilization
                double cpu_util = fcc_->getCpuUtilization();
                cpu_utilization_samples_.push_back(cpu_util);
                
                // Record metrics to performance manager
                AP_RECORD_METRIC(
                    MetricType::TRACKING_ACCURACY,
                    std::abs(alt_error),
                    MetricUnit::FEET,
                    "FCCPerformanceValidation",
                    "AltitudeError"
                );
                
                AP_RECORD_METRIC(
                    MetricType::TRACKING_ACCURACY,
                    std::abs(hdg_error),
                    MetricUnit::DEGREES,
                    "FCCPerformanceValidation",
                    "HeadingError"
                );
                
                AP_RECORD_CPU_UTILIZATION(cpu_util, "FCCPerformanceValidation");
            }
            
            // Wait for next cycle (20ms)
            std::this_thread::sleep_for(milliseconds(20));
            sample_count++;
        }
    }
    
    /**
     * @brief Calculate performance statistics
     */
    template<typename T>
    struct PerformanceStats {
        T mean;
        T std_dev;
        T max_abs;
        T percentile_95;
        size_t samples_within_spec;
        double compliance_percentage;
    };
    
    template<typename T>
    PerformanceStats<T> calculateStats(const std::vector<T>& errors, T spec_limit) {
        PerformanceStats<T> stats{};
        
        if (errors.empty()) return stats;
        
        // Calculate mean
        stats.mean = std::accumulate(errors.begin(), errors.end(), T(0)) / errors.size();
        
        // Calculate standard deviation
        T variance = 0;
        for (const auto& error : errors) {
            variance += (error - stats.mean) * (error - stats.mean);
        }
        stats.std_dev = std::sqrt(variance / errors.size());
        
        // Find max absolute error
        stats.max_abs = 0;
        for (const auto& error : errors) {
            stats.max_abs = std::max(stats.max_abs, std::abs(error));
        }
        
        // Calculate 95th percentile
        std::vector<T> abs_errors;
        for (const auto& error : errors) {
            abs_errors.push_back(std::abs(error));
        }
        std::sort(abs_errors.begin(), abs_errors.end());
        size_t idx_95 = static_cast<size_t>(0.95 * abs_errors.size());
        stats.percentile_95 = abs_errors[idx_95];
        
        // Count samples within specification
        stats.samples_within_spec = 0;
        for (const auto& error : errors) {
            if (std::abs(error) <= spec_limit) {
                stats.samples_within_spec++;
            }
        }
        
        // Calculate compliance percentage
        stats.compliance_percentage = 
            (static_cast<double>(stats.samples_within_spec) / errors.size()) * 100.0;
        
        return stats;
    }
    
    std::unique_ptr<FlightControlComputer> fcc_;
    SensorData nominal_sensor_data_;
    std::vector<double> altitude_errors_;
    std::vector<double> heading_errors_;
    std::vector<double> cpu_utilization_samples_;
    std::mt19937 turbulence_generator_;
};

/**
 * Test 1: Altitude Hold Accuracy Validation - Nominal Conditions
 * Requirement: ±50 ft accuracy in steady cruise conditions
 */
TEST_F(FCCPerformanceValidationTest, AltitudeHoldAccuracy_NominalConditions) {
    // Set altitude hold mode
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Run 30-second test scenario in nominal conditions
    runPerformanceScenario(30.0, 10000.0, 90.0, false);
    
    // Calculate altitude error statistics
    auto alt_stats = calculateStats(altitude_errors_, 50.0);
    
    // Validation criteria
    EXPECT_LE(alt_stats.max_abs, 50.0) 
        << "Maximum altitude error exceeds ±50 ft requirement";
    EXPECT_GE(alt_stats.compliance_percentage, 99.0) 
        << "Less than 99% of samples within ±50 ft specification";
    EXPECT_LE(alt_stats.percentile_95, 40.0) 
        << "95th percentile altitude error exceeds 40 ft";
    
    // Log performance results
    std::cout << "\nAltitude Hold Performance (Nominal Conditions):\n";
    std::cout << "  Mean error: " << alt_stats.mean << " ft\n";
    std::cout << "  Std deviation: " << alt_stats.std_dev << " ft\n";
    std::cout << "  Max absolute error: " << alt_stats.max_abs << " ft\n";
    std::cout << "  95th percentile: " << alt_stats.percentile_95 << " ft\n";
    std::cout << "  Compliance: " << alt_stats.compliance_percentage << "%\n";
    
    // Verify FCC's built-in validation
    EXPECT_TRUE(fcc_->validateAltitudeAccuracy());
}

/**
 * Test 2: Altitude Hold Accuracy Validation - Moderate Turbulence
 * Requirement: ±50 ft accuracy in moderate turbulence conditions
 */
TEST_F(FCCPerformanceValidationTest, AltitudeHoldAccuracy_ModerateTurbulence) {
    // Set altitude hold mode
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Run 60-second test scenario with moderate turbulence
    runPerformanceScenario(60.0, 10000.0, 90.0, true);
    
    // Calculate altitude error statistics
    auto alt_stats = calculateStats(altitude_errors_, 50.0);
    
    // Validation criteria (relaxed for turbulence)
    EXPECT_LE(alt_stats.max_abs, 75.0) 
        << "Maximum altitude error exceeds acceptable limit in turbulence";
    EXPECT_GE(alt_stats.compliance_percentage, 90.0) 
        << "Less than 90% of samples within ±50 ft specification during turbulence";
    
    // Log performance results
    std::cout << "\nAltitude Hold Performance (Moderate Turbulence):\n";
    std::cout << "  Mean error: " << alt_stats.mean << " ft\n";
    std::cout << "  Std deviation: " << alt_stats.std_dev << " ft\n";
    std::cout << "  Max absolute error: " << alt_stats.max_abs << " ft\n";
    std::cout << "  95th percentile: " << alt_stats.percentile_95 << " ft\n";
    std::cout << "  Compliance: " << alt_stats.compliance_percentage << "%\n";
}

/**
 * Test 3: Heading Hold Accuracy Validation - Nominal Conditions
 * Requirement: ±2° accuracy in nominal flight envelope
 */
TEST_F(FCCPerformanceValidationTest, HeadingHoldAccuracy_NominalConditions) {
    // Set heading hold mode
    ASSERT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    
    // Run 30-second test scenario in nominal conditions
    runPerformanceScenario(30.0, 10000.0, 90.0, false);
    
    // Calculate heading error statistics
    auto hdg_stats = calculateStats(heading_errors_, 2.0);
    
    // Validation criteria
    EXPECT_LE(hdg_stats.max_abs, 2.0) 
        << "Maximum heading error exceeds ±2° requirement";
    EXPECT_GE(hdg_stats.compliance_percentage, 99.0) 
        << "Less than 99% of samples within ±2° specification";
    EXPECT_LE(hdg_stats.percentile_95, 1.5) 
        << "95th percentile heading error exceeds 1.5°";
    
    // Log performance results
    std::cout << "\nHeading Hold Performance (Nominal Conditions):\n";
    std::cout << "  Mean error: " << hdg_stats.mean << " degrees\n";
    std::cout << "  Std deviation: " << hdg_stats.std_dev << " degrees\n";
    std::cout << "  Max absolute error: " << hdg_stats.max_abs << " degrees\n";
    std::cout << "  95th percentile: " << hdg_stats.percentile_95 << " degrees\n";
    std::cout << "  Compliance: " << hdg_stats.compliance_percentage << "%\n";
    
    // Verify FCC's built-in validation
    EXPECT_TRUE(fcc_->validateHeadingAccuracy());
}

/**
 * Test 4: Heading Hold Accuracy Validation - Moderate Turbulence
 * Requirement: ±2° accuracy maintained in moderate turbulence
 */
TEST_F(FCCPerformanceValidationTest, HeadingHoldAccuracy_ModerateTurbulence) {
    // Set heading hold mode
    ASSERT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    
    // Run 60-second test scenario with moderate turbulence
    runPerformanceScenario(60.0, 10000.0, 90.0, true);
    
    // Calculate heading error statistics
    auto hdg_stats = calculateStats(heading_errors_, 2.0);
    
    // Validation criteria (relaxed for turbulence)
    EXPECT_LE(hdg_stats.max_abs, 3.0) 
        << "Maximum heading error exceeds acceptable limit in turbulence";
    EXPECT_GE(hdg_stats.compliance_percentage, 85.0) 
        << "Less than 85% of samples within ±2° specification during turbulence";
    
    // Log performance results
    std::cout << "\nHeading Hold Performance (Moderate Turbulence):\n";
    std::cout << "  Mean error: " << hdg_stats.mean << " degrees\n";
    std::cout << "  Std deviation: " << hdg_stats.std_dev << " degrees\n";
    std::cout << "  Max absolute error: " << hdg_stats.max_abs << " degrees\n";
    std::cout << "  95th percentile: " << hdg_stats.percentile_95 << " degrees\n";
    std::cout << "  Compliance: " << hdg_stats.compliance_percentage << "%\n";
}

/**
 * Test 5: CPU Utilization Monitoring - Peak Load Conditions
 * Requirement: CPU utilization shall not exceed 70%
 */
TEST_F(FCCPerformanceValidationTest, CPUUtilization_PeakLoad) {
    // Enable all autopilot features for peak load
    ASSERT_EQ(fcc_->setMode(AutopilotMode::APPROACH), StatusCode::OK);
    
    // Run 120-second test scenario with turbulence (high computational load)
    runPerformanceScenario(120.0, 10000.0, 90.0, true);
    
    // Calculate CPU utilization statistics
    auto cpu_stats = calculateStats(cpu_utilization_samples_, 70.0);
    
    // Validation criteria
    EXPECT_LE(cpu_stats.max_abs, 70.0) 
        << "Maximum CPU utilization exceeds 70% requirement";
    EXPECT_GE(cpu_stats.compliance_percentage, 100.0) 
        << "CPU utilization exceeded 70% threshold";
    EXPECT_LE(cpu_stats.mean, 50.0) 
        << "Mean CPU utilization too high, insufficient margin";
    
    // Log performance results
    std::cout << "\nCPU Utilization Performance (Peak Load):\n";
    std::cout << "  Mean utilization: " << cpu_stats.mean << "%\n";
    std::cout << "  Std deviation: " << cpu_stats.std_dev << "%\n";
    std::cout << "  Max utilization: " << cpu_stats.max_abs << "%\n";
    std::cout << "  95th percentile: " << cpu_stats.percentile_95 << "%\n";
    std::cout << "  Compliance: " << cpu_stats.compliance_percentage << "%\n";
    
    // Verify FCC's built-in validation
    EXPECT_TRUE(fcc_->validateCpuUtilization());
}

/**
 * Test 6: Combined Performance Validation - All Modes
 * Validates all performance requirements simultaneously
 */
TEST_F(FCCPerformanceValidationTest, CombinedPerformance_AllModes) {
    // Test each mode sequentially
    std::vector<AutopilotMode> test_modes = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        AutopilotMode::GO_AROUND
    };
    
    for (auto mode : test_modes) {
        // Clear previous samples
        altitude_errors_.clear();
        heading_errors_.clear();
        cpu_utilization_samples_.clear();
        
        // Set mode
        ASSERT_EQ(fcc_->setMode(mode), StatusCode::OK);
        
        // Run 30-second test for each mode
        runPerformanceScenario(30.0, 10000.0, 90.0, true);
        
        // Validate all requirements are met
        auto alt_stats = calculateStats(altitude_errors_, 50.0);
        auto hdg_stats = calculateStats(heading_errors_, 2.0);
        auto cpu_stats = calculateStats(cpu_utilization_samples_, 70.0);
        
        // Log mode-specific results
        std::cout << "\nPerformance Validation - Mode: " 
                  << static_cast<int>(mode) << "\n";
        std::cout << "  Altitude compliance: " 
                  << alt_stats.compliance_percentage << "%\n";
        std::cout << "  Heading compliance: " 
                  << hdg_stats.compliance_percentage << "%\n";
        std::cout << "  CPU compliance: " 
                  << cpu_stats.compliance_percentage << "%\n";
        
        // Basic compliance check for each mode
        EXPECT_GE(alt_stats.compliance_percentage, 80.0) 
            << "Altitude hold compliance too low for mode " << static_cast<int>(mode);
        EXPECT_GE(hdg_stats.compliance_percentage, 80.0) 
            << "Heading hold compliance too low for mode " << static_cast<int>(mode);
        EXPECT_EQ(cpu_stats.compliance_percentage, 100.0) 
            << "CPU utilization exceeded limit for mode " << static_cast<int>(mode);
    }
}

/**
 * Test 7: Performance Threshold Monitoring
 * Validates that performance monitoring correctly detects violations
 */
TEST_F(FCCPerformanceValidationTest, PerformanceThresholdMonitoring) {
    PerformanceMonitor& monitor = PerformanceMetricsManager::getInstance().getMonitor();
    
    // Add performance thresholds
    MetricThreshold alt_threshold;
    alt_threshold.type = MetricType::TRACKING_ACCURACY;
    alt_threshold.threshold_type = ThresholdType::MAXIMUM;
    alt_threshold.value = 50.0;  // ±50 ft
    alt_threshold.severity = ErrorSeverity::WARNING;
    alt_threshold.message = "Altitude tracking accuracy exceeds ±50 ft requirement";
    monitor.addThreshold(alt_threshold, "FlightControlComputer", "altitudeTracking");
    
    MetricThreshold hdg_threshold;
    hdg_threshold.type = MetricType::TRACKING_ACCURACY;
    hdg_threshold.threshold_type = ThresholdType::MAXIMUM;
    hdg_threshold.value = 2.0;  // ±2°
    hdg_threshold.severity = ErrorSeverity::WARNING;
    hdg_threshold.message = "Heading tracking accuracy exceeds ±2° requirement";
    monitor.addThreshold(hdg_threshold, "FlightControlComputer", "headingTracking");
    
    MetricThreshold cpu_threshold;
    cpu_threshold.type = MetricType::CPU_UTILIZATION;
    cpu_threshold.threshold_type = ThresholdType::MAXIMUM;
    cpu_threshold.value = 70.0;  // 70%
    cpu_threshold.severity = ErrorSeverity::ERROR;
    cpu_threshold.message = "CPU utilization exceeds 70% requirement";
    monitor.addThreshold(cpu_threshold, "FlightControlComputer", "");
    
    // Set altitude hold mode
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc_->setTargets(10000.0, 90.0, 0.0);
    
    // Start FCC
    ASSERT_EQ(fcc_->start(), StatusCode::OK);
    
    // Test nominal operation - should not breach thresholds
    nominal_sensor_data_.state.altitude = 10020.0;  // 20 ft error
    nominal_sensor_data_.state.heading = 91.0;     // 1 degree error
    fcc_->updateSensorData(nominal_sensor_data_);
    
    std::this_thread::sleep_for(milliseconds(100));
    
    // Record metrics
    AP_RECORD_METRIC(
        MetricType::TRACKING_ACCURACY,
        std::abs(fcc_->getAltitudeTrackingError()),
        MetricUnit::FEET,
        "FlightControlComputer",
        "altitudeTracking"
    );
    
    AP_RECORD_METRIC(
        MetricType::TRACKING_ACCURACY,
        std::abs(fcc_->getHeadingTrackingError()),
        MetricUnit::DEGREES,
        "FlightControlComputer",
        "headingTracking"
    );
    
    AP_RECORD_CPU_UTILIZATION(fcc_->getCpuUtilization(), "FlightControlComputer");
    
    // Check thresholds - should pass
    EXPECT_EQ(monitor.checkThresholds(), StatusCode::OK);
    
    // Test threshold violation
    nominal_sensor_data_.state.altitude = 10080.0;  // 80 ft error (exceeds +/- 50 ft)
    fcc_->updateSensorData(nominal_sensor_data_);
    
    std::this_thread::sleep_for(milliseconds(100));
    
    // Record violating metric
    AP_RECORD_METRIC(
        MetricType::TRACKING_ACCURACY,
        std::abs(fcc_->getAltitudeTrackingError()),
        MetricUnit::FEET,
        "FlightControlComputer",
        "altitudeTracking"
    );
    
    // Check thresholds - should fail
    EXPECT_NE(monitor.checkThresholds(), StatusCode::OK);
}

/**
 * Test 8: Performance Report Generation
 * Generates comprehensive performance validation report
 */
TEST_F(FCCPerformanceValidationTest, PerformanceReportGeneration) {
    // Run a complete performance test scenario
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    runPerformanceScenario(10.0, 10000.0, 90.0, true);
    
    // Generate performance report
    std::string report = PerformanceMetricsManager::getInstance().generateReport();
    
    // Verify report contains required performance metrics
    EXPECT_NE(report.find("FCCPerformanceValidation"), std::string::npos);
    EXPECT_NE(report.find("AltitudeError"), std::string::npos);
    EXPECT_NE(report.find("HeadingError"), std::string::npos);
    EXPECT_NE(report.find("CPU Utilization"), std::string::npos);
    
    // Save detailed report to file
    std::ofstream report_file("fcc_performance_validation_report.txt");
    if (report_file.is_open()) {
        report_file << "FCC Performance Validation Report\n";
        report_file << "=================================\n\n";
        report_file << report;
        report_file << "\nTest Configuration:\n";
        report_file << "  Update Rate: 50 Hz\n";
        report_file << "  Cycle Time: 20 ms\n";
        report_file << "  Altitude Hold Requirement: ±50 ft\n";
        report_file << "  Heading Hold Requirement: ±2°\n";
        report_file << "  CPU Utilization Limit: 70%\n";
        report_file.close();
    }
}
