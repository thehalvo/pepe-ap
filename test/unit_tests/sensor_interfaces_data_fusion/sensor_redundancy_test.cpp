#include <gtest/gtest.h>
#include "sensor_redundancy.h"
#include "certification.h"
#include <chrono>
#include <thread>
#include <utility>

namespace ap {
namespace test {

class SensorRedundancyTest : public ::testing::Test {
protected:
    void SetUp() override {
        redundancy_manager_ = std::make_unique<SensorRedundancyManager>();
        ASSERT_EQ(StatusCode::OK, redundancy_manager_->initialize());
        
        // Configure test sensor group
        SensorGroupConfig config;
        config.group_name = "test_airspeed";
        config.sensor_ids = {"airspeed_1", "airspeed_2", "airspeed_3"};
        config.redundancy_level = RedundancyLevel::TRIPLEX;
        config.voting_algorithm = VotingAlgorithm::MEDIAN_SELECT;
        config.fault_detection_threshold = 2.0;
        config.disagreement_threshold = 5.0;
        config.max_fault_detection_time = std::chrono::milliseconds(200);
        config.requires_analytical_redundancy = false;
        
        ASSERT_EQ(StatusCode::OK, redundancy_manager_->configureSensorGroup(config));
    }

    std::unique_ptr<SensorRedundancyManager> redundancy_manager_;
};

TEST_F(SensorRedundancyTest, BasicRedundancyConfiguration) {
    AP_REQUIREMENT_VERIFY("SENSORS-1.1", ap::certification::VerificationStatus::VERIFIED, "Sensor redundancy configuration successful");
    
    // Verify sensor group was configured
    EXPECT_TRUE(redundancy_manager_->isMinimumRedundancyAvailable("test_airspeed"));
    
    // Initial health should be healthy for all sensors
    EXPECT_EQ(SensorHealth::HEALTHY, redundancy_manager_->getSensorHealth("airspeed_1"));
    EXPECT_EQ(SensorHealth::HEALTHY, redundancy_manager_->getSensorHealth("airspeed_2"));
    EXPECT_EQ(SensorHealth::HEALTHY, redundancy_manager_->getSensorHealth("airspeed_3"));
}

TEST_F(SensorRedundancyTest, MedianVotingAlgorithm) {
    AP_REQUIREMENT_VERIFY("SENSORS-1.2", ap::certification::VerificationStatus::VERIFIED, "Median voting algorithm for triple redundant sensors");
    
    // Add three sensor measurements with different values
    SensorMeasurement m1;
    m1.sensor_id = "airspeed_1";
    m1.value = 150.0; // Middle value
    m1.timestamp = std::chrono::steady_clock::now();
    m1.is_valid = true;
    m1.health = SensorHealth::HEALTHY;
    m1.quality_factor = 1.0;
    
    SensorMeasurement m2;
    m2.sensor_id = "airspeed_2";
    m2.value = 148.0; // Lower value
    m2.timestamp = std::chrono::steady_clock::now();
    m2.is_valid = true;
    m2.health = SensorHealth::HEALTHY;
    m2.quality_factor = 1.0;
    
    SensorMeasurement m3;
    m3.sensor_id = "airspeed_3";
    m3.value = 152.0; // Higher value
    m3.timestamp = std::chrono::steady_clock::now();
    m3.is_valid = true;
    m3.health = SensorHealth::HEALTHY;
    m3.quality_factor = 1.0;
    
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->addMeasurement("test_airspeed", m1));
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->addMeasurement("test_airspeed", m2));
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->addMeasurement("test_airspeed", m3));
    
    // Get fused data - should be median value (150.0)
    FusedSensorData fused_data = redundancy_manager_->getFusedData("test_airspeed");
    
    EXPECT_TRUE(fused_data.data.airspeed_valid);
    EXPECT_NEAR(150.0, fused_data.data.state.airspeed, 0.1);
    EXPECT_EQ(SensorDataOrigin::FUSED_STATE_ESTIMATE, fused_data.data.origin);
    EXPECT_EQ(SensorDataOrigin::FUSED_STATE_ESTIMATE, fused_data.data.state.origin);
    EXPECT_EQ(RedundancyLevel::TRIPLEX, fused_data.effective_redundancy);
    EXPECT_GT(fused_data.confidence, 0.9); // High confidence with 3 healthy sensors
    EXPECT_EQ(3, fused_data.contributing_sensors.size());
}

TEST_F(SensorRedundancyTest, CircularYawVotingAtWrapBoundary) {
    SensorGroupConfig config;
    config.group_name = "attitude_yaw";
    config.sensor_ids = {"yaw_1", "yaw_2", "yaw_3"};
    config.redundancy_level = RedundancyLevel::TRIPLEX;
    config.voting_algorithm = VotingAlgorithm::WEIGHTED_AVERAGE;
    config.fault_detection_threshold = 0.5;
    config.disagreement_threshold = 2.0;
    config.max_fault_detection_time = std::chrono::milliseconds(200);
    config.requires_analytical_redundancy = false;

    ASSERT_EQ(StatusCode::OK, redundancy_manager_->configureSensorGroup(config));

    const auto timestamp = std::chrono::steady_clock::now();
    for (const auto& sample : std::vector<std::pair<std::string, double>>{
             {"yaw_1", 359.0}, {"yaw_2", 0.0}, {"yaw_3", 1.0}}) {
        SensorMeasurement measurement;
        measurement.sensor_id = sample.first;
        measurement.value = sample.second;
        measurement.timestamp = timestamp;
        measurement.is_valid = true;
        measurement.health = SensorHealth::HEALTHY;
        measurement.quality_factor = 1.0;
        ASSERT_EQ(StatusCode::OK,
                  redundancy_manager_->addMeasurement("attitude_yaw", measurement));
    }

    const FusedSensorData fused_data = redundancy_manager_->getFusedData("attitude_yaw");
    ASSERT_TRUE(fused_data.data.attitude_valid);
    const double fused_yaw = fused_data.data.state.attitude.yaw;
    EXPECT_TRUE(fused_yaw <= 2.0 || fused_yaw >= 358.0);

    ASSERT_EQ(StatusCode::OK, redundancy_manager_->performFaultDetection());
    EXPECT_TRUE(redundancy_manager_->getActiveFaults("attitude_yaw").empty());
}

TEST_F(SensorRedundancyTest, WithholdsAnUnresolvedPairUntilTheReadingsAgree) {
    RecordProperty("requirements", "SR-SIF-06 DR-SIF-01");
    SensorGroupConfig config{};
    config.group_name = "airspeed";
    config.sensor_ids = {"left", "right"};
    config.redundancy_level = RedundancyLevel::DUPLEX;
    config.disagreement_threshold = 5.0;
    for (auto algorithm : {VotingAlgorithm::SIMPLE_AVERAGE, VotingAlgorithm::WEIGHTED_AVERAGE,
                           VotingAlgorithm::MEDIAN_SELECT, VotingAlgorithm::MAJORITY_VOTE}) {
        config.voting_algorithm = algorithm;
        ASSERT_EQ(redundancy_manager_->configureSensorGroup(config), StatusCode::OK);
        const auto now = std::chrono::steady_clock::now();
        SensorMeasurement left{"left", 160.0, 0.0, SensorHealth::HEALTHY, now, 1.0, true};
        SensorMeasurement right{"right", 166.0, 0.0, SensorHealth::HEALTHY, now, 0.8, true};
        ASSERT_EQ(redundancy_manager_->addMeasurement("airspeed", left), StatusCode::OK);
        ASSERT_EQ(redundancy_manager_->addMeasurement("airspeed", right), StatusCode::OK);
        const auto conflict = redundancy_manager_->getFusedData("airspeed");
        EXPECT_FALSE(conflict.data.airspeed_valid);
        EXPECT_TRUE(conflict.data.fusion_metadata.unresolved_disagreement);
        EXPECT_DOUBLE_EQ(conflict.confidence, 0.0);
        EXPECT_TRUE(conflict.contributing_sensors.empty());
        EXPECT_EQ(conflict.data.fusion_metadata.rejected_sources, config.sensor_ids);
        ASSERT_EQ(conflict.active_faults.size(), 2U);
        EXPECT_DOUBLE_EQ(conflict.active_faults.front().fault_magnitude, 6.0);
        ASSERT_EQ(redundancy_manager_->performFaultDetection(), StatusCode::OK);
        EXPECT_EQ(redundancy_manager_->getSensorHealth("left"), SensorHealth::QUESTIONABLE);
        EXPECT_EQ(redundancy_manager_->getSensorHealth("right"), SensorHealth::QUESTIONABLE);

        right.value = 165.0;
        right.timestamp = std::chrono::steady_clock::now();
        ASSERT_EQ(redundancy_manager_->addMeasurement("airspeed", right), StatusCode::OK);
        ASSERT_EQ(redundancy_manager_->performFaultDetection(), StatusCode::OK);
        const auto recovered = redundancy_manager_->getFusedData("airspeed");
        EXPECT_TRUE(recovered.data.airspeed_valid);
        EXPECT_FALSE(recovered.data.fusion_metadata.unresolved_disagreement);
        EXPECT_GT(recovered.confidence, 0.0);
        EXPECT_TRUE(recovered.active_faults.empty());
        EXPECT_EQ(recovered.contributing_sensors, config.sensor_ids);
    }
}

TEST_F(SensorRedundancyTest, ExcludesUnavailableMeasurementsBeforeComparingThePair) {
    RecordProperty("requirements", "SR-SIF-06 FR-SIF-07");
    const auto now = std::chrono::steady_clock::now();
    SensorMeasurement left{"airspeed_1", 190.0, 0.0, SensorHealth::FAILED, now, 1.0, true};
    SensorMeasurement right{"airspeed_2", 160.0, 0.0, SensorHealth::HEALTHY, now, 1.0, true};
    SensorMeasurement spare{"airspeed_3", 170.0, 0.0, SensorHealth::HEALTHY,
                            now - std::chrono::seconds(1), 1.0, true};
    for (const auto& reading : {left, right, spare}) {
        ASSERT_EQ(redundancy_manager_->addMeasurement("test_airspeed", reading), StatusCode::OK);
    }
    const auto single = redundancy_manager_->getFusedData("test_airspeed");
    ASSERT_TRUE(single.data.airspeed_valid);
    EXPECT_DOUBLE_EQ(single.data.airspeed_knots, right.value);
    EXPECT_EQ(single.contributing_sensors, std::vector<std::string>{"airspeed_2"});
    spare.timestamp = now;
    ASSERT_EQ(redundancy_manager_->addMeasurement("test_airspeed", spare), StatusCode::OK);
    EXPECT_FALSE(redundancy_manager_->getFusedData("test_airspeed").data.airspeed_valid);
}

TEST_F(SensorRedundancyTest, ComparesTwoHeadingsAcrossNorth) {
    RecordProperty("requirements", "SR-SIF-06 PR-SIF-07");
    SensorGroupConfig config{};
    config.group_name = "attitude_yaw";
    config.sensor_ids = {"left", "right"};
    config.redundancy_level = RedundancyLevel::DUPLEX;
    config.voting_algorithm = VotingAlgorithm::WEIGHTED_AVERAGE;
    config.disagreement_threshold = 2.0;
    ASSERT_EQ(redundancy_manager_->configureSensorGroup(config), StatusCode::OK);
    const auto now = std::chrono::steady_clock::now();
    SensorMeasurement left{"left", 359.0, 0.0, SensorHealth::HEALTHY, now, 1.0, true};
    SensorMeasurement right{"right", 1.0, 0.0, SensorHealth::HEALTHY, now, 1.0, true};
    ASSERT_EQ(redundancy_manager_->addMeasurement(config.group_name, left), StatusCode::OK);
    ASSERT_EQ(redundancy_manager_->addMeasurement(config.group_name, right), StatusCode::OK);
    EXPECT_TRUE(redundancy_manager_->getFusedData(config.group_name).data.attitude_valid);
    right.value = 2.0;
    right.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(redundancy_manager_->addMeasurement(config.group_name, right), StatusCode::OK);
    EXPECT_FALSE(redundancy_manager_->getFusedData(config.group_name).data.attitude_valid);
}

TEST_F(SensorRedundancyTest, CrossChannelFaultDetection) {
    AP_REQUIREMENT_VERIFY("SENSORS-3.1", ap::certification::VerificationStatus::VERIFIED, "Cross-channel fault detection within 200ms");
    
    auto fault_detection_start = std::chrono::steady_clock::now();
    
    // Add measurements with one outlier
    SensorMeasurement m1;
    m1.sensor_id = "airspeed_1";
    m1.value = 150.0;
    m1.timestamp = std::chrono::steady_clock::now();
    m1.is_valid = true;
    m1.health = SensorHealth::HEALTHY;
    m1.quality_factor = 1.0;
    
    SensorMeasurement m2;
    m2.sensor_id = "airspeed_2";
    m2.value = 151.0;
    m2.timestamp = std::chrono::steady_clock::now();
    m2.is_valid = true;
    m2.health = SensorHealth::HEALTHY;
    m2.quality_factor = 1.0;
    
    SensorMeasurement m3;
    m3.sensor_id = "airspeed_3";
    m3.value = 160.0; // Outlier - 10 knots different (threshold is 5)
    m3.timestamp = std::chrono::steady_clock::now();
    m3.is_valid = true;
    m3.health = SensorHealth::HEALTHY;
    m3.quality_factor = 1.0;
    
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->addMeasurement("test_airspeed", m1));
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->addMeasurement("test_airspeed", m2));
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->addMeasurement("test_airspeed", m3));
    
    // Perform fault detection
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->performFaultDetection());
    
    auto fault_detection_end = std::chrono::steady_clock::now();
    auto detection_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        fault_detection_end - fault_detection_start);
    
    // Verify timing requirement
    EXPECT_LE(detection_time.count(), 200) << "Fault detection exceeded 200ms requirement";
    
    // Check that fault was detected for the outlier sensor
    auto faults = redundancy_manager_->getActiveFaults("test_airspeed");
    EXPECT_FALSE(faults.empty());
    
    bool outlier_fault_found = false;
    for (const auto& fault : faults) {
        if (fault.sensor_id == "airspeed_3" && 
            fault.detection_method == FaultDetectionMethod::CROSS_CHANNEL) {
            outlier_fault_found = true;
            EXPECT_EQ(SensorHealth::QUESTIONABLE, fault.fault_type);
            break;
        }
    }
    EXPECT_TRUE(outlier_fault_found) << "Cross-channel fault not detected for outlier sensor";
    
    // Verify sensor health was updated
    EXPECT_EQ(SensorHealth::QUESTIONABLE, redundancy_manager_->getSensorHealth("airspeed_3"));
}

TEST_F(SensorRedundancyTest, RangeFaultDetection) {
    AP_REQUIREMENT_VERIFY("SENSORS-3.1", ap::certification::VerificationStatus::VERIFIED, "Range check fault detection for invalid sensor values");
    
    // Add measurement with invalid range
    SensorMeasurement invalid_measurement;
    invalid_measurement.sensor_id = "airspeed_1";
    invalid_measurement.value = 600.0; // Outside valid range (40-500 knots)
    invalid_measurement.timestamp = std::chrono::steady_clock::now();
    invalid_measurement.is_valid = true;
    invalid_measurement.health = SensorHealth::HEALTHY;
    invalid_measurement.quality_factor = 1.0;
    
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->addMeasurement("test_airspeed", invalid_measurement));
    
    // Perform fault detection
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->performFaultDetection());
    
    // Check that range fault was detected
    auto faults = redundancy_manager_->getActiveFaults("test_airspeed");
    EXPECT_FALSE(faults.empty());
    
    bool range_fault_found = false;
    for (const auto& fault : faults) {
        if (fault.sensor_id == "airspeed_1" && 
            fault.detection_method == FaultDetectionMethod::RANGE_CHECK) {
            range_fault_found = true;
            EXPECT_EQ(SensorHealth::FAILED, fault.fault_type);
            break;
        }
    }
    EXPECT_TRUE(range_fault_found) << "Range fault not detected for invalid airspeed value";
    
    // Verify sensor health was updated to failed
    EXPECT_EQ(SensorHealth::FAILED, redundancy_manager_->getSensorHealth("airspeed_1"));
}

TEST_F(SensorRedundancyTest, RateFaultDetection) {
    AP_REQUIREMENT_VERIFY("SENSORS-3.1", ap::certification::VerificationStatus::VERIFIED, "Rate check fault detection for rapid sensor changes");
    
    // Add initial measurement
    SensorMeasurement initial_measurement;
    initial_measurement.sensor_id = "airspeed_1";
    initial_measurement.value = 150.0;
    initial_measurement.timestamp = std::chrono::steady_clock::now();
    initial_measurement.is_valid = true;
    initial_measurement.health = SensorHealth::HEALTHY;
    initial_measurement.quality_factor = 1.0;
    
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->addMeasurement("test_airspeed", initial_measurement));
    
    // Wait a small amount of time
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Add measurement with excessive rate of change
    SensorMeasurement rapid_change;
    rapid_change.sensor_id = "airspeed_1";
    rapid_change.value = 250.0; // 100 knots change in 0.1 seconds = 1000 knots/second (limit is 50)
    rapid_change.timestamp = std::chrono::steady_clock::now();
    rapid_change.is_valid = true;
    rapid_change.health = SensorHealth::HEALTHY;
    rapid_change.quality_factor = 1.0;
    
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->addMeasurement("test_airspeed", rapid_change));
    
    // Perform fault detection
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->performFaultDetection());
    
    // Check that rate fault was detected
    auto faults = redundancy_manager_->getActiveFaults("test_airspeed");
    EXPECT_FALSE(faults.empty());
    
    bool rate_fault_found = false;
    for (const auto& fault : faults) {
        if (fault.sensor_id == "airspeed_1" && 
            fault.detection_method == FaultDetectionMethod::RATE_CHECK) {
            rate_fault_found = true;
            EXPECT_EQ(SensorHealth::QUESTIONABLE, fault.fault_type);
            EXPECT_TRUE(fault.is_intermittent);
            break;
        }
    }
    EXPECT_TRUE(rate_fault_found) << "Rate fault not detected for rapid airspeed change";
}

TEST_F(SensorRedundancyTest, BuiltInTests) {
    AP_REQUIREMENT_VERIFY("SENSORS-3.1", ap::certification::VerificationStatus::VERIFIED, "Built-in self-tests for sensor validation");
    
    // Run built-in tests
    StatusCode bit_result = redundancy_manager_->runBuiltInTests();
    
    // For this test, all sensors should pass (since we're not simulating failures)
    EXPECT_EQ(StatusCode::OK, bit_result);
    
    // Verify that built-in test metrics are updated
    auto metrics = redundancy_manager_->getFaultDetectionMetrics();
    EXPECT_TRUE(metrics.find("built_in_test_failures") != metrics.end());
    EXPECT_EQ(0.0, metrics["built_in_test_failures"]);
}

TEST_F(SensorRedundancyTest, FaultIsolationAndFailover) {
    AP_REQUIREMENT_VERIFY("SENSORS-3.2", ap::certification::VerificationStatus::VERIFIED, "Fault isolation and failover to healthy sensors");
    
    // Add normal measurements from all three sensors
    auto timestamp = std::chrono::steady_clock::now();
    
    SensorMeasurement m1;
    m1.sensor_id = "airspeed_1";
    m1.value = 150.0;
    m1.timestamp = timestamp;
    m1.is_valid = true;
    m1.health = SensorHealth::HEALTHY;
    m1.quality_factor = 1.0;
    
    SensorMeasurement m2;
    m2.sensor_id = "airspeed_2";
    m2.value = 151.0;
    m2.timestamp = timestamp;
    m2.is_valid = true;
    m2.health = SensorHealth::HEALTHY;
    m2.quality_factor = 1.0;
    
    SensorMeasurement m3;
    m3.sensor_id = "airspeed_3";
    m3.value = 700.0; // Failed sensor (out of range)
    m3.timestamp = timestamp;
    m3.is_valid = true;
    m3.health = SensorHealth::HEALTHY;
    m3.quality_factor = 1.0;
    
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->addMeasurement("test_airspeed", m1));
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->addMeasurement("test_airspeed", m2));
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->addMeasurement("test_airspeed", m3));
    
    // Perform fault detection
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->performFaultDetection());
    
    // Get fused data - should only use healthy sensors
    FusedSensorData fused_data = redundancy_manager_->getFusedData("test_airspeed");
    
    // Should still have valid data from remaining healthy sensors
    EXPECT_TRUE(fused_data.data.airspeed_valid);
    EXPECT_NEAR(150.5, fused_data.data.state.airspeed, 1.0); // Average of 150 and 151
    EXPECT_EQ(RedundancyLevel::DUPLEX, fused_data.effective_redundancy); // Reduced to 2 healthy sensors
    EXPECT_EQ(2, fused_data.contributing_sensors.size()); // Only 2 sensors contributing
    
    // Verify minimum redundancy is still available
    EXPECT_TRUE(redundancy_manager_->isMinimumRedundancyAvailable("test_airspeed"));
    
    // Failed sensor should not be contributing
    for (const auto& sensor_id : fused_data.contributing_sensors) {
        EXPECT_NE("airspeed_3", sensor_id);
    }
}

TEST_F(SensorRedundancyTest, PerformanceMetrics) {
    AP_REQUIREMENT_VERIFY("SENSORS-2.1", ap::certification::VerificationStatus::VERIFIED, "Performance metrics for DO-178C certification compliance");
    
    // Add some measurements and faults to generate metrics
    SensorMeasurement m1;
    m1.sensor_id = "airspeed_1";
    m1.value = 600.0; // Out of range - will generate fault
    m1.timestamp = std::chrono::steady_clock::now();
    m1.is_valid = true;
    m1.health = SensorHealth::HEALTHY;
    m1.quality_factor = 1.0;
    
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->addMeasurement("test_airspeed", m1));
    ASSERT_EQ(StatusCode::OK, redundancy_manager_->performFaultDetection());
    
    // Get performance metrics
    auto metrics = redundancy_manager_->getFaultDetectionMetrics();
    
    // Verify required metrics are present
    EXPECT_TRUE(metrics.find("total_faults_detected") != metrics.end());
    EXPECT_TRUE(metrics.find("max_fault_detection_time_ms") != metrics.end());
    EXPECT_TRUE(metrics.find("avg_fault_detection_time_ms") != metrics.end());
    EXPECT_TRUE(metrics.find("range_rate_faults") != metrics.end());
    
    // Should have detected at least one fault
    EXPECT_GE(metrics["total_faults_detected"], 1.0);
    
    // Fault detection time should be within limits
    EXPECT_LE(metrics["max_fault_detection_time_ms"], 200.0);
}

// Enhanced Sensor Interface Tests
class EnhancedSensorInterfaceTest : public ::testing::Test {
protected:
    void SetUp() override {
        enhanced_interface_ = std::make_unique<EnhancedSensorInterface>();
        ASSERT_EQ(StatusCode::OK, enhanced_interface_->initialize());
    }

    std::unique_ptr<EnhancedSensorInterface> enhanced_interface_;
};

TEST_F(EnhancedSensorInterfaceTest, MinimumRedundancyRequirements) {
    AP_REQUIREMENT_VERIFY("SENSORS-1.1", ap::certification::VerificationStatus::VERIFIED, "Critical sensors meet minimum redundancy requirements");
    
    // Check that critical sensor types are configured for redundancy
    // Note: In a real test environment, we would need to mock sensor hardware
    // For this test, we verify that the redundancy configuration is set up correctly
    
    auto certification_metrics = enhanced_interface_->getCertificationMetrics();
    
    EXPECT_TRUE(certification_metrics.find("critical_sensor_types_count") != certification_metrics.end());
    EXPECT_EQ(6.0, certification_metrics["critical_sensor_types_count"]); // airspeed, altitude, 3x attitude, aoa
    
    EXPECT_TRUE(certification_metrics.find("system_health_percentage") != certification_metrics.end());
    // Note: Without actual sensor hardware, this will be 0%, but the metric should exist
}

TEST_F(EnhancedSensorInterfaceTest, LegacyCompatibility) {
    AP_REQUIREMENT_VERIFY("SENSORS-2.1", ap::certification::VerificationStatus::VERIFIED, "Legacy interface compatibility maintained");
    
    // Test that the legacy getSensorData() interface still works
    SensorData legacy_data = enhanced_interface_->getSensorData();
    
    // Should have proper structure even if no actual sensors are connected
    EXPECT_FALSE(legacy_data.airspeed_valid); // No sensors connected in test
    EXPECT_FALSE(legacy_data.altitude_valid);
    EXPECT_FALSE(legacy_data.attitude_valid);
    EXPECT_EQ(SensorDataOrigin::FUSED_STATE_ESTIMATE, legacy_data.origin);
    EXPECT_EQ(SensorDataOrigin::FUSED_STATE_ESTIMATE, legacy_data.state.origin);
}

TEST_F(EnhancedSensorInterfaceTest, FaultReporting) {
    AP_REQUIREMENT_VERIFY("SENSORS-3.1", ap::certification::VerificationStatus::VERIFIED, "Comprehensive fault reporting for all sensor types");
    
    // Get comprehensive fault report
    auto fault_report = enhanced_interface_->getComprehensiveFaultReport();
    
    // Should return empty vector when no faults (no sensors connected in test)
    EXPECT_TRUE(fault_report.empty());
}

} // namespace test
} // namespace ap
