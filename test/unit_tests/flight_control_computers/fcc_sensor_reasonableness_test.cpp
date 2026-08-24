/**
 * @file fcc_sensor_reasonableness_test.cpp
 * @brief Unit tests for SR-SIF-05 Sensor Reasonableness Bounds Checking at FCC Input
 *
 * Tests the sensor reasonableness bounds checking implementation in the FCC
 * to ensure compliance with SR-SIF-05 requirements.
 *
 * DO-178C DAL-B Test Coverage:
 * - Range bounds checking for all sensor parameters
 * - Rate of change validation
 * - Flight phase specific bounds application
 * - FCC integration and statistics tracking
 * - Certification evidence generation
 *
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "flight_control_computer.h"
#include "sensor_reasonableness_bounds.h"
#include <memory>
#include <chrono>
#include <thread>
#include <cmath>

using namespace ap;
using namespace testing;

/**
 * @brief Test fixture for FCC Sensor Reasonableness tests
 */
class FCCSensorReasonablenessTest : public ::testing::Test {
protected:
    void SetUp() override {
        fcc_ = std::make_unique<FlightControlComputer>(50.0);
        fcc_->initialize();
    }

    void TearDown() override {
        if (fcc_) {
            fcc_->stop();
        }
    }

    /**
     * @brief Create valid nominal sensor data
     */
    SensorData createNominalSensorData() {
        SensorData data;
        data.airspeed_valid = true;
        data.altitude_valid = true;
        data.attitude_valid = true;
        data.aoa_valid = true;
        data.rates_valid = true;
        data.gps_valid = true;

        data.airspeed_knots = 250.0;
        data.altitude_ft = 10000.0;
        data.aoa_deg = 5.0;
        data.state.sideslip_angle = 0.0;

        data.attitude.pitch = 3.0;
        data.attitude.roll = 0.0;
        data.attitude.yaw = 90.0;

        data.state.pitch_rate = 0.0;
        data.state.roll_rate = 0.0;
        data.state.yaw_rate = 0.0;

        data.state.position_x = 0.0;
        data.state.position_y = 0.0;
        data.state.position_z = -10000.0;
        data.state.velocity_x = 250.0;
        data.state.velocity_y = 0.0;
        data.state.velocity_z = 0.0;
        data.state.attitude.pitch = data.attitude.pitch;
        data.state.attitude.roll = data.attitude.roll;
        data.state.attitude.yaw = data.attitude.yaw;

        return data;
    }

    std::unique_ptr<FlightControlComputer> fcc_;
};

// =====================================================================
// SR-SIF-05 Basic Functionality Tests
// =====================================================================

/**
 * @test Verify sensor reasonableness checking is enabled by default
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, ReasonablenessCheckEnabledByDefault) {
    EXPECT_TRUE(fcc_->isSensorReasonablenessCheckEnabled())
        << "SR-SIF-05: Sensor reasonableness checking should be enabled by default";

    auto bounds = fcc_->getSensorReasonablenessBounds();
    EXPECT_NE(bounds, nullptr)
        << "SR-SIF-05: SensorReasonablenessBounds should be initialized";
}

/**
 * @test Verify nominal sensor data passes reasonableness checks
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, NominalDataPassesReasonablenessChecks) {
    SensorData data = createNominalSensorData();

    // Update FCC with nominal data
    StatusCode status = fcc_->updateSensorData(data);
    EXPECT_EQ(status, StatusCode::OK)
        << "SR-SIF-05: Nominal sensor data should pass reasonableness checks";

    // Check statistics
    auto stats = fcc_->getSensorReasonablenessStatistics();
    EXPECT_GE(stats["total_checks"], 1.0)
        << "SR-SIF-05: At least one reasonableness check should have been performed";
    EXPECT_EQ(stats["failed_checks"], 0.0)
        << "SR-SIF-05: Nominal data should have zero failed checks";
    EXPECT_EQ(stats["compliance_percentage"], 100.0)
        << "SR-SIF-05: Compliance percentage should be 100% for nominal data";
}

TEST_F(FCCSensorReasonablenessTest, StateFieldsAreNormalizedBeforeValidation) {
    SensorData data;
    data.airspeed_valid = true;
    data.altitude_valid = true;
    data.attitude_valid = true;
    data.aoa_valid = true;
    data.rates_valid = true;
    data.state.airspeed = 250.0;
    data.state.altitude = 10000.0;
    data.state.attitude.pitch = 3.0;
    data.state.attitude.roll = 0.0;
    data.state.attitude.yaw = 90.0;
    data.state.heading = 90.0;
    data.state.angle_of_attack = 5.0;

    EXPECT_EQ(fcc_->updateSensorData(data), StatusCode::OK);

    const auto stats = fcc_->getSensorReasonablenessStatistics();
    EXPECT_EQ(stats.at("failed_checks"), 0.0);
    EXPECT_EQ(stats.at("compliance_percentage"), 100.0);
}

// =====================================================================
// Airspeed Bounds Tests
// =====================================================================

/**
 * @test Verify airspeed below minimum bound is detected
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, AirspeedBelowMinimumDetected) {
    // First update with valid data to establish baseline
    SensorData baseline = createNominalSensorData();
    fcc_->updateSensorData(baseline);

    // Small time delay to simulate real time passage
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    // Now update with unreasonably low airspeed
    SensorData data = createNominalSensorData();
    data.airspeed_knots = 10.0;  // Below 40 knot minimum

    fcc_->updateSensorData(data);

    auto results = fcc_->getLastReasonablenessResults();
    ASSERT_TRUE(results.find("airspeed") != results.end())
        << "SR-SIF-05: Airspeed should be checked";
    EXPECT_FALSE(results["airspeed"].value_in_bounds)
        << "SR-SIF-05: Airspeed 10 kt should be detected as below minimum (40 kt)";
    EXPECT_FALSE(results["airspeed"].overall_reasonable)
        << "SR-SIF-05: Airspeed should be flagged as unreasonable";
}

/**
 * @test Verify airspeed above maximum bound is detected
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, AirspeedAboveMaximumDetected) {
    SensorData baseline = createNominalSensorData();
    fcc_->updateSensorData(baseline);

    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    SensorData data = createNominalSensorData();
    data.airspeed_knots = 600.0;  // Above 500 knot maximum

    fcc_->updateSensorData(data);

    auto results = fcc_->getLastReasonablenessResults();
    ASSERT_TRUE(results.find("airspeed") != results.end());
    EXPECT_FALSE(results["airspeed"].value_in_bounds)
        << "SR-SIF-05: Airspeed 600 kt should be detected as above maximum (500 kt)";
}

/**
 * @test Verify excessive airspeed rate of change is detected
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, ExcessiveAirspeedRateDetected) {
    SensorData baseline = createNominalSensorData();
    baseline.airspeed_knots = 200.0;
    fcc_->updateSensorData(baseline);

    // Very small time delta to cause high rate
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    SensorData data = createNominalSensorData();
    data.airspeed_knots = 260.0;  // 60 kt change in 10ms = 6000 kt/s (way above 20 kt/s limit)

    fcc_->updateSensorData(data);

    auto results = fcc_->getLastReasonablenessResults();
    ASSERT_TRUE(results.find("airspeed") != results.end());
    EXPECT_FALSE(results["airspeed"].rate_in_bounds)
        << "SR-SIF-05: Excessive airspeed rate of change should be detected";

    auto stats = fcc_->getSensorReasonablenessStatistics();
    EXPECT_GE(stats["excessive_rate_count"], 1.0)
        << "SR-SIF-05: Excessive rate counter should increment";
}

// =====================================================================
// Altitude Bounds Tests
// =====================================================================

/**
 * @test Verify altitude above maximum bound is detected
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, AltitudeAboveMaximumDetected) {
    SensorData baseline = createNominalSensorData();
    fcc_->updateSensorData(baseline);

    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    SensorData data = createNominalSensorData();
    data.altitude_ft = 55000.0;  // Above 50000 ft maximum

    fcc_->updateSensorData(data);

    auto results = fcc_->getLastReasonablenessResults();
    ASSERT_TRUE(results.find("altitude") != results.end());
    EXPECT_FALSE(results["altitude"].value_in_bounds)
        << "SR-SIF-05: Altitude 55000 ft should be detected as above maximum (50000 ft)";
}

/**
 * @test Verify altitude below minimum bound is detected
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, AltitudeBelowMinimumDetected) {
    SensorData baseline = createNominalSensorData();
    fcc_->updateSensorData(baseline);

    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    SensorData data = createNominalSensorData();
    data.altitude_ft = -2000.0;  // Below -1000 ft minimum

    fcc_->updateSensorData(data);

    auto results = fcc_->getLastReasonablenessResults();
    ASSERT_TRUE(results.find("altitude") != results.end());
    EXPECT_FALSE(results["altitude"].value_in_bounds)
        << "SR-SIF-05: Altitude -2000 ft should be detected as below minimum (-1000 ft)";
}

// =====================================================================
// Attitude Bounds Tests
// =====================================================================

/**
 * @test Verify pitch above maximum bound is detected
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, PitchAboveMaximumDetected) {
    SensorData baseline = createNominalSensorData();
    fcc_->updateSensorData(baseline);

    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    SensorData data = createNominalSensorData();
    data.attitude.pitch = 45.0;  // Above 30 degree maximum
    data.state.attitude.pitch = 45.0;

    fcc_->updateSensorData(data);

    auto results = fcc_->getLastReasonablenessResults();
    ASSERT_TRUE(results.find("pitch") != results.end());
    EXPECT_FALSE(results["pitch"].value_in_bounds)
        << "SR-SIF-05: Pitch 45 deg should be detected as above maximum (30 deg)";
}

/**
 * @test Verify roll above maximum bound is detected
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, RollAboveMaximumDetected) {
    SensorData baseline = createNominalSensorData();
    fcc_->updateSensorData(baseline);

    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    SensorData data = createNominalSensorData();
    data.attitude.roll = 75.0;  // Above 60 degree maximum
    data.state.attitude.roll = 75.0;

    fcc_->updateSensorData(data);

    auto results = fcc_->getLastReasonablenessResults();
    ASSERT_TRUE(results.find("roll") != results.end());
    EXPECT_FALSE(results["roll"].value_in_bounds)
        << "SR-SIF-05: Roll 75 deg should be detected as above maximum (60 deg)";
}

// =====================================================================
// Angle of Attack Bounds Tests
// =====================================================================

/**
 * @test Verify AoA above critical threshold is detected
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, AoAAboveCriticalDetected) {
    SensorData baseline = createNominalSensorData();
    fcc_->updateSensorData(baseline);

    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    SensorData data = createNominalSensorData();
    data.aoa_deg = 30.0;  // Above 25 degree maximum

    fcc_->updateSensorData(data);

    auto results = fcc_->getLastReasonablenessResults();
    ASSERT_TRUE(results.find("angle_of_attack") != results.end());
    EXPECT_FALSE(results["angle_of_attack"].value_in_bounds)
        << "SR-SIF-05: AoA 30 deg should be detected as above maximum (25 deg)";
}

/**
 * @test Verify negative AoA below minimum is detected
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, AoABelowMinimumDetected) {
    SensorData baseline = createNominalSensorData();
    fcc_->updateSensorData(baseline);

    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    SensorData data = createNominalSensorData();
    data.aoa_deg = -15.0;  // Below -10 degree minimum

    fcc_->updateSensorData(data);

    auto results = fcc_->getLastReasonablenessResults();
    ASSERT_TRUE(results.find("angle_of_attack") != results.end());
    EXPECT_FALSE(results["angle_of_attack"].value_in_bounds)
        << "SR-SIF-05: AoA -15 deg should be detected as below minimum (-10 deg)";
}

// =====================================================================
// Statistics and Reporting Tests
// =====================================================================

/**
 * @test Verify statistics tracking accuracy
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, StatisticsTrackingAccuracy) {
    // Send multiple valid updates
    for (int i = 0; i < 5; ++i) {
        SensorData data = createNominalSensorData();
        fcc_->updateSensorData(data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // Send one invalid update
    SensorData invalid = createNominalSensorData();
    invalid.airspeed_knots = 600.0;  // Invalid
    fcc_->updateSensorData(invalid);

    auto stats = fcc_->getSensorReasonablenessStatistics();

    EXPECT_GE(stats["total_checks"], 6.0)
        << "SR-SIF-05: Should have at least 6 total checks";
    EXPECT_GE(stats["failed_checks"], 1.0)
        << "SR-SIF-05: Should have at least 1 failed check";
    EXPECT_LT(stats["compliance_percentage"], 100.0)
        << "SR-SIF-05: Compliance should be less than 100% with failures";
    EXPECT_GE(stats["out_of_bounds_value_count"], 1.0)
        << "SR-SIF-05: Out of bounds counter should be >= 1";
}

/**
 * @test Verify certification report generation
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, CertificationReportGeneration) {
    // Perform some checks first
    SensorData data = createNominalSensorData();
    fcc_->updateSensorData(data);

    std::string report = fcc_->generateSensorReasonablenessReport();

    // Verify report contains required sections
    EXPECT_TRUE(report.find("SR-SIF-05") != std::string::npos)
        << "SR-SIF-05: Report should reference requirement SR-SIF-05";
    EXPECT_TRUE(report.find("COMPLIANCE") != std::string::npos)
        << "SR-SIF-05: Report should contain compliance status";
    EXPECT_TRUE(report.find("DAL") != std::string::npos)
        << "SR-SIF-05: Report should reference DAL level";
    EXPECT_TRUE(report.find("DO-178C") != std::string::npos)
        << "SR-SIF-05: Report should reference DO-178C";
    EXPECT_TRUE(report.find("VALIDATION STATISTICS") != std::string::npos)
        << "SR-SIF-05: Report should contain validation statistics";
    EXPECT_TRUE(report.find("Total Reasonableness Checks") != std::string::npos)
        << "SR-SIF-05: Report should show total check count";
}

/**
 * @test Verify report shows correct compliance status
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, ReportShowsCorrectComplianceStatus) {
    // Send all valid data
    for (int i = 0; i < 10; ++i) {
        SensorData data = createNominalSensorData();
        fcc_->updateSensorData(data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    std::string report = fcc_->generateSensorReasonablenessReport();
    EXPECT_TRUE(report.find("PASS") != std::string::npos)
        << "SR-SIF-05: Report should show PASS for all valid data";
}

// =====================================================================
// Flight Phase Specific Bounds Tests
// =====================================================================

/**
 * @test Verify flight phase is detected from sensor data
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, FlightPhaseDetection) {
    auto bounds = fcc_->getSensorReasonablenessBounds();
    ASSERT_NE(bounds, nullptr);

    // Test cruise detection
    SensorData cruise_data = createNominalSensorData();
    cruise_data.altitude_ft = 35000.0;
    cruise_data.airspeed_knots = 450.0;
    auto phase = SensorReasonablenessBounds::determineFlightPhase(cruise_data);
    EXPECT_EQ(phase, SensorReasonablenessBounds::FlightPhase::CRUISE)
        << "SR-SIF-05: High altitude, high speed should detect CRUISE phase";

    // Test ground detection
    SensorData ground_data = createNominalSensorData();
    ground_data.altitude_ft = 0.0;
    ground_data.airspeed_knots = 20.0;
    phase = SensorReasonablenessBounds::determineFlightPhase(ground_data);
    EXPECT_EQ(phase, SensorReasonablenessBounds::FlightPhase::GROUND)
        << "SR-SIF-05: Low altitude, low speed should detect GROUND phase";
}

// =====================================================================
// Integration Tests
// =====================================================================

/**
 * @test Verify FCC rejects reasonableness failures and uses safe fallback
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, FCCRejectsFailuresAndUsesSafeFallback) {
    // Valid baseline
    SensorData baseline = createNominalSensorData();
    StatusCode status1 = fcc_->updateSensorData(baseline);
    EXPECT_EQ(status1, StatusCode::OK);

    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    // Invalid data
    SensorData invalid = createNominalSensorData();
    invalid.airspeed_knots = 600.0;
    invalid.timestamp = baseline.timestamp;

    StatusCode status2 = fcc_->updateSensorData(invalid);
    EXPECT_EQ(status2, StatusCode::ERROR_SENSOR_FAILURE)
        << "SR-SIF-05: FCC should reject reasonableness failures";

    // Verify failure was tracked
    auto stats = fcc_->getSensorReasonablenessStatistics();
    EXPECT_GE(stats["failed_checks"], 1.0)
        << "SR-SIF-05: Failure should be tracked in statistics";
    EXPECT_GE(stats["rejected_sensor_samples"], 1.0)
        << "SR-SIF-05: Rejected samples should be tracked in statistics";

    SensorData recovered = createNominalSensorData();
    EXPECT_EQ(fcc_->updateSensorData(recovered), StatusCode::OK);
}

/**
 * @test Verify multiple parameter failures are tracked separately
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, MultipleParameterFailuresTracked) {
    SensorData baseline = createNominalSensorData();
    fcc_->updateSensorData(baseline);

    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    // Multiple failures in one update
    SensorData multi_fail = createNominalSensorData();
    multi_fail.airspeed_knots = 600.0;   // Invalid airspeed
    multi_fail.altitude_ft = 60000.0;     // Invalid altitude
    multi_fail.attitude.pitch = 50.0; // Invalid pitch
    multi_fail.state.attitude.pitch = 50.0;

    fcc_->updateSensorData(multi_fail);

    auto results = fcc_->getLastReasonablenessResults();

    // Count failures
    int failure_count = 0;
    for (const auto& [param, result] : results) {
        if (!result.overall_reasonable) {
            failure_count++;
        }
    }

    EXPECT_GE(failure_count, 3)
        << "SR-SIF-05: Multiple parameter failures should be tracked";

    auto stats = fcc_->getSensorReasonablenessStatistics();
    EXPECT_GE(stats["out_of_bounds_value_count"], 3.0)
        << "SR-SIF-05: Out of bounds counter should reflect all failures";
}

/**
 * @test Verify bounds getter returns valid bounds object
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, BoundsObjectAccessible) {
    auto bounds = fcc_->getSensorReasonablenessBounds();
    ASSERT_NE(bounds, nullptr);

    // Verify bounds are configured
    auto airspeed_bounds = bounds->getParameterBounds("airspeed",
        SensorReasonablenessBounds::FlightPhase::CRUISE);
    ASSERT_TRUE(airspeed_bounds.has_value())
        << "SR-SIF-05: Airspeed bounds should be configured";

    EXPECT_EQ(airspeed_bounds->min_value, 40.0)
        << "SR-SIF-05: Airspeed minimum should be 40 knots";
    EXPECT_EQ(airspeed_bounds->max_value, 500.0)
        << "SR-SIF-05: Airspeed maximum should be 500 knots";
    EXPECT_EQ(airspeed_bounds->max_rate_of_change, 20.0)
        << "SR-SIF-05: Airspeed max rate should be 20 kt/s";
}

// =====================================================================
// Edge Case Tests
// =====================================================================

/**
 * @test Verify handling of exactly boundary values
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, BoundaryValuesAccepted) {
    SensorData baseline = createNominalSensorData();
    fcc_->updateSensorData(baseline);

    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // Test exact boundary values
    SensorData boundary = createNominalSensorData();
    boundary.airspeed_knots = 40.0;   // Exact minimum
    boundary.altitude_ft = 50000.0;    // Exact maximum
    boundary.attitude.pitch = 30.0; // Exact maximum
    boundary.state.attitude.pitch = 30.0;

    fcc_->updateSensorData(boundary);

    auto results = fcc_->getLastReasonablenessResults();

    // Boundary values should be accepted
    EXPECT_TRUE(results["airspeed"].value_in_bounds)
        << "SR-SIF-05: Airspeed at exact minimum should be accepted";
    EXPECT_TRUE(results["altitude"].value_in_bounds)
        << "SR-SIF-05: Altitude at exact maximum should be accepted";
    EXPECT_TRUE(results["pitch"].value_in_bounds)
        << "SR-SIF-05: Pitch at exact maximum should be accepted";
}

/**
 * @test Verify handling of first update (no previous data)
 * @requirement SR-SIF-05 Sensor reasonableness bounds checking at FCC input
 */
TEST_F(FCCSensorReasonablenessTest, FirstUpdateHandledCorrectly) {
    // Fresh FCC instance
    auto fresh_fcc = std::make_unique<FlightControlComputer>(50.0);
    fresh_fcc->initialize();

    SensorData data = createNominalSensorData();
    StatusCode status = fresh_fcc->updateSensorData(data);

    EXPECT_EQ(status, StatusCode::OK)
        << "SR-SIF-05: First update should succeed without previous data";

    auto stats = fresh_fcc->getSensorReasonablenessStatistics();
    EXPECT_GE(stats["total_checks"], 1.0)
        << "SR-SIF-05: First check should be recorded";

    fresh_fcc->stop();
}
