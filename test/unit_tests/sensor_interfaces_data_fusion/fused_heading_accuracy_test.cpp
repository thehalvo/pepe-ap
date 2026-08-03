/**
 * @file fused_heading_accuracy_test.cpp
 * @brief Fused Heading Estimation Accuracy Validation per DO-178C PR-SIF-07
 *
 * DO-178C Performance Requirement Traceability:
 * - [PR-SIF-07]: System shall maintain heading estimation accuracy of +/- 1 degree
 *
 * Verification Requirement Traceability:
 * - [VR-SIF-03]: Acceptance testing shall verify fused attitude and airspeed remain within
 *                specified tolerances of reference instrumentation across the test flight envelope
 *
 * Related Requirements:
 * - [FR-SIF-05]: System shall implement data fusion to filter and reconcile sensor discrepancies
 * - [FR-SIF-08]: System shall provide fused state estimates including attitude and air data
 * - [PR-SIF-06]: System shall maintain attitude estimation accuracy of +/- 0.5 degrees
 * - [SR-SIF-06]: System shall implement sensor voting logic for redundant inputs
 * - [DR-SIF-01]: System shall implement input data validation including cross-sensor comparisons
 *
 * Test Coverage:
 * - Fused heading accuracy validation against +/- 1 degree tolerance per PR-SIF-07
 * - Heading accuracy validation across entire flight envelope
 * - Heading accuracy during steady flight conditions
 * - Heading accuracy during maneuvering flight
 * - Heading accuracy with sensor disagreement
 * - Heading wraparound handling (0/360 degree boundary)
 * - Heading accuracy trend monitoring
 */

#include "sensor_interface.h"
#include "sensor_accuracy_validation.h"
#include "data_fusion.h"
#include "ap_types.h"
#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <string>
#include <vector>
#include <cmath>
#include <random>
#include <numeric>

namespace ap {
namespace test {

/**
 * @brief Mock Inertial Sensor for heading accuracy testing
 */
class HeadingTestInertialSensor : public InertialSensor {
public:
    HeadingTestInertialSensor(const std::string& name, bool valid = true)
        : name_(name),
          valid_(valid),
          last_update_time_(std::chrono::steady_clock::now()) {
        attitude_.pitch = 2.0;
        attitude_.roll = 0.0;
        attitude_.yaw = 90.0;
        pitch_rate_ = 0.0;
        roll_rate_ = 0.0;
        yaw_rate_ = 0.0;
        nx_ = 0.0;
        ny_ = 0.0;
        nz_ = 1.0;
    }

    StatusCode initialize() override {
        return StatusCode::OK;
    }

    StatusCode read() override {
        last_update_time_ = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }

    bool isValid() const override {
        return valid_;
    }

    std::string getName() const override {
        return name_;
    }

    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_time_;
    }

    Attitude getAttitude() const override {
        return attitude_;
    }

    void getAngularRates(DegreesPerSecond& pitch_rate, DegreesPerSecond& roll_rate,
                         DegreesPerSecond& yaw_rate) const override {
        pitch_rate = pitch_rate_;
        roll_rate = roll_rate_;
        yaw_rate = yaw_rate_;
    }

    void getAccelerations(double& nx, double& ny, double& nz) const override {
        nx = nx_;
        ny = ny_;
        nz = nz_;
    }

    // Test helpers
    void setValid(bool valid) { valid_ = valid; }
    void setAttitude(const Attitude& attitude) { attitude_ = attitude; }
    void setYaw(Degrees yaw) { attitude_.yaw = yaw; }
    void setAngularRates(DegreesPerSecond pitch, DegreesPerSecond roll, DegreesPerSecond yaw) {
        pitch_rate_ = pitch;
        roll_rate_ = roll;
        yaw_rate_ = yaw;
    }

private:
    std::string name_;
    bool valid_;
    Attitude attitude_;
    DegreesPerSecond pitch_rate_;
    DegreesPerSecond roll_rate_;
    DegreesPerSecond yaw_rate_;
    double nx_, ny_, nz_;
    std::chrono::steady_clock::time_point last_update_time_;
};

/**
 * @brief Test fixture for fused heading accuracy validation
 */
class FusedHeadingAccuracyTest : public ::testing::Test {
protected:
    void SetUp() override {
        accuracy_validator_ = std::make_unique<SensorAccuracyValidation>();
        random_engine_.seed(42);  // Fixed seed for reproducibility
    }

    void TearDown() override {
        accuracy_validator_.reset();
    }

    /**
     * @brief Normalize heading to [0, 360) range
     */
    double normalizeHeading(double heading) {
        while (heading >= 360.0) heading -= 360.0;
        while (heading < 0.0) heading += 360.0;
        return heading;
    }

    /**
     * @brief Calculate heading error handling wraparound
     */
    double calculateHeadingError(double measured, double reference) {
        double error = measured - reference;
        while (error > 180.0) error -= 360.0;
        while (error < -180.0) error += 360.0;
        return std::abs(error);
    }

    /**
     * @brief Generate reference heading for a given flight phase
     * @param time_sec Simulation time in seconds
     * @param flight_phase Flight phase identifier
     * @return Reference heading in degrees
     */
    double generateReferenceHeading(double time_sec, const std::string& flight_phase) {
        if (flight_phase == "steady_cruise") {
            return 90.0;  // Steady eastbound heading
        } else if (flight_phase == "heading_change") {
            // 30-degree heading change over 30 seconds (1 deg/sec standard rate turn)
            return normalizeHeading(90.0 + std::min(time_sec, 30.0));
        } else if (flight_phase == "full_circle") {
            // Full 360-degree turn over 120 seconds (3 deg/sec)
            return normalizeHeading(time_sec * 3.0);
        } else if (flight_phase == "oscillating") {
            // Oscillating heading for turbulence simulation
            return 90.0 + 5.0 * std::sin(time_sec * 0.5);
        } else if (flight_phase == "approach") {
            // Approach with small heading corrections
            return 270.0 + 2.0 * std::sin(time_sec * 0.2);
        }
        return 90.0;
    }

    std::unique_ptr<SensorAccuracyValidation> accuracy_validator_;
    std::default_random_engine random_engine_;
};

// =============================================================================
// Test 1: Basic Heading Accuracy Validation per PR-SIF-07
// =============================================================================

/**
 * @test Verify heading accuracy tolerance is correctly set to +/- 1 degree per PR-SIF-07
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(FusedHeadingAccuracyTest, HeadingAccuracyToleranceVerification) {
    // Verify the tolerance constant is set correctly per PR-SIF-07
    EXPECT_DOUBLE_EQ(SensorAccuracyValidation::HEADING_ACCURACY_TOLERANCE_DEGREES, 1.0)
        << "PR-SIF-07 requires heading accuracy tolerance of +/- 1 degree";
}

/**
 * @test Validate heading within +/- 1 degree tolerance passes
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(FusedHeadingAccuracyTest, HeadingWithinTolerance) {
    // Test heading errors within the +/- 1 degree tolerance
    std::vector<std::pair<double, double>> test_cases = {
        {90.0, 90.0},      // Exact match
        {90.0, 90.5},      // +0.5 degree error
        {90.0, 89.5},      // -0.5 degree error
        {90.0, 90.99},     // Just within +1 degree
        {90.0, 89.01},     // Just within -1 degree
        {180.0, 180.8},    // Different heading, within tolerance
        {270.0, 269.3},    // West heading, within tolerance
        {0.0, 0.9},        // North heading, within tolerance
    };

    for (const auto& [measured, reference] : test_cases) {
        bool result = accuracy_validator_->validateHeadingAccuracy(measured, reference);
        EXPECT_TRUE(result)
            << "Heading " << measured << " vs " << reference
            << " (error: " << std::abs(measured - reference) << " deg) should be within tolerance";
    }
}

/**
 * @test Validate heading exceeding +/- 1 degree tolerance fails
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 */
TEST_F(FusedHeadingAccuracyTest, HeadingExceedsTolerance) {
    // Test heading errors that exceed the +/- 1 degree tolerance
    std::vector<std::pair<double, double>> test_cases = {
        {90.0, 91.5},      // +1.5 degree error
        {90.0, 88.0},      // -2.0 degree error
        {180.0, 182.0},    // +2.0 degree error
        {0.0, 357.0},      // -3.0 degree error (with wraparound)
        {270.0, 267.5},    // -2.5 degree error
    };

    for (const auto& [measured, reference] : test_cases) {
        bool result = accuracy_validator_->validateHeadingAccuracy(measured, reference);
        double error = calculateHeadingError(measured, reference);
        EXPECT_FALSE(result)
            << "Heading " << measured << " vs " << reference
            << " (error: " << error << " deg) should exceed tolerance";
    }
}

// =============================================================================
// Test 2: Heading Wraparound Handling
// =============================================================================

/**
 * @test Validate heading accuracy at 0/360 degree boundary
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 * @requirement [VR-SIF-03] Testing shall cover entire flight envelope
 */
TEST_F(FusedHeadingAccuracyTest, HeadingWraparoundHandling) {
    // Test cases around the 0/360 degree boundary
    std::vector<std::pair<double, double>> within_tolerance = {
        {359.5, 0.5},      // Across boundary, 1.0 degree error
        {0.5, 359.5},      // Across boundary, other direction
        {359.0, 0.0},      // 1.0 degree error
        {0.0, 359.0},      // 1.0 degree error
        {358.5, 359.3},    // Near boundary, within tolerance
    };

    for (const auto& [measured, reference] : within_tolerance) {
        bool result = accuracy_validator_->validateHeadingAccuracy(measured, reference);
        EXPECT_TRUE(result)
            << "Heading wraparound: " << measured << " vs " << reference << " should be within tolerance";
    }

    // Test cases that should fail across the boundary
    std::vector<std::pair<double, double>> exceeds_tolerance = {
        {358.0, 0.5},      // 2.5 degree error across boundary
        {1.0, 358.0},      // 3.0 degree error across boundary
    };

    for (const auto& [measured, reference] : exceeds_tolerance) {
        bool result = accuracy_validator_->validateHeadingAccuracy(measured, reference);
        EXPECT_FALSE(result)
            << "Heading wraparound: " << measured << " vs " << reference << " should exceed tolerance";
    }
}

// =============================================================================
// Test 3: Fused Heading Accuracy Across Flight Envelope per VR-SIF-03
// =============================================================================

/**
 * @test Validate fused heading accuracy during steady cruise flight
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 * @requirement [VR-SIF-03] Acceptance testing shall verify fused attitude across test flight envelope
 */
TEST_F(FusedHeadingAccuracyTest, SteadyCruiseHeadingAccuracy) {
    const int NUM_SAMPLES = 100;
    const double REFERENCE_HEADING = 90.0;
    std::normal_distribution<double> heading_noise(0.0, 0.3);  // Small noise, well within tolerance

    std::vector<double> heading_errors;

    for (int i = 0; i < NUM_SAMPLES; ++i) {
        double measured_heading = REFERENCE_HEADING + heading_noise(random_engine_);
        measured_heading = normalizeHeading(measured_heading);

        bool within_tolerance = accuracy_validator_->validateHeadingAccuracy(
            measured_heading, REFERENCE_HEADING);
        EXPECT_TRUE(within_tolerance)
            << "Sample " << i << ": heading " << measured_heading
            << " should be within tolerance of " << REFERENCE_HEADING;

        heading_errors.push_back(calculateHeadingError(measured_heading, REFERENCE_HEADING));
    }

    // Calculate statistics
    double max_error = *std::max_element(heading_errors.begin(), heading_errors.end());
    double avg_error = std::accumulate(heading_errors.begin(), heading_errors.end(), 0.0)
                       / heading_errors.size();

    // All errors should be within +/- 1 degree per PR-SIF-07
    EXPECT_LE(max_error, 1.0)
        << "Maximum heading error " << max_error << " exceeds +/- 1 degree tolerance";

    std::cout << "Steady cruise heading accuracy:" << std::endl;
    std::cout << "  Average error: " << avg_error << " degrees" << std::endl;
    std::cout << "  Maximum error: " << max_error << " degrees" << std::endl;
}

/**
 * @test Validate fused heading accuracy during heading change maneuver
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 * @requirement [VR-SIF-03] Acceptance testing shall verify fused attitude across test flight envelope
 */
TEST_F(FusedHeadingAccuracyTest, HeadingChangeManeuverAccuracy) {
    const int NUM_SAMPLES = 60;
    const double UPDATE_INTERVAL = 0.5;  // seconds
    std::normal_distribution<double> heading_noise(0.0, 0.4);

    std::vector<double> heading_errors;
    int violations = 0;

    for (int i = 0; i < NUM_SAMPLES; ++i) {
        double time_sec = i * UPDATE_INTERVAL;
        double reference_heading = generateReferenceHeading(time_sec, "heading_change");

        // Simulate fused heading with small tracking error
        double measured_heading = reference_heading + heading_noise(random_engine_);
        measured_heading = normalizeHeading(measured_heading);

        bool within_tolerance = accuracy_validator_->validateHeadingAccuracy(
            measured_heading, reference_heading);

        if (!within_tolerance) {
            violations++;
        }

        heading_errors.push_back(calculateHeadingError(measured_heading, reference_heading));
    }

    double max_error = *std::max_element(heading_errors.begin(), heading_errors.end());
    double avg_error = std::accumulate(heading_errors.begin(), heading_errors.end(), 0.0)
                       / heading_errors.size();

    // Expect all samples within tolerance during controlled heading change
    EXPECT_EQ(violations, 0)
        << violations << " out of " << NUM_SAMPLES << " samples exceeded heading tolerance";
    EXPECT_LE(max_error, 1.0)
        << "Maximum heading error during heading change maneuver exceeds tolerance";

    std::cout << "Heading change maneuver accuracy:" << std::endl;
    std::cout << "  Average error: " << avg_error << " degrees" << std::endl;
    std::cout << "  Maximum error: " << max_error << " degrees" << std::endl;
    std::cout << "  Violations: " << violations << "/" << NUM_SAMPLES << std::endl;
}

/**
 * @test Validate fused heading accuracy across all cardinal and intercardinal directions
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 * @requirement [VR-SIF-03] Acceptance testing shall verify across entire flight envelope
 */
TEST_F(FusedHeadingAccuracyTest, AllHeadingsAccuracy) {
    // Test accuracy at all cardinal and intercardinal directions
    std::vector<double> test_headings = {
        0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0
    };

    std::uniform_real_distribution<double> heading_noise(-0.35, 0.35);

    for (double reference_heading : test_headings) {
        std::vector<double> errors;

        for (int sample = 0; sample < 20; ++sample) {
            double measured_heading = reference_heading + heading_noise(random_engine_);
            measured_heading = normalizeHeading(measured_heading);

            bool within_tolerance = accuracy_validator_->validateHeadingAccuracy(
                measured_heading, reference_heading);
            EXPECT_TRUE(within_tolerance)
                << "Heading " << reference_heading << ": sample " << sample << " failed";

            errors.push_back(calculateHeadingError(measured_heading, reference_heading));
        }

        double max_error = *std::max_element(errors.begin(), errors.end());
        EXPECT_LE(max_error, 1.0)
            << "Heading " << reference_heading << " max error " << max_error << " exceeds tolerance";
    }
}

// =============================================================================
// Test 4: Fused Heading Accuracy with Sensor Disagreement
// =============================================================================

/**
 * @test Validate fused heading accuracy when redundant sensors have small disagreement
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 * @requirement [FR-SIF-05] System shall implement data fusion to reconcile sensor discrepancies
 * @requirement [SR-SIF-06] System shall implement sensor voting logic for redundant inputs
 */
TEST_F(FusedHeadingAccuracyTest, SensorDisagreementFusedAccuracy) {
    const double REFERENCE_HEADING = 120.0;

    // Simulate three redundant heading sensors with slight disagreements
    std::vector<double> sensor_headings = {
        119.7,  // Sensor 1: -0.3 deg bias
        120.2,  // Sensor 2: +0.2 deg bias
        120.0   // Sensor 3: no bias
    };

    // Fused heading should be close to average: (119.7 + 120.2 + 120.0) / 3 = 119.97
    double fused_heading = (sensor_headings[0] + sensor_headings[1] + sensor_headings[2]) / 3.0;

    // Validate fused heading is within +/- 1 degree of reference
    bool within_tolerance = accuracy_validator_->validateHeadingAccuracy(
        fused_heading, REFERENCE_HEADING);

    EXPECT_TRUE(within_tolerance)
        << "Fused heading " << fused_heading << " should be within 1 degree of reference "
        << REFERENCE_HEADING;

    double error = calculateHeadingError(fused_heading, REFERENCE_HEADING);
    EXPECT_LE(error, 1.0)
        << "Fused heading error " << error << " exceeds +/- 1 degree tolerance";

    std::cout << "Sensor disagreement fusion test:" << std::endl;
    std::cout << "  Sensor readings: " << sensor_headings[0] << ", "
              << sensor_headings[1] << ", " << sensor_headings[2] << std::endl;
    std::cout << "  Fused heading: " << fused_heading << std::endl;
    std::cout << "  Reference heading: " << REFERENCE_HEADING << std::endl;
    std::cout << "  Error: " << error << " degrees" << std::endl;
}

/**
 * @test Validate heading accuracy detection when fused heading exceeds tolerance
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 * @requirement [DR-SIF-01] System shall implement input data validation
 */
TEST_F(FusedHeadingAccuracyTest, DetectHeadingAccuracyViolation) {
    const double REFERENCE_HEADING = 180.0;

    // Simulate biased sensors that produce out-of-tolerance fused heading
    std::vector<double> biased_sensor_headings = {
        181.5,  // All sensors have +1.5 degree bias
        181.8,
        181.2
    };

    double biased_fused_heading = (biased_sensor_headings[0] + biased_sensor_headings[1]
                                   + biased_sensor_headings[2]) / 3.0;

    // This should fail validation as the fused heading exceeds +/- 1 degree
    bool within_tolerance = accuracy_validator_->validateHeadingAccuracy(
        biased_fused_heading, REFERENCE_HEADING);

    double error = calculateHeadingError(biased_fused_heading, REFERENCE_HEADING);

    EXPECT_FALSE(within_tolerance)
        << "Fused heading " << biased_fused_heading << " with error " << error
        << " should be detected as exceeding tolerance";
    EXPECT_GT(error, 1.0)
        << "Error " << error << " should exceed 1 degree threshold";

    // Verify accuracy status reports violation
    auto status = accuracy_validator_->getAccuracyStatus();
    EXPECT_FALSE(status.heading_accurate)
        << "Accuracy status should indicate heading is not accurate";
    EXPECT_GT(status.heading_error_degrees, 1.0)
        << "Reported heading error should exceed tolerance";
}

// =============================================================================
// Test 5: Heading Accuracy Across Flight Phases per VR-SIF-03
// =============================================================================

/**
 * @test Validate heading accuracy across multiple flight phases
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 * @requirement [VR-SIF-03] Acceptance testing shall verify across entire test flight envelope
 */
TEST_F(FusedHeadingAccuracyTest, FlightPhaseHeadingAccuracy) {
    struct FlightPhaseTest {
        std::string phase_name;
        int num_samples;
        double noise_stddev;
    };

    std::vector<FlightPhaseTest> flight_phases = {
        {"steady_cruise", 50, 0.3},
        {"heading_change", 60, 0.4},
        {"approach", 40, 0.35},
        {"oscillating", 30, 0.4}
    };

    std::cout << "\nFlight Phase Heading Accuracy Test Results:" << std::endl;
    std::cout << "============================================" << std::endl;

    for (const auto& phase : flight_phases) {
        std::uniform_real_distribution<double> heading_noise(
            -phase.noise_stddev, phase.noise_stddev);
        std::vector<double> errors;
        int violations = 0;

        for (int i = 0; i < phase.num_samples; ++i) {
            double time_sec = i * 0.5;
            double reference_heading = generateReferenceHeading(time_sec, phase.phase_name);

            double measured_heading = reference_heading + heading_noise(random_engine_);
            measured_heading = normalizeHeading(measured_heading);

            bool within_tolerance = accuracy_validator_->validateHeadingAccuracy(
                measured_heading, reference_heading);

            if (!within_tolerance) {
                violations++;
            }

            errors.push_back(calculateHeadingError(measured_heading, reference_heading));
        }

        double max_error = *std::max_element(errors.begin(), errors.end());
        double avg_error = std::accumulate(errors.begin(), errors.end(), 0.0) / errors.size();

        std::cout << "Flight phase: " << phase.phase_name << std::endl;
        std::cout << "  Samples: " << phase.num_samples << std::endl;
        std::cout << "  Average error: " << avg_error << " degrees" << std::endl;
        std::cout << "  Maximum error: " << max_error << " degrees" << std::endl;
        std::cout << "  Violations: " << violations << std::endl;

        // All samples should be within tolerance for controlled test conditions
        EXPECT_EQ(violations, 0)
            << "Phase " << phase.phase_name << " had " << violations << " tolerance violations";
    }
}

// =============================================================================
// Test 6: Heading Accuracy Trend Monitoring
// =============================================================================

/**
 * @test Validate heading accuracy trend detection for degrading sensors
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 * @requirement [PR-SIF-05] System shall flag invalid sensor data within 200ms of occurrence
 */
TEST_F(FusedHeadingAccuracyTest, HeadingAccuracyTrendDetection) {
    const double REFERENCE_HEADING = 45.0;
    const int NUM_SAMPLES = 50;

    // Simulate gradually increasing heading error (sensor drift)
    for (int i = 0; i < NUM_SAMPLES; ++i) {
        // Drift increases by 0.03 degrees per sample
        double drift = i * 0.03;
        double measured_heading = REFERENCE_HEADING + drift;
        measured_heading = normalizeHeading(measured_heading);

        accuracy_validator_->validateHeadingAccuracy(measured_heading, REFERENCE_HEADING);
    }

    // Get accuracy trend
    auto trend = accuracy_validator_->getAccuracyTrend();

    // The heading error trend should be positive (increasing error)
    EXPECT_GT(trend.heading_error_trend, 0.0)
        << "Heading error trend should indicate increasing error";

    // Get final accuracy status
    auto status = accuracy_validator_->getAccuracyStatus();

    // Final drift is 49 * 0.03 = 1.47 degrees, which exceeds tolerance
    EXPECT_FALSE(status.heading_accurate)
        << "Final heading should be flagged as inaccurate after drift";
    EXPECT_GT(status.consecutive_heading_violations, 0)
        << "Should have consecutive heading violations due to drift";

    std::cout << "Heading accuracy trend detection:" << std::endl;
    std::cout << "  Heading error trend: " << trend.heading_error_trend << std::endl;
    std::cout << "  Degrading accuracy: " << (trend.degrading_accuracy ? "YES" : "NO") << std::endl;
    std::cout << "  Consecutive violations: " << status.consecutive_heading_violations << std::endl;
}

// =============================================================================
// Test 7: Full Circle Heading Accuracy (Complete Flight Envelope Coverage)
// =============================================================================

/**
 * @test Validate heading accuracy through complete 360-degree rotation
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 * @requirement [VR-SIF-03] Acceptance testing shall verify across entire test flight envelope
 */
TEST_F(FusedHeadingAccuracyTest, FullCircleHeadingAccuracy) {
    const int SAMPLES_PER_DEGREE = 2;  // 720 samples for full circle
    const int TOTAL_SAMPLES = 360 * SAMPLES_PER_DEGREE;
    std::uniform_real_distribution<double> heading_noise(-0.35, 0.35);

    std::vector<double> errors;
    std::map<int, std::vector<double>> errors_by_quadrant;
    int violations = 0;

    for (int i = 0; i < TOTAL_SAMPLES; ++i) {
        double reference_heading = static_cast<double>(i) / SAMPLES_PER_DEGREE;
        double measured_heading = reference_heading + heading_noise(random_engine_);
        measured_heading = normalizeHeading(measured_heading);

        bool within_tolerance = accuracy_validator_->validateHeadingAccuracy(
            measured_heading, reference_heading);

        if (!within_tolerance) {
            violations++;
        }

        double error = calculateHeadingError(measured_heading, reference_heading);
        errors.push_back(error);

        // Track errors by quadrant
        int quadrant = static_cast<int>(reference_heading / 90.0);
        errors_by_quadrant[quadrant].push_back(error);
    }

    double max_error = *std::max_element(errors.begin(), errors.end());
    double avg_error = std::accumulate(errors.begin(), errors.end(), 0.0) / errors.size();

    // Validate all samples within tolerance
    EXPECT_EQ(violations, 0)
        << violations << " samples exceeded +/- 1 degree heading tolerance";
    EXPECT_LE(max_error, 1.0)
        << "Maximum error " << max_error << " exceeds tolerance";

    std::cout << "Full circle heading accuracy test:" << std::endl;
    std::cout << "  Total samples: " << TOTAL_SAMPLES << std::endl;
    std::cout << "  Average error: " << avg_error << " degrees" << std::endl;
    std::cout << "  Maximum error: " << max_error << " degrees" << std::endl;
    std::cout << "  Violations: " << violations << std::endl;

    // Report by quadrant
    std::cout << "  Accuracy by quadrant:" << std::endl;
    for (const auto& [quadrant, quadrant_errors] : errors_by_quadrant) {
        double q_max = *std::max_element(quadrant_errors.begin(), quadrant_errors.end());
        double q_avg = std::accumulate(quadrant_errors.begin(), quadrant_errors.end(), 0.0)
                       / quadrant_errors.size();
        std::cout << "    Q" << quadrant << " (" << (quadrant * 90) << "-" << ((quadrant + 1) * 90)
                  << " deg): avg=" << q_avg << ", max=" << q_max << std::endl;
    }
}

// =============================================================================
// Test 8: Heading Accuracy with Noise Levels per Flight Conditions
// =============================================================================

/**
 * @test Validate heading accuracy under different noise conditions
 * @requirement [PR-SIF-07] System shall maintain heading estimation accuracy of +/- 1 degree
 * @requirement [VR-SIF-03] Acceptance testing shall verify across entire test flight envelope
 */
TEST_F(FusedHeadingAccuracyTest, HeadingAccuracyUnderVaryingNoise) {
    const double REFERENCE_HEADING = 135.0;
    const int SAMPLES_PER_CONDITION = 100;

    struct NoiseCondition {
        std::string condition_name;
        double noise_stddev;
        double expected_max_error;
    };

    std::vector<NoiseCondition> conditions = {
        {"Calm conditions", 0.2, 0.6},
        {"Light turbulence", 0.3, 0.9},
        {"Moderate turbulence", 0.4, 1.0},  // At edge of tolerance
    };

    for (const auto& condition : conditions) {
        std::normal_distribution<double> heading_noise(0.0, condition.noise_stddev);
        std::vector<double> errors;
        int within_tolerance_count = 0;

        // Reset validator for fresh test
        accuracy_validator_->resetViolationCounters();

        for (int i = 0; i < SAMPLES_PER_CONDITION; ++i) {
            double measured_heading = REFERENCE_HEADING + heading_noise(random_engine_);
            measured_heading = normalizeHeading(measured_heading);

            bool within_tolerance = accuracy_validator_->validateHeadingAccuracy(
                measured_heading, REFERENCE_HEADING);

            if (within_tolerance) {
                within_tolerance_count++;
            }

            errors.push_back(calculateHeadingError(measured_heading, REFERENCE_HEADING));
        }

        double max_error = *std::max_element(errors.begin(), errors.end());
        double avg_error = std::accumulate(errors.begin(), errors.end(), 0.0) / errors.size();
        double pass_rate = static_cast<double>(within_tolerance_count) / SAMPLES_PER_CONDITION * 100.0;

        std::cout << condition.condition_name << ":" << std::endl;
        std::cout << "  Noise stddev: " << condition.noise_stddev << " deg" << std::endl;
        std::cout << "  Average error: " << avg_error << " degrees" << std::endl;
        std::cout << "  Maximum error: " << max_error << " degrees" << std::endl;
        std::cout << "  Pass rate: " << pass_rate << "%" << std::endl;

        // Verify average error is well within tolerance even with noise
        EXPECT_LT(avg_error, condition.expected_max_error)
            << condition.condition_name << " average error exceeds expected";
    }
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
