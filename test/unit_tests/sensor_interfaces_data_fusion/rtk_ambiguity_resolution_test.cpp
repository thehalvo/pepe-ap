/**
 * @file rtk_ambiguity_resolution_test.cpp
 * @brief Unit tests for RTK carrier phase integer ambiguity resolution per DO-178C
 *
 * This test file validates the LAMBDA algorithm implementation for RTK positioning
 * as required by the sensor interface and data fusion requirements:
 *
 * - [FR-SIF-02]: System shall accept real time data from INS/GPS systems
 * - [FR-SIF-05]: System shall implement data fusion processes using Kalman filtering
 * - [PR-SIF-03]: GPS integration shall maintain horizontal position error < 10m
 * - [PR-SIF-04]: Sensor pipeline latency from raw reading to fused state < 50ms
 * - [PR-FCC-01]: FCC iteration cycle within 20ms
 * - [CR-SW-01]: DAL A software modules shall achieve MC/DC structural coverage
 *
 * Test coverage includes:
 * - LAMBDA decorrelation and integer search
 * - Cycle slip detection across multiple methods
 * - Integer constraint solving
 * - RTK positioning engine integration
 * - Processing time compliance
 * - Certification evidence generation
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "sensors/rtk_ambiguity_resolution.h"
#include <chrono>
#include <random>
#include <cmath>

namespace autopilot {
namespace sensors {
namespace rtk {
namespace test {

/**
 * @brief Test fixture for RTK ambiguity resolution testing
 */
class RTKAmbiguityResolutionTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Configure RTK parameters for testing
        config_.ratio_test_threshold = 2.5;
        config_.success_rate_threshold = 0.99;
        config_.max_candidates = 5;
        config_.geometry_free_threshold_cycles = 0.1;
        config_.melbourne_wubbena_threshold_cycles = 1.5;
        config_.doppler_threshold_cycles = 0.5;
        config_.min_lock_time_ms = 500;
        config_.l1_phase_sigma_cycles = 0.003;
        config_.l2_phase_sigma_cycles = 0.004;

        // Initialize random generator with fixed seed for reproducibility
        rng_.seed(42);
    }

    void TearDown() override {
    }

    /**
     * @brief Create simulated carrier phase measurements
     */
    std::vector<CarrierPhaseMeasurement> createMeasurements(
        int num_satellites,
        const Eigen::Vector3d& receiver_position,
        bool add_noise = true) {

        std::vector<CarrierPhaseMeasurement> measurements;

        for (int i = 0; i < num_satellites; ++i) {
            CarrierPhaseMeasurement meas;
            meas.satellite_prn = i + 1;
            meas.constellation = 0;  // GPS

            // Generate satellite positions in typical geometry
            double azimuth = i * 2.0 * M_PI / num_satellites;
            double elevation = 30.0 + (i % 4) * 15.0;  // 30 to 75 degrees
            double elevation_rad = elevation * M_PI / 180.0;

            // Satellite at GPS orbital radius
            double orbital_radius = 26559000.0;  // meters
            meas.satellite_position_ecef_m = Eigen::Vector3d(
                receiver_position.x() + orbital_radius * std::cos(elevation_rad) * std::cos(azimuth),
                receiver_position.y() + orbital_radius * std::cos(elevation_rad) * std::sin(azimuth),
                receiver_position.z() + orbital_radius * std::sin(elevation_rad)
            );

            meas.satellite_velocity_ecef_ms = Eigen::Vector3d(0, 3880, 0);

            // Geometric range
            double range = (meas.satellite_position_ecef_m - receiver_position).norm();

            // True integer ambiguities (known for testing)
            int true_n1 = 1000000 + i * 1234;
            int true_n2 = 800000 + i * 987;

            // L1 measurements
            meas.l1_carrier_phase_cycles = range / GPS_L1_WAVELENGTH_M + true_n1;
            meas.l1_pseudorange_m = range;
            meas.l1_doppler_hz = 0.0;
            meas.l1_cnr_db_hz = 42.0 + (i % 5);
            meas.l1_valid = true;
            meas.l1_lock_time_ms = 10000;

            // L2 measurements
            meas.l2_carrier_phase_cycles = range / GPS_L2_WAVELENGTH_M + true_n2;
            meas.l2_pseudorange_m = range;
            meas.l2_doppler_hz = 0.0;
            meas.l2_cnr_db_hz = 38.0 + (i % 5);
            meas.l2_valid = true;
            meas.l2_lock_time_ms = 10000;

            // L5 not used
            meas.l5_valid = false;

            meas.half_cycle_ambiguity_resolved = true;

            // Add measurement noise
            if (add_noise) {
                std::normal_distribution<double> phase_noise(0.0, 0.003);
                std::normal_distribution<double> code_noise(0.0, 0.3);

                meas.l1_carrier_phase_cycles += phase_noise(rng_);
                meas.l2_carrier_phase_cycles += phase_noise(rng_);
                meas.l1_pseudorange_m += code_noise(rng_);
                meas.l2_pseudorange_m += code_noise(rng_);
            }

            meas.ionosphere_delay_l1_m = 0.0;
            meas.troposphere_delay_m = 0.0;
            meas.satellite_clock_bias_m = 0.0;
            meas.timestamp = std::chrono::steady_clock::now();
            meas.gps_time_of_week_ms = 0;

            measurements.push_back(meas);
        }

        return measurements;
    }

    /**
     * @brief Create measurements with a cycle slip on specified satellite
     */
    std::vector<CarrierPhaseMeasurement> createMeasurementsWithCycleSlip(
        const std::vector<CarrierPhaseMeasurement>& base_measurements,
        uint8_t slip_prn,
        int l1_slip_cycles,
        int l2_slip_cycles) {

        auto measurements = base_measurements;

        for (auto& meas : measurements) {
            if (meas.satellite_prn == slip_prn) {
                meas.l1_carrier_phase_cycles += l1_slip_cycles;
                meas.l2_carrier_phase_cycles += l2_slip_cycles;
            }
        }

        return measurements;
    }

    RTKConfig config_;
    std::mt19937 rng_;
};

//=============================================================================
// Cycle Slip Detector Tests
//=============================================================================

class CycleSlipDetectorTest : public RTKAmbiguityResolutionTest {};

/**
 * @test Test cycle slip detector initialization
 * @requirement FR-SIF-05, SR-SIF-04
 */
TEST_F(CycleSlipDetectorTest, InitializationSuccess) {
    CycleSlipDetector detector;
    EXPECT_TRUE(detector.initialize(config_));
    EXPECT_TRUE(detector.isHealthy());
}

/**
 * @test Test geometry free cycle slip detection
 * @requirement FR-SIF-06, PR-SIF-05
 */
TEST_F(CycleSlipDetectorTest, GeometryFreeDetection) {
    CycleSlipDetector detector;
    ASSERT_TRUE(detector.initialize(config_));

    Eigen::Vector3d receiver_pos(4000000, 1000000, 4500000);

    // Create base measurements
    auto prev_measurements = createMeasurements(8, receiver_pos, false);

    // Create measurements with L1 cycle slip
    auto curr_measurements = createMeasurementsWithCycleSlip(prev_measurements, 3, 5, 0);

    // Process first epoch to establish history
    auto results1 = detector.detect(prev_measurements, {}, 0.1);

    // Process second epoch with cycle slip
    auto results2 = detector.detect(curr_measurements, prev_measurements, 0.1);

    // Should detect cycle slip on satellite 3
    bool slip_detected = false;
    for (const auto& result : results2) {
        if (result.satellite_prn == 3 && result.slip_type != CycleSlipType::NONE) {
            slip_detected = true;
            EXPECT_GT(result.detection_confidence, 0.5);
        }
    }
    EXPECT_TRUE(slip_detected) << "Geometry free cycle slip not detected";
}

/**
 * @test Test Melbourne Wubbena cycle slip detection
 * @requirement FR-SIF-06, PR-SIF-05
 */
TEST_F(CycleSlipDetectorTest, MelbourneWubbenaDetection) {
    CycleSlipDetector detector;
    ASSERT_TRUE(detector.initialize(config_));

    Eigen::Vector3d receiver_pos(4000000, 1000000, 4500000);
    auto prev_measurements = createMeasurements(8, receiver_pos, false);

    // Process several epochs to build up MW filter
    std::vector<CarrierPhaseMeasurement> prev = prev_measurements;
    for (int i = 0; i < 10; ++i) {
        auto curr = prev;
        detector.detect(curr, prev, 0.1);
        prev = curr;
    }

    // Now add a wide lane cycle slip (affects L1 - L2)
    auto curr_with_slip = createMeasurementsWithCycleSlip(prev, 5, 3, 0);

    auto results = detector.detect(curr_with_slip, prev, 0.1);

    bool slip_detected = false;
    for (const auto& result : results) {
        if (result.satellite_prn == 5) {
            if (result.slip_type == CycleSlipType::MELBOURNE_WUBBENA_DETECTED ||
                result.slip_type == CycleSlipType::MULTIPLE_SOURCES) {
                slip_detected = true;
            }
        }
    }
    EXPECT_TRUE(slip_detected) << "Melbourne Wubbena cycle slip not detected";
}

/**
 * @test Test loss of lock detection
 * @requirement FR-SIF-06
 */
TEST_F(CycleSlipDetectorTest, LossOfLockDetection) {
    CycleSlipDetector detector;
    ASSERT_TRUE(detector.initialize(config_));

    Eigen::Vector3d receiver_pos(4000000, 1000000, 4500000);
    auto prev_measurements = createMeasurements(8, receiver_pos, false);

    // Simulate loss of lock by resetting lock time
    auto curr_measurements = prev_measurements;
    for (auto& meas : curr_measurements) {
        if (meas.satellite_prn == 4) {
            meas.l1_lock_time_ms = 100;  // Reset to small value
            meas.l2_lock_time_ms = 100;
        }
    }

    detector.detect(prev_measurements, {}, 0.1);
    auto results = detector.detect(curr_measurements, prev_measurements, 0.1);

    bool loss_detected = false;
    for (const auto& result : results) {
        if (result.satellite_prn == 4 && result.slip_type == CycleSlipType::LOSS_OF_LOCK) {
            loss_detected = true;
            EXPECT_GE(result.detection_confidence, 0.8);
        }
    }
    EXPECT_TRUE(loss_detected) << "Loss of lock not detected";
}

/**
 * @test Test no false positives without cycle slips
 * @requirement SR-FEP-05
 */
TEST_F(CycleSlipDetectorTest, NoFalsePositives) {
    CycleSlipDetector detector;
    ASSERT_TRUE(detector.initialize(config_));

    Eigen::Vector3d receiver_pos(4000000, 1000000, 4500000);
    auto measurements = createMeasurements(8, receiver_pos, true);

    // Process multiple epochs with normal noise, no slips
    std::vector<CarrierPhaseMeasurement> prev = measurements;
    int false_positives = 0;

    for (int i = 0; i < 100; ++i) {
        // Add small random phase changes consistent with normal operation
        auto curr = prev;
        for (auto& meas : curr) {
            std::normal_distribution<double> small_change(0.0, 0.001);
            meas.l1_carrier_phase_cycles += small_change(rng_);
            meas.l2_carrier_phase_cycles += small_change(rng_);
        }

        auto results = detector.detect(curr, prev, 0.1);
        for (const auto& r : results) {
            if (r.slip_type != CycleSlipType::NONE) {
                false_positives++;
            }
        }
        prev = curr;
    }

    // Allow up to 1% false positive rate
    EXPECT_LT(false_positives, 8) << "Too many false positive cycle slip detections";
}

//=============================================================================
// LAMBDA Algorithm Tests
//=============================================================================

class LAMBDAAlgorithmTest : public RTKAmbiguityResolutionTest {};

/**
 * @test Test LAMBDA algorithm initialization
 * @requirement CR-SW-05
 */
TEST_F(LAMBDAAlgorithmTest, InitializationSuccess) {
    LAMBDAAlgorithm lambda;
    EXPECT_TRUE(lambda.initialize(config_));
}

/**
 * @test Test decorrelation transform
 * @requirement FR-SIF-05
 */
TEST_F(LAMBDAAlgorithmTest, DecorrelationTransform) {
    LAMBDAAlgorithm lambda;
    ASSERT_TRUE(lambda.initialize(config_));

    // Create a typical ambiguity covariance matrix
    int n = 5;
    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(n, n) * 0.01;

    // Add some correlation
    Q(0, 1) = Q(1, 0) = 0.005;
    Q(1, 2) = Q(2, 1) = 0.003;
    Q(2, 3) = Q(3, 2) = 0.004;

    Eigen::MatrixXd L, D;
    Eigen::MatrixXi Z;

    EXPECT_TRUE(lambda.decorrelate(Q, L, D, Z));

    // Z should be integer matrix with determinant +/- 1
    EXPECT_NEAR(std::abs(Z.cast<double>().determinant()), 1.0, 1e-10);

    // L should be lower triangular with ones on diagonal
    for (int i = 0; i < n; ++i) {
        EXPECT_NEAR(L(i, i), 1.0, 1e-10);
        for (int j = i + 1; j < n; ++j) {
            EXPECT_NEAR(L(i, j), 0.0, 1e-10);
        }
    }

    // D should be diagonal with positive elements
    for (int i = 0; i < n; ++i) {
        EXPECT_GT(D(i, i), 0.0);
    }
}

/**
 * @test Test integer search finds correct solution
 * @requirement FR-SIF-05
 */
TEST_F(LAMBDAAlgorithmTest, IntegerSearchCorrectSolution) {
    LAMBDAAlgorithm lambda;
    ASSERT_TRUE(lambda.initialize(config_));

    // Create float ambiguities close to integers
    int n = 4;
    Eigen::VectorXd float_amb(n);
    float_amb << 100.02, 200.03, 300.01, 400.02;

    // Low variance covariance (high confidence float solution)
    Eigen::MatrixXd float_cov = Eigen::MatrixXd::Identity(n, n) * 0.001;

    std::vector<DoubleDifference> empty_obs;
    auto result = lambda.resolve(float_amb, float_cov, empty_obs, Eigen::Vector3d::Zero());

    EXPECT_EQ(result.status, RTKSolutionStatus::VALIDATED_FIXED);
    EXPECT_EQ(result.fixed_ambiguities(0), 100);
    EXPECT_EQ(result.fixed_ambiguities(1), 200);
    EXPECT_EQ(result.fixed_ambiguities(2), 300);
    EXPECT_EQ(result.fixed_ambiguities(3), 400);
    EXPECT_GT(result.ratio_test_value, config_.ratio_test_threshold);
}

/**
 * @test Test ambiguity resolution with realistic covariance
 * @requirement PR-SIF-03
 */
TEST_F(LAMBDAAlgorithmTest, RealisticCovariance) {
    LAMBDAAlgorithm lambda;
    ASSERT_TRUE(lambda.initialize(config_));

    int n = 6;

    // True integer ambiguities
    Eigen::VectorXi true_amb(n);
    true_amb << 12345, 23456, 34567, 45678, 56789, 67890;

    // Float ambiguities with some error
    std::normal_distribution<double> noise(0.0, 0.1);
    Eigen::VectorXd float_amb(n);
    for (int i = 0; i < n; ++i) {
        float_amb(i) = true_amb(i) + noise(rng_);
    }

    // Realistic covariance with correlations
    Eigen::MatrixXd float_cov(n, n);
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            float_cov(i, j) = 0.01 * std::exp(-0.3 * std::abs(i - j));
        }
    }

    std::vector<DoubleDifference> empty_obs;
    auto result = lambda.resolve(float_amb, float_cov, empty_obs, Eigen::Vector3d::Zero());

    EXPECT_TRUE(result.status == RTKSolutionStatus::VALIDATED_FIXED ||
                result.status == RTKSolutionStatus::FIXED_SOLUTION);

    // Check all ambiguities match true values
    for (int i = 0; i < n; ++i) {
        EXPECT_EQ(result.fixed_ambiguities(i), true_amb(i))
            << "Ambiguity " << i << " mismatch";
    }
}

/**
 * @test Test success rate computation
 * @requirement CR-SW-01
 */
TEST_F(LAMBDAAlgorithmTest, SuccessRateComputation) {
    LAMBDAAlgorithm lambda;
    ASSERT_TRUE(lambda.initialize(config_));

    int n = 4;
    Eigen::VectorXd float_amb(n);
    float_amb << 100.01, 200.02, 300.01, 400.01;

    // High confidence case
    Eigen::MatrixXd high_conf_cov = Eigen::MatrixXd::Identity(n, n) * 0.0001;
    double high_success = lambda.computeSuccessRate(float_amb, high_conf_cov);
    EXPECT_GT(high_success, 0.99);

    // Low confidence case
    Eigen::MatrixXd low_conf_cov = Eigen::MatrixXd::Identity(n, n) * 1.0;
    double low_success = lambda.computeSuccessRate(float_amb, low_conf_cov);
    EXPECT_LT(low_success, 0.5);
}

/**
 * @test Test processing time compliance
 * @requirement PR-FCC-01, PR-SIF-04
 */
TEST_F(LAMBDAAlgorithmTest, ProcessingTimeCompliance) {
    LAMBDAAlgorithm lambda;
    ASSERT_TRUE(lambda.initialize(config_));

    int n = 10;  // Realistic number of ambiguities
    std::normal_distribution<double> noise(0.0, 0.1);

    Eigen::VectorXd float_amb(n);
    for (int i = 0; i < n; ++i) {
        float_amb(i) = 10000 + i * 1000 + noise(rng_);
    }

    Eigen::MatrixXd float_cov = Eigen::MatrixXd::Identity(n, n) * 0.01;

    std::vector<DoubleDifference> empty_obs;

    // Time multiple resolutions
    std::vector<double> times_ms;
    for (int trial = 0; trial < 20; ++trial) {
        auto result = lambda.resolve(float_amb, float_cov, empty_obs, Eigen::Vector3d::Zero());
        times_ms.push_back(result.processing_time.count() / 1000.0);
    }

    // Calculate statistics
    double max_time = *std::max_element(times_ms.begin(), times_ms.end());
    double avg_time = std::accumulate(times_ms.begin(), times_ms.end(), 0.0) / times_ms.size();

    // Must complete within FCC cycle time
    EXPECT_LT(max_time, RTKConfig::MAX_PROCESSING_TIME_MS)
        << "Maximum processing time " << max_time << "ms exceeds limit";

    EXPECT_LT(avg_time, RTKConfig::MAX_PROCESSING_TIME_MS / 2.0)
        << "Average processing time " << avg_time << "ms too high";

    // Check statistics
    auto stats = lambda.getStatistics();
    EXPECT_EQ(stats.total_resolutions, 20);
    EXPECT_GT(stats.success_rate, 0.8);
}

/**
 * @test Test partial ambiguity resolution with constraints
 * @requirement FR-SIF-05
 */
TEST_F(LAMBDAAlgorithmTest, PartialResolutionWithConstraints) {
    LAMBDAAlgorithm lambda;
    ASSERT_TRUE(lambda.initialize(config_));

    int n = 6;
    Eigen::VectorXd float_amb(n);
    float_amb << 100.01, 200.02, 300.01, 400.02, 500.01, 600.02;

    Eigen::MatrixXd float_cov = Eigen::MatrixXd::Identity(n, n) * 0.01;

    // Fix first two ambiguities
    std::vector<IntegerConstraint> constraints;
    IntegerConstraint c1;
    c1.ambiguity_index = 0;
    c1.type = ConstraintType::FIXED_INTEGER;
    c1.fixed_value = 100;
    constraints.push_back(c1);

    IntegerConstraint c2;
    c2.ambiguity_index = 1;
    c2.type = ConstraintType::FIXED_INTEGER;
    c2.fixed_value = 200;
    constraints.push_back(c2);

    auto result = lambda.resolvePartial(float_amb, float_cov, constraints);

    EXPECT_TRUE(result.status == RTKSolutionStatus::PARTIAL_FIXED ||
                result.status == RTKSolutionStatus::VALIDATED_FIXED);

    // Check constrained ambiguities are correct
    EXPECT_EQ(result.fixed_ambiguities(0), 100);
    EXPECT_EQ(result.fixed_ambiguities(1), 200);
}

//=============================================================================
// Integer Constraint Solver Tests
//=============================================================================

class IntegerConstraintSolverTest : public RTKAmbiguityResolutionTest {};

/**
 * @test Test constraint solver initialization
 * @requirement CR-SW-05
 */
TEST_F(IntegerConstraintSolverTest, InitializationSuccess) {
    IntegerConstraintSolver solver;
    EXPECT_TRUE(solver.initialize(config_));
}

/**
 * @test Test solving with fixed constraints
 * @requirement FR-SIF-05
 */
TEST_F(IntegerConstraintSolverTest, FixedConstraints) {
    IntegerConstraintSolver solver;
    ASSERT_TRUE(solver.initialize(config_));

    int n = 5;
    Eigen::VectorXd float_sol(n);
    float_sol << 10.1, 20.2, 30.1, 40.2, 50.1;

    Eigen::MatrixXd cov = Eigen::MatrixXd::Identity(n, n) * 0.01;

    std::vector<IntegerConstraint> constraints;
    IntegerConstraint c;
    c.ambiguity_index = 2;
    c.type = ConstraintType::FIXED_INTEGER;
    c.fixed_value = 30;
    constraints.push_back(c);

    Eigen::VectorXi solution;
    double residual;

    EXPECT_TRUE(solver.solve(float_sol, cov, constraints, solution, residual));

    EXPECT_EQ(solution(2), 30);  // Constraint enforced
    EXPECT_EQ(solution(0), 10);  // Others rounded
    EXPECT_EQ(solution(1), 20);
}

/**
 * @test Test bounded constraints
 * @requirement FR-SIF-05
 */
TEST_F(IntegerConstraintSolverTest, BoundedConstraints) {
    IntegerConstraintSolver solver;
    ASSERT_TRUE(solver.initialize(config_));

    int n = 3;
    Eigen::VectorXd float_sol(n);
    float_sol << 15.6, 25.3, 35.8;

    Eigen::MatrixXd cov = Eigen::MatrixXd::Identity(n, n) * 0.01;

    std::vector<IntegerConstraint> constraints;
    IntegerConstraint c;
    c.ambiguity_index = 0;
    c.type = ConstraintType::BOUNDED;
    c.lower_bound = 10;
    c.upper_bound = 14;  // Tighter than rounded value (16)
    constraints.push_back(c);

    Eigen::VectorXi solution;
    double residual;

    EXPECT_TRUE(solver.solve(float_sol, cov, constraints, solution, residual));

    EXPECT_GE(solution(0), 10);
    EXPECT_LE(solution(0), 14);
}

/**
 * @test Test constraint consistency check
 * @requirement SR-SIF-06
 */
TEST_F(IntegerConstraintSolverTest, ConsistencyCheck) {
    IntegerConstraintSolver solver;
    ASSERT_TRUE(solver.initialize(config_));

    int n = 3;
    Eigen::VectorXd float_sol(n);
    float_sol << 10.05, 20.1, 30.02;

    // Consistent constraint
    std::vector<IntegerConstraint> good_constraints;
    IntegerConstraint c1;
    c1.ambiguity_index = 0;
    c1.type = ConstraintType::FIXED_INTEGER;
    c1.fixed_value = 10;
    good_constraints.push_back(c1);

    EXPECT_TRUE(solver.checkConsistency(float_sol, good_constraints, 0.5));

    // Inconsistent constraint
    std::vector<IntegerConstraint> bad_constraints;
    IntegerConstraint c2;
    c2.ambiguity_index = 0;
    c2.type = ConstraintType::FIXED_INTEGER;
    c2.fixed_value = 100;  // Very different from float value
    bad_constraints.push_back(c2);

    EXPECT_FALSE(solver.checkConsistency(float_sol, bad_constraints, 0.5));
}

//=============================================================================
// RTK Positioning Engine Tests
//=============================================================================

class RTKPositioningEngineTest : public RTKAmbiguityResolutionTest {};

/**
 * @test Test RTK engine initialization
 * @requirement CR-SW-05, DR-FCC-06
 */
TEST_F(RTKPositioningEngineTest, InitializationSuccess) {
    RTKPositioningEngine engine;
    EXPECT_TRUE(engine.initialize(config_));
    EXPECT_TRUE(engine.isHealthy());
    EXPECT_EQ(engine.getStatus(), RTKSolutionStatus::NO_SOLUTION);
}

/**
 * @test Test RTK processing with simulated measurements
 * @requirement FR-SIF-02, PR-SIF-03
 */
TEST_F(RTKPositioningEngineTest, ProcessMeasurements) {
    RTKPositioningEngine engine;
    ASSERT_TRUE(engine.initialize(config_));

    // Base station position
    Eigen::Vector3d base_pos(4000000, 1000000, 4500000);

    // Rover position (short baseline for RTK)
    Eigen::Vector3d rover_pos = base_pos + Eigen::Vector3d(100, 50, 20);

    auto base_meas = createMeasurements(8, base_pos, false);
    auto rover_meas = createMeasurements(8, rover_pos, true);

    auto result = engine.process(rover_meas, base_meas, base_pos);

    // Should get at least a float solution
    EXPECT_NE(result.status, RTKSolutionStatus::NO_SOLUTION);
    EXPECT_GT(engine.getNumFixedAmbiguities(), 0);
}

/**
 * @test Test RTK reset functionality
 * @requirement SR-FCC-05
 */
TEST_F(RTKPositioningEngineTest, ResetFunctionality) {
    RTKPositioningEngine engine;
    ASSERT_TRUE(engine.initialize(config_));

    // Process some measurements
    Eigen::Vector3d base_pos(4000000, 1000000, 4500000);
    Eigen::Vector3d rover_pos = base_pos + Eigen::Vector3d(100, 50, 20);

    auto base_meas = createMeasurements(8, base_pos, false);
    auto rover_meas = createMeasurements(8, rover_pos, false);

    engine.process(rover_meas, base_meas, base_pos);

    // Reset
    engine.reset();

    EXPECT_EQ(engine.getStatus(), RTKSolutionStatus::NO_SOLUTION);
    EXPECT_EQ(engine.getNumFixedAmbiguities(), 0);
    EXPECT_TRUE(engine.isHealthy());
}

/**
 * @test Test certification evidence generation
 * @requirement CR-DEL-01, VR-FCC-05
 */
TEST_F(RTKPositioningEngineTest, CertificationEvidenceGeneration) {
    RTKPositioningEngine engine;
    ASSERT_TRUE(engine.initialize(config_));

    Eigen::Vector3d base_pos(4000000, 1000000, 4500000);
    Eigen::Vector3d rover_pos = base_pos + Eigen::Vector3d(100, 50, 20);

    auto base_meas = createMeasurements(8, base_pos, false);
    auto rover_meas = createMeasurements(8, rover_pos, false);

    // Process multiple epochs
    for (int i = 0; i < 10; ++i) {
        engine.process(rover_meas, base_meas, base_pos);
    }

    auto evidence = engine.generateCertificationEvidence();

    EXPECT_GT(evidence.size(), 0);

    // Check timing evidence
    bool has_timing_evidence = false;
    for (const auto& e : evidence) {
        if (e.requirement_id == "PR-FCC-01") {
            has_timing_evidence = true;
            EXPECT_TRUE(e.passed) << "Timing requirement violated: measured "
                                  << e.measured_value << "ms, required "
                                  << e.required_value << "ms";
        }
    }
    EXPECT_TRUE(has_timing_evidence);
}

//=============================================================================
// Double Difference Formation Tests
//=============================================================================

class DoubleDifferenceTest : public RTKAmbiguityResolutionTest {};

/**
 * @test Test double difference formation
 * @requirement FR-SIF-05
 */
TEST_F(DoubleDifferenceTest, FormDoubleDifferences) {
    Eigen::Vector3d base_pos(4000000, 1000000, 4500000);
    Eigen::Vector3d rover_pos = base_pos + Eigen::Vector3d(100, 50, 20);

    auto base_meas = createMeasurements(8, base_pos, false);
    auto rover_meas = createMeasurements(8, rover_pos, false);

    uint8_t ref_prn = selectReferenceSatellite(rover_meas);
    EXPECT_GT(ref_prn, 0);

    auto dds = formDoubleDifferences(rover_meas, base_meas, ref_prn);

    // Should have n-1 double differences (one less than satellites)
    EXPECT_EQ(dds.size(), 7);

    for (const auto& dd : dds) {
        EXPECT_TRUE(dd.valid);
        EXPECT_NE(dd.satellite_prn, ref_prn);
        EXPECT_EQ(dd.reference_prn, ref_prn);

        // DD should remove common mode errors
        // Geometry vector should have magnitude around sqrt(2) for typical geometry
        EXPECT_GT(dd.geometry_vector.norm(), 0.1);
        EXPECT_LT(dd.geometry_vector.norm(), 3.0);
    }
}

/**
 * @test Test reference satellite selection
 * @requirement FR-SIF-05
 */
TEST_F(DoubleDifferenceTest, ReferenceSatelliteSelection) {
    Eigen::Vector3d receiver_pos(4000000, 1000000, 4500000);
    auto measurements = createMeasurements(8, receiver_pos, false);

    // Modify one satellite to have highest CNR
    measurements[3].l1_cnr_db_hz = 50.0;
    measurements[3].l2_cnr_db_hz = 48.0;

    uint8_t ref_prn = selectReferenceSatellite(measurements);

    EXPECT_EQ(ref_prn, measurements[3].satellite_prn);
}

//=============================================================================
// Combination Tests
//=============================================================================

class CombinationTest : public RTKAmbiguityResolutionTest {};

/**
 * @test Test ionosphere free combination
 * @requirement FR-SIF-05
 */
TEST_F(CombinationTest, IonosphereFree) {
    // With equal phases, ionosphere free should give zero (no ionosphere)
    double l1 = 1000000.0;
    double l2 = 1000000.0;

    double if_phase = ionosphereFreePhase(l1, l2);

    // Result depends on wavelength ratio
    EXPECT_NEAR(if_phase,
                (1575.42 * 1575.42 * l1 * GPS_L1_WAVELENGTH_M -
                 1227.60 * 1227.60 * l2 * GPS_L2_WAVELENGTH_M) /
                (1575.42 * 1575.42 - 1227.60 * 1227.60),
                1e-6);
}

/**
 * @test Test wide lane combination
 * @requirement FR-SIF-05
 */
TEST_F(CombinationTest, WideLane) {
    double l1 = 100.0;
    double l2 = 100.0;

    double wl = wideLanePhase(l1, l2);

    // Wide lane should be zero for equal phases
    EXPECT_NEAR(wl, 0.0, 1e-10);
}

/**
 * @test Test Melbourne Wubbena combination
 * @requirement FR-SIF-05
 */
TEST_F(CombinationTest, MelbourneWubbena) {
    // For consistent measurements, MW should be close to integer
    double l1_phase = 1000000.0;
    double l2_phase = 800000.0;
    double l1_code = l1_phase * GPS_L1_WAVELENGTH_M;
    double l2_code = l2_phase * GPS_L2_WAVELENGTH_M;

    double mw = melbourneWubbena(l1_phase, l2_phase, l1_code, l2_code);

    // MW combination should give wide lane ambiguity
    double expected_wl_amb = l1_phase - l2_phase;
    EXPECT_NEAR(mw, expected_wl_amb, 1.0);  // Within 1 cycle
}

/**
 * @test Test geometry free combination
 * @requirement FR-SIF-05
 */
TEST_F(CombinationTest, GeometryFree) {
    double l1 = 1000000.0;
    double l2 = 800000.0;

    double gf = geometryFreePhase(l1, l2);

    double expected = l1 * GPS_L1_WAVELENGTH_M - l2 * GPS_L2_WAVELENGTH_M;
    EXPECT_NEAR(gf, expected, 1e-10);
}

//=============================================================================
// Performance and Stress Tests
//=============================================================================

class RTKPerformanceTest : public RTKAmbiguityResolutionTest {};

/**
 * @test Test processing time under load
 * @requirement PR-FCC-01, PR-SIF-04, CR-PT-05
 */
TEST_F(RTKPerformanceTest, ProcessingTimeUnderLoad) {
    RTKPositioningEngine engine;
    ASSERT_TRUE(engine.initialize(config_));

    Eigen::Vector3d base_pos(4000000, 1000000, 4500000);
    Eigen::Vector3d rover_pos = base_pos + Eigen::Vector3d(100, 50, 20);

    std::vector<std::chrono::microseconds> processing_times;

    for (int trial = 0; trial < 100; ++trial) {
        auto base_meas = createMeasurements(10, base_pos, true);
        auto rover_meas = createMeasurements(10, rover_pos, true);

        auto result = engine.process(rover_meas, base_meas, base_pos);
        processing_times.push_back(result.processing_time);
    }

    // Calculate statistics
    uint64_t max_time_us = 0;
    uint64_t total_time_us = 0;
    for (const auto& t : processing_times) {
        max_time_us = std::max(max_time_us, static_cast<uint64_t>(t.count()));
        total_time_us += t.count();
    }

    double avg_time_ms = total_time_us / 100.0 / 1000.0;
    double max_time_ms = max_time_us / 1000.0;

    // PR-FCC-01: 20ms cycle time
    EXPECT_LT(max_time_ms, RTKConfig::MAX_PROCESSING_TIME_MS)
        << "Maximum processing time exceeds 20ms FCC cycle limit";

    // PR-SIF-04: 50ms latency
    EXPECT_LT(max_time_ms, RTKConfig::MAX_LATENCY_MS)
        << "Maximum processing time exceeds 50ms sensor pipeline latency";

    // Log performance data for certification
    std::cout << "RTK Performance Test Results:" << std::endl;
    std::cout << "  Trials: 100" << std::endl;
    std::cout << "  Average time: " << avg_time_ms << " ms" << std::endl;
    std::cout << "  Maximum time: " << max_time_ms << " ms" << std::endl;
    std::cout << "  PR-FCC-01 (20ms): " << (max_time_ms < 20 ? "PASS" : "FAIL") << std::endl;
    std::cout << "  PR-SIF-04 (50ms): " << (max_time_ms < 50 ? "PASS" : "FAIL") << std::endl;
}

/**
 * @test Test many satellites handling
 * @requirement FR-SIF-05
 */
TEST_F(RTKPerformanceTest, ManySatellites) {
    RTKPositioningEngine engine;
    ASSERT_TRUE(engine.initialize(config_));

    Eigen::Vector3d base_pos(4000000, 1000000, 4500000);
    Eigen::Vector3d rover_pos = base_pos + Eigen::Vector3d(100, 50, 20);

    // Test with up to 20 satellites (multi constellation)
    auto base_meas = createMeasurements(20, base_pos, true);
    auto rover_meas = createMeasurements(20, rover_pos, true);

    auto result = engine.process(rover_meas, base_meas, base_pos);

    // Should still complete within timing requirements
    double time_ms = result.processing_time.count() / 1000.0;
    EXPECT_LT(time_ms, RTKConfig::MAX_PROCESSING_TIME_MS);
    EXPECT_NE(result.status, RTKSolutionStatus::NO_SOLUTION);
}

/**
 * @test Test continuous operation
 * @requirement DR-FCC-04, VR-FCC-03
 */
TEST_F(RTKPerformanceTest, ContinuousOperation) {
    RTKPositioningEngine engine;
    ASSERT_TRUE(engine.initialize(config_));

    Eigen::Vector3d base_pos(4000000, 1000000, 4500000);
    Eigen::Vector3d rover_pos = base_pos + Eigen::Vector3d(100, 50, 20);

    int successful_fixes = 0;
    int total_epochs = 500;

    for (int epoch = 0; epoch < total_epochs; ++epoch) {
        auto base_meas = createMeasurements(8, base_pos, true);
        auto rover_meas = createMeasurements(8, rover_pos, true);

        auto result = engine.process(rover_meas, base_meas, base_pos);

        if (result.status == RTKSolutionStatus::VALIDATED_FIXED ||
            result.status == RTKSolutionStatus::FIXED_SOLUTION) {
            successful_fixes++;
        }
    }

    double fix_rate = static_cast<double>(successful_fixes) / total_epochs;

    // Should maintain reasonable fix rate over time
    EXPECT_GT(fix_rate, 0.5) << "Fix rate " << fix_rate << " too low for continuous operation";

    // Engine should remain healthy
    EXPECT_TRUE(engine.isHealthy());
}

} // namespace test
} // namespace rtk
} // namespace sensors
} // namespace autopilot
