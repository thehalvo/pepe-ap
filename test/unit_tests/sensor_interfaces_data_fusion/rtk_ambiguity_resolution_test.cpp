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
                std::normal_distribution<double> code_noise(0.0, 0.03);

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

    const auto start = std::chrono::steady_clock::now();
    auto result = lambda.resolvePartial(float_amb, float_cov, constraints);
    EXPECT_GE(result.processing_time.count(), 0);
    EXPECT_LE(result.processing_time, std::chrono::steady_clock::now() - start);

    EXPECT_TRUE(result.status == RTKSolutionStatus::PARTIAL_FIXED ||
                result.status == RTKSolutionStatus::VALIDATED_FIXED);

    // Check constrained ambiguities are correct
    EXPECT_EQ(result.fixed_ambiguities(0), 100);
    EXPECT_EQ(result.fixed_ambiguities(1), 200);
}

TEST_F(LAMBDAAlgorithmTest, TimesEmptyAndFullyConstrainedSolutions) {
    RecordProperty("requirements", "PR-SIF-04 CR-PT-02");
    LAMBDAAlgorithm lambda;
    ASSERT_TRUE(lambda.initialize(config_));

    const auto empty = lambda.resolvePartial({}, {}, {});
    EXPECT_EQ(empty.status, RTKSolutionStatus::NO_SOLUTION);
    EXPECT_EQ(empty.success_rate, 0.0);
    EXPECT_GE(empty.processing_time.count(), 0);

    IntegerConstraint constraint{};
    constraint.ambiguity_index = 0;
    constraint.type = ConstraintType::FIXED_INTEGER;
    constraint.fixed_value = 125;
    const auto start = std::chrono::steady_clock::now();
    const auto fixed = lambda.resolvePartial(Eigen::VectorXd::Constant(1, 125.1),
                                              Eigen::MatrixXd::Identity(1, 1), {constraint});
    EXPECT_EQ(fixed.status, RTKSolutionStatus::VALIDATED_FIXED);
    ASSERT_EQ(fixed.fixed_ambiguities.size(), 1);
    EXPECT_EQ(fixed.fixed_ambiguities(0), 125);
    EXPECT_GE(fixed.processing_time.count(), 0);
    EXPECT_LE(fixed.processing_time, std::chrono::steady_clock::now() - start);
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

TEST_F(RTKPositioningEngineTest, TimingEvidenceMatchesEachProcessedEpoch) {
    RecordProperty("requirements", "PR-SIF-04 CR-PT-02");
    RTKPositioningEngine engine;
    const Eigen::Vector3d base(4000000, 1000000, 4500000);
    const auto before_init = engine.process({}, {}, base);
    EXPECT_EQ(before_init.status, RTKSolutionStatus::NO_SOLUTION);
    EXPECT_EQ(before_init.processing_time.count(), 0);
    EXPECT_TRUE(engine.generateCertificationEvidence().empty());
    ASSERT_TRUE(engine.initialize(config_));

    size_t epochs = 0;
    const auto check_epoch = [&](const auto& process) {
        const auto start = std::chrono::steady_clock::now();
        const auto result = process();
        const auto end = std::chrono::steady_clock::now();
        EXPECT_GE(result.processing_time.count(), 0);
        EXPECT_LE(result.processing_time, end - start);
        const auto evidence = engine.generateCertificationEvidence();
        ASSERT_EQ(evidence.size(), ++epochs);
        const auto& timing = evidence.back();
        EXPECT_EQ(timing.requirement_id, "PR-FCC-01");
        EXPECT_GE(timing.timestamp, start);
        EXPECT_LE(timing.timestamp, end);
        EXPECT_DOUBLE_EQ(timing.measured_value, result.processing_time.count() / 1000.0);
        EXPECT_EQ(timing.passed, timing.measured_value <= RTKConfig::MAX_PROCESSING_TIME_MS);
    };

    check_epoch([&] { return engine.process({}, {}, base); });
    const auto few = createMeasurements(3, base, false);
    check_epoch([&] { return engine.process(few, few, base); });
    const auto stations = createMeasurements(8, base, false);
    const auto rover = createMeasurements(8, base + Eigen::Vector3d(100, 50, 20), false);
    const Eigen::VectorXd ambiguities = Eigen::VectorXd::Constant(7, 100.01);
    const Eigen::MatrixXd covariance = Eigen::MatrixXd::Identity(7, 7) * 0.01;
    check_epoch([&] {
        return engine.processWithFloatSolution(ambiguities, covariance, rover, stations, base);
    });
    for (int i = 0; i < 3; ++i) {
        check_epoch([&] { return engine.process(rover, stations, base); });
    }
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
    double code_nl = (1575.42e6 * l1_code + 1227.60e6 * l2_code) /
                     (1575.42e6 + 1227.60e6);
    double expected_wl_amb =
        (l1_phase * GPS_L1_WAVELENGTH_M - l2_phase * GPS_L2_WAVELENGTH_M - code_nl) /
        WIDE_LANE_WAVELENGTH_M;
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

//=============================================================================
// Cycle Slip Repair Propagation Tests
//=============================================================================

class CycleSlipRepairPropagatorTest : public RTKAmbiguityResolutionTest {};

/**
 * @test Test repair propagator initialization
 * @requirement DR-SIF-01, FR-SIF-06
 */
TEST_F(CycleSlipRepairPropagatorTest, Initialization) {
    CycleSlipRepairPropagator propagator;
    RepairPropagationConfig prop_config;

    prop_config.max_repair_residual_threshold_m = 0.05;
    prop_config.repair_confidence_threshold = 0.8;
    prop_config.covariance_inflation_factor = 10.0;
    prop_config.allow_partial_repair = true;

    EXPECT_TRUE(propagator.initialize(prop_config));

    auto stats = propagator.getStatistics();
    EXPECT_EQ(stats.total_slips_detected, 0u);
    EXPECT_EQ(stats.repairs_attempted, 0u);
}

/**
 * @test Test repair application with high confidence slip
 * @requirement FR-SIF-06, FR-SIF-07, SR-SIF-06
 */
TEST_F(CycleSlipRepairPropagatorTest, ApplyRepairHighConfidence) {
    CycleSlipRepairPropagator propagator;
    RepairPropagationConfig prop_config;
    prop_config.repair_confidence_threshold = 0.7;
    ASSERT_TRUE(propagator.initialize(prop_config));

    Eigen::Vector3d receiver_pos(4000000, 1000000, 4500000);
    auto measurements = createMeasurements(8, receiver_pos, false);

    CycleSlipResult slip;
    slip.satellite_prn = 1;
    slip.slip_type = CycleSlipType::GEOMETRY_FREE_DETECTED;
    slip.estimated_l1_slip_cycles = 3;
    slip.estimated_l2_slip_cycles = 2;
    slip.detection_confidence = 0.9;

    auto prev_meas = measurements[0];
    auto curr_meas = measurements[0];
    curr_meas.l1_carrier_phase_cycles += 3.0;
    curr_meas.l2_carrier_phase_cycles += 2.0;

    double original_l1 = curr_meas.l1_carrier_phase_cycles;
    double original_l2 = curr_meas.l2_carrier_phase_cycles;

    auto repair_state = propagator.applyRepair(slip, curr_meas, prev_meas);

    EXPECT_EQ(repair_state.satellite_prn, 1);
    EXPECT_EQ(repair_state.l1_repair_cycles, 3);
    EXPECT_EQ(repair_state.l2_repair_cycles, 2);
    EXPECT_EQ(repair_state.validation_status, RepairValidationStatus::NOT_VALIDATED);
    EXPECT_FALSE(repair_state.propagated_to_filter);

    EXPECT_NEAR(curr_meas.l1_carrier_phase_cycles, original_l1 - 3.0, 1e-10);
    EXPECT_NEAR(curr_meas.l2_carrier_phase_cycles, original_l2 - 2.0, 1e-10);

    auto stats = propagator.getStatistics();
    EXPECT_EQ(stats.repairs_attempted, 1u);
}

/**
 * @test Test repair rejection for low confidence slips
 * @requirement SR-SIF-06, SR-SIF-07
 */
TEST_F(CycleSlipRepairPropagatorTest, RejectLowConfidenceRepair) {
    CycleSlipRepairPropagator propagator;
    RepairPropagationConfig prop_config;
    prop_config.repair_confidence_threshold = 0.8;
    ASSERT_TRUE(propagator.initialize(prop_config));

    Eigen::Vector3d receiver_pos(4000000, 1000000, 4500000);
    auto measurements = createMeasurements(8, receiver_pos, false);

    CycleSlipResult slip;
    slip.satellite_prn = 2;
    slip.slip_type = CycleSlipType::TIME_DIFFERENCE_DETECTED;
    slip.estimated_l1_slip_cycles = 1;
    slip.estimated_l2_slip_cycles = 1;
    slip.detection_confidence = 0.5;

    auto prev_meas = measurements[1];
    auto curr_meas = measurements[1];

    auto repair_state = propagator.applyRepair(slip, curr_meas, prev_meas);

    EXPECT_EQ(repair_state.validation_status, RepairValidationStatus::REPAIR_REJECTED);
}

/**
 * @test Test recovery strategy selection based on slip type
 * @requirement FR-SIF-06, SR-SIF-06
 */
TEST_F(CycleSlipRepairPropagatorTest, RecoveryStrategySelection) {
    CycleSlipRepairPropagator propagator;
    RepairPropagationConfig prop_config;
    ASSERT_TRUE(propagator.initialize(prop_config));

    CycleSlipRepairState repair_state;
    repair_state.satellite_prn = 1;
    repair_state.repair_confidence = 0.98;
    repair_state.validation_status = RepairValidationStatus::GEOMETRY_CONSISTENT;

    auto strategy_lol = propagator.selectRecoveryStrategy(
        repair_state, CycleSlipType::LOSS_OF_LOCK, 0.5);
    EXPECT_EQ(strategy_lol, AmbiguityRecoveryStrategy::FULL_REINITIALIZE);

    auto strategy_high_conf = propagator.selectRecoveryStrategy(
        repair_state, CycleSlipType::GEOMETRY_FREE_DETECTED, 0.98);
    EXPECT_EQ(strategy_high_conf, AmbiguityRecoveryStrategy::INCREMENTAL_UPDATE);

    auto strategy_medium_conf = propagator.selectRecoveryStrategy(
        repair_state, CycleSlipType::MELBOURNE_WUBBENA_DETECTED, 0.85);
    EXPECT_EQ(strategy_medium_conf, AmbiguityRecoveryStrategy::CONSTRAINED_SEARCH);

    auto strategy_low_conf = propagator.selectRecoveryStrategy(
        repair_state, CycleSlipType::DOPPLER_INCONSISTENT, 0.6);
    EXPECT_EQ(strategy_low_conf, AmbiguityRecoveryStrategy::PARTIAL_REINITIALIZE);
}

/**
 * @test Test covariance inflation for affected ambiguities
 * @requirement FR-SIF-05, DR-SIF-03
 */
TEST_F(CycleSlipRepairPropagatorTest, CovarianceInflation) {
    CycleSlipRepairPropagator propagator;
    RepairPropagationConfig prop_config;
    prop_config.covariance_inflation_factor = 10.0;
    ASSERT_TRUE(propagator.initialize(prop_config));

    int n = 5;
    Eigen::MatrixXd original_cov = Eigen::MatrixXd::Identity(n, n) * 0.01;

    std::vector<int> affected = {1, 3};

    Eigen::MatrixXd inflated = propagator.computeCovarianceInflation(
        original_cov, affected, prop_config.covariance_inflation_factor);

    EXPECT_NEAR(inflated(0, 0), 0.01, 1e-10);
    EXPECT_NEAR(inflated(1, 1), 0.1, 1e-10);
    EXPECT_NEAR(inflated(2, 2), 0.01, 1e-10);
    EXPECT_NEAR(inflated(3, 3), 0.1, 1e-10);
    EXPECT_NEAR(inflated(4, 4), 0.01, 1e-10);
}

/**
 * @test Test filter correction computation
 * @requirement FR-SIF-05, PR-SIF-04
 */
TEST_F(CycleSlipRepairPropagatorTest, FilterCorrectionComputation) {
    CycleSlipRepairPropagator propagator;
    RepairPropagationConfig prop_config;
    ASSERT_TRUE(propagator.initialize(prop_config));

    CycleSlipRepairState repair_state;
    repair_state.satellite_prn = 3;
    repair_state.l1_repair_cycles = 5;
    repair_state.l2_repair_cycles = 4;
    repair_state.repair_confidence = 0.95;
    repair_state.validation_status = RepairValidationStatus::GEOMETRY_CONSISTENT;

    int state_dim = 15;
    Eigen::VectorXd current_state = Eigen::VectorXd::Zero(state_dim);
    Eigen::MatrixXd current_cov = Eigen::MatrixXd::Identity(state_dim, state_dim);

    Eigen::Vector3d receiver_pos(4000000, 1000000, 4500000);
    Eigen::Vector3d base_pos = receiver_pos - Eigen::Vector3d(100, 0, 0);
    auto rover_meas = createMeasurements(8, receiver_pos, false);
    auto base_meas = createMeasurements(8, base_pos, false);

    uint8_t ref_prn = selectReferenceSatellite(rover_meas);
    auto dds = formDoubleDifferences(rover_meas, base_meas, ref_prn);

    auto correction = propagator.computeFilterCorrection(
        repair_state, current_state, current_cov, dds);

    EXPECT_EQ(correction.position_correction_m.size(), 3);
    EXPECT_EQ(correction.velocity_correction_ms.size(), 3);

    double expected_l1_correction_m = 5 * GPS_L1_WAVELENGTH_M;
    double expected_l2_correction_m = 4 * GPS_L2_WAVELENGTH_M;
    double expected_magnitude = std::sqrt(
        expected_l1_correction_m * expected_l1_correction_m +
        expected_l2_correction_m * expected_l2_correction_m);

    EXPECT_NEAR(correction.total_correction_magnitude_m, expected_magnitude, 0.01);
}

/**
 * @test Test propagation to integrated filter
 * @requirement FR-SIF-05, PR-SIF-04, PR-FCC-01
 */
TEST_F(CycleSlipRepairPropagatorTest, PropagateToIntegratedFilter) {
    CycleSlipRepairPropagator propagator;
    RepairPropagationConfig prop_config;
    prop_config.covariance_inflation_factor = 5.0;
    ASSERT_TRUE(propagator.initialize(prop_config));

    CycleSlipRepairState repair_state;
    repair_state.satellite_prn = 2;
    repair_state.l1_repair_cycles = 2;
    repair_state.l2_repair_cycles = 1;
    repair_state.validation_status = RepairValidationStatus::GEOMETRY_CONSISTENT;

    int state_dim = 10;
    Eigen::VectorXd filter_state = Eigen::VectorXd::Ones(state_dim);
    Eigen::MatrixXd filter_cov = Eigen::MatrixXd::Identity(state_dim, state_dim) * 0.01;

    FilterCorrectionVector correction;
    correction.position_correction_m = Eigen::VectorXd::Constant(3, 0.1);
    correction.velocity_correction_ms = Eigen::VectorXd::Constant(3, 0.01);
    correction.ambiguity_correction_cycles = Eigen::VectorXd::Zero(4);
    correction.ambiguity_correction_cycles(1) = 2.0;
    correction.covariance_adjustment = Eigen::MatrixXd::Identity(state_dim, state_dim);
    correction.covariance_adjustment(7, 7) = 5.0;
    correction.requires_reset = false;

    Eigen::VectorXd original_state = filter_state;
    Eigen::MatrixXd original_cov = filter_cov;

    bool propagated = propagator.propagateRepairToIntegratedFilter(
        repair_state, correction, filter_state, filter_cov);

    EXPECT_TRUE(propagated);

    EXPECT_NEAR(filter_state(0), original_state(0) + 0.1, 1e-10);
    EXPECT_NEAR(filter_state(1), original_state(1) + 0.1, 1e-10);
    EXPECT_NEAR(filter_state(2), original_state(2) + 0.1, 1e-10);

    EXPECT_NEAR(filter_state(3), original_state(3) + 0.01, 1e-10);

    auto stats = propagator.getStatistics();
    EXPECT_EQ(stats.repairs_propagated, 1u);
}

/**
 * @test Test ambiguity recovery initiation and state tracking
 * @requirement FR-SIF-05, FR-SIF-06
 */
TEST_F(CycleSlipRepairPropagatorTest, AmbiguityRecoveryInitiation) {
    CycleSlipRepairPropagator propagator;
    RepairPropagationConfig prop_config;
    prop_config.covariance_inflation_factor = 8.0;
    ASSERT_TRUE(propagator.initialize(prop_config));

    CycleSlipRepairState repair_state;
    repair_state.satellite_prn = 4;
    repair_state.l1_repair_cycles = 3;
    repair_state.repair_confidence = 0.92;
    repair_state.repair_time = std::chrono::steady_clock::now();

    int n_amb = 6;
    Eigen::VectorXd float_amb = Eigen::VectorXd::Random(n_amb);
    Eigen::VectorXi fixed_amb = Eigen::VectorXi::Zero(n_amb);
    for (int i = 0; i < n_amb; ++i) {
        fixed_amb(i) = static_cast<int>(std::round(float_amb(i)));
    }
    Eigen::MatrixXd amb_cov = Eigen::MatrixXd::Identity(n_amb, n_amb) * 0.01;

    auto recovery = propagator.initiateAmbiguityRecovery(
        repair_state.satellite_prn, repair_state, float_amb, fixed_amb, amb_cov);

    EXPECT_EQ(recovery.satellite_prn, 4);
    EXPECT_EQ(recovery.epochs_since_slip, 0);
    EXPECT_FALSE(recovery.refix_achieved);
    EXPECT_EQ(recovery.pre_slip_ambiguity_float.size(), n_amb);
    EXPECT_EQ(recovery.covariance_inflation_factor, 8.0);

    auto pending = propagator.getPendingRecoveries();
    EXPECT_EQ(pending.size(), 1u);
}

/**
 * @test Test ambiguity recovery update with successful refix
 * @requirement FR-SIF-05, PR-SIF-03
 */
TEST_F(CycleSlipRepairPropagatorTest, AmbiguityRecoverySuccessfulRefix) {
    CycleSlipRepairPropagator propagator;
    RepairPropagationConfig prop_config;
    prop_config.max_epochs_without_refix = 30;
    ASSERT_TRUE(propagator.initialize(prop_config));

    CycleSlipRepairState repair_state;
    repair_state.satellite_prn = 1;
    repair_state.repair_confidence = 0.9;
    repair_state.repair_time = std::chrono::steady_clock::now();

    int n_amb = 5;
    Eigen::VectorXd float_amb = Eigen::VectorXd::Ones(n_amb);
    Eigen::VectorXi fixed_amb = Eigen::VectorXi::Ones(n_amb);
    Eigen::MatrixXd amb_cov = Eigen::MatrixXd::Identity(n_amb, n_amb);

    auto recovery = propagator.initiateAmbiguityRecovery(
        1, repair_state, float_amb, fixed_amb, amb_cov);

    for (int epoch = 0; epoch < 5; ++epoch) {
        LAMBDAResult lambda_result;
        lambda_result.status = RTKSolutionStatus::FLOAT_SOLUTION;
        lambda_result.float_ambiguities = float_amb;
        lambda_result.float_covariance = amb_cov * 0.9;
        propagator.updateAmbiguityRecovery(recovery, lambda_result);
    }

    LAMBDAResult fixed_result;
    fixed_result.status = RTKSolutionStatus::VALIDATED_FIXED;
    fixed_result.float_ambiguities = float_amb;
    fixed_result.fixed_ambiguities = fixed_amb;
    fixed_result.float_covariance = amb_cov * 0.1;

    bool success = propagator.updateAmbiguityRecovery(recovery, fixed_result);

    EXPECT_TRUE(success);
    EXPECT_TRUE(recovery.refix_achieved);
    EXPECT_EQ(recovery.epochs_to_refix, 6);

    auto stats = propagator.getStatistics();
    EXPECT_EQ(stats.ambiguities_recovered, 1u);
}

/**
 * @test Test post repair constraint generation
 * @requirement FR-SIF-05, DR-SIF-03
 */
TEST_F(CycleSlipRepairPropagatorTest, PostRepairConstraintGeneration) {
    CycleSlipRepairPropagator propagator;
    RepairPropagationConfig prop_config;
    ASSERT_TRUE(propagator.initialize(prop_config));

    AmbiguityRecoveryState recovery;
    recovery.satellite_prn = 3;
    recovery.pre_slip_ambiguity_fixed = Eigen::VectorXi(6);
    recovery.pre_slip_ambiguity_fixed << 100, 200, 300, 400, 500, 600;

    std::vector<int> unaffected = {0, 1, 4, 5};

    auto constraints = propagator.generatePostRepairConstraints(recovery, unaffected);

    EXPECT_EQ(constraints.size(), 4u);

    EXPECT_EQ(constraints[0].ambiguity_index, 0);
    EXPECT_EQ(constraints[0].fixed_value, 100);
    EXPECT_EQ(constraints[0].type, ConstraintType::FIXED_INTEGER);

    EXPECT_EQ(constraints[3].ambiguity_index, 5);
    EXPECT_EQ(constraints[3].fixed_value, 600);
}

/**
 * @test Test repair consistency checking
 * @requirement SR-SIF-05, SR-SIF-06
 */
TEST_F(CycleSlipRepairPropagatorTest, RepairConsistencyChecking) {
    CycleSlipRepairPropagator propagator;
    RepairPropagationConfig prop_config;
    ASSERT_TRUE(propagator.initialize(prop_config));

    CycleSlipRepairState current_repair;
    current_repair.satellite_prn = 5;
    current_repair.repair_confidence = 0.9;

    std::vector<CycleSlipRepairState> recent_repairs;

    bool consistent = propagator.checkRepairConsistency(current_repair, recent_repairs, 10);
    EXPECT_TRUE(consistent);

    for (int i = 0; i < 6; ++i) {
        CycleSlipRepairState recent;
        recent.satellite_prn = 5;
        recent.repair_confidence = 0.85;
        recent_repairs.push_back(recent);
    }

    consistent = propagator.checkRepairConsistency(current_repair, recent_repairs, 10);
    EXPECT_FALSE(consistent);
}

//=============================================================================
// Integrated Cycle Slip Manager Tests
//=============================================================================

class IntegratedCycleSlipManagerTest : public RTKAmbiguityResolutionTest {};

/**
 * @test Test integrated manager initialization
 * @requirement DR-SIF-01, FR-SIF-05
 */
TEST_F(IntegratedCycleSlipManagerTest, Initialization) {
    IntegratedCycleSlipManager manager;
    RepairPropagationConfig prop_config;

    EXPECT_TRUE(manager.initialize(config_, prop_config));
    EXPECT_TRUE(manager.isHealthy());
}

/**
 * @test Test epoch processing with cycle slip detection and repair
 * @requirement FR-SIF-06, FR-SIF-07, SR-SIF-06
 */
TEST_F(IntegratedCycleSlipManagerTest, EpochProcessingWithSlip) {
    IntegratedCycleSlipManager manager;
    RepairPropagationConfig prop_config;
    prop_config.repair_confidence_threshold = 0.7;
    prop_config.propagate_to_filter_immediately = true;
    ASSERT_TRUE(manager.initialize(config_, prop_config));

    Eigen::Vector3d base_pos(4000000, 1000000, 4500000);
    Eigen::Vector3d rover_pos = base_pos + Eigen::Vector3d(50, 30, 10);

    auto base_meas = createMeasurements(8, base_pos, true);
    auto prev_rover_meas = createMeasurements(8, rover_pos, true);
    auto curr_rover_meas = createMeasurements(8, rover_pos, true);

    curr_rover_meas[2].l1_carrier_phase_cycles += 5.0;
    curr_rover_meas[2].l2_carrier_phase_cycles += 4.0;
    curr_rover_meas[2].l1_lock_time_ms = 100;

    int state_dim = 17;
    Eigen::VectorXd filter_state = Eigen::VectorXd::Zero(state_dim);
    filter_state.head(3) = rover_pos;
    Eigen::MatrixXd filter_cov = Eigen::MatrixXd::Identity(state_dim, state_dim);

    auto result = manager.processEpoch(
        curr_rover_meas,
        prev_rover_meas,
        base_meas,
        base_pos,
        0.1,
        filter_state,
        filter_cov);

    EXPECT_GT(result.detected_slips.size(), 0u);
    EXPECT_LT(result.processing_time.count(), 50000);
}

/**
 * @test Test epoch processing without slips
 * @requirement FR-SIF-02, PR-SIF-04
 */
TEST_F(IntegratedCycleSlipManagerTest, EpochProcessingNoSlips) {
    IntegratedCycleSlipManager manager;
    RepairPropagationConfig prop_config;
    ASSERT_TRUE(manager.initialize(config_, prop_config));

    Eigen::Vector3d base_pos(4000000, 1000000, 4500000);
    Eigen::Vector3d rover_pos = base_pos + Eigen::Vector3d(50, 30, 10);

    auto base_meas = createMeasurements(8, base_pos, false);
    auto prev_rover_meas = createMeasurements(8, rover_pos, false);
    auto curr_rover_meas = prev_rover_meas;

    for (size_t i = 0; i < curr_rover_meas.size(); ++i) {
        double dt = 0.1;
        curr_rover_meas[i].l1_carrier_phase_cycles += curr_rover_meas[i].l1_doppler_hz * dt;
        curr_rover_meas[i].l2_carrier_phase_cycles += curr_rover_meas[i].l2_doppler_hz * dt;
    }

    int state_dim = 17;
    Eigen::VectorXd filter_state = Eigen::VectorXd::Zero(state_dim);
    filter_state.head(3) = rover_pos;
    Eigen::MatrixXd filter_cov = Eigen::MatrixXd::Identity(state_dim, state_dim);

    auto result = manager.processEpoch(
        curr_rover_meas,
        prev_rover_meas,
        base_meas,
        base_pos,
        0.1,
        filter_state,
        filter_cov);

    bool any_real_slips = false;
    for (const auto& slip : result.detected_slips) {
        if (slip.slip_type != CycleSlipType::NONE) {
            any_real_slips = true;
            break;
        }
    }
    EXPECT_FALSE(any_real_slips);
    EXPECT_FALSE(result.repairs_propagated);
}

/**
 * @test Test processing timing compliance
 * @requirement PR-FCC-01, PR-SIF-04, CR-PT-01
 */
TEST_F(IntegratedCycleSlipManagerTest, ProcessingTimingCompliance) {
    IntegratedCycleSlipManager manager;
    RepairPropagationConfig prop_config;
    ASSERT_TRUE(manager.initialize(config_, prop_config));

    Eigen::Vector3d base_pos(4000000, 1000000, 4500000);
    Eigen::Vector3d rover_pos = base_pos + Eigen::Vector3d(50, 30, 10);

    int state_dim = 17;
    Eigen::VectorXd filter_state = Eigen::VectorXd::Zero(state_dim);
    filter_state.head(3) = rover_pos;
    Eigen::MatrixXd filter_cov = Eigen::MatrixXd::Identity(state_dim, state_dim);

    int num_epochs = 100;
    double max_time_ms = 0.0;
    double total_time_ms = 0.0;

    for (int epoch = 0; epoch < num_epochs; ++epoch) {
        auto base_meas = createMeasurements(10, base_pos, true);
        auto prev_rover_meas = createMeasurements(10, rover_pos, true);
        auto curr_rover_meas = createMeasurements(10, rover_pos, true);

        if (epoch % 20 == 0) {
            curr_rover_meas[epoch % 10].l1_carrier_phase_cycles += 3.0;
        }

        auto result = manager.processEpoch(
            curr_rover_meas,
            prev_rover_meas,
            base_meas,
            base_pos,
            0.1,
            filter_state,
            filter_cov);

        double time_ms = result.processing_time.count() / 1000.0;
        max_time_ms = std::max(max_time_ms, time_ms);
        total_time_ms += time_ms;
    }

    double avg_time_ms = total_time_ms / num_epochs;

    EXPECT_LT(max_time_ms, 20.0) << "Max processing time " << max_time_ms
        << "ms exceeds PR-FCC-01 20ms requirement";
    EXPECT_LT(avg_time_ms, 10.0) << "Average processing time " << avg_time_ms
        << "ms is too high";
}

/**
 * @test Test external float solution processing
 * @requirement FR-SIF-05, PR-SIF-03
 */
TEST_F(IntegratedCycleSlipManagerTest, ExternalFloatSolutionProcessing) {
    IntegratedCycleSlipManager manager;
    RepairPropagationConfig prop_config;
    ASSERT_TRUE(manager.initialize(config_, prop_config));

    Eigen::Vector3d base_pos(4000000, 1000000, 4500000);
    Eigen::Vector3d rover_pos = base_pos + Eigen::Vector3d(50, 30, 10);

    auto base_meas = createMeasurements(8, base_pos, true);
    auto prev_rover_meas = createMeasurements(8, rover_pos, true);
    auto curr_rover_meas = createMeasurements(8, rover_pos, true);

    int n_amb = 7;
    Eigen::VectorXd external_float = Eigen::VectorXd::Random(n_amb) * 100;
    Eigen::MatrixXd external_cov = Eigen::MatrixXd::Identity(n_amb, n_amb) * 0.01;

    int state_dim = 17;
    Eigen::VectorXd filter_state = Eigen::VectorXd::Zero(state_dim);
    filter_state.head(3) = rover_pos;
    Eigen::MatrixXd filter_cov = Eigen::MatrixXd::Identity(state_dim, state_dim);

    auto result = manager.processEpochWithExternalFloat(
        curr_rover_meas,
        prev_rover_meas,
        base_meas,
        base_pos,
        external_float,
        external_cov,
        0.1,
        filter_state,
        filter_cov);

    EXPECT_NE(result.rtk_status, RTKSolutionStatus::NO_SOLUTION);
}

/**
 * @test Test forced reset functionality
 * @requirement DR-FCC-06, SR-FCC-06
 */
TEST_F(IntegratedCycleSlipManagerTest, ForcedReset) {
    IntegratedCycleSlipManager manager;
    RepairPropagationConfig prop_config;
    ASSERT_TRUE(manager.initialize(config_, prop_config));

    manager.forceAmbiguityReset(5);
    EXPECT_TRUE(manager.isHealthy());

    manager.forceFullReset();
    EXPECT_TRUE(manager.isHealthy());
}

/**
 * @test Test certification evidence generation
 * @requirement CR-DEL-01, CR-DEL-03, VR-FCC-05
 */
TEST_F(IntegratedCycleSlipManagerTest, CertificationEvidenceGeneration) {
    IntegratedCycleSlipManager manager;
    RepairPropagationConfig prop_config;
    ASSERT_TRUE(manager.initialize(config_, prop_config));

    Eigen::Vector3d base_pos(4000000, 1000000, 4500000);
    Eigen::Vector3d rover_pos = base_pos + Eigen::Vector3d(50, 30, 10);

    int state_dim = 17;
    Eigen::VectorXd filter_state = Eigen::VectorXd::Zero(state_dim);
    filter_state.head(3) = rover_pos;
    Eigen::MatrixXd filter_cov = Eigen::MatrixXd::Identity(state_dim, state_dim);

    for (int epoch = 0; epoch < 5; ++epoch) {
        auto base_meas = createMeasurements(8, base_pos, true);
        auto prev_rover_meas = createMeasurements(8, rover_pos, true);
        auto curr_rover_meas = createMeasurements(8, rover_pos, true);

        manager.processEpoch(
            curr_rover_meas,
            prev_rover_meas,
            base_meas,
            base_pos,
            0.1,
            filter_state,
            filter_cov);
    }

    auto evidence = manager.generateCertificationEvidence();

    EXPECT_GT(evidence.size(), 0u);

    for (const auto& ev : evidence) {
        EXPECT_FALSE(ev.requirement_id.empty());
        EXPECT_FALSE(ev.test_description.empty());
    }
}

/**
 * @test Test component access
 * @requirement DR-SIF-02
 */
TEST_F(IntegratedCycleSlipManagerTest, ComponentAccess) {
    IntegratedCycleSlipManager manager;
    RepairPropagationConfig prop_config;
    ASSERT_TRUE(manager.initialize(config_, prop_config));

    auto& detector = manager.getDetector();
    EXPECT_TRUE(detector.isHealthy());

    auto& propagator = manager.getPropagator();
    auto stats = propagator.getStatistics();
    EXPECT_EQ(stats.total_slips_detected, 0u);

    auto& rtk_engine = manager.getRTKEngine();
    EXPECT_TRUE(rtk_engine.isHealthy());
}

} // namespace test
} // namespace rtk
} // namespace sensors
} // namespace autopilot
