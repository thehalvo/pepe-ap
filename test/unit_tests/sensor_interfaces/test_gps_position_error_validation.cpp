/**
 * @file test_gps_position_error_validation.cpp
 * @brief Unit tests for GPS position error validation with <10m requirement
 */

#include <gtest/gtest.h>
#include "sensors/gps_sensor_interface.h"
#include "sensor_gps_position_error_validation.h"
#include <random>
#include <thread>

namespace autopilot {
namespace sensors {
namespace test {

class GPSPositionErrorValidationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create validator with default config
        config_.max_horizontal_error_tolerance_m = 10.0;  // DO-178C requirement
        config_.validation_window_samples = 100;
        config_.collect_certification_evidence = true;
        config_.max_cep_95_m = 8.0;  // 95% within 8m for margin

        validator_ = std::make_unique<GPSPositionErrorValidation>(config_);
    }

    void TearDown() override {
        validator_.reset();
    }

    // Helper to generate test GPS positions with known error
    void generateGPSPositionWithError(
        double ref_lat_deg, double ref_lon_deg, double ref_alt_m,
        double error_north_m, double error_east_m,
        double& meas_lat_deg, double& meas_lon_deg) {

        // Approximate conversion (1 degree latitude ~ 111km)
        const double meters_per_degree_lat = 111320.0;
        const double meters_per_degree_lon = 111320.0 * std::cos(ref_lat_deg * M_PI / 180.0);

        meas_lat_deg = ref_lat_deg + (error_north_m / meters_per_degree_lat);
        meas_lon_deg = ref_lon_deg + (error_east_m / meters_per_degree_lon);
    }

    // Helper to generate random GPS quality parameters
    GPSPositionErrorValidation::GPSQualityParams generateQualityParams(
        size_t satellites = 8,
        double hdop = 1.5,
        const std::string& constellation = "GPS") {

        GPSPositionErrorValidation::GPSQualityParams quality;
        quality.satellites_used = satellites;
        quality.hdop = hdop;
        quality.pdop = hdop * 1.5;
        quality.constellation = constellation;
        quality.snr_db = 35.0 + (std::rand() % 10);
        quality.differential_correction = false;
        quality.ionospheric_delay_m = 2.0 + (std::rand() % 3);
        quality.tropospheric_delay_m = 0.5 + (std::rand() % 2);

        return quality;
    }

protected:
    GPSPositionValidationConfig config_;
    std::unique_ptr<GPSPositionErrorValidation> validator_;

    // Test locations (San Francisco area)
    const double ref_lat_deg_ = 37.7749;
    const double ref_lon_deg_ = -122.4194;
    const double ref_alt_m_ = 50.0;
};

// Test 1: Basic position validation within tolerance
TEST_F(GPSPositionErrorValidationTest, ValidatePositionWithinTolerance) {
    // Test various errors within 10m tolerance
    std::vector<std::pair<double, double>> test_errors = {
        {0.0, 0.0},    // No error
        {5.0, 0.0},    // 5m north
        {0.0, 5.0},    // 5m east
        {3.0, 4.0},    // 5m total (3-4-5 triangle)
        {7.0, 0.0},    // 7m north
        {0.0, 9.0},    // 9m east
        {6.0, 7.0}     // ~9.2m total
    };

    for (const auto& [north_error, east_error] : test_errors) {
        double meas_lat, meas_lon;
        generateGPSPositionWithError(ref_lat_deg_, ref_lon_deg_, ref_alt_m_,
                                   north_error, east_error, meas_lat, meas_lon);

        bool result = validator_->validate_position(
            meas_lat, meas_lon, ref_alt_m_,
            ref_lat_deg_, ref_lon_deg_, ref_alt_m_,
            "TEST_GPS",
            generateQualityParams()
        );

        double expected_error = std::sqrt(north_error * north_error + east_error * east_error);
        EXPECT_TRUE(result) << "Position with " << expected_error
                           << "m error should be within tolerance";
    }

    // Verify validator is still in good state
    EXPECT_TRUE(validator_->is_within_tolerance());
}

// Test 2: Position validation exceeding tolerance
TEST_F(GPSPositionErrorValidationTest, ValidatePositionExceedingTolerance) {
    // Test errors exceeding 10m
    std::vector<std::pair<double, double>> test_errors = {
        {11.0, 0.0},   // 11m north
        {0.0, 12.0},   // 12m east
        {8.0, 8.0},    // ~11.3m total
        {10.0, 10.0},  // ~14.1m total
        {15.0, 0.0},   // 15m north
        {20.0, 20.0}   // ~28.3m total
    };

    size_t violation_count = 0;
    std::vector<GPSPositionValidationSample> violations;

    // Register violation callback
    validator_->register_tolerance_violation_callback(
        [&violations](const GPSPositionValidationSample& sample) {
            violations.push_back(sample);
        }
    );

    for (const auto& [north_error, east_error] : test_errors) {
        double meas_lat, meas_lon;
        generateGPSPositionWithError(ref_lat_deg_, ref_lon_deg_, ref_alt_m_,
                                   north_error, east_error, meas_lat, meas_lon);

        bool result = validator_->validate_position(
            meas_lat, meas_lon, ref_alt_m_,
            ref_lat_deg_, ref_lon_deg_, ref_alt_m_,
            "TEST_GPS",
            generateQualityParams()
        );

        double expected_error = std::sqrt(north_error * north_error + east_error * east_error);
        EXPECT_FALSE(result) << "Position with " << expected_error
                            << "m error should exceed tolerance";
        violation_count++;
    }

    // Verify violations were recorded
    EXPECT_EQ(violations.size(), violation_count);
    EXPECT_FALSE(validator_->is_within_tolerance());
}

// Test 3: Horizontal distance calculation accuracy
TEST_F(GPSPositionErrorValidationTest, HorizontalDistanceCalculation) {
    // Test known distances
    struct TestCase {
        double lat1, lon1, lat2, lon2;
        double expected_distance_m;
        double tolerance_m;
    };

    std::vector<TestCase> test_cases = {
        // Same point
        {37.7749, -122.4194, 37.7749, -122.4194, 0.0, 0.01},

        // 1km north (approximately)
        {37.7749, -122.4194, 37.7839, -122.4194, 1000.0, 10.0},

        // 1km east (approximately)
        {37.7749, -122.4194, 37.7749, -122.4084, 1000.0, 10.0},

        // Diagonal distance
        {37.7749, -122.4194, 37.7839, -122.4084, 1414.0, 20.0},

        // Longer distance (San Francisco to Oakland)
        {37.7749, -122.4194, 37.8044, -122.2712, 13000.0, 100.0}
    };

    for (const auto& tc : test_cases) {
        double distance = GPSPositionErrorValidation::calculate_horizontal_distance_m(
            tc.lat1, tc.lon1, tc.lat2, tc.lon2
        );

        EXPECT_NEAR(distance, tc.expected_distance_m, tc.tolerance_m)
            << "Distance calculation between (" << tc.lat1 << "," << tc.lon1
            << ") and (" << tc.lat2 << "," << tc.lon2 << ") is incorrect";
    }
}

// Test 4: Quality filtering
TEST_F(GPSPositionErrorValidationTest, QualityFiltering) {
    // Test that low-quality measurements are filtered

    // Low satellite count
    auto low_sat_quality = generateQualityParams(3);  // Below minimum
    EXPECT_FALSE(validator_->should_validate_position(low_sat_quality));

    // High HDOP
    auto high_hdop_quality = generateQualityParams(8);
    high_hdop_quality.hdop = 6.0;  // Above threshold
    EXPECT_FALSE(validator_->should_validate_position(high_hdop_quality));

    // Low SNR
    auto low_snr_quality = generateQualityParams(8);
    low_snr_quality.snr_db = 25.0;  // Below threshold
    EXPECT_FALSE(validator_->should_validate_position(low_snr_quality));

    // Good quality
    auto good_quality = generateQualityParams(8);
    EXPECT_TRUE(validator_->should_validate_position(good_quality));
}

// Test 5: Statistical metrics calculation
TEST_F(GPSPositionErrorValidationTest, StatisticalMetrics) {
    // Generate a distribution of errors
    std::mt19937 gen(12345);  // Fixed seed for reproducibility
    std::normal_distribution<> error_dist(5.0, 2.0);  // Mean 5m, std 2m

    const size_t num_samples = 1000;
    size_t within_tolerance = 0;

    for (size_t i = 0; i < num_samples; ++i) {
        double error = std::abs(error_dist(gen));
        double angle = (i * 2.0 * M_PI) / num_samples;  // Distribute around circle

        double north_error = error * std::cos(angle);
        double east_error = error * std::sin(angle);

        double meas_lat, meas_lon;
        generateGPSPositionWithError(ref_lat_deg_, ref_lon_deg_, ref_alt_m_,
                                   north_error, east_error, meas_lat, meas_lon);

        bool result = validator_->validate_position(
            meas_lat, meas_lon, ref_alt_m_,
            ref_lat_deg_, ref_lon_deg_, ref_alt_m_,
            "TEST_GPS",
            generateQualityParams()
        );

        if (result) within_tolerance++;
    }

    // Get metrics
    auto metrics = validator_->get_current_metrics();

    // Verify statistical properties
    EXPECT_EQ(metrics.total_samples, num_samples);
    EXPECT_NEAR(metrics.mean_horizontal_error_m, 5.0, 0.5);
    EXPECT_NEAR(metrics.std_deviation_horizontal_m, 2.0, 0.5);
    EXPECT_GT(metrics.compliance_percentage, 80.0);  // Most should be within 10m
    EXPECT_LT(metrics.compliance_percentage, 100.0);

    // Check percentiles
    EXPECT_GT(metrics.cep_50_m, 3.0);
    EXPECT_LT(metrics.cep_50_m, 7.0);
    EXPECT_GT(metrics.cep_95_m, 7.0);
    EXPECT_LT(metrics.cep_95_m, 10.0);
}

// Test 6: Multi-constellation validation
TEST_F(GPSPositionErrorValidationTest, MultiConstellationValidation) {
    std::vector<std::string> constellations = {"GPS", "GLONASS", "Galileo", "BeiDou", "Multi"};

    for (const auto& constellation : constellations) {
        // Generate positions with 5m error
        double meas_lat, meas_lon;
        generateGPSPositionWithError(ref_lat_deg_, ref_lon_deg_, ref_alt_m_,
                                   3.0, 4.0, meas_lat, meas_lon);

        auto quality = generateQualityParams(8, 1.5, constellation);

        bool result = validator_->validate_position(
            meas_lat, meas_lon, ref_alt_m_,
            ref_lat_deg_, ref_lon_deg_, ref_alt_m_,
            "TEST_GPS",
            quality
        );

        EXPECT_TRUE(result) << "Validation failed for " << constellation;
    }

    // Check constellation metrics
    auto constellation_metrics = validator_->get_constellation_metrics();

    for (const auto& constellation : constellations) {
        EXPECT_TRUE(constellation_metrics.find(constellation) != constellation_metrics.end())
            << "Missing metrics for " << constellation;
    }
}

// Test 7: Certification evidence generation
TEST_F(GPSPositionErrorValidationTest, CertificationEvidence) {
    // Generate enough samples for certification
    const size_t cert_samples = 100;
    size_t violations = 0;

    for (size_t i = 0; i < cert_samples; ++i) {
        // Mix of good and bad positions
        double error = (i % 20 == 0) ? 12.0 : 5.0;  // 5% violations

        double meas_lat, meas_lon;
        generateGPSPositionWithError(ref_lat_deg_, ref_lon_deg_, ref_alt_m_,
                                   error, 0.0, meas_lat, meas_lon);

        bool result = validator_->validate_position(
            meas_lat, meas_lon, ref_alt_m_,
            ref_lat_deg_, ref_lon_deg_, ref_alt_m_,
            "TEST_GPS",
            generateQualityParams()
        );

        if (!result) violations++;
    }

    // Get certification evidence
    auto evidence = validator_->get_certification_evidence();

    // Verify evidence
    EXPECT_EQ(evidence.long_term_metrics.total_samples, cert_samples);
    EXPECT_EQ(evidence.long_term_metrics.out_of_tolerance_count, violations);
    EXPECT_TRUE(evidence.gps_tested);
    EXPECT_GT(evidence.raim_availability_percentage, 90.0);  // Should have RAIM with 8 sats

    // Generate formal proof
    std::string proof = validator_->generate_formal_proof();
    EXPECT_FALSE(proof.empty());
    EXPECT_NE(proof.find("DO-178C Section 3.2"), std::string::npos);
    EXPECT_NE(proof.find("VERIFIED"), std::string::npos);
}

// Test 8: Self-test functionality
TEST_F(GPSPositionErrorValidationTest, SelfTest) {
    EXPECT_TRUE(validator_->perform_self_test());
}

// Test 9: Multi-receiver validation
TEST_F(GPSPositionErrorValidationTest, MultiReceiverValidation) {
    MultiReceiverGPSValidator multi_validator(config_);

    // Add three receivers
    multi_validator.add_receiver("GPS_1");
    multi_validator.add_receiver("GPS_2");
    multi_validator.add_receiver("GPS_3");

    // Create positions with small variations
    std::map<std::string, std::tuple<double, double, double>> positions;
    positions["GPS_1"] = {ref_lat_deg_ + 0.00001, ref_lon_deg_, ref_alt_m_};
    positions["GPS_2"] = {ref_lat_deg_ - 0.00001, ref_lon_deg_ + 0.00001, ref_alt_m_ + 1.0};
    positions["GPS_3"] = {ref_lat_deg_, ref_lon_deg_ - 0.00001, ref_alt_m_ - 1.0};

    // Validate each receiver
    for (const auto& [receiver_id, pos] : positions) {
        auto [lat, lon, alt] = pos;
        bool result = multi_validator.validate_receiver_position(
            receiver_id, lat, lon, alt, positions,
            generateQualityParams()
        );

        EXPECT_TRUE(result) << "Receiver " << receiver_id << " validation failed";
    }

    // Test RAIM
    auto raim_result = multi_validator.perform_raim_check(positions);
    EXPECT_TRUE(raim_result.integrity_available);
    EXPECT_LT(raim_result.horizontal_protection_level_m, 50.0);
    EXPECT_TRUE(raim_result.faulty_receiver.empty());

    // Add faulty receiver
    positions["GPS_4"] = {ref_lat_deg_ + 0.001, ref_lon_deg_ + 0.001, ref_alt_m_};  // ~100m error

    raim_result = multi_validator.perform_raim_check(positions);
    EXPECT_TRUE(raim_result.integrity_available);
    EXPECT_FALSE(raim_result.faulty_receiver.empty());
}

// Test 10: Performance and timing
TEST_F(GPSPositionErrorValidationTest, PerformanceTiming) {
    const size_t num_iterations = 10000;

    auto start_time = std::chrono::high_resolution_clock::now();

    for (size_t i = 0; i < num_iterations; ++i) {
        double error = 5.0;
        double angle = (i * 2.0 * M_PI) / num_iterations;

        double north_error = error * std::cos(angle);
        double east_error = error * std::sin(angle);

        double meas_lat, meas_lon;
        generateGPSPositionWithError(ref_lat_deg_, ref_lon_deg_, ref_alt_m_,
                                   north_error, east_error, meas_lat, meas_lon);

        validator_->validate_position(
            meas_lat, meas_lon, ref_alt_m_,
            ref_lat_deg_, ref_lon_deg_, ref_alt_m_,
            "TEST_GPS",
            generateQualityParams()
        );
    }

    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time).count();

    double avg_time_us = static_cast<double>(duration) / num_iterations;

    // Validation should be fast (< 100 microseconds per call)
    EXPECT_LT(avg_time_us, 100.0)
        << "Average validation time: " << avg_time_us << " microseconds";

    std::cout << "GPS position validation performance: "
              << avg_time_us << " microseconds per validation" << std::endl;
}

// Test 11: Export certification data
TEST_F(GPSPositionErrorValidationTest, ExportCertificationData) {
    // Generate some test data
    for (int i = 0; i < 50; ++i) {
        double error = (i % 10 == 0) ? 11.0 : 4.0;
        double meas_lat, meas_lon;
        generateGPSPositionWithError(ref_lat_deg_, ref_lon_deg_, ref_alt_m_,
                                   error, 0.0, meas_lat, meas_lon);

        validator_->validate_position(
            meas_lat, meas_lon, ref_alt_m_,
            ref_lat_deg_, ref_lon_deg_, ref_alt_m_,
            "TEST_GPS",
            generateQualityParams()
        );
    }

    // Export data
    std::string xml_data = validator_->export_certification_data();

    // Verify XML structure
    EXPECT_NE(xml_data.find("<?xml"), std::string::npos);
    EXPECT_NE(xml_data.find("<GPSCertificationData>"), std::string::npos);
    EXPECT_NE(xml_data.find("<Requirement>DO-178C Section 3.2</Requirement>"), std::string::npos);
    EXPECT_NE(xml_data.find("<Tolerance>±10.0 meters horizontal</Tolerance>"), std::string::npos);
    EXPECT_NE(xml_data.find("</GPSCertificationData>"), std::string::npos);
}

} // namespace test
} // namespace sensors
} // namespace autopilot

// Test main
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}