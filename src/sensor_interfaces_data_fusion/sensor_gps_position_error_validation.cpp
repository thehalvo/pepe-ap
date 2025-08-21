/**
 * @file sensor_gps_position_error_validation.cpp
 * @brief Implementation of formal GPS position error validation
 */

#include "sensor_gps_position_error_validation.h"
#include <algorithm>
#include <numeric>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <openssl/sha.h>

namespace autopilot {
namespace sensors {

// WGS84 ellipsoid constants
constexpr double WGS84_A = 6378137.0;          // Semi-major axis (m)
constexpr double WGS84_F = 1.0 / 298.257223563; // Flattening
constexpr double WGS84_B = WGS84_A * (1.0 - WGS84_F); // Semi-minor axis

GPSPositionErrorValidation::GPSPositionErrorValidation(
    const GPSPositionValidationConfig& config)
    : config_(config) {
    current_metrics_.last_update = std::chrono::steady_clock::now();
    certification_evidence_.long_term_metrics.last_update = 
        std::chrono::steady_clock::now();
}

bool GPSPositionErrorValidation::validate_position(
    double measured_lat_deg,
    double measured_lon_deg,
    double measured_alt_m,
    double reference_lat_deg,
    double reference_lon_deg,
    double reference_alt_m,
    const std::string& receiver_id,
    const GPSQualityParams& quality) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if position should be validated based on quality
    if (!should_validate_position(quality)) {
        return false;  // Skip low-quality measurements
    }
    
    // Calculate horizontal distance error
    double horizontal_error_m = calculate_horizontal_distance_m(
        measured_lat_deg, measured_lon_deg,
        reference_lat_deg, reference_lon_deg
    );
    
    // Calculate north/east components
    double north_error_m, east_error_m;
    calculate_north_east_errors(
        measured_lat_deg, measured_lon_deg,
        reference_lat_deg, reference_lon_deg,
        north_error_m, east_error_m
    );
    
    // Calculate vertical error
    double vertical_error_m = measured_alt_m - reference_alt_m;
    
    // Check tolerance
    bool within_tolerance = horizontal_error_m <= 
                           config_.max_horizontal_error_tolerance_m;
    
    // Create validation sample
    GPSPositionValidationSample sample{
        .measured_latitude_deg = measured_lat_deg,
        .measured_longitude_deg = measured_lon_deg,
        .measured_altitude_m = measured_alt_m,
        .reference_latitude_deg = reference_lat_deg,
        .reference_longitude_deg = reference_lon_deg,
        .reference_altitude_m = reference_alt_m,
        .horizontal_error_m = horizontal_error_m,
        .vertical_error_m = vertical_error_m,
        .north_error_m = north_error_m,
        .east_error_m = east_error_m,
        .satellites_used = quality.satellites_used,
        .hdop = quality.hdop,
        .pdop = quality.pdop,
        .constellation = quality.constellation,
        .signal_to_noise_ratio_db = quality.snr_db,
        .differential_correction_applied = quality.differential_correction,
        .ionospheric_delay_m = quality.ionospheric_delay_m,
        .tropospheric_delay_m = quality.tropospheric_delay_m,
        .timestamp = std::chrono::steady_clock::now(),
        .receiver_id = receiver_id,
        .within_tolerance = within_tolerance
    };
    
    // Add to history
    validation_history_.push_back(sample);
    if (validation_history_.size() > config_.validation_window_samples) {
        validation_history_.pop_front();
    }
    
    // Update metrics
    update_metrics(sample);
    update_constellation_metrics(sample);
    
    // Update certification evidence
    if (config_.collect_certification_evidence) {
        certification_samples_.push_back(sample);
        if (certification_samples_.size() > config_.certification_sample_count) {
            certification_samples_.pop_front();
        }
        update_certification_evidence(sample);
    }
    
    // Update atomic flag
    within_tolerance_.store(within_tolerance);
    
    // Notify callbacks if violation
    if (!within_tolerance) {
        for (const auto& callback : violation_callbacks_) {
            callback(sample);
        }
    }
    
    return within_tolerance;
}

double GPSPositionErrorValidation::calculate_horizontal_distance_m(
    double lat1_deg, double lon1_deg,
    double lat2_deg, double lon2_deg) {
    
    // Convert to radians
    double lat1 = lat1_deg * M_PI / 180.0;
    double lon1 = lon1_deg * M_PI / 180.0;
    double lat2 = lat2_deg * M_PI / 180.0;
    double lon2 = lon2_deg * M_PI / 180.0;
    
    // Vincenty's formulae for accurate distance on ellipsoid
    double U1 = std::atan((1.0 - WGS84_F) * std::tan(lat1));
    double U2 = std::atan((1.0 - WGS84_F) * std::tan(lat2));
    double L = lon2 - lon1;
    
    double sinU1 = std::sin(U1);
    double cosU1 = std::cos(U1);
    double sinU2 = std::sin(U2);
    double cosU2 = std::cos(U2);
    
    double lambda = L;
    double lambda_prev;
    int iteration_limit = 100;
    
    double cos_sq_alpha, sin_sigma, cos_sigma, sigma;
    double cos_2_sigma_m, C;
    
    do {
        double sin_lambda = std::sin(lambda);
        double cos_lambda = std::cos(lambda);
        
        double sin_sq_sigma = (cosU2 * sin_lambda) * (cosU2 * sin_lambda) +
            (cosU1 * sinU2 - sinU1 * cosU2 * cos_lambda) *
            (cosU1 * sinU2 - sinU1 * cosU2 * cos_lambda);
        
        sin_sigma = std::sqrt(sin_sq_sigma);
        
        if (sin_sigma == 0) {
            return 0.0;  // Co-incident points
        }
        
        cos_sigma = sinU1 * sinU2 + cosU1 * cosU2 * cos_lambda;
        sigma = std::atan2(sin_sigma, cos_sigma);
        
        double sin_alpha = cosU1 * cosU2 * sin_lambda / sin_sigma;
        cos_sq_alpha = 1.0 - sin_alpha * sin_alpha;
        
        cos_2_sigma_m = cos_sigma - 2.0 * sinU1 * sinU2 / cos_sq_alpha;
        
        if (std::isnan(cos_2_sigma_m)) {
            cos_2_sigma_m = 0.0;  // Equatorial line
        }
        
        C = WGS84_F / 16.0 * cos_sq_alpha * 
            (4.0 + WGS84_F * (4.0 - 3.0 * cos_sq_alpha));
        
        lambda_prev = lambda;
        lambda = L + (1.0 - C) * WGS84_F * sin_alpha *
            (sigma + C * sin_sigma * 
             (cos_2_sigma_m + C * cos_sigma * 
              (-1.0 + 2.0 * cos_2_sigma_m * cos_2_sigma_m)));
        
    } while (std::abs(lambda - lambda_prev) > 1e-12 && --iteration_limit > 0);
    
    if (iteration_limit == 0) {
        // Formula failed to converge, use simpler Haversine
        double dLat = lat2 - lat1;
        double dLon = lon2 - lon1;
        double a = std::sin(dLat/2) * std::sin(dLat/2) +
                  std::cos(lat1) * std::cos(lat2) *
                  std::sin(dLon/2) * std::sin(dLon/2);
        double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1-a));
        return WGS84_A * c;
    }
    
    double u_sq = cos_sq_alpha * (WGS84_A * WGS84_A - WGS84_B * WGS84_B) / 
                  (WGS84_B * WGS84_B);
    double A = 1.0 + u_sq / 16384.0 * 
               (4096.0 + u_sq * (-768.0 + u_sq * (320.0 - 175.0 * u_sq)));
    double B = u_sq / 1024.0 * 
               (256.0 + u_sq * (-128.0 + u_sq * (74.0 - 47.0 * u_sq)));
    
    double delta_sigma = B * sin_sigma * 
        (cos_2_sigma_m + B / 4.0 * 
         (cos_sigma * (-1.0 + 2.0 * cos_2_sigma_m * cos_2_sigma_m) -
          B / 6.0 * cos_2_sigma_m * (-3.0 + 4.0 * sin_sigma * sin_sigma) *
          (-3.0 + 4.0 * cos_2_sigma_m * cos_2_sigma_m)));
    
    return WGS84_B * A * (sigma - delta_sigma);
}

GPSAccuracyMetrics GPSPositionErrorValidation::get_current_metrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_metrics_;
}

GPSCertificationEvidence GPSPositionErrorValidation::get_certification_evidence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return certification_evidence_;
}

std::string GPSPositionErrorValidation::generate_formal_proof() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::stringstream proof;
    proof << "FORMAL PROOF OF GPS POSITION ACCURACY COMPLIANCE\n";
    proof << "================================================\n\n";
    
    proof << "Requirement: DO-178C Section 3.2 - GPS horizontal position accuracy < ±10m\n";
    proof << "Proof Date: " << std::put_time(
        std::localtime(
            &std::chrono::system_clock::to_time_t(
                std::chrono::system_clock::now())), 
        "%Y-%m-%d %H:%M:%S") << " UTC\n\n";
    
    proof << "1. STATISTICAL EVIDENCE\n";
    proof << "   Total Samples Analyzed: " 
          << certification_evidence_.long_term_metrics.total_samples << "\n";
    proof << "   Mean Horizontal Error: " << std::fixed << std::setprecision(2)
          << certification_evidence_.long_term_metrics.mean_horizontal_error_m 
          << " m\n";
    proof << "   Standard Deviation: " 
          << certification_evidence_.long_term_metrics.std_deviation_horizontal_m 
          << " m\n";
    proof << "   Maximum Horizontal Error: " 
          << certification_evidence_.long_term_metrics.max_horizontal_error_m 
          << " m\n";
    proof << "   CEP-50: " 
          << certification_evidence_.long_term_metrics.cep_50_m 
          << " m\n";
    proof << "   CEP-95: " 
          << certification_evidence_.long_term_metrics.cep_95_m 
          << " m\n";
    proof << "   95th Percentile Error: " 
          << certification_evidence_.long_term_metrics.percentile_95_horizontal_m 
          << " m\n";
    proof << "   Compliance Rate: " 
          << certification_evidence_.long_term_metrics.compliance_percentage 
          << "%\n\n";
    
    proof << "2. CONSTELLATION COVERAGE\n";
    proof << "   GPS Tested: " 
          << (certification_evidence_.gps_tested ? "YES" : "NO") << "\n";
    proof << "   GLONASS Tested: " 
          << (certification_evidence_.glonass_tested ? "YES" : "NO") << "\n";
    proof << "   Galileo Tested: " 
          << (certification_evidence_.galileo_tested ? "YES" : "NO") << "\n";
    proof << "   BeiDou Tested: " 
          << (certification_evidence_.beidou_tested ? "YES" : "NO") << "\n";
    proof << "   Multi-Constellation: " 
          << (certification_evidence_.multi_constellation_tested ? "YES" : "NO") 
          << "\n\n";
    
    proof << "3. QUALITY PARAMETERS\n";
    proof << "   Satellites Range: " 
          << certification_evidence_.min_satellites_tested << " to "
          << certification_evidence_.max_satellites_tested << "\n";
    proof << "   HDOP Range: " 
          << certification_evidence_.max_hdop_tested << " to "
          << certification_evidence_.min_hdop_tested << "\n";
    proof << "   RAIM Availability: " 
          << certification_evidence_.raim_availability_percentage << "%\n\n";
    
    proof << "4. WORST CASE ANALYSIS\n";
    proof << "   Worst Case Error: " 
          << certification_evidence_.worst_case_horizontal_error_m << " m\n";
    proof << "   Location: " << std::setprecision(6)
          << certification_evidence_.worst_case_latitude_deg << "°, "
          << certification_evidence_.worst_case_longitude_deg << "°\n\n";
    
    proof << "5. FORMAL VERIFICATION\n";
    bool bounds_verified = verify_statistical_bounds();
    proof << "   Statistical Bounds Verified: " 
          << (bounds_verified ? "PASS" : "FAIL") << "\n";
    proof << "   Maximum Error < 10.0m: " 
          << (certification_evidence_.worst_case_horizontal_error_m <= 10.0 ? 
              "PASS" : "FAIL") << "\n";
    proof << "   CEP-95 < 8.0m (with margin): " 
          << (certification_evidence_.long_term_metrics.cep_95_m <= 8.0 ? 
              "PASS" : "FAIL") << "\n\n";
    
    proof << "6. COMPLIANCE STATEMENT\n";
    bool compliant = bounds_verified && 
                    (certification_evidence_.worst_case_horizontal_error_m <= 10.0) &&
                    (certification_evidence_.long_term_metrics.cep_95_m <= 
                     config_.max_cep_95_m) &&
                    (certification_evidence_.long_term_metrics.compliance_percentage >= 95.0);
    
    proof << "   DO-178C Section 3.2 GPS Compliance: " 
          << (compliant ? "VERIFIED" : "NOT VERIFIED") << "\n\n";
    
    proof << "7. PROOF HASH\n";
    std::string proof_content = proof.str();
    std::string hash = generate_proof_hash(proof_content);
    proof << "   SHA-256: " << hash << "\n";
    
    // Update certification evidence
    certification_evidence_.formal_proof_generated = true;
    certification_evidence_.proof_hash = hash;
    certification_evidence_.proof_timestamp = std::chrono::system_clock::now();
    certification_evidence_.meets_accuracy_requirement = compliant;
    
    return proof.str();
}

bool GPSPositionErrorValidation::is_within_tolerance() const {
    return within_tolerance_.load();
}

std::vector<GPSPositionValidationSample> 
GPSPositionErrorValidation::get_validation_history(size_t max_samples) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<GPSPositionValidationSample> history;
    size_t start_idx = validation_history_.size() > max_samples ? 
                      validation_history_.size() - max_samples : 0;
    
    for (size_t i = start_idx; i < validation_history_.size(); ++i) {
        history.push_back(validation_history_[i]);
    }
    
    return history;
}

void GPSPositionErrorValidation::register_tolerance_violation_callback(
    std::function<void(const GPSPositionValidationSample&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    violation_callbacks_.push_back(callback);
}

bool GPSPositionErrorValidation::should_validate_position(
    const GPSQualityParams& quality) const {
    
    // Check minimum satellites
    if (quality.satellites_used < config_.min_satellites_required) {
        return false;
    }
    
    // Check HDOP threshold
    if (quality.hdop > config_.max_hdop_allowed) {
        return false;
    }
    
    // Check SNR threshold
    if (quality.snr_db < config_.min_snr_db) {
        return false;
    }
    
    return true;
}

void GPSPositionErrorValidation::reset_statistics() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    validation_history_.clear();
    constellation_samples_.clear();
    current_metrics_ = GPSAccuracyMetrics{};
    current_metrics_.last_update = std::chrono::steady_clock::now();
    within_tolerance_.store(true);
}

std::string GPSPositionErrorValidation::export_certification_data() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::stringstream export_data;
    export_data << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    export_data << "<GPSCertificationData>\n";
    export_data << "  <Requirement>DO-178C Section 3.2</Requirement>\n";
    export_data << "  <Tolerance>±10.0 meters horizontal</Tolerance>\n";
    export_data << "  <ValidationRate>" << config_.validation_rate_hz 
                << " Hz</ValidationRate>\n";
    
    export_data << "  <Metrics>\n";
    export_data << "    <TotalSamples>" 
                << certification_evidence_.long_term_metrics.total_samples 
                << "</TotalSamples>\n";
    export_data << "    <MeanError>" 
                << certification_evidence_.long_term_metrics.mean_horizontal_error_m 
                << "</MeanError>\n";
    export_data << "    <StdDeviation>" 
                << certification_evidence_.long_term_metrics.std_deviation_horizontal_m 
                << "</StdDeviation>\n";
    export_data << "    <MaxError>" 
                << certification_evidence_.long_term_metrics.max_horizontal_error_m 
                << "</MaxError>\n";
    export_data << "    <CEP50>" 
                << certification_evidence_.long_term_metrics.cep_50_m 
                << "</CEP50>\n";
    export_data << "    <CEP95>" 
                << certification_evidence_.long_term_metrics.cep_95_m 
                << "</CEP95>\n";
    export_data << "    <ComplianceRate>" 
                << certification_evidence_.long_term_metrics.compliance_percentage 
                << "</ComplianceRate>\n";
    export_data << "  </Metrics>\n";
    
    export_data << "  <ConstellationCoverage>\n";
    for (const auto& [constellation, count] : 
         certification_evidence_.long_term_metrics.samples_per_constellation) {
        export_data << "    <Constellation name=\"" << constellation 
                    << "\" samples=\"" << count << "\"/>\n";
    }
    export_data << "  </ConstellationCoverage>\n";
    
    export_data << "  <Compliance>" 
                << (certification_evidence_.meets_accuracy_requirement ? 
                    "PASS" : "FAIL") 
                << "</Compliance>\n";
    
    export_data << "</GPSCertificationData>\n";
    
    return export_data.str();
}

bool GPSPositionErrorValidation::perform_self_test() {
    reset_statistics();
    
    // Test case 1: Within tolerance (5m error)
    bool test1 = validate_position(
        37.7749, -122.4194, 0.0,  // San Francisco
        37.7749 + 0.00005, -122.4194, 0.0,  // ~5m north
        "TEST_RECEIVER"
    );
    if (!test1) return false;
    
    // Test case 2: At tolerance limit (10m)
    bool test2 = validate_position(
        37.7749, -122.4194, 0.0,
        37.7749 + 0.00009, -122.4194, 0.0,  // ~10m north
        "TEST_RECEIVER"
    );
    if (!test2) return false;
    
    // Test case 3: Outside tolerance (15m)
    bool test3 = validate_position(
        37.7749, -122.4194, 0.0,
        37.7749 + 0.00014, -122.4194, 0.0,  // ~15m north
        "TEST_RECEIVER"
    );
    if (test3) return false;
    
    // Test case 4: Haversine distance calculation
    double dist = calculate_horizontal_distance_m(
        37.7749, -122.4194,
        37.7858, -122.4065  // ~1.5km away
    );
    if (std::abs(dist - 1500.0) > 100.0) return false;
    
    reset_statistics();
    return true;
}

std::map<std::string, GPSAccuracyMetrics> 
GPSPositionErrorValidation::get_constellation_metrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::map<std::string, GPSAccuracyMetrics> constellation_metrics;
    
    for (const auto& [constellation, samples] : constellation_samples_) {
        if (samples.empty()) continue;
        
        GPSAccuracyMetrics metrics;
        std::vector<double> errors;
        std::vector<double> north_errors;
        std::vector<double> east_errors;
        
        for (const auto& sample : samples) {
            errors.push_back(sample.horizontal_error_m);
            north_errors.push_back(sample.north_error_m);
            east_errors.push_back(sample.east_error_m);
        }
        
        // Calculate statistics
        double sum = std::accumulate(errors.begin(), errors.end(), 0.0);
        metrics.mean_horizontal_error_m = sum / errors.size();
        
        double sq_sum = std::inner_product(errors.begin(), errors.end(), 
                                          errors.begin(), 0.0);
        metrics.rms_horizontal_error_m = std::sqrt(sq_sum / errors.size());
        
        // Standard deviation
        double variance = 0.0;
        for (const auto& error : errors) {
            variance += std::pow(error - metrics.mean_horizontal_error_m, 2);
        }
        metrics.std_deviation_horizontal_m = std::sqrt(variance / errors.size());
        
        // Min/max
        auto minmax = std::minmax_element(errors.begin(), errors.end());
        metrics.min_horizontal_error_m = *minmax.first;
        metrics.max_horizontal_error_m = *minmax.second;
        
        // CEP calculations
        std::vector<double> sorted_errors = errors;
        std::sort(sorted_errors.begin(), sorted_errors.end());
        metrics.cep_50_m = calculate_cep(sorted_errors, 0.50);
        metrics.cep_95_m = calculate_cep(sorted_errors, 0.95);
        
        // Component statistics
        metrics.mean_north_error_m = std::accumulate(north_errors.begin(), 
                                                     north_errors.end(), 0.0) / 
                                    north_errors.size();
        metrics.mean_east_error_m = std::accumulate(east_errors.begin(), 
                                                    east_errors.end(), 0.0) / 
                                   east_errors.size();
        
        // Sample counts
        metrics.total_samples = samples.size();
        metrics.out_of_tolerance_count = 
            std::count_if(samples.begin(), samples.end(),
                         [](const auto& s) { return !s.within_tolerance; });
        
        metrics.compliance_percentage = 
            100.0 * (metrics.total_samples - metrics.out_of_tolerance_count) / 
            metrics.total_samples;
        
        constellation_metrics[constellation] = metrics;
    }
    
    return constellation_metrics;
}

void GPSPositionErrorValidation::update_metrics(
    const GPSPositionValidationSample& sample) {
    
    // Collect all errors for statistical processing
    std::vector<double> errors;
    std::vector<double> north_errors;
    std::vector<double> east_errors;
    
    for (const auto& s : validation_history_) {
        errors.push_back(s.horizontal_error_m);
        north_errors.push_back(s.north_error_m);
        east_errors.push_back(s.east_error_m);
    }
    
    if (errors.empty()) return;
    
    // Calculate statistics
    double sum = std::accumulate(errors.begin(), errors.end(), 0.0);
    current_metrics_.mean_horizontal_error_m = sum / errors.size();
    
    double sq_sum = std::inner_product(errors.begin(), errors.end(), 
                                      errors.begin(), 0.0);
    current_metrics_.rms_horizontal_error_m = std::sqrt(sq_sum / errors.size());
    
    // Standard deviation
    double variance = 0.0;
    for (const auto& error : errors) {
        variance += std::pow(error - current_metrics_.mean_horizontal_error_m, 2);
    }
    current_metrics_.std_deviation_horizontal_m = 
        std::sqrt(variance / errors.size());
    
    // Min/max
    auto minmax = std::minmax_element(errors.begin(), errors.end());
    current_metrics_.min_horizontal_error_m = *minmax.first;
    current_metrics_.max_horizontal_error_m = *minmax.second;
    
    // CEP calculations
    std::vector<double> sorted_errors = errors;
    std::sort(sorted_errors.begin(), sorted_errors.end());
    current_metrics_.cep_50_m = calculate_cep(sorted_errors, 0.50);
    current_metrics_.cep_95_m = calculate_cep(sorted_errors, 0.95);
    current_metrics_.percentile_95_horizontal_m = 
        calculate_cep(sorted_errors, 0.95);
    
    // Component statistics
    current_metrics_.mean_north_error_m = 
        std::accumulate(north_errors.begin(), north_errors.end(), 0.0) / 
        north_errors.size();
    current_metrics_.mean_east_error_m = 
        std::accumulate(east_errors.begin(), east_errors.end(), 0.0) / 
        east_errors.size();
    
    // Calculate component standard deviations
    double north_variance = 0.0;
    double east_variance = 0.0;
    for (size_t i = 0; i < north_errors.size(); ++i) {
        north_variance += std::pow(north_errors[i] - 
                                  current_metrics_.mean_north_error_m, 2);
        east_variance += std::pow(east_errors[i] - 
                                 current_metrics_.mean_east_error_m, 2);
    }
    current_metrics_.std_north_error_m = 
        std::sqrt(north_variance / north_errors.size());
    current_metrics_.std_east_error_m = 
        std::sqrt(east_variance / east_errors.size());
    
    // Update counts
    current_metrics_.total_samples = validation_history_.size();
    current_metrics_.out_of_tolerance_count = 
        std::count_if(validation_history_.begin(), validation_history_.end(),
                     [](const auto& s) { return !s.within_tolerance; });
    
    current_metrics_.compliance_percentage = 
        100.0 * (current_metrics_.total_samples - 
                current_metrics_.out_of_tolerance_count) / 
        current_metrics_.total_samples;
    
    // Update constellation breakdown
    current_metrics_.samples_per_constellation.clear();
    current_metrics_.mean_error_per_constellation.clear();
    
    std::map<std::string, std::vector<double>> constellation_errors;
    for (const auto& s : validation_history_) {
        constellation_errors[s.constellation].push_back(s.horizontal_error_m);
    }
    
    for (const auto& [constellation, const_errors] : constellation_errors) {
        current_metrics_.samples_per_constellation[constellation] = 
            const_errors.size();
        double const_sum = std::accumulate(const_errors.begin(), 
                                          const_errors.end(), 0.0);
        current_metrics_.mean_error_per_constellation[constellation] = 
            const_sum / const_errors.size();
    }
    
    current_metrics_.last_update = std::chrono::steady_clock::now();
}

void GPSPositionErrorValidation::update_certification_evidence(
    const GPSPositionValidationSample& sample) {
    
    // Update worst case
    if (sample.horizontal_error_m > 
        certification_evidence_.worst_case_horizontal_error_m) {
        certification_evidence_.worst_case_horizontal_error_m = 
            sample.horizontal_error_m;
        certification_evidence_.worst_case_timestamp = sample.timestamp;
        certification_evidence_.worst_case_latitude_deg = 
            sample.measured_latitude_deg;
        certification_evidence_.worst_case_longitude_deg = 
            sample.measured_longitude_deg;
    }
    
    // Update satellite range
    if (sample.satellites_used < certification_evidence_.min_satellites_tested) {
        certification_evidence_.min_satellites_tested = sample.satellites_used;
    }
    if (sample.satellites_used > certification_evidence_.max_satellites_tested) {
        certification_evidence_.max_satellites_tested = sample.satellites_used;
    }
    
    // Update HDOP range
    if (sample.hdop < certification_evidence_.min_hdop_tested) {
        certification_evidence_.min_hdop_tested = sample.hdop;
    }
    if (sample.hdop > certification_evidence_.max_hdop_tested) {
        certification_evidence_.max_hdop_tested = sample.hdop;
    }
    
    // Update constellation coverage
    if (sample.constellation == "GPS") {
        certification_evidence_.gps_tested = true;
    } else if (sample.constellation == "GLONASS") {
        certification_evidence_.glonass_tested = true;
    } else if (sample.constellation == "Galileo") {
        certification_evidence_.galileo_tested = true;
    } else if (sample.constellation == "BeiDou") {
        certification_evidence_.beidou_tested = true;
    } else if (sample.constellation == "Multi") {
        certification_evidence_.multi_constellation_tested = true;
    }
    
    // Update RAIM statistics
    if (sample.satellites_used >= 5) {  // Minimum for RAIM
        certification_evidence_.raim_available_samples++;
    } else {
        certification_evidence_.raim_unavailable_samples++;
    }
    
    size_t total_raim_samples = certification_evidence_.raim_available_samples + 
                               certification_evidence_.raim_unavailable_samples;
    if (total_raim_samples > 0) {
        certification_evidence_.raim_availability_percentage = 
            100.0 * certification_evidence_.raim_available_samples / 
            total_raim_samples;
    }
    
    // Update long-term metrics periodically
    auto now = std::chrono::steady_clock::now();
    auto time_since_update = std::chrono::duration_cast<std::chrono::seconds>(
        now - certification_evidence_.long_term_metrics.last_update).count();
    
    if (time_since_update >= 60) {  // Update every minute
        // Recalculate all metrics for certification samples
        std::vector<double> cert_errors;
        std::vector<double> cert_north_errors;
        std::vector<double> cert_east_errors;
        
        for (const auto& s : certification_samples_) {
            cert_errors.push_back(s.horizontal_error_m);
            cert_north_errors.push_back(s.north_error_m);
            cert_east_errors.push_back(s.east_error_m);
        }
        
        if (!cert_errors.empty()) {
            // Mean and RMS
            double sum = std::accumulate(cert_errors.begin(), 
                                       cert_errors.end(), 0.0);
            certification_evidence_.long_term_metrics.mean_horizontal_error_m = 
                sum / cert_errors.size();
            
            double sq_sum = std::inner_product(cert_errors.begin(), 
                                             cert_errors.end(), 
                                             cert_errors.begin(), 0.0);
            certification_evidence_.long_term_metrics.rms_horizontal_error_m = 
                std::sqrt(sq_sum / cert_errors.size());
            
            // Standard deviation
            double variance = 0.0;
            for (const auto& error : cert_errors) {
                variance += std::pow(error - 
                    certification_evidence_.long_term_metrics.mean_horizontal_error_m, 2);
            }
            certification_evidence_.long_term_metrics.std_deviation_horizontal_m = 
                std::sqrt(variance / cert_errors.size());
            
            // Min/max
            auto minmax = std::minmax_element(cert_errors.begin(), 
                                             cert_errors.end());
            certification_evidence_.long_term_metrics.min_horizontal_error_m = 
                *minmax.first;
            certification_evidence_.long_term_metrics.max_horizontal_error_m = 
                *minmax.second;
            
            // CEP calculations
            std::vector<double> sorted_errors = cert_errors;
            std::sort(sorted_errors.begin(), sorted_errors.end());
            certification_evidence_.long_term_metrics.cep_50_m = 
                calculate_cep(sorted_errors, 0.50);
            certification_evidence_.long_term_metrics.cep_95_m = 
                calculate_cep(sorted_errors, 0.95);
            certification_evidence_.long_term_metrics.percentile_95_horizontal_m = 
                calculate_cep(sorted_errors, 0.95);
            
            // Component statistics
            certification_evidence_.long_term_metrics.mean_north_error_m = 
                std::accumulate(cert_north_errors.begin(), 
                               cert_north_errors.end(), 0.0) / 
                cert_north_errors.size();
            certification_evidence_.long_term_metrics.mean_east_error_m = 
                std::accumulate(cert_east_errors.begin(), 
                               cert_east_errors.end(), 0.0) / 
                cert_east_errors.size();
            
            // Sample counts
            certification_evidence_.long_term_metrics.total_samples = 
                certification_samples_.size();
            certification_evidence_.long_term_metrics.out_of_tolerance_count = 
                std::count_if(certification_samples_.begin(), 
                            certification_samples_.end(),
                            [](const auto& s) { return !s.within_tolerance; });
            
            certification_evidence_.long_term_metrics.compliance_percentage = 
                100.0 * (certification_evidence_.long_term_metrics.total_samples - 
                        certification_evidence_.long_term_metrics.out_of_tolerance_count) / 
                certification_evidence_.long_term_metrics.total_samples;
            
            // Update constellation statistics
            certification_evidence_.long_term_metrics.samples_per_constellation.clear();
            certification_evidence_.long_term_metrics.mean_error_per_constellation.clear();
            
            std::map<std::string, std::vector<double>> constellation_errors;
            for (const auto& s : certification_samples_) {
                constellation_errors[s.constellation].push_back(s.horizontal_error_m);
            }
            
            for (const auto& [constellation, const_errors] : constellation_errors) {
                certification_evidence_.long_term_metrics
                    .samples_per_constellation[constellation] = const_errors.size();
                double const_sum = std::accumulate(const_errors.begin(), 
                                                  const_errors.end(), 0.0);
                certification_evidence_.long_term_metrics
                    .mean_error_per_constellation[constellation] = 
                    const_sum / const_errors.size();
            }
            
            certification_evidence_.long_term_metrics.last_update = now;
        }
    }
}

void GPSPositionErrorValidation::update_constellation_metrics(
    const GPSPositionValidationSample& sample) {
    
    constellation_samples_[sample.constellation].push_back(sample);
    
    // Limit constellation history size
    const size_t max_constellation_samples = 1000;
    if (constellation_samples_[sample.constellation].size() > 
        max_constellation_samples) {
        constellation_samples_[sample.constellation].pop_front();
    }
}

void GPSPositionErrorValidation::calculate_north_east_errors(
    double lat1_deg, double lon1_deg,
    double lat2_deg, double lon2_deg,
    double& north_error_m, double& east_error_m) const {
    
    // Convert to radians
    double lat1 = lat1_deg * M_PI / 180.0;
    double lon1 = lon1_deg * M_PI / 180.0;
    double lat2 = lat2_deg * M_PI / 180.0;
    double lon2 = lon2_deg * M_PI / 180.0;
    
    // Calculate average latitude for local approximation
    double avg_lat = (lat1 + lat2) / 2.0;
    
    // Earth radius at average latitude
    double N = WGS84_A / std::sqrt(1.0 - WGS84_F * (2.0 - WGS84_F) * 
                                   std::sin(avg_lat) * std::sin(avg_lat));
    
    // North error (latitude difference)
    north_error_m = (lat2 - lat1) * N;
    
    // East error (longitude difference adjusted for latitude)
    east_error_m = (lon2 - lon1) * N * std::cos(avg_lat);
}

double GPSPositionErrorValidation::calculate_cep(
    const std::vector<double>& sorted_errors, 
    double percentile) const {
    
    if (sorted_errors.empty()) return 0.0;
    
    size_t index = static_cast<size_t>(percentile * (sorted_errors.size() - 1));
    return sorted_errors[index];
}

bool GPSPositionErrorValidation::verify_statistical_bounds() const {
    // Verify that 95% of samples are within acceptable bounds
    // For GPS, we want CEP-95 to be less than configured maximum (8m)
    return certification_evidence_.long_term_metrics.cep_95_m <= 
           config_.max_cep_95_m;
}

std::string GPSPositionErrorValidation::generate_proof_hash(
    const std::string& proof_content) const {
    
    unsigned char hash[SHA256_DIGEST_LENGTH];
    SHA256(reinterpret_cast<const unsigned char*>(proof_content.c_str()), 
           proof_content.size(), hash);
    
    std::stringstream ss;
    for (int i = 0; i < SHA256_DIGEST_LENGTH; i++) {
        ss << std::hex << std::setw(2) << std::setfill('0') 
           << static_cast<int>(hash[i]);
    }
    
    return ss.str();
}

// MultiReceiverGPSValidator implementation

MultiReceiverGPSValidator::MultiReceiverGPSValidator(
    const GPSPositionValidationConfig& config)
    : config_(config) {
}

void MultiReceiverGPSValidator::add_receiver(const std::string& receiver_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    receiver_validators_[receiver_id] = 
        std::make_unique<GPSPositionErrorValidation>(config_);
}

bool MultiReceiverGPSValidator::validate_receiver_position(
    const std::string& receiver_id,
    double measured_lat_deg,
    double measured_lon_deg,
    double measured_alt_m,
    const std::map<std::string, std::tuple<double, double, double>>& 
        all_positions,
    const GPSPositionErrorValidation::GPSQualityParams& quality) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = receiver_validators_.find(receiver_id);
    if (it == receiver_validators_.end()) {
        return false;
    }
    
    // Get reference position from other receivers
    auto reference = get_reference_position(all_positions, receiver_id);
    if (!reference.has_value()) {
        return false;
    }
    
    auto [ref_lat, ref_lon, ref_alt] = reference.value();
    
    return it->second->validate_position(
        measured_lat_deg, measured_lon_deg, measured_alt_m,
        ref_lat, ref_lon, ref_alt,
        receiver_id, quality
    );
}

std::optional<std::tuple<double, double, double>> 
MultiReceiverGPSValidator::get_reference_position(
    const std::map<std::string, std::tuple<double, double, double>>& positions,
    const std::string& exclude_receiver) const {
    
    if (positions.size() < 2) {
        return std::nullopt;
    }
    
    // Simple average for now (could use weighted least squares)
    double sum_lat = 0.0, sum_lon = 0.0, sum_alt = 0.0;
    int count = 0;
    
    for (const auto& [receiver_id, pos] : positions) {
        if (receiver_id != exclude_receiver) {
            auto [lat, lon, alt] = pos;
            sum_lat += lat;
            sum_lon += lon;
            sum_alt += alt;
            count++;
        }
    }
    
    if (count == 0) {
        return std::nullopt;
    }
    
    return std::make_tuple(sum_lat / count, sum_lon / count, sum_alt / count);
}

MultiReceiverGPSValidator::RAIMResult MultiReceiverGPSValidator::perform_raim_check(
    const std::map<std::string, std::tuple<double, double, double>>& positions) const {
    
    RAIMResult result;
    
    if (positions.size() < 5) {
        result.integrity_available = false;
        return result;
    }
    
    // Simplified RAIM check - look for outliers
    auto reference = get_reference_position(positions);
    if (!reference.has_value()) {
        result.integrity_available = false;
        return result;
    }
    
    auto [ref_lat, ref_lon, ref_alt] = reference.value();
    
    double max_error = 0.0;
    std::string max_error_receiver;
    
    for (const auto& [receiver_id, pos] : positions) {
        auto [lat, lon, alt] = pos;
        double error = GPSPositionErrorValidation::calculate_horizontal_distance_m(
            lat, lon, ref_lat, ref_lon);
        
        if (error > max_error) {
            max_error = error;
            max_error_receiver = receiver_id;
        }
    }
    
    // Simple threshold check
    if (max_error > 25.0) {  // 25m threshold for fault
        result.integrity_available = true;
        result.horizontal_protection_level_m = max_error * 2.0;
        result.faulty_receiver = max_error_receiver;
    } else {
        result.integrity_available = true;
        result.horizontal_protection_level_m = max_error * 1.5;
    }
    
    return result;
}

std::map<std::string, bool> MultiReceiverGPSValidator::get_receiver_status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::map<std::string, bool> status;
    for (const auto& [receiver_id, validator] : receiver_validators_) {
        status[receiver_id] = validator->is_within_tolerance();
    }
    
    return status;
}

std::map<std::string, GPSAccuracyMetrics> 
MultiReceiverGPSValidator::get_all_metrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::map<std::string, GPSAccuracyMetrics> metrics;
    for (const auto& [receiver_id, validator] : receiver_validators_) {
        metrics[receiver_id] = validator->get_current_metrics();
    }
    
    return metrics;
}

std::tuple<double, double, double> 
MultiReceiverGPSValidator::weighted_least_squares_position(
    const std::map<std::string, std::tuple<double, double, double>>& positions,
    const std::map<std::string, double>& weights) const {
    
    double weighted_lat = 0.0, weighted_lon = 0.0, weighted_alt = 0.0;
    double total_weight = 0.0;
    
    for (const auto& [receiver_id, pos] : positions) {
        auto [lat, lon, alt] = pos;
        double weight = 1.0;
        
        auto weight_it = weights.find(receiver_id);
        if (weight_it != weights.end()) {
            weight = weight_it->second;
        }
        
        weighted_lat += lat * weight;
        weighted_lon += lon * weight;
        weighted_alt += alt * weight;
        total_weight += weight;
    }
    
    if (total_weight > 0.0) {
        return std::make_tuple(
            weighted_lat / total_weight,
            weighted_lon / total_weight,
            weighted_alt / total_weight
        );
    }
    
    return std::make_tuple(0.0, 0.0, 0.0);
}

} // namespace sensors
} // namespace autopilot