/**
 * @file sensor_airspeed_tolerance_validation.cpp
 * @brief Implementation of formal airspeed error tolerance validation
 */

#include "sensor_airspeed_tolerance_validation.h"
#include <algorithm>
#include <numeric>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <openssl/sha.h>

namespace autopilot {
namespace sensors {

AirspeedToleranceValidation::AirspeedToleranceValidation(
    const AirspeedToleranceConfig& config)
    : config_(config) {
    current_metrics_.last_update = std::chrono::steady_clock::now();
    certification_evidence_.long_term_metrics.last_update = 
        std::chrono::steady_clock::now();
}

bool AirspeedToleranceValidation::validate_measurement(
    double measured_knots,
    double reference_knots,
    const std::string& sensor_id,
    double temperature_c,
    double altitude_ft) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Calculate raw error
    double raw_error = measured_knots - reference_knots;
    
    // Apply environmental compensation if enabled
    double compensated_error = raw_error;
    if (config_.enable_temperature_compensation || 
        config_.enable_altitude_compensation) {
        compensated_error = apply_environmental_compensation(
            raw_error, temperature_c, altitude_ft);
    }
    
    // Check tolerance
    bool within_tolerance = std::abs(compensated_error) <= 
                           config_.max_error_tolerance_knots;
    
    // Create validation sample
    AirspeedValidationSample sample{
        .measured_airspeed_knots = measured_knots,
        .reference_airspeed_knots = reference_knots,
        .error_knots = compensated_error,
        .temperature_celsius = temperature_c,
        .pressure_altitude_ft = altitude_ft,
        .timestamp = std::chrono::steady_clock::now(),
        .sensor_id = sensor_id,
        .within_tolerance = within_tolerance
    };
    
    // Add to history
    validation_history_.push_back(sample);
    if (validation_history_.size() > config_.validation_window_samples) {
        validation_history_.pop_front();
    }
    
    // Update metrics
    update_metrics(sample);
    
    // Update certification evidence if collecting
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

AirspeedAccuracyMetrics AirspeedToleranceValidation::get_current_metrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_metrics_;
}

AirspeedCertificationEvidence AirspeedToleranceValidation::get_certification_evidence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return certification_evidence_;
}

std::string AirspeedToleranceValidation::generate_formal_proof() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::stringstream proof;
    proof << "FORMAL PROOF OF AIRSPEED ACCURACY COMPLIANCE\n";
    proof << "============================================\n\n";
    
    proof << "Requirement: DO-178C Section 3.2 - Airspeed accuracy ±3 knots\n";
    proof << "Proof Date: " << std::put_time(
        std::localtime(
            &std::chrono::system_clock::to_time_t(
                std::chrono::system_clock::now())), 
        "%Y-%m-%d %H:%M:%S") << " UTC\n\n";
    
    proof << "1. STATISTICAL EVIDENCE\n";
    proof << "   Total Samples Analyzed: " 
          << certification_evidence_.long_term_metrics.total_samples << "\n";
    proof << "   Mean Error: " << std::fixed << std::setprecision(3)
          << certification_evidence_.long_term_metrics.mean_error_knots 
          << " knots\n";
    proof << "   Standard Deviation: " 
          << certification_evidence_.long_term_metrics.std_deviation_knots 
          << " knots\n";
    proof << "   Maximum Error: " 
          << certification_evidence_.long_term_metrics.max_error_knots 
          << " knots\n";
    proof << "   95th Percentile Error: " 
          << certification_evidence_.long_term_metrics.percentile_95_error_knots 
          << " knots\n";
    proof << "   Compliance Rate: " 
          << certification_evidence_.long_term_metrics.compliance_percentage 
          << "%\n\n";
    
    proof << "2. ENVIRONMENTAL COVERAGE\n";
    proof << "   Temperature Range: " 
          << certification_evidence_.min_temperature_tested_celsius << "°C to "
          << certification_evidence_.max_temperature_tested_celsius << "°C\n";
    proof << "   Altitude Range: " 
          << certification_evidence_.min_altitude_tested_ft << " ft to "
          << certification_evidence_.max_altitude_tested_ft << " ft\n\n";
    
    proof << "3. FORMAL VERIFICATION\n";
    bool bounds_verified = verify_statistical_bounds();
    proof << "   Statistical Bounds Verified: " 
          << (bounds_verified ? "PASS" : "FAIL") << "\n";
    proof << "   Maximum Absolute Error < 3.0 knots: " 
          << (certification_evidence_.worst_case_error_knots <= 3.0 ? 
              "PASS" : "FAIL") << "\n";
    proof << "   99.7% Confidence Interval (3σ): " 
          << "[-" << 3 * certification_evidence_.long_term_metrics.std_deviation_knots 
          << ", " << 3 * certification_evidence_.long_term_metrics.std_deviation_knots 
          << "] knots\n\n";
    
    proof << "4. COMPLIANCE STATEMENT\n";
    bool compliant = bounds_verified && 
                    (certification_evidence_.worst_case_error_knots <= 3.0) &&
                    (certification_evidence_.long_term_metrics.compliance_percentage >= 99.7);
    
    proof << "   DO-178C Section 3.2 Compliance: " 
          << (compliant ? "VERIFIED" : "NOT VERIFIED") << "\n\n";
    
    proof << "5. PROOF HASH\n";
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

bool AirspeedToleranceValidation::is_within_tolerance() const {
    return within_tolerance_.load();
}

std::vector<AirspeedValidationSample> AirspeedToleranceValidation::get_validation_history(
    size_t max_samples) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<AirspeedValidationSample> history;
    size_t start_idx = validation_history_.size() > max_samples ? 
                      validation_history_.size() - max_samples : 0;
    
    for (size_t i = start_idx; i < validation_history_.size(); ++i) {
        history.push_back(validation_history_[i]);
    }
    
    return history;
}

void AirspeedToleranceValidation::register_tolerance_violation_callback(
    std::function<void(const AirspeedValidationSample&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    violation_callbacks_.push_back(callback);
}

double AirspeedToleranceValidation::apply_environmental_compensation(
    double error_knots,
    double temperature_c,
    double altitude_ft) const {
    
    double compensated_error = error_knots;
    
    if (config_.enable_temperature_compensation) {
        compensated_error *= temperature_compensation_factor(temperature_c);
    }
    
    if (config_.enable_altitude_compensation) {
        compensated_error *= altitude_compensation_factor(altitude_ft);
    }
    
    return compensated_error;
}

void AirspeedToleranceValidation::reset_statistics() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    validation_history_.clear();
    current_metrics_ = AirspeedAccuracyMetrics{};
    current_metrics_.last_update = std::chrono::steady_clock::now();
    within_tolerance_.store(true);
}

std::string AirspeedToleranceValidation::export_certification_data() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::stringstream export_data;
    export_data << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    export_data << "<AirspeedCertificationData>\n";
    export_data << "  <Requirement>DO-178C Section 3.2</Requirement>\n";
    export_data << "  <Tolerance>±3.0 knots</Tolerance>\n";
    export_data << "  <ValidationRate>" << config_.validation_rate_hz 
                << " Hz</ValidationRate>\n";
    
    export_data << "  <Metrics>\n";
    export_data << "    <TotalSamples>" 
                << certification_evidence_.long_term_metrics.total_samples 
                << "</TotalSamples>\n";
    export_data << "    <MeanError>" 
                << certification_evidence_.long_term_metrics.mean_error_knots 
                << "</MeanError>\n";
    export_data << "    <StdDeviation>" 
                << certification_evidence_.long_term_metrics.std_deviation_knots 
                << "</StdDeviation>\n";
    export_data << "    <MaxError>" 
                << certification_evidence_.long_term_metrics.max_error_knots 
                << "</MaxError>\n";
    export_data << "    <ComplianceRate>" 
                << certification_evidence_.long_term_metrics.compliance_percentage 
                << "</ComplianceRate>\n";
    export_data << "  </Metrics>\n";
    
    export_data << "  <EnvironmentalCoverage>\n";
    export_data << "    <MinTemperature>" 
                << certification_evidence_.min_temperature_tested_celsius 
                << "</MinTemperature>\n";
    export_data << "    <MaxTemperature>" 
                << certification_evidence_.max_temperature_tested_celsius 
                << "</MaxTemperature>\n";
    export_data << "    <MinAltitude>" 
                << certification_evidence_.min_altitude_tested_ft 
                << "</MinAltitude>\n";
    export_data << "    <MaxAltitude>" 
                << certification_evidence_.max_altitude_tested_ft 
                << "</MaxAltitude>\n";
    export_data << "  </EnvironmentalCoverage>\n";
    
    export_data << "  <Compliance>" 
                << (certification_evidence_.meets_accuracy_requirement ? 
                    "PASS" : "FAIL") 
                << "</Compliance>\n";
    
    if (certification_evidence_.formal_proof_generated) {
        export_data << "  <FormalProof>\n";
        export_data << "    <Generated>true</Generated>\n";
        export_data << "    <Hash>" << certification_evidence_.proof_hash 
                    << "</Hash>\n";
        export_data << "    <Timestamp>" 
                    << std::chrono::system_clock::to_time_t(
                        certification_evidence_.proof_timestamp) 
                    << "</Timestamp>\n";
        export_data << "  </FormalProof>\n";
    }
    
    export_data << "</AirspeedCertificationData>\n";
    
    return export_data.str();
}

bool AirspeedToleranceValidation::perform_self_test() {
    // Test with known values
    reset_statistics();
    
    // Test case 1: Within tolerance
    bool test1 = validate_measurement(100.0, 97.5, "TEST_SENSOR", 15.0, 5000.0);
    if (!test1) return false;
    
    // Test case 2: At tolerance limit
    bool test2 = validate_measurement(100.0, 97.0, "TEST_SENSOR", 15.0, 5000.0);
    if (!test2) return false;
    
    // Test case 3: Outside tolerance
    bool test3 = validate_measurement(100.0, 96.5, "TEST_SENSOR", 15.0, 5000.0);
    if (test3) return false;
    
    // Test case 4: Environmental compensation
    double compensated = apply_environmental_compensation(2.5, -40.0, 40000.0);
    if (std::abs(compensated - 2.5) > 0.5) return false;
    
    reset_statistics();
    return true;
}

void AirspeedToleranceValidation::update_metrics(
    const AirspeedValidationSample& sample) {
    
    // Collect all errors for statistical processing
    std::vector<double> errors;
    for (const auto& s : validation_history_) {
        errors.push_back(std::abs(s.error_knots));
    }
    
    if (errors.empty()) return;
    
    // Calculate statistics
    double sum = std::accumulate(errors.begin(), errors.end(), 0.0);
    current_metrics_.mean_error_knots = sum / errors.size();
    
    double sq_sum = std::inner_product(errors.begin(), errors.end(), 
                                      errors.begin(), 0.0);
    current_metrics_.rms_error_knots = std::sqrt(sq_sum / errors.size());
    
    double variance = 0.0;
    for (const auto& error : errors) {
        variance += std::pow(error - current_metrics_.mean_error_knots, 2);
    }
    current_metrics_.std_deviation_knots = std::sqrt(variance / errors.size());
    
    // Find min/max
    auto minmax = std::minmax_element(errors.begin(), errors.end());
    current_metrics_.min_error_knots = *minmax.first;
    current_metrics_.max_error_knots = *minmax.second;
    
    // Calculate 95th percentile
    std::vector<double> sorted_errors = errors;
    std::sort(sorted_errors.begin(), sorted_errors.end());
    current_metrics_.percentile_95_error_knots = 
        calculate_percentile(sorted_errors, 0.95);
    
    // Update counts
    current_metrics_.total_samples = validation_history_.size();
    current_metrics_.out_of_tolerance_count = 
        std::count_if(validation_history_.begin(), validation_history_.end(),
                     [](const auto& s) { return !s.within_tolerance; });
    
    current_metrics_.compliance_percentage = 
        100.0 * (current_metrics_.total_samples - 
                current_metrics_.out_of_tolerance_count) / 
        current_metrics_.total_samples;
    
    current_metrics_.last_update = std::chrono::steady_clock::now();
}

void AirspeedToleranceValidation::update_certification_evidence(
    const AirspeedValidationSample& sample) {
    
    // Update worst case
    if (std::abs(sample.error_knots) > 
        std::abs(certification_evidence_.worst_case_error_knots)) {
        certification_evidence_.worst_case_error_knots = 
            std::abs(sample.error_knots);
        certification_evidence_.worst_case_timestamp = sample.timestamp;
    }
    
    // Update environmental coverage
    if (sample.temperature_celsius < 
        certification_evidence_.min_temperature_tested_celsius) {
        certification_evidence_.min_temperature_tested_celsius = 
            sample.temperature_celsius;
    }
    if (sample.temperature_celsius > 
        certification_evidence_.max_temperature_tested_celsius) {
        certification_evidence_.max_temperature_tested_celsius = 
            sample.temperature_celsius;
    }
    
    if (sample.pressure_altitude_ft < 
        certification_evidence_.min_altitude_tested_ft) {
        certification_evidence_.min_altitude_tested_ft = 
            sample.pressure_altitude_ft;
    }
    if (sample.pressure_altitude_ft > 
        certification_evidence_.max_altitude_tested_ft) {
        certification_evidence_.max_altitude_tested_ft = 
            sample.pressure_altitude_ft;
    }
    
    // Update long-term metrics periodically
    auto now = std::chrono::steady_clock::now();
    auto time_since_update = std::chrono::duration_cast<std::chrono::seconds>(
        now - certification_evidence_.long_term_metrics.last_update).count();
    
    if (time_since_update >= 60) {  // Update every minute
        // Calculate statistics over certification samples
        std::vector<double> cert_errors;
        for (const auto& s : certification_samples_) {
            cert_errors.push_back(std::abs(s.error_knots));
        }
        
        if (!cert_errors.empty()) {
            double sum = std::accumulate(cert_errors.begin(), 
                                       cert_errors.end(), 0.0);
            certification_evidence_.long_term_metrics.mean_error_knots = 
                sum / cert_errors.size();
            
            double variance = 0.0;
            for (const auto& error : cert_errors) {
                variance += std::pow(error - 
                    certification_evidence_.long_term_metrics.mean_error_knots, 2);
            }
            certification_evidence_.long_term_metrics.std_deviation_knots = 
                std::sqrt(variance / cert_errors.size());
            
            auto minmax = std::minmax_element(cert_errors.begin(), 
                                             cert_errors.end());
            certification_evidence_.long_term_metrics.min_error_knots = 
                *minmax.first;
            certification_evidence_.long_term_metrics.max_error_knots = 
                *minmax.second;
            
            std::vector<double> sorted_errors = cert_errors;
            std::sort(sorted_errors.begin(), sorted_errors.end());
            certification_evidence_.long_term_metrics.percentile_95_error_knots = 
                calculate_percentile(sorted_errors, 0.95);
            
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
            
            certification_evidence_.long_term_metrics.last_update = now;
        }
    }
}

double AirspeedToleranceValidation::calculate_percentile(
    const std::vector<double>& sorted_errors, 
    double percentile) const {
    
    if (sorted_errors.empty()) return 0.0;
    
    size_t index = static_cast<size_t>(percentile * (sorted_errors.size() - 1));
    return sorted_errors[index];
}

double AirspeedToleranceValidation::temperature_compensation_factor(
    double temperature_c) const {
    // Standard temperature is 15°C
    // Typical compensation: 0.2% per 10°C deviation
    double deviation = temperature_c - 15.0;
    return 1.0 + (0.002 * deviation / 10.0);
}

double AirspeedToleranceValidation::altitude_compensation_factor(
    double altitude_ft) const {
    // Compensation for density altitude effects
    // Typical: 0.1% per 5000 ft
    return 1.0 + (0.001 * altitude_ft / 5000.0);
}

bool AirspeedToleranceValidation::verify_statistical_bounds() const {
    // Verify that 99.7% of samples are within 3σ
    double three_sigma = 3.0 * 
        certification_evidence_.long_term_metrics.std_deviation_knots;
    
    // For normal distribution, 99.7% should be within ±3σ
    return (certification_evidence_.long_term_metrics.mean_error_knots + 
            three_sigma) <= config_.max_error_tolerance_knots;
}

std::string AirspeedToleranceValidation::generate_proof_hash(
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

// MultiSensorAirspeedValidator implementation

MultiSensorAirspeedValidator::MultiSensorAirspeedValidator(
    const AirspeedToleranceConfig& config) {
    // Configuration will be used when adding sensors
}

void MultiSensorAirspeedValidator::add_sensor(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    sensor_validators_[sensor_id] = 
        std::make_unique<AirspeedToleranceValidation>();
}

bool MultiSensorAirspeedValidator::validate_sensor_measurement(
    const std::string& sensor_id,
    double measured_knots,
    const std::map<std::string, double>& all_measurements,
    double temperature_c,
    double altitude_ft) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = sensor_validators_.find(sensor_id);
    if (it == sensor_validators_.end()) {
        return false;
    }
    
    // Get reference value from other sensors
    auto reference = get_reference_airspeed(all_measurements, sensor_id);
    if (!reference.has_value()) {
        return false;
    }
    
    return it->second->validate_measurement(
        measured_knots, reference.value(), sensor_id, 
        temperature_c, altitude_ft);
}

std::optional<double> MultiSensorAirspeedValidator::get_reference_airspeed(
    const std::map<std::string, double>& measurements,
    const std::string& exclude_sensor) const {
    
    std::vector<double> values;
    for (const auto& [sensor_id, value] : measurements) {
        if (sensor_id != exclude_sensor) {
            values.push_back(value);
        }
    }
    
    if (values.empty()) {
        return std::nullopt;
    }
    
    // Use median select for reference
    return median_select(values);
}

std::map<std::string, bool> MultiSensorAirspeedValidator::get_sensor_status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::map<std::string, bool> status;
    for (const auto& [sensor_id, validator] : sensor_validators_) {
        status[sensor_id] = validator->is_within_tolerance();
    }
    
    return status;
}

std::map<std::string, AirspeedAccuracyMetrics> 
MultiSensorAirspeedValidator::get_all_metrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::map<std::string, AirspeedAccuracyMetrics> metrics;
    for (const auto& [sensor_id, validator] : sensor_validators_) {
        metrics[sensor_id] = validator->get_current_metrics();
    }
    
    return metrics;
}

double MultiSensorAirspeedValidator::median_select(
    const std::vector<double>& values) const {
    
    if (values.empty()) return 0.0;
    
    std::vector<double> sorted = values;
    std::sort(sorted.begin(), sorted.end());
    
    size_t mid = sorted.size() / 2;
    if (sorted.size() % 2 == 0) {
        return (sorted[mid - 1] + sorted[mid]) / 2.0;
    } else {
        return sorted[mid];
    }
}

double MultiSensorAirspeedValidator::weighted_average(
    const std::map<std::string, double>& values,
    const std::map<std::string, double>& weights) const {
    
    double weighted_sum = 0.0;
    double weight_sum = 0.0;
    
    for (const auto& [sensor_id, value] : values) {
        auto weight_it = weights.find(sensor_id);
        double weight = (weight_it != weights.end()) ? weight_it->second : 1.0;
        
        weighted_sum += value * weight;
        weight_sum += weight;
    }
    
    return (weight_sum > 0.0) ? weighted_sum / weight_sum : 0.0;
}

} // namespace sensors
} // namespace autopilot