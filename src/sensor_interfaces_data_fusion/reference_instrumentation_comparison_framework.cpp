#include "reference_instrumentation_comparison_framework.h"
#include "sensor_validation_manager.h"
#include "certification_test_utilities.h"
#include <fstream>
#include <sstream>
#include <cmath>
#include <numeric>
#include <algorithm>
#include <json/json.h>
#include <iomanip>

namespace ap {
namespace sensors {
namespace validation {

//=============================================================================
// Implementation class for ReferenceComparisonEngine
//=============================================================================
class ReferenceComparisonEngine::Impl {
public:
    // Registered instruments
    std::map<std::string, std::shared_ptr<IReferenceInstrument>> reference_instruments_;

    // Comparison configurations
    struct ComparisonConfig {
        std::string sensor_id;
        std::string reference_id;
        ComparisonTolerance tolerance;
    };
    std::map<std::string, ComparisonConfig> comparison_configs_;

    // Active continuous comparisons
    std::vector<std::shared_ptr<ContinuousComparison>> continuous_comparisons_;

    // Accumulated results for reporting
    std::map<std::string, std::vector<ComparisonResult>> all_results_;

    // Environmental correlation data
    std::map<std::string, EnvironmentalCorrelation> environmental_correlations_;

    // Mutex for thread safety
    mutable std::mutex mutex_;

    // Statistics helper functions
    static double calculateMean(const std::vector<double>& values) {
        if (values.empty()) return 0.0;
        return std::accumulate(values.begin(), values.end(), 0.0) / values.size();
    }

    static double calculateStdDev(const std::vector<double>& values, double mean) {
        if (values.size() < 2) return 0.0;
        double sum_sq = 0.0;
        for (double v : values) {
            sum_sq += (v - mean) * (v - mean);
        }
        return std::sqrt(sum_sq / (values.size() - 1));
    }

    static double calculateRMS(const std::vector<double>& values) {
        if (values.empty()) return 0.0;
        double sum_sq = 0.0;
        for (double v : values) {
            sum_sq += v * v;
        }
        return std::sqrt(sum_sq / values.size());
    }

    static double calculatePearsonCorrelation(
        const std::vector<double>& x,
        const std::vector<double>& y) {
        if (x.size() != y.size() || x.size() < 2) return 0.0;

        double mean_x = calculateMean(x);
        double mean_y = calculateMean(y);

        double numerator = 0.0;
        double denom_x = 0.0;
        double denom_y = 0.0;

        for (size_t i = 0; i < x.size(); ++i) {
            double dx = x[i] - mean_x;
            double dy = y[i] - mean_y;
            numerator += dx * dy;
            denom_x += dx * dx;
            denom_y += dy * dy;
        }

        if (denom_x == 0.0 || denom_y == 0.0) return 0.0;
        return numerator / std::sqrt(denom_x * denom_y);
    }
};

//=============================================================================
// ReferenceComparisonEngine Implementation
//=============================================================================

ReferenceComparisonEngine::ReferenceComparisonEngine()
    : pImpl(std::make_unique<Impl>()) {}

ReferenceComparisonEngine::~ReferenceComparisonEngine() {
    shutdown();
}

StatusCode ReferenceComparisonEngine::initialize() {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    return StatusCode::OK;
}

void ReferenceComparisonEngine::shutdown() {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);

    // Stop all continuous comparisons
    for (auto& comparison : pImpl->continuous_comparisons_) {
        if (comparison->isRunning()) {
            comparison->stop();
        }
    }
    pImpl->continuous_comparisons_.clear();
}

void ReferenceComparisonEngine::registerReferenceInstrument(
    const std::string& instrument_id,
    std::shared_ptr<IReferenceInstrument> instrument) {

    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    pImpl->reference_instruments_[instrument_id] = instrument;
}

void ReferenceComparisonEngine::configureComparison(
    const std::string& sensor_id,
    const std::string& reference_instrument_id,
    const ComparisonTolerance& tolerance) {

    std::lock_guard<std::mutex> lock(pImpl->mutex_);

    Impl::ComparisonConfig config;
    config.sensor_id = sensor_id;
    config.reference_id = reference_instrument_id;
    config.tolerance = tolerance;

    pImpl->comparison_configs_[sensor_id] = config;
}

ComparisonResult ReferenceComparisonEngine::compareWithReference(
    const std::string& sensor_id,
    const SensorData& sensor_data,
    const std::string& reference_instrument_id) {

    ComparisonResult result;
    result.comparison_time = std::chrono::system_clock::now();
    result.sensor_value = sensor_data.value;

    // Get reference instrument
    auto ref_it = pImpl->reference_instruments_.find(reference_instrument_id);
    if (ref_it == pImpl->reference_instruments_.end()) {
        result.within_tolerance = false;
        result.deviations.push_back("Reference instrument not found");
        return result;
    }

    // Get reference measurement
    ReferenceDataPoint ref_point = ref_it->second->getCurrentMeasurement();
    if (!ref_point.is_valid) {
        result.within_tolerance = false;
        result.deviations.push_back("Invalid reference measurement");
        return result;
    }

    result.reference_value = ref_point.value;
    result.error = sensor_data.value - ref_point.value;

    // Get configured tolerance
    auto config_it = pImpl->comparison_configs_.find(sensor_id);
    if (config_it == pImpl->comparison_configs_.end()) {
        result.within_tolerance = false;
        result.deviations.push_back("No comparison configuration found");
        return result;
    }

    const auto& tolerance = config_it->second.tolerance;

    // Calculate dynamic tolerance if applicable
    result.applied_tolerance = calculateDynamicTolerance(ref_point, sensor_data, tolerance);

    // Apply environmental corrections if correlation data exists
    auto corr_it = pImpl->environmental_correlations_.find(sensor_id);
    if (corr_it != pImpl->environmental_correlations_.end()) {
        double corrected_value = sensor_data.value;
        applyEnvironmentalCorrections(corrected_value, ref_point, corr_it->second);
        result.error = corrected_value - ref_point.value;
    }

    // Determine if within tolerance
    result.within_tolerance = std::abs(result.error) <= result.applied_tolerance;
    result.normalized_error = result.error / result.applied_tolerance;

    // Check accuracy requirements
    if (config_it->second.tolerance.type == ComparisonTolerance::STATISTICAL) {
        // Need multiple samples for statistical comparison
        pImpl->all_results_[sensor_id].push_back(result);

        auto& results = pImpl->all_results_[sensor_id];
        if (results.size() >= static_cast<size_t>(tolerance.min_samples)) {
            // Calculate statistics
            std::vector<double> errors;
            for (const auto& r : results) {
                errors.push_back(r.error);
            }

            result.statistics.sample_count = errors.size();
            result.statistics.mean_error = Impl::calculateMean(errors);
            result.statistics.std_deviation = Impl::calculateStdDev(errors,
                                                                   result.statistics.mean_error);
            result.statistics.rms_error = Impl::calculateRMS(errors);
            result.statistics.max_error = *std::max_element(errors.begin(), errors.end());
            result.statistics.min_error = *std::min_element(errors.begin(), errors.end());

            // Check statistical tolerance
            double confidence_multiplier = 1.96; // 95% confidence
            if (tolerance.confidence_level == 0.99) {
                confidence_multiplier = 2.58; // 99% confidence
            }

            double statistical_bound = confidence_multiplier * result.statistics.std_deviation;
            result.within_tolerance = std::abs(result.statistics.mean_error) <= statistical_bound;
        }
    }

    // Update accumulated results
    pImpl->all_results_[sensor_id].push_back(result);

    return result;
}

std::shared_ptr<ReferenceComparisonEngine::ContinuousComparison>
ReferenceComparisonEngine::createContinuousComparison(
    const std::string& sensor_id,
    const std::string& reference_id) {

    auto comparison = std::make_shared<ContinuousComparison>(this, sensor_id, reference_id);
    pImpl->continuous_comparisons_.push_back(comparison);
    return comparison;
}

ReferenceComparisonEngine::BatchComparisonResult
ReferenceComparisonEngine::performBatchComparison(
    const std::string& sensor_id,
    const std::vector<SensorData>& sensor_data,
    const std::string& reference_id,
    const std::vector<ReferenceDataPoint>& reference_data) {

    BatchComparisonResult batch_result;

    // Time-align the data
    std::vector<SensorData> aligned_sensor = sensor_data;
    std::vector<ReferenceDataPoint> aligned_reference = reference_data;
    performTimeAlignment(aligned_sensor, aligned_reference);

    // Perform individual comparisons
    size_t min_size = std::min(aligned_sensor.size(), aligned_reference.size());
    std::vector<double> errors;
    int violations = 0;

    for (size_t i = 0; i < min_size; ++i) {
        // Create temporary comparison result
        ComparisonResult comp_result = compareWithReference(
            sensor_id, aligned_sensor[i], reference_id);

        batch_result.individual_results.push_back(comp_result);
        errors.push_back(comp_result.error);

        if (!comp_result.within_tolerance) {
            violations++;
        }
    }

    // Calculate overall statistics
    if (!errors.empty()) {
        batch_result.overall_statistics.sample_count = errors.size();
        batch_result.overall_statistics.mean_error = Impl::calculateMean(errors);
        batch_result.overall_statistics.std_deviation =
            Impl::calculateStdDev(errors, batch_result.overall_statistics.mean_error);
        batch_result.overall_statistics.rms_error = Impl::calculateRMS(errors);
        batch_result.overall_statistics.max_error =
            *std::max_element(errors.begin(), errors.end());
        batch_result.overall_statistics.min_error =
            *std::min_element(errors.begin(), errors.end());

        // Calculate compliance percentage
        batch_result.compliance_percentage =
            100.0 * (errors.size() - violations) / errors.size();

        // Performance metrics
        batch_result.performance.availability =
            100.0 * min_size / sensor_data.size();
        batch_result.performance.reliability = batch_result.compliance_percentage;
    }

    // Time series analysis (simplified)
    if (errors.size() > 10) {
        // Check for trend
        double sum_x = 0, sum_y = 0, sum_xy = 0, sum_xx = 0;
        for (size_t i = 0; i < errors.size(); ++i) {
            sum_x += i;
            sum_y += errors[i];
            sum_xy += i * errors[i];
            sum_xx += i * i;
        }
        double n = errors.size();
        double trend_slope = (n * sum_xy - sum_x * sum_y) / (n * sum_xx - sum_x * sum_x);

        batch_result.overall_statistics.error_trend = trend_slope;

        // Simple stationarity check
        double first_half_mean = Impl::calculateMean(
            std::vector<double>(errors.begin(), errors.begin() + errors.size() / 2));
        double second_half_mean = Impl::calculateMean(
            std::vector<double>(errors.begin() + errors.size() / 2, errors.end()));

        batch_result.time_series.is_stationary =
            std::abs(first_half_mean - second_half_mean) <
            0.1 * batch_result.overall_statistics.std_deviation;
    }

    return batch_result;
}

ReferenceComparisonEngine::FusionValidationResult
ReferenceComparisonEngine::validateSensorFusion(
    const std::map<std::string, SensorData>& sensor_data,
    const SensorData& fused_output,
    const std::string& reference_id) {

    FusionValidationResult result;

    // Compare each individual sensor
    for (const auto& [sensor_id, data] : sensor_data) {
        result.sensor_comparisons[sensor_id] =
            compareWithReference(sensor_id, data, reference_id);
    }

    // Compare fused output
    result.fused_comparison =
        compareWithReference("fused_output", fused_output, reference_id);

    // Analyze fusion performance
    result.redundancy.sensors_available = sensor_data.size();

    // Count sensors within tolerance
    for (const auto& [id, comp] : result.sensor_comparisons) {
        if (comp.within_tolerance) {
            result.redundancy.sensors_within_tolerance++;
        }
    }

    // Check if fusion improved accuracy
    double best_individual_error = std::numeric_limits<double>::max();
    for (const auto& [id, comp] : result.sensor_comparisons) {
        if (std::abs(comp.error) < std::abs(best_individual_error)) {
            best_individual_error = comp.error;
            result.redundancy.selected_sensor = id;
        }
    }

    if (std::abs(result.fused_comparison.error) < std::abs(best_individual_error)) {
        result.fusion_performance.improved_accuracy = true;
        result.fusion_performance.accuracy_improvement_factor =
            std::abs(best_individual_error) / std::abs(result.fused_comparison.error);
    }

    // Check voting correctness (simplified - assumes median voting)
    if (result.redundancy.sensors_available >= 3) {
        std::vector<double> sensor_values;
        for (const auto& [id, data] : sensor_data) {
            sensor_values.push_back(data.value);
        }
        std::sort(sensor_values.begin(), sensor_values.end());
        double median = sensor_values[sensor_values.size() / 2];

        // Check if fused output is close to median
        result.redundancy.voting_correct =
            std::abs(fused_output.value - median) <
            0.1 * std::abs(median - result.fused_comparison.reference_value);
    }

    return result;
}

ReferenceComparisonEngine::CalibrationValidation
ReferenceComparisonEngine::validateCalibration(
    const std::string& sensor_id,
    const std::string& reference_id,
    const std::vector<std::pair<double, double>>& calibration_points) {

    CalibrationValidation result;

    if (calibration_points.size() < 2) {
        result.calibration_valid = false;
        result.recommendations.push_back("Insufficient calibration points");
        return result;
    }

    // Build calibration curve
    std::vector<double> errors;
    for (const auto& [input, measured] : calibration_points) {
        // Simulate reference measurement at this input
        double error = measured - input; // Simplified - assumes reference = true value
        result.calibration_curve[input] = error;
        errors.push_back(error);
    }

    // Calculate calibration error statistics
    result.calibration_error = Impl::calculateRMS(errors);

    // Check if calibration is within acceptable bounds
    auto config_it = pImpl->comparison_configs_.find(sensor_id);
    if (config_it != pImpl->comparison_configs_.end()) {
        double tolerance = config_it->second.tolerance.nominal_value;
        result.calibration_valid = result.calibration_error <= tolerance;
    }

    // Analyze drift trend
    if (calibration_points.size() >= 5) {
        // Simple linear regression for drift
        double sum_x = 0, sum_y = 0, sum_xy = 0, sum_xx = 0;
        for (size_t i = 0; i < errors.size(); ++i) {
            sum_x += i;
            sum_y += errors[i];
            sum_xy += i * errors[i];
            sum_xx += i * i;
        }
        double n = errors.size();
        double drift_slope = (n * sum_xy - sum_x * sum_y) / (n * sum_xx - sum_x * sum_x);

        // Convert to drift per day (assuming hourly calibration points)
        result.drift_analysis.drift_rate = drift_slope * 24;

        // Predict next calibration time
        double max_acceptable_error = config_it->second.tolerance.nominal_value;
        double current_error = errors.back();
        double days_until_limit = (max_acceptable_error - current_error) /
                                 result.drift_analysis.drift_rate;

        result.drift_analysis.next_calibration_due =
            std::chrono::system_clock::now() +
            std::chrono::hours(static_cast<int>(days_until_limit * 24));

        result.drift_analysis.requires_immediate_calibration = days_until_limit < 7;
    }

    // Generate recommendations
    if (!result.calibration_valid) {
        result.recommendations.push_back("Sensor requires recalibration");
    }
    if (result.drift_analysis.requires_immediate_calibration) {
        result.recommendations.push_back("High drift rate detected - schedule calibration soon");
    }
    if (result.calibration_error > 0.5 * config_it->second.tolerance.nominal_value) {
        result.recommendations.push_back("Calibration error approaching limits");
    }

    return result;
}

ReferenceComparisonEngine::EnvironmentalCorrelation
ReferenceComparisonEngine::analyzeEnvironmentalEffects(
    const std::string& sensor_id,
    const std::string& reference_id,
    const std::vector<std::tuple<SensorData, ReferenceDataPoint,
                               EnvironmentalConditions>>& data) {

    EnvironmentalCorrelation correlation;

    if (data.size() < 10) {
        return correlation; // Not enough data
    }

    // Extract data vectors
    std::vector<double> errors;
    std::vector<double> temperatures;
    std::vector<double> pressures;

    for (const auto& [sensor, ref, env] : data) {
        errors.push_back(sensor.value - ref.value);
        temperatures.push_back(env.temperature_c);
        pressures.push_back(env.pressure_hpa);
    }

    // Calculate correlations
    correlation.correlations["temperature"] =
        Impl::calculatePearsonCorrelation(temperatures, errors);
    correlation.correlations["pressure"] =
        Impl::calculatePearsonCorrelation(pressures, errors);

    // Temperature effect analysis
    if (std::abs(correlation.correlations["temperature"]) > 0.5) {
        // Linear regression for temperature coefficient
        double sum_t = 0, sum_e = 0, sum_te = 0, sum_tt = 0;
        for (size_t i = 0; i < temperatures.size(); ++i) {
            double t_centered = temperatures[i] - 20.0; // Center at 20°C
            sum_t += t_centered;
            sum_e += errors[i];
            sum_te += t_centered * errors[i];
            sum_tt += t_centered * t_centered;
        }
        double n = temperatures.size();
        correlation.temperature.coefficient =
            (n * sum_te - sum_t * sum_e) / (n * sum_tt - sum_t * sum_t);
        correlation.temperature.is_significant = true;
    }

    // Similar analysis for pressure
    if (std::abs(correlation.correlations["pressure"]) > 0.5) {
        double sum_p = 0, sum_e = 0, sum_pe = 0, sum_pp = 0;
        for (size_t i = 0; i < pressures.size(); ++i) {
            double p_centered = pressures[i] - 101325.0; // Center at standard pressure
            sum_p += p_centered;
            sum_e += errors[i];
            sum_pe += p_centered * errors[i];
            sum_pp += p_centered * p_centered;
        }
        double n = pressures.size();
        correlation.pressure.coefficient =
            (n * sum_pe - sum_p * sum_e) / (n * sum_pp - sum_p * sum_p);
        correlation.pressure.is_significant = true;
    }

    // Store for future use
    pImpl->environmental_correlations_[sensor_id] = correlation;

    return correlation;
}

void ReferenceComparisonEngine::generateAccuracyValidationReport(
    const std::string& filename) {

    std::ofstream report(filename);
    report << "Sensor Accuracy Validation Report\n";
    auto now = std::chrono::system_clock::now();
    auto now_time = std::chrono::system_clock::to_time_t(now);
    report << "Generated: " << std::ctime(&now_time) << "\n";

    report << std::fixed << std::setprecision(4);

    for (const auto& [sensor_id, results] : pImpl->all_results_) {
        if (results.empty()) continue;

        report << "Sensor: " << sensor_id << "\n";
        report << "Samples: " << results.size() << "\n";

        // Calculate statistics
        std::vector<double> errors;
        int violations = 0;
        for (const auto& r : results) {
            errors.push_back(r.error);
            if (!r.within_tolerance) violations++;
        }

        double mean = Impl::calculateMean(errors);
        double stddev = Impl::calculateStdDev(errors, mean);
        double rms = Impl::calculateRMS(errors);

        report << "Mean Error: " << mean << "\n";
        report << "Std Dev: " << stddev << "\n";
        report << "RMS Error: " << rms << "\n";
        report << "Max Error: " << *std::max_element(errors.begin(), errors.end()) << "\n";
        report << "Min Error: " << *std::min_element(errors.begin(), errors.end()) << "\n";
        report << "Compliance Rate: " << 100.0 * (results.size() - violations) / results.size() << "%\n\n";
    }
}

ReferenceComparisonEngine::DO178CEvidence
ReferenceComparisonEngine::collectDO178CEvidence(
    const std::vector<std::string>& sensor_ids,
    const std::vector<std::string>& requirement_ids) {

    DO178CEvidence evidence;

    for (const auto& sensor_id : sensor_ids) {
        auto results_it = pImpl->all_results_.find(sensor_id);
        if (results_it == pImpl->all_results_.end()) continue;

        for (const auto& req_id : requirement_ids) {
            DO178CEvidence::TestEvidence test_ev;
            test_ev.test_id = sensor_id + "_" + req_id;
            test_ev.requirement_id = req_id;

            // Find relevant test results
            bool found_test = false;
            for (const auto& result : results_it->second) {
                if (result.requirement_id == req_id) {
                    test_ev.result = result;
                    test_ev.passed = result.within_tolerance && result.meets_accuracy_requirement;
                    found_test = true;
                    break;
                }
            }

            if (found_test) {
                evidence.test_results.push_back(test_ev);
                if (test_ev.passed) {
                    evidence.coverage.passed_requirements++;
                }
            } else {
                evidence.coverage.untested_requirements.push_back(req_id);
            }
        }
    }

    // Calculate coverage metrics
    evidence.coverage.total_requirements = requirement_ids.size() * sensor_ids.size();
    evidence.coverage.tested_requirements = evidence.test_results.size();

    if (evidence.coverage.tested_requirements > 0) {
        evidence.overall_pass_rate =
            100.0 * evidence.coverage.passed_requirements / evidence.coverage.tested_requirements;
    }

    evidence.ready_for_certification =
        evidence.coverage.tested_requirements == evidence.coverage.total_requirements &&
        evidence.overall_pass_rate >= 95.0;

    return evidence;
}

double ReferenceComparisonEngine::calculateDynamicTolerance(
    const ReferenceDataPoint& reference,
    const SensorData& sensor,
    const ComparisonTolerance& base_tolerance) {

    double tolerance = base_tolerance.nominal_value;

    // Apply type-specific calculation
    switch (base_tolerance.type) {
        case ComparisonTolerance::ABSOLUTE:
            // Fixed tolerance
            break;

        case ComparisonTolerance::PERCENTAGE:
            // Percentage of reference value
            tolerance = std::abs(reference.value) * base_tolerance.nominal_value / 100.0;
            break;

        case ComparisonTolerance::STATISTICAL:
            // Based on measurement uncertainty
            tolerance = base_tolerance.nominal_value * reference.uncertainty;
            break;

        case ComparisonTolerance::DYNAMIC:
            // Use custom calculator if provided
            if (base_tolerance.dynamic_calculator) {
                tolerance = base_tolerance.dynamic_calculator(reference, sensor);
            }
            break;
    }

    // Apply condition-based adjustments
    for (const auto& adjustment : base_tolerance.adjustments) {
        if (adjustment.condition_check(reference)) {
            tolerance *= adjustment.tolerance_multiplier;
        }
    }

    return tolerance;
}

void ReferenceComparisonEngine::applyEnvironmentalCorrections(
    double& sensor_value,
    const ReferenceDataPoint& reference,
    const EnvironmentalCorrelation& correlation) {

    // Apply temperature correction
    if (correlation.temperature.is_significant) {
        double temp_delta = reference.metadata.temperature -
                           correlation.temperature.reference_temperature;
        sensor_value -= correlation.temperature.coefficient * temp_delta;
    }

    // Apply pressure correction
    if (correlation.pressure.is_significant) {
        double pressure_delta = reference.metadata.pressure -
                               correlation.pressure.reference_pressure;
        sensor_value -= correlation.pressure.coefficient * pressure_delta;
    }
}

void ReferenceComparisonEngine::performTimeAlignment(
    std::vector<SensorData>& sensor_data,
    std::vector<ReferenceDataPoint>& reference_data) {

    // Simple nearest-neighbor time alignment
    // In production, use more sophisticated interpolation

    std::vector<SensorData> aligned_sensor;
    std::vector<ReferenceDataPoint> aligned_reference;

    size_t ref_idx = 0;
    for (const auto& sensor : sensor_data) {
        // Convert timestamps to milliseconds since epoch for comparison
        auto sensor_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            sensor.timestamp.time_since_epoch()).count();

        // Find closest reference point
        while (ref_idx < reference_data.size() - 1) {
            auto ref_current_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                reference_data[ref_idx].timestamp.time_since_epoch()).count();
            auto ref_next_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                reference_data[ref_idx + 1].timestamp.time_since_epoch()).count();

            auto current_diff = std::abs(ref_current_ms - sensor_ms);
            auto next_diff = std::abs(ref_next_ms - sensor_ms);

            if (next_diff < current_diff) {
                ref_idx++;
            } else {
                break;
            }
        }

        if (ref_idx < reference_data.size()) {
            aligned_sensor.push_back(sensor);
            aligned_reference.push_back(reference_data[ref_idx]);
        }
    }

    sensor_data = aligned_sensor;
    reference_data = aligned_reference;
}

//=============================================================================
// ContinuousComparison Implementation
//=============================================================================

ReferenceComparisonEngine::ContinuousComparison::ContinuousComparison(
    ReferenceComparisonEngine* engine,
    const std::string& sensor_id,
    const std::string& reference_id)
    : engine_(engine), sensor_id_(sensor_id), reference_id_(reference_id) {}

void ReferenceComparisonEngine::ContinuousComparison::start(
    std::chrono::milliseconds sampling_interval) {

    if (running_.exchange(true)) {
        return; // Already running
    }

    comparison_thread_ = std::thread([this, sampling_interval]() {
        while (running_.load()) {
            // Get current sensor data (placeholder - would interface with real system)
            SensorData sensor_data;
            sensor_data.timestamp = std::chrono::steady_clock::now();
            // sensor_data.value = getCurrentSensorValue(sensor_id_);

            // Perform comparison
            ComparisonResult result = engine_->compareWithReference(
                sensor_id_, sensor_data, reference_id_);

            // Update results
            {
                std::lock_guard<std::mutex> lock(results_mutex_);
                latest_result_ = result;
                all_results_.push_back(result);
            }

            // Check for tolerance exceeded
            if (!result.within_tolerance && tolerance_callback_) {
                tolerance_callback_(result);
            }

            // Check for trend anomaly
            if (all_results_.size() >= 10) {
                // Simple trend detection
                double recent_mean = 0.0;
                int count = 0;
                auto it = all_results_.rbegin();
                for (int i = 0; i < 10 && it != all_results_.rend(); ++i, ++it) {
                    recent_mean += it->error;
                    count++;
                }
                recent_mean /= count;

                if (std::abs(recent_mean) > 2 * result.applied_tolerance && trend_callback_) {
                    trend_callback_(recent_mean);
                }
            }

            std::this_thread::sleep_for(sampling_interval);
        }
    });
}

void ReferenceComparisonEngine::ContinuousComparison::stop() {
    running_ = false;
    if (comparison_thread_.joinable()) {
        comparison_thread_.join();
    }
}

ComparisonResult ReferenceComparisonEngine::ContinuousComparison::getLatestResult() const {
    std::lock_guard<std::mutex> lock(results_mutex_);
    return latest_result_;
}

ComparisonResult::Statistics
ReferenceComparisonEngine::ContinuousComparison::getAccumulatedStatistics() const {
    std::lock_guard<std::mutex> lock(results_mutex_);

    ComparisonResult::Statistics stats;
    if (all_results_.empty()) return stats;

    std::vector<double> errors;
    for (const auto& result : all_results_) {
        errors.push_back(result.error);
    }

    stats.sample_count = errors.size();
    stats.mean_error = Impl::calculateMean(errors);
    stats.std_deviation = Impl::calculateStdDev(errors, stats.mean_error);
    stats.rms_error = Impl::calculateRMS(errors);
    stats.max_error = *std::max_element(errors.begin(), errors.end());
    stats.min_error = *std::min_element(errors.begin(), errors.end());

    return stats;
}

void ReferenceComparisonEngine::ContinuousComparison::exportResults(
    const std::string& filename) const {

    std::lock_guard<std::mutex> lock(results_mutex_);

    std::ofstream file(filename);
    file << "Timestamp,SensorValue,ReferenceValue,Error,WithinTolerance\n";

    for (const auto& result : all_results_) {
        auto time_t_val = std::chrono::system_clock::to_time_t(result.comparison_time);
        file << time_t_val << ","
             << result.sensor_value << ","
             << result.reference_value << ","
             << result.error << ","
             << (result.within_tolerance ? "Yes" : "No") << "\n";
    }
}

//=============================================================================
// ReferenceConfigurationFactory Implementation
//=============================================================================

ComparisonTolerance ReferenceConfigurationFactory::createAirspeedTolerance() {
    ComparisonTolerance tolerance;
    tolerance.type = ComparisonTolerance::ABSOLUTE;
    tolerance.nominal_value = 3.0;      // ±3 knots
    tolerance.degraded_value = 5.0;     // ±5 knots in turbulence

    // Add condition adjustments
    ComparisonTolerance::ConditionAdjustment turbulence_adj;
    turbulence_adj.condition_name = "turbulence";
    turbulence_adj.condition_check = [](const ReferenceDataPoint& ref) {
        // Check for turbulence conditions (simplified)
        return ref.metadata.signal_to_noise_ratio < 10.0;
    };
    turbulence_adj.tolerance_multiplier = 1.67; // Use degraded tolerance

    tolerance.adjustments.push_back(turbulence_adj);

    return tolerance;
}

ComparisonTolerance ReferenceConfigurationFactory::createAltitudeTolerance() {
    ComparisonTolerance tolerance;
    tolerance.type = ComparisonTolerance::DYNAMIC;

    // Dynamic tolerance based on altitude
    tolerance.dynamic_calculator = [](const ReferenceDataPoint& ref, const SensorData& sensor) {
        double altitude = ref.value;
        if (altitude < 10000) {
            return 50.0;  // ±50 ft below 10,000 ft
        } else if (altitude < 20000) {
            return 75.0;  // ±75 ft between 10,000-20,000 ft
        } else {
            return 100.0; // ±100 ft above 20,000 ft
        }
    };

    return tolerance;
}

std::map<std::string, ComparisonTolerance>
ReferenceConfigurationFactory::createDO178CTolerances() {
    std::map<std::string, ComparisonTolerance> tolerances;

    tolerances["airspeed"] = createAirspeedTolerance();
    tolerances["altitude"] = createAltitudeTolerance();
    tolerances["attitude"] = createAttitudeTolerance();
    tolerances["position"] = createPositionTolerance();
    tolerances["angular_rate"] = createAngularRateTolerance();

    return tolerances;
}

//=============================================================================
// ReferenceDataPlayback Implementation
//=============================================================================

ReferenceDataPlayback::ReferenceDataPlayback(const std::string& data_file) {
    // Set default specs
    specs_.type = ReferenceInstrumentType::HIL_TRUTH_DATA;
    specs_.accuracy = 0.1;
    specs_.resolution = 0.01;
    specs_.update_rate = 50.0;
    specs_.model = "Playback";
    specs_.serial_number = "N/A";

    playback_start_ = std::chrono::steady_clock::now();
}

ReferenceDataPoint ReferenceDataPlayback::getCurrentMeasurement() {
    if (loaded_data_.empty()) {
        ReferenceDataPoint invalid_point;
        invalid_point.is_valid = false;
        return invalid_point;
    }

    // Calculate elapsed playback time
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - playback_start_).count() * playback_speed_;

    // Find appropriate data point
    size_t target_index = 0;
    if (loaded_data_.size() > 1) {
        auto first_time = loaded_data_.front().timestamp;
        auto last_time = loaded_data_.back().timestamp;
        auto total_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            last_time - first_time).count();

        if (looping_ && elapsed > total_duration) {
            elapsed = std::fmod(elapsed, total_duration);
        }

        // Binary search for closest timestamp
        // (Simplified - linear search for now)
        for (size_t i = 0; i < loaded_data_.size(); ++i) {
            auto point_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                loaded_data_[i].timestamp - first_time).count();
            if (point_elapsed >= elapsed) {
                target_index = i;
                break;
            }
        }
    }

    current_index_ = target_index;
    return loaded_data_[current_index_];
}

std::vector<ReferenceDataPoint> ReferenceDataPlayback::getHistoricalData(
    std::chrono::system_clock::time_point start_time,
    std::chrono::system_clock::time_point end_time) {

    std::vector<ReferenceDataPoint> historical;

    for (const auto& point : loaded_data_) {
        if (point.timestamp >= start_time && point.timestamp <= end_time) {
            historical.push_back(point);
        }
    }

    return historical;
}

void ReferenceDataPlayback::loadFromCSV(const std::string& filename) {
    std::ifstream file(filename);
    std::string line;

    // Skip header
    std::getline(file, line);

    while (std::getline(file, line)) {
        std::stringstream ss(line);
        std::string timestamp_str, value_str, uncertainty_str;

        std::getline(ss, timestamp_str, ',');
        std::getline(ss, value_str, ',');
        std::getline(ss, uncertainty_str, ',');

        ReferenceDataPoint point;
        // Parse timestamp (simplified - assumes epoch milliseconds)
        auto epoch_ms = std::stoll(timestamp_str);
        point.timestamp = std::chrono::system_clock::time_point(
            std::chrono::milliseconds(epoch_ms));
        point.value = std::stod(value_str);
        point.uncertainty = std::stod(uncertainty_str);
        point.is_valid = true;

        // Set default metadata
        point.metadata.instrument_type = specs_.type;
        point.metadata.instrument_id = "playback";
        point.metadata.within_calibration = true;

        loaded_data_.push_back(point);
    }
}

} // namespace validation
} // namespace sensors
} // namespace ap