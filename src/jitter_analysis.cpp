#include "jitter_analysis.h"
#include "logger.h"
#include "error_management.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>

namespace ap {

namespace {
    std::string getCurrentTimeString() {
        auto now = std::chrono::system_clock::now();
        auto time_t_now = std::chrono::system_clock::to_time_t(now);
        std::tm tm = *std::localtime(&time_t_now);

        char buffer[32];
        std::strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &tm);

        return std::string(buffer);
    }

    std::string certificateDALToString(DesignAssuranceLevel dal) {
        switch (dal) {
            case DesignAssuranceLevel::DAL_A: return "DAL A";
            case DesignAssuranceLevel::DAL_B: return "DAL B";
            case DesignAssuranceLevel::DAL_C: return "DAL C";
            case DesignAssuranceLevel::DAL_D: return "DAL D";
            case DesignAssuranceLevel::DAL_E: return "DAL E";
            default: return "Unknown";
        }
    }
}

// FFT implementation - This is a simple radix-2 FFT implementation.
// In a real implementation, consider using an optimized library like FFTW.
namespace {
    void fft_recursive(std::vector<std::complex<double>>& x, bool inverse = false) {
        const size_t N = x.size();
        if (N <= 1) return;
        
        // Split into even and odd elements
        std::vector<std::complex<double>> even(N/2), odd(N/2);
        for (size_t i = 0; i < N/2; i++) {
            even[i] = x[i*2];
            odd[i] = x[i*2+1];
        }
        
        // Recursive FFT
        fft_recursive(even, inverse);
        fft_recursive(odd, inverse);
        
        // Combine
        for (size_t k = 0; k < N/2; k++) {
            double angle = (inverse ? 2 : -2) * M_PI * k / N;
            std::complex<double> t = std::polar(1.0, angle) * odd[k];
            x[k] = even[k] + t;
            x[k + N/2] = even[k] - t;
        }
        
        // Scale if inverse
        if (inverse) {
            for (auto& val : x) {
                val /= 2.0;
            }
        }
    }
}

JitterAnalysis& JitterAnalysis::getInstance() {
    static JitterAnalysis instance;
    return instance;
}

JitterAnalysis::JitterAnalysis() 
    : fft_window_size_(1024),
      fft_overlap_(0.5),
      fft_window_type_("hann"),
      perf_tools_(PerformanceMeasurementTools::getInstance())
{
    // Default initialization
    config_.threshold_ns = 500.0;  // 500 ns jitter threshold
    config_.critical_threshold_ns = 1000.0;  // 1 μs critical threshold
    config_.buffer_size = 1000;  // Store 1000 samples
    config_.enable_frequency_analysis = true;
    config_.enable_source_detection = true;
    config_.enable_impact_assessment = true;
    config_.nominal_period_ns = 20000000.0;  // 20 ms default period
    config_.max_acceptable_jitter_ratio = 0.05;  // 5% of period
    
    AP_LOG_INFO(Subsystem::RTOS, "Jitter Analysis module initialized");
}

bool JitterAnalysis::initialize(const JitterAnalysisConfig& config) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    config_ = config;
    
    AP_LOG_INFO(Subsystem::RTOS, "Jitter Analysis configured with threshold: " + 
                std::to_string(config_.threshold_ns) + " ns, buffer size: " + 
                std::to_string(config_.buffer_size));
    
    return true;
}

bool JitterAnalysis::registerControlLoop(const std::string& name, 
                                       double nominal_period_ns,
                                       double jitter_threshold_ns,
                                       DesignAssuranceLevel dal) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    ControlLoopConfig config;
    config.name = name;
    config.nominal_period_ns = nominal_period_ns;
    config.jitter_threshold_ns = jitter_threshold_ns;
    config.critical_threshold_ns = jitter_threshold_ns * 2.0;  // Default critical is twice the warning threshold
    config.dal = dal;
    config.compensation_method = JitterCompensationMethod::NONE;
    config.cycle_count = 0;
    config.accumulated_jitter_ns = 0.0;
    
    LoopData data;
    data.config = config;
    loop_data_[name] = std::move(data);
    
    AP_LOG_INFO(Subsystem::RTOS, "Registered control loop for jitter analysis: " + name + 
                ", period: " + std::to_string(nominal_period_ns / 1000000.0) + " ms, " +
                "threshold: " + std::to_string(jitter_threshold_ns / 1000.0) + " μs, " +
                "DAL: " + certificateDALToString(dal));
    
    return true;
}

double JitterAnalysis::recordCycleStart(const std::string& loop_name,
                                       const std::chrono::high_resolution_clock::time_point& timestamp) {
    return recordCycleStart(loop_name,
                            std::chrono::high_resolution_clock::time_point{},
                            timestamp);
}

double JitterAnalysis::recordCycleStart(
    const std::string& loop_name,
    const std::chrono::high_resolution_clock::time_point& scheduled_timestamp,
    const std::chrono::high_resolution_clock::time_point& timestamp) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    auto it = loop_data_.find(loop_name);
    if (it == loop_data_.end()) {
        AP_LOG_WARNING(Subsystem::RTOS, "Control loop not registered: " + loop_name);
        return 0.0;
    }
    
    LoopData& data = it->second;
    ControlLoopConfig& config = data.config;
    
    // First cycle
    if (config.cycle_count == 0) {
        config.last_cycle_time = timestamp;
        config.expected_next_cycle_time = timestamp + std::chrono::nanoseconds(static_cast<long>(config.nominal_period_ns));
        config.cycle_count++;
        return 0.0;
    }
    
    // Calculate time since last cycle
    auto time_since_last_cycle = std::chrono::duration_cast<std::chrono::nanoseconds>(
        timestamp - config.last_cycle_time).count();
    
    const bool scheduled_timestamp_available =
        scheduled_timestamp != std::chrono::high_resolution_clock::time_point{};

    double absolute_jitter_ns = 0.0;
    if (scheduled_timestamp_available) {
        absolute_jitter_ns = std::abs(
            std::chrono::duration<double, std::nano>(timestamp - scheduled_timestamp).count());
    } else {
        absolute_jitter_ns = std::abs(time_since_last_cycle - config.nominal_period_ns);
    }
    
    // Calculate relative jitter (variation between consecutive cycles)
    auto expected_cycle_time = std::chrono::duration_cast<std::chrono::nanoseconds>(
        config.expected_next_cycle_time - config.last_cycle_time).count();
    double relative_jitter_ns = std::abs(time_since_last_cycle - expected_cycle_time);
    
    // Calculate accumulated jitter
    config.accumulated_jitter_ns += (time_since_last_cycle - config.nominal_period_ns);
    double accumulated_jitter_ns = config.accumulated_jitter_ns;
    
    // Determine likely source based on jitter magnitude
    JitterSource likely_source = JitterSource::UNKNOWN;
    if (absolute_jitter_ns > 10000.0) {  // > 10 μs
        likely_source = JitterSource::IO_WAIT;
    } else if (absolute_jitter_ns > 5000.0) {  // > 5 μs
        likely_source = JitterSource::CPU_CONTENTION;
    } else if (absolute_jitter_ns > 1000.0) {  // > 1 μs
        likely_source = JitterSource::INTERRUPT;
    } else if (absolute_jitter_ns > 500.0) {  // > 500 ns
        likely_source = JitterSource::CACHE;
    } else if (absolute_jitter_ns > 100.0) {  // > 100 ns
        likely_source = JitterSource::DMA;
    } else {
        likely_source = JitterSource::SCHEDULER;
    }
    
    // Create jitter measurement
    JitterMeasurement measurement;
    measurement.timestamp = timestamp;
    measurement.absolute_jitter_ns = absolute_jitter_ns;
    measurement.relative_jitter_ns = relative_jitter_ns;
    measurement.accumulated_jitter_ns = accumulated_jitter_ns;
    measurement.likely_source = likely_source;
    measurement.exceeds_threshold = absolute_jitter_ns > config.jitter_threshold_ns;
    
    // Store measurement
    data.measurements.push_back(measurement);
    
    // Limit buffer size
    if (data.measurements.size() > config_.buffer_size) {
        data.measurements.erase(data.measurements.begin());
    }
    
    // Check threshold
    if (measurement.exceeds_threshold) {
        if (absolute_jitter_ns > config.critical_threshold_ns) {
            AP_LOG_ERROR(Subsystem::RTOS, "Critical jitter detected in " + loop_name + 
                        ": " + std::to_string(absolute_jitter_ns / 1000.0) + " μs " +
                        "(threshold: " + std::to_string(config.critical_threshold_ns / 1000.0) + " μs)");
        } else {
            AP_LOG_WARNING(Subsystem::RTOS, "Jitter threshold exceeded in " + loop_name + 
                          ": " + std::to_string(absolute_jitter_ns / 1000.0) + " μs " +
                          "(threshold: " + std::to_string(config.jitter_threshold_ns / 1000.0) + " μs)");
        }
        
        // Call callback if registered
        if (jitter_alert_callback_) {
            jitter_alert_callback_(loop_name, absolute_jitter_ns);
        }
    }
    
    // Update timing for next cycle
    config.last_cycle_time = timestamp;
    config.expected_next_cycle_time = timestamp + std::chrono::nanoseconds(static_cast<long>(config.nominal_period_ns));
    config.cycle_count++;
    
    return absolute_jitter_ns;
}

void JitterAnalysis::recordExecutionDuration(const std::string& loop_name, double duration_ns) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    auto it = loop_data_.find(loop_name);
    if (it == loop_data_.end()) {
        AP_LOG_WARNING(Subsystem::RTOS, "Control loop not registered for execution tracking: " + loop_name);
        return;
    }
    
    LoopData& data = it->second;
    
    // Store execution duration
    data.execution_durations.push_back(duration_ns);
    
    // Limit buffer size
    if (data.execution_durations.size() > config_.buffer_size) {
        data.execution_durations.erase(data.execution_durations.begin());
    }
}

JitterStats JitterAnalysis::getJitterStats(const std::string& loop_name, 
                                         JitterType jitter_type) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    auto it = loop_data_.find(loop_name);
    if (it == loop_data_.end()) {
        AP_LOG_WARNING(Subsystem::RTOS, "Control loop not found for stats: " + loop_name);
        return JitterStats{};
    }
    
    const LoopData& data = it->second;
    
    // Calculate statistics based on jitter type
    return calculateStatistics(data.measurements, jitter_type);
}

JitterStats JitterAnalysis::calculateStatistics(const std::vector<JitterMeasurement>& measurements,
                                              JitterType jitter_type) const {
    JitterStats stats{};
    
    if (measurements.empty()) {
        return stats;
    }
    
    // Extract the appropriate jitter values based on type
    std::vector<double> jitter_values;
    for (const auto& m : measurements) {
        switch (jitter_type) {
            case JitterType::ABSOLUTE:
                jitter_values.push_back(m.absolute_jitter_ns);
                break;
            case JitterType::RELATIVE:
                jitter_values.push_back(m.relative_jitter_ns);
                break;
            case JitterType::ACCUMULATED:
                jitter_values.push_back(m.accumulated_jitter_ns);
                break;
        }
    }
    
    // Sort values for percentile calculations
    std::vector<double> sorted_values = jitter_values;
    std::sort(sorted_values.begin(), sorted_values.end());
    
    // Calculate basic statistics
    stats.min_jitter_ns = sorted_values.front();
    stats.max_jitter_ns = sorted_values.back();
    stats.avg_jitter_ns = std::accumulate(jitter_values.begin(), jitter_values.end(), 0.0) / jitter_values.size();
    stats.total_samples = jitter_values.size();
    stats.peak_to_peak_ns = stats.max_jitter_ns - stats.min_jitter_ns;
    
    // Calculate median (50th percentile)
    size_t middle = sorted_values.size() / 2;
    if (sorted_values.size() % 2 == 0) {
        stats.median_jitter_ns = (sorted_values[middle-1] + sorted_values[middle]) / 2.0;
    } else {
        stats.median_jitter_ns = sorted_values[middle];
    }
    
    // Calculate standard deviation
    double variance = 0.0;
    for (const auto& value : jitter_values) {
        variance += std::pow(value - stats.avg_jitter_ns, 2);
    }
    variance /= jitter_values.size();
    stats.std_deviation_ns = std::sqrt(variance);
    
    // Calculate RMS jitter
    double sum_squares = 0.0;
    for (const auto& value : jitter_values) {
        sum_squares += value * value;
    }
    stats.rms_jitter_ns = std::sqrt(sum_squares / jitter_values.size());
    
    // Calculate percentiles
    size_t p95_index = static_cast<size_t>(0.95 * sorted_values.size());
    size_t p99_index = static_cast<size_t>(0.99 * sorted_values.size());
    
    if (p95_index >= sorted_values.size()) p95_index = sorted_values.size() - 1;
    if (p99_index >= sorted_values.size()) p99_index = sorted_values.size() - 1;
    
    stats.p95_jitter_ns = sorted_values[p95_index];
    stats.p99_jitter_ns = sorted_values[p99_index];
    
    // Count threshold violations
    stats.threshold_violations = 0;
    for (const auto& m : measurements) {
        if (m.exceeds_threshold) {
            stats.threshold_violations++;
        }
    }
    
    // Calculate jitter ratio if this is absolute jitter
    if (jitter_type == JitterType::ABSOLUTE) {
        // Find the loop configuration to get the nominal period
        for (const auto& loop_pair : loop_data_) {
            const auto& data = loop_pair.second;
            if (&data.measurements == &measurements) {
                stats.jitter_ratio = stats.max_jitter_ns / data.config.nominal_period_ns;
                break;
            }
        }
    }
    
    return stats;
}

FrequencyDomainAnalysis JitterAnalysis::performFrequencyAnalysis(const std::string& loop_name) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    FrequencyDomainAnalysis result;
    
    auto it = loop_data_.find(loop_name);
    if (it == loop_data_.end() || it->second.measurements.empty()) {
        AP_LOG_WARNING(Subsystem::RTOS, "Control loop not found or has no data for frequency analysis: " + loop_name);
        return result;
    }
    
    const LoopData& data = it->second;
    
    // Extract jitter values and timestamps
    std::vector<double> jitter_values;
    std::vector<std::chrono::high_resolution_clock::time_point> timestamps;
    
    for (const auto& m : data.measurements) {
        jitter_values.push_back(m.absolute_jitter_ns);
        timestamps.push_back(m.timestamp);
    }
    
    // We need at least fft_window_size_ samples for FFT
    if (jitter_values.size() < fft_window_size_) {
        AP_LOG_WARNING(Subsystem::RTOS, "Not enough samples for FFT in " + loop_name + 
                      ": " + std::to_string(jitter_values.size()) + " (need " + 
                      std::to_string(fft_window_size_) + ")");
        return result;
    }
    
    // Apply window function
    std::vector<double> windowed_data = applyWindow(jitter_values, fft_window_type_);
    
    // Prepare data for FFT (pad to power of 2)
    size_t fft_size = 1;
    while (fft_size < windowed_data.size()) {
        fft_size *= 2;
    }
    
    std::vector<std::complex<double>> fft_input(fft_size, std::complex<double>(0.0, 0.0));
    for (size_t i = 0; i < windowed_data.size(); i++) {
        fft_input[i] = std::complex<double>(windowed_data[i], 0.0);
    }
    
    // Perform FFT
    std::vector<std::complex<double>> fft_output = performFFT(windowed_data);
    
    // Calculate time between samples to determine frequency bins
    double total_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        timestamps.back() - timestamps.front()).count();
    double avg_sample_time_ns = total_time_ns / static_cast<double>(timestamps.size() - 1);
    double sample_rate_hz = 1.0e9 / avg_sample_time_ns;
    
    // Compute frequencies and power spectrum
    result.frequencies.resize(fft_size / 2);
    result.power_spectrum.resize(fft_size / 2);
    
    for (size_t i = 0; i < fft_size / 2; i++) {
        result.frequencies[i] = i * sample_rate_hz / fft_size;
        double magnitude = std::abs(fft_output[i]);
        result.power_spectrum[i] = magnitude * magnitude;
    }
    
    // Detect spectral peaks
    result.spectral_peaks = detectSpectralPeaks(result.power_spectrum, result.frequencies);
    
    // Find dominant frequencies (top 5)
    std::vector<std::pair<double, size_t>> magnitude_indices;
    for (size_t i = 1; i < result.power_spectrum.size(); i++) { // Skip DC component
        magnitude_indices.push_back(std::make_pair(result.power_spectrum[i], i));
    }
    
    // Sort by magnitude (descending)
    std::sort(magnitude_indices.begin(), magnitude_indices.end(), 
              [](const auto& a, const auto& b) { return a.first > b.first; });
    
    // Get top 5 (or fewer if not enough data)
    size_t top_count = std::min(size_t(5), magnitude_indices.size());
    for (size_t i = 0; i < top_count; i++) {
        size_t idx = magnitude_indices[i].second;
        result.dominant_frequencies.push_back(
            std::make_pair(result.frequencies[idx], std::sqrt(result.power_spectrum[idx])));
    }
    
    return result;
}

std::vector<std::complex<double>> JitterAnalysis::performFFT(const std::vector<double>& data) const {
    // Prepare data for FFT (pad to power of 2)
    size_t fft_size = 1;
    while (fft_size < data.size()) {
        fft_size *= 2;
    }
    
    std::vector<std::complex<double>> fft_data(fft_size, std::complex<double>(0.0, 0.0));
    for (size_t i = 0; i < data.size(); i++) {
        fft_data[i] = std::complex<double>(data[i], 0.0);
    }
    
    // Perform FFT
    fft_recursive(fft_data);
    
    return fft_data;
}

std::vector<double> JitterAnalysis::applyWindow(const std::vector<double>& data,
                                              const std::string& window_type) const {
    std::vector<double> result(data.size());
    
    if (window_type == "hann") {
        for (size_t i = 0; i < data.size(); i++) {
            double w = 0.5 * (1.0 - std::cos(2.0 * M_PI * i / (data.size() - 1)));
            result[i] = data[i] * w;
        }
    } else if (window_type == "hamming") {
        for (size_t i = 0; i < data.size(); i++) {
            double w = 0.54 - 0.46 * std::cos(2.0 * M_PI * i / (data.size() - 1));
            result[i] = data[i] * w;
        }
    } else if (window_type == "blackman") {
        for (size_t i = 0; i < data.size(); i++) {
            double w = 0.42 - 0.5 * std::cos(2.0 * M_PI * i / (data.size() - 1)) + 
                       0.08 * std::cos(4.0 * M_PI * i / (data.size() - 1));
            result[i] = data[i] * w;
        }
    } else {
        // No window (rectangular)
        result = data;
    }
    
    return result;
}

std::vector<std::pair<double, double>> JitterAnalysis::detectSpectralPeaks(
    const std::vector<double>& spectrum,
    const std::vector<double>& frequencies) const {
    
    std::vector<std::pair<double, double>> peaks;
    
    if (spectrum.size() < 3) {
        return peaks;
    }
    
    // Threshold for peak detection (10% of max value)
    double max_value = *std::max_element(spectrum.begin(), spectrum.end());
    double threshold = max_value * 0.1;
    
    // Find local maxima
    for (size_t i = 1; i < spectrum.size() - 1; i++) {
        if (spectrum[i] > threshold && 
            spectrum[i] > spectrum[i-1] && 
            spectrum[i] > spectrum[i+1]) {
            peaks.push_back(std::make_pair(frequencies[i], std::sqrt(spectrum[i])));
        }
    }
    
    // Sort by magnitude (descending)
    std::sort(peaks.begin(), peaks.end(), 
              [](const auto& a, const auto& b) { return a.second > b.second; });
    
    return peaks;
}

JitterImpactAssessment JitterAnalysis::assessJitterImpact(const std::string& loop_name) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    JitterImpactAssessment assessment;
    assessment.is_acceptable = true;
    
    auto it = loop_data_.find(loop_name);
    if (it == loop_data_.end()) {
        AP_LOG_WARNING(Subsystem::RTOS, "Control loop not found for impact assessment: " + loop_name);
        return assessment;
    }
    
    const LoopData& data = it->second;
    const ControlLoopConfig& config = data.config;
    
    // Get absolute jitter statistics
    JitterStats stats = calculateStatistics(data.measurements, JitterType::ABSOLUTE);
    
    // Calculate stability margin reduction based on jitter-to-period ratio
    // This is a simplified model. In a real system, you would use control theory
    // to accurately model the impact of jitter on stability margins.
    double jitter_ratio = stats.max_jitter_ns / config.nominal_period_ns;
    
    assessment.stability_margin_reduction = jitter_ratio * 100.0; // percentage
    assessment.phase_margin_reduction = jitter_ratio * 45.0; // degrees (simplified model)
    
    // Estimate tracking error increase (simplified model)
    assessment.tracking_error_increase = stats.rms_jitter_ns / config.nominal_period_ns * 100.0; // percentage
    
    // Worst-case impact
    assessment.worst_case_impact = std::max(assessment.stability_margin_reduction,
                                         assessment.tracking_error_increase);
    
    // Determine if jitter is acceptable
    assessment.is_acceptable = jitter_ratio < config_.max_acceptable_jitter_ratio;
    
    // Generate recommendation
    std::stringstream ss;
    if (assessment.is_acceptable) {
        ss << "Jitter levels are acceptable for " << loop_name << ". ";
        ss << "Max jitter: " << stats.max_jitter_ns / 1000.0 << " μs, ";
        ss << "Jitter ratio: " << jitter_ratio * 100.0 << "%.";
    } else {
        ss << "Jitter levels exceed acceptable thresholds for " << loop_name << ". ";
        ss << "Max jitter: " << stats.max_jitter_ns / 1000.0 << " μs, ";
        ss << "Jitter ratio: " << jitter_ratio * 100.0 << "% (threshold: " << 
            config_.max_acceptable_jitter_ratio * 100.0 << "%). ";
        
        // Recommend compensation based on jitter sources
        std::map<JitterSource, int> source_counts;
        for (const auto& m : data.measurements) {
            if (m.exceeds_threshold) {
                source_counts[m.likely_source]++;
            }
        }
        
        // Find most common source
        JitterSource most_common = JitterSource::UNKNOWN;
        int max_count = 0;
        for (const auto& [source, count] : source_counts) {
            if (count > max_count) {
                max_count = count;
                most_common = source;
            }
        }
        
        // Recommend based on source
        switch (most_common) {
            case JitterSource::SCHEDULER:
                ss << "Consider adjusting scheduler priority or using a real-time scheduler.";
                break;
            case JitterSource::INTERRUPT:
                ss << "Review interrupt handling and consider deferring non-critical interrupts.";
                break;
            case JitterSource::DMA:
                ss << "Optimize DMA transfers to avoid contention with control loop.";
                break;
            case JitterSource::CACHE:
                ss << "Optimize memory access patterns or use cache locking for critical code.";
                break;
            case JitterSource::CPU_CONTENTION:
                ss << "Reduce CPU load or allocate more CPU resources to control tasks.";
                break;
            case JitterSource::IO_WAIT:
                ss << "Review I/O operations and consider asynchronous I/O or dedicated I/O threads.";
                break;
            case JitterSource::UNKNOWN:
            default:
                ss << "Consider enabling jitter compensation or using time interpolation.";
                break;
        }
    }
    
    assessment.recommendation = ss.str();
    
    return assessment;
}

JitterSource JitterAnalysis::detectJitterSource(const std::string& loop_name) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    auto it = loop_data_.find(loop_name);
    if (it == loop_data_.end() || it->second.measurements.empty()) {
        AP_LOG_WARNING(Subsystem::RTOS, "Control loop not found or has no data for source detection: " + loop_name);
        return JitterSource::UNKNOWN;
    }
    
    const LoopData& data = it->second;
    
    // Count jitter sources for measurements exceeding threshold
    std::map<JitterSource, int> source_counts;
    for (const auto& m : data.measurements) {
        if (m.exceeds_threshold) {
            source_counts[m.likely_source]++;
        }
    }
    
    // Find most common source
    JitterSource most_common = JitterSource::UNKNOWN;
    int max_count = 0;
    for (const auto& [source, count] : source_counts) {
        if (count > max_count) {
            max_count = count;
            most_common = source;
        }
    }
    
    return most_common;
}

bool JitterAnalysis::setCompensationMethod(const std::string& loop_name, 
                                         JitterCompensationMethod method) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    auto it = loop_data_.find(loop_name);
    if (it == loop_data_.end()) {
        AP_LOG_WARNING(Subsystem::RTOS, "Control loop not found for compensation method: " + loop_name);
        return false;
    }
    
    LoopData& data = it->second;
    data.config.compensation_method = method;
    
    std::string method_str;
    switch (method) {
        case JitterCompensationMethod::NONE:
            method_str = "None";
            break;
        case JitterCompensationMethod::TIME_INTERPOLATION:
            method_str = "Time Interpolation";
            break;
        case JitterCompensationMethod::PHASE_LOCKED_LOOP:
            method_str = "Phase-Locked Loop";
            break;
        case JitterCompensationMethod::PREDICTIVE:
            method_str = "Predictive";
            break;
        case JitterCompensationMethod::ADAPTIVE_FILTERING:
            method_str = "Adaptive Filtering";
            break;
    }
    
    AP_LOG_INFO(Subsystem::RTOS, "Set jitter compensation method for " + loop_name + 
               " to " + method_str);
    
    return true;
}

std::chrono::high_resolution_clock::time_point JitterAnalysis::getCompensatedTime(
    const std::string& loop_name, 
    const std::chrono::high_resolution_clock::time_point& raw_time) const {
    
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    auto it = loop_data_.find(loop_name);
    if (it == loop_data_.end()) {
        return raw_time;
    }
    
    const LoopData& data = it->second;
    const ControlLoopConfig& config = data.config;
    
    // Apply compensation based on method
    switch (config.compensation_method) {
        case JitterCompensationMethod::NONE:
            return raw_time;
            
        case JitterCompensationMethod::TIME_INTERPOLATION: {
            // Simple linear interpolation to nominal period
            // Compensate for the difference between actual and expected time
            auto time_since_last = std::chrono::duration_cast<std::chrono::nanoseconds>(
                raw_time - config.last_cycle_time).count();
            
            double nominal_count = time_since_last / config.nominal_period_ns;
            double interpolated_ns = std::round(nominal_count) * config.nominal_period_ns;
            
            return config.last_cycle_time + std::chrono::nanoseconds(static_cast<long>(interpolated_ns));
        }
        
        case JitterCompensationMethod::PHASE_LOCKED_LOOP: {
            // Simple PLL-like adjustment (more complex in real implementation)
            // Use a low-pass filter to track and compensate for drift
            if (data.measurements.size() < 10) {
                return raw_time;
            }
            
            // Calculate average drift over last 10 samples
            double avg_drift = 0.0;
            for (size_t i = data.measurements.size() - 10; i < data.measurements.size(); i++) {
                avg_drift += data.measurements[i].absolute_jitter_ns;
            }
            avg_drift /= 10.0;
            
            // Compensate based on drift direction
            double compensation = -avg_drift * 0.5; // 50% compensation factor
            
            return raw_time + std::chrono::nanoseconds(static_cast<long>(compensation));
        }
        
        case JitterCompensationMethod::PREDICTIVE: {
            // Predict next jitter based on recent history
            if (data.measurements.size() < 5) {
                return raw_time;
            }
            
            // Simple linear prediction based on recent trend
            double jitter_trend = 0.0;
            for (size_t i = data.measurements.size() - 5; i < data.measurements.size() - 1; i++) {
                jitter_trend += (data.measurements[i+1].absolute_jitter_ns - 
                                data.measurements[i].absolute_jitter_ns);
            }
            jitter_trend /= 4.0;
            
            // Predict next jitter
            double predicted_jitter = data.measurements.back().absolute_jitter_ns + jitter_trend;
            
            // Compensate in opposite direction
            return raw_time - std::chrono::nanoseconds(static_cast<long>(predicted_jitter));
        }
        
        case JitterCompensationMethod::ADAPTIVE_FILTERING: {
            // Simplified adaptive filter
            // In a real implementation, would use a proper adaptive filter (e.g., Kalman)
            if (data.measurements.size() < 20) {
                return raw_time;
            }
            
            // Calculate weighted average of recent jitter
            double weighted_jitter = 0.0;
            double weight_sum = 0.0;
            
            for (size_t i = 0; i < 20; i++) {
                size_t idx = data.measurements.size() - 20 + i;
                double weight = (i + 1) / 210.0; // Triangle window (sum of 1..20 = 210)
                weighted_jitter += data.measurements[idx].absolute_jitter_ns * weight;
                weight_sum += weight;
            }
            
            weighted_jitter /= weight_sum;
            
            // Compensate based on weighted average
            return raw_time - std::chrono::nanoseconds(static_cast<long>(weighted_jitter));
        }
    }
    
    return raw_time;
}

bool JitterAnalysis::generateJitterReport(const std::string& filename) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    std::ofstream file(filename);
    if (!file.is_open()) {
        AP_LOG_ERROR(Subsystem::RTOS, "Failed to open file for jitter report: " + filename);
        return false;
    }
    
    // Report header
    file << "============================================\n";
    file << "          CONTROL LOOP JITTER REPORT        \n";
    file << "============================================\n\n";
    
    file << "Generated: " << getCurrentTimeString() << "\n\n";
    
    // Overall configuration
    file << "Global Configuration:\n";
    file << "  Default Jitter Threshold: " << config_.threshold_ns / 1000.0 << " μs\n";
    file << "  Critical Jitter Threshold: " << config_.critical_threshold_ns / 1000.0 << " μs\n";
    file << "  Maximum Acceptable Jitter Ratio: " << config_.max_acceptable_jitter_ratio * 100.0 << "%\n";
    file << "\n";
    
    // Report for each control loop
    for (const auto& [loop_name, data] : loop_data_) {
        const ControlLoopConfig& config = data.config;
        
        file << "Control Loop: " << loop_name << "\n";
        file << "  Nominal Period: " << config.nominal_period_ns / 1000000.0 << " ms\n";
        file << "  Jitter Threshold: " << config.jitter_threshold_ns / 1000.0 << " μs\n";
        file << "  DO-178C DAL: " << certificateDALToString(config.dal) << "\n";
        file << "  Total Cycles: " << config.cycle_count << "\n\n";
        
        // Absolute jitter statistics
        JitterStats abs_stats = calculateStatistics(data.measurements, JitterType::ABSOLUTE);
        
        file << "Absolute Jitter Statistics:\n";
        file << "  Minimum Jitter: " << abs_stats.min_jitter_ns / 1000.0 << " μs\n";
        file << "  Maximum Jitter: " << abs_stats.max_jitter_ns / 1000.0 << " μs\n";
        file << "  Average Jitter: " << abs_stats.avg_jitter_ns / 1000.0 << " μs\n";
        file << "  Median Jitter: " << abs_stats.median_jitter_ns / 1000.0 << " μs\n";
        file << "  RMS Jitter: " << abs_stats.rms_jitter_ns / 1000.0 << " μs\n";
        file << "  Standard Deviation: " << abs_stats.std_deviation_ns / 1000.0 << " μs\n";
        file << "  95th Percentile: " << abs_stats.p95_jitter_ns / 1000.0 << " μs\n";
        file << "  99th Percentile: " << abs_stats.p99_jitter_ns / 1000.0 << " μs\n";
        file << "  Peak-to-Peak: " << abs_stats.peak_to_peak_ns / 1000.0 << " μs\n";
        file << "  Jitter Ratio: " << abs_stats.jitter_ratio * 100.0 << "%\n";
        file << "  Threshold Violations: " << abs_stats.threshold_violations << " (" << 
            (abs_stats.threshold_violations * 100.0 / abs_stats.total_samples) << "%)\n\n";
        
        // Relative jitter statistics
        JitterStats rel_stats = calculateStatistics(data.measurements, JitterType::RELATIVE);
        
        file << "Relative Jitter Statistics:\n";
        file << "  Minimum Jitter: " << rel_stats.min_jitter_ns / 1000.0 << " μs\n";
        file << "  Maximum Jitter: " << rel_stats.max_jitter_ns / 1000.0 << " μs\n";
        file << "  Average Jitter: " << rel_stats.avg_jitter_ns / 1000.0 << " μs\n";
        file << "  Median Jitter: " << rel_stats.median_jitter_ns / 1000.0 << " μs\n";
        file << "  RMS Jitter: " << rel_stats.rms_jitter_ns / 1000.0 << " μs\n";
        file << "  Standard Deviation: " << rel_stats.std_deviation_ns / 1000.0 << " μs\n\n";
        
        // Jitter source analysis
        std::map<JitterSource, int> source_counts;
        for (const auto& m : data.measurements) {
            if (m.exceeds_threshold) {
                source_counts[m.likely_source]++;
            }
        }
        
        file << "Jitter Source Analysis (threshold violations):\n";
        for (const auto& [source, count] : source_counts) {
            std::string source_str;
            switch (source) {
                case JitterSource::SCHEDULER:
                    source_str = "Scheduler";
                    break;
                case JitterSource::INTERRUPT:
                    source_str = "Interrupt";
                    break;
                case JitterSource::DMA:
                    source_str = "DMA";
                    break;
                case JitterSource::CACHE:
                    source_str = "Cache";
                    break;
                case JitterSource::CPU_CONTENTION:
                    source_str = "CPU Contention";
                    break;
                case JitterSource::IO_WAIT:
                    source_str = "I/O Wait";
                    break;
                case JitterSource::UNKNOWN:
                default:
                    source_str = "Unknown";
                    break;
            }
            
            file << "  " << source_str << ": " << count << " (" << 
                (count * 100.0 / abs_stats.threshold_violations) << "%)\n";
        }
        file << "\n";
        
        // Impact assessment
        JitterImpactAssessment impact = assessJitterImpact(loop_name);
        
        file << "Control Impact Assessment:\n";
        file << "  Stability Margin Reduction: " << impact.stability_margin_reduction << "%\n";
        file << "  Phase Margin Reduction: " << impact.phase_margin_reduction << " degrees\n";
        file << "  Tracking Error Increase: " << impact.tracking_error_increase << "%\n";
        file << "  Worst-Case Impact: " << impact.worst_case_impact << "%\n";
        file << "  Is Acceptable: " << (impact.is_acceptable ? "Yes" : "No") << "\n";
        file << "  Recommendation: " << impact.recommendation << "\n\n";
        
        // Frequency analysis summary
        if (config_.enable_frequency_analysis && !data.measurements.empty()) {
            FrequencyDomainAnalysis freq_analysis = performFrequencyAnalysis(loop_name);
            
            file << "Frequency Domain Analysis:\n";
            
            if (!freq_analysis.dominant_frequencies.empty()) {
                file << "  Dominant Frequencies:\n";
                for (const auto& [freq, magnitude] : freq_analysis.dominant_frequencies) {
                    file << "    " << freq << " Hz (Magnitude: " << magnitude << ")\n";
                }
            } else {
                file << "  No dominant frequencies detected (insufficient data)\n";
            }
            file << "\n";
        }
        
        // DO-178C compliance
        bool do178c_compliant = verifyDO178CJitterRequirements(loop_name);
        
        file << "DO-178C Compliance:\n";
        file << "  Meets Requirements: " << (do178c_compliant ? "Yes" : "No") << "\n";
        
        if (!do178c_compliant) {
            file << "  Required Actions:\n";
            if (abs_stats.jitter_ratio > config_.max_acceptable_jitter_ratio) {
                file << "    - Reduce jitter ratio below " << 
                    (config_.max_acceptable_jitter_ratio * 100.0) << "%\n";
            }
            if (abs_stats.threshold_violations > 0) {
                file << "    - Eliminate jitter threshold violations\n";
            }
            file << "    - Consider implementing jitter compensation\n";
        }
        
        file << "\n";
        file << "--------------------------------------------\n\n";
    }
    
    AP_LOG_INFO(Subsystem::RTOS, "Generated jitter report: " + filename);
    
    return true;
}

bool JitterAnalysis::exportJitterData(const std::string& loop_name, 
                                    const std::string& filename) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    auto it = loop_data_.find(loop_name);
    if (it == loop_data_.end()) {
        AP_LOG_WARNING(Subsystem::RTOS, "Control loop not found for data export: " + loop_name);
        return false;
    }
    
    const LoopData& data = it->second;
    
    std::ofstream file(filename);
    if (!file.is_open()) {
        AP_LOG_ERROR(Subsystem::RTOS, "Failed to open file for jitter data export: " + filename);
        return false;
    }
    
    // Write CSV header
    file << "Timestamp,AbsoluteJitter_ns,RelativeJitter_ns,AccumulatedJitter_ns,LikelySource,ExceedsThreshold\n";
    
    // Write data rows
    for (const auto& m : data.measurements) {
        std::string source_str;
        switch (m.likely_source) {
            case JitterSource::SCHEDULER:
                source_str = "Scheduler";
                break;
            case JitterSource::INTERRUPT:
                source_str = "Interrupt";
                break;
            case JitterSource::DMA:
                source_str = "DMA";
                break;
            case JitterSource::CACHE:
                source_str = "Cache";
                break;
            case JitterSource::CPU_CONTENTION:
                source_str = "CPUContention";
                break;
            case JitterSource::IO_WAIT:
                source_str = "IOWait";
                break;
            case JitterSource::UNKNOWN:
            default:
                source_str = "Unknown";
                break;
        }
        
        // Format timestamp as ISO 8601
        auto time_t_point = std::chrono::system_clock::to_time_t(
            std::chrono::system_clock::now() + std::chrono::duration_cast<std::chrono::system_clock::duration>(
                m.timestamp - std::chrono::high_resolution_clock::now()
            )
        );
        
        std::tm tm = *std::localtime(&time_t_point);
        char timestamp_buf[32];
        std::strftime(timestamp_buf, sizeof(timestamp_buf), "%Y-%m-%dT%H:%M:%S", &tm);
        
        file << timestamp_buf << "," << 
            m.absolute_jitter_ns << "," << 
            m.relative_jitter_ns << "," << 
            m.accumulated_jitter_ns << "," << 
            source_str << "," << 
            (m.exceeds_threshold ? "true" : "false") << "\n";
    }
    
    AP_LOG_INFO(Subsystem::RTOS, "Exported jitter data for " + loop_name + " to " + filename);
    
    return true;
}

bool JitterAnalysis::verifyDO178CJitterRequirements(const std::string& loop_name) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    auto it = loop_data_.find(loop_name);
    if (it == loop_data_.end()) {
        AP_LOG_WARNING(Subsystem::RTOS, "Control loop not found for DO-178C verification: " + loop_name);
        return false;
    }
    
    const LoopData& data = it->second;
    const ControlLoopConfig& config = data.config;
    
    JitterStats abs_stats = calculateStatistics(data.measurements, JitterType::ABSOLUTE);
    
    // Requirements based on DAL
    bool compliant = true;
    
    // For all DALs: Jitter should not exceed max acceptable ratio
    if (abs_stats.jitter_ratio > config_.max_acceptable_jitter_ratio) {
        compliant = false;
    }
    
    // DAL A/B: No threshold violations allowed
    if ((config.dal == DesignAssuranceLevel::DAL_A || 
         config.dal == DesignAssuranceLevel::DAL_B) && 
        abs_stats.threshold_violations > 0) {
        compliant = false;
    }
    
    // DAL C: Limited threshold violations allowed (< 0.1%)
    if (config.dal == DesignAssuranceLevel::DAL_C && 
        (abs_stats.threshold_violations * 100.0 / abs_stats.total_samples) > 0.1) {
        compliant = false;
    }
    
    // Log compliance status
    std::string dal_str = certificateDALToString(config.dal);
    
    if (compliant) {
        AP_LOG_INFO(Subsystem::RTOS, "Control loop " + loop_name + " meets DO-178C " + 
                   dal_str + " jitter requirements");
    } else {
        AP_LOG_WARNING(Subsystem::RTOS, "Control loop " + loop_name + " does NOT meet DO-178C " + 
                      dal_str + " jitter requirements");
    }
    
    return compliant;
}

void JitterAnalysis::resetStats(const std::string& loop_name) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    auto it = loop_data_.find(loop_name);
    if (it == loop_data_.end()) {
        AP_LOG_WARNING(Subsystem::RTOS, "Control loop not found for stats reset: " + loop_name);
        return;
    }
    
    LoopData& data = it->second;
    data.measurements.clear();
    data.execution_durations.clear();
    
    AP_LOG_INFO(Subsystem::RTOS, "Reset jitter statistics for " + loop_name);
}

void JitterAnalysis::setJitterAlertCallback(std::function<void(const std::string&, double)> callback) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    jitter_alert_callback_ = callback;
}

std::vector<std::string> JitterAnalysis::getRegisteredControlLoops() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    std::vector<std::string> result;
    for (const auto& [name, _] : loop_data_) {
        result.push_back(name);
    }
    
    return result;
}

void JitterAnalysis::configureFrequencyAnalysis(uint32_t window_size, 
                                              double overlap,
                                              const std::string& window_type) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Window size must be a power of 2
    if ((window_size & (window_size - 1)) != 0) {
        AP_LOG_WARNING(Subsystem::RTOS, "FFT window size must be a power of 2. Using 1024 instead of " + 
                      std::to_string(window_size));
        fft_window_size_ = 1024;
    } else {
        fft_window_size_ = window_size;
    }
    
    // Overlap must be between 0 and 1
    if (overlap < 0.0 || overlap >= 1.0) {
        AP_LOG_WARNING(Subsystem::RTOS, "FFT overlap must be between 0.0 and 1.0. Using 0.5 instead of " + 
                      std::to_string(overlap));
        fft_overlap_ = 0.5;
    } else {
        fft_overlap_ = overlap;
    }
    
    // Window type must be valid
    if (window_type != "hann" && window_type != "hamming" && 
        window_type != "blackman" && window_type != "rectangular") {
        AP_LOG_WARNING(Subsystem::RTOS, std::string("FFT window type must be one of: hann, hamming, blackman, rectangular. Using hann instead of ") + window_type);
        fft_window_type_ = "hann";
    } else {
        fft_window_type_ = window_type;
    }
    
    AP_LOG_INFO(Subsystem::RTOS, "Configured frequency analysis with window size: " + 
               std::to_string(fft_window_size_) + ", overlap: " + std::to_string(fft_overlap_) + 
               ", window type: " + fft_window_type_);
}

double JitterAnalysis::getJitterThreshold(const std::string& loop_name) const {
    auto it = loop_data_.find(loop_name);
    if (it == loop_data_.end()) {
        return config_.threshold_ns;
    }
    
    return it->second.config.jitter_threshold_ns;
}

bool JitterAnalysis::checkJitterThreshold(const std::string& loop_name, double jitter_ns) {
    auto it = loop_data_.find(loop_name);
    if (it == loop_data_.end()) {
        return false;
    }
    
    return jitter_ns > it->second.config.jitter_threshold_ns;
}

// RAII JitterTracker implementation

JitterTracker::JitterTracker(const std::string& loop_name)
    : loop_name_(loop_name),
      start_time_(std::chrono::high_resolution_clock::now()),
      analyzer_(&JitterAnalysis::getInstance())
{
    analyzer_->recordCycleStart(loop_name_, start_time_);
}

JitterTracker::~JitterTracker() {
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        end_time - start_time_).count();
    
    analyzer_->recordExecutionDuration(loop_name_, static_cast<double>(duration_ns));
}

} // namespace ap
