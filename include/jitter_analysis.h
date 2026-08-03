#pragma once

#include <chrono>
#include <vector>
#include <string>
#include <map>
#include <memory>
#include <mutex>
#include <functional>
#include <array>
#include <complex>
#include "certification.h"
#include "performance_measurement_tools.h"

namespace ap {

// Forward declarations
class FlightControlComputer;

/**
 * @brief Jitter analysis and classification types
 */
enum class JitterType {
    ABSOLUTE,       // Absolute jitter: deviation from ideal period
    RELATIVE,       // Relative jitter: variation between consecutive cycles
    ACCUMULATED     // Accumulated jitter: drift over time
};

/**
 * @brief Jitter source classification
 */
enum class JitterSource {
    SCHEDULER,      // Scheduler-induced jitter
    INTERRUPT,      // Interrupt-induced jitter
    DMA,            // DMA-induced jitter
    CACHE,          // Cache-induced jitter
    CPU_CONTENTION, // CPU contention-induced jitter
    IO_WAIT,        // I/O wait-induced jitter
    UNKNOWN         // Unknown source
};

/**
 * @brief Jitter measurement structure
 */
struct JitterMeasurement {
    std::chrono::high_resolution_clock::time_point timestamp;
    double absolute_jitter_ns;  // Deviation from ideal period
    double relative_jitter_ns;  // Variation from previous cycle
    double accumulated_jitter_ns; // Cumulative drift
    JitterSource likely_source;
    bool exceeds_threshold;
};

/**
 * @brief Jitter statistics
 */
struct JitterStats {
    double min_jitter_ns;
    double max_jitter_ns;
    double avg_jitter_ns;
    double median_jitter_ns;
    double std_deviation_ns;
    double p95_jitter_ns;
    double p99_jitter_ns;
    double rms_jitter_ns;   // Root mean square jitter
    uint64_t total_samples;
    uint64_t threshold_violations;
    double peak_to_peak_ns; // Max - Min
    double jitter_ratio;    // Max jitter / ideal period
};

/**
 * @brief Frequency domain jitter analysis results
 */
struct FrequencyDomainAnalysis {
    // Frequency bins in Hz
    std::vector<double> frequencies;
    // Power spectrum magnitude
    std::vector<double> power_spectrum;
    // Dominant frequency components
    std::vector<std::pair<double, double>> dominant_frequencies;
    // Spectral peaks
    std::vector<std::pair<double, double>> spectral_peaks;
};

/**
 * @brief Control loop jitter impact assessment
 */
struct JitterImpactAssessment {
    double stability_margin_reduction;
    double phase_margin_reduction;
    double tracking_error_increase;
    double worst_case_impact;
    bool is_acceptable;
    std::string recommendation;
};

/**
 * @brief Jitter analysis configuration
 */
struct JitterAnalysisConfig {
    double threshold_ns;           // Threshold for jitter warnings
    double critical_threshold_ns;  // Threshold for critical jitter
    uint32_t buffer_size;          // Number of samples to keep
    bool enable_frequency_analysis; // Enable frequency domain analysis
    bool enable_source_detection;   // Enable jitter source detection
    bool enable_impact_assessment;  // Enable impact assessment
    double nominal_period_ns;       // Expected period in nanoseconds
    double max_acceptable_jitter_ratio; // Max acceptable jitter as ratio of period
};

/**
 * @brief Jitter compensation method
 */
enum class JitterCompensationMethod {
    NONE,               // No compensation
    TIME_INTERPOLATION, // Interpolate based on actual time
    PHASE_LOCKED_LOOP,  // Use PLL to stabilize timing
    PREDICTIVE,         // Predict and compensate proactively
    ADAPTIVE_FILTERING  // Adaptive filtering
};

/**
 * @brief Jitter Analysis class for control loops
 * 
 * This class provides comprehensive jitter analysis for real-time
 * control loops, including measurement, statistical analysis,
 * frequency domain analysis, impact assessment, and mitigation
 * strategies. It is integrated with DO-178C certification
 * requirements.
 */
class JitterAnalysis {
public:
    /**
     * @brief Get singleton instance
     * @return JitterAnalysis singleton
     */
    static JitterAnalysis& getInstance();
    
    /**
     * @brief Initialize jitter analysis
     * @param config Configuration parameters
     * @return true if initialization succeeded
     */
    bool initialize(const JitterAnalysisConfig& config);
    
    /**
     * @brief Register a control loop for jitter analysis
     * @param name Control loop name
     * @param nominal_period_ns Nominal period in nanoseconds
     * @param jitter_threshold_ns Jitter threshold in nanoseconds
     * @param criticality Control loop criticality level
     * @return true if registration succeeded
     */
    bool registerControlLoop(const std::string& name, 
                            double nominal_period_ns,
                            double jitter_threshold_ns,
                            DesignAssuranceLevel dal);
    
    /**
     * @brief Record cycle start time for jitter calculation
     * @param loop_name Control loop name
     * @param timestamp Cycle start timestamp
     * @return Calculated jitter in nanoseconds
     */
    double recordCycleStart(const std::string& loop_name, 
                           const std::chrono::high_resolution_clock::time_point& timestamp);

    double recordCycleStart(const std::string& loop_name,
                           const std::chrono::high_resolution_clock::time_point& scheduled_timestamp,
                           const std::chrono::high_resolution_clock::time_point& timestamp);
    
    /**
     * @brief Record actual execution duration
     * @param loop_name Control loop name
     * @param duration_ns Execution duration in nanoseconds
     */
    void recordExecutionDuration(const std::string& loop_name, double duration_ns);
    
    /**
     * @brief Get jitter statistics for a control loop
     * @param loop_name Control loop name
     * @param jitter_type Type of jitter to analyze
     * @return Jitter statistics
     */
    JitterStats getJitterStats(const std::string& loop_name, 
                              JitterType jitter_type = JitterType::ABSOLUTE) const;
    
    /**
     * @brief Perform frequency domain analysis on jitter data
     * @param loop_name Control loop name
     * @return Frequency domain analysis results
     */
    FrequencyDomainAnalysis performFrequencyAnalysis(const std::string& loop_name) const;
    
    /**
     * @brief Assess impact of jitter on control performance
     * @param loop_name Control loop name
     * @return Impact assessment
     */
    JitterImpactAssessment assessJitterImpact(const std::string& loop_name) const;
    
    /**
     * @brief Set compensation method for jitter
     * @param loop_name Control loop name
     * @param method Compensation method
     * @return true if method was set successfully
     */
    bool setCompensationMethod(const std::string& loop_name, 
                              JitterCompensationMethod method);
    
    /**
     * @brief Get a compensated time value for control calculations
     * @param loop_name Control loop name
     * @param raw_time Raw time value
     * @return Compensated time value
     */
    std::chrono::high_resolution_clock::time_point getCompensatedTime(
        const std::string& loop_name, 
        const std::chrono::high_resolution_clock::time_point& raw_time) const;
    
    /**
     * @brief Get the likely source of jitter
     * @param loop_name Control loop name
     * @return Likely jitter source
     */
    JitterSource detectJitterSource(const std::string& loop_name) const;
    
    /**
     * @brief Generate comprehensive jitter report
     * @param filename Output file name
     * @return true if report was generated successfully
     */
    bool generateJitterReport(const std::string& filename) const;
    
    /**
     * @brief Export jitter data to CSV for external analysis
     * @param loop_name Control loop name
     * @param filename Output file name
     * @return true if export succeeded
     */
    bool exportJitterData(const std::string& loop_name, 
                         const std::string& filename) const;
    
    /**
     * @brief Verify jitter meets DO-178C requirements
     * @param loop_name Control loop name
     * @return true if jitter meets requirements
     */
    bool verifyDO178CJitterRequirements(const std::string& loop_name) const;
    
    /**
     * @brief Reset jitter statistics for a control loop
     * @param loop_name Control loop name
     */
    void resetStats(const std::string& loop_name);
    
    /**
     * @brief Register a callback for jitter threshold violations
     * @param callback Callback function to be called when jitter exceeds threshold
     */
    void setJitterAlertCallback(std::function<void(const std::string&, double)> callback);
    
    /**
     * @brief Get all registered control loops
     * @return Vector of control loop names
     */
    std::vector<std::string> getRegisteredControlLoops() const;
    
    /**
     * @brief Configure FFT parameters for frequency analysis
     * @param window_size FFT window size (must be power of 2)
     * @param overlap Overlap between windows (0.0-1.0)
     * @param window_type Window function type (e.g., "hann", "hamming")
     */
    void configureFrequencyAnalysis(uint32_t window_size, 
                                   double overlap,
                                   const std::string& window_type);

private:
    JitterAnalysis();
    ~JitterAnalysis() = default;
    JitterAnalysis(const JitterAnalysis&) = delete;
    JitterAnalysis& operator=(const JitterAnalysis&) = delete;
    
    /**
     * @brief Calculate statistics from jitter measurements
     * @param measurements Jitter measurements
     * @param jitter_type Type of jitter to analyze
     * @return Calculated statistics
     */
    JitterStats calculateStatistics(const std::vector<JitterMeasurement>& measurements,
                                   JitterType jitter_type) const;
    
    /**
     * @brief Perform Fast Fourier Transform on jitter data
     * @param data Time-domain jitter data
     * @return FFT result
     */
    std::vector<std::complex<double>> performFFT(const std::vector<double>& data) const;
    
    /**
     * @brief Detect spectral peaks in frequency domain
     * @param spectrum Power spectrum
     * @param frequencies Frequency bins
     * @return Vector of peak frequencies and their magnitudes
     */
    std::vector<std::pair<double, double>> detectSpectralPeaks(
        const std::vector<double>& spectrum,
        const std::vector<double>& frequencies) const;
    
    /**
     * @brief Apply window function to time-domain data
     * @param data Input data
     * @param window_type Window function type
     * @return Windowed data
     */
    std::vector<double> applyWindow(const std::vector<double>& data,
                                   const std::string& window_type) const;
    
    /**
     * @brief Check if jitter exceeds threshold
     * @param loop_name Control loop name
     * @param jitter_ns Jitter value in nanoseconds
     * @return true if jitter exceeds threshold
     */
    bool checkJitterThreshold(const std::string& loop_name, double jitter_ns);
    
    /**
     * @brief Get jitter threshold for a control loop
     * @param loop_name Control loop name
     * @return Jitter threshold in nanoseconds
     */
    double getJitterThreshold(const std::string& loop_name) const;

    // Control loop configurations
    struct ControlLoopConfig {
        std::string name;
        double nominal_period_ns;
        double jitter_threshold_ns;
        double critical_threshold_ns;
        DesignAssuranceLevel dal;
        JitterCompensationMethod compensation_method;
        std::chrono::high_resolution_clock::time_point last_cycle_time;
        std::chrono::high_resolution_clock::time_point expected_next_cycle_time;
        uint64_t cycle_count;
        double accumulated_jitter_ns;
    };
    
    // Data storage for each control loop
    struct LoopData {
        ControlLoopConfig config;
        std::vector<JitterMeasurement> measurements;
        std::vector<double> execution_durations;
        JitterStats absolute_stats;
        JitterStats relative_stats;
        JitterStats accumulated_stats;
        FrequencyDomainAnalysis frequency_analysis;
        JitterImpactAssessment impact_assessment;
        std::vector<JitterSource> detected_sources;
    };
    
    // Global configuration
    JitterAnalysisConfig config_;
    
    // FFT configuration
    uint32_t fft_window_size_;
    double fft_overlap_;
    std::string fft_window_type_;
    
    // Data storage
    mutable std::mutex data_mutex_;
    std::map<std::string, LoopData> loop_data_;
    
    // Threshold violation callback
    std::function<void(const std::string&, double)> jitter_alert_callback_;
    
    // Integration with performance measurement tools
    PerformanceMeasurementTools& perf_tools_;
};

/**
 * @brief RAII helper for jitter measurement
 * 
 * Automatically records cycle start and end times for jitter analysis
 */
class JitterTracker {
public:
    /**
     * @brief Constructor
     * @param loop_name Control loop name
     */
    explicit JitterTracker(const std::string& loop_name);
    
    /**
     * @brief Destructor
     */
    ~JitterTracker();

private:
    std::string loop_name_;
    std::chrono::high_resolution_clock::time_point start_time_;
    JitterAnalysis* analyzer_;
};

/**
 * @brief Convenience macro for jitter tracking
 */
#define TRACK_JITTER(loop_name) \
    JitterTracker _jitter_tracker(loop_name)

} // namespace ap
