#ifndef FAILOVER_TRANSIENT_METRICS_COLLECTOR_H
#define FAILOVER_TRANSIENT_METRICS_COLLECTOR_H

#include "ap_types.h"
#include "control_laws.h"
#include <vector>
#include <deque>
#include <map>
#include <string>
#include <chrono>
#include <memory>
#include <mutex>
#include <complex>

namespace ap {

/**
 * @brief High-resolution time series sample
 */
struct TransientSample {
    std::chrono::steady_clock::time_point timestamp;
    Milliseconds elapsed_ms;
    ControlCommands commands;
    double elevator_rate;
    double aileron_rate;
    double rudder_rate;
    double throttle_rate;
    double total_deviation;
    int source_channel;
    int target_channel;
};

/**
 * @brief Statistical metrics for a transient event
 */
struct TransientStatistics {
    // Basic statistics
    double mean_deviation;
    double std_deviation;
    double max_deviation;
    double min_deviation;

    // Rate statistics
    double max_elevator_rate;
    double max_aileron_rate;
    double max_rudder_rate;
    double max_throttle_rate;
    double mean_rate_of_change;

    // Timing statistics
    Milliseconds rise_time_ms;      // 10% to 90%
    Milliseconds settling_time_ms;  // Within 2% of final value
    Milliseconds peak_time_ms;      // Time to peak deviation
    double overshoot_percentage;

    // Frequency domain metrics
    double dominant_frequency_hz;
    double spectral_energy;
    std::vector<std::pair<double, double>> frequency_spectrum; // freq, magnitude
};

/**
 * @brief Failover event metrics collection
 */
struct FailoverEventMetrics {
    std::chrono::steady_clock::time_point start_time;
    std::chrono::steady_clock::time_point end_time;
    int source_channel;
    int target_channel;

    // Time series data
    std::vector<TransientSample> samples;

    // Computed statistics
    TransientStatistics statistics;

    // Control path analysis
    ControlCommands initial_commands;
    ControlCommands final_commands;
    ControlCommands peak_deviation_commands;

    // Performance metrics
    bool met_timing_requirements;
    bool met_magnitude_requirements;
    double quality_score; // 0-100
};

/**
 * @brief Trend analysis results
 */
struct TransientTrendAnalysis {
    double average_settling_time_ms;
    double settling_time_trend;  // Positive = increasing
    double average_overshoot;
    double overshoot_trend;
    double failure_rate;
    double quality_trend;
    int sample_count;
    std::chrono::steady_clock::time_point analysis_time;
};

/**
 * @brief Detailed metrics collector for failover transients
 *
 * Collects high-resolution time-series data during channel failover
 * and performs comprehensive analysis for certification evidence.
 *
 * DAL: A (critical for certification evidence)
 */
class FailoverTransientMetricsCollector {
public:
    FailoverTransientMetricsCollector();
    ~FailoverTransientMetricsCollector() = default;

    /**
     * @brief Initialize the metrics collector
     * @param sample_rate_hz Sampling rate for time series (default 1000 Hz)
     * @return Status code indicating success or failure
     */
    StatusCode initialize(double sample_rate_hz = 1000.0);

    /**
     * @brief Start collecting metrics for a failover event
     * @param source_channel Source channel ID
     * @param target_channel Target channel ID
     * @param initial_commands Initial control commands
     */
    void startCollection(int source_channel, int target_channel,
                        const ControlCommands& initial_commands);

    /**
     * @brief Add a sample during failover
     * @param current_commands Current control commands
     * @return true if sample was collected, false if collection not active
     */
    bool collectSample(const ControlCommands& current_commands);

    /**
     * @brief End collection and compute metrics
     * @param final_commands Final settled commands
     * @return Computed failover event metrics
     */
    FailoverEventMetrics endCollection(const ControlCommands& final_commands);

    /**
     * @brief Get real-time metrics during collection
     * @return Current partial metrics (may be incomplete)
     */
    FailoverEventMetrics getCurrentMetrics() const;

    /**
     * @brief Perform frequency analysis on collected data
     * @param event_metrics Event to analyze
     * @return Frequency spectrum data
     */
    std::vector<std::pair<double, double>> performFrequencyAnalysis(
        const FailoverEventMetrics& event_metrics) const;

    /**
     * @brief Get trend analysis over multiple events
     * @param window_hours Time window for analysis
     * @return Trend analysis results
     */
    TransientTrendAnalysis analyzeTrends(double window_hours = 24.0) const;

    /**
     * @brief Export metrics to CSV format
     * @param event_metrics Metrics to export
     * @return CSV formatted string
     */
    std::string exportToCSV(const FailoverEventMetrics& event_metrics) const;

    /**
     * @brief Export metrics to JSON format
     * @param event_metrics Metrics to export
     * @return JSON formatted string
     */
    std::string exportToJSON(const FailoverEventMetrics& event_metrics) const;

    /**
     * @brief Get historical event metrics
     * @param count Number of events to retrieve
     * @return Vector of historical metrics
     */
    std::vector<FailoverEventMetrics> getHistoricalMetrics(size_t count = 10) const;

    /**
     * @brief Clear historical data
     */
    void clearHistory();

    /**
     * @brief Get collection status
     * @return true if currently collecting data
     */
    bool isCollecting() const;

    /**
     * @brief Set quality thresholds for scoring
     * @param settling_time_ms Maximum settling time for quality
     * @param overshoot_percent Maximum overshoot for quality
     */
    void setQualityThresholds(Milliseconds settling_time_ms,
                             double overshoot_percent);

private:
    /**
     * @brief Calculate statistics from samples
     * @param samples Time series samples
     * @return Computed statistics
     */
    TransientStatistics calculateStatistics(
        const std::vector<TransientSample>& samples) const;

    /**
     * @brief Perform Fast Fourier Transform
     * @param data Time series data
     * @return Frequency spectrum
     */
    std::vector<std::complex<double>> performFFT(
        const std::vector<double>& data) const;

    /**
     * @brief Calculate quality score
     * @param stats Transient statistics
     * @return Quality score (0-100)
     */
    double calculateQualityScore(const TransientStatistics& stats) const;

    /**
     * @brief Extract time series for a specific parameter
     * @param samples All samples
     * @param parameter Parameter name
     * @return Time series data
     */
    std::vector<double> extractTimeSeries(
        const std::vector<TransientSample>& samples,
        const std::string& parameter) const;

    /**
     * @brief Calculate rate of change
     * @param prev Previous commands
     * @param curr Current commands
     * @param dt Time difference
     * @return Rate for each surface
     */
    struct SurfaceRates {
        double elevator_rate;
        double aileron_rate;
        double rudder_rate;
        double throttle_rate;
    };

    SurfaceRates calculateRates(const ControlCommands& prev,
                               const ControlCommands& curr,
                               Milliseconds dt) const;

    // Collection state
    bool collection_active_ = false;
    std::chrono::steady_clock::time_point collection_start_time_;
    int source_channel_ = -1;
    int target_channel_ = -1;

    // Current collection data
    FailoverEventMetrics current_event_;
    ControlCommands previous_commands_;
    std::chrono::steady_clock::time_point previous_sample_time_;

    // Configuration
    double sample_rate_hz_ = 1000.0;
    std::chrono::microseconds sample_interval_us_;

    // Quality thresholds
    Milliseconds quality_settling_time_ms_ = 200.0;
    double quality_overshoot_percent_ = 10.0;

    // Historical data
    std::deque<FailoverEventMetrics> historical_metrics_;
    static constexpr size_t MAX_HISTORY_SIZE = 1000;

    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // FAILOVER_TRANSIENT_METRICS_COLLECTOR_H