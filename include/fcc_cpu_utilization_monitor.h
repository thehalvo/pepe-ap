#ifndef FCC_CPU_UTILIZATION_MONITOR_H
#define FCC_CPU_UTILIZATION_MONITOR_H

#include "ap_types.h"
#include "certification.h"
#include "automated_certification_report_builder.h"
#include "processor_utilization_meter.h"
#include <chrono>
#include <deque>
#include <mutex>
#include <atomic>
#include <map>
#include <thread>
#include <vector>

namespace ap {

/**
 * @brief CPU utilization sample
 */
struct CpuUtilizationSample {
    TimePoint timestamp;
    double utilization_percent;     // Percent of one execution processor, capped at 100.
    double core_utilizations[8];    // Per-core utilization (up to 8 cores)
    size_t active_cores;
    double memory_usage_percent;
    double cpu_temperature_celsius;
    bool meets_requirement;         // <= 70%
    FlightPhase flight_phase;
    AutopilotMode autopilot_mode;
    bool protection_active;
    size_t active_threads;
    Milliseconds cycle_time;
};

/**
 * @brief CPU utilization statistics
 */
struct CpuUtilizationStatistics {
    double min_utilization;
    double max_utilization;
    double mean_utilization;
    double median_utilization;
    double p95_utilization;         // 95th percentile
    double p99_utilization;         // 99th percentile
    double std_deviation;
    double compliance_rate;         // Percentage <= 70%
    size_t total_samples;
    size_t violations;
    Duration analysis_period;
    
    // Per-phase statistics
    std::map<FlightPhase, double> mean_utilization_by_phase;
    std::map<FlightPhase, double> max_utilization_by_phase;
    
    // Resource statistics
    double mean_memory_usage;
    double max_memory_usage;
    double mean_temperature;
    double max_temperature;
};

/**
 * @brief Thread utilization info
 */
struct ThreadUtilization {
    std::string thread_name;
    double cpu_percent;
    size_t stack_usage_bytes;
    size_t priority;
    bool is_critical;
};

/**
 * @brief FCC CPU Utilization Monitor
 * 
 * Monitors CPU utilization to ensure compliance with DO-178C requirement:
 * CPU utilization shall not exceed 70% at peak demand
 * 
 * DAL: A (certification-critical)
 */
class FCCCpuUtilizationMonitor {
public:
    // DO-178C Requirements
    static constexpr double MAX_CPU_UTILIZATION_PERCENT = 70.0;
    static constexpr double CRITICAL_CPU_THRESHOLD = 65.0;      // Warning threshold
    static constexpr double MIN_COMPLIANCE_RATE = 0.99;         // 99% compliance required
    static constexpr size_t MIN_SAMPLES_FOR_VALIDATION = 1000;
    static constexpr size_t ROLLING_WINDOW_SIZE = 100000;
    static constexpr double MAX_TEMPERATURE_CELSIUS = 85.0;    // Thermal limit

    FCCCpuUtilizationMonitor();
    ~FCCCpuUtilizationMonitor();

    /**
     * @brief Initialize the monitor
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Start monitoring CPU utilization
     * @return Status code
     */
    StatusCode startMonitoring();

    /**
     * @brief Stop monitoring
     * @return Status code
     */
    StatusCode stopMonitoring();

    /**
     * @brief Record a CPU utilization sample
     * @param flight_phase Current flight phase
     * @param autopilot_mode Current autopilot mode
     * @param protection_active Whether protection systems are active
     * @param cycle_time Current control loop cycle time
     * @return Status code
     */
    StatusCode recordSample(
        FlightPhase flight_phase,
        AutopilotMode autopilot_mode,
        bool protection_active,
        Milliseconds cycle_time
    );
    StatusCode recordMeasurement(CpuUtilizationSample sample);

    /**
     * @brief Get CPU utilization statistics
     * @return CPU utilization statistics
     */
    CpuUtilizationStatistics getStatistics() const;

    /**
     * @brief Validate CPU utilization compliance
     * @return true if CPU utilization meets 70% requirement
     */
    bool validateCpuUtilization() const;

    /**
     * @brief Get recent violations
     * @param count Number of recent violations to retrieve
     * @return Vector of violation samples
     */
    std::vector<CpuUtilizationSample> getRecentViolations(size_t count = 10) const;

    /**
     * @brief Generate DO-178C certification report
     * @param filename Output filename
     * @return true if report generated successfully
     */
    bool generateCertificationReport(const std::string& filename) const;

    /**
     * @brief Get real-time compliance status
     * @return Map of requirement ID to compliance status
     */
    std::map<std::string, bool> getComplianceStatus() const;

    /**
     * @brief Clear all samples
     */
    void clearSamples();

    /**
     * @brief Get sample count
     * @return Number of samples
     */
    size_t getSampleCount() const;

    /**
     * @brief Get current CPU utilization
     * @return Current utilization percentage
     */
    double getCurrentUtilization() const;
    double getPeakSince(TimePoint start) const;

    /**
     * @brief Get per-thread utilization breakdown
     * @return Vector of thread utilization info
     */
    std::vector<ThreadUtilization> getThreadUtilization() const;

    /**
     * @brief Enable/disable continuous monitoring
     * @param enabled Enable state
     */
    void setContinuousMonitoring(bool enabled);

    /**
     * @brief Get worst-case utilization observed
     * @return Worst-case utilization sample
     */
    CpuUtilizationSample getWorstCaseUtilization() const;

    /**
     * @brief Set CPU affinity for FCC threads
     * @param core_mask Bitmask of allowed CPU cores
     * @return Status code
     */
    StatusCode setCpuAffinity(uint32_t core_mask);

private:
    // Sample storage
    mutable std::mutex samples_mutex_;
    std::deque<CpuUtilizationSample> samples_;

    // Statistics cache
    mutable std::mutex stats_mutex_;
    mutable CpuUtilizationStatistics cached_stats_;
    mutable std::atomic<bool> stats_valid_{false};
    mutable TimePoint last_stats_update_;

    // Monitoring state
    std::atomic<bool> monitoring_active_;
    std::atomic<bool> continuous_monitoring_;
    std::unique_ptr<std::thread> monitor_thread_;
    std::atomic<size_t> total_violations_;
    TimePoint monitoring_start_time_;

    // Current state
    std::atomic<double> current_utilization_;
    std::atomic<double> current_temperature_;
    std::atomic<double> current_memory_usage_;
    ProcessorUtilizationMeter processor_utilization_meter_;

    // Worst case tracking
    CpuUtilizationSample worst_case_sample_{};
    std::atomic<double> worst_case_utilization_;

    // Certification tracking
    std::map<std::string, size_t> requirement_violations_;

    // CPU affinity
    uint32_t cpu_affinity_mask_ = 0xFFFFFFFF;  // All cores by default

    /**
     * @brief Monitoring thread function
     */
    void monitoringThread();

    /**
     * @brief Calculate CPU utilization
     * @return Utilization percentage
     */
    double calculateCpuUtilization();

    /**
     * @brief Get per-core utilization
     * @param core_utils Output array for core utilizations
     * @param num_cores Number of cores
     * @return Number of active cores
     */
    size_t getCoreUtilizations(double* core_utils, size_t num_cores);

    /**
     * @brief Get memory usage percentage
     * @return Memory usage percentage
     */
    double getMemoryUsage();

    /**
     * @brief Get CPU temperature
     * @return Temperature in Celsius
     */
    double getCpuTemperature();

    /**
     * @brief Calculate statistics from samples
     */
    void calculateStatistics() const;

    /**
     * @brief Log compliance violation
     * @param requirement_id Requirement identifier
     * @param sample Violating sample
     */
    void logComplianceViolation(const std::string& requirement_id,
                                const CpuUtilizationSample& sample);

    /**
     * @brief Generate certification evidence
     * @return Certification evidence structure
     */
    certification::CertificationEvidence generateCertificationEvidence() const;

    /**
     * @brief Check thermal constraints
     * @param temperature Current temperature
     * @return true if within limits
     */
    bool checkThermalConstraints(double temperature) const;

    /**
     * @brief Apply CPU frequency scaling if needed
     * @param utilization Current utilization
     */
    void applyCpuFrequencyScaling(double utilization);

    /**
     * @brief Get thread information
     * @return Vector of thread utilization data
     */
    std::vector<ThreadUtilization> getThreadInfo() const;
};

} // namespace ap

#endif // FCC_CPU_UTILIZATION_MONITOR_H
